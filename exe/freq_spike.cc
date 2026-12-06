// Spike for per-iteration frequency phases (R5-style Monte Carlo draws).
//
//   nigiri-freq-spike fixture [--fault none|reuse|minute|floor]
//     Synthetic GTFS with frequency entries (whole-minute and sub-minute
//     headways, a short entry, two chained lines) and a scheduled alternative.
//     For every (departure minute, draw) an injected phase per entry retimes
//     the timetable, stock one_to_all runs, and every arrival is compared with
//     an independent integer reference built from the fixture constants.
//     Exit 0 only if all arrivals match. A fault changes the routing side only
//     and must make the check fail.
//   nigiri-freq-spike feed --gtfs PATH --tz TZ --from YYYY-MM-DD --days N
//                          --start YYYY-MM-DDTHH:MM (UTC) --out DIR
//                          [--origins N --minutes W --draws D --seed S]
//     Loads a real feed three times (off, marker, draws), writes the three
//     timetables for digests, counts entries/vehicles/routes, checks route
//     event order after random retiming, and times draws against stock.
//
// Retiming writes transport_first_dep_ (and, for a vehicle beyond R5's count
// at this phase, an empty traffic-day bitfield) of the recorded frequency
// transports in place. It needs no change to the routing kernel because this
// driver owns a mutable timetable; a shared timetable needs a per-search
// overlay (see the design note).

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "date/date.h"

#include "fmt/format.h"
#include "fmt/ranges.h"

#include "utl/enumerate.h"
#include "utl/progress_tracker.h"
#include "utl/verify.h"

#include "nigiri/loader/dir.h"
#include "nigiri/loader/gtfs/frequency_draws.h"
#include "nigiri/loader/gtfs/local_to_utc.h"
#include "nigiri/loader/load.h"
#include "nigiri/loader/loader_interface.h"
#include "nigiri/routing/limits.h"
#include "nigiri/routing/query.h"
#include "nigiri/routing/raptor/raptor.h"
#include "nigiri/routing/raptor/raptor_state.h"
#include "nigiri/timetable.h"

using namespace nigiri;
namespace gtfs = nigiri::loader::gtfs;
namespace r = nigiri::routing;
using clk = std::chrono::steady_clock;

namespace {

constexpr auto kUnreached = std::numeric_limits<std::int32_t>::max();

std::int32_t floor_div(std::int32_t const a, std::int32_t const b) {
  return a / b - ((a % b != 0) && ((a < 0) != (b < 0)) ? 1 : 0);
}

std::uint64_t splitmix(std::uint64_t x) {
  x += 0x9E3779B97F4A7C15ULL;
  x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
  x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
  return x ^ (x >> 31U);
}

// Counter-based phase: independent of thread count, origin order and of the
// other entries; any (origin, minute, draw, entry) can be recomputed alone.
std::int32_t draw_phase(std::uint64_t const seed,
                        std::uint64_t const origin,
                        std::uint64_t const minute,
                        std::uint64_t const draw,
                        std::uint64_t const entry,
                        std::int32_t const headway_s) {
  auto h = splitmix(seed);
  h = splitmix(h ^ origin);
  h = splitmix(h ^ (minute + 0x100000000ULL));
  h = splitmix(h ^ (draw + 0x200000000ULL));
  h = splitmix(h ^ (entry + 0x300000000ULL));
  return static_cast<std::int32_t>(h % static_cast<std::uint64_t>(headway_s));
}

enum class fault { kNone, kReuse, kMinute, kFloor, kRouteDays };

fault parse_fault(std::string_view const s) {
  if (s == "none") return fault::kNone;
  if (s == "reuse") return fault::kReuse;
  if (s == "minute") return fault::kMinute;
  if (s == "floor") return fault::kFloor;
  if (s == "routedays") return fault::kRouteDays;
  throw std::runtime_error{"unknown fault"};
}

// The loader derives a route's traffic days from its transports' phase-0
// event day offsets (init_finish.cc rebuild_route_traffic_days), and the trip
// search skips a day on which the route is not active. A vehicle that a phase
// moves across midnight then needs the next day too: widen every route that
// holds recorded vehicles by one day (a superset; each transport's own
// traffic days still decide).
std::size_t widen_route_days(timetable& tt, gtfs::frequency_draws const& fd) {
  auto routes = std::set<route_idx_t>{};
  for (auto const& v : fd.vehicles_) {
    routes.insert(tt.transport_route_[v.transport_]);
  }
  for (auto const r : routes) {
    auto const bf = tt.bitfields_[tt.route_traffic_days_[r]];
    auto const wide = bf | (bf << 1U);
    tt.route_traffic_days_[r] = bitfield_idx_t{
        static_cast<bitfield_idx_t::value_t>(tt.bitfields_.size())};
    tt.bitfields_.emplace_back(wide);
  }
  return routes.size();
}

// ---------------------------------------------------------------- retiming
struct retimer {
  retimer(timetable& tt, gtfs::frequency_draws const& fd) : tt_{tt}, fd_{fd} {
    first0_.reserve(fd.vehicles_.size());
    days0_.reserve(fd.vehicles_.size());
    for (auto const& v : fd.vehicles_) {
      utl::verify(to_idx(v.transport_) < tt.transport_first_dep_.size(),
                  "vehicle transport out of range");
      first0_.push_back(tt.transport_first_dep_[v.transport_]);
      days0_.push_back(tt.transport_traffic_days_[v.transport_]);
    }
    empty_ = bitfield_idx_t{
        static_cast<bitfield_idx_t::value_t>(tt.bitfields_.size())};
    tt.bitfields_.emplace_back(bitfield{});
  }

  // phase per entry (seconds). Returns the number of deactivated vehicles.
  std::size_t apply(std::span<std::int32_t const> phase, fault const f) {
    auto off = std::size_t{0U};
    for (auto const [i, v] : utl::enumerate(fd_.vehicles_)) {
      auto const& e = fd_.entries_[v.entry_];
      auto ph = phase[v.entry_];
      if (f == fault::kMinute) {
        ph = ph / 60 * 60;
      }
      auto const n =
          f == fault::kFloor
              ? floor_div(e.end_s_ - (e.start_s_ + ph), e.headway_s_) + 1
              : gtfs::r5_vehicle_count(e.start_s_, e.end_s_, e.headway_s_,
                                       ph);
      auto const k = static_cast<std::int32_t>(v.k_);
      auto const local = floor_div(e.start_s_ + ph + k * e.headway_s_, 60);
      auto const c = first0_[i].count() + (local - v.local_first_dep_min_);
      utl::verify(c >= 0 && c < 31 * 1440, "retimed first departure {}", c);
      tt_.transport_first_dep_[v.transport_] =
          delta{static_cast<std::uint16_t>(c)};
      if (k >= n) {
        tt_.transport_traffic_days_[v.transport_] = empty_;
        ++off;
      } else {
        tt_.transport_traffic_days_[v.transport_] = days0_[i];
      }
    }
    return off;
  }

  // whole-minute shift per entry of the stock expansion (marker mode)
  void shift_minutes(std::span<std::int32_t const> shift_min) {
    for (auto const [i, v] : utl::enumerate(fd_.vehicles_)) {
      auto const c = first0_[i].count() + shift_min[v.entry_];
      tt_.transport_first_dep_[v.transport_] =
          delta{static_cast<std::uint16_t>(c)};
    }
  }

  void restore() {
    for (auto const [i, v] : utl::enumerate(fd_.vehicles_)) {
      tt_.transport_first_dep_[v.transport_] = first0_[i];
      tt_.transport_traffic_days_[v.transport_] = days0_[i];
    }
  }

  timetable& tt_;
  gtfs::frequency_draws const& fd_;
  std::vector<delta> first0_;
  std::vector<bitfield_idx_t> days0_;
  bitfield_idx_t empty_;
};

// Event order a route needs (loader get_index): at every event, transports
// in route order are sorted in full time and modulo 1440, spread < 1440.
bool route_order_ok(timetable const& tt, route_idx_t const rt_idx) {
  auto const rt = tt.route_times_[rt_idx];
  auto const n_ev =
      static_cast<unsigned>(tt.route_location_seq_[rt_idx].size() * 2U - 2U);
  for (auto e = 0U; e != n_ev; ++e) {
    auto prev_full = std::numeric_limits<int>::min();
    auto prev_mod = -1;
    auto lo = std::numeric_limits<int>::max();
    auto hi = std::numeric_limits<int>::min();
    for (auto const t : rt.transports_) {
      auto const pattern =
          rt.n_patterns_ == 1U ? 0U : tt.transport_pattern_[t];
      auto const x =
          tt.transport_first_dep_[t].count() +
          tt.pattern_offsets_[rt.pattern_start_ + e * rt.n_patterns_ + pattern]
              .count();
      if (x < prev_full || x % 1440 < prev_mod) {
        return false;
      }
      prev_full = x;
      prev_mod = x % 1440;
      lo = std::min(lo, x);
      hi = std::max(hi, x);
    }
    if (hi - lo >= 1440) {
      return false;
    }
  }
  return true;
}

// ---------------------------------------------------------------- search
struct searcher {
  explicit searcher(timetable const& tt) : tt_{tt} {
    is_dest_ = bitvec{tt.n_locations()};
    lb_.assign(tt.n_locations(), 0U);
  }

  // Stock forward one_to_all from one stop (the body of
  // nigiri::routing::one_to_all with a reused state, as the MOTIS
  // accessibility search runs it). Fills arr (minutes after `start`,
  // kUnreached) for every location.
  void run(location_idx_t const from,
           unixtime_t const start,
           std::uint8_t const max_transfers,
           duration_t const max_travel,
           std::vector<std::int32_t>& arr) {
    auto const base = day_idx_t{std::chrono::duration_cast<date::days>(
                                    std::chrono::round<std::chrono::days>(
                                        start) -
                                    tt_.internal_interval().from_)
                                    .count()};
    auto q = r::query{};
    auto ra = r::raptor<direction::kForward, false, via_offset_t{0U},
                        r::search_mode::kOneToAll>{tt_,
                                                   nullptr,
                                                   state_,
                                                   is_dest_,
                                                   is_via_,
                                                   dist_to_dest_,
                                                   q.td_dest_,
                                                   lb_,
                                                   q.via_stops_,
                                                   base,
                                                   q.allowed_claszes_,
                                                   false,
                                                   false,
                                                   false,
                                                   false,
                                                   q.transfer_time_settings_,
                                                   q.prf_idx_};
    auto results = pareto_set<r::journey>{};
    ra.next_start_time();
    ra.add_start(from, start);
    auto worst = std::array<unixtime_t, r::kMaxTransfers + 2U>{};
    worst.fill(start + max_travel);
    ra.execute(start, max_transfers, worst, results);
    auto const d0 = ra.to_delta(start);
    auto const cap = ra.to_delta(start + max_travel);
    auto const n_rows = static_cast<unsigned>(max_transfers) + 2U;
    auto const& a = state_.one_to_all_arrivals_;
    arr.assign(tt_.n_locations(), kUnreached);
    for (auto l = 0U; l != tt_.n_locations(); ++l) {
      auto best = std::numeric_limits<delta_t>::max();
      for (auto k = 0U; k != n_rows; ++k) {
        best = std::min(best, a[k][l]);
      }
      if (best != kInvalidDelta<direction::kForward> && best <= cap) {
        arr[l] = best - d0;
      }
    }
  }

  timetable const& tt_;
  r::raptor_state state_;
  bitvec is_dest_;
  std::array<bitvec, r::kMaxVias> is_via_;
  std::vector<std::uint16_t> dist_to_dest_;
  std::vector<std::uint16_t> lb_;
};

std::unordered_map<std::string, location_idx_t> location_ids(
    timetable const& tt) {
  auto m = std::unordered_map<std::string, location_idx_t>{};
  for (auto l = 0U; l != tt.n_locations(); ++l) {
    m.emplace(std::string{tt.locations_.ids_[location_idx_t{l}].view()},
              location_idx_t{l});
  }
  return m;
}

// merge_dupes: Nigiri's default intra-source duplicate merge (finalize). It
// treats transports on the same stops whose event times differ by at most one
// minute per event as one, and empties the absorbed one's traffic days. At
// phase 0 that absorbs frequency vehicles that other phases separate, so
// draw-mode timetables are loaded without it (a production version would
// exclude frequency vehicles from the merge instead).
timetable load_gtfs(loader::dir const& d,
                    std::string const& tz,
                    date::sys_days const from,
                    unsigned const n_days,
                    gtfs::frequency_draws* fd,
                    bool const merge_dupes = true) {
  auto c = loader::loader_config{.adjust_footpaths_ = true};
  c.default_tz_ = tz;
  c.frequency_draws_ = fd;
  auto fin = loader::finalize_options{};
  fin.merge_dupes_intra_src_ = merge_dupes;
  return loader::load(
      std::vector<loader::dir_source>{
          loader::dir_source{.dir_ = d, .loader_config_ = c}},
      interval<date::sys_days>{from, from + date::days{n_days}}, fin);
}

// recorded vehicles whose traffic days are empty right after loading
std::size_t n_absorbed(timetable const& tt, gtfs::frequency_draws const& fd) {
  return static_cast<std::size_t>(std::count_if(
      begin(fd.vehicles_), end(fd.vehicles_),
      [&](gtfs::frequency_vehicle const& v) {
        return tt.bitfields_[tt.transport_traffic_days_[v.transport_]].none();
      }));
}

// ---------------------------------------------------------------- canonical
// Canonical text of a timetable's content, independent of the order in which
// the loader numbered routes and transports (tt.bin itself is not
// reproducible between two runs of one binary). One sorted line per
// location, footpath, transport and route. Covered: location ids,
// coordinates, parents, transfer times, profile-0 footpaths; per transport
// its trip ids, class, traffic days, first-departure offset, stop sequence
// with in/out flags and every event time; per route its stop sequence and
// member transports.
void canon_dump(timetable const& tt, std::string const& path) {
  auto lines = std::vector<std::string>{};
  auto const id = [&](location_idx_t const l) {
    return l == location_idx_t::invalid()
               ? std::string{"-"}
               : std::string{tt.locations_.ids_[l].view()};
  };
  for (auto li = 0U; li != tt.n_locations(); ++li) {
    auto const l = location_idx_t{li};
    auto const c = tt.locations_.coordinates_[l];
    lines.push_back(fmt::format("L|{}|{:.7f}|{:.7f}|{}|{}", id(l), c.lat_,
                                c.lng_, id(tt.locations_.parents_[l]),
                                static_cast<int>(
                                    tt.locations_.transfer_time_[l].count())));
    for (auto const& fp : tt.locations_.footpaths_out_[0][l]) {
      lines.push_back(fmt::format("F|{}|{}|{}", id(l), id(fp.target()),
                                  fp.duration().count()));
    }
  }
  auto const transport_key = [&](transport_idx_t const t) {
    auto trips = std::vector<std::string>{};
    for (auto const m : tt.transport_to_trip_section_[t]) {
      for (auto const trp : tt.merged_trips_[m]) {
        trips.emplace_back(tt.trip_id_strings_[trp].view());
      }
    }
    trips.erase(std::unique(begin(trips), end(trips)), end(trips));
    return fmt::format("{}@{}", fmt::join(trips, "+"),
                       tt.transport_first_dep_[t].count());
  };
  for (auto ti = 0U; ti != tt.transport_route_.size(); ++ti) {
    auto const t = transport_idx_t{ti};
    auto const r_idx = tt.transport_route_[t];
    auto const seq = tt.route_location_seq_[r_idx];
    auto days = std::string{};
    auto const& bf = tt.bitfields_[tt.transport_traffic_days_[t]];
    for (auto d = 0U; d != kMaxDays; ++d) {
      if (bf.test(d)) {
        days += fmt::format("{},", d);
      }
    }
    auto ev = std::string{};
    for (auto i = 0U; i != seq.size(); ++i) {
      auto const stp = stop{seq[i]};
      ev += fmt::format("{}:{}{}:", id(stp.location_idx()),
                        stp.in_allowed() ? 'i' : '-',
                        stp.out_allowed() ? 'o' : '-');
      if (i != 0U) {
        ev += fmt::format("a{}", tt.event_mam(t, static_cast<stop_idx_t>(i),
                                              event_type::kArr)
                                     .count());
      }
      if (i + 1U != seq.size()) {
        ev += fmt::format("d{}", tt.event_mam(t, static_cast<stop_idx_t>(i),
                                              event_type::kDep)
                                     .count());
      }
      ev += ";";
    }
    lines.push_back(fmt::format(
        "T|{}|{}|{}|{}|{}", transport_key(t),
        static_cast<int>(tt.route_clasz_[r_idx]),
        tt.transport_first_dep_offset_[t].value(), days, ev));
  }
  for (auto ri = 0U; ri != tt.n_routes(); ++ri) {
    auto const r_idx = route_idx_t{ri};
    auto members = std::vector<std::string>{};
    for (auto const t : tt.route_transport_ranges_[r_idx]) {
      members.push_back(transport_key(t));
    }
    std::sort(begin(members), end(members));
    auto seq = std::string{};
    for (auto const s : tt.route_location_seq_[r_idx]) {
      seq += id(stop{s}.location_idx()) + ",";
    }
    lines.push_back(fmt::format("R|{}|{}", seq, fmt::join(members, ",")));
  }
  std::sort(begin(lines), end(lines));
  auto out = std::ofstream{path};
  for (auto const& x : lines) {
    out << x << "\n";
  }
  std::cout << "CANON " << path << " lines=" << lines.size()
            << " locations=" << tt.n_locations()
            << " transports=" << tt.transport_route_.size()
            << " routes=" << tt.n_routes() << "\n";
}

// ---------------------------------------------------------------- fixture
constexpr auto kFixture = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
AG,Fixture,https://example.org,Etc/UTC

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
A,A,50.00,8.00
B,B,50.05,8.00
C,C,50.10,8.00
D,D,50.15,8.00
E,E,50.20,8.00
P,P,50.30,8.00
Q,Q,50.35,8.00

# calendar.txt
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S,1,1,1,1,1,1,1,20261001,20261031
T,0,1,0,0,0,0,0,20261006,20261006

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_type
F,AG,F,,3
G,AG,G,,3
H,AG,H,,3
X,AG,X,,3
K,AG,K,,3

# trips.txt
route_id,service_id,trip_id
F,S,F1
G,S,G1
H,S,H1
X,S,X1
K,T,K1

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence
F1,00:00:00,00:00:00,A,1
F1,00:07:30,00:07:30,B,2
F1,00:15:45,00:15:45,C,3
G1,00:00:00,00:00:00,A,1
G1,00:12:00,00:12:00,D,2
H1,00:00:00,00:00:00,B,1
H1,00:05:20,00:05:20,E,2
X1,08:30:00,08:30:00,A,1
X1,08:41:00,08:41:00,C,2
K1,00:00:00,00:00:00,P,1
K1,00:03:00,00:03:00,Q,2

# frequencies.txt
trip_id,start_time,end_time,headway_secs,exact_times
F1,08:00:00,09:00:00,1200,0
G1,10:00:00,10:01:00,90,0
H1,07:00:00,07:20:00,90,0
H1,07:30:00,08:30:00,1058,0
K1,23:35:00,24:05:00,600,0
)";

// The reference knows the fixture only from its constants above.
struct ref_entry {
  std::string_view trip_;
  int row_;
  std::int32_t start_s_, end_s_, h_s_;
  // stop -> minute offset of departure / arrival (Nigiri reads hh:mm)
  std::vector<std::pair<char, int>> dep_min_, arr_min_;
};

std::vector<ref_entry> const kRef = {
    {"F1", 0, 8 * 3600, 9 * 3600, 1200, {{'A', 0}, {'B', 7}}, {{'B', 7}, {'C', 15}}},
    {"G1", 0, 10 * 3600, 10 * 3600 + 60, 90, {{'A', 0}}, {{'D', 12}}},
    {"H1", 0, 7 * 3600, 7 * 3600 + 1200, 90, {{'B', 0}}, {{'E', 5}}},
    {"H1", 1, 7 * 3600 + 1800, 8 * 3600 + 1800, 1058, {{'B', 0}}, {{'E', 5}}},
    // Tuesday 6 October only; vehicles at 23:35, 23:45, 23:55, 24:05 (+phase),
    // 3 min to Q: the 23:55 vehicle lies wholly before midnight at phase 0 and
    // departs after midnight for phases >= 300 s
    {"K1", 0, 23 * 3600 + 2100, 24 * 3600 + 300, 600, {{'P', 0}}, {{'Q', 3}}}};
constexpr auto kTransferMin = 2;  // loader_config default_transfer_time_

// earliest arrival (minutes after midnight) at `to` riding entry e from `at`
// when ready at minute `ready` (board if the floored departure >= ready);
// kUnreached if none. R5 vehicle count with truncating division.
std::int32_t ref_ride(ref_entry const& e,
                      std::int32_t const phase,
                      char const at,
                      char const to,
                      std::int32_t const ready) {
  auto dep_off = -1, arr_off = -1;
  for (auto const& [s, m] : e.dep_min_) {
    if (s == at) dep_off = m;
  }
  for (auto const& [s, m] : e.arr_min_) {
    if (s == to) arr_off = m;
  }
  if (dep_off < 0 || arr_off < 0 || arr_off < dep_off) {
    return kUnreached;
  }
  auto const n = (e.end_s_ - (e.start_s_ + phase)) / e.h_s_ + 1;
  for (auto k = 0; k < n; ++k) {
    auto const first = floor_div(e.start_s_ + phase + k * e.h_s_, 60);
    if (first + dep_off >= ready) {
      return first + arr_off;
    }
  }
  return kUnreached;
}

std::int32_t ref_arrival(std::span<std::int32_t const> ph,  // by kRef index
                         char const from,
                         char const to,
                         std::int32_t const m) {
  auto best = kUnreached;
  auto const take = [&](std::int32_t const x) { best = std::min(best, x); };
  for (auto const [i, e] : utl::enumerate(kRef)) {
    take(ref_ride(e, ph[i], from, to, m));
  }
  if (from == 'A' && to == 'C' && m <= 8 * 60 + 30) {
    take(8 * 60 + 41);  // scheduled X1
  }
  if (from == 'A' && to == 'E') {  // F to B, transfer, H to E
    auto const at_b = ref_ride(kRef[0], ph[0], 'A', 'B', m);
    if (at_b != kUnreached) {
      for (auto i = 2U; i != 4U; ++i) {
        take(ref_ride(kRef[i], ph[i], 'B', 'E', at_b + kTransferMin));
      }
    }
  }
  return best == kUnreached ? kUnreached : best - m;
}

int run_fixture(fault const f) {
  auto const d = loader::mem_dir::read(kFixture);
  auto fd = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
  auto const from = date::sys_days{date::year{2026} / 10 / 5};
  auto fd_merged = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
  auto const tt_merged = load_gtfs(d, "Etc/UTC", from, 4U, &fd_merged, true);
  auto tt = load_gtfs(d, "Etc/UTC", from, 4U, &fd, false);
  std::cout << "FIXTURE_ABSORBED with_default_merge=" << n_absorbed(tt_merged, fd_merged)
            << " without=" << n_absorbed(tt, fd) << "\n";

  // entries in kRef order
  auto ref_to_entry = std::vector<std::uint32_t>{};
  for (auto const& e : kRef) {
    auto const it = std::find_if(
        begin(fd.entries_), end(fd.entries_),
        [&](gtfs::frequency_entry const& x) {
          return x.trip_id_ == e.trip_ && static_cast<int>(x.row_) == e.row_;
        });
    utl::verify(it != end(fd.entries_), "fixture entry missing");
    utl::verify(it->start_s_ == e.start_s_ && it->end_s_ == e.end_s_ &&
                    it->headway_s_ == e.h_s_,
                "fixture entry seconds differ from the reference constants");
    ref_to_entry.push_back(
        static_cast<std::uint32_t>(it - begin(fd.entries_)));
  }
  std::cout << "FIXTURE entries=" << fd.entries_.size()
            << " vehicles=" << fd.vehicles_.size()
            << " frequency_routes=" << fd.n_frequency_routes_
            << " straddle_routes=" << fd.n_straddle_routes_
            << " routes=" << tt.n_routes() << "\n";

  auto rt = retimer{tt, fd};
  if (f != fault::kRouteDays) {
    std::cout << "ROUTE_DAYS_WIDENED " << widen_route_days(tt, fd) << "\n";
  }
  auto s = searcher{tt};
  auto vehicle_of = std::map<transport_idx_t, std::pair<std::uint32_t, std::uint32_t>>{};
  auto fixture_routes = std::vector<route_idx_t>{};
  for (auto const& v : fd.vehicles_) {
    vehicle_of[v.transport_] = {v.entry_, v.k_};
    auto const r_idx = tt.transport_route_[v.transport_];
    if (std::find(begin(fixture_routes), end(fixture_routes), r_idx) ==
        end(fixture_routes)) {
      fixture_routes.push_back(r_idx);
    }
  }
  auto const dump_routes = [&](day_idx_t const day) {
    for (auto const r_idx : fixture_routes) {
      std::cout << "ROUTE " << r_idx << " order_ok=" << route_order_ok(tt, r_idx)
                << " active_on_day=" << tt.is_route_active(r_idx, day) << ":";
      for (auto const t : tt.route_transport_ranges_[r_idx]) {
        auto const it = vehicle_of.find(t);
        std::cout << " t" << t << "(e" << (it == end(vehicle_of) ? -1 : static_cast<int>(it->second.first))
                  << ",k" << (it == end(vehicle_of) ? -1 : static_cast<int>(it->second.second))
                  << ",dep" << tt.transport_first_dep_[t].count()
                  << ",bf" << tt.transport_traffic_days_[t]
                  << ",n" << tt.bitfields_[tt.transport_traffic_days_[t]].count()
                  << ",act" << tt.is_transport_active(t, day) << ")";
      }
      std::cout << "\n";
    }
  };
  auto n_order_bad = 0U;
  std::cout << "BITFIELDS n=" << tt.bitfields_.size() << " empty_idx=" << rt.empty_ << "\n";
  {
    auto const day_idx = day_idx_t{static_cast<day_idx_t::value_t>(
        (date::sys_days{date::year{2026} / 10 / 6} - tt.internal_interval_days().from_).count())};
    std::cout << "AT_LOAD\n";
    rt.restore();
    dump_routes(day_idx);
  }
  auto ids = location_ids(tt);
  auto const day = date::sys_days{date::year{2026} / 10 / 6};
  auto arr = std::vector<std::int32_t>{};
  auto phase = std::vector<std::int32_t>(fd.entries_.size(), 0);
  auto ref_ph = std::vector<std::int32_t>(kRef.size(), 0);

  struct case_t {
    char from_;
    std::int32_t minute_;
    std::vector<std::int32_t> ph_;  // reference phases (kRef order)
    std::vector<std::int32_t> route_ph_;  // what the router gets
    std::string tag_;
  };
  auto cases = std::vector<case_t>{};
  constexpr auto kDraws = 5U;
  constexpr auto kSeed = 20261206ULL;
  auto const add_sweep = [&](char const from, int const m0, int const m1) {
    for (auto m = m0; m <= m1; ++m) {
      for (auto dr = 0U; dr != kDraws; ++dr) {
        auto c = case_t{from, m, {}, {}, "sweep"};
        for (auto i = 0U; i != kRef.size(); ++i) {
          c.ph_.push_back(draw_phase(kSeed, static_cast<std::uint64_t>(from),
                                     static_cast<std::uint64_t>(m), dr, i,
                                     kRef[i].h_s_));
          // fault: the phase of the first minute reused for every minute
          c.route_ph_.push_back(
              f == fault::kReuse
                  ? draw_phase(kSeed, static_cast<std::uint64_t>(from),
                               static_cast<std::uint64_t>(m0), dr, i,
                               kRef[i].h_s_)
                  : c.ph_.back());
        }
        cases.push_back(std::move(c));
      }
    }
  };
  add_sweep('A', 7 * 60 + 50, 8 * 60 + 45);
  add_sweep('B', 6 * 60 + 58, 8 * 60 + 40);
  add_sweep('P', 23 * 60 + 20, 24 * 60 + 25);
  // explicit edges: F's first vehicle at 08:10:59 (sub-minute boundary);
  // the 60 s entry with a 90 s headway and an 80 s phase (one vehicle).
  for (auto const m : {8 * 60 + 10, 8 * 60 + 11}) {
    auto ph = std::vector<std::int32_t>{659, 0, 0, 0, 0};
    cases.push_back({'A', m, ph, ph, "boundary"});
  }
  for (auto const m : {9 * 60 + 59, 10 * 60, 10 * 60 + 1, 10 * 60 + 2}) {
    auto ph = std::vector<std::int32_t>{0, 80, 0, 0, 0};
    cases.push_back({'A', m, ph, ph, "short-entry"});
  }
  // the 23:55 vehicle with a 420 s phase departs at 00:02 on 7 October
  for (auto const m : {24 * 60, 24 * 60 + 1, 24 * 60 + 2, 24 * 60 + 3}) {
    auto ph = std::vector<std::int32_t>{0, 0, 0, 0, 420};
    cases.push_back({'P', m, ph, ph, "midnight"});
  }

  auto n_checked = 0U, n_mismatch = 0U;
  auto per_tag = std::map<std::string, std::pair<unsigned, unsigned>>{};
  auto n_reached = 0U;
  for (auto const& c : cases) {
    for (auto i = 0U; i != kRef.size(); ++i) {
      phase[ref_to_entry[i]] = c.route_ph_[i];
    }
    rt.apply(phase, f);
    for (auto const r_idx : fixture_routes) {
      n_order_bad += route_order_ok(tt, r_idx) ? 0U : 1U;
    }
    s.run(ids.at(std::string{c.from_}),
          unixtime_t{std::chrono::duration_cast<i32_minutes>(
              day.time_since_epoch())} +
              i32_minutes{c.minute_},
          6U, duration_t{240}, arr);
    for (auto const to : {'A', 'B', 'C', 'D', 'E', 'P', 'Q'}) {
      if (to == c.from_) {
        continue;
      }
      auto const got = arr[to_idx(ids.at(std::string{to}))];
      auto const want = ref_arrival(c.ph_, c.from_, to, c.minute_);
      ++n_checked;
      ++per_tag[c.tag_].first;
      n_reached += want != kUnreached ? 1U : 0U;
      if (got != want) {
        ++n_mismatch;
        ++per_tag[c.tag_].second;
        if (n_mismatch == 1U) {
          auto const day_idx = day_idx_t{static_cast<day_idx_t::value_t>(
              (day - tt.internal_interval_days().from_).count())};
          dump_routes(day_idx);
        }
        if (n_mismatch <= 12U) {
          std::cout << "MISMATCH tag=" << c.tag_ << " from=" << c.from_
                    << " to=" << to << " minute=" << c.minute_
                    << " phases=" << c.ph_[0] << "," << c.ph_[1] << ","
                    << c.ph_[2] << "," << c.ph_[3] << " got=" << got
                    << " want=" << want << "\n";
        }
      }
    }
  }
  rt.restore();
  for (auto const& [tag, v] : per_tag) {
    std::cout << "FIXTURE_TAG " << tag << " checked=" << v.first
              << " mismatches=" << v.second << "\n";
  }
  std::cout << "FIXTURE_RESULT fault="
            << (f == fault::kNone     ? "none"
                : f == fault::kReuse  ? "reuse"
                : f == fault::kMinute ? "minute"
            : f == fault::kFloor  ? "floor"
                                  : "routedays")
            << " cases=" << cases.size() << " checked=" << n_checked
            << " reached_in_reference=" << n_reached
            << " mismatches=" << n_mismatch
            << " route_order_violations=" << n_order_bad << "\n";
  return n_mismatch == 0U && n_order_bad == 0U ? 0 : 1;
}

// ---------------------------------------------------------------- feed
struct args_t {
  std::string gtfs_, tz_, out_;
  date::sys_days from_{};
  unsigned days_{4U};
  unixtime_t start_{};
  unsigned origins_{20U}, minutes_{10U}, draws_{5U}, retime_checks_{20U};
  std::uint64_t seed_{1U};
};

double ms_since(clk::time_point const t) {
  return std::chrono::duration<double, std::milli>(clk::now() - t).count();
}

int run_feed(args_t const& a) {
  auto const d = loader::make_dir(a.gtfs_);
  auto const t0 = clk::now();
  auto tt_off = load_gtfs(*d, a.tz_, a.from_, a.days_, nullptr);
  auto const load_off_ms = ms_since(t0);
  auto fd_mark = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kMarker};
  auto const t1 = clk::now();
  auto tt_mark = load_gtfs(*d, a.tz_, a.from_, a.days_, &fd_mark);
  auto const load_mark_ms = ms_since(t1);
  auto fd_draw = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
  auto const t2 = clk::now();
  auto tt_draw = load_gtfs(*d, a.tz_, a.from_, a.days_, &fd_draw, false);
  auto const load_draw_ms = ms_since(t2);
  {
    auto fd_dm = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
    auto const tt_dm = load_gtfs(*d, a.tz_, a.from_, a.days_, &fd_dm, true);
    std::cout << "ABSORBED_AT_LOAD stock_marker=" << n_absorbed(tt_mark, fd_mark)
              << " of " << fd_mark.vehicles_.size()
              << " draws_with_default_merge=" << n_absorbed(tt_dm, fd_dm) << " of "
              << fd_dm.vehicles_.size()
              << " draws_without_merge=" << n_absorbed(tt_draw, fd_draw) << "\n";
  }

  tt_off.write(a.out_ + "/tt-off.bin");
  tt_mark.write(a.out_ + "/tt-marker.bin");
  tt_draw.write(a.out_ + "/tt-draws.bin");
  canon_dump(tt_off, a.out_ + "/canon-off.txt");
  canon_dump(tt_mark, a.out_ + "/canon-marker.txt");

  auto const sum = [](auto const& v, auto f) {
    return std::accumulate(begin(v), end(v), std::uint64_t{0U},
                           [&](std::uint64_t acc, auto const& x) {
                             return acc + f(x);
                           });
  };
  auto n_with_vehicles = [](gtfs::frequency_draws const& fd) {
    auto has = std::vector<bool>(fd.entries_.size(), false);
    for (auto const& v : fd.vehicles_) {
      has[v.entry_] = true;
    }
    return std::count(begin(has), end(has), true);
  };
  auto const n_non_minute = std::count_if(
      begin(fd_draw.entries_), end(fd_draw.entries_),
      [](gtfs::frequency_entry const& e) { return e.headway_s_ % 60 != 0; });
  auto const n_exact = std::count_if(
      begin(fd_draw.entries_), end(fd_draw.entries_),
      [](gtfs::frequency_entry const& e) { return e.exact_times_; });
  std::cout << "LOAD_MS off=" << load_off_ms << " marker=" << load_mark_ms
            << " draws=" << load_draw_ms << "\n";
  std::cout << "TT off: routes=" << tt_off.n_routes()
            << " transports=" << tt_off.transport_route_.size()
            << " locations=" << tt_off.n_locations() << "\n";
  std::cout << "TT marker: routes=" << tt_mark.n_routes()
            << " transports=" << tt_mark.transport_route_.size() << "\n";
  std::cout << "TT draws: routes=" << tt_draw.n_routes()
            << " transports=" << tt_draw.transport_route_.size()
            << " frequency_routes=" << fd_draw.n_frequency_routes_
            << " straddle_routes=" << fd_draw.n_straddle_routes_ << "\n";
  std::cout << "ENTRIES n=" << fd_draw.entries_.size()
            << " non_minute_headway=" << n_non_minute
            << " exact_times=" << n_exact
            << " unrecorded_block_trips=" << fd_draw.n_unrecorded_trips_
            << " sum_vehicles_stock=" << sum(fd_draw.entries_, [](auto& e) {
                 return e.n_stock_;
               })
            << " sum_vehicles_r5_phase0=" << sum(fd_draw.entries_, [](auto& e) {
                 return e.n_r5_phase0_;
               })
            << " entries_r5_ne_stock="
            << std::count_if(begin(fd_draw.entries_), end(fd_draw.entries_),
                             [](gtfs::frequency_entry const& e) {
                               return e.n_r5_phase0_ != e.n_stock_;
                             })
            << "\n";
  std::cout << "VEHICLES marker=" << fd_mark.vehicles_.size()
            << " (entries with vehicles " << n_with_vehicles(fd_mark)
            << ") draws=" << fd_draw.vehicles_.size()
            << " (entries with vehicles " << n_with_vehicles(fd_draw)
            << ")\n";

  // Routes holding marked vehicles in the stock grouping, and how many hold
  // more than one entry or also other transports.
  {
    auto entries_of = std::map<route_idx_t, std::vector<std::uint32_t>>{};
    auto marked = std::vector<bool>(tt_mark.transport_route_.size(), false);
    for (auto const& v : fd_mark.vehicles_) {
      entries_of[tt_mark.transport_route_[v.transport_]].push_back(v.entry_);
      marked[to_idx(v.transport_)] = true;
    }
    auto n_multi_entry = 0U, n_mixed = 0U;
    for (auto& [rt_idx, es] : entries_of) {
      std::sort(begin(es), end(es));
      es.erase(std::unique(begin(es), end(es)), end(es));
      n_multi_entry += es.size() > 1U ? 1U : 0U;
      auto const tr = tt_mark.route_transport_ranges_[rt_idx];
      n_mixed += std::any_of(tr.begin(), tr.end(),
                             [&](transport_idx_t const t) {
                               return !marked[to_idx(t)];
                             })
                     ? 1U
                     : 0U;
    }
    std::cout << "STOCK_ROUTES with_frequency_vehicles=" << entries_of.size()
              << " multi_entry=" << n_multi_entry
              << " mixed_with_unmarked=" << n_mixed << "\n";

    // In-place retiming of the stock timetable by a random whole-minute
    // phase per entry: how many of those routes lose their event order?
    auto rt = retimer{tt_mark, fd_mark};
    auto rng = std::mt19937_64{a.seed_};
    auto shift = std::vector<std::int32_t>(fd_mark.entries_.size(), 0);
    rt.shift_minutes(shift);  // zero shift: the baseline must be 0
    auto bad_zero = 0U;
    for (auto const& [rt_idx, _] : entries_of) {
      bad_zero += route_order_ok(tt_mark, rt_idx) ? 0U : 1U;
    }
    std::cout << "STOCK_RETIME_ZERO_SHIFT bad_routes=" << bad_zero << "\n";
    auto bad_total = 0U, bad_max = 0U;
    for (auto i = 0U; i != a.retime_checks_; ++i) {
      for (auto const [ei, e] : utl::enumerate(fd_mark.entries_)) {
        auto const h_min = std::max(1, (e.headway_s_ + 30) / 60);
        shift[ei] = static_cast<std::int32_t>(rng() % static_cast<unsigned>(h_min));
      }
      rt.shift_minutes(shift);
      auto bad = 0U;
      for (auto const& [rt_idx, _] : entries_of) {
        bad += route_order_ok(tt_mark, rt_idx) ? 0U : 1U;
      }
      bad_total += bad;
      bad_max = std::max(bad_max, bad);
    }
    rt.restore();
    std::cout << "STOCK_RETIME draws=" << a.retime_checks_
              << " routes_checked=" << entries_of.size()
              << " mean_bad_routes=" << (static_cast<double>(bad_total) / std::max(1U, a.retime_checks_))
              << " max_bad_routes=" << bad_max << "\n";
  }

  // Draws timetable: retime with second phases, check every frequency
  // route's event order (expected 0 by construction).
  auto rt = retimer{tt_draw, fd_draw};
  std::cout << "ROUTE_DAYS_WIDENED " << widen_route_days(tt_draw, fd_draw) << "\n";
  auto freq_routes = std::vector<route_idx_t>{};
  {
    auto seen = std::vector<bool>(tt_draw.n_routes(), false);
    for (auto const& v : fd_draw.vehicles_) {
      auto const r_idx = tt_draw.transport_route_[v.transport_];
      if (!seen[to_idx(r_idx)]) {
        seen[to_idx(r_idx)] = true;
        freq_routes.push_back(r_idx);
      }
    }
    auto phase = std::vector<std::int32_t>(fd_draw.entries_.size(), 0);
    auto bad_total = 0U;
    auto off_total = std::size_t{0U};
    for (auto i = 0U; i != a.retime_checks_; ++i) {
      for (auto const [ei, e] : utl::enumerate(fd_draw.entries_)) {
        phase[ei] = draw_phase(a.seed_, 0xFFFF, i, 0, ei, e.headway_s_);
      }
      off_total += rt.apply(phase, fault::kNone);
      for (auto const r_idx : freq_routes) {
        bad_total += route_order_ok(tt_draw, r_idx) ? 0U : 1U;
      }
    }
    rt.restore();
    std::cout << "DRAWS_RETIME draws=" << a.retime_checks_
              << " frequency_routes_checked=" << freq_routes.size()
              << " bad_route_checks=" << bad_total
              << " mean_deactivated_vehicles="
              << static_cast<double>(off_total) / std::max(1U, a.retime_checks_)
              << "\n";
  }

  // Timing and sensitivity: origins among stops of frequency routes.
  auto ids_off = location_ids(tt_off);
  auto candidates = std::vector<location_idx_t>{};
  {
    auto on_freq = std::vector<bool>(tt_draw.n_locations(), false);
    for (auto const r_idx : freq_routes) {
      for (auto const s : tt_draw.route_location_seq_[r_idx]) {
        on_freq[to_idx(stop{s}.location_idx())] = true;
      }
    }
    for (auto l = 0U; l != tt_draw.n_locations(); ++l) {
      if (on_freq[l] &&
          ids_off.contains(
              std::string{tt_draw.locations_.ids_[location_idx_t{l}].view()})) {
        candidates.push_back(location_idx_t{l});
      }
    }
  }
  auto rng = std::mt19937_64{a.seed_};
  std::shuffle(begin(candidates), end(candidates), rng);
  candidates.resize(std::min<std::size_t>(candidates.size(), a.origins_));

  auto s_off = searcher{tt_off};
  auto s_draw = searcher{tt_draw};
  auto arr = std::vector<std::int32_t>{};
  auto phase = std::vector<std::int32_t>(fd_draw.entries_.size(), 0);
  auto ms_off = 0.0, ms_phase = 0.0, ms_retime = 0.0, ms_search = 0.0;
  auto ms_draw0 = 0.0;  // draws timetable at phase 0 (route split, no retiming)
  auto n_off = 0U, n_iter = 0U;
  // sensitivity: per (origin, minute) stops reached in every draw whose
  // arrival differs between draws; mean travel time over common stops
  auto n_stop_cells = std::uint64_t{0U}, n_varying = std::uint64_t{0U};
  auto sum_tt_off = 0.0, sum_tt_draw = 0.0;
  auto n_tt = std::uint64_t{0U};
  auto per_draw = std::vector<std::vector<std::int32_t>>(a.draws_);
  for (auto const [oi, o] : utl::enumerate(candidates)) {
    auto const o_off =
        ids_off.at(std::string{tt_draw.locations_.ids_[o].view()});
    for (auto m = 0U; m != a.minutes_; ++m) {
      auto const start = a.start_ + i32_minutes{static_cast<std::int32_t>(m)};
      auto const tq = clk::now();
      s_off.run(o_off, start, 6U, duration_t{120}, arr);
      ms_off += ms_since(tq);
      ++n_off;
      auto const off_arr = arr;
      for (auto dr = 0U; dr != a.draws_; ++dr) {
        auto const tp = clk::now();
        for (auto const [ei, e] : utl::enumerate(fd_draw.entries_)) {
          phase[ei] = draw_phase(a.seed_, oi, m, dr, ei, e.headway_s_);
        }
        ms_phase += ms_since(tp);
        auto const tr = clk::now();
        rt.apply(phase, fault::kNone);
        ms_retime += ms_since(tr);
        auto const ts = clk::now();
        s_draw.run(o, start, 6U, duration_t{120}, per_draw[dr]);
        ms_search += ms_since(ts);
        ++n_iter;
      }
      rt.restore();
      auto const t0d = clk::now();
      s_draw.run(o, start, 6U, duration_t{120}, arr);
      ms_draw0 += ms_since(t0d);
      // compare by stop id: the two timetables index locations alike only
      // if the loader registered them in the same order (checked here)
      for (auto l = 0U; l != tt_draw.n_locations(); ++l) {
        auto all = true, varies = false;
        auto mean = 0.0;
        for (auto dr = 0U; dr != a.draws_; ++dr) {
          auto const x = per_draw[dr][l];
          all &= x != kUnreached;
          varies |= x != per_draw[0][l];
          mean += x;
        }
        if (!all) {
          continue;
        }
        ++n_stop_cells;
        n_varying += varies ? 1U : 0U;
        auto const lo = tt_draw.locations_.ids_[location_idx_t{l}].view();
        auto const it = ids_off.find(std::string{lo});
        if (it != end(ids_off) && off_arr[to_idx(it->second)] != kUnreached) {
          sum_tt_off += off_arr[to_idx(it->second)];
          sum_tt_draw += mean / a.draws_;
          ++n_tt;
        }
      }
    }
  }
  rt.restore();
  std::cout << "TIMING origins=" << candidates.size() << " minutes=" << a.minutes_
            << " draws=" << a.draws_ << " stock_searches=" << n_off
            << " stock_ms_per_search=" << ms_off / std::max(1U, n_off)
            << " draw_iterations=" << n_iter
            << " phase_ms_per_iter=" << ms_phase / std::max(1U, n_iter)
            << " retime_ms_per_iter=" << ms_retime / std::max(1U, n_iter)
            << " search_ms_per_iter=" << ms_search / std::max(1U, n_iter)
            << " draws_tt_phase0_ms_per_search=" << ms_draw0 / std::max(1U, n_off)
            << "\n";
  std::cout << "SENSITIVITY stop_cells_reached_all_draws=" << n_stop_cells
            << " varying_between_draws=" << n_varying << " ("
            << (n_stop_cells == 0U ? 0.0
                                   : 100.0 * static_cast<double>(n_varying) /
                                         static_cast<double>(n_stop_cells))
            << " %) mean_tt_min_stock=" << (n_tt == 0U ? 0.0 : sum_tt_off / n_tt)
            << " mean_tt_min_draws=" << (n_tt == 0U ? 0.0 : sum_tt_draw / n_tt)
            << " paired_cells=" << n_tt << "\n";
  return 0;
}

}  // namespace

int main(int ac, char** av) {
  auto const progress_tracker = utl::activate_progress_tracker("freq-spike");
  auto const silencer = utl::global_progress_bars{true};
  auto const args = std::vector<std::string>(av + 1, av + ac);
  auto const get = [&](std::string_view const k) -> std::optional<std::string> {
    for (auto i = 0U; i + 1U < args.size(); ++i) {
      if (args[i] == k) {
        return args[i + 1U];
      }
    }
    return std::nullopt;
  };
  if (args.empty()) {
    std::cerr << "usage: nigiri-freq-spike fixture|feed ...\n";
    return 2;
  }
  try {
    if (args[0] == "fixture") {
      return run_fixture(parse_fault(get("--fault").value_or("none")));
    }
    if (args[0] == "canon") {
      auto const tt = timetable::read(get("--tt").value());
      canon_dump(*tt, get("--out").value());
      return 0;
    }
    if (args[0] == "feed") {
      auto a = args_t{};
      a.gtfs_ = get("--gtfs").value();
      a.tz_ = get("--tz").value();
      a.out_ = get("--out").value();
      auto in = std::stringstream{get("--from").value()};
      in >> date::parse("%F", a.from_);
      a.days_ = static_cast<unsigned>(std::stoul(get("--days").value_or("4")));
      auto start = date::sys_time<std::chrono::minutes>{};
      auto in2 = std::stringstream{get("--start").value()};
      in2 >> date::parse("%FT%R", start);
      utl::verify(!in.fail() && !in2.fail(), "bad --from or --start");
      a.start_ = unixtime_t{std::chrono::duration_cast<i32_minutes>(
          start.time_since_epoch())};
      a.origins_ = static_cast<unsigned>(std::stoul(get("--origins").value_or("20")));
      a.minutes_ = static_cast<unsigned>(std::stoul(get("--minutes").value_or("10")));
      a.draws_ = static_cast<unsigned>(std::stoul(get("--draws").value_or("5")));
      a.seed_ = std::stoull(get("--seed").value_or("1"));
      return run_feed(a);
    }
  } catch (std::exception const& e) {
    std::cerr << "ERROR " << e.what() << "\n";
    return 3;
  }
  std::cerr << "unknown mode\n";
  return 2;
}
