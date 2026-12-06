// Spike for per-iteration frequency phases (R5-style Monte Carlo draws).
//
//   nigiri-freq-spike fixture [--fault none|reuse|minute|floor|routedays|
//                                       nodisable|s1groups|envelope|s1times]
//     Synthetic GTFS (UTC, imported from Monday and from Wednesday; and
//     Europe/Berlin across the end of summer time) with frequency entries:
//     whole-minute and sub-minute headways, a short entry, two chained lines,
//     a scheduled alternative, a first-stop dwell, vehicles that a phase moves
//     across midnight. For every (departure minute, draw) an injected phase
//     per entry (independent generator) retimes the timetable at second
//     resolution, stock one_to_all runs with predecessors, and every arrival
//     and the vehicle of the last ride are compared with an integer reference
//     built from the fixture constants. Exit 0 only if all match and every
//     route keeps its event order. A fault must make the check fail.
//   nigiri-freq-spike refusal
//     Draw mode must refuse frequency trips in block_id groups and with
//     stay-seated transfers (marker mode loads them; a plain feed loads),
//     with the intended reason and trip id; controls must load.
//   nigiri-freq-spike stream [--fault reuse]
//     Random-stream gate: known answers, forced rejection, minute
//     sensitivity, sharding invariance.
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
#include <tuple>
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

#include "nigiri/loader/assistance.h"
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

// FNV-1a 64 of a stable string key (origin id, "source/trip_id#row").
std::uint64_t key_of(std::string_view const s) {
  auto h = 14695981039346656037ULL;
  for (auto const c : s) {
    h = (h ^ static_cast<std::uint8_t>(c)) * 1099511628211ULL;
  }
  return h;
}

// Counter-based phase, keyed by stable keys (origin id, source-scoped feed
// entry) and the absolute departure minute, so that a phase does not depend on
// thread count, origin order, batching or sharding, and any (origin, minute,
// draw, entry) can be recomputed alone.
std::uint64_t phase_key(std::uint64_t const seed,
                        std::uint64_t const origin_key,
                        std::int64_t const unix_minute,
                        std::uint64_t const draw,
                        std::uint64_t const entry_key) {
  auto h = splitmix(seed);
  h = splitmix(h ^ origin_key);
  h = splitmix(h ^ static_cast<std::uint64_t>(unix_minute));
  h = splitmix(h ^ (draw + 0x200000000ULL));
  return splitmix(h ^ entry_key);
}

// Uniform in [0, n) without modulo bias: values below 2^64 mod n are
// rejected and replaced by splitmix(value).
std::uint64_t bounded(std::uint64_t h, std::uint64_t const n,
                      unsigned* rejections = nullptr) {
  auto const threshold = (0ULL - n) % n;  // 2^64 mod n
  while (h < threshold) {
    h = splitmix(h);
    if (rejections != nullptr) {
      ++*rejections;
    }
  }
  return h % n;
}

std::int32_t draw_phase(std::uint64_t const seed,
                        std::uint64_t const origin_key,
                        std::int64_t const unix_minute,
                        std::uint64_t const draw,
                        std::uint64_t const entry_key,
                        std::int32_t const headway_s) {
  return static_cast<std::int32_t>(
      bounded(phase_key(seed, origin_key, unix_minute, draw, entry_key),
              static_cast<std::uint64_t>(headway_s)));
}

std::uint64_t entry_key(gtfs::frequency_entry const& e) {
  return key_of(fmt::format("{}/{}#{}", e.src_, e.trip_id_, e.row_));
}

// Planted faults (routing side or loader switch); each must fail the fixture.
enum class fault {
  kNone,
  kReuse,  // the phase of the first minute reused for every minute
  kMinute,  // phases rounded down to whole minutes
  kFloor,  // floor instead of truncation in R5's vehicle count
  kRouteDays,  // route traffic days left at their phase-0 value
  kNoDisable,  // the vehicle beyond R5's count is not switched off
  kS1Groups,  // loader groups vehicles by minute bounds (first spike)
  kEnvelope,  // loader selects import days by phase-0 times only
  kS1Times,  // event minutes floor(first) + floor(offset) instead of exact
  kLocalDays  // loader selects import days by local service-day dates
};

fault parse_fault(std::string_view const s) {
  if (s == "none") return fault::kNone;
  if (s == "reuse") return fault::kReuse;
  if (s == "minute") return fault::kMinute;
  if (s == "floor") return fault::kFloor;
  if (s == "routedays") return fault::kRouteDays;
  if (s == "nodisable") return fault::kNoDisable;
  if (s == "s1groups") return fault::kS1Groups;
  if (s == "envelope") return fault::kEnvelope;
  if (s == "s1times") return fault::kS1Times;
  if (s == "localdays") return fault::kLocalDays;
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
// Draw mode, second-resolution rule (S2): a vehicle's first ARRIVAL at the
// first stop is A = start + phase + k * headway (R5's base); every event
// minute is floor((A + offset_s) / 60) with the template's exact second
// offsets from the first arrival (event 0 = first departure = dwell). Per
// frequency route the loader's single pattern is replaced by 60 patterns,
// one per residue r = A mod 60: p_r[e] = floor((r + o_e)/60) -
// floor((r + o_0)/60); per iteration a vehicle gets first departure
// floor((A + o_0)/60) and pattern A mod 60. (Spike: the driver rewrites its
// own timetable; production keeps the patterns in the loader and overlays
// first departure, pattern and traffic days per search.)
struct retimer {
  retimer(timetable& tt, gtfs::frequency_draws const& fd, bool const draws)
      : tt_{tt}, fd_{fd}, draws_{draws} {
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
    if (!draws_) {
      return;
    }
    // one 60-pattern block per entry, shared by the entry's routes
    auto block_of = std::unordered_map<std::uint32_t, std::uint32_t>{};
    auto route_done = std::set<route_idx_t>{};
    for (auto const& v : fd.vehicles_) {
      auto const r_idx = tt.transport_route_[v.transport_];
      if (!route_done.insert(r_idx).second) {
        continue;
      }
      auto const& e = fd.entries_[v.entry_];
      auto const n_ev = static_cast<unsigned>(
          tt.route_location_seq_[r_idx].size() * 2U - 2U);
      utl::verify(e.offsets_s_.size() == n_ev,
                  "entry {} has {} second offsets, route {} events",
                  e.trip_id_, e.offsets_s_.size(), n_ev);
      auto it = block_of.find(v.entry_);
      if (it == end(block_of)) {
        auto const start =
            static_cast<std::uint32_t>(tt.pattern_offsets_.size());
        for (auto ev = 0U; ev != n_ev; ++ev) {
          for (auto res = 0; res != 60; ++res) {
            auto const p = (res + e.offsets_s_[ev]) / 60 -
                           (res + e.offsets_s_[0]) / 60;
            utl::verify(p >= 0, "negative pattern offset");
            tt.pattern_offsets_.push_back(
                delta{static_cast<std::uint16_t>(p)});
          }
        }
        it = block_of.emplace(v.entry_, start).first;
      }
      auto& rt = tt.route_times_[r_idx];
      rt.pattern_start_ = it->second;
      rt.n_patterns_ = 60U;
    }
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
      auto const a = e.start_s_ + ph + k * e.headway_s_;  // first arrival
      auto first = floor_div(a + e.offsets_s_[0], 60);
      auto pattern = static_cast<std::uint16_t>(a % 60);
      if (f == fault::kS1Times) {  // floor(A/60) + floor(o/60)
        first = floor_div(a, 60) + e.offsets_s_[0] / 60;
        pattern = 0U;
      }
      auto const c = first0_[i].count() + (first - v.local_first_dep_min_);
      utl::verify(c >= 0 && c < 31 * 1440, "retimed first departure {}", c);
      tt_.transport_first_dep_[v.transport_] =
          delta{static_cast<std::uint16_t>(c)};
      tt_.transport_pattern_[v.transport_] = pattern;
      if (k >= n && f != fault::kNoDisable) {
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

  // marker mode: the loaded times; draw mode: phase 0 under S2
  void restore() {
    if (draws_) {
      auto const zero = std::vector<std::int32_t>(fd_.entries_.size(), 0);
      apply(zero, fault::kNone);
      return;
    }
    for (auto const [i, v] : utl::enumerate(fd_.vehicles_)) {
      tt_.transport_first_dep_[v.transport_] = first0_[i];
      tt_.transport_traffic_days_[v.transport_] = days0_[i];
    }
  }

  timetable& tt_;
  gtfs::frequency_draws const& fd_;
  bool draws_;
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
  // kUnreached) for every location. Preds: also record predecessors, so that
  // ride_of() names the transport of the last ride to a location.
  template <bool Preds = false>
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
                        r::search_mode::kOneToAll, Preds>{
        tt_,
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
    n_rows_ = static_cast<unsigned>(max_transfers) + 2U;
    auto const& a = state_.one_to_all_arrivals_;
    arr.assign(tt_.n_locations(), kUnreached);
    for (auto l = 0U; l != tt_.n_locations(); ++l) {
      auto best = std::numeric_limits<delta_t>::max();
      for (auto k = 0U; k != n_rows_; ++k) {
        best = std::min(best, a[k][l]);
      }
      if (best != kInvalidDelta<direction::kForward> && best <= cap) {
        arr[l] = best - d0;
      }
    }
  }

  // After run<true>: the transport of the last ride of the best arrival at l
  // (invalid if l is reached by walking only or not at all).
  transport_idx_t ride_of(location_idx_t const l) const {
    auto const& a = state_.one_to_all_arrivals_;
    auto best = std::numeric_limits<delta_t>::max();
    auto kb = 0U;
    for (auto k = 0U; k != n_rows_; ++k) {
      if (a[k][to_idx(l)] < best) {
        best = a[k][to_idx(l)];
        kb = k;
      }
    }
    if (best == kInvalidDelta<direction::kForward> || kb == 0U) {
      return transport_idx_t::invalid();
    }
    auto const& p = state_.one_to_all_preds_;
    auto const& arrival = p.arrival_[kb][to_idx(l)];
    if (arrival.by_walk_) {
      return transport_idx_t::invalid();
    }
    return p.ride_[arrival.round_][to_idx(arrival.src_)].t_;
  }

  timetable const& tt_;
  r::raptor_state state_;
  bitvec is_dest_;
  std::array<bitvec, r::kMaxVias> is_via_;
  std::vector<std::uint16_t> dist_to_dest_;
  std::vector<std::uint16_t> lb_;
  unsigned n_rows_{0U};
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
                    bool const merge_dupes = true,
                    loader::assistance_times* assistance = nullptr) {
  auto c = loader::loader_config{.adjust_footpaths_ = true};
  c.default_tz_ = tz;
  c.frequency_draws_ = fd;
  auto fin = loader::finalize_options{};
  fin.merge_dupes_intra_src_ = merge_dupes;
  return loader::load(
      std::vector<loader::dir_source>{
          loader::dir_source{.dir_ = d, .loader_config_ = c}},
      interval<date::sys_days>{from, from + date::days{n_days}}, fin,
      assistance);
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
std::string stop_bits(stop const s) {
  return fmt::format("{}{}{}{}", s.in_allowed() ? 'i' : '-',
                     s.out_allowed() ? 'o' : '-',
                     s.in_allowed_wheelchair() ? 'I' : '-',
                     s.out_allowed_wheelchair() ? 'O' : '-');
}

// Canonical text of a timetable's content, independent of the order in which
// the loader numbered routes and transports (tt.bin itself is not
// reproducible between two runs of one binary). One sorted line per
// location, footpath, transport and route. Covered: location ids with their
// source, coordinates, type, parent, transfer time; footpaths out and in of
// every profile; per transport its trip ids with their source, class,
// traffic days, first-departure offset, full stop values (in/out and
// wheelchair in/out bits) and every event time; per route its full stop
// values, class, route flags (both bits per flag), traffic days and member
// transports. Not covered: names, headsigns, shapes, attributes, providers,
// fares, flex, booking rules, per-section route flags, lower-bound graphs.
void canon_dump(timetable const& tt, std::string const& path) {
  auto lines = std::vector<std::string>{};
  // source-scoped location ids (feeds may reuse stop ids)
  auto const id = [&](location_idx_t const l) {
    if (l == location_idx_t::invalid()) {
      return std::string{"-"};
    }
    auto const src = to_idx(l) < tt.locations_.src_.size()
                         ? static_cast<int>(to_idx(tt.locations_.src_[l]))
                         : -1;
    return fmt::format("{}:{}", src, tt.locations_.ids_[l].view());
  };
  for (auto li = 0U; li != tt.n_locations(); ++li) {
    auto const l = location_idx_t{li};
    auto const c = tt.locations_.coordinates_[l];
    auto const& L = tt.locations_;
    lines.push_back(fmt::format(
        "L|{}|{}|{:.7f}|{:.7f}|{}|{}|{}", id(l),
        li < L.src_.size() ? static_cast<int>(to_idx(L.src_[l])) : -1, c.lat_,
        c.lng_, li < L.types_.size() ? static_cast<int>(L.types_[l]) : -1,
        li < L.parents_.size() ? id(L.parents_[l]) : std::string{"?"},
        li < L.transfer_time_.size()
            ? static_cast<int>(L.transfer_time_[l].count())
            : -1));
    for (auto prf = 0U; prf != kNProfiles; ++prf) {
      // profiles without footpaths have empty tables
      if (li < tt.locations_.footpaths_out_[prf].size()) {
        for (auto const& fp : tt.locations_.footpaths_out_[prf][l]) {
          lines.push_back(fmt::format("F|{}|out|{}|{}|{}", prf, id(l),
                                      id(fp.target()), fp.duration().count()));
        }
      }
      if (li < tt.locations_.footpaths_in_[prf].size()) {
        for (auto const& fp : tt.locations_.footpaths_in_[prf][l]) {
          lines.push_back(fmt::format("F|{}|in|{}|{}|{}", prf, id(l),
                                      id(fp.target()), fp.duration().count()));
        }
      }
    }
  }
  auto const transport_key = [&](transport_idx_t const t) {
    auto trips = std::vector<std::string>{};
    for (auto const m : tt.transport_to_trip_section_[t]) {
      for (auto const trp : tt.merged_trips_[m]) {
        trips.emplace_back(fmt::format(
            "{}:{}",
            to_idx(trp) < tt.trip_id_src_.size()
                ? std::to_string(to_idx(tt.trip_id_src_[trp]))
                : std::string{"?"},
            tt.trip_id_strings_[trp].view()));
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
      ev += fmt::format("{}:{}:", id(stp.location_idx()), stop_bits(stp));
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
    // members stay in route order (the order the trip search relies on)
    auto seq = std::string{};
    for (auto const s : tt.route_location_seq_[r_idx]) {
      seq += fmt::format("{}:{},", id(stop{s}.location_idx()), stop_bits(stop{s}));
    }
    auto flags = std::string{};
    for (auto f = 0U; f != route_flag::kNumRouteFlags; ++f) {
      auto const& fb = tt.route_flags_[f];
      auto const bit = [&](unsigned const i) {
        return i < fb.size() && fb.test(i) ? 1 : 0;
      };
      flags += fmt::format("{}{}", bit(ri * 2U), bit(ri * 2U + 1U));
    }
    auto rdays = std::string{};
    auto const& rbf = tt.bitfields_[tt.route_traffic_days_[r_idx]];
    for (auto d = 0U; d != kMaxDays; ++d) {
      if (rbf.test(d)) {
        rdays += fmt::format("{},", d);
      }
    }
    lines.push_back(fmt::format("R|{}|{}|{}|{}|{}", seq,
                                static_cast<int>(tt.route_clasz_[r_idx]), flags,
                                rdays, fmt::join(members, ",")));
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
// Agency timezone Etc/UTC. Rider minutes count from 2026-10-06 00:00 UTC.
// S runs daily, T on Tuesday 6 October only.
constexpr auto kFixtureUtc = R"(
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
R,R,50.40,8.00
U,U,50.45,8.00
L,L,50.50,8.00
N,N,50.55,8.00
O,O,50.60,8.00
W,W,50.65,8.00
Y,Y,50.70,8.00
J,J,50.75,8.00
Z,Z,50.80,8.00

# calendar.txt
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S,1,1,1,1,1,1,1,20261001,20261031
T,0,1,0,0,0,0,0,20261006,20261006

# calendar_dates.txt
service_id,date,exception_type
CD,20261006,1

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_type
F,AG,F,,3
G,AG,G,,3
H,AG,H,,3
X,AG,X,,3
K,AG,K,,3
K2,AG,K2,,3
M,AG,M,,3
WR,AG,WR,,3
V,AG,V,,3

# trips.txt
route_id,service_id,trip_id
F,S,F1
G,S,G1
H,S,H1
X,S,X1
K,T,K1
K2,T,K2
M,T,M1
WR,S,W1
V,CD,V1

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
K2,00:00:00,00:00:00,R,1
K2,00:03:00,00:03:00,U,2
M1,00:00:00,00:00:00,L,1
M1,00:01:01,00:01:01,N,2
W1,00:00:00,00:00:30,W,1
W1,00:05:00,00:05:00,Y,2
V1,00:00:00,00:00:00,J,1
V1,00:04:00,00:04:00,Z,2

# frequencies.txt
trip_id,start_time,end_time,headway_secs,exact_times
F1,08:00:00,09:00:00,1200,0
G1,10:00:00,10:01:00,90,0
H1,07:00:00,07:20:00,90,0
H1,07:30:00,08:30:00,1058,0
K1,23:35:00,24:05:00,600,0
K2,23:55:00,23:56:00,600,0
M1,23:39:00,23:58:59,600,0
W1,08:00:00,09:00:00,1200,0
V1,07:00:00,08:00:00,900,0
)";

// Agency timezone Europe/Berlin (CEST until Sunday 25 October 03:00, CET
// after). Rider minutes count from 2026-10-24 00:00 UTC.
constexpr auto kFixtureBerlin = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
AG,Fixture,https://example.org,Europe/Berlin

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
A,A,50.00,8.00
B,B,50.05,8.00
C,C,50.10,8.00
D,D,50.15,8.00

# calendar.txt
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S,1,1,1,1,1,1,1,20261001,20261031

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_type
Z,AG,Z,,3
Z2,AG,Z2,,3

# trips.txt
route_id,service_id,trip_id
Z,S,Z1
Z2,S,Z2

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence
Z1,00:00:00,00:00:00,A,1
Z1,00:03:00,00:03:00,B,2
Z2,00:00:00,00:00:00,C,1
Z2,00:03:00,00:03:00,D,2

# frequencies.txt
trip_id,start_time,end_time,headway_secs,exact_times
Z1,23:35:00,24:05:00,600,0
Z2,00:05:00,00:15:00,600,0
)";

// America/Los_Angeles: PDT (UTC-7) in October; daylight time starts on
// Sunday 8 March 2026 (02:00 -> 03:00). Service times count from noon - 12 h
// of the service day (GTFS), as Nigiri converts them.
constexpr auto kFixtureLa = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
AG,Fixture,https://example.org,America/Los_Angeles

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
A,A,34.00,-118.00
B,B,34.05,-118.00
C,C,34.10,-118.00
D,D,34.15,-118.00

# calendar.txt
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S,1,1,1,1,1,1,1,20260301,20261031

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_type
L1,AG,L1,,3
L2,AG,L2,,3

# trips.txt
route_id,service_id,trip_id
L1,S,L1
L2,S,L2

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence
L1,00:00:00,00:00:00,A,1
L1,00:03:00,00:03:00,B,2
L2,00:00:00,00:00:00,C,1
L2,00:05:00,00:05:00,D,2

# frequencies.txt
trip_id,start_time,end_time,headway_secs,exact_times
L1,20:55:00,21:05:00,600,0
L2,01:30:00,03:30:00,1800,0
)";

// The reference knows the fixtures only from the constants below: seconds
// from the template's first arrival, and per service day the UTC minute of
// its local midnight (Nigiri converts a service day with the UTC offset at
// its noon). It shares no code with the loader or the retimer.
struct ref_stop {
  char stop_;
  std::int32_t arr_, dep_;  // seconds after the first arrival (-1: none)
};
struct ref_entry {
  std::string_view trip_;
  int row_;
  std::int32_t start_s_, end_s_, h_s_;
  std::vector<ref_stop> stops_;
  std::vector<std::int32_t> day_mids_;  // UTC minute of local midnight
};
std::vector<std::int32_t> days_utc(int const from, int const to) {
  auto v = std::vector<std::int32_t>{};
  for (auto d = from; d <= to; ++d) {
    v.push_back(d * 1440);
  }
  return v;
}
std::vector<ref_entry> const kRefUtc = {
    {"F1", 0, 28800, 32400, 1200, {{'A', 0, 0}, {'B', 450, 450}, {'C', 945, -1}}, days_utc(-2, 3)},
    {"G1", 0, 36000, 36060, 90, {{'A', 0, 0}, {'D', 720, -1}}, days_utc(-2, 3)},
    {"H1", 0, 25200, 26400, 90, {{'B', 0, 0}, {'E', 320, -1}}, days_utc(-2, 3)},
    {"H1", 1, 27000, 30600, 1058, {{'B', 0, 0}, {'E', 320, -1}}, days_utc(-2, 3)},
    {"K1", 0, 84900, 86700, 600, {{'P', 0, 0}, {'Q', 180, -1}}, {0}},
    {"K2", 0, 86100, 86160, 600, {{'R', 0, 0}, {'U', 180, -1}}, {0}},
    {"M1", 0, 85140, 86339, 600, {{'L', 0, 0}, {'N', 61, -1}}, {0}},
    {"W1", 0, 28800, 32400, 1200, {{'W', 0, 30}, {'Y', 300, -1}}, days_utc(-2, 3)},
    // service from calendar_dates.txt only (Tuesday 6 October)
    {"V1", 0, 25200, 28800, 900, {{'J', 0, 0}, {'Z', 240, -1}}, {0}}};
// Berlin: 22..24 October CEST (UTC+2), 25..27 October CET (UTC+1).
std::vector<ref_entry> const kRefBerlin = {
    {"Z1", 0, 84900, 86700, 600, {{'A', 0, 0}, {'B', 180, -1}},
     {-2 * 1440 - 120, -1440 - 120, -120, 1440 - 60, 2 * 1440 - 60, 3 * 1440 - 60}}};
// Berlin, rider minutes from 2026-10-07 00:00 UTC (CEST, UTC+2): Z2's
// vehicles of service day 8 October leave at 00:05 local = 22:05 UTC 7 Oct.
std::vector<ref_entry> const kRefBerlinOct7 = {
    {"Z2", 0, 300, 900, 600, {{'C', 0, 0}, {'D', 180, -1}},
     {-1440 - 120, -120, 1440 - 120}}};
// Los Angeles, rider minutes from 2026-10-07 00:00 UTC (PDT, UTC-7): L1's
// vehicles of service day 6 October leave at 20:55 local = 03:55 UTC 7 Oct.
std::vector<ref_entry> const kRefLaOct7 = {
    {"L1", 0, 75300, 75900, 600, {{'A', 0, 0}, {'B', 180, -1}},
     {-2 * 1440 + 420, -1440 + 420}}};
// Los Angeles, rider minutes from 2026-03-08 00:00 UTC. Noon - 12 h of the
// service day in UTC: 7 March (PST) 08:00 UTC, 8 March (PDT at noon) 07:00 UTC
// (01:30 service time = 08:30 UTC, wall clock 01:30 PST would be 09:30 UTC).
std::vector<ref_entry> const kRefLaSpring = {
    {"L2", 0, 5400, 12600, 1800, {{'C', 0, 0}, {'D', 300, -1}},
     {-2 * 1440 + 480, -1440 + 480, 420, 1440 + 420}}};
constexpr auto kTransferMin = 2;  // loader_config default_transfer_time_
constexpr auto kMaxTravel = 240;

struct ref_result {
  std::int32_t arr_{kUnreached};
  // vehicles of the last ride that give arr_: (entry index in the reference
  // or -1 for the scheduled trip, vehicle number)
  std::vector<std::pair<int, int>> vehicles_;
  void offer(std::int32_t const a, int const e, int const k) {
    if (a < arr_) {
      arr_ = a;
      vehicles_ = {{e, k}};
    } else if (a == arr_ && a != kUnreached) {
      vehicles_.emplace_back(e, k);
    }
  }
};

// R5's count, written out with truncation toward zero
int ref_count(ref_entry const& e, std::int32_t const phase) {
  auto const num = e.end_s_ - e.start_s_ - phase;
  auto const q = num >= 0 ? num / e.h_s_ : -((-num) / e.h_s_);
  return q + 1;
}

// earliest ride on entry ei from `at` to `to`, ready at minute `ready`
void ref_ride(std::vector<ref_entry> const& ref,
              int const ei,
              std::int32_t const phase,
              char const at,
              char const to,
              std::int32_t const ready,
              ref_result& out) {
  auto const& e = ref[static_cast<std::size_t>(ei)];
  auto i_at = -1, i_to = -1;
  for (auto i = 0; i != static_cast<int>(e.stops_.size()); ++i) {
    if (e.stops_[static_cast<std::size_t>(i)].stop_ == at) i_at = i;
    if (e.stops_[static_cast<std::size_t>(i)].stop_ == to) i_to = i;
  }
  if (i_at < 0 || i_to <= i_at) {
    return;
  }
  auto const dep = e.stops_[static_cast<std::size_t>(i_at)].dep_;
  auto const arr = e.stops_[static_cast<std::size_t>(i_to)].arr_;
  if (dep < 0 || arr < 0) {
    return;
  }
  for (auto const mid : e.day_mids_) {
    for (auto k = 0; k < ref_count(e, phase); ++k) {
      auto const a = e.start_s_ + phase + k * e.h_s_;  // >= 0
      if (mid + (a + dep) / 60 >= ready) {
        out.offer(mid + (a + arr) / 60, ei, k);
        break;
      }
    }
  }
}

ref_result ref_arrival(std::vector<ref_entry> const& ref,
                       std::span<std::int32_t const> ph,
                       char const from,
                       char const to,
                       std::int32_t const m,
                       bool const utc_extras) {
  auto res = ref_result{};
  for (auto i = 0; i != static_cast<int>(ref.size()); ++i) {
    ref_ride(ref, i, ph[static_cast<std::size_t>(i)], from, to, m, res);
  }
  if (utc_extras && from == 'A' && to == 'C' && m <= 8 * 60 + 30) {
    res.offer(8 * 60 + 41, -1, 0);  // scheduled X1
  }
  if (utc_extras && from == 'A' && to == 'E') {  // F to B, transfer, H to E
    auto at_b = ref_result{};
    ref_ride(ref, 0, ph[0], 'A', 'B', m, at_b);
    if (at_b.arr_ != kUnreached) {
      for (auto const i : {2, 3}) {
        ref_ride(ref, i, ph[static_cast<std::size_t>(i)], 'B', 'E',
                 at_b.arr_ + kTransferMin, res);
      }
    }
  }
  if (res.arr_ != kUnreached && res.arr_ - m > kMaxTravel) {
    return {};
  }
  if (res.arr_ != kUnreached) {
    res.arr_ -= m;
  }
  return res;
}

struct case_t {
  char from_;
  std::int32_t minute_;
  std::vector<std::int32_t> ph_;  // reference phases (reference order)
  std::vector<std::int32_t> route_ph_;  // what the router gets
  std::string tag_;
};

struct counts {
  unsigned cases_{0U}, checked_{0U}, reached_{0U}, mismatches_{0U},
      order_bad_{0U}, id_checked_{0U}, id_mismatches_{0U}, id_ambiguous_{0U};
  std::map<std::string, std::pair<unsigned, unsigned>> per_tag_;
};

// One fixture load: retime per case, route, compare with the reference.
void check_load(std::string_view const name,
                timetable& tt,
                gtfs::frequency_draws const& fd,
                std::vector<ref_entry> const& ref,
                bool const utc_extras,
                std::vector<case_t> const& cases,
                std::string_view const dests,
                unixtime_t const epoch,
                fault const f,
                counts& n) {
  auto ref_to_entry = std::vector<std::uint32_t>{};
  for (auto const& e : ref) {
    auto const it = std::find_if(
        begin(fd.entries_), end(fd.entries_),
        [&](gtfs::frequency_entry const& x) {
          return x.trip_id_ == e.trip_ && static_cast<int>(x.row_) == e.row_;
        });
    utl::verify(it != end(fd.entries_), "fixture entry missing");
    utl::verify(it->start_s_ == e.start_s_ && it->end_s_ == e.end_s_ &&
                    it->headway_s_ == e.h_s_,
                "fixture entry seconds differ from the reference constants");
    ref_to_entry.push_back(static_cast<std::uint32_t>(it - begin(fd.entries_)));
  }
  auto rt = retimer{tt, fd, true};
  if (f != fault::kRouteDays) {
    widen_route_days(tt, fd);
  }
  auto vehicle_of =
      std::map<transport_idx_t, std::pair<int, int>>{};  // -> (ref idx, k)
  auto routes = std::set<route_idx_t>{};
  for (auto const& v : fd.vehicles_) {
    auto const ri = std::find(begin(ref_to_entry), end(ref_to_entry), v.entry_) -
                    begin(ref_to_entry);
    vehicle_of[v.transport_] = {static_cast<int>(ri), static_cast<int>(v.k_)};
    routes.insert(tt.transport_route_[v.transport_]);
  }
  std::cout << "FIXTURE_LOAD " << name << " entries=" << fd.entries_.size()
            << " vehicles=" << fd.vehicles_.size()
            << " frequency_routes=" << fd.n_frequency_routes_
            << " straddle_routes=" << fd.n_straddle_routes_
            << " routes=" << tt.n_routes() << "\n";
  auto s = searcher{tt};
  auto ids = location_ids(tt);
  auto arr = std::vector<std::int32_t>{};
  auto phase = std::vector<std::int32_t>(fd.entries_.size(), 0);
  auto printed = 0U;
  for (auto const& c : cases) {
    ++n.cases_;
    for (auto i = 0U; i != ref.size(); ++i) {
      phase[ref_to_entry[i]] = c.route_ph_[i];
    }
    rt.apply(phase, f);
    for (auto const r_idx : routes) {
      n.order_bad_ += route_order_ok(tt, r_idx) ? 0U : 1U;
    }
    s.run<true>(ids.at(std::string{c.from_}), epoch + i32_minutes{c.minute_},
                6U, duration_t{kMaxTravel}, arr);
    for (auto const to : dests) {
      if (to == c.from_) {
        continue;
      }
      auto const l = ids.at(std::string{to});
      auto const got = arr[to_idx(l)];
      auto const want = ref_arrival(ref, c.ph_, c.from_, to, c.minute_, utc_extras);
      ++n.checked_;
      ++n.per_tag_[c.tag_].first;
      n.reached_ += want.arr_ != kUnreached ? 1U : 0U;
      auto bad = got != want.arr_;
      if (!bad && want.arr_ != kUnreached) {
        if (want.vehicles_.size() != 1U) {
          ++n.id_ambiguous_;
        } else {
          ++n.id_checked_;
          auto const t = s.ride_of(l);
          auto const it = vehicle_of.find(t);
          auto const have = it == end(vehicle_of) ? std::pair{-1, 0} : it->second;
          if (have != want.vehicles_.front()) {
            ++n.id_mismatches_;
            bad = true;
          }
        }
      }
      if (bad) {
        ++n.mismatches_;
        ++n.per_tag_[c.tag_].second;
        if (++printed <= 8U) {
          std::cout << "MISMATCH load=" << name << " tag=" << c.tag_
                    << " from=" << c.from_ << " to=" << to
                    << " minute=" << c.minute_ << " phases="
                    << fmt::format("{}", fmt::join(c.ph_, ",")) << " got=" << got
                    << " want=" << want.arr_ << "\n";
        }
      }
    }
  }
}

// Independent phases (std::mt19937_64, not the routing generator).
std::vector<case_t> sweep(std::vector<ref_entry> const& ref,
                          std::mt19937_64& rng,
                          char const from,
                          int const m0,
                          int const m1,
                          unsigned const draws,
                          fault const f) {
  auto out = std::vector<case_t>{};
  auto first = std::vector<std::vector<std::int32_t>>{};
  for (auto m = m0; m <= m1; ++m) {
    for (auto dr = 0U; dr != draws; ++dr) {
      auto c = case_t{from, m, {}, {}, "sweep"};
      for (auto const& e : ref) {
        c.ph_.push_back(static_cast<std::int32_t>(
            std::uniform_int_distribution<int>{0, e.h_s_ - 1}(rng)));
      }
      if (m == m0) {
        first.push_back(c.ph_);
      }
      // fault: the phases of the first minute reused for every minute
      c.route_ph_ = f == fault::kReuse ? first[dr] : c.ph_;
      out.push_back(std::move(c));
    }
  }
  return out;
}

case_t fixed(char const from,
             int const minute,
             std::size_t const n_ref,
             std::vector<std::pair<std::size_t, std::int32_t>> const& set,
             std::string tag) {
  auto ph = std::vector<std::int32_t>(n_ref, 0);
  for (auto const& [i, p] : set) {
    ph[i] = p;
  }
  return {from, minute, ph, ph, std::move(tag)};
}

int run_fixture(fault const f) {
  auto n = counts{};
  auto rng = std::mt19937_64{20261206ULL};
  auto const unix_day = [](date::sys_days const d) {
    return unixtime_t{
        std::chrono::duration_cast<i32_minutes>(d.time_since_epoch())};
  };
  auto const draws_record = [&]() {
    auto fd = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
    fd.exact_second_groups_ = f != fault::kS1Groups;
    fd.phase_envelope_ = f != fault::kEnvelope;
    fd.utc_day_selection_ = f != fault::kLocalDays;
    return fd;
  };
  auto const nr = kRefUtc.size();

  // UTC fixture, import from Monday 5 October.
  {
    auto const d = loader::mem_dir::read(kFixtureUtc);
    auto const from = date::sys_days{date::year{2026} / 10 / 5};
    auto fd_merged = draws_record();
    auto const tt_merged = load_gtfs(d, "Etc/UTC", from, 4U, &fd_merged, true);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "Etc/UTC", from, 4U, &fd, false);
    std::cout << "FIXTURE_ABSORBED with_default_merge="
              << n_absorbed(tt_merged, fd_merged)
              << " without=" << n_absorbed(tt, fd) << "\n";
    auto cases = std::vector<case_t>{};
    auto const add = [&](std::vector<case_t>&& v) {
      cases.insert(end(cases), std::make_move_iterator(begin(v)),
                   std::make_move_iterator(end(v)));
    };
    add(sweep(kRefUtc, rng, 'A', 7 * 60 + 50, 8 * 60 + 45, 5U, f));
    add(sweep(kRefUtc, rng, 'B', 6 * 60 + 58, 8 * 60 + 40, 5U, f));
    add(sweep(kRefUtc, rng, 'P', 23 * 60 + 20, 24 * 60 + 25, 5U, f));
    add(sweep(kRefUtc, rng, 'R', 23 * 60 + 50, 24 * 60 + 12, 5U, f));
    add(sweep(kRefUtc, rng, 'L', 23 * 60 + 30, 24 * 60 + 5, 5U, f));
    add(sweep(kRefUtc, rng, 'W', 7 * 60 + 55, 8 * 60 + 50, 5U, f));
    add(sweep(kRefUtc, rng, 'J', 6 * 60 + 55, 8 * 60 + 10, 5U, f));
    // F's first vehicle at 08:10:59: boarded at minute 08:10, missed at 08:11
    for (auto const m : {8 * 60 + 10, 8 * 60 + 11}) {
      cases.push_back(fixed('A', m, nr, {{0U, 659}}, "boundary"));
    }
    // 60 s entry, 90 s headway, 80 s phase: one vehicle (truncation)
    for (auto const m : {9 * 60 + 59, 10 * 60, 10 * 60 + 1, 10 * 60 + 2}) {
      cases.push_back(fixed('A', m, nr, {{1U, 80}}, "short-entry"));
    }
    // F's last vehicle: runs at 09:00 with phase 0, switched off with phase 1
    for (auto const p : {0, 1}) {
      cases.push_back(fixed('A', 9 * 60, nr, {{0U, p}}, "last-vehicle"));
    }
    // K1's 23:55 vehicle with a 420 s phase departs 00:02 on 7 October
    for (auto const m : {24 * 60, 24 * 60 + 1, 24 * 60 + 2, 24 * 60 + 3}) {
      cases.push_back(fixed('P', m, nr, {{4U, 420}}, "midnight"));
    }
    // M1 at phase 599: vehicles leave L at 23:48:59 and 23:58:59 and reach N
    // (61 s, last stop) at 23:50:00 and 00:00:00 (S2). The minute bound of the
    // first spike puts both into one route (23:49 / 23:59 under S1), whose
    // order then breaks across midnight.
    for (auto const m : {23 * 60 + 28, 23 * 60 + 29, 23 * 60 + 30, 23 * 60 + 38,
                         23 * 60 + 39}) {
      cases.push_back(fixed('L', m, nr, {{6U, 599}}, "s2-midnight"));
    }
    // W1: 30 s dwell at the first stop; phase 50: first arrival 08:00:50,
    // departure 08:01:20 (R5 measures from the first arrival)
    for (auto const m : {8 * 60, 8 * 60 + 1, 8 * 60 + 2}) {
      cases.push_back(fixed('W', m, nr, {{7U, 50}}, "dwell"));
    }
    check_load("utc", tt, fd, kRefUtc, true, cases, "ABCDEPQRULNOWYJZ",
               unix_day(date::sys_days{date::year{2026} / 10 / 6}), f, n);
  }

  // UTC fixture, import from Wednesday 7 October: K2's Tuesday vehicle only
  // runs after midnight for phases >= 300 s; the import keeps it only if
  // day selection uses the phase envelope.
  {
    auto const d = loader::mem_dir::read(kFixtureUtc);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "Etc/UTC", date::sys_days{date::year{2026} / 10 / 7},
                        3U, &fd, false);
    auto cases = std::vector<case_t>{};
    for (auto const m : {24 * 60, 24 * 60 + 1, 24 * 60 + 2, 24 * 60 + 3}) {
      cases.push_back(fixed('R', m, nr, {{5U, 420}}, "first-day"));
    }
    auto sw = sweep(kRefUtc, rng, 'R', 24 * 60, 24 * 60 + 12, 5U, f);
    for (auto& c : sw) {
      c.tag_ = "first-day";
    }
    cases.insert(end(cases), begin(sw), end(sw));
    check_load("utc-from-wednesday", tt, fd, kRefUtc, true, cases, "RU",
               unix_day(date::sys_days{date::year{2026} / 10 / 6}), f, n);
  }

  // Europe/Berlin across the end of summer time (Sunday 25 October).
  {
    auto const d = loader::mem_dir::read(kFixtureBerlin);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "Europe/Berlin",
                        date::sys_days{date::year{2026} / 10 / 22}, 6U, &fd, false);
    auto cases = sweep(kRefBerlin, rng, 'A', 21 * 60 + 20, 22 * 60 + 25, 5U, f);
    auto later = sweep(kRefBerlin, rng, 'A', 1440 + 22 * 60 + 20,
                       1440 + 23 * 60 + 25, 5U, f);
    cases.insert(end(cases), begin(later), end(later));
    for (auto& c : cases) {
      c.tag_ = "dst";
    }
    check_load("berlin", tt, fd, kRefBerlin, false, cases, "AB",
               unix_day(date::sys_days{date::year{2026} / 10 / 24}), f, n);
  }

  // One-day UTC imports at a UTC day boundary: service whose local date is
  // outside the import day but whose UTC times are inside must be kept.
  {
    auto const d = loader::mem_dir::read(kFixtureBerlin);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "Europe/Berlin",
                        date::sys_days{date::year{2026} / 10 / 7}, 1U, &fd, false);
    auto cases = sweep(kRefBerlinOct7, rng, 'C', 21 * 60 + 55, 22 * 60 + 30, 5U, f);
    for (auto& c : cases) {
      c.tag_ = "utc-boundary";
    }
    check_load("berlin-oct7", tt, fd, kRefBerlinOct7, false, cases, "CD",
               unix_day(date::sys_days{date::year{2026} / 10 / 7}), f, n);
  }
  {
    auto const d = loader::mem_dir::read(kFixtureLa);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "America/Los_Angeles",
                        date::sys_days{date::year{2026} / 10 / 7}, 1U, &fd, false);
    auto cases = sweep(kRefLaOct7, rng, 'A', 3 * 60 + 45, 4 * 60 + 20, 5U, f);
    for (auto& c : cases) {
      c.tag_ = "utc-boundary";
    }
    check_load("la-oct7", tt, fd, kRefLaOct7, false, cases, "AB",
               unix_day(date::sys_days{date::year{2026} / 10 / 7}), f, n);
  }
  {
    auto const d = loader::mem_dir::read(kFixtureLa);
    auto fd = draws_record();
    auto tt = load_gtfs(d, "America/Los_Angeles",
                        date::sys_days{date::year{2026} / 3 / 7}, 3U, &fd, false);
    auto cases = sweep(kRefLaSpring, rng, 'C', 8 * 60, 12 * 60, 3U, f);
    for (auto& c : cases) {
      c.tag_ = "spring-forward";
    }
    check_load("la-spring", tt, fd, kRefLaSpring, false, cases, "CD",
               unix_day(date::sys_days{date::year{2026} / 3 / 8}), f, n);
  }

  for (auto const& [tag, v] : n.per_tag_) {
    std::cout << "FIXTURE_TAG " << tag << " checked=" << v.first
              << " mismatches=" << v.second << "\n";
  }
  static constexpr char const* kNames[] = {
      "none", "reuse", "minute", "floor", "routedays",
      "nodisable", "s1groups", "envelope", "s1times", "localdays"};
  std::cout << "FIXTURE_RESULT fault=" << kNames[static_cast<int>(f)]
            << " cases=" << n.cases_ << " checked=" << n.checked_
            << " reached_in_reference=" << n.reached_
            << " mismatches=" << n.mismatches_
            << " route_order_violations=" << n.order_bad_
            << " vehicle_identity_checked=" << n.id_checked_
            << " identity_mismatches=" << n.id_mismatches_
            << " identity_ambiguous=" << n.id_ambiguous_ << "\n";
  return n.mismatches_ == 0U && n.order_bad_ == 0U ? 0 : 1;
}

// Draw mode must refuse, with the intended reason and the trip id, what it
// does not handle; controls must load. Marker mode loads every single-feed
// case.
std::string refusal_feed(std::string_view const route_type,
                         std::string_view const trips,
                         std::string_view const stop_times,
                         std::string_view const frequencies,
                         std::string_view const extra = "") {
  return fmt::format(R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
AG,Fixture,https://example.org,Etc/UTC

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
A,A,50.00,8.00
B,B,50.05,8.00
C,C,50.10,8.00

# calendar.txt
service_id,monday,tuesday,wednesday,thursday,friday,saturday,sunday,start_date,end_date
S,1,1,1,1,1,1,1,20261001,20261031

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_type
R1,AG,R1,,{}

# trips.txt
{}
# stop_times.txt
{}
# frequencies.txt
trip_id,start_time,end_time,headway_secs,exact_times
{}
{})",
                     route_type, trips, stop_times, frequencies, extra);
}

int run_refusal() {
  constexpr auto kTrips = "route_id,service_id,trip_id\nR1,S,T1\nR1,S,T2\n";
  constexpr auto kTimes =
      "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n"
      "T1,00:00:00,00:00:00,A,1\nT1,00:05:00,00:05:00,B,2\n"
      "T2,08:30:00,08:30:00,B,1\nT2,08:40:00,08:40:00,C,2\n";
  constexpr auto kFreq = "T1,08:00:00,09:00:00,600,0\n";
  struct variant {
    std::string name_, text_;
    std::string reason_;  // expected in the message; empty: must load
    std::string trip_;  // expected in the message
    bool assistance_{false}, second_feed_{false}, marker_refused_{false};
    // stock expansion (marker mode) would wrap (end - start) / headway to a
    // huge unsigned vehicle count (trip.h number_of_iterations): not loaded
    bool marker_skip_{false};
  };
  auto const v = std::vector<variant>{
      {"plain (control)", refusal_feed("3", kTrips, kTimes, kFreq), "", ""},
      {"touching windows (control)",
       refusal_feed("3", kTrips, kTimes,
                    "T1,08:00:00,09:00:00,600,0\nT1,09:00:00,10:00:00,900,0\n"),
       "", ""},
      {"headway 0", refusal_feed("3", kTrips, kTimes, "T1,08:00:00,09:00:00,0,0\n"),
       "headway outside", "T1"},
      {"headway above one day",
       refusal_feed("3", kTrips, kTimes, "T1,08:00:00,09:00:00,86460,0\n"),
       "headway outside", "T1"},
      {"window ends before it starts",
       refusal_feed("3", kTrips, kTimes, "T1,09:00:00,08:00:00,600,0\n"),
       "window outside", "T1", false, false, false, true},
      {"window beyond 48:00:00",
       refusal_feed("3", kTrips, kTimes, "T1,47:00:00,49:00:00,600,0\n"),
       "window outside", "T1"},
      {"overlapping windows",
       refusal_feed("3", kTrips, kTimes,
                    "T1,08:00:00,09:00:00,600,0\nT1,08:30:00,10:00:00,900,0\n"),
       "overlapping windows", "T1"},
      {"block",
       refusal_feed("3",
                    "route_id,service_id,trip_id,block_id\nR1,S,T1,b1\nR1,S,T2,b1\n",
                    kTimes, kFreq),
       "block_id group", "T1"},
      {"stay-seated",
       refusal_feed("3", kTrips, kTimes, kFreq,
                    "\n# transfers.txt\nfrom_stop_id,to_stop_id,from_trip_id,"
                    "to_trip_id,transfer_type\nB,B,T1,T2,4\n"),
       "block_id group, stay-seated", "T1"},
      {"interpolated stop time",
       refusal_feed("3", kTrips,
                    "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n"
                    "T1,00:00:00,00:00:00,A,1\nT1,,,B,2\nT1,00:10:00,00:10:00,C,3\n"
                    "T2,08:30:00,08:30:00,B,1\nT2,08:40:00,08:40:00,C,2\n",
                    kFreq),
       "stop times not complete", "T1"},
      {"assistance hours (long-distance class)",
       refusal_feed("102", kTrips, kTimes, kFreq), "assistance hours", "T1",
       true},
      {"second feed reusing trip id T1",
       refusal_feed("3", kTrips, kTimes, kFreq), "multi-feed", "", false, true,
       true}};
  auto ok = true;
  auto const from = date::sys_days{date::year{2026} / 10 / 5};
  for (auto const& x : v) {
    auto assist = loader::read_assistance(
        "name,lat,lng,time\nX,50.00,8.00,Mo-Su 06:00-22:00\n");
    auto const d = loader::mem_dir::read(x.text_);
    // the second feed: same trip id, other offsets
    auto const d2 = loader::mem_dir::read(refusal_feed(
        "3", "route_id,service_id,trip_id\nR1,S,T1\n",
        "trip_id,arrival_time,departure_time,stop_id,stop_sequence\n"
        "T1,00:00:00,00:00:00,A,1\nT1,00:07:00,00:07:00,B,2\n",
        "T1,10:00:00,11:00:00,1200,0\n"));
    auto const load = [&](gtfs::frequency_draws* fd) -> std::string {
      try {
        auto c = loader::loader_config{.adjust_footpaths_ = true};
        c.default_tz_ = "Etc/UTC";
        c.frequency_draws_ = fd;
        auto srcs = std::vector<loader::dir_source>{
            loader::dir_source{.dir_ = d, .loader_config_ = c}};
        if (x.second_feed_) {
          srcs.push_back(loader::dir_source{.dir_ = d2, .loader_config_ = c});
        }
        auto fin = loader::finalize_options{};
        fin.merge_dupes_intra_src_ = false;
        loader::load(srcs, interval<date::sys_days>{from, from + date::days{2}},
                     fin, x.assistance_ ? &assist : nullptr);
        return "";
      } catch (std::exception const& e) {
        return e.what();
      }
    };
    auto marker = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kMarker};
    auto const marker_msg = x.marker_skip_ ? std::string{} : load(&marker);
    auto draws = gtfs::frequency_draws{.mode_ = gtfs::frequency_mode::kDraws};
    auto const msg = load(&draws);
    auto const marker_pass = x.marker_refused_ ? marker_msg.find(x.reason_) !=
                                                     std::string::npos
                                               : marker_msg.empty();
    auto const pass =
        marker_pass &&
        (x.reason_.empty()
             ? msg.empty()
             : (msg.find(x.reason_) != std::string::npos &&
                msg.find(x.trip_) != std::string::npos));
    ok &= pass;
    std::cout << "REFUSAL case=\"" << x.name_ << "\" expected=\""
              << (x.reason_.empty() ? "loads" : x.reason_) << "\" pass=" << pass
              << " message=\"" << msg << "\" marker=\""
              << (marker_msg.empty() ? "loads" : marker_msg) << "\"\n";
  }
  return ok ? 0 : 1;
}

// Production random stream gate: known answers (independent Python
// implementation, analysis/rng_kat.py), a forced rejection, sensitivity to a
// reused minute, invariance under sharding/batching.
int run_stream(fault const f) {
  auto ok = true;
  struct kat {
    std::uint64_t seed_;
    std::string_view origin_;
    std::int64_t minute_;
    std::uint64_t draw_;
    std::string_view entry_;
    std::int32_t h_;
    std::uint64_t key_o_, key_e_;
    std::int32_t phase_;
  };
  auto const kats = std::vector<kat>{
      {1, "PB1", 29812020, 0, "0/101-I-D-B23#0", 1200, 10188062759809207826ULL,
       7133863888961707692ULL, 79},
      {1, "PB1", 29812021, 0, "0/101-I-D-B23#0", 1200, 10188062759809207826ULL,
       7133863888961707692ULL, 176},
      {1, "PB1", 29812020, 1, "0/101-I-D-B23#0", 1200, 10188062759809207826ULL,
       7133863888961707692ULL, 216},
      {20261206, "A", 29812020, 4, "1/101-I-D-B23#0", 1058,
       12638222384927744748ULL, 12008428783353295447ULL, 341},
      {7, "origin-x", 0, 0, "0/T#3", 90, 18204049066738223642ULL,
       10521049380149223290ULL, 7}};
  for (auto const& k : kats) {
    auto const ko = key_of(k.origin_), ke = key_of(k.entry_);
    auto const p = draw_phase(k.seed_, ko, k.minute_, k.draw_, ke, k.h_);
    auto const pass = ko == k.key_o_ && ke == k.key_e_ && p == k.phase_;
    ok &= pass;
    std::cout << "STREAM_KAT origin=" << k.origin_ << " minute=" << k.minute_
              << " draw=" << k.draw_ << " entry=" << k.entry_ << " phase=" << p
              << " expected=" << k.phase_ << " pass=" << pass << "\n";
  }
  {
    constexpr auto n = (1ULL << 63U) + 1ULL;  // 2^64 mod n = 2^63 - 1
    for (auto const& [in, want] :
         std::vector<std::pair<std::uint64_t, std::uint64_t>>{
             {5ULL, 8851510909817143860ULL},
             {123456789ULL, 918200842745717ULL}}) {
      auto rej = 0U;
      auto const out = bounded(in, n, &rej);
      auto const pass = out == want && rej == 2U;
      ok &= pass;
      std::cout << "STREAM_REJECTION in=" << in << " out=" << out
                << " rejections=" << rej << " pass=" << pass << "\n";
    }
  }
  {
    // minute sensitivity: consecutive minutes share a phase about 1/h of the
    // time; a reused minute (fault) shares it always
    constexpr auto h = 1200;
    auto same = 0U, pairs = 0U;
    for (auto e = 0U; e != 200U; ++e) {
      auto const ek = key_of(fmt::format("0/E{}#0", e));
      for (auto m = 0; m != 120; ++m) {
        auto const mm = 29812020 + (f == fault::kReuse ? 0 : m);
        auto const p0 = draw_phase(1, key_of("O"), mm, 0, ek, h);
        auto const p1 = draw_phase(
            1, key_of("O"), 29812020 + (f == fault::kReuse ? 0 : m + 1), 0, ek, h);
        same += p0 == p1 ? 1U : 0U;
        ++pairs;
      }
    }
    auto const share = static_cast<double>(same) / pairs;
    auto const pass = share < 0.01;
    ok &= pass;
    std::cout << "STREAM_MINUTES pairs=" << pairs << " equal_share=" << share
              << " expected~" << 1.0 / h << " pass=" << pass << "\n";
  }
  {
    // the same cells computed origin-major and in shuffled batches
    auto a = std::map<std::tuple<int, int, int, int>, std::int32_t>{};
    for (auto o = 0; o != 40; ++o) {
      for (auto m = 0; m != 30; ++m) {
        for (auto d = 0; d != 5; ++d) {
          for (auto e = 0; e != 20; ++e) {
            a[{o, m, d, e}] = draw_phase(
                9, key_of(fmt::format("o{}", o)), 29812020 + m,
                static_cast<std::uint64_t>(d), key_of(fmt::format("0/E{}#0", e)),
                600 + 37 * e);
          }
        }
      }
    }
    auto cells = std::vector<std::tuple<int, int, int, int>>{};
    for (auto const& [k, _] : a) {
      cells.push_back(k);
    }
    auto rng = std::mt19937_64{3U};
    std::shuffle(begin(cells), end(cells), rng);
    auto diff = 0U;
    for (auto b = 0U; b < cells.size(); b += 97U) {  // batches of 97
      for (auto i = b; i < std::min<std::size_t>(cells.size(), b + 97U); ++i) {
        auto const [o, m, d, e] = cells[i];
        diff += draw_phase(9, key_of(fmt::format("o{}", o)), 29812020 + m,
                           static_cast<std::uint64_t>(d),
                           key_of(fmt::format("0/E{}#0", e)), 600 + 37 * e) !=
                        a[cells[i]]
                    ? 1U
                    : 0U;
      }
    }
    auto const pass = diff == 0U;
    ok &= pass;
    std::cout << "STREAM_SHARDING cells=" << cells.size() << " differing=" << diff
              << " pass=" << pass << "\n";
  }
  std::cout << "STREAM_RESULT pass=" << ok << "\n";
  return ok ? 0 : 1;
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
    auto rt = retimer{tt_mark, fd_mark, false};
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
  auto rt = retimer{tt_draw, fd_draw, true};
  auto ekeys = std::vector<std::uint64_t>{};
  for (auto const& e : fd_draw.entries_) {
    ekeys.push_back(entry_key(e));
  }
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
        phase[ei] = draw_phase(a.seed_, key_of("retime-check"), i, 0,
                               ekeys[ei], e.headway_s_);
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
  for (auto const o : candidates) {
    auto const o_off =
        ids_off.at(std::string{tt_draw.locations_.ids_[o].view()});
    for (auto m = 0U; m != a.minutes_; ++m) {
      auto const start = a.start_ + i32_minutes{static_cast<std::int32_t>(m)};
      auto const tq = clk::now();
      s_off.run(o_off, start, 6U, duration_t{120}, arr);
      ms_off += ms_since(tq);
      ++n_off;
      auto const off_arr = arr;
      auto const okey = key_of(tt_draw.locations_.ids_[o].view());
      auto const unix_minute =
          static_cast<std::int64_t>(start.time_since_epoch().count());
      for (auto dr = 0U; dr != a.draws_; ++dr) {
        auto const tp = clk::now();
        for (auto const [ei, e] : utl::enumerate(fd_draw.entries_)) {
          phase[ei] = draw_phase(a.seed_, okey, unix_minute, dr, ekeys[ei],
                                 e.headway_s_);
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
    if (args[0] == "refusal") {
      return run_refusal();
    }
    if (args[0] == "stream") {
      return run_stream(parse_fault(get("--fault").value_or("none")));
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
