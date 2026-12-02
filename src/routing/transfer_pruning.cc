#include "nigiri/routing/transfer_pruning.h"

#include <ctime>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <limits>
#include <optional>
#include <random>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "utl/verify.h"

#include "nigiri/routing/limits.h"
#include "nigiri/routing/raptor/raptor.h"
#include "nigiri/stop.h"
#include "nigiri/timetable.h"

namespace nigiri::routing {

namespace {

// Times are minutes since the first day of the timetable's internal interval.
using minutes_t = std::int32_t;
constexpr auto const kNoArrival = std::numeric_limits<minutes_t>::max();
constexpr auto const kNoDeparture = std::numeric_limits<minutes_t>::min();

double thread_cpu_seconds() {
  auto ts = timespec{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9;
}

// The day base of a search starting at t, as one_to_all chooses it.
day_idx_t base_of(timetable const& tt, unixtime_t const t) {
  return day_idx_t{std::chrono::duration_cast<date::days>(
                       std::chrono::round<std::chrono::days>(t) -
                       tt.internal_interval().from_)
                       .count()};
}

unixtime_t to_unixtime(timetable const& tt, minutes_t const m) {
  return unixtime_t{tt.internal_interval_days().from_} + i32_minutes{m};
}

minutes_t to_minutes(timetable const& tt, unixtime_t const t) {
  return static_cast<minutes_t>(
      (t - unixtime_t{tt.internal_interval_days().from_}).count());
}

// Every instant at which a vehicle departs from b (boarding allowed, class
// allowed), on every day of the timetable; sorted, without duplicates.
std::vector<unixtime_t> departures(timetable const& tt,
                                   transfer_pruning_settings const& s,
                                   location_idx_t const b) {
  auto const wheelchair = s.prf_idx_ == kWheelchairProfile;
  auto const n_days =
      static_cast<std::uint32_t>(tt.internal_interval_days().size().count());
  auto deps = std::vector<unixtime_t>{};
  for (auto const r : tt.location_routes_[b]) {
    if (!is_allowed(s.allowed_claszes_, tt.route_clasz_[r])) {
      continue;
    }
    auto const seq = tt.route_location_seq_[r];
    for (auto i = 0U; i + 1U < seq.size(); ++i) {
      auto const stp = stop{seq[i]};
      if (stp.location_idx() != b ||
          !stp.can_start<direction::kForward>(wheelchair)) {
        continue;
      }
      for (auto const t : tt.route_transport_ranges_[r]) {
        for (auto d = 0U; d != n_days; ++d) {
          if (tt.is_transport_active(t, day_idx_t{d})) {
            deps.push_back(
                tt.event_time(transport{t, day_idx_t{d}},
                              static_cast<stop_idx_t>(i), event_type::kDep));
          }
        }
      }
    }
  }
  std::sort(begin(deps), end(deps));
  deps.erase(std::unique(begin(deps), end(deps)), end(deps));
  return deps;
}

// The loader keeps the transports of a route in an order that is, at every
// stop and over (day, transport) pairs, the order of their event times (no
// overtaking; see loader/get_index.h). The latest-departure pass relies on it,
// so it is checked per route.
bool is_fifo(timetable const& tt, route_idx_t const r) {
  auto const seq = tt.route_location_seq_[r];
  auto const transports = tt.route_transport_ranges_[r];
  for (auto j = 0U; j != seq.size(); ++j) {
    for (auto const ev : {event_type::kArr, event_type::kDep}) {
      if ((j == 0U && ev == event_type::kArr) ||
          (j + 1U == seq.size() && ev == event_type::kDep)) {
        continue;
      }
      auto const sj = static_cast<stop_idx_t>(j);
      auto const first = tt.event_mam(r, transports.from_, sj, ev).count();
      auto prev = first;
      for (auto const t : transports) {
        auto const x = tt.event_mam(r, t, sj, ev).count();
        if (x < prev || x - first >= 1440) {
          return false;
        }
        prev = x;
      }
    }
  }
  return true;
}

// One worker: stock forward one-to-all searches from a single stop, and the
// latest-departure pass.
struct worker {
  worker(timetable const& tt, transfer_pruning_settings const& s)
      : tt_{tt},
        s_{s},
        is_dest_{tt.n_locations()},
        lb_(tt.n_locations(), 0U),
        v1_(tt.n_locations(), kNoArrival),
        t2_(tt.n_locations(), kNoArrival),
        r1_(tt.n_locations(), kNoArrival),
        latest_(tt.n_locations(), kNoDeparture),
        route_seen_(tt.n_routes(), false) {}

  // Earliest vehicle arrivals (raptor tmp_) with at most `rides` rides,
  // ready to board at l at t. With `ready`, also the earliest time the stock
  // search writes as ready to board in rounds 0 and 1 (its round times).
  void ride_arrivals(location_idx_t const l,
                     unixtime_t const t,
                     unsigned const rides,
                     std::vector<minutes_t>& out,
                     std::vector<minutes_t>* ready = nullptr) {
    auto const base = base_of(tt_, t);
    auto r = raptor<direction::kForward, false, 0U, search_mode::kOneToAll>{
        tt_,
        nullptr,
        state_,
        is_dest_,
        is_via_,
        dist_to_dest_,
        td_dist_to_dest_,
        lb_,
        via_stops_,
        base,
        s_.allowed_claszes_,
        false,
        false,
        s_.prf_idx_ == kWheelchairProfile,
        false,
        s_.transfer_time_settings_,
        s_.prf_idx_};
    r.next_start_time();
    r.add_start(l, t);
    auto worst = std::array<unixtime_t, kMaxTransfers + 2U>{};
    worst.fill(t + kMaxTravelTime);
    auto results = pareto_set<journey>{};
    r.execute(t, static_cast<std::uint8_t>(rides - 1U), worst, results);
    auto const tmp = state_.get_tmp<0U>();
    auto const offset = static_cast<minutes_t>(to_idx(base)) * 1440;
    for (auto i = 0U; i != tt_.n_locations(); ++i) {
      auto const d = tmp[i][0U];
      out[i] = d == kInvalidDelta<direction::kForward> ? kNoArrival
                                                        : offset + d;
    }
    if (ready != nullptr) {
      auto const rt = std::as_const(state_).get_round_times<0U>();
      for (auto i = 0U; i != tt_.n_locations(); ++i) {
        auto const d = std::min(rt[0U][i][0U], rt[1U][i][0U]);
        (*ready)[i] = d == kInvalidDelta<direction::kForward> ? kNoArrival
                                                             : offset + d;
      }
    }
  }

  // The boarding label of the pruned search with kept set p after one round
  // from l ready at t (rounds 0 and 1): the earliest time to be ready at each
  // stop by the start, a same-stop change or a kept footpath.
  void board_after_one_ride(location_idx_t const l,
                            unixtime_t const t,
                            transfer_pruning const& p,
                            std::vector<minutes_t>& out) {
    auto const base = base_of(tt_, t);
    auto r = raptor<direction::kForward, false, 0U, search_mode::kOneToAll,
                    false, true>{tt_,
                                 nullptr,
                                 pruned_state_,
                                 is_dest_,
                                 is_via_,
                                 dist_to_dest_,
                                 td_dist_to_dest_,
                                 lb_,
                                 via_stops_,
                                 base,
                                 s_.allowed_claszes_,
                                 false,
                                 false,
                                 s_.prf_idx_ == kWheelchairProfile,
                                 false,
                                 s_.transfer_time_settings_,
                                 s_.prf_idx_};
    r.set_transfer_pruning(p);
    r.next_start_time();
    r.add_start(l, t);
    auto worst = std::array<unixtime_t, kMaxTransfers + 2U>{};
    worst.fill(t + kMaxTravelTime);
    auto results = pareto_set<journey>{};
    r.execute(t, 0U, worst, results);
    auto const& board = pruned_state_.transfer_pruning_.board_times_;
    auto const offset = static_cast<minutes_t>(to_idx(base)) * 1440;
    for (auto i = 0U; i != tt_.n_locations(); ++i) {
      auto const d = std::min(board[0U][i], board[1U][i]);
      out[i] = d == kInvalidDelta<direction::kForward> ? kNoArrival
                                                        : offset + d;
    }
  }

  // V1, T2 and the targets (T2 < V1) of the start situation (b, t). With
  // `ready`, also the stock search's ready times after one round.
  void start_situation(location_idx_t const b,
                       unixtime_t const t,
                       std::vector<minutes_t>* ready = nullptr) {
    b_ = b;
    d_ = to_minutes(tt_, t);
    limit_ = to_minutes(tt_, t + kMaxTravelTime);
    ride_arrivals(b, t, 1U, v1_, ready);
    from_.clear();
    for (auto i = 0U; i != tt_.n_locations(); ++i) {
      if (v1_[i] != kNoArrival) {
        from_.push_back(location_idx_t{i});
      }
    }
    targets_.clear();
    if (from_.empty()) {
      return;
    }
    ride_arrivals(b, t, 2U, t2_);
    for (auto i = 0U; i != tt_.n_locations(); ++i) {
      if (t2_[i] < v1_[i]) {
        targets_.push_back(location_idx_t{i});
      }
    }
  }

  // latest_[y]: the latest departure from y (boarding allowed) of a trip that
  // reaches a target z (alighting allowed) no later than T2(z). A candidate
  // ready at y no later than that reaches z at T2(z) on that trip or an
  // earlier one of the same route; one ready later reaches no target at its
  // T2 on any route.
  void latest_departures() {
    for (auto const y : latest_touched_) {
      latest_[to_idx(y)] = kNoDeparture;
    }
    latest_touched_.clear();
    routes_.clear();
    for (auto const z : targets_) {
      for (auto const r : tt_.location_routes_[z]) {
        if (!route_seen_[to_idx(r)]) {
          route_seen_[to_idx(r)] = true;
          routes_.push_back(r);
        }
      }
    }
    for (auto const r : routes_) {
      route_seen_[to_idx(r)] = false;
      if (is_allowed(s_.allowed_claszes_, tt_.route_clasz_[r])) {
        scan_route(r);
      }
    }
  }

  void scan_route(route_idx_t const r) {
    auto const wheelchair = s_.prf_idx_ == kWheelchairProfile;
    auto const seq = tt_.route_location_seq_[r];
    auto const transports = tt_.route_transport_ranges_[r];
    auto const n_t = static_cast<std::uint32_t>(transports.size());
    auto const n_days =
        static_cast<std::uint32_t>(tt_.internal_interval_days().size().count());
    auto const at = [&](std::uint32_t const v, std::size_t const j,
                        event_type const ev) {  // v = day * n_t + offset
      return static_cast<minutes_t>(v / n_t) * 1440 +
             tt_.event_mam(r, transports.from_ + v % n_t,
                           static_cast<stop_idx_t>(j), ev)
                 .count();
    };
    auto const active = [&](std::uint32_t const v) {
      return tt_.is_transport_active(transports.from_ + v % n_t,
                                     day_idx_t{v / n_t});
    };
    // The latest (day, transport) pair that reaches a target found so far
    // (downstream of the current stop).
    auto best = std::optional<std::uint32_t>{};
    for (auto j = seq.size(); j-- != 0U;) {
      auto const stp = stop{seq[j]};
      auto const l = stp.location_idx();
      if (best.has_value() && j + 1U != seq.size() &&
          stp.can_start<direction::kForward>(wheelchair)) {
        auto const dep = at(*best, j, event_type::kDep);
        if (latest_[to_idx(l)] == kNoDeparture) {
          latest_touched_.push_back(l);
        }
        latest_[to_idx(l)] = std::max(latest_[to_idx(l)], dep);
      }
      if (j == 0U || !stp.can_finish<direction::kForward>(wheelchair) ||
          !(t2_[to_idx(l)] < v1_[to_idx(l)])) {
        continue;
      }
      auto const deadline = t2_[to_idx(l)];
      // Largest v with arrival <= deadline (arrivals ascend with v).
      auto lo = std::uint32_t{0U};
      auto hi = n_days * n_t;
      while (lo < hi) {
        auto const mid = lo + (hi - lo) / 2U;
        if (at(mid, j, event_type::kArr) <= deadline) {
          lo = mid + 1U;
        } else {
          hi = mid;
        }
      }
      for (auto v = lo; v != 0U; --v) {
        if (active(v - 1U)) {
          if (!best.has_value() || *best < v - 1U) {
            best = v - 1U;
          }
          break;
        }
      }
    }
  }

  // r1_[y]: R1(y), the earliest instant at which the passenger is ready to
  // board at y with at most one ride, as the stock search computes it in its
  // first round: the start (b at D); a same-stop change (one-ride arrival plus
  // the stop's transfer time, raptor update_transfers); any footpath of the
  // profile from a stop with a one-ride arrival (update_footpaths).
  void ready_after_one_ride() {
    for (auto const y : r1_touched_) {
      r1_[to_idx(y)] = kNoArrival;
    }
    r1_touched_.clear();
    auto const offer = [&](location_idx_t const y, minutes_t const t) {
      if (r1_[to_idx(y)] == kNoArrival) {
        r1_touched_.push_back(y);
      }
      r1_[to_idx(y)] = std::min(r1_[to_idx(y)], t);
    };
    offer(b_, d_);
    auto const& fps = tt_.locations_.footpaths_out_[s_.prf_idx_];
    for (auto const x : from_) {
      auto const transfer_time = tt_.locations_.transfer_time_[x];
      if (transfer_time != kNoTransferAllowed) {
        offer(x, v1_[to_idx(x)] +
                     adjusted_transfer_time(
                         s_.transfer_time_settings_,
                         static_cast<int>(transfer_time.count())));
      }
      if (to_idx(x) >= fps.size()) {
        continue;
      }
      for (auto const& fp : fps[x]) {
        offer(fp.target(),
              v1_[to_idx(x)] + adjusted_transfer_time(
                                   s_.transfer_time_settings_,
                                   static_cast<int>(fp.duration().count())));
      }
    }
  }

  // Calls fn(footpath index, x, y, arrival on foot at y, in time, at R1) for
  // every footpath from a stop with a one-ride arrival. In time: the
  // candidate reaches some target z at T2(z) (end-state rule). At R1: its walk
  // reaches y at R1(y) (needs ready_after_one_ride()).
  template <typename Fn>
  void for_each_candidate(Fn&& fn) const {
    auto const& fps = tt_.locations_.footpaths_out_[s_.prf_idx_];
    for (auto const x : from_) {
      if (to_idx(x) >= fps.size()) {
        continue;
      }
      for (auto const& fp : fps[x]) {
        auto const ready =
            v1_[to_idx(x)] +
            adjusted_transfer_time(s_.transfer_time_settings_,
                                   static_cast<int>(fp.duration().count()));
        auto const idx = static_cast<std::size_t>(&fp - fps.data_.data());
        fn(idx, x, fp.target(), ready,
           ready <= latest_[to_idx(fp.target())],
           ready <= r1_[to_idx(fp.target())]);
      }
    }
  }

  timetable const& tt_;
  transfer_pruning_settings const& s_;

  raptor_state state_, pruned_state_;
  bitvec is_dest_;
  std::array<bitvec, kMaxVias> is_via_{};
  std::vector<std::uint16_t> dist_to_dest_{};
  hash_map<location_idx_t, std::vector<td_offset>> td_dist_to_dest_{};
  std::vector<std::uint16_t> lb_;
  std::vector<via_stop> via_stops_{};

  location_idx_t b_{location_idx_t::invalid()};  // the start situation
  minutes_t d_{0};
  minutes_t limit_{0};  // latest arrival the start situation's searches keep
  std::vector<minutes_t> v1_, t2_, r1_, latest_;
  std::vector<location_idx_t> from_, targets_, latest_touched_, r1_touched_;
  std::vector<bool> route_seen_;
  std::vector<route_idx_t> routes_;
};

template <typename Fn>
void run_threads(unsigned const n_threads, Fn&& fn) {
  auto threads = std::vector<std::thread>{};
  for (auto i = 0U; i != std::max(1U, n_threads); ++i) {
    threads.emplace_back([&, i]() { fn(i); });
  }
  for (auto& t : threads) {
    t.join();
  }
}

std::vector<bool> fifo_routes(timetable const& tt) {
  auto fifo = std::vector<bool>(tt.n_routes());
  for (auto r = route_idx_t{0U}; r != tt.n_routes(); ++r) {
    fifo[to_idx(r)] = is_fifo(tt, r);
  }
  return fifo;
}

void verify_settings(timetable const& tt, transfer_pruning_settings const& s) {
  utl::verify(s.prf_idx_ != kWheelchairProfile && s.prf_idx_ < kNProfiles &&
                  !tt.locations_.footpaths_out_[s.prf_idx_].empty(),
              "transfer pruning: profile {} has no footpaths or is the "
              "wheelchair profile",
              static_cast<unsigned>(s.prf_idx_));
}

}  // namespace

bool transfer_pruning::matches(timetable const& tt,
                               profile_idx_t const prf_idx,
                               clasz_mask_t const allowed_claszes,
                               transfer_time_settings const& tts) const {
  return prf_idx == prf_idx_ && allowed_claszes == allowed_claszes_ &&
         tts == transfer_time_settings_ &&
         tt.locations_.footpaths_out_[prf_idx].data_.size() == n_footpaths_ &&
         kept_.size() == n_footpaths_;
}

transfer_pruning compute_transfer_pruning(timetable const& tt,
                                          transfer_pruning_settings const& s) {
  verify_settings(tt, s);
  auto const t0 = std::chrono::steady_clock::now();
  auto const& fps = tt.locations_.footpaths_out_[s.prf_idx_];
  auto const n_fp = fps.data_.size();
  auto const fifo = fifo_routes(tt);

  auto const n_threads = std::max(1U, s.n_threads_);
  auto const intermediate = s.rule_ == transfer_pruning_rule::kIntermediate;
  auto needed = std::vector<std::vector<std::uint32_t>>(n_threads);
  auto needed_es = std::vector<std::vector<std::uint32_t>>(n_threads);
  auto n_starts = std::vector<std::uint64_t>(n_threads, 0U);
  auto cpu = std::vector<double>(n_threads, 0.0);
  auto next = std::atomic<std::uint32_t>{0U};
  run_threads(n_threads, [&](unsigned const id) {
    auto const c0 = thread_cpu_seconds();
    auto w = worker{tt, s};
    auto& count = needed[id];
    auto& count_es = needed_es[id];
    count.resize(n_fp, 0U);
    count_es.resize(n_fp, 0U);
    auto const add = [](std::uint32_t& c) {
      if (c != std::numeric_limits<std::uint32_t>::max()) {
        ++c;
      }
    };
    for (auto b = next.fetch_add(1U); b < tt.n_locations();
         b = next.fetch_add(1U)) {
      for (auto const t : departures(tt, s, location_idx_t{b})) {
        ++n_starts[id];
        w.start_situation(location_idx_t{b}, t);
        if (w.targets_.empty()) {
          continue;
        }
        w.latest_departures();
        w.ready_after_one_ride();
        w.for_each_candidate([&](std::size_t const idx, location_idx_t,
                                 location_idx_t, minutes_t, bool const in_time,
                                 bool const at_r1) {
          if (in_time) {
            add(count_es[idx]);
            if (!intermediate || at_r1) {
              add(count[idx]);
            }
          }
        });
      }
    }
    cpu[id] = thread_cpu_seconds() - c0;
  });

  auto p = transfer_pruning{};
  p.prf_idx_ = s.prf_idx_;
  p.allowed_claszes_ = s.allowed_claszes_;
  p.transfer_time_settings_ = s.transfer_time_settings_;
  p.rule_ = s.rule_;
  p.n_footpaths_ = n_fp;
  p.kept_.resize(static_cast<bitvec::size_type>(n_fp));
  auto const sum_up = [&](std::vector<std::vector<std::uint32_t>> const& per,
                          std::vector<std::uint32_t>& total) {
    total.assign(n_fp, 0U);
    for (auto const& c : per) {
      for (auto i = 0U; i != n_fp; ++i) {
        auto const sum = static_cast<std::uint64_t>(total[i]) + c[i];
        total[i] = static_cast<std::uint32_t>(std::min<std::uint64_t>(
            sum, std::numeric_limits<std::uint32_t>::max()));
      }
    }
  };
  sum_up(needed, p.n_needed_);
  sum_up(needed_es, p.n_needed_end_state_);

  // Safety: footpaths at virtual stops (transfer rule sides) and at stops of
  // routes whose transports overtake each other are kept: the rule above is
  // not argued for them.
  auto unsafe = std::vector<bool>(tt.n_locations(), false);
  for (auto l = location_idx_t{0U}; l != tt.n_locations(); ++l) {
    unsafe[to_idx(l)] = tt.locations_.is_virt(l);
  }
  for (auto r = route_idx_t{0U}; r != tt.n_routes(); ++r) {
    if (!fifo[to_idx(r)]) {
      for (auto const x : tt.route_location_seq_[r]) {
        unsafe[to_idx(stop{x}.location_idx())] = true;
      }
    }
  }
  for (auto l = location_idx_t{0U}; l != tt.n_locations() && l < fps.size();
       ++l) {
    for (auto const& fp : fps[l]) {
      auto const idx = static_cast<std::size_t>(&fp - fps.data_.data());
      auto const need = p.n_needed_[idx] != 0U;
      auto const safety = unsafe[to_idx(l)] || unsafe[to_idx(fp.target())];
      if (p.n_needed_end_state_[idx] != 0U || safety) {
        ++p.n_kept_end_state_;
      }
      if (need || safety) {
        p.kept_.set(static_cast<bitvec::size_type>(idx), true);
        ++p.n_kept_;
        if (!need) {
          ++p.n_kept_for_safety_;
        }
      }
    }
  }
  for (auto const n : n_starts) {
    p.n_start_situations_ += n;
  }
  for (auto const c : cpu) {
    p.thread_seconds_ += c;
  }
  p.wall_seconds_ = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
  return p;
}

transfer_pruning_check check_transfer_pruning(timetable const& tt,
                                              transfer_pruning const& p,
                                              std::uint32_t const n_samples,
                                              std::uint64_t const seed,
                                              unsigned const n_threads) {
  auto const s = transfer_pruning_settings{
      .prf_idx_ = p.prf_idx_,
      .allowed_claszes_ = p.allowed_claszes_,
      .transfer_time_settings_ = p.transfer_time_settings_,
      .n_threads_ = n_threads,
      .rule_ = p.rule_};
  auto const intermediate = p.rule_ == transfer_pruning_rule::kIntermediate;
  verify_settings(tt, s);
  utl::verify(p.matches(tt, s.prf_idx_, s.allowed_claszes_,
                        s.transfer_time_settings_),
              "transfer pruning check: kept set of another timetable");

  // Uniform sample over all start situations.
  auto n_deps = std::vector<std::uint64_t>(tt.n_locations() + 1U, 0U);
  for (auto l = 0U; l != tt.n_locations(); ++l) {
    n_deps[l + 1U] = n_deps[l] + departures(tt, s, location_idx_t{l}).size();
  }
  auto rng = std::mt19937_64{seed};
  auto samples = std::vector<std::uint64_t>{};
  if (n_deps.back() != 0U) {
    auto dist =
        std::uniform_int_distribution<std::uint64_t>{0U, n_deps.back() - 1U};
    for (auto i = 0U; i != n_samples; ++i) {
      samples.push_back(dist(rng));
    }
  }

  auto const n = std::max(1U, n_threads);
  auto parts = std::vector<transfer_pruning_check>(n);
  auto next = std::atomic<std::uint32_t>{0U};
  run_threads(n, [&](unsigned const id) {
    auto w = worker{tt, s};
    auto onward = std::vector<minutes_t>(tt.n_locations(), kNoArrival);
    auto ready = std::vector<minutes_t>(tt.n_locations(), kNoArrival);
    auto board = std::vector<minutes_t>(tt.n_locations(), kNoArrival);
    auto& c = parts[id];
    for (auto i = next.fetch_add(1U); i < samples.size();
         i = next.fetch_add(1U)) {
      auto const g = samples[i];
      auto const b = static_cast<std::uint32_t>(
          std::upper_bound(begin(n_deps), end(n_deps), g) - begin(n_deps) -
          1);
      auto const t = departures(tt, s, location_idx_t{b})[g - n_deps[b]];
      ++c.n_start_situations_;
      // ready: R1 as the stock search writes it after one round; board: the
      // pruned search's boarding label after one round with the kept set.
      w.start_situation(location_idx_t{b}, t, &ready);
      w.latest_departures();
      w.ready_after_one_ride();
      for (auto i2 = 0U; i2 != tt.n_locations(); ++i2) {
        if (w.r1_[i2] != kNoArrival || ready[i2] != kNoArrival) {
          ++c.n_ready_compared_;
          c.n_ready_disagrees_ += w.r1_[i2] != ready[i2] ? 1U : 0U;
        }
      }
      w.board_after_one_ride(location_idx_t{b}, t, p, board);
      // Separate one-ride searches, one per (y, ready) pair.
      auto cache = std::unordered_map<std::uint64_t, bool>{};
      w.for_each_candidate([&](std::size_t const idx, location_idx_t,
                               location_idx_t const y, minutes_t const walk,
                               bool const in_time_rule, bool const at_r1_rule) {
        ++c.n_footpaths_checked_;
        auto const rule = in_time_rule && (!intermediate || at_r1_rule);
        auto const key = (static_cast<std::uint64_t>(to_idx(y)) << 32U) |
                         static_cast<std::uint32_t>(walk);
        auto it = cache.find(key);
        if (it == end(cache)) {
          auto need = false;
          if (!w.targets_.empty()) {
            w.ride_arrivals(y, to_unixtime(tt, walk), 1U, onward);
            for (auto i2 = 0U; i2 != tt.n_locations(); ++i2) {
              if (onward[i2] < w.t2_[i2] && onward[i2] <= w.limit_) {
                ++c.n_below_two_ride_optimum_;
              }
            }
            for (auto const z : w.targets_) {
              need |= onward[to_idx(z)] == w.t2_[to_idx(z)];
            }
          }
          it = cache.emplace(key, need).first;
        }
        auto const in_time = it->second;
        auto const need =
            in_time && (!intermediate || walk <= ready[to_idx(y)]);
        auto const kept = p.is_kept(idx);
        c.n_in_time_ += in_time ? 1U : 0U;
        c.n_needed_ += need ? 1U : 0U;
        c.n_needed_not_kept_ += (need && !kept) ? 1U : 0U;
        c.n_threshold_disagrees_ += (need != rule) ? 1U : 0U;
        c.n_in_time_board_later_ +=
            (in_time && board[to_idx(y)] > walk) ? 1U : 0U;
        if (in_time && !kept) {
          ++c.n_dropped_in_time_;
          c.n_dropped_without_earlier_way_ +=
              board[to_idx(y)] < walk ? 0U : 1U;
        }
      });
    }
  });
  auto total = transfer_pruning_check{};
  for (auto const& c : parts) {
    total.n_start_situations_ += c.n_start_situations_;
    total.n_footpaths_checked_ += c.n_footpaths_checked_;
    total.n_needed_ += c.n_needed_;
    total.n_needed_not_kept_ += c.n_needed_not_kept_;
    total.n_threshold_disagrees_ += c.n_threshold_disagrees_;
    total.n_below_two_ride_optimum_ += c.n_below_two_ride_optimum_;
    total.n_in_time_ += c.n_in_time_;
    total.n_ready_compared_ += c.n_ready_compared_;
    total.n_ready_disagrees_ += c.n_ready_disagrees_;
    total.n_in_time_board_later_ += c.n_in_time_board_later_;
    total.n_dropped_in_time_ += c.n_dropped_in_time_;
    total.n_dropped_without_earlier_way_ += c.n_dropped_without_earlier_way_;
  }
  return total;
}

}  // namespace nigiri::routing
