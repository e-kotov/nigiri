#include "gtest/gtest.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "nigiri/routing/limits.h"
#include "nigiri/routing/one_to_all.h"
#include "nigiri/routing/query.h"
#include "nigiri/routing/transfer_pruning.h"
#include "nigiri/timetable.h"

#include "../transfer_rules_util.h"

// Opt-in pruning of the footpaths a one-to-all search boards after
// (transfer_pruning.h). Feeds run on 2019-05-01 in Europe/Berlin; default
// transfer time 2 min; footpaths are the walks given (both ways), raised to
// the transfer time of their ends.

using namespace nigiri;
using namespace nigiri::routing;
using nigiri::test::at;
using nigiri::test::feed;
using nigiri::test::lidx;
using nigiri::test::load_feeds_with_walks;
using nigiri::test::walk;

namespace {

constexpr auto const kInvalid = kInvalidDelta<direction::kForward>;
constexpr auto const kNoFootpath = std::numeric_limits<std::size_t>::max();

date::sys_days base_day(timetable const& tt, unixtime_t const start) {
  auto const base = std::chrono::duration_cast<date::days>(
      std::chrono::round<date::days>(start) - tt.internal_interval().from_);
  return tt.internal_interval_days().from_ + base;
}

query make_query(timetable const& tt,
                 std::vector<std::pair<std::string_view, int>> const& starts,
                 unixtime_t const start,
                 std::uint8_t const max_transfers = kMaxTransfers) {
  auto q = query{.start_time_ = start,
                 .max_transfers_ = max_transfers,
                 .max_travel_time_ = kMaxTravelTime};
  for (auto const& [id, minutes] : starts) {
    q.start_.push_back({lidx(tt, id), duration_t{minutes}, 0U});
  }
  return q;
}

std::size_t fp_index(timetable const& tt,
                     std::string_view const from,
                     std::string_view const to) {
  auto const& fps = tt.locations_.footpaths_out_[kDefaultProfile];
  auto const b = lidx(tt, to);
  for (auto const& fp : fps[lidx(tt, from)]) {
    if (fp.target() == b) {
      return static_cast<std::size_t>(&fp - fps.data_.data());
    }
  }
  ADD_FAILURE() << "no footpath " << from << " -> " << to;
  return kNoFootpath;
}

// A kept set with exactly the given footpaths (profile 0, default settings).
transfer_pruning kept_set(timetable const& tt,
                          std::vector<std::size_t> const& kept) {
  auto p = transfer_pruning{};
  p.n_footpaths_ = tt.locations_.footpaths_out_[kDefaultProfile].data_.size();
  p.kept_.resize(static_cast<bitvec::size_type>(p.n_footpaths_));
  for (auto const i : kept) {
    p.kept_.set(static_cast<bitvec::size_type>(i), true);
  }
  return p;
}

std::vector<std::string> kept_names(timetable const& tt,
                                    transfer_pruning const& p) {
  auto names = std::vector<std::string>{};
  auto const& fps = tt.locations_.footpaths_out_[kDefaultProfile];
  for (auto l = location_idx_t{0U}; l != fps.size(); ++l) {
    for (auto const& fp : fps[l]) {
      if (p.is_kept(static_cast<std::size_t>(&fp - fps.data_.data()))) {
        names.push_back(std::string{tt.locations_.ids_[l].view()} + ">" +
                        std::string{tt.locations_.ids_[fp.target()].view()});
      }
    }
  }
  std::sort(begin(names), end(names));
  return names;
}

raptor_state pruned(timetable const& tt,
                    query const& q,
                    transfer_pruning const& p) {
  auto s = raptor_state{};
  one_to_all_with_transfer_pruning(tt, q, p, s);
  return s;
}

// Earliest finished arrival at id over all rounds (empty: unreachable).
std::optional<unixtime_t> arrival(timetable const& tt,
                                  query const& q,
                                  raptor_state const& s,
                                  std::string_view const id) {
  auto best = kInvalid;
  for (auto k = 0U; k != kMaxTransfers + 2U; ++k) {
    best = std::min(best, s.one_to_all_arrivals_[k][to_idx(lidx(tt, id))]);
  }
  if (best == kInvalid) {
    return std::nullopt;
  }
  return delta_to_unix(base_day(tt, std::get<unixtime_t>(q.start_time_)),
                       best);
}

// Vehicle arrivals (tmp_) of a stock search from l ready at t with one ride,
// as unix times (unixtime_t::max(): none).
std::vector<unixtime_t> one_ride(timetable const& tt,
                                 location_idx_t const l,
                                 unixtime_t const t) {
  auto q = query{.start_time_ = t,
                 .start_ = {{l, duration_t{0}, 0U}},
                 .max_transfers_ = 0U,
                 .max_travel_time_ = kMaxTravelTime};
  auto const s = one_to_all<direction::kForward>(tt, nullptr, q);
  auto const tmp = s.get_tmp<0U>();
  auto out = std::vector<unixtime_t>(tt.n_locations(), unixtime_t::max());
  for (auto i = 0U; i != tt.n_locations(); ++i) {
    if (tmp[i][0U] != kInvalid) {
      out[i] = delta_to_unix(base_day(tt, t), tmp[i][0U]);
    }
  }
  return out;
}

// The naive variant (test only): one state. A footpath x -> y is kept if, for
// some start situation, the onward ride after it reaches some stop at the
// earliest arrival there with at most two rides, on foot or by vehicle alike.
transfer_pruning naive_kept_set(timetable const& tt) {
  auto kept = std::vector<std::size_t>{};
  auto const& fps = tt.locations_.footpaths_out_[kDefaultProfile];
  auto const n_days = tt.internal_interval_days().size().count();
  for (auto r = route_idx_t{0U}; r != tt.n_routes(); ++r) {
    auto const seq = tt.route_location_seq_[r];
    for (auto i = 0U; i + 1U < seq.size(); ++i) {
      auto const b = stop{seq[i]}.location_idx();
      for (auto const tr : tt.route_transport_ranges_[r]) {
        for (auto d = 0; d != n_days; ++d) {
          auto const day = day_idx_t{static_cast<std::uint32_t>(d)};
          if (!tt.is_transport_active(tr, day)) {
            continue;
          }
          auto const dep = tt.event_time(transport{tr, day},
                                         static_cast<stop_idx_t>(i),
                                         event_type::kDep);
          auto const v1 = one_ride(tt, b, dep);
          auto q = query{.start_time_ = dep,
                         .start_ = {{b, duration_t{0}, 0U}},
                         .max_transfers_ = 1U,
                         .max_travel_time_ = kMaxTravelTime};
          auto const s = one_to_all<direction::kForward>(tt, nullptr, q);
          for (auto x = location_idx_t{0U}; x != tt.n_locations(); ++x) {
            if (v1[to_idx(x)] == unixtime_t::max() || x >= fps.size()) {
              continue;
            }
            for (auto const& fp : fps[x]) {
              auto const onward =
                  one_ride(tt, fp.target(), v1[to_idx(x)] + fp.duration());
              for (auto z = 0U; z != tt.n_locations(); ++z) {
                auto earliest = kInvalid;
                for (auto k = 0U; k != 3U; ++k) {
                  earliest = std::min(earliest, s.one_to_all_arrivals_[k][z]);
                }
                if (earliest != kInvalid && onward[z] != unixtime_t::max() &&
                    onward[z] == delta_to_unix(base_day(tt, dep), earliest)) {
                  kept.push_back(
                      static_cast<std::size_t>(&fp - fps.data_.data()));
                }
              }
            }
          }
        }
      }
    }
  }
  return kept_set(tt, kept);
}

// The named case. A walker reaches Z (T1 to W, walk W~Z: 10:10) before the
// vehicle does (T1 to X, walk X~Y, T2 to Z: 10:15). Only the vehicle arrival
// may walk on (Z~Q: 10:18) to board T3 to F. Location indices: X < W.
//
//   T1 (R1): A 10:00 -> X 10:05 -> W 10:07
//   T2 (R2): Y 10:10 -> Z 10:15
//   T3 (R3): Q 10:20 -> F 10:40
std::string walker_first_feed() {
  return feed({{"A", 50.0, 6.0},
               {"X", 50.1, 6.0},
               {"Y", 50.2, 6.0},
               {"W", 50.3, 6.0},
               {"Z", 50.4, 6.0},
               {"Q", 50.5, 6.0},
               {"F", 50.6, 6.0}},
              {{"T1", "R1", {{"A", "10:00"}, {"X", "10:05"}, {"W", "10:07"}}},
               {"T2", "R2", {{"Y", "10:10"}, {"Z", "10:15"}}},
               {"T3", "R3", {{"Q", "10:20"}, {"F", "10:40"}}}},
              "");
}

std::vector<walk> walker_first_walks() {
  return {{"X", "Y", 2}, {"W", "Z", 3}, {"Z", "Q", 3}};
}

}  // namespace

TEST(transfer_pruning, walker_first_keeps_the_vehicle_arrival) {
  auto const tt = load_feeds_with_walks({walker_first_feed()},
                                        walker_first_walks());
  auto const q = make_query(tt, {{"A", 0}}, at("10:00"));
  auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
  ASSERT_EQ(arrival(tt, q, stock, "Z"), at("10:10"));  // the walker
  ASSERT_EQ(arrival(tt, q, stock, "F"), at("10:40"));  // via Z by vehicle

  auto const p = compute_transfer_pruning(tt, {.n_threads_ = 2U});
  EXPECT_EQ((std::vector<std::string>{"X>Y", "Z>Q"}), kept_names(tt, p));
  EXPECT_EQ(0U, p.n_kept_for_safety_);
  auto const s = pruned(tt, q, p);
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_, s.one_to_all_arrivals_.entries_);
  EXPECT_EQ(arrival(tt, q, s, "F"), at("10:40"));

  // The naive variant drops X ~ Y (its onward ride reaches Z after the
  // walker) and loses F.
  auto const naive = naive_kept_set(tt);
  EXPECT_FALSE(naive.is_kept(fp_index(tt, "X", "Y")));
  auto const ns = pruned(tt, q, naive);
  EXPECT_NE(stock.one_to_all_arrivals_.entries_,
            ns.one_to_all_arrivals_.entries_);
  EXPECT_EQ(arrival(tt, q, ns, "F"), std::nullopt);
  EXPECT_EQ(arrival(tt, q, ns, "Z"), at("10:10"));  // arrivals stay
}

TEST(transfer_pruning, independent_check_agrees) {
  auto const tt = load_feeds_with_walks({walker_first_feed()},
                                        walker_first_walks());
  auto const p = compute_transfer_pruning(tt, {.n_threads_ = 2U});
  auto const c = check_transfer_pruning(tt, p, 200U, 7U, 2U);
  EXPECT_EQ(200U, c.n_start_situations_);
  EXPECT_LT(0U, c.n_needed_);
  EXPECT_EQ(0U, c.n_needed_not_kept_);
  EXPECT_EQ(0U, c.n_threshold_disagrees_);
  EXPECT_EQ(0U, c.n_below_two_ride_optimum_);
  EXPECT_LT(0U, c.n_ready_compared_);
  EXPECT_EQ(0U, c.n_ready_disagrees_);
  EXPECT_EQ(0U, c.n_in_time_board_later_);
  EXPECT_EQ(0U, c.n_dropped_without_earlier_way_);

  // The check fails a kept set without X ~ Y.
  auto broken = p;
  broken.kept_.set(static_cast<bitvec::size_type>(fp_index(tt, "X", "Y")),
                   false);
  auto const cb = check_transfer_pruning(tt, broken, 200U, 7U, 2U);
  EXPECT_LT(0U, cb.n_needed_not_kept_);
  EXPECT_LT(0U, cb.n_dropped_without_earlier_way_);
  EXPECT_LT(0U, cb.n_in_time_board_later_);
}

// The boarding label is separate from the arrival label. X1 is relaxed before
// X2 (smaller index). X1 ~ Y gives Y at 10:07, X2 ~ Y at 10:11. With a kept
// set without X1 ~ Y, Y must still be boarded from 10:11 (TL: G 10:30) though
// the arrival at Y (10:07) is earlier than that.
//
//   T1 (R1): A 10:00 -> X1 10:05 -> X2 10:06
//   TE (R2): Y 10:08 -> G 10:20
//   TL (R2): Y 10:12 -> G 10:30
TEST(transfer_pruning, boarding_label_is_separate) {
  auto const tt = load_feeds_with_walks(
      {feed({{"A", 50.0, 6.0},
             {"X1", 50.1, 6.0},
             {"X2", 50.2, 6.0},
             {"Y", 50.3, 6.0},
             {"G", 50.4, 6.0}},
            {{"T1", "R1", {{"A", "10:00"}, {"X1", "10:05"}, {"X2", "10:06"}}},
             {"TE", "R2", {{"Y", "10:08"}, {"G", "10:20"}}},
             {"TL", "R2", {{"Y", "10:12"}, {"G", "10:30"}}}},
            "")},
      {{"X1", "Y", 2}, {"X2", "Y", 5}});
  auto const q = make_query(tt, {{"A", 0}}, at("10:00"));
  auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
  ASSERT_EQ(arrival(tt, q, stock, "G"), at("10:20"));

  auto const only_x2 = kept_set(tt, {fp_index(tt, "X2", "Y")});
  auto const s = pruned(tt, q, only_x2);
  EXPECT_EQ(arrival(tt, q, s, "Y"), at("10:07"));
  EXPECT_EQ(arrival(tt, q, s, "G"), at("10:30"));

  auto const none = kept_set(tt, {});
  EXPECT_EQ(arrival(tt, q, pruned(tt, q, none), "G"), std::nullopt);

  // The preprocessing keeps both (X2 ~ Y is needed from X1 at 10:05).
  auto const p = compute_transfer_pruning(tt, {});
  EXPECT_EQ((std::vector<std::string>{"X1>Y", "X2>Y"}), kept_names(tt, p));
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
            pruned(tt, q, p).one_to_all_arrivals_.entries_);
}

// Two walks reach Y: 10:07 (X1 ~ Y) and 10:09 (X2 ~ Y); both catch T2 at
// 10:10, so both candidates reach G at its earliest arrival. X2 is reached
// only from A, so only the start situation at A can need X2 ~ Y. The
// end-state rule keeps both (a tie at G). The intermediate rule drops X2 ~ Y:
// the passenger is ready at Y at 10:07 over X1 ~ Y, strictly earlier, with
// the same number of rides. X1 ~ Y is the only way to be ready at Y at 10:07,
// so it stays.
//
//   TA (RA): A 10:00 -> X1 10:05
//   TB (RB): A 10:00 -> X2 10:06
//   T2 (R2): Y 10:10 -> G 10:30
std::string two_walks_feed(std::string_view const x2_arrival) {
  return feed({{"A", 50.0, 6.0},
               {"X1", 50.1, 6.0},
               {"X2", 50.2, 6.0},
               {"Y", 50.3, 6.0},
               {"G", 50.4, 6.0}},
              {{"TA", "RA", {{"A", "10:00"}, {"X1", "10:05"}}},
               {"TB", "RB", {{"A", "10:00"}, {"X2", x2_arrival}}},
               {"T2", "R2", {{"Y", "10:10"}, {"G", "10:30"}}}},
              "");
}

TEST(transfer_pruning, a_later_walk_than_another_footpath_is_dropped) {
  auto const tt = load_feeds_with_walks({two_walks_feed("10:06")},
                                        {{"X1", "Y", 2}, {"X2", "Y", 3}});
  auto const end_state = compute_transfer_pruning(
      tt, {.rule_ = transfer_pruning_rule::kEndState});
  EXPECT_EQ((std::vector<std::string>{"X1>Y", "X2>Y"}),
            kept_names(tt, end_state));
  EXPECT_EQ(1U, end_state.n_needed_[fp_index(tt, "X2", "Y")]);

  auto const p = compute_transfer_pruning(tt, {});
  EXPECT_EQ(transfer_pruning_rule::kIntermediate, p.rule_);
  EXPECT_EQ((std::vector<std::string>{"X1>Y"}), kept_names(tt, p));
  EXPECT_EQ(0U, p.n_needed_[fp_index(tt, "X2", "Y")]);
  EXPECT_EQ(1U, p.n_needed_end_state_[fp_index(tt, "X2", "Y")]);
  EXPECT_EQ(1U, p.n_needed_[fp_index(tt, "X1", "Y")]);
  EXPECT_EQ(2U, p.n_kept_end_state_);

  auto const q = make_query(tt, {{"A", 0}}, at("10:00"));
  auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
  ASSERT_EQ(arrival(tt, q, stock, "G"), at("10:30"));
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
            pruned(tt, q, p).one_to_all_arrivals_.entries_);
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
            pruned(tt, q, end_state).one_to_all_arrivals_.entries_);
}

// A tie at Y keeps both: X2 ~ Y also reaches Y at 10:07.
TEST(transfer_pruning, a_walk_that_ties_at_the_intermediate_state_is_kept) {
  auto const tt = load_feeds_with_walks({two_walks_feed("10:05")},
                                        {{"X1", "Y", 2}, {"X2", "Y", 2}});
  auto const p = compute_transfer_pruning(tt, {});
  EXPECT_EQ((std::vector<std::string>{"X1>Y", "X2>Y"}), kept_names(tt, p));
}

// A same-stop change makes the passenger ready at Y at 10:08 (T1 arrives
// 10:06, transfer time 2 min). The walk X ~ Y reaches Y at 10:10 (5 min) and
// is dropped; at 10:08 (3 min) it ties and is kept.
//
//   T1 (R1): A 10:00 -> X 10:05 -> Y 10:06
//   T2 (R2): Y 10:12 -> G 10:30
std::string same_stop_feed() {
  return feed({{"A", 50.0, 6.0},
               {"X", 50.1, 6.0},
               {"Y", 50.2, 6.0},
               {"G", 50.3, 6.0}},
              {{"T1", "R1", {{"A", "10:00"}, {"X", "10:05"}, {"Y", "10:06"}}},
               {"T2", "R2", {{"Y", "10:12"}, {"G", "10:30"}}}},
              "");
}

TEST(transfer_pruning, a_later_walk_than_a_same_stop_change_is_dropped) {
  auto const tt = load_feeds_with_walks({same_stop_feed()}, {{"X", "Y", 5}});
  EXPECT_EQ((std::vector<std::string>{"X>Y"}),
            kept_names(tt, compute_transfer_pruning(
                               tt, {.rule_ = transfer_pruning_rule::kEndState})));
  auto const p = compute_transfer_pruning(tt, {});
  EXPECT_EQ((std::vector<std::string>{}), kept_names(tt, p));
  EXPECT_EQ(1U, p.n_needed_end_state_[fp_index(tt, "X", "Y")]);

  auto const q = make_query(tt, {{"A", 0}}, at("10:00"));
  auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
  ASSERT_EQ(arrival(tt, q, stock, "G"), at("10:30"));
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
            pruned(tt, q, p).one_to_all_arrivals_.entries_);

  // The check sees the dropped walk and the earlier same-stop change.
  auto const c = check_transfer_pruning(tt, p, 50U, 3U, 2U);
  EXPECT_LT(0U, c.n_dropped_in_time_);
  EXPECT_EQ(0U, c.n_dropped_without_earlier_way_);
  EXPECT_EQ(0U, c.n_needed_not_kept_);
  EXPECT_EQ(0U, c.n_ready_disagrees_);

  auto const tie = load_feeds_with_walks({same_stop_feed()}, {{"X", "Y", 3}});
  EXPECT_EQ((std::vector<std::string>{"X>Y"}),
            kept_names(tie, compute_transfer_pruning(tie, {})));
}

// A walk back to the stop b of the start situation (B at 10:00) arrives
// after D = 10:00, so the start is a strictly earlier way to be ready there.
// Both rules drop it: a trip from b at or after D that reaches z gives a
// one-ride arrival at z, so no trip from b at or after D reaches a stop where
// the second ride helps, and the walk is never in time either.
//
//   T1 (R1): B 10:00 -> X 10:05
//   T2 (R2): B 10:20 -> G 10:40
TEST(transfer_pruning, a_walk_back_to_the_start_is_dropped) {
  auto const tt = load_feeds_with_walks(
      {feed({{"B", 50.0, 6.0}, {"X", 50.1, 6.0}, {"G", 50.2, 6.0}},
            {{"T1", "R1", {{"B", "10:00"}, {"X", "10:05"}}},
             {"T2", "R2", {{"B", "10:20"}, {"G", "10:40"}}}},
            "")},
      {{"X", "B", 3}});
  for (auto const rule : {transfer_pruning_rule::kEndState,
                          transfer_pruning_rule::kIntermediate}) {
    auto const p = compute_transfer_pruning(tt, {.rule_ = rule});
    EXPECT_EQ((std::vector<std::string>{}), kept_names(tt, p));
    auto const q = make_query(tt, {{"B", 0}}, at("10:00"));
    EXPECT_EQ(one_to_all<direction::kForward>(tt, nullptr, q)
                  .one_to_all_arrivals_.entries_,
              pruned(tt, q, p).one_to_all_arrivals_.entries_);
  }
}

// The independent check fails a kept set that keeps the later walk instead
// of the earlier one, though both catch the same trip.
TEST(transfer_pruning, independent_check_fails_a_wrong_intermediate_set) {
  auto const tt = load_feeds_with_walks({two_walks_feed("10:06")},
                                        {{"X1", "Y", 2}, {"X2", "Y", 3}});
  auto const p = compute_transfer_pruning(tt, {});
  auto const c = check_transfer_pruning(tt, p, 50U, 5U, 2U);
  EXPECT_LT(0U, c.n_dropped_in_time_);  // X2 ~ Y, not vacuous
  EXPECT_EQ(0U, c.n_dropped_without_earlier_way_);
  EXPECT_EQ(0U, c.n_needed_not_kept_);
  EXPECT_EQ(0U, c.n_threshold_disagrees_);
  EXPECT_EQ(0U, c.n_ready_disagrees_);
  EXPECT_EQ(0U, c.n_in_time_board_later_);

  auto const wrong = kept_set(tt, {fp_index(tt, "X2", "Y")});
  auto const cw = check_transfer_pruning(tt, wrong, 50U, 5U, 2U);
  EXPECT_LT(0U, cw.n_dropped_without_earlier_way_);
  EXPECT_LT(0U, cw.n_needed_not_kept_);

  // The end-state set drops nothing that is in time.
  auto const end_state = compute_transfer_pruning(
      tt, {.rule_ = transfer_pruning_rule::kEndState});
  auto const ce = check_transfer_pruning(tt, end_state, 50U, 5U, 2U);
  EXPECT_EQ(0U, ce.n_dropped_in_time_);
  EXPECT_EQ(0U, ce.n_needed_not_kept_);
  EXPECT_EQ(0U, ce.n_threshold_disagrees_);
}

// Three rides with two walks between them, each with a later alternative
// that catches the same trip. The intermediate rule keeps only the earlier
// walks; the pruned search still gives the stock search's arrivals, and
// without X1 ~ Y it loses G.
//
//   TA  (RA):  A 10:00 -> X1 10:05        X1 ~ Y 2 min: Y 10:07
//   TB  (RB):  A 10:00 -> X2 10:06        X2 ~ Y 3 min: Y 10:09
//   T2a (R2a): Y 10:12 -> P1 10:20        P1 ~ Q 3 min: Q 10:23
//   T2b (R2b): Y 10:12 -> P2 10:21        P2 ~ Q 4 min: Q 10:25
//   T3  (R3):  Q 10:27 -> G 10:45
TEST(transfer_pruning, three_rides_with_the_intermediate_rule) {
  auto const tt = load_feeds_with_walks(
      {feed({{"A", 50.0, 6.0},
             {"X1", 50.1, 6.0},
             {"X2", 50.2, 6.0},
             {"Y", 50.3, 6.0},
             {"P1", 50.4, 6.0},
             {"P2", 50.5, 6.0},
             {"Q", 50.6, 6.0},
             {"G", 50.7, 6.0}},
            {{"TA", "RA", {{"A", "10:00"}, {"X1", "10:05"}}},
             {"TB", "RB", {{"A", "10:00"}, {"X2", "10:06"}}},
             {"T2a", "R2a", {{"Y", "10:12"}, {"P1", "10:20"}}},
             {"T2b", "R2b", {{"Y", "10:12"}, {"P2", "10:21"}}},
             {"T3", "R3", {{"Q", "10:27"}, {"G", "10:45"}}}},
            "")},
      {{"X1", "Y", 2}, {"X2", "Y", 3}, {"P1", "Q", 3}, {"P2", "Q", 4}});
  auto const p = compute_transfer_pruning(tt, {.n_threads_ = 2U});
  EXPECT_EQ((std::vector<std::string>{"P1>Q", "X1>Y"}), kept_names(tt, p));
  auto const end_state = compute_transfer_pruning(
      tt, {.n_threads_ = 2U, .rule_ = transfer_pruning_rule::kEndState});
  EXPECT_EQ((std::vector<std::string>{"P1>Q", "P2>Q", "X1>Y", "X2>Y"}),
            kept_names(tt, end_state));
  EXPECT_EQ(4U, p.n_kept_end_state_);

  auto n = 0U;
  for (auto const start : {at("09:55"), at("10:00"), at("10:01")}) {
    for (auto const max_tr :
         {std::uint8_t{0U}, std::uint8_t{1U}, std::uint8_t{2U}, kMaxTransfers}) {
      for (auto const& starts :
           std::vector<std::vector<std::pair<std::string_view, int>>>{
               {{"A", 0}}, {{"A", 0}, {"Y", 15}}, {{"Y", 10}}}) {
        auto const q = make_query(tt, starts, start, max_tr);
        auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
        EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
                  pruned(tt, q, p).one_to_all_arrivals_.entries_);
        ++n;
      }
    }
  }
  EXPECT_EQ(3U * 4U * 3U, n);

  auto const q = make_query(tt, {{"A", 0}}, at("10:00"));
  auto const s = pruned(tt, q, p);
  EXPECT_EQ(arrival(tt, q, s, "G"), at("10:45"));
  EXPECT_EQ(s.one_to_all_arrivals_[3U][to_idx(lidx(tt, "G"))],
            one_to_all<direction::kForward>(tt, nullptr, q)
                .one_to_all_arrivals_[3U][to_idx(lidx(tt, "G"))]);
  EXPECT_NE(s.one_to_all_arrivals_[3U][to_idx(lidx(tt, "G"))], kInvalid);
  auto const without = kept_set(tt, {fp_index(tt, "P1", "Q")});
  EXPECT_EQ(arrival(tt, q, pruned(tt, q, without), "G"), std::nullopt);

  auto const c = check_transfer_pruning(tt, p, 100U, 13U, 2U);
  EXPECT_LT(0U, c.n_dropped_in_time_);
  EXPECT_EQ(0U, c.n_dropped_without_earlier_way_);
  EXPECT_EQ(0U, c.n_needed_not_kept_);
  EXPECT_EQ(0U, c.n_threshold_disagrees_);
  EXPECT_EQ(0U, c.n_ready_disagrees_);
  EXPECT_EQ(0U, c.n_in_time_board_later_);
}

TEST(transfer_pruning, other_settings_are_refused) {
  auto const tt = load_feeds_with_walks({walker_first_feed()},
                                        walker_first_walks());
  auto const p = compute_transfer_pruning(tt, {});
  auto q = make_query(tt, {{"A", 0}}, at("10:00"));
  q.allowed_claszes_ = 1U;
  EXPECT_ANY_THROW(pruned(tt, q, p));
  q = make_query(tt, {{"A", 0}}, at("10:00"));
  q.transfer_time_settings_ = {.default_ = false, .factor_ = 2.0F};
  EXPECT_ANY_THROW(pruned(tt, q, p));
  q = make_query(tt, {{"A", 0}}, at("10:00"));
  q.require_bike_transport_ = true;
  EXPECT_ANY_THROW(pruned(tt, q, p));
}

// Arrivals equal the stock search's for many queries on a feed with loops,
// several days, a trip over midnight, a same-stop change and walks that are
// needed only by the vehicle arrival.
TEST(transfer_pruning, same_arrivals_as_stock) {
  auto const tt = load_feeds_with_walks(
      {feed({{"A", 50.0, 6.0},
             {"X", 50.1, 6.0},
             {"Y", 50.2, 6.0},
             {"W", 50.3, 6.0},
             {"Z", 50.4, 6.0},
             {"Q", 50.5, 6.0},
             {"F", 50.6, 6.0},
             {"L1", 51.0, 6.0},
             {"L2", 51.1, 6.0},
             {"N", 51.2, 6.0}},
            {{"T1",
              "R1",
              {{"A", "10:00"}, {"X", "10:05"}, {"W", "10:07"}},
              "",
              0U,
              2U},
             {"T1L",
              "R1",
              {{"A", "10:30"}, {"X", "10:35"}, {"W", "10:37"}},
              "",
              0U,
              2U},
             {"T2", "R2", {{"Y", "10:10"}, {"Z", "10:15"}}, "", 0U, 2U},
             {"T2L", "R2", {{"Y", "10:40"}, {"Z", "10:45"}}, "", 0U, 2U},
             {"T3", "R3", {{"Q", "10:20"}, {"F", "10:40"}}, "", 0U, 2U},
             {"T3L", "R3", {{"Q", "10:50"}, {"F", "11:10"}}, "", 0U, 2U},
             {"TW", "RW", {{"W", "10:08"}, {"F", "10:50"}}},
             {"TZ", "RZ", {{"Z", "10:17"}, {"L1", "10:30"}}},
             {"TL",
              "RL",
              {{"L1", "10:31"},
               {"L2", "10:35"},
               {"L1", "10:39"},
               {"N", "10:45"}}},
             {"TN", "RN", {{"F", "23:50"}, {"N", "24:20"}}},
             {"TM", "RM", {{"N", "24:30"}, {"A", "24:50"}}, "", 0U, 2U}},
            "")},
      {{"X", "Y", 2},
       {"W", "Z", 3},
       {"Z", "Q", 3},
       {"L2", "Q", 4},
       {"F", "N", 15},
       {"N", "A", 9}},
      2);
  for (auto const rule : {transfer_pruning_rule::kEndState,
                          transfer_pruning_rule::kIntermediate}) {
    auto const p =
      compute_transfer_pruning(tt, {.n_threads_ = 3U, .rule_ = rule});
    EXPECT_LT(p.n_kept_, p.n_footpaths_);
    EXPECT_LE(p.n_kept_, p.n_kept_end_state_);
    auto n = 0U;
    for (auto const start :
         {at("09:50"), at("10:00"), at("10:05"), at("10:30"), at("10:31"),
          at("23:45"), at("10:00") + date::days{1}}) {
      for (auto const max_tr :
           {std::uint8_t{0U}, std::uint8_t{1U}, std::uint8_t{2U}, kMaxTransfers}) {
        for (auto const& starts :
             std::vector<std::vector<std::pair<std::string_view, int>>>{
                 {{"A", 0}},
                 {{"A", 0}, {"L1", 20}},
                 {{"X", 3}, {"W", 1}},
                 {{"F", 0}}}) {
          auto const q = make_query(tt, starts, start, max_tr);
          auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
          EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
                    pruned(tt, q, p).one_to_all_arrivals_.entries_);
          ++n;
        }
      }
    }
    EXPECT_EQ(7U * 4U * 4U, n);
    auto const c = check_transfer_pruning(tt, p, 300U, 11U, 3U);
    EXPECT_EQ(0U, c.n_needed_not_kept_);
    EXPECT_EQ(0U, c.n_threshold_disagrees_);
    EXPECT_EQ(0U, c.n_below_two_ride_optimum_);
    EXPECT_EQ(0U, c.n_ready_disagrees_);
    EXPECT_EQ(0U, c.n_in_time_board_later_);
    EXPECT_EQ(0U, c.n_dropped_without_earlier_way_);
  }
}
