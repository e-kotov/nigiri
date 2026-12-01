#include "gtest/gtest.h"

#include <chrono>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "fmt/format.h"

#include "nigiri/for_each_meta.h"
#include "nigiri/routing/limits.h"
#include "nigiri/routing/one_to_all.h"
#include "nigiri/routing/query.h"
#include "nigiri/routing/raptor/raptor.h"
#include "nigiri/routing/transfer_time_settings.h"
#include "nigiri/routing/transfers.h"
#include "nigiri/timetable.h"

#include "../transfer_rules_util.h"

// Predecessors of the one-to-all search (one_to_all_with_predecessors): every
// arrival of the search is explained by a chain of recorded parents that is
// checked here against the timetable, independently of the recorder. Feeds
// run on 2019-05-01 in Europe/Berlin; default transfer time 2 min.

using namespace nigiri;
using namespace nigiri::routing;
using nigiri::test::at;
using nigiri::test::feed;
using nigiri::test::lidx;
using nigiri::test::load_feeds;

namespace {

constexpr auto const kInvalid = kInvalidDelta<direction::kForward>;

date::sys_days base_day(timetable const& tt, unixtime_t const start) {
  auto const base = std::chrono::duration_cast<date::days>(
      std::chrono::round<date::days>(start) - tt.internal_interval().from_);
  return tt.internal_interval_days().from_ + base;
}

struct checked {
  unsigned arrivals_{};  // valid one_to_all arrivals checked
  unsigned bad_{};  // arrivals whose chain does not hold
  std::vector<std::string> errors_{};
};

// Reads the chain of the arrival at location l in round k and checks every
// link against the timetable. Returns the itinerary as text (empty if a link
// does not hold; the reason is in c.errors_).
std::string chain(timetable const& tt,
                  query const& q,
                  raptor_state const& s,
                  location_idx_t const l,
                  unsigned const k,
                  checked& c) {
  auto const& p = s.one_to_all_preds_;
  auto const n = s.n_locations_;
  auto const* const rt = s.round_times_storage_.data();
  auto const start = std::get<unixtime_t>(q.start_time_);
  auto const day = base_day(tt, start);
  auto const name = [&](location_idx_t const x) {
    return std::string{tt.locations_.ids_[x].view()};
  };
  auto const fail = [&](std::string const& msg) {
    c.errors_.push_back(fmt::format("{}@{}: {}", name(l), k, msg));
    return std::string{};
  };

  auto const arr = s.one_to_all_arrivals_[k][to_idx(l)];
  auto const a = p.arrival_[k][to_idx(l)];
  if (tt.locations_.get_base_idx(a.src_) != l) {
    return fail("arrival source with another base");
  }

  // Walk label (round_times_) at x in round r: its time and text.
  std::function<std::optional<std::pair<delta_t, std::string>>(location_idx_t,
                                                               unsigned)>
      walk;
  // Ride label (tmp_ set in round r) at x.
  auto const ride =
      [&](location_idx_t const x,
          unsigned const r) -> std::optional<std::pair<delta_t, std::string>> {
    if (r == 0U) {
      fail("ride in round 0");
      return std::nullopt;
    }
    auto const rp = p.ride_[r][to_idx(x)];
    auto const route = tt.transport_route_[rp.t_];
    auto const seq = tt.route_location_seq_[route];
    if (!(rp.board_ < rp.alight_ && rp.alight_ < seq.size())) {
      fail("board/alight order");
      return std::nullopt;
    }
    auto const bs = stop{seq[rp.board_]};
    auto const as = stop{seq[rp.alight_]};
    if (as.location_idx() != x || !bs.in_allowed() || !as.out_allowed()) {
      fail("ride does not alight here or is not allowed");
      return std::nullopt;
    }
    if (!tt.is_transport_active(rp.t_, rp.day_)) {
      fail("transport not active");
      return std::nullopt;
    }
    auto const t = transport{rp.t_, rp.day_};
    auto const dep =
        unix_to_delta(day, tt.event_time(t, rp.board_, event_type::kDep));
    auto const at_alight =
        unix_to_delta(day, tt.event_time(t, rp.alight_, event_type::kArr));
    auto const parent = walk(bs.location_idx(), r - 1U);
    if (!parent.has_value()) {
      return std::nullopt;
    }
    if (parent->first > dep) {
      fail("boarding before the arrival at the boarding stop");
      return std::nullopt;
    }
    return std::pair{
        at_alight,
        fmt::format(
            "{} {}({}>{})", parent->second,
            tt.trip_id_strings_
                [tt.merged_trips_[tt.transport_to_trip_section_[rp.t_].front()]
                     .front()]
                    .view(),
            name(bs.location_idx()), name(x))};
  };
  walk =
      [&](location_idx_t const x,
          unsigned const r) -> std::optional<std::pair<delta_t, std::string>> {
    auto const v = rt[static_cast<std::size_t>(r) * n + to_idx(x)];
    if (v == kInvalid) {
      fail(fmt::format("parent {}@{} without an arrival", name(x), r));
      return std::nullopt;
    }
    if (r == 0U) {
      auto found = false;
      for (auto const& o : q.start_) {
        for_each_meta(tt, rt_virts(nullptr, q.prf_idx_), q.start_match_mode_,
                      o.target(), [&](location_idx_t const m) {
                        found |= m == x &&
                                 unix_to_delta(day, start + o.duration()) == v;
                      });
      }
      if (!found) {
        fail("round 0 arrival without a start");
        return std::nullopt;
      }
      return std::pair{v, fmt::format("[{}]", name(x))};
    }
    auto const wp = p.walk_[r][to_idx(x)];
    if (wp.ride_round_ != r) {
      fail("walk from a ride of another round");
      return std::nullopt;
    }
    auto const from = ride(wp.from_, wp.ride_round_);
    if (!from.has_value()) {
      return std::nullopt;
    }
    auto const& tts = q.transfer_time_settings_;
    if (wp.kind_ == one_to_all_walk_pred::kTransfer) {
      auto const tr = get_transfer_time(tt, nullptr, x);
      if (wp.from_ != x || tr == kNoTransferAllowed ||
          clamp(from->first + adjusted_transfer_time(
                                  tts, static_cast<int>(tr.count()))) != v) {
        fail("transfer does not give the round time");
        return std::nullopt;
      }
      return std::pair{v, fmt::format("{} x", from->second)};
    }
    auto ok = false;
    for (auto const& fp : tt.locations_.footpaths_out_[q.prf_idx_][wp.from_]) {
      ok |= fp.target() == x &&
            clamp(from->first +
                  adjusted_transfer_time(
                      tts, static_cast<int>(fp.duration().count()))) == v;
    }
    if (!ok) {
      fail("footpath does not give the round time");
      return std::nullopt;
    }
    return std::pair{v, fmt::format("{} ~{}", from->second, name(x))};
  };

  auto const r = a.by_walk_ ? walk(a.src_, k) : ride(a.src_, a.round_);
  if (!r.has_value()) {
    return {};
  }
  if (!a.by_walk_ && a.round_ != k) {
    return fail("arrival from a ride of another round");
  }
  if (r->first != arr) {
    return fail(fmt::format("rebuilt {} != search {}", r->first, arr));
  }
  return r->second;
}

// Every valid (finished) one-to-all arrival in rounds >= 1.
checked check_all(timetable const& tt, query const& q, raptor_state const& s) {
  auto c = checked{};
  for (auto k = 1U; k != kMaxTransfers + 2U; ++k) {
    for (auto l = 0U; l != s.n_locations_; ++l) {
      if (s.one_to_all_arrivals_[k][l] == kInvalid) {
        continue;
      }
      ++c.arrivals_;
      if (chain(tt, q, s, location_idx_t{l}, k, c).empty()) {
        ++c.bad_;
      }
    }
  }
  return c;
}

query make_query(timetable const& tt,
                 std::vector<std::pair<std::string_view, int>> const& starts,
                 std::string_view const hhmm,
                 std::uint8_t const max_transfers = kMaxTransfers,
                 duration_t const max_travel = kMaxTravelTime) {
  auto q = query{.start_time_ = at(hhmm),
                 .max_transfers_ = max_transfers,
                 .max_travel_time_ = max_travel};
  for (auto const& [id, minutes] : starts) {
    q.start_.push_back({lidx(tt, id), duration_t{minutes}, 0U});
  }
  return q;
}

// The arrivals with predecessors are those of the stock search.
void expect_same_arrivals(timetable const& tt, query const& q) {
  auto const stock = one_to_all<direction::kForward>(tt, nullptr, q);
  auto const preds = one_to_all_with_predecessors(tt, q);
  EXPECT_EQ(stock.one_to_all_arrivals_.entries_,
            preds.one_to_all_arrivals_.entries_);
}

std::string chain_of(timetable const& tt,
                     query const& q,
                     raptor_state const& s,
                     std::string_view const id,
                     unsigned const k) {
  auto c = checked{};
  auto const r = chain(tt, q, s, lidx(tt, id), k, c);
  for (auto const& e : c.errors_) {
    ADD_FAILURE() << e;
  }
  return r;
}

// A -T1-> B, change at B (2 min), B -T2-> C; footpath B ~ B2 (beeline) and
// B2 -T3-> D. Later round improves X (round 1 by TS 10:30, round 2 via M at
// 10:20); TX leaves X at 10:33 and is reached only from the round 1 arrival
// plus the transfer (10:32): Y's round 2 chain must use TS although the ride
// arrival at X was overwritten by round 2. TL runs the loop L1 -> L2 -> L1
// -> L3 (L1 visited twice).
std::string tie_feed() {
  return feed(
      {{"A", 50.0, 6.0},
       {"B", 50.1, 6.0},
       {"B2", 50.1001, 6.0},
       {"C", 50.2, 6.0},
       {"D", 50.3, 6.0},
       {"E", 50.4, 6.0},
       {"M", 51.0, 6.0},
       {"X", 51.1, 6.0},
       {"Y", 51.2, 6.0},
       {"L1", 52.0, 6.0},
       {"L2", 52.1, 6.0},
       {"L3", 52.2, 6.0}},
      {{"T1", "R1", {{"A", "10:00"}, {"B", "10:10"}}},
       {"T2", "R2", {{"B", "10:15"}, {"C", "10:30"}}},
       {"T3", "R3", {{"B2", "10:20"}, {"D", "10:40"}}},
       // Two trips of different routes reach E at the same minute.
       {"TE1", "RE1", {{"C", "10:35"}, {"E", "10:50"}}},
       {"TE2", "RE2", {{"D", "10:42"}, {"E", "10:50"}}},
       {"TS", "RS", {{"A", "10:00"}, {"X", "10:30"}}},
       {"TF1", "RF1", {{"A", "10:00"}, {"M", "10:05"}}},
       {"TF2", "RF2", {{"M", "10:08"}, {"X", "10:20"}}},
       {"TX", "RX", {{"X", "10:33"}, {"Y", "11:00"}}},
       {"TA", "RA", {{"A", "10:01"}, {"L1", "10:10"}}},
       {"TL",
        "RL",
        {{"L1", "10:15"}, {"L2", "10:20"}, {"L1", "10:25"}, {"L3", "10:30"}}},
       // After midnight (next service day of the feed is not loaded): a
       // trip leaving late reaches Y the same evening.
       {"TN", "RN", {{"Y", "23:50"}, {"E", "23:58"}}}},
      "");
}

}  // namespace

TEST(one_to_all_preds, same_arrivals_and_valid_chains) {
  auto const tt = load_feeds({tie_feed()});
  for (auto const& hhmm : {"09:55", "10:00", "10:01", "10:30", "23:00"}) {
    for (auto const max_tr : {std::uint8_t{0U}, std::uint8_t{1U},
                              std::uint8_t{2U}, kMaxTransfers}) {
      auto const q = make_query(tt, {{"A", 0}, {"L1", 7}}, hhmm, max_tr);
      expect_same_arrivals(tt, q);
      auto const s = one_to_all_with_predecessors(tt, q);
      auto const c = check_all(tt, q, s);
      EXPECT_EQ(0U, c.bad_) << hhmm << " " << static_cast<int>(max_tr) << ": "
                            << (c.errors_.empty() ? "" : c.errors_.front());
      if (std::string_view{hhmm} == "10:00" && max_tr == kMaxTransfers) {
        EXPECT_LT(10U, c.arrivals_);
      }
    }
  }
}

TEST(one_to_all_preds, itineraries) {
  auto const tt = load_feeds({tie_feed()});
  auto const q = make_query(tt, {{"A", 0}}, "10:00");
  auto const s = one_to_all_with_predecessors(tt, q);
  EXPECT_EQ("[A] T1(A>B)", chain_of(tt, q, s, "B", 1U));
  EXPECT_EQ("[A] T1(A>B) x T2(B>C)", chain_of(tt, q, s, "C", 2U));
  EXPECT_EQ("[A] T1(A>B) ~B2 T3(B2>D)", chain_of(tt, q, s, "D", 2U));
  // Round 1 at X by TS; round 2 improves X via M.
  EXPECT_EQ("[A] TS(A>X)", chain_of(tt, q, s, "X", 1U));
  EXPECT_EQ("[A] TF1(A>M) x TF2(M>X)", chain_of(tt, q, s, "X", 2U));
  // Y uses the round 1 arrival at X, whose ride was overwritten in round 2.
  EXPECT_EQ("[A] TS(A>X) x TX(X>Y)", chain_of(tt, q, s, "Y", 2U));
  // Tie at E (10:50 by TE1 and TE2, both round 3): whichever ride the search
  // kept, the chain must be one of the two and valid.
  auto const e = chain_of(tt, q, s, "E", 3U);
  EXPECT_TRUE(e == "[A] T1(A>B) x T2(B>C) x TE1(C>E)" ||
              e == "[A] T1(A>B) ~B2 T3(B2>D) x TE2(D>E)")
      << e;
}

TEST(one_to_all_preds, loop_route) {
  auto const tt = load_feeds({tie_feed()});
  auto const q = make_query(tt, {{"L1", 0}}, "10:14");
  auto const s = one_to_all_with_predecessors(tt, q);
  EXPECT_EQ("[L1] TL(L1>L3)", chain_of(tt, q, s, "L3", 1U));
  // The trip passes L1 twice; Nigiri re-boards the same trip at the later
  // visit (it keeps a candidate that does not leave later), so the recorded
  // boarding is stop index 2.
  auto const& rp = s.one_to_all_preds_.ride_[1U][to_idx(lidx(tt, "L3"))];
  EXPECT_EQ(2U, rp.board_);
  EXPECT_EQ(3U, rp.alight_);
}

TEST(one_to_all_preds, virtual_locations_count_at_base) {
  // Transfer rules make virtual locations below U (see transfer_rules_util).
  auto const tt =
      load_feeds({nigiri::test::network("S1,S1,2,120,,,,\n"
                                        "S1,S1,2,60,RF,RH,,\n")});
  for (auto const& hhmm : {"09:50", "10:00", "11:50"}) {
    auto const q = make_query(tt, {{"A", 0}, {"A2", 0}}, hhmm);
    expect_same_arrivals(tt, q);
    auto const s = one_to_all_with_predecessors(tt, q);
    auto const c = check_all(tt, q, s);
    EXPECT_EQ(0U, c.bad_) << (c.errors_.empty() ? "" : c.errors_.front());
    EXPECT_LT(3U, c.arrivals_);
  }
}

TEST(one_to_all_preds, travel_time_cap) {
  auto const tt = load_feeds({tie_feed()});
  // 25 min: B (10:10) and M are within, C (10:30) is not.
  auto const q =
      make_query(tt, {{"A", 0}}, "10:00", kMaxTransfers, duration_t{25});
  expect_same_arrivals(tt, q);
  auto const s = one_to_all_with_predecessors(tt, q);
  auto const c = check_all(tt, q, s);
  EXPECT_EQ(0U, c.bad_) << (c.errors_.empty() ? "" : c.errors_.front());
  EXPECT_EQ(kInvalid, s.one_to_all_arrivals_[2U][to_idx(lidx(tt, "C"))]);
  EXPECT_EQ("[A] T1(A>B)", chain_of(tt, q, s, "B", 1U));
}

// A state reused across searches (as the accessibility tool does) keeps the
// predecessors of earlier searches; they must never be read. Poisoned
// storage between searches gives the same chains as a fresh state.
TEST(one_to_all_preds, reused_state_equals_fresh) {
  auto const tt = load_feeds({tie_feed()});
  auto const chains = [&](query const& q, raptor_state const& s) {
    auto out = std::vector<std::string>{};
    auto c = checked{};
    for (auto k = 1U; k != kMaxTransfers + 2U; ++k) {
      for (auto l = 0U; l != s.n_locations_; ++l) {
        if (s.one_to_all_arrivals_[k][l] != kInvalid) {
          out.push_back(fmt::format("{}@{}: {}", l, k,
                                    chain(tt, q, s, location_idx_t{l}, k, c)));
        }
      }
    }
    EXPECT_EQ(0U, c.bad_) << (c.errors_.empty() ? "" : c.errors_.front());
    return out;
  };
  auto const queries = std::vector<query>{
      make_query(tt, {{"A", 0}}, "10:00"), make_query(tt, {{"L1", 0}}, "10:14"),
      make_query(tt, {{"B", 3}, {"M", 0}}, "10:05"),
      make_query(tt, {{"A", 0}}, "10:00", 1U)};
  auto reused = raptor_state{};
  for (auto const poison : {false, true}) {
    for (auto const& q : queries) {
      if (poison && !reused.one_to_all_preds_.ride_.entries_.empty()) {
        auto& p = reused.one_to_all_preds_;
        for (auto& x : p.ride_.entries_) {
          x = {transport_idx_t{1U}, day_idx_t{1U}, 0U, 1U};
        }
        for (auto& x : p.walk_.entries_) {
          x = {location_idx_t{0U}, 0U, 1U, one_to_all_walk_pred::kFootpath};
        }
        for (auto& x : p.arrival_.entries_) {
          x = {location_idx_t{0U}, 0U, 1U, false};
        }
        utl::fill(p.tmp_round_, std::uint8_t{1U});
      }
      one_to_all_with_predecessors(tt, q, reused);
      auto const fresh = one_to_all_with_predecessors(tt, q);
      EXPECT_EQ(fresh.one_to_all_arrivals_.entries_,
                reused.one_to_all_arrivals_.entries_);
      EXPECT_EQ(chains(q, fresh), chains(q, reused));
    }
  }
}

// Negative controls: a corrupted parent must be detected by the check.
TEST(one_to_all_preds, corrupted_parents_are_detected) {
  auto const tt = load_feeds({tie_feed()});
  auto const q = make_query(tt, {{"A", 0}}, "10:00");
  auto const y = to_idx(lidx(tt, "Y"));
  auto const x = to_idx(lidx(tt, "X"));
  auto const c_ = to_idx(lidx(tt, "C"));
  auto const corrupt = std::vector<std::function<void(raptor_state&)>>{
      // Y's walk-free arrival from the round 2 ride at X (the overwritten
      // tmp_ value, i.e. a single-row ride storage).
      [&](raptor_state& s) {
        s.one_to_all_preds_.ride_[1U][x] = s.one_to_all_preds_.ride_[2U][x];
      },
      // Boarding index moved.
      [&](raptor_state& s) { ++s.one_to_all_preds_.ride_[2U][y].board_; },
      // Arrival source round.
      [&](raptor_state& s) { s.one_to_all_preds_.arrival_[2U][y].round_ = 1U; },
      // Walk from the wrong location.
      [&](raptor_state& s) {
        s.one_to_all_preds_.walk_[1U][x].from_ = location_idx_t{c_};
      },
      // Transfer read as footpath.
      [&](raptor_state& s) {
        s.one_to_all_preds_.walk_[1U][x].kind_ =
            one_to_all_walk_pred::kFootpath;
      }};
  for (auto i = 0U; i != corrupt.size(); ++i) {
    auto s = one_to_all_with_predecessors(tt, q);
    ASSERT_EQ(0U, check_all(tt, q, s).bad_);
    corrupt[i](s);
    EXPECT_LT(0U, check_all(tt, q, s).bad_) << "corruption " << i;
  }
}

TEST(one_to_all_preds, contract_is_enforced) {
  auto const tt = load_feeds({tie_feed()});
  auto const q = make_query(tt, {{"A", 0}}, "10:00");
  auto state = raptor_state{};
  auto is_dest = bitvec{tt.n_locations()};
  auto is_via = std::array<bitvec, kMaxVias>{};
  auto dist = std::vector<std::uint16_t>{};
  auto lb = std::vector<std::uint16_t>(tt.n_locations(), 0U);
  auto const make = [&]() {
    return raptor<direction::kForward, false, 0U, search_mode::kOneToAll, true>{
        tt,
        nullptr,
        state,
        is_dest,
        is_via,
        dist,
        q.td_dest_,
        lb,
        q.via_stops_,
        day_idx_t{0U},
        q.allowed_claszes_,
        false,
        false,
        false,
        false,
        q.transfer_time_settings_,
        q.prf_idx_};
  };
  {  // Two start times on one raptor (range search) are refused.
    auto r = make();
    r.next_start_time();
    EXPECT_ANY_THROW(r.next_start_time());
  }
  {  // Destinations are refused.
    is_dest.set(0U, true);
    EXPECT_ANY_THROW(make());
  }
}
