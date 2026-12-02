#pragma once

#include <cstdint>
#include <vector>

#include "nigiri/routing/clasz_mask.h"
#include "nigiri/routing/transfer_time_settings.h"
#include "nigiri/types.h"

namespace nigiri {
struct timetable;
}

namespace nigiri::routing {

// Opt-in pruning of the footpaths a forward one-to-all search may board after
// (raptor<kForward, false, 0, kOneToAll, false, true>).
//
// Credit: this is an independent implementation, in Nigiri's own types, of
// the idea of the state-aware one-hop shortcut search in pull request 3 of
// andrii-rohovyi/PublicTransitRoutingWithUnlimitedTransfer (revision
// 804ae7d15827aaddd975c3b60dcc87bc6b808989, MIT licence). No code was taken
// from it.
//
// A footpath x -> y has two uses in the search: the time it gives at y is an
// arrival the search reports (never pruned), and it lets the next round board
// at y. Only the second use is pruned: with the option, y is marked for
// boarding only by a start, a same-stop change or a footpath of the kept set.
//
// The kept set holds every footpath that some optimal two-ride stretch needs
// between its rides. A start situation is a passenger ready to board at stop b
// at an instant D at which a vehicle departs there (every departure, every
// day of the timetable). Let V1(z) be the earliest vehicle arrival at z with
// one ride and T2(z) the earliest with at most two rides (both as the stock
// search computes them from b at D). The candidate of footpath x -> y rides
// to x (arriving V1(x)), walks to y, and rides on from y.
//
// - End-state rule (transfer_pruning_rule::kEndState): the footpath is kept
//   if, for some start situation and some stop z with T2(z) < V1(z), the
//   candidate reaches z by vehicle at T2(z) (ties keep). Comparing vehicle
//   arrivals with vehicle arrivals matters: an arrival on foot may not walk
//   on, so an earlier walker at z must not displace the vehicle arrival there.
// - Intermediate rule (kIntermediate, the default): as the end-state rule,
//   but only a candidate that makes the passenger ready at y at R1(y) counts.
//   R1(y) is the earliest instant at which the passenger is ready to board at
//   y with at most one ride: D if y is b, the one-ride arrival at y plus y's
//   transfer time, or the one-ride arrival at any x' plus any footpath x' ->
//   y of the profile (kept or not). Ties keep. A walk that reaches y later is
//   replaced by the way that reaches y at R1(y), which is the start, a
//   same-stop change or a footpath that this rule keeps.
enum class transfer_pruning_rule : std::uint8_t { kEndState, kIntermediate };

struct transfer_pruning {
  bool is_kept(std::size_t const fp_idx) const { return kept_.test(fp_idx); }

  // Same timetable (footpath count of the profile) and settings.
  bool matches(timetable const&,
               profile_idx_t,
               clasz_mask_t allowed_claszes,
               transfer_time_settings const&) const;

  profile_idx_t prf_idx_{0U};
  clasz_mask_t allowed_claszes_{all_clasz_allowed()};
  transfer_time_settings transfer_time_settings_{};
  transfer_pruning_rule rule_{transfer_pruning_rule::kIntermediate};
  std::size_t n_footpaths_{0U};

  // Indexed like tt.locations_.footpaths_out_[prf_idx_].data_.
  bitvec kept_;

  // Per footpath: the number of start situations that need it under rule_,
  // and under the end-state rule (saturating). Equal for kEndState.
  std::vector<std::uint32_t> n_needed_;
  std::vector<std::uint32_t> n_needed_end_state_;

  // Statistics of the preprocessing.
  std::uint64_t n_start_situations_{0U};
  std::uint64_t n_kept_{0U};
  std::uint64_t n_kept_for_safety_{0U};  // footpaths from or to virtual stops
  std::uint64_t n_kept_end_state_{0U};  // kept by the end-state rule (with
                                        // the same safety footpaths)
  double wall_seconds_{0.0};
  double thread_seconds_{0.0};
};

struct transfer_pruning_settings {
  profile_idx_t prf_idx_{0U};
  clasz_mask_t allowed_claszes_{all_clasz_allowed()};
  transfer_time_settings transfer_time_settings_{};
  unsigned n_threads_{1U};
  transfer_pruning_rule rule_{transfer_pruning_rule::kIntermediate};
};

transfer_pruning compute_transfer_pruning(timetable const&,
                                          transfer_pruning_settings const&);

// Independent check of the kept set on sampled start situations: for every
// footpath from a stop with a one-ride arrival, the candidate's onward rides
// are computed by a separate one-ride search from y at the candidate's arrival
// on foot. The candidate is in time if one of them reaches a stop z at T2(z) <
// V1(z). Under the intermediate rule it is needed if it is in time and its
// walk reaches y at R1(y) as Nigiri's stock search writes it after one round
// (round times of rounds 0 and 1); under the end-state rule it is needed if
// it is in time. Every needed footpath must be kept.
//
// The check also runs the pruned search for one round from the same start
// situation with the kept set under test. For every footpath that is in time
// but not kept (only the intermediate rule drops such footpaths), the pruned
// search's boarding label at y, which counts only the start, same-stop changes
// and kept footpaths, must be strictly earlier than the dropped walk. For
// every footpath in time, kept or not, that label must be no later than the
// walk.
struct transfer_pruning_check {
  std::uint64_t n_start_situations_{0U};
  std::uint64_t n_footpaths_checked_{0U};  // (start, footpath) pairs
  std::uint64_t n_in_time_{0U};  // in time by the separate search
  std::uint64_t n_needed_{0U};  // needed by the separate search and R1
  std::uint64_t n_needed_not_kept_{0U};  // must be 0
  std::uint64_t n_threshold_disagrees_{0U};  // per-start rule != separate
  std::uint64_t n_below_two_ride_optimum_{0U};  // must be 0
  std::uint64_t n_ready_compared_{0U};  // stops with an R1 in either
  std::uint64_t n_ready_disagrees_{0U};  // R1 arithmetic != rounds 0/1; 0
  std::uint64_t n_in_time_board_later_{0U};  // label later than walk; 0
  std::uint64_t n_dropped_in_time_{0U};  // in time, not kept
  std::uint64_t n_dropped_without_earlier_way_{0U};  // must be 0
};

transfer_pruning_check check_transfer_pruning(timetable const&,
                                              transfer_pruning const&,
                                              std::uint32_t n_samples,
                                              std::uint64_t seed,
                                              unsigned n_threads);

}  // namespace nigiri::routing
