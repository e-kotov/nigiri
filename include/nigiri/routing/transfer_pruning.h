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
// to x (arriving V1(x)), walks to y, and rides on from y. The footpath is kept
// if, for some start situation and some stop z with T2(z) < V1(z), the
// candidate reaches z by vehicle at T2(z) (ties keep). Comparing vehicle
// arrivals with vehicle arrivals matters: an arrival on foot may not walk on,
// so an earlier walker at z must not displace the vehicle arrival there.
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
  std::size_t n_footpaths_{0U};

  // Indexed like tt.locations_.footpaths_out_[prf_idx_].data_.
  bitvec kept_;

  // Per footpath: the number of start situations that need it (saturating).
  std::vector<std::uint32_t> n_needed_;

  // Statistics of the preprocessing.
  std::uint64_t n_start_situations_{0U};
  std::uint64_t n_kept_{0U};
  std::uint64_t n_kept_for_safety_{0U};  // footpaths from or to virtual stops
  double wall_seconds_{0.0};
  double thread_seconds_{0.0};
};

struct transfer_pruning_settings {
  profile_idx_t prf_idx_{0U};
  clasz_mask_t allowed_claszes_{all_clasz_allowed()};
  transfer_time_settings transfer_time_settings_{};
  unsigned n_threads_{1U};
};

transfer_pruning compute_transfer_pruning(timetable const&,
                                          transfer_pruning_settings const&);

// Independent check of the kept set on sampled start situations: for every
// footpath from a stop with a one-ride arrival, the candidate's onward rides
// are computed by a separate one-ride search from y at the candidate's arrival
// on foot. A footpath is needed if one of them reaches a stop z at T2(z) <
// V1(z). Every needed footpath must be kept.
struct transfer_pruning_check {
  std::uint64_t n_start_situations_{0U};
  std::uint64_t n_footpaths_checked_{0U};  // (start, footpath) pairs
  std::uint64_t n_needed_{0U};  // needed by the separate search
  std::uint64_t n_needed_not_kept_{0U};  // must be 0
  std::uint64_t n_threshold_disagrees_{0U};  // per-start rule != separate
  std::uint64_t n_below_two_ride_optimum_{0U};  // must be 0
};

transfer_pruning_check check_transfer_pruning(timetable const&,
                                              transfer_pruning const&,
                                              std::uint32_t n_samples,
                                              std::uint64_t seed,
                                              unsigned n_threads);

}  // namespace nigiri::routing
