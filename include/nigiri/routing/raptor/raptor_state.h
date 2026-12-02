#pragma once

#include <array>
#include <span>
#include <vector>

#include "date/date.h"

#include "cista/containers/bitvec.h"
#include "cista/containers/flat_matrix.h"

#include "nigiri/common/delta_t.h"
#include "nigiri/common/flat_matrix_view.h"
#include "nigiri/routing/limits.h"
#include "nigiri/types.h"

namespace nigiri {
struct timetable;
}

namespace nigiri::routing {

// Predecessors of a one-to-all search (raptor<kForward, false, 0, kOneToAll,
// true>, see one_to_all_with_predecessors). Rows are rounds (kMaxTransfers +
// 2), columns locations. An entry is written on every strict improvement of
// the value it explains and never cleared: it is meaningful exactly where that
// value is valid (not kInvalid) in the same search.
struct one_to_all_ride_pred {
  // Explains a ride arrival at location l in round k (raptor tmp_ improved in
  // round k): transport t_ (first day day_) boarded at stop index board_ of
  // its route, where it uses the round k - 1 arrival (round_times_), and left
  // at stop index alight_ (location l).
  transport_idx_t t_;
  day_idx_t day_;
  stop_idx_t board_;
  stop_idx_t alight_;
};

// Ties: among parents giving the same value, the one with the smallest key_
// is kept. A ride arrival's key is the order in which its location was first
// improved by a ride in that round (route scan order); a transfer or
// footpath has key 2 * (that order of its source) + (0 transfer, 1
// footpath); at a base location rides come before the walk arrival.
struct one_to_all_walk_pred {
  enum kind : std::uint8_t { kTransfer, kFootpath };
  // Explains round_times_[k][l] for k >= 1: the ride arrival of round
  // ride_round_ at from_ (one_to_all_ride_pred row ride_round_) plus the
  // transfer time at from_ (kTransfer, from_ == l) or the footpath from_ -> l
  // (kFootpath). Round 0 values are the starts (add_start).
  location_idx_t from_;
  std::uint32_t key_;
  std::uint8_t ride_round_;
  kind kind_;
};

struct one_to_all_arrival_pred {
  // Explains one_to_all_arrivals_[k][l]: the ride arrival of round round_ at
  // src_ (a location whose base is l; by_walk_ = false), or round_times_[k][l]
  // (by_walk_ = true, src_ == l, round_ == k).
  location_idx_t src_;
  std::uint32_t key_;
  std::uint8_t round_;
  bool by_walk_;
};

struct one_to_all_preds {
  void resize(unsigned const n_locations) {
    ride_.resize(kMaxTransfers + 2U, n_locations);
    walk_.resize(kMaxTransfers + 2U, n_locations);
    arrival_.resize(kMaxTransfers + 2U, n_locations);
    tmp_round_.resize(n_locations);
    touch_.resize(n_locations);
  }

  cista::raw::flat_matrix<one_to_all_ride_pred> ride_;
  cista::raw::flat_matrix<one_to_all_walk_pred> walk_;
  cista::raw::flat_matrix<one_to_all_arrival_pred> arrival_;
  std::vector<std::uint8_t> tmp_round_;  // round of the current tmp_ value
  std::vector<std::uint32_t> touch_;  // first ride improvement in that round
};

// Boarding label of a search with transfer pruning (raptor<..., true>, see
// transfer_pruning.h). round_times_ and best_ keep the arrival label of the
// stock search (what one_to_all reports); a stop is boarded in round k + 1
// from board_times_[k] instead, which only counts the starts, same-stop
// changes and the footpaths of the kept set. Filled only on request.
struct transfer_pruning_state {
  void resize(unsigned const n_locations) {
    board_times_.resize(kMaxTransfers + 2U, n_locations);
    board_best_.resize(n_locations);
    lags_.resize(n_locations);
  }

  cista::raw::flat_matrix<delta_t> board_times_;
  std::vector<delta_t> board_best_;
  // Stops where a footpath outside the kept set improved the arrival label in
  // this search: only there can the boarding label be later than the arrival
  // label (best_), so only there can a candidate improve the boarding label
  // without improving the arrival label.
  bitvec lags_;
};

struct raptor_state {
  raptor_state() = default;
  raptor_state(raptor_state const&) = delete;
  raptor_state& operator=(raptor_state const&) = delete;
  raptor_state(raptor_state&&) = default;
  raptor_state& operator=(raptor_state&&) = default;
  ~raptor_state() = default;

  raptor_state& resize(unsigned n_locations,
                       unsigned n_routes,
                       unsigned n_rt_transports);

  template <via_offset_t Vias>
  void print(timetable const& tt, date::sys_days, delta_t invalid);

  template <via_offset_t Vias>
  std::span<std::array<delta_t, Vias + 1>> get_tmp() {
    return {
        reinterpret_cast<std::array<delta_t, Vias + 1>*>(tmp_storage_.data()),
        n_locations_};
  }

  template <via_offset_t Vias>
  std::span<std::array<delta_t, Vias + 1> const> get_tmp() const {
    return {reinterpret_cast<std::array<delta_t, Vias + 1> const*>(
                tmp_storage_.data()),
            n_locations_};
  }

  template <via_offset_t Vias>
  std::span<std::array<delta_t, Vias + 1>> get_best() {
    return {
        reinterpret_cast<std::array<delta_t, Vias + 1>*>(best_storage_.data()),
        n_locations_};
  }

  template <via_offset_t Vias>
  std::span<std::array<delta_t, Vias + 1> const> get_best() const {
    return {reinterpret_cast<std::array<delta_t, Vias + 1> const*>(
                best_storage_.data()),
            n_locations_};
  }

  template <via_offset_t Vias>
  flat_matrix_view<std::array<delta_t, Vias + 1>> get_round_times() {
    return {{reinterpret_cast<std::array<delta_t, Vias + 1>*>(
                 round_times_storage_.data()),
             n_locations_ * (kMaxTransfers + 2)},
            kMaxTransfers + 2U,
            n_locations_};
  }

  template <via_offset_t Vias>
  flat_matrix_view<std::array<delta_t, Vias + 1> const> get_round_times()
      const {
    return {{reinterpret_cast<std::array<delta_t, Vias + 1> const*>(
                 round_times_storage_.data()),
             n_locations_ * (kMaxTransfers + 2)},
            kMaxTransfers + 2U,
            n_locations_};
  }

  template <via_offset_t Vias>
  flat_matrix_view<std::array<delta_t, Vias + 1>> get_bounds() {
    return {{reinterpret_cast<std::array<delta_t, Vias + 1>*>(
                 bounds_storage_.data()),
             n_locations_ * (kMaxTransfers + 2)},
            kMaxTransfers + 2U,
            n_locations_};
  }

  template <via_offset_t Vias>
  flat_matrix_view<std::array<delta_t, Vias + 1> const> get_bounds() const {
    return {{reinterpret_cast<std::array<delta_t, Vias + 1> const*>(
                 bounds_storage_.data()),
             n_locations_ * (kMaxTransfers + 2)},
            kMaxTransfers + 2U,
            n_locations_};
  }

  unsigned n_locations_{};
  std::vector<delta_t> tmp_storage_;
  std::vector<delta_t> best_storage_;
  std::vector<delta_t> round_times_storage_;
  std::vector<delta_t> bounds_storage_;
  cista::raw::flat_matrix<delta_t> one_to_all_arrivals_;
  bitvec station_mark_;
  bitvec prev_station_mark_;
  bitvec route_mark_;
  bitvec rt_transport_mark_;
  one_to_all_preds one_to_all_preds_;  // filled only on request (see above)
  transfer_pruning_state transfer_pruning_;  // filled only on request
};

}  // namespace nigiri::routing
