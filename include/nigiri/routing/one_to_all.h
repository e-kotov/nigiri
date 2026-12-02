#pragma once

#include <limits>

#include "nigiri/common/delta_t.h"
#include "nigiri/routing/query.h"
#include "nigiri/routing/raptor/raptor_state.h"
#include "nigiri/routing/transfer_pruning.h"
#include "nigiri/rt/rt_timetable.h"
#include "nigiri/timetable.h"
#include "nigiri/types.h"

namespace nigiri::routing {

struct fastest_offset {
  delta_t duration_{std::numeric_limits<delta_t>::max()};
  // k == 0: No connection
  // k == 1: Direct connection
  // k == 2: Connection with 1 transfer
  std::uint8_t k_{std::numeric_limits<std::uint8_t>::max()};
};

template <direction SearchDir>
raptor_state one_to_all(timetable const& tt,
                        rt_timetable const* rtt,
                        query const& q);

// Forward one-to-all search without real-time data that also records the
// predecessors of every arrival in state.one_to_all_preds_ (see
// raptor_state.h). Arrivals are those of one_to_all<kForward>(tt, nullptr, q).
raptor_state one_to_all_with_predecessors(timetable const&, query const&);

// The same into a caller-owned state (reused across searches: the recorded
// predecessors are not cleared, every valid arrival has its own).
void one_to_all_with_predecessors(timetable const&,
                                  query const&,
                                  raptor_state&);

// Forward one-to-all search without real-time data that boards after a
// footpath only if the footpath is in the kept set (see transfer_pruning.h).
// Every footpath still gives arrivals. With a kept set computed for the
// query's profile, class mask and transfer time settings, the arrivals equal
// those of one_to_all<kForward>(tt, nullptr, q) after the finish rule (strict
// improvement over the lower rounds). The query may not use vias or the
// bike, car, wheelchair or reservation filters.
void one_to_all_with_transfer_pruning(timetable const&,
                                      query const&,
                                      transfer_pruning const&,
                                      raptor_state&);

fastest_offset get_fastest_one_to_all_offsets(timetable const& tt,
                                              raptor_state const& state,
                                              direction,
                                              location_idx_t,
                                              unixtime_t start_time,
                                              std::uint8_t transfers);

void for_each_one_to_all_round_time(
    timetable const&,
    raptor_state const&,
    direction,
    location_idx_t,
    unixtime_t start_time,
    std::uint8_t transfers,
    std::function<void(std::uint8_t, duration_t)> const&);

}  // namespace nigiri::routing
