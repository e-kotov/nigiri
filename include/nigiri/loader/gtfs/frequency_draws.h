#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "nigiri/types.h"

// Opt-in record of GTFS frequency entries (frequencies.txt) for searches that
// redraw a phase per frequency entry and iteration (R5-style Monte Carlo
// draws). The record lives outside the timetable, so a timetable loaded
// without it, or with mode kMarker, is unchanged. Spike, not a stable API.
namespace nigiri::loader::gtfs {

enum class frequency_mode : std::uint8_t {
  // Stock expansion and route grouping; only record which transports each
  // frequency entry produced. The timetable is the one loaded without record.
  kMarker,
  // R5 vehicle count per entry, (end - start) / headway + 1 in seconds with
  // truncating division, first departures floor((start + k * headway) / 60)
  // minutes, and the vehicles of an entry in routes of their own, split so
  // that any phase in [0, headway) keeps each route's event order valid.
  kDraws
};

struct frequency_entry {
  std::string trip_id_;
  std::uint32_t src_{0U};  // timetable source (feed) index
  std::uint32_t gtfs_trip_{0U};  // trip index in the GTFS loader
  std::uint32_t row_{0U};  // position among the trip's frequencies.txt rows
  std::int32_t start_s_{0}, end_s_{0}, headway_s_{0};  // as in the file
  bool exact_times_{false};
  std::uint32_t n_stock_{0U};  // vehicles of the stock minute expansion
  std::uint32_t n_r5_phase0_{0U};  // R5 vehicle count at phase 0
  // kDraws: template event times in seconds relative to the template's first
  // ARRIVAL (R5's base, TripSchedule), in Nigiri event order (event 0 = first
  // departure, i.e. the first-stop dwell; then arrival/departure per stop).
  std::vector<std::int32_t> offsets_s_;
};

struct frequency_vehicle {
  transport_idx_t transport_{transport_idx_t::invalid()};
  std::uint32_t entry_{0U};  // index into frequency_draws::entries_
  std::uint32_t k_{0U};  // vehicle number within the entry
  // first departure in minutes after the local service-day midnight as
  // expanded (phase 0); retiming shifts the transport by the difference
  std::int32_t local_first_dep_min_{0};
};

struct frequency_draws {
  frequency_mode mode_{frequency_mode::kMarker};
  std::vector<frequency_entry> entries_;
  std::vector<frequency_vehicle> vehicles_;
  // frequency trips expanded together with other trips (block_id groups):
  // stock expansion, not recorded
  std::uint32_t n_unrecorded_trips_{0U};
  // kDraws: routes created for frequency vehicles, and how many of them hold
  // a single vehicle whose events cross a UTC day boundary for some phase
  std::uint32_t n_frequency_routes_{0U}, n_straddle_routes_{0U};
  // kDraws switches kept for the spike's planted faults (both true = correct):
  // group vehicles by the day blocks of their exact event seconds over all
  // phases (false: the minute-resolution bound of the first spike), and
  // select import days by the phase envelope (false: phase-0 times only).
  bool exact_second_groups_{true};
  bool phase_envelope_{true};
  // select import days in the UTC frame (false: local service days, stock)
  bool utc_day_selection_{true};
  // the record serves exactly one source (feed); set by the first load
  source_idx_t src_{source_idx_t::invalid()};
};

// Draw-mode bounds (explicit refusals beyond them): a headway of at most one
// day keeps every phase shift below one day, so route activity widened by
// one day and the import envelope cover it; window times up to 48:00:00.
constexpr auto kMaxDrawHeadwaySeconds = 86400;
constexpr auto kMaxDrawWindowSeconds = 48 * 3600;

// H:MM:SS (hours may exceed 24) to seconds; -1 if empty or malformed.
inline std::int32_t hhmmss_to_seconds(std::string_view s) {
  while (!s.empty() && (s.front() == ' ' || s.front() == '"')) {
    s.remove_prefix(1);
  }
  while (!s.empty() && (s.back() == ' ' || s.back() == '"' || s.back() == '\r')) {
    s.remove_suffix(1);
  }
  std::int32_t f[3] = {0, 0, 0};
  auto i = 0U;
  auto digits = false;
  for (auto const c : s) {
    if (c == ':') {
      if (!digits || ++i == 3U) {
        return -1;
      }
      digits = false;
    } else if (c >= '0' && c <= '9') {
      f[i] = f[i] * 10 + (c - '0');
      digits = true;
    } else {
      return -1;
    }
  }
  return (digits && i == 2U) ? f[0] * 3600 + f[1] * 60 + f[2] : -1;
}

}  // namespace nigiri::loader::gtfs
