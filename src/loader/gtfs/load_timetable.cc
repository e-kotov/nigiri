#include "nigiri/loader/gtfs/load_timetable.h"

#include <charconv>
#include <filesystem>
#include <map>
#include <numeric>
#include <string>

#include "utl/get_or_create.h"
#include "utl/helpers/algorithm.h"
#include "utl/lookup.h"
#include "utl/parser/buf_reader.h"
#include "utl/parser/csv.h"
#include "utl/parser/csv_range.h"
#include "utl/parser/line_range.h"
#include "utl/pipes/for_each.h"
#include "utl/progress_tracker.h"
#include "utl/verify.h"

#include "cista/hash.h"
#include "cista/mmap.h"

#include "wyhash.h"

#include "nigiri/loader/get_index.h"
#include "nigiri/loader/gtfs/agency.h"
#include "nigiri/loader/gtfs/calendar.h"
#include "nigiri/loader/gtfs/calendar_date.h"
#include "nigiri/loader/gtfs/fares.h"
#include "nigiri/loader/gtfs/feed_info.h"
#include "nigiri/loader/gtfs/files.h"
#include "nigiri/loader/gtfs/flex.h"
#include "nigiri/loader/gtfs/frequency_draws.h"
#include "nigiri/loader/gtfs/local_to_utc.h"
#include "nigiri/loader/gtfs/noon_offsets.h"
#include "nigiri/loader/gtfs/route.h"
#include "nigiri/loader/gtfs/route_key.h"
#include "nigiri/loader/gtfs/seated.h"
#include "nigiri/loader/gtfs/services.h"
#include "nigiri/loader/gtfs/shape.h"
#include "nigiri/loader/gtfs/shape_prepare.h"
#include "nigiri/loader/gtfs/stop.h"
#include "nigiri/loader/gtfs/stop_group.h"
#include "nigiri/loader/gtfs/stop_seq_number_encoding.h"
#include "nigiri/loader/gtfs/stop_time.h"
#include "nigiri/loader/gtfs/ticketing.h"
#include "nigiri/loader/gtfs/transfers.h"
#include "nigiri/loader/gtfs/translations.h"
#include "nigiri/loader/gtfs/trip.h"
#include "nigiri/loader/import_context.h"
#include "nigiri/loader/loader_interface.h"
#include "nigiri/loader/register.h"

#include "nigiri/clasz.h"
#include "nigiri/common/sort_by.h"
#include "nigiri/logging.h"
#include "nigiri/timetable.h"

namespace fs = std::filesystem;

namespace nigiri::loader::gtfs {

constexpr auto const required_files = {kAgencyFile, kStopFile, kRoutesFile,
                                       kTripsFile, kStopTimesFile};

bool applicable(dir const& d) {
  for (auto const& file_name : required_files) {
    if (!d.exists(file_name)) {
      return false;
    }
  }
  return d.exists(kCalenderFile) || d.exists(kCalendarDatesFile);
}

void load_timetable(loader_config const& config,
                    source_idx_t const src,
                    dir const& d,
                    timetable& tt,
                    import_context& ctx,
                    assistance_times* assistance,
                    shapes_storage* shapes_data) {
  auto const global_timer = nigiri::scoped_timer{"gtfs parser"};

  tt.n_sources_ = std::max(tt.n_sources_, to_idx(src + 1U));

  auto const load = [&](std::string_view file_name) -> file {
    return d.exists(file_name) ? d.get_file(file_name) : file{};
  };

  auto const user_script = script_runner{config.user_script_};
  auto const progress_tracker = utl::get_active_progress_tracker();
  auto const source_file_idx =
      tt.register_source_file((d.path() / kStopTimesFile).generic_string());
  auto timezones = tz_map{};
  auto const feed_info = read_feed_info(load(kFeedInfoFile).data());
  auto i18n = read_translations(tt, feed_info.feed_lang_,
                                load(kTranslationsFile).data());
  auto [agencies, agency_ticketing] =
      read_agencies(src, tt, i18n, timezones, load(kAgencyFile).data(),
                    config.default_tz_, user_script);
  auto const [stops, stops_accessible] = read_stops(
      src, tt, ctx, i18n, timezones, load(kStopFile).data(),
      config.link_stop_distance_, config.default_transfer_time_, user_script);
  add_stop_groups(tt, ctx, load(kStopGroupElementsFile).data(), stops);
  auto const routes =
      read_routes(src, tt, ctx, i18n, timezones, agencies,
                  load(kRoutesFile).data(), config.default_tz_, user_script);
  auto const calendar = read_calendar(load(kCalenderFile).data());
  auto const dates = read_calendar_date(load(kCalendarDatesFile).data());
  tt.src_end_date_.push_back(
      feed_info.feed_end_date_.value_or(date::sys_days::max()));
  auto const service = merge_traffic_days(
      tt.internal_interval_days(), calendar, dates,
      config.extend_calendar_ ? feed_info.feed_end_date_ : std::nullopt);
  auto const shape_states =
      (shapes_data != nullptr)
          ? parse_shapes(load(kShapesFile).data(), *shapes_data)
          : shape_loader_state{};
  auto trip_data =
      read_trips(src, source_file_idx, tt, ctx, i18n, routes, service,
                 shape_states, load(kTripsFile).data(),
                 config.bikes_allowed_default_, config.cars_allowed_default_,
                 config.reservation_not_required_default_, user_script);
  auto const booking_rules = parse_booking_rules(
      tt, ctx, i18n, load(kBookingRulesFile).data(), service);
  auto const location_groups =
      parse_location_groups(tt, ctx, i18n, load(kLocationGroupsFile).data());
  auto const flex_areas =
      parse_flex_areas(tt, ctx, i18n, src, load(kLocationsFile).data());
  parse_location_group_stops(tt, ctx, load(kLocationGroupStopsFile).data(),
                             location_groups, stops);
  read_frequencies(trip_data, load(kFrequenciesFile).data());
  read_stop_times(trip_data, stops, flex_areas, booking_rules, location_groups,
                  i18n, load(kStopTimesFile).data(), shapes_data != nullptr,
                  stops_accessible);
  load_fares(tt, ctx, d, service, routes, stops);
  load_ticketing(tt, ctx, d, agency_ticketing, stops, routes, trip_data, src);
  utl::verify(tt.fares_.size() == to_idx(src) + 1U, "fares: size={} src={}",
              tt.fares_.size(), src);

  {
    for (auto const& t : trip_data.data_) {
      auto& dbg = tt.trip_debug_[t.trip_idx_];
      dbg.line_number_from_ = t.from_line_;
      dbg.line_number_to_ = t.to_line_;
    }
  }

  {
    auto const timer = scoped_timer{"loader.gtfs.trips.sort"};
    for (auto& t : trip_data.data_) {
      if (utl::all_of(t.stop_headsigns_,
                      [&](auto x) { return x == t.headsign_; })) {
        t.stop_headsigns_.clear();
      }
      if (!t.stop_headsigns_.empty()) {
        t.stop_headsigns_.resize(t.seq_numbers_.size(), t.headsign_);
      }
      if (t.requires_sorting_ &&
          (t.event_times_.empty() || t.flex_time_windows_.empty())) {
        if (t.stop_headsigns_.empty()) {
          // without stop headsigns
          std::tie(t.seq_numbers_, t.stop_seq_, t.event_times_,
                   t.flex_time_windows_, t.distance_traveled_) =
              sort_by(t.seq_numbers_, t.stop_seq_, t.event_times_,
                      t.flex_time_windows_, t.distance_traveled_);
        } else {
          // with stop headsigns
          std::tie(t.seq_numbers_, t.stop_seq_, t.event_times_,
                   t.flex_time_windows_, t.stop_headsigns_,
                   t.distance_traveled_) =
              sort_by(t.seq_numbers_, t.stop_seq_, t.event_times_,
                      t.flex_time_windows_, t.stop_headsigns_,
                      t.distance_traveled_);
        }
      }

      if (!t.stop_headsigns_.empty()) {
        t.stop_headsigns_.resize(t.seq_numbers_.size() - 1U);
      }
    }
  }

  {
    auto const timer = scoped_timer{"loader.gtfs.trips.interpolate"};
    for (auto& t : trip_data.data_) {
      if (!t.requires_interpolation_) {
        continue;
      }

      switch (interpolate(t.event_times_)) {
        case interpolate_result::kOk: t.requires_interpolation_ = false; break;
        case interpolate_result::kErrorFirstMissing:
          log(log_lvl::error, "loader.gtfs.trip",
              "trip {:?}: first departure cannot be interpolated", t.id_);
          break;
        case interpolate_result::kErrorLastMissing:
          log(log_lvl::error, "loader.gtfs.trip",
              "trip {:?}: last arrival cannot be interpolated", t.id_);
          break;
      }
    }
  }

  read_transfers(src, tt, ctx, load(kTransfersFile).data(), stops, trip_data,
                 config.adjust_footpaths_);

  hash_map<route_key_t, std::vector<std::vector<utc_trip>>, route_key_hash,
           route_key_equals>
      route_services;

  // Opt-in frequency record (gtfs/frequency_draws.h); off: nothing below runs.
  auto* const fd = config.frequency_draws_;
  auto entry_base = std::vector<std::uint32_t>{};
  struct frequency_group {
    route_key_t key_;
    std::vector<utc_trip> trips_;
    bool straddle_{false};
  };
  auto frequency_groups = std::map<std::string, frequency_group>{};
  // Draw-mode refusals name the reason and the first trip concerned.
  auto const refuse = [](std::string_view const reason,
                         std::vector<std::string> const& trips) {
    if (!trips.empty()) {
      throw utl::fail("frequency draws refused ({}): {} trip(s), first {}",
                      reason, trips.size(), trips.front());
    }
  };
  if (fd != nullptr) {
    // One record serves one source: entry and trip indices are feed-local.
    if (fd->src_ != source_idx_t::invalid() && fd->src_ != src) {
      throw utl::fail(
          "frequency draws refused (multi-feed): the record already holds "
          "source {}, now source {}; draw mode supports one GTFS feed",
          to_idx(fd->src_), to_idx(src));
    }
    fd->src_ = src;
    entry_base.resize(trip_data.data_.size());
    for (auto const [i, t] : utl::enumerate(trip_data.data_)) {
      entry_base[i] = static_cast<std::uint32_t>(fd->entries_.size());
      if (!t.frequency_.has_value()) {
        continue;
      }
      if (t.block_ != nullptr) {
        ++fd->n_unrecorded_trips_;
      }
      for (auto const [row, f] : utl::enumerate(*t.frequency_)) {
        fd->entries_.push_back(frequency_entry{
            .trip_id_ = t.id_,
            .src_ = to_idx(src),
            .gtfs_trip_ = static_cast<std::uint32_t>(i),
            .row_ = static_cast<std::uint32_t>(row),
            .start_s_ = f.start_s_,
            .end_s_ = f.end_s_,
            .headway_s_ = f.headway_s_,
            .exact_times_ = f.schedule_relationship_ ==
                            frequency::schedule_relationship::kScheduled,
            .n_stock_ = f.number_of_iterations(),
            .n_r5_phase0_ = static_cast<std::uint32_t>(std::max(
                r5_vehicle_count(f.start_s_, f.end_s_, f.headway_s_, 0),
                0)),
            .offsets_s_ = {}});
      }
    }
  }

  if (fd != nullptr && fd->mode_ == frequency_mode::kDraws) {
    // Draw mode supports single frequency trips within explicit bounds; any
    // other frequency trip makes the import fail instead of falling back to
    // the stock expansion silently.
    auto bad_headway = std::vector<std::string>{},
         bad_window = std::vector<std::string>{},
         overlap = std::vector<std::string>{},
         joined = std::vector<std::string>{},
         assisted = std::vector<std::string>{};
    for (auto const& t : trip_data.data_) {
      if (!t.frequency_.has_value()) {
        continue;
      }
      auto windows = std::vector<std::pair<std::int32_t, std::int32_t>>{};
      for (auto const& f : *t.frequency_) {
        if (f.headway_s_ <= 0 || f.headway_s_ > kMaxDrawHeadwaySeconds) {
          bad_headway.push_back(t.id_);
        }
        if (f.start_s_ < 0 || f.end_s_ < f.start_s_ ||
            f.end_s_ > kMaxDrawWindowSeconds) {
          bad_window.push_back(t.id_);
        }
        windows.emplace_back(f.start_s_, f.end_s_);
      }
      std::sort(begin(windows), end(windows));
      for (auto i = 1U; i < windows.size(); ++i) {
        if (windows[i].first < windows[i - 1U].second) {  // touching is fine
          overlap.push_back(t.id_);
          break;
        }
      }
      if (t.block_ != nullptr || t.has_seated_transfers() ||
          !t.flex_time_windows_.empty()) {
        joined.push_back(t.id_);
      }
      if (assistance != nullptr) {
        auto const c =
            t.clasz_.has_value()
                ? *t.clasz_
                : to_clasz(to_idx(tt.route_ids_[src].route_id_type_[t.route_]));
        if (c == clasz::kHighSpeed || c == clasz::kLongDistance ||
            c == clasz::kNight) {
          assisted.push_back(t.id_);
        }
      }
    }
    refuse("headway outside 1..86400 s", bad_headway);
    refuse("window outside 0..48:00:00 or ending before it starts", bad_window);
    refuse("overlapping windows of one trip", overlap);
    refuse("block_id group, stay-seated transfer or flex", joined);
    // Assistance (wheelchair) eligibility is evaluated at the loaded event
    // times and would not follow a retimed vehicle.
    refuse("assistance hours apply to the trip's class", assisted);

    // Template times in seconds (Nigiri keeps hh:mm only), relative to the
    // template's first arrival, in Nigiri event order.
    struct csv_stop_time {
      utl::csv_col<utl::cstr, UTL_NAME("trip_id")> trip_id_;
      utl::csv_col<utl::cstr, UTL_NAME("arrival_time")> arr_;
      utl::csv_col<utl::cstr, UTL_NAME("departure_time")> dep_;
      utl::csv_col<std::uint32_t, UTL_NAME("stop_sequence")> seq_;
    };
    auto rows = hash_map<std::uint32_t,
                         std::vector<std::array<std::int32_t, 3>>>{};
    utl::line_range{utl::make_buf_reader(load(kStopTimesFile).data())}  //
        | utl::csv<csv_stop_time>()  //
        | utl::for_each([&](csv_stop_time const& r) {
            auto const idx =
                utl::lookup(trip_data.trips_, r.trip_id_->trim().view());
            if (!idx.has_value() ||
                !trip_data.data_[*idx].frequency_.has_value()) {
              return;
            }
            rows[to_idx(*idx)].push_back(
                {static_cast<std::int32_t>(*r.seq_),
                 hhmmss_to_seconds(r.arr_->view()),
                 hhmmss_to_seconds(r.dep_->view())});
          });
    auto bad = std::vector<std::string>{};
    for (auto& e : fd->entries_) {
      auto const& t = trip_data.get(gtfs_trip_idx_t{e.gtfs_trip_});
      auto it = rows.find(e.gtfs_trip_);
      if (it == end(rows) || it->second.size() != t.stop_seq_.size()) {
        bad.push_back(t.id_);
        continue;
      }
      auto& v = it->second;
      std::sort(begin(v), end(v));
      auto const arr0 = v.front()[1] >= 0 ? v.front()[1] : v.front()[2];
      auto ok = arr0 >= 0;
      e.offsets_s_.clear();
      for (auto i = 0U; ok && i != v.size(); ++i) {
        if (i != 0U) {
          ok &= v[i][1] >= 0;
          e.offsets_s_.push_back(v[i][1] - arr0);
        }
        if (i + 1U != v.size()) {
          ok &= v[i][2] >= 0;
          e.offsets_s_.push_back(v[i][2] - arr0);
        }
      }
      for (auto i = 1U; ok && i < e.offsets_s_.size(); ++i) {
        ok &= e.offsets_s_[i] >= e.offsets_s_[i - 1U];
      }
      if (!ok) {
        bad.push_back(t.id_);
      }
    }
    refuse("stop times not complete, ordered hh:mm:ss", bad);
  }

  auto const noon_offsets =
      precompute_noon_offsets(tt, agencies, config.default_tz_);

  stop_seq_t stop_seq_cache;
  std::array<bitvec, kNumRouteFlags> flags_seq_cache;
  std::array<bitvec const*, kNumRouteFlags> flags_seq_ptr_cache;
  auto const apply_flag_seq = [&](route_flag const f,
                                  basic_string<gtfs_trip_idx_t> const& trips) {
    if (trips.size() == 1U) {
      flags_seq_ptr_cache[f] = trip_data.get(trips.front()).flags_[f]
                                   ? &kSingleTripTransportationAllowed
                                   : &kSingleTripTransportationNotAllowed;
    } else {
      flags_seq_cache[f].resize(0);
      for (auto const& t_idx : trips) {
        auto const& trp = trip_data.get(t_idx);
        auto const stop_count = trp.stop_seq_.size();
        auto const offset = flags_seq_cache[f].size();
        flags_seq_cache[f].resize(
            static_cast<bitvec::size_type>(offset + stop_count - 1));
        for (auto j = 0U; j < stop_count - 1; ++j) {
          flags_seq_cache[f].set(offset + j, trp.flags_[f]);
        }
      }
      flags_seq_ptr_cache[f] = &flags_seq_cache[f];
    }
  };

  auto const add_expanded_trip = [&](utc_trip&& s) {
    auto const* stop_seq = get_stop_seq(trip_data, s, stop_seq_cache);
    auto const& front_trip = trip_data.get(s.trips_.front());
    // GTFS extension (MBTA): per-trip `trip_route_type` overrides the
    // route-level clasz. As clasz is part of the route key, overridden trips
    // are grouped into their own routes (e.g. replacement bus split from rail).
    auto const clasz =
        front_trip.clasz_.has_value()
            ? *front_trip.clasz_
            : to_clasz(
                  to_idx(tt.route_ids_[src].route_id_type_[front_trip.route_]));
    for (auto f = 0U; f < kNumRouteFlags; ++f) {
      apply_flag_seq(static_cast<route_flag>(f), s.trips_);
    }
    if (fd != nullptr && fd->mode_ == frequency_mode::kDraws &&
        s.tag_.valid()) {
      // Own routes per (entry, UTC day offset, timezone offset, day blocks):
      // in a group every event stays in the same UTC day block for any phase
      // in [0, headway), so the event order a route needs (loader get_index:
      // sorted modulo 1440 and in full time, spread below a day) holds
      // after any retiming. A vehicle whose block changes with the phase
      // gets a route of its own.
      auto const& f = (*trip_data.get(gtfs_trip_idx_t{s.tag_.gtfs_trip_})
                            .frequency_)[s.tag_.row_];
      auto const k = static_cast<std::int32_t>(s.tag_.k_);
      auto straddle = false;
      auto sig = std::string{};
      auto prev_block = std::numeric_limits<std::int32_t>::min();
      auto const add_block = [&](std::int32_t const lo, std::int32_t const hi,
                                 std::size_t const e) {
        straddle |= lo != hi;
        if (lo != prev_block) {
          sig += fmt::format("{}@{},", lo, e);
          prev_block = lo;
        }
      };
      if (fd->exact_second_groups_) {
        // Exact event seconds (the second-resolution rule), in the UTC frame
        // of this transport: local - timezone offset - first-departure day.
        auto const& e = fd->entries_[entry_base[s.tag_.gtfs_trip_] + s.tag_.row_];
        auto const frame = static_cast<std::int32_t>(s.tz_offset_.count()) * 60 +
                           static_cast<std::int32_t>(s.first_dep_offset_.count()) *
                               86400;
        for (auto i = 0U; i != e.offsets_s_.size(); ++i) {
          auto const x0 = f.start_s_ + k * f.headway_s_ + e.offsets_s_[i] - frame;
          add_block(floor_div(x0, 86400), floor_div(x0 + f.headway_s_ - 1, 86400),
                    i);
        }
      } else {
        // First spike: minute-resolution bound (misses S2 crossings).
        auto const max_shift =
            floor_div(f.start_s_ + (f.headway_s_ - 1) + k * f.headway_s_, 60) -
            floor_div(f.start_s_ + k * f.headway_s_, 60);
        for (auto const& x : s.utc_times_) {
          add_block(floor_div(static_cast<std::int32_t>(x.count()), 1440),
                    floor_div(static_cast<std::int32_t>(x.count()) + max_shift,
                              1440),
                    static_cast<std::size_t>(&x - s.utc_times_.data()));
        }
      }
      // Assistance (wheelchair) variants per day change the stop sequence:
      // they must not share a route with other variants.
      auto variant = std::string{};
      for (auto const sv : s.stop_seq_) {
        variant += fmt::format("{},", sv);
      }
      auto const group_key =
          fmt::format("{}/{}/{}/{}/{}/{}", s.tag_.gtfs_trip_, s.tag_.row_,
                      s.first_dep_offset_.count(), s.tz_offset_.count(),
                      straddle ? fmt::format("s{}", s.tag_.k_) : sig, variant);
      auto& g = frequency_groups[group_key];
      if (g.trips_.empty()) {
        auto flags = std::array<bitvec, kNumRouteFlags>{};
        for (auto i = 0U; i != kNumRouteFlags; ++i) {
          flags[i] = *flags_seq_ptr_cache[i];
        }
        g.key_ = route_key_t{clasz, *stop_seq, std::move(flags)};
        g.straddle_ = straddle;
      }
      g.trips_.emplace_back(std::move(s));
      return;
    }
    auto const it = route_services.find(
        route_key_ptr_t{clasz, stop_seq, flags_seq_ptr_cache});
    if (it != end(route_services)) {
      for (auto& r : it->second) {
        auto const idx = get_index(r, s);
        if (idx.has_value()) {
          r.insert(std::next(begin(r), static_cast<int>(*idx)), s);
          return;
        }
      }
      it->second.emplace_back(std::vector<utc_trip>{std::move(s)});
    } else {
      auto flags = std::array<bitvec, kNumRouteFlags>{};
      for (auto f = 0U; f != kNumRouteFlags; ++f) {
        flags[f] = *flags_seq_ptr_cache[f];
      }
      route_services.emplace(route_key_t{clasz, *stop_seq, std::move(flags)},
                             std::vector<std::vector<utc_trip>>{{s}});
    }
  };

  auto const add_trip = [&](basic_string<gtfs_trip_idx_t> const& trips,
                            bitfield const* traffic_days) {
    expand_trip(src, trip_data, noon_offsets, tt, trips, traffic_days,
                tt.date_range_, assistance, add_expanded_trip, fd);
  };

  {
    progress_tracker->status("Expand Trips")
        .out_bounds(68.F, 83.F)
        .in_high(trip_data.data_.size());
    auto const timer = scoped_timer{"loader.gtfs.trips.expand"};

    for (auto const [i, t] : utl::enumerate(trip_data.data_)) {
      if (t.block_ != nullptr || t.has_seated_transfers() ||
          !t.flex_time_windows_.empty()) {
        continue;
      }
      if (t.trip_idx_ != trip_idx_t::invalid()) {
        add_trip({gtfs_trip_idx_t{i}}, t.service_);
        progress_tracker->increment();
      }
    }
  }

  {
    progress_tracker->status("Stay Seated")
        .out_bounds(83.F, 85.F)
        .in_high(route_services.size());
    auto const timer = scoped_timer{"loader.gtfs.trips.block_id"};

    for (auto const& [_, blk] : trip_data.blocks_) {
      // If a trip has both block_id and transfer_type=4
      // -> prefer transfer_type=4, ignore block_id
      if (utl::any_of(blk->trips_, [&](gtfs_trip_idx_t const idx) {
            return trip_data.data_[idx].has_seated_transfers();
          })) {
        for (auto const& trip : blk->trips_) {
          auto const& trp = trip_data.get(trip);
          if (!trp.has_seated_transfers()) {
            // One of the block_id trips has no stay-seated transfer.
            // -> build it separately
            add_trip({trip}, trp.service_);
          }
        }
        continue;
      }

      for (auto const& [trips, traffic_days] : blk->rule_services(trip_data)) {
        add_trip(trips, &traffic_days);
      }
    }
  }

  {
    auto stop_seq_numbers = basic_string<stop_idx_t>{};
    for (auto& trp : trip_data.data_) {
      encode_seq_numbers(trp.seq_numbers_, stop_seq_numbers);
      ctx.trip_stop_seq_numbers_.emplace_back(ctx.trip_stop_seq_numbers_cache_,
                                              stop_seq_numbers);
    }
  }

  {
    auto const timer = scoped_timer{"loader.gtfs.write_seated"};
    auto expanded_seated = expand_seated_trips(
        trip_data, [&](gtfs_trip_idx_t const i, auto&& consume) {
          expand_trip(src, trip_data, noon_offsets, tt, {i},
                      trip_data.get(i).service_, tt.date_range_, assistance,
                      [&](utc_trip&& s) { consume(std::move(s)); });
        });
    build_seated_trips<gtfs::utc_trip, gtfs_trip_idx_t>(
        tt, expanded_seated,
        [&](gtfs_trip_idx_t const& t) {
          auto const trip_idx = trip_data.get(t).trip_idx_;
          return fmt::format(
              "({}, {})", tt.trip_id_strings_[trip_idx].view(),
              tt.get_default_translation(tt.trip_display_names_[trip_idx]));
        },
        add_expanded_trip);
  }

  // kDraws: each frequency group becomes a route of its own (in vehicle
  // order; the route key is shared, so it is a further sub-route).
  for (auto& [_, g] : frequency_groups) {
    std::stable_sort(begin(g.trips_), end(g.trips_),
                     [](utc_trip const& a, utc_trip const& b) {
                       return a.tag_.k_ < b.tag_.k_;
                     });
    auto const it = route_services.find(g.key_);
    if (it == end(route_services)) {
      route_services.emplace(
          g.key_, std::vector<std::vector<utc_trip>>{std::move(g.trips_)});
    } else {
      it->second.emplace_back(std::move(g.trips_));
    }
    ++fd->n_frequency_routes_;
    if (g.straddle_) {
      ++fd->n_straddle_routes_;
    }
  }

  {
    auto const timer = scoped_timer{"loader.gtfs.write_trips"};

    progress_tracker->status("Write Trips")
        .out_bounds(85.F, 97.F)
        .in_high(route_services.size());

    auto const attributes = basic_string<attribute_combination_idx_t>{};
    auto lines = hash_map<std::string, trip_line_idx_t>{};
    auto section_providers = basic_string<provider_idx_t>{};
    auto section_directions = basic_string<translation_idx_t>{};
    auto external_trip_ids = basic_string<merged_trips_idx_t>{};
    auto location_routes = mutable_fws_multimap<location_idx_t, route_idx_t>{};
    for (auto const& [key, sub_routes] : route_services) {
      for (auto const& services : sub_routes) {
        auto const route_idx =
            tt.register_route(key.stop_seq_, {key.clasz_}, key.flags_);

        for (auto const& s : key.stop_seq_) {
          auto s_routes = location_routes[stop{s}.location_idx()];
          if (s_routes.empty() || s_routes.back() != route_idx) {
            s_routes.emplace_back(route_idx);
          }
        }

        for (auto const& s : services) {
          external_trip_ids.clear();
          section_directions.clear();
          section_providers.clear();

          auto prev_end = std::uint16_t{0U};
          for (auto const [i, t] : utl::enumerate(s.trips_)) {
            auto& trp = trip_data.get(t);

            auto const end =
                static_cast<std::uint16_t>(prev_end + trp.stop_seq_.size());

            ctx.trip_transport_ranges_[trp.trip_idx_].emplace_back(
                transport_range_t{tt.next_transport_idx(), {prev_end, end}});
            prev_end = end - 1;

            auto const merged_trip = tt.register_merged_trip({trp.trip_idx_});
            auto const provider =
                tt.route_ids_[src].route_id_provider_[trp.route_];
            if (s.trips_.size() == 1U) {
              external_trip_ids.push_back(merged_trip);
              if (trp.stop_headsigns_.empty() &&
                  trp.headsign_ != kEmptyTranslation) {
                section_directions.push_back(trp.headsign_);
              } else {
                section_directions.insert(std::end(section_directions),
                                          std::begin(trp.stop_headsigns_),
                                          std::end(trp.stop_headsigns_));
              }
              section_providers.push_back(provider);
            } else {
              for (auto section = 0U; section != trp.stop_seq_.size() - 1;
                   ++section) {
                external_trip_ids.push_back(merged_trip);
                section_directions.push_back(
                    trp.stop_headsigns_.empty()
                        ? trp.headsign_
                        : trp.stop_headsigns_.at(section));
                section_providers.push_back(provider);
              }
            }
          }

          assert(s.first_dep_offset_.count() >= -1);
          if (fd != nullptr && s.tag_.valid()) {
            fd->vehicles_.push_back(frequency_vehicle{
                .transport_ = tt.next_transport_idx(),
                .entry_ = entry_base[s.tag_.gtfs_trip_] + s.tag_.row_,
                .k_ = s.tag_.k_,
                .local_first_dep_min_ = s.tag_.local_first_dep_min_});
          }
          add_transport(
              tt, ctx,
              timetable::transport{
                  .bitfield_idx_ =
                      register_bitfield(tt, ctx, s.utc_traffic_days_),
                  .route_idx_ = route_idx,
                  .first_dep_offset_ = {s.first_dep_offset_, s.tz_offset_},
                  .external_trip_ids_ = external_trip_ids,
                  .section_attributes_ = attributes,
                  .section_providers_ = section_providers,
                  .section_directions_ = section_directions});
        }

        tt.finish_route();

        auto const stop_times_begin = ctx.route_stop_times_.size();
        for (auto const [from, to] :
             utl::pairwise(interval{std::size_t{0U}, key.stop_seq_.size()})) {
          // Write departure times of all route services at stop i.
          for (auto const& s : services) {
            ctx.route_stop_times_.emplace_back(s.utc_times_[from * 2]);
          }

          // Write arrival times of all route services at stop i+1.
          for (auto const& s : services) {
            ctx.route_stop_times_.emplace_back(s.utc_times_[to * 2 - 1]);
          }
        }
        auto const stop_times_end = ctx.route_stop_times_.size();
        ctx.route_stop_time_ranges_.emplace_back(
            interval{stop_times_begin, stop_times_end});
      }

      progress_tracker->increment();
    }

    if (shapes_data != nullptr) {
      calculate_shape_offsets_and_bboxes(tt, *shapes_data, shape_states,
                                         trip_data.data_);
    }

    // Build location_routes map
    for (auto l = tt.location_routes_.size(); l != tt.n_locations(); ++l) {
      tt.location_routes_.emplace_back(location_routes[location_idx_t{l}]);
      assert(tt.location_routes_.size() == l + 1U);
    }
  }

  {
    progress_tracker->status("Flex")
        .out_bounds(97.F, 98.F)
        .in_high(route_services.size());

    auto const timer = scoped_timer{"loader.gtfs.write_flex"};

    auto stop_seq = stop_seq_map_t{};
    for (auto const& trp : trip_data.data_) {
      if (trp.flex_time_windows_.empty()) {
        continue;
      }
      expand_flex_trip(tt, ctx, stop_seq, noon_offsets, tt.date_range_, trp);
    }
  }
}

}  // namespace nigiri::loader::gtfs
