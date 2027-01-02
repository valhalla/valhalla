#include "baldr/datetime.h"
#include "baldr/rapidjson_utils.h"
#include "gurka.h"
#include "just_gtfs/just_gtfs.h"
#include "midgard/boost_geom_types.h"
#include "midgard/logging.h"
#include "mjolnir/convert_transit.h"
#include "mjolnir/ingest_transit.h"
#include "proto/common.pb.h"
#include "proto/transit.pb.h"
#include "test.h"

#include <boost/geometry/algorithms/within.hpp>
#include <gtest/gtest.h>

using namespace gtfs;
using namespace std::chrono;
using namespace valhalla;
using namespace valhalla::baldr;
using namespace valhalla::midgard;
using boost::geometry::within;
using rp = rapidjson::Pointer;

// since writing GTFS feeds with C++ is sooo annoying, we'll have some var templates, e.g.
// sv1_id: service 1, ID
//
// a: agency
// b: block
// c: calendar
// e: egress
// f: feed
// p: platform
// sh: shape
// st: station
// sv: service
// t: trip

std::vector<PointLL> polygon_from_geojson(const std::string& geojson) {
  rapidjson::Document response;
  response.Parse(geojson);

  auto feature_count = rp("/features").Get(response)->GetArray().Size();
  for (size_t i = 0; i < feature_count; ++i) {
    std::string type =
        rp("/features/" + std::to_string(i) + "/geometry/type").Get(response)->GetString();

    if (type != "Point") {
      auto geom = rp("/features/" + std::to_string(i) + "/geometry/coordinates" +
                     (type == "Polygon" ? "/0" : ""))
                      .Get(response)
                      ->GetArray();
      std::vector<PointLL> res;
      res.reserve(geom.Size());
      for (size_t j = 0; j < geom.Size(); ++j) {
        auto coord = geom[j].GetArray();
        res.emplace_back(coord[0].GetDouble(), coord[1].GetDouble());
      }
      return res;
    }
  }
  return {};
}

const auto NOW = system_clock::now();
// dynamically get today's date so we don't fail the test at some point
std::string get_date_time_formatted(int offset_days = 0) {
  std::ostringstream iso_date_time;
  NOW.time_since_epoch().count();
  iso_date_time << date::format("%Y%m%d", NOW + hours(offset_days * 24));

  return iso_date_time.str();
}
// dynamically get today's date so we don't fail the test at some point
date::local_seconds parse_date_time_string(const std::string& date_time) {
  std::istringstream in{date_time};
  date::local_seconds tp;
  in >> date::parse("%Y%m%d", tp);
  return tp;
}

// static ids of different feed items, shared amongst tests, we could do more
const std::string a1_id = "TTC";
const std::string a2_id = "TTC2";
const std::string f1_name = "toronto_1";
const std::string f2_name = "toronto_2";
const std::string t1_id = "t1_id";
const std::string t2_id = "t2_id";
const std::string t3_id = "t3_id";
const std::string t4_id = "t4_id";
const std::string st1_id = "st1_id";
const std::string st2_id = "st2_id";
const std::string st3_id = "st3_id";
const std::string st4_id = "st4_id";
const std::string sh1_id = "sh1_id";
const std::string sv1_id = "sv1_id";
const std::string sv2_id = "sv2_id";
const std::string sv3_id = "sv2_id";
const std::string r1_id = "r1_id";
const std::string r2_id = "r2_id";
const std::string b1_id = "b1_id";
const std::string b2_id = "b2_id";
const uint32_t t1_headsecs = 1800; // 30 mins headway
const uint32_t t2_headsecs = 300;  // 5 mins headway
const std::string sv_start = get_date_time_formatted();
const std::string sv_end = get_date_time_formatted(80);
const std::string added_date = get_date_time_formatted(10);
const std::string removed_date = get_date_time_formatted(20);

// the transit shape uses * as separators rather than -/\|

// each station is a number, 1 2 or 3. inside of each station located at the same spot we have
// an in/egress which connections to a station which connects to a platform
// from the platform we should have a connection to another platform at the next station
// it should look like:
//
// street node --> transit connect edge --> egress node --> egress connect edge --> station node -->
// platform connection edge --> platform node --> rail/bus --> platform node (at another station) -->
//
// from here down to station node and out through egress node to the street OR
// keep going on rail/bus/ferry edges to the next platform OR
// if you need to make a transfer you might go down to the station node and back up to an adjacent
// platform at the same station. we should test all of this stuff eventually

// loki::Search won't find osm <-> transit connection edges, so pad with extra edge on each end
// the map should be big enough so that there's one stop_pair with stops in different tiles.
const std::string ascii_map = R"(
        a******************************b********d
        *                              *        *
 A---B--1-------------C----------g--D--2---E    *
                                       *   |    *
                                       *   |    *
                                       *   |    *
                                       *   |    *
                                       *   4****e
                                       *   |
                                       c***3
                                           |
                                           F
                                           |
                                           h
                                           |
                                           G
    )";

// TODO: cant get higher road classes to allow egress/ingress connections, no ped access?
const gurka::ways ways = {{"AB", {{"highway", "primary"}}}, {"BC", {{"highway", "primary"}}},
                          {"CD", {{"highway", "primary"}}}, {"DE", {{"highway", "primary"}}},
                          {"EF", {{"highway", "primary"}}}, {"FG", {{"highway", "primary"}}}};

boost::property_tree::ptree get_config() {

  return test::make_config(VALHALLA_BUILD_DIR "test/data/transit_tests",
                           {{"mjolnir.transit_feeds_dir",
                             VALHALLA_BUILD_DIR "test/data/transit_tests/gtfs_feeds"},
                            {"mjolnir.transit_dir",
                             VALHALLA_BUILD_DIR "test/data/transit_tests/transit_tiles"},
                            {"mjolnir.transit_pbf_limit",
                             "1"}, // so we create more than one file per tile
                            {"mjolnir.hierarchy", "1"},
                            {"mjolnir.timezone", VALHALLA_BUILD_DIR "test/data/tz.sqlite"},
                            {"mjolnir.tile_dir", VALHALLA_BUILD_DIR "test/data/transit_tests/tiles"},
                            {"service_limits.pedestrian.max_multimodal_walking_distance", "100000"}});
}

// put the base in toronto for timezone stuff to work and put it on the edge of a level 2/3 tile
valhalla::gurka::nodelayout create_layout() {
  int gridsize_metres = 1000;
  auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize_metres, {-79.249, 43.749});

  return layout;
}
gurka::map map;

// test to write gtfs files
TEST(GtfsExample, WriteGtfs) {
  auto pt = get_config();
  std::filesystem::path gtfs_dir{pt.get<std::string>("mjolnir.transit_feeds_dir")};
  std::filesystem::remove_all(gtfs_dir);
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_feeds_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_dir"));

  auto layout = create_layout();
  auto st1_ll = layout.find("1");
  auto st2_ll = layout.find("2");
  auto st3_ll = layout.find("3");
  auto st4_ll = layout.find("4");

  Feed f1;
  Feed f2;
  std::filesystem::path f1_path = gtfs_dir;
  f1_path.append(f1_name);
  std::filesystem::create_directories(f1_path);

  std::filesystem::path f2_path = gtfs_dir;
  f2_path.append(f2_name);
  std::filesystem::create_directories(f2_path);

  // write agency.txt
  struct Agency ttc;
  ttc.agency_id = a1_id;
  ttc.agency_name = "Toronto Commission";
  ttc.agency_url = "http://www.ttc.ca";
  ttc.agency_timezone = "America/Toronto";
  f1.add_agency(ttc);

  struct Agency ttc2;
  ttc2.agency_id = a2_id;
  ttc2.agency_name = "Toronto Commission Next Gen";
  ttc2.agency_url = "http://www.ttc-next.ca";
  ttc2.agency_timezone = "America/Toronto";
  f2.add_agency(ttc2);

  f1.write_agencies(f1_path.string());
  f2.write_agencies(f2_path.string());

  // write stops.txt:
  // 1st has all stop objects, egress/station/platform
  // 2nd has only platform, station
  // 3rd has only platform
  struct gtfs::Stop e1;
  e1.stop_id = st1_id + "_egress";
  e1.stop_name = gtfs::Text("FIRST EGRESS");
  e1.coordinates_present = true;
  e1.stop_lat = st1_ll->second.second;
  e1.stop_lon = st1_ll->second.first;
  e1.parent_station = st1_id;
  e1.location_type = gtfs::StopLocationType::EntranceExit;
  e1.wheelchair_boarding = "1";
  f1.add_stop(e1);

  struct gtfs::Stop st1;
  st1.stop_id = st1_id;
  st1.stop_name = gtfs::Text("FIRST STATION");
  st1.coordinates_present = true;
  st1.stop_lat = st1_ll->second.second;
  st1.stop_lon = st1_ll->second.first;
  st1.parent_station = "";
  st1.location_type = gtfs::StopLocationType::Station;
  st1.wheelchair_boarding = "1";
  f1.add_stop(st1);

  struct gtfs::Stop p1;
  p1.stop_id = st1_id + "_platform";
  p1.stop_name = gtfs::Text("FIRST STOP");
  p1.coordinates_present = true;
  p1.stop_lat = st1_ll->second.second;
  p1.stop_lon = st1_ll->second.first;
  p1.parent_station = st1_id;
  p1.location_type = gtfs::StopLocationType::StopOrPlatform;
  p1.wheelchair_boarding = "1";
  f1.add_stop(p1);

  struct gtfs::Stop st2;
  st2.stop_id = st2_id;
  st2.stop_name = gtfs::Text("SECOND STATION");
  st2.coordinates_present = true;
  st2.stop_lat = st2_ll->second.second;
  st2.stop_lon = st2_ll->second.first;
  st2.parent_station = "";
  st2.location_type = gtfs::StopLocationType::Station;
  st2.stop_timezone = "America/Toronto";
  st2.wheelchair_boarding = "1";
  f1.add_stop(st2);
  f2.add_stop(st2);

  struct gtfs::Stop p2;
  p2.stop_id = st2_id + "_platform";
  p2.stop_name = gtfs::Text("SECOND STOP");
  p2.coordinates_present = true;
  p2.stop_lat = st2_ll->second.second;
  p2.stop_lon = st2_ll->second.first;
  p2.parent_station = st2_id;
  p2.location_type = gtfs::StopLocationType::StopOrPlatform;
  p2.stop_timezone = "America/Toronto";
  p2.wheelchair_boarding = "1";
  f1.add_stop(p2);
  f2.add_stop(p2);

  struct gtfs::Stop p3;
  p3.stop_id = st3_id;
  p3.stop_name = gtfs::Text("THIRD STOP");
  p3.coordinates_present = true;
  p3.stop_lat = st3_ll->second.second;
  p3.stop_lon = st3_ll->second.first;
  p3.parent_station = "";
  p3.location_type = gtfs::StopLocationType::StopOrPlatform;
  p3.stop_timezone = "America/Toronto";
  p3.wheelchair_boarding = "1";
  f1.add_stop(p3);

  struct gtfs::Stop p4;
  p4.stop_id = st4_id;
  p4.stop_name = gtfs::Text("FOURTH STOP");
  p4.coordinates_present = true;
  p4.stop_lat = st4_ll->second.second;
  p4.stop_lon = st4_ll->second.first;
  p4.parent_station = "";
  p4.location_type = gtfs::StopLocationType::StopOrPlatform;
  p4.stop_timezone = "America/Toronto";
  p4.wheelchair_boarding = "1";
  f2.add_stop(p4);

  f1.write_stops(f1_path.string());
  f2.write_stops(f2_path.string());

  // write routes.txt
  struct Route r1;
  r1.route_id = r1_id;
  r1.route_type = RouteType::Subway;
  r1.agency_id = a1_id;
  r1.route_short_name = "ba";
  r1.route_long_name = "bababa";
  r1.route_desc = "this is the first route for TTC";
  r1.route_color = "ff0000";
  r1.route_text_color = "00ff00";
  f1.add_route(r1);

  struct Route r2;
  r2.route_id = r2_id;
  r2.route_type = RouteType::Subway;
  r2.agency_id = a2_id;
  r2.route_short_name = "ba2";
  r2.route_long_name = "bababa2";
  r2.route_desc = "this is the first route for TTC2";
  r2.route_color = "0000ff";
  r2.route_text_color = "001100";
  f2.add_route(r2);

  f1.write_routes(f1_path.string());
  f2.write_routes(f2_path.string());

  // write trips.txt
  struct gtfs::Trip t1;
  t1.route_id = r1_id;
  t1.service_id = sv1_id;
  t1.trip_id = t1_id;
  t1.trip_headsign = "hello";
  t1.block_id = b1_id;
  t1.shape_id = sh1_id;
  t1.wheelchair_accessible = gtfs::TripAccess::Yes;
  t1.bikes_allowed = gtfs::TripAccess::No;
  f1.add_trip(t1);

  struct gtfs::Trip t2;
  t2.route_id = r1_id;
  t2.service_id = sv2_id;
  t2.trip_id = t2_id;
  t2.trip_headsign = "bonjour";
  t2.block_id = b2_id;
  t2.wheelchair_accessible = gtfs::TripAccess::Yes;
  t2.bikes_allowed = gtfs::TripAccess::No;
  f1.add_trip(t2);

  struct gtfs::Trip t3;
  t3.route_id = r2_id;
  t3.service_id = sv3_id;
  t3.trip_id = t3_id;
  t3.trip_headsign = "grüß gott!";
  t3.wheelchair_accessible = gtfs::TripAccess::Yes;
  t3.bikes_allowed = gtfs::TripAccess::No;
  f2.add_trip(t3);

  struct gtfs::Trip t4;
  t4.route_id = r2_id;
  t4.service_id = sv3_id;
  t4.trip_id = t4_id;
  t4.trip_headsign = "grüß gott!";
  t4.wheelchair_accessible = gtfs::TripAccess::Yes;
  t4.bikes_allowed = gtfs::TripAccess::No;
  f2.add_trip(t4);

  f1.write_trips(f1_path.string());
  f2.write_trips(f2_path.string());

  // write stop_times.txt
  struct StopTime t1p1;
  t1p1.trip_id = t1_id;
  t1p1.stop_id = st1_id + "_platform";
  t1p1.stop_sequence = 0;
  t1p1.arrival_time = Time("6:00:00");
  t1p1.departure_time = Time("6:00:00");
  t1p1.stop_headsign = "t1p1";
  t1p1.shape_dist_traveled = 0.0;
  t1p1.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t1p1);

  struct StopTime t1p2;
  t1p2.trip_id = t1_id;
  t1p2.stop_id = st2_id + "_platform";
  t1p2.stop_sequence = 1;
  t1p2.arrival_time = Time("6:03:00");
  t1p2.departure_time = Time("6:03:00");
  t1p2.stop_headsign = "t1p2";
  t1p2.shape_dist_traveled = 3.0;
  t1p2.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t1p2);

  struct StopTime t1p3;
  t1p3.trip_id = t1_id;
  t1p3.stop_id = st3_id;
  t1p3.stop_sequence = 2;
  t1p3.arrival_time = Time("6:06:00");
  t1p3.departure_time = Time("6:06:00");
  t1p3.stop_headsign = "t1p3";
  t1p3.shape_dist_traveled = 6.0;
  t1p3.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t1p3);

  struct StopTime t2p1;
  t2p1.trip_id = t2_id;
  t2p1.stop_id = st1_id + "_platform";
  t2p1.stop_sequence = 0;
  t2p1.arrival_time = Time("10:00:00");
  t2p1.departure_time = Time("10:00:00");
  t2p1.stop_headsign = "t2p1";
  t2p1.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t2p1);

  struct StopTime t2p2;
  t2p2.trip_id = t2_id;
  t2p2.stop_id = st2_id + "_platform";
  t2p2.stop_sequence = 1;
  t2p2.arrival_time = Time("10:03:00");
  t2p2.departure_time = Time("10:03:00");
  t2p2.stop_headsign = "t2p2";
  t2p2.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t2p2);

  struct StopTime t2p3;
  t2p3.trip_id = t2_id;
  t2p3.stop_id = st3_id;
  t2p3.stop_sequence = 2;
  t2p3.arrival_time = Time("10:06:00");
  t2p3.departure_time = Time("10:06:00");
  t2p3.stop_headsign = "t2p3";
  t2p3.timepoint = gtfs::StopTimePoint::Exact;
  f1.add_stop_time(t2p3);

  // add one stop_pair which has the same
  struct StopTime t3p1;
  t3p1.trip_id = t3_id;
  t3p1.stop_id = st2_id + "_platform";
  t3p1.stop_sequence = 0;
  t3p1.arrival_time = Time("10:03:00");
  t3p1.departure_time = Time("10:03:00");
  t3p1.stop_headsign = "t3p1";
  t3p1.timepoint = gtfs::StopTimePoint::Exact;
  f2.add_stop_time(t3p1);

  struct StopTime t3p2;
  t3p2.trip_id = t3_id;
  t3p2.stop_id = st4_id;
  t3p2.stop_sequence = 1;
  t3p2.arrival_time = Time("10:06:00");
  t3p2.departure_time = Time("10:06:00");
  t3p2.stop_headsign = "t3p2";
  t3p2.timepoint = gtfs::StopTimePoint::Exact;
  f2.add_stop_time(t3p2);

  // TODO: smth doesn't work here, we fail some departures' elapsed_time test and there's 2 more
  // transit edges all of a sudden
  struct StopTime t3p3;
  t3p3.trip_id = t4_id;
  t3p3.stop_id = st2_id + "_platform";
  t3p3.stop_sequence = 0;
  t3p3.arrival_time = Time("23:58:00");
  t3p3.departure_time = Time("23:58:00");
  t3p3.stop_headsign = "t3p3";
  t3p3.timepoint = gtfs::StopTimePoint::Exact;
  f2.add_stop_time(t3p3);

  struct StopTime t3p4;
  t3p4.trip_id = t4_id;
  t3p4.stop_id = st4_id;
  t3p4.stop_sequence = 1;
  t3p4.arrival_time = Time("24:02:00");
  t3p4.departure_time = Time("24:02:00");
  t3p4.stop_headsign = "t3p4";
  t3p4.timepoint = gtfs::StopTimePoint::Exact;
  f2.add_stop_time(t3p4);

  f1.write_stop_times(f1_path.string());
  f2.write_stop_times(f2_path.string());

  // write calendar.txt
  struct CalendarItem c1;
  c1.service_id = sv1_id;
  c1.monday = CalendarAvailability::Available;
  c1.tuesday = CalendarAvailability::Available;
  c1.wednesday = CalendarAvailability::Available;
  c1.thursday = CalendarAvailability::Available;
  c1.friday = CalendarAvailability::Available;
  c1.saturday = CalendarAvailability::Available;
  c1.sunday = CalendarAvailability::Available;
  c1.start_date = Date(sv_start);
  c1.end_date = Date(sv_end);
  f1.add_calendar_item(c1);

  // only week days are available, no service on weekends, add to both feeds
  struct CalendarItem c2;
  c2.service_id = sv2_id;
  c2.monday = CalendarAvailability::Available;
  c2.tuesday = CalendarAvailability::Available;
  c2.wednesday = CalendarAvailability::Available;
  c2.thursday = CalendarAvailability::Available;
  c2.friday = CalendarAvailability::Available;
  c2.saturday = CalendarAvailability::NotAvailable;
  c2.sunday = CalendarAvailability::NotAvailable;
  c2.start_date = Date(sv_start);
  c2.end_date = Date(sv_end);
  f1.add_calendar_item(c2);

  // only week days are available, no service on weekends, add to both feeds
  struct CalendarItem c3;
  c3.service_id = sv3_id;
  c3.monday = CalendarAvailability::Available;
  c3.tuesday = CalendarAvailability::Available;
  c3.wednesday = CalendarAvailability::Available;
  c3.thursday = CalendarAvailability::Available;
  c3.friday = CalendarAvailability::Available;
  c3.saturday = CalendarAvailability::Available;
  c3.sunday = CalendarAvailability::NotAvailable;
  c3.start_date = Date(sv_start);
  c3.end_date = Date(sv_end);
  f2.add_calendar_item(c3);

  f1.write_calendar(f1_path.string());
  f2.write_calendar(f2_path.string());

  // write calendar_dates.txt
  struct CalendarDate servAdded;
  servAdded.service_id = sv1_id;
  servAdded.date = Date(added_date);
  servAdded.exception_type = gtfs::CalendarDateException::Added;

  struct CalendarDate servRemoved;
  servRemoved.service_id = sv1_id;
  servRemoved.date = Date(removed_date);
  servRemoved.exception_type = gtfs::CalendarDateException::Removed;

  f1.add_calendar_date(servAdded);
  f1.add_calendar_date(servRemoved);
  f1.write_calendar_dates(f1_path.string());

  // write shapes.txt
  // TODO: write shapes before stop_times so that we can determine the correct travelled distance
  for (const auto& shape_ll : std::vector<PointLL>{layout["1"], layout["a"], layout["b"], layout["2"],
                                                   layout["c"], layout["3"]}) {
    struct ShapePoint sp;
    sp.shape_id = sh1_id;
    sp.shape_pt_lat = shape_ll.second;
    sp.shape_pt_lon = shape_ll.first;
    sp.shape_pt_sequence = f1.get_shapes().size();
    f1.add_shape(sp);
  }
  f1.write_shapes(f1_path.string());

  // write frequencies.txt
  struct Frequency freqBased;
  freqBased.trip_id = t1_id;
  freqBased.start_time = Time(6, 0, 0);
  freqBased.end_time = Time(22, 0, 0);
  freqBased.headway_secs = t1_headsecs;
  freqBased.exact_times = gtfs::FrequencyTripService::FrequencyBased;

  struct Frequency schedBased;
  schedBased.trip_id = t2_id;
  schedBased.start_time = Time(10, 0, 0);
  schedBased.end_time = Time(22, 0, 0);
  schedBased.headway_secs = t2_headsecs;
  schedBased.exact_times = gtfs::FrequencyTripService::FrequencyBased;

  f1.add_frequency(freqBased);
  f1.add_frequency(schedBased);
  f1.write_frequencies(f1_path.string());

  Feed f1_reader(f1_path.string());
  Feed f2_reader(f2_path.string());
  f1_reader.read_feed();
  f2_reader.read_feed();

  // make sure files are actually written

  // feed1
  auto routes = f1_reader.get_routes();
  EXPECT_EQ(routes.size(), 1);
  EXPECT_EQ(routes[0].route_id, r1_id);

  auto trips = f1_reader.get_trips();
  EXPECT_EQ(trips.size(), 2);
  EXPECT_EQ(trips[0].trip_id, t1_id);

  auto stops = f1_reader.get_stops();
  EXPECT_EQ(stops.size(), 6);
  EXPECT_EQ(stops[0].stop_id, st1_id);

  auto shapes = f1_reader.get_shapes();
  EXPECT_EQ(shapes.size(), 6);
  EXPECT_EQ(shapes[0].shape_id, sh1_id);

  auto calendarGTFS = f1_reader.get_calendar();
  EXPECT_EQ(calendarGTFS.size(), 2);
  EXPECT_EQ(calendarGTFS[0].service_id, sv1_id);

  auto calendarExceptions = f1_reader.get_calendar_dates();
  EXPECT_EQ(calendarExceptions.size(), 2);
  EXPECT_EQ(calendarExceptions[0].exception_type,
            gtfs::CalendarDateException::Added); // service added
  EXPECT_EQ(calendarExceptions[1].exception_type,
            gtfs::CalendarDateException::Removed); // service added

  auto frequencies = f1_reader.get_frequencies();
  EXPECT_EQ(frequencies.size(), 2);
  EXPECT_EQ(frequencies[0].exact_times, gtfs::FrequencyTripService::FrequencyBased);
  EXPECT_EQ(frequencies[1].exact_times, gtfs::FrequencyTripService::FrequencyBased);

  // feed2
  routes = f2_reader.get_routes();
  EXPECT_EQ(routes.size(), 1);
  EXPECT_EQ(routes[0].route_id, r2_id);

  trips = f2_reader.get_trips();
  EXPECT_EQ(trips.size(), 2);
  EXPECT_EQ(trips[0].trip_id, t3_id);

  stops = f2_reader.get_stops();
  EXPECT_EQ(stops.size(), 3);
  EXPECT_EQ(stops[0].stop_id, st2_id);

  shapes = f2_reader.get_shapes();
  EXPECT_EQ(shapes.size(), 0);

  calendarGTFS = f2_reader.get_calendar();
  EXPECT_EQ(calendarGTFS.size(), 1);
  EXPECT_EQ(calendarGTFS[0].service_id, sv2_id);

  calendarExceptions = f2_reader.get_calendar_dates();
  EXPECT_EQ(calendarExceptions.size(), 0);

  frequencies = f2_reader.get_frequencies();
  EXPECT_EQ(frequencies.size(), 0);
}

TEST(GtfsExample, MakeProto) {
  auto pt = get_config();

  // constants written in the last function
  auto serviceStartDate = (parse_date_time_string(sv_start) - DateTime::pivot_date_).count();
  auto serviceEndDate =
      (parse_date_time_string(sv_end) - DateTime::pivot_date_).count() + kSecondsPerDay - 1;
  auto addedDate = (parse_date_time_string(added_date) - DateTime::pivot_date_).count();
  auto removedDate = (parse_date_time_string(removed_date) - DateTime::pivot_date_).count();

  // spawn threads to download all the tiles returning a list of
  // tiles that ended up having dangling stop pairs
  auto dangling_tiles = valhalla::mjolnir::ingest_transit(pt);

  // spawn threads to connect dangling stop pairs to adjacent tiles' stops
  valhalla::mjolnir::stitch_transit(pt, dangling_tiles);
  // call the two functions, in main valhalla_ingest-transit it's gonna write protobufs
  std::filesystem::recursive_directory_iterator transit_file_itr(
      pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::recursive_directory_iterator end_file_itr;

  std::unordered_set<std::string> stops;
  std::unordered_set<std::string> stop_pairs;
  std::unordered_set<std::string> routes;
  std::unordered_set<uint32_t> service_start_dates;
  std::unordered_set<uint32_t> service_end_dates;
  std::unordered_set<uint32_t> service_added_dates;
  std::unordered_set<uint32_t> service_except_dates;
  std::unordered_set<uint32_t> headway_seconds;

  std::vector<float> first_origin_dist_traveled;
  std::vector<float> last_dest_dist_traveled;

  auto layout = create_layout();

  size_t shapes = 0;
  // for each pbf.
  for (; transit_file_itr != end_file_itr; ++transit_file_itr) {
    if (std::filesystem::is_regular_file(transit_file_itr->path())) {
      std::string fname = transit_file_itr->path().string();
      mjolnir::Transit transit = mjolnir::read_pbf(fname);

      if (std::isdigit(fname.back())) {
        // we produce 2 pbf tiles on purpose, where the last one (xx.pbf.0) only has a bunch of stop
        // pairs
        EXPECT_NE(transit.stop_pairs_size(), 0);
      }

      // make sure we are looking at a pbf file

      // make sure that the data written in the previous test is readable through pbfs
      // shape info
      // becomes 1 shape from 4 shape_points last test

      shapes += transit.shapes().size();
      // stop(node) info
      for (const auto& node : transit.nodes()) {
        stops.insert(node.onestop_id());
        if (node.type() == static_cast<uint32_t>(NodeType::kTransitEgress)) {
          EXPECT_NE(node.traversability(), static_cast<uint32_t>(Traversability::kNone));
        }
      }

      // routes info
      for (const auto& route : transit.routes()) {
        routes.insert(route.onestop_id());
      }

      // stop_pair info
      for (int i = 0; i < transit.stop_pairs_size(); i++) {
        EXPECT_TRUE(transit.stop_pairs(i).has_origin_graphid());
        EXPECT_TRUE(transit.stop_pairs(i).has_destination_graphid());
      }

      // calendar information
      for (const auto& stop_pair : transit.stop_pairs()) {
        EXPECT_TRUE(stop_pair.has_origin_graphid());
        EXPECT_TRUE(stop_pair.has_destination_graphid());
        stop_pairs.insert(stop_pair.origin_onestop_id());
        stop_pairs.insert(stop_pair.destination_onestop_id());
        service_start_dates.insert(stop_pair.service_start_date());
        service_end_dates.insert(stop_pair.service_end_date());
        if (stop_pair.has_frequency_headway_seconds()) {
          headway_seconds.insert(stop_pair.frequency_headway_seconds());
        }
        for (const auto& added_date : stop_pair.service_added_dates()) {
          service_added_dates.insert(added_date);
        }
        for (const auto& except_date : stop_pair.service_except_dates()) {
          service_except_dates.insert(except_date);
        }

        // make sure:
        //   - the first stop pair has 0 as origin_dist_traveled
        //   - the last stop pair of tripOne has exactly 6.0f and tripTwo has the full shape length
        if (stop_pair.origin_onestop_id() == f1_name + "_" + st1_id + "_platform") {
          first_origin_dist_traveled.push_back(stop_pair.origin_dist_traveled());
        } else if (stop_pair.destination_onestop_id() == f1_name + "_" + st3_id) {
          last_dest_dist_traveled.push_back(stop_pair.destination_dist_traveled());
        }
      }
    }
  }

  EXPECT_EQ(shapes, 2);

  // routes
  EXPECT_TRUE(routes.find(f1_name + "_" + r1_id) != routes.end());
  EXPECT_TRUE(routes.find(f2_name + "_" + r2_id) != routes.end());
  EXPECT_EQ(routes.size(), 2);

  // stops
  std::string stopIds[4] = {f1_name + "_" + st1_id, f1_name + "_" + st2_id, f1_name + "_" + st3_id,
                            f2_name + "_" + st4_id};
  EXPECT_EQ(stops.size(), 15);
  for (const auto& stopID : stopIds) {
    EXPECT_TRUE(stops.find(stopID) != stops.end());
  }

  // stop_pairs, we have 5 in total since one stop_pair is across 2 tiles
  std::string stop_pair_ids[4] = {f1_name + "_" + st1_id + "_platform",
                                  f1_name + "_" + st2_id + "_platform", f1_name + "_" + st3_id,
                                  f2_name + "_" + st4_id};
  EXPECT_EQ(stop_pairs.size(), 5);
  for (const auto& stop_pair_id : stop_pair_ids) {
    EXPECT_TRUE(stops.find(stop_pair_id) != stops.end());
  }
  // we have 4 here since we have the first stop_pair in two tiles on two trips
  EXPECT_EQ(first_origin_dist_traveled.size(), 4);
  for (const auto& dist : first_origin_dist_traveled) {
    EXPECT_EQ(dist, 0.f);
  }
  EXPECT_EQ(last_dest_dist_traveled.size(), 2);
  // Only one shape was present, for the other one we have to generate
  // the edge's shapes from the the stop locations in convert_transit,
  // in the pbf the dist_traveled will be empty for that one though
  EXPECT_TRUE(std::find(last_dest_dist_traveled.begin(), last_dest_dist_traveled.end(), 6.0f) !=
              last_dest_dist_traveled.end());
  EXPECT_TRUE(std::find(last_dest_dist_traveled.begin(), last_dest_dist_traveled.end(), 0.0f) !=
              last_dest_dist_traveled.end());

  // service
  EXPECT_EQ(service_start_dates.size(), 1);
  EXPECT_EQ(*service_start_dates.begin(), serviceStartDate);

  EXPECT_EQ(service_end_dates.size(), 1);
  EXPECT_EQ(*service_end_dates.begin(), serviceEndDate);

  EXPECT_EQ(service_added_dates.size(), 1);
  EXPECT_EQ(*service_added_dates.begin(), addedDate);

  EXPECT_EQ(service_except_dates.size(), 1);
  EXPECT_EQ(*service_except_dates.begin(), removedDate);

  EXPECT_EQ(headway_seconds.size(), 2);
  EXPECT_TRUE(headway_seconds.find(t1_headsecs) != headway_seconds.end());
  EXPECT_TRUE(headway_seconds.find(t2_headsecs) != headway_seconds.end());
}

TEST(GtfsExample, MakeTile) {
  boost::property_tree::ptree pt = get_config();

  auto layout = create_layout();
  auto station_one_ll = layout.find("1");
  auto station_two_ll = layout.find("2");
  auto station_three_ll = layout.find("3");
  auto station_four_ll = layout.find("4");

  // Tuesday, only to get the dow for getting the departures from tiles
  // it's fine to hard-code, would be more hassle to dynamically allocate
  // as we'd need to make sure we're not falling on a weekend (no service2)
  auto dt = "2023-03-28";
  auto dt_date = DateTime::get_formatted_date(dt);
  auto dt_date_days = DateTime::days_from_pivot_date(dt_date);
  auto dt_dow = DateTime::day_of_week_mask(dt);

  // this creates routable transit tiles but doesnt connect them to the rest of the graph
  auto all_tiles = valhalla::mjolnir::convert_transit(pt);

  // now we have to build the tiles again to get the transit tiles connected to the regular graph
  map = gurka::buildtiles(layout, ways, {}, {}, pt);

  // files are already going to be written from
  std::filesystem::recursive_directory_iterator transit_file_itr(
      pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::recursive_directory_iterator end_file_itr;

  GraphReader reader(pt.get_child("mjolnir"));
  auto tileids = reader.GetTileSet();
  size_t transit_nodes = 0;
  std::unordered_map<baldr::Use, size_t> uses;
  std::unordered_set<uint32_t> routes_colors;
  std::unordered_set<std::string> routes_onestopids;
  std::unordered_set<std::string> deps_route_oid;
  // std::unordered_map<GraphId, baldr::TransitSchedule> schedules;

  for (auto tileid : tileids) {
    LOG_INFO("Working on : " + std::to_string(tileid));
    graph_tile_ptr tile = reader.GetGraphTile(tileid);

    uint32_t date_created = tile->header()->date_created();
    bool date_before_tile = dt_date_days < date_created;
    uint32_t dt_day = date_before_tile ? 0 : dt_date_days - date_created;
    for (const auto& edge : tile->GetDirectedEdges()) {
      uses[edge.use()]++;
      // nothing here was built with elevation, so every edge has to carry the no-data sentinel
      EXPECT_EQ(tile->edgeinfo(&edge).mean_elevation(), kNoElevationData);
      if (edge.use() == Use::kTransitConnection) {
        EXPECT_TRUE((edge.forwardaccess() & kPedestrianAccess) ||
                    (edge.reverseaccess() & kPedestrianAccess));
      } else if (edge.use() == Use::kRail || edge.use() == Use::kBus) {
        const auto dep = tile->GetNextDeparture(edge.lineid(), 21600, // 06:00 am
                                                dt_day, dt_dow, date_before_tile, false, false);
        EXPECT_EQ(dep->elapsed_time(), 180);
        const auto shape = tile->edgeinfo(&edge).encoded_shape();
        EXPECT_FALSE(shape.empty());
        dep->routeindex();
      }
    }

    if (tileid.level() != TileHierarchy::GetTransitLevel().level) {
      continue;
    }

    if (tile->GetStopOneStops().empty()) {
      LOG_ERROR("NO one stops found");
    }
    auto tileStops = tile->GetStopOneStops();
    if (tile->GetNodes().size() == 0) {
      LOG_WARN("There are no nodes inside tile " + std::to_string(tileid));
    } else {
      LOG_INFO("There are " + std::to_string(tile->GetNodes().size()) + " nodes inside tile " +
               std::to_string(tileid));
    }
    transit_nodes += tile->header()->nodecount();
    std::unordered_set<NodeType> node_types = {NodeType::kMultiUseTransitPlatform,
                                               NodeType::kTransitStation, NodeType::kTransitEgress};
    std::vector<PointLL> station_coords = {station_one_ll->second, station_two_ll->second,
                                           station_three_ll->second, station_four_ll->second};
    for (const auto& node : tile->GetNodes()) {
      auto currNode_type = node_types.find(node.type());
      EXPECT_NE(node_types.end(), currNode_type);
      auto node_ll = node.latlng(tile->header()->base_ll());
      bool coordinates_found = false;
      for (const auto& station_coord : station_coords) {
        coordinates_found = coordinates_found || node_ll.ApproximatelyEqual(station_coord);
      }
      EXPECT_TRUE(coordinates_found);
      // some GTFS stops don't define a timezone, but we fall back to our own
      EXPECT_EQ(node.timezone(), 145); // America/Toronto
    }

    for (const auto& route_idx : {0, 1}) {
      // swallow exception for out-of-bounds
      try {
        const auto route = tile->GetTransitRoute(route_idx);
        if (!route) {
          break;
        }
        routes_colors.insert(route->route_color());
        routes_onestopids.insert(tile->GetName(route->one_stop_offset()));
      } catch (...) {};
    }

    for (const auto& departure : tile->GetTransitDepartures()) {
      TransitDeparture* currDeparture = departure.second;
      auto transit_route = tile->GetTransitRoute(currDeparture->routeindex());
      deps_route_oid.insert(tile->GetName(transit_route->one_stop_offset()));
    }

    for (uint32_t schedule_it = 0; schedule_it < tile->header()->schedulecount(); schedule_it++) {
      auto* tileSchedule = tile->GetTransitSchedule(schedule_it);
      // we either remove a date or we don't allow weekends, so it's neither all days, nor no days
      EXPECT_NE(tileSchedule->days(), (static_cast<int64_t>(1) << 60) - 1);
      EXPECT_NE(tileSchedule->days(), 0);
      // TODO: why is 59 and not 60? see service_days.cc::get_service_days: we add 59 days, not 60?
      EXPECT_EQ(tileSchedule->end_day(), 59);
    }
  }

  // test route onestop ids, also in the departures
  const auto onestopids = {f1_name + "_" + r1_id, f2_name + "_" + r2_id};
  for (const auto& oid : onestopids) {
    EXPECT_TRUE(routes_onestopids.find(oid) != routes_onestopids.end());
    EXPECT_TRUE(deps_route_oid.find(oid) != deps_route_oid.end());
  }
  // test route colors
  const auto colors = {"0000ff", "ff0000"};
  for (const auto& c : colors) {
    EXPECT_TRUE(routes_colors.find(strtol(c, nullptr, 16)) != routes_colors.end());
  }

  EXPECT_EQ(transit_nodes, 15);
  EXPECT_EQ(uses[Use::kRoad], 14); // + 2 shortcuts
  EXPECT_EQ(uses[Use::kTransitConnection], 20);
  EXPECT_EQ(uses[Use::kPlatformConnection], 10);
  EXPECT_EQ(uses[Use::kEgressConnection], 10);
  // TODO: this is the only time in the graph that we dont have opposing directed edges (should fix)
  EXPECT_EQ(uses[Use::kRail], 3);
}

TEST(GtfsExample, FrequencyDepartureBeforeEndTime) {
  boost::property_tree::ptree pt = get_config();
  GraphReader reader(pt.get_child("mjolnir"));

  // Tuesday, so both frequency trips run
  auto dt = "2023-03-28";
  auto dt_date_days = DateTime::days_from_pivot_date(DateTime::get_formatted_date(dt));
  auto dt_dow = DateTime::day_of_week_mask(dt);

  // t1 runs every 30 minutes until 22:00
  const uint32_t current_time = 78300; // 21:45, no next departure on this day
  size_t frequency_deps = 0;
  for (auto tileid : reader.GetTileSet()) {
    graph_tile_ptr tile = reader.GetGraphTile(tileid);
    uint32_t date_created = tile->header()->date_created();
    bool date_before_tile = dt_date_days < date_created;
    uint32_t dt_day = date_before_tile ? 0 : dt_date_days - date_created;

    for (const auto& edge : tile->GetDirectedEdges()) {
      if (!edge.IsTransitLine()) {
        continue;
      }
      const auto dep = tile->GetNextDeparture(edge.lineid(), current_time, dt_day, dt_dow,
                                              date_before_tile, false, false);
      if (!dep || dep->type() != kFrequencySchedule) {
        continue;
      }
      ++frequency_deps;
      EXPECT_GE(dep->departure_time(), current_time);
      EXPECT_LT(dep->departure_time(), dep->end_time());
      EXPECT_EQ(dep->frequency(), t2_headsecs);
    }
  }
  EXPECT_EQ(frequency_deps, 2);
}

// A frequency based departure is computed on request and returned by value. The departure
// stored in the tile must not be modified by that.
TEST(GtfsExample, TransitDepartureByTripId) {
  boost::property_tree::ptree pt = get_config();
  GraphReader reader(pt.get_child("mjolnir"));

  auto dt = "2023-03-28";
  auto dt_date_days = DateTime::days_from_pivot_date(DateTime::get_formatted_date(dt));
  auto dt_dow = DateTime::day_of_week_mask(dt);

  const uint32_t first_time = 21600; // 06:00
  size_t frequency_deps = 0;
  for (auto tileid : reader.GetTileSet()) {
    graph_tile_ptr tile = reader.GetGraphTile(tileid);
    uint32_t date_created = tile->header()->date_created();
    bool date_before_tile = dt_date_days < date_created;
    uint32_t dt_day = date_before_tile ? 0 : dt_date_days - date_created;

    for (const auto& edge : tile->GetDirectedEdges()) {
      if (!edge.IsTransitLine()) {
        continue;
      }
      const auto first = tile->GetNextDeparture(edge.lineid(), first_time, dt_day, dt_dow,
                                                date_before_tile, false, false);
      if (!first || first->type() != kFrequencySchedule) {
        continue;
      }
      ++frequency_deps;

      // asking for a moment just after one departure gives the following one
      const uint32_t later = first->departure_time() + 1;
      const auto next = tile->GetTransitDeparture(edge.lineid(), first->tripid(), later);
      ASSERT_TRUE(next.has_value());
      EXPECT_EQ(next->tripid(), first->tripid());
      EXPECT_EQ(next->departure_time(), first->departure_time() + first->frequency());
      EXPECT_EQ(next->end_time(), first->end_time());
      EXPECT_EQ(next->elapsed_time(), first->elapsed_time());

      // the earlier result and the data in the tile are unaffected
      const auto again = tile->GetTransitDeparture(edge.lineid(), first->tripid(), first_time);
      ASSERT_TRUE(again.has_value());
      EXPECT_EQ(again->departure_time(), first->departure_time());

      EXPECT_FALSE(tile->GetTransitDeparture(edge.lineid(), first->tripid(), first->end_time()));
      EXPECT_FALSE(tile->GetTransitDeparture(edge.lineid(), first->tripid() + 1000, first_time));
    }
  }
  EXPECT_GT(frequency_deps, 0);
}

TEST(GtfsExample, bicycle_locate) {
  std::string response;
  gurka::do_action(valhalla::Options::locate, map, {"1"}, "bicycle", {}, {}, &response);

  rapidjson::Document json;
  json.Parse(response);
  ASSERT_FALSE(json.HasParseError());
  ASSERT_TRUE(json.IsArray());
  EXPECT_EQ(json.Size(), 1);
}

TEST(GtfsExample, route_trip1) {
  // here we request with tmrw 05:50 am
  const auto tmrw_time =
      date::floor<date::days>(std::chrono::system_clock::now() + std::chrono::hours(24)) +
      std::chrono::hours(5) + std::chrono::minutes(50);
  std::ostringstream iso_date_time;
  iso_date_time << date::format("%FT%R", tmrw_time);
  std::string req_time = iso_date_time.str();

  std::string res_json;
  valhalla::Api res =
      gurka::do_action(valhalla::Options::route, map, {"A", "G"}, "multimodal",
                       {{"/date_time/type", "1"},
                        {"/date_time/value", req_time},
                        {"/costing_options/pedestrian/transit_start_end_max_distance", "20000"}},
                       {}, &res_json);

  // test the PBF output
  EXPECT_EQ(res.directions().routes().size(), 1);
  EXPECT_EQ(res.directions().routes(0).legs().size(), 1);

  const auto& leg = res.directions().routes(0).legs(0);
  EXPECT_NEAR(leg.summary().length(), 41.036, 0.001);
  EXPECT_EQ(leg.maneuver(0).type(), DirectionsLeg_Maneuver_Type_kStart);
  EXPECT_EQ(leg.maneuver(1).type(), DirectionsLeg_Maneuver_Type_kTransitConnectionStart);
  EXPECT_EQ(leg.maneuver(2).type(), DirectionsLeg_Maneuver_Type_kTransit);
  EXPECT_EQ(leg.maneuver(2).transit_type(), valhalla::TransitType::kMetro);

  const auto& transit_info = leg.maneuver(2).transit_info();
  EXPECT_EQ(transit_info.onestop_id(), f1_name + "_" + r1_id);
  EXPECT_EQ(transit_info.headsign(), "hello");
  EXPECT_EQ(transit_info.transit_stops().size(), 3);
  EXPECT_EQ(transit_info.transit_stops(0).type(), TransitPlatformInfo_Type_kStation);
  // TODO: JSON & PBF disagree: see TODO at beginning of triplegbuilder_util.h::AddTransitInfo
  // EXPECT_EQ(transit_info.transit_stops(0).onestop_id(), f1_name + "_" + st1_id);
  // EXPECT_EQ(transit_info.transit_stops(2).onestop_id(), f1_name + "_" + st3_id +
  // "_transit_station");

  EXPECT_EQ(transit_info.transit_stops(0).arrival_date_time(), "");
  EXPECT_EQ(transit_info.transit_stops(2).departure_date_time(), "");

  // test the JSON output
  rapidjson::Document doc;
  auto& res_doc = doc.Parse(res_json);
  EXPECT_EQ(res_doc["trip"]["legs"].GetArray().Size(), 1);

  const auto& leg_json = res_doc["trip"]["legs"].GetArray()[0];
  EXPECT_NEAR(leg_json["summary"]["time"].GetDouble(), 8797.470, 0.001);
  EXPECT_NEAR(leg_json["summary"]["length"].GetDouble(), 41.036, 0.001);
  EXPECT_EQ(leg_json["maneuvers"][0]["type"].GetUint(),
            static_cast<uint32_t>(DirectionsLeg::Maneuver::kStart));
  EXPECT_EQ(leg_json["maneuvers"][1]["type"].GetUint(),
            static_cast<uint32_t>(DirectionsLeg::Maneuver::kTransitConnectionStart));
  EXPECT_EQ(leg_json["maneuvers"][2]["type"].GetUint(),
            static_cast<uint32_t>(DirectionsLeg::Maneuver::kTransit));
  EXPECT_EQ(leg_json["maneuvers"][2]["travel_type"], "metro");

  const auto& ti_json = leg_json["maneuvers"][2]["transit_info"];
  EXPECT_EQ(ti_json["onestop_id"].GetString(), f1_name + "_" + r1_id);
  EXPECT_EQ(ti_json["headsign"], "hello");
  EXPECT_EQ(ti_json["transit_stops"].GetArray().Size(), 3);
  EXPECT_EQ(ti_json["transit_stops"][0]["type"], "station");
  EXPECT_FALSE(ti_json["transit_stops"][0].HasMember("arrival_date_time"));
  EXPECT_FALSE(ti_json["transit_stops"][2].HasMember("departure_date_time"));

  // determine the right departure datetimes, keep the timezone "+"
  req_time.replace(req_time.find('T') + 1, 5, "07:00-");

  auto dep_time = transit_info.transit_stops(0).departure_date_time();
  dep_time.erase(dep_time.rfind('-') + 1);
  std::string dep_time_json = ti_json["transit_stops"][0]["departure_date_time"].GetString();
  dep_time_json.erase(dep_time_json.rfind('-') + 1);

  EXPECT_EQ(dep_time, req_time);
  EXPECT_EQ(dep_time_json, req_time);

  // determine the right arrival datetimes, keep the timezone "+"
  req_time.replace(req_time.find('T') + 1, 6, "07:06-");

  auto arr_time = transit_info.transit_stops(2).arrival_date_time();
  arr_time.erase(arr_time.rfind('-') + 1);
  std::string arr_time_json = ti_json["transit_stops"][2]["arrival_date_time"].GetString();
  arr_time_json.erase(arr_time_json.rfind('-') + 1);

  EXPECT_EQ(arr_time_json, req_time);
  EXPECT_EQ(arr_time, req_time);
}

TEST(GtfsExample, route_trip4) {
  std::string res_json;
  valhalla::Api res =
      gurka::do_action(valhalla::Options::route, map, {"g", "h"}, "multimodal",
                       {{"/date_time/type", "1"},
                        {"/date_time/value", "2023-02-27T22:50"},
                        {"/costing_options/pedestrian/transit_start_end_max_distance", "20000"}},
                       {}, &res_json);

  // test the PBF output
  const auto& leg = res.directions().routes(0).legs(0);
  EXPECT_NEAR(leg.summary().time(), 8557.445, 0.001);
  EXPECT_NEAR(leg.summary().length(), 16.115, 0.001);

  const auto& transit_info = leg.maneuver(2).transit_info();
  EXPECT_EQ(transit_info.transit_stops(0).departure_date_time(), "2023-02-27T23:58-05:00");
  EXPECT_EQ(transit_info.transit_stops(1).arrival_date_time(), "2023-02-28T00:02-05:00");
  EXPECT_EQ(transit_info.headsign(), "grüß gott!");
  EXPECT_EQ(transit_info.onestop_id(), f2_name + "_" + r2_id);
}

TEST(GtfsExample, isochrones) {

  std::string res_string;
  [[maybe_unused]] valhalla::Api res =
      gurka::do_action(valhalla::Options::isochrone, map, {"g"}, "multimodal",
                       {{"/date_time/type", "1"},
                        {"/date_time/value", "2023-02-27T04:58"},
                        {"/contours/0/time", "120"},
                        {"/costing_options/pedestrian/transit_start_end_max_distance", "20000"}},
                       {}, &res_string);

  std::vector<PointLL> iso_polygon = polygon_from_geojson(res_string);
  bg::polygon_ll_t polygon;
  for (const auto& p : iso_polygon) {
    boost::geometry::append(polygon.outer(), p);
  }

  EXPECT_EQ(within(map.nodes["D"], polygon), true);
  EXPECT_EQ(within(map.nodes["2"], polygon), true);
  EXPECT_EQ(within(map.nodes["E"], polygon), true);
  EXPECT_EQ(within(map.nodes["4"], polygon), true);
  EXPECT_EQ(within(map.nodes["F"], polygon), true);
  EXPECT_EQ(within(map.nodes["1"], polygon), false);
}

TEST(GtfsExample, status) {
  std::string req = R"({"verbose": true})";
  std::string res_string;
  [[maybe_unused]] valhalla::Api res =
      gurka::do_action(valhalla::Options::status, map, req, {}, &res_string);
  EXPECT_NE(res_string.find(R"("has_transit_tiles":true)"), std::string::npos);
}

TEST(GtfsExample, CalendarDatesOnly) {
  auto pt = get_config();
  const std::string base = std::string(VALHALLA_BUILD_DIR) + "test/data/transit_tests_dates_only";
  pt.put("mjolnir.transit_feeds_dir", base + "/gtfs_feeds");
  pt.put("mjolnir.transit_dir", base + "/transit_tiles");
  pt.put("mjolnir.tile_dir", base + "/tiles");

  std::filesystem::remove_all(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.transit_feeds_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_feeds_dir"));

  // Build a minimal GTFS feed that has only calendar_dates.txt
  const std::string feed_name = "dates_only";
  const std::string route_id = "r_dates";
  const std::string service_id = "sv_dates";
  const std::string trip_id = "t_dates";

  auto layout = create_layout();
  auto s2 = layout.find("2");
  auto s4 = layout.find("4");

  gtfs::Feed f;
  std::filesystem::path feed_dir{pt.get<std::string>("mjolnir.transit_feeds_dir")};
  feed_dir.append(feed_name);
  std::filesystem::create_directories(feed_dir);

  // agency.txt
  gtfs::Agency ag;
  ag.agency_id = "AGD";
  ag.agency_name = "Dates Only Agency";
  ag.agency_url = "http://example.com";
  ag.agency_timezone = "America/Toronto";
  f.add_agency(ag);
  f.write_agencies(feed_dir);

  // stops.txt (two platforms with no parent station)
  gtfs::Stop p2;
  p2.stop_id = "p2_dates";
  p2.stop_name = gtfs::Text("Platform Two");
  p2.coordinates_present = true;
  p2.stop_lat = s2->second.second;
  p2.stop_lon = s2->second.first;
  p2.parent_station = "";
  p2.location_type = gtfs::StopLocationType::StopOrPlatform;
  p2.stop_timezone = "America/Toronto";
  p2.wheelchair_boarding = "1";
  f.add_stop(p2);

  gtfs::Stop p4;
  p4.stop_id = "p4_dates";
  p4.stop_name = gtfs::Text("Platform Four");
  p4.coordinates_present = true;
  p4.stop_lat = s4->second.second;
  p4.stop_lon = s4->second.first;
  p4.parent_station = "";
  p4.location_type = gtfs::StopLocationType::StopOrPlatform;
  p4.stop_timezone = "America/Toronto";
  p4.wheelchair_boarding = "1";
  f.add_stop(p4);

  f.write_stops(feed_dir);

  // routes.txt
  gtfs::Route r;
  r.route_id = route_id;
  r.route_type = gtfs::RouteType::Subway;
  r.agency_id = ag.agency_id;
  r.route_short_name = "D1";
  r.route_long_name = "Dates Only Route";
  r.route_desc = "No calendar.txt, only calendar_dates.txt";
  r.route_color = "00aa00";
  r.route_text_color = "000000";
  f.add_route(r);
  f.write_routes(feed_dir);

  // trips.txt
  gtfs::Trip tr;
  tr.route_id = route_id;
  tr.service_id = service_id;
  tr.trip_id = trip_id;
  tr.trip_headsign = "dates-headsign";
  tr.wheelchair_accessible = gtfs::TripAccess::Yes;
  tr.bikes_allowed = gtfs::TripAccess::No;
  f.add_trip(tr);
  f.write_trips(feed_dir);

  // stop_times.txt
  gtfs::StopTime stA;
  stA.trip_id = trip_id;
  stA.stop_id = p2.stop_id;
  stA.stop_sequence = 0;
  stA.arrival_time = gtfs::Time("08:00:00");
  stA.departure_time = gtfs::Time("08:00:00");
  stA.timepoint = gtfs::StopTimePoint::Exact;
  f.add_stop_time(stA);

  gtfs::StopTime stB;
  stB.trip_id = trip_id;
  stB.stop_id = p4.stop_id;
  stB.stop_sequence = 1;
  stB.arrival_time = gtfs::Time("08:05:00");
  stB.departure_time = gtfs::Time("08:05:00");
  stB.timepoint = gtfs::StopTimePoint::Exact;
  f.add_stop_time(stB);

  f.write_stop_times(feed_dir);

  // calendar_dates.txt: single Added date, no calendar.txt written
  const std::string only_date = get_date_time_formatted(3);
  gtfs::CalendarDate cd;
  cd.service_id = service_id;
  cd.date = gtfs::Date(only_date);
  cd.exception_type = gtfs::CalendarDateException::Added;
  f.add_calendar_date(cd);
  f.write_calendar_dates(feed_dir);

  auto dangling_tiles = valhalla::mjolnir::ingest_transit(pt);
  valhalla::mjolnir::stitch_transit(pt, dangling_tiles);

  auto onlyDatePivot = (parse_date_time_string(only_date) - DateTime::pivot_date_).count();

  // Walk produced pbf(s) and assert we didn't skip the trip and dates are set from calendar_dates
  std::filesystem::recursive_directory_iterator transit_file_itr(
      pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::recursive_directory_iterator end_file_itr;

  bool found_pair = false;
  for (; transit_file_itr != end_file_itr; ++transit_file_itr) {
    if (!std::filesystem::is_regular_file(transit_file_itr->path()))
      continue;
    auto transit = mjolnir::read_pbf(transit_file_itr->path().string());
    if (transit.stop_pairs_size() == 0)
      continue;

    for (const auto& sp : transit.stop_pairs()) {
      // Ensure this stop_pair belongs to our feed
      if (sp.origin_onestop_id().rfind(feed_name + "_", 0) != 0 &&
          sp.destination_onestop_id().rfind(feed_name + "_", 0) != 0) {
        continue;
      }
      found_pair = true;

      // DOW mask should reflect the weekday of the added date
      ASSERT_EQ(sp.service_days_of_week_size(), 7);
      uint32_t sum_mask = 0;
      for (int i = 0; i < sp.service_days_of_week_size(); ++i) {
        if (sp.service_days_of_week(i)) {
          int i_converted = (i + 1) % 7; // 0=Monday to 6=Sunday conversion
          sum_mask |= (1 << (i_converted));
        }
      }
      std::string iso = only_date.substr(0, 4) + std::string("-") + only_date.substr(4, 2) +
                        std::string("-") + only_date.substr(6, 2);
      auto expected_mask = DateTime::day_of_week_mask(iso);
      EXPECT_EQ(sum_mask, expected_mask);

      // Added date present, no except dates
      ASSERT_GE(sp.service_added_dates_size(), 1);
      EXPECT_EQ(sp.service_added_dates(0), static_cast<uint32_t>(onlyDatePivot));
      EXPECT_EQ(sp.service_except_dates_size(), 0);

      // Service window derived from calendar_dates (start==end==that date)
      EXPECT_EQ(sp.service_start_date(), static_cast<uint32_t>(onlyDatePivot));
      EXPECT_EQ(sp.service_end_date(), static_cast<uint32_t>(onlyDatePivot));
    }
  }

  EXPECT_TRUE(found_pair);
}

TEST(GtfsExample, NoCalendarNoDatesSkipsTrip) {
  auto pt = get_config();
  const std::string base = std::string(VALHALLA_BUILD_DIR) + "test/data/transit_tests_no_dates";
  pt.put("mjolnir.transit_feeds_dir", base + "/gtfs_feeds");
  pt.put("mjolnir.transit_dir", base + "/transit_tiles");
  pt.put("mjolnir.tile_dir", base + "/tiles");

  std::filesystem::remove_all(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::remove_all(pt.get<std::string>("mjolnir.transit_feeds_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.tile_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::create_directories(pt.get<std::string>("mjolnir.transit_feeds_dir"));

  const std::string feed_name = "no_dates";
  const std::string route_id = "r_nodate";
  const std::string service_id = "sv_nodate";
  const std::string trip_id = "t_nodate";

  auto layout = create_layout();
  auto s2 = layout.find("2");
  auto s4 = layout.find("4");

  gtfs::Feed f;
  std::filesystem::path feed_dir{pt.get<std::string>("mjolnir.transit_feeds_dir")};
  feed_dir.append(feed_name);
  std::filesystem::create_directories(feed_dir);

  // agency.txt
  gtfs::Agency ag;
  ag.agency_id = "AGN";
  ag.agency_name = "No Dates Agency";
  ag.agency_url = "http://example.com";
  ag.agency_timezone = "America/Toronto";
  f.add_agency(ag);
  f.write_agencies(feed_dir);

  // stops.txt
  gtfs::Stop p2;
  p2.stop_id = "p2_nodate";
  p2.stop_name = gtfs::Text("Platform Two");
  p2.coordinates_present = true;
  p2.stop_lat = s2->second.second;
  p2.stop_lon = s2->second.first;
  p2.parent_station = "";
  p2.location_type = gtfs::StopLocationType::StopOrPlatform;
  p2.stop_timezone = "America/Toronto";
  p2.wheelchair_boarding = "1";
  f.add_stop(p2);

  gtfs::Stop p4;
  p4.stop_id = "p4_nodate";
  p4.stop_name = gtfs::Text("Platform Four");
  p4.coordinates_present = true;
  p4.stop_lat = s4->second.second;
  p4.stop_lon = s4->second.first;
  p4.parent_station = "";
  p4.location_type = gtfs::StopLocationType::StopOrPlatform;
  p4.stop_timezone = "America/Toronto";
  p4.wheelchair_boarding = "1";
  f.add_stop(p4);

  f.write_stops(feed_dir);

  // routes.txt
  gtfs::Route r;
  r.route_id = route_id;
  r.route_type = gtfs::RouteType::Subway;
  r.agency_id = ag.agency_id;
  r.route_short_name = "N1";
  r.route_long_name = "No Dates Route";
  r.route_desc = "Neither calendar.txt nor calendar_dates.txt";
  r.route_color = "aa0000";
  r.route_text_color = "000000";
  f.add_route(r);
  f.write_routes(feed_dir);

  // trips.txt
  gtfs::Trip tr;
  tr.route_id = route_id;
  tr.service_id = service_id;
  tr.trip_id = trip_id;
  tr.trip_headsign = "nodates-headsign";
  tr.wheelchair_accessible = gtfs::TripAccess::Yes;
  tr.bikes_allowed = gtfs::TripAccess::No;
  f.add_trip(tr);
  f.write_trips(feed_dir);

  // stop_times.txt
  gtfs::StopTime stA;
  stA.trip_id = trip_id;
  stA.stop_id = p2.stop_id;
  stA.stop_sequence = 0;
  stA.arrival_time = gtfs::Time("09:00:00");
  stA.departure_time = gtfs::Time("09:00:00");
  stA.timepoint = gtfs::StopTimePoint::Exact;
  f.add_stop_time(stA);

  gtfs::StopTime stB;
  stB.trip_id = trip_id;
  stB.stop_id = p4.stop_id;
  stB.stop_sequence = 1;
  stB.arrival_time = gtfs::Time("09:05:00");
  stB.departure_time = gtfs::Time("09:05:00");
  stB.timepoint = gtfs::StopTimePoint::Exact;
  f.add_stop_time(stB);

  f.write_stop_times(feed_dir);

  // Intentionally do not write calendar.txt nor calendar_dates.txt

  auto dangling_tiles = valhalla::mjolnir::ingest_transit(pt);
  valhalla::mjolnir::stitch_transit(pt, dangling_tiles);

  std::filesystem::recursive_directory_iterator transit_file_itr(
      pt.get<std::string>("mjolnir.transit_dir"));
  std::filesystem::recursive_directory_iterator end_file_itr;

  size_t our_pairs = 0;
  bool any_pbf = false;
  for (; transit_file_itr != end_file_itr; ++transit_file_itr) {
    if (!std::filesystem::is_regular_file(transit_file_itr->path()))
      continue;
    any_pbf = true;
    auto transit = mjolnir::read_pbf(transit_file_itr->path().string());
    for (const auto& sp : transit.stop_pairs()) {
      if (sp.origin_onestop_id().rfind(feed_name + "_", 0) == 0 ||
          sp.destination_onestop_id().rfind(feed_name + "_", 0) == 0) {
        ++our_pairs;
      }
    }
  }

  EXPECT_TRUE(any_pbf);     // We still produced tiles/routes
  EXPECT_EQ(our_pairs, 0u); // But no stop pairs for this feed
}
