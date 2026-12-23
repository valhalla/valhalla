#include "baldr/graphreader.h"
#include "gurka.h"
#include "mjolnir/osmdata.h"
#include "mjolnir/osmway.h"
#include "mjolnir/util.h"
#include "test.h"

#include <gtest/gtest.h>

#include <algorithm>

using namespace valhalla;
using namespace valhalla::baldr;

TEST(area_routing, square_skipped_routes_around_and_statsd) {
  const std::string ascii_map = R"(
    F--------G
    |        |
    A----B   |
    |    |   |
    D----C   |
         |   |
         E---H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "square"}}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"GH", {{"highway", "footway"}, {"name", "right"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);

  // build_stats is a process-global singleton with no reset, so measure the delta
  // this build contributes rather than an absolute value
  using mjolnir::build_stats;
  auto& stats = build_stats::get();
  const uint32_t areas_before = stats.count(build_stats::kCountPedestrianAreas);
  const uint32_t edges_before = stats.count(build_stats::kCountPedestrianAreaEdges);
  const uint32_t failed_before = stats.count(build_stats::kFailedPedestrianAreas);

  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_square",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // the square generates one traversal, so at least one area and one edge are counted,
  // and a well-formed area is never reported as failed
  EXPECT_GE(stats.count(build_stats::kCountPedestrianAreas) - areas_before, 1u);
  EXPECT_GE(stats.count(build_stats::kCountPedestrianAreaEdges) - edges_before, 1u);
  EXPECT_EQ(stats.count(build_stats::kFailedPedestrianAreas) - failed_before, 0u);

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // we don't want to route the perimeter of an area, so if it is a pedestrian area, do not make edges
  EXPECT_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "A", "B"), std::runtime_error);
  EXPECT_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "B", "C"), std::runtime_error);
  EXPECT_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "C", "D"), std::runtime_error);
  EXPECT_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "D", "A"), std::runtime_error);

  // the route crosses the square through the generated traversal
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto names = gurka::detail::get_paths(result).front();
  ASSERT_FALSE(names.empty());
  EXPECT_EQ(names.front(), "entry");
  EXPECT_EQ(names.back(), "exit");
  for (const auto& n : names) {
    EXPECT_NE(n, "top");
    EXPECT_NE(n, "right");
    EXPECT_NE(n, "bottom");
  }
}

TEST(area_routing, area_bit_is_set) {
  const std::string ascii_map = R"(
    A----B
    |    |
    D----C
  )";
  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);

  // build with pedestrian_areas enabled, stop after parsing ways
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_bit_on",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}},
                               mjolnir::BuildStage::kInitialize, mjolnir::BuildStage::kParseWays);

  auto way = gurka::findWay(map, "ABCDA");
  // we expect the area_bit to be true
  EXPECT_TRUE(way.area());
}

TEST(area_routing, area_member_ways_collected) {
  const std::string ascii_map = R"(
    A----B
    |    |
    D----C
  )";

  // the member way has no routable tags, so lua discards it during ParseWays
  const gurka::ways ways = {
      {"ABCDA", {}},
  };

  // the relation carries the area tags
  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  const std::string workdir = "test/data/gurka_area_members";

  // run up to ParseRelations, the member way was discarded by lua
  auto map =
      gurka::buildtiles(layout, ways, {}, relations, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}},
                        mjolnir::BuildStage::kInitialize, mjolnir::BuildStage::kParseRelations);

  EXPECT_THROW(gurka::findWay(map, "ABCDA"), std::runtime_error);

  // run the new stage on top of the partial build
  gurka::buildtiles(layout, ways, {}, relations, workdir,
                    {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}},
                    mjolnir::BuildStage::kParseAreaWays, mjolnir::BuildStage::kParseAreaWays);

  // now the member way was collected with the area bit set
  auto way = gurka::findWay(map, "ABCDA");
  EXPECT_TRUE(way.area());

  // its geometry was collected too. Coords aren't yet since ParseNodes runs after ParseAreaWays
  auto b_nodes = gurka::findWayNodes(map, "B");
  ASSERT_FALSE(b_nodes.empty());
  EXPECT_FALSE(b_nodes.front().node.latlng().IsValid());
}

TEST(area_routing, area_relations_collected) {
  const std::string ascii_map = R"(
    A----B
    |    |
    D----C
  )";

  // the member way has no routable tags, so lua discards it during ParseWays
  const gurka::ways ways = {
      {"ABCDA", {}},
  };

  // the relation carries the area tags
  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  const std::string workdir = "test/data/gurka_area_relations";

  // run up to ParseRelations so area_relations is filled and written to temp files
  auto map =
      gurka::buildtiles(layout, ways, {}, relations, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}},
                        mjolnir::BuildStage::kInitialize, mjolnir::BuildStage::kParseRelations);

  // load the OSMData from the temp files and check the area relation members
  const auto tile_dir = map.config.get<std::string>("mjolnir.tile_dir");
  mjolnir::OSMData osmdata{};
  osmdata.read_from_temp_files(tile_dir);

  // the area relation collected its member way as an outer
  ASSERT_FALSE(osmdata.area_relations.empty());
  const auto way_id = map.way_osm_ids.at("ABCDA");
  bool found_outer = false;
  for (const auto& [rel_id, member] : osmdata.area_relations) {
    if (member.way_id == way_id && member.is_outer) {
      found_outer = true;
    }
  }
  EXPECT_TRUE(found_outer);
}

TEST(area_routing, relation_routes_through) {
  const std::string ascii_map = R"(
    W---------X------Y---------Z
    |         |      |         |
    A---------B      M---------N
    |         |      |         |
    |  E---F  |      |  Q---R  |
    |  |   |  |      |  |   |  |
    |  G---H  |      |  S---T  |
    |         |      |         |
    D---------C      P---------O
  )";

  const gurka::ways ways = {
      {"ABCDA", {}},
      {"EFHGE", {}},
      {"MNO", {}},
      {"OPM", {}},
      {"QRTSQ", {}},
      {"WX", {{"highway", "footway"}, {"name", "wx"}}},
      {"XY", {{"highway", "footway"}, {"name", "xy"}}},
      {"YZ", {{"highway", "footway"}, {"name", "yz"}}},
      {"WA", {{"highway", "footway"}, {"name", "wa"}}},
      {"XB", {{"highway", "footway"}, {"name", "xb"}}},
      {"YM", {{"highway", "footway"}, {"name", "ym"}}},
      {"ZN", {{"highway", "footway"}, {"name", "zn"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
           {gurka::way_member, "EFHGE", "inner"},
           {gurka::way_member, "MNO", "outer"},
           {gurka::way_member, "OPM", "outer"},
           {gurka::way_member, "QRTSQ", "inner"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10);

  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_relation_route",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // a route from one entrance of the left plaza to the other should cross it
  // through the traversal instead of going around via the top street if it is shorter
  auto result = gurka::do_action(valhalla::Options::route, map, {"A", "B"}, "pedestrian");
  auto names = gurka::detail::get_paths(result).front();
  ASSERT_FALSE(names.empty());
  for (const auto& n : names) {
    EXPECT_NE(n, "wx");
    EXPECT_NE(n, "xy");
    EXPECT_NE(n, "yz");
    EXPECT_NE(n, "wa");
    EXPECT_NE(n, "xb");
  }
}

TEST(area_routing, hole_is_avoided) {
  const std::string ascii_map = R"(
    F------------G
    |            |
    A------------B
    |            |
    |   I----J   |
    |   |    |   |
    |   L----K   |
    |            |
    D------------C
    |            |
    E------------H
  )";

  const gurka::ways ways = {
      {"ABCDA", {}},
      {"IJKLI", {}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"DE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
           {gurka::way_member, "IJKLI", "inner"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 20);

  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_hole",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // the route crosses the square but the shape must go around the fountain,
  // never through it: no shape point may fall inside the inner ring
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto shape =
      midgard::decode<std::vector<midgard::PointLL>>(result.trip().routes(0).legs(0).shape());

  const double min_lng = map.nodes.at("L").lng(), max_lng = map.nodes.at("J").lng();
  const double min_lat = map.nodes.at("L").lat(), max_lat = map.nodes.at("J").lat();
  for (const auto& p : shape) {
    const bool inside_hole =
        p.lng() > min_lng && p.lng() < max_lng && p.lat() > min_lat && p.lat() < max_lat;
    EXPECT_FALSE(inside_hole) << "route shape crosses the fountain at " << p.lng() << "," << p.lat();
  }
}

TEST(area_routing, tiny_area_keeps_perimeter) {
  const std::string ascii_map = R"(
    F---G
    A-B |
    | | |
    D-C |
    E---H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "tiny"}}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"GH", {{"highway", "footway"}, {"name", "right"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  // grid size below the 100 m2 threshold
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 2);

  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_tiny",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // too small for a traversal, so the perimeter must be routable again: the area
  // bit was cleared and the perimeter generates edges between the entrances
  // (A and C are the graph nodes; B and D are just shape points of those edges)
  EXPECT_NO_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "A", "C"));
  // and a route between the entrances uses the perimeter instead of a traversal
  auto result = gurka::do_action(valhalla::Options::route, map, {"A", "C"}, "pedestrian");
  auto names = gurka::detail::get_paths(result).front();
  for (const auto& n : names) {
    EXPECT_EQ(n, "tiny");
  }
}

TEST(area_routing, mapped_paths_inside_skip_generation) {
  const std::string ascii_map = R"(
    F--------G
    |        |
    A----B   |
    | \  |   |
    |  M |   |
    |   \|   |
    D----C   |
         |   |
         E---H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "square"}}},
      // a footway already mapped across the square, entering at A and leaving at C
      {"AMC", {{"highway", "footway"}, {"name", "shortcut"}}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"GH", {{"highway", "footway"}, {"name", "right"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_mapped_paths",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // the existing shortcut is used, no traversal was generated on top of it
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto names = gurka::detail::get_paths(result).front();
  bool used_shortcut = false;
  for (const auto& n : names) {
    if (n == "shortcut") {
      used_shortcut = true;
    }
  }
  EXPECT_TRUE(used_shortcut);
}

TEST(area_routing, synthetic_node_ids_are_not_stored) {
  const std::string ascii_map = R"(
    F--------G
    |        |
    A----B   |
    |    |   |
    D----C   |
         |   |
         E---H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "square"}}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"GH", {{"highway", "footway"}, {"name", "right"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  // pinned so that the highest real id is known, the traversal's own nodes are numbered above it
  constexpr uint64_t kMaxRealNodeId = 1008;
  const gurka::nodes nodes = {
      {"A", {{"osm_id", "1001"}}}, {"B", {{"osm_id", "1002"}}},
      {"C", {{"osm_id", "1003"}}}, {"D", {{"osm_id", "1004"}}},
      {"E", {{"osm_id", "1005"}}}, {"F", {{"osm_id", "1006"}}},
      {"G", {{"osm_id", "1007"}}}, {"H", {{"osm_id", std::to_string(kMaxRealNodeId)}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_area_synthetic_node_ids",
                               {{"mjolnir.concurrency", "1"},
                                {"mjolnir.pedestrian_areas", "true"},
                                {"mjolnir.keep_all_osm_node_ids", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // the generated traversal has more shape points than it has real OSM nodes
  bool found_traversal = false;
  for (const auto& tile_id : reader->GetTileSet()) {
    auto tile = reader->GetGraphTile(tile_id);
    for (auto edge_id = tile_id; edge_id.id() < tile->header()->directededgecount(); ++edge_id) {
      const auto* edge = tile->directededge(edge_id);
      auto info = tile->edgeinfo(edge);
      auto ids = info.osm_node_ids();
      for (const auto id : ids) {
        EXPECT_LE(id, kMaxRealNodeId) << "synthetic node id " << id << " leaked into EdgeInfo";
        EXPECT_NE(id, 0) << "the marker for a synthetic node leaked into EdgeInfo";
      }
      found_traversal = found_traversal || ids.size() < info.shape().size();
    }
  }
  EXPECT_TRUE(found_traversal);
}

TEST(area_routing, way_shared_by_relations) {
  const std::string ascii_map = R"(
    F------------G
    |            |
    A------------B
    |            |
    |   I----J   |
    |   |    |   |
    |   L----K   |
    |            |
    D------------C
    |            |
    E------------H
  )";

  const gurka::ways ways = {
      {"ABCDA", {}},
      {"IJKLI", {}},
      {"FG", {{"highway", "footway"}, {"name", "top"}}},
      {"EH", {{"highway", "footway"}, {"name", "bottom"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"DE", {{"highway", "footway"}, {"name", "exit"}}},
      {"IJ", {{"highway", "footway"}, {"name", "inner_entry"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
           {gurka::way_member, "IJKLI", "inner"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
      {{{
           {gurka::way_member, "IJKLI", "outer"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}, {"area", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 20);

  using mjolnir::build_stats;
  auto& stats = build_stats::get();
  const uint32_t areas_before = stats.count(build_stats::kCountPedestrianAreas);
  const uint32_t failed_before = stats.count(build_stats::kFailedPedestrianAreas);

  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_shared_way",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  EXPECT_EQ(stats.count(build_stats::kCountPedestrianAreas) - areas_before, 2u);
  EXPECT_EQ(stats.count(build_stats::kFailedPedestrianAreas) - failed_before, 0u);

  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto shape =
      midgard::decode<std::vector<midgard::PointLL>>(result.trip().routes(0).legs(0).shape());

  const double min_lng = map.nodes.at("L").lng(), max_lng = map.nodes.at("J").lng();
  const double min_lat = map.nodes.at("L").lat(), max_lat = map.nodes.at("J").lat();
  for (const auto& p : shape) {
    const bool inside_hole =
        p.lng() > min_lng && p.lng() < max_lng && p.lat() > min_lat && p.lat() < max_lat;
    EXPECT_FALSE(inside_hole) << "route shape crosses the inner ring at " << p.lng() << ","
                              << p.lat();
  }
}

// Synthetic gurka model reproducing the relation 16672428 failure pattern (Valhalla #6517):
// a multipolygon pedestrian area with an internal mapped way and separate entrances.
// Previously the entire polygon was dropped once an internal node was detected.
TEST(area_routing, relation_16672428_regression) {
  const std::string ascii_map = R"(
    P---Q---R
    |   |   |
    A---N---B
    |\  |   |
    | M |   |
    |  \|   |
    D---C---S
        |   |
        E---T
  )";

  const gurka::ways ways = {
      {"ANB", {}},
      {"BC", {}},
      {"CD", {}},
      {"DA", {}},
      {"AMC", {{"highway", "footway"}, {"name", "internal_path"}}},
      {"QN", {{"highway", "footway"}, {"name", "north_entry"}}},
      {"BR", {{"highway", "footway"}, {"name", "east_entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "south_entry"}}},
      {"PQ", {{"highway", "footway"}, {"name", "perimeter_pq"}}},
      {"QR", {{"highway", "footway"}, {"name", "perimeter_qr"}}},
      {"RS", {{"highway", "footway"}, {"name", "perimeter_rs"}}},
      {"ST", {{"highway", "footway"}, {"name", "perimeter_st"}}},
      {"ET", {{"highway", "footway"}, {"name", "perimeter_et"}}},
  };

  // Real relation 16672428 (Jaarbeursplein) is type=multipolygon + highway=pedestrian without area=yes
  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ANB", "outer"},
           {gurka::way_member, "BC", "outer"},
           {gurka::way_member, "CD", "outer"},
           {gurka::way_member, "DA", "outer"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_rel_16672428",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // The existing internal path is still preserved and used between A and C.
  auto ac_result = gurka::do_action(valhalla::Options::route, map, {"A", "C"}, "pedestrian");
  auto ac_names = gurka::detail::get_paths(ac_result).front();
  EXPECT_NE(std::find(ac_names.begin(), ac_names.end(), "internal_path"), ac_names.end());

  // Separate entrance N (not on AMC) must still be able to cross the area to M via the
  // synthesized medial-axis network instead of leaving the area dropped.
  auto nm_result = gurka::do_action(valhalla::Options::route, map, {"N", "M"}, "pedestrian");
  auto nm_names = gurka::detail::get_paths(nm_result).front();
  ASSERT_FALSE(nm_names.empty());
  for (const auto& n : nm_names) {
    EXPECT_NE(n, "perimeter_pq");
    EXPECT_NE(n, "perimeter_qr");
    EXPECT_NE(n, "perimeter_rs");
    EXPECT_NE(n, "perimeter_st");
  }
}

TEST(area_routing, same_level_internal_way_complements_area) {
  const std::string ascii_map = R"(
    A----B
    |\   |
    | M  |
    |  \ |
    D----C
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"level", "0"}, {"name", "square"}}},
      {"AMC", {{"highway", "footway"}, {"level", "0"}, {"name", "internal_path"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_same_level_internal",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // B and D share no edges with AMC; they must be connected by the complemented medial axis.
  auto bd_result = gurka::do_action(valhalla::Options::route, map, {"B", "D"}, "pedestrian");
  ASSERT_FALSE(gurka::detail::get_paths(bd_result).front().empty());

  auto bm_result = gurka::do_action(valhalla::Options::route, map, {"B", "M"}, "pedestrian");
  ASSERT_FALSE(gurka::detail::get_paths(bm_result).front().empty());

  // The existing compatible internal way is preserved.
  auto ac_result = gurka::do_action(valhalla::Options::route, map, {"A", "C"}, "pedestrian");
  auto ac_names = gurka::detail::get_paths(ac_result).front();
  EXPECT_NE(std::find(ac_names.begin(), ac_names.end(), "internal_path"), ac_names.end());
}

TEST(area_routing, same_level_crossing_without_shared_node) {
  const std::string ascii_map = R"(
    F--------G
    |        |
    | A----B |
    X-|----|-Y
    | |    | |
    | D----C |
    |        |
    E--------H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"level", "0"}, {"name", "square"}}},
      // Crosses through the polygon interior without sharing any boundary node.
      {"XY", {{"highway", "footway"}, {"level", "0"}, {"name", "crossing"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_same_level_crossing",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // Compatible crossing XY is connected to the area's synthetic network.
  auto result = gurka::do_action(valhalla::Options::route, map, {"X", "E"}, "pedestrian");
  auto names = gurka::detail::get_paths(result).front();
  ASSERT_FALSE(names.empty());
  EXPECT_EQ(names.back(), "exit");
}

TEST(area_routing, different_level_crossing_is_not_connected) {
  const std::string ascii_map = R"(
      F
      |
    A---B
    |   |
  X-|-M-|-Y
    |   |
    D---C
        |
        E
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"level", "0"}, {"name", "square"}}},
      {"XMY", {{"highway", "footway"}, {"level", "1"}, {"name", "overpass"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_diff_level_crossing",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // The level=0 area is NOT skipped even though level=1 overpass crosses over it.
  auto fe_result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto fe_names = gurka::detail::get_paths(fe_result).front();
  ASSERT_FALSE(fe_names.empty());
  EXPECT_EQ(std::find(fe_names.begin(), fe_names.end(), "overpass"), fe_names.end());

  // The overpass itself remains routable.
  auto xy_result = gurka::do_action(valhalla::Options::route, map, {"X", "Y"}, "pedestrian");
  auto xy_names = gurka::detail::get_paths(xy_result).front();
  EXPECT_NE(std::find(xy_names.begin(), xy_names.end(), "overpass"), xy_names.end());

  // No cross-level merge between level=1 overpass and level=0 area.
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"X", "F"}, "pedestrian"),
               std::runtime_error);
}

TEST(area_routing, different_level_ref_is_not_connected) {
  const std::string ascii_map = R"(
      F
      |
    A---B
    |   |
  X-|-M-|-Y
    |   |
    D---C
        |
        E
  )";

  const gurka::ways ways = {
      {"ABCDA",
       {{"highway", "pedestrian"},
        {"area", "yes"},
        {"level", "1"},
        {"level:ref", "L1"},
        {"name", "square"}}},
      {"XMY", {{"highway", "footway"}, {"level", "1"}, {"level:ref", "L2"}, {"name", "other_ref"}}},
      {"FA", {{"highway", "footway"}, {"level", "1"}, {"level:ref", "L1"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"level", "1"}, {"level:ref", "L1"}, {"name", "exit"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_area_diff_level_ref",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // Compatible level=1, level:ref=L1 entrances route through the area.
  auto fe_result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  ASSERT_FALSE(gurka::detail::get_paths(fe_result).front().empty());

  // Different level:ref must not merge even when numeric level matches.
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"X", "F"}, "pedestrian"),
               std::runtime_error);
}

TEST(area_routing, relation_level_tags_prevent_cross_level_merge) {
  const std::string ascii_map = R"(
      F
      |
    A---B
    |   |
  X-|-M-|-Y
    |   |
    D---C
        |
        E
  )";

  const gurka::ways ways = {
      {"ABCDA", {}},
      {"XMY", {{"highway", "footway"}, {"level", "1"}, {"name", "upper_path"}}},
      {"FA", {{"highway", "footway"}, {"level", "0"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"level", "0"}, {"name", "exit"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
       }},
       {{"type", "multipolygon"},
        {"highway", "pedestrian"},
        {"area", "yes"},
        {"level", "0"},
        {"level:ref", "G"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_rel_levels",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // Relation-level area still connects level=0 entrances.
  auto fe_result = gurka::do_action(valhalla::Options::route, map, {"F", "E"}, "pedestrian");
  auto fe_names = gurka::detail::get_paths(fe_result).front();
  ASSERT_FALSE(fe_names.empty());
  EXPECT_EQ(std::find(fe_names.begin(), fe_names.end(), "upper_path"), fe_names.end());

  // Level=1 crossing is not merged with the level=0 relation area.
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"X", "F"}, "pedestrian"),
               std::runtime_error);
}

TEST(area_routing, untagged_area_and_multilevel_compatibility) {
  const std::string ascii_map = R"(
      F
      |
    A---B
    |   |
  X-|-M-|-Y
    |   |
    D---C
        |
        E
  )";

  // Untagged area is implicitly ground level 0, layer 0; layer=1 bridge must not merge.
  const gurka::ways bridge_ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "square"}}},
      {"XMY", {{"highway", "footway"}, {"layer", "1"}, {"bridge", "yes"}, {"name", "bridge"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto bridge_map =
      gurka::buildtiles(layout, bridge_ways, {}, {}, "test/data/gurka_area_untagged_bridge",
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, bridge_map, {"X", "F"}, "pedestrian"),
               std::runtime_error);

  // Overlapping multi-level range (level=0-1 vs level=1) is compatible and connected.
  const gurka::ways multilevel_ways = {
      {"ABCDA",
       {{"highway", "pedestrian"}, {"area", "yes"}, {"level", "0-1"}, {"name", "square"}}},
      {"XMY", {{"highway", "footway"}, {"level", "1"}, {"name", "upper_path"}}},
      {"FA", {{"highway", "footway"}, {"level", "0"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"level", "0"}, {"name", "exit"}}},
  };
  auto multi_map =
      gurka::buildtiles(layout, multilevel_ways, {}, {}, "test/data/gurka_area_multilevel",
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});
  auto result = gurka::do_action(valhalla::Options::route, multi_map, {"X", "F"}, "pedestrian");
  ASSERT_FALSE(gurka::detail::get_paths(result).front().empty());
}

// Models Utrecht Centraal Stationshal (relation 5667513):
// type=multipolygon + highway=pedestrian (no area=yes) with level=1, layer=2.
// Connected level=1 and level=0;1 ways omit layer or use a different layer, while
// level=0 platforms below and level=2 footways above must remain isolated.
TEST(area_routing, stationshal_multilevel_layer_compatibility) {
  const std::string ascii_map = R"(
      F     P
      |     |
    A-------B
    |       |
    |  M    |
  L-|--K----|-R
  U-|--V----|-W
    |       |
    D-------C
        |
        E
  )";

  const gurka::ways ways = {
      {"ABCDA", {}},
      {"FA", {{"highway", "footway"}, {"level", "1"}, {"layer", "2"}, {"name", "hall_entry"}}},
      {"PB", {{"highway", "steps"}, {"level", "0;1"}, {"name", "stairs_01"}}},
      {"CE", {{"highway", "pedestrian"}, {"level", "1"}, {"name", "hall_exit"}}},
      // Incompatible lower platform (level=0) crossing under the level=1 hall
      {"LKR", {{"highway", "pedestrian"}, {"level", "0"}, {"name", "platform_0"}}},
      // Incompatible upper overpass (level=2, layer=4) crossing above the level=1 hall
      {"UVW", {{"highway", "footway"}, {"level", "2"}, {"layer", "4"}, {"name", "overpass_2"}}},
      // Compatible internal way on level=1 with no explicit layer tag
      {"AM", {{"highway", "pedestrian"}, {"level", "1"}, {"name", "hall_internal"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
       }},
       {{"type", "multipolygon"},
        {"highway", "pedestrian"},
        {"level", "1"},
        {"layer", "2"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_stationshal",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  // Compatible ways (level=1 without layer, level=0;1 steps, level=1 layer=2 entry) connect.
  auto pe_result = gurka::do_action(valhalla::Options::route, map, {"P", "E"}, "pedestrian");
  auto pe_names = gurka::detail::get_paths(pe_result).front();
  ASSERT_FALSE(pe_names.empty());
  EXPECT_EQ(std::find(pe_names.begin(), pe_names.end(), "platform_0"), pe_names.end());
  EXPECT_EQ(std::find(pe_names.begin(), pe_names.end(), "overpass_2"), pe_names.end());

  auto pm_result = gurka::do_action(valhalla::Options::route, map, {"P", "M"}, "pedestrian");
  ASSERT_FALSE(gurka::detail::get_paths(pm_result).front().empty());

  // Neither level=0 platform nor level=2 overpass merges with the level=1 hall.
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"L", "F"}, "pedestrian"),
               std::runtime_error);
  EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"U", "F"}, "pedestrian"),
               std::runtime_error);
}

// Regression test matching Utrecht relation 7167696 / way 487840919: a closed area=yes way
// that is also an outer member of a multipolygon relation must not be restored twice.
TEST(area_routing, tiny_shared_area_way_not_restored_twice) {
  const std::string ascii_map = R"(
    F---G
    A-B |
    | | |
    D-C |
    E---H
  )";

  const gurka::ways ways = {
      {"ABCDA", {{"highway", "pedestrian"}, {"area", "yes"}, {"name", "tiny"}}},
      {"FA", {{"highway", "footway"}, {"name", "entry"}}},
      {"CE", {{"highway", "footway"}, {"name", "exit"}}},
  };

  const gurka::relations relations = {
      {{{
           {gurka::way_member, "ABCDA", "outer"},
       }},
       {{"type", "multipolygon"}, {"highway", "pedestrian"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 2);
  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_area_tiny_shared",
                               {{"mjolnir.concurrency", "1"}, {"mjolnir.pedestrian_areas", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  // Because ABCDA is emitted by both ParseWays and ParseAreaWays, B and D are graph
  // nodes too (splitting the perimeter into A-B, B-C, C-D, D-A). Each segment must
  // appear exactly once (2 directed edges leaving A), never duplicated.
  EXPECT_NO_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "A", "B"));
  EXPECT_NO_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "B", "C"));
  EXPECT_NO_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "C", "D"));
  EXPECT_NO_THROW(gurka::findEdgeByNodes(*reader, map.nodes, "D", "A"));
  size_t ac_edge_count = 0;
  const auto a_ll = map.nodes.at("A");
  for (const auto& tid : reader->GetTileSet()) {
    auto t = reader->GetGraphTile(tid);
    for (uint32_t ni = 0; ni < t->header()->nodecount(); ++ni) {
      const auto* n = t->node(GraphId(tid.tileid(), tid.level(), ni));
      if (n->latlng(t->header()->base_ll()).Distance(a_ll) > 0.5) {
        continue;
      }
      for (uint32_t i = 0; i < n->edge_count(); ++i) {
        const auto* de = t->directededge(GraphId(tid.tileid(), tid.level(), n->edge_index() + i));
        auto info = t->edgeinfo(de);
        auto names = info.GetNames();
        if (!names.empty() && names.front() == "tiny") {
          ++ac_edge_count;
        }
      }
    }
  }
  EXPECT_EQ(ac_edge_count, 2u);
}
