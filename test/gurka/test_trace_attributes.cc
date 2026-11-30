#include "baldr/rapidjson_utils.h"
#include "gurka.h"
#include "midgard/encoded.h"
#include "sif/costfactory.h"
#include "test.h"
#include "thor/route_matcher.h"

#include <gtest/gtest.h>

#include <optional>

using namespace valhalla;

/*************************************************************/
TEST(Standalone, SacScaleAttributes) {

  const std::string ascii_map = R"(
      1
    A---2B-3-4C
              |
              |5
              D
         )";

  const gurka::ways ways = {{"AB", {{"highway", "track"}, {"sac_scale", "hiking"}}},
                            {"BC", {{"highway", "track"}, {"sac_scale", "alpine_hiking"}}},
                            {"CD", {{"highway", "track"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/sac_scale_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2", "3", "4", "5"},
                       "pedestrian", {{"/costing_options/pedestrian/max_hiking_difficulty", "5"}}, {},
                       &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 3);

  EXPECT_TRUE(edges[0].HasMember("sac_scale"));
  EXPECT_EQ(edges[0]["sac_scale"].GetInt(), 1);
  EXPECT_TRUE(edges[1].HasMember("sac_scale"));
  EXPECT_EQ(edges[1]["sac_scale"].GetInt(), 4);
  EXPECT_TRUE(edges[2].HasMember("sac_scale"));
  EXPECT_EQ(edges[2]["sac_scale"].GetInt(), 0);
}

TEST(Standalone, ShoulderAttributes) {

  const std::string ascii_map = R"(
      1
    A---2B-3-4C)";

  const gurka::ways ways = {{"AB", {{"highway", "primary"}, {"shoulder", "both"}}},
                            {"BC", {{"highway", "primary"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/shoulder_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2", "3", "4"}, "bicycle", {},
                       {}, &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);
  EXPECT_TRUE(edges[0].HasMember("shoulder"));
  EXPECT_TRUE(edges[0]["shoulder"].GetBool());
  EXPECT_TRUE(edges[1].HasMember("shoulder"));
  EXPECT_FALSE(edges[1]["shoulder"].GetBool());
}

TEST(Standalone, InterpolatedPoints) {
  const std::string ascii_map = R"(
         3
    A--12B4--56C)";

  const gurka::ways ways = {{"AB", {{"highway", "primary"}}}, {"BC", {{"highway", "secondary"}}}};

  const double gridsize = 2;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/shoulder_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2", "3", "4", "5", "6"},
                       "bicycle", {}, {}, &trace_json, "via");

  // confirm one of the interpolated points has the right edge index
  rapidjson::Document result_doc;
  result_doc.Parse(trace_json);
  ASSERT_EQ(result_doc["matched_points"].GetArray().Size(), 6);
  ASSERT_EQ(result_doc["edges"].GetArray().Size(), 2);

  // we have all the right points set as interpolated & matched
  const std::unordered_map<std::string, std::vector<int>> wp_pairs{{"matched", {0, 4, 5}},
                                                                   {"interpolated", {1, 2, 3}}};
  for (const auto& wp_pair : wp_pairs) {
    for (const auto& wp : wp_pair.second) {
      ASSERT_EQ(static_cast<std::string>(result_doc["matched_points"][wp]["type"].GetString()),
                wp_pair.first);
    }
  }

  // make sure the relation of points to edge is correct
  ASSERT_EQ(result_doc["matched_points"][0]["edge_index"].GetInt(), 0);
  ASSERT_EQ(result_doc["matched_points"][1]["edge_index"].GetInt(), 0);

  // since WP 3 projects on the last edge, it should have distance_along_edge = 0
  ASSERT_EQ(result_doc["matched_points"][2]["edge_index"].GetInt(), 1);
  ASSERT_EQ(result_doc["matched_points"][2]["distance_along_edge"].GetFloat(), 0.f);

  ASSERT_EQ(result_doc["matched_points"][3]["edge_index"].GetInt(), 1);
  ASSERT_EQ(result_doc["matched_points"][4]["edge_index"].GetInt(), 1);
  ASSERT_EQ(result_doc["matched_points"][5]["edge_index"].GetInt(), 1);
}

TEST(Standalone, RetrieveNodeTrafficSignal) {
  const std::string ascii_map = R"(
    A---B---C
        |
        D
  )";

  const gurka::ways ways = {{"AB", {{"highway", "primary"}}},
                            {"BC", {{"highway", "primary"}}},
                            {"BD", {{"highway", "primary"}}}};

  const gurka::nodes nodes = {{"B", {{"highway", "traffic_signals"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/traffic_signal_node_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api = gurka::do_action(valhalla::Options::trace_attributes, map,
                                               {"A", "B", "C"}, "auto", {}, {}, &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);

  EXPECT_TRUE(edges[0]["end_node"].HasMember("traffic_signal"));
  EXPECT_TRUE(edges[0]["end_node"]["traffic_signal"].GetBool());

  EXPECT_TRUE(edges[1]["end_node"].HasMember("traffic_signal"));
  EXPECT_FALSE(edges[1]["end_node"]["traffic_signal"].GetBool());
}

TEST(Standalone, NodeStopImpact) {
  const std::string ascii_map = R"(
    A---B---C
        |
    E---D
  )";

  const gurka::ways ways = {{"AB", {{"highway", "residential"}}},
                            {"BC", {{"highway", "primary"}}},
                            {"BD", {{"highway", "residential"}}},
                            {"DE", {{"highway", "residential"}}}};

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/stop_impact_node_attributes");

  baldr::GraphReader reader(map.config.get_child("mjolnir"));
  const auto* AB = std::get<1>(gurka::findEdgeByNodes(reader, layout, "A", "B"));
  const auto* BD = std::get<1>(gurka::findEdgeByNodes(reader, layout, "B", "D"));
  const auto* DE = std::get<1>(gurka::findEdgeByNodes(reader, layout, "D", "E"));

  // off by default
  std::string trace_json;
  [[maybe_unused]] auto api = gurka::do_action(valhalla::Options::trace_attributes, map,
                                               {"A", "B", "D", "E"}, "auto", {}, {}, &trace_json);
  rapidjson::Document result;
  result.Parse(trace_json.c_str());
  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 3);
  for (const auto& edge : edges) {
    EXPECT_FALSE(edge["end_node"].HasMember("stop_impact"));
  }

  api = gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "D", "E"}, "auto",
                         {{"/filters/action", "include"},
                          {"/filters/attributes/0", "node.stop_impact"}},
                         {}, &trace_json);
  result.Parse(trace_json.c_str());
  edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 3);

  ASSERT_TRUE(edges[0]["end_node"].HasMember("stop_impact"));
  EXPECT_EQ(edges[0]["end_node"]["stop_impact"].GetUint(), BD->stopimpact(AB->opp_local_idx()));
  ASSERT_TRUE(edges[1]["end_node"].HasMember("stop_impact"));
  EXPECT_EQ(edges[1]["end_node"]["stop_impact"].GetUint(), DE->stopimpact(BD->opp_local_idx()));
  EXPECT_NE(edges[0]["end_node"]["stop_impact"].GetUint(),
            edges[1]["end_node"]["stop_impact"].GetUint());

  // no outgoing edge at the last node
  EXPECT_FALSE(edges[2]["end_node"].HasMember("stop_impact"));
}

TEST(Standalone, SpeedTypes) {
  const std::string ascii_map = R"(
    A---B---C
  )";

  gurka::ways ways = {
      {"AB", {{"highway", "primary"}}},
      {"BC", {{"highway", "primary"}, {"maxspeed", "60"}}},
  };

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/speed_types");

  std::string trace_json;
  [[maybe_unused]] auto api = gurka::do_action(valhalla::Options::trace_attributes, map,
                                               {"A", "B", "C"}, "auto", {}, {}, &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);

  EXPECT_EQ(edges[0]["speed_type"].GetString(), to_string(baldr::SpeedType::kClassified));
  EXPECT_EQ(edges[1]["speed_type"].GetString(), to_string(baldr::SpeedType::kTagged));
}

TEST(Standalone, AdditionalSpeedAttributes) {
  // set all speeds in kph
  uint64_t current = 20;
  uint64_t constrained = 40;
  uint64_t free = 100;
  uint64_t predicted = 10;
  uint64_t base = 60;

  const std::string ascii_map = R"(
    A---B---C
  )";

  gurka::ways ways = {
      {"AB", {{"highway", "primary"}}},
      {"BC", {{"highway", "primary"}, {"maxspeed", std::to_string(base)}}},
  };

  // gridsize 2500 = 10km length per edge
  const double gridsize = 2500;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/speed_attributes");
  map.config.put("mjolnir.traffic_extract", "test/data/speed_attributes/traffic.tar");

  // add live traffic
  test::build_live_traffic_data(map.config);
  test::customize_live_traffic_data(map.config, [&](baldr::GraphReader&, baldr::TrafficTile&, int,
                                                    valhalla::baldr::TrafficSpeed* traffic_speed) {
    traffic_speed->overall_encoded_speed = current >> 1;
    traffic_speed->encoded_speed1 = current >> 1;
    traffic_speed->breakpoint1 = 255;
  });
  // set all historical speed buckets to 10 to simulate uniform historical traffic speeds for testing.
  test::customize_historical_traffic(map.config, [&](baldr::DirectedEdge& e) {
    e.set_constrained_flow_speed(constrained);
    e.set_free_flow_speed(free);

    // speeds for every 5 min bucket of the week
    std::array<float, baldr::kBucketsPerWeek> historical;
    historical.fill(predicted);
    return historical;
  });

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C"}, "auto",
                       {{"/shape_match", "edge_walk"},
                        {"/date_time/type", "0"},
                        {"/date_time/value", "current"},
                        {"/costing_options/auto/speed_types/0", "current"},
                        {"/costing_options/auto/speed_types/1", "predicted"},
                        {"/trace_options/breakage_distance", "10000"}},
                       {}, &trace_json, "via");
  rapidjson::Document result;
  result.Parse(trace_json.c_str());
  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);

  EXPECT_EQ(edges[0]["speeds_non_faded"]["current_flow"].GetInt(), current);
  EXPECT_EQ(edges[0]["speeds_non_faded"]["constrained_flow"].GetInt(), constrained);
  EXPECT_EQ(edges[0]["speeds_non_faded"]["free_flow"].GetInt(), free);
  EXPECT_EQ(edges[0]["speeds_non_faded"]["predicted_flow"].GetInt(), predicted);
  EXPECT_EQ(edges[0]["speeds_non_faded"]["no_flow"].GetInt(),
            75); // speed is 75 because its inferred by the primary road class

  EXPECT_EQ(edges[0]["speeds_faded"]["current_flow"].GetInt(), current);
  EXPECT_EQ(edges[0]["speeds_faded"]["constrained_flow"].GetInt(), current);
  EXPECT_EQ(edges[0]["speeds_faded"]["free_flow"].GetInt(), current);
  EXPECT_EQ(edges[0]["speeds_faded"]["predicted_flow"].GetInt(), current);
  EXPECT_EQ(edges[0]["speeds_faded"]["no_flow"].GetInt(), current);

  EXPECT_EQ(edges[1]["speeds_non_faded"]["current_flow"].GetInt(), current);
  EXPECT_EQ(edges[1]["speeds_non_faded"]["constrained_flow"].GetInt(), constrained);
  EXPECT_EQ(edges[1]["speeds_non_faded"]["free_flow"].GetInt(), free);
  EXPECT_EQ(edges[1]["speeds_non_faded"]["predicted_flow"].GetInt(), predicted);
  EXPECT_EQ(edges[1]["speeds_non_faded"]["no_flow"].GetInt(), base);

  // current_flow fades to predicted flow because its next up from the speed types in the request
  float multiplier = 480.f / 3600.f;
  float multiplier_inverse = 1.f - multiplier;
  EXPECT_NEAR(edges[1]["speeds_faded"]["current_flow"].GetInt(),
              current * multiplier_inverse + predicted * multiplier, 1);
  EXPECT_NEAR(edges[1]["speeds_faded"]["constrained_flow"].GetInt(),
              current * multiplier_inverse + constrained * multiplier, 1);
  EXPECT_NEAR(edges[1]["speeds_faded"]["free_flow"].GetInt(),
              current * multiplier_inverse + free * multiplier, 1);
  EXPECT_NEAR(edges[1]["speeds_faded"]["predicted_flow"].GetInt(),
              current * multiplier_inverse + predicted * multiplier, 1);
  EXPECT_NEAR(edges[1]["speeds_faded"]["no_flow"].GetInt(),
              current * multiplier_inverse + base * multiplier, 1);

  api = gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C"}, "auto",
                         {{"/shape_match", "edge_walk"},
                          {"/date_time/type", "1"},
                          {"/date_time/value", "2025-06-27T08:00"},
                          {"/trace_options/breakage_distance", "10000"}},
                         {}, &trace_json, "via");
  result.Parse(trace_json.c_str());
  edges = result["edges"].GetArray();

  for (rapidjson::SizeType i = 0; i < edges.Size(); i++) {
    EXPECT_FALSE(edges[i].HasMember("speeds_faded"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("current_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("predicted_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("constrained_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("free_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("no_flow"));
  }

  api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C"}, "auto",
                       {{"/shape_match", "edge_walk"}, {"/trace_options/breakage_distance", "10000"}},
                       {}, &trace_json, "via");
  result.Parse(trace_json.c_str());
  edges = result["edges"].GetArray();

  for (rapidjson::SizeType i = 0; i < edges.Size(); i++) {
    EXPECT_FALSE(edges[i].HasMember("speeds_faded"));
    EXPECT_FALSE(edges[i]["speeds_non_faded"].HasMember("predicted_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("current_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("constrained_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("free_flow"));
    EXPECT_TRUE(edges[i]["speeds_non_faded"].HasMember("no_flow"));
  }

  // reset historical traffic
  test::customize_historical_traffic(map.config, [&](baldr::DirectedEdge& e) {
    e.set_constrained_flow_speed(0);
    e.set_free_flow_speed(0);

    return std::nullopt;
  });
  // invalidate traffic speed
  test::customize_live_traffic_data(map.config, [&](baldr::GraphReader&, baldr::TrafficTile&, int,
                                                    valhalla::baldr::TrafficSpeed* traffic_speed) {
    traffic_speed->overall_encoded_speed = baldr::UNKNOWN_TRAFFIC_SPEED_RAW;
    traffic_speed->encoded_speed1 = baldr::UNKNOWN_TRAFFIC_SPEED_RAW;
    traffic_speed->breakpoint1 = 0;
  });

  // this request should not have current, predicted, constrained nor free flows
  api = gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C"}, "auto",
                         {{"/shape_match", "edge_walk"},
                          {"/date_time/type", "0"},
                          {"/date_time/value", "current"},
                          {"/trace_options/breakage_distance", "10000"}},
                         {}, &trace_json, "via");

  result.Parse(trace_json.c_str());
  edges = result["edges"].GetArray();

  for (rapidjson::SizeType i = 0; i < edges.Size(); i++) {
    // no faded speeds because edges don't have traffic speed anymore
    EXPECT_FALSE(edges[i].HasMember("speeds_faded"));
    EXPECT_FALSE(edges[i]["speeds_non_faded"].HasMember("current_flow"));
    EXPECT_FALSE(edges[i]["speeds_non_faded"].HasMember("predicted_flow"));
    EXPECT_FALSE(edges[i]["speeds_non_faded"].HasMember("constrained_flow"));
    EXPECT_FALSE(edges[i]["speeds_non_faded"].HasMember("free_flow"));
  }
}

TEST(Standalone, RetrieveEdgeTrafficSignal) {
  const std::string ascii_map = R"(
    A--B--C--D
  )";

  const gurka::ways ways = {{"ABC", {{"highway", "primary"}}}, {"CD", {{"highway", "primary"}}}};

  const gurka::nodes nodes = {
      {"B", {{"highway", "traffic_signals"}, {"traffic_signals:direction", "forward"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/traffic_signal_edge_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C", "D"}, "auto", {}, {},
                       &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);

  EXPECT_TRUE(edges[0].HasMember("traffic_signal"));
  EXPECT_TRUE(edges[0]["traffic_signal"].GetBool());

  EXPECT_TRUE(edges[1].HasMember("traffic_signal"));
  EXPECT_FALSE(edges[1]["traffic_signal"].GetBool());
}

TEST(Standalone, ViaFerrataNoSacScale) {
  const std::string ascii_map = R"(
    A--B--C
  )";

  const gurka::ways ways = {{"AB", {{"highway", "via_ferrata"}}},
                            {"BC", {{"highway", "via_ferrata"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/sac_scale_attributes");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"A", "B", "C"}, "pedestrian",
                       {{"/costing_options/pedestrian/max_hiking_difficulty", "6"}}, {}, &trace_json,
                       "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());

  auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2);

  EXPECT_TRUE(edges[0].HasMember("sac_scale"));
  EXPECT_EQ(edges[0]["sac_scale"].GetInt(), 6);
  EXPECT_TRUE(edges[1].HasMember("sac_scale"));
  EXPECT_EQ(edges[1]["sac_scale"].GetInt(), 6);
}

TEST(Standalone, BeginShapeIndexAtDiscontinuity) {
  // Two not connected edges. 1245 should match both with a discontinuity between 2 and 3.
  const std::string ascii_map = R"(
                   D
                  /
    A--1--B--2---C
           F---3--G--4--H
          /
         E
  )";

  const gurka::ways ways = {
      {"ABCD", {{"highway", "primary"}}},
      {"EFGH", {{"highway", "primary"}}},
  };

  const double gridsize = 100;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/trace_discontinuity");

  std::string trace_json;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2", "3", "4"}, "auto",
                       {{"/shape_match", "map_snap"}}, {}, &trace_json, "via");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());
  ASSERT_FALSE(result.HasParseError()) << "Failed to parse trace_attributes response";
  ASSERT_TRUE(result.HasMember("edges"));
  ASSERT_TRUE(result.HasMember("shape"));
  ASSERT_TRUE(result.HasMember("matched_points"));

  const auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 2) << "Expected 2 edges: ABCD, EFGH";
  EXPECT_STREQ(edges[0]["names"][0].GetString(), "ABCD");
  EXPECT_STREQ(edges[1]["names"][0].GetString(), "EFGH");

  const auto matched_points = result["matched_points"].GetArray();
  ASSERT_EQ(matched_points.Size(), 4);

  const uint32_t abcd_end_idx = edges[0]["end_shape_index"].GetUint();
  const uint32_t efgh_begin_idx = edges[1]["begin_shape_index"].GetUint();
  EXPECT_EQ(abcd_end_idx + 1, efgh_begin_idx) << "Discontinuity between BC and DE along the shape";

  // Both edges are trimmed to the matched segments:
  const std::vector<midgard::PointLL> expected_shape{
      layout.at("1"), layout.at("B"), layout.at("2"), layout.at("3"), layout.at("G"), layout.at("4"),
  };
  EXPECT_EQ(result["shape"].GetString(), midgard::encode(expected_shape));
}

TEST(Standalone, TrivialSingleEdgeRouteMatch) {
  const std::string ascii_map = R"(
    A---1----2---B---C
  )";

  const gurka::ways ways = {{"AB", {{"highway", "primary"}, {"name", "Main St"}}},
                            {"BC", {{"highway", "primary"}, {"name", "Main St"}}}};

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/trivial_single_edge_route_match");

  std::string result_json;
  ASSERT_NO_THROW(gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2"}, "auto",
                                   {{"/shape_match", "edge_walk"}}, {}, &result_json, "via"));
  rapidjson::Document result;
  result.Parse(result_json.c_str());
  ASSERT_TRUE(result.HasMember("edges"));
  ASSERT_EQ(result["edges"].GetArray().Size(), 1u);
  EXPECT_STREQ(result["edges"][0]["names"][0].GetString(), "Main St");
}

TEST(Standalone, EdgeWalkBeginEdgeEndNodeMatchedTooEarly) {
  const std::string ascii_map = R"(
    A-------B-------C-------D
  )";

  auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  // X is a vertex of AB within LL_EPSILON of B, so shape point X also matches B
  const auto& a = layout.at("A");
  const auto& b = layout.at("B");
  const double f = 1.5 / a.Distance(b);
  layout["X"] = {b.lng() + (a.lng() - b.lng()) * f, b.lat() + (a.lat() - b.lat()) * f};
  ASSERT_TRUE(layout.at("X").ApproximatelyEqual(b));

  const gurka::ways ways = {{"AXB", {{"highway", "service"}, {"name", "AB"}}},
                            {"BC", {{"highway", "residential"}, {"name", "BC"}}},
                            {"CD", {{"highway", "residential"}, {"name", "CD"}}}};
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/edge_walk_end_node_too_early");

  std::string result_json;
  ASSERT_NO_THROW(gurka::do_action(valhalla::Options::trace_attributes, map,
                                   {"A", "X", "B", "C", "D"}, "auto", {{"/shape_match", "edge_walk"}},
                                   {}, &result_json, "via"));
  rapidjson::Document result;
  result.Parse(result_json.c_str());
  ASSERT_TRUE(result.HasMember("edges"));
  const auto edges = result["edges"].GetArray();
  ASSERT_EQ(edges.Size(), 3u);
  EXPECT_STREQ(edges[0]["names"][0].GetString(), "AB");
  EXPECT_STREQ(edges[1]["names"][0].GetString(), "BC");
  EXPECT_STREQ(edges[2]["names"][0].GetString(), "CD");
}

namespace {
struct EndCandidate {
  baldr::GraphId id;
  float along;
  bool end_node;
};

// Runs the edge walk over the named shape nodes with hand built candidates, as loki can produce
// them, and returns the matched edges, or nothing when the walk fails
std::optional<std::vector<baldr::GraphId>> walk_shape(baldr::GraphReader& reader,
                                                      const gurka::nodelayout& layout,
                                                      const std::vector<std::string>& shape,
                                                      const baldr::GraphId& begin_edge,
                                                      const std::vector<EndCandidate>& end) {
  Api api;
  Options& options = *api.mutable_options();
  options.set_costing_type(Costing::auto_);
  const rapidjson::Document doc;
  sif::ParseCosting(doc, "/costing_options", options, *api.mutable_info()->mutable_warnings());
  for (const auto& name : shape) {
    auto* loc = options.mutable_shape()->Add();
    loc->mutable_ll()->set_lng(layout.at(name).lng());
    loc->mutable_ll()->set_lat(layout.at(name).lat());
  }
  auto* origin = options.mutable_locations()->Add()->mutable_correlation()->add_edges();
  origin->set_graph_id(begin_edge);
  origin->set_percent_along(0.f);
  origin->set_begin_node(true);
  auto* destination = options.mutable_locations()->Add()->mutable_correlation();
  for (const auto& candidate : end) {
    auto* edge = destination->add_edges();
    edge->set_graph_id(candidate.id);
    edge->set_percent_along(candidate.along);
    edge->set_end_node(candidate.end_node);
  }

  sif::TravelMode mode;
  auto mode_costing = sif::CostFactory().CreateModeCosting(options, mode);
  std::vector<std::vector<thor::PathInfo>> legs;
  if (!thor::RouteMatcher::FormPath(mode_costing, mode, reader, options, false, false, legs) ||
      legs.size() != 1) {
    return std::nullopt;
  }
  std::vector<baldr::GraphId> edges;
  for (const auto& path_info : legs[0]) {
    edges.push_back(path_info.edgeid);
  }
  return edges;
}
} // namespace

class EdgeWalkEndNode : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const std::string ascii_map = R"(
      A-------B-------C-------D
    )";
    const gurka::ways ways = {{"AB", {{"highway", "residential"}}},
                              {"BC", {{"highway", "residential"}}},
                              {"CD", {{"highway", "residential"}}}};
    layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    map = gurka::buildtiles(layout, ways, {}, {}, "test/data/edge_walk_end_node");
  }

  baldr::GraphId edge(const std::string& from, const std::string& to) {
    return std::get<0>(gurka::findEdgeByNodes(reader, layout, from, to));
  }

  static gurka::nodelayout layout;
  static gurka::map map;
  baldr::GraphReader reader{map.config.get_child("mjolnir")};
};
gurka::nodelayout EdgeWalkEndNode::layout = {};
gurka::map EdgeWalkEndNode::map = {};

TEST_F(EdgeWalkEndNode, EdgeWalkEndsAtNode) {
  // loki can mix both snap kinds at one node: an edge snap onto CD at 0% carries no begin_node
  // flag and comes before the node snapped BC
  const auto edges = walk_shape(reader, layout, {"A", "B", "C"}, edge("A", "B"),
                                {{edge("C", "D"), 0.f, false}, {edge("B", "C"), 1.f, true}});
  ASSERT_TRUE(edges);
  EXPECT_EQ(*edges, (std::vector<baldr::GraphId>{edge("A", "B"), edge("B", "C")}));
}

TEST_F(EdgeWalkEndNode, OneEdgeEndingOnEdgeSnappedNode) {
  // the unflagged AB at 100% keys node A, so only the 0% candidates can end the walk at B
  const auto edges = walk_shape(reader, layout, {"A", "B"}, edge("A", "B"),
                                {{edge("A", "B"), 1.f, false},
                                 {edge("B", "A"), 0.f, false},
                                 {edge("B", "C"), 0.f, false},
                                 {edge("C", "B"), 1.f, false}});
  ASSERT_TRUE(edges);
  // the trailing 0 m BA comes from the 0% fallback and matches the result before this change
  EXPECT_EQ(*edges, (std::vector<baldr::GraphId>{edge("A", "B"), edge("B", "A")}));
}

TEST_F(EdgeWalkEndNode, NoInboundCandidateAtEndNode) {
  const auto edges = walk_shape(reader, layout, {"A", "B", "C"}, edge("A", "B"),
                                {{edge("C", "D"), 0.f, false}, {edge("D", "C"), 1.f, false}});
  ASSERT_TRUE(edges);
  // the trailing 0 m CD comes from the 0% fallback and matches the result before this change
  EXPECT_EQ(*edges, (std::vector<baldr::GraphId>{edge("A", "B"), edge("B", "C"), edge("C", "D")}));
}

TEST(Standalone, PbfOut) {
  const std::string ascii_map = R"(
      1     2
    A----B------C------D
                  3   4
  )";

  const gurka::ways ways = {{"ABC", {{"highway", "primary"}}}, {"CD", {{"highway", "primary"}}}};

  const gurka::nodes nodes = {
      {"B", {{"highway", "traffic_signals"}, {"traffic_signals:direction", "forward"}}}};

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/trace_attributes_pbf");

  std::string trace_result;
  [[maybe_unused]] auto api =
      gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "2", "3", "4"}, "auto",
                       {{"/format", "pbf"},
                        {"/filters/action", "include"},
                        {"/filters/attributes/0", "matched.distance_from_trace_point"}},
                       {}, &trace_result);

  Api response;

  EXPECT_TRUE(response.ParseFromString(trace_result));

  EXPECT_TRUE(response.has_trip());
  EXPECT_EQ(response.trip().routes_size(), 1);
  EXPECT_EQ(response.trip().routes(0).matched_points_size(), 4);
  for (auto it = response.trip().routes(0).matched_points().begin();
       it != response.trip().routes(0).matched_points().end(); ++it) {
    EXPECT_TRUE(it->has_distance_from_trace_point());
    EXPECT_NEAR(it->distance_from_trace_point(), 10., 0.5);
  }
}

TEST(Standalone, BackwardTraceOnOnewayEdge) {
  const std::string ascii_map = R"(
    D
    |
    0
    |
    A--1--2-----------3--4--B
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"oneway", "yes"}}},
      {"DA", {{"highway", "residential"}}},
  };

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/backward_trace_oneway");

  struct TestCase {
    std::vector<std::string> trace;
    uint32_t expected_edges;
    std::string description;
  };

  // Single edge backwards trace
  for (const auto& tc : std::vector<TestCase>{
           {{"3", "4", "1", "2"}, 2, "forward then backward: 3->4->1->2"},
           {{"1", "3", "2", "4"}, 2, "backward middle step: 1->3->2->4"},
           // Last pair does not form a trace
           {{"2", "4", "3", "1"}, 1, "forward then backward (shifted): 2->4->3->1"},
       }) {
    SCOPED_TRACE(tc.description);

    std::string trace_json;
    [[maybe_unused]] auto api =
        gurka::do_action(valhalla::Options::trace_attributes, map, tc.trace, "auto",
                         {{"/elevation_interval", "30"}}, {}, &trace_json);

    rapidjson::Document result;
    result.Parse(trace_json.c_str());
    ASSERT_FALSE(result.HasParseError());

    ASSERT_TRUE(result.HasMember("edges"));
    auto edges = result["edges"].GetArray();
    ASSERT_EQ(edges.Size(), tc.expected_edges);
    for (uint32_t i = 0; i < edges.Size(); ++i) {
      EXPECT_STREQ(edges[i]["names"][0].GetString(), "AB");
      EXPECT_LE(edges[i]["source_percent_along"].GetFloat(),
                edges[i]["target_percent_along"].GetFloat());
    }
  }

  // Multi edge backwards trace
  for (const auto& tc : std::vector<TestCase>{
           {{"0", "3", "4", "1", "2"}, 3, "forward then backward: 3->4->1->2"},
           {{"0", "1", "3", "2", "4"}, 3, "backward middle step: 1->3->2->4"},
           // Last pair does not form a trace
           {{"0", "2", "4", "3", "1"}, 2, "forward then backward (shifted): 2->4->3->1"},
       }) {
    SCOPED_TRACE(tc.description);

    std::string trace_json;
    [[maybe_unused]] auto api =
        gurka::do_action(valhalla::Options::trace_attributes, map, tc.trace, "auto",
                         {{"/elevation_interval", "30"}}, {}, &trace_json);

    rapidjson::Document result;
    result.Parse(trace_json.c_str());
    ASSERT_FALSE(result.HasParseError());

    ASSERT_TRUE(result.HasMember("edges"));
    auto edges = result["edges"].GetArray();
    ASSERT_EQ(edges.Size(), tc.expected_edges);
    EXPECT_STREQ(edges[0]["names"][0].GetString(), "DA");

    const auto get_src = [](const auto& edge) {
      return edge.HasMember("source_percent_along") ? edge["source_percent_along"].GetFloat() : 0.f;
    };
    const auto get_tgt = [](const auto& edge) {
      return edge.HasMember("target_percent_along") ? edge["target_percent_along"].GetFloat() : 1.f;
    };
    for (uint32_t i = 1; i < edges.Size(); ++i) {
      EXPECT_STREQ(edges[i]["names"][0].GetString(), "AB");
      EXPECT_LE(get_src(edges[i]), get_tgt(edges[i]));
    }
  }

  // Fully reversed on a one-way edge - Meili can't route any consecutive pair
  EXPECT_THROW(gurka::do_action(valhalla::Options::trace_attributes, map, {"4", "3", "2", "1"},
                                "auto", {{"/elevation_interval", "30"}}),
               std::exception);
}

TEST(Standalone, DuplicateTracePointsEdgeIndex) {
  const std::string ascii_map = R"(
    A--1--B--2--C
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
  };

  const double gridsize = 10;
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/duplicate_trace_points");

  std::string trace_json;
  gurka::do_action(valhalla::Options::trace_attributes, map, {"1", "1", "1", "2"}, "auto", {}, {},
                   &trace_json, "");

  rapidjson::Document result;
  result.Parse(trace_json.c_str());
  ASSERT_FALSE(result.HasParseError());

  ASSERT_EQ(result["edges"].GetArray().Size(), 2);

  // the duplicates are interpolated onto AB, only the last point is matched onto BC
  std::vector<uint64_t> edge_indexes;
  for (const auto& point : result["matched_points"].GetArray()) {
    ASSERT_TRUE(point.HasMember("edge_index"));
    edge_indexes.push_back(point["edge_index"].GetUint64());
  }
  EXPECT_EQ(edge_indexes, (std::vector<uint64_t>{0, 0, 0, 1}));
}
