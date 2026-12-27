#include "gurka.h"

#include <gtest/gtest.h>

#if !defined(VALHALLA_SOURCE_DIR)
#define VALHALLA_SOURCE_DIR
#endif

using namespace valhalla;
using namespace valhalla::baldr;
using namespace valhalla::gurka;

class StopImpact : public ::testing::Test {
protected:
  // Helper: get stopimpact for the transition through a node.
  static uint32_t GetStopImpact(GraphReader& reader,
                                const nodelayout& nodes,
                                const std::string& from_node,
                                const std::string& via_node,
                                const std::string& to_node) {

    auto [inbound_id, inbound_edge] = findEdgeByNodes(reader, nodes, from_node, via_node);
    auto [outbound_id, outbound_edge] = findEdgeByNodes(reader, nodes, via_node, to_node);

    return outbound_edge->stopimpact(inbound_edge->opp_local_idx());
  }
};

TEST_F(StopImpact, MotorwayWayChangeNoIntersection) {
  const std::string ascii_map = R"(
      A-----------B-----------C
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "motorway"}, {"oneway", "yes"}}},
      {"BC", {{"highway", "motorway"}, {"oneway", "yes"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_stopimpact_motorway");

  GraphReader reader(map.config.get_child("mjolnir"));
  EXPECT_EQ(GetStopImpact(reader, map.nodes, "A", "B", "C"), 0);
}

TEST_F(StopImpact, ResidentialWayChangeNoIntersection) {
  const std::string ascii_map = R"(
      A-----------B-----------C
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_stopimpact_residential");

  GraphReader reader(map.config.get_child("mjolnir"));

  EXPECT_EQ(GetStopImpact(reader, map.nodes, "A", "B", "C"), 0);
}

TEST_F(StopImpact, RealIntersection) {
  const std::string ascii_map = R"(
               D        F
               |        |
      A--------B--------C
               |        |
               E        G
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "primary"}}},     {"BC", {{"highway", "primary"}}},
      {"BD", {{"highway", "cycleway"}}},    {"BE", {{"highway", "cycleway"}}},
      {"CF", {{"highway", "residential"}}}, {"CG", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_stopimpact_intersection");

  GraphReader reader(map.config.get_child("mjolnir"));

  EXPECT_EQ(GetStopImpact(reader, map.nodes, "A", "B", "C"), 0);
  // Some positive stopimpact expected
  EXPECT_GT(GetStopImpact(reader, map.nodes, "D", "B", "E"), 0);
  EXPECT_GT(GetStopImpact(reader, map.nodes, "F", "C", "G"), 0);
}

TEST_F(StopImpact, RealIntersectionSameRoadClass) {
  const std::string ascii_map = R"(
               D
               |
      A--------B--------C
               |
               E
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
      {"BD", {{"highway", "residential"}}},
      {"BE", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {},
                               "test/data/gurka_stopimpact_intersection_same_roadclass");

  GraphReader reader(map.config.get_child("mjolnir"));

  EXPECT_GT(GetStopImpact(reader, map.nodes, "A", "B", "C"), 0);
  EXPECT_GT(GetStopImpact(reader, map.nodes, "D", "B", "E"), 0);
}

TEST_F(StopImpact, DirectionalStopsAndSignals) {
  // Only controls facing drivers approaching B should affect the left turn A -> B -> C.
  const std::string ascii_map = R"(
      C-----B-----D
            |
            1
            |
            A
  )";
  const gurka::ways ways = {
      {"A1B", {{"highway", "tertiary"}}},
      {"CBD", {{"highway", "secondary"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10, {5.1, 52.1});
  const auto left_turn = [&](const gurka::nodes& nodes, const std::string& from = "A",
                             const std::string& to = "C") {
    auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_stopimpact_direction",
                                 {{"mjolnir.admin",
                                   VALHALLA_SOURCE_DIR "test/data/netherlands_admin.sqlite"}});
    GraphReader reader(map.config.get_child("mjolnir"));
    return GetStopImpact(reader, map.nodes, from, "B", to);
  };

  // The one-class difference gives a base impact of 4. A stop or signal adds 2 for this turn.
  const auto uncontrolled = left_turn({});
  const auto signal_at_junction = left_turn({{"B", {{"highway", "traffic_signals"}}}});
  EXPECT_EQ(uncontrolled, 4);
  EXPECT_EQ(signal_at_junction, uncontrolled + 2);
  const gurka::nodes all_way = {{"B", {{"highway", "stop"}, {"stop", "all"}}}};
  const gurka::nodes minor_only = {{"B", {{"highway", "stop"}, {"stop", "minor"}}}};
  EXPECT_EQ(left_turn(all_way), signal_at_junction);
  EXPECT_EQ(left_turn(minor_only), signal_at_junction);

  // D -> B approaches on the major road, so only the all-way stop applies.
  const auto from_major = left_turn({}, "D", "A");
  EXPECT_EQ(left_turn(minor_only, "D", "A"), from_major);
  EXPECT_EQ(left_turn(all_way, "D", "A"), from_major + 2);

  // On way A1B, forward applies to drivers approaching B and backward to drivers leaving B.
  const gurka::nodes stop_toward_b = {{"1", {{"highway", "stop"}, {"direction", "forward"}}}};
  const gurka::nodes stop_away_from_b = {{"1", {{"highway", "stop"}, {"direction", "backward"}}}};
  EXPECT_EQ(left_turn(stop_toward_b), signal_at_junction);
  EXPECT_EQ(left_turn(stop_away_from_b), uncontrolled);

  const gurka::nodes signal_toward_b = {
      {"1", {{"highway", "traffic_signals"}, {"traffic_signals:direction", "forward"}}}};
  const gurka::nodes signal_away_from_b = {
      {"1", {{"highway", "traffic_signals"}, {"traffic_signals:direction", "backward"}}}};
  EXPECT_EQ(left_turn(signal_toward_b), signal_at_junction);
  EXPECT_EQ(left_turn(signal_away_from_b), uncontrolled);

  // In left-hand traffic the turn across traffic is A -> B -> D.
  const gurka::ways left_hand_traffic = {
      {"A1B", {{"highway", "tertiary"}, {"driving_side", "left"}}},
      {"CBD", {{"highway", "secondary"}, {"driving_side", "left"}}},
  };
  const auto right_turn = [&](const gurka::nodes& nodes) {
    auto map =
        gurka::buildtiles(layout, left_hand_traffic, nodes, {}, "test/data/gurka_stopimpact_left",
                          {{"mjolnir.data_processing.use_admin_db", "false"}});
    GraphReader reader(map.config.get_child("mjolnir"));
    return GetStopImpact(reader, map.nodes, "A", "B", "D");
  };
  EXPECT_EQ(right_turn(stop_toward_b), signal_at_junction);
  EXPECT_EQ(right_turn(stop_away_from_b), uncontrolled);
  EXPECT_EQ(right_turn(signal_toward_b), signal_at_junction);
  EXPECT_EQ(right_turn(signal_away_from_b), uncontrolled);
}

TEST_F(StopImpact, FilteredApproachSigns) {
  const std::string ascii_map = R"(
      C-----B-----D
            |
            2
            |
      X-----M
            |
            1
            |
            A
  )";
  const gurka::ways ways = {
      {"A1M2B", {{"highway", "tertiary"}}},
      {"CBD", {{"highway", "secondary"}}},
      {"XM", {{"highway", "footway"}, {"bicycle", "no"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10, {5.1, 52.1});
  const auto build = [&](const gurka::nodes& nodes) {
    return gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_stopimpact_signs",
                             {{"mjolnir.include_pedestrian", "false"},
                              {"mjolnir.hierarchy", "false"},
                              {"mjolnir.admin",
                               VALHALLA_SOURCE_DIR "test/data/netherlands_admin.sqlite"}});
  };

  // Without a sign, removing XM should merge A-M and M-B into A-B.
  {
    auto map = build({});
    GraphReader reader(map.config.get_child("mjolnir"));
    EXPECT_NO_THROW(findEdgeByNodes(reader, map.nodes, "A", "B"));
  }

  // Only a sign at 2 applies at B.
  const auto check = [&](const std::string& position, const std::string& sign, uint32_t impact) {
    SCOPED_TRACE(sign + " at " + position);
    const gurka::nodes nodes = {{position, {{"highway", sign}, {"direction", "forward"}}}};
    auto map = build(nodes);
    GraphReader reader(map.config.get_child("mjolnir"));
    const auto* approach = std::get<1>(findEdge(reader, map.nodes, "A1M2B", "B"));
    ASSERT_NE(approach, nullptr);
    EXPECT_EQ(approach->yield_sign(), sign == "give_way" && position == "2");
    const auto [id, turn] = findEdgeByNodes(reader, map.nodes, "B", "C");
    EXPECT_EQ(turn->stopimpact(approach->opp_local_idx()), impact);
  };
  check("1", "stop", 4);
  check("2", "stop", 6);
  check("1", "give_way", 4);
  check("2", "give_way", 4);
}

TEST_F(StopImpact, FilteredRampCrossing) {
  const std::string ascii_map = R"(
      C-----B-----D
            |
            1
            |
            A
  )";
  const gurka::ways ways = {
      {"A1B", {{"highway", "primary_link"}, {"oneway", "no"}}},
      {"BC", {{"highway", "primary_link"}, {"oneway", "no"}}},
      {"BD", {{"highway", "primary"}}},
  };
  const gurka::nodes nodes = {{"1", {{"highway", "stop"}, {"direction", "forward"}}}};
  // Place A and B on opposite sides of the tile boundary at 52 degrees north.
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10, {5.1, 52.00018});
  auto map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_stopimpact_ramp",
                               {{"mjolnir.include_pedestrian", "false"},
                                {"mjolnir.reclassify_links", "false"},
                                {"mjolnir.data_processing.infer_turn_channels", "false"}},
                               mjolnir::BuildStage::kInitialize, mjolnir::BuildStage::kFilter);
  GraphReader reader(map.config.get_child("mjolnir"));
  EXPECT_NE(findNode(reader, map.nodes, "A").tile_base(),
            findNode(reader, map.nodes, "B").tile_base());
  // Only drivers entering the ramp crossing from A face the stop at 1.
  EXPECT_EQ(GetStopImpact(reader, map.nodes, "A", "B", "C"), 4);
  EXPECT_EQ(GetStopImpact(reader, map.nodes, "C", "B", "A"), 3);
}

TEST_F(StopImpact, OneWayCrossStreet) {
  const std::string ascii_map = R"(
      A-----------B-----------C
                  |
                  D
  )";
  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
      {"BD", {{"highway", "residential"}, {"oneway", "yes"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_stopimpact_oneway_cross");

  GraphReader reader(map.config.get_child("mjolnir"));

  // It isn't clear that this _should_ be true - in fact A-B-C could probably have 0 stopimpact;
  // this test is to verify existing behavior hasn't changed.
  EXPECT_GT(GetStopImpact(reader, map.nodes, "A", "B", "C"), 0);
}
