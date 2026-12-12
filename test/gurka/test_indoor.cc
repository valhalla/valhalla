#include "baldr/rapidjson_utils.h"
#include "gurka.h"
#include "test.h"

#include <gtest/gtest.h>

#if !defined(VALHALLA_SOURCE_DIR)
#define VALHALLA_SOURCE_DIR
#endif

using namespace valhalla;

const std::unordered_map<std::string, std::string> build_config{{}};

struct range_t {
  range_t(float s, float e) : start(s), end(e){};
  range_t(float s) : start(s), end(s){};

  float start;
  float end;
};

struct level_change_t {
  uint32_t index;
  float level;
};

class Indoor : public ::testing::Test {
protected:
  static gurka::map map;
  static std::string ascii_map;
  static gurka::nodelayout layout;

  static void SetUpTestSuite() {
    constexpr double gridsize_metres = 100;

    ascii_map = R"(
              AzZ-Y-X-W
              |
              B
              |
              C---------x-------y
              |                 |
    D----E----F----G----H---I---J--S--T--U
    |         |         |
    N         K         |
    |         |         |
    O         L         P
              |         |
              M         |
                        |
                        Q
    )";

    const gurka::ways ways = {
        {"AB",
         {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0"}, {"level:ref", "Parking"}}},
        {"BC", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "0;1"}}},
        {"CF", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}, {"level:ref", "Lobby"}}},

        {"DE", {{"highway", "footway"}, {"level", "1"}}},
        {"EF", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}, {"level:ref", "Lobby"}}},

        {"FK", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}, {"level:ref", "Lobby"}}},
        {"KL", {{"highway", "steps"}, {"conveying", "yes"}, {"indoor", "yes"}, {"level", "1;2"}}},
        {"LM", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "2"}}},

        {"FG", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}, {"level:ref", "Lobby"}}},
        {"GH", {{"highway", "elevator"}, {"indoor", "yes"}, {"level", "1;2"}}},
        {"HI", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "2"}}},
        {"IJ", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},

        {"DN", {{"highway", "steps"}}},
        {"NO", {{"highway", "footway"}}},

        {"Cx", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "-1;0-2"}}},
        {"xy", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "2;3"}}},
        {"yJ", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
        {"JS", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
        {"ST", {{"highway", "steps"}, {"level", "3;4"}}},
        {"TU", {{"highway", "footway"}, {"level", "4"}}},
        {"AZ", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "0-4"}}},
        {"ZY", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "4"}}},
        {"YX", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "4;5"}}},
        {"XW", {{"highway", "steps"}, {"indoor", "yes"}, {"level", "5"}}},
        {"HP", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "2"}}},
        {"PQ", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "17"}}},
    };

    const gurka::nodes nodes = {
        {"E", {{"entrance", "yes"}, {"indoor", "yes"}}},
        {"I", {{"highway", "elevator"}, {"indoor", "yes"}, {"level", "2;3"}}},
        {"P", {{"highway", "elevator"}, {"indoor", "yes"}, {"level", "1-25"}}},
    };

    layout = gurka::detail::map_to_coordinates(ascii_map, gridsize_metres);
    map = gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_indoor", build_config);
  }
};
gurka::map Indoor::map = {};
std::string Indoor::ascii_map = {};
gurka::nodelayout Indoor::layout = {};

/**
 * Convenience function to make sure that
 *   a) the JSON response has a "level_changes" member and
 *   b) that it indicates level changes as expected
 */
void check_level_changes(rapidjson::Document& doc, const std::vector<level_change_t>& expected) {
  EXPECT_TRUE(doc["trip"]["legs"][0]["summary"].HasMember("level_changes"));
  auto level_changes = doc["trip"]["legs"][0]["summary"]["level_changes"].GetArray();
  EXPECT_EQ(level_changes.Size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    auto expected_entry = expected[i];
    auto change_entry = level_changes[i].GetArray();
    EXPECT_EQ(change_entry.Size(), 2);
    EXPECT_EQ(change_entry[0].GetUint64(), expected_entry.index);
    EXPECT_EQ(change_entry[1].GetFloat(), expected_entry.level);
  }
}

/*************************************************************/

TEST_F(Indoor, NodeInfo) {
  baldr::GraphReader graphreader(map.config.get_child("mjolnir"));

  auto node_id = gurka::findNode(graphreader, layout, "E");
  const auto* node = graphreader.nodeinfo(node_id);
  EXPECT_EQ(node->type(), baldr::NodeType::kBuildingEntrance);
  EXPECT_TRUE(node->access() & baldr::kPedestrianAccess);

  node_id = gurka::findNode(graphreader, layout, "I");
  node = graphreader.nodeinfo(node_id);
  EXPECT_EQ(graphreader.nodeinfo(node_id)->type(), baldr::NodeType::kElevator);
  EXPECT_TRUE(node->access() & baldr::kPedestrianAccess);
}

TEST_F(Indoor, DirectedEdge) {
  baldr::GraphReader graphreader(map.config.get_child("mjolnir"));

  const auto* directededge = std::get<1>(gurka::findEdgeByNodes(graphreader, layout, "B", "C"));
  EXPECT_EQ(directededge->use(), baldr::Use::kSteps);
  EXPECT_TRUE(directededge->forwardaccess() & baldr::kPedestrianAccess);
  EXPECT_TRUE(directededge->reverseaccess() & baldr::kPedestrianAccess);

  directededge = std::get<1>(gurka::findEdgeByNodes(graphreader, layout, "G", "H"));
  EXPECT_EQ(directededge->use(), baldr::Use::kElevator);
  EXPECT_TRUE(directededge->forwardaccess() & baldr::kPedestrianAccess);
  EXPECT_TRUE(directededge->reverseaccess() & baldr::kPedestrianAccess);

  directededge = std::get<1>(gurka::findEdgeByNodes(graphreader, layout, "K", "L"));
  EXPECT_EQ(directededge->use(), baldr::Use::kEscalator);
  EXPECT_TRUE(directededge->forwardaccess() & baldr::kPedestrianAccess);
  EXPECT_TRUE(directededge->reverseaccess() & baldr::kPedestrianAccess);

  directededge = std::get<1>(gurka::findEdgeByNodes(graphreader, layout, "D", "E"));
  EXPECT_EQ(directededge->indoor(), false);
  EXPECT_TRUE(directededge->forwardaccess() & baldr::kPedestrianAccess);
  EXPECT_TRUE(directededge->reverseaccess() & baldr::kPedestrianAccess);

  directededge = std::get<1>(gurka::findEdgeByNodes(graphreader, layout, "E", "F"));
  EXPECT_EQ(directededge->indoor(), true);
  EXPECT_TRUE(directededge->forwardaccess() & baldr::kPedestrianAccess);
  EXPECT_TRUE(directededge->reverseaccess() & baldr::kPedestrianAccess);
}

TEST_F(Indoor, ElevatorPenalty) {
  // first route should take the elevator node
  auto result = gurka::do_action(valhalla::Options::route, map, {"E", "J"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"EF", "FG", "GH", "HI", "IJ"});

  // second route should take the stairs because we gave the elevator a huge penalty
  result = gurka::do_action(valhalla::Options::route, map, {"E", "J"}, "pedestrian",
                            {{"/costing_options/pedestrian/elevator_penalty", "3600"}});
  gurka::assert::raw::expect_path(result, {"EF", "CF", "Cx", "xy", "yJ"});
}

TEST_F(Indoor, ElevatorManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "J"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"FG", "GH", "HI", "IJ"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kElevatorEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kElevatorEnter,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify single maneuver prior to elevator
  int maneuver_index = 0;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Walk east on FG.", "Walk east.", "",
                                                            "Walk east on FG.",
                                                            "Continue for 500 meters.");

  // Verify elevator as a way instructions
  maneuver_index += 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the elevator to Level 2.", "", "",
                                                            "", "");

  // Verify elevator as a node instructions
  maneuver_index += 2;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the elevator to Level 3.", "",
                                                            "Take the elevator to Level 3.",
                                                            "Take the elevator to Level 3.",
                                                            "Continue for 400 meters.");
}

TEST_F(Indoor, IndoorStepsManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "A"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"CF", "BC", "AB"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the stairs to Parking.", "",
                                                            "Take the stairs to Parking.",
                                                            "Take the stairs to Parking.",
                                                            "Continue for 200 meters.");
}

TEST_F(Indoor, OutdoorStepsManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"E", "O"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"DE", "DN", "NO"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the stairs.", "",
                                                            "Take the stairs.", "Take the stairs.",
                                                            "Continue for 200 meters.");
}

TEST_F(Indoor, EscalatorManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "M"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"FK", "KL", "LM"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kEscalatorEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify escalator instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the escalator to Level 2.", "", "",
                                                            "", "");
}

TEST_F(Indoor, EnterBuildingManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"D", "F"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"DE", "EF"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kBuildingEnter,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify enter building instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Enter the building, and continue on EF.",
                                                            "", "", "", "");
}

TEST_F(Indoor, ExitBuildingManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "D"}, "pedestrian");
  gurka::assert::raw::expect_path(result, {"EF", "DE"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kBuildingExit,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify exit building instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Exit the building, and continue on DE.",
                                                            "", "", "", "");
}

TEST_F(Indoor, CombineStepsManeuvers) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"F", "J"}, "pedestrian",
                                 {{"/costing_options/pedestrian/elevator_penalty", "3600"}});
  gurka::assert::raw::expect_path(result, {"CF", "Cx", "xy", "yJ"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kRight,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the stairs to Level 3.", "",
                                                            "Take the stairs to Level 3.",
                                                            "Take the stairs to Level 3.",
                                                            "Continue for 2 kilometers.");
}

TEST_F(Indoor, StepsStartManeuver) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"B", "C"}, "pedestrian",
                                 {{"/locations/0/search_filter/level", "0"},
                                  {"/locations/1/search_filter/level", "1"}});
  gurka::assert::raw::expect_path(result, {"BC"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kDestination});
}

// Dont combine maneuvers if there is a level change
TEST_F(Indoor, OutdoorStepsLevelChange) {
  auto result = gurka::do_action(valhalla::Options::route, map, {"J", "U"}, "pedestrian", {});
  gurka::assert::raw::expect_path(result, {"JS", "ST", "TU"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, maneuver_index,
                                                            "Take the stairs to Level 4.", "",
                                                            "Take the stairs to Level 4.",
                                                            "Take the stairs to Level 4.",
                                                            "Continue for 300 meters.");
}
TEST_F(Indoor, StepsLevelChanges) {
  // get a route via steps and check the level changelog
  std::string route_json;
  auto result =
      gurka::do_action(valhalla::Options::route, map, {"A", "J"}, "pedestrian",
                       {{"/costing_options/pedestrian/elevator_penalty", "3600"}}, {}, &route_json);
  gurka::assert::raw::expect_path(result, {"AB", "BC", "Cx", "xy", "yJ"});
  rapidjson::Document doc;
  doc.Parse(route_json.c_str());

  check_level_changes(doc, {{0, 0.f}, {4, 3.f}});
}

TEST_F(Indoor, EdgeElevatorLevelChanges) {
  // get a route via an edge-modeled elevator and check the level changelog
  std::string route_json;
  auto result =
      gurka::do_action(valhalla::Options::route, map, {"F", "I"}, "pedestrian", {}, {}, &route_json);
  gurka::assert::raw::expect_path(result, {"FG", "GH", "HI"});
  rapidjson::Document doc;
  doc.Parse(route_json.c_str());

  check_level_changes(doc, {{0, 1.f}, {2, 2.f}});
}

TEST_F(Indoor, NodeElevatorLevelChanges) {
  // get a route via a node-modeled elevator and check the level changelog
  std::string route_json;
  auto result =
      gurka::do_action(valhalla::Options::route, map, {"H", "J"}, "pedestrian", {}, {}, &route_json);
  gurka::assert::raw::expect_path(result, {"HI", "IJ"});
  rapidjson::Document doc;
  doc.Parse(route_json.c_str());

  check_level_changes(doc, {{0, 2.f}, {1, 3.f}});
}

TEST_F(Indoor, NodeElevatorPenalty) {
  // get a route via a node-modeled elevator and check the level changelog
  std::string route_json;
  auto result1 =
      gurka::do_action(valhalla::Options::route, map, {"H", "J"}, "pedestrian", {}, {}, &route_json);
  gurka::assert::raw::expect_path(result1, {"HI", "IJ"});

  auto result2 =
      gurka::do_action(valhalla::Options::route, map, {"H", "Q"}, "pedestrian", {}, {}, &route_json);
  gurka::assert::raw::expect_path(result2, {"HP", "PQ"});

  // compare cost
  const auto& nodes1 = result1.trip().routes(0).legs(0).node();
  const auto& nodes2 = result2.trip().routes(0).legs(0).node();
  EXPECT_LT(nodes1.at(nodes1.size() - 1).cost().elapsed_cost().cost(),
            nodes2.at(nodes2.size() - 1).cost().elapsed_cost().cost());
}

TEST_F(Indoor, MultiLevelStartEnd) {
  std::string res;
  rapidjson::Document doc;
  auto result = gurka::do_action(valhalla::Options::route, map, {"S", "U"}, "pedestrian",
                                 {{"/locations/0/search_filter/level", "3"},
                                  {"/locations/1/search_filter/level", "4"}},
                                 {}, &res);
  doc.Parse(res.c_str());
  gurka::assert::raw::expect_path(result, {"ST", "TU"});
  check_level_changes(doc, {{0, 3.f}, {1, 4.f}});
}

TEST_F(Indoor, TrivialMultiLevel) {
  std::string res;
  rapidjson::Document doc;
  auto result = gurka::do_action(valhalla::Options::route, map, {"S", "T"}, "pedestrian",
                                 {{"/locations/0/search_filter/level", "3"},
                                  {"/locations/1/search_filter/level", "4"}},
                                 {}, &res);
  doc.Parse(res.c_str());
  gurka::assert::raw::expect_path(result, {"ST"});
  check_level_changes(doc, {{0, 3.f}, {1, 4.f}});
}

TEST(Standalone, FractionalRouteEndpointsOnLevelRange) {
  const auto layout = gurka::detail::map_to_coordinates("A---S---T---B", 10);
  const gurka::ways ways = {{"AB", {{"highway", "steps"}, {"level", "0.0-1.0"}}}};
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_fractional_level_endpoints",
                               build_config);

  std::string route_json;
  auto result = gurka::do_action(valhalla::Options::route, map, {"S", "T"}, "pedestrian",
                                 {{"/locations/0/search_filter/level", "0.25"},
                                  {"/locations/1/search_filter/level", "0.75"}},
                                 {}, &route_json);
  gurka::assert::raw::expect_path(result, {"AB"});
  const auto& levels = result.directions().routes(0).legs(0).level_changes();
  ASSERT_EQ(levels.size(), 2);
  EXPECT_FLOAT_EQ(levels[0].level(), 0.25f);
  EXPECT_FLOAT_EQ(levels[1].level(), 0.75f);

  rapidjson::Document response;
  response.Parse(route_json.c_str());
  ASSERT_FALSE(response.HasParseError());
  check_level_changes(response, {{0, 0.25f}, {1, 0.75f}});
}

TEST(StandAlone, ElevatorMultiCueInstructions) {
  constexpr double gridsize_metres = 1;

  const std::string ascii_map = R"(
             E
             |
             |
      A---B--C---D
             |
             |
             F
    )";

  const gurka::ways ways = {
      {"AB", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0"}}},
      {"BC", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
      {"CD", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
      {"CE", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
      {"CF", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
  };

  const gurka::nodes nodes = {
      {"B", {{"highway", "elevator"}, {"indoor", "yes"}}},
  };

  const auto layout =
      gurka::detail::map_to_coordinates(ascii_map, gridsize_metres, {5.1079374, 52.0887174});
  auto map =
      gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_access_psv_way", build_config);

  auto result = gurka::do_action(valhalla::Options::route, map, {"A", "F"}, "pedestrian",
                                 {
                                     {"/locations/0/node_snap_tolerance", "0"},
                                     {"/locations/1/node_snap_tolerance", "0"},
                                     {"/locations/0/radius", "1"},
                                     {"/locations/1/radius", "1"},
                                 });
  gurka::assert::raw::expect_path(result, {"AB", "BC", "CF"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kElevatorEnter,
                                                DirectionsLeg_Maneuver_Type_kRight,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::
      expect_instructions_at_maneuver_index(result, maneuver_index, "Take the elevator to Level 3.",
                                            "", "Take the elevator to Level 3.",
                                            "Take the elevator to Level 3. Then Turn right onto CF.",
                                            "Continue for less than 10 meters.");
}

TEST(Standalone, MultiEdgeSteps) {
  constexpr double gridsize_metres = 1;

  const std::string ascii_map = R"(
              E
              |
      z---A---B--C---D---x
                 |
                 F
    )";

  const gurka::ways ways = {
      {"zA", {{"highway", "footway"}, {"level", "0"}}},
      {"ABCD", {{"highway", "steps"}, {"level", "1;2;3;4"}}},
      {"BE", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "2"}}},
      {"CF", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
      {"Dx", {{"highway", "footway"}, {"level", "4"}}},
  };

  const auto layout =
      gurka::detail::map_to_coordinates(ascii_map, gridsize_metres, {5.1079374, 52.0887174});
  auto map =
      gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_multi_edge_steps", build_config);

  auto result = gurka::do_action(valhalla::Options::route, map, {"z", "x"}, "pedestrian",
                                 {
                                     {"/locations/0/node_snap_tolerance", "0"},
                                     {"/locations/1/node_snap_tolerance", "0"},
                                     {"/locations/0/radius", "1"},
                                     {"/locations/1/radius", "1"},
                                 });
  gurka::assert::raw::expect_path(result, {"zA", "ABCD", "ABCD", "ABCD", "Dx"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kStepsEnter,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify steps instructions
  int maneuver_index = 1;
  gurka::assert::raw::
      expect_instructions_at_maneuver_index(result, maneuver_index, "Take the stairs to Level 4.", "",
                                            "Take the stairs to Level 4.",
                                            "Take the stairs to Level 4. Then Continue on Dx.",
                                            "Continue for less than 10 meters.");
}
TEST(Standalone, StepsToFractionalLevel) {
  const auto layout = gurka::detail::map_to_coordinates("A---B---C---D", 10);
  for (const std::string level : {"3.5", "0.25", "0.7", "0.53", "-0.53"}) {
    SCOPED_TRACE(level);
    const gurka::ways ways = {
        {"AB", {{"highway", "footway"}, {"level", "0"}}},
        {"BC", {{"highway", "steps"}, {"level", "0;" + level}}},
        {"CD", {{"highway", "footway"}, {"level", level}}},
    };
    auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_fractional_levels_" + level,
                                 build_config);

    std::string route_json;
    auto result = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, "pedestrian", {}, {},
                                   &route_json);
    gurka::assert::raw::expect_path(result, {"AB", "BC", "CD"});
    EXPECT_EQ(result.directions().routes(0).legs(0).maneuver(1).text_instruction(),
              "Take the stairs to Level " + level + ".");
    auto response = rapidjson::Document{};
    response.Parse(route_json.c_str());
    const auto expected_level = std::stof(level);
    ASSERT_FALSE(response.HasParseError());
    const auto& summary = response["trip"]["legs"][0]["summary"];
    ASSERT_TRUE(summary.HasMember("level_changes"));
    const auto levels = summary["level_changes"].GetArray();
    ASSERT_EQ(levels.Size(), 2);
    ASSERT_TRUE(levels[0][1].IsNumber());
    ASSERT_TRUE(levels[1][1].IsNumber());
    EXPECT_FLOAT_EQ(levels[0][1].GetFloat(), 0.0f);
    EXPECT_FLOAT_EQ(levels[1][1].GetFloat(), expected_level);
  }
}
/****************************************************************************************/

class TestLevels : public ::testing::Test {
protected:
  static gurka::map map;
  static std::string ascii_map;
  static gurka::nodelayout layout;

  static void SetUpTestSuite() {
    constexpr double gridsize_metres = 100;
    ascii_map = R"(
    A-z-B-y-C-x-D-w-E-v-F-u-G-t-H-s-I-r-J
    )";

    const gurka::ways ways = {
        {"AB",
         {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}, {"level:ref", "Parking"}}},
        {"BC", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0"}, {"level:ref", "Lobby"}}},
        {"CD",
         {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "2"}, {"level:ref", "2nd Floor"}}},
        {"DE", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "100"}}},
        {"EF", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "12;14"}}},
        {"FG", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "-1;0"}}},
        {"GH", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "85.5;12"}}},
        {"HI", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "-2;-1;0-3"}}},
        {"IJ", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0-2.5"}}},
    };
    layout = gurka::detail::map_to_coordinates(ascii_map, gridsize_metres);
    map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_levels");
  }
};

gurka::map TestLevels::map = {};
std::string TestLevels::ascii_map = {};
gurka::nodelayout TestLevels::layout = {};

TEST_F(TestLevels, EdgeInfoIncludes) {
  baldr::GraphReader graphreader(map.config.get_child("mjolnir"));

  std::vector<std::pair<std::array<std::string, 2>, std::vector<float>>> values = {
      {{"A", "B"}, {1}},
      {{"B", "C"}, {0}},
      {{"C", "D"}, {2}},
      {{"D", "E"}, {100}},
      {{"E", "F"}, {12, 14}},
      {{"F", "G"}, {-1, 0}},
      {{"G", "H"}, {85.5, 12}},
      {{"H", "I"}, {-2, -1, 0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75, 2, 2.25, 2.5, 2.75, 3}},
      {{"I", "J"}, {0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75, 2, 2.25, 2.5}},
  };

  for (const auto& [way, levels] : values) {

    auto edgeId = std::get<0>(gurka::findEdgeByNodes(graphreader, layout, way[0], way[1]));
    for (float i = -2.0f; i <= 100.0f; i = i + 0.25f) {
      bool expected_includes_level = std::find(levels.begin(), levels.end(), i) != levels.end();
      bool includes = graphreader.edgeinfo(edgeId).includes_level(i);
      EXPECT_EQ(includes, expected_includes_level) << "Failing level " << i << "\n";
    }
  }
}

TEST_F(TestLevels, EdgeInfoJson) {
  auto graphreader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  std::string json;
  std::vector<std::string> locs = {
      "z", // AB
      "y", // BC
      "x", // CD
      "w", // DE
      "v", // EF
      "u", // FG
      "t", // GH
      "s", // HI
      "r", // IJ
  };
  [[maybe_unused]] auto result =
      gurka::do_action(valhalla::Options::locate, map, locs, "pedestrian", {}, graphreader, &json);

  std::unordered_map<std::string, std::vector<range_t>> expected_levels_map = {
      {"z", {{1.f}}},
      {"y", {{0.f}}},
      {"x", {{2.f}}},
      {"w", {{100.f}}},
      {"v", {{12.f}, {14.f}}},
      {"u", {{-1.f}, {0.f}}},
      {"t", {{12.0f}, {85.5f}}},
      {"s", {{-2.f}, {-1.f}, {0.f, 3.f}}},
      {"r", {{0.f, 2.5f}}},
  };
  rapidjson::Document response;
  response.Parse(json);

  if (response.HasParseError())
    throw std::runtime_error("bad json response");

  ASSERT_EQ(response.GetArray().Size(), 9);

  for (size_t i = 0; i < locs.size(); ++i) {
    const auto& name = locs[i];
    auto edges = rapidjson::Pointer("/" + std::to_string(i) + "/edges").Get(response)->GetArray();
    ASSERT_EQ(edges.Size(), 2);
    auto expected_levels = expected_levels_map[name];
    for (size_t edge_ix = 0; edge_ix < 2; ++edge_ix) {
      auto actual_levels = rapidjson::Pointer("/" + std::to_string(i) + "/edges/" +
                                              std::to_string(edge_ix) + "/edge_info/levels")
                               .Get(response)
                               ->GetArray();
      ASSERT_EQ(actual_levels.Size(), expected_levels.size());
      for (size_t j = 0; j < expected_levels.size(); ++j) {
        auto expected_level = expected_levels[j];
        auto ptr = rapidjson::Pointer("/" + std::to_string(i) + "/edges/" + std::to_string(edge_ix) +
                                      "/edge_info/levels/" + std::to_string(j))
                       .Get(response);
        if (expected_level.start == expected_level.end) {
          EXPECT_EQ(expected_level.start, ptr->GetFloat());
          continue;
        }
        auto actual_level = ptr->GetArray();
        ASSERT_EQ(actual_level.Size(), 2);
        for (size_t k = 0; k < 2; ++k) {
          auto expected_level_value = k == 0 ? expected_level.start : expected_level.end;
          auto actual_level_value =
              rapidjson::Pointer("/" + std::to_string(i) + "/edges/" + std::to_string(edge_ix) +
                                 "/edge_info/levels/" + std::to_string(j) + "/" + std::to_string(k))
                  .Get(response)
                  ->GetFloat();
          EXPECT_EQ(actual_level_value, expected_level_value);
        }
      }
    }
  }
}

TEST(StandAlone, GenericLevelChange) {
  //
  constexpr double gridsize_metres = 1;

  const std::string ascii_map = R"(
      A---B---C---D
    )";

  const gurka::ways ways = {
      {"AB", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0"}}},
      {"BC", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0;1"}}},
      {"CD", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "1"}}},
  };

  // const gurka::nodes nodes = {
  //     {"B", {{"highway", "elevator"}, {"indoor", "yes"}}},
  // };

  const auto layout =
      gurka::detail::map_to_coordinates(ascii_map, gridsize_metres, {5.1079374, 52.0887174});
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_access_psv_way", build_config);

  auto result = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, "pedestrian",
                                 {
                                     {"/locations/0/node_snap_tolerance", "0"},
                                     {"/locations/1/node_snap_tolerance", "0"},
                                     {"/locations/0/radius", "1"},
                                     {"/locations/1/radius", "1"},
                                 });
  gurka::assert::raw::expect_path(result, {"AB", "BC", "CD"});

  // Verify maneuver types
  gurka::assert::raw::expect_maneuvers(result, {DirectionsLeg_Maneuver_Type_kStart,
                                                DirectionsLeg_Maneuver_Type_kLevelChange,
                                                DirectionsLeg_Maneuver_Type_kContinue,
                                                DirectionsLeg_Maneuver_Type_kDestination});

  // Verify single maneuver prior to elevator
  // int maneuver_index = 0;
  gurka::assert::raw::expect_instructions_at_maneuver_index(result, 1, "Continue to Level 1.", "", "",
                                                            "", "");
}

TEST(StandAlone, ElevatorNodeReverseSearchAcrossTiles) {
  constexpr double gridsize_metres = 100;

  // C and D lie west of the prime meridian, A, B and E east of it, so the tile boundary cuts the
  // corridor CA in half: the elevator node A and its neighbour C end up in different tiles.
  const std::string ascii_map = R"(
      C---A---B
      |       |
      |       |
      |       |
      |       |
      D-------E
    )";

  const gurka::ways ways = {
      {"AB", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "3"}}},
      {"CA", {{"highway", "corridor"}, {"indoor", "yes"}, {"level", "0"}}},
      {"CD", {{"highway", "corridor"}, {"indoor", "yes"}}},
      {"DE", {{"highway", "corridor"}, {"indoor", "yes"}}},
      {"EB", {{"highway", "corridor"}, {"indoor", "yes"}}},
  };

  const gurka::nodes nodes = {
      {"A", {{"highway", "elevator"}, {"indoor", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize_metres, {-.001, .01});
  auto map =
      gurka::buildtiles(layout, ways, nodes, {}, "test/data/gurka_elevator_cross_tile", build_config);

  // both directions of CA, one per tile
  baldr::GraphReader reader(map.config.get_child("mjolnir"));
  ASSERT_NE(std::get<0>(gurka::findEdge(reader, layout, "CA", "A")).tileid(),
            std::get<0>(gurka::findEdge(reader, layout, "CA", "C")).tileid());
  ASSERT_EQ(reader.nodeinfo(gurka::findNode(reader, layout, "A"))->type(),
            baldr::NodeType::kElevator);

  // arrive_by walks the search backwards from C: over the elevator node A it needs the levels of
  // CA, which the tile of A does not hold. The penalty then pushes the route around via D and E.
  auto result = gurka::do_action(valhalla::Options::route, map, {"B", "C"}, "pedestrian",
                                 {{"/date_time/type", "2"},
                                  {"/date_time/value", "2024-01-01T10:00"},
                                  {"/costing_options/pedestrian/elevator_penalty", "400"}});
  gurka::assert::raw::expect_path(result, {"EB", "DE", "CD"});
}
