#include "baldr/rapidjson_utils.h"
#include "gurka.h"
#include "test.h"
#include "valhalla/worker.h"

#include <gtest/gtest.h>

using namespace valhalla;

TEST(Standalone, DestinationOnly) {
  const std::string ascii_map = R"(
      A----B----C----D----E
           |         |    |
           |         |    |
           I----H----G----F
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
      {"CD", {{"highway", "residential"}}},
      {"DE", {{"highway", "residential"}}},
      {"EF", {{"highway", "residential"}}},
      {"FG", {{"highway", "residential"}}},
      {"GH", {{"highway", "residential"}}},
      {"HI", {{"highway", "residential"}}},
      {"DG", {{"highway", "residential"}, {"motor_vehicle", "destination"}}},
      {"BI", {{"highway", "residential"}, {"access", "private"}}},

  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_destination");

  auto result = gurka::do_action(valhalla::Options::route, map, {"A", "I"}, "auto");
  gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
}

TEST(Standalone, DestinationOnlyHGV) {
  const std::string ascii_map = R"(
      A----B----C----D----E
           |         |    |
           |         |    |
           I----H----G----F
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "unclassified"}}},
      {"BC", {{"highway", "unclassified"}}},
      {"CD", {{"highway", "unclassified"}}},
      {"DE", {{"highway", "unclassified"}}},
      {"EF", {{"highway", "unclassified"}}},
      {"FG", {{"highway", "unclassified"}}},
      {"GH", {{"highway", "unclassified"}}},
      {"HI", {{"highway", "unclassified"}}},
      {"DG", {{"highway", "unclassified"}, {"hgv", "destination"}}},
      {"BI", {{"highway", "unclassified"}, {"access", "private"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_destination_hgv");

  // hgv route
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"A", "I"}, "truck");
    gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }
  // hgv matrix
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"A"}, {"I"}, "truck");
    EXPECT_EQ(result.matrix().distances(0), 3800);
  }

  // car route - doesn't take the hgv=destination road
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"A", "I"}, "auto");
    gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DG", "GH", "HI"});
  }
  // car matrix - doesn't take the hgv=destination road
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"A"}, {"I"}, "auto");
    EXPECT_EQ(result.matrix().distances(0), 2800);
  }
}

TEST(Standalone, DestinationOnlyServiceUsesHGV) {
  const std::string ascii_map = R"(
      A----B--------------------C
           |                    |
           D--------------------E
  )";

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);

  auto build_map = [&](const std::string& service) {
    gurka::ways ways = {
        {"AB", {{"highway", "unclassified"}}}, {"BC", {{"highway", "unclassified"}}},
        {"CE", {{"highway", "unclassified"}}}, {"ED", {{"highway", "unclassified"}}},
        {"BD", {{"highway", "service"}}},
    };
    if (!service.empty())
      ways["BD"]["service"] = service;
    return gurka::buildtiles(layout, ways, {}, {},
                             "test/data/gurka_destination_only_service_hgv_" + service);
  };

  // a plain service road is a fine shortcut for both
  auto plain_map = build_map("");
  for (const auto& costing : {"auto", "truck"}) {
    auto result = gurka::do_action(valhalla::Options::route, plain_map, {"A", "D"}, costing);
    gurka::assert::raw::expect_path(result, {"AB", "BD"}, costing);
  }

  // service=driveway, parking_aisle and drive-through are destination only without any access
  // tag, which has to apply to trucks just as it does to cars
  for (const std::string service : {"driveway", "parking_aisle", "drive-through"}) {
    auto map = build_map(service);

    baldr::GraphReader reader(map.config.get_child("mjolnir"));
    for (const auto& end_node : {"B", "D"}) {
      const auto* edge = std::get<1>(gurka::findEdge(reader, layout, "BD", end_node));
      EXPECT_TRUE(edge->destonly()) << service;
      EXPECT_TRUE(edge->destonly_hgv()) << service;
    }

    for (const std::string costing : {"auto", "truck"}) {
      auto result = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, costing);
      gurka::assert::raw::expect_path(result, {"AB", "BC", "CE", "ED"}, service + " " + costing);

      result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"A"}, {"D"}, costing);
      EXPECT_EQ(result.matrix().distances(0), 4900) << service << " " << costing;
    }
  }
}

TEST(Standalone, DestinationOnlyDrivewaysMidNoAlternatives) {
  const std::string ascii_map = R"(
      A----B----C----D----E
  )";

  for (const auto& dest_tag :
       std::map<std::string, std::string>{{"access", "private"}, {"motor_vehicle", "destination"}}) {
    const gurka::ways ways = {
        {"AB", {{"highway", "service"}}},
        {"BC", {{"highway", "service"}}},
        {"CD", {{"highway", "service"}, {"service", "driveway"}, dest_tag}},
        {"DE", {{"highway", "service"}}},

    };
    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    // Building tiles with the option mjolnir.include_driveways setting to true.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            "test/data/gurka_destination_only_driveways_mid_no_alternatives_1",
                            {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            "test/data/gurka_destination_only_driveways_mid_no_alternatives_2",
                            {{"mjolnir.include_driveways", "false"}});
      EXPECT_THROW(gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto"),
                   valhalla_exception_t);
    }
  }
}

TEST(Standalone, DestinationOnlyDrivewaysMidWithAlternatives) {
  const std::string ascii_map = R"(
      A----B----C----D----E
           |         |
           |         |
           I---------F
  )";

  for (const auto& dest_tag :
       std::map<std::string, std::string>{{"access", "private"}, {"motor_vehicle", "destination"}}) {
    const gurka::ways ways = {
        {"AB", {{"highway", "service"}}},
        {"BC", {{"highway", "service"}}},
        {"CD", {{"highway", "service"}, {"service", "driveway"}, dest_tag}},
        {"DE", {{"highway", "service"}}},
        {"BI", {{"highway", "service"}}},
        {"IF", {{"highway", "service"}}},
        {"FD", {{"highway", "service"}}},
    };
    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    // Building tiles with the option mjolnir.include_driveways setting to true.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            "test/data/gurka_destination_only_driveways_mid_with_alternatives_1",
                            {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BI", "IF", "FD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            "test/data/gurka_destination_only_driveways_mid_with_alternatives_2",
                            {{"mjolnir.include_driveways", "false"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BI", "IF", "FD", "DE"});
    }
  }
}

TEST(Standalone, DestinationOnlyDrivewaysBeginEnd) {
  const std::string ascii_map = R"(
      A----B----C----D----E
  )";

  for (const auto& dest_tag :
       std::map<std::string, std::string>{{"access", "private"}, {"motor_vehicle", "destination"}}) {
    const gurka::ways ways = {
        {"AB", {{"highway", "service"}, {"service", "driveway"}, dest_tag}},
        {"BC", {{"highway", "service"}}},
        {"CD", {{"highway", "service"}}},
        {"DE", {{"highway", "service"}, {"service", "driveway"}, dest_tag}},

    };
    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    // Building tiles with the option mjolnir.include_driveways setting to true.
    {
      const auto map = gurka::buildtiles(layout, ways, {}, {},
                                         "test/data/gurka_destination_only_driveways_begin_end_1",
                                         {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map = gurka::buildtiles(layout, ways, {}, {},
                                         "test/data/gurka_destination_only_driveways_begin_end_2",
                                         {{"mjolnir.include_driveways", "false"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"BC", "CD"});
    }
  }
}

struct DirectionalFlags {
  bool destonly_fwd;
  bool destonly_bwd;
  bool destonly_hgv_fwd;
  bool destonly_hgv_bwd;
};

class DirectionalDestinationOnly : public ::testing::Test {
protected:
  static gurka::map map;
  static gurka::nodelayout layout;
  // way name -> expected flags along / against the way's drawing direction
  static const std::unordered_map<std::string, DirectionalFlags> expected;

  static void SetUpTestSuite() {
    const std::string ascii_map = R"(
      A-1-B-2-C-3-D-4-E-5-F-6-G
    )";

    const gurka::ways ways = {
        {"AB", {{"highway", "residential"}, {"hgv:forward", "destination"}}},
        {"BC", {{"highway", "residential"}, {"hgv:backward", "delivery"}}},
        {"CD", {{"highway", "residential"}, {"motor_vehicle:forward", "destination"}}},
        {"DE", {{"highway", "residential"}, {"motorcar:backward", "private"}}},
        {"EF", {{"highway", "residential"}, {"hgv", "destination"}}},
        {"FG", {{"highway", "residential"}}},
    };
    layout = gurka::detail::map_to_coordinates(ascii_map, 50, {2.315260, 48.869168});
    map = gurka::buildtiles(layout, ways, {}, {},
                            VALHALLA_BUILD_DIR "test/data/gurka_destination_only_directional");
  }
};

gurka::map DirectionalDestinationOnly::map = {};
gurka::nodelayout DirectionalDestinationOnly::layout = {};
const std::unordered_map<std::string, DirectionalFlags> DirectionalDestinationOnly::expected = {
    {"AB", {false, false, true, false}}, {"BC", {false, false, false, true}},
    {"CD", {true, false, true, false}},  {"DE", {false, true, false, true}},
    {"EF", {false, false, true, true}},  {"FG", {false, false, false, false}},
};

TEST_F(DirectionalDestinationOnly, DirectedEdgeFlags) {
  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  for (const auto& [way, flags] : expected) {
    const std::string from(1, way[0]), to(1, way[1]);
    const auto fwd = std::get<1>(gurka::findEdgeByNodes(*reader, layout, from, to));
    const auto bwd = std::get<1>(gurka::findEdgeByNodes(*reader, layout, to, from));
    EXPECT_EQ(fwd->destonly(), flags.destonly_fwd) << way;
    EXPECT_EQ(bwd->destonly(), flags.destonly_bwd) << way;
    EXPECT_EQ(fwd->destonly_hgv(), flags.destonly_hgv_fwd) << way;
    EXPECT_EQ(bwd->destonly_hgv(), flags.destonly_hgv_bwd) << way;
  }
}

TEST_F(DirectionalDestinationOnly, Locate) {
  const std::unordered_map<std::string, std::string> midpoints = {
      {"AB", "1"}, {"BC", "2"}, {"CD", "3"}, {"DE", "4"}, {"EF", "5"}, {"FG", "6"},
  };
  std::vector<std::string> ways, locs;
  for (const auto& [way, flags] : expected) {
    ways.push_back(way);
    locs.push_back(midpoints.at(way));
  }
  std::string json;
  gurka::do_action(Options::locate, map, locs, "auto", {}, nullptr, &json);

  rapidjson::Document response;
  response.Parse(json);
  ASSERT_FALSE(response.HasParseError());
  ASSERT_EQ(response.GetArray().Size(), locs.size());

  for (size_t i = 0; i < ways.size(); ++i) {
    const auto& way = ways[i];
    const auto& flags = expected.at(way);
    const auto& edges = response[static_cast<rapidjson::SizeType>(i)]["edges"].GetArray();
    ASSERT_EQ(edges.Size(), 2) << way;
    for (const auto& edge : edges) {
      const bool forward = edge["edge"]["forward"].GetBool();
      EXPECT_EQ(edge["edge"]["destination_only"].GetBool(),
                forward ? flags.destonly_fwd : flags.destonly_bwd)
          << way;
      EXPECT_EQ(edge["edge"]["destination_only_hgv"].GetBool(),
                forward ? flags.destonly_hgv_fwd : flags.destonly_hgv_bwd)
          << way;
    }
  }
}

TEST(Standalone, CyclewayMotorVehicleDestinationSymmetric) {
  // Reproduces issue #6259: a cycleway with motor_vehicle=destination (along with a bollard,
  // tunnel=building_passage, and sett/paving_stones surfaces) should not penalize bicycle or
  // pedestrian routing with destination_only_penalty_, which previously caused A->B to detour
  // while B->A took the direct path.
  const std::string ascii_map = R"(
      A----C----D----E----B----X
      |                   |
      F-------------------G
  )";

  const gurka::ways ways = {
      {"AC",
       {{"highway", "cycleway"},
        {"bicycle", "designated"},
        {"foot", "designated"},
        {"surface", "asphalt"}}},
      {"CD",
       {{"highway", "cycleway"},
        {"bicycle", "yes"},
        {"foot", "yes"},
        {"surface", "sett"},
        {"smoothness", "bad"}}},
      {"DE",
       {{"highway", "cycleway"},
        {"bicycle", "yes"},
        {"foot", "yes"},
        {"tunnel", "building_passage"},
        {"surface", "paving_stones"},
        {"smoothness", "bad"}}},
      {"EB",
       {{"highway", "cycleway"},
        {"bicycle", "yes"},
        {"foot", "yes"},
        {"motor_vehicle", "destination"},
        {"surface", "asphalt"}}},
      {"BX",
       {{"highway", "cycleway"},
        {"bicycle", "designated"},
        {"foot", "designated"},
        {"surface", "asphalt"}}},
      {"AF", {{"highway", "cycleway"}, {"surface", "asphalt"}}},
      {"FG", {{"highway", "cycleway"}, {"surface", "asphalt"}}},
      {"GB", {{"highway", "cycleway"}, {"surface", "asphalt"}}},
  };

  const gurka::nodes nodes = {
      {"C", {{"barrier", "bollard"}, {"bicycle", "yes"}, {"foot", "yes"}, {"motor_vehicle", "no"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 50);
  auto map = gurka::buildtiles(layout, ways, nodes, {},
                               VALHALLA_BUILD_DIR "test/data/gurka_cycleway_motor_vehicle_dest");

  for (const std::string costing : {"bicycle", "pedestrian"}) {
    // Direct A -> B and B -> A must both use the direct path symmetrically
    auto fwd = gurka::do_action(valhalla::Options::route, map, {"A", "B"}, costing);
    gurka::assert::raw::expect_path(fwd, {"AC", "CD", "DE", "EB"}, costing + " A->B");

    auto rev = gurka::do_action(valhalla::Options::route, map, {"B", "A"}, costing);
    gurka::assert::raw::expect_path(rev, {"EB", "DE", "CD", "AC"}, costing + " B->A");

    // Through-routing past B must also use the direct path
    auto thru_fwd = gurka::do_action(valhalla::Options::route, map, {"A", "X"}, costing);
    gurka::assert::raw::expect_path(thru_fwd, {"AC", "CD", "DE", "EB", "BX"}, costing + " A->X");

    auto thru_rev = gurka::do_action(valhalla::Options::route, map, {"X", "A"}, costing);
    gurka::assert::raw::expect_path(thru_rev, {"BX", "EB", "DE", "CD", "AC"}, costing + " X->A");
  }
}

TEST(Standalone, CyclewayAccessPrivateStillPenalized) {
  // Unlike motor_vehicle=destination, access=private or access=destination on a cycleway
  // restricts all modes and must still apply destination_only_penalty_ for bicycle/pedestrian.
  const std::string ascii_map = R"(
      A----B----C----D
      |              |
      E--------------F
  )";

  for (const std::string access_val : {"private", "destination"}) {
    const gurka::ways ways = {
        {"AB", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"BC",
         {{"highway", "cycleway"}, {"access", access_val}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"CD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"AE", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"EF", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"FD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
    };

    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 50);
    auto map = gurka::buildtiles(layout, ways, {}, {},
                                 VALHALLA_BUILD_DIR "test/data/gurka_cycleway_access_" + access_val);

    for (const std::string costing : {"bicycle", "pedestrian"}) {
      auto result = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, costing);
      gurka::assert::raw::expect_path(result, {"AE", "EF", "FD"}, costing + " " + access_val);
    }
  }
}

TEST(Standalone, CyclewayOverlappingAndDirectionalTags) {
  const std::string ascii_map = R"(
      A----B----C----D
      |              |
      E--------------F
  )";
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 50);

  // motor_vehicle=private on cycleway: bicycle and pedestrian still take direct route;
  // auto avoids through-traffic on BC.
  {
    const gurka::ways ways = {
        {"AB",
         {{"highway", "cycleway"},
          {"foot", "yes"},
          {"motor_vehicle", "yes"},
          {"surface", "asphalt"}}},
        {"BC",
         {{"highway", "cycleway"},
          {"foot", "yes"},
          {"motor_vehicle", "private"},
          {"surface", "asphalt"}}},
        {"CD",
         {{"highway", "cycleway"},
          {"foot", "yes"},
          {"motor_vehicle", "yes"},
          {"surface", "asphalt"}}},
        {"AE", {{"highway", "residential"}, {"surface", "asphalt"}}},
        {"EF", {{"highway", "residential"}, {"surface", "asphalt"}}},
        {"FD", {{"highway", "residential"}, {"surface", "asphalt"}}},
    };
    auto map = gurka::buildtiles(layout, ways, {}, {},
                                 VALHALLA_BUILD_DIR "test/data/gurka_cycleway_mv_private");

    for (const std::string costing : {"bicycle", "pedestrian"}) {
      auto fwd = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, costing);
      gurka::assert::raw::expect_path(fwd, {"AB", "BC", "CD"}, costing + " mv=private fwd");
      auto rev = gurka::do_action(valhalla::Options::route, map, {"D", "A"}, costing);
      gurka::assert::raw::expect_path(rev, {"CD", "BC", "AB"}, costing + " mv=private rev");
    }
    auto car = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, "auto");
    gurka::assert::raw::expect_path(car, {"AE", "EF", "FD"}, "auto mv=private");
  }

  // Directional motor_vehicle:forward=destination on cycleway: bicycle/pedestrian symmetric
  {
    const gurka::ways ways = {
        {"AB", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"BC",
         {{"highway", "cycleway"},
          {"foot", "yes"},
          {"motor_vehicle:forward", "destination"},
          {"surface", "asphalt"}}},
        {"CD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"AE", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"EF", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"FD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
    };
    auto map =
        gurka::buildtiles(layout, ways, {}, {}, VALHALLA_BUILD_DIR "test/data/gurka_cycleway_mv_dir");

    for (const std::string costing : {"bicycle", "pedestrian"}) {
      auto fwd = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, costing);
      gurka::assert::raw::expect_path(fwd, {"AB", "BC", "CD"}, costing + " mv:forward=dest");
      auto rev = gurka::do_action(valhalla::Options::route, map, {"D", "A"}, costing);
      gurka::assert::raw::expect_path(rev, {"CD", "BC", "AB"}, costing + " mv:backward rev");
    }
  }

  // bicycle=destination / foot=destination on cycleway: lua/graph.lua maps "destination" to
  // allowed access for bicycle/foot without setting destonly, so the direct route is used.
  {
    const gurka::ways ways = {
        {"AB", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"BC",
         {{"highway", "cycleway"},
          {"bicycle", "destination"},
          {"foot", "destination"},
          {"surface", "asphalt"}}},
        {"CD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"AE", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"EF", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
        {"FD", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
    };
    auto map = gurka::buildtiles(layout, ways, {}, {},
                                 VALHALLA_BUILD_DIR "test/data/gurka_cycleway_bike_dest");

    for (const std::string costing : {"bicycle", "pedestrian"}) {
      auto res = gurka::do_action(valhalla::Options::route, map, {"A", "D"}, costing);
      gurka::assert::raw::expect_path(res, {"AB", "BC", "CD"}, costing + " bike/foot=dest");
    }
  }
}

TEST(Standalone, CyclewayPrivateFollowedByMotorVehicleDestination) {
  // Ensures reverse-search transition costing does not suppress destination_only_penalty_
  // on an access=private edge when adjacent to a motor_vehicle=destination cycleway.
  const std::string ascii_map = R"(
      A----B----C----D----E
      |                   |
      F-------------------G
  )";
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 50);

  const gurka::ways ways = {
      {"AB", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
      {"BC",
       {{"highway", "cycleway"}, {"access", "private"}, {"foot", "yes"}, {"surface", "asphalt"}}},
      {"CD",
       {{"highway", "cycleway"},
        {"foot", "yes"},
        {"motor_vehicle", "destination"},
        {"surface", "asphalt"}}},
      {"DE", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
      {"AF", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
      {"FG", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
      {"GE", {{"highway", "cycleway"}, {"foot", "yes"}, {"surface", "asphalt"}}},
  };

  auto map = gurka::buildtiles(layout, ways, {}, {},
                               VALHALLA_BUILD_DIR "test/data/gurka_cycleway_private_then_mv_dest");

  for (const std::string costing : {"bicycle", "pedestrian"}) {
    auto fwd = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, costing);
    gurka::assert::raw::expect_path(fwd, {"AF", "FG", "GE"}, costing + " A->E");

    auto rev = gurka::do_action(valhalla::Options::route, map, {"E", "A"}, costing);
    gurka::assert::raw::expect_path(rev, {"GE", "FG", "AF"}, costing + " E->A");
  }
}
