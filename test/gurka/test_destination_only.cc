#include "gurka.h"
#include "valhalla/worker.h"

#include <gtest/gtest.h>

using namespace valhalla;

TEST(Standalone, DestinationOnly) {
  const std::string ascii_map = R"(
   S--A----B----C----D----E
           |         |    |
           |         |    |
           Ix---H----G----F
  )";

  const gurka::ways ways = {
      {"SA", {{"highway", "residential"}}},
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
  auto map =
      gurka::buildtiles(layout, ways, {}, {}, VALHALLA_BUILD_DIR "test/data/gurka_destination");

  // uses bidirectional A*; x snaps to HI, so BI is disallowed and the detour is taken
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "auto");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }

  // uses bidirectional A*; I node snaps, so BI is allowed and the short route is taken
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "auto");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BI"});
  }

  // uses unidirectional A*, destination only is simply penalized, so S->x and S->I give the same
  // route
  const std::unordered_map<std::string, std::string> date_time = {{"/date_time/type", "0"}};
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "auto", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "auto", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }

  // the default select_optimal uses CostMatrix for auto; x takes the detour, I the short route
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"x"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 4000);
  }
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"I"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 1100);
  }

  // force timedistancematrix; it is unidirectional and hence only penalizes destination only edges,
  // so the detour is taken for x and I
  auto td_map = map;
  td_map.config.put("thor.source_to_target_algorithm", "timedistancematrix");
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"x"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 3999); // x is rounded down
  }
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"I"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 4100);
  }
}

TEST(Standalone, DestinationOnlyBicycle) {
  const std::string ascii_map = R"(
   S--A----B----C----D----E
           |    |         |
           |    |         |
           Ix---H----G----F
  )";

  const gurka::ways ways = {
      {"SA", {{"highway", "residential"}}},
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
      {"CD", {{"highway", "residential"}}},
      {"DE", {{"highway", "residential"}}},
      {"EF", {{"highway", "residential"}}},
      {"FG", {{"highway", "residential"}}},
      {"GH", {{"highway", "residential"}}},
      {"HI", {{"highway", "residential"}}},
      {"CH", {{"highway", "residential"}}},
      {"BI", {{"highway", "residential"}, {"access", "private"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {},
                               VALHALLA_BUILD_DIR "test/data/gurka_destination_bicycle");

  // uses bidirectional A*; bicycle doesn't enforce destination only, so BI is penalized and the
  // detour via CH is taken
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "bicycle");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "bicycle");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }

  // uses unidirectional A*, same as bidirectional
  const std::unordered_map<std::string, std::string> date_time = {{"/date_time/type", "0"}};
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "bicycle", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "bicycle", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
}

TEST(Standalone, DestinationOnlyPedestrian) {
  const std::string ascii_map = R"(
   S--A----B-C
           | |
           | |
           IxH
  )";

  const gurka::ways ways = {
      {"SA", {{"highway", "residential"}}},
      {"AB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}},
      {"CH", {{"highway", "residential"}}},
      {"HI", {{"highway", "residential"}}},
      {"BI", {{"highway", "residential"}, {"access", "private"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {},
                               VALHALLA_BUILD_DIR "test/data/gurka_destination_pedestrian");

  // uses bidirectional A*; pedestrian doesn't enforce destination only, so BI is penalized and the
  // detour via CH is taken
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "pedestrian");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "pedestrian");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }

  // uses unidirectional A*, same as bidirectional
  const std::unordered_map<std::string, std::string> date_time = {{"/date_time/type", "0"}};
  {
    auto result =
        gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "pedestrian", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
  {
    auto result =
        gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "pedestrian", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CH", "HI"});
  }
}

TEST(Standalone, DestinationOnlyHGV) {
  const std::string ascii_map = R"(
   S--A----B----C----D----E
           |         |    |
           |         |    |
           Ix---H----G----F
  )";

  const gurka::ways ways = {
      {"SA", {{"highway", "unclassified"}}},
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
  auto map =
      gurka::buildtiles(layout, ways, {}, {}, VALHALLA_BUILD_DIR "test/data/gurka_destination_hgv");

  // uses bidirectional A*; x snaps to HI, so BI is disallowed and the detour is taken (via DG for
  // the car)
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "truck");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "auto");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DG", "GH", "HI"});
  }

  // uses bidirectional A*; I node snaps, so BI is allowed and the short route is taken
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "truck");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "auto");
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BI"});
  }

  // uses unidirectional A*, destination only is simply penalized, so S->x and S->I give the same
  // route
  const std::unordered_map<std::string, std::string> date_time = {{"/date_time/type", "0"}};
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "truck", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, "auto", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DG", "GH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "truck", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DE", "EF", "FG", "GH", "HI"});
  }
  {
    auto result = gurka::do_action(valhalla::Options::route, map, {"S", "I"}, "auto", date_time);
    EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*");
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CD", "DG", "GH", "HI"});
  }

  // the default select_optimal uses CostMatrix; x takes the detour, I the short route
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"x"}, "truck");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 4000);
  }
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"x"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 3000);
  }
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"I"}, "truck");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 1100);
  }
  {
    auto result = gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"I"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix);
    EXPECT_EQ(result.matrix().distances(0), 1100);
  }

  // force timedistancematrix; it is unidirectional and hence only penalizes destination only edges,
  // so the detour is taken for x and I
  auto td_map = map;
  td_map.config.put("thor.source_to_target_algorithm", "timedistancematrix");
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"x"}, "truck");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 3999); // x is rounded down
  }
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"x"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 2999); // x is rounded down
  }
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"I"}, "truck");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 4100);
  }
  {
    auto result =
        gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"I"}, "auto");
    EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix);
    EXPECT_EQ(result.matrix().distances(0), 3100);
  }
}

TEST(Standalone, DestinationOnlyServiceUsesHGV) {
  const std::string ascii_map = R"(
   S--A----B--------------------C
           |                    |
           Dx-------------------E
  )";

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);

  auto build_map = [&](const std::string& service) {
    gurka::ways ways = {
        {"SA", {{"highway", "unclassified"}}}, {"AB", {{"highway", "unclassified"}}},
        {"BC", {{"highway", "unclassified"}}}, {"CE", {{"highway", "unclassified"}}},
        {"ED", {{"highway", "unclassified"}}}, {"BD", {{"highway", "service"}}},
    };
    if (!service.empty())
      ways["BD"]["service"] = service;
    return gurka::buildtiles(layout, ways, {}, {},
                             VALHALLA_BUILD_DIR "test/data/gurka_destination_only_service_hgv_" +
                                 service);
  };

  // a plain service road is a fine shortcut for both
  auto plain_map = build_map("");
  for (const auto& costing : {"auto", "truck"}) {
    auto result = gurka::do_action(valhalla::Options::route, plain_map, {"S", "x"}, costing);
    gurka::assert::raw::expect_path(result, {"SA", "AB", "BD", "ED"}, costing);
  }

  // service=driveway, parking_aisle and drive-through are destination only without any access
  // tag, which has to apply to trucks just as it does to cars
  const std::unordered_map<std::string, std::string> date_time = {{"/date_time/type", "0"}};
  for (const std::string service : {"driveway", "parking_aisle", "drive-through"}) {
    auto map = build_map(service);

    baldr::GraphReader reader(map.config.get_child("mjolnir"));
    for (const auto& end_node : {"B", "D"}) {
      const auto* edge = std::get<1>(gurka::findEdge(reader, layout, "BD", end_node));
      EXPECT_TRUE(edge->destonly()) << service;
      EXPECT_TRUE(edge->destonly_hgv()) << service;
    }

    auto td_map = map;
    td_map.config.put("thor.source_to_target_algorithm", "timedistancematrix");

    for (const std::string costing : {"auto", "truck"}) {
      const std::string msg = service + " " + costing;

      // uses bidirectional A*; x snaps to ED, so BD is disallowed and the detour is taken
      {
        auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, costing);
        EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*") << msg;
        gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CE", "ED"}, msg);
      }

      // uses bidirectional A*; D node snaps, so BD is allowed and the short route is taken
      {
        auto result = gurka::do_action(valhalla::Options::route, map, {"S", "D"}, costing);
        EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "bidirectional_a*") << msg;
        gurka::assert::raw::expect_path(result, {"SA", "AB", "BD"}, msg);
      }

      // uses unidirectional A*, destination only is simply penalized, so S->x and S->D give the
      // same route
      {
        auto result = gurka::do_action(valhalla::Options::route, map, {"S", "x"}, costing, date_time);
        EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*") << msg;
        gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CE", "ED"}, msg);
      }
      {
        auto result = gurka::do_action(valhalla::Options::route, map, {"S", "D"}, costing, date_time);
        EXPECT_EQ(result.trip().routes(0).legs(0).algorithms(0), "time_dependent_forward_a*") << msg;
        gurka::assert::raw::expect_path(result, {"SA", "AB", "BC", "CE", "ED"}, msg);
      }

      // the default select_optimal uses CostMatrix; x takes the detour, D the short route
      {
        auto result =
            gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"x"}, costing);
        EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix) << msg;
        EXPECT_EQ(result.matrix().distances(0), 5100) << msg;
      }
      {
        auto result =
            gurka::do_action(valhalla::Options::sources_to_targets, map, {"S"}, {"D"}, costing);
        EXPECT_EQ(result.matrix().algorithm(), Matrix::CostMatrix) << msg;
        EXPECT_EQ(result.matrix().distances(0), 1000) << msg;
      }

      // force timedistancematrix; it is unidirectional and hence only penalizes destination only
      // edges, so the detour is taken for x and D
      {
        auto result =
            gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"x"}, costing);
        EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix) << msg;
        EXPECT_EQ(result.matrix().distances(0), 5099) << msg; // x is rounded down
      }
      {
        auto result =
            gurka::do_action(valhalla::Options::sources_to_targets, td_map, {"S"}, {"D"}, costing);
        EXPECT_EQ(result.matrix().algorithm(), Matrix::TimeDistanceMatrix) << msg;
        EXPECT_EQ(result.matrix().distances(0), 5200) << msg;
      }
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
                            VALHALLA_BUILD_DIR
                            "test/data/gurka_destination_only_driveways_mid_no_alternatives_1",
                            {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            VALHALLA_BUILD_DIR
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
                            VALHALLA_BUILD_DIR
                            "test/data/gurka_destination_only_driveways_mid_with_alternatives_1",
                            {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BI", "IF", "FD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map =
          gurka::buildtiles(layout, ways, {}, {},
                            VALHALLA_BUILD_DIR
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
                                         VALHALLA_BUILD_DIR
                                         "test/data/gurka_destination_only_driveways_begin_end_1",
                                         {{"mjolnir.include_driveways", "true"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE"});
    }
    // Building tiles with the option mjolnir.include_driveways setting to false.
    {
      const auto map = gurka::buildtiles(layout, ways, {}, {},
                                         VALHALLA_BUILD_DIR
                                         "test/data/gurka_destination_only_driveways_begin_end_2",
                                         {{"mjolnir.include_driveways", "false"}});
      const auto result = gurka::do_action(valhalla::Options::route, map, {"A", "E"}, "auto");
      gurka::assert::raw::expect_path(result, {"BC", "CD"});
    }
  }
}
