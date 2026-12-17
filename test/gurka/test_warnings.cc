#include "gurka.h"
#include "proto_conversions.h"
#include "valhalla/worker.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>

using namespace valhalla;

// NOTE, lots of warnings are also tested in other tests where they make more sense

TEST(StandAlone, DeprecatedParams) {
  for (const std::string costing : {"auto_shorter", "hov", "auto_data_fix"}) {
    Api request;
    std::string request_str =
        R"({"best_paths": 2, "locations": [{"lat": 0.0, "lon": 0.0},{"lat": 1.0, "lon": 1.0}], "costing": ")" +
        costing + R"("})";
    ParseApi(request_str, Options::route, request);
    // 2 because of best_path
    EXPECT_EQ(request.info().warnings_size(), 2);
  }
}

TEST(StandAlone, ClampedParameters) {
  const auto value_to_clamp = std::to_string(std::numeric_limits<float>::max());

  // just test a few options, can't test them all..
  std::vector<std::string> options = {"maneuver_penalty", "alley_penalty",
                                      "destination_only_penalty"};
  for (const std::string& option : options) {
    Api request;
    std::string request_str =
        R"({"costing":"auto","locations":[{"lat":0,"lon":0},{"lat":1,"lon": 1}],"costing_options":{"auto":{")" +
        option + R"(":)" + value_to_clamp + R"(}}})";
    ParseApi(request_str, Options::route, request);
    EXPECT_EQ(request.info().warnings().size(), 1);
    EXPECT_EQ(request.info().warnings(0).code(), 500);
    EXPECT_THAT(request.info().warnings(0).description(), testing::HasSubstr(option));
  }
}

TEST(Standalone, BidirAstarFallback) {
  constexpr double gridsize = 1000;

  const std::string ascii_map = R"(
      A-----B-----C
    )";

  const gurka::ways ways = {{"AB", {{"highway", "residential"}}},
                            {"BC", {{"highway", "residential"}}}};

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize);
  const auto map =
      gurka::buildtiles(layout, ways, {}, {}, "test/data/warnings_bidir_fallback",
                        {{"service_limits.max_timedep_distance", "1000"},
                         {"mjolnir.timezone", VALHALLA_BUILD_DIR "test/data/tz.sqlite"}});

  // depart_at: falling back to bidir a* with time set
  {
    auto api = gurka::do_action(valhalla::Options::route, map, {"A", "C"}, "auto",
                                {{"/date_time/type", "1"}, {"/date_time/value", "2020-10-30T09:00"}});
    EXPECT_EQ(api.info().warnings().size(), 1);
    EXPECT_EQ(api.info().warnings(0).code(), 402);
    EXPECT_THAT(api.info().warnings(0).description(),
                testing::HasSubstr("max_timedep_distance for depart_at"));
  }

  // arrive_by: falling back to bidir a* with time ignored
  {
    auto api = gurka::do_action(valhalla::Options::route, map, {"A", "C"}, "auto",
                                {{"/date_time/type", "2"}, {"/date_time/value", "2020-10-30T09:00"}});
    EXPECT_EQ(api.info().warnings().size(), 1);
    EXPECT_EQ(api.info().warnings(0).code(), 214);
    EXPECT_THAT(api.info().warnings(0).description(),
                testing::HasSubstr("max_timedep_distance for arrive_by"));
  }
}

TEST(Standalone, HierarchyPruningDistance) {
  const std::string ascii_map = R"(
    A-B
      |
      C---D
  )";
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 50);
  const gurka::ways ways = {{"AB", {{"highway", "residential"}}},
                            {"BC", {{"highway", "residential"}}},
                            {"CD", {{"highway", "residential"}}}};
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/warnings_hierarchy_distance",
                               {{"service_limits.max_distance_disable_hierarchy_culling", "150"}});
  const std::unordered_map<std::string, std::string> options{
      {"/costing_options/auto/disable_hierarchy_pruning", "1"}};
  auto expect_limit = [](const Api& api, bool exceeded) {
    SCOPED_TRACE(Options_Action_Enum_Name(api.options().action()));
    EXPECT_EQ(api.options().costings().at(Costing::auto_).options().disable_hierarchy_pruning(),
              !exceeded);
    const auto& warnings = api.info().warnings();
    EXPECT_EQ(std::count_if(warnings.begin(), warnings.end(),
                            [](const auto& warning) { return warning.code() == 205; }),
              exceeded ? 1 : 0);
  };

  // Optional display locations can be farther apart than the trace being matched.
  const auto trace = gurka::detail::build_valhalla_request({"shape", "locations"},
                                                           {{layout.at("A"), layout.at("B")},
                                                            {layout.at("A"), layout.at("D")}},
                                                           "auto", options, "via");
  expect_limit(gurka::do_action(Options::trace_attributes, map, trace), false);

  // A-B-C is 200 m along the waypoints, but every pair is less than 150 m apart.
  for (const auto action :
       {Options::route, Options::centroid, Options::trace_route, Options::trace_attributes}) {
    expect_limit(gurka::do_action(action, map, {"A", "B"}, "auto", options), false);
    expect_limit(gurka::do_action(action, map, {"A", "B", "C"}, "auto", options), true);
  }

  expect_limit(gurka::do_action(Options::optimized_route, map, {"A", "B", "C"}, "auto", options),
               false);
  expect_limit(gurka::do_action(Options::optimized_route, map, {"A", "B", "D"}, "auto", options),
               true);
  for (const auto action : {Options::sources_to_targets, Options::expansion}) {
    auto matrix_options = options;
    if (action == Options::expansion) {
      matrix_options["/action"] = "sources_to_targets";
    }
    expect_limit(gurka::do_action(action, map, {"A"}, {"B", "C"}, "auto", matrix_options), false);
    expect_limit(gurka::do_action(action, map, {"A"}, {"B", "D"}, "auto", matrix_options), true);
  }

  map.config.put("service_limits.max_distance_disable_hierarchy_culling", 0);
  expect_limit(gurka::do_action(Options::sources_to_targets, map, {"A"}, {"A"}, "auto", options),
               false);
}
