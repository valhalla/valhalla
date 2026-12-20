#include "gurka.h"

#include <gtest/gtest.h>

#if !defined(VALHALLA_SOURCE_DIR)
#define VALHALLA_SOURCE_DIR
#endif

using namespace valhalla;

namespace {

// B to F crosses the avenue MDEN either at D (no signal) or at E (signal). M is far away so
// that a U-turn there is no shortcut around the penalty
const std::string kAsciiMap = R"(
             A--B--C
                |  |
    M-----------D--E--N
                |  |
             H--F--G
)";

gurka::ways make_ways(const std::string& avenue_class, const std::string& bd_name = "BD") {
  return {
      {"AB", {{"highway", "residential"}}},    {"BC", {{"highway", "residential"}}},
      {bd_name, {{"highway", "residential"}}}, {"DF", {{"highway", "residential"}}},
      {"CE", {{"highway", "residential"}}},    {"EG", {{"highway", "residential"}}},
      {"HF", {{"highway", "residential"}}},    {"FG", {{"highway", "residential"}}},
      {"MD", {{"highway", avenue_class}}},     {"DE", {{"highway", avenue_class}}},
      {"EN", {{"highway", avenue_class}}},
  };
}

const gurka::nodes kSignalAtE = {{"E", {{"highway", "traffic_signals"}}}};

std::unordered_map<std::string, std::string> with_penalty(const std::string& costing = "auto") {
  return {{"/costing_options/" + costing + "/uncontrolled_crossing_penalty", "300"}};
}

// tiles drive on the left without an admin db, the Netherlands one makes them drive on the right
gurka::map build(const gurka::ways& ways,
                 const gurka::nodes& nodes,
                 const std::string& name,
                 const bool drive_on_right = true,
                 const std::string& ascii_map = kAsciiMap) {
  const std::string workdir = "test/data/gurka_uncontrolled_crossing_" + name;
  if (!drive_on_right) {
    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    return gurka::buildtiles(layout, ways, nodes, {}, workdir);
  }
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100, {5.1079374, 52.0887174});
  return gurka::buildtiles(layout, ways, nodes, {}, workdir,
                           {{"mjolnir.admin",
                             VALHALLA_SOURCE_DIR "test/data/netherlands_admin.sqlite"}});
}

} // namespace

TEST(UncontrolledCrossing, CrossesDirectlyByDefault) {
  auto map = build(make_ways("primary"), kSignalAtE, "default");
  auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto");
  gurka::assert::raw::expect_path(result, {"BD", "DF"});
}

TEST(UncontrolledCrossing, DetoursToSignal) {
  // driving on the right, both crossing at D and turning left onto DE are penalized
  auto map = build(make_ways("primary"), kSignalAtE, "detour");
  for (const std::string costing : {"auto", "taxi", "bus"}) {
    auto result = gurka::do_action(Options::route, map, {"B", "F"}, costing, with_penalty(costing));
    gurka::assert::raw::expect_path(result, {"BC", "CE", "EG", "FG"});
  }
}

TEST(UncontrolledCrossing, DetoursToSignalAllSearches) {
  // BD and DF are not connected here, so a plain request runs bidirectional A*, depart_at and
  // arrive_by the forward and reverse searches
  const std::string ascii_map = R"(
             A--B--C
                |  |
                I  |
                |  |
    M-----------D--E--N
                |  |
                J  |
                |  |
             H--F--G
)";
  gurka::ways ways = make_ways("primary");
  ways.erase("BD");
  ways.erase("DF");
  ways["BI"] = {{"highway", "residential"}};
  ways["ID"] = {{"highway", "residential"}};
  ways["DJ"] = {{"highway", "residential"}};
  ways["JF"] = {{"highway", "residential"}};
  auto map = build(ways, kSignalAtE, "all_searches", true, ascii_map);
  for (const std::string type : {"", "1", "2"}) {
    auto options = with_penalty();
    if (!type.empty()) {
      options["/date_time/type"] = type;
      options["/date_time/value"] = "2026-12-21T08:00";
    }
    auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto", options);
    gurka::assert::raw::expect_path(result, {"BC", "CE", "EG", "FG"});
  }
}

TEST(UncontrolledCrossing, LeftHandTraffic) {
  // turning onto DE is the near side turn when driving on the left
  auto map = build(make_ways("primary"), kSignalAtE, "left_hand", false);
  auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto", with_penalty());
  gurka::assert::raw::expect_path(result, {"BD", "DE", "EG", "FG"});
}

TEST(UncontrolledCrossing, SignalOnApproach) {
  // as on dual carriageways, the signal sits on the approach way before D, not on the junction
  const std::string ascii_map = R"(
             A--B--C
                1  |
    M-----------D--E--N
                |  |
             H--F--G
)";
  gurka::nodes nodes = kSignalAtE;
  nodes["1"] = {{"highway", "traffic_signals"}, {"traffic_signals:direction", "forward"}};
  auto map = build(make_ways("primary", "B1D"), nodes, "approach", true, ascii_map);
  auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto", with_penalty());
  gurka::assert::raw::expect_path(result, {"B1D", "DF"});
}

TEST(UncontrolledCrossing, SameClassNotPenalized) {
  auto map = build(make_ways("residential"), kSignalAtE, "same_class");
  auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto", with_penalty());
  gurka::assert::raw::expect_path(result, {"BD", "DF"});
}

TEST(UncontrolledCrossing, ShortestIgnoresPenalty) {
  auto map = build(make_ways("primary"), kSignalAtE, "shortest");
  auto options = with_penalty();
  options["/costing_options/auto/shortest"] = "1";
  auto result = gurka::do_action(Options::route, map, {"B", "F"}, "auto", options);
  gurka::assert::raw::expect_path(result, {"BD", "DF"});
}
