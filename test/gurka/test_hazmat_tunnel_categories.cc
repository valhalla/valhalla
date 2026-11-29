#include "baldr/graphconstants.h"
#include "gurka.h"
#include "valhalla/worker.h"

#include <gtest/gtest.h>
#include <rapidjson/pointer.h>

#include <cctype>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

using namespace valhalla;
using namespace valhalla::baldr;

namespace {

// returns the value of the hazmat restriction of the edge from -> to, or nothing if there's none
std::optional<AccessRestriction> get_hazmat_restriction(GraphReader& reader,
                                                        const gurka::nodelayout& layout,
                                                        const std::string& from,
                                                        const std::string& to) {
  const auto edge_id = std::get<0>(gurka::findEdgeByNodes(reader, layout, from, to));
  auto restrictions = reader.GetGraphTile(edge_id)->GetAccessRestrictions(edge_id.id(), kTruckAccess);
  for (const auto& restriction : restrictions) {
    if (restriction.type() == AccessType::kHazmat) {
      return restriction;
    }
  }
  return std::nullopt;
}

} // namespace

// which hazmat restriction do we get out of the different ways to tag tunnel categories
TEST(HazmatTunnelCategories, TagParsing) {
  const std::string ascii_map = R"(
    A-B C-D E-F G-H I-J K-L
    M-N O-P Q-R S-T U-V W-X
    Y-Z a-b c-d e-f g-h i-j
    k-l m-n o-p q-r s-t u-v
  )";

  using tags = std::map<std::string, std::string>;
  // way, its hazmat tags and the expected restriction value (nothing if there should be none)
  const std::vector<std::tuple<std::string, tags, std::optional<uint64_t>>> cases = {
      // the explicit category
      {"AB", {{"hazmat:adr_tunnel_cat", "C"}}, adr_tunnel_value('C')},
      {"CD", {{"hazmat:adr_tunnel_cat", "E"}}, adr_tunnel_value('E')},
      // category A has no restrictions
      {"EF", {{"hazmat:adr_tunnel_cat", "A"}}, std::nullopt},
      {"GH", {{"hazmat:adr_tunnel_cat", "A"}, {"hazmat", "no"}}, kHazmatNo},
      // the explicit category wins over the per code tags
      {"IJ", {{"hazmat:adr_tunnel_cat", "D"}, {"hazmat:B", "no"}}, adr_tunnel_value('D')},
      // an invalid category is ignored
      {"KL", {{"hazmat:adr_tunnel_cat", "X"}, {"hazmat:D", "no"}}, adr_tunnel_value('D')},
      // German style: only the letter of the category
      {"MN", {{"hazmat:B", "no"}}, adr_tunnel_value('B')},
      {"OP", {{"hazmat:C", "no"}}, adr_tunnel_value('C')},
      {"QR", {{"hazmat:E", "no"}}, adr_tunnel_value('E')},
      // Dutch style: all codes with yes/no
      {"ST",
       {{"hazmat:B", "no"}, {"hazmat:C", "yes"}, {"hazmat:D", "yes"}, {"hazmat:E", "yes"}},
       adr_tunnel_value('B')},
      {"UV",
       {{"hazmat:B", "no"}, {"hazmat:C", "no"}, {"hazmat:D", "no"}, {"hazmat:E", "yes"}},
       adr_tunnel_value('D')},
      {"WX",
       {{"hazmat:B", "no"}, {"hazmat:C", "no"}, {"hazmat:D", "no"}, {"hazmat:E", "no"}},
       adr_tunnel_value('E')},
      // a blanket ban which allows some codes
      {"YZ", {{"hazmat", "no"}, {"hazmat:D", "yes"}, {"hazmat:E", "yes"}}, adr_tunnel_value('C')},
      // allowing code B allows every code, so only the blanket ban is left
      {"ab", {{"hazmat", "no"}, {"hazmat:B", "yes"}}, kHazmatNo},
      // the category wins over a plain hazmat=yes
      {"cd", {{"hazmat", "yes"}, {"hazmat:E", "no"}}, adr_tunnel_value('E')},
      // contradicting tags: the highest forbidden code is the category
      {"ef", {{"hazmat:B", "yes"}, {"hazmat:C", "no"}}, adr_tunnel_value('C')},
      // destination is forbidden as well
      {"gh", {{"hazmat:D", "destination"}}, adr_tunnel_value('D')},
      // only allowed codes don't restrict anything
      {"ij", {{"hazmat:E", "yes"}}, std::nullopt},
      // the plain hazmat tags work as before
      {"kl", {{"hazmat", "no"}}, kHazmatNo},
      {"mn", {{"hazmat", "yes"}}, kHazmatYes},
      {"op", {{"hazmat:water", "no"}}, kHazmatNo},
      {"qr", {{"hazmat:A", "no"}}, kHazmatNo},
      // no hazmat tags at all
      {"st", {}, std::nullopt},
      // a category which exempts destination traffic
      {"uv",
       {{"hazmat:C", "no"}, {"hazmat:conditional", "none @ destination"}},
       adr_tunnel_value('C')},
  };

  gurka::ways ways;
  for (const auto& [name, hazmat_tags, expected] : cases) {
    auto way_tags = hazmat_tags;
    way_tags["highway"] = "primary";
    ways[name] = way_tags;
  }

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hazmat_tunnel_tag_parsing");
  GraphReader reader(map.config.get_child("mjolnir"));

  for (const auto& [name, hazmat_tags, expected] : cases) {
    const auto from = name.substr(0, 1);
    const auto to = name.substr(1, 1);
    // non directional tags are the same in both directions
    for (const auto& [a, b] : {std::pair{from, to}, std::pair{to, from}}) {
      const auto restriction = get_hazmat_restriction(reader, layout, a, b);
      ASSERT_EQ(restriction.has_value(), expected.has_value()) << "way " << name;
      if (expected) {
        EXPECT_EQ(restriction->value(), *expected) << "way " << name;
      }
    }
  }

  // the destination exemption is kept
  EXPECT_TRUE(get_hazmat_restriction(reader, layout, "u", "v")->except_destination());
  EXPECT_FALSE(get_hazmat_restriction(reader, layout, "O", "P")->except_destination());
}

TEST(HazmatTunnelCategories, DirectionalTagParsing) {
  const std::string ascii_map = R"(
    A-B C-D
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "primary"}, {"hazmat:C:forward", "no"}}},
      {"CD",
       {{"highway", "primary"},
        {"hazmat:B:backward", "no"},
        {"hazmat:C:backward", "no"},
        {"hazmat:D:backward", "no"},
        {"hazmat:E:backward", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hazmat_tunnel_directional");
  GraphReader reader(map.config.get_child("mjolnir"));

  EXPECT_EQ(get_hazmat_restriction(reader, layout, "A", "B")->value(), adr_tunnel_value('C'));
  EXPECT_FALSE(get_hazmat_restriction(reader, layout, "B", "A"));
  EXPECT_FALSE(get_hazmat_restriction(reader, layout, "C", "D"));
  EXPECT_EQ(get_hazmat_restriction(reader, layout, "D", "C")->value(), adr_tunnel_value('D'));
}

// every combination of a load's tunnel restriction code and a tunnel category: each block has a
// short tunnel and a longer detour, the tunnels have the categories A to E and the last one
// is a plain hazmat=no
class HazmatTunnelRouting : public ::testing::TestWithParam<std::pair<std::string, std::string>> {
protected:
  static gurka::map map;

  static void SetUpTestSuite() {
    const std::string ascii_map = R"(
      a-A-----B-b  e-E-----F-f  i-I-----J-j  m-M-----N-n  q-Q-----R-r  u-U-----V-v
        |     |      |     |      |     |      |     |      |     |      |     |
        C-----D      G-----H      K-----L      O-----P      S-----T      W-----X
    )";

    const std::vector<std::pair<std::string, gurka::ways::mapped_type>> tunnels = {
        {"AB", {{"hazmat:adr_tunnel_cat", "A"}}}, {"EF", {{"hazmat:adr_tunnel_cat", "B"}}},
        {"IJ", {{"hazmat:adr_tunnel_cat", "C"}}}, {"MN", {{"hazmat:adr_tunnel_cat", "D"}}},
        {"QR", {{"hazmat:adr_tunnel_cat", "E"}}}, {"UV", {{"hazmat", "no"}}},
    };

    gurka::ways ways;
    for (const auto& [name, tags] : tunnels) {
      auto tunnel_tags = tags;
      tunnel_tags["highway"] = "primary";
      tunnel_tags["tunnel"] = "yes";
      ways[name] = tunnel_tags;

      // the detour: e.g. AC, CD and DB for the tunnel AB
      const auto from = name.substr(0, 1);
      const auto to = name.substr(1, 1);
      const auto from_below = std::string(1, from[0] + 2);
      const auto to_below = std::string(1, to[0] + 2);
      ways[from + from_below] = {{"highway", "primary"}};
      ways[from_below + to_below] = {{"highway", "primary"}};
      ways[to_below + to] = {{"highway", "primary"}};

      // the roads to and from the tunnel, e.g. aA and Bb for the tunnel AB, so that the routes don't
      // start or end inside the tunnel
      ways[lower(from) + from] = {{"highway", "primary"}};
      ways[to + lower(to)] = {{"highway", "primary"}};
    }

    const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
    map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hazmat_tunnel_routing");
  }

  static std::string lower(const std::string& node) {
    return std::string(1, static_cast<char>(std::tolower(node[0])));
  }

  // whether the truck uses the tunnel from -> to or the detour around it
  static bool uses_tunnel(const std::string& from,
                          const std::string& to,
                          const std::unordered_map<std::string, std::string>& options) {
    const auto result =
        gurka::do_action(Options::route, map, {lower(from), lower(to)}, "truck", options);
    const auto paths = gurka::detail::get_paths(result);
    EXPECT_EQ(paths.size(), 1);
    return paths.front() == std::vector<std::string>{lower(from) + from, from + to, to + lower(to)};
  }
};

gurka::map HazmatTunnelRouting::map = {};

TEST_P(HazmatTunnelRouting, CodeAgainstCategories) {
  const auto& [code, allowed_categories] = GetParam();
  const std::unordered_map<std::string, std::string> options = {
      {"/costing_options/truck/hazmat", "1"},
      {"/costing_options/truck/hazmat_tunnel_code", code},
  };

  const std::vector<std::tuple<std::string, std::string, char>> tunnels = {
      {"A", "B", 'A'}, {"E", "F", 'B'}, {"I", "J", 'C'}, {"M", "N", 'D'}, {"Q", "R", 'E'},
  };
  for (const auto& [from, to, category] : tunnels) {
    const bool allowed = allowed_categories.find(category) != std::string::npos;
    EXPECT_EQ(uses_tunnel(from, to, options), allowed)
        << "code " << code << " through a category " << category << " tunnel";
  }

  // hazmat=no forbids every hazmat truck, whatever its code
  EXPECT_FALSE(uses_tunnel("U", "V", options)) << "code " << code;
}

// tunnel restriction code -> the tunnel categories a load with that code may pass, see ADR 8.6.4
INSTANTIATE_TEST_SUITE_P(
    TunnelRestrictionCodes,
    HazmatTunnelRouting,
    ::testing::Values(std::pair<std::string, std::string>{"B", "A"},
                      // these depend on how the goods are carried, so we assume the worst case
                      std::pair<std::string, std::string>{"B1000C", "A"},
                      std::pair<std::string, std::string>{"B/D", "A"},
                      std::pair<std::string, std::string>{"B/E", "A"},
                      std::pair<std::string, std::string>{"C", "AB"},
                      std::pair<std::string, std::string>{"C5000D", "AB"},
                      std::pair<std::string, std::string>{"C/D", "AB"},
                      std::pair<std::string, std::string>{"C/E", "AB"},
                      std::pair<std::string, std::string>{"D", "ABC"},
                      std::pair<std::string, std::string>{"D/E", "ABC"},
                      std::pair<std::string, std::string>{"E", "ABCD"},
                      std::pair<std::string, std::string>{"-", "ABCDE"},
                      // spelled like on transport documents
                      std::pair<std::string, std::string>{"(d/e)", "ABC"},
                      std::pair<std::string, std::string>{" (-) ", "ABCDE"},
                      // no or an unknown code is the most restricted one
                      std::pair<std::string, std::string>{"", "A"},
                      std::pair<std::string, std::string>{"F", "A"},
                      std::pair<std::string, std::string>{"D/C", "A"}));

TEST_F(HazmatTunnelRouting, NoHazmat) {
  // without hazmat no tunnel is restricted, the code doesn't matter
  const std::vector<std::pair<std::string, std::string>> tunnels = {
      {"A", "B"}, {"E", "F"}, {"I", "J"}, {"M", "N"}, {"Q", "R"}, {"U", "V"},
  };
  for (const auto& code : {"", "B"}) {
    const std::unordered_map<std::string, std::string> options = {
        {"/costing_options/truck/hazmat_tunnel_code", code}};
    for (const auto& [from, to] : tunnels) {
      EXPECT_TRUE(uses_tunnel(from, to, options)) << from << to << " with code " << code;
    }
  }
}

TEST_F(HazmatTunnelRouting, UnknownCodeWarning) {
  auto result = gurka::do_action(Options::route, map, {"I", "J"}, "truck",
                                 {{"/costing_options/truck/hazmat", "1"},
                                  {"/costing_options/truck/hazmat_tunnel_code", "X"}});
  ASSERT_EQ(result.info().warnings_size(), 1);
  EXPECT_EQ(result.info().warnings(0).code(), 304);
  const auto& truck = result.options().costings().find(Costing::truck)->second;
  EXPECT_TRUE(truck.options().hazmat_tunnel_code().empty());

  // a valid code doesn't warn
  result = gurka::do_action(Options::route, map, {"I", "J"}, "truck",
                            {{"/costing_options/truck/hazmat", "1"},
                             {"/costing_options/truck/hazmat_tunnel_code", "C/D"}});
  EXPECT_EQ(result.info().warnings_size(), 0);
}

// a shortcut has to keep the strictest hazmat restriction of the edges it's made of
TEST(HazmatTunnelCategories, Shortcuts) {
  const std::string ascii_map = R"(
    A--B--C--D--E--F

    G--H--I--J--K--L

    M--N--O--P--Q--R
  )";

  const gurka::ways ways = {
      // hazmat=yes and a category C tunnel: the shortcut must keep the tunnel category
      {"AB", {{"highway", "motorway"}}},
      {"BC", {{"highway", "motorway"}}},
      {"CD", {{"highway", "motorway"}, {"hazmat", "yes"}}},
      {"DE", {{"highway", "motorway"}, {"hazmat:C", "no"}}},
      {"EF", {{"highway", "motorway"}}},
      // a category B and a category E tunnel: E is stricter
      {"GH", {{"highway", "motorway"}}},
      {"HI", {{"highway", "motorway"}}},
      {"IJ", {{"highway", "motorway"}, {"hazmat:E", "no"}}},
      {"JK", {{"highway", "motorway"}, {"hazmat:B", "no"}}},
      {"KL", {{"highway", "motorway"}}},
      // a category E tunnel and hazmat=no: hazmat=no is stricter
      {"MN", {{"highway", "motorway"}}},
      {"NO", {{"highway", "motorway"}}},
      {"OP", {{"highway", "motorway"}, {"hazmat", "no"}}},
      {"PQ", {{"highway", "motorway"}, {"hazmat:E", "no"}}},
      {"QR", {{"highway", "motorway"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 500);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hazmat_tunnel_shortcuts");
  GraphReader reader(map.config.get_child("mjolnir"));

  for (const auto& [from, to, expected] : std::vector<std::tuple<std::string, std::string, uint64_t>>{
           {"A", "F", adr_tunnel_value('C')},
           {"F", "A", adr_tunnel_value('C')},
           {"G", "L", adr_tunnel_value('E')},
           {"L", "G", adr_tunnel_value('E')},
           {"M", "R", kHazmatNo},
           {"R", "M", kHazmatNo},
       }) {
    const auto shortcut = gurka::findEdgeByNodes(reader, layout, from, to);
    ASSERT_TRUE(std::get<1>(shortcut)->is_shortcut()) << from << to;
    const auto restriction = get_hazmat_restriction(reader, layout, from, to);
    ASSERT_TRUE(restriction) << from << to;
    EXPECT_EQ(restriction->value(), expected) << from << to;
  }

  // and routing over the shortcut has to respect it
  auto result = gurka::do_action(Options::route, map, {"A", "F"}, "truck",
                                 {{"/costing_options/truck/hazmat", "1"},
                                  {"/costing_options/truck/hazmat_tunnel_code", "D"}});
  gurka::assert::raw::expect_path(result, {"AB", "BC", "CD", "DE", "EF"});
  EXPECT_THROW(gurka::do_action(Options::route, map, {"A", "F"}, "truck",
                                {{"/costing_options/truck/hazmat", "1"},
                                 {"/costing_options/truck/hazmat_tunnel_code", "C"}}),
               valhalla_exception_t);
}

// the category shows up in /locate
TEST(HazmatTunnelCategories, Locate) {
  const std::string ascii_map = R"(
    A-1-B
  )";
  const gurka::ways ways = {{"AB", {{"highway", "primary"}, {"hazmat:D", "no"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/hazmat_tunnel_locate");

  std::string json;
  gurka::do_action(Options::locate, map, {"1"}, "truck", {{"/verbose", "1"}}, {}, &json);
  rapidjson::Document response;
  response.Parse(json.c_str());
  ASSERT_FALSE(response.HasParseError());

  const auto edges = rapidjson::Pointer("/0/edges").Get(response)->GetArray();
  ASSERT_EQ(edges.Size(), 2);
  for (const auto& edge : edges) {
    const auto* restriction = rapidjson::Pointer("/access_restrictions/0").Get(edge);
    ASSERT_NE(restriction, nullptr);
    EXPECT_STREQ(rapidjson::Pointer("/type").Get(*restriction)->GetString(), "hazmat");
    EXPECT_FALSE(rapidjson::Pointer("/value").Get(*restriction)->GetBool());
    EXPECT_STREQ(rapidjson::Pointer("/adr_tunnel_category").Get(*restriction)->GetString(), "D");
  }
}
