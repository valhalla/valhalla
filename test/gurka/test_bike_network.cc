#include "baldr/graphconstants.h"
#include "gurka.h"

#include <gtest/gtest.h>

using namespace valhalla;

namespace {

struct RouteTags {
  std::string route;
  std::string network;
};

struct BikeNetworkCase {
  std::string name;
  RouteTags combined;
  std::vector<RouteTags> separate;
  uint32_t expected_mask;
};

gurka::relation make_relation(const std::string& way, const RouteTags& tags) {
  gurka::relation relation{{{gurka::way_member, way, ""}},
                           {{"type", "route"}, {"route", tags.route}}};
  if (!tags.network.empty()) {
    relation.tags["network"] = tags.network;
  }
  return relation;
}

class BikeNetwork : public ::testing::TestWithParam<BikeNetworkCase> {};

} // namespace

TEST_P(BikeNetwork, MatchesSeparateRelations) {
  const auto layout = gurka::detail::map_to_coordinates("A----B----C", 100);
  const gurka::ways ways = {{"AB", {{"highway", "residential"}}},
                            {"BC", {{"highway", "residential"}}}};

  gurka::relations relations = {make_relation("AB", GetParam().combined)};
  for (const auto& tags : GetParam().separate) {
    relations.push_back(make_relation("BC", tags));
  }

  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_bike_network");
  baldr::GraphReader reader(map.config.get_child("mjolnir"));

  for (const auto& [begin, end] : {std::pair{"A", "B"}, std::pair{"B", "C"}}) {
    const auto [edge_id, edge] = gurka::findEdgeByNodes(reader, layout, begin, end);
    EXPECT_EQ(reader.edgeinfo(edge_id).bike_network(), GetParam().expected_mask) << begin << end;
    EXPECT_EQ(edge->bike_network(), GetParam().expected_mask != 0) << begin << end;
  }
}

const BikeNetworkCase cases[] = {
    {"BicycleAndFoot",
     {"bicycle;foot", "rcn;rwn"},
     {{"bicycle", "rcn"}, {"foot", "rwn"}},
     baldr::kRcn},
    {"ReversedRouteOrder",
     {"foot;bicycle", "rcn;rwn"},
     {{"bicycle", "rcn"}, {"foot", "rwn"}},
     baldr::kRcn},
    {"NetworkListOnly", {"bicycle", "rcn;rwn"}, {{"bicycle", "rcn"}}, baldr::kRcn},
    {"RouteListOnly", {"bicycle;foot", "ncn"}, {{"bicycle", "ncn"}, {"foot", ""}}, baldr::kNcn},
    {"LocalAndRegional",
     {"bicycle", "lcn;rcn"},
     {{"bicycle", "lcn"}, {"bicycle", "rcn"}},
     baldr::kLcn | baldr::kRcn},

    {"BicycleAndMtbRoutes",
     {"bicycle;mtb", "rcn"},
     {{"bicycle", "rcn"}, {"mtb", "rcn"}},
     baldr::kRcn | baldr::kMcn},
    {"RegionalAndMtbNetworks",
     {"bicycle", "rcn;mtb"},
     {{"bicycle", "rcn"}, {"bicycle", "mtb"}},
     baldr::kRcn | baldr::kMcn},
    {"MtbAndHiking", {"mtb;hiking", "rcn;rwn"}, {{"mtb", "rcn"}, {"hiking", "rwn"}}, baldr::kMcn},

    {"BicycleOnWalkingNetwork", {"bicycle;foot", "rwn"}, {{"bicycle", "rwn"}, {"foot", "rwn"}}, 0},
    {"MtbOnWalkingNetwork", {"mtb;hiking", "rwn"}, {{"mtb", "rwn"}, {"hiking", "rwn"}}, baldr::kMcn},
    {"MtbWithoutNetwork", {"mtb;hiking", ""}, {{"mtb", ""}, {"hiking", ""}}, 0},

    {"WhitespaceAndDuplicates",
     {" foot ; bicycle;;bicycle;", ";rwn; rcn ;rcn;xyz"},
     {{"bicycle", "rcn"}, {"foot", "rwn"}},
     baldr::kRcn},
    {"WholeRouteValue", {"bicycle_road;foot", "rcn;rwn"}, {{"foot", "rwn"}}, 0},
    {"WholeNetworkValue", {"bicycle;foot", "rcn:old;rwn"}, {{"foot", "rwn"}}, 0},

    {"SingleRegionalRoute", {"bicycle", "rcn"}, {{"bicycle", "rcn"}}, baldr::kRcn},
    {"SingleMtbNetwork", {"bicycle", "mtb"}, {{"bicycle", "mtb"}}, baldr::kMcn},
    {"SingleMtbRoute", {"mtb", "rcn"}, {{"mtb", "rcn"}}, baldr::kMcn},
    {"SingleFootRoute", {"foot", "rcn"}, {{"foot", "rcn"}}, 0},
};

INSTANTIATE_TEST_SUITE_P(RouteRelations,
                         BikeNetwork,
                         ::testing::ValuesIn(cases),
                         [](const ::testing::TestParamInfo<BikeNetworkCase>& info) {
                           return info.param.name;
                         });
