#include "gurka.h"
#include "mjolnir/osmdata.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;

TEST(BikeRelations, IgnoreNonWayMembers) {
  const std::string ascii_map = R"(
    A----B
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}}},
  };

  // Bike route relation containing both a way member and a node member
  const gurka::relations relations = {
      {{{gurka::way_member, "AB", ""}, {gurka::node_member, "A", ""}},
       {{"type", "route"}, {"route", "bicycle"}, {"network", "ncn"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  const std::string workdir = "test/data/gurka_bike_relations";

  auto map =
      gurka::buildtiles(layout, ways, {}, relations, workdir, {{"mjolnir.concurrency", "1"}},
                        mjolnir::BuildStage::kInitialize, mjolnir::BuildStage::kParseRelations);

  const auto tile_dir = map.config.get<std::string>("mjolnir.tile_dir");
  mjolnir::OSMData osmdata{};
  osmdata.read_from_temp_files(tile_dir);

  const auto way_id = map.way_osm_ids.at("AB");
  const auto node_id = map.node_osm_ids.at("A");

  // Only the way member should be in bike_relations; the node member must be skipped
  EXPECT_EQ(osmdata.bike_relations.count(way_id), 1);
  EXPECT_EQ(osmdata.bike_relations.count(node_id), 0);
}