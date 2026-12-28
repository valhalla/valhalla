#include "baldr/graphreader.h"
#include "gurka.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;

TEST(BikeNetwork, WayTagSetsBothDirections) {
  const std::string ascii_map = R"(
    A----B
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"lcn", "yes"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  const std::string workdir = "test/data/gurka_bike_network";

  auto map = gurka::buildtiles(layout, ways, {}, {}, workdir);
  baldr::GraphReader reader(map.config.get_child("mjolnir"));

  auto [forward_id, forward_edge, reverse_id, reverse_edge] =
      gurka::findEdge(reader, map.nodes, "AB", "B");

  ASSERT_NE(forward_edge, nullptr);
  ASSERT_NE(reverse_edge, nullptr);

  EXPECT_TRUE(forward_edge->bike_network());
  EXPECT_TRUE(reverse_edge->bike_network());
}