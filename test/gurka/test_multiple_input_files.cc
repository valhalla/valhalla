#include "baldr/graphreader.h"
#include "gurka.h"
#include "mjolnir/util.h"
#include "test.h"

#include <gtest/gtest.h>

#include <filesystem>

using namespace valhalla;
using namespace valhalla::baldr;

// Node ids start over in each input file: a node from the second file whose id is smaller than
// those of the first must still get its own tags, not those of a node from the first file
TEST(MultipleInputFiles, NodesKeepTheirOwnTags) {
  const std::string workdir = "test/data/gurka_multiple_input_files";
  std::filesystem::remove_all(workdir);
  std::filesystem::create_directories(workdir);

  const std::string ascii_map = R"(
      A----B----C    D----E----F
  )";
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);

  const gurka::ways first_ways = {{"AB", {{"highway", "primary"}, {"osm_id", "1"}}},
                                  {"BC", {{"highway", "primary"}, {"osm_id", "2"}}}};
  const gurka::nodes first_nodes = {{"A", {{"osm_id", "100"}}},
                                    {"B", {{"osm_id", "101"}, {"highway", "traffic_signals"}}},
                                    {"C", {{"osm_id", "102"}}}};
  const gurka::ways second_ways = {{"DE", {{"highway", "primary"}, {"osm_id", "3"}}},
                                   {"EF", {{"highway", "primary"}, {"osm_id", "4"}}}};
  const gurka::nodes second_nodes = {{"D", {{"osm_id", "10"}}},
                                     {"E", {{"osm_id", "11"}, {"barrier", "gate"}}},
                                     {"F", {{"osm_id", "12"}}}};

  const std::vector<std::string> input_files = {workdir + "/first.pbf", workdir + "/second.pbf"};
  gurka::detail::build_pbf(layout, first_ways, first_nodes, {}, input_files[0]);
  gurka::detail::build_pbf(layout, second_ways, second_nodes, {}, input_files[1]);

  const auto config = test::make_config(workdir, {{"mjolnir.concurrency", "1"}});
  ASSERT_TRUE(mjolnir::build_tile_set(config, input_files, mjolnir::BuildStage::kInitialize,
                                      mjolnir::BuildStage::kValidate));

  GraphReader reader(config.get_child("mjolnir"));
  auto node_info = [&](const std::string& name) {
    const GraphId id = gurka::findNode(reader, layout, name);
    return reader.GetGraphTile(id)->node(id);
  };
  EXPECT_TRUE(node_info("B")->traffic_signal());
  EXPECT_NE(node_info("B")->type(), NodeType::kGate);
  EXPECT_EQ(node_info("E")->type(), NodeType::kGate);
  EXPECT_FALSE(node_info("E")->traffic_signal());
}
