#include "baldr/graphreader.h"
#include "gurka.h"
#include "test.h"

#include <gtest/gtest.h>

using namespace valhalla;
using namespace valhalla::baldr;

TEST(sidepath_name_enrichment, sidewalk_takes_street_name) {
  const std::string ascii_map = R"(
    E-----------F

    A-----------B

    C-----------D
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Main Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
      // a plain footway is not a sidewalk, so it is not enriched
      {"EF", {{"highway", "footway"}, {"name", ""}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_basic";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // both directions share the same EdgeInfo, so both get the street name
  auto [cd_id, cd_edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_EQ(reader->GetGraphTile(cd_id)->edgeinfo(cd_edge).GetNames(),
            std::vector<std::string>{"Main Street"});
  auto [dc_id, dc_edge] = gurka::findEdgeByNodes(*reader, map.nodes, "D", "C");
  EXPECT_EQ(reader->GetGraphTile(dc_id)->edgeinfo(dc_edge).GetNames(),
            std::vector<std::string>{"Main Street"});

  auto [ef_id, ef_edge] = gurka::findEdgeByNodes(*reader, map.nodes, "E", "F");
  EXPECT_TRUE(reader->GetGraphTile(ef_id)->edgeinfo(ef_edge).GetNames().empty());
}

TEST(sidepath_name_enrichment, disabled_by_default) {
  const std::string ascii_map = R"(
    A-----------B

    C-----------D
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Main Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_disabled";

  auto map = gurka::buildtiles(layout, ways, {}, {}, workdir, {{"mjolnir.concurrency", "1"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_TRUE(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames().empty());
}

TEST(sidepath_name_enrichment, named_sidewalk_is_kept) {
  const std::string ascii_map = R"(
    A-----------B

    C-----------D
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Main Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", "Main Sidewalk"}}},
  };

  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_named";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  // an already named sidewalk keeps its own name only
  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_EQ(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames(),
            std::vector<std::string>{"Main Sidewalk"});
}

TEST(sidepath_name_enrichment, too_far_street_is_ignored) {
  const std::string ascii_map = R"(
    A-----------B








    C-----------D
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Main Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
  };

  // the sidewalk is 90 m away from the street, beyond the 50 m search distance
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 10);
  const std::string workdir = "test/data/gurka_sidepath_names_too_far";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_TRUE(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames().empty());
}

TEST(sidepath_name_enrichment, closest_street_wins) {
  const std::string ascii_map = R"(
    A-----------B

    C-----------D






    E-----------F
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Near Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
      {"EF", {{"highway", "residential"}, {"name", "Far Street"}}},
  };

  // the sidewalk is 10 m from "Near Street" and 35 m from "Far Street"
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_closest";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_EQ(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames(),
            std::vector<std::string>{"Near Street"});
}

TEST(sidepath_name_enrichment, ambiguous_case_leave_sidewalk_unnamed) {
  const std::string ascii_map = R"(
    A-----------B

    C-----------D

    E-----------F
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "North Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
      {"EF", {{"highway", "residential"}, {"name", "South Street"}}},
  };

  // the sidewalk runs exactly in between two different streets: picking one would be a coin-flip
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_ambiguous";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_TRUE(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames().empty());
}

TEST(sidepath_name_enrichment, perpendicular_street_is_penalized) {
  const std::string ascii_map = R"(
        E
        |
    C--D|
        |
        F

    A-----------B
  )";

  const gurka::ways ways = {
      {"AB", {{"highway", "residential"}, {"name", "Main Street"}}},
      {"CD", {{"highway", "footway"}, {"footway", "sidewalk"}, {"name", ""}}},
      {"EF", {{"highway", "residential"}, {"name", "Cross Street"}}},
  };

  // on average "Cross Street" is closer (12.5 m vs 20 m), but it is perpendicular to the sidewalk
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 5);
  const std::string workdir = "test/data/gurka_sidepath_names_direction";

  auto map =
      gurka::buildtiles(layout, ways, {}, {}, workdir,
                        {{"mjolnir.concurrency", "1"}, {"mjolnir.enrich_sidepath_names", "true"}});

  const auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));

  auto [edge_id, edge] = gurka::findEdgeByNodes(*reader, map.nodes, "C", "D");
  EXPECT_EQ(reader->GetGraphTile(edge_id)->edgeinfo(edge).GetNames(),
            std::vector<std::string>{"Main Street"});
}
