#include "baldr/tilehierarchy.h"
#include "baldr/graphid.h"
#include "midgard/pointll.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <stdexcept>
#include <vector>

using namespace std;
using namespace valhalla::baldr;
using namespace valhalla::midgard;

namespace {

TEST(TileHierarchy, Parse) {
  EXPECT_EQ(TileHierarchy::levels().size(), 3) << "Incorrect number of hierarchy levels";
  EXPECT_EQ((++TileHierarchy::levels().begin())->name, "arterial")
      << "Middle hierarchy should be named arterial";
  EXPECT_EQ(TileHierarchy::levels().begin()->level, 0) << "Top hierarchy should have level 0";
  EXPECT_EQ(TileHierarchy::levels().rbegin()->tiles.TileSize(), .25f)
      << "Bottom hierarchy should have tile size of .25f";
  EXPECT_EQ(TileHierarchy::levels()[0].level, 0);
  EXPECT_EQ(TileHierarchy::levels()[1].level, 1);
  EXPECT_EQ(TileHierarchy::levels()[2].level, 2);
  GraphId id = TileHierarchy::GetGraphId(PointLL(0, 0), 34);

  EXPECT_FALSE(id.is_valid()) << "GraphId should be invalid as the level doesn't exist";

  // there are 1440 cols and 720 rows, this spot lands on col 414 and row 522
  id = TileHierarchy::GetGraphId(PointLL(-76.5, 40.5), 2);
  EXPECT_EQ(id.level(), 2);
  EXPECT_EQ(id.tileid(), (522 * 1440) + 414);
  EXPECT_EQ(id.id(), 0);

  EXPECT_EQ(TileHierarchy::levels().begin()->importance, RoadClass::kPrimary)
      << "Importance should be set to primary";
  EXPECT_EQ((++TileHierarchy::levels().begin())->importance, RoadClass::kTertiary)
      << "Importance should be set to tertiary";
  EXPECT_EQ(TileHierarchy::levels().rbegin()->importance, RoadClass::kServiceOther)
      << "Importance should be set to service/other";
}

TEST(TileHierarchy, Tiles) {

  // there are 1440 cols and 720 rows, this spot lands on col 414 and row 522
  AABB2<PointLL> bbox{{-76.49, 40.51}, {-76.48, 40.52}};
  auto ids = TileHierarchy::GetGraphIds(bbox, 2);
  EXPECT_EQ(ids.size(), 1) << "Should have only found one result.";

  auto id = ids[0];
  EXPECT_EQ(id.level(), 2);
  EXPECT_EQ(id.tileid(), (522 * 1440) + 414);
  EXPECT_EQ(id.id(), 0);

  bbox = AABB2<PointLL>{{-76.51, 40.49}, {-76.49, 40.51}};
  ids = TileHierarchy::GetGraphIds(bbox, 2);
  EXPECT_EQ(ids.size(), 4) << "Should have found 4 results.";
}

TEST(TileHierarchy, TilesTransitLevel) {
  AABB2<PointLL> bbox{{-76.49, 40.51}, {-76.48, 40.52}};
  auto ids = TileHierarchy::GetGraphIds(bbox, TileHierarchy::GetTransitLevel().level);
  ASSERT_EQ(ids.size(), 1);
  EXPECT_EQ(ids[0], GraphId((522 * 1440) + 414, 3, 0));
  EXPECT_TRUE(TileHierarchy::GetGraphIds(bbox, 4).empty());
}

// tile at this level whose south-west corner is (x, y)
GraphId tile_at(double x, double y, uint8_t level) {
  return TileHierarchy::GetGraphId(PointLL(x + 1e-6, y + 1e-6), level);
}

bool contains(const std::vector<GraphId>& ids, const GraphId& id) {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

std::vector<GraphId> all_levels(const AABB2<PointLL>& bbox) {
  std::vector<GraphId> ids;
  for (uint8_t level = 0; level <= 2; ++level) {
    auto level_ids = TileHierarchy::GetGraphIds(bbox, level);
    ids.insert(ids.end(), level_ids.begin(), level_ids.end());
  }
  return ids;
}

std::vector<GraphId> all_levels(const std::vector<PointLL>& ring) {
  std::vector<GraphId> ids;
  for (uint8_t level = 0; level <= 2; ++level) {
    auto level_ids = TileHierarchy::GetGraphIds(ring, level);
    ids.insert(ids.end(), level_ids.begin(), level_ids.end());
  }
  return ids;
}

std::set<uint64_t> values(const std::vector<GraphId>& ids) {
  std::set<uint64_t> v;
  for (const auto& id : ids) {
    v.insert(id.value);
  }
  return v;
}

TEST(TileHierarchy, TilesInBbox) {
  auto ids = all_levels(AABB2<PointLL>{10.2, 53.9, 20, 59.2});
  EXPECT_TRUE(contains(ids, tile_at(8, 50, 0)));  // barely intersecting in the lower left
  EXPECT_TRUE(contains(ids, tile_at(12, 54, 1))); // contained in bbox
  EXPECT_TRUE(contains(ids, tile_at(20, 59, 2))); // barely intersecting in the upper right

  ids = all_levels(AABB2<PointLL>{-20, -59.2, -10.2, -53.9});
  EXPECT_TRUE(contains(ids, tile_at(-20, -59, 2)));
  EXPECT_TRUE(contains(ids, tile_at(-12, -54, 1)));
  EXPECT_TRUE(contains(ids, tile_at(-12, -62, 0)));

  ids = all_levels(AABB2<PointLL>{0, 10, 4, 14});
  EXPECT_FALSE(contains(ids, tile_at(8, 14, 0)));
  EXPECT_FALSE(contains(ids, tile_at(-0.5, 9.75, 2)));
}

TEST(TileHierarchy, TilesInRing) {
  // 1 polygon with 2 height & width, leaves out the upper right quarter
  //  __
  // | |__
  // |___|
  const std::vector<PointLL> ring{{0, 2},       {0, 3.99}, {0.99, 3.99}, {0.99, 2.99},
                                  {1.99, 2.99}, {1.99, 2}, {0, 2}};
  const auto ids = all_levels(ring);
  for (const auto& id : {tile_at(0, 2, 0), tile_at(0, 2, 1), tile_at(0, 3, 1), tile_at(1, 2, 1),
                         tile_at(0, 2, 2), tile_at(1.75, 2.75, 2), tile_at(0.75, 3.25, 2)}) {
    EXPECT_TRUE(contains(ids, id)) << id;
  }
  for (const auto& id : {tile_at(4, 2, 0), tile_at(1, 3, 1), tile_at(1, 4.75, 2), tile_at(1, 3, 2)}) {
    EXPECT_FALSE(contains(ids, id)) << id;
  }

  EXPECT_THROW(TileHierarchy::GetGraphIds(std::vector<PointLL>{{0, 0}, {1, 1}}, 0),
               std::invalid_argument);
}

TEST(TileHierarchy, TilesInRingMatchBbox) {
  // fills the interior: 3x3 tiles on level 1
  const std::vector<PointLL> ring{{0.5, 0.5}, {2.5, 0.5}, {2.5, 2.5}, {0.5, 2.5}};
  const auto ring_ids = TileHierarchy::GetGraphIds(ring, 1);
  EXPECT_EQ(ring_ids.size(), 9);
  EXPECT_EQ(values(ring_ids),
            values(TileHierarchy::GetGraphIds(AABB2<PointLL>{0.5, 0.5, 2.5, 2.5}, 1)));

  // orientation and closing don't matter
  const std::vector<PointLL> closed_ccw{{0.5, 0.5}, {0.5, 2.5}, {2.5, 2.5}, {2.5, 0.5}, {0.5, 0.5}};
  EXPECT_EQ(values(TileHierarchy::GetGraphIds(closed_ccw, 1)), values(ring_ids));
}

TEST(TileHierarchy, TilesInConcaveRing) {
  // a U on level 0 (4 degree tiles, rows start at y=2): the tile between the arms is outside
  //  _   _
  // | |_| |
  // |_____|
  const std::vector<PointLL> ring{{0.5, 2.5}, {11.5, 2.5}, {11.5, 13.5}, {8.5, 13.5},
                                  {8.5, 6.5}, {3.5, 6.5},  {3.5, 13.5},  {0.5, 13.5}};
  const auto ids = TileHierarchy::GetGraphIds(ring, 0);
  EXPECT_EQ(ids.size(), 8);
  EXPECT_FALSE(contains(ids, tile_at(4, 10, 0)));
  EXPECT_TRUE(contains(ids, tile_at(4, 6, 0)));

  // the same square without the notch includes it
  const std::vector<PointLL> square{{0.5, 2.5}, {11.5, 2.5}, {11.5, 13.5}, {0.5, 13.5}};
  const auto square_ids = TileHierarchy::GetGraphIds(square, 0);
  EXPECT_EQ(square_ids.size(), 9);
  EXPECT_TRUE(contains(square_ids, tile_at(4, 10, 0)));
}

TEST(TileHierarchy, parent) {
  GraphId id(1440 * 16 + 16, 3, 0);
  auto level2 = TileHierarchy::parent(id);
  EXPECT_EQ(level2, GraphId(id.tileid(), 2, 0));
  auto level1 = TileHierarchy::parent(level2);
  EXPECT_EQ(level1, GraphId(360 * 4 + 4, 1, 0));
  auto level0 = TileHierarchy::parent(level1);
  EXPECT_EQ(level0, GraphId(90 * 1 + 1, 0, 0));
  auto invalid = TileHierarchy::parent(level0);
  EXPECT_EQ(invalid, GraphId(kInvalidGraphId));
}

} // namespace

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
