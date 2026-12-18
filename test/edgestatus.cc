#include "thor/edgestatus.h"
#include "baldr/graphtile.h"

#include <gtest/gtest.h>

using namespace std;
using namespace valhalla::baldr;
using namespace valhalla::thor;

namespace {

void TryGet(const EdgeStatus& edgestatus, const GraphId& edgeid, const EdgeSet expected) {
  EdgeStatusInfo r = edgestatus.Get(edgeid);
  EXPECT_EQ(r.set(), expected);
}

struct test_tile : public GraphTile {
  using GraphTile::header_;
};

TEST(EdgeStatus, TestStatus) {
  EdgeStatus edgestatus;

  // Dummy tile header
  GraphTileHeader header;
  header.set_directededgecount(200000);
  test_tile* tt = new test_tile;
  tt->header_ = &header;

  graph_tile_ptr tile{tt};

  // Add some edges
  edgestatus.Set(GraphId(555, 1, 100100), EdgeSet::kPermanent, 1, tile);
  edgestatus.Set(GraphId(555, 2, 100100), EdgeSet::kPermanent, 2, tile);
  edgestatus.Set(GraphId(555, 3, 100100), EdgeSet::kPermanent, 3, tile);
  edgestatus.Set(GraphId(555, 1, 55555), EdgeSet::kTemporary, 4, tile);
  edgestatus.Set(GraphId(555, 2, 55555), EdgeSet::kTemporary, 5, tile);
  edgestatus.Set(GraphId(555, 3, 55555), EdgeSet::kTemporary, 6, tile);
  edgestatus.Set(GraphId(555, 1, 1), EdgeSet::kPermanent, 7, tile);
  edgestatus.Set(GraphId(555, 2, 1), EdgeSet::kPermanent, 8, tile);
  edgestatus.Set(GraphId(555, 3, 1), EdgeSet::kPermanent, 9, tile);

  // Test various get
  TryGet(edgestatus, GraphId(555, 1, 100100), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 2, 100100), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 3, 100100), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 1, 55555), EdgeSet::kTemporary);
  TryGet(edgestatus, GraphId(555, 2, 55555), EdgeSet::kTemporary);
  TryGet(edgestatus, GraphId(555, 3, 55555), EdgeSet::kTemporary);
  TryGet(edgestatus, GraphId(555, 1, 1), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 2, 1), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 3, 1), EdgeSet::kPermanent);
  TryGet(edgestatus, GraphId(555, 1, 2), EdgeSet::kUnreachedOrReset);

  // Clear and make sure all status are kUnreachedOrReset
  edgestatus.clear();
  TryGet(edgestatus, GraphId(555, 1, 100100), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 2, 100100), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 3, 100100), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 1, 55555), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 2, 55555), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 3, 55555), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 1, 1), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 2, 1), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 3, 1), EdgeSet::kUnreachedOrReset);
}

TEST(EdgeStatus, BlockBoundaries) {
  EdgeStatus edgestatus;

  GraphTileHeader header;
  header.set_directededgecount(3000);
  test_tile* tt = new test_tile;
  tt->header_ = &header;
  graph_tile_ptr tile{tt};

  // a node's edges can straddle two blocks
  EdgeStatusTile& statuses = edgestatus.GetTile(GraphId(555, 1, 1020), tile);
  for (uint32_t id = 1020; id < 1030; ++id) {
    statuses[id] = {EdgeSet::kTemporary, id};
  }
  for (uint32_t id = 1020; id < 1030; ++id) {
    EdgeStatusInfo r = edgestatus.Get(GraphId(555, 1, id));
    EXPECT_EQ(r.set(), EdgeSet::kTemporary);
    EXPECT_EQ(r.index(), id);
  }

  // untouched blocks read as unreached, including the partial last one
  TryGet(edgestatus, GraphId(555, 1, 0), EdgeSet::kUnreachedOrReset);
  TryGet(edgestatus, GraphId(555, 1, 2999), EdgeSet::kUnreachedOrReset);
  edgestatus.Set(GraphId(555, 1, 2999), EdgeSet::kPermanent, 7, tile);
  TryGet(edgestatus, GraphId(555, 1, 2999), EdgeSet::kPermanent);
}

} // namespace

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
