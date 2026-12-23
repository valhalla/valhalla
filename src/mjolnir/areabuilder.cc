#include "baldr/graphconstants.h"
#include "midgard/aabb2.h"
#include "midgard/logging.h"
#include "midgard/point2.h"
#include "midgard/polyline2.h"
#include "midgard/sequence.h"
#include "midgard/util.h"
#include "mjolnir/areabuilder.h"
#include "mjolnir/osmnode.h"
#include "mjolnir/osmway.h"
#include "mjolnir/util.h"
#include "scoped_timer.h"

#include <boost/algorithm/string/trim.hpp>
#include <geos_c.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

constexpr double kMinAreaSquareMeters = 100.0;
constexpr double kDensifyToleranceMeters = 4.0;
constexpr double kSimplifyToleranceMeters = 1.5;
// TODO: an entrance is a vertex of the polygon, so its distance to it should ideally
// be zero. this is a margin against the floating point error accumulated through the
// projection and GEOS; the exact value is worth revisiting.
constexpr double kEntranceToleranceMeters = 0.01;
constexpr float kTraversalSpeedKph = 12.0f;
constexpr double kEntranceGroupingMeters = 3.0;
constexpr double kGridCellDegrees = 0.005;
constexpr int64_t kMaxGridSpan = 64;

namespace {
using namespace valhalla;

// can two points be joined by a straight segment that stays inside the polygon?
bool visible_within(const GEOSPreparedGeometry* prepared,
                    const midgard::Point2d& a,
                    const midgard::Point2d& b) {
  GEOSCoordSequence* seq = GEOSCoordSeq_create(2, 2);
  GEOSCoordSeq_setXY(seq, 0, a.x(), a.y());
  GEOSCoordSeq_setXY(seq, 1, b.x(), b.y());
  GEOSGeometry* segment = GEOSGeom_createLineString(seq);
  const bool visible = segment && GEOSPreparedCovers(prepared, segment) == 1;
  if (segment) {
    GEOSGeom_destroy(segment);
  }
  return visible;
}

struct LevelInfo {
  uint32_t level_index = 0;
  uint32_t level_ref_index = 0;
  int8_t layer = 0;
};

struct LevelSpec {
  std::vector<std::pair<float, float>> ranges;
  std::vector<std::string> tokens;
};

LevelSpec parse_level_spec(const std::string& value) {
  LevelSpec spec;
  if (value.empty()) {
    spec.ranges.emplace_back(0.0f, 0.0f);
    return spec;
  }

  for (auto token : mjolnir::GetTagTokens(value)) {
    boost::algorithm::trim(token);
    if (token.empty()) {
      continue;
    }
    const size_t dash_pos = token.find('-', 1);
    if (dash_pos != std::string::npos) {
      std::string lo_str = token.substr(0, dash_pos);
      std::string hi_str = token.substr(dash_pos + 1);
      boost::algorithm::trim(lo_str);
      boost::algorithm::trim(hi_str);
      try {
        const float lo = midgard::to_float(lo_str);
        const float hi = midgard::to_float(hi_str);
        if (lo <= hi) {
          spec.ranges.emplace_back(lo, hi);
          continue;
        }
      } catch (...) {
      }
    } else {
      try {
        const float level = midgard::to_float(token);
        spec.ranges.emplace_back(level, level);
        continue;
      } catch (...) {
      }
    }
    spec.tokens.push_back(std::move(token));
  }

  if (spec.ranges.empty() && spec.tokens.empty()) {
    spec.ranges.emplace_back(0.0f, 0.0f);
  }
  return spec;
}

bool level_ref_overlap(const mjolnir::OSMData& osmdata, uint32_t a_index, uint32_t b_index) {
  // level:ref has no universal default value across regions, so only reject when both specify it.
  if (a_index == 0 || b_index == 0 || a_index == b_index) {
    return true;
  }
  auto a_tokens = mjolnir::GetTagTokens(osmdata.name_offset_map.name(a_index));
  auto b_tokens = mjolnir::GetTagTokens(osmdata.name_offset_map.name(b_index));
  for (auto& a : a_tokens) {
    boost::algorithm::trim(a);
    if (a.empty()) {
      continue;
    }
    for (auto& b : b_tokens) {
      boost::algorithm::trim(b);
      if (a == b) {
        return true;
      }
    }
  }
  return false;
}

bool levels_compatible(const LevelInfo& a, const LevelInfo& b, const mjolnir::OSMData& osmdata) {
  // When both sides specify an explicit `level` tag, treat `level` (and `level:ref`)
  // as authoritative — e.g. multi-level station halls often tag `layer=2` on the area
  // while connected `level=1` / `level=0;1` ways omit `layer` or use `layer=1`/`3`.
  if (a.level_index == 0 || b.level_index == 0) {
    if (a.layer != b.layer) {
      return false;
    }
  }
  if (a.level_index != b.level_index) {
    const std::string a_str = a.level_index == 0 ? "" : osmdata.name_offset_map.name(a.level_index);
    const std::string b_str = b.level_index == 0 ? "" : osmdata.name_offset_map.name(b.level_index);
    const LevelSpec a_spec = parse_level_spec(a_str);
    const LevelSpec b_spec = parse_level_spec(b_str);

    bool overlap = false;
    for (const auto& ar : a_spec.ranges) {
      for (const auto& br : b_spec.ranges) {
        if (ar.first <= br.second && br.first <= ar.second) {
          overlap = true;
          break;
        }
      }
      if (overlap) {
        break;
      }
    }
    if (!overlap) {
      for (const auto& at : a_spec.tokens) {
        for (const auto& bt : b_spec.tokens) {
          if (at == bt) {
            overlap = true;
            break;
          }
        }
        if (overlap) {
          break;
        }
      }
    }
    if (!overlap) {
      return false;
    }
  }
  return level_ref_overlap(osmdata, a.level_ref_index, b.level_ref_index);
}

void collect_interior_crossing_endpoints(const GEOSGeometry* geometry,
                                         const GEOSPreparedGeometry* prepared_poly,
                                         std::vector<midgard::Point2d>& endpoints) {
  if (!geometry) {
    return;
  }
  const int geom_type = GEOSGeomTypeId(geometry);
  if (geom_type == GEOS_LINESTRING) {
    const GEOSCoordSequence* seq = GEOSGeom_getCoordSeq(geometry);
    unsigned int size = 0;
    if (!seq || GEOSCoordSeq_getSize(seq, &size) != 1 || size < 2) {
      return;
    }
    for (unsigned int i = 0; i + 1 < size; ++i) {
      double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
      if (GEOSCoordSeq_getXY(seq, i, &x0, &y0) != 1 ||
          GEOSCoordSeq_getXY(seq, i + 1, &x1, &y1) != 1) {
        continue;
      }
      GEOSGeometry* mid = GEOSGeom_createPointFromXY(0.5 * (x0 + x1), 0.5 * (y0 + y1));
      const bool inside = mid && GEOSPreparedContains(prepared_poly, mid) == 1;
      if (mid) {
        GEOSGeom_destroy(mid);
      }
      if (inside) {
        endpoints.emplace_back(x0, y0);
        endpoints.emplace_back(x1, y1);
      }
    }
    return;
  }
  if (geom_type == GEOS_MULTILINESTRING || geom_type == GEOS_GEOMETRYCOLLECTION) {
    const int num_geometries = GEOSGetNumGeometries(geometry);
    for (int i = 0; i < num_geometries; ++i) {
      collect_interior_crossing_endpoints(GEOSGetGeometryN(geometry, i), prepared_poly, endpoints);
    }
  }
}

std::pair<int64_t, int64_t> point_key(const midgard::Point2d& p) {
  return std::make_pair(std::llround(p.x() * 1000.0), std::llround(p.y() * 1000.0));
}

int32_t to_grid_cell(double coord) {
  return static_cast<int32_t>(std::floor(coord / kGridCellDegrees));
}

uint64_t grid_cell_key(int32_t cx, int32_t cy) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(cx)) << 32) | static_cast<uint32_t>(cy);
}
/**
 * Computes the medial axis of a polygon. Densifies the boundary,
 * builds a Voronoi diagram of the vertices, keeps the edges inside the
 * polygon, prunes the branches reaching toward the corners, and stitches the
 * survivors into chains. The polygon is expected in a local metric projection.
 */
std::vector<std::vector<midgard::Point2d>> GenerateMedialAxis(const GEOSGeometry* polygon) {

  // densify the polygon boundary so the voronoi diagram has enough points
  GEOSGeometry* densified = GEOSDensify(polygon, kDensifyToleranceMeters);
  if (!densified) {
    return {};
  }

  // compute the voronoi diagram using the densified polygon vertices
  GEOSGeometry* voronoi = GEOSVoronoiDiagram(densified, nullptr, 0.0, GEOS_VORONOI_ONLY_EDGES);
  if (!voronoi) {
    GEOSGeom_destroy(densified);
    return {};
  }

  int num_voronoi_edges = GEOSGetNumGeometries(voronoi);

  // keep only the voronoi edges that fall completely inside the polygon
  const GEOSPreparedGeometry* prepared = GEOSPrepare(polygon);
  std::vector<GEOSGeometry*> medial_edges;
  for (int i = 0; i < num_voronoi_edges; ++i) {
    const GEOSGeometry* edge = GEOSGetGeometryN(voronoi, i);
    if (GEOSPreparedContains(prepared, edge) == 1) {
      medial_edges.push_back(GEOSGeom_clone(edge));
    }
  }
  GEOSPreparedGeom_destroy(prepared);

  // round the coordinates so that vertices that are the same point share a key
  auto vertex_key = [](double x, double y) {
    return std::make_pair(std::llround(x * 1000.0), std::llround(y * 1000.0));
  };

  std::map<std::pair<int64_t, int64_t>, int> vertex_ids;
  std::vector<midgard::Point2d> vertex_coords;

  // lambda function to set and return the id of a vertex from its coords
  auto get_vertex_id = [&](const std::pair<int64_t, int64_t>& key, double x, double y) {
    auto it = vertex_ids.find(key);
    if (it != vertex_ids.end()) {
      return it->second;
    }
    int id = static_cast<int>(vertex_ids.size());
    vertex_ids.emplace(key, id);
    vertex_coords.push_back({x, y});
    return id;
  };
  // segments are pairs of vertex ids, seen dedups them
  // since an undirected segment is the same in both directions
  std::vector<std::pair<int, int>> segments;
  std::set<std::pair<int, int>> seen;

  // iterate through the edges, to fill segments vector with vertices ids
  for (const GEOSGeometry* edge : medial_edges) {
    const GEOSCoordSequence* seq = GEOSGeom_getCoordSeq(edge);
    unsigned int num_points = 0;
    GEOSCoordSeq_getSize(seq, &num_points);
    // itarate points in a edge in pairs
    for (unsigned int p = 0; p + 1 < num_points; ++p) {
      double x1, y1, x2, y2;
      GEOSCoordSeq_getXY(seq, p, &x1, &y1);
      GEOSCoordSeq_getXY(seq, p + 1, &x2, &y2);
      const auto k1 = vertex_key(x1, y1);
      const auto k2 = vertex_key(x2, y2);
      if (k1 == k2) {
        continue;
      }
      const int v1 = get_vertex_id(k1, x1, y1);
      const int v2 = get_vertex_id(k2, x2, y2);
      // dedup, an undirected segment is the same in both directions
      const auto key = std::minmax(v1, v2);
      if (!seen.emplace(key.first, key.second).second) {
        continue;
      }
      segments.push_back({v1, v2});
    }
  }

  // incident segments of each vertex, the degrees are computed once and never updated
  std::vector<std::vector<int>> incident(vertex_ids.size());
  for (size_t s = 0; s < segments.size(); ++s) {
    incident[segments[s].first].push_back(static_cast<int>(s));
    incident[segments[s].second].push_back(static_cast<int>(s));
  }

  // a vertex is important if it is not a pass through vertex
  auto is_important = [&](int v) { return incident[v].size() != 2; };

  // prune the branches, walk from each degree 1 vertex until a fork is reached
  std::vector<bool> removed(segments.size(), false);
  for (size_t v = 0; v < incident.size(); ++v) {
    if (incident[v].size() != 1) {
      continue;
    }
    int current_vertex = static_cast<int>(v);
    int current_segment = incident[v].front();
    while (true) {
      removed[current_segment] = true;
      const auto& seg = segments[current_segment];
      const int next_vertex = (seg.first == current_vertex) ? seg.second : seg.first;
      // stop at a fork, continue at degree 2 vertex
      if (is_important(next_vertex)) {
        break;
      }
      // keep walking along the branch
      int next_segment = -1;
      for (int s : incident[next_vertex]) {
        if (s != current_segment) {
          next_segment = s;
          break;
        }
      }
      if (next_segment == -1 || removed[next_segment]) {
        break;
      }
      current_vertex = next_vertex;
      current_segment = next_segment;
    }
  }

  // stitch the surviving segments into chains, cutting at forks and endpoints
  std::vector<bool> used(segments.size(), false);
  std::vector<std::vector<midgard::Point2d>> chains;

  // TODO: this duplicates the pruning walk above, they differ only in whether they
  // mark segments removed or collect their coordinates. could be unified.
  //
  // walks a chain from an important vertex until it reaches another one
  auto walk_chain = [&](int start_vertex, int start_segment) {
    std::vector<midgard::Point2d> chain;
    chain.push_back(vertex_coords[start_vertex]);
    // similar logic as the prune, but instead of removing, collecting
    int current_vertex = start_vertex;
    int current_segment = start_segment;
    while (true) {
      used[current_segment] = true;
      const auto& seg = segments[current_segment];
      const int next_vertex = (seg.first == current_vertex) ? seg.second : seg.first;
      chain.push_back(vertex_coords[next_vertex]);
      if (is_important(next_vertex)) {
        break;
      }
      // pass through vertex, keep walking through the other segment
      int next_segment = -1;
      for (int s : incident[next_vertex]) {
        if (s != current_segment && !removed[s] && !used[s]) {
          next_segment = s;
          break;
        }
      }
      if (next_segment == -1) {
        break;
      }
      current_vertex = next_vertex;
      current_segment = next_segment;
    }
    return chain;
  };

  // start the chains from the important vertices
  for (size_t v = 0; v < incident.size(); ++v) {
    if (!is_important(static_cast<int>(v))) {
      continue;
    }
    for (int s : incident[v]) {
      if (removed[s] || used[s]) {
        continue;
      }
      chains.push_back(walk_chain(static_cast<int>(v), s));
    }
  }

  // any segment still unused belongs to a cycle with no important vertices
  for (size_t s = 0; s < segments.size(); ++s) {
    if (removed[s] || used[s]) {
      continue;
    }
    chains.push_back(walk_chain(segments[s].first, static_cast<int>(s)));
  }

  // On symmetric polygons (e.g. a square or regular polygon), every Voronoi edge
  // leads to a degree-1 corner vertex so branch pruning removes the entire tree.
  // Keep a single hub vertex so entrances can still connect through the interior.
  if (chains.empty()) {
    if (!incident.empty()) {
      size_t best_v = 0;
      for (size_t v = 1; v < incident.size(); ++v) {
        if (incident[v].size() > incident[best_v].size()) {
          best_v = v;
        }
      }
      chains.push_back({vertex_coords[best_v]});
    } else if (GEOSGeometry* surface_pt = GEOSPointOnSurface(polygon)) {
      double x = 0.0, y = 0.0;
      if (GEOSGeomGetX(surface_pt, &x) == 1 && GEOSGeomGetY(surface_pt, &y) == 1) {
        chains.push_back({{x, y}});
      }
      GEOSGeom_destroy(surface_pt);
    }
  }

  // clean up the kept edges
  for (GEOSGeometry* edge : medial_edges) {
    GEOSGeom_destroy(edge);
  }
  GEOSGeom_destroy(voronoi);
  GEOSGeom_destroy(densified);
  return chains;
}

/**
 * Turns each traversal line into an OSMWay plus its OSMWayNodes, appending them to
 * the ways and way_nodes files so ConstructEdges picks them up like any other way.
 */
void materialise_traversals(
    const std::vector<std::vector<std::pair<uint64_t, midgard::PointLL>>>& traversal_lines,
    const std::unordered_set<uint64_t>& real_node_ids,
    uint32_t name_index,
    const LevelInfo& area_level,
    const mjolnir::OSMData& osmdata,
    uint64_t& next_synthetic_way_id,
    midgard::sequence<mjolnir::OSMWay>& ways,
    midgard::sequence<mjolnir::OSMWayNode>& way_nodes) {

  // a node shared by more than one line is a junction, and so is every line end
  std::unordered_map<uint64_t, uint32_t> node_use_count;
  for (const auto& line : traversal_lines) {
    for (const auto& [node_id, ll] : line) {
      ++node_use_count[node_id];
    }
  }

  for (const auto& line : traversal_lines) {
    // where this way will land in the file, which is what its nodes reference
    const uint32_t way_index = static_cast<uint32_t>(ways.size());
    // TODO: entrance nodes and restored-perimeter ways get generic pedestrian
    // attributes instead of preserving their original OSM tags. Re-emitting an
    // entrance from scratch loses whatever the real node had; a proper fix would
    // look up the original and merge, rather than overwrite.
    for (size_t i = 0; i < line.size(); ++i) {
      const auto& [node_id, ll] = line[i];
      mjolnir::OSMNode osm_node{node_id};
      osm_node.set_latlng(ll.lng(), ll.lat());
      osm_node.set_synthetic(real_node_ids.count(node_id) == 0);
      osm_node.set_access(baldr::kPedestrianAccess | baldr::kWheelchairAccess);
      osm_node.intersection_ = i == 0 || i == line.size() - 1 || node_use_count[node_id] > 1;

      way_nodes.push_back({osm_node, way_index, static_cast<uint32_t>(i)});
    }
    // TODO: the traversal ways get hardcoded attributes (service road class, footway
    // use, fixed speed). Ideally they'd inherit the area's own attributes, so the
    // crossing reflects what the square is actually like instead of a generic footway.
    mjolnir::OSMWay w{next_synthetic_way_id++};
    w.set_node_count(line.size());
    w.set_road_class(baldr::RoadClass::kServiceOther);
    w.set_use(baldr::Use::kFootway);
    w.set_speed(kTraversalSpeedKph);
    w.set_pedestrian_forward(true);
    w.set_pedestrian_backward(true);
    if (name_index != 0) {
      w.set_name_index(name_index);
    }
    if (area_level.level_index != 0) {
      w.set_level_index(area_level.level_index);
      w.set_multiple_levels(osmdata.name_offset_map.name(area_level.level_index).length() > 2);
    }
    if (area_level.level_ref_index != 0) {
      w.set_level_ref_index(area_level.level_ref_index);
    }
    if (area_level.layer != 0) {
      w.set_layer(area_level.layer);
    }
    ways.push_back(w);
  }
}
} // namespace
namespace valhalla {
namespace mjolnir {

void AreaBuilder::BuildAreas(const boost::property_tree::ptree& /*pt*/,
                             const std::string& ways_file,
                             const std::string& way_nodes_file,
                             OSMData& osmdata) {
  SCOPED_TIMER();

  // way_id > relation_id, to know which relation each area way belongs to
  std::unordered_multimap<uint64_t, uint64_t> way_to_relation;
  way_to_relation.reserve(osmdata.area_relations.size());
  // level metadata per area id (relation tags take precedence over member way tags)
  std::unordered_map<uint64_t, LevelInfo> area_levels;
  for (const auto& entry : osmdata.area_relations) {
    way_to_relation.emplace(entry.second.way_id, entry.first);
    auto& info = area_levels[entry.first];
    if (info.level_index == 0 && entry.second.level_index != 0) {
      info.level_index = entry.second.level_index;
    }
    if (info.level_ref_index == 0 && entry.second.level_ref_index != 0) {
      info.level_ref_index = entry.second.level_ref_index;
    }
    if (info.layer == 0 && entry.second.layer != 0) {
      info.layer = entry.second.layer;
    }
  }

  midgard::sequence<OSMWay> ways(ways_file, false);
  midgard::sequence<OSMWayNode> way_nodes(way_nodes_file, false);
  size_t skipped_entrances = 0;

  // the following maps are all keyed by area id: the relation id when the area comes
  // from a multipolygon relation, or the way id when it is a simple closed way.
  //
  // the shape of each member way, one point list per way
  std::unordered_map<uint64_t, std::vector<std::vector<midgard::PointLL>>> area_ways;
  // the perimeter nodes that are shared with other ways, the entrance candidates
  std::unordered_map<uint64_t, std::vector<std::pair<uint64_t, midgard::PointLL>>> area_shared_nodes;
  // the name index of the area, inherited by the traversals we generate for it
  std::unordered_map<uint64_t, uint32_t> area_name_indices;
  // where the area's ways live in the ways file, so we can edit them later
  std::unordered_map<uint64_t, std::vector<size_t>> area_way_indices;
  // avoid adding the same way twice to an area (e.g. a closed area=yes way emitted by
  // ParseWays that is also a member way emitted again by ParseAreaWays)
  std::set<std::pair<uint64_t, uint64_t>> seen_area_way_ids;
  // bounding box of each area for fast spatial lookup of overlapping pedestrian ways
  std::unordered_map<uint64_t, midgard::AABB2<midgard::PointLL>> area_bboxes;

  // where each compatible pedestrian way's nodes live in the way_nodes file
  struct WaySpan {
    size_t first_index;
    size_t last_index;
  };
  // perimeter node id -> area ids touching it
  std::unordered_multimap<uint64_t, uint64_t> area_perimeter_node_to_areas;
  // area id -> perimeter node ids shared with at least one level-compatible pedestrian way
  std::unordered_map<uint64_t, std::unordered_set<uint64_t>> area_entrances;
  // area id -> level-compatible pedestrian ways that touch or overlap the area
  std::unordered_map<uint64_t, std::vector<WaySpan>> area_candidate_ways;

  // first pass for areas, collect each area's shape, level tags, bbox, and perimeter nodes.
  size_t current_way_node_index = 0;
  while (current_way_node_index < way_nodes.size()) {
    auto way_node = *way_nodes[current_way_node_index];
    const auto way = *ways[way_node.way_index];
    const auto first_way_node_index = current_way_node_index;
    const auto last_way_node_index =
        first_way_node_index + way.node_count() - way_node.way_shape_node_index - 1;

    if (way.area()) {

      auto build_shape = [&](uint64_t area_key) {
        // TODO: this takes the name from the member way, which is right for areas that
        // are a single closed way but wrong for relations: there the name lives on the
        // relation itself, not on its members, so relation-based areas either inherit a
        // member's name or end up unnamed. Carrying the relation name through
        // area_relations would fix it.
        if (way.name_index() != 0) {
          area_name_indices[area_key] = way.name_index();
        }
        auto& level_info = area_levels[area_key];
        if (level_info.level_index == 0 && way.level_index() != 0) {
          level_info.level_index = way.level_index();
        }
        if (level_info.level_ref_index == 0 && way.level_ref_index() != 0) {
          level_info.level_ref_index = way.level_ref_index();
        }
        if (level_info.layer == 0 && way.layer() != 0) {
          level_info.layer = way.layer();
        }
        if (!seen_area_way_ids.emplace(area_key, way.way_id()).second) {
          return;
        }
        area_way_indices[area_key].push_back(way_node.way_index);
        std::vector<midgard::PointLL> shape;
        for (auto node_idx = first_way_node_index; node_idx <= last_way_node_index; node_idx++) {
          const auto& node = (*way_nodes[node_idx]).node;
          const auto ll = node.latlng();
          shape.push_back(ll);
          if (ll.IsValid()) {
            auto bbox_it = area_bboxes.find(area_key);
            if (bbox_it == area_bboxes.end()) {
              area_bboxes.emplace(area_key, midgard::AABB2<midgard::PointLL>(ll, ll));
            } else {
              bbox_it->second.Expand(ll);
            }
          }
          if (node.intersection()) {
            area_shared_nodes[area_key].push_back({node.osmid_, ll});
            area_perimeter_node_to_areas.emplace(node.osmid_, area_key);
          }
        }
        area_ways[area_key].push_back(std::move(shape));
      };

      auto range = way_to_relation.equal_range(way.way_id());

      if (range.first == range.second) {
        build_shape(way.way_id());
      }
      for (auto relation_it = range.first; relation_it != range.second; ++relation_it) {
        build_shape(relation_it->second);
      }
    }
    current_way_node_index = last_way_node_index + 1;
  }

  // index area bounding boxes in a coarse grid so finding overlapping ways stays fast
  std::unordered_map<uint64_t, std::vector<uint64_t>> area_grid;
  for (const auto& [area_id, bbox] : area_bboxes) {
    const int64_t min_cx = to_grid_cell(bbox.minx());
    const int64_t max_cx = to_grid_cell(bbox.maxx());
    const int64_t min_cy = to_grid_cell(bbox.miny());
    const int64_t max_cy = to_grid_cell(bbox.maxy());
    if (max_cx - min_cx > kMaxGridSpan || max_cy - min_cy > kMaxGridSpan) {
      continue;
    }
    for (int64_t cx = min_cx; cx <= max_cx; ++cx) {
      for (int64_t cy = min_cy; cy <= max_cy; ++cy) {
        area_grid[grid_cell_key(static_cast<int32_t>(cx), static_cast<int32_t>(cy))]
            .push_back(area_id);
      }
    }
  }

  // second pass over all non-area pedestrian ways, matching them to level-compatible
  // areas via shared perimeter nodes or overlapping bounding boxes
  current_way_node_index = 0;
  while (current_way_node_index < way_nodes.size()) {
    auto way_node = *way_nodes[current_way_node_index];
    const auto way = *ways[way_node.way_index];
    const auto first_way_node_index = current_way_node_index;
    const auto last_way_node_index =
        first_way_node_index + way.node_count() - way_node.way_shape_node_index - 1;

    if (!way.area() && (way.pedestrian_forward() || way.pedestrian_backward())) {
      const LevelInfo way_level{way.level_index(), way.level_ref_index(), way.layer()};
      std::unordered_set<uint64_t> matched_areas;
      bool has_valid_bbox = false;
      midgard::AABB2<midgard::PointLL> way_bbox;
      for (auto node_idx = first_way_node_index; node_idx <= last_way_node_index; node_idx++) {
        const auto& node = (*way_nodes[node_idx]).node;
        const auto ll = node.latlng();
        if (ll.IsValid()) {
          if (!has_valid_bbox) {
            way_bbox = midgard::AABB2<midgard::PointLL>(ll, ll);
            has_valid_bbox = true;
          } else {
            way_bbox.Expand(ll);
          }
        }
        if (node.intersection()) {
          auto area_range = area_perimeter_node_to_areas.equal_range(node.osmid_);
          for (auto it = area_range.first; it != area_range.second; ++it) {
            const uint64_t area_id = it->second;
            if (levels_compatible(area_levels[area_id], way_level, osmdata)) {
              area_entrances[area_id].insert(node.osmid_);
              if (matched_areas.insert(area_id).second) {
                area_candidate_ways[area_id].push_back({first_way_node_index, last_way_node_index});
              }
            }
          }
        }
      }
      if (has_valid_bbox && !area_grid.empty()) {
        const int64_t min_cx = to_grid_cell(way_bbox.minx());
        const int64_t max_cx = to_grid_cell(way_bbox.maxx());
        const int64_t min_cy = to_grid_cell(way_bbox.miny());
        const int64_t max_cy = to_grid_cell(way_bbox.maxy());
        if (max_cx - min_cx <= kMaxGridSpan && max_cy - min_cy <= kMaxGridSpan) {
          for (int64_t cx = min_cx; cx <= max_cx; ++cx) {
            for (int64_t cy = min_cy; cy <= max_cy; ++cy) {
              auto grid_it = area_grid.find(
                  grid_cell_key(static_cast<int32_t>(cx), static_cast<int32_t>(cy)));
              if (grid_it == area_grid.end()) {
                continue;
              }
              for (const uint64_t area_id : grid_it->second) {
                if (matched_areas.count(area_id)) {
                  continue;
                }
                const auto bbox_it = area_bboxes.find(area_id);
                if (bbox_it == area_bboxes.end() || !bbox_it->second.Intersects(way_bbox)) {
                  continue;
                }
                if (levels_compatible(area_levels[area_id], way_level, osmdata)) {
                  matched_areas.insert(area_id);
                  area_candidate_ways[area_id].push_back(
                      {first_way_node_index, last_way_node_index});
                }
              }
            }
          }
        }
      }
    }
    current_way_node_index = last_way_node_index + 1;
  }

  // with the areas and the pedestrian ways touching them collected, assemble each
  // area's polygons, generate a traversal skeleton along their medial axis, connect
  // the entrances to it, and materialise the result as routable ways
  initGEOS(nullptr, nullptr);

  uint64_t next_synthetic_osm_id = osmdata.max_way_id + 1;
  uint64_t next_synthetic_node_id = osmdata.max_node_id + 1;
  std::unordered_set<uint64_t> restored_way_ids;
  for (const auto& [area_id, shapes] : area_ways) {
    if (shapes.empty() || shapes.front().empty()) {
      continue;
    }

    const LevelInfo area_level =
        area_levels.count(area_id) ? area_levels[area_id] : LevelInfo{};

    // the perimeter nodes of this area that a level-compatible pedestrian way also
    // passes through, deduped since a node can appear in several member ways
    std::vector<std::pair<uint64_t, midgard::PointLL>> entrances;
    std::unordered_set<uint64_t> seen_entrances;
    auto shared_it = area_shared_nodes.find(area_id);
    auto entrance_set_it = area_entrances.find(area_id);
    if (shared_it != area_shared_nodes.end() && entrance_set_it != area_entrances.end()) {
      for (const auto& [node_id, ll] : shared_it->second) {
        if (entrance_set_it->second.count(node_id) && seen_entrances.insert(node_id).second) {
          entrances.push_back({node_id, ll});
        }
      }
    }
    auto candidates_it = area_candidate_ways.find(area_id);
    if (entrances.empty() && (candidates_it == area_candidate_ways.end() ||
                              candidates_it->second.empty())) {
      continue;
    }

    // reference point for the local projection, first point of the first way
    const midgard::PointLL center = shapes.front().front();
    const midgard::AzimuthalEquidistant projection(center);

    // project the entrances to meters and build a GEOS point for each one
    std::vector<std::pair<uint64_t, midgard::Point2d>> entrances_m;
    entrances_m.reserve(entrances.size());
    std::vector<GEOSGeometry*> entrance_points;
    entrance_points.reserve(entrances.size());
    for (const auto& [node_id, entrance] : entrances) {
      const midgard::Point2d p = projection.project(entrance);
      entrances_m.push_back({node_id, p});
      entrance_points.push_back(GEOSGeom_createPointFromXY(p.x(), p.y()));
    }

    // project each way to meters and create a GEOS line for each one
    std::vector<GEOSGeometry*> lines;
    for (const auto& shape : shapes) {
      if (shape.size() < 2) {
        continue;
      }
      // sequence of meter coords of the nodes of a way
      GEOSCoordSequence* seq = GEOSCoordSeq_create(shape.size(), 2);
      for (size_t i = 0; i < shape.size(); i++) {
        const midgard::Point2d p = projection.project(shape[i]);
        GEOSCoordSeq_setXY(seq, i, p.x(), p.y());
      }
      // create a line with these points
      GEOSGeometry* line = GEOSGeom_createLineString(seq);
      if (line) {
        lines.push_back(line);
      }
    }
    if (lines.empty()) {
      build_stats::get().increment(build_stats::kFailedPedestrianAreas);
      for (GEOSGeometry* point : entrance_points) {
        GEOSGeom_destroy(point);
      }
      continue;
    }
    // with the lines we created, returns a collection of polygons
    GEOSGeometry* polygons = GEOSPolygonize_valid(lines.data(), lines.size());
    int num_polygons = polygons ? GEOSGetNumGeometries(polygons) : 0;

    // keep the polygons that are not filling a hole of another polygon
    std::vector<GEOSGeometry*> final_polygons;
    final_polygons.reserve(num_polygons);
    for (int i = 0; i < num_polygons; ++i) {
      final_polygons.push_back(GEOSGeom_clone(GEOSGetGeometryN(polygons, i)));
    }

    // the area had reachable entrances and closed ways but nothing polygonized
    if (final_polygons.empty()) {
      build_stats::get().increment(build_stats::kFailedPedestrianAreas);
    }

    LOG_DEBUG("area " + std::to_string(area_id) + ": " + std::to_string(lines.size()) + " ways -> " +
              std::to_string(final_polygons.size()) + " polygon(s)");

    bool generated_any = false;
    bool restore_perimeter = false;
    for (GEOSGeometry* poly : final_polygons) {
      double area = 0;
      GEOSArea(poly, &area);
      // skip areas that are too small to be worth routing through
      if (area < kMinAreaSquareMeters) {
        restore_perimeter = true;
        continue;
      }

      // a relation can hold several polygons, so keep the entrances lying on this one
      std::vector<std::pair<uint64_t, midgard::Point2d>> poly_entrances;
      for (size_t i = 0; i < entrance_points.size(); ++i) {
        double distance = 0;
        GEOSDistance(poly, entrance_points[i], &distance);
        if (distance < kEntranceToleranceMeters) {
          poly_entrances.push_back(entrances_m[i]);
        }
      }

      const GEOSPreparedGeometry* prepared_poly = GEOSPrepare(poly);
      if (!prepared_poly) {
        continue;
      }

      // Preserve level-compatible pedestrian ways inside the polygon and collect their
      // interior nodes (plus interior-crossing segments without shared nodes) so the
      // synthetic medial-axis network complements them instead of skipping the area.
      std::vector<std::tuple<uint64_t, midgard::Point2d, size_t>> internal_nodes;
      std::unordered_set<uint64_t> seen_internal_nodes;
      struct CrossingConnector {
        uint64_t external_id;
        midgard::Point2d external_point;
        midgard::Point2d boundary_point;
        size_t way_node_index;
      };
      std::vector<CrossingConnector> crossing_connectors;
      std::set<std::pair<uint64_t, std::pair<int64_t, int64_t>>> seen_crossings;

      if (candidates_it != area_candidate_ways.end()) {
        for (const auto& span : candidates_it->second) {
          // cache inside/outside status per node of this way
          const size_t node_count = span.last_index - span.first_index + 1;
          std::vector<midgard::Point2d> pts(node_count);
          std::vector<bool> strictly_inside(node_count, false);
          std::vector<bool> strictly_outside(node_count, false);
          for (size_t k = 0; k < node_count; ++k) {
            const auto& node = (*way_nodes[span.first_index + k]).node;
            pts[k] = projection.project(node.latlng());
            GEOSGeometry* pt = GEOSGeom_createPointFromXY(pts[k].x(), pts[k].y());
            if (!pt) {
              continue;
            }
            if (GEOSPreparedContains(prepared_poly, pt) == 1) {
              strictly_inside[k] = true;
              if (seen_internal_nodes.insert(node.osmid_).second) {
                internal_nodes.emplace_back(node.osmid_, pts[k], span.first_index + k);
              }
            } else {
              double distance = 0.0;
              GEOSDistance(poly, pt, &distance);
              if (distance >= kEntranceToleranceMeters) {
                strictly_outside[k] = true;
              }
            }
            GEOSGeom_destroy(pt);
          }

          // detect compatible segments that cross the polygon interior with both
          // endpoints strictly outside (no shared boundary node and no interior node)
          for (size_t k = 0; k + 1 < node_count; ++k) {
            if (!strictly_outside[k] || !strictly_outside[k + 1]) {
              continue;
            }
            GEOSCoordSequence* seq = GEOSCoordSeq_create(2, 2);
            GEOSCoordSeq_setXY(seq, 0, pts[k].x(), pts[k].y());
            GEOSCoordSeq_setXY(seq, 1, pts[k + 1].x(), pts[k + 1].y());
            GEOSGeometry* segment = GEOSGeom_createLineString(seq);
            if (!segment) {
              continue;
            }
            GEOSGeometry* intersection = GEOSIntersection(poly, segment);
            GEOSGeom_destroy(segment);
            if (!intersection) {
              continue;
            }
            std::vector<midgard::Point2d> hit_points;
            collect_interior_crossing_endpoints(intersection, prepared_poly, hit_points);
            GEOSGeom_destroy(intersection);
            if (hit_points.empty()) {
              continue;
            }
            // connect each outside endpoint to its nearest boundary hit so the
            // connector follows the existing way without crossing the polygon or holes
            for (const size_t end_k : {k, k + 1}) {
              const auto& ext_pt = pts[end_k];
              size_t best_hit = 0;
              double best_dist_sq = std::numeric_limits<double>::max();
              for (size_t h = 0; h < hit_points.size(); ++h) {
                const double d_sq = ext_pt.DistanceSquared(hit_points[h]);
                if (d_sq < best_dist_sq) {
                  best_dist_sq = d_sq;
                  best_hit = h;
                }
              }
              const uint64_t ext_id = (*way_nodes[span.first_index + end_k]).node.osmid_;
              if (seen_crossings.emplace(ext_id, point_key(hit_points[best_hit])).second) {
                crossing_connectors.push_back(
                    {ext_id, ext_pt, hit_points[best_hit], span.first_index + end_k});
              }
            }
          }
        }
      }

      // an area with no compatible entrances, internal nodes, or crossings cannot be reached
      if (poly_entrances.empty() && internal_nodes.empty() && crossing_connectors.empty()) {
        GEOSPreparedGeom_destroy(prepared_poly);
        continue;
      }

      // group perimeter entrances that sit within kEntranceGroupingMeters of each other,
      // keeping per group the real entrance closest to the group centroid
      {
        const double group_dist_sq = kEntranceGroupingMeters * kEntranceGroupingMeters;
        std::vector<int> group_of(poly_entrances.size(), -1);
        int num_groups = 0;
        for (size_t i = 0; i < poly_entrances.size(); ++i) {
          for (size_t j = 0; j < i && group_of[i] == -1; ++j) {
            // two entrances are grouped if they are within the allowed distance and there is
            // line of sight (no polygon wall blocking the path between them)
            if (poly_entrances[i].second.DistanceSquared(poly_entrances[j].second) < group_dist_sq &&
                visible_within(prepared_poly, poly_entrances[i].second, poly_entrances[j].second)) {
              group_of[i] = group_of[j];
            }
          }
          // if the current entrance is not close to any existing group, create a new one
          if (group_of[i] == -1) {
            group_of[i] = num_groups++;
          }
        }
        // only calculate centroids if there are groups
        if (num_groups < static_cast<int>(poly_entrances.size())) {
          std::vector<double> cx(num_groups, 0.0), cy(num_groups, 0.0);
          std::vector<int> count(num_groups, 0);
          // sum the coords of all entrances in the same group
          for (size_t i = 0; i < poly_entrances.size(); ++i) {
            cx[group_of[i]] += poly_entrances[i].second.x();
            cy[group_of[i]] += poly_entrances[i].second.y();
            count[group_of[i]]++;
          }
          std::vector<int> representative(num_groups, -1);
          std::vector<double> best(num_groups, std::numeric_limits<double>::max());
          // find which entrance node is closest to the centroid
          for (size_t i = 0; i < poly_entrances.size(); ++i) {
            const int g = group_of[i];
            const midgard::Point2d centroid(cx[g] / count[g], cy[g] / count[g]);
            const double d = poly_entrances[i].second.DistanceSquared(centroid);
            // if this entrance is the closest to the centroid, update it as representative
            if (d < best[g]) {
              best[g] = d;
              representative[g] = static_cast<int>(i);
            }
          }
          // rebuild the original list keeping only one representative per group
          std::vector<std::pair<uint64_t, midgard::Point2d>> grouped;
          grouped.reserve(num_groups);
          for (int g = 0; g < num_groups; ++g) {
            grouped.push_back(poly_entrances[representative[g]]);
          }
          poly_entrances = std::move(grouped);
        }
      }
      auto medial_axis = GenerateMedialAxis(poly);
      // chain index -> the vertex indices in it where an entrance connects, which
      // must survive the simplification below
      std::unordered_map<size_t, std::unordered_set<size_t>> protected_points;
      const size_t original_chains = medial_axis.size();

      auto connect_to_skeleton = [&](const midgard::Point2d& origin,
                                     const midgard::Point2d* external_point) -> bool {
        std::vector<std::tuple<double, size_t, size_t>> candidates;
        for (size_t c = 0; c < original_chains; ++c) {
          for (size_t i = 0; i < medial_axis[c].size(); ++i) {
            candidates.emplace_back(medial_axis[c][i].DistanceSquared(origin), c, i);
          }
        }
        std::sort(candidates.begin(), candidates.end());

        for (const auto& [dist_sq, c, i] : candidates) {
          const auto& target = medial_axis[c][i];
          if (!visible_within(prepared_poly, origin, target)) {
            continue;
          }
          protected_points[c].insert(i);
          if (external_point) {
            const size_t new_chain = medial_axis.size();
            medial_axis.push_back({*external_point, origin, target});
            protected_points[new_chain].insert(0);
            protected_points[new_chain].insert(1);
            protected_points[new_chain].insert(2);
          } else if (point_key(origin) != point_key(target)) {
            medial_axis.push_back({origin, target});
          }
          return true;
        }
        return false;
      };

      // connect each perimeter entrance to the nearest vertex it can reach without leaving the polygon
      for (const auto& [entrance_id, entrance] : poly_entrances) {
        if (!connect_to_skeleton(entrance, nullptr)) {
          LOG_DEBUG("Area entrance " + std::to_string(entrance_id) +
                    " could not see any medial axis vertex, skipping it");
          ++skipped_entrances;
        }
      }

      // connect each compatible internal way node to the nearest visible skeleton vertex
      for (const auto& [node_id, internal_pt, wn_idx] : internal_nodes) {
        if (connect_to_skeleton(internal_pt, nullptr)) {
          // Ensure GraphBuilder creates a routing junction on the existing way at this node
          // even if it was previously only a pass-through shape point.
          auto wn = *way_nodes[wn_idx];
          if (!wn.node.intersection_) {
            wn.node.intersection_ = true;
            way_nodes[wn_idx] = wn;
          }
        } else {
          LOG_DEBUG("Area internal node " + std::to_string(node_id) +
                    " could not see any medial axis vertex, skipping it");
          ++skipped_entrances;
        }
      }

      // connect compatible boundary-crossing segments that share no perimeter or interior node
      for (const auto& crossing : crossing_connectors) {
        if (connect_to_skeleton(crossing.boundary_point, &crossing.external_point)) {
          auto wn = *way_nodes[crossing.way_node_index];
          if (!wn.node.intersection_) {
            wn.node.intersection_ = true;
            way_nodes[crossing.way_node_index] = wn;
          }
        } else {
          LOG_DEBUG("Area crossing node " + std::to_string(crossing.external_id) +
                    " could not see any medial axis vertex, skipping it");
          ++skipped_entrances;
        }
      }

      // simplify each chain, protecting the points where entrances connect
      for (size_t c = 0; c < medial_axis.size(); ++c) {
        std::unordered_set<size_t> keep;
        auto it = protected_points.find(c);
        if (it != protected_points.end()) {
          keep = it->second;
        }
        midgard::Polyline2<midgard::Point2d>::Generalize(medial_axis[c], kSimplifyToleranceMeters,
                                                         keep);
      }
      // rounded position -> node id, pre-seeded with real OSM nodes (entrances, compatible
      // internal way nodes, and crossing endpoints) so skeleton points landing on them reuse
      // their real OSM id instead of getting a synthetic one.
      std::map<std::pair<int64_t, int64_t>, uint64_t> point_ids;
      std::unordered_set<uint64_t> real_node_ids;
      for (const auto& [entrance_id, entrance] : poly_entrances) {
        point_ids.emplace(point_key(entrance), entrance_id);
        real_node_ids.insert(entrance_id);
      }
      for (const auto& [node_id, internal_pt, wn_idx] : internal_nodes) {
        point_ids.emplace(point_key(internal_pt), node_id);
        real_node_ids.insert(node_id);
      }
      for (const auto& crossing : crossing_connectors) {
        point_ids.emplace(point_key(crossing.external_point), crossing.external_id);
        real_node_ids.insert(crossing.external_id);
      }

      // build the traversal lines as node id + lat/lon, projecting back as we go
      std::vector<std::vector<std::pair<uint64_t, midgard::PointLL>>> traversal_lines;
      for (const auto& chain : medial_axis) {
        if (chain.size() < 2) {
          continue;
        }
        std::vector<std::pair<uint64_t, midgard::PointLL>> line;
        for (const auto& p : chain) {
          const auto key = point_key(p);
          auto inserted = point_ids.emplace(key, next_synthetic_node_id);
          if (inserted.second) {
            ++next_synthetic_node_id;
          }
          const midgard::PointLL ll = projection.project_inverse(p);
          if (line.empty() || line.back().first != inserted.first->second) {
            line.push_back({inserted.first->second, ll});
          }
        }
        if (line.size() >= 2) {
          traversal_lines.push_back(std::move(line));
        }
      }

      LOG_DEBUG("polygon: " + std::to_string(poly_entrances.size()) + " entrance(s), " +
                std::to_string(internal_nodes.size()) + " internal node(s), " +
                std::to_string(crossing_connectors.size()) + " crossing(s), " +
                std::to_string(traversal_lines.size()) + " traversal line(s)");

      auto name_it = area_name_indices.find(area_id);
      const uint32_t name_index = (name_it != area_name_indices.end()) ? name_it->second : 0;

      materialise_traversals(traversal_lines, real_node_ids, name_index, area_level, osmdata,
                             next_synthetic_osm_id, ways, way_nodes);
      build_stats::get().increment(build_stats::kCountPedestrianAreaEdges,
                                   static_cast<uint32_t>(traversal_lines.size()));
      generated_any = true;
      GEOSPreparedGeom_destroy(prepared_poly);
    }

    if (generated_any) {
      build_stats::get().increment(build_stats::kCountPedestrianAreas);
    }

    // no traversal was generated for this area (too small), so give its perimeter back
    // to the graph

    // TODO: for now we only give the perimeter back for small areas. Areas skipped
    // for other reasons (no entrances) are dropped entirely.
    if (!generated_any && restore_perimeter) {
      auto indices_it = area_way_indices.find(area_id);
      if (indices_it != area_way_indices.end()) {
        for (size_t way_index : indices_it->second) {
          auto way = *ways[way_index];
          if (!restored_way_ids.insert(way.way_id()).second) {
            continue;
          }
          way.set_area(false);
          way.set_road_class(baldr::RoadClass::kServiceOther);
          way.set_use(baldr::Use::kFootway);
          way.set_speed(kTraversalSpeedKph);
          way.set_pedestrian_forward(true);
          way.set_pedestrian_backward(true);
          if (way.level_index() == 0 && area_level.level_index != 0) {
            way.set_level_index(area_level.level_index);
            way.set_multiple_levels(osmdata.name_offset_map.name(area_level.level_index).length() >
                                    2);
          }
          if (way.level_ref_index() == 0 && area_level.level_ref_index != 0) {
            way.set_level_ref_index(area_level.level_ref_index);
          }
          if (way.layer() == 0 && area_level.layer != 0) {
            way.set_layer(area_level.layer);
          }
          ways[way_index] = way;
        }
      }
    }

    // clean up
    for (GEOSGeometry* point : entrance_points) {
      GEOSGeom_destroy(point);
    }
    for (GEOSGeometry* poly : final_polygons) {
      GEOSGeom_destroy(poly);
    }
    if (polygons) {
      GEOSGeom_destroy(polygons);
    }
    for (GEOSGeometry* line : lines) {
      GEOSGeom_destroy(line);
    }
  }

  LOG_INFO(std::to_string(skipped_entrances) +
           " area entrances were skipped (could not connect to a medial axis vertex)");
  finishGEOS();
}
} // namespace mjolnir
} // namespace valhalla
