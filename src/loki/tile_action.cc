#include "baldr/attributes_controller.h"
#include "baldr/datetime.h"
#include "baldr/directededge.h"
#include "baldr/graphreader.h"
#include "baldr/nodeinfo.h"
#include "baldr/tilehierarchy.h"
#include "filesystem_utils.h"
#include "loki/tiles.h"
#include "loki/worker.h"
#include "meili/candidate_search.h"
#include "midgard/boost_geom_types.h"
#include "midgard/constants.h"
#include "midgard/logging.h"
#include "midgard/polyline2.h"
#include "proto_conversions.h"
#include "valhalla/exceptions.h"

#include <boost/geometry/algorithms/append.hpp>
#include <boost/geometry/algorithms/equals.hpp>
#include <boost/geometry/algorithms/intersection.hpp>
#include <boost/geometry/geometries/box.hpp>
#include <boost/geometry/geometries/linestring.hpp>
#include <boost/geometry/geometries/multi_linestring.hpp>
#include <boost/geometry/geometries/register/point.hpp>
#include <boost/property_tree/ptree.hpp>
#include <vtzero/builder.hpp>
#include <vtzero/geometry.hpp>
#include <vtzero/property_mapper.hpp>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string_view>
#include <unordered_set>

using namespace valhalla;
using namespace valhalla::midgard;
using namespace valhalla::baldr;
using namespace valhalla::loki;

// extend the boost::geometry types without making vtzero a public dependency
BOOST_GEOMETRY_REGISTER_POINT_2D(vtzero::point, int32_t, boost::geometry::cs::cartesian, x, y)
namespace {

PointLL shape_point_along(const std::vector<midgard::PointLL>& shape, double pct_along) {
  if (shape.size() < 2)
    return shape.empty() ? PointLL{} : shape[0];

  double length = midgard::length(shape);
  auto meters_along = length * pct_along;
  double acc = 0.0;

  for (auto v = shape.begin() + 1; v != shape.end(); ++v) {
    auto u = std::prev(v);
    auto dist = u->Distance(*v);
    auto new_acc = acc + dist;

    if (new_acc / length >= pct_along) {
      auto remaining = meters_along - acc;
      return u->PointAlongSegment(*v, remaining / dist);
    }
    acc = new_acc;
  }

  return shape.back();
}

// vtzero int32_t types
using box_vtzero_t = boost::geometry::model::box<vtzero::point>;
using linestring_vtzero_t = boost::geometry::model::linestring<vtzero::point>;
using multilinestring_vtzero_t = boost::geometry::model::multi_linestring<linestring_vtzero_t>;

// approx tolerance in meters at equator
// reflects the maximum zoom we allow for, based on tippecanoe calculations with "detail = 12" (i.e.
// 4096 pixels/tile)
// "generalize" parameter can be used to scale
// clang-format off
constexpr double PeuckerEpsilons[] = {
  9'781, // z0
  4'891,
  2'445,
  1'223,
  611, // z4
  306,
  153,
  76,
  38,
  19, // z9
  10,
  5,
  2,
  1,
  0.6, // z14
  0.3,
  0.15
};
// clang-format on

/**
 * Earth radius in meters for EPSG:3857 Web Mercator projection.
 * This is the WGS84 ellipsoid semi-major axis.
 */
constexpr double kEarthRadiusMeters = 6378137.0;

double lon_to_merc_x(const double lon) {
  return kEarthRadiusMeters * lon * kPiD / 180.0;
}

double lat_to_merc_y(const double lat) {
  return kEarthRadiusMeters * std::log(std::tan(kPiD / 4.0 + lat * kPiD / 360.0));
}

midgard::AABB2<midgard::PointLL> tile_to_bbox(const uint32_t x, const uint32_t y, const uint32_t z) {

  const double n = std::pow(2.0, z);

  double min_lon = x / n * 360.0 - 180.0;
  double max_lon = (x + 1) / n * 360.0 - 180.0;

  double min_lat_rad = std::atan(std::sinh(kPiD * (1 - 2 * (y + 1) / n)));
  double max_lat_rad = std::atan(std::sinh(kPiD * (1 - 2 * y / n)));

  double min_lat = min_lat_rad * 180.0 / kPiD;
  double max_lat = max_lat_rad * 180.0 / kPiD;

  return AABB2<PointLL>(PointLL(min_lon, min_lat), PointLL(max_lon, max_lat));
}

/**
 * Encapsulates tile projection parameters for Web Mercator coordinate conversion
 */
struct TileProjection {
  TileProjection(const midgard::AABB2<midgard::PointLL>& bbox) {
    tile_merc_minx = lon_to_merc_x(bbox.minx());
    tile_merc_maxx = lon_to_merc_x(bbox.maxx());
    tile_merc_miny = lat_to_merc_y(bbox.miny());
    tile_merc_maxy = lat_to_merc_y(bbox.maxy());
    tile_merc_width = tile_merc_maxx - tile_merc_minx;
    tile_merc_height = tile_merc_maxy - tile_merc_miny;
  }
  double tile_merc_minx;
  double tile_merc_maxx;
  double tile_merc_miny;
  double tile_merc_maxy;
  double tile_merc_width;
  double tile_merc_height;
  int32_t tile_extent = 4096;
  int32_t tile_buffer = 128;
};

vtzero::point merc_to_tile_coords(const midgard::Point2d merc_xy, const TileProjection& projection) {

  double norm_x = (merc_xy.x() - projection.tile_merc_minx) / projection.tile_merc_width;
  double norm_y = (projection.tile_merc_maxy - merc_xy.y()) / projection.tile_merc_height;

  int32_t tile_x = static_cast<int32_t>(std::round(norm_x * projection.tile_extent));
  int32_t tile_y = static_cast<int32_t>(std::round(norm_y * projection.tile_extent));

  return {tile_x, tile_y};
}

// all the parts identifying a comple restriction, cut to the 53 bit integer precision of JS numbers
// NOTE: time domain is explicitly not part of it
uint64_t complex_restriction_id(const ComplexRestriction& cr,
                                const GraphId from_edge_id,
                                const std::vector<GraphId>& via_edge_ids,
                                const GraphId to_edge_id) {
  std::size_t seed = 0;
  hash_combine(seed, from_edge_id.value);
  for (const auto& via : via_edge_ids) {
    hash_combine(seed, via.value);
  }
  hash_combine(seed, to_edge_id.value);
  hash_combine(seed, static_cast<uint32_t>(cr.type()));
  hash_combine(seed, cr.modes());
  return seed & ((1ull << 53) - 1);
}

// appends the first or last few meters of an edge's shape in travel direction to the path
void append_partial_shape(std::vector<PointLL>& path,
                          const DirectedEdge* edge,
                          const graph_tile_ptr& tile,
                          const bool keep_end) {
  constexpr double kTurnRestrictionRenderMeters = 20.;

  auto shape = tile->edgeinfo(edge).shape();

  // trim_shape keeps the front, so put the end we want first
  if (edge->forward() == keep_end) {
    std::reverse(shape.begin(), shape.end());
  }
  // we don't (yet) skip 0 length segments of an edge
  if (const double length = midgard::length(shape); length > 0.) {
    trim_shape(0.f, static_cast<float>(std::min(kTurnRestrictionRenderMeters, length / 2.) / length),
               shape);
  }
  // back to travel direction
  if (keep_end) {
    std::reverse(shape.begin(), shape.end());
  }

  // consecutive edges share their connecting node
  path.insert(path.end(), path.empty() ? shape.begin() : std::next(shape.begin()), shape.end());
}

linestring_vtzero_t shape_to_mercator(const std::vector<midgard::PointLL>& shape,
                                      bg::linestring_2d_t& mercator_line,
                                      const box_vtzero_t& clip_box,
                                      bool& line_leaves_bbox,
                                      double generalize,
                                      uint32_t z,
                                      const TileProjection& projection) {
  const auto min_x = clip_box.min_corner().x;
  const auto max_x = clip_box.max_corner().x;
  const auto min_y = clip_box.min_corner().y;
  const auto max_y = clip_box.max_corner().y;

  // project to pseudo mercator x/y for the generalization
  mercator_line.clear();
  for (const auto& ll : shape) {
    auto merc_x = lon_to_merc_x(ll.lng());
    auto merc_y = lat_to_merc_y(ll.lat());

    boost::geometry::append(mercator_line,
                            std::remove_reference_t<decltype(mercator_line)>::value_type(merc_x,
                                                                                         merc_y));
  }

  // scale the epsilon with generalize query parameter
  if (const auto gen_factor = PeuckerEpsilons[z] * generalize; generalize > 0. && gen_factor > 0.5)
    Polyline2<Point2d>::Generalize(mercator_line, gen_factor);

  // convert to tile-local coords for the rest of the operations
  linestring_vtzero_t unclipped_mvt_line;
  unclipped_mvt_line.reserve(mercator_line.size());
  vtzero::point last_pt{INT32_MIN, INT32_MIN};
  for (const auto& pt : mercator_line) {
    const auto& mvt_coords = merc_to_tile_coords(pt, projection);
    // Skip consecutive duplicate points (can happen after rounding)
    if (boost::geometry::equals(mvt_coords, last_pt)) {
      continue;
    }
    const auto x = mvt_coords.x;
    const auto y = mvt_coords.y;

    // only in this case we need an intersection with the clip_box
    line_leaves_bbox = x < min_x || x > max_x || y < min_y || y > max_y;

    unclipped_mvt_line.emplace_back(x, y);
    last_pt = mvt_coords;
  }
  return unclipped_mvt_line;
}

void filter_tile(const std::string& tile_bytes,
                 vtzero::tile_builder& filtered_tile,
                 const baldr::AttributesController& controller,
                 const std::unordered_set<std::string_view>& exclude_layers) {

  vtzero::vector_tile tile_full{tile_bytes};

  const bool exclude_edge_layer = exclude_layers.contains(kEdgeLayerName);
  const bool exclude_node_layer = exclude_layers.contains(kNodeLayerName);
  const bool exclude_shortcut_layer = exclude_layers.contains(kShortcutLayerName);
  const bool exclude_access_restrictions_layer = exclude_layers.contains(kAccessRestrictionLayerName);
  const bool exclude_incidents_layer = exclude_layers.contains(kIncidentLayerName);
  const bool exclude_turn_restrictions_layer = exclude_layers.contains(kTurnRestrictionLayerName);

  auto build_filtered_layer = [&](vtzero::layer& full_layer) {
    const std::string_view layer_name{full_layer.name().data(), full_layer.name().size()};
    if ((layer_name == kNodeLayerName && exclude_node_layer) ||
        (layer_name == kEdgeLayerName && exclude_edge_layer) ||
        (layer_name == kShortcutLayerName && exclude_shortcut_layer) ||
        (layer_name == kAccessRestrictionLayerName && exclude_access_restrictions_layer) ||
        (layer_name == kIncidentLayerName && exclude_incidents_layer) ||
        (layer_name == kTurnRestrictionLayerName && exclude_turn_restrictions_layer)) {
      return;
    }

    vtzero::layer_builder filtered_layer{filtered_tile, full_layer};
    vtzero::property_mapper props_mapper{full_layer, filtered_layer};

    // pre-compute enabled attributes
    const auto& prop_map = [&]() -> const auto& {
      if (layer_name == kNodeLayerName)
        return loki::detail::kNodePropToAttributeFlag;
      if (layer_name == kIncidentLayerName || layer_name == kIncidentLayerName)
        return loki::detail::kIncidentPropToAttributeFlag;
      return loki::detail::kEdgePropToAttributeFlag;
    }
    ();

    const auto& key_table = full_layer.key_table();
    std::vector<bool> attrs_allowed(key_table.size(), false);
    for (uint32_t i = 0; i < key_table.size(); ++i) {
      auto key = full_layer.key(vtzero::index_value{i});
      const std::string_view key_str{key.data(), key.size()};
      if (layer_name != kNodeLayerName && key_str.starts_with(kCustomAttributeKeyPrefix)) {
        attrs_allowed[i] = controller(kEdgeCustomAttribute);
        continue;
      }
      // mandatory fields are not part of AttributeController and that throws
      try {
        attrs_allowed[i] = controller(prop_map.at(key_str));
      } catch (const std::exception& e) { attrs_allowed[i] = true; }
    }

    while (auto full_feat = full_layer.next_feature()) {
      vtzero::geometry_feature_builder filtered_feat{filtered_layer};
      filtered_feat.copy_id(full_feat);
      filtered_feat.set_geometry(full_feat.geometry());

      // filter attributes and treat shortcuts
      bool add_feat = full_feat.for_each_property_indexes([&](const vtzero::index_value_pair& idxs) {
        if (attrs_allowed[idxs.key().value()]) {
          filtered_feat.add_property(props_mapper(idxs));
        }
        return true;
      });
      if (add_feat) [[likely]]
        filtered_feat.commit();
      else [[unlikely]]
        filtered_feat.rollback();
    }
  };

  tile_full.for_each_layer([&](vtzero::layer&& full_layer) {
    build_filtered_layer(full_layer);
    return true;
  });
}

void build_nodes_layer(NodesLayerBuilder& nodes_builder,
                       const baldr::graph_tile_ptr& graph_tile,
                       const baldr::GraphId& node_id,
                       const TileProjection& projection) {
  const auto& node = *graph_tile->node(node_id);
  const auto& node_ll = node.latlng(graph_tile->header()->base_ll());
  const auto& admin_info = graph_tile->admininfo(node.admin_index());

  // Convert to tile coordinates
  const auto x = lon_to_merc_x(node_ll.x());
  const auto y = lat_to_merc_y(node_ll.y());
  const auto tile_coord = merc_to_tile_coords({x, y}, projection);

  auto tile_x = boost::geometry::get<0>(tile_coord);
  auto tile_y = boost::geometry::get<1>(tile_coord);

  // Only render nodes that are within the tile (including buffer)
  if (tile_x < -projection.tile_buffer || tile_x > projection.tile_extent + projection.tile_buffer ||
      tile_y < -projection.tile_buffer || tile_y > projection.tile_extent + projection.tile_buffer) {
    return;
  }

  // Add feature using the builder
  nodes_builder.add_feature(vtzero::point{tile_x, tile_y}, node_id, node, admin_info);
}

void build_incidents_layer(IncidentLayersBuilder& incidents_builder,
                           GraphId edge_id,
                           const std::vector<midgard::PointLL>& shape,
                           bg::linestring_2d_t& mercator_line,
                           const box_vtzero_t& clip_box,
                           double generalize,
                           uint32_t z,
                           graph_tile_ptr& tile,
                           GraphReader& reader,
                           const TileProjection& projection) {

  auto incident_result = reader.GetIncidents(edge_id, tile);
  for (auto i = incident_result.start_index; i < incident_result.end_index; ++i) {
    auto& loc = incident_result.tile->locations(i);
    auto& meta = incident_result.tile->metadata(loc.metadata_index());

    // maybe the incident is actually a point
    if (loc.start_offset() == loc.end_offset() || meta.has_display_ll()) {
      PointLL pt = meta.has_display_ll() ? PointLL{meta.display_ll().lng(), meta.display_ll().lat()}
                                         : shape_point_along(shape, loc.start_offset());

      const auto x = lon_to_merc_x(pt.lng());
      const auto y = lat_to_merc_y(pt.lat());
      const auto tile_coord = merc_to_tile_coords({x, y}, projection);

      auto tile_x = boost::geometry::get<0>(tile_coord);
      auto tile_y = boost::geometry::get<1>(tile_coord);

      // only render nodes that are within the tile (including buffer)
      if (tile_x >= -projection.tile_buffer &&
          tile_x <= projection.tile_extent + projection.tile_buffer &&
          tile_y >= -projection.tile_buffer &&
          tile_y <= projection.tile_extent + projection.tile_buffer) {

        incidents_builder.add_point_feature(meta, tile_coord);
      }

      // if there really is no line, bail
      if (loc.start_offset() == loc.end_offset())
        return;
    }

    // it's a line
    std::vector<midgard::PointLL> trimmed_shape = shape;
    trim_shape(loc.start_offset(), loc.end_offset(), trimmed_shape);
    bool leaves_bbox = false;
    auto unclipped_mvt_line = shape_to_mercator(trimmed_shape, mercator_line, clip_box, leaves_bbox,
                                                generalize, z, projection);

    if (!leaves_bbox) {
      incidents_builder.add_line_feature(meta, unclipped_mvt_line);
      return;
    }
    multilinestring_vtzero_t clipped_mvt_lines;

    boost::geometry::intersection(clip_box, unclipped_mvt_line, clipped_mvt_lines);
    std::erase_if(clipped_mvt_lines,
                  [](const auto& ls) { return ls.size() < 2 || (ls.size() == 2 && ls[0] == ls[1]); });

    // process each clipped line segment (there may be multiple if line crosses tile multiple
    // times)
    for (const auto& clipped_line : clipped_mvt_lines) {
      incidents_builder.add_line_feature(meta, clipped_line);
    }
  }
}

void build_access_restrictions_layer(AccessRestrictionLayerBuilder& ar_builder,
                                     const linestring_vtzero_t& line,
                                     const graph_tile_ptr& tile,
                                     const graph_tile_ptr& opp_tile,
                                     baldr::GraphId edge_id,
                                     baldr::GraphId opp_edge_id,
                                     const DirectedEdge* edge,
                                     const DirectedEdge* opp_edge) {

  std::pair<std::span<const AccessRestriction>, size_t> fwd_restrictions;
  std::pair<std::span<const AccessRestriction>, size_t> bwd_restrictions;
  if (edge->access_restriction()) {
    fwd_restrictions = tile->GetAccessRestrictions(edge_id.id());
  }

  if (opp_edge->access_restriction()) {
    bwd_restrictions = opp_tile->GetAccessRestrictions(opp_edge_id.id());
  }
  ar_builder.add_feature(line, edge_id, opp_edge_id, fwd_restrictions, bwd_restrictions);
}

void add_turn_restriction(TurnRestrictionLayerBuilder& tr_builder,
                          const TurnRestrictionProps& props,
                          const linestring_vtzero_t& mvt_line,
                          bool leaves_bbox,
                          const box_vtzero_t& clip_box,
                          uint32_t bearing) {
  if (!leaves_bbox) {
    tr_builder.add_line_feature(props, mvt_line);
  } else {
    multilinestring_vtzero_t clipped_lines;
    boost::geometry::intersection(clip_box, mvt_line, clipped_lines);
    std::erase_if(clipped_lines,
                  [](const auto& ls) { return ls.size() < 2 || (ls.size() == 2 && ls[0] == ls[1]); });
    for (const auto& clipped_line : clipped_lines) {
      tr_builder.add_line_feature(props, clipped_line);
    }
  }

  // add the turn restriction's end point with its bearing over its last 10 m to e.g. draw an arrow
  const auto& head_pt = mvt_line.back();
  if (head_pt.x >= clip_box.min_corner().x && head_pt.x <= clip_box.max_corner().x &&
      head_pt.y >= clip_box.min_corner().y && head_pt.y <= clip_box.max_corner().y) {
    tr_builder.add_point_feature(props, head_pt, bearing);
  }
}

// adds the restrictions whose from or to edge is this edge or its opposing edge, so every tile
// with either of them renders the restriction
void build_turn_restrictions_layer(TurnRestrictionLayerBuilder& tr_builder,
                                   GraphReader& reader,
                                   const GraphId edge_id,
                                   const DirectedEdge* edge,
                                   const graph_tile_ptr& edge_tile,
                                   uint32_t z,
                                   bg::linestring_2d_t& mercator_line,
                                   const box_vtzero_t& clip_box,
                                   double generalize,
                                   const TileProjection& projection) {
  // head_start is the path index where the to edge begins
  auto add_restriction = [&](const TurnRestrictionProps& props, const std::vector<PointLL>& shape,
                             size_t head_start) {
    bool leaves_bbox = false;
    const auto mvt_line =
        shape_to_mercator(shape, mercator_line, clip_box, leaves_bbox, generalize, z, projection);
    if (mvt_line.size() < 2) {
      return;
    }

    // smooth the head's direction over its last 10 meters, without sampling past the to edge
    const float angle = tangent_angle(shape.size() - 1, shape.back(), shape, 10.f, true, head_start);
    const auto bearing = static_cast<uint32_t>(std::round(angle)) % 360;
    add_turn_restriction(tr_builder, props, mvt_line, leaves_bbox, clip_box, bearing);
  };

  auto add_simple_restriction = [&](const GraphId from_edge_id, const DirectedEdge* from_edge,
                                    const graph_tile_ptr& from_tile, const GraphId to_edge_id,
                                    const DirectedEdge* to_edge, const graph_tile_ptr& to_tile) {
    uint64_t vt_id = (from_edge_id.value << 3) | to_edge->localedgeidx();
    const TurnRestrictionProps props{
        .id = vt_id,
        .from_edge_id = from_edge_id,
        .to_edge_id = to_edge_id,
    };

    // there'll be duplicates across MVT tile borders
    if (!tr_builder.add_unique_id(props.id)) {
      return;
    }

    // we'll keep the first 20 m for vis, or half the edge length, whichever is less
    std::vector<PointLL> partial_shapes;
    append_partial_shape(partial_shapes, from_edge, from_tile, true);
    const size_t head_start = partial_shapes.size() - 1;
    append_partial_shape(partial_shapes, to_edge, to_tile, false);
    add_restriction(props, partial_shapes, head_start);
  };

  // vias in travel order
  auto add_complex_restriction = [&](const ComplexRestriction& cr, const GraphId from_edge_id,
                                     const std::vector<GraphId>& vias, const GraphId to_edge_id) {
    const auto id = complex_restriction_id(cr, from_edge_id, vias, to_edge_id);
    if (!tr_builder.add_unique_id(id)) {
      return;
    }

    // add the from edge's partial geometry
    graph_tile_ptr tile = edge_tile;
    const DirectedEdge* from_edge = reader.directededge(from_edge_id, tile);
    if (!from_edge) {
      return;
    }
    std::vector<PointLL> full_shape;
    append_partial_shape(full_shape, from_edge, tile, true);

    // add via graph ids as strings, MVT doesn't support arrays
    std::string via_edge_ids;
    for (const auto& via_id : vias) {
      const DirectedEdge* via_edge = reader.directededge(via_id, tile);
      if (!via_edge) {
        return;
      }

      auto via_shape = tile->edgeinfo(via_edge).shape();
      if (!via_edge->forward()) {
        std::reverse(via_shape.begin(), via_shape.end());
      }
      // consecutive edges share their connecting node
      full_shape.insert(full_shape.end(), std::next(via_shape.begin()), via_shape.end());

      // keeps a leading & trailing comma, so a style.json can match whole IDs
      via_edge_ids += "," + std::to_string(via_id.value);
    }
    if (!via_edge_ids.empty()) {
      via_edge_ids += ",";
    }

    // for bearing computation we only want to consider the "to" edge
    const size_t head_start = full_shape.size() - 1;
    const DirectedEdge* to_edge = reader.directededge(to_edge_id, tile);
    if (!to_edge) {
      return;
    }
    append_partial_shape(full_shape, to_edge, tile, false);

    const TurnRestrictionProps props{
        .id = id,
        .from_edge_id = from_edge_id,
        .to_edge_id = to_edge_id,
        .complex = &cr,
        .via_edge_ids = std::move(via_edge_ids),
    };
    add_restriction(props, full_shape, head_start);
  };

  // simple restrictions are a mask of the forbidden edges' local indices at the end node. if that
  // node is outside the tile, also add the ones onto our opposing edge whose from edges might not be
  // in the tile, i.e. we'd miss them otherwise
  const uint32_t mask = edge->restrictions();
  const GraphId via_node_id = edge->endnode();
  graph_tile_ptr via_node_tile = edge_tile;
  const NodeInfo* via_node = reader.nodeinfo(via_node_id, via_node_tile);
  if (via_node) {
    const auto via_node_ll = via_node->latlng(via_node_tile->header()->base_ll());
    const auto via_node_pt =
        merc_to_tile_coords({lon_to_merc_x(via_node_ll.lng()), lat_to_merc_y(via_node_ll.lat())},
                            projection);
    // strict, so a node rounded onto the tile's border counts as outside
    const bool node_in_tile = via_node_pt.x > 0 && via_node_pt.x < projection.tile_extent &&
                              via_node_pt.y > 0 && via_node_pt.y < projection.tile_extent;

    // if the node is not in the tile, get the opposing edge, there might be a turn restriction from
    // the other tile
    graph_tile_ptr opp_tile = edge_tile;
    const DirectedEdge* opp_edge = nullptr;
    GraphId opp_edge_id;
    if (!node_in_tile) {
      opp_edge_id = reader.GetOpposingEdgeId(edge_id, opp_edge, opp_tile);
      if (opp_edge && (opp_edge->localedgeidx() >= kMaxTurnRestrictionEdges ||
                       !(opp_edge->forwardaccess() & kSimpleTurnRestrictionAccess))) {
        opp_edge = nullptr;
      }
    }

    auto add_simple_restrictions = [&](const GraphId node_id, const NodeInfo* node,
                                       const graph_tile_ptr& node_tile) {
      const auto out_edges = node_tile->GetDirectedEdges(node);
      for (uint32_t i = 0; i < out_edges.size(); ++i) {
        const auto& out_edge = out_edges[i];
        if (out_edge.is_shortcut()) {
          continue;
        }
        const GraphId out_edge_id(node_id.tileid(), node_id.level(), node->edge_index() + i);

        // turning from our edge onto this one. only_* restrictions forbid every other edge,
        // which also includes the from's opposing, so we check if the opposing is not a oneway
        // note: in theory one could set ignore_oneways and expect to see these restrictions too
        const auto local_idx = out_edge.localedgeidx();
        if (local_idx < kMaxTurnRestrictionEdges && (mask & (1 << local_idx)) &&
            (out_edge.forwardaccess() & kSimpleTurnRestrictionAccess)) {
          add_simple_restriction(edge_id, edge, edge_tile, out_edge_id, &out_edge, node_tile);
        }

        // turning from this outgoing's opposing edge onto our opposing edge
        // only in case the via node is outside of the tile
        if (opp_edge) {
          graph_tile_ptr in_tile = node_tile;
          const DirectedEdge* in_edge = nullptr;
          const GraphId in_edge_id = reader.GetOpposingEdgeId(out_edge_id, in_edge, in_tile);
          if (in_edge && (in_edge->restrictions() & (1 << opp_edge->localedgeidx()))) {
            add_simple_restriction(in_edge_id, in_edge, in_tile, opp_edge_id, opp_edge, opp_tile);
          }
        }
      }
    };

    // either we're on a from edge, or we test if the opposing is the to edge
    if (mask || opp_edge) {
      add_simple_restrictions(via_node_id, via_node, via_node_tile);

      // the to edges can be on any hierarchy level of the end node
      for (const auto& trans : via_node_tile->GetNodeTransitions(via_node)) {
        graph_tile_ptr trans_tile;
        if (const NodeInfo* trans_node = reader.nodeinfo(trans.endnode(), trans_tile)) {
          add_simple_restrictions(trans.endnode(), trans_node, trans_tile);
        }
      }
    }
  }

  // complex restrictions are stored in the "to" edge's tile, vias from the to edge backwards
  if (edge->end_restriction()) {
    for (const auto& cr : edge_tile->GetComplexRestrictions(true, edge_id, kAllAccess)) {
      std::vector<GraphId> vias;
      vias.reserve(cr.via_count());
      cr.WalkVias([&vias](const GraphId* via) {
        vias.push_back(*via);
        return WalkingVia::KeepWalking;
      });
      std::reverse(vias.begin(), vias.end());
      add_complex_restriction(cr, cr.from_graphid(), vias, edge_id);
    }
  }

  // also get the reverse complex restrictions so we can find the ones stored in another tile
  // and reaching into this tile
  if (edge->start_restriction()) {
    for (const auto& cr : edge_tile->GetComplexRestrictions(false, edge_id, kAllAccess)) {
      std::vector<GraphId> vias;
      vias.reserve(cr.via_count());
      bool vias_complete = true;
      auto opp_tile = edge_tile;
      cr.WalkVias([&](const GraphId* via) {
        const GraphId opp_via = reader.GetOpposingEdgeId(*via, opp_tile);
        vias_complete = opp_via.is_valid();
        vias.push_back(opp_via);
        // stop walking if the opposing tile doesn't exist anymore
        return vias_complete ? WalkingVia::KeepWalking : WalkingVia::StopWalking;
      });
      const GraphId from_edge_id = reader.GetOpposingEdgeId(edge_id);
      const GraphId to_edge_id = reader.GetOpposingEdgeId(cr.to_graphid());
      if (vias_complete && from_edge_id.is_valid() && to_edge_id.is_valid()) {
        add_complex_restriction(cr, from_edge_id, vias, to_edge_id);
      }
    }
  }
}

void build_layers(const std::shared_ptr<GraphReader>& reader,
                  vtzero::tile_builder& tile,
                  const midgard::AABB2<midgard::PointLL>& bounds,
                  const std::vector<baldr::GraphId>& edge_ids,
                  const loki_worker_t::ZoomConfig& min_zoom_road_class,
                  uint32_t z,
                  const double generalize,
                  const baldr::AttributesController& controller) {
  const TileProjection projection{bounds};

  // create clip box with buffer to handle edges that cross boundaries, in MVT units
  const box_vtzero_t clip_box(vtzero::point(-projection.tile_buffer, -projection.tile_buffer),
                              vtzero::point(projection.tile_extent + projection.tile_buffer,
                                            projection.tile_extent + projection.tile_buffer));

  const auto& custom_attribute_defs = reader->GetCustomAttributeDefs();
  EdgesLayerBuilder edges_builder(tile, kEdgeLayerName.data(), controller, custom_attribute_defs);
  EdgesLayerBuilder shortcuts_builder(tile, kShortcutLayerName.data(), controller,
                                      custom_attribute_defs);
  NodesLayerBuilder nodes_builder(tile, kNodeLayerName.data(), controller);
  AccessRestrictionLayerBuilder access_restriction_builder(tile, kAccessRestrictionLayerName.data());
  IncidentLayersBuilder incidents_builder(tile, kIncidentLayerName.data(), controller);
  TurnRestrictionLayerBuilder turn_restriction_builder(tile, kTurnRestrictionLayerName.data());

  std::unordered_set<GraphId> unique_nodes;
  unique_nodes.reserve(edge_ids.size());
  bg::linestring_2d_t mercator_line;
  mercator_line.reserve(20);
  multilinestring_vtzero_t clipped_mvt_lines;
  baldr::graph_tile_ptr edge_tile;

  for (const auto& edge_id : edge_ids) {
    // TODO(nils): create another array for tile level to quickly discard edges on lower zooms
    const auto* edge = reader->directededge(edge_id, edge_tile);

    // filter road classes by zoom
    auto road_class = edge->classification();
    uint32_t road_class_idx = static_cast<uint32_t>(road_class);
    if (z < min_zoom_road_class[road_class_idx]) {
      continue;
    }

    auto edge_info = edge_tile->edgeinfo(edge);
    auto shape = edge_info.shape();
    if (!edge->forward()) {
      std::reverse(shape.begin(), shape.end());
    }

    bool line_leaves_bbox = false;

    linestring_vtzero_t unclipped_mvt_line =
        shape_to_mercator(shape, mercator_line, clip_box, line_leaves_bbox, generalize, z,
                          projection);

    // Must have at least 2 unique points to create a valid linestring
    if (unclipped_mvt_line.size() < 2) {
      continue;
    }
    baldr::graph_tile_ptr opp_tile = edge_tile;
    const DirectedEdge* opp_edge = nullptr;
    GraphId opp_edge_id = reader->GetOpposingEdgeId(edge_id, opp_edge, opp_tile);

    // add turn restrictions
    // skip shortcuts which would only duplicate turn restrictions
    if (!edge->is_shortcut()) {
      build_turn_restrictions_layer(turn_restriction_builder, *reader, edge_id, edge, edge_tile, z,
                                    mercator_line, clip_box, generalize, projection);
      if (opp_edge) {
        build_turn_restrictions_layer(turn_restriction_builder, *reader, opp_edge_id, opp_edge,
                                      opp_tile, z, mercator_line, clip_box, generalize, projection);
      }
    }

    const volatile baldr::TrafficSpeed* forward_traffic = &edge_tile->trafficspeed(edge);
    const volatile baldr::TrafficSpeed* reverse_traffic =
        opp_edge ? &opp_tile->trafficspeed(opp_edge) : nullptr;

    const auto* forward_custom_attributes = edge_tile->custom_attributes_tile();
    const auto* reverse_custom_attributes = opp_edge ? opp_tile->custom_attributes_tile() : nullptr;

    // lambda to add VT line & nodes features
    auto process_single_line = [&](const linestring_vtzero_t& line) {
      if (edge->is_shortcut()) {
        shortcuts_builder.add_feature(line, edge_id, edge, opp_edge_id, opp_edge, forward_traffic,
                                      reverse_traffic, edge_info, forward_custom_attributes,
                                      reverse_custom_attributes);
      } else {
        edges_builder.add_feature(line, edge_id, edge, opp_edge_id, opp_edge, forward_traffic,
                                  reverse_traffic, edge_info, forward_custom_attributes,
                                  reverse_custom_attributes);
        build_access_restrictions_layer(access_restriction_builder, line, edge_tile, opp_tile,
                                        edge_id, opp_edge_id, edge, opp_edge);
      }

      // adding nodes only works if we have the opposing tile, skip for shortcuts
      if (!edge->is_shortcut() && opp_tile) {
        if (const auto& it = unique_nodes.insert(edge->endnode()); it.second) {
          build_nodes_layer(nodes_builder, opp_tile, *it.first, projection);
        }
        if (const auto& it = unique_nodes.insert(opp_edge->endnode()); it.second) {
          build_nodes_layer(nodes_builder, edge_tile, *it.first, projection);
        }
      }
    };

    if (forward_traffic->has_incidents) {
      build_incidents_layer(incidents_builder, edge_id, shape, mercator_line, clip_box, generalize, z,
                            edge_tile, *reader, projection);
    }

    if (opp_edge && reverse_traffic->has_incidents) {
      build_incidents_layer(incidents_builder, opp_edge_id, shape, mercator_line, clip_box,
                            generalize, z, opp_tile, *reader, projection);
    }

    if (!line_leaves_bbox) {
      process_single_line(unclipped_mvt_line);
      continue;
    }

    clipped_mvt_lines.clear();
    // intersect with line with extended tile bbox and remove degenerate lines
    boost::geometry::intersection(clip_box, unclipped_mvt_line, clipped_mvt_lines);
    std::erase_if(clipped_mvt_lines,
                  [](const auto& ls) { return ls.size() < 2 || (ls.size() == 2 && ls[0] == ls[1]); });

    // skip if no clipped segments, i.e. edge is completely outside tile
    if (clipped_mvt_lines.empty()) {
      continue;
    }

    // process each clipped line segment (there may be multiple if line crosses tile multiple
    // times)
    for (const auto& clipped_line : clipped_mvt_lines) {
      process_single_line(clipped_line);
    }
  }
}

} // anonymous namespace

namespace valhalla {
namespace loki {

EdgesLayerBuilder::EdgesLayerBuilder(
    vtzero::tile_builder& tile,
    const char* name,
    const baldr::AttributesController& controller,
    const std::vector<baldr::CustomAttributeDef>& custom_attribute_defs)
    : vtzero::layer_builder(tile, name), controller_(controller),
      custom_attribute_defs_(custom_attribute_defs) {
  key_tile_level_ = add_key_without_dup_check("tile_level");
  key_road_class_ = add_key_without_dup_check("road_class");

  init_attribute_keys(loki::detail::kSharedEdgeAttributes, controller);
  init_attribute_keys(loki::detail::kForwardEdgeAttributes, controller);
  init_attribute_keys(loki::detail::kForwardLiveSpeedAttributes, controller);
  init_attribute_keys(loki::detail::kReverseEdgeAttributes, controller);
  init_attribute_keys(loki::detail::kReverseLiveSpeedAttributes, controller);

  // edge ids don't need all those attributes
  if (controller(kEdgeId)) {
    key_edge_id_fwd_ = add_key_without_dup_check("edge_id:fwd");
    key_edge_id_rev_ = add_key_without_dup_check("edge_id:bwd");
  }

  if (controller(kEdgeCustomAttribute)) {
    key_custom_attributes_.reserve(custom_attribute_defs_.size());
    for (const auto& def : custom_attribute_defs_) {
      const std::string key = std::string(kCustomAttributeKeyPrefix) + def.name;
      key_custom_attributes_.emplace_back(add_key_without_dup_check(key + ":fwd"),
                                          add_key_without_dup_check(key + ":bwd"));
    }
  }
}

void EdgesLayerBuilder::add_custom_attributes(vtzero::linestring_feature_builder& feature,
                                              const baldr::CustomAttributesTile* custom_attributes,
                                              uint32_t edge_index,
                                              bool forward) {
  if (key_custom_attributes_.empty() || !custom_attributes || !*custom_attributes) {
    return;
  }
  for (size_t i = 0; i < custom_attribute_defs_.size(); ++i) {
    const auto& keys = key_custom_attributes_[i];
    feature.add_property(forward ? keys.first : keys.second,
                         vtzero::encoded_property_value(
                             custom_attributes->value(edge_index, custom_attribute_defs_[i])));
  }
}

void EdgesLayerBuilder::add_feature(const std::vector<vtzero::point>& geometry,
                                    baldr::GraphId forward_edge_id,
                                    const baldr::DirectedEdge* forward_edge,
                                    baldr::GraphId reverse_edge_id,
                                    const baldr::DirectedEdge* reverse_edge,
                                    const volatile baldr::TrafficSpeed* forward_traffic,
                                    const volatile baldr::TrafficSpeed* reverse_traffic,
                                    const baldr::EdgeInfo& edge_info,
                                    const baldr::CustomAttributesTile* forward_custom_attributes,
                                    const baldr::CustomAttributesTile* reverse_custom_attributes) {
  assert(forward_edge || reverse_edge);

  const auto* edge = forward_edge ? forward_edge : reverse_edge;
  const GraphId& edge_id = forward_edge ? forward_edge_id : reverse_edge_id;

  // Create linestring feature for this edge
  vtzero::linestring_feature_builder feature{*this};
  feature.set_id(static_cast<uint64_t>(edge_id));
  feature.add_linestring_from_container(geometry);

  // Add shared tile properties (same for both directions)
  feature.add_property(key_tile_level_, vtzero::encoded_property_value(edge_id.level()));
  feature.add_property(key_road_class_,
                       vtzero::encoded_property_value(static_cast<uint32_t>(edge->classification())));

  set_attribute_values(loki::detail::kSharedEdgeAttributes, controller_, feature, *edge, edge_info,
                       nullptr);

  if (forward_edge) {
    if (controller_(kEdgeId))
      feature.add_property(key_edge_id_fwd_, vtzero::encoded_property_value(forward_edge_id.id()));
    set_attribute_values(loki::detail::kForwardEdgeAttributes, controller_, feature, *forward_edge,
                         edge_info, nullptr);
    if (forward_traffic) {
      set_attribute_values(loki::detail::kForwardLiveSpeedAttributes, controller_, feature,
                           *forward_edge, edge_info, forward_traffic);
    }
    add_custom_attributes(feature, forward_custom_attributes, forward_edge_id.id(), true);
  }

  if (reverse_edge && reverse_edge_id.is_valid()) {
    if (controller_(kEdgeId))
      feature.add_property(key_edge_id_rev_, vtzero::encoded_property_value(reverse_edge_id.id()));
    set_attribute_values(loki::detail::kReverseEdgeAttributes, controller_, feature, *reverse_edge,
                         edge_info, nullptr);
    if (reverse_traffic) {
      set_attribute_values(loki::detail::kReverseLiveSpeedAttributes, controller_, feature,
                           *reverse_edge, edge_info, reverse_traffic);
    }
    add_custom_attributes(feature, reverse_custom_attributes, reverse_edge_id.id(), false);
  }

  feature.commit();
}

NodesLayerBuilder::NodesLayerBuilder(vtzero::tile_builder& tile,
                                     const char* name,
                                     const baldr::AttributesController& controller)
    : vtzero::layer_builder(tile, name), controller_(controller) {
  // Pre-add keys for node properties
  key_tile_level_ = add_key_without_dup_check("tile_level");
  key_node_id_ = add_key_without_dup_check("node_id");
  key_node_type_ = add_key_without_dup_check("type");
  key_traffic_signal_ = add_key_without_dup_check("traffic_signal");

  for (const auto& def : loki::detail::kNodeAttributes) {
    if (controller(def.attribute_flag)) {
      this->*(def.key_member) = add_key_without_dup_check(def.key_name);
    }
  }

  if (controller(kAdminCountryCode))
    key_iso_3166_1_ = add_key_without_dup_check("iso_3166_1");
  if (controller(kAdminStateCode))
    key_iso_3166_2_ = add_key_without_dup_check("iso_3166_2");
}

void NodesLayerBuilder::add_feature(const vtzero::point& position,
                                    baldr::GraphId node_id,
                                    const baldr::NodeInfo& node,
                                    const baldr::AdminInfo& admin_info) {
  // Create point feature
  vtzero::point_feature_builder node_feature{*this};
  node_feature.set_id(static_cast<uint64_t>(node_id));
  node_feature.add_point(position);

  // Add tile properties (same structure as edges layer)
  node_feature.add_property(key_tile_level_, vtzero::encoded_property_value(node_id.level()));
  node_feature.add_property(key_node_id_, vtzero::encoded_property_value(node_id.id()));
  node_feature.add_property(key_node_type_,
                            vtzero::encoded_property_value(static_cast<uint32_t>(node.type())));
  node_feature.add_property(key_traffic_signal_,
                            vtzero::encoded_property_value(node.traffic_signal()));

  // Add node properties
  for (const auto& def : loki::detail::kNodeAttributes) {
    if (controller_(def.attribute_flag)) {
      const auto key = this->*(def.key_member);
      node_feature.add_property(key, def.value_func(node));
    }
  }

  if (controller_(kAdminCountryCode))
    node_feature.add_property(key_iso_3166_1_,
                              vtzero::encoded_property_value(admin_info.country_iso()));
  if (controller_(kAdminStateCode))
    node_feature.add_property(key_iso_3166_2_,
                              vtzero::encoded_property_value(admin_info.state_iso()));

  node_feature.commit();
}

AccessRestrictionLayerBuilder::AccessRestrictionLayerBuilder(vtzero::tile_builder& tile,
                                                             const char* name)
    : vtzero::layer_builder(tile, name) {
  // Pre-add keys for node properties
  key_edge_id_ = add_key_without_dup_check("edge_id");
  key_type_ = add_key_without_dup_check("type");
  key_modes_ = add_key_without_dup_check("modes");
  key_except_destination_ = add_key_without_dup_check("except_destination");
  key_value_ = add_key_without_dup_check("value");
}

void AccessRestrictionLayerBuilder::add_feature(
    const std::vector<vtzero::point>& geometry,
    baldr::GraphId forward_edge_id,
    baldr::GraphId reverse_edge_id,
    std::pair<std::span<const baldr::AccessRestriction>, size_t> forward_restrictions,
    std::pair<std::span<const baldr::AccessRestriction>, size_t> reverse_restrictions) {

  assert(forward_edge_id.is_valid() || reverse_edge_id.is_valid());

  // trivially finished
  if (forward_restrictions.first.empty() && reverse_restrictions.first.empty()) {
    return;
  }

  auto add_feature =
      [&](const GraphId edge_id,
          const std::pair<std::span<const baldr::AccessRestriction>, size_t>& restrictions) {
        GraphId restriction_id = edge_id;
        restriction_id.set_id(restrictions.second);
        for (const auto& restriction : restrictions.first) {
          vtzero::linestring_feature_builder feature{*this};
          feature.set_id(static_cast<uint64_t>(restriction_id++));
          feature.add_linestring_from_container(geometry);
          feature.add_property(key_edge_id_, vtzero::encoded_property_value(edge_id.value));
          feature.add_property(key_type_, vtzero::encoded_property_value(
                                              static_cast<uint32_t>(restriction.type())));
          feature.add_property(key_modes_, vtzero::encoded_property_value(
                                               static_cast<uint32_t>(restriction.modes())));
          feature.add_property(key_except_destination_,
                               vtzero::encoded_property_value(
                                   static_cast<bool>(restriction.except_destination())));
          switch (restriction.type()) {
            case AccessType::kDestinationAllowed:
            case AccessType::kHazmat:
              feature.add_property(key_value_, vtzero::encoded_property_value(
                                                   static_cast<bool>(restriction.value())));
              break;
            case AccessType::kMaxHeight:
            case AccessType::kMaxWidth:
            case AccessType::kMaxLength:
            case AccessType::kMaxWeight:
            case AccessType::kMaxAxleLoad:
              feature.add_property(key_value_, vtzero::encoded_property_value(
                                                   static_cast<float>(restriction.value() * 0.01f)));
              break;

            // todo: turn the timed ones into something human readable
            case AccessType::kTimedAllowed:
            case AccessType::kTimedDenied:
            case AccessType::kMaxAxles:
            default:
              feature.add_property(key_value_, vtzero::encoded_property_value(
                                                   static_cast<uint64_t>(restriction.value())));
              break;
          }
          feature.commit();
        }
      };

  add_feature(forward_edge_id, forward_restrictions);
  add_feature(reverse_edge_id, reverse_restrictions);
}

TurnRestrictionLayerBuilder::TurnRestrictionLayerBuilder(vtzero::tile_builder& tile, const char* name)
    : vtzero::layer_builder(tile, name) {
  key_complex_ = add_key_without_dup_check("complex");
  key_modes_ = add_key_without_dup_check("modes");
  key_from_edge_id_ = add_key_without_dup_check("from_edge_id");
  key_to_edge_id_ = add_key_without_dup_check("to_edge_id");
  key_bearing_ = add_key_without_dup_check("bearing");
  key_type_ = add_key_without_dup_check("type");
  key_via_edge_ids_ = add_key_without_dup_check("via_edge_ids");
}

void TurnRestrictionLayerBuilder::add_properties(vtzero::feature_builder& feature,
                                                 const TurnRestrictionProps& props) {
  const auto* complex_tr = props.complex;
  const uint32_t modes = complex_tr ? complex_tr->modes() : kSimpleTurnRestrictionAccess;
  feature.add_property(key_complex_, vtzero::encoded_property_value(complex_tr != nullptr));
  feature.add_property(key_modes_, vtzero::encoded_property_value(modes));
  feature.add_property(key_from_edge_id_, vtzero::encoded_property_value(props.from_edge_id.value));
  feature.add_property(key_to_edge_id_, vtzero::encoded_property_value(props.to_edge_id.value));

  // simple restrictions don't have a type
  if (!complex_tr) {
    return;
  }
  feature.add_property(key_type_,
                       vtzero::encoded_property_value(static_cast<uint32_t>(complex_tr->type())));
  if (!props.via_edge_ids.empty()) {
    feature.add_property(key_via_edge_ids_, vtzero::encoded_property_value(props.via_edge_ids));
  }
}

void TurnRestrictionLayerBuilder::add_line_feature(const TurnRestrictionProps& props,
                                                   const std::vector<vtzero::point>& line) {
  vtzero::linestring_feature_builder feature{*this};
  feature.set_id(props.id);
  feature.add_linestring_from_container(line);
  add_properties(feature, props);
  feature.commit();
}

void TurnRestrictionLayerBuilder::add_point_feature(const TurnRestrictionProps& props,
                                                    const vtzero::point& head,
                                                    uint32_t bearing) {
  vtzero::point_feature_builder feature{*this};
  feature.set_id(props.id);
  feature.add_point(head);
  add_properties(feature, props);
  feature.add_property(key_bearing_, vtzero::encoded_property_value(bearing));
  feature.commit();
}

IncidentLayersBuilder::IncidentLayersBuilder(vtzero::tile_builder& tile,
                                             const char* name,
                                             const baldr::AttributesController& controller)
    : vtzero::layer_builder(tile, name), controller_(controller) {

  for (const auto& def : loki::detail::kIncidentAttributes) {
    if (controller(def.attribute_flag)) {
      this->*(def.key_member) = add_key_without_dup_check(def.key_name);
    }
  }
}

void IncidentLayersBuilder::add_point_feature(const IncidentsTile::Metadata& meta,
                                              const vtzero::point& position) {
  vtzero::point_feature_builder feature{*this};
  feature.add_point(position);
  for (const auto& def : loki::detail::kIncidentAttributes) {
    if (controller_(def.attribute_flag)) {
      const auto key = this->*(def.key_member);
      feature.add_property(key, def.value_func(meta));
    }
  }
  feature.commit();
}

void IncidentLayersBuilder::add_line_feature(const IncidentsTile::Metadata& meta,
                                             const std::vector<vtzero::point>& geometry) {

  vtzero::linestring_feature_builder feature{*this};
  feature.set_id(static_cast<uint64_t>(meta.id()));
  feature.add_linestring_from_container(geometry);
  // Add node properties
  for (const auto& def : loki::detail::kIncidentAttributes) {
    if (controller_(def.attribute_flag)) {
      const auto key = this->*(def.key_member);
      feature.add_property(key, def.value_func(meta));
    }
  }
  feature.commit();
}

std::string loki_worker_t::render_tile(Api& request) {
  const auto& options = request.options();

  vtzero::tile_builder tile;
  const auto z = options.tile_xyz().z();
  if (z < min_zoom_road_class_.front()) {
    return tile.serialize();
  } else if (z > min_zoom_road_class_.back()) {
    // throwing allows clients (mapblibre at least) to overzoom
    throw valhalla_exception_t{175, std::to_string(min_zoom_road_class_.back())};
  }

  // time this whole method and save that statistic
  auto _ = measure_scope_time(request);

  const bool return_verbose = options.verbose() && allow_tile_verbose;

  // creates controller, disables all attributes by default, but respect filters & verbose
  auto get_controller = [&options, &return_verbose]() {
    auto controller = baldr::AttributesController(options, true);
    bool only_base_props = (options.filter_action() == valhalla::no_action && (!return_verbose));
    if (only_base_props)
      controller.set_all(false);
    else if (return_verbose)
      controller.set_all(true);

    return controller;
  };
  auto controller = get_controller();

  std::unordered_set<std::string_view> exclude_layers(options.tile_options().exclude_layers().begin(),
                                                      options.tile_options().exclude_layers().end());

  // do we have it cached?
  const auto x = options.tile_xyz().x();
  const auto y = options.tile_xyz().y();
  const auto tile_path = detail::mvt_local_path(z, x, y, mvt_cache_dir_);
  bool cache_allowed = (z >= mvt_cache_min_zoom_) && !mvt_cache_dir_.empty();
  bool is_cached = false;
  if (cache_allowed) {
    is_cached = std::filesystem::exists(tile_path);
    if (is_cached) {
      std::ifstream tile_file(tile_path, std::ios::binary);
      std::string buffer{std::istreambuf_iterator<char>(tile_file), std::istreambuf_iterator<char>()};
      // we only have cached tiles with all attributes
      if (return_verbose && exclude_layers.empty()) {
        return buffer;
      }
      filter_tile(buffer, tile, controller, exclude_layers);

      return tile.serialize();
    }
    // if we're caching, we need the full attributes
    controller.set_all(true);
  }

  // get lat/lon bbox
  const auto bounds = tile_to_bbox(x, y, z);

  // query edges in bbox, omits opposing edges
  // query edges in bbox, omits opposing edges
  search_.edges_in_bounds(bounds, bbox_intersection_);
  // sort for cache friendliness
  std::vector<GraphId> sorted_ids;
  sorted_ids.reserve(bbox_intersection_.size());
  sorted_ids.assign(bbox_intersection_.begin(), bbox_intersection_.end());
  std::sort(sorted_ids.begin(), sorted_ids.end(), GraphId::cache_comparator);

  // we use generalize as a scaling factor to our default generalization
  const double generalize = options.has_generalize_case() ? options.generalize() : 4.;
  // build the full layers if cache is allowed, else whatever is in the controller
  build_layers(reader, tile, bounds, sorted_ids, min_zoom_road_class_, z, generalize, controller);

  std::string tile_bytes;
  tile.serialize(tile_bytes);

  if (cache_allowed && !is_cached) {
    // atomically create the file
    auto tmp = tile_path;
    tmp += loki::detail::make_temp_name("_XXXXXX.tmp");
    try {
      std::filesystem::create_directories(tmp.parent_path());
    } catch (const std::filesystem::filesystem_error& e) {
      if (e.code() != std::errc::file_exists) {
        throw;
      }
    }
    std::ofstream out(tmp.string(), std::ios::binary);
    out.write(tile_bytes.data(), static_cast<std::streamsize>(tile_bytes.size()));
    out.close();
    if (!out) {
      LOG_WARN("Couldnt cache tile {}", tile_path.string());
    }

    valhalla::filesystem_utils::rename_replace(tmp, tile_path);
  }

  if (return_verbose && exclude_layers.empty()) {
    return tile_bytes;
  } else if (cache_allowed || !exclude_layers.empty()) {
    // only apply filter to the tile if we have a full tile (due to caching) but the request
    // wants a filtered tile

    vtzero::tile_builder filtered_tile;

    // need a fresh controller, the other one might have been changed if it was cacheable
    filter_tile(tile_bytes, filtered_tile, get_controller(), exclude_layers);

    return filtered_tile.serialize();
  }

  // we can only land here if cache isn't allowed, verbose=false and/or a filter is in the request
  return tile_bytes;
}

namespace detail {
/**
 * Make temp file name, mkstemp is POSIX & not implemented on Win
 *
 * @param template_name expects to end on XXXXXX (6 x "X")
 */
std::string make_temp_name(std::string template_name) {
  auto pos = template_name.rfind("XXXXXX");

  std::random_device rd;
  std::mt19937_64 rng((static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd()));

  static const char table[] = "abcdefghijklmnopqrstuvwxyz"
                              "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
                              "0123456789";
  std::uniform_int_distribution<size_t> dist(0, sizeof(table) - 2);

  for (int i = 0; i < 6; ++i)
    template_name[pos + i] = table[dist(rng)];

  return template_name;
}

std::filesystem::path
mvt_local_path(const uint32_t z, const uint32_t x, const uint32_t y, const std::string& root) {
  static std::string kMvtExt = ".mvt";
  // number of cols & rows
  size_t dim = 1ull << z;

  // determine zero padded width for the full path
  size_t max_index = (dim * dim) - 1;
  size_t path_width = static_cast<size_t>(std::log10(max_index)) + 1;
  const size_t remainder = path_width % 3;
  if (remainder) {
    path_width += 3 - remainder;
  }
  assert(path_width % 3 == 0);

  // convert index to zero-padded decimal string
  size_t tile_index = static_cast<size_t>(y) * dim + static_cast<size_t>(x);
  std::ostringstream oss;
  oss << std::setw(path_width) << std::setfill('0') << tile_index;
  std::string path_no_sep = oss.str();

  // split into groups of 3 digits
  std::vector<std::string> groups;
  size_t i = 0;
  while (i < path_no_sep.size()) {
    groups.push_back(path_no_sep.substr(i, 3));
    i += 3;
  }

  std::filesystem::path tile_path = root;
  tile_path /= std::to_string(z);

  // append all groups but the last one, which is the filename
  for (size_t i = 0; i < groups.size() - 1; ++i) {
    tile_path /= groups[i];
  }
  tile_path /= groups.back() + kMvtExt;

  return tile_path;
}
} // namespace detail
} // namespace loki
} // namespace valhalla
