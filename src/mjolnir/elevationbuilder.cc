#include "mjolnir/elevationbuilder.h"
#include "baldr/graphconstants.h"
#include "baldr/graphid.h"
#include "baldr/graphreader.h"
#include "midgard/elevation_encoding.h"
#include "midgard/logging.h"
#include "midgard/pointll.h"
#include "midgard/util.h"
#include "mjolnir/graphtilebuilder.h"
#include "mjolnir/util.h"
#include "scoped_timer.h"
#include "skadi/sample.h"
#include "skadi/util.h"

#include <ankerl/unordered_dense.h>
#include <boost/property_tree/ptree.hpp>

#include <algorithm>
#include <array>
#include <exception>
#include <filesystem>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <random>
#include <thread>
#include <utility>

using namespace valhalla::midgard;
using namespace valhalla::baldr;
using namespace valhalla::mjolnir;

namespace {

// How many meters to resample shape to when checking elevations.
constexpr double POSTING_INTERVAL = 60;

// Do not compute grade for intervals less than 10 meters.
constexpr double kMinimumInterval = 10.0f;

// Interpolation graphs with more nodes than this keep their ground samples, e.g. the elevated roads
// of Shanghai (1.9k nodes) or Tokyo (1.3k).
constexpr size_t kMaxInterpolationNodes = 250;

/**
 * Encode elevation along an edge to store in tiles.
 */
std::vector<int8_t> encode_edge_elevation(const std::vector<double>& heights, uint32_t wayid) {
  // Encode the elevation.
  bool error = false;
  std::vector<int8_t> encoded = encode_elevation(heights, error);
  if (error) {
    double diff = 0;
    for (size_t i = 1; i < heights.size(); i++) {
      auto d = std::abs(heights[i] - heights[i - 1]);
      diff = d < diff ? diff : d;
      LOG_DEBUG("  " + std::to_string(heights[i]));
    }
    LOG_DEBUG("edge elevation wayid = " + std::to_string(wayid) + " exceeds difference with " +
              std::to_string(diff) + " meters.");
    build_stats::get().increment(build_stats::kExceededElevationDiff);
  }
  return encoded;
}

// Bridges, tunnels and ferries get no elevation of their own; it is interpolated between nodes.
bool is_interpolated(const DirectedEdge& edge) {
  return edge.bridge() || edge.tunnel() || edge.use() == Use::kFerry || edge.use() == Use::kRailFerry;
}

// The smallest id among the node and its siblings on other hierarchy levels, the same on every level.
GraphId canonical_id(const GraphTile& tile, const NodeInfo& node, GraphId node_id) {
  for (uint32_t i = 0; i < node.transition_count(); ++i) {
    node_id = std::min(node_id, tile.transition(node.transition_index() + i)->endnode());
  }
  return node_id;
}

// Connected bridge/tunnel/ferry edges with their inner nodes and the outer nodes around them.
// `build()` constructs the graph by traversing edges and finding all relevant nodes, and
// `interpolate()` propagates heights from outer nodes (nodes where sampling makes sense) inwards.
struct InterpolationGraph {
  struct Edge {
    uint32_t end_index; // index in `nodes`
    uint32_t length;    // meters
  };

  struct Node {
    GraphId id;
    bool outer = false;
    double height = 0;
    std::vector<Edge> edges;
  };

  std::vector<Node> nodes;
  bool too_large = false;

  static InterpolationGraph
  build(GraphReader& graphreader, const GraphId& start_canonical_id, valhalla::skadi::sample& sample);
  void interpolate(ankerl::unordered_dense::map<GraphId, std::optional<double>>& heights) const;
};

// Traverse the graph and find all nodes whose elevation should be interpolated because they are
// fully surrounded by `is_interpolated` edges.
InterpolationGraph InterpolationGraph::build(GraphReader& graphreader,
                                             const GraphId& start_canonical_id,
                                             valhalla::skadi::sample& sample) {
  InterpolationGraph graph;
  ankerl::unordered_dense::map<GraphId, uint32_t> index_by_id;

  // Start point of expansion
  index_by_id.emplace(start_canonical_id, 0);
  graph.nodes.push_back({start_canonical_id});

  // `graph.nodes` is an expansion queue here - we push new nodes into it
  for (uint32_t node_index = 0; node_index < graph.nodes.size(); ++node_index) {
    if (node_index == kMaxInterpolationNodes) {
      graph.too_large = true;
      return graph;
    }

    bool outer = false;
    std::vector<std::pair<GraphId, uint32_t>> next_edges;
    auto scan_edges = [&](const graph_tile_ptr& tile, const NodeInfo* node) {
      for (uint32_t i = 0; i < node->edge_count() && !outer; ++i) {
        const DirectedEdge* edge = tile->directededge(node->edge_index() + i);
        if (edge->is_shortcut()) {
          // Shortcuts inherit tunnel/bridge flags but jump far past the nodes we care about,
          // so following it would add a distant outer node.
          continue;
        }
        if (is_interpolated(*edge)) {
          next_edges.emplace_back(edge->endnode(), edge->length());
        } else {
          outer = true; // see `&& !outer` in the for loop
        }
      }
    };

    // Scan all outgoing edges on this and other hierarchy levels
    const GraphId node_id = graph.nodes[node_index].id;
    auto tile = graphreader.GetGraphTile(node_id);
    const NodeInfo* node = tile->node(node_id);
    scan_edges(tile, node);
    for (uint32_t i = 0; i < node->transition_count(); ++i) {
      const GraphId other_level_id = tile->transition(node->transition_index() + i)->endnode();
      auto other_level_tile = graphreader.GetGraphTile(other_level_id);
      scan_edges(other_level_tile, other_level_tile->node(other_level_id));
    }

    if (outer) {
      graph.nodes[node_index].outer = true;
      graph.nodes[node_index].height = sample.get(tile->get_node_ll(node_id));
      continue; // do not expand outer nodes
    }

    for (const auto& [end_node_id, length] : next_edges) {
      auto end_tile = graphreader.GetGraphTile(end_node_id);
      auto id = canonical_id(*end_tile, *end_tile->node(end_node_id), end_node_id);
      auto [it, inserted] = index_by_id.emplace(id, static_cast<uint32_t>(graph.nodes.size()));
      if (inserted) {
        graph.nodes.push_back({id});
      }
      const uint32_t end_index = it->second;

      // We add two edges because we never expand outer nodes and we need edges from them in
      // `interpolate()` to propagate weighted heights.
      graph.nodes[node_index].edges.push_back({end_index, length});
      graph.nodes[end_index].edges.push_back({node_index, length});
    }
  }
  return graph;
}

// Blends outer node heights into inner nodes by inverse graph distance, which is plain linear
// interpolation for a graph with two outer nodes.
void InterpolationGraph::interpolate(
    ankerl::unordered_dense::map<GraphId, std::optional<double>>& heights) const {
  using label_t = std::pair<uint32_t, uint32_t>;
  std::vector<double> weight_sum(nodes.size(), 0);
  std::vector<double> weighted_height_sum(nodes.size(), 0);
  std::vector<uint32_t> distance(nodes.size());

  // Expand from each outer node and accumulate its impact on inner nodes.
  for (uint32_t outer_index = 0; outer_index < nodes.size(); ++outer_index) {
    const auto& outer_node = nodes[outer_index];
    if (!outer_node.outer || outer_node.height == valhalla::skadi::kNoDataValue) {
      continue;
    }

    // Dijkstra expansion to all other nodes, accumulating weighted heights
    std::fill(distance.begin(), distance.end(), std::numeric_limits<uint32_t>::max());
    std::priority_queue<label_t, std::vector<label_t>, std::greater<>> queue;
    distance[outer_index] = 0;
    queue.emplace(0, outer_index);
    while (!queue.empty()) {
      const auto [path_length, node_index] = queue.top();
      queue.pop();
      if (path_length > distance[node_index] ||
          // skip outer nodes other than the first one
          (node_index != outer_index && nodes[node_index].outer)) {
        continue;
      }

      if (path_length != 0) {
        weighted_height_sum[node_index] += outer_node.height / path_length;
        weight_sum[node_index] += 1. / path_length;
      }

      for (const auto& edge : nodes[node_index].edges) {
        const uint32_t next_path = path_length + edge.length;
        if (next_path < distance[edge.end_index]) {
          distance[edge.end_index] = next_path;
          queue.emplace(next_path, edge.end_index);
        }
      }
    }
  }

  // Turn the sums into averages based on weights (distances)
  for (uint32_t node_index = 0; node_index < nodes.size(); ++node_index) {
    const auto& node = nodes[node_index];
    if (!node.outer) {
      heights[node.id] =
          weight_sum[node_index] > 0
              ? std::optional<double>(weighted_height_sum[node_index] / weight_sum[node_index])
              : std::nullopt;
    }
  }
}

// Edge's elevation data, shared by 2 directed edges
struct EdgeElevation {
  uint32_t edge; // the first directed edge using it
  bool interpolated = false;
  uint32_t first_point = 0; // in the tile batch
  // every POSTING_INTERVAL for grades; interpolated edges sample only both ends
  uint32_t grade_points = 0;
  // the encoded profile, after the grade points; none for shortcuts and interpolated edges
  uint32_t profile_points = 0;
  // forward, then reverse
  std::array<uint32_t, 2> weighted_grade{};
  std::array<float, 2> max_up_slope{};
  std::array<float, 2> max_down_slope{};
  uint32_t new_offset = 0;
};

// One batch for the whole tile, so a source reads each of its tiles once: node lat,lngs, then each
// EdgeInfo's 60 m grade points and its <=32 m profile, recording where each EdgeInfo's points are
std::pair<std::map<uint32_t, EdgeElevation>, std::vector<double>>
sample_tile(GraphTileBuilder& tilebuilder, valhalla::skadi::sample& sample) {
  // an upper bound of the batch: the nodes and every EdgeInfo's grade and profile points
  size_t capacity = tilebuilder.header()->nodecount();
  // by EdgeInfo offset, ordered because new offsets add up EdgeInfo sizes in that order
  std::map<uint32_t, EdgeElevation> edges;
  for (uint32_t i = 0; i < tilebuilder.header()->directededgecount(); ++i) {
    const auto& de = tilebuilder.directededge_builder(i);
    edges.try_emplace(de.edgeinfo_offset(), EdgeElevation{i});

    capacity += de.length() / POSTING_INTERVAL + 3;
    capacity += encoded_elevation_count(de.length()) + 2;
  }

  std::vector<PointLL> points;
  points.reserve(capacity);
  for (uint32_t i = 0; i < tilebuilder.header()->nodecount(); ++i) {
    points.push_back(tilebuilder.node_builder(i).latlng(tilebuilder.header()->base_ll()));
  }

  for (auto& [offset, elevation] : edges) {
    const DirectedEdge& directededge = tilebuilder.directededge_builder(elevation.edge);
    // Get the shape and length
    auto shape = tilebuilder.edgeinfo(&directededge).shape();
    auto length = directededge.length();

    // Evenly sample the shape and add the last shape point. TODO - if close to the end do not!
    std::vector<PointLL> resampled =
        valhalla::midgard::resample_spherical_polyline(shape, POSTING_INTERVAL);
    resampled.push_back(shape.back());

    elevation.first_point = points.size();
    elevation.grade_points = resampled.size();
    elevation.interpolated = is_interpolated(directededge);
    if (elevation.interpolated) {
      points.push_back(resampled.front());
      points.push_back(resampled.back());
    } else {
      points.insert(points.end(), resampled.begin(), resampled.end());
      // Shortcuts are resolved into underlying edges before reading elevation
      if (!directededge.is_shortcut()) {
        // Uniformly resample the polyline to create the desired number of vertices
        uint32_t n = encoded_elevation_count(length) + 2;
        auto profile = valhalla::midgard::uniform_resample_spherical_polyline(shape, length, n);
        elevation.profile_points = profile.size();
        points.insert(points.end(), profile.begin(), profile.end());
      }
    }
  }
  return {std::move(edges), sample.get_all(points)};
}

void add_elevations_to_single_tile(GraphReader& graphreader,
                                   std::mutex& graphreader_lck,
                                   valhalla::skadi::sample& sample,
                                   const GraphId tile_id) {
  // Get the tile. Serialize the entire tile?
  GraphTileBuilder tilebuilder(graphreader.tile_dir(), tile_id, true);

  // Set the has_elevation flag. TODO - do we need to know if any elevation is actually
  // retrieved/used?
  tilebuilder.header_builder().set_has_elevation(true);

  // `samples` hold elevation for all nodes first and then elevation for `edges`
  auto [edges, samples] = sample_tile(tilebuilder, sample);

  // Iterate through the nodes edges, get the node lat,lng, sample and store elevation.
  std::vector<uint32_t> inner_nodes;
  for (uint32_t i = 0; i < tilebuilder.header()->nodecount(); ++i) {
    // Get a writeable reference to the node edge
    NodeInfo& nodeinfo = tilebuilder.node_builder(i);
    nodeinfo.set_elevation(samples[i]);

    // If all of the node's edges should have interpolated elevation, interpolate the node as well
    bool inner = true;
    for (uint32_t j = 0; j < nodeinfo.edge_count(); ++j) {
      const DirectedEdge& edge = tilebuilder.directededge_builder(nodeinfo.edge_index() + j);
      if (!is_interpolated(edge)) {
        inner = false;
        break;
      }
    }
    if (inner) {
      inner_nodes.push_back(i);
    }
  }

  // Reuse interpolated heights if we have already seen the node during an "interpolation expansion".
  // Some tunnel/bridge/ferry networks are too big for this algo, so we mark them with `std::nullopt`.
  // It might also happen that the node has a non-interpolated edge on another level.
  ankerl::unordered_dense::map<GraphId, std::optional<double>> inner_heights;
  for (uint32_t i : inner_nodes) {
    // Elevation is built after hierarchies, so some nodes might have siblings on other levels
    const GraphId node_canonical_id = canonical_id(tilebuilder, tilebuilder.node_builder(i),
                                                   GraphId(tile_id.tileid(), tile_id.level(), i));
    auto it = inner_heights.find(node_canonical_id);
    if (it == inner_heights.end()) {
      // Seen for the first time - explore the graph and, if it has a reasonable size, interpolate it
      const InterpolationGraph graph =
          InterpolationGraph::build(graphreader, node_canonical_id, sample);
      if (graph.too_large) {
        // Skip that one, but mark nodes to avoid repeated expansions
        for (const auto& node : graph.nodes) {
          inner_heights.try_emplace(node.id, std::nullopt);
        }
      } else {
        graph.interpolate(inner_heights);
      }
      // `try_emplace` will update the iterator if the node is still not in `inner_heights`, which
      // might happen if the node has a regular edge on another level.
      it = inner_heights.try_emplace(node_canonical_id, std::nullopt).first;
    }
    if (it->second) {
      tilebuilder.node_builder(i).set_elevation(*it->second);
    }
  }

  // Compute the attributes of each EdgeInfo and add its encoded elevation, in offset order
  uint32_t new_offset = 0;
  for (auto& [offset, elevation] : edges) {
    const DirectedEdge& directededge = tilebuilder.directededge_builder(elevation.edge);
    auto length = directededge.length();
    const auto first = samples.begin() + elevation.first_point;

    // Grade estimation and max slopes
    std::tuple<double, double, double, double> forward_grades(0.0, 0.0, 0.0, 0.0);
    std::tuple<double, double, double, double> reverse_grades(0.0, 0.0, 0.0, 0.0);

    // Get the heights at each sampled point.
    std::vector<double> heights(elevation.grade_points);
    if (elevation.interpolated) {
      // Get height at beginning and end of the edge
      heights[0] = first[0];
      float dh = (first[1] - heights[0]) / heights.size();
      for (size_t i = 1; i < heights.size(); ++i) {
        heights[i] = heights[i - 1] + dh;
      }
    } else {
      std::copy_n(first, heights.size(), heights.begin());
    }

    // Compute "weighted" grades as well as max grades in both directions. Valid range
    // for weighted grades is between -10 and +15 which is then mapped to a value
    // between 0 to 15 for use in costing.
    auto grades = valhalla::skadi::weighted_grade(heights, POSTING_INTERVAL);
    if (length < kMinimumInterval) {
      // Keep the default grades - but set the mean elevation
      forward_grades = std::make_tuple(0.0, 0.0, 0.0, std::get<3>(grades));
      reverse_grades = std::make_tuple(0.0, 0.0, 0.0, std::get<3>(grades));
    } else {
      // Set the forward grades. Reverse the path and compute the
      // weighted grade in reverse direction.
      forward_grades = grades;
      std::reverse(heights.begin(), heights.end());
      reverse_grades = valhalla::skadi::weighted_grade(heights, POSTING_INTERVAL);
    }

    float mean_elevation = std::get<3>(forward_grades);
    uint32_t forward_grade = static_cast<uint32_t>(std::get<0>(forward_grades) * .6 + 6.5);
    uint32_t reverse_grade = static_cast<uint32_t>(std::get<0>(reverse_grades) * .6 + 6.5);
    elevation.weighted_grade = {forward_grade, reverse_grade};
    elevation.max_up_slope = {float(std::get<1>(forward_grades)), float(std::get<1>(reverse_grades))};
    elevation.max_down_slope = {float(std::get<2>(forward_grades)),
                                float(std::get<2>(reverse_grades))};

    // Store the new edge info offset
    elevation.new_offset = new_offset;

    // Encode elevation along the edge and add to EdgeInfo along with the mean elevation.
    // Skip for shortcuts as they are resolved into underlying edges before reading elevation.
    // Skip for bridges, tunnels and ferries/rail-shuttles as elevation for them should be
    // linearly interpolated between nodes and runtime does this.
    // Increment the new edge info offset.
    std::vector<int8_t> encoded;
    if (elevation.profile_points > 0) {
      auto wayid = tilebuilder.edgeinfo(&directededge).wayid();
      const auto profile = first + elevation.grade_points;
      encoded = encode_edge_elevation({profile, profile + elevation.profile_points}, wayid);
    }
    new_offset += tilebuilder.set_elevation(offset, mean_elevation, std::move(encoded));
  }

  // Iterate through the directed edges
  for (uint32_t i = 0; i < tilebuilder.header()->directededgecount(); ++i) {
    // Get a writeable reference to the directed edge
    DirectedEdge& directededge = tilebuilder.directededge_builder(i);
    const EdgeElevation& elevation = edges.at(directededge.edgeinfo_offset());

    // Edge elevation information. If the edge is forward (with respect to the shape)
    // use the first value, otherwise use the second.
    const size_t direction = directededge.forward() ? 0 : 1;
    uint32_t weighted_grade = elevation.weighted_grade[direction];
    float max_up_slope = elevation.max_up_slope[direction];
    float max_down_slope = elevation.max_down_slope[direction];

    // Interpolated edge grades come from the ground height at both ends, which can be the terrain
    // above a tunnel or a steep bank at a ferry landing. Note - elevation along a route is "fixed"
    // for these cases but weighted grade can cause route issues.
    if (is_interpolated(directededge)) {
      // Clamp grades to +/- 3% (weighted grade values between 4 and 8)
      weighted_grade = std::clamp(weighted_grade, 4u, 8u);
      max_up_slope = std::min(3.0f, max_up_slope);
      max_down_slope = std::max(-3.0f, max_down_slope);
    }
    directededge.set_weighted_grade(weighted_grade);
    directededge.set_max_up_slope(max_up_slope);
    directededge.set_max_down_slope(max_down_slope);
    directededge.set_edgeinfo_offset(elevation.new_offset);
  }

  // Update the tile
  tilebuilder.StoreTileData();

  // Check if we need to clear the tile cache
  if (graphreader.OverCommitted()) {
    graphreader_lck.lock();
    graphreader.Trim();
    graphreader_lck.unlock();
  }
}

/**
 * Adds elevation to a set of tiles. Each thread pulls a tile of the queue
 */
void add_elevations_to_multiple_tiles(const boost::property_tree::ptree& pt,
                                      std::deque<GraphId>& tilequeue,
                                      std::mutex& lock,
                                      valhalla::skadi::sample& sample,
                                      std::exception_ptr& error) try {
  // Local Graphreader
  GraphReader graphreader(pt.get_child("mjolnir"));

  // Check for more tiles
  while (true) {
    lock.lock();
    if (tilequeue.empty()) {
      lock.unlock();
      break;
    }
    // Get the next tile Id
    GraphId tile_id = tilequeue.front();
    tilequeue.pop_front();
    lock.unlock();

    add_elevations_to_single_tile(graphreader, lock, sample, tile_id);
  }
} catch (...) {
  // an exception escaping a std::thread calls std::terminate; Build rethrows it after join
  error = std::current_exception();
}

std::deque<GraphId> get_tile_ids(const boost::property_tree::ptree& pt) {
  std::deque<GraphId> tilequeue;
  GraphReader reader(pt.get_child("mjolnir"));
  // Create a randomized queue of tiles (at all levels) to work from
  auto tileset = reader.GetTileSet();
  for (const auto& id : tileset)
    tilequeue.emplace_back(id);

  std::random_device rd;
  std::shuffle(tilequeue.begin(), tilequeue.end(), std::mt19937(rd()));

  return tilequeue;
}

} // namespace

namespace valhalla {
namespace mjolnir {

void ElevationBuilder::Build(const boost::property_tree::ptree& pt,
                             std::deque<baldr::GraphId> tile_ids) {

  const auto elevation = pt.get<std::string>("additional_data.elevation", "");
  if (pt.get<std::string>("additional_data.elevation_url", "").empty() &&
      !std::filesystem::exists(elevation)) {
    LOG_WARN("Elevation source " + elevation + " does not exist");
    return;
  }

  SCOPED_TIMER();
  std::unique_ptr<skadi::sample> sample = skadi::sample::create(pt);
  std::uint32_t nthreads =
      std::max(static_cast<std::uint32_t>(1),
               pt.get<std::uint32_t>("mjolnir.concurrency", std::thread::hardware_concurrency()));

  if (tile_ids.empty())
    tile_ids = get_tile_ids(pt);

  std::vector<std::shared_ptr<std::thread>> threads(nthreads);

  LOG_INFO("Adding elevation to " + std::to_string(tile_ids.size()) + " tiles with " +
           std::to_string(nthreads) + " threads...");
  std::mutex lock;
  std::vector<std::exception_ptr> errors(nthreads);
  for (size_t i = 0; i < threads.size(); ++i) {
    threads[i] = std::make_shared<std::thread>(add_elevations_to_multiple_tiles, std::cref(pt),
                                               std::ref(tile_ids), std::ref(lock), std::ref(*sample),
                                               std::ref(errors[i]));
  }

  for (auto& thread : threads) {
    thread->join();
  }
  for (const auto& error : errors) {
    if (error) {
      std::rethrow_exception(error);
    }
  }

  LOG_INFO("Finished");
}

} // namespace mjolnir
} // namespace valhalla
