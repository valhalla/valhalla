#include "loki/worker.h"
#include "exceptions.h"
#include "loki/linear_cost_factors.h"
#include "loki/polygon_search.h"
#include "loki/search.h"
#include "midgard/logging.h"

#include <boost/property_tree/ptree.hpp>

#include <algorithm>
#include <cstdint>
#include <format>
#include <functional>
#include <stdexcept>
#include <string>
#include <unordered_set>

using namespace valhalla;
using namespace valhalla::midgard;
using namespace valhalla::baldr;
using namespace valhalla::sif;
using namespace valhalla::loki;

namespace {
constexpr std::string_view kDefaultMaxAge = "1800";

// /height reads only local elevation data
std::unique_ptr<skadi::sample> local_sample(const boost::property_tree::ptree& config) {
  boost::property_tree::ptree local;
  if (auto data = config.get_child_optional("additional_data")) {
    local.put_child("additional_data", *data).erase("elevation_url");
  }
  return skadi::sample::create(local);
}
} // namespace

namespace valhalla {
namespace loki {
std::pair<bool, bool> loki_worker_t::parse_location(valhalla::Location& location) {
  // we need to support both `minimum_reachability` and its directed (inbound/outbound) variants
  std::pair<bool, bool> modified_search_cutoff{false, false};
  bool has_reachability =
      (location.has_minimum_reachability_case() || location.has_minimum_inbound_reachability_case() ||
       location.has_minimum_outbound_reachability_case());
  bool has_direction_agnostic_reachability = location.has_minimum_reachability_case();

  location.set_minimum_inbound_reachability(
      !has_reachability
          ? default_reachability
          : std::min(has_direction_agnostic_reachability ? location.minimum_reachability()
                                                         : location.minimum_inbound_reachability(),
                     max_reachability));

  location.set_minimum_outbound_reachability(
      !has_reachability
          ? default_reachability
          : std::min(has_direction_agnostic_reachability ? location.minimum_reachability()
                                                         : location.minimum_outbound_reachability(),
                     max_reachability));

  if (!location.has_radius_case())
    location.set_radius(default_radius);
  else if (location.radius() > max_radius)
    location.set_radius(max_radius);

  if (!location.has_heading_tolerance_case())
    location.set_heading_tolerance(default_heading_tolerance);

  if (!location.has_node_snap_tolerance_case())
    location.set_node_snap_tolerance(default_node_snap_tolerance);

  const bool has_level =
      location.has_search_filter() && location.search_filter().level() != baldr::kMaxLevel;

  if (!location.has_search_cutoff_case() && !has_level) {
    // no level and no cutoff, provide regular default
    location.set_search_cutoff(default_search_cutoff);
  } else if (location.has_search_cutoff_case() && has_level) {
    // level and cutoff, clamp value to limit candidate search in case of bogus level input
    if (location.search_cutoff() > kMaxIndoorSearchCutoff) {
      modified_search_cutoff.second = true;
      location.set_search_cutoff(kMaxIndoorSearchCutoff);
    }
  } else if (!location.has_search_cutoff_case() && has_level) {
    // level and no cutoff, set special default
    location.set_search_cutoff(kDefaultIndoorSearchCutoff);
    modified_search_cutoff.first = true;
  }
  // if there is a level search filter and
  if (!location.has_street_side_tolerance_case())
    location.set_street_side_tolerance(default_street_side_tolerance);

  if (!location.has_street_side_cutoff_case())
    location.set_street_side_cutoff(valhalla::RoadClass::kServiceOther);

  if (!location.has_street_side_max_distance_case())
    location.set_street_side_max_distance(default_street_side_max_distance);

  if (!location.has_search_filter() || !location.search_filter().has_min_road_class_case())
    location.mutable_search_filter()->set_min_road_class(valhalla::RoadClass::kServiceOther);
  if (!location.search_filter().has_max_road_class_case())
    location.mutable_search_filter()->set_max_road_class(valhalla::RoadClass::kMotorway);
  if (!location.search_filter().has_exclude_closures_case())
    location.mutable_search_filter()->set_exclude_closures(true);
  if (!location.search_filter().has_exclude_closures_case())
    location.mutable_search_filter()->set_exclude_closures(true);
  if (!location.search_filter().has_level())
    location.mutable_search_filter()->set_level(baldr::kMaxLevel);

  // a 0 radius or threshold doesn't make sense, assume defaults and clamp threshold
  if (!location.street_radius()) {
    location.set_street_radius(default_street_hint_radius);
  } else if (location.street_radius() > max_street_hint_radius) {
    location.set_street_radius(max_street_hint_radius);
  }
  if (location.street_threshold() <= 0.f)
    location.set_street_threshold(default_street_hint_threshold);
  location.set_street_threshold(std::clamp(location.street_threshold(), 0.f, 1.f));

  return modified_search_cutoff;
}

void loki_worker_t::parse_locations(google::protobuf::RepeatedPtrField<valhalla::Location>* locations,
                                    Api& request,
                                    std::optional<valhalla_exception_t> required_exception) {
  bool has_302 = false, has_303 = false;

  if (locations->size()) {
    for (auto& location : *locations) {
      std::tie(has_302, has_303) = parse_location(location);
    }
    if (has_302)
      add_warning(request, 302, std::to_string(kDefaultIndoorSearchCutoff));
    if (has_303)
      add_warning(request, 303, std::to_string(kMaxIndoorSearchCutoff));

  } else if (required_exception) {
    throw *required_exception;
  }
}

void loki_worker_t::parse_costing(Api& api, bool allow_none) {
  auto& options = *api.mutable_options();
  // using the costing we can determine what type of edge filtering to use
  if (!allow_none && options.costing_type() == Costing::none_) {
    throw valhalla_exception_t{124};
  }

  if (!allow_hard_exclusions) {
    bool exclusion_detected = false;
    for (auto& pair : options.costings()) {
      auto opts = pair.second.options();
      exclusion_detected = exclusion_detected || opts.exclude_bridges() || opts.exclude_tolls() ||
                           opts.exclude_tunnels() || opts.exclude_highways() ||
                           opts.exclude_ferries();
      opts.set_exclude_bridges(false);
      opts.set_exclude_tolls(false);
      opts.set_exclude_tunnels(false);
      opts.set_exclude_highways(false);
      opts.set_exclude_ferries(false);
    }
    if (exclusion_detected) {
      add_warning(api, 208);
    }
  }

  // Inject custom attribute definitions from the tar descriptor into every Costing entry so the
  // costing constructor can map use_custom_attributes request keys to custom attributes tile columns.
  const auto& ca_defs = reader->GetCustomAttributeDefs();
  for (auto& costing_pair : *options.mutable_costings()) {
    auto* costing = &costing_pair.second;
    costing->clear_custom_attribute_defs();
    for (const auto& def : ca_defs) {
      auto* pbf_def = costing->add_custom_attribute_defs();
      pbf_def->set_name(def.name);
      pbf_def->set_type(static_cast<uint32_t>(def.type));
      pbf_def->set_scale(def.scale);
      pbf_def->set_offset(def.offset);
    }
  }

  const auto& costing_str = Costing_Enum_Name(options.costing_type());
  try {
    // For the begin and end of multimodal we expect you to be walking
    if (options.costing_type() == Costing::multimodal) {
      options.set_costing_type(Costing::pedestrian);
      mode_costing = factory.CreateModeCosting(options, mode);
      options.set_costing_type(Costing::multimodal);
    } // otherwise use the provided costing
    else {
      mode_costing = factory.CreateModeCosting(options, mode);
    }
  } catch (const std::runtime_error&) { throw valhalla_exception_t{125, "'" + costing_str + "'"}; }

  if (options.exclude_polygons_size()) {
    const auto edges = edges_in_rings(options, *reader, mode_costing[static_cast<size_t>(mode)],
                                      max_exclude_polygons_length, max_exclude_polygons_vertices);
    auto& co = *options.mutable_costings()->find(options.costing_type())->second.mutable_options();
    co.mutable_exclude_edges()->Reserve(edges.size());
    for (const auto& edge_id : edges) {
      auto* avoid = co.add_exclude_edges();
      avoid->set_id(edge_id);
      // TODO: set correct percent_along in edges_in_rings (for origin & destination edges)
      avoid->set_percent_along(0);
    }
  }

  // Process avoid locations. Add to a list of edgeids and percent along the edge.
  if (options.exclude_locations_size()) {
    // See if we have avoids and take care of them
    if (static_cast<size_t>(options.exclude_locations_size()) > max_exclude_locations) {
      throw valhalla_exception_t{157, std::to_string(max_exclude_locations)};
    }
    try {
      parse_locations(options.mutable_exclude_locations(), api);
      search_.search(*options.mutable_exclude_locations(), mode_costing[static_cast<size_t>(mode)]);
      search_.clear();
      std::unordered_set<uint64_t> avoids;
      auto& co = *options.mutable_costings()->find(options.costing_type())->second.mutable_options();
      for (const auto& result : options.exclude_locations()) {
        for (const auto& edge : result.correlation().edges()) {
          auto inserted = avoids.insert(GraphId(edge.graph_id()));

          // If this edge Id was inserted add it to the request options (along with percent along)
          // Also insert shortcut edge if one includes this edge
          if (inserted.second) {
            // Add edge and percent along to pbf
            auto* avoid = co.add_exclude_edges();
            avoid->set_id(GraphId(edge.graph_id()));
            avoid->set_percent_along(edge.percent_along());

            // Check if a shortcut exists
            GraphId shortcut = reader->GetShortcut(GraphId(edge.graph_id()));
            if (shortcut.is_valid()) {
              // Check if this shortcut has not been added
              auto shortcut_inserted = avoids.insert(shortcut);
              if (shortcut_inserted.second) {
                avoids.insert(shortcut);

                // Add to pbf (with 0 percent along)
                auto* avoid_shortcut = co.add_exclude_edges();
                avoid_shortcut->set_id(shortcut);
                avoid_shortcut->set_percent_along(0);
              }
            }
          }
        }
      }
    } // swallow all failures on optional avoids
    catch (...) {
      LOG_WARN("Failed to find exclude_locations");
    }
  }

  resolve_linear_cost_factors(api);

  // If more alternates are requested than we support we cap it
  if (options.action() != Options::trace_attributes && options.alternates() > max_alternates)
    options.set_alternates(max_alternates);
  if (options.action() == Options::trace_attributes && options.alternates() > max_trace_alternates)
    options.set_alternates(max_trace_alternates);
}

/**
 * resolves user supplied  features into
 * the edges they cover. A none costing is used on purpose: the features describe geometry, not
 * something the requested mode has to be able to travel on.
 */
void loki_worker_t::resolve_linear_cost_factors(Api& api) {

  auto& options = *api.mutable_options();

  // nothing to do
  if (options.cost_factor_lines().empty()) {
    return;
  }

  // first correlate the end points
  google::protobuf::RepeatedPtrField<Location> endpoints;
  endpoints.Reserve(2 * options.cost_factor_lines_size());

  for (const auto& line : options.cost_factor_lines()) {
    if (line.shape().empty()) {
      throw valhalla_exception_t{173, "feature coordinates are empty"};
    }
    endpoints.Add()->CopyFrom(*line.shape().begin());
    endpoints.Add()->CopyFrom(*line.shape().rbegin());
  }

  for (auto& endpoint : endpoints) {
    apply_trace_location_defaults(endpoint);
    parse_location(endpoint);
  }

  // the provided lines represent subsequent edge shapes
  // so we don't care about costing
  auto none_costing = factory.Create(Costing::none_);
  sif::mode_costing_t none_mode_costing;
  const auto none_mode = none_costing->travel_mode();
  none_mode_costing[static_cast<size_t>(none_mode)] = none_costing;

  try {
    search_.search(endpoints, none_costing);
    search_.clear();
  } catch (const std::exception&) {
    throw valhalla_exception_t{173, "No edges near start/end of linear cost feature."};
  }

  int i = 0;
  for (auto& line : *options.mutable_cost_factor_lines()) {
    if (endpoints.at(2 * i).correlation().edges().empty() ||
        endpoints.at(2 * i + 1).correlation().edges().empty()) {
      throw valhalla_exception_t{173, "No edges near start/end of linear cost feature."};
    }

    // move the correlated start and end back into place
    line.mutable_locations()->Add(std::move(endpoints.at(2 * i)));
    line.mutable_locations()->Add(std::move(endpoints.at(2 * i + 1)));
    ++i;
  }

  const auto failed_lines = add_cost_factor_edges(none_mode_costing, none_mode, *reader, options,
                                                  min_linear_cost_factor, max_linear_cost_edges);
  // the costing used for candidate search predates the resolved edges
  if (const auto& costing = mode_costing[static_cast<size_t>(mode)]) {
    costing->SetCostFactorEdges(options.costings().at(options.costing_type()).options());
  }
  if (!failed_lines.empty()) {
    std::string indices;
    for (const auto idx : failed_lines) {
      indices += (indices.empty() ? "" : ", ") + std::to_string(idx);
    }
    add_warning(api, 216, indices);
  }
}

loki_worker_t::loki_worker_t(const boost::property_tree::ptree& config,
                             const std::shared_ptr<baldr::GraphReader>& graph_reader)
    : service_worker_t(config), config(config),
      reader(graph_reader ? graph_reader
                          : std::make_shared<baldr::GraphReader>(config.get_child("mjolnir"))),
      search_(*reader),
      connectivity_map(config.get<bool>("loki.use_connectivity", true)
                           ? new connectivity_map_t(config.get_child("mjolnir"), reader)
                           : nullptr),
      max_contours(config.get<size_t>("service_limits.isochrone.max_contours")),
      max_contour_min(config.get<size_t>("service_limits.isochrone.max_time_contour")),
      max_contour_km(config.get<size_t>("service_limits.isochrone.max_distance_contour")),
      max_trace_shape(config.get<size_t>("service_limits.trace.max_shape")),
      sample(local_sample(config)),
      max_elevation_shape(config.get<size_t>("service_limits.skadi.max_shape")),
      min_resample(config.get<float>("service_limits.skadi.min_resample")),
      allow_hard_exclusions(config.get<bool>("service_limits.allow_hard_exclusions", false)),
      candidate_query_(*reader,
                       TileHierarchy::levels().back().tiles.TileSize() / 10.0f,
                       TileHierarchy::levels().back().tiles.TileSize() / 10.0f) {

  bbox_intersection_.reserve(1e5); // TODO: how much memory should we reserve for this?

  // Keep a string noting which actions we support, throw if one isnt supported
  Options::Action action;
  for (const auto& kv : config.get_child("loki.actions")) {
    auto path = kv.second.get_value<std::string>();
    if (!Options_Action_Enum_Parse(path, &action)) {
      throw std::runtime_error("Action not supported " + path);
    }
    actions[action] = true;
    action_str.append("'/" + path + "' ");
  }
  // Make sure we have at least something to support!
  if (action_str.empty()) {
    throw std::runtime_error("The config actions for Loki are incorrectly loaded");
  }

  // get /tile parameters
  size_t i = 0;
  const auto max_road_classes = min_zoom_road_class_.size();
  for (const auto& zoom : config.get_child("loki.service_defaults.mvt_min_zoom_road_class")) {
    if (i >= max_road_classes) {
      break;
    }
    min_zoom_road_class_[i] = zoom.second.get_value<uint32_t>();
    if (i > 0 && min_zoom_road_class_[i] < min_zoom_road_class_[i - 1]) {
      throw std::runtime_error("mvt_min_zoom_road_class doesn't accept descending zoom levels");
    }
    ++i;
  }
  if (i != max_road_classes) {
    throw std::runtime_error(
        std::format("mvt_min_zoom_road_class out of bounds, expected {} elements but got {}",
                    max_road_classes, i));
  }

  mvt_headers.emplace_back("Cache-Control",
                           std::format("public, max-age={}",
                                       config.get<std::string>("loki.service_defaults.mvt_max_age",
                                                               kDefaultMaxAge.data())));

  // Build max_locations and max_distance maps
  for (const auto& kv : config.get_child("service_limits")) {
    if (kv.first == "max_exclude_locations" || kv.first == "max_reachability" ||
        kv.first == "max_radius" || kv.first == "max_street_radius" ||
        kv.first == "max_timedep_distance" || kv.first == "max_timedep_distance_matrix" ||
        kv.first == "max_alternates" || kv.first == "max_exclude_polygons_length" ||
        kv.first == "max_exclude_polygons_vertices" ||
        kv.first == "max_distance_disable_hierarchy_culling" || kv.first == "skadi" ||
        kv.first == "status" || kv.first == "tile" || kv.first == "allow_hard_exclusions" ||
        kv.first == "hierarchy_limits" || kv.first == "min_linear_cost_factor" ||
        kv.first == "max_linear_cost_edges") {
      continue;
    }
    if (kv.first != "trace" && kv.first != "auto_pedestrian") {
      max_locations.emplace(kv.first,
                            config.get<size_t>("service_limits." + kv.first + ".max_locations"));
      if (kv.first == "centroid" && max_locations["centroid"] > 127)
        throw std::runtime_error("Max locations for centroid action must be < 128");
    }
    max_distance.emplace(kv.first, config.get<float>("service_limits." + kv.first + ".max_distance"));
    if (kv.first != "centroid" && kv.first != "trace" && kv.first != "isochrone") {
      max_matrix_distance.emplace(kv.first, config.get<float>("service_limits." + kv.first +
                                                              ".max_matrix_distance"));
      max_matrix_locations.emplace(kv.first, config.get<float>("service_limits." + kv.first +
                                                               ".max_matrix_location_pairs"));
    }
  }

  // overwrite config value with hardcoded one since multi-location routes
  // don't make sense for auto_pedestrian
  max_locations.emplace("auto_pedestrian", 2);
  // this should never happen
  if (max_locations.empty()) {
    throw std::runtime_error("Missing max_locations configuration");
  }

  if (max_distance.empty()) {
    throw std::runtime_error("Missing max_distance configuration");
  }

  if (max_matrix_distance.empty()) {
    throw std::runtime_error("Missing max_matrix_distance configuration");
  }

  if (max_matrix_locations.empty()) {
    throw std::runtime_error("Missing max_matrix_location_pairs configuration");
  }

  // we renamed this parameter, but never had a default in code, so fall back to the old name
  auto val = config.get_optional<size_t>("service_limits.pedestrian.min_multimodal_walking_distance");
  if (!val)
    val = config.get_optional<size_t>("service_limits.pedestrian.min_transit_walking_distance");
  min_multimodal_walking_dist = *val;

  val = config.get_optional<size_t>("service_limits.pedestrian.max_multimodal_walking_distance");
  if (!val)
    val = config.get_optional<size_t>("service_limits.pedestrian.max_transit_walking_distance");
  max_multimodal_walking_dist = *val;

  max_exclude_locations = config.get<size_t>("service_limits.max_exclude_locations");
  max_exclude_polygons_length = config.get<float>("service_limits.max_exclude_polygons_length");
  max_exclude_polygons_vertices =
      config.get<size_t>("service_limits.max_exclude_polygons_vertices", 100);
  max_reachability = config.get<unsigned int>("service_limits.max_reachability");
  default_reachability = config.get<unsigned int>("loki.service_defaults.minimum_reachability");
  max_radius = config.get<unsigned int>("service_limits.max_radius");
  default_radius = config.get<unsigned int>("loki.service_defaults.radius");
  default_heading_tolerance = config.get<unsigned int>("loki.service_defaults.heading_tolerance");
  default_node_snap_tolerance = config.get<unsigned int>("loki.service_defaults.node_snap_tolerance");
  default_search_cutoff = config.get<unsigned int>("loki.service_defaults.search_cutoff");
  default_street_side_tolerance =
      config.get<unsigned int>("loki.service_defaults.street_side_tolerance");
  default_street_side_max_distance =
      config.get<unsigned int>("loki.service_defaults.street_side_max_distance");
  default_breakage_distance = config.get<float>("meili.default.breakage_distance");
  max_gps_accuracy = config.get<float>("service_limits.trace.max_gps_accuracy");
  max_search_radius = config.get<float>("service_limits.trace.max_search_radius");
  max_trace_alternates = config.get<unsigned int>("service_limits.trace.max_alternates");
  max_trace_alternates_shape = config.get<size_t>("service_limits.trace.max_alternates_shape");
  max_alternates = config.get<unsigned int>("service_limits.max_alternates");
  allow_status_verbose = config.get<bool>("service_limits.status.allow_verbose", false);
  allow_tile_verbose = config.get<bool>("service_limits.tile.allow_verbose", false);
  max_timedep_dist_matrix = config.get<size_t>("service_limits.max_timedep_distance_matrix", 0);
  // assign max_distance_disable_hierarchy_culling
  max_distance_disable_hierarchy_culling =
      config.get<float>("service_limits.max_distance_disable_hierarchy_culling", 0.f);
  allow_hard_exclusions = config.get<bool>("service_limits.allow_hard_exclusions", false);
  min_linear_cost_factor = config.get<double>("service_limits.min_linear_cost_factor", 1.0);
  max_linear_cost_edges = config.get<uint64_t>("service_limits.max_linear_cost_edges", 50000);
  mvt_cache_dir_ = config.get<std::string>("loki.service_defaults.mvt_cache_dir", "");
  if (!mvt_cache_dir_.empty() && !std::filesystem::exists(mvt_cache_dir_))
    std::filesystem::create_directory(mvt_cache_dir_);
  mvt_cache_min_zoom_ = config.get<uint32_t>("loki.service_defaults.mvt_cache_min_zoom");
  default_street_hint_radius = config.get<unsigned int>("loki.service_defaults.street_radius", 200);
  max_street_hint_radius = config.get<unsigned int>("service_limits.max_street_radius", 5000);
  default_street_hint_threshold = config.get<float>("loki.service_defaults.street_threshold", 0.6);

  // signal that the worker started successfully
  started();
}

void loki_worker_t::cleanup() {
  service_worker_t::cleanup();
  if (reader->OverCommitted()) {
    reader->Trim();
  }
  reader->ClearRetryableFailures();
  bbox_intersection_.clear();
  search_.clear();
}

void loki_worker_t::set_interrupt(const std::function<void()>* interrupt_function) {
  interrupt = interrupt_function;
  reader->SetInterrupt(interrupt);
}

// Check if total arc distance exceeds the max distance limit for disable_hierarchy_pruning.
// If true, add a warning and set the disable_hierarchy_pruning costing option to false.
void loki_worker_t::check_hierarchy_distance(Api& request) {
  auto& options = *request.mutable_options();
  // Bail early if the mode of travel is not vehicular.
  // Bike and pedestrian don't use hierarchies anyway.
  if (options.costing_type() == Costing_Type_bicycle ||
      options.costing_type() == Costing_Type_pedestrian) {
    return;
  }

  // If disable_hierarchy_pruning is not true, skip the rest.
  auto costing_options = options.mutable_costings()->find(options.costing_type());
  if (!costing_options->second.options().disable_hierarchy_pruning()) {
    return;
  }

  // For route action check if total distances between locations exceed the max limit.
  // For matrix action, check every pair of source and target.
  bool max_distance_exceeded = false;
  if (request.options().action() == Options_Action_sources_to_targets) {
    for (auto& source : *options.mutable_sources()) {
      for (auto& target : *options.mutable_targets()) {
        if (to_ll(source).Distance(to_ll(target)) > max_distance_disable_hierarchy_culling) {
          max_distance_exceeded = true;
          break;
        }
      }
    }
  } else {
    auto locations = options.locations();
    float arc_distance = 0.0f;
    for (auto source = locations.begin(); source != locations.end() - 1; ++source) {
      arc_distance += to_ll(*source).Distance(to_ll(*(source + 1)));
      if (arc_distance > max_distance_disable_hierarchy_culling) {
        max_distance_exceeded = true;
        break;
      }
    }
  }

  // Turn off disable_hierarchy_pruning and add a warning if max limit exceeded.
  if (max_distance_exceeded) {
    add_warning(request, 205);
    costing_options->second.mutable_options()->set_disable_hierarchy_pruning(false);
  }
}
#ifdef ENABLE_SERVICES
prime_server::worker_t::result_t
loki_worker_t::work(const std::list<zmq::message_t>& job,
                    void* request_info,
                    const std::function<void()>& interrupt_function) {

  // grab the request info and make sure to record any metrics before we are done
  auto& info = *static_cast<prime_server::http_request_info_t*>(request_info);
  LOG_INFO("Got Loki Request " + std::to_string(info.id));
  Api request;
  prime_server::worker_t::result_t result{true, {}, ""};
  try {
    // request parsing
    auto http_request =
        prime_server::http_request_t::from_string(static_cast<const char*>(job.front().data()),
                                                  job.front().size());
    ParseApi(http_request, request);
    const auto& options = request.options();

    // check there is a valid action
    if (!actions[options.action()]) {
      throw valhalla_exception_t{106, action_str};
    }

    // Set the interrupt function
    service_worker_t::set_interrupt(&interrupt_function);
    // do request specific processing
    switch (options.action()) {
      case Options::route:
      case Options::centroid:
        route(request);
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::locate:
        result = to_response(locate(request), info, request);
        break;
      case Options::sources_to_targets:
      case Options::optimized_route:
        matrix(request);
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::isochrone:
        isochrones(request);
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::trace_attributes:
      case Options::trace_route:
        trace(request);
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::height:
        result = to_response(height(request), info, request);
        break;
      case Options::transit_available:
        result = to_response(transit_available(request), info, request);
        break;
      case Options::status:
        status(request);
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::expansion:
        if (options.expansion_action() == Options::route) {
          route(request);
        } else if (options.expansion_action() == Options::isochrone) {
          isochrones(request);
        } else {
          matrix(request);
        }
        result.messages.emplace_back(request.SerializeAsString());
        break;
      case Options::tile:
        result = to_response(render_tile(request), info, request, mvt_headers);
        break;
      default:
        // apparently you wanted something that we figured we'd support but havent written yet
        throw valhalla_exception_t{107};
    }
  } catch (const valhalla_exception_t& e) {
    LOG_WARN("400::" + std::string(e.what()) + " request_id=" + std::to_string(info.id));
    result = serialize_error(e, info, request);
  } catch (const std::exception& e) {
    LOG_ERROR("500::" + std::string(e.what()) + " request_id=" + std::to_string(info.id));
    result = serialize_error({199, std::string(e.what())}, info, request);
  }

  // keep track of the metrics if the request is going back to the client
  if (!result.intermediate)
    enqueue_statistics(request);

  return result;
}

void run_service(const boost::property_tree::ptree& config) {
  // gracefully shutdown when asked via SIGTERM
  prime_server::quiesce(config.get<unsigned int>("httpd.service.drain_seconds", 28),
                        config.get<unsigned int>("httpd.service.shutdown_seconds", 1));

  // gets requests from the http server
  auto upstream_endpoint = config.get<std::string>("loki.service.proxy") + "_out";
  // sends them on to thor
  auto downstream_endpoint = config.get<std::string>("thor.service.proxy") + "_in";
  // or returns just location information back to the server
  auto loopback_endpoint = config.get<std::string>("httpd.service.loopback");
  auto interrupt_endpoint = config.get<std::string>("httpd.service.interrupt");

  loki_worker_t loki_worker(config);
  prime_server::worker_t worker(zmq_context(), upstream_endpoint, downstream_endpoint,
                                loopback_endpoint, interrupt_endpoint,
                                std::bind(&loki_worker_t::work, std::ref(loki_worker),
                                          std::placeholders::_1, std::placeholders::_2,
                                          std::placeholders::_3),
                                std::bind(&loki_worker_t::cleanup, std::ref(loki_worker)));
  worker.work();

  // TODO: should we listen for SIGINT and terminate gracefully/exit(0)?
}
#endif
} // namespace loki
} // namespace valhalla
