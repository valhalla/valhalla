#ifndef VALHALLA_SIF_DYNAMICCOST_H_
#define VALHALLA_SIF_DYNAMICCOST_H_

#include <valhalla/baldr/accessrestriction.h>
#include <valhalla/baldr/datetime.h>
#include <valhalla/baldr/directededge.h>
#include <valhalla/baldr/graphconstants.h>
#include <valhalla/baldr/graphid.h>
#include <valhalla/baldr/graphtile.h>
#include <valhalla/baldr/graphtileptr.h>
#include <valhalla/baldr/nodeinfo.h>
#include <valhalla/baldr/rapidjson_fwd.h>
#include <valhalla/baldr/time_info.h>
#include <valhalla/baldr/timedomain.h>
#include <valhalla/baldr/transitdeparture.h>
#include <valhalla/midgard/util.h>
#include <valhalla/proto/info.pb.h>
#include <valhalla/proto/options.pb.h>
#include <valhalla/sif/costconstants.h>
#include <valhalla/sif/edgelabel.h>
#include <valhalla/thor/edgestatus.h>

#include <boost/container/small_vector.hpp>

#include <cstdint>
#include <memory>
#include <unordered_map>

// macros aren't great but writing these out for every option is an abomination worse than this macro

/**
 * this macro takes a ranged_default_t and uses it to make sure user provided values (in json or in
 * pbf) are in range before setting it on the costing options
 *
 * @param costing_options  pointer to protobuf costing options object
 * @param range            ranged_default_t object which will check any provided values are in range
 * @param json             rapidjson value object which should contain user provided costing options
 * @param json_key         the json key to use to pull a user provided value out of the json
 * @param option_name      the name of the option will be set on the costing options object
 */

#define JSON_PBF_RANGED_DEFAULT(costing_options, range, json, json_key, option_name, warnings)       \
  {                                                                                                  \
    bool clamped = false;                                                                            \
    costing_options->set_##option_name(                                                              \
        range(rapidjson::get<decltype(range.def)>(json, json_key,                                    \
                                                  costing_options->has_##option_name##_case()        \
                                                      ? costing_options->option_name()               \
                                                      : range.def),                                  \
              clamped));                                                                             \
    if (clamped) {                                                                                   \
      auto warning = warnings.Add();                                                                 \
      warning->set_description("'" + std::string(json_key) + "' has been clamped to " +              \
                               std::to_string(range.def));                                           \
                                                                                                     \
      warning->set_code(500);                                                                        \
    }                                                                                                \
  }

/**
 * same as above, but for costing options without pbf's awful oneof
 *
 * @param costing_options  pointer to protobuf costing options object
 * @param range            ranged_default_t object which will check any provided values are in range
 * @param json             rapidjson value object which should contain user provided costing options
 * @param json_key         the json key to use to pull a user provided value out of the jsonn
 * @param option_name      the name of the option will be set on the costing options object
 */

#define JSON_PBF_RANGED_DEFAULT_V2(costing_options, range, json, json_key, option_name, warnings)    \
  {                                                                                                  \
    bool clamped = false;                                                                            \
    costing_options->set_##option_name(                                                              \
        range(rapidjson::get<decltype(range.def)>(json, json_key,                                    \
                                                  costing_options->option_name()                     \
                                                      ? costing_options->option_name()               \
                                                      : range.def),                                  \
              clamped));                                                                             \
    if (clamped) {                                                                                   \
      auto warning = warnings.Add();                                                                 \
      warning->set_description("'" + std::string(json_key) + "' has been clamped to " +              \
                               std::to_string(range.def));                                           \
                                                                                                     \
      warning->set_code(500);                                                                        \
    }                                                                                                \
  }

/**
 * this macro takes a default value and uses it when no user provided values exist (in json or in pbf)
 * to set the option on the costing options object
 *
 * @param costing_options  pointer to protobuf costing options object
 * @param def              the default value which is used when neither json nor pbf is provided
 * @param json             rapidjson value object which should contain user provided costing options
 * @param json_key         the json key to use to pull a user provided value out of the json
 * @param option_name      the name of the option will be set on the costing options object
 */

#define JSON_PBF_DEFAULT(costing_options, def, json, json_key, option_name)                          \
  {                                                                                                  \
    costing_options->set_##option_name(                                                              \
        rapidjson::get<std::remove_cv<std::remove_reference<decltype(def)>::type>::                  \
                           type>(json, json_key,                                                     \
                                 costing_options->has_##option_name##_case()                         \
                                     ? costing_options->option_name()                                \
                                     : def));                                                        \
  }

/**
 * same as above, but for costing options without pbf's awful oneof
 *
 * @param costing_options  pointer to protobuf costing options object
 * @param def              the default value which is used when neither json nor pbf is provided
 * @param json             rapidjson value object which should contain user provided costing options
 * @param json_key         the json key to use to pull a user provided value out of the json
 * @param option_name      the name of the option will be set on the costing options object
 */

#define JSON_PBF_DEFAULT_V2(costing_options, def, json, json_key, option_name)                       \
  {                                                                                                  \
    costing_options->set_##option_name(                                                              \
        rapidjson::get<std::remove_cv<                                                               \
            std::remove_reference<decltype(def)>::type>::type>(json, json_key,                       \
                                                               costing_options->option_name()        \
                                                                   ? costing_options->option_name()  \
                                                                   : def));                          \
  }

namespace valhalla {
namespace sif {

struct cost_edge_t {
  double start{0.};
  double end{1.};
  double factor{1.};
};

struct custom_cost_t {
  std::vector<cost_edge_t> ranges;
  double avg_factor{1.};
  uint32_t allow_types{baldr::kAllowNone};

  // once ranges are filled up, sort and compute average
  // returns the minimum factor
  double sort_and_find_smallest();
};

// Holds a range plus a default value for that range
template <class T> struct ranged_default_t {
  T min, def, max;

  // Returns the value snapped to the default if outside of the range
  T operator()(const T& value, bool& clamped) const {
    if (value < min || value > max) {
      clamped = true;
      return def;
    }
    return value;
  }
};

const std::unordered_map<Costing::Type, std::vector<Costing::Type>> kCostingTypeMapping{
    {Costing::none_, {Costing::none_}},
    {Costing::bicycle, {Costing::bicycle}},
    {Costing::bus, {Costing::bus}},
    {Costing::motor_scooter, {Costing::motor_scooter}},
    {Costing::multimodal, {Costing::multimodal, Costing::transit, Costing::pedestrian}},
    {Costing::pedestrian, {Costing::pedestrian}},
    {Costing::transit, {Costing::transit, Costing::pedestrian}},
    {Costing::truck, {Costing::truck}},
    {Costing::motorcycle, {Costing::motorcycle}},
    {Costing::taxi, {Costing::taxi}},
    {Costing::auto_, {Costing::auto_}},
    {Costing::bikeshare, {Costing::bikeshare, Costing::pedestrian, Costing::bicycle}},
    {Costing::auto_pedestrian, {Costing::auto_pedestrian, Costing::pedestrian, Costing::auto_}},
};

const sif::Cost kNoCost(0.0f, 0.0f);

// Default unit size (seconds) for cost sorting.
constexpr uint32_t kDefaultUnitSize = 1;

// Maximum penalty allowed. Cannot be too high because sometimes one cannot avoid a particular
// attribute or condition to complete a route.
constexpr float kMaxPenalty = 12.0f * midgard::kSecPerHour; // 12 hours
constexpr float kMinFactor = 0.1f;
constexpr float kMaxFactor = 100000.0f;

// Maximum ferry penalty (when use_ferry == 0 or use_rail_ferry == 0). Can't make this too large
// since a ferry is sometimes required to complete a route.
constexpr float kMaxFerryPenalty = 6.0f * midgard::kSecPerHour; // 6 hours

// Default uturn costs
constexpr float kTCUnfavorablePencilPointUturn = 15.f;
constexpr float kTCUnfavorableUturn = 600.f;
constexpr float kTCNameInconsistentUturn = 10.f;

// Maximum highway avoidance bias (modulates the highway factors based on road class)
constexpr float kMaxHighwayBiasFactor = 8.0f;

/**
 * Mask values used in the allowed function by loki::reach to control how conservative
 * the decision should be. By default allowed methods will not disallow start/end/simple
 * restrictions/shortcuts and closures are determined by the costing configuration
 */
constexpr uint16_t kDisallowNone = 0x0;
constexpr uint16_t kDisallowStartRestriction = 0x1;
constexpr uint16_t kDisallowEndRestriction = 0x2;
constexpr uint16_t kDisallowSimpleRestriction = 0x4;
constexpr uint16_t kDisallowClosure = 0x8;
constexpr uint16_t kDisallowShortcut = 0x10;

// The basic costing for an edge is a trade off between time and distance. We allow the user to
// specify which one is more important to them and then we use a linear combination to combine the two
// into a final metric. The problem is that time in seconds and length in meters have two wildly
// different ranges, so the linear combination always favors length vs time. What we do to combat this
// is to change length units into time units by multiplying by the reciprocal of a constant speed.
// This means basically changes the units of distance to be more in the same ballpark as the units of
// time and makes the linear combination make more sense.
constexpr float kInvMedianSpeed = 1.f / 16.f; // about 37mph

constexpr std::array<float, 253> populate_speedfactor() {
  std::array<float, 253> speedfactor{};
  speedfactor[0] = midgard::kSecPerHour; // TODO - what to make speed=0?
  for (uint32_t s = 1; s <= baldr::kMaxSpeedKph; s++) {
    speedfactor[s] = (midgard::kSecPerHour * 0.001f) / static_cast<float>(s);
  }

  return speedfactor;
}
constexpr std::array<float, 253> kSpeedFactor = populate_speedfactor();

constexpr std::array<float, 16> populate_densityfactor() {
  std::array<float, 16> densityfactor{};
  // Set density factors - used to penalize edges in dense, urban areas
  for (uint32_t d = 0; d < 16; d++) {
    densityfactor[d] = 0.85f + (d * 0.025f);
  }

  return densityfactor;
}
constexpr std::array<float, 16> kDensityFactor = populate_densityfactor(); // Density factor

constexpr std::array<float, 16> kTransDensityFactor = {1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.1f,
                                                       1.2f, 1.3f, 1.4f, 1.6f, 1.9f, 2.2f,
                                                       2.5f, 2.8f, 3.1f, 3.5f};

constexpr uint32_t kCurvatureSteps = 21;
constexpr uint32_t kNeutralCurvatureStep = kCurvatureSteps / 2;
constexpr uint32_t kCurvatureRuralDensity = 3;
constexpr uint32_t kCurvatureUrbanDensity = 7;
constexpr float kMaxStraightRoadFactor = 6.f;
constexpr float kSuburbanCurvatureFactor = 0.1f;
constexpr float kUrbanCurvatureFactor = 2.f;

constexpr float curvature_strength(uint32_t step) {
  if (step <= kNeutralCurvatureStep) {
    return 0.f;
  }
  float t = static_cast<float>(step - kNeutralCurvatureStep) / kNeutralCurvatureStep;
  return t * t;
}

constexpr std::array<std::array<float, baldr::kMaxCurvatureFactor + 1>, kCurvatureSteps>
populate_curvaturefactor() {
  std::array<std::array<float, baldr::kMaxCurvatureFactor + 1>, kCurvatureSteps> curvaturefactor{};
  for (uint32_t s = 0; s < kCurvatureSteps; s++) {
    float strength =
        curvature_strength(s); // strength grows quadratically with use_curvature in range [0.5, 1.0]
    for (uint32_t c = 0; c <= baldr::kMaxCurvatureFactor; c++) {
      float straightness = static_cast<float>(baldr::kMaxCurvatureFactor - c) /
                           baldr::kMaxCurvatureFactor; // inverted curvature
      curvaturefactor[s][c] =
          1.f +
          kMaxStraightRoadFactor * strength * straightness *
              straightness; // instead of favoring curvy roads, we increasingly avoid straight roads
    }
  }
  return curvaturefactor;
}
constexpr auto kCurvatureFactor = populate_curvaturefactor();

/**
 * Base class for dynamic edge costing. This class defines the interface for
 * costing methods and includes a few base methods that define default behavior
 * for cases where a derived class does not need to override the method.
 * Derived classes must implement methods to consider if access is allowed,
 * compute a cost to traverse an edge, and a couple other methods required to
 * setup A* heuristics and sorting methods. Derived classes can also define
 * edge transition (intersection/turn) costing. EdgeCost and TransitionCost
 * methods return a Cost structure includes a cost for Dijkstra/A* as well as
 * the elapsed time (seconds) so that time along the path can be estimated
 * (for transit schedule lookups. timed restrictions, and other time dependent
 * logic).
 */
class DynamicCost {
public:
  /**
   * Constructor.
   * @param  options Request options in a pbf
   * @param  mode Travel mode
   * @param  access_mask Access mask
   * @param  penalize_uturns Should we penalize uturns?
   */
  DynamicCost(const Costing& options,
              const TravelMode mode,
              uint32_t access_mask,
              bool penalize_uturns = false);

  virtual ~DynamicCost();

  DynamicCost(const DynamicCost&) = delete;
  DynamicCost& operator=(const DynamicCost&) = delete;

  /**
   * Does the costing method allow multiple passes (with relaxed
   * hierarchy limits).
   * @return  Returns true if the costing model allows multiple passes.
   */
  virtual bool AllowMultiPass() const;

  /**
   * Get the pass number.
   * @return  Returns the pass through the algorithm.
   */
  uint32_t pass() const {
    return pass_;
  }

  /**
   * Set the pass number.
   * @param  pass  Pass number (incremental).
   */
  void set_pass(const uint32_t pass) {
    pass_ = pass;
  }

  /**
   * Returns the maximum transfer distance between stops that you are willing
   * to travel for this mode.  It is the max distance you are willing to
   * travel between transfers.
   * @return  max transfer distance multimodal
   */
  virtual uint32_t GetMaxTransferDistanceMM();

  /**
   * This method overrides the factor for this mode.  The lower the value
   * the more the mode is favored.
   * @return  mode factor
   */
  virtual float GetModeFactor();

  /**
   * Get the access mode used by this costing method.
   * @return  Returns access mode.
   */
  virtual uint32_t access_mode() const {
    return access_mask_;
  }

  /**
   * Checks if access is allowed for the provided directed edge.
   * This is generally based on mode of travel and the access modes
   * allowed on the edge. However, it can be extended to exclude access
   * based on other parameters such as conditional restrictions and
   * conditional access that can depend on time and travel mode.
   * @param  edge                        Pointer to a directed edge.
   * @param  pred                        Predecessor edge information.
   * @param  tile                        Current tile.
   * @param  edgeid                      GraphId of the directed edge.
   * @param  current_time                Current time (seconds since epoch). A value of 0
   *                                     indicates the route is not time dependent.
   * @param  tz_index                    timezone index for the node
   * @param  destonly_access_restr_mask  Mask containing access restriction types that had a
   * local traffic exemption at the start of the expansion. This mask will be mutated by eliminating
   * flags for locally exempt access restriction types that no longer exist on the passed edge
   *
   * @return Returns true if access is allowed, false if not.
   */
  virtual bool Allowed(const baldr::DirectedEdge* edge,
                       const EdgeLabel& pred,
                       const baldr::graph_tile_ptr& tile,
                       const baldr::GraphId& edgeid,
                       const uint64_t current_time,
                       const uint32_t tz_index,
                       uint8_t& restriction_idx,
                       uint8_t& destonly_access_restr_mask,
                       bool* edge_destonly = nullptr) const = 0;

  /**
   * Checks if access is allowed for an edge on the reverse path
   * (from destination towards origin). Both opposing edges (current and
   * predecessor) are provided. The access check is generally based on mode
   * of travel and the access modes allowed on the edge. However, it can be
   * extended to exclude access based on other parameters such as conditional
   * restrictions and conditional access that can depend on time and travel
   * mode.
   * @param  edge           Pointer to a directed edge.
   * @param  pred           Predecessor edge information.
   * @param  opp_edge       Pointer to the opposing directed edge.
   * @param  tile           Current tile.
   * @param  edgeid         GraphId of the opposing edge.
   * @param  current_time   Current time (seconds since epoch). A value of 0
   *                        indicates the route is not time dependent.
   * @param  tz_index       timezone index for the node
   * @return  Returns true if access is allowed, false if not.
   */
  virtual bool AllowedReverse(const baldr::DirectedEdge* edge,
                              const EdgeLabel& pred,
                              const baldr::DirectedEdge* opp_edge,
                              const baldr::graph_tile_ptr& tile,
                              const baldr::GraphId& opp_edgeid,
                              const uint64_t current_time,
                              const uint32_t tz_index,
                              uint8_t& restriction_idx,
                              uint8_t& destonly_access_restr_mask,
                              bool* edge_destonly = nullptr) const = 0;

  /**
   * Checks if any edge exclusion is present.
   * This checks if bridges, tolls, tunnels, ferries
   * or highways are excluded in the request.
   * @param  edge           Pointer to a directed edge.
   * @param  pred           Predecessor edge information.
   * @param  forward        Check edge on the forward or reverse path (from destination towards
   * origin).
   * @return Returns true if edge should be excluded.
   */
  template <bool FORWARD>
  inline bool CheckExclusions(const baldr::DirectedEdge* edge, const EdgeLabel& pred) const {
    auto isDriveOnto = [](bool condition, bool pred_condition) {
      return FORWARD == condition && pred_condition != condition;
    };
    return has_excludes_ &&
           ((exclude_bridges_ && isDriveOnto(edge->bridge(), pred.bridge())) ||
            (exclude_tunnels_ && isDriveOnto(edge->tunnel(), pred.tunnel())) ||
            (exclude_tolls_ && isDriveOnto(edge->toll(), pred.toll())) ||
            (exclude_highways_ &&
             isDriveOnto(edge->classification() == baldr::RoadClass::kMotorway,
                         pred.classification() == baldr::RoadClass::kMotorway)) ||
            (exclude_ferries_ &&
             isDriveOnto(edge->use() == baldr::Use::kFerry || edge->use() == baldr::Use::kRailFerry,
                         pred.use() == baldr::Use::kFerry || pred.use() == baldr::Use::kRailFerry)));
  }

  /**
   * Checks if access is allowed for the provided node. Node access can
   * be restricted if bollards are present.
   * @param   node  Pointer to node information.
   * @return  Returns true if access is allowed, false if not.
   */
  inline virtual bool Allowed(const baldr::NodeInfo* node) const {
    return ((node->access() & access_mask_) || ignore_access_) &&
           !(exclude_cash_only_tolls_ && node->cash_only_toll());
  }

  /**
   * Used for determine the viability of a candidate edge as well as a conservative reachability
   * The notable difference to the full featured allowed method is this methods lack of info
   * about the currently tracked path (hence why its conservative)
   *
   * This method is to be used by loki::search and loki::reach and the base class implementation is
   * used to do basically accessibility and adherence to the disallow mask
   *
   * @param edge           the edge that should or shouldnt be allowed
   * @param tile           the tile which contains the edge (for traffic lookup)
   * @param edgeid         the id of the edge
   * @param disallow_mask  a mask that controls additional properties that should disallow the edge
   * @return true if the edge is allowed to be used (either as a candidate or a reach traversal)
   */
  inline virtual bool Allowed(const baldr::DirectedEdge* edge,
                              const baldr::graph_tile_ptr&,
                              const baldr::GraphId&,
                              uint16_t disallow_mask = kDisallowNone) const {
    auto access_mask = (ignore_access_ ? baldr::kAllAccess : access_mask_);
    bool accessible = (edge->forwardaccess() & access_mask) ||
                      (ignore_oneways_ && (edge->reverseaccess() & access_mask));
    bool assumed_restricted =
        ((disallow_mask & kDisallowStartRestriction) && edge->start_restriction()) ||
        ((disallow_mask & kDisallowEndRestriction) && edge->end_restriction()) ||
        ((disallow_mask & kDisallowSimpleRestriction) && edge->restrictions()) ||
        ((disallow_mask & kDisallowShortcut) && edge->is_shortcut());
    return accessible && !assumed_restricted &&
           ((edge->use() != baldr::Use::kConstruction) || ignore_construction_);
  }

  /**
   * Checks if access is allowed for the provided edge. The access check based on mode
   * of travel and the access modes allowed on the edge.
   * @param   edge  Pointer to edge information.
   * @return  Returns true if access is allowed, false if not.
   */
  inline virtual bool IsAccessible(const baldr::DirectedEdge* edge) const {
    // you can go on it if:
    // you have forward access for the mode you care about
    // you dont care about what mode has access so long as its forward
    // you dont care about the direction the mode has access to
    return (edge->forwardaccess() & access_mask_) ||
           (ignore_access_ && (edge->forwardaccess() & baldr::kAllAccess)) ||
           (ignore_oneways_ && (edge->reverseaccess() & access_mask_)) ||
           // OR it is under construction but you choose to ignore that
           (ignore_construction_ && edge->use() == baldr::Use::kConstruction);
  }

  inline virtual bool ModeSpecificAllowed(const baldr::AccessRestriction&) const {
    return true;
  }

  /**
   * Whether the user marked this edge as traversable via a linear cost
   * feature with "allow" or "allow_types" covering everything.
   */
  inline bool AllowedLinearFeature(const baldr::GraphId& edgeid) const {
    if (!has_allowed_linear_edges_)
      return false;

    auto it = linear_cost_edges_.find(edgeid);
    return it != linear_cost_edges_.end() && it->second.allow_types == baldr::kAllowAll;
  }

  /**
   * Whether this request has any "allow" linear cost features at all.
   */
  inline bool has_allowed_linear_edges() const {
    return has_allowed_linear_edges_;
  }

  /**
   * Quick check used by the graph searches to skip an edge before it is costed.
   *
   * @param  edge         Directed edge expanded by the search
   * @param  forward      Expansion direction
   * @param  access_mode  Access mode of the search
   * @return Returns false if the mode has no access in either direction that may be used.
   */
  inline bool
  MayAccess(const baldr::DirectedEdge* edge, const bool forward, const uint32_t access_mode) const {
    const uint32_t access = forward ? edge->forwardaccess() : edge->reverseaccess();
    const uint32_t rev_access = forward ? edge->reverseaccess() : edge->forwardaccess();
    return (access & access_mode) || (ignore_oneways_ && (rev_access & access_mode)) ||
           has_allowed_linear_edges_;
  }

  /**
   * Get the cost to traverse the specified directed edge using a transit
   * departure (schedule based edge traversal). Cost includes
   * the time (seconds) to traverse the edge.
   * @param   edge      Pointer to a directed edge.
   * @param   departure Transit departure record.
   * @param   curr_time Current local time (seconds from midnight).
   * @return  Returns the cost and time (seconds)
   */
  virtual Cost EdgeCost(const baldr::DirectedEdge* edge,
                        const baldr::TransitDeparture* departure,
                        const uint32_t curr_time) const = 0;

  /**
   * Get the cost to traverse the specified directed edge. Cost includes
   * the time (seconds) to traverse the edge.
   * @param   edge    Pointer to a directed edge.
   * @param   tile    Pointer to the tile which contains the directed edge for speed lookup
   * @param  time_info Time info about edge passing, uses second_of_week for historical speed lookup
   * and seconds_from_now for live-traffic smoothing.
   * @param   flow_sources  Which speed sources were used in this speed calculation.
   * @return  Returns the cost and time (seconds).
   */
  virtual Cost EdgeCost(const baldr::DirectedEdge* edge,
                        const baldr::GraphId& id,
                        const baldr::graph_tile_ptr& tile,
                        const baldr::TimeInfo& time_info,
                        uint8_t& flow_sources) const = 0;

  /**
   * Get the cost to traverse the specified directed edge. Cost includes
   * the time (seconds) to traverse the edge.
   * @param   edge    Pointer to a directed edge.
   * @param   tile    Pointer to the tile which contains the directed edge for speed lookup
   * @return  Returns the cost and time (seconds).
   */
  virtual Cost EdgeCost(const baldr::DirectedEdge* edge,
                        const baldr::GraphId& edgeid,
                        const baldr::graph_tile_ptr& tile) const;

  /**
   * Returns the cost to make the transition from the predecessor edge.
   * Defaults to 0. Costing models that wish to include edge transition
   * costs (i.e., intersection/turn costs) must override this method.
   * @param   edge     Directed edge (the to edge)
   * @param   node     Node (intersection) where transition occurs.
   * @param   pred     Predecessor edge information.
   * @param   tile     Pointer to the graph tile containing the to edge.
   * @param   reader   Grahpreader to get the tile containing the predecessor if needed
   * @param   skip_destonly_penalty  Don't add the destination only penalty, e.g. for edges
   *                                 the request explicitly allows
   * @return  Returns the cost and time (seconds)
   */
  virtual Cost TransitionCost(const baldr::DirectedEdge* edge,
                              const baldr::NodeInfo* node,
                              const EdgeLabel& pred,
                              const baldr::graph_tile_ptr& tile,
                              const std::function<baldr::LimitedGraphReader()>& reader_getter,
                              const bool edge_destonly = false,
                              const bool skip_destonly_penalty = false) const;

  /**
   * Returns the cost to make the transition from the predecessor edge
   * when using a reverse search (from destination towards the origin).
   * Defaults to 0. Costing models that wish to include edge transition
   * costs (i.e., intersection/turn costs) must override this method.
   * @param  idx                Directed edge local index
   * @param  node               Node (intersection) where transition occurs.
   * @param  opp_edge           Pointer to the opposing directed edge - this is the
   *                            "from" or predecessor edge in the transition.
   * @param  opp_pred_edge      Pointer to the opposing directed edge to the
   *                            predecessor. This is the "to" edge.
   * @param  pred_label         Label of the predecessor, whose edge id is the opp_pred_edge id
   * @param  tile               Graphtile that contains the node and the opp_edge
   * @param  reader             Graphreader to optionally get the tile containing the "to" edge.
   * @param  has_measured_speed Do we have any of the measured speed types set?
   * @param  internal_turn      Did we make a uturn on a short internal edge?
   * @param  skip_destonly_penalty  Don't add the destination only penalty, e.g. for edges
   *                                the request explicitly allows
   * @return                    Returns the cost and time (seconds)
   */
  virtual Cost TransitionCostReverse(const uint32_t idx,
                                     const baldr::NodeInfo* node,
                                     const baldr::DirectedEdge* opp_edge,
                                     const baldr::DirectedEdge* opp_pred_edge,
                                     const EdgeLabel& pred_label,
                                     const baldr::graph_tile_ptr& tile,
                                     const std::function<baldr::LimitedGraphReader()>& reader_getter,
                                     const bool has_measured_speed = false,
                                     const InternalTurn internal_turn = InternalTurn::kNoTurn,
                                     const bool opp_edge_destonly = false,
                                     const bool skip_destonly_penalty = false) const;

  /**
   * Test if an edge should be restricted due to a complex restriction.
   * @param  edge  Directed edge.
   * @param  pred        Predecessor information.
   * @param  edge_labels List of edge labels.
   * @param  edge_labels List of edge labels in other direction
   *                     (e.g. bidirectional when connecting the two trees).
   * @param  tile        Graph tile (to read restriction if needed).
   * @param  edgeid      Edge Id for the directed edge.
   * @param  forward     Forward search or reverse search.
   * @param  current_time Current time (seconds since epoch). A value of 0
   *                     indicates the route is not time dependent.
   * @param  tz_index    timezone index for the node
   * @return Returns true it there is a complex restriction onto this edge
   *         that matches the mode and the predecessor list for the current
   *         path matches a complex restriction.
   */
  template <typename edge_labels_container_t>
  bool Restricted(const baldr::DirectedEdge* edge,
                  const EdgeLabel& pred,
                  const edge_labels_container_t& edge_labels,
                  const baldr::graph_tile_ptr& tile,
                  const baldr::GraphId& edgeid,
                  const bool forward,
                  thor::EdgeStatus* edgestatus = nullptr,
                  const uint64_t current_time = 0,
                  const uint32_t tz_index = 0) const {
    if (ignore_turn_restrictions_)
      return false;

    // Lambda to get the next predecessor EdgeLabel (that is not a transition)
    auto next_predecessor = [&edge_labels](const EdgeLabel* label) {
      // Get the next predecessor - make sure it is valid. Continue to get
      // the next predecessor if the edge is a transition edge.
      const EdgeLabel* next_pred =
          (label->predecessor() == baldr::kInvalidLabel) ? label : &edge_labels[label->predecessor()];
      return next_pred;
    };

    // up to 16 elements will be allocated on stack - best effort to avoid heap allocations
    using EdgeIdsInComplexRestriction = boost::container::small_vector<baldr::GraphId, 16>;

    auto reset_edge_status =
        [&edgestatus](const EdgeIdsInComplexRestriction& edge_ids_in_complex_restriction) {
          // A complex restriction spans multiple edges, e.g. from A to C via B.
          //
          // At the point of triggering a complex restriction, all edges leading up to C
          // have already been evaluated. I.e. B is now marked as kPermanent since
          // we didn't know at the time of B's evaluation that A to B would eventually
          // form a restricted path
          //
          // So, in order to still allow new paths involving B, e.g. D to B to C,
          // we need to go back and revert the permanent status of A and B.
          //
          // We mark it as kUnreachedOrReset so that in effect it is no longer visible. (It can't
          // be removed since that invalidates subsequent indices and setting it to temporary
          // means it'll still do a comparison to existing sort cost and fail later).
          //
          // If we do find a complex restriction has triggered, we must walk back
          // and reset the EdgeStatus of previous edges in the restriction that were
          // already marked as kPermanent.
          if (edgestatus != nullptr) {
            auto first = edge_ids_in_complex_restriction.cbegin();
            auto last = edge_ids_in_complex_restriction.cend();

            // Nothing to do if the restriction has no vias
            if (first == last) {
              return;
            }
            // Reset all but the last edge since there is
            // no point in possibly expanding from A a second time and could lead
            // to infinite loops
            --last;
            std::for_each(first, last, [&edgestatus](baldr::GraphId edge_id) {
              edgestatus->Update(edge_id, thor::EdgeSet::kUnreachedOrReset);
            });
          }
        };

    // If forward, check if the edge marks the end of a restriction, else check
    // if the edge marks the start of a complex restriction.
    if ((forward && (edge->end_restriction() & access_mask_)) ||
        (!forward && (edge->start_restriction() & access_mask_))) {
      // Get complex restrictions. Return false if no restrictions are found
      auto restrictions = tile->GetComplexRestrictions(forward, edgeid, access_mask_);
      if (restrictions.empty()) {
        return false;
      }

      // Iterate through the restrictions
      const EdgeLabel* first_pred = &pred;
      for (const auto& cr : restrictions) {
        if (cr.type() == baldr::RestrictionType::kNoProbable ||
            cr.type() == baldr::RestrictionType::kOnlyProbable) {
          // A complex restriction can not have a 0 probability set.  range is 1 to 100
          // restriction_probability_= 0 means ignore probable restrictions
          if (restriction_probability_ == 0 || restriction_probability_ > cr.probability()) {
            continue;
          }
        }

        // Walk the via list, move to the next restriction if the via edge
        // Ids do not match the path for this restriction.
        bool match = true;
        const EdgeLabel* next_pred = first_pred;
        // Remember the edge_ids in restriction for later reset
        EdgeIdsInComplexRestriction edge_ids_in_complex_restriction;

        cr.WalkVias([&match, &next_pred, next_predecessor,
                     &edge_ids_in_complex_restriction](const baldr::GraphId* via) {
          if (via->value != next_pred->edgeid().value) {
            // Pred diverged from restriction, exit early
            match = false;
            return baldr::WalkingVia::StopWalking;
          } else {
            edge_ids_in_complex_restriction.push_back(next_pred->edgeid());
            // Move to the next predecessor and keep walking restriction
            next_pred = next_predecessor(next_pred);
            return baldr::WalkingVia::KeepWalking;
          }
        });
        // Don't forget the last one
        edge_ids_in_complex_restriction.push_back(next_pred->edgeid());

        // Check against the start/end of the complex restriction
        if (match && ((forward && next_pred->edgeid() == cr.from_graphid()) ||
                      (!forward && next_pred->edgeid() == cr.to_graphid()))) {

          if (current_time && cr.has_dt()) {
            // TODO Possibly a bug here. Shouldn't both kTimedDenied and kTimedAllowed
            //      be handled here? As is done in IsRestricted
            if (baldr::DateTime::is_conditional_active(cr.dt_type(), cr.begin_hrs(), cr.begin_mins(),
                                                       cr.end_hrs(), cr.end_mins(), cr.dow(),
                                                       cr.begin_week(), cr.begin_month(),
                                                       cr.begin_day_dow(), cr.end_week(),
                                                       cr.end_month(), cr.end_day_dow(), current_time,
                                                       baldr::DateTime::get_tz_db().from_index(
                                                           tz_index))) {
              // We triggered a complex restriction, so make sure we reset edge-status' for
              // earlier edges in restriction that were already marked as permanent
              reset_edge_status(edge_ids_in_complex_restriction);
              return true;
            }
            continue;
          }
          // TODO: If a user runs a non-time dependent route, we need to provide Maneuver Notes for
          // the timed restriction.
          else if (!current_time && cr.has_dt()) {
            return false;
          } else {
            // We triggered a complex restriction, so make sure we reset edge-status' for
            // earlier edges in restriction that were already marked as permanent
            reset_edge_status(edge_ids_in_complex_restriction);
            return true; // Otherwise this is a non-timed restriction and it exists all the time.
          }
        }
      }
    }
    return false;
  }

  /**
   * Test if an edge should be restricted due to a date time access restriction.
   * @param  restriction  date and time info for the restriction
   * @param  current_time Current time (seconds since epoch). A value of 0
   *                      indicates the route is not time dependent.
   * @param  tz_index     timezone index for the node
   */
  static bool IsConditionalActive(const uint64_t restriction,
                                  const uint64_t current_time,
                                  const uint32_t tz_index) {

    baldr::TimeDomain td(restriction);
    return baldr::DateTime::is_conditional_active(td.type(), td.begin_hrs(), td.begin_mins(),
                                                  td.end_hrs(), td.end_mins(), td.dow(),
                                                  td.begin_week(), td.begin_month(),
                                                  td.begin_day_dow(), td.end_week(), td.end_month(),
                                                  td.end_day_dow(), current_time,
                                                  baldr::DateTime::get_tz_db().from_index(tz_index));
  }

  /**
   * Gets an edge's restrictions that have an "except_destination" flag set.
   *
   * @return an 8-bit mask containing a flag for each access restriction type
   * that can be ignored by destination only traffic.
   */
  inline uint8_t GetExemptedAccessRestrictions(const baldr::DirectedEdge* edge,
                                               const baldr::graph_tile_ptr& tile,
                                               const baldr::GraphId& edgeid,
                                               const uint64_t current_time = 0,
                                               const uint32_t tz_index = 0,
                                               bool* edge_destonly = nullptr) {

    uint8_t destonly_access_restr_mask = 0;
    if (edge_destonly)
      *edge_destonly = is_destonly_for_mode(edge);
    if (ignore_restrictions_ || !(edge->access_restriction() & access_mask_))
      return 0;

    auto restrictions = tile->GetAccessRestrictions(edgeid.id(), access_mask_);

    for (const auto& restr : restrictions) {
      if (edge_destonly && restr.type() == baldr::AccessType::kDestinationAllowed &&
          current_time != 0 && IsConditionalActive(restr.value(), current_time, tz_index)) {
        *edge_destonly = true;
      }
      if (restr.except_destination() && !allow_destination_only_) {
        destonly_access_restr_mask |=
            baldr::kAccessRestrictionMasks[static_cast<size_t>(restr.type())];
      }
    }
    return destonly_access_restr_mask;
  }

  /**
   * Checks the edge's access restrictions (height, weight, etc.) against the vehicle, for
   * filtering location candidates. Time-dependent restrictions and those that exempt
   * destinations are skipped.
   *
   * @param edge    The edge to check
   * @param tile    The edge's tile
   * @param edgeid  The edge's id
   * @return true if the vehicle is within every such restriction on the edge
   */
  inline bool MeetsAccessRestrictions(const baldr::DirectedEdge* edge,
                                      const baldr::graph_tile_ptr& tile,
                                      const baldr::GraphId& edgeid) const {
    if (ignore_restrictions_ || !(edge->access_restriction() & access_mask_))
      return true;

    for (const auto& restriction : tile->GetAccessRestrictions(edgeid.id(), access_mask_)) {
      if (restriction.except_destination())
        continue;
      if (!ModeSpecificAllowed(restriction))
        return false;
    }
    return true;
  }

  /***
   * Evaluates mode-specific and time-dependent access restrictions, including a binary
   * search to get the tile's access restrictions.
   *
   * @param access_mode        The access mode to get restrictions for
   * @param edge               The edge to check for restrictions
   * @param tile               The edge's tile
   * @param current_time       Needed for time dependent restrictions
   * @param tz_index           The current timezone index
   * @param restriction_idx    Records the restriction in the tile for later retrieval
   */
  inline bool EvaluateRestrictions(uint32_t access_mode,
                                   const baldr::DirectedEdge* edge,
                                   const baldr::graph_tile_ptr& tile,
                                   const baldr::GraphId& edgeid,
                                   const uint64_t current_time,
                                   const uint32_t tz_index,
                                   uint8_t& restriction_idx,
                                   uint8_t& destonly_access_restr_mask,
                                   const bool pred_destonly = false,
                                   bool* edge_destonly = nullptr) const {
    if (ignore_restrictions_ || !(edge->access_restriction() & access_mode))
      return true;

    auto restrictions = tile->GetAccessRestrictions(edgeid.id(), access_mode);

    bool time_allowed = false, time_in_range = false;

    uint8_t tmp_mask = 0;
    for (const auto& [i, restriction] : midgard::enumerate(restrictions)) {
      // Compare the time to the time-based restrictions
      baldr::AccessType access_type = restriction.type();
      if (!ignore_non_vehicular_restrictions_ && !time_in_range &&
          (access_type == baldr::AccessType::kTimedAllowed ||
           access_type == baldr::AccessType::kTimedDenied ||
           access_type == baldr::AccessType::kDestinationAllowed)) {
        // TODO: if(i > baldr::kInvalidRestriction) LOG_ERROR("restriction index overflow");
        restriction_idx = static_cast<uint8_t>(i);

        // if we have a time
        if (current_time != 0) {
          time_allowed |= access_type == baldr::AccessType::kTimedAllowed;
          if (IsConditionalActive(restriction.value(), current_time, tz_index)) {
            if (access_type == baldr::AccessType::kTimedDenied)
              return false;
            // an active conditional restriction makes the edge destination-only, with the same
            // cost as a regular one
            if (access_type == baldr::AccessType::kDestinationAllowed) {
              if (edge_destonly)
                *edge_destonly = true;
              if (!allow_destination_only_ && !pred_destonly)
                return false;
            }
            time_in_range = true;
          }
        }
      }

      if (restriction.except_destination() &&
          static_cast<size_t>(restriction.type()) < baldr::kAccessRestrictionMasks.size()) {
        auto mask = baldr::kAccessRestrictionMasks[static_cast<size_t>(restriction.type())];
        tmp_mask |= mask;
        if ((destonly_access_restr_mask & mask) || allow_destination_only_)
          continue;
      }

      // In case there are additional restriction checks for a particular  mode,
      // check them now
      if (!ModeSpecificAllowed(restriction)) {
        return false;
      }
    }
    destonly_access_restr_mask = tmp_mask;

    // if we have time allowed restrictions then these restrictions are
    // the only time we can route here. Meaning all other time is restricted.
    return !time_allowed || time_in_range;
  }

  /**
   * Returns the turn type from the predecessor edge.
   * Defaults to InternalTurn::kNoTurn. Costing models that wish to penalize
   * short internal turns in the Transition Cost functions must set penalize_uturns to true in the
   * DynamicCost constructor
   * @param  idx   Directed edge local index
   * @param  node  Node (intersection) where transition occurs.
   * @param  edge  Directed edge (the to edge)
   * @param  opp_pred_edge Optional.  Opposing predecessor Directed edge (only used for the reverse
   * search)
   * @return  Returns the InternalTurn type
   */
  inline InternalTurn TurnType(const uint32_t idx,
                               const baldr::NodeInfo* node,
                               const baldr::DirectedEdge* edge,
                               const baldr::DirectedEdge* opp_pred_edge = nullptr) const {
    if (!penalize_uturns_ || !edge->internal())
      return InternalTurn::kNoTurn;
    baldr::Turn::Type turntype = opp_pred_edge ? opp_pred_edge->turntype(idx) : edge->turntype(idx);
    if (node->drive_on_right()) {
      // did we make a left onto a small internal edge?
      if (edge->length() <= kShortInternalLength &&
          (turntype == baldr::Turn::Type::kSharpLeft || turntype == baldr::Turn::Type::kLeft))
        return InternalTurn::kLeftTurn;
      // did we make a right onto a small internal edge?
    } else if (edge->length() <= kShortInternalLength &&
               (turntype == baldr::Turn::Type::kSharpRight || turntype == baldr::Turn::Type::kRight))
      return InternalTurn::kRightTurn;
    return InternalTurn::kNoTurn;
  }

  /**
   * Adds a penalty to 3 types of uturns.  1) uturn on a short, internal edge 2) uturn at a node
   * 3) pencil point uturn. Note that motor_scooter and motorcycle costing models do not penalize
   * uturns on a short, internal edge; hence, the boolean penalize_internal_uturns.
   * @param  idx          Directed edge local index
   * @param  node         Node (intersection) where transition occurs.
   * @param  edge         Directed edge (the to edge)
   * @param  has_reverse  Did we perform a reverse?
   * @param  has_left     Did we make a left (left or sharp left)
   * @param  has_right    Did we make a right (right or sharp right)
   * @param  penalize_internal_uturns   Do we want to penalize uturns on a short, internal edge
   * @param  internal_turn              Did we make an internal turn on the previous edge.
   * @param  seconds      Time.
   */
  inline void AddUturnPenalty(const uint32_t idx,
                              const baldr::NodeInfo* node,
                              const baldr::DirectedEdge* edge,
                              const bool has_reverse,
                              const bool has_left,
                              const bool has_right,
                              const bool penalize_internal_uturns,
                              const InternalTurn internal_turn,
                              float& seconds) const {

    if (node->drive_on_right()) {
      // Did we make a uturn on a short, internal edge or did we make a uturn at a node.
      if (has_reverse && !edge->name_consistency(idx)) {
        seconds += kTCNameInconsistentUturn;
      } else if (has_reverse ||
                 (penalize_internal_uturns && internal_turn == InternalTurn::kLeftTurn && has_left)) {
        seconds += kTCUnfavorableUturn;
        // Did we make a pencil point uturn?
      } else if (edge->turntype(idx) == baldr::Turn::Type::kSharpLeft && edge->edge_to_right(idx) &&
                 !edge->edge_to_left(idx) && edge->named() && edge->name_consistency(idx))
        seconds *= kTCUnfavorablePencilPointUturn;
    } else {
      // Did we make a uturn on a short, internal edge or did we make a uturn at a node.
      if (has_reverse && !edge->name_consistency(idx)) {
        seconds += kTCNameInconsistentUturn;
      } else if (has_reverse || (penalize_internal_uturns &&
                                 internal_turn == InternalTurn::kRightTurn && has_right)) {
        seconds += kTCUnfavorableUturn;
        // Did we make a pencil point uturn?
      } else if (edge->turntype(idx) == baldr::Turn::Type::kSharpRight && !edge->edge_to_right(idx) &&
                 edge->edge_to_left(idx) && edge->named() && edge->name_consistency(idx))
        seconds *= kTCUnfavorablePencilPointUturn;
    }
  }

  /**
   * Returns the transfer cost between 2 transit stops.
   * @return  Returns the transfer cost and time (seconds).
   */
  virtual Cost TransferCost() const;

  /**
   * Returns the default transfer cost between 2 transit lines.
   * @return  Returns the transfer cost and time (seconds).
   */
  virtual Cost DefaultTransferCost() const;

  /**
   * Get the cost factor for A* heuristics. This factor is multiplied
   * with the distance to the destination to produce an estimate of the
   * minimum cost to the destination. The A* heuristic must underestimate the
   * cost to the destination. So a time based estimate based on speed should
   * assume the maximum speed is used to the destination such that the time
   * estimate is less than the least possible time along roads.
   * @return  Returns the cost factor used in the A* heuristic.
   */
  virtual float AStarCostFactor() const = 0;

  /**
   * Get the general unit size that can be considered as equal for sorting
   * purposes. The A* method uses an approximate bucket sort, and this value
   * is used to size the buckets used for sorting. For example, for time
   * based costs one might compute costs in seconds and consider any time
   * within 2 seconds of each other as being equal (for sorting purposes).
   * @return  Returns the unit size for sorting (must be an integer value).
   * Defaults to 1 (second).
   * @return  Returns unit size.
   */
  virtual uint32_t UnitSize() const;

  /**
   * Sets the flag indicating whether destination only edges are allowed.
   * Bidirectional path algorithms can (usually) disable access.
   */
  virtual void set_allow_destination_only(const bool allow);

  /**
   * Set to allow use of transit connections.
   * @param  allow  Flag indicating whether transit connections are allowed.
   */
  virtual void SetAllowTransitConnections(const bool allow);

  /**
   * Set the current travel mode.
   * @param  mode  Travel mode
   */
  void set_travel_mode(const TravelMode mode);

  /**
   * Get the current travel mode.
   * @return  Returns the current travel mode.
   */
  TravelMode travel_mode() const;

  /**
   * Get the current travel type.
   * @return  Returns the current travel type.
   */
  virtual uint8_t travel_type() const;

  /**
   * Is the current vehicle type HGV?
   * @return  Returns whether it's a truck.
   */
  bool is_hgv() const {
    return is_hgv_;
  }

  /**
   * Returns true if the edge's destination-only flag applies to the current travel mode.
   * Non-motorized active-travel ways (cycleways, footways, paths, etc.) can have destonly set
   * solely due to motor_vehicle=destination (indicated by kAutoAccess on the edge), which should
   * not penalize bicycles or pedestrians.
   */
  bool is_destonly_for_mode(const baldr::DirectedEdge* edge) const {
    if (is_hgv_) {
      return edge->destonly_hgv();
    }
    if (!edge->destonly()) {
      return false;
    }
    if (travel_mode_ == TravelMode::kBicycle || travel_mode_ == TravelMode::kPedestrian) {
      switch (edge->use()) {
        case baldr::Use::kCycleway:
        case baldr::Use::kFootway:
        case baldr::Use::kSidewalk:
        case baldr::Use::kPedestrian:
        case baldr::Use::kPath:
        case baldr::Use::kSteps:
        case baldr::Use::kBridleway:
        case baldr::Use::kPedestrianCrossing:
          return (edge->forwardaccess() & baldr::kAutoAccess) == 0;
        default:
          break;
      }
    }
    return true;
  }

  template <typename predecessor_t> bool is_destonly_for_mode(const predecessor_t* pred) const {
    return pred->destonly();
  }

  /**
   * Get the wheelchair required flag.
   * @return  Returns true if wheelchair is required.
   */
  virtual bool wheelchair() const;

  /**
   * Get the bicycle required flag.
   * @return  Returns true if bicycle is required.
   */
  virtual bool bicycle() const;

  /**
   * Gets the hierarchy limits.
   * @return  Returns the hierarchy limits.
   */
  std::vector<HierarchyLimits>& GetHierarchyLimits();

  /**
   * Sets the hierarchy limits.
   */
  void SetHierarchyLimits(const std::vector<HierarchyLimits>& hierarchy_limits);

  /**
   * Relax hierarchy limits using pre-defined algorithm-cased factors.
   */
  void RelaxHierarchyLimits(const bool using_bidirectional);

  /**
   * Checks if we should exclude or not.
   */
  virtual void AddToExcludeList(const baldr::graph_tile_ptr& tile);

  /**
   * Checks if we should exclude or not.
   * @return  Returns true if we should exclude, false if not.
   */
  virtual bool IsExcluded(const baldr::graph_tile_ptr& tile, const baldr::DirectedEdge* edge);

  /**
   * Checks if we should exclude or not.
   * @return  Returns true if we should exclude, false if not.
   */
  virtual bool IsExcluded(const baldr::graph_tile_ptr& tile, const baldr::NodeInfo* node);

  /**
   * Adds a list of edges (GraphIds) to the user specified avoid list.
   * This can be used by test programs - alternatively a list of avoid
   * edges will be passed in the property tree for the costing options
   * of a specified type.
   * @param  exclude_edges  Set of edge Ids to avoid along with the percent along the edge.
   */
  void AddUserAvoidEdges(const std::vector<AvoidEdge>& exclude_edges);

  /**
   * Ingests the user specified per-edge cost factors and avoid list. The constructor calls this with
   * the options it was built from; call it again when cost factor edges were resolved after
   * construction, to avoid building the costing all over again. Must run before the first
   * AStarCostFactor() call, which path algorithms snapshot when they start.
   * @param  options  the costing options holding cost_factor_edges and exclude_edges
   */
  void SetCostFactorEdges(const Costing_Options& options);

  /**
   * Check if the edge is in the user-specified avoid list.
   * @param  edgeid  Directed edge Id.
   * @return Returns true if the edge Id is in the user avoid edges set,
   *         false otherwise.
   */
  bool IsUserAvoidEdge(const baldr::GraphId& edgeid) const {
    return (user_exclude_edges_.size() != 0 &&
            user_exclude_edges_.find(edgeid) != user_exclude_edges_.end());
  }

  /**
   * Check if the edge is in the user-specified avoid list and should be avoided when used
   * as an origin. In this case the edge is avoided if the avoid percent along is greater than
   * the PathEdge percent along (avoid location is ahead of the origin alongn the edge).
   * @param  edgeid  Directed edge Id.
   * @param  pct_along Percent along the edge of the PathEdge (location).
   * @return Returns true if the edge Id is in the user avoid edges set,
   *         false otherwise.
   */
  bool AvoidAsOriginEdge(const baldr::GraphId& edgeid, const float percent_along) const {
    auto avoid = user_exclude_edges_.find(edgeid);
    return (avoid != user_exclude_edges_.end() && avoid->second >= percent_along);
  }

  /**
   * Check if the edge is in the user-specified avoid list and should be avoided when used
   * as a destinationn. In this case the edge is avoided if the avoid percent along is less than
   * the PathEdge percent along (avoid location is behind the destination along the edge).
   * @param  edgeid  Directed edge Id.
   * @param  pct_along Percent along the edge of the PathEdge (location).
   * @return Returns true if the edge Id is in the user avoid edges set,
   *         false otherwise.
   */
  bool AvoidAsDestinationEdge(const baldr::GraphId& edgeid, const float percent_along) const {
    auto avoid = user_exclude_edges_.find(edgeid);
    return (avoid != user_exclude_edges_.end() && avoid->second <= percent_along);
  }

  /**
   * Get the partial cost along a fraction of the edge. Calls `EdgeCost`, scales it accordingly
   * and applies the edge factors that apply along the portion of the edge.
   *
   * @param   edge          Pointer to a directed edge
   * @param   edgeid        GraphId of the directed edge
   * @param   tile          Pointer to the tile which contains the directed edge for speed lookup
   * @param   time_info     Time info about edge passing, uses second_of_week for historical speed
   * lookup and seconds_from_now for live-traffic smoothing
   * @param   flow_sources  Which speed sources were used in this speed calculation
   * @param   start         Start of the fraction along the edge
   * @param   end           End of the fraction along the edge
   *
   * @return  Returns the cost and time (seconds).
   *
   */
  Cost PartialEdgeCost(const baldr::DirectedEdge* edge,
                       const baldr::GraphId& edgeid,
                       const baldr::graph_tile_ptr& tile,
                       const baldr::TimeInfo& time_info,
                       uint8_t& flow_sources,
                       const float start,
                       const float end) const {
    // pass an invalid edge id to EdgeCost to avoid applying an average factor along the whole edge
    return EdgeCost(edge, baldr::GraphId(baldr::kInvalidGraphId), tile, time_info, flow_sources) *
           std::max(end - start, std::numeric_limits<float>::epsilon()) *
           PartialEdgeFactor(edgeid, start, end);
  };

  /**
   * Get the cost to traverse the specified directed edge. Cost includes
   * the time (seconds) to traverse the edge. This is the overload that can be called by non-time
   * aware algorithms.
   *
   * @param   edge    Pointer to a directed edge.
   * @param   edgeid        GraphId of the directed edge
   * @param   tile    Pointer to the tile which contains the directed edge for speed lookup
   * @param   start         Start of the fraction along the edge
   * @param   end           End of the fraction along the edge
   *
   * @return  Returns the cost and time (seconds).
   */
  Cost PartialEdgeCost(const baldr::DirectedEdge* edge,
                       const baldr::GraphId& edgeid,
                       const baldr::graph_tile_ptr& tile,
                       const float start,
                       const float end) const {
    return EdgeCost(edge, baldr::GraphId(baldr::kInvalidGraphId), tile) *
           std::max(end - start, std::numeric_limits<float>::epsilon()) *
           PartialEdgeFactor(edgeid, start, end);
  };

  /**
   * Get the flow mask used for accessing traffic flow data from the tile
   * @return the flow mask used
   */
  uint8_t flow_mask() const {
    return flow_mask_;
  }

  virtual Cost BSSCost() const;

  /*
   * Determine whether an edge is currently closed due to traffic.
   * @param  edgeid         GraphId of the opposing edge.
   * @return  Returns true if the edge is closed due to live traffic constraints, false if not.
   */
  inline virtual bool IsClosed(const baldr::DirectedEdge* edge,
                               const baldr::graph_tile_ptr& tile) const {
    return !ignore_closures_ && (flow_mask_ & baldr::kCurrentFlowMask) && tile->IsClosed(edge);
  }

  float SpeedPenalty(const baldr::DirectedEdge* edge,
                     const baldr::graph_tile_ptr& tile,
                     const baldr::TimeInfo& time_info,
                     uint8_t flow_sources,
                     float edge_speed) const {
    // TODO: speed_penalty hasn't been extensively tested, might alter this in future
    float average_edge_speed = edge_speed;
    // dont use current speed layer for penalties as live speeds might be too low/too high
    // better to use layers with smoothed/constant speeds
    if (top_speed_ != baldr::kMaxAssumedSpeed && (flow_sources & baldr::kCurrentFlowMask)) {
      average_edge_speed =
          tile->GetSpeed(edge, flow_mask_ & (~baldr::kCurrentFlowMask), time_info.second_of_week);
    }
    float speed_penalty = (average_edge_speed > top_speed_)
                              ? (average_edge_speed - top_speed_) * speed_penalty_factor_
                              : 0.0f;

    return speed_penalty;
  }

  bool DefaultHierarchyLimits() {
    return default_hierarchy_limits;
  }

  void SetDefaultHierarchyLimits(bool default_) {
    default_hierarchy_limits = default_;
  }

  bool UseHierarchyLimits() {
    return use_hierarchy_limits;
  }

  /**
   * Returns a rough time estimation in seconds given a distance in meters,
   * based on top speed (default) or fixed speed (if set to a valid value).
   *
   * @param distance_meters the distance between two points for which to estimate
   * the duration
   * @param factor the factor to apply to the the duration estimated using either fixed or top speed
   *
   * @returns a time estimate in seconds
   */
  uint32_t BeeLineTimeEstimate(double distance_meters, double factor) {
    // if fixed speed is present, the factor should be lowered compared to top speed,
    // because the real average speed will be equal to fixed speed, but if top speed is used,
    // it will be likely lower than that.
    return fixed_speed_ == baldr::kDisableFixedSpeed
               ? (distance_meters / (top_speed_ * midgard::kKPHtoMetersPerSec)) * factor
               : distance_meters / (fixed_speed_ * midgard::kKPHtoMetersPerSec) * factor * 0.85;
  }

  void set_project_on_bss_connection(bool project_on_bss_connection) {
    project_on_bss_connection_ = project_on_bss_connection;
  };

protected:
  /**
   * Returns the averaged factor for an edge fraction based on user provided custom factors
   * along linear features. If no custom factors are present for an edge, returns 1.
   */
  double PartialEdgeFactor(const baldr::GraphId& edgeid, const float start, const float end) const {
    if (linear_cost_edges_.empty() || start == end)
      return 1.;

    if (auto it = linear_cost_edges_.find(edgeid); it != linear_cost_edges_.end()) {
      double partial_factor = 0.;
      double uncovered = 1.;
      for (const auto& range : it->second.ranges) {
        // skip if the range ends before our fraction starts or starts after our fraction ends
        if (range.end <= start || range.start >= end)
          continue;

        // this range overlaps with the traversed fraction of the edge; figure out
        // how big the overlap is and apply the factor accordingly
        double fraction = (range.end - std::max(static_cast<double>(start), range.start)) /
                          (static_cast<double>(end - start));
        partial_factor += fraction * range.factor;

        uncovered -= fraction; // keep track of how much of the partial edge is not covered by a range
      }
      partial_factor += uncovered; // whatever part of the fraction that was not covered by a range
                                   // implicitly gets a factor of 1
      return partial_factor;
    }

    // linear cost edges were present but none matched this edge
    return 1.;
  }

  /**
   * Returns a factor to be applied to edge cost based on user provided input. If
   * no custom cost factors were provided for this edge, return 1.
   */
  double EdgeFactor(const baldr::GraphId& edgeid) const {
    if (linear_cost_edges_.empty() || edgeid == baldr::kInvalidGraphId)
      return 1.;

    if (auto it = linear_cost_edges_.find(edgeid); it != linear_cost_edges_.end())
      return it->second.avg_factor;

    return 1.;
  }

  /**
   * Calculate `track` costs based on tracks preference.
   * @param use_tracks value of tracks preference in range [0; 1]
   */
  virtual void set_use_tracks(float use_tracks);

  /**
   * Calculate `living_street` costs based on living streets preference.
   * @param use_living_streets value of living streets preference in range [0; 1]
   */
  virtual void set_use_living_streets(float use_living_streets);

  /**
   * Calculate `lit` costs based on lit preference.
   * @param use_lit value of lit preference in range [0; 1]
   */
  virtual void set_use_lit(float use_lit);

  /**
   * Set the curvature step index from the costing preference value.
   * @param use_curvature curvature preference in range [0, 1]: <= 0.5 = no effect,
   *                      1 = prefer curvy.
   */
  virtual void set_use_curvature(float use_curvature);

  // Algorithm pass
  uint32_t pass_;

  // Flag indicating whether transit connections are allowed.
  bool allow_transit_connections_;

  // Allow entrance onto destination only edges. Bidirectional A* can (usually)
  // disable access onto destination only edges for driving routes. Pedestrian
  // and bicycle generally allow access (with small penalties).
  bool allow_destination_only_;

  // Used in edgefilter, it tells if the location should be projected on a edge which is
  // a bike share station connection
  bool project_on_bss_connection_{false};

  // Travel mode
  TravelMode travel_mode_;

  // Access mask based on travel mode
  uint32_t access_mask_;

  // Hierarchy limits.
  std::vector<HierarchyLimits> hierarchy_limits_;

  // User specified edges to avoid with percent along (for avoiding PathEdges of locations)
  std::unordered_map<baldr::GraphId, float> user_exclude_edges_;

  // Weighting to apply to ferry edges
  float ferry_factor_, rail_ferry_factor_;
  float track_factor_;         // Avoid tracks factor.
  float living_street_factor_; // Avoid living streets factor.
  float service_factor_;       // Avoid service roads factor.
  float closure_factor_;       // Avoid closed edges factor.
  float unlit_factor_;         // Avoid unlit edges factor.
  float speed_penalty_factor_; // Avoid faster edges than top speed factor.
  uint32_t curvature_step_;    // Index into kCurvatureFactor[curvature_step_][curvature].
  float suburban_curvature_factor_;
  float urban_curvature_factor_;

  // Transition costs
  sif::Cost country_crossing_cost_;
  sif::Cost gate_cost_;
  sif::Cost private_access_cost_;
  sif::Cost toll_booth_cost_;
  sif::Cost ferry_transition_cost_;
  sif::Cost bike_share_cost_;
  sif::Cost rail_ferry_transition_cost_;

  // Penalties that all costing methods support
  float maneuver_penalty_;         // Penalty (seconds) when inconsistent names
  float alley_penalty_;            // Penalty (seconds) to use a alley
  float destination_only_penalty_; // Penalty (seconds) using private road, driveway, parking aisle
                                   // or destination only road
  float living_street_penalty_;    // Penalty (seconds) to use a living street
  float track_penalty_;            // Penalty (seconds) to use tracks
  float service_penalty_;          // Penalty (seconds) to use a generic service road

  // Vehicle dimensions
  float height_;
  float width_;
  float length_;
  float weight_;

  // A mask which determines which flow data the costing should use from the tile
  uint8_t flow_mask_;

  // percentage of allowing probable restriction a 0 probability means do not utilize them
  uint8_t restriction_probability_{0};

  // Whether or not to do shortest (by length) routes
  // Note: hierarchy pruning means some costings (auto, truck, etc) won't do absolute shortest
  bool shortest_;
  float distance_factor_;     // How much distance factors in overall favorability
  float inv_distance_factor_; // How much time factors in overall favorability

  bool ignore_restrictions_{false};
  bool ignore_non_vehicular_restrictions_{false};
  // not a requestion parameter, it's true if either ignore_restrictions_ or
  // ignore_non_vehicular_restrictions_ is true
  bool ignore_turn_restrictions_{false};
  bool ignore_oneways_{false};
  bool ignore_access_{false};
  bool ignore_closures_{false};
  bool ignore_construction_{false};
  uint32_t top_speed_;
  uint32_t fixed_speed_;
  // if ignore_closures_ is set to true by the user request, filter_closures_ is forced to false
  bool filter_closures_{true};

  // Should we penalize uturns on short internal edges?
  bool penalize_uturns_;

  bool exclude_unpaved_{false};
  bool exclude_bridges_{false};
  bool exclude_tunnels_{false};
  bool exclude_tolls_{false};
  bool exclude_highways_{false};
  bool exclude_ferries_{false};
  bool has_excludes_{false};
  bool default_hierarchy_limits{true};
  bool use_hierarchy_limits{true};

  bool exclude_cash_only_tolls_{false};

  // HOT/HOV flags
  bool include_hot_{false};
  bool include_hov2_{false};
  bool include_hov3_{false};

  // Is it truck?
  bool is_hgv_{false};

  // User specified edges to cost based on user provided factors
  std::unordered_map<baldr::GraphId, custom_cost_t> linear_cost_edges_;
  double min_linear_cost_factor_;
  bool has_allowed_linear_edges_{false};

  /**
   * Get the base transition costs (and ferry factor) from the costing options.
   * @param costing_options Protocol buffer of costing options.
   */
  void get_base_costs(const Costing& costing) {
    const auto& costing_options = costing.options();
    // Cost only (no time) penalties
    alley_penalty_ = costing_options.alley_penalty();
    destination_only_penalty_ = costing_options.destination_only_penalty();
    maneuver_penalty_ = costing_options.maneuver_penalty();

    restriction_probability_ = costing_options.restriction_probability();

    // Transition costs (both time and cost)
    toll_booth_cost_ = {costing_options.toll_booth_cost() + costing_options.toll_booth_penalty(),
                        costing_options.toll_booth_cost()};
    country_crossing_cost_ = {costing_options.country_crossing_cost() +
                                  costing_options.country_crossing_penalty(),
                              costing_options.country_crossing_cost()};
    gate_cost_ = {costing_options.gate_cost() + costing_options.gate_penalty(),
                  costing_options.gate_cost()};
    private_access_cost_ = {costing_options.gate_cost() + costing_options.private_access_penalty(),
                            costing_options.gate_cost()};

    bike_share_cost_ = {costing_options.bike_share_cost() + costing_options.bike_share_penalty(),
                        costing_options.bike_share_cost()};

    // Set the cost (seconds) to enter a ferry (only apply entering since
    // a route must exit a ferry (except artificial test routes ending on
    // a ferry!). Modify ferry edge weighting based on use_ferry factor.
    float ferry_penalty, rail_ferry_penalty;
    float use_ferry = costing_options.use_ferry();
    if (use_ferry < 0.5f) {
      // Penalty goes from max at use_ferry = 0 to 0 at use_ferry = 0.5
      ferry_penalty = static_cast<uint32_t>(kMaxFerryPenalty * (1.0f - use_ferry * 2.0f));

      // Cost X10 at use_ferry == 0, slopes downwards towards 1.0 at use_ferry = 0.5
      ferry_factor_ = 10.0f - use_ferry * 18.0f;
    } else {
      // Add a ferry weighting factor to influence cost along ferries to make
      // them more favorable if desired rather than driving. No ferry penalty.
      // Half the cost at use_ferry == 1, progress to 1.0 at use_ferry = 0.5
      ferry_penalty = 0.0f;
      ferry_factor_ = 1.5f - use_ferry;
    }
    ferry_transition_cost_ = {costing_options.ferry_cost() + ferry_penalty,
                              costing_options.ferry_cost()};

    // Set the cost (seconds) to enter a rail_ferry (only apply entering since
    // a route must exit a ferry (except artificial test routes ending on
    // a ferry!). Modify ferry edge weighting based on use_ferry factor.
    float use_rail_ferry = costing_options.use_rail_ferry();
    if (use_rail_ferry < 0.5f) {
      // Penalty goes from max at use_rail_ferry = 0 to 0 at use_rail_ferry = 0.5
      rail_ferry_penalty = static_cast<uint32_t>(kMaxFerryPenalty * (1.0f - use_rail_ferry * 2.0f));

      // Cost X10 at use_rail_ferry == 0, slopes downwards towards 1.0 at use_rail_ferry = 0.5
      rail_ferry_factor_ = 10.0f - use_rail_ferry * 18.0f;
    } else {
      // Add a ferry weighting factor to influence cost along ferries to make
      // them more favorable if desired rather than driving. No ferry penalty.
      // Half the cost at use_ferry == 1, progress to 1.0 at use_ferry = 0.5
      rail_ferry_penalty = 0.0f;
      rail_ferry_factor_ = 1.5f - use_rail_ferry;
    }
    rail_ferry_transition_cost_ = {costing_options.rail_ferry_cost() + rail_ferry_penalty,
                                   costing_options.rail_ferry_cost()};

    // Calculate cost factor for track roads
    set_use_tracks(costing_options.use_tracks());

    // Get living street factor from costing options.
    set_use_living_streets(costing_options.use_living_streets());

    // Calculate lit factor from costing options.
    set_use_lit(costing_options.use_lit());

    // Calculate curvature factor from costing options.
    set_use_curvature(costing_options.use_curvature());

    // Penalty and factor to use service roads
    service_penalty_ = costing_options.service_penalty();
    service_factor_ = costing_options.service_factor();
    // Closure factor to use for closed edges
    closure_factor_ = costing_options.closure_factor();
    // Speed penalty factor to use for edges that are faster than the top speed
    speed_penalty_factor_ = costing_options.speed_penalty_factor();

    // Set the speed mask to determine which speed data types are allowed
    flow_mask_ = costing_options.flow_mask();
    // Set the fixed speed a vehicle can go
    fixed_speed_ = costing_options.fixed_speed();
    // Set the top speed a vehicle wants to go
    top_speed_ =
        fixed_speed_ == baldr::kDisableFixedSpeed ? costing_options.top_speed() : fixed_speed_;

    exclude_unpaved_ = costing_options.exclude_unpaved();
    exclude_bridges_ = costing_options.exclude_bridges();
    exclude_tunnels_ = costing_options.exclude_tunnels();
    exclude_tolls_ = costing_options.exclude_tolls();
    exclude_highways_ = costing_options.exclude_highways();
    exclude_ferries_ = costing_options.exclude_ferries();
    has_excludes_ = exclude_bridges_ || exclude_tunnels_ || exclude_tolls_ || exclude_highways_ ||
                    exclude_ferries_;
    exclude_cash_only_tolls_ = costing_options.exclude_cash_only_tolls();
    default_hierarchy_limits = costing_options.hierarchy_limits_size() == 0;
  }

  /**
   * Base transition cost that all costing methods use. Includes costs for
   * country crossing, boarding a ferry, toll booth, gates, entering destination
   * only, alleys, and maneuver penalties. Each costing method can provide different
   * costs for these transitions (via costing options).
   *
   * The template allows us to treat edgelabels and directed edges the same. The unidirectinal
   * path algorithms dont have access to the directededge from the label but they have the same
   * function names. At the moment we could change edgelabel to keep the edge pointer because
   * we dont clear tiles while the algorithm is running but for embedded use-cases we might one day
   * do that so its best to keep support for labels and edges here
   *
   * @param node Node at the intersection where the edge transition occurs.
   * @param edge Directed edge entering.
   * @param pred Predecessor edge or edgelabel.
   * @param idx  Index used for name consistency.
   * @param skip_destonly_penalty Don't add the destination only penalty.
   * @return Returns the transition cost (cost, elapsed time).
   */
  template <typename predecessor_t>
  sif::Cost base_transition_cost(const baldr::NodeInfo* node,
                                 const baldr::DirectedEdge* edge,
                                 const predecessor_t* pred,
                                 const uint32_t idx,
                                 const bool edge_destonly = false,
                                 const bool pred_destonly = false,
                                 const bool skip_destonly_penalty = false) const {
    // Cases with both time and penalty: country crossing, ferry, rail_ferry, gate, toll booth
    sif::Cost c;
    c += country_crossing_cost_ * (node->type() == baldr::NodeType::kBorderControl);
    c += gate_cost_ * (node->type() == baldr::NodeType::kGate) * (!node->tagged_access());
    c += private_access_cost_ *
         (node->type() == baldr::NodeType::kGate || node->type() == baldr::NodeType::kBollard) *
         node->private_access();
    c += bike_share_cost_ * (node->type() == baldr::NodeType::kBikeShare);
    c += toll_booth_cost_ *
         (node->type() == baldr::NodeType::kTollBooth || (edge->toll() && !pred->toll()));
    c += ferry_transition_cost_ *
         (edge->use() == baldr::Use::kFerry && pred->use() != baldr::Use::kFerry);
    c += rail_ferry_transition_cost_ *
         (edge->use() == baldr::Use::kRailFerry && pred->use() != baldr::Use::kRailFerry);

    // Additional penalties without any time cost
    // todo: That hack with `edge_destonly` and `pred_destonly` is needed to have this function
    // callable with `predecessor_t == DirectedEdge` and to pass conditional destonly if it's active
    const bool is_destonly = edge_destonly || is_destonly_for_mode(edge);
    const bool is_pred_destonly = pred_destonly || is_destonly_for_mode(pred);
    c.cost +=
        destination_only_penalty_ * (!skip_destonly_penalty && is_destonly && !is_pred_destonly);
    c.cost +=
        alley_penalty_ * (edge->use() == baldr::Use::kAlley && pred->use() != baldr::Use::kAlley);
    c.cost += maneuver_penalty_ * (!edge->link() && !edge->name_consistency(idx));
    c.cost += living_street_penalty_ *
              (edge->use() == baldr::Use::kLivingStreet && pred->use() != baldr::Use::kLivingStreet);
    c.cost +=
        track_penalty_ * (edge->use() == baldr::Use::kTrack && pred->use() != baldr::Use::kTrack);

    // penalize service roads that are not internal
    c.cost += service_penalty_ *
              (edge->use() == baldr::Use::kServiceRoad && pred->use() != baldr::Use::kServiceRoad) *
              !edge->internal();

    // shortest ignores any penalties in favor of path length
    c.cost *= !shortest_;
    return c;
  }
};

using cost_ptr_t = std::shared_ptr<DynamicCost>;
using mode_costing_t = std::array<cost_ptr_t, static_cast<size_t>(TravelMode::kMaxTravelMode)>;

/*
 * Structure that stores default values for costing options that are common for most costing models.
 * It mostly contains options used in DynamicCost::get_base_costs() method.
 */
struct BaseCostingOptionsConfig {
  BaseCostingOptionsConfig();

  ranged_default_t<float> dest_only_penalty_;
  ranged_default_t<float> maneuver_penalty_;
  ranged_default_t<float> alley_penalty_;
  ranged_default_t<float> gate_cost_;
  ranged_default_t<float> gate_penalty_;
  ranged_default_t<float> private_access_penalty_;
  ranged_default_t<float> country_crossing_cost_;
  ranged_default_t<float> country_crossing_penalty_;

  bool disable_toll_booth_ = false;
  ranged_default_t<float> toll_booth_cost_;
  ranged_default_t<float> toll_booth_penalty_;

  bool disable_ferry_ = false;
  ranged_default_t<float> ferry_cost_;
  ranged_default_t<float> use_ferry_;

  bool disable_rail_ferry_ = false;
  ranged_default_t<float> rail_ferry_cost_;
  ranged_default_t<float> use_rail_ferry_;

  ranged_default_t<float> service_penalty_;
  ranged_default_t<float> service_factor_;

  ranged_default_t<float> use_tracks_;
  ranged_default_t<float> use_living_streets_;
  ranged_default_t<float> use_lit_;

  ranged_default_t<float> use_curvature_;

  ranged_default_t<float> closure_factor_;
  ranged_default_t<float> speed_penalty_factor_;

  bool exclude_unpaved_;
  bool exclude_bridges_;
  bool exclude_tunnels_;
  bool exclude_tolls_;
  bool exclude_highways_;
  bool exclude_ferries_;
  bool has_excludes_;

  bool exclude_cash_only_tolls_ = false;

  bool include_hot_ = false;
  bool include_hov2_ = false;
  bool include_hov3_ = false;

  ranged_default_t<float> height_;
  ranged_default_t<float> width_;
  ranged_default_t<float> length_;
  ranged_default_t<float> weight_;
  ranged_default_t<float> use_distance_;
};

/**
 * Parses base cost options that are common for most costing models. If you use this function
 * make sure that different default values were overridden in the config. Also explicitly
 * disable options that shouldn't be parsed.
 * @param json The json request represented as a DOM tree.
 * @param co A mutable protocol buffer where the parsed json values will be stored.
 * @param cfg Default values with enable/disable parsing indicators for costing options.
 * @param warnings costing models can set warnings when they e.g. clamped costing option values
 */
void ParseBaseCostOptions(const rapidjson::Value& json,
                          Costing* co,
                          const BaseCostingOptionsConfig& cfg,
                          google::protobuf::RepeatedPtrField<CodedDescription>& warnings);

/**
 * Parses all the costing options for all needed costings
 * @param doc                   json document
 * @param costing_options_key   the key in the json document where the options are located
 * @param options               where to store the parsed costing
 * @param warnings              the warnings array to update
 */
void ParseCosting(const rapidjson::Document& doc,
                  const std::string& costing_options_key,
                  Options& options,
                  google::protobuf::RepeatedPtrField<CodedDescription>& warnings);

/**
 * Parses the costing options for the costing specified within the json object. If the
 * json object has no key named "costing" the type of costing cannot be found and an
 * exception is thrown
 * @param doc                   json document
 * @param key                   the key in the json document where the options are located
 * @param costing_options       where to store the parsed options
 * @param warnings              the warnings array to update
 * @param costing               specify the costing you want to parse or let it check the json
 */
void ParseCosting(const rapidjson::Document& doc,
                  const std::string& key,
                  Costing* costing,
                  google::protobuf::RepeatedPtrField<CodedDescription>& warnings,
                  Costing::Type costing_type = static_cast<Costing::Type>(Costing::Type_ARRAYSIZE));

} // namespace sif

} // namespace valhalla

#endif // VALHALLA_SIF_DYNAMICCOST_H_
