#include "baldr/attributes_controller.h"
#include "midgard/logging.h"
#include "midgard/util.h"
#include "thor/triplegbuilder.h"
#include "thor/worker.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <random>
#include <string>
#include <unordered_map>
#include <unordered_set>

using namespace valhalla;
using namespace valhalla::midgard;
using namespace valhalla::baldr;
using namespace valhalla::sif;
using namespace valhalla::thor;

namespace {

constexpr float kDefaultLengthTolerance = 0.1f;
constexpr uint32_t kDefaultCandidates = 3;
constexpr float kDefaultElevationGainTolerance = 0.3f;
constexpr float kDefaultMaxOverlap = 0.1f;

// how much of the road it went out on the way back may use (meters), near the start and near the
// turnaround. The start may be at the end of a single road, the turnaround is a junction and has
// other ways on. If there is no route the loop is routed again with more shared.
struct Sharing {
  float start;
  float end;
};
constexpr Sharing kSharings[] = {{300.f, 0.f}, {1500.f, 300.f}, {1500.f, 1500.f}};
// ..and never more than this share of a stretch, so that short stretches are still excluded
constexpr float kMaxShareableShare = 0.2f;
// a loop with a U-turn or a small loop is routed again this many times without the road it is on,
// and with this many meters of road around it left out too
constexpr int kRepairs = 2;
constexpr float kRepairMargin = 40.f;
// with this many places to pass or fewer every order of visiting them is tried
constexpr size_t kMaxPermutedPasses = 3;
// the expansion goes this much further than the loop needs so that its length can be corrected
constexpr float kReachHeadroom = 1.15f;
// the way back is longer than the way out as the way out is excluded, so aim a bit short
constexpr float kOutboundShare = 0.475f;
// the far point of a loop is within this many degrees of the heading that was asked for
constexpr float kHeadingWindow = 45.f;
// the expansion has to reach at least this share of the way out that is wanted, or this share of it
// when there are places to pass, where the turnaround only makes up for what is missing
constexpr float kMinReachShare = 0.8f;
constexpr float kMinReachShareWithPasses = 0.15f;
// a new turnaround is picked for the length that is still missing, scaled by this power of it, a
// bit less than 1 so that it does not overshoot
constexpr float kLengthCorrectionPower = 0.9f;
// the way home from the last place to pass is about this much longer than the distance in a line
constexpr float kWayHomeDetour = 1.3f;
// a repaired loop must not have more than this much more overlap than the loop it replaces
constexpr float kRepairOverlapMargin = 0.02f;
// loops through the same places are made by leaving out a part of a loop, this share of its length
// at least and at most, and never the first and the last meters of a stretch
constexpr float kVariantMinShare = 0.15f;
constexpr float kVariantMaxShare = 0.35f;
constexpr float kVariantMargin = 500.f;
// the loop is at least this share of the length wanted, however long the way to it is
constexpr float kMinLoopShare = 0.2f;
// loops that share more than this part of their roads are the same loop
constexpr float kSameLoopShare = 0.9f;
// how much the costing's liking of the roads counts when a turnaround is picked, and how much the
// direction away from the places to pass counts when one is added
constexpr float kTurnaroundCostWeight = 0.5f;
constexpr float kAwayFromPassesWeight = 0.3f;
// the rank of a loop, lower is better. A loop that misses what was asked for adds a penalty that is
// bigger than any of the weights, so it comes after all that do not, the length first of all
constexpr float kLengthMissPenalty = 100.f;
constexpr float kMissPenalty = 10.f;
constexpr float kLengthErrorWeight = 0.5f;
constexpr float kDefectWeight = 0.1f;
constexpr float kGainErrorWeight = 0.5f;
constexpr float kCrossingWeight = 0.05f;
constexpr float kCostWeight = 0.3f;

struct Parameters {
  float length;
  float length_tolerance;
  uint32_t candidates;
  uint32_t seed;
  float elevation_gain;
  float elevation_gain_tolerance;
  float max_overlap;
  std::optional<float> heading;
  bool approach;
  bool avoid_defects;
};

Parameters get_parameters(const valhalla::RoundTripOptions& options) {
  return {options.length() * 1000.f,
          options.has_length_tolerance_case() ? options.length_tolerance() : kDefaultLengthTolerance,
          options.has_candidates_case() ? options.candidates() : kDefaultCandidates,
          options.seed(),
          options.elevation_gain(),
          options.has_elevation_gain_tolerance_case() ? options.elevation_gain_tolerance()
                                                      : kDefaultElevationGainTolerance,
          options.has_max_overlap_case() ? options.max_overlap() : kDefaultMaxOverlap,
          options.has_heading_case() ? std::optional<float>(options.heading()) : std::nullopt,
          options.approach(),
          options.has_avoid_defects_case() ? options.avoid_defects() : true};
}

// a piece of the loop between two stops
struct Stretch {
  std::vector<PathInfo> path;
  valhalla::Location origin;
  valhalla::Location destination;
  // what the search had to say, it is only passed on when the stretch is part of a loop that is
  // returned
  std::vector<valhalla::CodedDescription> warnings;
};

struct Loop {
  std::vector<Stretch> stretches;
  std::optional<PointLL> turnaround;
  float length = 0;
  float cost = 0;
  float gain = 0;
  float loss = 0;
  float overlap = 0;
  uint32_t crossings = 0;
  // U-turns and small loops or spurs in its shape, and where they are along the loop in meters
  uint32_t defects = 0;
  std::vector<std::pair<float, float>> defect_spans;
  // the places it goes through, to route a stretch of it again
  std::vector<valhalla::Location> stops;
  // length by undirected edge, to tell loops apart
  std::unordered_map<uint64_t, float> edges;
  float rank = 0;
};

PointLL to_point(const valhalla::Location& location) {
  return {location.ll().lng(), location.ll().lat()};
}

// a location at a node: all edges leaving it and all edges arriving at it can be used
valhalla::Location node_location(GraphReader& reader,
                                 const DynamicCost& costing,
                                 const GraphId& node_id,
                                 const GraphId& arriving_edge) {
  graph_tile_ptr tile;
  const auto* node = reader.nodeinfo(node_id, tile);
  const auto node_ll = node->latlng(tile->header()->base_ll());

  valhalla::Location location;
  location.mutable_ll()->set_lng(node_ll.lng());
  location.mutable_ll()->set_lat(node_ll.lat());
  location.set_type(valhalla::Location::kBreak);
  auto* edges = location.mutable_correlation()->mutable_edges();

  auto add = [&](const GraphId& id, double percent_along, bool leaving) {
    auto* path_edge = edges->Add();
    path_edge->set_graph_id(id);
    path_edge->set_percent_along(percent_along);
    path_edge->mutable_ll()->set_lng(node_ll.lng());
    path_edge->mutable_ll()->set_lat(node_ll.lat());
    path_edge->set_begin_node(leaving);
    path_edge->set_end_node(!leaving);
    path_edge->set_side_of_street(valhalla::Location::kNone);
  };

  std::unordered_set<GraphId> added;
  if (arriving_edge.is_valid()) {
    added.insert(arriving_edge);
    add(arriving_edge, 1, false);
  }
  for (uint32_t i = 0; i < node->edge_count(); ++i) {
    auto id = tile->id();
    id.set_id(node->edge_index() + i);
    const auto* edge = tile->directededge(id);
    if (edge->is_shortcut()) {
      continue;
    }
    if (costing.Allowed(edge, tile, id, kDisallowShortcut) && added.insert(id).second) {
      add(id, 0, true);
    }
    graph_tile_ptr opposing_tile;
    const auto* opposing = reader.GetOpposingEdge(id, opposing_tile);
    const auto opposing_id = reader.GetOpposingEdgeId(id, opposing_tile);
    if (opposing != nullptr &&
        costing.Allowed(opposing, opposing_tile, opposing_id, kDisallowShortcut) &&
        added.insert(opposing_id).second) {
      add(opposing_id, 1, false);
    }
  }
  return location;
}

// an edge and its opposite, with the shortcuts over them, as edges to avoid
void avoid_both_ways(GraphReader& reader, std::vector<sif::AvoidEdge>& avoid, const GraphId& id) {
  graph_tile_ptr tile;
  for (const auto& edge_id : {id, reader.GetOpposingEdgeId(id, tile)}) {
    avoid.push_back({edge_id, 1.0});
    if (const auto shortcut = reader.GetShortcut(edge_id); shortcut.is_valid()) {
      avoid.push_back({shortcut, 0.0});
    }
  }
}

// the edges of the stretch that are between `from` and `to` meters along it. The first edge may be
// one the stretch only starts at the end of, that has no length travelled.
std::vector<sif::AvoidEdge>
edges_between(GraphReader& reader, const Stretch& stretch, float from, float to) {
  std::vector<sif::AvoidEdge> avoid;
  float position = 0;
  for (const auto& info : stretch.path) {
    if (info.path_distance > position && info.path_distance >= from && position <= to) {
      avoid_both_ways(reader, avoid, info.edgeid);
    }
    position = std::max(position, info.path_distance);
  }
  return avoid;
}

// the stop with only the edge it was arrived on to leave by, when it is one of its edges
valhalla::Location continuing(const valhalla::Location& stop, const GraphId& arrived_on) {
  valhalla::Location location = stop;
  auto* edges = location.mutable_correlation()->mutable_edges();
  edges->erase(std::remove_if(edges->begin(), edges->end(),
                              [&](const valhalla::PathEdge& edge) {
                                return GraphId(edge.graph_id()) != arrived_on;
                              }),
               edges->end());
  return location;
}

// the edges of earlier stretches that a later stretch may not use, apart from the ones near either
// end of the earlier stretch
std::vector<sif::AvoidEdge>
avoid_edges(GraphReader& reader, const std::vector<Stretch>& stretches, const Sharing& sharing) {
  std::vector<sif::AvoidEdge> avoid;
  auto add = [&](const GraphId& id) {
    avoid.push_back({id, 1.0});
    if (const auto shortcut = reader.GetShortcut(id); shortcut.is_valid()) {
      avoid.push_back({shortcut, 0.0});
    }
  };
  graph_tile_ptr tile;
  for (const auto& stretch : stretches) {
    if (stretch.path.empty()) {
      continue;
    }
    const float total = stretch.path.back().path_distance;
    const float start_share = std::min(sharing.start, kMaxShareableShare * total);
    const float end_share = std::min(sharing.end, kMaxShareableShare * total);
    for (const auto& info : stretch.path) {
      const auto* edge = reader.directededge(info.edgeid, tile);
      const float middle = info.path_distance - edge->length() / 2.f;
      if (middle < start_share || middle > total - end_share) {
        continue;
      }
      // the stretch ends on its last edge, the next one may carry on along it but not go back
      if (&info != &stretch.path.back()) {
        add(info.edgeid);
      }
      add(reader.GetOpposingEdgeId(info.edgeid, tile));
    }
  }
  return avoid;
}

// where along the edge a location is correlated to it, as a fraction of the edge
double percent_along(const valhalla::Location& location, const GraphId& edge_id, double otherwise) {
  for (const auto& edge : location.correlation().edges()) {
    if (GraphId(edge.graph_id()) == edge_id) {
      return edge.percent_along();
    }
  }
  return otherwise;
}

// the shape of a loop, from the shapes of its edges
std::vector<PointLL> loop_shape(GraphReader& reader, const Loop& loop) {
  std::vector<PointLL> shape;
  graph_tile_ptr tile;
  for (const auto& stretch : loop.stretches) {
    for (size_t i = 0; i < stretch.path.size(); ++i) {
      const auto& info = stretch.path[i];
      // a stretch that starts at the end of an edge does not travel it
      if (i == 0 && percent_along(stretch.origin, info.edgeid, 0) >= 1.f) {
        continue;
      }
      const auto* edge = reader.directededge(info.edgeid, tile);
      auto points = tile->edgeinfo(edge).shape();
      if (!edge->forward()) {
        std::reverse(points.begin(), points.end());
      }
      shape.insert(shape.end(), shape.empty() ? points.begin() : points.begin() + 1, points.end());
    }
  }
  return shape;
}

// how much a loop overlaps itself, where it crosses itself, how long it is and its elevation
void measure(GraphReader& reader, Loop& loop, bool count_defects = true) {
  loop.length = loop.cost = loop.gain = loop.loss = loop.overlap = 0;
  loop.crossings = 0;
  loop.edges.clear();
  // the parts of every edge the loop travels, as fractions of the edge in the direction of its
  // lower id so that both directions of an edge can be compared
  std::unordered_map<uint64_t, std::vector<std::pair<float, float>>> spans;
  std::unordered_map<uint64_t, std::unordered_set<uint64_t>> arrivals;
  Climb climb;
  graph_tile_ptr tile;
  for (const auto& stretch : loop.stretches) {
    for (size_t i = 0; i < stretch.path.size(); ++i) {
      const auto& info = stretch.path[i];
      const auto* edge = reader.directededge(info.edgeid, tile);
      const uint64_t key =
          std::min<uint64_t>(info.edgeid, reader.GetOpposingEdgeId(info.edgeid, tile));
      const float begin = i == 0 ? percent_along(stretch.origin, info.edgeid, 0) : 0.f;
      const float end =
          i + 1 == stretch.path.size() ? percent_along(stretch.destination, info.edgeid, 1) : 1.f;
      const float used = std::max(0.f, end - begin);
      loop.length += used * edge->length();
      if (info.edgeid == GraphId(key)) {
        spans[key].emplace_back(begin, end);
      } else {
        spans[key].emplace_back(1.f - end, 1.f - begin);
      }
      loop.edges[key] = edge->length();
      arrivals[edge->endnode()].insert(key);
      climb.Add(EdgeMeanElevation(*tile, *edge), edge->length());
    }
    if (!stretch.path.empty()) {
      loop.cost += stretch.path.back().elapsed_cost.cost;
    }
  }

  // length that is travelled more than once, counted for every time it is
  float repeated = 0;
  for (const auto& [key, uses] : spans) {
    std::vector<std::pair<float, int>> events;
    for (const auto& [from, to] : uses) {
      events.emplace_back(from, 1);
      events.emplace_back(to, -1);
    }
    std::sort(events.begin(), events.end());
    int covered = 0;
    float last = 0;
    for (const auto& [position, change] : events) {
      repeated += covered > 1 ? covered * (position - last) * loop.edges[key] : 0.f;
      covered += change;
      last = position;
    }
  }
  loop.gain = climb.gain;
  loop.loss = climb.loss;
  loop.overlap = loop.length > 0 ? repeated / loop.length : 0;
  // a trail goes out and back, round a summit, in hairpins: for a walker these are not faults
  if (count_defects) {
    loop.defects = CountDefects(loop_shape(reader, loop), loop.defect_spans);
  }
  for (const auto& arrival : arrivals) {
    loop.crossings += arrival.second.size() > 1;
  }
}

// the share of the shorter loop that is on the same edges as the other
float similarity(const Loop& first, const Loop& second) {
  const auto& smaller = first.edges.size() < second.edges.size() ? first : second;
  const auto& other = &smaller == &first ? second : first;
  float shared = 0;
  float total = 0;
  for (const auto& [key, length] : smaller.edges) {
    total += length;
    shared += other.edges.count(key) ? length : 0.f;
  }
  return total > 0 ? shared / total : 1.f;
}

float angle_between(float first, float second) {
  const float difference = std::fabs(std::fmod(first - second, 360.f));
  return difference > 180.f ? 360.f - difference : difference;
}

} // namespace

namespace valhalla {
namespace thor {

void thor_worker_t::round_trip(Api& request) {
  // time this whole method and save that statistic
  auto _ = measure_scope_time(request);

  auto& options = *request.mutable_options();
  adjust_locations(request);
  controller = AttributesController(options);
  const auto costing = parse_costing(request);
  auto parameters = get_parameters(options.round_trip_options());
  const float requested_length = parameters.length;

  // with an approach the first location is where the person starts, the loop is around the second
  std::optional<valhalla::Location> origin;
  if (parameters.approach) {
    origin = options.locations().Get(0);
    options.mutable_locations()->DeleteSubrange(0, 1);
  }
  const auto& locations = options.locations();
  const valhalla::Location start = locations.Get(0);
  std::vector<valhalla::Location> passes(locations.begin() + 1, locations.end());

  round_trip_gen.set_interrupt(interrupt);
  bidir_astar.set_interrupt(interrupt);

  // routes a stretch between two stops which may not use the given edges. The warnings of a search
  // stay with the stretch: only the loops that come out of it count. Loops that share a stop
  // ask for the same stretch again and again, so the ones that were found are kept.
  std::unordered_map<std::string, Stretch> routed;
  auto route_stretch = [&](const valhalla::Location& from, const valhalla::Location& to,
                           const std::vector<sif::AvoidEdge>& avoid) -> std::optional<Stretch> {
    if (interrupt) {
      (*interrupt)();
    }
    std::string key = from.SerializeAsString() + '|' + to.SerializeAsString();
    for (const auto& edge : avoid) {
      key.append(reinterpret_cast<const char*>(&edge.id), sizeof(edge.id));
      key.append(reinterpret_cast<const char*>(&edge.percent_along), sizeof(edge.percent_along));
    }
    if (const auto found = routed.find(key); found != routed.end()) {
      return found->second;
    }
    parse_costing(request);
    mode_costing[static_cast<uint32_t>(mode)]->AddUserAvoidEdges(avoid);
    Stretch stretch{{}, from, to};
    auto* warnings = request.mutable_info()->mutable_warnings();
    const auto warnings_before = warnings->size();
    bidir_astar.Clear();
    auto paths = get_path(&bidir_astar, stretch.origin, stretch.destination, costing, request);
    if (paths.empty() || paths.front().empty()) {
      warnings->DeleteSubrange(warnings_before, warnings->size() - warnings_before);
      return std::nullopt;
    }
    stretch.path = std::move(paths.front());
    stretch.warnings.assign(warnings->begin() + warnings_before, warnings->end());
    warnings->DeleteSubrange(warnings_before, warnings->size() - warnings_before);
    routed.emplace(std::move(key), stretch);
    return stretch;
  };

  // the way to the loop and the way home from it, walked once each, count in the length and the gain
  std::optional<Stretch> approach_in, approach_out;
  float approach_length = 0, approach_gain = 0, approach_loss = 0;
  if (origin) {
    approach_in = route_stretch(*origin, start, {});
    if (!approach_in) {
      throw valhalla_exception_t{442};
    }
    // the best way home is the best way there
    approach_out = route_stretch(start, *origin, {});
    if (!approach_out) {
      throw valhalla_exception_t{442};
    }
    Loop approach;
    approach.stretches = {*approach_in, *approach_out};
    measure(*reader, approach, false);
    approach_length = approach.length;
    approach_gain = approach.gain;
    approach_loss = approach.loss;
    parameters.length =
        std::max(parameters.length - approach_length, kMinLoopShare * parameters.length);
    if (parameters.elevation_gain > 0) {
      parameters.elevation_gain = std::max(parameters.elevation_gain - approach_gain, 0.f);
    }
  }

  // one expansion from the start of the loop has all the places we could turn around at
  const float reach = parameters.length / 2.f;
  const float min_reach = passes.empty()
                              ? reach * (1.f - parameters.length_tolerance) * kMinReachShare
                              : reach * kMinReachShareWithPasses;
  const auto turnarounds =
      round_trip_gen.Expand(request, *reader, mode_costing, mode, min_reach, reach * kReachHeadroom);
  const bool has_elevation =
      std::any_of(turnarounds.begin(), turnarounds.end(),
                  [](const Turnaround& turnaround) { return turnaround.gain + turnaround.loss > 0; });

  // routes the stretch of a loop that has a defect again, without the road the defect is on
  auto repair = [&](const Loop& loop,
                    const std::vector<valhalla::Location>& stops) -> std::optional<Loop> {
    const auto& span = loop.defect_spans.front();
    float before = 0;
    for (size_t k = 0; k < loop.stretches.size(); ++k) {
      const float length =
          loop.stretches[k].path.empty() ? 0.f : loop.stretches[k].path.back().path_distance;
      if (span.first >= before + length) {
        before += length;
        continue;
      }
      auto avoid = edges_between(*reader, loop.stretches[k], span.first - before - kRepairMargin,
                                 span.second - before + kRepairMargin);
      const std::vector<Stretch> earlier(loop.stretches.begin(), loop.stretches.begin() + k);
      const auto kept = avoid_edges(*reader, earlier, kSharings[0]);
      avoid.insert(avoid.end(), kept.begin(), kept.end());
      auto from = stops[k];
      if (k > 0) {
        auto only = continuing(from, earlier.back().path.back().edgeid);
        if (only.correlation().edges_size() > 0) {
          from = std::move(only);
        }
      }
      auto replaced = route_stretch(from, stops[k + 1], avoid);
      if (!replaced) {
        return std::nullopt;
      }
      Loop next;
      next.stretches = loop.stretches;
      next.stretches[k] = std::move(*replaced);
      next.turnaround = loop.turnaround;
      next.stops = loop.stops;
      measure(*reader, next, parameters.avoid_defects);
      return next;
    }
    return std::nullopt;
  };

  // routes a loop through the stops, the first stretch may already be known. Later stretches avoid
  // the earlier ones, with more room to share the ends of them each time there is no other way.
  auto route_stops = [&](const std::vector<valhalla::Location>& stops, std::optional<Stretch> first,
                         const std::vector<sif::AvoidEdge>& extra_avoid = {}) -> std::optional<Loop> {
    Loop loop;
    for (size_t i = 0; i + 1 < stops.size(); ++i) {
      std::optional<Stretch> stretch;
      if (i == 0 && first) {
        stretch = first;
      } else {
        // leaving a stop the way the loop arrived there, not back along the road it came on
        std::vector<valhalla::Location> departures;
        if (!loop.stretches.empty()) {
          auto only = continuing(stops[i], loop.stretches.back().path.back().edgeid);
          if (only.correlation().edges_size() > 0) {
            departures.push_back(std::move(only));
          }
        }
        departures.push_back(stops[i]);
        for (const auto& departure : departures) {
          for (const auto& sharing : kSharings) {
            auto avoid = avoid_edges(*reader, loop.stretches, sharing);
            avoid.insert(avoid.end(), extra_avoid.begin(), extra_avoid.end());
            stretch = route_stretch(departure, stops[i + 1], avoid);
            if (stretch) {
              break;
            }
          }
          if (stretch) {
            break;
          }
        }
        if (!stretch) {
          stretch = route_stretch(stops[i], stops[i + 1], extra_avoid);
        }
      }
      if (!stretch) {
        return std::nullopt;
      }
      loop.stretches.push_back(std::move(*stretch));
    }
    measure(*reader, loop, parameters.avoid_defects);
    loop.stops = stops;
    return loop;
  };

  std::vector<Loop> loops;
  std::mt19937 random(parameters.seed);

  // turnaround candidates: the best one of each bearing sector, best first
  auto pick_turnarounds = [&](float target_distance, size_t wanted, const PointLL* near,
                              float near_bearing) {
    std::vector<const Turnaround*> picked;
    if (turnarounds.empty()) {
      return picked;
    }
    float cheapest = std::numeric_limits<float>::max();
    for (const auto& turnaround : turnarounds) {
      cheapest = std::min(cheapest, turnaround.cost_per_meter);
    }
    auto score = [&](const Turnaround& turnaround) {
      float value = std::fabs(turnaround.distance - target_distance) / target_distance;
      value += kTurnaroundCostWeight * (turnaround.cost_per_meter / std::max(cheapest, 1e-3f) - 1.f);
      if (parameters.elevation_gain > 0 && has_elevation) {
        value += std::fabs(2.f * turnaround.gain - parameters.elevation_gain) /
                 std::max(parameters.elevation_gain, 200.f);
      }
      if (near != nullptr) {
        value += angle_between(turnaround.bearing, near_bearing) / 180.f;
      }
      return value;
    };
    const size_t sectors = std::max<size_t>(12, 4 * wanted);
    const float sector_size = 360.f / sectors;
    const float rotation = std::uniform_real_distribution<float>(0, sector_size)(random);
    std::vector<const Turnaround*> best(sectors, nullptr);
    std::vector<float> best_score(sectors, std::numeric_limits<float>::max());
    // only the places in the direction that was asked for, unless there are none
    auto in_heading = [&](const Turnaround& turnaround) {
      return !parameters.heading ||
             angle_between(turnaround.bearing, *parameters.heading) <= kHeadingWindow;
    };
    const bool heading_has_places = std::any_of(turnarounds.begin(), turnarounds.end(), in_heading);
    for (const auto& turnaround : turnarounds) {
      if (heading_has_places && !in_heading(turnaround)) {
        continue;
      }
      const auto sector =
          static_cast<size_t>(std::fmod(turnaround.bearing + rotation, 360.f) / sector_size) %
          sectors;
      const auto value = score(turnaround);
      if (value < best_score[sector]) {
        best_score[sector] = value;
        best[sector] = &turnaround;
      }
    }
    std::vector<size_t> order(sectors);
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(),
              [&](size_t first, size_t second) { return best_score[first] < best_score[second]; });
    for (const auto sector : order) {
      if (best[sector] != nullptr && picked.size() < wanted) {
        picked.push_back(best[sector]);
      }
    }
    return picked;
  };

  auto turnaround_stop = [&](const Turnaround& turnaround) {
    return node_location(*reader, *mode_costing[static_cast<uint32_t>(mode)],
                         round_trip_gen.EndNode(turnaround.label),
                         round_trip_gen.EdgeId(turnaround.label));
  };

  auto within_tolerance = [&](const Loop& loop) {
    return std::fabs(loop.length / parameters.length - 1.f) <= parameters.length_tolerance;
  };

  // a loop that has none of the faults we know of
  auto is_good = [&](const Loop& loop) {
    return within_tolerance(loop) && loop.overlap <= parameters.max_overlap && loop.defects == 0;
  };
  const size_t wanted = 2 * parameters.candidates + 2;
  // the least climb of a loop that only goes through the places to pass
  float passes_gain = std::numeric_limits<float>::max();
  if (passes.empty()) {
    // out to a place about half the length away, back by other roads. The way back is longer than
    // the way out by about the same factor everywhere around here, so once there is a loop the places
    // are picked again with the length of the way out that gives the length wanted.
    float target = reach * 2.f * kOutboundShare;
    size_t good = 0;
    bool calibrated = false;
    std::unordered_set<const Turnaround*> tried;
    auto picks = pick_turnarounds(target, wanted, nullptr, 0);
    for (size_t next = 0; next < picks.size();) {
      if (good >= parameters.candidates) {
        break;
      }
      const auto* turnaround = picks[next++];
      if (!tried.insert(turnaround).second) {
        continue;
      }
      auto stop = turnaround_stop(*turnaround);
      std::optional<Stretch> outbound = Stretch{round_trip_gen.Path(turnaround->label), start, stop};
      for (int attempt = 0; attempt < 3; ++attempt) {
        auto loop = route_stops({start, stop, start}, outbound);
        if (!loop) {
          break;
        }
        loop->turnaround = turnaround->ll;
        loops.push_back(*loop);
        good += is_good(*loop);
        if (!calibrated && attempt == 0) {
          calibrated = true;
          target = turnaround->distance * parameters.length / loop->length;
          picks = pick_turnarounds(target, wanted, nullptr, 0);
          next = 0;
          if (!within_tolerance(*loop)) {
            break;
          }
        }
        if (within_tolerance(*loop)) {
          break;
        }
        // another place on the same side, nearer or farther: the loop length follows it
        target *= std::pow(parameters.length / loop->length, kLengthCorrectionPower);
        const auto closer = pick_turnarounds(target, 1, &turnaround->ll, turnaround->bearing);
        if (closer.empty() || closer.front() == turnaround) {
          break;
        }
        turnaround = closer.front();
        stop = turnaround_stop(*turnaround);
        outbound = Stretch{round_trip_gen.Path(turnaround->label), start, stop};
      }
    }
  } else {
    // through the given places in the order around them, both ways round
    std::vector<PointLL> points = {to_point(start)};
    for (const auto& pass : passes) {
      points.push_back(to_point(pass));
    }
    PointLL center{0, 0};
    for (const auto& point : points) {
      center = {center.lng() + point.lng() / points.size(),
                center.lat() + point.lat() / points.size()};
    }
    const auto bearing_from_center = [&](const PointLL& point) { return center.Heading(point); };
    const float start_bearing = bearing_from_center(points.front());
    std::vector<size_t> order(passes.size());
    std::iota(order.begin(), order.end(), 0);
    auto clockwise_from_start = [&](size_t index) {
      return std::fmod(bearing_from_center(points[index + 1]) - start_bearing + 360.f, 360.f);
    };
    std::sort(order.begin(), order.end(), [&](size_t first, size_t second) {
      return clockwise_from_start(first) < clockwise_from_start(second);
    });
    // the order around them both ways round first, then any other order when there are few places
    std::vector<std::vector<size_t>> orders = {order};
    if (order.size() > 1) {
      orders.emplace_back(order.rbegin(), order.rend());
    }
    if (order.size() > 2 && order.size() <= kMaxPermutedPasses) {
      std::vector<size_t> permutation(order.size());
      std::iota(permutation.begin(), permutation.end(), 0);
      do {
        if (std::find(orders.begin(), orders.end(), permutation) == orders.end()) {
          orders.push_back(permutation);
        }
      } while (std::next_permutation(permutation.begin(), permutation.end()));
    }

    for (const auto& visiting : orders) {
      std::vector<valhalla::Location> stops = {start};
      for (const auto index : visiting) {
        stops.push_back(passes[index]);
      }
      stops.push_back(start);
      auto loop = route_stops(stops, std::nullopt);
      if (!loop) {
        continue;
      }
      loops.push_back(*loop);
      passes_gain = std::min(passes_gain, loop->gain);
      if (within_tolerance(*loop) || loop->length > parameters.length) {
        // there may be no room to add a place to turn at, so the other loops through the places are
        // the same ones with a part of the way left out
        const float total = [&] {
          float sum = 0;
          for (const auto& stretch : loop->stretches) {
            sum += stretch.path.empty() ? 0.f : stretch.path.back().path_distance;
          }
          return sum;
        }();
        for (size_t variant = 0; variant < 2 * parameters.candidates && total > 4 * kVariantMargin;
             ++variant) {
          const float width =
              std::uniform_real_distribution<float>(kVariantMinShare, kVariantMaxShare)(random) *
              total;
          const float from = std::uniform_real_distribution<float>(0.f, total - width)(random);
          std::vector<sif::AvoidEdge> avoid;
          float offset = 0;
          for (const auto& stretch : loop->stretches) {
            const float length = stretch.path.empty() ? 0.f : stretch.path.back().path_distance;
            // not the roads next to a stop: a loop has to leave and arrive by something
            const float begin = std::max(from - offset, kVariantMargin);
            const float end = std::min(from + width - offset, length - kVariantMargin);
            if (end > begin) {
              const auto part = edges_between(*reader, stretch, begin, end);
              avoid.insert(avoid.end(), part.begin(), part.end());
            }
            offset += length;
          }
          if (avoid.empty()) {
            continue;
          }
          if (auto other = route_stops(stops, std::nullopt, avoid)) {
            loops.push_back(*other);
          }
        }
        continue;
      }

      // too short: add a place to turn around at on the way home, away from the places to pass
      const auto last_pass = to_point(stops[stops.size() - 2]);
      const float closing = loop->stretches.back().path.back().path_distance;
      const float needed = parameters.length - loop->length;
      auto badness = [&](const Turnaround& turnaround, float target, const PointLL* near) {
        const float estimate =
            turnaround.distance + kWayHomeDetour * last_pass.Distance(turnaround.ll);
        float nearest = 180.f;
        for (size_t i = 1; i < points.size(); ++i) {
          nearest =
              std::min(nearest, angle_between(turnaround.bearing, points.front().Heading(points[i])));
        }
        float value =
            std::fabs(estimate - target) / target + kAwayFromPassesWeight * (1.f - nearest / 180.f);
        if (near != nullptr) {
          value += angle_between(turnaround.bearing, points.front().Heading(*near)) / 180.f;
        }
        return value;
      };
      // the best place of each direction, best first, or the single best one near a direction
      auto pick_turns = [&](float target, size_t limit, const PointLL* near) {
        std::vector<const Turnaround*> picked;
        const size_t sectors = std::max<size_t>(12, 2 * limit);
        const float sector_size = 360.f / sectors;
        const float rotation = std::uniform_real_distribution<float>(0, sector_size)(random);
        std::vector<const Turnaround*> best(sectors, nullptr);
        std::vector<float> best_value(sectors, std::numeric_limits<float>::max());
        for (const auto& turnaround : turnarounds) {
          const auto sector =
              static_cast<size_t>(std::fmod(turnaround.bearing + rotation, 360.f) / sector_size) %
              sectors;
          const float value = badness(turnaround, target, near);
          if (value < best_value[sector]) {
            best_value[sector] = value;
            best[sector] = &turnaround;
          }
        }
        std::vector<size_t> order_of_sectors(sectors);
        std::iota(order_of_sectors.begin(), order_of_sectors.end(), 0);
        std::sort(order_of_sectors.begin(), order_of_sectors.end(), [&](size_t first, size_t second) {
          return best_value[first] < best_value[second];
        });
        for (const auto sector : order_of_sectors) {
          if (best[sector] != nullptr && picked.size() < limit) {
            picked.push_back(best[sector]);
          }
        }
        return picked;
      };

      // each place is tried, and moved nearer or farther when the loop through it is the wrong length
      const float first_target = closing + needed;
      std::unordered_set<const Turnaround*> tried_here;
      for (const auto* first : pick_turns(first_target, 2 * parameters.candidates, nullptr)) {
        const auto* turnaround = first;
        float target = first_target;
        for (int attempt = 0; attempt < 3 && tried_here.insert(turnaround).second; ++attempt) {
          auto with_turn = stops;
          with_turn.insert(with_turn.end() - 1, turnaround_stop(*turnaround));
          auto turned = route_stops(with_turn, std::nullopt);
          if (!turned) {
            break;
          }
          turned->turnaround = turnaround->ll;
          loops.push_back(*turned);
          const float added = turned->length - loop->length;
          if (within_tolerance(*turned) || added <= 0) {
            break;
          }
          target *= std::pow(needed / added, kLengthCorrectionPower);
          const auto nearer = pick_turns(target, 1, &turnaround->ll);
          if (nearer.empty()) {
            break;
          }
          turnaround = nearer.front();
        }
      }
    }
  }

  // when there are not enough loops without a defect, route the ones with a defect again
  size_t good_loops = std::count_if(loops.begin(), loops.end(), is_good);
  std::vector<Loop*> to_repair;
  for (auto& loop : loops) {
    to_repair.push_back(&loop);
  }
  std::stable_sort(to_repair.begin(), to_repair.end(), [](const Loop* first, const Loop* second) {
    return first->defects < second->defects;
  });
  for (auto* repairing : to_repair) {
    auto& loop = *repairing;
    if (good_loops >= parameters.candidates) {
      break;
    }
    for (int attempt = 0; attempt < kRepairs && loop.defects > 0; ++attempt) {
      auto repaired = repair(loop, loop.stops);
      // it has to be better without being worse in anything else
      auto length_error = [&](const Loop& other) {
        return std::fabs(other.length / parameters.length - 1.f);
      };
      if (!repaired || repaired->defects >= loop.defects ||
          repaired->overlap > loop.overlap + kRepairOverlapMargin ||
          length_error(*repaired) > std::max(length_error(loop), parameters.length_tolerance)) {
        break;
      }
      good_loops += is_good(*repaired) - is_good(loop);
      loop = std::move(*repaired);
    }
  }

  if (loops.empty()) {
    throw valhalla_exception_t{447};
  }

  // rank: a loop that misses the length, the overlap or the gain wanted comes after every one that
  // does not, then how far off they are and how much the costing likes the roads
  float cheapest = std::numeric_limits<float>::max();
  for (const auto& loop : loops) {
    cheapest = std::min(cheapest, loop.cost / std::max(loop.length, 1.f));
  }
  for (auto& loop : loops) {
    const float length_error = std::fabs(loop.length / parameters.length - 1.f);
    float rank = kLengthErrorWeight * length_error + loop.overlap;
    // the length is what was asked for, the rest is a wish: a loop of the wrong length is last
    rank += kLengthMissPenalty * (length_error > parameters.length_tolerance);
    rank += kMissPenalty * (loop.overlap > parameters.max_overlap);
    rank += kMissPenalty * (loop.defects > 0) + kDefectWeight * loop.defects;
    if (parameters.elevation_gain > 0 && has_elevation) {
      const float gain_error = GainError(loop.gain, parameters.elevation_gain);
      rank += kMissPenalty * (gain_error > parameters.elevation_gain_tolerance) +
              kGainErrorWeight * gain_error;
    }
    rank += kCrossingWeight * loop.crossings;
    rank += kCostWeight * (loop.cost / std::max(loop.length, 1.f) / std::max(cheapest, 1e-3f) - 1.f);
    loop.rank = rank;
  }
  std::stable_sort(loops.begin(), loops.end(),
                   [](const Loop& first, const Loop& second) { return first.rank < second.rank; });

  // the best ones that are not the same loop again
  std::vector<const Loop*> chosen;
  for (const auto& loop : loops) {
    if (chosen.size() >= parameters.candidates) {
      break;
    }
    if (std::none_of(chosen.begin(), chosen.end(),
                     [&](const Loop* other) { return similarity(loop, *other) > kSameLoopShare; })) {
      chosen.push_back(&loop);
    }
  }

  if (parameters.elevation_gain > 0 && !has_elevation) {
    add_warning(request, 404);
  }
  if (!within_tolerance(*chosen.front())) {
    add_warning(request, 403);
  }
  if (chosen.front()->overlap > parameters.max_overlap) {
    add_warning(request, 405);
  }
  if (parameters.elevation_gain > 0 && has_elevation &&
      std::none_of(chosen.begin(), chosen.end(), [&](const Loop* loop) {
        return GainError(loop->gain, parameters.elevation_gain) <=
               parameters.elevation_gain_tolerance;
      })) {
    add_warning(request, 406);
    // a loop through the places to pass climbs more than wanted before it is made any longer
    if (passes_gain < std::numeric_limits<float>::max() &&
        GainError(passes_gain, parameters.elevation_gain) > parameters.elevation_gain_tolerance &&
        passes_gain > parameters.elevation_gain) {
      add_warning(request, 407, std::to_string(static_cast<int>(std::round(passes_gain))) + " m");
    }
  }

  // build the trip
  auto& trip = *request.mutable_trip();
  for (const auto* loop : chosen) {
    for (const auto& stretch : loop->stretches) {
      for (const auto& warning : stretch.warnings) {
        auto& all = *request.mutable_info()->mutable_warnings();
        if (std::none_of(all.begin(), all.end(), [&](const valhalla::CodedDescription& known) {
              return known.code() == warning.code() && known.description() == warning.description();
            })) {
          *all.Add() = warning;
        }
      }
    }
    auto* route = trip.mutable_routes()->Add();
    std::vector<Stretch> stretches;
    if (approach_in) {
      stretches.push_back(*approach_in);
    }
    stretches.insert(stretches.end(), loop->stretches.begin(), loop->stretches.end());
    if (approach_out) {
      stretches.push_back(*approach_out);
    }
    for (auto stretch : stretches) {
      thor::TripLegBuilder::Build(options, controller, *reader, mode_costing, stretch.path.cbegin(),
                                  stretch.path.cend(), stretch.origin, stretch.destination,
                                  *route->mutable_legs()->Add(), {bidir_astar.name()}, interrupt);
    }
    auto* info = route->mutable_round_trip();
    info->set_length_error((loop->length + approach_length) / requested_length - 1.f);
    info->set_overlap(loop->overlap);
    info->set_elevation_gain(loop->gain + approach_gain);
    info->set_elevation_loss(loop->loss + approach_loss);
    info->set_crossings(loop->crossings);
    if (loop->turnaround) {
      info->mutable_turnaround()->set_lat(loop->turnaround->lat());
      info->mutable_turnaround()->set_lng(loop->turnaround->lng());
    }
  }
}

} // namespace thor
} // namespace valhalla
