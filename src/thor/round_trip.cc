#include "thor/round_trip.h"

#include <algorithm>
#include <cmath>

using namespace valhalla::baldr;
using namespace valhalla::sif;
using valhalla::midgard::PointLL;

namespace valhalla {
namespace thor {

// What counts as a U-turn or a small loop, in meters. A U-turn is a point where the road 60 m and
// 100 m before it is the same road as 60 m and 100 m after. A small loop is a stretch of 100 to
// 2500 m that ends within 12 m of where it started, after getting farther away than that.
namespace {
constexpr float kRetraceStep = 20.f;
constexpr float kRetraceTolerance = 12.f;
constexpr float kDetourStep = 10.f;
constexpr float kDetourMinLength = 100.f;
constexpr float kDetourMaxLength = 2500.f;
constexpr float kDetourCloseness = 12.f;
constexpr uint32_t kDefaultMaxEdges = 2000000;
constexpr size_t kInterruptInterval = 2048;
// the steepest road there is, as a fraction, and what the 2 m steps of the elevation add to that
constexpr float kSteepestGrade = 0.35f;
constexpr float kElevationSlack = 6.f;
// a rise or a fall smaller than this is the noise of the elevation data (2 m steps), not a climb
constexpr float kElevationDeadband = 5.f;
} // namespace

float GainError(float gain, float wanted) {
  return std::fabs(gain - wanted) / std::max(wanted, 200.f);
}

std::vector<PointLL> Resample(const std::vector<PointLL>& shape, float step) {
  std::vector<PointLL> points{shape.front()};
  float carried = 0;
  for (size_t i = 1; i < shape.size(); ++i) {
    const float length = shape[i - 1].Distance(shape[i]);
    if (length <= 0) {
      continue;
    }
    for (float position = step - carried; position <= length; position += step) {
      const float ratio = position / length;
      points.emplace_back(shape[i - 1].lng() + (shape[i].lng() - shape[i - 1].lng()) * ratio,
                          shape[i - 1].lat() + (shape[i].lat() - shape[i - 1].lat()) * ratio);
    }
    carried = std::fmod(carried + length, step);
  }
  return points;
}

uint32_t CountDefects(const std::vector<PointLL>& shape,
                      std::vector<std::pair<float, float>>& spans) {
  spans.clear();
  if (shape.size() < 2) {
    return 0;
  }

  const auto coarse = Resample(shape, kRetraceStep);
  std::vector<size_t> hits;
  for (size_t i = 5; i + 5 < coarse.size(); ++i) {
    if (coarse[i - 3].Distance(coarse[i + 3]) < kRetraceTolerance &&
        coarse[i - 5].Distance(coarse[i + 5]) < kRetraceTolerance * 1.5f) {
      hits.push_back(i);
    }
  }
  std::vector<size_t> retraces;
  for (size_t i = 0, group_start = 0; i < hits.size(); ++i) {
    const bool last_of_group = i + 1 == hits.size() || hits[i + 1] - hits[i] > 8;
    if (last_of_group) {
      retraces.push_back(hits[(group_start + i) / 2]);
      group_start = i + 1;
    }
  }

  const auto fine = Resample(shape, kDetourStep);
  const double meters_per_degree = 111319.49;
  const double scale = std::cos(fine.front().lat() * M_PI / 180.0);
  std::vector<double> xs, ys;
  for (const auto& point : fine) {
    xs.push_back(point.lng() * scale * meters_per_degree);
    ys.push_back(point.lat() * meters_per_degree);
  }
  const double closeness = kDetourCloseness * kDetourCloseness;
  const size_t min_steps = std::max<size_t>(3, std::lround(kDetourMinLength / kDetourStep));
  const size_t max_steps = std::lround(kDetourMaxLength / kDetourStep);
  auto squared = [&](size_t first, size_t second) {
    return (xs[first] - xs[second]) * (xs[first] - xs[second]) +
           (ys[first] - ys[second]) * (ys[first] - ys[second]);
  };
  uint32_t detours = 0;
  for (size_t start = 0; start + min_steps < fine.size();) {
    size_t found_end = 0;
    const size_t last = std::min(fine.size() - 1, start + max_steps);
    for (size_t end = start + min_steps; end <= last && found_end == 0; ++end) {
      if (squared(start, end) >= closeness) {
        continue;
      }
      double reach = 0;
      for (size_t probe = start; probe <= end; ++probe) {
        reach = std::max(reach, squared(start, probe));
      }
      // standing still is not an excursion
      if (reach > closeness * 4) {
        found_end = end;
      }
    }
    if (found_end == 0) {
      ++start;
      continue;
    }
    const float from = start * kDetourStep;
    const float to = found_end * kDetourStep;
    const bool is_uturn = std::any_of(retraces.begin(), retraces.end(), [&](size_t retrace) {
      return retrace * kRetraceStep >= from - 100 && retrace * kRetraceStep <= to + 100;
    });
    if (!is_uturn) {
      ++detours;
      spans.emplace_back(from, to);
    }
    start = found_end;
  }
  for (const auto retrace : retraces) {
    spans.emplace_back(retrace * kRetraceStep - 60.f, retrace * kRetraceStep + 60.f);
  }
  return retraces.size() + detours;
}

RoundTripExpansion::RoundTripExpansion(const boost::property_tree::ptree& config)
    : Dijkstras(config),
      max_edges_(config.get<uint32_t>("max_round_trip_expansion_edges", kDefaultMaxEdges)) {
}

float EdgeMeanElevation(const baldr::GraphTile& tile, const baldr::DirectedEdge& edge) {
  const float elevation = tile.edgeinfo(&edge).mean_elevation();
  return elevation > kNoElevationData ? elevation : kNoElevationData;
}

void Climb::Add(float mean_elevation, float length) {
  since += length;
  if (mean_elevation <= kNoElevationData) {
    return;
  }
  if (elevation > kNoElevationData) {
    const float change = mean_elevation - elevation;
    if (std::fabs(change) > kSteepestGrade * (since - length / 2.f) + kElevationSlack) {
      return;
    }
    // a climb counts from the last turning point once it has risen or fallen by the deadband
    const float from_turn = mean_elevation - turn;
    if (from_turn > 0 && (direction > 0 || from_turn >= kElevationDeadband)) {
      gain += from_turn;
      direction = 1;
      turn = mean_elevation;
    } else if (from_turn < 0 && (direction < 0 || -from_turn >= kElevationDeadband)) {
      loss -= from_turn;
      direction = -1;
      turn = mean_elevation;
    }
  } else {
    turn = mean_elevation;
  }
  elevation = mean_elevation;
  since = length / 2.f;
}

std::vector<Turnaround> RoundTripExpansion::Expand(valhalla::Api& api,
                                                   baldr::GraphReader& reader,
                                                   const sif::mode_costing_t& costings,
                                                   const sif::TravelMode mode,
                                                   float min_distance,
                                                   float max_distance) {
  max_distance_ = max_distance;

  // the expansion only starts from the first location, the others are places to pass
  valhalla::Api start_only;
  start_only.mutable_options()->CopyFrom(api.options());
  auto* locations = start_only.mutable_options()->mutable_locations();
  locations->DeleteSubrange(1, locations->size() - 1);
  const midgard::PointLL start(locations->Get(0).ll().lng(), locations->Get(0).ll().lat());

  Dijkstras::Expand(ExpansionType::forward, start_only, reader, costings, mode);

  std::vector<Turnaround> turnarounds;
  graph_tile_ptr tile;
  for (const auto index : settled_) {
    const auto& label = bdedgelabels_[index];
    const float distance = label.path_distance();
    if (distance < min_distance || distance <= 0) {
      continue;
    }
    const auto* node = reader.nodeinfo(label.endnode(), tile);
    if (node == nullptr) {
      continue;
    }
    const auto ll = node->latlng(tile->header()->base_ll());
    turnarounds.push_back({index, ll, distance, label.cost().cost / distance, climbs_[index].gain,
                           climbs_[index].loss, static_cast<float>(start.Heading(ll)),
                           node->edge_count() >= 3});
  }

  // at a dead end the way back has to turn around on the spot, so prefer junctions when there are any
  if (std::any_of(turnarounds.begin(), turnarounds.end(),
                  [](const Turnaround& turnaround) { return turnaround.junction; })) {
    turnarounds.erase(std::remove_if(turnarounds.begin(), turnarounds.end(),
                                     [](const Turnaround& t) { return !t.junction; }),
                      turnarounds.end());
  }
  return turnarounds;
}

std::vector<PathInfo> RoundTripExpansion::Path(uint32_t label_index) const {
  std::vector<PathInfo> path;
  for (auto index = label_index; index != kInvalidLabel; index = bdedgelabels_[index].predecessor()) {
    const auto& label = bdedgelabels_[index];
    path.emplace_back(label.mode(), label.cost(), label.edgeid(), 0, label.path_distance(),
                      label.restriction_idx(), label.transition_cost());
  }
  std::reverse(path.begin(), path.end());
  return path;
}

ExpansionRecommendation RoundTripExpansion::ShouldExpand(baldr::GraphReader& reader,
                                                         const sif::EdgeLabel& pred,
                                                         const ExpansionType) {
  const auto index = edgestatus_.Get(pred.edgeid(), pred.path_id()).index();
  if (climbs_.size() <= index) {
    climbs_.resize(index + 1);
  }

  graph_tile_ptr tile;
  const auto* edge = reader.directededge(pred.edgeid(), tile);
  if (edge == nullptr) {
    return ExpansionRecommendation::prune_expansion;
  }
  const bool has_predecessor = pred.predecessor() != kInvalidLabel;
  climbs_[index] = has_predecessor ? climbs_[pred.predecessor()] : Climb{};
  climbs_[index].Add(EdgeMeanElevation(*tile, *edge), edge->length());
  settled_.push_back(index);

  if (interrupt_ && settled_.size() % kInterruptInterval == 0) {
    (*interrupt_)();
  }
  if (settled_.size() >= max_edges_) {
    return ExpansionRecommendation::stop_expansion;
  }
  return pred.path_distance() >= max_distance_ ? ExpansionRecommendation::prune_expansion
                                               : ExpansionRecommendation::continue_expansion;
}

void RoundTripExpansion::GetExpansionHints(uint32_t& bucket_count,
                                           uint32_t& edge_label_reservation) const {
  bucket_count = 20000;
  edge_label_reservation = kInitialEdgeLabelCountDijkstras;
}

void RoundTripExpansion::Clear() {
  settled_.clear();
  climbs_.clear();
  Dijkstras::Clear();
}

} // namespace thor
} // namespace valhalla
