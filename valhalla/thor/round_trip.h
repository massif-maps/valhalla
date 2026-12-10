#pragma once

#include <valhalla/baldr/graphreader.h>
#include <valhalla/midgard/pointll.h>
#include <valhalla/sif/costconstants.h>
#include <valhalla/sif/dynamiccost.h>
#include <valhalla/thor/dijkstras.h>
#include <valhalla/thor/pathinfo.h>

#include <cstdint>
#include <vector>

namespace valhalla {
namespace thor {

/**
 * A place where a loop could turn around, found by expanding from the start.
 */
struct Turnaround {
  uint32_t label;       // index of the edge label of the cheapest path to this place
  midgard::PointLL ll;  // where it is
  float distance;       // meters along that path
  float cost_per_meter; // how little the costing minds this road, lower is better
  float gain;           // elevation gained along that path in meters
  float loss;           // elevation lost along that path in meters
  float bearing;        // degrees clockwise from north, as seen from the start
  bool junction;        // more than one way on from here, as opposed to a dead end or a bend
};

/**
 * The mean elevation of an edge in meters, or baldr::kNoElevationData when the tiles have none
 */
float EdgeMeanElevation(const baldr::GraphTile& tile, const baldr::DirectedEdge& edge);

/**
 * The elevation gained and lost along a path, from the mean elevation of its edges in order. The
 * rise from one edge to the next is its change of mean elevation. A change that no road is steep
 * enough for, between the middles of two edges, is a glitch of the elevation data and is left out.
 * Ups and downs of a few meters are the noise of the data: a rise or a fall only counts once it is
 * as big as a deadband, then all of it from the peak or the valley it started at.
 */
struct Climb {
  float elevation = baldr::kNoElevationData; // the last elevation that was used
  float since = 0;                           // meters from the middle of the edge it was from
  float turn = 0;                            // the elevation of the last peak or valley
  int direction = 0;                         // 1 when going up from it, -1 down, 0 not yet known
  float gain = 0;
  float loss = 0;

  void Add(float mean_elevation, float length);
};

/**
 * How far a gain is from the one wanted, as a fraction of the wanted one. Targets under 200 m count
 * as 200 m, so that a small target does not make every loop a miss.
 */
float GainError(float gain, float wanted);

/**
 * Points every `step` meters along a shape.
 */
std::vector<midgard::PointLL> Resample(const std::vector<midgard::PointLL>& shape, float step);

/**
 * Counts the U-turns and the small loops or spurs of a shape. A U-turn is a point where the road 60 m
 * and 100 m before it is the same road as 60 m and 100 m after (within 12 m). A small loop is a
 * stretch of 100 to 2500 m that ends within 12 m of where it started, after being farther away than
 * that. `spans` gets where along the shape every one is, as meters from its start.
 */
uint32_t CountDefects(const std::vector<midgard::PointLL>& shape,
                      std::vector<std::pair<float, float>>& spans);

/**
 * Expands from the start of a round trip with the costing of the request up to a path distance and
 * keeps what is needed to pick places to turn around at and to recover the way there.
 */
class RoundTripExpansion : public Dijkstras {
public:
  /**
   * @param config  the thor section of the configuration. max_round_trip_expansion_edges is how
   *                many edges the expansion settles at most, beyond it loops are shorter than asked
   */
  explicit RoundTripExpansion(const boost::property_tree::ptree& config = {});

  /**
   * Sets the functor that throws when the expansion should be aborted
   */
  void set_interrupt(const std::function<void()>* interrupt) {
    interrupt_ = interrupt;
  }

  /**
   * Expands from the first location of the request
   *
   * @param api           the request, only the first location is used as the start
   * @param reader        provides access to graph primitives
   * @param costings      per mode costing objects
   * @param mode          the mode specifying which costing to use
   * @param min_distance  places closer than this (path meters) are not turnaround candidates
   * @param max_distance  the expansion stops here (path meters)
   * @return the candidates, cheapest path first is not guaranteed
   */
  std::vector<Turnaround> Expand(valhalla::Api& api,
                                 baldr::GraphReader& reader,
                                 const sif::mode_costing_t& costings,
                                 const sif::TravelMode mode,
                                 float min_distance,
                                 float max_distance);

  /**
   * The edges from the start to a turnaround
   *
   * @param label  the label of the turnaround
   */
  std::vector<PathInfo> Path(uint32_t label) const;

  /**
   * The last edge on the way to a turnaround and the node it ends at
   */
  baldr::GraphId EdgeId(uint32_t label) const {
    return bdedgelabels_[label].edgeid();
  }
  baldr::GraphId EndNode(uint32_t label) const {
    return bdedgelabels_[label].endnode();
  }

  virtual void Clear() override;

protected:
  virtual void ExpandingNode(baldr::GraphReader&,
                             baldr::graph_tile_ptr,
                             const baldr::NodeInfo*,
                             const sif::EdgeLabel&,
                             const sif::EdgeLabel*) override {
  }

  /**
   * Called for every edge that is settled: records its elevation and stops going further out
   * once the maximum distance is reached
   */
  virtual ExpansionRecommendation ShouldExpand(baldr::GraphReader& reader,
                                               const sif::EdgeLabel& pred,
                                               const ExpansionType route_type) override;

  virtual void GetExpansionHints(uint32_t& bucket_count,
                                 uint32_t& edge_label_reservation) const override;

  float max_distance_ = 0;
  uint32_t max_edges_;
  const std::function<void()>* interrupt_ = nullptr;
  // the label indices of the settled edges and, per label index, the elevation along the path to it
  std::vector<uint32_t> settled_;
  std::vector<Climb> climbs_; // of the path to each label
};

} // namespace thor
} // namespace valhalla
