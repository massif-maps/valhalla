#include "baldr/rapidjson_utils.h"
#include "exceptions.h"
#include "gurka.h"
#include "midgard/pointll.h"
#include "test.h"
#include "thor/round_trip.h"
#include "tyr/actor.h"

#include <gtest/gtest.h>

#include <tuple>

using namespace valhalla;

namespace {

double length_km(const valhalla::Api& api, int route) {
  double length = 0;
  for (const auto& leg : api.directions().routes(route).legs()) {
    length += leg.summary().length();
  }
  return length;
}

// the loop starts and ends at the first location
void expect_closed(const valhalla::Api& api, int route) {
  const auto& legs = api.trip().routes(route).legs();
  ASSERT_GE(legs.size(), 2);
  const auto& start = legs.begin()->location(0).ll();
  const auto& end = legs.rbegin()->location(legs.rbegin()->location_size() - 1).ll();
  EXPECT_NEAR(start.lat(), end.lat(), 1e-6);
  EXPECT_NEAR(start.lng(), end.lng(), 1e-6);
}

std::unordered_map<std::string, std::string> request(const std::string& length,
                                                     const std::string& candidates = "1") {
  return {{"/round_trip/length", length}, {"/round_trip/candidates", candidates}};
}

const std::string ring_map = R"(
    A--B--C
    |     |
    |     |
    F--E--D
  )";

} // namespace

TEST(RoundTrip, RingRoad) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto api = gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", request("1.8"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  EXPECT_NEAR(length_km(api, 0), 1.8, 0.18);
  const auto& stats = api.trip().routes(0).round_trip();
  EXPECT_NEAR(stats.length_error(), 0, 0.1);
  EXPECT_LT(stats.overlap(), 0.01);
  EXPECT_EQ(stats.crossings(), 0);
  EXPECT_EQ(api.info().warnings_size(), 0);
}

TEST(RoundTrip, SharedAccessRoad) {
  // the only way out of S is the stem, so it has to be used twice
  const std::string ascii_map = R"(
    S--A--B
       |  |
       |  |
       D--C
  )";
  const gurka::ways ways = {
      {"SA", {{"highway", "residential"}}},
      {"ABCDA", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_stem");

  auto api = gurka::do_action(Options::round_trip, map, {"S"}, "bicycle", request("1.8"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  // the stem (2 x 300 m) is travelled twice, the ring only once
  EXPECT_NEAR(api.trip().routes(0).round_trip().overlap(), 1. / 3, 0.05);
  EXPECT_NEAR(length_km(api, 0), 1.8, 0.2);
}

TEST(RoundTrip, DoesNotComeBackTheWayItWent) {
  const std::string ascii_map = R"(
    S--A--B--C--D
    |  |  |  |  |
    T--E--F--G--H
  )";
  const gurka::ways ways = {
      {"SABCD", {{"highway", "residential"}}}, {"TEFGH", {{"highway", "residential"}}},
      {"ST", {{"highway", "residential"}}},    {"AE", {{"highway", "residential"}}},
      {"BF", {{"highway", "residential"}}},    {"CG", {{"highway", "residential"}}},
      {"DH", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ladder");

  auto api = gurka::do_action(Options::round_trip, map, {"S"}, "bicycle", request("2.6"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  // going back along the road it went out on would give an overlap of about 0.5
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.15);
}

TEST(RoundTrip, PassesThroughLocations) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto api = gurka::do_action(Options::round_trip, map, {"A", "D"}, "bicycle", request("1.8"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  // the legs end at D, one way out and the other way back
  bool passes = false;
  for (const auto& leg : api.trip().routes(0).legs()) {
    for (const auto& location : leg.location()) {
      passes = passes || (std::abs(location.ll().lat() - map.nodes.at("D").lat()) < 1e-5 &&
                          std::abs(location.ll().lng() - map.nodes.at("D").lng()) < 1e-5);
    }
  }
  EXPECT_TRUE(passes);
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.01);
  // D is far enough away, no place to turn around at was needed
  EXPECT_FALSE(api.trip().routes(0).round_trip().has_turnaround());
}

TEST(RoundTrip, SeveralCandidatesDiffer) {
  const std::string ascii_map = R"(
    A-B-C-D
    | | | |
    E-F-G-H
    | | | |
    I-J-K-L
  )";
  const gurka::ways ways = {
      {"ABCD", {{"highway", "residential"}}}, {"EFGH", {{"highway", "residential"}}},
      {"IJKL", {{"highway", "residential"}}}, {"AEI", {{"highway", "residential"}}},
      {"BFJ", {{"highway", "residential"}}},  {"CGK", {{"highway", "residential"}}},
      {"DHL", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_grid");

  auto api = gurka::do_action(Options::round_trip, map, {"F"}, "bicycle", request("1.6", "3"));

  ASSERT_GE(api.trip().routes_size(), 2);
  for (int route = 0; route < api.trip().routes_size(); ++route) {
    expect_closed(api, route);
  }
  EXPECT_NE(api.directions().routes(0).legs(0).shape(), api.directions().routes(1).legs(0).shape());
}

TEST(RoundTrip, GoesTowardsTheHeading) {
  const std::string ascii_map = R"(
    A--B--C--D--E
    |  |  |  |  |
    F--G--H--I--J
    |  |  |  |  |
    K--L--M--N--O
  )";
  const gurka::ways ways = {
      {"ABCDE", {{"highway", "residential"}}}, {"FGHIJ", {{"highway", "residential"}}},
      {"KLMNO", {{"highway", "residential"}}}, {"AFK", {{"highway", "residential"}}},
      {"BGL", {{"highway", "residential"}}},   {"CHM", {{"highway", "residential"}}},
      {"DIN", {{"highway", "residential"}}},   {"EJO", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 200);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_heading");

  // the far point of every loop is on the side that was asked for
  for (const auto& [heading, from, to] : {std::tuple{"90", 45.f, 135.f}, {"270", 225.f, 315.f}}) {
    auto options = request("1.6", "3");
    options["/round_trip/heading"] = heading;
    auto api = gurka::do_action(Options::round_trip, map, {"H"}, "bicycle", options);
    ASSERT_GE(api.trip().routes_size(), 1) << heading;
    for (const auto& route : api.trip().routes()) {
      const auto& turnaround = route.round_trip().turnaround();
      const auto bearing = layout.at("H").Heading({turnaround.lng(), turnaround.lat()});
      EXPECT_GT(bearing, from) << heading;
      EXPECT_LT(bearing, to) << heading;
    }
  }
}

TEST(RoundTrip, WorksWithEveryCosting) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  for (const auto* costing :
       {"auto", "bicycle", "bus", "motor_scooter", "motorcycle", "pedestrian", "taxi", "truck"}) {
    auto api = gurka::do_action(Options::round_trip, map, {"A"}, costing, request("1.8"));
    ASSERT_GE(api.trip().routes_size(), 1) << costing;
    expect_closed(api, 0);
    EXPECT_NEAR(length_km(api, 0), 1.8, 0.18) << costing;
  }
}

TEST(RoundTrip, PedestrianUsesTheTrailsItIsAllowedOn) {
  // the way round is a T2 mountain trail, which a pedestrian only takes up to that difficulty
  const gurka::ways ways = {
      {"ABC", {{"highway", "residential"}}},
      {"CDEFA", {{"highway", "path"}, {"sac_scale", "mountain_hiking"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_trail");

  auto allowed = request("1.8");
  allowed["/costing_options/pedestrian/max_hiking_difficulty"] = "2";
  auto api = gurka::do_action(Options::round_trip, map, {"A"}, "pedestrian", allowed);
  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.01);

  // by default only T1 hiking is allowed: the trail is out of reach, the road is gone along and back
  auto blocked = gurka::do_action(Options::round_trip, map, {"A"}, "pedestrian", request("1.8"));
  ASSERT_GE(blocked.trip().routes_size(), 1);
  EXPECT_GT(blocked.trip().routes(0).round_trip().overlap(), 0.9);
}

TEST(RoundTrip, PedestrianCanPreferTrails) {
  // the pavement is shorter, the dirt path is longer
  const std::string ascii_map = R"(
    A-----C
     \   /
      \ /
       D
  )";
  const gurka::ways ways = {
      {"AC", {{"highway", "footway"}, {"surface", "asphalt"}}},
      {"ADC", {{"highway", "path"}, {"surface", "dirt"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_prefer_trails");

  auto pavement = gurka::do_action(Options::route, map, {"A", "C"}, "pedestrian");
  gurka::assert::raw::expect_path(pavement, {"AC"});

  auto trail = gurka::do_action(Options::route, map, {"A", "C"}, "pedestrian",
                                {{"/costing_options/pedestrian/unpaved_preference", "1"}});
  gurka::assert::raw::expect_path(trail, {"ADC"});
}

TEST(RoundTrip, OffersOtherLoopsThroughAFarPlace) {
  // O is so far that the loop through it is longer than wanted: the other loops are the same one
  // with a part of the way left out
  const std::string ascii_map = R"(
    A--B--C--D--E
    |  |  |  |  |
    F--G--H--I--J
    |  |  |  |  |
    K--L--M--N--O
  )";
  const gurka::ways ways = {
      {"ABCDE", {{"highway", "residential"}}}, {"FGHIJ", {{"highway", "residential"}}},
      {"KLMNO", {{"highway", "residential"}}}, {"AFK", {{"highway", "residential"}}},
      {"BGL", {{"highway", "residential"}}},   {"CHM", {{"highway", "residential"}}},
      {"DIN", {{"highway", "residential"}}},   {"EJO", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 200);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_far");

  auto api = gurka::do_action(Options::round_trip, map, {"A", "O"}, "bicycle", request("2", "3"));

  ASSERT_GE(api.trip().routes_size(), 2);
  for (int route = 0; route < api.trip().routes_size(); ++route) {
    expect_closed(api, route);
  }
  EXPECT_NE(api.directions().routes(0).legs(0).shape(), api.directions().routes(1).legs(0).shape());
}

TEST(RoundTrip, WalksToTheLoopAndBack) {
  // X is where the person is, the grid is where the loop is, and the way there counts in the length
  const std::string ascii_map = R"(
    X-----A-B-C-D
          | | | |
          E-F-G-H
          | | | |
          I-J-K-L
  )";
  const gurka::ways ways = {
      {"XA", {{"highway", "residential"}}},   {"ABCD", {{"highway", "residential"}}},
      {"EFGH", {{"highway", "residential"}}}, {"IJKL", {{"highway", "residential"}}},
      {"AEI", {{"highway", "residential"}}},  {"BFJ", {{"highway", "residential"}}},
      {"CGK", {{"highway", "residential"}}},  {"DHL", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_approach");

  auto options = request("2.8");
  options["/round_trip/approach"] = "1";
  auto api = gurka::do_action(Options::round_trip, map, {"X", "F"}, "bicycle", options);

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  const auto& legs = api.trip().routes(0).legs();
  // the way there, the loop (two legs) and the way home
  ASSERT_EQ(legs.size(), 4);
  EXPECT_NEAR(legs.begin()->location(0).ll().lat(), map.nodes.at("X").lat(), 1e-5);
  EXPECT_NEAR(legs.begin()->location(0).ll().lng(), map.nodes.at("X").lng(), 1e-5);
  EXPECT_NEAR(length_km(api, 0), 2.8, 0.28);
  EXPECT_NEAR(api.trip().routes(0).round_trip().length_error(), 0, 0.1);

  // an approach needs a second location
  EXPECT_THROW(gurka::do_action(Options::round_trip, map, {"X"}, "bicycle", options),
               valhalla_exception_t);
}

TEST(RoundTrip, GravelBikePrefersTheTrackToTheSingletrack) {
  // the path is shorter, the track goes round
  const std::string ascii_map = R"(
    A-----C
     \   /
      \ /
       B
  )";
  const gurka::ways ways = {
      {"AC", {{"highway", "path"}, {"surface", "grass"}, {"bicycle", "yes"}}},
      {"ABC", {{"highway", "track"}, {"surface", "gravel"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_singletrack");

  auto gravel = gurka::do_action(Options::route, map, {"A", "C"}, "bicycle",
                                 {{"/costing_options/bicycle/bicycle_type", "Cross"},
                                  {"/costing_options/bicycle/unpaved_preference", "1"}});
  gurka::assert::raw::expect_path(gravel, {"ABC"});

  auto mountain = gurka::do_action(Options::route, map, {"A", "C"}, "bicycle",
                                   {{"/costing_options/bicycle/bicycle_type", "Mountain"},
                                    {"/costing_options/bicycle/unpaved_preference", "1"}});
  gurka::assert::raw::expect_path(mountain, {"AC"});
}

TEST(RoundTrip, SameSeedSameLoops) {
  const std::string ascii_map = R"(
    A-B-C-D
    | | | |
    E-F-G-H
    | | | |
    I-J-K-L
  )";
  const gurka::ways ways = {
      {"ABCD", {{"highway", "residential"}}}, {"EFGH", {{"highway", "residential"}}},
      {"IJKL", {{"highway", "residential"}}}, {"AEI", {{"highway", "residential"}}},
      {"BFJ", {{"highway", "residential"}}},  {"CGK", {{"highway", "residential"}}},
      {"DHL", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_grid");

  auto options = request("1.6", "3");
  options["/round_trip/seed"] = "7";
  std::string first, second;
  gurka::do_action(Options::round_trip, map, {"F"}, "bicycle", options, {}, &first);
  gurka::do_action(Options::round_trip, map, {"F"}, "bicycle", options, {}, &second);
  EXPECT_EQ(first, second);
}

TEST(RoundTrip, DeadEndStillGivesAnOutAndBack) {
  const std::string ascii_map = R"(A--B--C--D)";
  const gurka::ways ways = {{"ABCD", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_tree");

  auto api = gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", request("0.6"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  EXPECT_NEAR(api.trip().routes(0).round_trip().overlap(), 1.0, 0.01);
  bool warned = false;
  for (const auto& warning : api.info().warnings()) {
    warned = warned || warning.code() == 405;
  }
  EXPECT_TRUE(warned);
}

TEST(RoundTrip, LengthIsRequired) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  try {
    gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", {});
    FAIL() << "expected an error";
  } catch (const valhalla_exception_t& e) { EXPECT_EQ(e.code, 116); }
}

TEST(RoundTrip, DateTimeIsNotSupported) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto options = request("1.8");
  options["/date_time/type"] = "1";
  options["/date_time/value"] = "2025-01-01T08:00";
  try {
    gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", options);
    FAIL() << "expected an error";
  } catch (const valhalla_exception_t& e) { EXPECT_EQ(e.code, 145); }
}

TEST(RoundTrip, PassesSeveralLocations) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto api = gurka::do_action(Options::round_trip, map, {"A", "C", "E"}, "bicycle", request("1.8"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  for (const auto* name : {"C", "E"}) {
    bool passes = false;
    for (const auto& leg : api.trip().routes(0).legs()) {
      for (const auto& location : leg.location()) {
        passes = passes || (std::abs(location.ll().lat() - map.nodes.at(name).lat()) < 1e-5 &&
                            std::abs(location.ll().lng() - map.nodes.at(name).lng()) < 1e-5);
      }
    }
    EXPECT_TRUE(passes) << name;
  }
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.01);
}

TEST(RoundTrip, TurnsAroundWhenThePlacesToPassAreNotFarEnough) {
  const std::string ascii_map = R"(
    A-B-C-D-E-F
    | | | | | |
    G-H-I-J-K-L
    | | | | | |
    M-N-O-P-Q-R
  )";
  gurka::ways ways;
  for (const auto* row : {"ABCDEF", "GHIJKL", "MNOPQR"}) {
    ways[row] = {{"highway", "residential"}};
  }
  for (const auto* column : {"AGM", "BHN", "CIO", "DJP", "EKQ", "FLR"}) {
    ways[column] = {{"highway", "residential"}};
  }
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_big_grid");

  // going to H and back is about 0.8 km, the rest has to come from somewhere else
  auto api = gurka::do_action(Options::round_trip, map, {"G", "H"}, "bicycle", request("2.4"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  EXPECT_GT(length_km(api, 0), 1.9);
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.2);
}

TEST(RoundTrip, JsonHasTheLoopStats) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  std::string json;
  gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", request("1.8"), {}, &json);

  rapidjson::Document response;
  response.Parse(json.c_str());
  ASSERT_FALSE(response.HasParseError());
  const auto& stats = response["trip"]["round_trip"];
  for (const auto* key :
       {"length_error", "overlap", "elevation_gain", "elevation_loss", "crossings"}) {
    EXPECT_TRUE(stats.HasMember(key)) << key;
  }
  EXPECT_TRUE(stats["turnaround"].HasMember("lat"));
  EXPECT_TRUE(stats["turnaround"].HasMember("lon"));
  EXPECT_EQ(response["trip"]["legs"].Size(), 2);
}

TEST(RoundTrip, Limits) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  // the test config allows 150 km and 10 candidates
  using options_t = std::unordered_map<std::string, std::string>;
  for (const auto& [options, code] : std::vector<std::pair<options_t, int>>{
           {request("200"), 166},
           {request("1.8", "11"), 169},
       }) {
    try {
      gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", options);
      FAIL() << "expected an error";
    } catch (const valhalla_exception_t& e) { EXPECT_EQ(e.code, code); }
  }
}

TEST(RoundTrip, LeavesAStopTheWayItArrived) {
  // V is in the middle of the road from A to B. Going back to A and down to G is much shorter than
  // going on, but that would be a U-turn at V.
  const std::string ascii_map = R"(
    S--A--V--B
    |  |     |
    F--G--H--C
  )";
  const gurka::ways ways = {
      {"SA", {{"highway", "residential"}}}, {"AVB", {{"highway", "residential"}}},
      {"BC", {{"highway", "residential"}}}, {"CHGF", {{"highway", "residential"}}},
      {"AG", {{"highway", "residential"}}}, {"FS", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_stop");

  auto api = gurka::do_action(Options::round_trip, map, {"S", "V"}, "bicycle", request("2.2"));

  ASSERT_GE(api.trip().routes_size(), 1);
  expect_closed(api, 0);
  EXPECT_LT(api.trip().routes(0).round_trip().overlap(), 0.05);
  EXPECT_NEAR(length_km(api, 0), 2.2, 0.2);
}

namespace {

// a shape from points given in meters east and north of a place near Grenoble
std::vector<midgard::PointLL> shape_of(const std::vector<std::pair<double, double>>& meters) {
  const double lat = 45.19;
  std::vector<midgard::PointLL> shape;
  for (const auto& [east, north] : meters) {
    shape.emplace_back(5.72 + east / (111319.49 * std::cos(lat * M_PI / 180)),
                       lat + north / 111319.49);
  }
  return shape;
}

} // namespace

TEST(RoundTripDefects, StraightRoadHasNone) {
  std::vector<std::pair<float, float>> spans;
  EXPECT_EQ(thor::CountDefects(shape_of({{0, 0}, {1000, 0}}), spans), 0);
  EXPECT_TRUE(spans.empty());
}

TEST(RoundTripDefects, GoingBackTheSameRoadIsAUturn) {
  std::vector<std::pair<float, float>> spans;
  EXPECT_EQ(thor::CountDefects(shape_of({{0, 0}, {500, 0}, {0, 0}}), spans), 1);
  ASSERT_EQ(spans.size(), 1);
  EXPECT_LT(spans.front().first, 500);
  EXPECT_GT(spans.front().second, 500);
}

TEST(RoundTripDefects, ComingBackToAJunctionAfterABlockIsASmallLoop) {
  // along the road, once round a block of 60 m and on
  std::vector<std::pair<float, float>> spans;
  auto shape = shape_of({{0, 0}, {300, 0}, {360, 0}, {360, 60}, {300, 60}, {300, 0}, {700, 0}});
  EXPECT_EQ(thor::CountDefects(shape, spans), 1);
  ASSERT_EQ(spans.size(), 1);
  EXPECT_NEAR(spans.front().first, 300, 40);
  EXPECT_NEAR(spans.front().second, 540, 40);
}

TEST(RoundTripDefects, ALongLoopIsNotASmallLoop) {
  std::vector<std::pair<float, float>> spans;
  auto shape = shape_of({{0, 0}, {750, 0}, {750, 750}, {0, 750}, {0, 0}});
  EXPECT_EQ(thor::CountDefects(shape, spans), 0);
}

TEST(RoundTripClimb, CountsTheChangeBetweenEdges) {
  thor::Climb climb;
  climb.Add(100, 100);
  climb.Add(110, 100);
  climb.Add(105, 100);
  EXPECT_NEAR(climb.gain, 10, 1e-3);
  EXPECT_NEAR(climb.loss, 5, 1e-3);
}

TEST(RoundTripClimb, LeavesOutWhatNoRoadIsSteepEnoughFor) {
  // 1900 m up over the 100 m between the middles of two edges is a glitch of the data
  thor::Climb climb;
  climb.Add(100, 100);
  climb.Add(2000, 100);
  climb.Add(112, 100);
  EXPECT_NEAR(climb.gain, 12, 1e-3);
  EXPECT_EQ(climb.loss, 0);
}

TEST(RoundTripClimb, IgnoresTheNoiseOfTheData) {
  // wiggles of a few meters are not a climb, the rise after them counts from where it started
  thor::Climb wiggles;
  for (const float elevation : {100.f, 103.f, 100.f, 104.f, 101.f, 110.f}) {
    wiggles.Add(elevation, 100);
  }
  EXPECT_NEAR(wiggles.gain, 10, 1e-3);
  EXPECT_EQ(wiggles.loss, 0);

  // a ridge: up 20, down 10, up 20
  thor::Climb ridge;
  for (const float elevation : {100.f, 120.f, 110.f, 130.f}) {
    ridge.Add(elevation, 100);
  }
  EXPECT_NEAR(ridge.gain, 40, 1e-3);
  EXPECT_NEAR(ridge.loss, 10, 1e-3);
}

TEST(RoundTripClimb, StepsOverEdgesWithoutElevation) {
  thor::Climb climb;
  climb.Add(100, 100);
  climb.Add(baldr::kNoElevationData, 100);
  climb.Add(120, 100);
  EXPECT_NEAR(climb.gain, 20, 1e-3);
}

TEST(RoundTripClimb, GainErrorIsAFractionOfTheWantedGain) {
  EXPECT_NEAR(thor::GainError(900, 600), 0.5, 1e-6);
  EXPECT_NEAR(thor::GainError(300, 600), 0.5, 1e-6);
  EXPECT_NEAR(thor::GainError(600, 600), 0, 1e-6);
  // a small wanted gain is counted as 200 m
  EXPECT_NEAR(thor::GainError(150, 50), 0.5, 1e-6);
}

TEST(RoundTrip, NoElevationWarnsOnlyThatTheGainIsIgnored) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto options = request("1.8");
  options["/round_trip/elevation_gain/target"] = "600";
  auto api = gurka::do_action(Options::round_trip, map, {"A"}, "bicycle", options);

  ASSERT_EQ(api.info().warnings_size(), 1);
  EXPECT_EQ(api.info().warnings(0).code(), 404);
}

TEST(RoundTrip, RoutesAgainAroundASmallLoop) {
  // Back from R, the way to S is to turn left at T, which is not allowed. The shortest way is
  // round the block T W H G and that is a small loop, the way round the outside has none.
  const std::string ascii_map = R"(
    Y--M--------Z
    |           |
    |  H--G     |
    |  |  |     |
    |  W--T--R--Q
    |     |  |
    |     |  |
    V-----S--B
  )";
  const gurka::ways ways = {
      {"YM", {{"highway", "residential"}}},
      {"MZ", {{"highway", "residential"}}},
      {"ZQ", {{"highway", "residential"}}},
      {"QR", {{"highway", "residential"}}},
      {"RT", {{"highway", "residential"}}},
      {"TWHGT", {{"highway", "residential"}}},
      {"TS", {{"highway", "residential"}, {"oneway", "yes"}}},
      {"RB", {{"highway", "residential"}}},
      {"VSB", {{"highway", "residential"}}},
      {"YV", {{"highway", "residential"}}},
  };
  const gurka::relations relations = {{{
                                           {gurka::way_member, "RT", "from"},
                                           {gurka::way_member, "TS", "to"},
                                           {gurka::node_member, "T", "via"},
                                       },
                                       {
                                           {"type", "restriction"},
                                           {"restriction", "no_left_turn"},
                                       }}};
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 150);
  auto map = gurka::buildtiles(layout, ways, {}, relations, "test/data/gurka_round_trip_block");

  auto api = gurka::do_action(Options::round_trip, map, {"S", "R"}, "bicycle", request("7"));

  ASSERT_GE(api.trip().routes_size(), 1);
  std::vector<midgard::PointLL> shape;
  for (const auto& leg : api.directions().routes(0).legs()) {
    const auto points = midgard::decode<std::vector<midgard::PointLL>>(leg.shape());
    shape.insert(shape.end(), shape.empty() ? points.begin() : points.begin() + 1, points.end());
  }
  std::vector<std::pair<float, float>> spans;
  EXPECT_EQ(thor::CountDefects(shape, spans), 0);
  // round the outside, not round the block
  EXPECT_GT(length_km(api, 0), 5.0);

  // asked not to, nothing is repaired: for a walker the block is as good as any way
  auto options = request("7");
  options["/round_trip/avoid_defects"] = "0";
  auto kept = gurka::do_action(Options::round_trip, map, {"S", "R"}, "bicycle", options);
  ASSERT_GE(kept.trip().routes_size(), 1);
  std::vector<midgard::PointLL> kept_shape;
  for (const auto& leg : kept.directions().routes(0).legs()) {
    const auto points = midgard::decode<std::vector<midgard::PointLL>>(leg.shape());
    kept_shape.insert(kept_shape.end(), kept_shape.empty() ? points.begin() : points.begin() + 1,
                      points.end());
  }
  EXPECT_GT(thor::CountDefects(kept_shape, spans), 0);
}

TEST(RoundTrip, CanBeInterrupted) {
  const gurka::ways ways = {{"ABCDEFA", {{"highway", "residential"}}}};
  const auto layout = gurka::detail::map_to_coordinates(ring_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ring");

  auto reader = test::make_clean_graphreader(map.config.get_child("mjolnir"));
  tyr::actor_t actor(map.config, *reader, true);
  // the graph reader asks a couple of times while the tiles are read, the rest is the request being
  // worked on: it has to ask often enough to be stopped
  int calls = 0;
  const std::function<void()> interrupt = [&calls] {
    if (++calls == 4) {
      throw std::runtime_error("interrupted");
    }
  };
  const auto start = map.nodes.at("A");
  const auto json = std::string(R"({"locations":[{"lat":)") + std::to_string(start.lat()) +
                    R"(,"lon":)" + std::to_string(start.lng()) +
                    R"(}],"costing":"bicycle","round_trip":{"length":1.8}})";
  EXPECT_THROW(actor.round_trip(json, &interrupt), std::runtime_error);
}

TEST(RoundTrip, StopsExpandingAtTheEdgeLimit) {
  const std::string ascii_map = R"(
    S--A--B--C--D
    |  |  |  |  |
    T--E--F--G--H
  )";
  const gurka::ways ways = {
      {"SABCD", {{"highway", "residential"}}}, {"TEFGH", {{"highway", "residential"}}},
      {"ST", {{"highway", "residential"}}},    {"AE", {{"highway", "residential"}}},
      {"BF", {{"highway", "residential"}}},    {"CG", {{"highway", "residential"}}},
      {"DH", {{"highway", "residential"}}},
  };
  const auto layout = gurka::detail::map_to_coordinates(ascii_map, 100);
  auto map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_round_trip_ladder");

  // 1.3 km out is 5 or more edges away
  map.config.put("thor.max_round_trip_expansion_edges", 3);
  try {
    gurka::do_action(Options::round_trip, map, {"S"}, "bicycle", request("2.6"));
    FAIL() << "expected an error";
  } catch (const valhalla_exception_t& e) { EXPECT_EQ(e.code, 447); }

  map.config.put("thor.max_round_trip_expansion_edges", 1000);
  EXPECT_NO_THROW(gurka::do_action(Options::round_trip, map, {"S"}, "bicycle", request("2.6")));
}
