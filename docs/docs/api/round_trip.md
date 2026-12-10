# Round trip service API reference (BETA)

The round trip service returns loops that start and end at a location. You give it a length and the costing to use, and it finds places to turn around at, then comes back by other roads than it went out on, so that the loop does not retrace itself. It can be asked to pass through other locations on the way and to aim for an elevation gain. This service could be subject to change in terms of API until we remove the BETA label.

A round trip request is a [route](route/api-reference.md) request with one location and a `round_trip` object, and the response is a route response: the best loop is `trip`, the others are `alternates`. Narrative instructions are off by default, as loops are mostly drawn and not read out; set `directions_type` to turn them on.

## Inputs of the round trip service

Costing, costing options, `units`, `directions_type`, `shape_format`, `id` and the other general options work as they do for [route](route/api-reference.md#inputs-of-a-route).

| Parameter | Description |
| :-------- | :---------- |
| `locations` (required) | The first location is where the loop starts and ends. Any other locations are places the loop has to pass through, in an order the service picks. |
| `costing` (required) | Any costing except `multimodal`, `transit` and `auto_pedestrian`. |
| `round_trip` (required) | The options below. |

Options of the `round_trip` object:

| Parameter | Description |
| :-------- | :---------- |
| `length` (required) | The wanted length of the loop in kilometers, whatever `units` is. |
| `length_tolerance` (optional) | How far the length may be from the wanted one, as a fraction. Default `0.1`. |
| `candidates` (optional) | The most loops to return. Default `3`. Fewer are returned when there are not that many different ones. |
| `seed` (optional) | Makes the choice reproducible: the same request on the same tiles with the same seed gives the same loops. Default `0`. |
| `elevation_gain` (optional) | `{"target": meters, "tolerance": fraction}`. Loops whose elevation gain is within the tolerance (default `0.3`) of the target come first. Needs tiles with elevation, otherwise it is ignored and a warning is returned. |
| `max_overlap` (optional) | The share of the loop that may be travelled more than once. Default `0.1`. |
| `heading` (optional) | A direction in degrees clockwise from north, `90` is east. The far point of every loop is within 45 degrees of it, seen from the start. When the roads reach no place in that direction, the direction is ignored. Ignored when there are locations to pass. |
| `avoid_defects` (optional) | `true` repairs a loop with a U-turn or a small loop by routing it again, and ranks the ones that still have one last. `false` leaves them: out and back along a trail, round a summit or in hairpins are normal for a walker. Default `true`. |
| `approach` (optional) | `true` when the first location is where the person starts and the second is where the loop is, a trailhead for example. The way there and the way home are walked once each and count in `length` and in the elevation gain: the loop is made for what is left. The locations after the second are places to pass. Default `false`. |

Not supported: `date_time`, `multimodal` costing, other output formats than `json` and `pbf`.

An example request is:

```json
{
  "locations": [{ "lat": 45.1885, "lon": 5.7245 }],
  "costing": "bicycle",
  "costing_options": { "bicycle": { "use_roads": 0.4 } },
  "round_trip": {
    "length": 40,
    "candidates": 6,
    "seed": 1,
    "elevation_gain": { "target": 600, "tolerance": 0.3 }
  }
}
```

With more locations, the loop passes through all of them:

```json
{
  "locations": [
    { "lat": 45.1885, "lon": 5.7245 },
    { "lat": 45.2331, "lon": 5.8012 }
  ],
  "costing": "bicycle",
  "round_trip": { "length": 40 }
}
```

## Outputs of the round trip service

The response is the one of the [route service](route/api-reference.md#outputs-of-a-route), with one `legs` entry for every stretch of the loop (start to turnaround, turnaround to start, or start to each location to pass in turn). The best loop is `trip`, the others are in `alternates`. Every loop has an extra `round_trip` object:

| Item | Description |
| :--- | :---------- |
| `length_error` | The length of the loop against the wanted one, as a fraction. `-0.05` is 5% too short. |
| `overlap` | The share of the loop that is on roads it uses more than once, every use counted. A loop that goes out and comes back the same way is `1`. |
| `elevation_gain`, `elevation_loss` | In meters, from the change of mean elevation from one edge to the next along the loop. A change that no road is steep enough for (35% between the middles of two edges, plus 6 m) is taken for a glitch of the elevation data and left out. Ups and downs under 5 m are taken for noise: a rise or fall counts once it is 5 m, then all of it from the peak or valley it started at. Good for comparing loops, not exact. |
| `crossings` | How many intersections the loop reaches by more than one road, apart from where it starts. |
| `turnaround` | `lat` and `lon` of the far point the loop was built around. Left out when the locations to pass were far enough apart that none was needed. |

When the best loop is outside the wanted length or overlap, or none of the loops is within the wanted elevation gain, `warnings` says so. A place to pass that lies on a climb can make 406 unavoidable, 407 then says how much climb the places need:

| Code | Text |
| :--- | :--- |
| 403 | No round trip within the requested length tolerance, returning the closest ones |
| 404 | No elevation data found, ignoring "elevation_gain" |
| 405 | No round trip within the maximum overlap, returning the least overlapping ones |
| 406 | No round trip within the requested elevation gain tolerance, returning the closest ones |
| 407 | The places to pass need at least this much elevation gain: *N* m. Comes with 406, when a loop that only goes through the places to pass already climbs more than the target and its tolerance. |

A loop that starts on a dead end road has to use that road twice; it is allowed and counted in `overlap`.

## Errors

| Code | Text |
| :--- | :--- |
| 116 | Insufficiently specified required parameter 'round_trip.length' |
| 120 | Insufficient number of locations provided |
| 140 | Action does not support multimodal costing |
| 145 | Action does not support date_time |
| 166 | Exceeded max distance |
| 169 | Exceeded max round_trip candidates |
| 447 | No round trip could be found for input |

## How it works

1. The service expands from the start with the costing of the request up to about half the wanted length and remembers, for every place reached, how far it is, how much the costing likes the roads on the way and how much elevation they gain.
2. Places around half the length away are picked, the best one in every bearing sector, so that the loops differ.
3. Turnaround places are junctions when there are any. For each one the way back is routed with the roads of the way out excluded, apart from the first stretch of it, which may be the only way out of the start. If there is no other way, more of both ends is shared, and then all of it.
4. Loops whose length is off are rebuilt from the same expansion with a place nearer or farther away.
5. With more locations, the loop is routed through them in the order around them, both ways round, with every stretch avoiding the earlier ones, and when the loop is too short, places to turn around at are added, one for each direction, and moved nearer or farther (up to twice) when the loop through them is still the wrong length. When the loop through the locations is already long enough, or too long, there is nothing to add: the other loops are the same one routed again with a different part of the way left out (15 to 35% of its length, never the first and last 500 m of a stretch).
6. The shape of every loop is checked for U-turns (a point where the road 60 m and 100 m before is the same road as 60 m and 100 m after) and small loops or spurs (a stretch of 100 to 2500 m that ends within 12 m of where it started). When there are fewer loops without one than candidates asked for, loops with one are routed again without the road it is on, up to twice each, and kept if that is better and not worse in anything else.
7. Loops are ranked: those that miss the length come after all others, then those that miss the overlap or the gain, or that have a U-turn or a small loop, come after those that do not; then by how far off they are and how much the costing likes their roads.

## Limits

`service_limits.round_trip` in the configuration: `max_distance` (longest loop in meters, also the longest distance between locations), `max_locations` and `max_candidates`. `thor.max_round_trip_expansion_edges` (default 2000000) is how many edges the expansion settles at most; beyond it the places to turn around at are nearer than the length needs, so the loops come out shorter than asked for, or no loop is found. Like the other actions, a request can be interrupted while it is worked on.
