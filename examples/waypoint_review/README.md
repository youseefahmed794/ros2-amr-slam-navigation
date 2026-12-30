# How much time is left after inference?

This standalone Python exercise reviews a hypothetical visual planner's
structured output. The input is hand-written JSON. The program returns a
reason code only. It imports no ROS components, receives no camera data
and cannot send a command. It is outside the installed navigation package.

## Reproduce

From the repository root, using only Python 3.10 or newer:

    python3 -m unittest discover -s examples/waypoint_review -p test_review.py -v

A compact example payload in the map frame follows.

```json
{"observation_id":"scene-01","frame":"map","points":[{"x_m":0.25,"y_m":0,"yaw_rad":0,"at_ms":1400}]}
```

The observation ID ties the output to a **separate** scene record. Capture
time and decision time come from that record on the same synthetic clock.
A stationary point begins at the origin facing east. The first point is
due 400 ms after capture. At 1 m/s, 0.25 m needs at least 250 ms. A naive
check using the whole 400 ms would miss the effect of inference latency.

| Processing delay | Remaining budget | Result in the fixture |
|---|---|---|
| 150 ms | 250 ms | review_only |
| 151 ms | 249 ms | translation_limit |
| 251 ms | 149 ms | stale_observation |

The test sweeps all integer delays from 0 to 300 ms. It checks a
constructed boundary, with no model or hardware timing measurement.

## Assumptions

The example allows up to eight points inside a 4 m square with a
3 s horizon from capture, maximum observation age 250 ms, average segment
speed 1 m/s and average shortest-arc turn rate 1.5 rad/s. These are example
limits. The example checks each straight segment against static discs with
clearance already included, so it can reject crossings between clear endpoints.

`review_only` means the example checks passed and further evaluation is
needed. Every other label means abstain. This is a necessary-condition
filter with a fixed initial pose. It cannot establish feasibility, predict
moving objects, verify sensor registration, model acceleration or wheel
constraints, enforce nonholonomic motion, or certify safety. It has no
connection to the live waypoint sender. Do not use these labels as motor
commands or evidence of model quality.
