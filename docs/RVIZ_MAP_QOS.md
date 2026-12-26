# RViz map delivery for late subscribers

## Observed issue
RViz reported `No map received`. Endpoint inspection showed a reliable,
transient-local `/map` publisher and a reliable, volatile RViz subscription.
A separate transient-local subscription received a 620 x 420 occupancy grid
at approximately 0.05 m/cell.

These QoS profiles can communicate, but the volatile subscription does not
request the historical map published before it joined.

## Change
The Global Map display explicitly requests reliable, transient-local
delivery with Keep Last history and depth 1.

## Verification scope
Existing configuration tests are run during preparation.
Visual verification with a newly opened RViz instance remains pending.
This change does not establish navigation readiness or fix unrelated
startup or transform issues.
