# Four-metre square: offline plan and flight gate (2026-09-25)

## Requested route

The operator allowed increasing the requested square from 2 m to 3.5–4 m.
The plan uses **4 m** sides, the current local takeoff coordinate as its
origin at execution time, and the previously requested **1 m** nominal
height. Its five relative points are `(0,0)`, `(4,0)`, `(4,4)`, `(0,4)`, and
`(0,0)`, then land. The execution-time origin must be sampled again; an old
GNSS-derived coordinate must not be reused as a fixed flight origin.

`src/fcu_core_v2/scripts/pi_square_plan.py` generates the geometry and an
offline tracker that requires a two-second corner dwell. Six local unit
tests pass. This module itself does not send flight commands.

The new opt-in `fcu_pi_uart_square.launch` profile adds a dedicated,
bounded target subscriber to the Pi UART bridge. The one-shot
`pi_square_flight.py --execute` runner requires fresh FC position, GNSS, and
battery telemetry, a stable ground origin, observed climb, and completion of
each waypoint; it requests landing on route completion or abort. The bridge
rejects stale/out-of-bounds targets and requests landing if the target stream
stops for 1.5 seconds. The bridge holds the takeoff yaw and converts ROS map
Y to the FC's opposite-sign Y. Default deployment remains telemetry-only.

The Pi ARM64 image built successfully. A pseudo-terminal test without a
physical FC passed the takeoff gate, target-frame/sign/yaw assertions, bounds
rejection, and stream-loss land watchdog. The earlier arm/takeoff/land test
also passed. **These are software tests, not evidence of stable real flight.**

## Current no-go conditions

- The operator confirmed the flight area and buffer are clear and a pilot can
  immediately take over.
- The operator earlier measured **7.12 V** independently on a 2S battery and
  initially identified **6.8 V** as the minimum. Later the operator described
  the battery only as "LI" and suggested a lower, imprecise 5.x V cutoff;
  exact chemistry/model and safe loaded cutoff remain unverified. The latest
  **live FC telemetry was 6.788 V at rest**, already below the originally
  stated 6.8 V floor and 0.332 V below the earlier independent reading.
  The previous powered attempt saw roughly 0.45 V sag. No conclusion about
  capacity or remaining flight time is inferred from those figures. Replace
  or recharge the battery and verify both measurement paths before flight.
- The 100 cm persistent takeoff-height setting has been read back, but a
  stable 1 m takeoff/hover/landing has not yet been demonstrated.
- The Pi remains in telemetry-only mode; the new target transport has been
  tested only against a fake FCU and has not been activated on the real one.
- The 4 m square runner has not completed an end-to-end real-flight validation.
- With the operator confirming GNSS-only positioning, a stationary 30-second
  check showed nearly 1 m of single-axis drift. A 4 m leg gives more margin
  than 1–2 m, but its path and corner accuracy are not established.

No arm, takeoff, or waypoint command was sent for this 4 m request. The Pi
service remained healthy and telemetry-only.
