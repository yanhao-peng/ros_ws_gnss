# Raspberry Pi 1 m square flight: readiness gate

## Offline route prepared

`src/fcu_core_v2/scripts/pi_square_plan.py` generates a **plan only**. It does
not connect to ROS, the Pi UART, or the flight controller. At the requested
1 m side length and previous 1 m height, its relative local coordinates are:

```text
takeoff point / hover  (0, 0, 1)
corner 1               (1, 0, 1)
corner 2               (1, 1, 1)
corner 3               (0, 1, 1)
return to start        (0, 0, 1)
then land
```

The heading and the controller's XY/Z coordinate frame must be confirmed
before these points can be sent as flight targets. The route generator's
geometry is covered by `src/fcu_core_v2/test/test_pi_square_plan.py`.

## Why this is not ready for a real flight

1. The previous outdoor test did not complete the 10-second hover. The FC
   returned numeric ACK 1 for takeoff; this vendor defines 1 as its legacy
   `MAV_CMD_ACK_OK`, not standard `TEMPORARILY_REJECTED`. ACK 1 still does not
   prove the aircraft lifted off or reached its target height.
2. A read-only query initially measured the controller's saved
   `pilot_takeoff_alt` as 60 cm. With explicit operator authorization, a
   guarded one-shot write changed vendor parameter 20 to 100 cm; a separate
   read-only query verified **100 cm persisted**. The inspected vendor
   firmware uses this parameter, not takeoff `param7`, as its target. The
   1 m setting is now ready for an operator-supervised hover recheck, but
   the actual flight response remains unverified.
3. The guarded Pi control mode intentionally exposes only arm, takeoff,
   land, and disarm. It does not subscribe to or forward position waypoints.
   This prevents the offline square plan from commanding the aircraft today.
4. The previous test also showed GNSS-quality loss and voltage sag under
   motor load. The battery and positioning behavior need ground investigation.
5. The flight-test runner does not preserve its first abort reason. ACK,
   liftoff, landing, and disarm need separate verification.
6. The operator confirmed the aircraft stayed motionless during read-only
   positioning checks. In 30 seconds, `/odom_global_001` (300 samples)
   spanned 0.486 m in X and 0.962 m in Y, with 0.590 m 95th-percentile
   horizontal distance from its sample mean. A separate 30-second check of
   `/odom_global_ekf` (6,000 samples) spanned 0.985 m in X and 0.132 m in Y,
   with 0.485 m 95th-percentile horizontal scatter. These are not simultaneous
   measurements, but both show stationary drift on the order of the requested
   1 m leg. The Pi EKF output is not currently a flight-controller position
   input. Corner arrival cannot be reliably determined at 1 m spacing from
   these signals alone.
7. The operator clarified that this aircraft currently uses **GNSS only**
   for positioning; an earlier statement about UWB/vision/optical flow being
   enabled was superseded. The live FC telemetry presents geographic
   latitude/longitude. A six-second listen on the Pi's UWB distance topic
   yielded no sample. No higher-precision local position source is available
   to close the 1 m square with the measured GNSS scatter.

## Required sequence before powered square flight

The 1 m persistent takeoff-height parameter is set and the vendor ACK decoder
passed a pseudo-terminal test. Demonstrate a stable operator-supervised
takeoff/hover/landing, then provide a flight-controller-compatible local
position source with measured stationary scatter well below the 1 m leg
length before trying a square. Validate all four corners with the actual
controller coordinate convention and a pilot-ready abort/land path.

**Decision:** do not fly the 1 m square on the present GNSS-only setup. A
larger route would be a different request and would still need a separate
precision/safety assessment; it is not an automatic fallback.
Then verify the FC's position-target frame and sign convention without
propellers, add a gated waypoint interface with acknowledgement and telemetry
timeouts, and test the five corners in simulation or on a bench. Only after
those gates pass should a new outdoor flight be authorized with a pilot and
manual takeover available.

The Pi is currently in its default telemetry-only mode; no square route or
flight command was transmitted while preparing this plan.
