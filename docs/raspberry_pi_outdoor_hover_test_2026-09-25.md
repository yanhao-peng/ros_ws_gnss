# Raspberry Pi outdoor hover attempt — 2026-09-25

## Intended test and authorization

The requested test was a takeoff from the confirmed outdoor site, a 10-second
hover, and landing. The pilot and manual takeover were confirmed on site. The
requested height was 1 m; the operator accepted that the flight controller's
default takeoff height might differ. The operator specified a 2S battery and
6.8 V as the minimum permitted voltage, but did not provide an independent
current-voltage measurement and explicitly requested proceeding.

## Preparation

- Raspberry Pi 5 connected to the Mcontroller-v7 flight controller through
  `/dev/serial0` at 460800 baud, with ROS Noetic running in the ARM64 container.
- Before the attempt, the container was healthy, GNSS reported about 22
  satellites and fix quality 2, the EKF was running, and Pi throttling was
  `0x0`.
- A dry run of `src/fcu_core_v2/scripts/pi_hover_test.py` passed. It checked
  current odometry, GNSS, EKF, and FC-reported battery voltage without sending
  control commands. The FC-reported battery voltage was about 7.624 V.
- The test used a 0.6 m rise to identify liftoff, 2.0 m maximum rise, 1.5 m
  maximum horizontal drift, and a 15-second liftoff timeout. These are test
  software limits, not verified flight-controller limits.

## Observed outcome

The test queued arm and takeoff frames through the Pi's guarded ROS services.
The controller then returned a MAVLink `COMMAND_ACK` for takeoff command 22
with numeric result 1. **Correction (2026-09-25):** the initial bridge log
mislabelled this result as standard MAVLink `TEMPORARILY_REJECTED`. The vendor
firmware defines its legacy `MAV_CMD_ACK_OK` as numeric 1 and sends it after
calling `set_takeoff()`. That function can still decline to begin takeoff
based on motor/landed state, so the ACK does not prove liftoff. The 10-second
hover was **not** completed. The test ended early and queued a land frame. The
pilot later confirmed the aircraft was on the ground and the motors had
stopped.

During the attempt, GNSS quality fell from 2 to 1. FC-reported voltage fell
from about 7.611 V to 7.158 V as reported current rose from about 0.78 A to
5.48 A. The recorded voltage remained above the operator's 6.8 V minimum,
but the reduction and simultaneous GNSS change warrant investigation before
another attempt. The present telemetry cannot prove whether the aircraft
briefly left the ground.

A subsequent read-only `PARAM_REQUEST_LIST` query returned the controller's
vendor parameter 20, `pilot_takeoff_alt`, as **60 cm**. The inspected vendor
firmware (commit `3d76e9c`, 2026-09-16) ignores `COMMAND_LONG` takeoff
`param7` and instead uses this saved parameter for autonomous takeoff; its
position-hold/auto-navigation paths clamp that value to 30–200 cm. This makes
the measured 60 cm setting a direct explanation for a takeoff target below the
requested 1 m. The script's 0.6 m *liftoff detection threshold* was also at
the controller's nominal target, leaving no margin for a reliable hover
start. This does not prove the actual maximum height reached on the test.

With the operator's explicit authorization, the persistent parameter was
subsequently changed from 60 to 100 cm using a guarded single write. A
separate read-only query verified that 100 cm was stored. This occurred after
the flight attempt; it does not change the interpretation of that attempt and
has not been validated by another flight.

The test script does not currently consume `COMMAND_ACK`, and its final status
file overwrote the earlier interruption reason with `land_frame_queued`.
These are software gaps to correct and test on a bench before reusing it.

## Post-test state

A disarm frame was queued through the ROS service, but its service success
does **not** confirm flight-controller acceptance. The independent pilot
confirmation is that motors stopped and the aircraft was on the ground.

The Pi was restored to the default telemetry-only Compose service. A read-only
check afterward showed `Up (healthy)`, the ROS parameter
`/fcu_bridge_001/telemetry_only = true`, and no arm, takeoff, land, or disarm
ROS services. No further flight attempt was made.

## Before any repeat attempt

1. Treat the vendor's numeric ACK 1 as a legacy protocol success response,
   not standard MAVLink temporary rejection or proof of actual liftoff.
   Confirm the FC's motor/interlock and flight state independently.
2. Recognize that the authorized persistent `pilot_takeoff_alt` change to
   100 cm affects future takeoffs. Do not assume
   `MAV_CMD_NAV_TAKEOFF.param7` changes it.
3. Investigate the voltage sag and GNSS-quality change under motor load.
4. Make the one-shot test preserve the first failure reason and independently
   verify liftoff, landing, and motor state; an ACK alone is insufficient.
5. Bench-test those changes and repeat an operator-led preflight before any
   further powered flight.
