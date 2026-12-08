# X500 V2 props-off bench sign-off

**Verdict: INCOMPLETE**

> Simulator or test overlay run. Not valid as a flight sign-off.

| Item | Value |
| --- | --- |
| Started (UTC) | 2026-12-08 05:56:06 |
| Finished (UTC) | 2026-12-08 05:56:15 |
| Link | `tcp:127.0.0.1:5762` |
| Mode | non-interactive |
| Battery profile | zeee |
| Environment profile | outdoor |
| OpenDroneID overlay | yes |
| Profile files | `x500_v2_base.param`, `battery_zeee_4s_3300_lipo.param`, `env_outdoor_dbrca.param`, `opendroneid_template.param` |
| Extra overlays | `sitl_bench_overrides.param` |
| Tool | x500-preflight 0.1.0 |

## Checklist

| # | Check | Result | Summary |
| --- | --- | --- | --- |
| 1 | Firmware (AUTOPILOT_VERSION) | WARN | ArduCopter 4.8.0-dev (44d4d68b) |
| 2 | Parameters against the selected profile | PASS | 176 of 176 profile parameters match |
| 3 | Calibration state | PASS | accelerometer, compass and radio calibration values are set |
| 4 | MTF-01P rangefinder (DISTANCE_SENSOR) | PASS | 10 messages, facing down, 59 to 59 cm |
| 5 | MTF-01P optical flow (OPTICAL_FLOW / OPTICAL_FLOW_RAD) | PASS | 10 OPTICAL_FLOW messages, quality 180 to 180 |
| 6 | ELRS RC link (RC_CHANNELS) | WARN | RC override input on 8 channels, no receiver input |
| 7 | RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source | NOT DONE | mapping correct, transitions not tested |
| 8 | EKF status (EKF_STATUS_REPORT) | PASS | flags: attitude, velocity_horiz, velocity_vert, pos_horiz_rel, pos_horiz_abs, pos_vert_abs, pos_vert_agl, pred_pos_horiz_rel, pred_pos_horiz_abs |
| 9 | Pre-arm readiness (SYS_STATUS + STATUSTEXT) | WARN | ready except for the hardware safety switch |
| 10 | Geofence | PASS | enabled 1, type 7, radius 60 m, altitude 35 m |
| 11 | Failsafe configuration | PASS | radio, ground station, EKF, battery and script failsafes are set |
| 12 | Battery voltage (SYS_STATUS) | PASS | 16.70 V (4.17 V per cell) |

## Findings

### Firmware (AUTOPILOT_VERSION): WARN

- firmware is 4.8.0-dev; the profiles are written for 4.7.x names

### ELRS RC link (RC_CHANNELS): WARN

- channel count is 0: the values come from MAVLink RC overrides, not from the receiver

### RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source: NOT DONE

- CH5 (arm): 1000 us, position low
- CH7 (emergency stop): 1000 us, position low
- CH8 (EKF source): 1000 us, position low
- CH6 (flight mode): 1165 us, position 1
- switch transitions were not tested: run again with --interactive

### Pre-arm readiness (SYS_STATUS + STATUSTEXT): WARN

- PreArm: Safety Switch
- only the safety switch blocks arming: expected on the bench. Press it at the flight line only

## Notes

- Extra overlays were part of the expected profile: sitl_bench_overrides.param

## Sign-off

- [ ] Propellers were OFF for the whole test.
- [ ] Every FAIL and NOT DONE item above is closed or accepted in writing.
- [ ] The battery profile above is the pack that will fly.

Operator: ____________________  Date: ____________________
