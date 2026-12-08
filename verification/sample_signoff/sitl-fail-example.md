# X500 V2 props-off bench sign-off

**Verdict: FAIL**

> Simulator or test overlay run. Not valid as a flight sign-off.

| Item | Value |
| --- | --- |
| Started (UTC) | 2026-12-08 05:55:31 |
| Finished (UTC) | 2026-12-08 05:56:00 |
| Link | `tcp:127.0.0.1:5762` |
| Mode | sitl |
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
| 2 | Parameters against the selected profile | FAIL | 1 different, 0 missing, of 176 profile parameters |
| 3 | Calibration state | PASS | accelerometer, compass and radio calibration values are set |
| 4 | MTF-01P rangefinder (DISTANCE_SENSOR) | FAIL | 0 DISTANCE_SENSOR message(s), need 3 |
| 5 | MTF-01P optical flow (OPTICAL_FLOW / OPTICAL_FLOW_RAD) | FAIL | 0 optical flow message(s), need 3 |
| 6 | ELRS RC link (RC_CHANNELS) | PASS | RC override input on 8 channels (simulator) |
| 7 | RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source | PASS | 13 of 13 switch positions verified |
| 8 | EKF status (EKF_STATUS_REPORT) | PASS | flags: attitude, velocity_horiz, velocity_vert, pos_horiz_rel, pos_horiz_abs, pos_vert_abs, pred_pos_horiz_rel, pred_pos_horiz_abs |
| 9 | Pre-arm readiness (SYS_STATUS + STATUSTEXT) | FAIL | 2 unhealthy sensor(s), 1 pre-arm message(s) |
| 10 | Geofence | PASS | enabled 1, type 7, radius 80 m, altitude 35 m |
| 11 | Failsafe configuration | PASS | radio, ground station, EKF, battery and script failsafes are set |
| 12 | Battery voltage (SYS_STATUS) | PASS | 16.70 V (4.17 V per cell) |

## Findings

### Firmware (AUTOPILOT_VERSION): WARN

- firmware is 4.8.0-dev; the profiles are written for 4.7.x names

### Parameters against the selected profile: FAIL

- FENCE_RADIUS: vehicle 80, profile 60 (env_outdoor_dbrca.param)

### MTF-01P rangefinder (DISTANCE_SENSOR): FAIL

- check carrier power, J5 shunts 3-5 and 4-6, the J6 to GPS2 lead, SERIAL4_PROTOCOL 1, RNGFND1_TYPE 10

### MTF-01P optical flow (OPTICAL_FLOW / OPTICAL_FLOW_RAD): FAIL

- check FLOW_TYPE 5, SERIAL4_PROTOCOL 1 and the sensor output protocol (MAVLink, ArduPilot)

### Pre-arm readiness (SYS_STATUS + STATUSTEXT): FAIL

- unhealthy: optical flow
- unhealthy: rangefinder
- PreArm: Rangefinder 1: No Data
- PreArm: Safety Switch

## Notes

- Simulator run: the tool sent RC overrides in place of the transmitter.
- Extra overlays were part of the expected profile: sitl_bench_overrides.param

## Sign-off

- [ ] Propellers were OFF for the whole test.
- [ ] Every FAIL and NOT DONE item above is closed or accepted in writing.
- [ ] The battery profile above is the pack that will fly.

Operator: ____________________  Date: ____________________
