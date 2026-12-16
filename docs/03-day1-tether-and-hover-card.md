# 03. Day 1 tether and hover card

First-flight checklist. The physical X500 V2 flight is pending. Do docs/01 and docs/02 first. Print this page and
take it to the flight line.

## 1. Go / no-go card

Do not fly if one line is "no".

| # | Item | Go value |
| --- | --- | --- |
| 1 | Bench sign-off (`x500-preflight --interactive`) | Verdict PASS, same battery profile as the pack on the vehicle |
| 2 | Remote ID (outdoor) | Module broadcasts. `DID_OPTIONS,1` is set |
| 3 | Pack | Full: 16.8 V. The correct battery file is loaded |
| 4 | Propellers | 1045, correct direction on each motor, nuts tight |
| 5 | GPS (outdoor) | 12 or more satellites, HDOP below 1.0 |
| 6 | Pre-arm messages | None |
| 7 | Flight mode switch | STABILIZE |
| 8 | Motor Emergency Stop switch (CH7) | RUN (low) |
| 9 | Throttle stick | Bottom |
| 10 | Wind | Calm |
| 11 | People | Behind the pilot, 10 m or more from the vehicle |

## 2. Switches

| Control | Channel | Function |
| --- | --- | --- |
| Arm switch | CH5 | Low: disarm. High: arm. The rudder stick does not arm (`ARMING_RUDDER,0`) |
| Flight mode | CH6 | STABILIZE, ALT_HOLD, LOITER, GUIDED, RTL, LAND |
| Motor Emergency Stop | CH7 | High: all motors stop immediately |
| EKF source | CH8 | Low: set 1 (GPS). Middle or high: optical flow |

WARNING: The Motor Emergency Stop stops the motors in flight. The vehicle
falls. Use it only on the ground, in the tether test, or to prevent an injury.

To stop a flight that goes wrong, in this order:

1. Above 2 m and under control: select LAND.
2. Below 2 m: throttle to the bottom in STABILIZE. Then disarm (CH5 low).
3. Out of control near people: Motor Emergency Stop (CH7 high).

## 3. Tether test (optional, recommended)

The tether procedure is general practice. It is not from the bring-up audit.

1. Use a line that does not stretch, 2 m or less.
2. Attach the line to the centre of the frame, below the body. Do not attach
   it to an arm or to the landing gear.
3. Attach the other end to a weight of 10 kg or more, directly below the
   vehicle.
4. Keep the line away from the propellers. Keep the slack on the ground.
5. Fly in STABILIZE only. Do not go higher than 1 m.
6. Lift off slowly. Make sure that the vehicle does not turn in yaw and does
   not tilt.
7. Move each stick a small amount. Make sure that the vehicle moves in the
   correct direction.
8. Land. Disarm.

If the vehicle flips at lift-off, the motor order or a propeller direction is
wrong. Do docs/02 sections 3 and 5 again.

## 4. Maiden sequence

Do one step for each flight or each landing. Do not start a step until the
gate of the step before it is passed.

| Step | Mode | Gate |
| --- | --- | --- |
| 1 | STABILIZE, hop to 0.5 to 1 m, calm air | No oscillation, no yaw spin, hover stick near the centre |
| 2 | STABILIZE hover, 2 minutes | Log: vibration below 30 m/s/s, zero clipping, motor outputs within about 150 us of each other |
| 3 | ALT_HOLD | Holds height within about 0.5 m |
| 4 | LOITER | Holds position, no circling. 12 or more satellites, HDOP below 1.0 |
| 5 | RTL from 20 m away | Climbs to 15 m, returns, lands within 2 m |
| 6 | Log review | Magnetic interference below 30 percent, battery sag is plausible, `EXT5V` is clean on the Pi |
| 7 | Optical flow, log only | `OF.flowX` follows `OF.bodyX`, `OF.flowY` follows `OF.bodyY`. The rangefinder follows the barometer below 10 m |
| 8 | Optical flow as source set 2 | Low altitude, above texture. Move the CH8 switch to the middle. The message is `Using EKF Source Set 2` |
| 9 | GUIDED with the companion | Only after section 6 is done on the ground |

After step 2, read `MOT_THST_HOVER`. A value above 0.5 shows that the vehicle
is too heavy.

## 5. Limits in the outdoor profile (`env_outdoor_dbrca.param`)

| Limit | Value |
| --- | --- |
| Geofence radius | 60 m (`FENCE_RADIUS`) |
| Geofence altitude | 35 m (`FENCE_ALT_MAX`) |
| Geofence action | RTL, or LAND if RTL is not possible |
| RTL altitude | 15 m |
| Maximum lean angle | 30 degrees |
| Climb / descent speed | 1.5 m/s / 1.0 m/s |
| LOITER speed | 5 m/s |
| Radio failsafe | RTL |
| Low battery | RTL |
| Critical battery | LAND |

With the geofence on, the vehicle does not arm without a GPS position.

## 6. GUIDED and the companion watchdog

`companion_watchdog.lua` monitors the heartbeat of the Pi 5 (system 1,
component 191) while the mode is GUIDED.

| Condition | Result | Message |
| --- | --- | --- |
| No heartbeat for more than 1.5 s | GUIDED to LOITER | `WDG: companion lost 1.5 s, GUIDED to LOITER` |
| No heartbeat, and the battery is at or below the low level | GUIDED to LAND | `WDG: companion lost 1.6 s, low batt, LAND` |
| The pilot changes the mode | The pilot has control. The watchdog does nothing | |
| The mode is GUIDED again | The watchdog starts again | `WDG: watching companion, timeout 1500 ms` |

Before each GUIDED flight:

1. Put the throttle stick in the centre before you select GUIDED. LOITER
   starts with the stick position that it finds. A stick at the bottom makes
   the vehicle descend.
2. Keep the throttle stick in the centre for the whole time in GUIDED.
3. Ground test, disarmed, propellers OFF, outdoors with a GPS position and
   the LiPo connected, the Pi on TELEM2: set `WDG_ARMED_ONLY,0`. Select
   GUIDED. Stop the companion. The mode must change to LOITER within 2 s.
   Without a valid pack voltage the watchdog picks LAND instead. Set
   `WDG_ARMED_ONLY,1` again. For the Pi on USB see the USB bench test in
   scripts/README.md.

## 7. Battery messages in flight

`smart_battery_guard.lua` gives an early warning. The `BATT_LOW_*` and
`BATT_CRT_*` failsafes stay active.

| Message | Action |
| --- | --- |
| `SBG: reserve warning 17%, rest 3.72 V/cell` | Return and land now |
| `SBG: reserve CRITICAL 8%, rest 3.66 V/cell` | Land immediately |
| `SBG: cell 3.25 V under load, CRITICAL` | Land immediately |
| `SBG: sag 0.36 V/cell at 18 A, pack stressed` | Decrease the load. Check the pack after the flight |
| `SBG: high load 137% of hover, reserve x1.37` | Wind or a heavy load. The warning comes earlier. Fly back |

Reserves: 20 percent warning, 10 percent critical.

| Pack | 20 percent | 10 percent | Low / critical voltage | Do not arm below |
| --- | --- | --- | --- | --- |
| Zeee 4S 3300 mAh LiPo | 660 mAh | 330 mAh | 14.4 V / 14.0 V | 14.7 V |
| Auline 4S 4500 mAh Li-ion | 900 mAh | 450 mAh | 13.2 V / 12.8 V | 14.0 V |

Load the battery file that agrees with the pack. A LiPo file on a Li-ion
pack lands too early. A Li-ion file on a LiPo pack discharges the LiPo too
far.

## 8. Indoor cage (`env_indoor_cage.param`)

The indoor file uses no GPS. Position comes from the MTF-01P.

| Limit | Value |
| --- | --- |
| Height limit with optical flow | 2.5 m (`RNGFND1_MAX,5.0`: 5.0 x 0.7 - 1.0) |
| Geofence | Altitude only, 10 m, action LAND |
| Maximum lean angle | 15 degrees |
| Climb / descent speed | 0.5 m/s |
| LOITER speed | 1 m/s |
| Radio failsafe | LAND |
| Low and critical battery | LAND |
| Mode switch position 5 | LAND (`FLTMODE5,9`), not RTL |
| RTL altitude, if an RTL is ever commanded | 0.3 m (`RTL_ALT_M,0.3`), under the height limit |

1. Use a floor with texture and good light.
2. Make sure that the rangefinder shows 0.08 m or more on the ground
   (docs/02 section 8).
3. Arm in STABILIZE or ALT_HOLD for the first indoor flights.
4. LOITER arms only after the message `EKF3 IMU0 started relative aiding`.
5. RTL does not work without GPS. Use LAND. The indoor file puts LAND on
   mode switch position 5, and `x500-preflight --env indoor` fails if any
   mode switch position selects RTL or SMART_RTL, or if `RTL_ALT_M` is above
   the height limit.
6. With an OpenDroneID firmware the vehicle does not arm indoors with
   `DID_OPTIONS,1` (no GPS fix for the Remote ID module). For cage flights
   only, set `DID_OPTIONS,0`, and load `opendroneid_template.param` again
   before any outdoor flight (docs/04 section 5).

SITL result for this profile: climb stopped at 2.40 m (limit 2.50 m), drift
0.18 m in 15 s without stick input (`verification/sitl_indoor.txt`).

## 9. After each flight

1. Disarm (CH5 low). Disconnect the battery.
2. Write down the flight time and the capacity that the charger puts back.
3. Check the motors, ESCs, U1 and the tap joints for heat.
4. Save the log.

Next: [04. OpenDroneID build and flash](04-opendroneid-build-and-flash.md).
