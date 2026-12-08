# 02. Motor order and calibration

Scope: Pixhawk 6C set-up, parameter load, ESC calibration, motor order and
sensor calibration for the Holybro X500 V2 (2216-920KV motors, 1045
propellers, 20 A BLHeli_S ESCs).

Propellers stay OFF for every step in this document.

## 1. Connections

| Device | Pixhawk 6C port | ArduPilot port |
| --- | --- | --- |
| ESC 1 to 4 signal leads | I/O PWM OUT 1 to 4 | `SERVO1_FUNCTION` to `SERVO4_FUNCTION` = 33 to 36 |
| PM02 V3 | POWER1 | `BATT_MONITOR,4` |
| Holybro M10 V2 GPS | GPS1 | SERIAL3 |
| SiK radio | TELEM1 | SERIAL1 |
| Raspberry Pi 5 (carrier J3) | TELEM2 | SERIAL2 |
| RP1 V2 ELRS receiver | TELEM3 | SERIAL5 |
| MTF-01P (carrier J6) | GPS2 | SERIAL4 |
| Holybro Remote ID | CAN1 | DroneCAN driver 1 |

## 2. Load the parameters

1. Connect the Pixhawk with USB. Do not connect a battery.
2. Flash ArduCopter 4.7.x for `Pixhawk6C`. For Remote ID, use a firmware with
   OpenDroneID (docs/04).
3. Copy `scripts/companion_watchdog.lua` and `scripts/smart_battery_guard.lua`
   to `/APM/scripts/` on the SD card.
4. Load the files in this order. Use "Load from file", then "Write":
   1. `params/x500_v2_base.param`
   2. One battery file: `battery_zeee_4s_3300_lipo.param` or
      `battery_auline_4s_4500_liion.param`
   3. One environment file: `env_outdoor_dbrca.param` or
      `env_indoor_cage.param`
   4. `opendroneid_template.param` (only with an OpenDroneID firmware)
5. Reboot the autopilot.
6. Load the same files again, in the same order. Then reboot again.

The second load is necessary. Some parameter groups (CAN, OpenDroneID,
rangefinder, optical flow, the script tables `WDG_` and `SBG_`) appear only
after the first load and reboot. In SITL the first pass set 150 of 165 names
and the second pass set all 165.

7. Make sure that the messages `WDG: companion watchdog ready sys 1 comp 191`
   and `SBG: battery guard ready` show after the reboot.
8. Run the check:

```
x500-preflight --connect <PORT> --battery zeee --env outdoor --non-interactive
```

The line `Parameters against the selected profile` must show PASS.

Calibration results never come from a file. Do sections 3 to 8.

## 3. Motor order

ArduPilot Quad X, seen from above, nose forward:

| Motor test letter | Motor number | Position | Direction | Pixhawk output |
| --- | --- | --- | --- | --- |
| A | 1 | Front right | Counter-clockwise | I/O PWM OUT 1 |
| B | 4 | Rear right | Clockwise | I/O PWM OUT 4 |
| C | 2 | Rear left | Counter-clockwise | I/O PWM OUT 2 |
| D | 3 | Front left | Clockwise | I/O PWM OUT 3 |

The motor test goes clockwise around the frame: A, B, C, D.

## 4. ESC calibration

The ESCs use normal PWM (`MOT_PWM_TYPE,0`, 1000 to 2000 us). ESC calibration
is necessary.

1. Make sure that the propellers are OFF.
2. Set `ESC_CALIBRATION,3`.
3. Disconnect the battery and the USB cable.
4. Connect the battery.
5. Push the safety switch on the GPS until it is solid red.
6. Listen to the ESC tones. Wait for the long end tone.
7. Disconnect the battery.
8. Connect the battery again. Read `ESC_CALIBRATION`. It must be 0.

## 5. Motor test

1. Make sure that the propellers are OFF.
2. Put a small tape flag on each motor shaft.
3. Push the safety switch.
4. In the ground station, open the motor test. Set the throttle to 5 to 8
   percent.
5. Test motor A. Make sure that the front right motor turns
   counter-clockwise.
6. Test B, C and D. Compare each with the table in section 3.
7. Wrong position: move that ESC signal lead to the correct output.
8. Wrong direction: swap two of the three wires between that motor and its
   ESC.
9. Do the test again until all four motors are correct.

## 6. Sensor calibration

1. Accelerometer: do the six-position calibration on a level surface.
2. Level: put the vehicle level. Do the level calibration.
3. Compass: go outdoors, away from metal. Do the compass calibration.
4. Radio: do docs/05 first. Then do the radio calibration. Move each stick
   and switch to its limits.

## 7. Battery monitor calibration (PM02 V3)

Start values: `BATT_VOLT_MULT,18.182` and `BATT_AMP_PERVLT,36.364`.

1. Measure the pack voltage at the battery connector with the meter.
2. Compare it with the ground station value. They must agree within 0.1 V.
3. If they do not agree, adjust `BATT_VOLT_MULT`.
4. Compare the current with a known load. If necessary, adjust
   `BATT_AMP_PERVLT`.

The voltage must be correct. Both Lua scripts and all battery failsafes use
it.

## 8. MTF-01P check and optical flow direction

1. Power the carrier. Hold the vehicle 0.3 to 1 m above the floor.
2. Run `x500-preflight` (section 2, step 8). The two MTF-01P lines must show
   PASS.
3. Put the vehicle on the ground. Read the rangefinder distance. It must be
   0.08 m or more.

If the distance on the ground is less than `RNGFND1_MIN` (0.08 m), the EKF
has no height above ground. LOITER then refuses to arm indoors with the
message `Arm: Need Position Estimate`. This was reproduced in SITL
(`verification/sitl_indoor.txt`). Move the sensor up or use a different
mount.

Rock test for `FLOW_ORIENT_YAW`. Do it before you use optical flow for
navigation:

1. Set `LOG_DISARMED,1`.
2. Hold the vehicle about 1 m above a floor with texture and good light.
3. Rock it in roll, about 15 degrees each way. Then rock it in pitch.
4. Open the log. `OF.flowX` must follow `OF.bodyX` (roll). `OF.flowY` must
   follow `OF.bodyY` (pitch). The sign and the size must be almost the same.
5. Opposite sign on both axes: set `FLOW_ORIENT_YAW,18000`.
6. Roll shows on the Y pair: set `FLOW_ORIENT_YAW,9000` or `27000`.
7. Set `LOG_DISARMED,0`.

Do not push the vehicle sideways for this test. A movement without rotation
proves nothing.

## 9. Failsafe tests on the bench

1. Switch the transmitter off. The ground station must show a radio
   failsafe. Switch it on again.
2. Set `BATT_LOW_VOLT` above the present voltage for a short time. The low
   battery action must start. Set the value back.
3. Make sure that the motors do not turn before you push the safety switch.
4. Run the full bench sign-off:

```
x500-preflight --connect <PORT> --battery zeee --env outdoor --opendroneid --interactive
```

Keep the Markdown and JSON reports from `./signoffs/`.

## 10. Values that the first flights learn

| Parameter | Start value | Note |
| --- | --- | --- |
| `MOT_SPIN_ARM` | 0.10 | |
| `MOT_SPIN_MIN` | 0.15 | |
| `MOT_THST_EXPO` | 0.65 | 10 inch propeller start value |
| `MOT_THST_HOVER` | learned (`MOT_HOVER_LEARN,2`) | Above 0.5 after the first flights: the vehicle is too heavy |
| `INS_GYRO_FILTER` | 40 | 10 inch propeller start value |

Next: [03. Day 1 tether and hover card](03-day1-tether-and-hover-card.md).
