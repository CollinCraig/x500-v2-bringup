# 06. Parameter version map

Scope: which ArduCopter version the profiles are for, how each name was
checked, the names in older versions, and the differences from the bring-up
audit starter file.

## 1. Version

| Item | Value |
| --- | --- |
| Target firmware | ArduCopter 4.7.x on `Pixhawk6C` |
| Name and range reference | `data/arducopter_4_7_2_param_metadata.json`: ArduCopter V4.7.2, git `fb773567`, 5687 names |
| Offline check | `python3 tools/validate_params.py`: 6 files, 273 lines, 0 errors |
| Live check | ArduCopter SITL, all 8 profile combinations (`verification/sitl_params.txt`) |
| SITL build that was used | ArduCopter V4.8.0-dev. It is not a 4.7.2 build |

The SITL binary on the build machine is a 4.8.0-dev development build. All
names in the profiles exist in the 4.7.2 metadata and in that build. The
values were not loaded into a 4.7.2 binary. Do the two-pass load of docs/02
on the real firmware and run `x500-preflight` to close this gap.

Do not load these files on ArduCopter 4.5 or 4.6. Many names are different
(section 3). `x500-preflight` shows a warning if the firmware is not 4.7.

## 2. Parameters that are not in the firmware metadata

The two Lua scripts add 20 parameters. They exist only when the scripts run.

| Prefix | Count | Script | Table key |
| --- | --- | --- | --- |
| `WDG_` | 8 | `scripts/companion_watchdog.lua` | 150 |
| `SBG_` | 12 | `scripts/smart_battery_guard.lua` | 151 |

`tools/validate_params.py` reads the names from the script source. A `WDG_`
or `SBG_` name that the scripts do not define is an error.

## 3. Name map for ArduCopter 4.5 and 4.6

The 4.7 column is checked against the metadata. The older names are from the
bring-up audit. They were not checked against a 4.5 or 4.6 source tree.

| 4.7.x line | 4.5 / 4.6 line | Note |
| --- | --- | --- |
| `RNGFND1_MAX,12.0` | `RNGFND1_MAX_CM,1200` | Centimetres |
| `RNGFND1_MIN,0.08` | `RNGFND1_MIN_CM,8` | Centimetres |
| `RNGFND1_GNDCLR` (m) | `RNGFND1_GNDCLEAR` (cm) | |
| `GPS1_TYPE,1` | `GPS_TYPE,1` on 4.5 | `GPS1_TYPE` from 4.6 |
| `ARMING_SKIPCHK,0` | `ARMING_CHECK,1` | 1 means all checks |
| `RTL_ALT_M,15` | `RTL_ALT,1500` | Centimetres |
| `RTL_ALT_FINAL_M,0` | `RTL_ALT_FINAL,0` | |
| `RTL_SPEED_MS,0` | `RTL_SPEED,0` | cm/s |
| `RTL_CLIMB_MIN_M,0` | `RTL_CLIMB_MIN,0` | |
| `LAND_SPD_MS,0.4` | `LAND_SPEED,40` | cm/s |
| `WP_SPD,3` / `WP_SPD_UP,1.5` / `WP_SPD_DN,1.0` | `WPNAV_SPEED,300` / `WPNAV_SPEED_UP,150` / `WPNAV_SPEED_DN,100` | cm/s |
| `LOIT_SPEED_MS,5` / `LOIT_ACC_MAX_M,2.5` | `LOIT_SPEED,500` / `LOIT_ACC_MAX,250` | |
| `PILOT_SPD_UP,1.5` / `PILOT_SPD_DN,1.0` / `PILOT_ACC_Z,2.0` | `PILOT_SPEED_UP,150` / `PILOT_SPEED_DN,100` / `PILOT_ACCEL_Z,200` | |
| `ATC_ANGLE_MAX,30` | `ANGLE_MAX,3000` | Centidegrees |
| `ATC_ACC_P_MAX,1100` / `ATC_ACC_R_MAX,1100` / `ATC_ACC_Y_MAX,270` | `ATC_ACCEL_P_MAX,110000` / `ATC_ACCEL_R_MAX,110000` / `ATC_ACCEL_Y_MAX,27000` | Centidegrees |
| `MAV3_EXT_STAT,2` / `MAV3_EXTRA3,2` | `SR2_EXT_STAT,2` / `SR2_EXTRA3,2` | |
| `MAV4_OPTIONS,2` with `SERIAL4_OPTIONS,0` | `SERIAL4_OPTIONS,1024` | Do not forward MAVLink on the sensor port |
| `BATT_*`, `FS_*`, `FENCE_*`, `SERIALn_*`, `DID_*`, `CAN_*`, `RC_OPTIONS`, `FLOW_*`, `EK3_*` | Same names | |

`tests/test_params.py` makes sure that no old name gets into a profile.

## 4. Differences from the audit starter file

The profiles start from `X500_bringup.param` of the bring-up audit. These
lines are different.

| Parameter | Audit | This pack | Reason and evidence |
| --- | --- | --- | --- |
| `ARMING_RUDDER` | 2 | 0 | Arm and disarm are on the CH5 switch only |
| `BRD_SER5_RTSCTS` | present | removed | TELEM3 is USART2. It has no RTS or CTS pin in the Pixhawk6C `hwdef.dat` |
| `ATC_RAT_YAW_FLTE` | 2 | not set (default 2.5) | The 4.7.2 metadata range is 5 to 50. The audit value 2 is outside it. The firmware default stays |
| `RC_PROTOCOLS` | 1 (all) | 512 | Bit 9, CRSF only. The receiver is an ELRS CRSF receiver |
| `FLTMODE1` to `FLTMODE6` | 0, 0, 2, 2, 5, 5 (3 positions) | 0, 2, 5, 4, 6, 9 | Six modes: STABILIZE, ALT_HOLD, LOITER, GUIDED, RTL, LAND |
| `RC7_OPTION` | 4 (RTL) | 31 | Motor Emergency Stop. RTL is flight mode position 5 |
| `RC8_OPTION` | 18 (LAND) | 90 | EKF source select. LAND is flight mode position 6. The audit planned `RC9_OPTION,90` for a later stage |
| `EK3_SRC2_*` | not loaded | 0, 5, 1, 0, 1 | Optical flow as source set 2 |
| `EK3_SRC3_*` | not set | same as set 2 | The top position of the CH8 control never selects an unset source |
| `EK3_FLOW_DELAY` | not loaded | 10 | MTF-01P delay in ms |
| `FENCE_RADIUS` / `FENCE_ALT_MAX` | 50 / 30 in the base | 60 / 35 outdoor | Outdoor environment file. The indoor file uses altitude only, 10 m |
| `BATT_CAPACITY`, `BATT_*_VOLT`, `BATT_*_MAH`, `MOT_BAT_VOLT_*` | In the base, for a 4S 5200 mAh pack | In the battery files | Two packs: 3300 mAh LiPo and 4500 mAh Li-ion |
| `CAN_P1_DRIVER`, `CAN_D1_PROTOCOL`, `DID_*` | In the base | In `opendroneid_template.param` | The base loads on a firmware without OpenDroneID |
| `SCR_ENABLE`, `SCR_HEAP_SIZE`, `SCR_VM_I_COUNT` | not set | 1, 204800, 10000 | Lua scripting for the two safety scripts |
| `WDG_*`, `SBG_*` | not present | 19 lines | Script parameters |

Kept from the audit without change: frame and motor lines, PM02 V3 scaling,
serial port roles and baud rates, `MAV4_OPTIONS,2`, MTF-01P rangefinder and
flow driver lines, `FS_OPTIONS,24`, `BRD_SAFETY_DEFLT,1`, `PLND_ENABLED,0`.

## 5. File roles

| File | Lines | Content |
| --- | --- | --- |
| `x500_v2_base.param` | 152 | Airframe, ports, RC, sensors, EKF, failsafes, scripting. Complete and safe without an overlay |
| `battery_zeee_4s_3300_lipo.param` | 13 | Capacity, voltage thresholds, reserves, guard chemistry (LiPo) |
| `battery_auline_4s_4500_liion.param` | 13 | The same 13 names with Li-ion values |
| `env_outdoor_dbrca.param` | 46 | GPS, geofence 60 m / 35 m, RTL failsafes, normal speed limits |
| `env_indoor_cage.param` | 46 | No GPS, optical flow, altitude fence, LAND failsafes and LAND on mode switch position 5, low speed limits |
| `opendroneid_template.param` | 6 | CAN1 DroneCAN and `DID_*` |

The two battery files set the same 13 names. The two environment files set
the same 46 names. A change from one file to the other leaves no old value on
the vehicle. `tests/test_profiles.py` checks this.

A full profile has 166 parameters, or 172 with OpenDroneID.

`params/MANIFEST.sha256` holds the SHA-256 of each file (taken over LF line
ends). `x500-preflight` compares the files it loads against it. Write it
again with `python3 tools/profile_manifest.py --write` in the same commit as
any change to a `.param` file. `tests/test_safety_regressions.py` fails if
the manifest is out of date.

## 6. Values that you must confirm on the hardware

| Value | Parameter | How |
| --- | --- | --- |
| Pack resistance | `SBG_RES_MOHM` (28 LiPo, 72 Li-ion) | Estimate. Compare voltage sag and current in a flight log |
| Voltage curves | Tables in `smart_battery_guard.lua` | Typical curves. Replace with a discharge test of your packs |
| PM02 V3 scaling | `BATT_VOLT_MULT`, `BATT_AMP_PERVLT` | docs/02 section 7 |
| Optical flow direction | `FLOW_ORIENT_YAW` | docs/02 section 8 |
| Li-ion voltage thresholds | `BATT_LOW_VOLT,13.2`, `BATT_CRT_VOLT,12.8` | Compare with the sag of the pack at hover current |
| Sensor position | `RNGFND1_GNDCLR`, `RNGFND1_POS_*`, `FLOW_POS_*` | Measure on the airframe. Not set in the profiles |
