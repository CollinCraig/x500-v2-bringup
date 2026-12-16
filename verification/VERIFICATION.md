# Verification record

Date of the run: 2026-12-08 (UTC). All results in this file are from real
runs. The transcripts are in this directory.

Status on 2026-12-16: the safety hardening of the profile, both Lua scripts
and the preflight tool came after this run. The profile now has 166 names
(172 with OpenDroneID) and 20 script parameters, the scripts send alive
counters, and the tool has new checks and `--props-off`. The offline tests
were run again on that change. The SITL scenarios were not, because no SITL
binary was available. Run `python3 tools/verify_sitl.py all` again before
relying on the SITL results below.

Status on 2026-12-16, second change: a blind review (GPT-6.3 Astra) found
one P0 and ten P1 gaps in the bench sign-off and the scripts. All are fixed
on branch `fix/mythos-bringup-safety`, and
`tests/test_astra_regressions.py` reproduces each counterexample: it fails
on the code before the fix (`4b28192`) and passes after it. In short:

- The arm switch is never moved unless the emergency stop step passed and a
  fresh RC frame still shows STOP. Lost heartbeats after the arm switch
  moved are a failure.
- The end of the run is drained, read again and proven with a heartbeat
  that arrives after the last reading, before anything is graded.
- A frozen alive counter, NaN or infinite telemetry or parameters, a
  refused STABILIZE, ALT_HOLD or LAND, an RC loss that is only an old
  status, and RC overrides on a retained channel count all fail.
- Whole-number parameters are compared exactly, in the tool and in both
  scripts. A NaN mode falls back to LAND without an error. After a trip the
  watchdog leaves GUIDED again at once until a new companion heartbeat.
- `--sitl` needs the SITL fingerprint and PROPS OFF typed at a terminal. A
  vehicle with `SIM_*` parameters never gets a flight sign-off.
- An empty or partial report is never a sign-off. `FS_EKF_THRESH,0` is a
  weaker custom profile and fails the EKF check. A parameter that changed
  during the run, even one that changed back, fails.

The offline tests were run on that change (see the commit message for the
counts). The SITL scenarios were not run again: the watchdog scenario
(section 4.2) and the preflight scenario (section 5) must be run again on a
SITL binary before relying on them.

Status on 2026-12-16, third change: a second blind review (GPT-6.3 Astra) of
`77b5fad` found three P0 and nine P1 gaps in the bench sign-off. All are
fixed on branch `fix/mythos-bringup-safety`. The round 2 section of
`tests/test_astra_regressions.py` reproduces each counterexample: it fails
on `77b5fad` and passes after the fix. In short:

- ARM is never prompted or sent after a parameter changed since the
  download (a `PARAM_VALUE` that sets `RC7_OPTION,0` during the stop step),
  or unless the autopilot reads back the arm and stop functions.
- The emergency stop is never released, and the transmitter-off test never
  runs, unless a fresh heartbeat shows the vehicle disarmed and a fresh RC
  frame shows CH5 at DISARM.
- Every armed heartbeat and every "Arming motors" message of the whole run
  is kept. A new mandatory check, `disarmed`, fails on any of them and on a
  vehicle that is armed at the end, so such a run is never a sign-off.
- RC loss needs two SYS_STATUS in a row without RC health after the OFF
  prompt, after the queue was read. RSSI 255 (unknown) is not a receiver
  signal.
- A flight mode counts only from a heartbeat that arrived after the switch
  was held in the new position.
- The end of the run reads the queue again before the last SYS_STATUS
  request, and the very last request reads a parameter that was not asked
  for by name before.
- A WDG: or SBG: message at ERROR or worse is a script fault. Every EKF
  variance field and every NAMED_VALUE_FLOAT must be a real number for the
  whole run, the end-of-run collection included.
- Signed frames are counted from the header flag.
- A parameter that changes and changes back inside one receive batch of the
  download fails.

The offline tests were run on this change. The SITL scenarios were not run
again.

Status on 2026-12-16, fourth change: a third blind review (GPT-6.3 Astra) of
`3def3cf` found four P0 and three P1 gaps in the bench sign-off. All are
fixed on branch `fix/mythos-bringup-safety`. The round 3 section of
`tests/test_astra_regressions.py` reproduces each counterexample: it fails
on `3def3cf` and passes after the fix. In short:

- Before the ARM prompt the tool checks again, after the last frame read in
  the STOP check, that no parameter changed since the download and that the
  vehicle never reported ARMED. `RC7_OPTION,0` read during that check
  aborts ARM.
- Both prompts that move the emergency stop to RUN (the first one and the
  release after the arm test) go through one gate: a fresh heartbeat and a
  fresh RC frame, graded only after both arrived, must show the vehicle
  disarmed, never armed in the run, and CH5 at DISARM. Otherwise the stop
  stays at STOP and the switch test stops there.
- The transmitter-off prompt is checked again after the queue was read: an
  arm in that time stops the test before the prompt.
- Frames that arrive before the first heartbeat are held and read once the
  link locks onto the autopilot, so "Arming motors" sent before the first
  heartbeat is kept. Chunked MAVLink 2 STATUSTEXT is joined before it is
  matched: "Arming " + "motors" is an arming notice, even if the last chunk
  never comes.
- After each RC loss prompt the tool reads for 0.5 s and then until a
  TIMESYNC challenge sent after the prompt is answered. Status frames
  queued before the prompt are read, and ignored, before that answer.
- The last request of the run is a TIMESYNC challenge with a random nonce
  made after the parameter re-read. ArduCopter 4.7.2 echoes ts1
  (`GCS_MAVLINK::handle_timesync`); queued SYS_STATUS, heartbeat or
  PARAM_VALUE frames of a vehicle that is gone cannot. A heartbeat must
  arrive after the echo.
- The JSON report is strict JSON (`allow_nan=False`): NaN and infinite
  values, such as `SBG_ALIVE` NaN, are written as strings.

The offline tests were run on this change. The SITL scenarios were not run
again.

Status on 2026-12-16, fifth change: a fourth blind review (GPT-6.3 Astra) of
`d6344d2` found three P0 edge cases in the bench sign-off. All are fixed on
branch `fix/mythos-bringup-safety`. The round 4 section of
`tests/test_astra_regressions.py` reproduces each counterexample: it fails
on `d6344d2` and passes after the fix. In short:

- The RUN gate waits for a heartbeat that arrives after the gate starts,
  then for an RC frame that arrives after that heartbeat, and both must be
  at most 1.0 s old when the gate is graded. One DISARM frame, 3.5 s of no
  RC frames and a heartbeat 3 s late no longer permit RUN with CH5 at ARM.
- An unfinished chunked STATUSTEXT is kept for the whole run, with no
  timeout. A second chunk that comes 2.2 s, 20 s or 30 s late is still
  joined, so "Arming " + "motors" fails `disarmed`. At most 256 unfinished
  texts are kept; more latches a fault that fails the sign-off.
- Before the first heartbeat, a safety critical STATUSTEXT (an arming
  notice, ERROR or worse, a script fault) pushed out by the hold cap is kept.
  Every frame pushed out is counted per sender. If the link locks onto a
  sender whose frames overflowed the hold, `disarmed`, `link` and `scripts`
  fail and the RUN and arm gates refuse: "Arming motors" followed by 1,024
  informational texts is not a sign-off.

The offline tests were run on this change. The SITL scenarios were not run
again.

## 1. Environment

| Item | Value |
| --- | --- |
| Host | Ubuntu 22.04.5 LTS in WSL 2 |
| Python | 3.10.12 |
| pymavlink | 2.4.50 |
| pytest | 6.2.5 |
| lupa (Lua 5.3 runtime for the logic tests) | 2.8 |
| SITL binary | ArduCopter V4.8.0-dev (44d4d68b), model `x`, speed-up 1 |
| ArduPilot tree of the binary | commit `c8dd304` |
| Parameter metadata | ArduCopter V4.7.2 (`fb773567`), 5687 names |

The SITL binary is a 4.8.0-dev build. It is not a 4.7.2 build. The profile
names were checked offline against the 4.7.2 metadata and live against the
4.8.0-dev binary. Nothing was run on a 4.7.2 binary or on the Pixhawk 6C.

## 2. Summary

| Check | Command | Result |
| --- | --- | --- |
| Parameter files against the metadata | `python3 tools/validate_params.py` | 6 files, 273 lines, 0 errors |
| SITL scenarios | `python3 tools/verify_sitl.py all` | 6 of 6 PASS, 126 of 126 assertions |
| Tests without SITL | `python3 -m pytest -m "not sitl"` | 505 passed, 6 deselected |
| All tests, SITL included | `python3 -m pytest` | 511 passed |
| Hygiene | `python3 tools/hygiene_check.py --all` | 0 em dashes, 0 private data findings, 0 forbidden files, no git remote |

The tests ran with `ARDUPILOT_SITL_BIN` and `ARDUPILOT_SRC` set. Without
`ARDUPILOT_SRC`, one test of `tests/test_lua_static.py` is skipped. Without
`ARDUPILOT_SITL_BIN`, the 6 SITL tests are skipped.

| SITL scenario | Assertions | Transcript |
| --- | --- | --- |
| `params` | 40 of 40 | `sitl_params.txt` |
| `lua_boot` | 7 of 7 | `sitl_lua_boot.txt` |
| `watchdog` | 19 of 19 | `sitl_watchdog.txt` |
| `battery` | 32 of 32 | `sitl_battery.txt` |
| `indoor` | 6 of 6 | `sitl_indoor.txt` |
| `preflight` | 22 of 22 | `sitl_preflight.txt` |

`sitl_summary.json` holds the same results as data.

## 3. Parameter load in SITL

Method for each combination: start from an erased parameter store, set each
line with PARAM_SET, reboot, set each line again (the `WDG_` and `SBG_`
names exist only after the scripts have run), reboot, then read each value
back and compare.

| Combination | Names | Pass 1 set | Deferred to pass 2 | Verified after reboot | Wrong | Absent in SITL |
| --- | --- | --- | --- | --- | --- | --- |
| base + auline + indoor | 165 | 150 | 15 | 165 | 0 | 0 |
| base + auline + indoor + opendroneid | 171 | 156 | 15 | 171 | 0 | 0 |
| base + auline + outdoor | 165 | 150 | 15 | 165 | 0 | 0 |
| base + auline + outdoor + opendroneid | 171 | 156 | 15 | 171 | 0 | 0 |
| base + zeee + indoor | 165 | 150 | 15 | 165 | 0 | 0 |
| base + zeee + indoor + opendroneid | 171 | 156 | 15 | 171 | 0 | 0 |
| base + zeee + outdoor | 165 | 150 | 15 | 165 | 0 | 0 |
| base + zeee + outdoor + opendroneid | 171 | 156 | 15 | 171 | 0 | 0 |

The 15 deferred names are the 7 `WDG_` names, 7 of the `SBG_` names that the
files set, and `MAV4_OPTIONS`. `MAV4_OPTIONS` exists only after
`SERIAL4_PROTOCOL` is set and the autopilot reboots. This is the reason for
the two-pass load in docs/02.

Each combination also passed: zero PARAM_SET readback mismatches, all 19
script parameters present, no Lua or configuration error text after the
final boot.

## 4. Lua scripts in SITL

### 4.1 Start (`lua_boot`)

```
STATUSTEXT: WDG: companion watchdog ready sys 1 comp 191
STATUSTEXT: SBG: battery guard ready, LiPo 4S
```

- All 19 script parameters registered.
- Zero Lua error text in 15 s, in STATUSTEXT and in the SITL output.
- Negative control: a script with a syntax error gives
  `Lua: Error: ./scripts/broken_on_purpose.lua:1: unexpected symbol near '='`.
  The check can see an error when there is one.

### 4.2 Companion watchdog (`watchdog`)

The vehicle hovers in GUIDED at 4.6 m. A test client sends the companion
HEARTBEAT (system 1, component 191) at 1 Hz into SERIAL2.
`WDG_TIMEOUT_MS` is 1500.

| Step | Result |
| --- | --- |
| 8 s in GUIDED with the heartbeat | No trip |
| Heartbeat stopped | `WDG: companion lost 1.6 s, GUIDED to LOITER` (severity 4). Mode LOITER 1.59 s after the last heartbeat. Limit of the assertion: more than 1.5 s, 2.5 s maximum |
| 6 s later | Still LOITER, armed, in flight. Exactly one watchdog message |
| Heartbeat back, GUIDED selected again | `WDG: companion heartbeat back`. 5 s without a trip |
| Heartbeat stopped, pilot selects ALT_HOLD in 0.5 s | ALT_HOLD kept for 5 s. No watchdog mode change outside GUIDED |
| GUIDED entered with no companion | `WDG: companion lost 7.0 s, GUIDED to LOITER`, 1.53 s after the entry. One switch |
| Pack lowered to 14.31 V (`BATT_LOW_VOLT` 14.4), heartbeat stopped | `WDG: companion lost 1.6 s, low batt, LAND` (severity 2). Mode LAND 1.57 s after the last heartbeat |
| Landing | Mode stayed LAND until touchdown. Autopilot texts: `Battery 1 is low 14.32V used 226 mAh`, `Battery Failsafe - Continuing Landing` |

Zero Lua errors in the scenario.

### 4.3 Smart battery guard (`battery`)

The vehicle hovers in GUIDED. The test sets the resting voltage and the
resistance of the simulated pack. The script sees only the measured voltage
and current.

LiPo profile (`SBG_CHEM` 0, `SBG_RES_MOHM` 28):

| Resting pack | Measured | Current | Script resting estimate | `SBG_PCT` | Message |
| --- | --- | --- | --- | --- | --- |
| 16.60 V | 16.14 V | 16.4 A | 4.150 V/cell | 95 | none |
| 15.40 V | 14.90 V | 17.8 A | 3.855 V/cell | 60 | none |
| 14.84 V | 14.32 V | 18.5 A | 3.713 V/cell | 16 | `SBG: reserve warning 17%, rest 3.72 V/cell` |
| 14.60 V | 14.07 V | 18.8 A | 3.651 V/cell | 8 | `SBG: reserve CRITICAL 8%, rest 3.66 V/cell` |

Li-ion profile (`SBG_CHEM` 1, `SBG_RES_MOHM` 72):

| Resting pack | Measured | Current | Script resting estimate | `SBG_PCT` | Message |
| --- | --- | --- | --- | --- | --- |
| 16.60 V | 15.36 V | 17.2 A | 4.150 V/cell | 95 | none |
| 14.60 V | 13.15 V | 20.2 A | 3.659 V/cell | 36 | none |
| 13.90 V | 12.36 V | 21.4 A | 3.478 V/cell | 13 | `SBG: reserve warning 15%, rest 3.50 V/cell` |
| 13.50 V | 11.89 V | 22.3 A | 3.377 V/cell | 7 | `SBG: reserve CRITICAL 8%, rest 3.40 V/cell` |

The percent in a message is the value at the moment the level was crossed.
The `SBG_PCT` column is the value some seconds later.

| Other assertion | LiPo | Li-ion |
| --- | --- | --- |
| Resting estimate within 0.10 V of the true pack value, each step | Yes (largest error 0.02 V) | Yes (largest error 0.03 V) |
| Largest load sag in the run | 0.53 V | 1.61 V |
| Sag alert with a lowered `SBG_SAG_MV` | `SBG: sag 0.12 V/cell at 16 A, pack stressed` | `SBG: sag 0.31 V/cell at 17 A, pack stressed` |
| Load from 265 W to 374 W (`SIM_FRM_REF_AMP` 17 to 24) | `SBG: high load 137% of hover, reserve x1.37` | The same text, then `SBG: reserve warning 26%, rest 3.59 V/cell` |
| Load removed | `SBG: load back to normal` | `SBG: load back to normal` |
| Lua errors | 0 | 0 |

Chemistry comparison: the same 14.60 V resting pack gives 8 percent
(critical) on the LiPo curve and 36 percent (no alert) on the Li-ion curve.

The simulated pack is a voltage source with a series resistance. The test
proves the arithmetic and the logic of the script. It does not prove that
the curves and the resistance values agree with the real packs.

### 4.4 Indoor profile (`indoor`)

| Step | Result |
| --- | --- |
| No GPS (`GPS1_TYPE` 0, simulated GPS off) | No GPS_RAW_INT message |
| Rangefinder reads below `RNGFND1_MIN` on the ground | Arm in LOITER refused |
| Rangefinder reads 0.12 m on the ground | Arm in LOITER accepted, altitude fence on |
| 25 s of full climb demand | Peak height 2.40 m. Limit 2.50 m |
| 15 s LOITER with no stick input, optical flow only | Drift 0.19 m |
| End | Still LOITER and armed, no EKF or fence failsafe, zero Lua errors |

## 5. Preflight tool against live SITL (`preflight`)

A test client feeds DISTANCE_SENSOR and OPTICAL_FLOW into SERIAL4 as the
MTF-01P does. The tool connects to `tcp:127.0.0.1:5762`. The profile is
base + zeee + outdoor + opendroneid with a SITL overlay: 176 parameters.

| Run | Exit code | Verdict | Checks |
| --- | --- | --- | --- |
| `--sitl` | 0 | PASS | 11 PASS, 2 WARN, 0 FAIL |
| `--sitl` with two faults: `FENCE_RADIUS` 80 on the vehicle, sensor feed stopped | 1 | FAIL | 7 PASS, 1 WARN, 4 FAIL |
| `--non-interactive` | 2 | INCOMPLETE | Switch transitions NOT DONE |

Run 1:

- 176 of 176 profile parameters match.
- 13 of 13 switch positions verified (arm, 6 flight modes, Motor Emergency
  Stop, EKF source), in 16 steps.
- RC loss detected and recovered.
- Rangefinder: 10 messages, facing down. Optical flow: 10 messages.
- Geofence: enabled 1, type 7, radius 60 m, altitude 35 m.
- The 2 warnings are correct: the firmware is 4.8.0-dev, and only the
  hardware safety switch blocks arming.
- The report is marked as not valid for a flight sign-off.

Run 2: the tool reports `FENCE_RADIUS: vehicle 80, profile 60`, 0
DISTANCE_SENSOR messages, 0 optical flow messages, and 2 unhealthy sensors
in the pre-arm check.

Run 3: the tool sends no RC override. RC link is a WARN, because the channel
values do not come from a receiver.

Example reports of the three runs: `sample_signoff/`.

`--interactive` was tested only against the simulated vehicle of
`tests/fake_vehicle.py` (57 offline tests), not against SITL and not with a
real transmitter.

## 6. Tests

| File | Tests | Subject |
| --- | --- | --- |
| `tests/test_params.py` | 61 | File format, names and ranges against the metadata, old names |
| `tests/test_profiles.py` | 83 | Profile combinations, audit values, overlays |
| `tests/test_rc.py` | 52 | Switch bands and mode positions |
| `tests/test_checks.py` | 65 | Each check function |
| `tests/test_report.py` | 9 | Markdown and JSON sign-off |
| `tests/test_cli_offline.py` | 57 | The tool against a simulated vehicle, read-only guarantee |
| `tests/test_lua_static.py` | 12 | Script bindings against `docs.lua` |
| `tests/test_lua_logic.py` | 81 | Script logic in Lua 5.3 with stand-in bindings |
| `tests/test_docs.py` | 35 | Names and values in the documents against the profiles |
| `tests/test_hygiene.py` | 50 | Em dash and private data guardrails, no git remote |
| `tests/test_sitl_integration.py` | 6 | The six SITL scenarios |
| Total | 511 | |

## 7. Hygiene

| Check | Result |
| --- | --- |
| U+2014 in the files and in the commit messages | 0 |
| E-mail, phone, home directory, street address, FTN, registration patterns | 0 findings |
| Local deny list of private names (given in an environment variable, not stored) | 0 findings |
| `eeprom.bin`, `logs/`, `terrain/`, `signoffs/`, `.venv/`, `__pycache__` in git | 0 |
| Git remotes | none |

## 8. Physical Pixhawk 6C USB bench run (2026-12-14)

Transcript: `hw_bench_pixhawk6c_20261214.txt`.

Scope: bare Holybro Pixhawk 6C (`VID_3162 PID_0053`, `board_type 56`) on USB-C
with an 8 GB microSD card, zero battery, zero motors, zero propellers, and zero
external sensors.

| Check | Result |
| --- | --- |
| Firmware flashed and verified | `ArduCopter 4.7.3-official (d9c5097c)` (`AUTOPILOT_VERSION` PASS) |
| Lua scripts deployed via MAVFTP | `/APM/scripts/companion_watchdog.lua` (10,318 B), `/APM/scripts/smart_battery_guard.lua` (15,646 B) |
| Two-pass profile load (`base + zeee + outdoor`) | Pass 1: 145/165 (20 deferred); Pass 2: 165/165, 0 deferred |
| `x500-preflight` profile check | `PASS`: 165 of 165 profile parameters match |
| `x500-preflight` geofence & failsafes | `PASS`: geofence enabled (60 m / 35 m), radio/GCS/EKF/battery/script failsafes active |
| Cold-reboot Lua boot banners | `WDG: companion watchdog ready sys 1 comp 191`, `SBG: battery guard ready, LiPo 4S`, 0 Lua errors |
| Live `smart_battery_guard.lua` telemetry | `NAMED_VALUE_FLOAT`: `SBG_PCT=0.0`, `SBG_VREST=0.077`, `SBG_LOAD=100.0`; critical low-cell alert fired on USB-only power |
| Dual-IMU EKF3 alignment | `EKF3 IMU0` + `IMU1` tilt and `MAG0` yaw alignment complete (`attitude, velocity_horiz, velocity_vert, pos_vert_abs, const_pos_mode`) |
| Unattached subsystems (fail-closed) | MTF-01P, ELRS RC, GPS fix, calibration, and 4S pack voltage honestly reported FAIL/SKIP/WARN on bare USB |

### 8.1 Wireless 915 MHz SiK Radio V3 + Holybro M10 V2 GPS bench run (2026-12-14)

Transcript: `hw_bench_sik915_m10gps_20261214.txt`.

| Check | Result |
| --- | --- |
| Holybro M10 V2 GPS on `GPS1` | Auto-detected by ArduCopter 4.7.3 (`GPS 1: u-blox saving config`), 12 live `GPS_RAW_INT` frames in 6 s (indoor `No Fix` expected) |
| Dual magnetometers detected | `COMPASS_DEV_ID=658953` (external M10 V2 compass) + `COMPASS_DEV_ID2=658433` (internal Pixhawk 6C compass) |
| Holybro SiK Telemetry Radio V3 (`TELEM1` @ 57600) | RF link locked (solid green both sides); 98 live `ATTITUDE` frames + 6 `HEARTBEAT` frames + live `SBG_*` `NAMED_VALUE_FLOAT` received wirelessly over 915 MHz (`COM7:57600`) |

### 8.2 Raspberry Pi 5 (8 GB) + Hailo-8 AI HAT+ (26 TOPS) companion bring-up (2026-12-14)

Transcript: `hw_bench_pi5_hailo8_20261214.txt`.

| Check | Result |
| --- | --- |
| Companion compute & OS | Raspberry Pi 5 Model B Rev 1.1 (8 GB RAM), Debian 13 (trixie) 64-bit (`6.18.65+rpt-rpi-2712`), Official Active Cooler |
| Hailo-8 PCIe Gen 3 enumeration | `Hailo Technologies Ltd. Hailo-8 AI Processor [1e60:2864]` at `8.0 GT/s PCIe x1`, `/dev/hailo0` active |
| `hailortcli fw-control identify` | `PASS`: Board `Hailo-8`, Architecture `HAILO8`, Firmware `4.23.0`, `hailo-all 5.1.1` |
| Live YOLOv8s inference (`yolov8s_h8.hef`) | **304.02 FPS** streaming (3,042 frames in 10 s, 2988.67 Mbit/s send / 2969.99 Mbit/s recv); **6.66 ms** HW latency (521 frames in 5 s) |
| Thermals & power finding | `35.6 C` idle -> `43.3 C` post-benchmark; `throttled=0x0` at idle, `0x50000` historical under-voltage under 304 FPS burst on 5 V / 3 A bench USB-C brick (confirms need for 5 V / 5 A Pololu carrier rail) |

### 8.3 OV9281 Global Shutter CSI Camera + live Hailo-8 vision pipeline (2026-12-14)

Transcript: `hw_bench_ov9281_hailo8_20261214.txt`.

| Check | Result |
| --- | --- |
| OV9281 CSI-2 bring-up (`CAM/DISP 1`) | Detected via `dtoverlay=ov9281` (`ov9281@60`, `800 Mbps` CSI-2 link, `1280x800 10-bit MONO` up to `143.66 fps` R8 / `309.79 fps` 640x400) |
| Live global-shutter capture | `348` frames in 3.0 s (`~116 FPS`) at `1280x800`; clean monochrome scene verified visually (`min=6, max=224, mean=122.83` in continuous stream; documented single-shot mode-switch frame-0 blanking quirk) |
| Live OV9281 -> Hailo-8 YOLOv8 pipeline | `112` frames processed in 4.0 s with `0` dropped frames (`rpicam-hello` + `hailo_yolov8_inference.json`, `640x640` lores into Hailo-8), SoC at `40.6 C` |

### 8.4 MicoAir MTF-01P (12 m Laser LiDAR + Optical Flow) on Pixhawk 6C `GPS2` (2026-12-14)

Transcript: `hw_bench_mtf01p_20261214.txt`.

| Check | Result |
| --- | --- |
| Port & profile match | `GPS2` (`SERIAL4_PROTOCOL=1`, `SERIAL4_BAUD=115`, `RNGFND1_TYPE=10`, `FLOW_TYPE=5`), plug-and-play with zero parameter changes |
| Static ceiling baseline (6 s) | `59` live `DISTANCE_SENSOR` / `RANGEFINDER` frames at `1.94` to `1.96 m` (bounds `0.08` to `12.0 m`); `58` `OPTICAL_FLOW` frames (`0, 0`, quality `27` to `29`) |
| Dynamic hand-pass verification (6 s) | `62` live `RANGEFINDER` frames cleanly tracking hand passes between `0.32 m` and `1.97 m`; `61` `OPTICAL_FLOW` frames with quality up to `72` and signed `flow_y` motion (`-1` / `+1`) |

### 8.5 Holybro Remote ID Module (SKU 21514) on Pixhawk 6C `CAN1` DroneCAN (2026-12-14)

Transcript: `hw_bench_remoteid_can1_20261214.txt`.

| Check | Result |
| --- | --- |
| DroneCAN bus bring-up (`CAN1`) | `CAN_P1_DRIVER=1`, `CAN_D1_PROTOCOL=1`, `CAN_D1_UC_NODE=10`; dynamic node allocation assigned node `125` to the Holybro Remote ID module |
| Live `uavcan.protocol.GetNodeInfo` | `67`-byte response from node `125`: `ArduPilot RemoteIDModule` |
| Live `NodeStatus` & `RemoteID` frames (5 s) | `5` `NodeStatus` (`341`) frames (`uptime_s=33..37`, `health=0 OK`, `mode=0 OPERATIONAL`) + `30` `dronecan.remoteid.ArmStatus` (`20035`) frames |

## 9. Still not verified

- OpenDroneID firmware build (`DID_*` parameters) and UAS/Operator ID provisioning for the Pixhawk 6C (`docs/04` commands not yet run).
- Carrier board power stages, Raspberry Pi 5 to Pixhawk 6C `TELEM2` UART link, ELRS receiver, and real transmitter switches.
- Outdoor GPS fix, compass/accelerometer calibration, and battery discharge curves under real 4S load.
- First hover and flight tests.

## 10. Threat boundary of the MAVLink link

What the preflight tool can and cannot prove about who sent a frame:

- On an unsigned MAVLink link the system and component IDs of a frame are
  its only sender identity. Any device on the link (a companion computer, a
  second radio, a ground station, a router) can send frames with the IDs of
  the autopilot. The tool cannot tell those frames from real ones.
- The tool locks onto the first autopilot heartbeat and drops every frame
  of another sender. A second autopilot heartbeat fails the link check.
- For the locked sender the tool counts packet sequence numbers that repeat
  or go back, and `time_boot_ms` values that go back in each message type.
  Either fails the link check. This finds a careless second sender, a
  routing loop that duplicates frames, or a reboot during the run. It does
  not find a sender that controls the link and keeps the sequence and the
  time stamps in step.
- The report records whether the frames carried a MAVLink 2 signature
  (`link_security` in the JSON, and a note in the Markdown), from the signed
  flag in the frame header (bit 0 of `incompat_flags`). pymavlink's
  `get_signed()` is true only after a check with a key, so the tool does not
  use it. The tool holds no signing key, so it never verifies a signature,
  and the report says so (`signatures_verified: false`). It never claims an
  authenticated sender.
- Only MAVLink 2 signing with a key on the autopilot and on the ground side
  authenticates the sender. Until that is set up, a bench sign-off assumes
  that nothing else on the link is hostile.
