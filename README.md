# X500 V2 Bring-Up and Safety Pack

[![CI](https://github.com/CollinCraig/x500-v2-bringup/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/x500-v2-bringup/actions/workflows/ci.yml)

Parameter profiles, two Lua safety scripts, a props-off preflight tool and
bring-up procedures for a Holybro X500 V2 with a Pixhawk 6C and a Raspberry
Pi 5 companion, on ArduCopter 4.7.x.

The parameter profiles were checked against ArduCopter 4.7.2 metadata,
exercised across six scenarios in ArduCopter 4.8.0-dev SITL, and verified on a
physical Holybro Pixhawk 6C over USB running official ArduCopter 4.7.3
(`165/165` profile parameters matched, both Lua safety scripts booted cleanly
with live `NAMED_VALUE_FLOAT` telemetry and zero Lua errors). That hardware
check used the earlier 165-parameter profile and the earlier scripts. The
profile now has 166 parameters (`WDG_CHAN`, and LAND on position 5 indoors)
and both scripts changed, so load them and run `x500-preflight` again.
Carrier power, RF link, sensor calibration, and first flight remain pending.
Keep the propellers OFF for all bench work.

## Hardware

| Part | Item | Autopilot port |
| --- | --- | --- |
| Airframe | Holybro X500 V2 ARF: 2216-920KV motors, 1045 propellers, 20 A BLHeli_S ESCs | I/O PWM OUT 1 to 4 |
| Autopilot | Holybro Pixhawk 6C | |
| Power monitor | Holybro PM02 V3 | POWER1 |
| GPS | Holybro M10 V2 | GPS1 (SERIAL3) |
| Telemetry | SiK radio, 57600 baud | TELEM1 (SERIAL1) |
| Companion | Raspberry Pi 5 8 GB, AI HAT+ (Hailo-8), OV9281 camera, Rev 1.1 carrier | TELEM2 (SERIAL2), 921600 baud |
| Flow and range | MicoAir MTF-01P through the carrier (J4, J5 shunts 3-5 and 4-6, J6) | GPS2 (SERIAL4) |
| RC | RadioMaster Pocket ELRS 2.4 GHz with an RP1 V2 receiver, CRSF | TELEM3 (SERIAL5) |
| Remote ID | Holybro Remote ID module, SKU 21514, DroneCAN | CAN1 |
| Batteries | Zeee 4S 3300 mAh LiPo, or Auline 4S 4500 mAh Li-ion (21700) | |

## Contents

| Path | Content |
| --- | --- |
| `params/` | Six `.param` files: one base, two batteries, two environments, OpenDroneID. `MANIFEST.sha256` holds their hashes |
| `scripts/` | `companion_watchdog.lua`, `smart_battery_guard.lua` and their README |
| `preflight_cli/` | `x500-preflight`: props-off bench check over MAVLink with a Markdown and JSON sign-off |
| `docs/` | Six procedures: power bring-up, motors and calibration, first flights, OpenDroneID, radio, parameter versions |
| `tools/` | Parameter validator, SITL harness and scenarios, hygiene check |
| `tests/` | Unit tests, Lua logic tests, offline CLI tests, SITL integration tests |
| `data/` | ArduCopter 4.7.2 parameter metadata (names and limits) |
| `verification/` | Transcripts of the SITL runs and example sign-off reports |

## Procedures

Do them in this order.

1. [Smoke stopper and power bring-up](docs/01-smoke-stopper-and-power-bringup.md)
2. [Motor order and calibration](docs/02-motor-order-and-calibration.md)
3. [Day 1 tether and hover card](docs/03-day1-tether-and-hover-card.md)
4. [OpenDroneID build and flash](docs/04-opendroneid-build-and-flash.md)
5. [RadioMaster Pocket ELRS set-up](docs/05-radiomaster-pocket-elrs-setup.md)
6. [Parameter version map](docs/06-param-version-map.md)

## Parameter profiles

Load in this order, write, reboot, then load the same files again:

1. `params/x500_v2_base.param`
2. `params/battery_zeee_4s_3300_lipo.param` or
   `params/battery_auline_4s_4500_liion.param`
3. `params/env_outdoor_dbrca.param` (geofence 60 m radius, 35 m altitude) or
   `params/env_indoor_cage.param` (no GPS, optical flow, 2.5 m height limit)
4. `params/opendroneid_template.param` (only with an OpenDroneID firmware)

Each line is `PARAM_NAME,VALUE`. There are no comments at the end of a line.
Calibration results are not in the files.

Check the files against the metadata:

```
python3 tools/validate_params.py
```

## Lua scripts

Copy both scripts to `/APM/scripts/` on the autopilot SD card. Set
`SCR_ENABLE,1` and reboot. See [scripts/README.md](scripts/README.md) for each
parameter.

| Script | Behaviour |
| --- | --- |
| `companion_watchdog.lua` | In GUIDED, no heartbeat from the Pi on TELEM2 for more than 1.5 s: LOITER. With a low battery, or no valid battery voltage: LAND |
| `smart_battery_guard.lua` | Reserve warning at 20 percent and critical at 10 percent, corrected for load sag, with separate LiPo and Li-ion curves. A sustained loaded cell floor lands. Invalid battery data and a wrong cell count are reported |

In GUIDED, keep the throttle stick in the centre. The watchdog gives control
to LOITER, and LOITER uses the stick position that it finds.

## Preflight tool

Python 3.10 or newer.

```
pip install -e ".[test]"
```

Examples:

```
x500-preflight --connect /dev/ttyACM0 --battery zeee --env outdoor --opendroneid --interactive
x500-preflight --connect COM7:57600 --battery auline --env outdoor --interactive
x500-preflight --connect udpin:0.0.0.0:14550 --battery zeee --env indoor --non-interactive
x500-preflight --connect tcp:127.0.0.1:5760 --battery zeee --env outdoor --sitl --props-off
```

| Option | Function |
| --- | --- |
| `--connect` | Serial port (USB or SiK radio, with an optional `:baud`), `udpin:`, `udpout:` or `tcp:` endpoint |
| `--battery auline` or `zeee` | Battery file that the vehicle must have |
| `--env outdoor` or `indoor` | Environment file that the vehicle must have |
| `--opendroneid` | Also expect `opendroneid_template.param` |
| `--profile-base FILE`, `--params-dir DIR` | A different base file or profile directory. The report is then not a flight sign-off, and it FAILS if a safety setting is weaker than in `params/` |
| `--extra-overlay FILE` | Extra file loaded last (test rigs, simulators). The report is then not a flight sign-off |
| `--interactive` | Tells you which switch to move, and checks each position |
| `--non-interactive` | No prompts. The switch test and the RC loss test are reported as NOT DONE |
| `--skip-rc-loss` | Leaves out the transmitter-off test. It is reported as NOT DONE: the run is INCOMPLETE and not a flight sign-off |
| `--sitl` | Simulator only. The tool sends RC overrides. Refused on a port that is not a loopback endpoint, and refused before the first override unless the vehicle shows the ArduPilot SITL fingerprint (`SIM_SPEEDUP`, `SIM_ENGINE_MUL`, `SIM_GPS1_TYPE` (SIM_GPS_TYPE on older builds), and 20 or more `SIM_*` parameters) and you type PROPS OFF at a terminal |
| `--props-off` | With `--sitl`: confirms that no propeller is fitted, in place of the typed PROPS OFF |
| `--out-dir DIR` | Report directory. Default: `./signoffs/` (ignored by git) |

Checks: profile files (SHA-256 against `params/MANIFEST.sha256`), firmware
version, each parameter of the selected profile, calibration state, MTF-01P
rangefinder and optical flow messages, RC link (from the receiver, not from
RC overrides), 13 switch positions (arm, 6 flight modes, Motor Emergency
Stop, EKF source), RC loss, EKF status, pre-arm state (two runs of the
pre-arm checks), geofence, failsafes, Lua scripts (no fault message, both
alive counters running, no NaN in any script value), battery voltage,
parameters unchanged at the end of the run, the link still alive at the
end, and the vehicle disarmed for the whole run (no armed heartbeat and no
"Arming motors" notice at any time, also one sent before the first
heartbeat or split over MAVLink 2 STATUSTEXT chunks). A vehicle that
reported ARMED is never asked to arm, never gets the emergency stop at RUN
and never gets the transmitter-off test.

The tool listens only to the autopilot it locked onto (system and component
ID of the first autopilot heartbeat). Messages from other senders are
counted in the report and never used. A second autopilot on the link, a
packet sequence number that repeats or goes back, or a `time_boot_ms` that
goes back fails the link check. Each check asks for a fresh copy of
the message it needs. If none arrives within 3 s, or the last autopilot
heartbeat is older than 3 s, the check FAILS: a copy from earlier in the run
is never used.

The end of the run is read before it is graded: the tool reads what is
still on the way, asks for fresh status, reads every safety parameter
again, reads what is queued once more and asks for a last status. The last
request of the run is a MAVLink TIMESYNC challenge with a random nonce made
after every other reading; ArduCopter echoes it, and an autopilot heartbeat
must arrive after the echo. A vehicle that is gone cannot echo a nonce made
after it went, whatever is still queued on the link. The RC loss test uses
the same challenge after each prompt, so status frames queued before the
transmitter went off are never the loss. A parameter that changed during
the run, even one that changed back inside one receive batch of the
download, fails. The JSON report is strict JSON: a NaN or infinite value is
written as the string `"NaN"`, `"Infinity"` or `"-Infinity"`.

On an unsigned MAVLink link the system and component IDs are the only
sender identity, and any device on the link can forge them. The report
says whether the frames carried a MAVLink 2 signature (the signed flag in
the frame header); the tool holds no key and never verifies one. See the threat boundary in
`verification/VERIFICATION.md`.

A report is a flight sign-off only if `valid_for_flight_signoff` is true in
the JSON: verdict PASS, every mandatory check present and done (an empty or
partial report never is one), an `--interactive` run, the canonical profile
files, no extra overlay, no simulator (no `--sitl`, and no vehicle with
`SIM_*` parameters). Otherwise the Markdown report starts with the reasons,
and the JSON lists them in `signoff_blockers`.

The tool only reads from the vehicle (it also sends TIMESYNC requests, which
ArduPilot only echoes). It does not set parameters and it does not arm. The arm switch is tested with the Motor Emergency Stop on, so the
vehicle cannot arm during the test.

| Exit code | Meaning |
| --- | --- |
| 0 | PASS |
| 1 | FAIL |
| 2 | INCOMPLETE: a necessary step was not done |
| 3 | Usage or link error, or `--sitl` refused (not a simulator, or propellers not confirmed off) |

Each run writes `bench-signoff-<UTC time>-<battery>-<env>.md` and `.json`.

## Verification

```
python3 tools/validate_params.py
python3 tools/profile_manifest.py
python3 -m pytest
python3 tools/hygiene_check.py
```

After any change to a file in `params/`, write the manifest again in the
same commit: `python3 tools/profile_manifest.py --write`.

The SITL tests need an ArduCopter SITL binary. Without it, pytest skips them.

```
export ARDUPILOT_SITL_BIN=<ardupilot tree>/build/sitl/bin/arducopter
python3 tools/verify_sitl.py all
python3 -m pytest -m sitl
```

Results of the last full run are in
[verification/VERIFICATION.md](verification/VERIFICATION.md).

## Known limits

- The SITL binary that was used is ArduCopter V4.8.0-dev, not 4.7.2. All
  profile names exist in both. See docs/06.
- The battery curves and pack resistances are typical values, not
  measurements of these packs.
- The switch names of the RadioMaster Pocket and the parameter names inside
  the Remote ID module were not confirmed on hardware.
- A simulator cannot prove wiring, sensor mounting or radio behaviour. Do the
  bench procedures.

## License

MIT for the code and documents of this repository. See [LICENSE](LICENSE).

`data/arducopter_4_7_2_param_metadata.json` holds parameter names and limits
from the ArduPilot project (GPL-3.0-or-later). See [data/README.md](data/README.md).
The Lua scripts use the ArduPilot scripting interface and run only on
ArduPilot.
