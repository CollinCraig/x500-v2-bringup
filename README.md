# X500 V2 Bring-Up and Safety Pack

[![CI](https://github.com/CollinCraig/x500-v2-bringup/actions/workflows/ci.yml/badge.svg)](https://github.com/CollinCraig/x500-v2-bringup/actions/workflows/ci.yml)

Parameter profiles, two on-board Lua safety scripts, a props-off preflight
tool and bench procedures for bringing up a Holybro X500 V2 with a Pixhawk
6C and a Raspberry Pi 5 companion on ArduCopter 4.7.x.

![x500-v2-bringup: hashed parameter profiles, the x500-preflight bench gate and two on-board Lua scripts](docs/assets/x500-v2-bringup-preview.png)

The pipeline has three layers:

1. **Profiles.** Six `.param` files, hashed in `params/MANIFEST.sha256` and
   checked against the ArduCopter 4.7.2 parameter metadata.
2. **Bench gate.** `x500-preflight` connects over MAVLink with the props off,
   checks the profile, switches, failsafes and scripts, and writes a
   Markdown and JSON sign-off. It sends no arm command and no parameter write.
3. **On the autopilot.** `companion_watchdog.lua` and
   `smart_battery_guard.lua` watch the companion link and the battery in
   flight.

## Status

The airframe is unflown. Everything below is offline, simulator or bench
work with the propellers off.

- **Offline.** The profiles validate against the ArduCopter 4.7.2 metadata,
  their hashes match the manifest, and the test suite runs in CI
  (`pytest -m "not sitl"`).
- **Bare Pixhawk 6C on USB, ArduCopter 4.7.3.** The profile read back as
  expected and both Lua scripts booted without errors.
  [VERIFICATION.md](verification/VERIFICATION.md) section 8.
- **Sensors and links, one at a time on the bench.** SiK radio, M10 GPS,
  MTF-01P, Remote ID on CAN1, and the Pi 5 with the Hailo-8 and OV9281.
  VERIFICATION.md sections 8.1 to 8.5.
- **SITL.** The failsafe scenarios passed on 2026-12-08. VERIFICATION.md
  section 2.

That hardware check used an earlier profile and earlier scripts. Since then
the profile gained `WDG_CHAN` and moved LAND to switch position 5 indoors,
the scripts changed, and the SITL scenarios have not been run again since
the safety hardening. Load the new files and run `x500-preflight` again
before relying on either.

Still pending: carrier power, the Pi to Pixhawk UART on TELEM2, the ELRS
receiver and real transmitter switches, outdoor GPS fix, calibration,
battery curves under load, the OpenDroneID build and the first hover.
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

## What's in the repo

| Path | Content |
| --- | --- |
| `params/` | Six `.param` files: one base, two batteries, two environments, OpenDroneID. `MANIFEST.sha256` holds their hashes |
| `scripts/` | `companion_watchdog.lua`, `smart_battery_guard.lua` and their README |
| `preflight_cli/` | `x500-preflight`: props-off bench check over MAVLink with a Markdown and JSON sign-off |
| `docs/` | Six procedures, plus the [preflight reference](docs/REFERENCE.md) |
| `tools/` | Parameter validator, SITL harness and scenarios, hygiene check |
| `tests/` | Unit tests, Lua logic tests, offline CLI tests, SITL integration tests |
| `data/` | ArduCopter 4.7.2 parameter metadata (names and limits) |
| `verification/` | SITL and hardware bench transcripts, example sign-off reports |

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
4. `params/opendroneid_template.param` (only with an OpenDroneID firmware;
   needed for an outdoor flight sign-off)

Each line is `PARAM_NAME,VALUE`, with no comment at the end of a line.
Calibration results are not in the files. To check the files against the
metadata:

```
python3 tools/validate_params.py
```

## Lua scripts

Copy both scripts to `/APM/scripts/` on the autopilot SD card, set
`SCR_ENABLE,1` and reboot. [scripts/README.md](scripts/README.md) covers each
parameter.

| Script | Behaviour |
| --- | --- |
| `companion_watchdog.lua` | In GUIDED, no heartbeat from the Pi on TELEM2 for more than 1.5 s: LOITER. With a low battery, or no valid battery voltage: LAND |
| `smart_battery_guard.lua` | Reserve warning at 20 percent and critical at 10 percent, corrected for load sag, with separate LiPo and Li-ion curves. A sustained loaded cell floor lands. Invalid battery data and a wrong cell count are reported |

In GUIDED, keep the throttle stick in the centre. The watchdog hands control
to LOITER, and LOITER uses whatever stick position it finds.

## Preflight tool

Needs Python 3.10 or newer.

```
pip install -e ".[test]"
x500-preflight --connect COM7:57600 --battery zeee --env outdoor --interactive
```

More examples:

```
x500-preflight --connect /dev/ttyACM0 --battery zeee --env outdoor --opendroneid --interactive
x500-preflight --connect udpin:0.0.0.0:14550 --battery zeee --env indoor --non-interactive
x500-preflight --connect tcp:127.0.0.1:5760 --battery zeee --env outdoor --sitl --props-off
```

What a run gives you:

- **Profile and firmware.** File hashes against the manifest, firmware
  version, every parameter of the selected profile, calibration state.
- **Links and sensors.** RC from the receiver (not from overrides), MTF-01P
  rangefinder and flow, EKF status, geofence, failsafes, battery voltage.
- **Switches and RC loss.** 13 switch positions with `--interactive`, then a
  transmitter-off test. The arm switch is only moved with the Motor
  Emergency Stop on.
- **Disarmed for the whole run.** Any armed heartbeat or "Arming motors"
  notice fails the run.
- **A live end.** The last request is a `TIMESYNC` challenge with a fresh
  nonce, so a vehicle that dropped off the link cannot pass on queued frames.

A report is a flight sign-off only when `valid_for_flight_signoff` is true
in the JSON. A simulator run, an extra overlay, a custom profile, a
`--non-interactive` run or an `--env outdoor` run without `--opendroneid`
never is one, and the report lists the reasons.

On an unsigned MAVLink link the system and component IDs are the only
sender identity, and any device on the link can forge them. The tool locks
onto the first autopilot it sees and records whether frames were signed,
but holds no key and verifies no signature.

The full option table, exit codes and grading rules are in
[docs/REFERENCE.md](docs/REFERENCE.md).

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

[verification/VERIFICATION.md](verification/VERIFICATION.md) records
selected runs, not every run: the SITL scenarios of 2026-12-08 and the
hardware bench checks of 2026-12-14, with their transcripts in
`verification/`, plus summaries of later offline test runs and a list of
what is still not verified.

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
