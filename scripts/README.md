# Lua safety scripts

Two scripts for ArduCopter 4.7.x on the Pixhawk 6C.

| Script | Function |
| --- | --- |
| `companion_watchdog.lua` | Takes the vehicle out of GUIDED when the companion computer stops its heartbeat |
| `smart_battery_guard.lua` | Battery reserve warning that corrects for load sag, for LiPo and Li-ion packs |

The scripts add to the ArduPilot failsafes. They do not replace them. Keep
`FS_THR_ENABLE`, `FS_GCS_ENABLE`, `BATT_FS_LOW_ACT` and `BATT_FS_CRT_ACT` set.

## Deploy

1. Remove the SD card from the Pixhawk 6C, or use MAVFTP in the ground
   station.
2. Copy both `.lua` files to `/APM/scripts/` on the SD card.
3. Set these parameters (they are in `params/x500_v2_base.param`):

| Parameter | Value | Function |
| --- | --- | --- |
| `SCR_ENABLE` | 1 | Lua scripting on. Reboot after the change |
| `SCR_HEAP_SIZE` | 204800 | Memory for the scripts, in bytes |
| `SCR_VM_I_COUNT` | 10000 | Instructions for each script run |

4. Reboot the autopilot.
5. Make sure that these two messages show:

```
WDG: companion watchdog ready sys 1 comp 191
SBG: battery guard ready, LiPo 4S
```

6. Load the parameter files a second time. The `WDG_` and `SBG_` parameters
   exist only after the scripts have run one time.

If a script has an error, the autopilot shows `Lua: Error: ...` with the file
name and the line. `x500-preflight` reports a missing `WDG_ENABLE` or
`SBG_ENABLE` as a failure. It also fails on any `Lua:`, `Scripting:` or
`internal error` message during the run.

Each script sends a counter once each second as NAMED_VALUE_FLOAT:
`WDG_ALIVE` and `SBG_ALIVE`. `x500-preflight` fails if a counter is missing,
does not advance, goes backwards, or has not risen above its highest value
in the last 3 s of the run (a repeated value such as 1, 2, 2, 2 is a frozen
script, not an advance). A script from before these counters (or a script
that stopped) therefore fails the check: copy the scripts of this
repository again.

Both scripts treat a parameter that is NaN or infinite as not set, and a
whole-number parameter (channel, ID, mode, cell count, action, switch) only
as an exact whole number: 1.9999999 is not 2, and is not floored to 1. The
preflight tool compares the same parameters exactly (the script integer
list in `preflight_cli/params.py`), so the tool and the
scripts never read a different channel or mode from one value.

Each script uses one parameter table key (150 and 151). Do not run a second
script that uses the same key.

`companion_watchdog.lua` receives MAVLink messages (`mavlink:init(20, 1)`: a
queue of 20 messages, 1 message ID). ArduPilot makes this receive buffer one
time, for all scripts. If you add a different script that also calls
`mavlink:init`, make sure that the first call asks for sufficient space.

## USB bench test

A bench test of the watchdog with the Pi 5 connected to the Pixhawk 6C by
USB. Propellers OFF and no LiPo connected for the whole test.

Over USB the Pi is on MAVLink channel 0 (SERIAL0). The flight values
listen on channel 2 (TELEM2) and act only when armed. So for this test only,
two values change, and they must go back before any vehicle run.

1. Copy `companion_watchdog.lua` and `smart_battery_guard.lua` from this
   repository to `/APM/scripts/` on the SD card. Replace the old copies.
   Scripts from before 2026-12-16 have no `WDG_CHAN` and no alive counter.
2. Put the SD card back. Load the full profile in this order:
   `params/x500_v2_base.param`, the battery file, the environment file. It
   sets `SCR_ENABLE,1` and the script memory. Write, then reboot.
3. After that reboot, these two messages must show:
   `WDG: companion watchdog ready sys 1 comp 191` and
   `SBG: battery guard ready, LiPo 4S`. On an autopilot that never had
   `SBG_CHEM` set it says LiPo whatever the pack: the first load could not
   set `SBG_CHEM` yet, so the script uses its default 0 (LiPo). One that
   ran the older scripts shows the chemistry it already has.
   With no pack, these scripts send no other `SBG:` message while
   disarmed: a voltage under 5 V never enters the battery guard. If
   `SBG: cell 0.04 V under load, CRITICAL` shows, the 2026-12-14 script
   is still on the card: do step 1 again.
4. Load the same three files a second time. Write, then reboot. The new
   script parameters (`WDG_CHAN`, and on a first install all `SBG_` ones)
   exist only after the scripts have run once (step 3), so the first load
   cannot set them. The guard announces a changed chemistry at once, and
   again after every reboot, so after this reboot it must show
   `SBG: battery guard ready, LiPo 4S` with the Zeee settings, or
   `SBG: battery guard ready, Li-ion 4S` with the Auline settings.
5. The three files hold 166 different parameters (172 with
   `opendroneid_template.param`). The second load must write all of them
   with no error.
6. Bench values, for this USB test only: set `WDG_CHAN,0` and
   `WDG_ARMED_ONLY,0`. Write. No reboot is needed: the script reads both
   values every 100 ms.
7. Start the companion program on the Pi. It must send a HEARTBEAT at 5 Hz
   or faster (every 200 ms or less) as system 1, component 191. That is the
   rate mavguard needs in flight (500 ms companion timeout in
   `config/x500_v2.toml` of mavguard-rs), so a pass here also holds in the
   air.
8. Select GUIDED. The vehicle stays disarmed: ArduCopter accepts any mode
   while disarmed, also without a GPS position. Expect one message:
   `WDG: watching companion, timeout 1500 ms`.
9. Wait 10 s. Pass: the mode stays GUIDED and no `WDG: companion lost`
   message shows. If the watchdog acts here, the heartbeat does not arrive
   on channel 0 as system 1, component 191.
10. Stop the companion program on the Pi. Do not pull the USB cable: it can
    also be what powers the Pixhawk. Within 2 s expect the critical message
    `WDG: companion lost 1.6 s, low batt, LAND`, and the mode changes from
    GUIDED to LAND. The number of seconds can differ a little. It says
    `low batt` and LAND, not LOITER, because with no LiPo the script reads
    no valid battery voltage, and 2 s of invalid voltage counts as a low
    battery. With a valid pack voltage the message ends in
    `GUIDED to LOITER`.
11. Start the companion program again. Expect
    `WDG: companion heartbeat back`. The script does not put the vehicle
    back into GUIDED.
12. Before any vehicle run, set the flight values again: `WDG_CHAN,2` and
    `WDG_ARMED_ONLY,1`. Write, then read both back.

`x500-preflight` FAILS the failsafe check while `WDG_CHAN` is not 2 or
`WDG_ARMED_ONLY` is not 1, so a bench value cannot pass a flight sign-off.

## companion_watchdog.lua

The script reads each MAVLink HEARTBEAT that the autopilot receives. When the
mode is GUIDED and no heartbeat from the companion arrives for longer than
`WDG_TIMEOUT_MS`, the script changes the mode.

| Condition | New mode | Message (severity) |
| --- | --- | --- |
| Companion lost, battery OK | `WDG_ACT_MODE` (LOITER) | `WDG: companion lost 1.5 s, GUIDED to LOITER` (warning) |
| Companion lost, battery low | `WDG_LOWB_MODE` (LAND) | `WDG: companion lost 1.6 s, low batt, LAND` (critical) |
| Companion never seen in this GUIDED entry | As above | `WDG: no companion heartbeat, GUIDED to LOITER` |
| The first mode is refused | LAND | `WDG: companion lost 1.5 s, LOITER refused, LAND` (critical) |
| Each mode is refused | Tries again each second | `WDG: mode change refused, retry every 1 s` (one time) |
| `WDG_ACT_MODE` or `WDG_LOWB_MODE` is not LOITER, RTL, LAND or BRAKE | LAND | `WDG: WDG_ACT_MODE 4 not allowed, LAND` (warning, one time) |

"Battery low" is one of these: a battery failsafe is active, the filtered
voltage stays at or below `BATT_LOW_VOLT` for 3 s, the remaining capacity is
at or below `BATT_LOW_MAH`, or the voltage has been invalid for 2 s.

A voltage sample that is not a number, 0 V, or outside 5 to 30 V is invalid.
It does not enter the filter and it does not restart the 3 s low-voltage
hold. After 2 s of invalid samples the script sends `WDG: battery data
invalid` (critical, every 5 s while armed).

Rules:

- The script acts one time when the companion is lost, then leaves the
  vehicle in the new mode. A mode change by the pilot always has priority.
- The watch starts again each time the mode becomes GUIDED while the
  companion is talking. The companion gets one full timeout from that
  moment.
- After the script acted, the companion stays "lost" until a new heartbeat
  arrives. GUIDED entered again, or forced back by a ground station, without
  that heartbeat is left at the next update (100 ms), not after a new
  timeout.
- The script does not put the vehicle back into GUIDED.
- The target mode is LOITER (5), RTL (6), LAND (9) or BRAKE (17). Any other
  value, GUIDED included, is replaced with LAND. So is NaN, infinity or a
  fraction such as 5.5 (`WDG: WDG_ACT_MODE nan not allowed, LAND`).
- `WDG_CHAN`, `WDG_SYSID` or `WDG_COMPID` that is NaN, infinite, a fraction
  or out of range: no heartbeat counts, so GUIDED is left after the timeout.
  The script says so once (`WDG: WDG_CHAN/SYSID/COMPID invalid`).
- `WDG_TIMEOUT_MS` is used between 200 and 10000 ms. NaN gives 1500.
- Only an exact 0 in `WDG_ENABLE` switches the script off, and only an
  exact 0 in `WDG_ARMED_ONLY` makes it act disarmed.
- Only a heartbeat that arrives on MAVLink channel `WDG_CHAN` counts. A
  heartbeat with the companion IDs on another port (USB, the SiK radio) does
  not keep the watchdog quiet.
- LOITER uses the throttle stick. Keep the stick in the centre in GUIDED.

| Parameter | Default | Range | Function |
| --- | --- | --- | --- |
| `WDG_ENABLE` | 1 | 0 or 1 | 0: off. 1: on |
| `WDG_SYSID` | 1 | 1 to 255 | MAVLink system ID of the companion heartbeat |
| `WDG_COMPID` | 191 | 0 to 255 | Component ID of the companion. 191 is `MAV_COMP_ID_ONBOARD_COMPUTER`. 0 accepts each component of `WDG_SYSID` |
| `WDG_TIMEOUT_MS` | 1500 | 500 to 10000 | Time without a heartbeat before the script acts, in ms. The minimum that the script uses is 200 |
| `WDG_ACT_MODE` | 5 | mode number | Mode when the companion is lost. 5 is LOITER |
| `WDG_LOWB_MODE` | 9 | mode number | Mode when the companion is lost and the battery is low. 9 is LAND |
| `WDG_ARMED_ONLY` | 1 | 0 or 1 | 1: acts only when armed. 0: also acts when disarmed (bench test) |
| `WDG_CHAN` | 2 | -1 to 15 | MAVLink channel of the companion heartbeat. -1 accepts any channel |

ArduPilot numbers the MAVLink channels in the order of the serial ports that
run MAVLink. With SERIAL0 (USB), SERIAL1 (TELEM1) and SERIAL2 (TELEM2) on
MAVLink, TELEM2 is channel 2. Confirm this on the vehicle before the first
GUIDED flight: with `WDG_ARMED_ONLY,0`, enter GUIDED on the bench with the
companion running. The watchdog must stay quiet, and it must act when the
companion stops. With the Pi on USB in place of TELEM2, follow
[USB bench test](#usb-bench-test).

The companion must send a HEARTBEAT at 5 Hz or faster (every 200 ms or
less) with system ID 1 and component ID 191 on TELEM2. This script alone
would accept 1 Hz, but mavguard on the Pi acts after 500 ms without a
companion heartbeat (`companion_heartbeat_timeout_ms` in mavguard-rs), so
5 Hz is the rate that passes both. A ground station heartbeat (system 255)
does not count.

Other messages: `WDG: watching companion, timeout 1500 ms` (GUIDED entered),
`WDG: companion heartbeat back`, `WDG: internal error: ...`.

## smart_battery_guard.lua

Five times each second the script:

1. Removes the load sag: resting voltage = measured voltage + current x pack
   resistance.
2. Converts the resting voltage of one cell to a state of charge with the
   curve of the chemistry.
3. Uses the lower value of the capacity count and the voltage result.
4. Compares the present power with the hover power. A high load that
   continues for 5 s increases the warning levels.
5. Sends a message when a level is crossed for 2 s. The count leaks: a
   short better sample takes time off, it does not start the count again.
   A CRITICAL sample also counts for the warning level, so a reserve that
   flaps between the two levels still gives a message.

Why two curves:

| Chemistry | Curve | Use of the voltage |
| --- | --- | --- |
| LiPo (`SBG_CHEM,0`) | Flat from 3.87 to 3.73 V for each cell, then a sharp knee | On the flat part the voltage gives only an upper limit (60 percent). The capacity count does the work. Below 3.73 V the voltage is used |
| Li-ion (`SBG_CHEM,1`) | Steep and almost linear from 4.2 to 3.0 V | The voltage is used across the full range |

The same 14.60 V resting pack is 8 percent on the LiPo curve and 36 percent
on the Li-ion curve (measured in SITL).

| Message | Severity | Meaning |
| --- | --- | --- |
| `SBG: battery guard ready, LiPo 4S` | info | Script started. Shows chemistry and cell count |
| `SBG: reserve warning 17%, rest 3.72 V/cell` | warning | Reserve at or below `SBG_WARN_PCT` |
| `SBG: reserve CRITICAL 8%, rest 3.66 V/cell` | critical | Reserve at or below `SBG_CRIT_PCT` |
| `SBG: cell 3.25 V under load, CRITICAL` | critical | Measured cell voltage below `SBG_FLOOR_MV` |
| `SBG: sag 0.36 V/cell at 18 A, pack stressed` | warning | Sag for each cell above `SBG_SAG_MV` for 3 s |
| `SBG: high load 137% of hover, reserve x1.37` | notice | Power above `SBG_WIND_PCT` of hover for 5 s. Levels are multiplied by the factor |
| `SBG: load back to normal` | info | Load is normal again |
| `SBG: reserve recovered 24%` | info | Reserve is 3 percent or more above the level |
| `SBG: critical reserve, switching to RTL` | critical | Only with `SBG_ACTION` 1 |
| `SBG: critical reserve, switching to LAND` | critical | `SBG_ACTION` 2, or 1 when RTL is refused or `GPS1_TYPE` is 0 |
| `SBG: cell floor 5s, switching to LAND` | critical | Stage-2 escalation when the loaded cell floor holds for 5 s (`SBG_ACTION` 1 or 2). The 5 s count leaks, so a short bounce above the floor does not restart it |
| `SBG: battery monitor unhealthy` | critical | Armed, and the battery monitor is missing or unhealthy. Every 5 s |
| `SBG: battery data invalid` | critical | Armed, and the voltage has not been a number or has been outside 5 to 30 V for 2 s. Every 5 s. The bad samples never enter the filters |
| `SBG: SBG_CELLS 4, MOT_BAT_VOLT_MAX says 6` | critical | `SBG_CELLS` does not match `MOT_BAT_VOLT_MAX` / 4.2. Treated as CRITICAL |
| `SBG: 4.67 V/cell implausible, check SBG_CELLS` | critical | Measured cell voltage outside 2.5 to 4.35 V. Treated as CRITICAL |
| `SBG: battery config implausible, CRITICAL` | critical | The level message while one of the two above is active |
| `SBG: batt resistance clamped to 5-150 mOhm` | warning | One-time notice when `SBG_RES_MOHM` is 0 and the autopilot resistance estimate is out of range |
| `SBG: sag comp capped at 0.50 V/cell` | warning | One-time notice when estimated sag compensation is capped at 0.50 V per cell |

| Parameter | Default | Range | Function |
| --- | --- | --- | --- |
| `SBG_ENABLE` | 1 | 0 or 1 | 0: off. 1: on |
| `SBG_CHEM` | 0 | 0 or 1 | 0: LiPo. 1: Li-ion. Selects the curve and the chemistry defaults |
| `SBG_CELLS` | 4 | 1 to 12 | Cells in series |
| `SBG_RES_MOHM` | 0 | 0 to 500 | Pack resistance with leads, in mOhm. 0 uses the autopilot estimate, clamped to 5 to 150 mOhm |
| `SBG_WARN_PCT` | 20 | 5 to 60 | Reserve warning level, in percent |
| `SBG_CRIT_PCT` | 10 | 2 to 40 | Reserve critical level, in percent |
| `SBG_WIND_PCT` | 130 | 0 to 300 | Power in percent of hover that is a high load. 0: load tracking off. The level factor is the load ratio, 2.0 maximum |
| `SBG_SAG_MV` | 0 | 0 to 1000 | Sag alert level for each cell, in mV. 0 uses the default: 300 LiPo, 500 Li-ion |
| `SBG_FLOOR_MV` | 0 | 0 to 4000 | Lowest permitted cell voltage under load, in mV. 0 uses the default: 3300 LiPo, 2900 Li-ion |
| `SBG_ACTION` | 0 | 0, 1, 2 | Action at critical in flight. 0: message only. 1: RTL, or LAND if RTL is refused or `GPS1_TYPE` is 0. 2: LAND. RTL, SMART_RTL and LAND are left alone. Re-arms 30 s after leaving them while critical; escalates to LAND if the loaded cell floor holds for 5 s |
| `SBG_REPEAT_S` | 30 | 5 to 300 | Time between repeats of an active alert, in s |
| `SBG_TELEM` | 1 | 0 or 1 | 1: sends `SBG_PCT`, `SBG_VREST` and `SBG_LOAD` as NAMED_VALUE_FLOAT each second. `SBG_ALIVE` is always sent |

Bad parameter values: `SBG_CELLS` that is not a whole number of 1 to 12
(NaN, infinity, 3.9999998) is treated as CRITICAL
(`SBG: SBG_CELLS nan invalid`). `SBG_ACTION` that is NaN, infinite or a
fraction acts as 2 (LAND). A level, floor, sag, load or repeat parameter
that is NaN or infinite uses its default. A `MOT_BAT_VOLT_MAX` that is not
finite is ignored. Only an exact 0 in `SBG_ENABLE` switches the script off.

A current that is not a number, or outside 0 to 500 A, counts as 0 A (no sag
compensation, the cautious side). An autopilot resistance estimate that is
not a positive number gives no compensation.

Values in the battery files:

| Parameter | Zeee 4S 3300 mAh LiPo | Auline 4S 4500 mAh Li-ion |
| --- | --- | --- |
| `SBG_CHEM` | 0 | 1 |
| `SBG_CELLS` | 4 | 4 |
| `SBG_RES_MOHM` | 28 | 72 |
| `SBG_WARN_PCT` | 20 | 20 |
| `SBG_CRIT_PCT` | 10 | 10 |

`SBG_RES_MOHM` and the two curves are typical values. They were not measured
on these packs. Compare the sag and the current in your first flight logs and
adjust `SBG_RES_MOHM`. A value that is too low gives early warnings. A value
that is too high gives late warnings.

The capacity count is correct only if the pack is full at power-on and
`BATT_CAPACITY` is correct.

## Tests

| Test | Command | What it proves |
| --- | --- | --- |
| Static, 12 cases | `pytest tests/test_lua_static.py` | Each autopilot binding that a script calls is in the list that was checked against `docs.lua` of the ArduPilot tree |
| Logic, 90 cases | `pytest tests/test_lua_logic.py` | Each branch, in a Lua 5.3 runtime with stand-in autopilot bindings |
| Safety regressions, 26 cases | `pytest tests/test_lua_safety_regressions.py` | Flapping floor and levels, NaN and 0 V data, cell count checks, mode allow list, companion channel |
| Live SITL | `python3 tools/verify_sitl.py lua_boot watchdog battery` | The scripts run in ArduCopter SITL with zero Lua errors and act in flight |

The logic tests cover two layouts of the packed MAVLink message that
`mavlink:receive_chan()` returns: the standard 4.7 layout (291 bytes, 1 byte
system ID) and a layout with a 32 bit system ID (298 bytes or more). The SITL
build that was used has the second layout. The standard layout was tested
only in the logic tests, not on a 4.7.2 firmware.

Transcripts of the SITL runs: `verification/sitl_lua_boot.txt`,
`verification/sitl_watchdog.txt`, `verification/sitl_battery.txt`.
