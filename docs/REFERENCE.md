# x500-preflight reference

The full option list and the exact rules that `x500-preflight` grades by.
The [README](../README.md) has the short version.

## Options

Every option of `x500-preflight --help`. `--connect`, `--battery` and
`--env` are required. At most one of `--interactive`, `--non-interactive`
and `--sitl` may be given; with none of them the run is non-interactive.

| Option | Function |
| --- | --- |
| `-h`, `--help` | Prints the usage and every option, then exits 0. No connection, no report |
| `--version` | Prints the tool version, then exits 0. No connection, no report |
| `--connect ENDPOINT` | Required. Serial device (`/dev/ttyACM0`, `COM7`, or `COM7:57600` with a baud rate), or a `udpin:`, `udpout:`, `udp:`, `tcp:`, `tcpin:` or `udpbcast:` endpoint. Any other form is a link error (exit 3) |
| `--baud N` | Serial baud rate (USB: any, SiK radio: 57600). Wins over a `:baud` in `--connect`. Default: the `:baud` in `--connect`, else 115200. Not used for UDP or TCP |
| `--battery {auline,zeee}` | Required. Battery file that the vehicle must have |
| `--env {indoor,outdoor}` | Required. Environment file that the vehicle must have |
| `--opendroneid` | Also expect `opendroneid_template.param` (`DID_ENABLE,1`, `DID_OPTIONS,1`). Needed for an outdoor flight sign-off: an `--env outdoor` run without it is never one |
| `--profile-base FILE` | Base profile file. Default: `params/x500_v2_base.param`. Any other file makes the report not a flight sign-off, and it FAILS if a safety setting is weaker than in `params/` |
| `--params-dir DIR` | Directory with the `.param` profiles. Default: `params/`. Any other directory makes the report not a flight sign-off, and it FAILS if a safety setting is weaker than in `params/` |
| `--scripts-dir DIR` | Directory with the Lua scripts, read to name the script parameters. Default: `scripts/` of this repository |
| `--extra-overlay FILE` | Extra `.param` overlay loaded last (test rigs, simulators). Give it again for each further file. The report is then not a flight sign-off |
| `--interactive` | Tells you which switch to move, and checks each position |
| `--non-interactive` | No prompts. The switch test and the RC loss test are reported as NOT DONE. Also the mode when no mode option is given |
| `--sitl` | Simulator only. The tool sends RC overrides. Refused on a port that is not a loopback endpoint, and refused before the first override unless the vehicle shows the ArduPilot SITL fingerprint (`SIM_SPEEDUP`, `SIM_ENGINE_MUL`, `SIM_GPS1_TYPE` (SIM_GPS_TYPE on older builds), and 20 or more `SIM_*` parameters) and you type PROPS OFF at a terminal |
| `--props-off` | With `--sitl`: confirms that no propeller is fitted, in place of the typed PROPS OFF |
| `--out-dir DIR` | Report directory. Default: `./signoffs` (ignored by git) |
| `--step-timeout SECONDS` | Time to wait for each switch move. Default: 45 |
| `--settle SECONDS` | Time to wait for the EKF to be ready. Default: 60 |
| `--sensor-window SECONDS` | Time to listen for MTF-01P rangefinder and flow messages. Default: 10 |
| `--allow-no-gps` | Outdoor profile on an indoor bench: no GPS position is reported as NOT DONE instead of FAIL. The run is then INCOMPLETE (unless another check fails) and not a flight sign-off |
| `--skip-rc-loss` | Leaves out the transmitter-off test. It is reported as NOT DONE: the run is INCOMPLETE (unless another check fails) and not a flight sign-off |
| `--connect-timeout SECONDS` | Time to wait for the connection and the first autopilot heartbeat. Default: 30. No heartbeat in time is a link error (exit 3) |

## What it checks

Profile files (SHA-256 against `params/MANIFEST.sha256`), firmware version,
each parameter of the selected profile, calibration state, MTF-01P
rangefinder and optical flow messages, RC link (from the receiver, not from
RC overrides), 13 switch positions (arm, 6 flight modes, Motor Emergency
Stop, EKF source), RC loss, EKF status, pre-arm state (two runs of the
pre-arm checks), geofence, failsafes, Lua scripts (no fault message, both
alive counters running, no NaN in any script value), battery voltage,
parameters unchanged at the end of the run, the link still alive at the
end, and the vehicle disarmed for the whole run.

The failsafe check also fails on the values of the USB bench test of the
watchdog (scripts/README.md): `WDG_CHAN` must be 2 (TELEM2) and
`WDG_ARMED_ONLY` must be 1.

Disarmed means no armed heartbeat and no "Arming motors" notice at any
time, also one sent before the first heartbeat or split over MAVLink 2
STATUSTEXT chunks. A vehicle that reported ARMED is never asked to arm,
never gets the emergency stop at RUN and never gets the transmitter-off
test.

## Which sender it trusts

The tool listens only to the autopilot it locked onto (system and component
ID of the first autopilot heartbeat). Messages from other senders are
counted in the report and never used. A second autopilot on the link, a
packet sequence number that repeats or goes back, or a `time_boot_ms` that
goes back fails the link check.

Each check asks for a fresh copy of the message it needs. If none arrives
within 3 s, or the last autopilot heartbeat is older than 3 s, the check
FAILS: a copy from earlier in the run is never used.

## How the end of the run is proven

The end of the run is read before it is graded. The tool reads what is
still on the way, asks for fresh status, reads every safety parameter
again, reads what is queued once more and asks for a last status.

The last request of the run is a MAVLink TIMESYNC challenge with a random
nonce made after every other reading. ArduCopter echoes it, and an
autopilot heartbeat must arrive after the echo. A vehicle that is gone
cannot echo a nonce made after it went, whatever is still queued on the
link. The RC loss test uses the same challenge after each prompt, so status
frames queued before the transmitter went off are never the loss.

A parameter that changed during the run, even one that changed back inside
one receive batch of the download, fails. The JSON report is strict JSON: a
NaN or infinite value is written as the string `"NaN"`, `"Infinity"` or
`"-Infinity"`.

## Unsigned MAVLink

On an unsigned MAVLink link the system and component IDs are the only
sender identity, and any device on the link can forge them. The report says
whether the frames carried a MAVLink 2 signature (the signed flag in the
frame header). The tool holds no key and never verifies one. See the threat
boundary in [verification/VERIFICATION.md](../verification/VERIFICATION.md).

## When a report is a flight sign-off

Only if `valid_for_flight_signoff` is true in the JSON: verdict PASS (no
FAIL and no NOT DONE), all 18 mandatory checks present and passed (PASS, or
WARN with a finding that the operator accepts), an `--interactive` run, the
canonical profile files, no extra overlay, no simulator (no `--sitl`, and
no vehicle with `SIM_*` parameters), and `--opendroneid` with
`--env outdoor` (Remote ID). An empty or partial report never is one. Otherwise the Markdown report starts with the reasons, and the JSON
lists them in `signoff_blockers`.

## What it sends

The tool sends its own heartbeat, parameter read requests, message and
stream rate requests (`MAV_CMD_REQUEST_MESSAGE`,
`MAV_CMD_SET_MESSAGE_INTERVAL`), the pre-arm check command
(`MAV_CMD_RUN_PREARM_CHECKS`) and TIMESYNC challenges, which ArduPilot only
echoes. It never sends `PARAM_SET` and never an arm or disarm command. With
`--sitl` it also sends RC overrides, on a loopback simulator endpoint only,
and those overrides move the simulated arm switch.

The tool cannot stop a vehicle from arming. In an interactive run the
operator moves the arm switch only with the Motor Emergency Stop switch on,
and ArduCopter is expected to refuse to arm then. The tool checks that, it
does not enforce it: an armed heartbeat or an "Arming motors" notice at any
time of the run fails the `disarmed` check, and one during the arm switch
test also fails `rc_switches` ("the vehicle ARMED with the emergency stop
on"). Keep the propellers off for the whole run.

## Exit codes and output

| Exit code | Meaning | Report |
| --- | --- | --- |
| 0 | PASS | Written |
| 0 | `--help` or `--version` | None |
| 1 | FAIL | Written |
| 1 | Unexpected error: Python prints a traceback | None (or partial/complete files if raised during or after report writing) |
| 2 | INCOMPLETE: a necessary step was NOT DONE | Written |
| 2 | Usage error from the argument parser: `--connect`, `--battery` or `--env` missing, a value outside the choices, a number that does not parse, an unknown option, or two of `--interactive`, `--non-interactive` and `--sitl`. The usage goes to standard error | None |
| 3 | `--sitl` on an endpoint that is not loopback, refused before any connection | None |
| 3 | Profile error: a profile file or directory that is missing or does not parse, found before any connection | None |
| 3 | Link error: a `--connect` value of no known form, no connection, or no autopilot heartbeat within `--connect-timeout` | None |
| 3 | `--sitl` refused after the parameter download: no SITL fingerprint on the vehicle, or the propellers not confirmed off | None |
| 3 | Interrupted with Ctrl+C | None (or partial/complete files if interrupted during or after report writing) |

Only a run that finishes grading writes a report: first
`bench-signoff-<UTC time>-<battery>-<env>.md`, then the matching `.json` in
`--out-dir`. Exits before report writing produce neither file; an unexpected
error or Ctrl+C during report writing or final summary output can leave only
`.md`, a truncated `.md` or `.json`, or both files already written. An exit
code of 1 or 2 is a completed FAIL or INCOMPLETE run only when both files exist
and parse cleanly.
