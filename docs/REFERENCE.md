# x500-preflight reference

The full option list and the exact rules that `x500-preflight` grades by.
The [README](../README.md) has the short version.

## Options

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

Only if `valid_for_flight_signoff` is true in the JSON: verdict PASS, every
mandatory check present and done (an empty or partial report never is one),
an `--interactive` run, the canonical profile files, no extra overlay, no
simulator (no `--sitl`, and no vehicle with `SIM_*` parameters). Otherwise
the Markdown report starts with the reasons, and the JSON lists them in
`signoff_blockers`.

## What it sends

The tool only reads from the vehicle. It also sends TIMESYNC requests,
which ArduPilot only echoes. It does not set parameters and it does not
arm. The arm switch is tested with the Motor Emergency Stop on, so the
vehicle cannot arm during the test.

## Exit codes and output

| Exit code | Meaning |
| --- | --- |
| 0 | PASS |
| 1 | FAIL |
| 2 | INCOMPLETE: a necessary step was not done |
| 3 | Usage or link error, or `--sitl` refused (not a simulator, or propellers not confirmed off) |

Each run writes `bench-signoff-<UTC time>-<battery>-<env>.md` and `.json`.
