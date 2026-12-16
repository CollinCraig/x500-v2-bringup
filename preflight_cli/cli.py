"""x500-preflight: interactive props-off bench preflight over MAVLink.

Examples:
    x500-preflight --connect /dev/ttyACM0 --battery zeee --env outdoor --interactive
    x500-preflight --connect COM7:57600 --battery auline --env outdoor --opendroneid --interactive
    x500-preflight --connect udpin:0.0.0.0:14550 --battery zeee --env indoor --non-interactive
    x500-preflight --connect tcp:127.0.0.1:5760 --battery zeee --env outdoor --sitl --props-off

Exit codes: 0 PASS, 1 FAIL, 2 INCOMPLETE (a required step was not done), each with a report.
Without a report: 2 for a command line error (argparse), 3 for a profile or link error, or for --sitl
refused (not a simulator, or the propellers not confirmed off). Ctrl+C exits 3 and unexpected errors
exit 1 (no report before writing, or partial/complete files if raised during or after report writing).
See docs/REFERENCE.md.

A report is a flight sign-off only if `valid_for_flight_signoff` is true: verdict
PASS, every required check present and passed, an interactive run, the
canonical profile files of params/, no extra overlay, no simulator and no
SIM_* parameter on the vehicle, and --opendroneid with --env outdoor. A vehicle that reported ARMED at any time of
the run (heartbeat or arming notice, also one sent before its first
heartbeat or split over STATUSTEXT chunks) fails the `disarmed` check, and
the tool then never asks for the emergency stop at RUN, the arm switch at
ARM or the transmitter OFF.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Callable, Mapping, Sequence

from . import __version__, checks, rc
from .checks import FAIL, PASS, SKIP, WARN, CheckResult
from .integrity import SAFETY_RULES, check_profile_integrity, profile_overrides
from .link import (
    FRESH_TIMEOUT_S, MAV, MAX_HEARTBEAT_AGE_S, LinkError, LinkTimeout, MavLink, is_autopilot_heartbeat, is_loopback,
)
from .params import ParamDiff, as_int, default_metadata_path, diff_profile, script_params_from_dir
from .profiles import BATTERY_FILES, ENV_FILES, Profile, load_profile
from .report import MANDATORY_CHECKS, RunInfo, write_reports

STREAM_MESSAGES = {
    "SYS_STATUS": (MAV.MAVLINK_MSG_ID_SYS_STATUS, 2),
    "RC_CHANNELS": (MAV.MAVLINK_MSG_ID_RC_CHANNELS, 10),
    "EKF_STATUS_REPORT": (MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2),
    "DISTANCE_SENSOR": (MAV.MAVLINK_MSG_ID_DISTANCE_SENSOR, 5),
    "OPTICAL_FLOW": (MAV.MAVLINK_MSG_ID_OPTICAL_FLOW, 5),
    "FENCE_STATUS": (MAV.MAVLINK_MSG_ID_FENCE_STATUS, 1),
    "GPS_RAW_INT": (MAV.MAVLINK_MSG_ID_GPS_RAW_INT, 1),
}

PROPS_OFF_PHRASE = "PROPS OFF"

RC_LOSS_TITLE = "RC loss detection (transmitter off)"

# Every check that a flight sign-off needs (report.MANDATORY_CHECKS). A
# report without one of them, or with one of them FAIL or NOT DONE, is not a
# flight sign-off.
REQUIRED_CHECKS = list(MANDATORY_CHECKS)

# --sitl needs a genuine ArduPilot SITL parameter table, not one SIM_* name
# that any table could carry: these names, one of the GPS type names, and at
# least SITL_MIN_SIM_PARAMS SIM_* parameters (a SITL build has hundreds).
SITL_FINGERPRINT = ("SIM_SPEEDUP", "SIM_ENGINE_MUL")
SITL_GPS_TYPE_NAMES = ("SIM_GPS1_TYPE", "SIM_GPS_TYPE")
SITL_MIN_SIM_PARAMS = 20

# After the arm switch moves (emergency stop on): at least this many autopilot
# heartbeats that arrived after the move, none of them armed.
ARM_CHECK_HEARTBEATS = 2
ARM_CHECK_MIN_S = 2.0
ARM_CHECK_TIMEOUT_S = 4.0

# A flight mode is accepted only from an autopilot heartbeat that arrived
# after the switch was held in the new position (longer than the 200 ms
# debounce of the ArduPilot mode switch), within this time.
MODE_CHECK_TIMEOUT_S = 3.0

# Fresh proof that the vehicle is disarmed with the arm switch at DISARM,
# before every prompt that moves the emergency stop to RUN and before the RC
# loss test: an autopilot heartbeat and an RC_CHANNELS frame that arrive
# after the request, graded only after both waits.
DISARMED_HEARTBEAT_TIMEOUT_S = MAX_HEARTBEAT_AGE_S + 1.0
# Receive order alone does not make a reading current: a frame that arrived
# after the request can still be seconds old by the time of the prompt. The
# RC_CHANNELS frame must also arrive after that heartbeat, and both must be
# at most this old when the gate is graded, with no read before the prompt.
RELEASE_MAX_AGE_S = 1.0

# RC loss: read what is queued for this long before the OFF prompt (it is
# ignored, but an armed heartbeat in it stops the test before the prompt).
# After each prompt, read for this long again and then until a TIMESYNC
# challenge sent after the prompt is answered: on a first-in first-out link
# every frame queued before the prompt is read, and ignored, before that
# answer. Then this many SYS_STATUS in a row without RC health are the loss.
RC_LOSS_DRAIN_S = 0.5
RC_LOSS_CONFIRM = 2

# End of the run: read what is still queued or on the way for this long
# before the end-of-run readings, then wait this long for a heartbeat that
# arrives after the last reading.
FINAL_DRAIN_S = 1.0
FINAL_HEARTBEAT_TIMEOUT_S = MAX_HEARTBEAT_AGE_S + 1.0

# Read again from the autopilot at the end of the run, besides every script
# parameter and every RCn_OPTION: a change without a PARAM_VALUE broadcast is
# found, and the answers prove that the autopilot answers requests sent at
# the end of the run.
FINAL_REREAD_EXTRA = (
    "GPS1_TYPE", "RNGFND1_MAX", "RTL_ALT_M", "RSSI_TYPE", "RC_OPTIONS", "RC_PROTOCOLS", "BATT_MONITOR",
    "SERIAL5_PROTOCOL", "FS_EKF_THRESH",
)
# The last request of the run is a TIMESYNC challenge (MavLink.ping): a
# random nonce made after every other reading, which only an autopilot that
# is still there can echo. A PARAM_VALUE, SYS_STATUS or heartbeat queued on
# the link before a disconnect cannot carry it.


class Ui:
    """Console input and output. Tests replace it with a scripted one."""

    def say(self, text: str = "") -> None:
        print(text, flush=True)

    def ask(self, prompt: str) -> str:
        try:
            return input(prompt)
        except EOFError:  # no terminal: nobody confirmed anything
            return ""

    def is_tty(self) -> bool:
        """True when a person can type the answers: standard input is a
        terminal. A PROPS OFF piped into the tool proves nothing."""
        stdin = sys.stdin
        return stdin is not None and stdin.isatty()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="x500-preflight", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--connect", required=True, help="serial device (/dev/ttyACM0, COM7, COM7:57600), udpin:/udpout:/tcp: endpoint")
    parser.add_argument("--baud", type=int, default=None, help="serial baud rate (USB: any, SiK radio: 57600)")
    parser.add_argument("--battery", required=True, choices=sorted(BATTERY_FILES))
    parser.add_argument("--env", required=True, choices=sorted(ENV_FILES))
    parser.add_argument("--opendroneid", action="store_true", help="also expect opendroneid_template.param. Needed for an outdoor flight sign-off")
    parser.add_argument("--profile-base", default=None, help="base profile file (default: params/x500_v2_base.param)")
    parser.add_argument("--params-dir", default=None, help="directory with the .param profiles")
    parser.add_argument("--scripts-dir", default=None, help="directory with the Lua scripts (to name script parameters)")
    parser.add_argument(
        "--extra-overlay", action="append", default=[],
        help="extra .param overlay loaded last (test rigs and simulators). The report is then not a flight sign-off",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--interactive", action="store_true", help="guide the operator through every switch")
    mode.add_argument("--non-interactive", action="store_true", help="no prompts. Switch transitions are reported as NOT DONE")
    mode.add_argument(
        "--sitl", action="store_true",
        help="simulator only: the tool plays the transmitter with RC overrides. Needs a loopback endpoint, "
             "SIM_* parameters on the vehicle, and --props-off or a typed PROPS OFF",
    )
    parser.add_argument(
        "--props-off", action="store_true",
        help="with --sitl: confirms that no propeller is fitted, in place of the typed PROPS OFF prompt",
    )
    parser.add_argument("--out-dir", default="./signoffs", help="directory for the Markdown and JSON reports")
    parser.add_argument("--step-timeout", type=float, default=45.0, help="seconds to wait for each switch move")
    parser.add_argument("--settle", type=float, default=60.0, help="seconds to wait for the EKF to be ready")
    parser.add_argument("--sensor-window", type=float, default=10.0, help="seconds to listen for MTF-01P messages")
    parser.add_argument("--allow-no-gps", action="store_true", help="outdoor profile on an indoor bench: GPS position is reported as NOT DONE instead of FAIL")
    parser.add_argument(
        "--skip-rc-loss", action="store_true",
        help="do not run the transmitter-off test. The report is then INCOMPLETE and not a flight sign-off",
    )
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    parser.add_argument("--version", action="version", version=f"x500-preflight {__version__}")
    return parser


# ---------------------------------------------------------------------------
# live steps
# ---------------------------------------------------------------------------


def request_streams(link: MavLink) -> None:
    for _name, (msg_id, hz) in STREAM_MESSAGES.items():
        link.request_interval(msg_id, hz)


def _age_text(age: float) -> str:
    return "never" if age == float("inf") else f"{age:.1f} s ago"


def stale_result(check_id: str, title: str, link: MavLink, mtype: str) -> CheckResult:
    """The link went silent: a check that needs a fresh mtype FAILS. A copy
    cached earlier in the run is never used."""
    age = link.heartbeat_age()
    return CheckResult(
        check_id, title, FAIL, f"no fresh {mtype}: link silent",
        [
            f"no {mtype} arrived within {FRESH_TIMEOUT_S:g} s of asking for it",
            f"last autopilot heartbeat {_age_text(age)} (limit {MAX_HEARTBEAT_AGE_S:g} s)",
            "a copy cached earlier in the run is never used",
        ],
        {"heartbeat_age_s": None if age == float("inf") else round(age, 2)},
    )


def sim_params(vehicle_params: dict) -> list[str]:
    return sorted(name for name in vehicle_params if name.startswith("SIM_"))


def sitl_refusal(vehicle_params: dict, ui: Ui, args) -> str | None:
    """--sitl drives the arm and mode switches. Before the first RC override
    the vehicle must prove that it is a simulator (the SITL fingerprint), and
    the operator must confirm that no propeller is fitted: --props-off, or
    PROPS OFF typed at a terminal. Returns the reason for a refusal."""
    sim = sim_params(vehicle_params)
    if not sim:
        return (
            "--sitl refused: the vehicle has no SIM_* parameters, so it is not a simulator. "
            "No RC override was sent. A real autopilot behind MAVProxy or mavlink-router looks "
            "the same on a loopback port."
        )
    missing = [name for name in SITL_FINGERPRINT if name not in vehicle_params]
    if not any(name in vehicle_params for name in SITL_GPS_TYPE_NAMES):
        missing.append(" or ".join(SITL_GPS_TYPE_NAMES))
    if missing or len(sim) < SITL_MIN_SIM_PARAMS:
        return (
            f"--sitl refused: the vehicle does not look like ArduPilot SITL ({len(sim)} SIM_* parameter(s), "
            f"need {SITL_MIN_SIM_PARAMS} or more; missing: {', '.join(missing) or 'none'}). No RC override was sent."
        )
    if args.props_off:
        return None
    if not ui.is_tty():
        return (
            "--sitl refused: standard input is not a terminal, so a typed PROPS OFF cannot come from a person. "
            "Use --props-off. No RC override was sent."
        )
    answer = ui.ask(
        f"--sitl sends RC overrides, including the arm switch. Propellers must be OFF. Type {PROPS_OFF_PHRASE} to continue: "
    )
    if answer.strip().upper() != PROPS_OFF_PHRASE:
        return "--sitl refused: the propellers were not confirmed off (--props-off or PROPS OFF). No RC override was sent."
    return None


def step_firmware(link: MavLink) -> CheckResult:
    version = None
    git_hash = ""
    for _ in range(3):
        link.request_message(MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION)
        try:
            link.wait(lambda: link.last.get("AUTOPILOT_VERSION"), 2.0, "AUTOPILOT_VERSION")
            msg = link.last["AUTOPILOT_VERSION"]
            version = msg.flight_sw_version
            git_hash = "".join(chr(c) for c in msg.flight_custom_version if 32 <= c < 127)
            break
        except LinkTimeout:
            continue
    hb = link.last.get("AP_HEARTBEAT")
    return checks.check_firmware(
        getattr(hb, "type", None), getattr(hb, "autopilot", None), version, git_hash
    )


def step_mtf(link: MavLink, expected: dict, window: float) -> list[CheckResult]:
    ranges: list[dict] = []
    qualities: list[int] = []
    flow_name = "OPTICAL_FLOW"

    def listener(msg) -> None:
        nonlocal flow_name
        mtype = msg.get_type()
        if mtype == "DISTANCE_SENSOR":
            ranges.append(
                {
                    "orientation": msg.orientation,
                    "min_distance": msg.min_distance,
                    "max_distance": msg.max_distance,
                    "current_distance": msg.current_distance,
                }
            )
        elif mtype in ("OPTICAL_FLOW", "OPTICAL_FLOW_RAD"):
            flow_name = mtype
            qualities.append(msg.quality)

    link.listeners.append(listener)
    try:
        deadline = time.time() + window
        while time.time() < deadline and (len(ranges) < 10 or len(qualities) < 10):
            link.pump(0.1)
    finally:
        link.listeners.remove(listener)
    min_cm = expected["RNGFND1_MIN"].value * 100.0
    max_cm = expected["RNGFND1_MAX"].value * 100.0
    return [
        checks.check_rangefinder(ranges, min_cm, max_cm),
        checks.check_optical_flow(qualities, flow_name),
    ]


def rc_snapshot(link: MavLink) -> tuple[int | None, int | None, dict[int, int]]:
    msg = link.fresh("RC_CHANNELS")
    if msg is None:
        return None, None, {}
    channels = {ch: getattr(msg, f"chan{ch}_raw") for ch in range(1, 17)}
    return msg.chancount, msg.rssi, channels


def channel_pwm(link: MavLink, channel: int) -> int | None:
    msg = link.fresh("RC_CHANNELS")
    if msg is None:
        return None
    return getattr(msg, f"chan{channel}_raw")


def wait_for_step(link: MavLink, step: rc.SwitchStep, timeout: float, hold_s: float = 0.4) -> tuple[bool, int | None]:
    held_since: float | None = None
    deadline = time.time() + timeout
    pwm = None
    while time.time() < deadline:
        link.pump(0.05)
        pwm = channel_pwm(link, step.channel)
        if step.matches(pwm):
            if held_since is None:
                held_since = time.time()
            if time.time() - held_since >= hold_s:
                return True, pwm
        else:
            held_since = None
    return False, pwm


def verify_not_armed(link: MavLink, since_seq: int | None = None) -> list[str]:
    """After the arm switch moved with the emergency stop on: the vehicle is
    proven disarmed only by autopilot heartbeats that arrived after the move,
    at least ARM_CHECK_HEARTBEATS of them, none armed, and no arming notice
    (STATUSTEXT "Arming motors") since since_seq, the prompt of the step: a
    300 ms arm between two heartbeats shows only in the notice. Missed
    heartbeats are not "not armed"."""
    since = link.rx_seq if since_seq is None else since_seq
    beats: list[bool] = []

    def listener(msg) -> None:
        if msg.get_type() == "HEARTBEAT" and is_autopilot_heartbeat(msg):
            beats.append(bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED))

    link.listeners.append(listener)
    try:
        start = time.time()
        while time.time() - start < ARM_CHECK_TIMEOUT_S:
            link.pump(0.05)
            if any(beats) or link.armed_since(since) or (
                len(beats) >= ARM_CHECK_HEARTBEATS and time.time() - start >= ARM_CHECK_MIN_S
            ):
                break
    finally:
        link.listeners.remove(listener)
    events = link.armed_since(since)
    if any(beats) or link.armed() or events:
        seen = ", ".join(dict.fromkeys(what for (_, _, _, what) in events)) or "HEARTBEAT armed"
        return [f"the vehicle ARMED with the emergency stop on ({seen}). Disarm now"]
    if len(beats) < ARM_CHECK_HEARTBEATS:
        return [
            f"armed state not proven: {len(beats)} autopilot heartbeat(s) in {ARM_CHECK_TIMEOUT_S:g} s after the arm "
            f"switch moved, need {ARM_CHECK_HEARTBEATS}"
        ]
    return []


def same_value(a: float, b: float) -> bool:
    """Parameter values compare as equal, NaN included (NaN != NaN)."""
    return a == b or (isinstance(a, float) and isinstance(b, float) and math.isnan(a) and math.isnan(b))


def param_mutations(link: MavLink, baseline: Mapping[str, float]) -> list[str]:
    """Names of every parameter that a PARAM_VALUE since the download
    started showed with a value other than the downloaded one, or that the
    download did not have. Every frame counts, not only the newest value."""
    since = link.params_download_seq or 0
    found: dict[str, None] = {}
    for seq, name, value in link.param_history:
        if seq > since and (name not in baseline or not same_value(value, baseline[name])):
            found[name] = None
    return list(found)


def changed_params_problem(link: MavLink, baseline: Mapping[str, float] | None) -> list[str]:
    """A problem line if any PARAM_VALUE read so far showed a parameter with
    a value other than the downloaded one. No read."""
    if baseline is None:
        return []
    changed = param_mutations(link, baseline)
    if not changed:
        return []
    return [
        f"{len(changed)} parameter(s) changed since the download ({', '.join(changed[:6])}"
        + (" ..." if len(changed) > 6 else "") + "): the switch functions are no longer the ones checked"
    ]


def armed_problem(link: MavLink) -> list[str]:
    """A problem line if the vehicle is armed now or reported ARMED at any
    time of the run so far (heartbeat or arming notice), or if autopilot
    frames that could hold an arming notice were lost (evidence_faults). No
    read."""
    if link.armed():
        return ["the vehicle is ARMED"]
    if link.armed_events:
        seen = ", ".join(dict.fromkeys(f"{phase or 'start'}: {what}" for (_, _, phase, what) in link.armed_events[:3]))
        return [f"the vehicle reported ARMED earlier in the run ({seen})"]
    lost = link.evidence_faults()
    if lost:
        return [f"the armed state of the run is not proven: {lost[0]}"]
    return []


def arm_gate_problems(link: MavLink, mapping: rc.RcMapping, baseline: Mapping[str, float] | None) -> list[str]:
    """What must hold before the arm step, besides the stop channel reading
    STOP: the arm and stop functions read back from the autopilot as checked,
    no parameter changed since the download (a PARAM_VALUE broadcast during
    the stop step can remove the interlock), and the vehicle never reported
    ARMED. arm_prompt_blockers() checks again after the last read."""
    problems: list[str] = []
    wanted = {
        f"RC{mapping.arm_channels[0]}_OPTION": rc.AUX_ARM_DISARM,
        f"RC{mapping.estop_channels[0]}_OPTION": rc.AUX_MOTOR_ESTOP,
    }
    answers = link.reread_params(list(wanted), timeout=FRESH_TIMEOUT_S)
    for name, option in wanted.items():
        value = answers.get(name)
        if value is None:
            problems.append(f"{name} was not read back from the autopilot")
        elif as_int(value) != option:
            problems.append(f"{name} reads {value:g} on the autopilot, not {option}")
    problems += changed_params_problem(link, baseline)
    if armed_problem(link):
        problems.append("the vehicle reported ARMED earlier in the run")
    return problems


def arm_prompt_blockers(link: MavLink, stop_channel: int, baseline: Mapping[str, float] | None) -> list[str]:
    """Checked after interlock_on() and right before the ARM prompt (or the
    ARM override), with no read in between: every frame read so far, the ones
    read inside interlock_on() included. No parameter changed since the
    download, the vehicle never reported ARMED, and the newest RC_CHANNELS
    frame still shows the stop channel at STOP."""
    problems = changed_params_problem(link, baseline) + armed_problem(link)
    if not link.alive() or rc.aux_position(channel_pwm(link, stop_channel)) != "high":
        problems.append("the Motor Emergency Stop no longer reads STOP")
    return problems


def release_blockers(link: MavLink, arm_channel: int | None, since: int | None = None) -> list[str]:
    """What forbids a prompt that releases the motors (the emergency stop to
    RUN, the transmitter OFF), from the frames already read. No read.

    The vehicle must be disarmed now and must never have reported ARMED in
    the run, and the arm switch (arm_channel) must read DISARM. since: the
    heartbeat must have arrived after this receive position and the
    RC_CHANNELS frame after that heartbeat, and both must be at most
    RELEASE_MAX_AGE_S old now (receive order and age); None: the heartbeat
    must be current and the RC_CHANNELS frame at most RELEASE_MAX_AGE_S
    old."""
    problems: list[str] = []
    if since is None:
        heartbeat_ok = link.alive()
        rc_msg = link.fresh("RC_CHANNELS", RELEASE_MAX_AGE_S)
        heartbeat_problem = f"no autopilot heartbeat within {DISARMED_HEARTBEAT_TIMEOUT_S:g} s"
    else:
        hb_seq = link.last_seq.get("AP_HEARTBEAT", 0)
        hb_age = link.heartbeat_age()
        heartbeat_ok = hb_seq > since and hb_age <= RELEASE_MAX_AGE_S
        rc_current = (
            link.last_seq.get("RC_CHANNELS", 0) > max(since, hb_seq) and link.age("RC_CHANNELS") <= RELEASE_MAX_AGE_S
        )
        rc_msg = link.last.get("RC_CHANNELS") if rc_current and heartbeat_ok else None
        if hb_seq <= since:
            heartbeat_problem = f"no autopilot heartbeat within {DISARMED_HEARTBEAT_TIMEOUT_S:g} s"
        else:
            heartbeat_problem = f"the last autopilot heartbeat is {_age_text(hb_age)} (limit {RELEASE_MAX_AGE_S:g} s)"
    if not heartbeat_ok:
        problems.append(f"{heartbeat_problem}: the armed state is not proven")
    problems += armed_problem(link)
    if arm_channel is not None:
        pwm = None if rc_msg is None else getattr(rc_msg, f"chan{arm_channel}_raw")
        if rc.aux_position(pwm) != "low":
            seen = (
                f"no RC_CHANNELS after the heartbeat and at most {RELEASE_MAX_AGE_S:g} s old" if pwm is None
                else f"{pwm} us"
            )
            problems.append(f"the arm switch (CH{arm_channel}) is not at DISARM ({seen})")
    return problems


def disarmed_problems(link: MavLink, arm_channel: int) -> list[str]:
    """The one safety gate before every prompt that moves the emergency stop
    to RUN (the first one and the release after the arm test) and before the
    RC loss test. Waits for an autopilot heartbeat that arrives after this
    call, then for an RC_CHANNELS frame that arrives after that heartbeat,
    then grades everything read up to the end of both waits
    (release_blockers): an arm during the RC wait is seen, and both readings
    must be at most RELEASE_MAX_AGE_S old, so a DISARM frame from before a
    late heartbeat never permits RUN. Empty when the vehicle is proven
    disarmed with the arm switch at DISARM."""
    since = link.rx_seq
    if link.heartbeat_after(since, DISARMED_HEARTBEAT_TIMEOUT_S):
        hb_seq = link.last_seq.get("AP_HEARTBEAT", 0)
        try:
            link.wait(lambda: link.last_seq.get("RC_CHANNELS", 0) > hb_seq, FRESH_TIMEOUT_S, "fresh RC_CHANNELS")
        except LinkTimeout:
            pass
    return release_blockers(link, arm_channel, since)


def interlock_on(link: MavLink, channel: int, timeout: float = 1.0) -> bool:
    """The emergency stop channel reads STOP (high) in an RC_CHANNELS frame
    that arrived after this call. No fresh frame: not proven."""
    since = link.last_seq.get("RC_CHANNELS", 0)
    try:
        link.wait(lambda: link.last_seq.get("RC_CHANNELS", 0) > since, timeout, "fresh RC_CHANNELS")
    except LinkTimeout:
        return False
    return link.alive() and rc.aux_position(channel_pwm(link, channel)) == "high"


def run_switch_steps(
    link: MavLink,
    mapping: rc.RcMapping,
    mode: str,
    ui: Ui,
    step_timeout: float,
    baseline: Mapping[str, float] | None = None,
) -> list[rc.StepResult]:
    """mode: "interactive" (operator moves the switches) or "sitl" (the tool
    sends RC overrides to a loopback simulator). baseline: the downloaded
    parameter table.

    The arm step runs only after the Motor Emergency Stop step passed, only
    while the stop channel still reads STOP, only while the arm and stop
    functions read back as checked, and only if no parameter changed since
    the download and the vehicle never reported ARMED; all of it is checked
    again after the last read before the prompt (arm_prompt_blockers).
    Otherwise the arm switch is never moved (no prompt, no override): the arm
    test is aborted and only the steps that put switches back run.

    Every step that moves the emergency stop to RUN (the first one and the
    release after the arm test) runs only after disarmed_problems() proved
    the vehicle disarmed, never armed in the run, with the arm switch at
    DISARM. Otherwise the stop stays at STOP and the switch test stops there:
    no later step is run. An armed heartbeat or an arming notice at any time
    of the switch test fails it."""
    plan = rc.build_switch_plan(mapping)
    results: list[rc.StepResult] = []
    interlock_passed = False
    interlock_channel: int | None = None
    stop_held = False
    halted: str | None = None  # the switch test stopped: why
    armed_during: list[str] = []
    current = {"key": "", "armed_events": len(link.armed_events)}

    def watch_armed(_msg) -> None:
        # the link records armed heartbeats and arming notices (chunked texts
        # joined) before it calls the listeners
        if len(link.armed_events) > current["armed_events"]:
            current["armed_events"] = len(link.armed_events)
            armed_during.append(current["key"])

    link.listeners.append(watch_armed)
    try:
        if mode == "sitl":
            link.rc_override_values = rc.sitl_start_channels(mapping)  # the stop at STOP until the RUN gate
            link.pump(1.0)
        for step in plan:
            current["key"] = step.key
            link.phase = f"rc_switches ({step.key})"
            if halted is not None:
                results.append(rc.StepResult(step, FAIL, None, f"not run: the switch test stopped ({halted})", ran=False))
                continue
            if step.needs_interlock:
                if not interlock_passed or interlock_channel is None:
                    problems = ["the Motor Emergency Stop was not proven ON"]
                else:
                    problems = arm_gate_problems(link, mapping, baseline)
                    if not problems and not interlock_on(link, interlock_channel):
                        problems = ["the Motor Emergency Stop no longer reads STOP"]
                    if not problems:
                        # interlock_on() read more frames: grade them, then prompt with no read in between
                        problems = arm_prompt_blockers(link, interlock_channel, baseline)
                if problems:
                    reason = "; ".join(problems)
                    results.append(rc.StepResult(
                        step, FAIL, None,
                        f"not run: {reason}. The arm test was aborted and the arm switch was not moved, so the vehicle "
                        "cannot arm",
                        ran=False,
                    ))
                    if mode == "interactive":
                        ui.say(f"     ABORT: {reason}. Do NOT move the arm switch. Leave it at DISARM")
                    continue
            if step.needs_disarmed:
                problems = disarmed_problems(link, mapping.arm_channels[0])
                if problems:
                    stop_held = True
                    reason = "; ".join(problems)
                    halted = f"{step.key} not run: {reason}"
                    results.append(rc.StepResult(
                        step, FAIL, None,
                        f"not run: {reason}. The Motor Emergency Stop stays at STOP and the switch test stops here",
                        ran=False,
                    ))
                    if mode == "sitl":
                        link.rc_override_values[step.channel] = rc.AUX_TARGET_PWM["high"]  # type: ignore[index]
                    elif step.restore:
                        ui.say(
                            f"     ABORT: {reason}. Leave the Motor Emergency Stop at STOP. Disarm the vehicle and put "
                            "the arm switch at DISARM before you release it"
                        )
                    else:
                        ui.say(
                            f"     ABORT: {reason}. Put the Motor Emergency Stop at STOP now and leave it there. Disarm "
                            "the vehicle and put the arm switch at DISARM. The switch test is stopped"
                        )
                    continue
            text_index = len(link.statustexts)
            step_seq = link.rx_seq
            if mode == "interactive":
                ui.say(f"  -> {step.prompt}")
            else:
                link.rc_override_values[step.channel] = step.target_pwm()  # type: ignore[index]
            reached, pwm = wait_for_step(link, step, step_timeout if mode == "interactive" else 5.0)
            held_seq = link.rx_seq  # the switch has been held in place since before this point
            failures: list[str] = []
            warnings: list[str] = []
            if reached and step.expect_text:
                try:
                    link.wait_text(step.expect_text, 4.0, start=text_index)
                except LinkTimeout:
                    failures.append(f"no STATUSTEXT {step.expect_text!r}")
            if reached and step.expect_mode is not None:
                expect_mode = step.expect_mode

                def mode_reported() -> bool:
                    # a cached heartbeat (indoors: LAND from position 5) never counts
                    return (
                        link.alive() and link.last_seq.get("AP_HEARTBEAT", 0) > held_seq
                        and link.mode() == expect_mode
                    )

                try:
                    link.wait(mode_reported, MODE_CHECK_TIMEOUT_S, "mode change")
                except LinkTimeout:
                    name = rc.COPTER_MODE_NAMES.get(step.expect_mode, step.expect_mode)
                    fresh = link.last_seq.get("AP_HEARTBEAT", 0) > held_seq
                    seen = link.mode() if fresh else "unknown: no autopilot heartbeat after the switch moved"
                    message = f"the vehicle did not enter {name} (mode is {seen})"
                    if mode == "sitl":
                        failures.append(message)
                    elif step.expect_mode not in rc.MODES_NEEDING_POSITION:
                        failures.append(message + f": {name} needs no position, the autopilot must accept it")
                    else:
                        warnings.append(message + ": normal on a bench without a position estimate")
            if reached and step.expect_not_armed:
                failures += verify_not_armed(link, step_seq)
            result = rc.grade_step(step, reached, pwm, failures)
            if result.status == PASS and warnings:
                result = rc.StepResult(step, WARN, pwm, result.detail + "; " + "; ".join(warnings))
            if step.interlock:
                interlock_passed = result.status in (PASS, WARN)
                interlock_channel = step.channel
            results.append(result)
            if mode == "interactive":
                ui.say(f"     {result.status}: {result.detail}")
        if mode == "sitl":
            baseline_channels = rc.sitl_baseline_channels(mapping)
            if stop_held:
                # the vehicle is not proven disarmed: the emergency stop stays at STOP
                baseline_channels[mapping.estop_channels[0]] = rc.AUX_TARGET_PWM["high"]
            link.rc_override_values = baseline_channels
            link.pump(0.5)
    finally:
        link.listeners.remove(watch_armed)
    if armed_during:
        keys = ", ".join(dict.fromkeys(armed_during))
        results = [
            r if r.step.key not in armed_during else rc.StepResult(
                r.step, FAIL, r.pwm, f"{r.detail}; the vehicle reported ARMED during this step", ran=r.ran,
            )
            for r in results
        ]
        if not any(r.status == FAIL and "ARMED" in r.detail for r in results):
            results[-1] = rc.StepResult(results[-1].step, FAIL, results[-1].pwm, f"the vehicle reported ARMED ({keys})")
    return results


def prompt_fence(link: MavLink) -> bool:
    """After a prompt of the RC loss test: read for RC_LOSS_DRAIN_S, then
    until a TIMESYNC challenge sent now is answered. On a first-in first-out
    link every frame queued before the prompt has been read when the answer
    arrives. False if the autopilot did not answer."""
    link.pump(RC_LOSS_DRAIN_S)
    return link.ping() is not None


def step_rc_loss(link: MavLink, mode: str, ui: Ui, timeout: float, arm_channel: int | None = None) -> CheckResult:
    """Transmitter off: the autopilot must see the RC link go away, and come
    back. A CRSF receiver stops sending channel frames when the link is lost.
    A receiver that holds the last values hides the loss from the autopilot.

    Runs only on a vehicle that fresh telemetry shows disarmed, never armed
    in the run, with the arm switch (arm_channel) at DISARM: checked before
    the test (disarmed_problems) and again right before the OFF prompt, after
    the queue was read (release_blockers). After each prompt the tool reads
    for RC_LOSS_DRAIN_S and then until a TIMESYNC challenge sent after the
    prompt is answered (prompt_fence); everything read up to that answer,
    frames queued before the prompt included, is ignored. The loss needs
    RC_LOSS_CONFIRM SYS_STATUS in a row without RC health after that point.
    On a real vehicle the return must also come from the receiver: an
    RC_CHANNELS frame with 8 or more channels and a receiver signal report
    (RC overrides carry neither). An armed heartbeat or arming notice during
    the test fails it."""
    title = RC_LOSS_TITLE
    wait_s = timeout if mode == "interactive" else 15.0
    need_receiver = mode != "sitl"
    if arm_channel is not None:
        problems = disarmed_problems(link, arm_channel)
        if problems:
            if mode == "interactive":
                ui.say("     ABORT: " + "; ".join(problems) + ". The transmitter-off test is not run")
            return CheckResult(
                "rc_loss", title, FAIL, "not run: the vehicle is not proven disarmed with the arm switch at DISARM",
                problems + ["the transmitter-off test runs only on a disarmed vehicle"],
            )
    seen = {"phase": "", "watermark": 0, "unhealthy": 0, "lost": False, "back": False, "receiver": False}

    def listener(msg) -> None:
        if link.rx_seq <= seen["watermark"]:
            return  # read before the prompt of this phase
        mtype = msg.get_type()
        if seen["phase"] == "off" and mtype == "SYS_STATUS":
            if msg.onboard_control_sensors_health & checks.SYS_STATUS_RC:
                seen["unhealthy"] = 0
            else:
                seen["unhealthy"] += 1
                if seen["unhealthy"] >= RC_LOSS_CONFIRM:
                    seen["lost"] = True
        elif seen["phase"] == "on":
            if mtype == "SYS_STATUS" and msg.onboard_control_sensors_health & checks.SYS_STATUS_RC:
                seen["back"] = True
            elif mtype == "RC_CHANNELS" and checks.receiver_frame(msg.chancount, msg.rssi):
                seen["receiver"] = True

    saved = link.rc_override_values
    start_seq = link.rx_seq
    link.phase = "rc_loss"
    fenced = {"off": False, "on": False}
    link.listeners.append(listener)
    try:
        link.pump(RC_LOSS_DRAIN_S)  # what is queued from before the OFF prompt is read here and ignored
        problems = release_blockers(link, arm_channel)  # no read between this and the OFF prompt
        if problems:
            if mode == "interactive":
                ui.say("     ABORT: " + "; ".join(problems) + ". The transmitter-off test is not run")
            return CheckResult(
                "rc_loss", title, FAIL,
                "not run: the vehicle is not proven disarmed with the arm switch at DISARM right before the OFF prompt",
                problems + ["the transmitter-off test runs only on a disarmed vehicle"],
            )
        if mode == "interactive":
            ui.say("  -> Switch the transmitter OFF")
        else:
            link.rc_override_values = None
        fenced["off"] = prompt_fence(link)
        seen["watermark"] = link.rx_seq
        seen["phase"] = "off"
        if fenced["off"]:
            try:
                link.wait(lambda: seen["lost"], wait_s, "RC loss")
            except LinkTimeout:
                pass
        lost = seen["lost"]
        if mode == "interactive":
            ui.say("     " + ("RC loss seen" if lost else "RC loss NOT seen"))
            ui.say("  -> Switch the transmitter ON")
        else:
            link.rc_override_values = saved
        seen["phase"] = ""
        fenced["on"] = prompt_fence(link)
        seen["watermark"] = link.rx_seq
        seen["phase"] = "on"
        if fenced["on"]:
            try:
                link.wait(lambda: seen["back"] and (seen["receiver"] or not need_receiver), wait_s, "RC back")
            except LinkTimeout:
                pass
    finally:
        link.listeners.remove(listener)
    armed = link.armed_since(start_seq)
    if armed:
        return CheckResult(
            "rc_loss", title, FAIL, "the vehicle reported ARMED during the transmitter-off test",
            [what for (_, _, _, what) in armed[:5]] + ["disarm now; the test never arms the vehicle"],
        )
    unfenced = [phase.upper() for phase in ("off", "on") if not fenced[phase]]
    if unfenced:
        return CheckResult(
            "rc_loss", title, FAIL, "RC loss not proven: the autopilot did not answer after the "
            + " and ".join(unfenced) + " prompt",
            [
                f"no TIMESYNC answer within {FRESH_TIMEOUT_S:g} s of a challenge sent after the prompt: frames queued "
                "before the prompt cannot be told apart from evidence produced after it",
            ],
        )
    if not lost:
        return CheckResult(
            "rc_loss", title, FAIL, "the autopilot still saw RC input with the transmitter off",
            [
                "the receiver must stop its output on link loss: CRSF does, a PWM receiver needs failsafe No Pulses (docs/05)",
                f"only SYS_STATUS that arrived after the OFF prompt counts, {RC_LOSS_CONFIRM} in a row without RC health",
            ],
        )
    if not seen["back"]:
        return CheckResult("rc_loss", title, FAIL, "RC input did not come back")
    if need_receiver and not seen["receiver"]:
        return CheckResult(
            "rc_loss", title, FAIL, "RC came back without receiver evidence",
            [
                "no RC_CHANNELS frame with 8 or more channels and a receiver signal report after the transmitter "
                "was switched on: the input may be MAVLink RC overrides, not the receiver",
            ],
        )
    return CheckResult("rc_loss", title, PASS, "RC loss detected and recovered")


def step_rc(link: MavLink, vehicle_params: dict, mode: str, ui: Ui, args) -> list[CheckResult]:
    results: list[CheckResult] = []
    mapping = rc.read_rc_mapping(vehicle_params, args.env)
    title = "RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source"

    def rc_loss_not_run(reason: str) -> CheckResult:
        return CheckResult("rc_loss", RC_LOSS_TITLE, SKIP, f"not run: {reason}")

    if mode == "sitl":
        link.rc_override_values = rc.sitl_start_channels(mapping) if mapping.ok else {1: 1500, 2: 1500, 3: 1000, 4: 1500}
    override = mode == "sitl"

    def have_input() -> bool:
        count, _, values = rc_snapshot(link)
        return checks.rc_input_present(count, values)

    try:
        link.wait(have_input, 8.0, "RC_CHANNELS")
    except LinkTimeout:
        pass
    chancount, rssi, channels = rc_snapshot(link)
    results.append(checks.check_rc_link(chancount, rssi, channels, override))
    if not mapping.ok:
        results.append(CheckResult("rc_switches", title, FAIL, "switch mapping is wrong", mapping.problems))
        results.append(rc_loss_not_run("switch mapping is wrong"))
        return results
    data = {
        "mode_channel": mapping.mode_channel,
        "arm_channel": mapping.arm_channels[0],
        "estop_channel": mapping.estop_channels[0],
        "ekf_source_channel": mapping.ekf_channels[0],
        "fltmodes": mapping.fltmodes,
    }
    if not checks.rc_input_present(chancount, channels):
        results.append(CheckResult("rc_switches", title, FAIL, "no RC input, switches not tested", data=data))
        results.append(rc_loss_not_run("no RC input"))
        return results
    if mode == "non-interactive":
        detail = []
        for name, channel in (("arm", data["arm_channel"]), ("emergency stop", data["estop_channel"]), ("EKF source", data["ekf_source_channel"])):
            detail.append(f"CH{channel} ({name}): {channels.get(channel)} us, position {rc.aux_position(channels.get(channel))}")
        detail.append(f"CH{mapping.mode_channel} (flight mode): {channels.get(mapping.mode_channel)} us, position {rc.mode_position(channels.get(mapping.mode_channel))}")
        detail.append("switch transitions were not tested: run again with --interactive")
        results.append(CheckResult("rc_switches", title, SKIP, "mapping correct, transitions not tested", detail, data))
        results.append(rc_loss_not_run("non-interactive mode, run again with --interactive"))
        return results
    if mode == "interactive":
        ui.say("")
        ui.say("RC switch test. The arm switch is tested with the Motor Emergency Stop ON.")
        if not ui.is_tty():
            results.append(CheckResult(
                "rc_switches", title, SKIP, "standard input is not a terminal: PROPS OFF must be typed by the operator",
                data=data,
            ))
            results.append(rc_loss_not_run("the propellers were not confirmed off at a terminal"))
            return results
        answer = ui.ask(f"Propellers must be OFF. Type {PROPS_OFF_PHRASE} to continue: ")
        if answer.strip().upper() != PROPS_OFF_PHRASE:
            results.append(CheckResult("rc_switches", title, SKIP, "operator did not confirm that the propellers are off", data=data))
            results.append(rc_loss_not_run("the propellers were not confirmed off"))
            return results
    step_results = run_switch_steps(link, mapping, mode, ui, args.step_timeout, baseline=vehicle_params)
    graded = [r for r in step_results if not r.step.restore]
    status = checks.worst([r.status for r in step_results])
    data["steps"] = [
        {"key": r.step.key, "channel": r.step.channel, "expect": r.step.expect, "status": r.status, "pwm": r.pwm, "detail": r.detail}
        for r in step_results
    ]
    passed = sum(1 for r in graded if r.status in (PASS, WARN))
    details = [f"{r.step.key}: {r.status}: {r.detail}" for r in step_results if r.status != PASS]
    aborted = [r.step.key for r in step_results if not r.ran]
    data["aborted"] = aborted
    summary = f"{passed} of {len(graded)} switch positions verified"
    if any(r.step.needs_interlock for r in step_results if not r.ran):
        summary += ", arm test ABORTED (the arm switch was not moved)"
    if any(r.step.needs_disarmed for r in step_results if not r.ran):
        summary += ", emergency stop HELD at STOP (vehicle not proven disarmed with the arm switch at DISARM)"
    results.append(CheckResult("rc_switches", title, status, summary, details, data))
    if aborted:
        results.append(rc_loss_not_run("the switch test was aborted: " + ", ".join(aborted) + " not run"))
    elif args.skip_rc_loss:
        results.append(CheckResult(
            "rc_loss", RC_LOSS_TITLE, SKIP, "not run: --skip-rc-loss",
            ["the transmitter-off failsafe test was skipped on request: run it before a flight sign-off"],
        ))
    else:
        results.append(step_rc_loss(link, mode, ui, args.step_timeout, arm_channel=mapping.arm_channels[0]))
    return results


def nonfinite_ekf(link: MavLink) -> list[str]:
    """Every NaN or infinite EKF_STATUS_REPORT field of the run so far, as
    "field (count)", the end-of-run collection included."""
    counts: dict[str, int] = {}
    for _, _, what in link.nonfinite:
        if what.startswith("EKF_STATUS_REPORT."):
            name = what.split(".", 1)[1]
            counts[name] = counts.get(name, 0) + 1
    return [f"{name} ({count})" for name, count in sorted(counts.items())]


def with_nonfinite_ekf(result: CheckResult, link: MavLink) -> CheckResult:
    """The EKF result, failed if any EKF_STATUS_REPORT of the run had a NaN
    or infinite field (every field, not only the graded variances)."""
    bad = nonfinite_ekf(link)
    if not bad:
        return result
    detail = (
        "EKF_STATUS_REPORT with a field that is not a number during the run: " + ", ".join(bad)
        + ": the EKF is not healthy"
    )
    if detail in result.details:
        return result
    return CheckResult(result.id, result.title, FAIL, result.summary, [*result.details, detail], result.data)


def step_ekf(link: MavLink, env: str, threshold: float, settle: float, allow_no_gps: bool) -> CheckResult:
    """The newest EKF_STATUS_REPORT: flags and every variance field (velocity,
    position, compass graded against FS_EKF_THRESH; terrain altitude and
    airspeed must be real numbers). Any EKF_STATUS_REPORT of the run with a
    NaN or infinite field fails it; the end of the run grades it again."""
    title = "EKF status (EKF_STATUS_REPORT)"

    def evaluate() -> CheckResult:
        msg = link.request_fresh("EKF_STATUS_REPORT")
        if msg is None:
            return stale_result("ekf", title, link, "EKF_STATUS_REPORT")
        variances = {
            "velocity": msg.velocity_variance,
            "pos_horiz": msg.pos_horiz_variance,
            "pos_vert": msg.pos_vert_variance,
            "compass": msg.compass_variance,
        }
        finite_only = {
            "terrain_alt": msg.terrain_alt_variance,
            "airspeed": getattr(msg, "airspeed_variance", 0.0),
        }
        return checks.check_ekf(msg.flags, variances, env, threshold, allow_no_gps, finite_only)

    deadline = time.time() + settle
    result = evaluate()
    if not checks.ekf_threshold_valid(threshold):
        return with_nonfinite_ekf(result, link)  # FS_EKF_THRESH switches the EKF check off: waiting does not fix that
    while result.status == FAIL and time.time() < deadline:
        link.pump(1.0)
        result = evaluate()
    return with_nonfinite_ekf(result, link)


def step_prearm(link: MavLink, listen_s: float = 6.0, cycles: int = 2) -> CheckResult:
    """Runs the pre-arm checks `cycles` times and keeps the texts of each run:
    one lost STATUSTEXT must not turn a real failure into a bench warning."""
    per_cycle: list[list[str]] = []
    for _ in range(cycles):
        start = len(link.statustexts)
        link.run_prearm_checks()
        link.pump(listen_s)
        per_cycle.append([t for t in link.texts_since(start) if t.startswith("PreArm:")])
    status = link.request_fresh("SYS_STATUS")
    if status is None:
        return stale_result("prearm", "Pre-arm readiness (SYS_STATUS + STATUSTEXT)", link, "SYS_STATUS")
    return checks.check_prearm(
        status.onboard_control_sensors_present,
        status.onboard_control_sensors_enabled,
        status.onboard_control_sensors_health,
        [text for texts in per_cycle for text in texts],
        per_cycle,
    )


@dataclass
class FinalEvidence:
    """What the end of the run read. Every end-of-run grade is taken from the
    link state after this was collected, and nothing is read once the grading
    starts: a message that is still on the way is read first, then graded."""

    drain_seq: int  # receive position when the drain began
    reread_wanted: list[str] = field(default_factory=list)
    reread: dict[str, float] = field(default_factory=dict)  # answers to PARAM_REQUEST_READ sent after the drain
    status_watermark: int | None = None  # receive position after the second drain, when the last SYS_STATUS was asked for
    final_status_seq: int | None = None  # receive position of the SYS_STATUS that answered the last request
    challenge_sent: bool = False  # the TIMESYNC challenge (a nonce made after every other reading) was sent
    challenge_seq: int | None = None  # receive position of the TIMESYNC that echoed the nonce
    heartbeat_after: bool = False  # an autopilot heartbeat arrived after the challenge answer (after the last reading)

    @property
    def reread_missing(self) -> list[str]:
        return [name for name in self.reread_wanted if name not in self.reread]

    @property
    def challenge_answered(self) -> bool:
        return self.challenge_seq is not None


def final_reread_names(vehicle_params: dict, script_names: Sequence[str]) -> list[str]:
    """Safety settings that the end of the run reads again from the autopilot."""
    names = set(SAFETY_RULES) | set(script_names) | set(FINAL_REREAD_EXTRA) | {f"RC{n}_OPTION" for n in range(1, 17)}
    return sorted(name for name in names if name in vehicle_params)


def collect_final_evidence(link: MavLink, reread_names: Sequence[str]) -> FinalEvidence:
    """1. Drain: read what is still queued or on the way (a late script fault,
    a sagging pack, a parameter change). 2. Ask for fresh FENCE_STATUS and
    SYS_STATUS. 3. Read every safety setting again. 4. Drain again, so that
    SYS_STATUS and heartbeats queued before the vehicle answered (a radio
    buffer) are read, then ask for a last SYS_STATUS: only one that arrives
    after that point counts. 5. Send the TIMESYNC challenge: a random nonce
    made now, after every other reading, that only an autopilot that is
    still there can echo. A PARAM_VALUE, SYS_STATUS or heartbeat queued on
    the link before a disconnect cannot carry it. 6. Wait for a heartbeat
    after the answer: on a first-in first-out link it was sent after it."""
    link.phase = "final"
    evidence = FinalEvidence(drain_seq=link.rx_seq, reread_wanted=list(reread_names))
    link.pump(FINAL_DRAIN_S)
    if not link.alive():
        return evidence  # silent link: nothing below can be answered
    if as_int(link.params.get("FENCE_ENABLE", 0)) == 1:
        link.request_fresh("FENCE_STATUS")
    link.request_fresh("SYS_STATUS")
    if reread_names:
        evidence.reread = link.reread_params(reread_names)
    link.pump(FINAL_DRAIN_S)
    evidence.status_watermark = link.rx_seq
    if link.request_fresh("SYS_STATUS") is not None:
        seq = link.last_seq.get("SYS_STATUS", 0)
        if seq > evidence.status_watermark:
            evidence.final_status_seq = seq
    evidence.challenge_sent = True
    evidence.challenge_seq = link.ping()
    after = link.rx_seq if evidence.challenge_seq is None else evidence.challenge_seq
    evidence.heartbeat_after = link.heartbeat_after(after, FINAL_HEARTBEAT_TIMEOUT_S)
    return evidence


def fresh_since(link: MavLink, mtype: str, seq: int):
    """The newest copy of mtype if it arrived after receive position seq."""
    if link.last_seq.get(mtype, 0) > seq:
        return link.last.get(mtype)
    return None


def step_fence(link: MavLink, params: dict, env: str, evidence: FinalEvidence) -> CheckResult:
    breach = None
    if as_int(params.get("FENCE_ENABLE", 0)) == 1:
        msg = fresh_since(link, "FENCE_STATUS", evidence.drain_seq)
        breach = None if msg is None else msg.breach_status
    return checks.check_fence(params, env, breach)


def step_battery(link: MavLink, params: dict, evidence: FinalEvidence) -> CheckResult:
    """The newest SYS_STATUS of the end of the run, after the drain."""
    status = fresh_since(link, "SYS_STATUS", evidence.drain_seq)
    if status is None:
        return stale_result("battery", "Battery voltage (SYS_STATUS)", link, "SYS_STATUS")
    return checks.check_battery(status.voltage_battery / 1000.0, params, as_int(params.get("SBG_CELLS", 4)))


def step_scripts(link: MavLink) -> CheckResult:
    """Every STATUSTEXT of the run (the end-of-run collection and chunked
    texts that never finished included), graded with its severity, the alive
    counters, and every NAMED_VALUE_FLOAT for NaN or infinity."""
    texts = [(severity, text) for (_, severity, text) in link.statustexts] + link.incomplete_texts()
    faults = checks.script_fault_texts(texts)
    # autopilot texts that were lost can hold a script fault: never a pass
    faults += [f"STATUSTEXT lost: {fault}" for fault in link.evidence_faults()]
    counters: dict[str, checks.AliveCounter | None] = {}
    for name in checks.SCRIPT_ALIVE_COUNTERS:
        count = link.named_count.get(name, 0)
        if not count:
            counters[name] = None
            continue
        _, first_value = link.named_first[name]
        advances = link.named_advances.get(name, 0)
        counters[name] = checks.AliveCounter(
            count, first_value, link.named[name], round(link.age("NAMED:" + name), 2),
            advances=advances,
            advance_age_s=round(link.age("NAMED_RISE:" + name), 2) if advances else None,
            decreases=link.named_decreases.get(name, 0),
            nonfinite=link.named_nonfinite.get(name, 0),
        )
    return checks.check_scripts(faults, counters, dict(link.named_nonfinite))


def step_params_final(
    expected: dict, downloaded: dict[str, float], initial: list[ParamDiff], link: MavLink, evidence: FinalEvidence,
) -> CheckResult:
    """The parameter table at the end of the run (download plus every
    PARAM_VALUE since, the end-of-run re-read included) must still be the one
    that was diffed. A value that changed and changed back during the run
    fails too: every PARAM_VALUE since the download started is kept, frame by
    frame, so a change and its undo in one receive batch (even inside the
    download) is found."""
    title = "Parameters unchanged at the end of the run"
    if not downloaded:
        return CheckResult("params_final", title, FAIL, "no parameter table was downloaded")
    final = dict(link.params)
    changed = sorted(
        name for name in set(downloaded) | set(final)
        if name not in final or name not in downloaded or not same_value(final[name], downloaded[name])
    )
    since = link.params_download_seq or 0
    excursions: dict[str, list[float]] = {}
    for seq, name, value in link.param_history:
        if seq > since and name not in changed and (name not in downloaded or not same_value(value, downloaded[name])):
            excursions.setdefault(name, []).append(value)
    transient = sorted(excursions)
    missing = evidence.reread_missing
    before = {d.name: d.actual for d in initial}
    new_diffs = [d for d in diff_profile(expected, final) if d.name not in before or before[d.name] != d.actual]
    details = [f"{name}: {downloaded.get(name)} at the download, {final.get(name)} now" for name in changed[:20]]
    details += [
        f"{name}: {downloaded.get(name)} at the download and now, but {', '.join(format(v, 'g') for v in excursions[name][:3])} "
        "during the run"
        for name in transient[:20]
    ]
    details += [
        f"{d.name}: now {'missing' if d.missing else format(d.actual, 'g')}, profile {d.expected:g} ({d.source})"
        for d in new_diffs
    ]
    if missing:
        details.append(f"not read back at the end of the run: {', '.join(missing[:10])}" + (" ..." if len(missing) > 10 else ""))
    data = {
        "changed": changed, "transient": transient, "new_mismatches": [d.name for d in new_diffs],
        "reread": len(evidence.reread), "reread_missing": missing,
    }
    if changed or new_diffs or transient or missing:
        parts = []
        if changed or new_diffs:
            parts.append(f"{len(changed)} parameter(s) changed during the run")
        if transient:
            parts.append(f"{len(transient)} changed and changed back")
        if missing:
            parts.append(f"{len(missing)} not read back at the end")
        return CheckResult("params_final", title, FAIL, ", ".join(parts), details, data)
    return CheckResult(
        "params_final", title, PASS,
        f"no parameter changed during the run ({len(final)} read, {len(evidence.reread)} read again at the end)", data=data,
    )


def step_link_final(link: MavLink, evidence: FinalEvidence) -> CheckResult:
    """The autopilot answered requests sent at the end of the run, echoed the
    nonce of the TIMESYNC challenge sent after every other reading, and a
    heartbeat arrived after that answer. Queued messages from a vehicle that
    has gone cannot echo a nonce made after they were sent. The sender checks
    of the link (sequence, time stamps, a second autopilot) must be clean,
    and no autopilot frame may have been lost to a cap (evidence_faults)."""
    title = "MAVLink link alive at the end of the run"
    hb_age = link.heartbeat_age()
    missing = evidence.reread_missing
    data = {
        "autopilot": list(link.autopilot) if link.autopilot else None,
        "heartbeat_age_s": None if hb_age == float("inf") else round(hb_age, 2),
        "heartbeat_after_last_reading": evidence.heartbeat_after,
        "reread_answered": len(evidence.reread),
        "reread_wanted": len(evidence.reread_wanted),
        "final_challenge": "TIMESYNC nonce" if evidence.challenge_sent else None,
        "final_challenge_answered": evidence.challenge_answered,
        "foreign_senders": {f"{sysid}/{compid}": count for (sysid, compid), count in sorted(link.foreign.items())},
        "security": link.security_summary(),
        "prelock_overflow": link.prelock_lost,
        "prelock_overflow_kept": link.prelock_lost_kept,
        "chunk_overflow": link.chunk_overflow,
    }
    problems: list[str] = []
    if evidence.final_status_seq is None:
        problems.append(
            f"no SYS_STATUS answered the last request within {FRESH_TIMEOUT_S:g} s "
            "(frames queued before it were drained first and do not count)"
        )
    if missing:
        problems.append(
            f"{len(missing)} of {len(evidence.reread_wanted)} parameter(s) not answered at the end of the run: "
            "the autopilot does not answer requests sent now"
        )
    if not evidence.challenge_sent:
        problems.append("the TIMESYNC challenge was not sent: the link was silent at the end of the run")
    elif not evidence.challenge_answered:
        problems.append(
            "the autopilot did not echo the last request of the run (a TIMESYNC challenge with a random nonce made "
            f"after every other reading) within {FRESH_TIMEOUT_S:g} s: frames still queued on the link can come "
            "from a vehicle that is gone, and none of them can carry that nonce"
        )
    if not evidence.heartbeat_after:
        problems.append(
            f"no autopilot heartbeat arrived after the last reading (waited {FINAL_HEARTBEAT_TIMEOUT_S:g} s): "
            "messages still queued on the link can come from a vehicle that is gone"
        )
    if not link.alive():
        problems.append(f"last autopilot heartbeat {_age_text(hb_age)} (limit {MAX_HEARTBEAT_AGE_S:g} s)")
    if problems:
        return CheckResult(
            "link", title, FAIL, "link lost before the end of the run",
            problems + ["results that rely on the end of the run cannot be trusted"], data,
        )
    lost = link.evidence_faults()
    if lost:
        return CheckResult(
            "link", title, FAIL, "autopilot frames were lost: the run cannot prove what they said", lost, data,
        )
    anomalies = link.sender_anomalies()
    if anomalies:
        return CheckResult(
            "link", title, FAIL, "sender checks failed: some frames may not come from the autopilot", anomalies, data,
        )
    sysid, compid = link.autopilot  # type: ignore[misc]
    return CheckResult(
        "link", title, PASS,
        f"autopilot {sysid}/{compid}: {len(evidence.reread)} parameters answered at the end, "
        "TIMESYNC challenge echoed, heartbeat after it",
        data=data,
    )


def step_disarmed(link: MavLink, evidence: FinalEvidence) -> CheckResult:
    """The vehicle never armed: no autopilot heartbeat with the armed flag
    and no arming notice (STATUSTEXT "Arming motors") at any time of the
    run, no autopilot frame lost to a cap (evidence_faults), and the
    heartbeat after the last reading shows it disarmed."""
    title = "Vehicle disarmed for the whole run (heartbeats, arming notices)"
    events = list(link.armed_events)
    phases = list(dict.fromkeys(phase or "start" for (_, _, phase, _) in events))
    data = {
        "autopilot_heartbeats": link.ap_heartbeats,
        "armed_events": len(events),
        "armed_phases": phases,
        "armed_at_end": link.armed(),
        "prelock_overflow": link.prelock_lost,
        "chunk_overflow": link.chunk_overflow,
    }
    problems: list[str] = []
    if events:
        problems.append(
            f"the vehicle reported ARMED {len(events)} time(s) during the run, in: {', '.join(phases)}. "
            "A props-off bench run never arms"
        )
        problems += [f"{phase or 'start'}: {what}" for (_, _, phase, what) in events[:5]]
    problems += [f"arming evidence lost: {fault}" for fault in link.evidence_faults()]
    if not evidence.heartbeat_after:
        problems.append("no autopilot heartbeat after the last reading: the armed state at the end is not proven")
    elif link.armed():
        problems.append("the vehicle is ARMED at the end of the run. Disarm now")
    if problems:
        return CheckResult("disarmed", title, FAIL, "the vehicle was not disarmed for the whole run", problems, data)
    return CheckResult(
        "disarmed", title, PASS,
        f"disarmed in all {link.ap_heartbeats} autopilot heartbeats, no arming notice", data=data,
    )


def signing_note(security: dict) -> str:
    frames = security.get("frames", 0)
    signed = security.get("signed_frames", 0)
    if signed == 0:
        return (
            f"MAVLink 2 signing: not active (0 of {frames} autopilot frames signed). On an unsigned link the system "
            "and component IDs are the only sender identity and any device on the link can forge them. The tool "
            "locks onto one autopilot and checks packet sequence and time stamps: that finds a careless second "
            "sender, not one that controls the link (verification/VERIFICATION.md, threat boundary)."
        )
    return (
        f"MAVLink 2 signing: {signed} of {frames} autopilot frames carried a signature. This tool holds no signing "
        "key, so it did not verify them; it does not claim an authenticated sender."
    )


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------


def run(args, ui: Ui | None = None, link_factory: Callable[..., MavLink] = MavLink) -> int:
    ui = ui or Ui()
    mode = "interactive" if args.interactive else "sitl" if args.sitl else "non-interactive"
    if mode == "sitl" and not is_loopback(args.connect):
        ui.say("--sitl sends RC overrides. It is refused on anything but a loopback TCP or UDP endpoint.")
        return 3
    try:
        profile: Profile = load_profile(
            args.battery, args.env, args.opendroneid, args.params_dir, args.profile_base, args.extra_overlay
        )
    except (FileNotFoundError, ValueError) as exc:
        ui.say(f"profile error: {exc}")
        return 3
    overrides = profile_overrides(args.params_dir, args.profile_base)
    integrity = check_profile_integrity(profile, overrides)
    expected = profile.expected
    scripts_dir = args.scripts_dir or str(default_metadata_path().parent.parent / "scripts")
    try:
        script_names = sorted(script_params_from_dir(scripts_dir))
    except OSError:
        script_names = []

    started = datetime.now(timezone.utc)
    ui.say(f"x500-preflight {__version__}: {args.battery} battery, {args.env} environment, mode {mode}")
    ui.say(f"profile: {', '.join(profile.file_names + profile.extra_names)} ({len(expected)} parameters)")
    ui.say(f"connecting to {args.connect} ...")
    try:
        link = link_factory(args.connect, baud=args.baud, connect_timeout=args.connect_timeout)
        link.wait_heartbeat(args.connect_timeout)
    except (LinkError, LinkTimeout) as exc:
        ui.say(f"link error: {exc}")
        return 3

    results: list[CheckResult] = []
    notes: list[str] = []
    vehicle_sim: list[str] = []

    def record(result: CheckResult) -> None:
        results.append(result)
        ui.say(f"[{result.status:4}] {result.title}: {result.summary}")
        for detail in result.details:
            ui.say(f"         {detail}")

    try:
        link.phase = "start"
        record(integrity)
        request_streams(link)
        record(step_firmware(link))

        link.phase = "parameters"
        ui.say("reading parameters ...")
        try:
            vehicle_params = link.fetch_all_params()
        except LinkError as exc:
            record(CheckResult("params", "Parameters against the selected profile", FAIL, str(exc)))
            vehicle_params = {}
        vehicle_sim = sim_params(vehicle_params)
        if mode == "sitl":
            refusal = sitl_refusal(vehicle_params, ui, args)
            if refusal:
                ui.say(refusal)
                return 3
        diffs: list[ParamDiff] = []
        if vehicle_params:
            diffs = diff_profile(expected, vehicle_params)
            record(checks.check_params(diffs, len(expected), len(vehicle_params), script_names))
            record(checks.check_calibration(vehicle_params))

        link.phase = "sensors"
        request_streams(link)
        for result in step_mtf(link, expected, args.sensor_window):
            record(result)

        link.phase = "rc"
        for result in step_rc(link, vehicle_params, mode, ui, args):
            record(result)

        # 0 is not replaced by the default: FS_EKF_THRESH 0 switches the check off and fails it
        threshold = vehicle_params.get("FS_EKF_THRESH", 0.8)
        link.phase = "ekf"
        record(step_ekf(link, args.env, threshold, args.settle, args.allow_no_gps))
        link.phase = "prearm"
        record(step_prearm(link))

        # End of the run: drain what is still on the way, read again, prove
        # the link with a TIMESYNC nonce echoed after the last reading and a
        # heartbeat after that answer. Only then grade.
        reread = final_reread_names(vehicle_params, script_names)
        evidence = collect_final_evidence(link, reread)
        # the EKF again: a NaN that arrived in the end-of-run collection fails it
        for index, result in enumerate(results):
            if result.id == "ekf":
                regraded = with_nonfinite_ekf(result, link)
                if regraded is not result:
                    results[index] = regraded
                    ui.say(f"[{regraded.status:4}] {regraded.title}: graded again at the end of the run")
                    ui.say(f"         {regraded.details[-1]}")
        # the live table: the download plus every PARAM_VALUE since, the re-read included
        final_params = dict(link.params) if vehicle_params else {}
        record(step_fence(link, final_params, args.env, evidence))
        record(checks.check_failsafes(final_params, args.env))
        record(step_scripts(link))
        record(step_battery(link, final_params, evidence))
        record(step_params_final(expected, vehicle_params, diffs, link, evidence))
        record(step_link_final(link, evidence))
        record(step_disarmed(link, evidence))
    finally:
        link.rc_override_values = None
        link.close()

    if mode == "sitl":
        notes.append("Simulator run: the tool sent RC overrides in place of the transmitter.")
    if profile.extra:
        notes.append("Extra overlays were part of the expected profile: " + ", ".join(profile.extra_names))
    if overrides:
        notes.append("Custom profile (" + ", ".join(overrides) + "): not a flight sign-off.")
    if args.skip_rc_loss:
        notes.append("--skip-rc-loss: the transmitter-off failsafe test was not run. Not a flight sign-off.")
    if args.env == "outdoor" and not args.opendroneid:
        notes.append(
            "Outdoor run without --opendroneid: Remote ID (DID_ENABLE 1, DID_OPTIONS 1) was not checked. "
            "Not a flight sign-off."
        )
    if vehicle_sim and mode != "sitl":
        notes.append(
            f"The vehicle advertises {len(vehicle_sim)} SIM_* parameter(s) ({', '.join(vehicle_sim[:3])}): "
            "a simulator or a SIM-on-hardware build. Not a flight sign-off."
        )
    if link.foreign:
        senders = ", ".join(f"{s}/{c} ({n})" for (s, c), n in sorted(link.foreign.items()))
        notes.append(f"Ignored {sum(link.foreign.values())} message(s) from other MAVLink senders: {senders}.")
    security = link.security_summary()
    notes.append(signing_note(security))
    for anomaly in link.sender_anomalies():
        notes.append("Sender check: " + anomaly + ".")
    info = RunInfo(
        connect=args.connect,
        mode=mode,
        battery=args.battery,
        env=args.env,
        opendroneid=args.opendroneid,
        profile_files=profile.file_names,
        started_utc=started,
        finished_utc=datetime.now(timezone.utc),
        extra_overlays=profile.extra_names,
        notes=notes,
        profile_sha256={
            **{item["name"]: item["sha256"] for item in integrity.data.get("files", [])},
            **{item["name"]: item["sha256"] for item in integrity.data.get("extra_overlays", [])},
        },
        profile_overrides=overrides,
        required_checks=list(REQUIRED_CHECKS),
        simulator_params=vehicle_sim,
        link_security=security,
    )
    md_path, json_path = write_reports(args.out_dir, info, results)
    verdict = checks.overall_verdict(results)
    ui.say("")
    ui.say(f"verdict: {verdict}")
    ui.say(f"report:  {md_path}")
    ui.say(f"         {json_path}")
    return {"PASS": 0, "FAIL": 1, "INCOMPLETE": 2}[verdict]


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return run(args)
    except KeyboardInterrupt:
        print("\ninterrupted")
        return 3


if __name__ == "__main__":
    sys.exit(main())
