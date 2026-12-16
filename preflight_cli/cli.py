"""x500-preflight: interactive props-off bench preflight over MAVLink.

Examples:
    x500-preflight --connect /dev/ttyACM0 --battery zeee --env outdoor --interactive
    x500-preflight --connect COM7:57600 --battery auline --env outdoor --opendroneid --interactive
    x500-preflight --connect udpin:0.0.0.0:14550 --battery zeee --env indoor --non-interactive
    x500-preflight --connect tcp:127.0.0.1:5760 --battery zeee --env outdoor --sitl --props-off

Exit codes: 0 PASS, 1 FAIL, 2 INCOMPLETE (a required step was not done), 3 usage or link error
(also: --sitl refused because the vehicle is not a simulator or the propellers were not confirmed off).

A report is a flight sign-off only if `valid_for_flight_signoff` is true: verdict
PASS, every required check present and done, the canonical profile files of
params/, no extra overlay and no simulator.
"""

from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime, timezone
from typing import Callable, Sequence

from . import __version__, checks, rc
from .checks import FAIL, PASS, SKIP, WARN, CheckResult
from .integrity import check_profile_integrity, profile_overrides
from .link import FRESH_TIMEOUT_S, MAV, MAX_HEARTBEAT_AGE_S, LinkError, LinkTimeout, MavLink, is_loopback
from .params import ParamDiff, default_metadata_path, diff_profile, script_params_from_dir
from .profiles import BATTERY_FILES, ENV_FILES, Profile, load_profile
from .report import RunInfo, write_reports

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

# Every check that a flight sign-off needs. A report without one of them, or
# with one of them NOT DONE, is not a flight sign-off.
REQUIRED_CHECKS = [
    "profile", "firmware", "params", "calibration", "mtf_range", "mtf_flow", "rc_link", "rc_switches", "rc_loss",
    "ekf", "prearm", "fence", "failsafes", "scripts", "battery", "params_final", "link",
]


class Ui:
    """Console input and output. Tests replace it with a scripted one."""

    def say(self, text: str = "") -> None:
        print(text, flush=True)

    def ask(self, prompt: str) -> str:
        try:
            return input(prompt)
        except EOFError:  # no terminal: nobody confirmed anything
            return ""


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="x500-preflight", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--connect", required=True, help="serial device (/dev/ttyACM0, COM7, COM7:57600), udpin:/udpout:/tcp: endpoint")
    parser.add_argument("--baud", type=int, default=None, help="serial baud rate (USB: any, SiK radio: 57600)")
    parser.add_argument("--battery", required=True, choices=sorted(BATTERY_FILES))
    parser.add_argument("--env", required=True, choices=sorted(ENV_FILES))
    parser.add_argument("--opendroneid", action="store_true", help="also expect opendroneid_template.param")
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


def sitl_refusal(vehicle_params: dict, ui: Ui, args) -> str | None:
    """--sitl drives the arm and mode switches. Before the first RC override
    the vehicle must prove that it is a simulator, and the operator must
    confirm that no propeller is fitted. Returns the reason for a refusal."""
    if not any(name.startswith("SIM_") for name in vehicle_params):
        return (
            "--sitl refused: the vehicle has no SIM_* parameters, so it is not a simulator. "
            "No RC override was sent. A real autopilot behind MAVProxy or mavlink-router looks "
            "the same on a loopback port."
        )
    if args.props_off:
        return None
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


def run_switch_steps(
    link: MavLink,
    mapping: rc.RcMapping,
    mode: str,
    ui: Ui,
    step_timeout: float,
) -> list[rc.StepResult]:
    """mode: "interactive" (operator moves the switches) or "sitl" (the tool
    sends RC overrides to a loopback simulator)."""
    plan = rc.build_switch_plan(mapping)
    results: list[rc.StepResult] = []
    if mode == "sitl":
        link.rc_override_values = rc.sitl_baseline_channels(mapping)
        link.pump(1.0)
    for step in plan:
        text_index = len(link.statustexts)
        if mode == "interactive":
            ui.say(f"  -> {step.prompt}")
        else:
            link.rc_override_values[step.channel] = step.target_pwm()  # type: ignore[index]
        reached, pwm = wait_for_step(link, step, step_timeout if mode == "interactive" else 5.0)
        failures: list[str] = []
        warnings: list[str] = []
        if reached and step.expect_text:
            try:
                link.wait_text(step.expect_text, 4.0, start=text_index)
            except LinkTimeout:
                failures.append(f"no STATUSTEXT {step.expect_text!r}")
        if reached and step.expect_mode is not None:
            try:
                link.wait(lambda: link.mode() == step.expect_mode, 3.0, "mode change")
            except LinkTimeout:
                name = rc.COPTER_MODE_NAMES.get(step.expect_mode, step.expect_mode)
                message = f"the vehicle did not enter {name} (mode is {link.mode()})"
                if mode == "sitl":
                    failures.append(message)
                else:
                    warnings.append(message + ": normal on a bench without a position estimate")
        if reached and step.expect_not_armed:
            link.pump(2.0)
            if link.armed():
                failures.append("the vehicle ARMED with the emergency stop on. Disarm now")
        result = rc.grade_step(step, reached, pwm, failures)
        if result.status == "PASS" and warnings:
            result = rc.StepResult(step, "WARN", pwm, result.detail + "; " + "; ".join(warnings))
        results.append(result)
        if mode == "interactive":
            ui.say(f"     {result.status}: {result.detail}")
    if mode == "sitl":
        link.rc_override_values = rc.sitl_baseline_channels(mapping)
        link.pump(0.5)
    return results


def step_rc_loss(link: MavLink, mode: str, ui: Ui, timeout: float) -> CheckResult:
    """Transmitter off: the autopilot must see the RC link go away, and come
    back. A CRSF receiver stops sending channel frames when the link is lost.
    A receiver that holds the last values hides the loss from the autopilot."""
    title = RC_LOSS_TITLE

    def rc_health() -> bool | None:
        """RC health bit of a fresh SYS_STATUS, None while the link is silent."""
        status = link.fresh("SYS_STATUS")
        if status is None:
            return None
        return bool(status.onboard_control_sensors_health & checks.SYS_STATUS_RC)

    saved = link.rc_override_values
    if mode == "interactive":
        ui.say("  -> Switch the transmitter OFF")
    else:
        link.rc_override_values = None
    try:
        link.wait(lambda: rc_health() is False, timeout if mode == "interactive" else 15.0, "RC loss")
        lost = True
    except LinkTimeout:
        lost = False
    if mode == "interactive":
        ui.say("     " + ("RC loss seen" if lost else "RC loss NOT seen"))
        ui.say("  -> Switch the transmitter ON")
    else:
        link.rc_override_values = saved
    try:
        link.wait(lambda: rc_health() is True, timeout if mode == "interactive" else 15.0, "RC back")
        back = True
    except LinkTimeout:
        back = False
    if not lost:
        return CheckResult(
            "rc_loss", title, FAIL, "the autopilot still saw RC input with the transmitter off",
            ["the receiver must stop its output on link loss: CRSF does, a PWM receiver needs failsafe No Pulses (docs/05)"],
        )
    if not back:
        return CheckResult("rc_loss", title, FAIL, "RC input did not come back")
    return CheckResult("rc_loss", title, PASS, "RC loss detected and recovered")


def step_rc(link: MavLink, vehicle_params: dict, mode: str, ui: Ui, args) -> list[CheckResult]:
    results: list[CheckResult] = []
    mapping = rc.read_rc_mapping(vehicle_params, args.env)
    title = "RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source"

    def rc_loss_not_run(reason: str) -> CheckResult:
        return CheckResult("rc_loss", RC_LOSS_TITLE, SKIP, f"not run: {reason}")

    if mode == "sitl":
        link.rc_override_values = rc.sitl_baseline_channels(mapping) if mapping.ok else {1: 1500, 2: 1500, 3: 1000, 4: 1500}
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
        answer = ui.ask(f"Propellers must be OFF. Type {PROPS_OFF_PHRASE} to continue: ")
        if answer.strip().upper() != PROPS_OFF_PHRASE:
            results.append(CheckResult("rc_switches", title, SKIP, "operator did not confirm that the propellers are off", data=data))
            results.append(rc_loss_not_run("the propellers were not confirmed off"))
            return results
    step_results = run_switch_steps(link, mapping, mode, ui, args.step_timeout)
    graded = [r for r in step_results if not r.step.restore]
    status = checks.worst([r.status for r in step_results])
    data["steps"] = [
        {"key": r.step.key, "channel": r.step.channel, "expect": r.step.expect, "status": r.status, "pwm": r.pwm, "detail": r.detail}
        for r in step_results
    ]
    passed = sum(1 for r in graded if r.status in (PASS, WARN))
    details = [f"{r.step.key}: {r.status}: {r.detail}" for r in step_results if r.status != PASS]
    results.append(CheckResult("rc_switches", title, status, f"{passed} of {len(graded)} switch positions verified", details, data))
    if args.skip_rc_loss:
        results.append(CheckResult(
            "rc_loss", RC_LOSS_TITLE, SKIP, "not run: --skip-rc-loss",
            ["the transmitter-off failsafe test was skipped on request: run it before a flight sign-off"],
        ))
    else:
        results.append(step_rc_loss(link, mode, ui, args.step_timeout))
    return results


def step_ekf(link: MavLink, env: str, threshold: float, settle: float, allow_no_gps: bool) -> CheckResult:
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
        return checks.check_ekf(msg.flags, variances, env, threshold, allow_no_gps)

    deadline = time.time() + settle
    result = evaluate()
    while result.status == FAIL and time.time() < deadline:
        link.pump(1.0)
        result = evaluate()
    return result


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


def step_fence(link: MavLink, params: dict, env: str) -> CheckResult:
    breach = None
    if int(params.get("FENCE_ENABLE", 0)) == 1:
        msg = link.request_fresh("FENCE_STATUS")
        breach = None if msg is None else msg.breach_status
    return checks.check_fence(params, env, breach)


def step_battery(link: MavLink, params: dict) -> CheckResult:
    status = link.request_fresh("SYS_STATUS")
    if status is None:
        return stale_result("battery", "Battery voltage (SYS_STATUS)", link, "SYS_STATUS")
    cells = int(params.get("SBG_CELLS", 4) or 4)
    return checks.check_battery(status.voltage_battery / 1000.0, params, cells)


def step_scripts(link: MavLink) -> CheckResult:
    faults = checks.script_fault_texts([text for (_, _, text) in link.statustexts])
    counters: dict[str, checks.AliveCounter | None] = {}
    for name in checks.SCRIPT_ALIVE_COUNTERS:
        count = link.named_count.get(name, 0)
        if not count:
            counters[name] = None
            continue
        _, first_value = link.named_first[name]
        counters[name] = checks.AliveCounter(count, first_value, link.named[name], round(link.age("NAMED:" + name), 2))
    return checks.check_scripts(faults, counters)


def step_params_final(expected: dict, downloaded: dict[str, float], initial: list[ParamDiff], link: MavLink) -> CheckResult:
    """The parameter table at the end of the run (download plus every
    PARAM_VALUE broadcast since) must still be the one that was diffed."""
    title = "Parameters unchanged at the end of the run"
    if not downloaded:
        return CheckResult("params_final", title, FAIL, "no parameter table was downloaded")
    final = dict(link.params)
    changed = sorted(
        name for name in set(downloaded) | set(final)
        if name not in final or name not in downloaded or final[name] != downloaded[name]
    )
    before = {d.name: d.actual for d in initial}
    new_diffs = [d for d in diff_profile(expected, final) if d.name not in before or before[d.name] != d.actual]
    details = [f"{name}: {downloaded.get(name)} at the download, {final.get(name)} now" for name in changed[:20]]
    details += [
        f"{d.name}: now {'missing' if d.missing else format(d.actual, 'g')}, profile {d.expected:g} ({d.source})"
        for d in new_diffs
    ]
    data = {"changed": changed, "new_mismatches": [d.name for d in new_diffs]}
    if changed or new_diffs:
        return CheckResult(
            "params_final", title, FAIL, f"{len(changed)} parameter(s) changed during the run", details, data
        )
    return CheckResult("params_final", title, PASS, f"no parameter changed during the run ({len(final)} read)", data=data)


def step_link_final(link: MavLink) -> CheckResult:
    title = "MAVLink link alive at the end of the run"
    status = link.request_fresh("SYS_STATUS")
    hb_age = link.heartbeat_age()
    data = {
        "autopilot": list(link.autopilot) if link.autopilot else None,
        "heartbeat_age_s": None if hb_age == float("inf") else round(hb_age, 2),
        "foreign_senders": {f"{sysid}/{compid}": count for (sysid, compid), count in sorted(link.foreign.items())},
    }
    if status is None or not link.alive():
        return CheckResult(
            "link", title, FAIL, "link lost before the end of the run",
            [
                f"last autopilot heartbeat {_age_text(hb_age)} (limit {MAX_HEARTBEAT_AGE_S:g} s)",
                f"no SYS_STATUS within {FRESH_TIMEOUT_S:g} s of asking for it",
                "results that rely on the end of the run cannot be trusted",
            ],
            data,
        )
    sysid, compid = link.autopilot  # type: ignore[misc]
    return CheckResult(
        "link", title, PASS,
        f"autopilot {sysid}/{compid}: heartbeat {hb_age:.1f} s old, fresh SYS_STATUS received", data=data,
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

    def record(result: CheckResult) -> None:
        results.append(result)
        ui.say(f"[{result.status:4}] {result.title}: {result.summary}")
        for detail in result.details:
            ui.say(f"         {detail}")

    try:
        record(integrity)
        request_streams(link)
        record(step_firmware(link))

        ui.say("reading parameters ...")
        try:
            vehicle_params = link.fetch_all_params()
        except LinkError as exc:
            record(CheckResult("params", "Parameters against the selected profile", FAIL, str(exc)))
            vehicle_params = {}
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

        request_streams(link)
        for result in step_mtf(link, expected, args.sensor_window):
            record(result)

        for result in step_rc(link, vehicle_params, mode, ui, args):
            record(result)

        threshold = vehicle_params.get("FS_EKF_THRESH", 0.8) or 0.8
        record(step_ekf(link, args.env, threshold, args.settle, args.allow_no_gps))
        record(step_prearm(link))

        # the live table: the download plus every PARAM_VALUE broadcast since
        final_params = dict(link.params) if vehicle_params else {}
        record(step_fence(link, final_params, args.env))
        record(checks.check_failsafes(final_params, args.env))
        record(step_scripts(link))
        record(step_battery(link, final_params))
        record(step_params_final(expected, vehicle_params, diffs, link))
        record(step_link_final(link))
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
    if link.foreign:
        senders = ", ".join(f"{s}/{c} ({n})" for (s, c), n in sorted(link.foreign.items()))
        notes.append(f"Ignored {sum(link.foreign.values())} message(s) from other MAVLink senders: {senders}.")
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
