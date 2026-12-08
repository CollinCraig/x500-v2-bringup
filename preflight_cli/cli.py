"""x500-preflight: interactive props-off bench preflight over MAVLink.

Examples:
    x500-preflight --connect /dev/ttyACM0 --battery zeee --env outdoor --interactive
    x500-preflight --connect COM7:57600 --battery auline --env outdoor --opendroneid --interactive
    x500-preflight --connect udpin:0.0.0.0:14550 --battery zeee --env indoor --non-interactive
    x500-preflight --connect tcp:127.0.0.1:5760 --battery zeee --env outdoor --sitl

Exit codes: 0 PASS, 1 FAIL, 2 INCOMPLETE (a required step was not done), 3 usage or link error.
"""

from __future__ import annotations

import argparse
import sys
import time
from datetime import datetime, timezone
from typing import Callable, Sequence

from . import __version__, checks, rc
from .checks import FAIL, PASS, SKIP, WARN, CheckResult
from .link import MAV, LinkError, LinkTimeout, MavLink, is_loopback
from .params import default_metadata_path, diff_profile, script_params_from_dir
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


class Ui:
    """Console input and output. Tests replace it with a scripted one."""

    def say(self, text: str = "") -> None:
        print(text, flush=True)

    def ask(self, prompt: str) -> str:
        return input(prompt)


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
    mode.add_argument("--sitl", action="store_true", help="simulator only: the tool plays the transmitter with RC overrides")
    parser.add_argument("--out-dir", default="./signoffs", help="directory for the Markdown and JSON reports")
    parser.add_argument("--step-timeout", type=float, default=45.0, help="seconds to wait for each switch move")
    parser.add_argument("--settle", type=float, default=60.0, help="seconds to wait for the EKF to be ready")
    parser.add_argument("--sensor-window", type=float, default=10.0, help="seconds to listen for MTF-01P messages")
    parser.add_argument("--allow-no-gps", action="store_true", help="outdoor profile on an indoor bench: GPS position is reported as NOT DONE instead of FAIL")
    parser.add_argument("--skip-rc-loss", action="store_true", help="do not run the transmitter-off test")
    parser.add_argument("--connect-timeout", type=float, default=30.0)
    parser.add_argument("--version", action="version", version=f"x500-preflight {__version__}")
    return parser


# ---------------------------------------------------------------------------
# live steps
# ---------------------------------------------------------------------------


def request_streams(link: MavLink) -> None:
    for _name, (msg_id, hz) in STREAM_MESSAGES.items():
        link.request_interval(msg_id, hz)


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
    msg = link.last.get("RC_CHANNELS")
    if msg is None:
        return None, None, {}
    channels = {ch: getattr(msg, f"chan{ch}_raw") for ch in range(1, 17)}
    return msg.chancount, msg.rssi, channels


def channel_pwm(link: MavLink, channel: int) -> int | None:
    msg = link.last.get("RC_CHANNELS")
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
    title = "RC loss detection (transmitter off)"

    def rc_healthy() -> bool:
        status = link.last.get("SYS_STATUS")
        return bool(status and status.onboard_control_sensors_health & checks.SYS_STATUS_RC)

    saved = link.rc_override_values
    if mode == "interactive":
        ui.say("  -> Switch the transmitter OFF")
    else:
        link.rc_override_values = None
    try:
        link.wait(lambda: not rc_healthy(), timeout if mode == "interactive" else 15.0, "RC loss")
        lost = True
    except LinkTimeout:
        lost = False
    if mode == "interactive":
        ui.say("     " + ("RC loss seen" if lost else "RC loss NOT seen"))
        ui.say("  -> Switch the transmitter ON")
    else:
        link.rc_override_values = saved
    try:
        link.wait(rc_healthy, timeout if mode == "interactive" else 15.0, "RC back")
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
    mapping = rc.read_rc_mapping(vehicle_params)
    title = "RC switches: arm, 6 flight modes, Motor Emergency Stop, EKF source"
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
        return results
    if mode == "non-interactive":
        detail = []
        for name, channel in (("arm", data["arm_channel"]), ("emergency stop", data["estop_channel"]), ("EKF source", data["ekf_source_channel"])):
            detail.append(f"CH{channel} ({name}): {channels.get(channel)} us, position {rc.aux_position(channels.get(channel))}")
        detail.append(f"CH{mapping.mode_channel} (flight mode): {channels.get(mapping.mode_channel)} us, position {rc.mode_position(channels.get(mapping.mode_channel))}")
        detail.append("switch transitions were not tested: run again with --interactive")
        results.append(CheckResult("rc_switches", title, SKIP, "mapping correct, transitions not tested", detail, data))
        return results
    if mode == "interactive":
        ui.say("")
        ui.say("RC switch test. The arm switch is tested with the Motor Emergency Stop ON.")
        answer = ui.ask(f"Propellers must be OFF. Type {PROPS_OFF_PHRASE} to continue: ")
        if answer.strip().upper() != PROPS_OFF_PHRASE:
            results.append(CheckResult("rc_switches", title, SKIP, "operator did not confirm that the propellers are off", data=data))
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
    if not args.skip_rc_loss:
        results.append(step_rc_loss(link, mode, ui, args.step_timeout))
    return results


def step_ekf(link: MavLink, env: str, threshold: float, settle: float, allow_no_gps: bool) -> CheckResult:
    def evaluate() -> CheckResult:
        msg = link.last.get("EKF_STATUS_REPORT")
        if msg is None:
            return checks.check_ekf(None, {}, env, threshold, allow_no_gps)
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


def step_prearm(link: MavLink, listen_s: float = 6.0) -> CheckResult:
    start = len(link.statustexts)
    link.run_prearm_checks()
    link.pump(listen_s)
    texts = [t for t in link.texts_since(start) if t.startswith("PreArm:")]
    status = link.last.get("SYS_STATUS")
    if status is None:
        return checks.check_prearm(None, None, None, texts)
    return checks.check_prearm(
        status.onboard_control_sensors_present,
        status.onboard_control_sensors_enabled,
        status.onboard_control_sensors_health,
        texts,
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
        request_streams(link)
        record(step_firmware(link))

        ui.say("reading parameters ...")
        try:
            vehicle_params = link.fetch_all_params()
        except LinkError as exc:
            record(CheckResult("params", "Parameters against the selected profile", FAIL, str(exc)))
            vehicle_params = {}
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

        fence_msg = link.last.get("FENCE_STATUS")
        record(checks.check_fence(vehicle_params, args.env, getattr(fence_msg, "breach_status", None)))
        record(checks.check_failsafes(vehicle_params, args.env))
        status = link.last.get("SYS_STATUS")
        voltage = status.voltage_battery / 1000.0 if status is not None else None
        cells = int(vehicle_params.get("SBG_CELLS", 4) or 4)
        record(checks.check_battery(voltage, vehicle_params, cells))
    finally:
        link.rc_override_values = None
        link.close()

    if mode == "sitl":
        notes.append("Simulator run: the tool sent RC overrides in place of the transmitter.")
    if profile.extra:
        notes.append("Extra overlays were part of the expected profile: " + ", ".join(profile.extra_names))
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
