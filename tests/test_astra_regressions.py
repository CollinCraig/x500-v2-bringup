"""Regression tests for the blind GPT-6.3 Astra reviews of the bench sign-off.
Each test names the finding and reproduces the exact counterexample of the
review. The CLI tests run the real tool against tests/fake_vehicle.py with
virtual time; the Lua tests run the scripts in tests/lua_sim.py.

Round 1 (P0, P1-2 to P1-11): every test fails on the tool before that fix
(4b28192) and passes after it.

Round 2 (R2 P0-1 to P0-3, R2 P1-4 to P1-12): every test fails on 77b5fad
and passes after the fix.

Round 3 (R3 P0-1 to P0-4, R3 P1-5 to P1-7): every test fails on 3def3cf
and passes after the fix.

Round 4 (R4 P0-1 to P0-3, at the end of this file): every test fails on
d6344d2 and passes after the fix.

A test whose docstring says "guard" checks that a fix did not break the
normal case. Guards that call a function the fix added cannot run on the
old code; the others pass before and after.
"""

from __future__ import annotations

import json
import re
import shutil
from collections import deque
from pathlib import Path

import pytest

from fake_vehicle import (
    CALIBRATED,
    EKF_INDOOR_READY,
    EKF_OUTDOOR_READY,
    PREARM_BIT,
    RC_BIT,
    SITL_PARAMS,
    FakeVehicle,
    Operator,
    VirtualClock,
)
from preflight_cli import checks, cli, link, rc
from preflight_cli.checks import FAIL, PASS, SKIP
from preflight_cli.link import MAV
from preflight_cli.profiles import load_profile

REPO = Path(__file__).resolve().parent.parent
PARAMS = REPO / "params"
SCRIPTS = REPO / "scripts"
WATCHDOG = SCRIPTS / "companion_watchdog.lua"
GUARD = SCRIPTS / "smart_battery_guard.lua"
LOOPBACK = "tcp:127.0.0.1:5760"
NAN = float("nan")
INF = float("inf")

STABILIZE, ALT_HOLD, GUIDED, LOITER, RTL, LAND = 0, 2, 4, 5, 6, 9


def vehicle_params(
    battery="zeee", env="outdoor", odid=True, params_dir=None
) -> dict[str, float]:
    profile = load_profile(battery, env, odid, params_dir)
    params = {name: entry.value for name, entry in profile.expected.items()}
    params.update(CALIBRATED)
    return params


# =============================================================================
# Test vehicles: each one is a counterexample of the review
# =============================================================================


class WatchedVehicle(FakeVehicle):
    """FakeVehicle that remembers whether it ever armed and the highest RC
    override value the tool sent on each channel."""

    def __init__(self, clock: VirtualClock, params: dict[str, float]) -> None:
        super().__init__(clock, params)
        self.ever_armed = False
        self.override_max: dict[int, int] = {}
        self.override_min: dict[int, int] = {}

    def _heartbeat(self) -> None:
        if self.armed:
            self.ever_armed = True
        super()._heartbeat()

    def _from_ground(self, message) -> None:
        super()._from_ground(message)
        if message.get_type() == "RC_CHANNELS_OVERRIDE":
            for channel, pwm in self.override.items():
                self.override_max[channel] = max(pwm, self.override_max.get(channel, 0))
                self.override_min[channel] = min(pwm, self.override_min.get(channel, 65535))

    def channel_for(self, option: int) -> int:
        return rc.find_option_channel(self.params, option)[0]


def is_request(message, msg_id: int) -> bool:
    return (
        message.get_type() == "COMMAND_LONG"
        and message.command == MAV.MAV_CMD_REQUEST_MESSAGE
        and int(message.param1) == msg_id
    )


class StuckStopVehicle(WatchedVehicle):
    """A simulator whose Motor Emergency Stop channel never leaves RUN (a
    broken switch or a wrong channel). Without the stop, ARM arms."""

    def _rc_values(self):
        count, channels = super()._rc_values()
        stop = self.channel_for(rc.AUX_MOTOR_ESTOP)
        if channels.get(stop):
            channels[stop] = 988
        return count, channels


class LostArmedHeartbeatVehicle(WatchedVehicle):
    """Arms with the emergency stop on (no interlock), and every heartbeat of
    the armed time is lost on the link."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.estop_interlock = False

    def _heartbeat(self) -> None:
        if self.armed:
            self.ever_armed = True
            self.last_hb = self.clock.now  # sent, but lost on the way
            return
        super()._heartbeat()


class JoystickOverrideVehicle(WatchedVehicle):
    """No receiver signal (RSSI 0), ArduPilot keeps the last channel count
    (16), and a joystick ground station drives every channel with RC
    overrides. "Transmitter off" stops the joystick."""

    def _rc_values(self):
        if self.tx_on:
            return 16, {ch: self.transmitter.get(ch, 1500) for ch in range(1, 17)}
        return 16, {ch: 0 for ch in range(1, 17)}

    def _stream(self, msg_id: int) -> None:
        if msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS:
            count, channels = self._rc_values()
            values = [channels[ch] for ch in range(1, 17)] + [0, 0]
            self._send(
                self.vehicle_tx.rc_channels_encode(self._boot_ms(), count, *values, 0)
            )
            return
        super()._stream(msg_id)


class LateFaultVehicle(WatchedVehicle):
    """After the pre-arm step, the next SYS_STATUS request is answered by a
    Lua internal error first: a fault that is on the way when grading starts."""

    late_fault = False

    def _from_ground(self, message) -> None:
        if self.late_fault and is_request(message, MAV.MAVLINK_MSG_ID_SYS_STATUS):
            self.late_fault = False
            self.send_text("SBG: internal error: late", 2)
        super()._from_ground(message)


class SaggingVehicle(WatchedVehicle):
    """The pack collapses right after it answered one SYS_STATUS request."""

    sag_after_next_status = False

    def _from_ground(self, message) -> None:
        super()._from_ground(message)
        if self.sag_after_next_status and is_request(
            message, MAV.MAVLINK_MSG_ID_SYS_STATUS
        ):
            self.sag_after_next_status = False
            self.voltage = 13.2


class DyingVehicle(WatchedVehicle):
    """die(): the vehicle is gone. A radio buffer still trickles out what was
    queued (FENCE_STATUS, SYS_STATUS, heartbeats, alive counters), one frame
    every 0.25 s, and nothing answers a request any more."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.dead = False
        self.backlog: deque = deque()
        self.next_trickle = 0.0

    def die(self) -> None:
        def named() -> None:
            for name in self.alive_counts:
                self.alive_counts[name] += 1
                value = float(self.alive_counts[name])
                self._send(
                    self.vehicle_tx.named_value_float_encode(
                        self._boot_ms(), name.encode("ascii"), value
                    )
                )

        def status() -> None:
            self._stream(MAV.MAVLINK_MSG_ID_SYS_STATUS)

        def fence() -> None:
            self._stream(MAV.MAVLINK_MSG_ID_FENCE_STATUS)

        self.backlog.extend(
            [
                fence,
                status,
                self._heartbeat,
                named,
                status,
                self._heartbeat,
                named,
                status,
                self._heartbeat,
                status,
                self._heartbeat,
                status,
                self._heartbeat,
            ]
        )
        self.dead = True

    def _generate(self) -> None:
        if not self.dead:
            super()._generate()
            return
        if self.backlog and self.clock.now >= self.next_trickle:
            self.next_trickle = self.clock.now + 0.25
            self.backlog.popleft()()

    def _from_ground(self, message) -> None:
        if self.dead:
            self.sent_types[message.get_type()] += 1
            return
        super()._from_ground(message)


class FrozenCounterVehicle(WatchedVehicle):
    """The watchdog's alive counter goes 1, 2, 2, 2, ...: the script froze
    but something still repeats its last value."""

    def _generate(self) -> None:
        super()._generate()
        self.alive_counts["WDG_ALIVE"] = min(self.alive_counts["WDG_ALIVE"], 1)


# =============================================================================
# Bench
# =============================================================================


class Bench:
    def __init__(
        self, monkeypatch, tmp_path, params=None, vehicle_cls=WatchedVehicle
    ) -> None:
        self.clock = VirtualClock()
        self.vehicle = vehicle_cls(
            self.clock, params if params is not None else vehicle_params()
        )
        self.out_dir = tmp_path / "signoffs"
        self.monkeypatch = monkeypatch
        monkeypatch.setattr(link, "time", self.clock)
        monkeypatch.setattr(cli, "time", self.clock)
        monkeypatch.setattr(
            link.mavutil, "mavlink_connection", lambda device, **kwargs: self.vehicle
        )

    def _wrap(self, name: str, before=None, after=None) -> None:
        real = getattr(cli, name)

        def wrapped(lnk, *args, **kwargs):
            if before:
                before(self.vehicle, lnk)
            result = real(lnk, *args, **kwargs)
            if after:
                after(self.vehicle, lnk)
            return result

        self.monkeypatch.setattr(cli, name, wrapped)

    def before_ekf(self, hook) -> None:
        self._wrap("step_ekf", before=hook)

    def before_rc_loss(self, hook) -> None:
        self._wrap("step_rc_loss", before=hook)

    def after_prearm(self, hook) -> None:
        self._wrap("step_prearm", after=hook)

    def run(
        self, *extra, connect="/dev/ttyACM0", battery="zeee", env="outdoor", ui=None
    ):
        argv = [
            "--connect",
            connect,
            "--battery",
            battery,
            "--env",
            env,
            "--out-dir",
            str(self.out_dir),
            *extra,
        ]
        self.ui = ui or Operator(self.vehicle, env=env)
        code = cli.run(cli.build_parser().parse_args(argv), ui=self.ui)
        reports = (
            sorted(self.out_dir.glob("bench-signoff-*.json"))
            if self.out_dir.is_dir()
            else []
        )
        data = json.loads(reports[-1].read_text(encoding="utf-8")) if reports else None
        return code, data


@pytest.fixture
def bench(monkeypatch, tmp_path) -> Bench:
    return Bench(monkeypatch, tmp_path)


def by_id(data: dict) -> dict[str, dict]:
    return {check["id"]: check for check in data["checks"]}


def steps_of(data: dict) -> dict[str, dict]:
    return {step["key"]: step for step in by_id(data)["rc_switches"]["data"]["steps"]}


def text_of(check: dict) -> str:
    return " | ".join([check["summary"], *check["details"]])


def pack(sysid: int, compid: int, message, seq: int | None = None) -> list:
    sender = MAV.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    if seq is not None:
        sender.seq = seq
    parser = MAV.MAVLink(None)
    parser.robust_parsing = True
    return parser.parse_buffer(message.pack(sender)) or []


def unhealthy_rc_status(vehicle: FakeVehicle):
    health = vehicle.present & ~RC_BIT & ~PREARM_BIT
    return vehicle.vehicle_tx.sys_status_encode(
        vehicle.present,
        vehicle.enabled,
        health,
        250,
        int(vehicle.voltage * 1000),
        30,
        95,
        0,
        0,
        0,
        0,
        0,
        0,
    )


def test_guard_a_clean_interactive_run_still_signs_off(bench):
    """guard: the fixes do not block the normal bench run."""
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 0, [c for c in data["checks"] if c["status"] != PASS]
    assert data["valid_for_flight_signoff"] is True
    assert by_id(data)["link"]["status"] == PASS
    assert by_id(data)["params_final"]["status"] == PASS
    assert bench.vehicle.ever_armed is False


# =============================================================================
# P0: the arm switch must never move after the emergency stop step failed
# =============================================================================


def arm_prompts(ui: Operator) -> list[str]:
    return [
        line
        for line in ui.lines
        if line.startswith("  -> Arm switch") and " to ARM." in line
    ]


def test_p0_interactive_estop_never_on_aborts_before_the_arm_prompt(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path)
    ui = Operator(
        bench.vehicle, mistakes={"estop_high": None}
    )  # the stop is never switched on
    code, data = bench.run("--opendroneid", "--interactive", ui=ui)
    assert bench.vehicle.ever_armed is False
    assert arm_prompts(ui) == []
    steps = steps_of(data)
    assert steps["estop_high"]["status"] == FAIL
    assert steps["arm_high"]["status"] == FAIL and steps["arm_high"][
        "detail"
    ].startswith("not run")
    assert by_id(data)["rc_switches"]["status"] == FAIL
    assert "ABORTED" in by_id(data)["rc_switches"]["summary"]
    assert by_id(data)["rc_loss"]["status"] == SKIP
    assert code == 1 and data["valid_for_flight_signoff"] is False


class StopSlipsOperator(Operator):
    """Switches the emergency stop on; it slips back to RUN right after the
    step passed, before the arm prompt."""

    def __init__(self, vehicle, **kwargs) -> None:
        super().__init__(vehicle, **kwargs)
        self.stop = next(step for step in self.plan if step.key == "estop_high")
        self.after_stop = False

    def say(self, text: str = "") -> None:
        super().say(text)
        if text == f"  -> {self.stop.prompt}":
            self.after_stop = True
        elif self.after_stop and text.startswith("     "):
            self.after_stop = False
            self.vehicle.transmitter[self.stop.channel] = 988


def test_p0_interactive_estop_off_again_before_the_arm_step_aborts(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path)
    ui = StopSlipsOperator(bench.vehicle)
    code, data = bench.run("--opendroneid", "--interactive", ui=ui)
    assert bench.vehicle.ever_armed is False
    assert arm_prompts(ui) == []
    steps = steps_of(data)
    assert steps["estop_high"]["status"] == PASS
    assert (
        steps["arm_high"]["status"] == FAIL
        and "no longer reads STOP" in steps["arm_high"]["detail"]
    )
    assert data["valid_for_flight_signoff"] is False


def test_p0_sitl_stuck_estop_never_sends_an_arm_override(monkeypatch, tmp_path):
    params = {**vehicle_params(), **SITL_PARAMS}
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls=StuckStopVehicle)
    bench.vehicle.tx_on = False
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK)
    arm = bench.vehicle.channel_for(rc.AUX_ARM_DISARM)
    assert bench.vehicle.ever_armed is False
    assert bench.vehicle.override_max.get(arm, 0) < 1700  # ARM (high) was never sent
    steps = steps_of(data)
    assert steps["estop_high"]["status"] == FAIL
    assert steps["arm_high"]["status"] == FAIL and steps["arm_high"][
        "detail"
    ].startswith("not run")


# =============================================================================
# P1-2: telemetry that is on the way when grading starts is read and graded
# =============================================================================


def test_p1_2_script_fault_that_arrives_at_the_end_fails_the_scripts_check(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=LateFaultVehicle)
    bench.after_prearm(lambda vehicle, lnk: setattr(vehicle, "late_fault", True))
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.late_fault is False  # the fault was sent
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL and "SBG: internal error: late" in text_of(scripts)
    assert data["valid_for_flight_signoff"] is False


def test_p1_2_pack_that_sags_after_the_first_end_reading_fails_the_battery_check(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=SaggingVehicle)
    bench.after_prearm(
        lambda vehicle, lnk: setattr(vehicle, "sag_after_next_status", True)
    )
    code, data = bench.run("--opendroneid", "--interactive")
    battery = by_id(data)["battery"]
    assert battery["status"] == FAIL and battery["data"]["voltage"] == pytest.approx(
        13.2
    )
    assert data["valid_for_flight_signoff"] is False


def test_p1_2_queued_frames_then_a_dead_link_fail_the_link_check(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=DyingVehicle)
    bench.after_prearm(lambda vehicle, lnk: vehicle.die())
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.dead
    result = by_id(data)["link"]
    assert result["status"] == FAIL
    assert "no autopilot heartbeat arrived after the last reading" in text_of(result)
    assert data["valid_for_flight_signoff"] is False
    assert not bench.vehicle.backlog  # the whole backlog was delivered and read


# =============================================================================
# P1-3: a frozen alive counter is a stopped script
# =============================================================================


def test_p1_3_alive_counter_1_2_2_2_fails_the_scripts_check(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=FrozenCounterVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL and "WDG_ALIVE froze at 2" in text_of(scripts)
    assert data["valid_for_flight_signoff"] is False


# =============================================================================
# P1-4: RC evidence
# =============================================================================


def test_p1_4_unhealthy_rc_status_from_before_the_transmitter_went_off_is_not_the_loss(
    bench,
):
    bench.vehicle.receiver_holds_last_values = True  # the autopilot never sees the loss

    def glitch(vehicle, lnk) -> None:
        vehicle._send(
            unhealthy_rc_status(vehicle)
        )  # one RC glitch just before the OFF prompt
        vehicle.next_due[MAV.MAVLINK_MSG_ID_SYS_STATUS] = vehicle.clock.now + 0.4
        lnk.pump(0.0)

    bench.before_rc_loss(glitch)
    code, data = bench.run("--opendroneid", "--interactive")
    assert by_id(data)["rc_loss"]["status"] == FAIL
    assert data["valid_for_flight_signoff"] is False


def test_p1_4_missed_heartbeats_during_the_arm_check_do_not_pass(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=LostArmedHeartbeatVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True  # it armed, nobody saw a heartbeat of it
    arm = steps_of(data)["arm_high"]
    assert arm["status"] == FAIL and "armed state not proven" in arm["detail"]
    assert data["valid_for_flight_signoff"] is False


def test_p1_4_override_input_on_a_retained_channel_count_fails_on_real_hardware(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=JoystickOverrideVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    checks_ = by_id(data)
    assert checks_["rc_link"]["status"] == FAIL and "RSSI 0" in text_of(
        checks_["rc_link"]
    )
    assert checks_["rc_loss"]["status"] == FAIL
    assert checks_["rc_loss"]["summary"] == "RC came back without receiver evidence"
    assert data["valid_for_flight_signoff"] is False


# =============================================================================
# P1-5: indoors, a refused LAND is a failure
# =============================================================================


def test_p1_5_indoor_land_position_refused_while_guided_fails(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_params("auline", "indoor", odid=False))
    bench.vehicle.ekf_flags = EKF_INDOOR_READY
    bench.vehicle.refuse_modes = {LAND}
    code, data = bench.run("--interactive", battery="auline", env="indoor")
    land = steps_of(data)["mode_5"]
    assert land["status"] == FAIL
    assert (
        "did not enter LAND (mode is 4)" in land["detail"]
        and "needs no position" in land["detail"]
    )
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_guard_indoor_refused_position_mode_is_still_a_bench_warning(
    monkeypatch, tmp_path
):
    """guard: LOITER needs a position, so a refusal on the bench stays a warning."""
    bench = Bench(monkeypatch, tmp_path, vehicle_params("auline", "indoor", odid=False))
    bench.vehicle.ekf_flags = EKF_INDOOR_READY
    bench.vehicle.refuse_modes = {LOITER}
    code, data = bench.run("--interactive", battery="auline", env="indoor")
    assert steps_of(data)["mode_3"]["status"] == "WARN"
    assert by_id(data)["rc_switches"]["status"] == "WARN"


# =============================================================================
# P1-6: whole-number parameters are compared exactly
# =============================================================================


def entry(name: str, value: float):
    from preflight_cli.params import ParamEntry

    return ParamEntry(name, value, format(value, "g"), 1, "x500_v2_base.param")


@pytest.mark.parametrize(
    "name, expected, actual",
    [
        ("WDG_CHAN", 2.0, 1.9999998807907104),
        ("WDG_ACT_MODE", 5.0, 4.999999523162842),
        ("FS_THR_ENABLE", 3.0, 2.9999997615814209),
    ],
)
def test_p1_6_integer_parameter_off_by_a_float_step_is_a_mismatch(
    name, expected, actual
):
    from preflight_cli.params import diff_profile

    diffs = diff_profile({name: entry(name, expected)}, {name: actual})
    assert [d.name for d in diffs] == [name]


def test_guard_float_parameter_keeps_the_float32_tolerance():
    """guard: a real-valued parameter that went through float32 still matches."""
    from preflight_cli.params import diff_profile

    assert (
        diff_profile(
            {"BATT_ARM_VOLT": entry("BATT_ARM_VOLT", 14.7)},
            {"BATT_ARM_VOLT": 14.699999809265137},
        )
        == []
    )


def test_p1_6_script_integer_list_matches_what_the_lua_scripts_read_as_whole_numbers():
    """guard: every parameter the scripts read through int_value() is
    compared exactly by the Python side."""
    from preflight_cli.params import SCRIPT_INTEGER_PARAMS

    names = set()
    for script in (WATCHDOG, GUARD):
        text = script.read_text(encoding="utf-8")
        names |= set(re.findall(r"int_value\(((?:WDG|SBG)_\w+):get\(\)\)", text))
        names |= set(re.findall(r"target_mode\(((?:WDG|SBG)_\w+),", text))
    assert names, "no int_value() reads found"
    assert names <= SCRIPT_INTEGER_PARAMS, sorted(names - SCRIPT_INTEGER_PARAMS)


# =============================================================================
# P1-6 / P1-7: the Lua scripts
# =============================================================================


def lua_sim():
    pytest.importorskip("lupa")
    from lua_sim import LuaSim, packed_message_stock

    return LuaSim, packed_message_stock


def watchdog(**overrides):
    LuaSim, _ = lua_sim()
    sim = LuaSim(WATCHDOG, {"BATT_LOW_VOLT": 14.4, "BATT_LOW_MAH": 660, **overrides})
    sim.sim.batt.voltage = 16.2
    sim.sim.batt.capacity = 3300
    sim.sim.batt.consumed = 300
    return sim


def fly_guided(sim, duration_ms: int, chan: int = 2, comp: int = 191) -> int:
    _, packed = lua_sim()
    sim.sim.armed = True
    sim.sim.flying = True
    sim.sim.mode = GUIDED
    end = sim.now_ms + duration_ms
    next_hb = sim.now_ms
    last = sim.now_ms
    while sim.now_ms < end:
        if sim.now_ms >= next_hb:
            sim.push_message(packed(1, comp), chan)
            last = sim.now_ms
            next_hb += 1000
        sim.step()
    return last


def test_p1_6_lua_watchdog_one_float_step_below_2_never_listens_on_channel_1():
    """WDG_CHAN 1.9999998807907104: Python calls it a mismatch, and the
    watchdog must not floor it to channel 1 and accept heartbeats there."""
    sim = watchdog(WDG_CHAN=1.9999998807907104)
    fly_guided(sim, 4000, chan=1)
    sim.run(2000)
    assert sim.set_mode_calls() == [LOITER]
    assert sim.count_text("WDG: WDG_CHAN/SYSID/COMPID invalid") == 1
    assert sim.count_text("internal error") == 0


@pytest.mark.parametrize("bad", [NAN, INF, 5.5])
def test_p1_7_lua_watchdog_bad_action_mode_lands_without_an_error(bad):
    """5.5: Python calls it a mismatch of 5; the old watchdog floored it to
    LOITER. NaN and infinity broke string.format("%d") and the watchdog
    never left GUIDED."""
    sim = watchdog(WDG_ACT_MODE=bad)
    fly_guided(sim, 3000)
    sim.run(2000)
    assert sim.set_mode_calls() == [LAND]
    assert sim.count_text("internal error") == 0
    assert (
        sim.count_text("WDG_ACT_MODE") == 1 and sim.count_text("not allowed, LAND") == 1
    )


def test_p1_7_lua_watchdog_nan_low_battery_mode_lands_without_an_error():
    sim = watchdog(WDG_LOWB_MODE=NAN)
    sim.sim.batt.voltage = (
        14.0  # low for longer than the 3 s filter: WDG_LOWB_MODE applies
    )
    fly_guided(sim, 4000)
    sim.run(2000)
    assert sim.set_mode_calls() == [LAND]
    assert sim.count_text("internal error") == 0


def test_p1_7_lua_watchdog_nan_timeout_uses_the_default_window():
    sim = watchdog(WDG_TIMEOUT_MS=NAN)
    last = fly_guided(sim, 3000)
    trip = sim.run_until_text("WDG: companion lost", 4000)
    assert 1500 < trip - last <= 1700
    assert sim.count_text("internal error") == 0


def test_p1_7_lua_watchdog_guided_again_at_once_after_a_trip_trips_at_once():
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    sim.sim.mode = GUIDED  # a ground station forces GUIDED back, no heartbeat since
    entry_ms = sim.now_ms
    sim.step()
    assert sim.now_ms - entry_ms <= 100
    assert sim.set_mode_calls() == [LOITER, LOITER] and sim.sim.mode == LOITER


def battery_guard(**overrides):
    LuaSim, _ = lua_sim()
    # MOT_BAT_VOLT_MAX is bound when the script loads: it must exist by then
    sim = LuaSim(
        GUARD,
        {
            name: overrides.pop(name)
            for name in ("MOT_BAT_VOLT_MAX",)
            if name in overrides
        },
    )
    for name, value in {
        "SBG_CHEM": 0,
        "SBG_CELLS": 4,
        "SBG_RES_MOHM": 28,
        **overrides,
    }.items():
        sim.set_param(name, value)
    sim.sim.batt.current = 0.0
    sim.sim.batt.remaining_pct = 100
    return sim


def hover(sim, volts: float, amps: float, ms: int) -> None:
    sim.sim.armed = True
    sim.sim.flying = True
    sim.sim.batt.voltage = volts
    sim.sim.batt.current = amps
    sim.run(ms)


@pytest.mark.parametrize("cells", [NAN, INF, 3.9999997615814209])
def test_p1_7_lua_guard_bad_cell_count_is_critical_without_an_error(cells):
    sim = battery_guard(SBG_CELLS=cells, SBG_ACTION=2)
    sim.sim.mode = LOITER
    hover(sim, 15.8, 17.0, 8000)
    assert sim.count_text("internal error") == 0
    assert sim.count_text("SBG: SBG_CELLS") >= 1 and sim.count_text("invalid") >= 1
    assert sim.set_mode_calls() == [LAND]


def test_p1_7_lua_guard_nan_levels_fall_back_to_the_defaults():
    sim = battery_guard(SBG_WARN_PCT=NAN, SBG_CRIT_PCT=NAN, SBG_ACTION=2)
    sim.sim.mode = LOITER
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.count_text("internal error") == 0
    assert sim.set_mode_calls() == [LAND]


def test_p1_7_lua_guard_infinite_mot_bat_volt_max_raises_no_error():
    sim = battery_guard(MOT_BAT_VOLT_MAX=INF)
    hover(sim, 16.4, 2.0, 5000)
    assert sim.count_text("internal error") == 0
    assert sim.count_text("SBG: battery guard ready") == 1


def test_guard_lua_guard_cell_count_check_against_mot_bat_volt_max_still_works():
    """guard: a finite MOT_BAT_VOLT_MAX that disagrees with SBG_CELLS still alerts."""
    sim = battery_guard(MOT_BAT_VOLT_MAX=25.2)  # a 6S pack, SBG_CELLS 4
    hover(sim, 16.4, 2.0, 5000)
    assert sim.count_text("SBG: SBG_CELLS 4, MOT_BAT_VOLT_MAX says 6") >= 1


# =============================================================================
# P1-8: NaN and infinity never pass a numeric check
# =============================================================================


VARIANCES = {"velocity": 0.02, "pos_horiz": 0.01, "pos_vert": 0.03, "compass": 0.05}


@pytest.mark.parametrize("field", list(VARIANCES))
def test_p1_8_nan_ekf_variance_fails(field):
    result = checks.check_ekf(
        EKF_OUTDOOR_READY, {**VARIANCES, field: NAN}, "outdoor", 0.8, False
    )
    assert result.status == FAIL


def test_p1_8_nan_ekf_variance_fails_end_to_end(bench):
    bench.vehicle.variances = (NAN, 0.01, 0.03, 0.05, 0.0)
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "2")
    assert (
        by_id(data)["ekf"]["status"] == FAIL
        and data["valid_for_flight_signoff"] is False
    )


@pytest.mark.parametrize("threshold", [NAN, INF])
def test_p1_8_non_finite_ekf_threshold_fails(threshold):
    assert (
        checks.check_ekf(
            EKF_OUTDOOR_READY, VARIANCES, "outdoor", threshold, False
        ).status
        == FAIL
    )


def test_p1_8_nan_battery_voltage_fails():
    assert checks.check_battery(NAN, {"BATT_ARM_VOLT": 14.7}, 4).status == FAIL


def test_p1_8_nan_battery_arm_voltage_fails():
    assert checks.check_battery(16.6, {"BATT_ARM_VOLT": NAN}, 4).status == FAIL


@pytest.mark.parametrize(
    "name", ["FENCE_ALT_MAX", "FENCE_RADIUS", "FENCE_MARGIN", "RTL_ALT_M"]
)
def test_p1_8_nan_fence_number_fails(name):
    params = vehicle_params()
    assert checks.check_fence(params, "outdoor", 0).status == PASS
    params[name] = NAN
    assert checks.check_fence(params, "outdoor", 0).status == FAIL


@pytest.mark.parametrize("name", ["FLTMODE_CH", "FLTMODE3"])
def test_p1_8_nan_rc_mode_setting_is_a_mapping_problem_not_a_crash(name):
    params = vehicle_params()
    params[name] = NAN
    assert rc.read_rc_mapping(params, "outdoor").ok is False


# =============================================================================
# P1-9: --sitl needs a real SITL fingerprint and a person at a terminal
# =============================================================================


def test_p1_9_three_sim_parameters_on_hardware_are_not_a_simulator(bench):
    bench.vehicle.params.update(
        {"SIM_SPEEDUP": 1.0, "SIM_ENGINE_MUL": 1.0, "SIM_GPS1_TYPE": 1.0}
    )
    code, data = bench.run("--opendroneid", "--sitl", connect=LOOPBACK)
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0
    assert code == 3 and data is None
    assert "does not look like ArduPilot SITL" in bench.ui.output()


def test_p1_9_props_off_piped_into_stdin_is_refused_for_sitl(bench):
    bench.vehicle.tx_on = False
    bench.vehicle.params.update(SITL_PARAMS)
    ui = Operator(bench.vehicle, tty=False)  # answers PROPS OFF, but from a pipe
    code, data = bench.run("--opendroneid", "--sitl", connect=LOOPBACK, ui=ui)
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0
    assert code == 3 and data is None and ui.questions == []


def test_p1_9_props_off_piped_into_stdin_does_not_start_the_interactive_switch_test(
    bench,
):
    ui = Operator(bench.vehicle, tty=False)
    code, data = bench.run("--opendroneid", "--interactive", ui=ui)
    assert ui.questions == [] and arm_prompts(ui) == []
    assert by_id(data)["rc_switches"]["status"] == SKIP
    assert data["valid_for_flight_signoff"] is False


def test_p1_9_vehicle_with_sim_parameters_never_gets_a_flight_signoff(bench):
    bench.vehicle.params.update(SITL_PARAMS)
    code, data = bench.run("--opendroneid", "--interactive")
    assert data["valid_for_flight_signoff"] is False
    assert any("SIM_" in blocker for blocker in data["signoff_blockers"])


# =============================================================================
# P1-10: sender identity on an unsigned link
# =============================================================================


def test_p1_10_forged_frame_with_the_autopilot_ids_fails_the_link_check(bench):
    def forge(vehicle, lnk) -> None:
        tx = MAV.MAVLink(None, srcSystem=1, srcComponent=1)
        status = tx.sys_status_encode(
            vehicle.present,
            vehicle.enabled,
            vehicle.present,
            250,
            16800,
            30,
            95,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        vehicle.queue.extend(pack(1, 1, status, seq=7))

    bench.before_ekf(forge)
    code, data = bench.run("--opendroneid", "--interactive")
    result = by_id(data)["link"]
    assert result["status"] == FAIL and "went back in the sequence" in text_of(result)
    assert data["valid_for_flight_signoff"] is False


def test_p1_10_forged_frame_in_sequence_with_an_old_time_stamp_fails_the_link_check(
    bench,
):
    def forge(vehicle, lnk) -> None:
        values = [1500] * 16 + [0, 0]
        frame = vehicle.vehicle_tx.rc_channels_encode(
            5, 16, *values, 200
        )  # time_boot_ms 5: long ago
        vehicle.queue.extend(pack(1, 1, frame, seq=vehicle.vehicle_tx.seq))
        vehicle.vehicle_tx.seq = (
            vehicle.vehicle_tx.seq + 1
        ) % 256  # the sequence stays unbroken

    bench.before_ekf(forge)
    code, data = bench.run("--opendroneid", "--interactive")
    result = by_id(data)["link"]
    assert result[
        "status"
    ] == FAIL and "time_boot_ms went backwards in RC_CHANNELS" in text_of(result)
    assert data["valid_for_flight_signoff"] is False


def test_p1_10_second_autopilot_on_the_link_fails_the_link_check(bench):
    def second(vehicle, lnk) -> None:
        tx = MAV.MAVLink(None, srcSystem=2, srcComponent=1)
        heartbeat = tx.heartbeat_encode(
            MAV.MAV_TYPE_QUADROTOR,
            MAV.MAV_AUTOPILOT_ARDUPILOTMEGA,
            0,
            0,
            MAV.MAV_STATE_STANDBY,
        )
        vehicle.queue.extend(pack(2, 1, heartbeat))

    bench.before_ekf(second)
    code, data = bench.run("--opendroneid", "--interactive")
    assert by_id(data)["link"]["status"] == FAIL and "another autopilot" in text_of(
        by_id(data)["link"]
    )
    assert data["valid_for_flight_signoff"] is False


def test_p1_10_report_records_that_the_link_is_unsigned(bench):
    code, data = bench.run("--opendroneid", "--interactive")
    assert data["link_security"]["signing_active"] is False
    assert data["link_security"]["signatures_verified"] is False
    assert data["link_security"]["frames"] > 100
    assert any(
        note.startswith("MAVLink 2 signing: not active") for note in data["notes"]
    )


# =============================================================================
# P1-11: sign-off API, FS_EKF_THRESH 0, parameter changes during the run
# =============================================================================


def bare_run_info(**kwargs):
    from datetime import datetime, timedelta, timezone

    from preflight_cli.report import RunInfo

    started = datetime(2026, 12, 16, 12, 0, tzinfo=timezone.utc)
    return RunInfo(
        connect="/dev/ttyACM0",
        mode="interactive",
        battery="zeee",
        env="outdoor",
        opendroneid=True,
        profile_files=["x500_v2_base.param"],
        started_utc=started,
        finished_utc=started + timedelta(minutes=4),
        **kwargs,
    )


def test_p1_11_empty_result_list_is_not_a_flight_signoff():
    from preflight_cli.report import to_json_dict

    data = to_json_dict(bare_run_info(), [])
    assert data["valid_for_flight_signoff"] is False


def test_p1_11_partial_result_list_is_not_a_flight_signoff():
    from preflight_cli.report import to_json_dict

    results = [
        checks.CheckResult("firmware", "Firmware", PASS, "ArduCopter 4.7.2-official")
    ]
    data = to_json_dict(bare_run_info(), results)
    assert data["valid_for_flight_signoff"] is False


def test_p1_11_fs_ekf_thresh_zero_in_a_custom_profile_is_weaker():
    from preflight_cli.integrity import weakened_settings
    from preflight_cli.params import merge_profiles

    canonical = merge_profiles(load_profile("zeee", "outdoor", True).files)
    custom = dict(canonical)
    custom["FS_EKF_THRESH"] = entry("FS_EKF_THRESH", 0.0)
    assert [change.name for change in weakened_settings(canonical, custom)] == [
        "FS_EKF_THRESH"
    ]


def test_p1_11_fs_ekf_thresh_zero_is_not_graded_with_0_8(monkeypatch, tmp_path):
    target = tmp_path / "params"
    shutil.copytree(PARAMS, target)
    base = target / "x500_v2_base.param"
    base.write_text(
        base.read_text(encoding="utf-8").replace(
            "FS_EKF_THRESH,0.8", "FS_EKF_THRESH,0"
        ),
        encoding="utf-8",
        newline="\n",
    )
    bench = Bench(monkeypatch, tmp_path, vehicle_params(params_dir=str(target)))
    code, data = bench.run(
        "--opendroneid", "--interactive", "--params-dir", str(target)
    )
    assert by_id(data)["ekf"]["status"] == FAIL
    assert "FS_EKF_THRESH" in text_of(by_id(data)["profile"])


def test_p1_11_parameter_changed_and_changed_back_during_the_run_fails(bench):
    def flip(vehicle, lnk) -> None:
        tx = vehicle.vehicle_tx
        for value in (
            0.0,
            vehicle.params["FS_THR_ENABLE"],
        ):  # radio failsafe off, then back as it was
            vehicle.params["FS_THR_ENABLE"] = value
            vehicle._send(
                tx.param_value_encode(
                    b"FS_THR_ENABLE",
                    value,
                    MAV.MAV_PARAM_TYPE_REAL32,
                    len(vehicle.params),
                    0,
                )
            )

    bench.before_ekf(flip)
    code, data = bench.run("--opendroneid", "--interactive")
    final = by_id(data)["params_final"]
    assert final["status"] == FAIL and "FS_THR_ENABLE" in text_of(final)
    assert data["valid_for_flight_signoff"] is False


def test_p1_11_parameter_changed_without_a_broadcast_is_found_at_the_end(bench):
    def silent(vehicle, lnk) -> None:
        vehicle.params["FS_THR_ENABLE"] = 0.0  # no PARAM_VALUE goes out

    bench.before_ekf(silent)
    code, data = bench.run("--opendroneid", "--interactive")
    assert by_id(data)["params_final"]["status"] == FAIL
    assert by_id(data)["failsafes"]["status"] == FAIL
    assert data["valid_for_flight_signoff"] is False


# =============================================================================
# Round 2: blind Astra review of 77b5fad
# =============================================================================


def say_lines(ui: Operator, prefix: str) -> list[str]:
    return [line for line in ui.lines if line.startswith(prefix)]


def stop_release_prompts(ui: Operator) -> list[str]:
    return [
        line for line in ui.lines
        if line.startswith("  -> Motor Emergency Stop switch") and "back to RUN" in line
    ]


def param_value(vehicle: FakeVehicle, name: str, value: float):
    return vehicle.vehicle_tx.param_value_encode(
        name.encode("ascii"), float(value), MAV.MAV_PARAM_TYPE_REAL32, len(vehicle.params), 0
    )


# -----------------------------------------------------------------------------
# R2 P0-1: a critical parameter that changed during the stop step aborts ARM
# -----------------------------------------------------------------------------


class InterlockRemovedVehicle(WatchedVehicle):
    """While the Motor Emergency Stop goes to STOP, something on the vehicle
    (a script, a second ground station) sets RC7_OPTION to 0 and the
    autopilot broadcasts the PARAM_VALUE. CH7 still reads STOP, but it no
    longer stops anything: ARM arms."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.stop_channel = self.channel_for(rc.AUX_MOTOR_ESTOP)
        self.tampered = False

    def _update_switches(self) -> None:
        if not self.tampered:
            _, channels = self._rc_values()
            if rc.aux_position(channels.get(self.stop_channel)) == "high":
                self.tampered = True
                name = f"RC{self.stop_channel}_OPTION"
                self.params[name] = 0.0
                self._send(param_value(self, name, 0.0))
        super()._update_switches()


def test_r2_p0_1_interlock_parameter_removed_during_the_stop_step_aborts_before_the_arm_prompt(
    monkeypatch, tmp_path
):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=InterlockRemovedVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.tampered  # RC7_OPTION 0 was broadcast during the stop step
    assert bench.vehicle.ever_armed is False
    assert arm_prompts(bench.ui) == []
    arm = steps_of(data)["arm_high"]
    assert arm["status"] == FAIL and arm["detail"].startswith("not run")
    assert "RC7_OPTION" in arm["detail"]
    assert by_id(data)["rc_switches"]["status"] == FAIL
    assert by_id(data)["rc_loss"]["status"] == SKIP
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p0_1_sitl_interlock_parameter_removed_never_sends_an_arm_override(monkeypatch, tmp_path):
    params = {**vehicle_params(), **SITL_PARAMS}
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls=InterlockRemovedVehicle)
    bench.vehicle.tx_on = False
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK)
    arm = bench.vehicle.channel_for(rc.AUX_ARM_DISARM)
    assert bench.vehicle.tampered
    assert bench.vehicle.ever_armed is False
    assert bench.vehicle.override_max.get(arm, 0) < 1700  # ARM (high) was never sent
    assert steps_of(data)["arm_high"]["detail"].startswith("not run")


# -----------------------------------------------------------------------------
# R2 P0-2: the emergency stop is never released while armed or with CH5 at ARM
# -----------------------------------------------------------------------------


class DisarmIgnoredVehicle(WatchedVehicle):
    """Arms with the stop on (no interlock) and ignores the arm switch going
    back to DISARM: it stays armed."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.estop_interlock = False

    def _update_switches(self) -> None:
        armed = self.armed
        super()._update_switches()
        if armed and not self.armed:
            self.armed = True  # the disarm did not happen
            self._heartbeat()


def test_r2_p0_2_stop_is_not_released_while_the_vehicle_is_armed(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=DisarmIgnoredVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    stop = bench.vehicle.channel_for(rc.AUX_MOTOR_ESTOP)
    assert bench.vehicle.armed is True  # still armed after the arm switch went back
    assert stop_release_prompts(bench.ui) == []
    assert bench.vehicle.transmitter[stop] == 2000  # the stop stayed at STOP
    assert say_lines(bench.ui, "  -> Switch the transmitter OFF") == []
    back = steps_of(data)["estop_back"]
    assert back["status"] == FAIL and back["detail"].startswith("not run")
    assert by_id(data)["rc_loss"]["status"] in (SKIP, FAIL)
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p0_2_stop_is_not_released_while_the_arm_switch_is_at_arm(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)
    ui = Operator(bench.vehicle, mistakes={"arm_back": None})  # the arm switch is left at ARM
    code, data = bench.run("--opendroneid", "--interactive", ui=ui)
    stop = bench.vehicle.channel_for(rc.AUX_MOTOR_ESTOP)
    assert stop_release_prompts(ui) == []
    assert bench.vehicle.transmitter[stop] == 2000
    assert say_lines(ui, "  -> Switch the transmitter OFF") == []
    back = steps_of(data)["estop_back"]
    assert back["status"] == FAIL and "arm switch" in back["detail"]
    assert by_id(data)["rc_loss"]["status"] in (SKIP, FAIL)
    assert bench.vehicle.ever_armed is False
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P0-3: an armed vehicle at any time of the run is never a sign-off
# -----------------------------------------------------------------------------


class ArmsOnRcReturnVehicle(WatchedVehicle):
    """Arms for 2 s when the transmitter comes back on in the RC loss test,
    with armed heartbeats, then disarms."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.was_on = True
        self.disarm_at: float | None = None

    def _generate(self) -> None:
        if self.tx_on and not self.was_on and self.disarm_at is None:
            self.armed = True
            self.disarm_at = self.clock.now + 2.0
            self._heartbeat()
        if self.disarm_at is not None and self.armed and self.clock.now >= self.disarm_at:
            self.armed = False
            self._heartbeat()
        self.was_on = self.tx_on
        super()._generate()


def test_r2_p0_3_vehicle_armed_during_the_rc_loss_test_is_not_a_signoff(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=ArmsOnRcReturnVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True
    assert by_id(data).get("disarmed", {}).get("status") == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p0_3_vehicle_armed_at_the_end_of_the_run_is_not_a_signoff(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)

    def arm(vehicle, lnk) -> None:
        vehicle.armed = True
        vehicle._heartbeat()

    bench.after_prearm(arm)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.armed is True
    result = by_id(data).get("disarmed", {})
    assert result.get("status") == FAIL and "ARMED" in text_of(result)
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p0_3_disarmed_is_a_mandatory_check():
    from preflight_cli.report import MANDATORY_CHECKS, to_json_dict

    assert "disarmed" in MANDATORY_CHECKS
    results = [checks.CheckResult(c, c, PASS, "ok") for c in MANDATORY_CHECKS if c != "disarmed"]
    assert to_json_dict(bare_run_info(), results)["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-4: only RC loss evidence produced after the OFF prompt counts
# -----------------------------------------------------------------------------


def test_r2_p1_4_queued_unhealthy_status_from_before_the_off_prompt_is_not_the_loss(bench):
    bench.vehicle.receiver_holds_last_values = True  # the autopilot never sees the loss

    def glitch(vehicle, lnk) -> None:
        vehicle._send(unhealthy_rc_status(vehicle))  # queued on the link, not read yet
        vehicle.next_due[MAV.MAVLINK_MSG_ID_SYS_STATUS] = vehicle.clock.now + 0.4

    bench.before_rc_loss(glitch)
    code, data = bench.run("--opendroneid", "--interactive")
    assert by_id(data)["rc_loss"]["status"] == FAIL
    assert data["valid_for_flight_signoff"] is False


class StaleGlitchInTransitVehicle(WatchedVehicle):
    """The receiver holds the last values (the autopilot never sees the
    loss). One unhealthy SYS_STATUS from a glitch before the OFF prompt was
    still in the radio and arrives right after the transmitter went off."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.receiver_holds_last_values = True
        self.in_transit = True

    def _generate(self) -> None:
        if not self.tx_on and self.in_transit:
            self.in_transit = False
            self._send(unhealthy_rc_status(self))
            self.next_due[MAV.MAVLINK_MSG_ID_SYS_STATUS] = self.clock.now + 0.4
        super()._generate()


def test_r2_p1_4_one_stale_unhealthy_status_in_transit_is_not_the_loss(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=StaleGlitchInTransitVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.in_transit is False
    assert by_id(data)["rc_loss"]["status"] == FAIL
    assert data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-5: RSSI 255 is "unknown", not a receiver signal
# -----------------------------------------------------------------------------


class Rssi255OverrideVehicle(JoystickOverrideVehicle):
    """JoystickOverrideVehicle, but RC_CHANNELS.rssi is 255: unknown."""

    def _stream(self, msg_id: int) -> None:
        if msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS:
            count, channels = self._rc_values()
            values = [channels[ch] for ch in range(1, 17)] + [0, 0]
            self._send(self.vehicle_tx.rc_channels_encode(self._boot_ms(), count, *values, 255))
            return
        super()._stream(msg_id)


def test_r2_p1_5_rssi_255_is_not_receiver_evidence():
    assert checks.receiver_frame(16, 255) is False
    good = {1: 1500, 2: 1500, 3: 988, 4: 1500, 5: 988, 6: 1165, 7: 988, 8: 988}
    assert checks.check_rc_link(16, 255, good).status == FAIL


def test_guard_r2_p1_5_rssi_1_to_254_is_still_receiver_evidence():
    """guard: a real CRSF link report still counts."""
    assert checks.receiver_frame(16, 1) and checks.receiver_frame(16, 254)


def test_r2_p1_5_override_input_with_rssi_255_fails_on_real_hardware(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=Rssi255OverrideVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    checks_ = by_id(data)
    assert checks_["rc_link"]["status"] == FAIL and "RSSI 255" in text_of(checks_["rc_link"])
    assert checks_["rc_loss"]["status"] == FAIL
    assert data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-6: a brief arm between two heartbeats fails the interlock test
# -----------------------------------------------------------------------------


class BriefArmVehicle(WatchedVehicle):
    """Arms with the stop on for 300 ms between two heartbeats, then
    disarms. ArduCopter announces both ("Arming motors", "Disarming
    motors"); no heartbeat shows the armed state."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.estop_interlock = False
        self.disarm_at: float | None = None

    def _heartbeat(self) -> None:
        if self.armed and self.disarm_at is None:
            # the arm branch of _update_switches: no heartbeat goes out while armed
            self.ever_armed = True
            self.send_text("Arming motors")
            self.disarm_at = self.clock.now + 0.3
            self.last_hb = self.clock.now
            return
        super()._heartbeat()

    def _generate(self) -> None:
        if self.disarm_at is not None and self.armed and self.clock.now >= self.disarm_at:
            self.armed = False
            self.send_text("Disarming motors")
        super()._generate()


def test_r2_p1_6_brief_arm_between_heartbeats_fails_the_arm_step(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=BriefArmVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True and bench.vehicle.armed is False
    arm = steps_of(data)["arm_high"]
    assert arm["status"] == FAIL and "ARMED" in arm["detail"]
    assert by_id(data)["rc_switches"]["status"] == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_guard_r2_p1_6_disarming_and_refusal_texts_are_not_arming_notices():
    """guard: "Disarming motors" and an arming refusal are not arming."""
    assert link.arming_notice("Arming motors") and link.arming_notice("Throttle armed")
    assert not link.arming_notice("Disarming motors")
    assert not link.arming_notice("Arm: Motors Emergency Stopped")
    assert not link.arming_notice("PreArm: Safety Switch")


# -----------------------------------------------------------------------------
# R2 P1-7: a mode is accepted only by a heartbeat sent after the switch moved
# -----------------------------------------------------------------------------


class LateModeHeartbeatVehicle(WatchedVehicle):
    """Indoors positions 5 and 6 are both LAND. At position 6 this vehicle
    goes to ALT_HOLD; as on ArduCopter, no heartbeat goes out at once, so the
    newest heartbeat still says LAND from position 5."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.left_land = False

    def _update_switches(self) -> None:
        super()._update_switches()
        if self.last_mode_position == 6 and not self.left_land:
            self.left_land = True
            self.mode = ALT_HOLD
            self.last_hb = self.clock.now  # the next heartbeat is 1 s away


def test_r2_p1_7_cached_land_heartbeat_from_position_5_does_not_pass_position_6(monkeypatch, tmp_path):
    bench = Bench(
        monkeypatch, tmp_path, vehicle_params("auline", "indoor", odid=False), vehicle_cls=LateModeHeartbeatVehicle
    )
    bench.vehicle.ekf_flags = EKF_INDOOR_READY
    code, data = bench.run("--interactive", battery="auline", env="indoor")
    assert bench.vehicle.left_land
    position_6 = steps_of(data)["mode_6"]
    assert position_6["status"] == FAIL and "did not enter LAND" in position_6["detail"]
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-8: a vehicle that is gone after the re-read fails the link check
# -----------------------------------------------------------------------------


class GoneAfterRereadVehicle(WatchedVehicle):
    """Answers the end-of-run parameter re-read, then is gone. The radio
    still delivers a SYS_STATUS and a heartbeat that were queued before, at
    +status_s and +heartbeat_s; nothing answers a request any more."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.dead = False
        self.die_after_reread: tuple[float, float] | None = None
        self.backlog: list = []

    def die(self, status_s: float, heartbeat_s: float) -> None:
        now = self.clock.now
        self.dead = True
        self.backlog = [
            (now + status_s, lambda: self._stream(MAV.MAVLINK_MSG_ID_SYS_STATUS)),
            (now + heartbeat_s, self._heartbeat),
        ]

    def _generate(self) -> None:
        if not self.dead:
            super()._generate()
            return
        for item in [item for item in self.backlog if item[0] <= self.clock.now]:
            self.backlog.remove(item)
            item[1]()

    def _from_ground(self, message) -> None:
        if self.dead:
            self.sent_types[message.get_type()] += 1
            return
        super()._from_ground(message)


@pytest.mark.parametrize("status_s, heartbeat_s", [(0.1, 0.5), (1.2, 1.6)])
def test_r2_p1_8_queued_frames_after_the_reread_from_a_gone_vehicle_fail_the_link(
    monkeypatch, tmp_path, status_s, heartbeat_s
):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=GoneAfterRereadVehicle)
    real = link.MavLink.reread_params

    def reread(self, *args, **kwargs):
        answers = real(self, *args, **kwargs)
        if bench.vehicle.die_after_reread:
            bench.vehicle.die(*bench.vehicle.die_after_reread)
            bench.vehicle.die_after_reread = None
        return answers

    monkeypatch.setattr(link.MavLink, "reread_params", reread)
    bench.after_prearm(lambda vehicle, lnk: setattr(vehicle, "die_after_reread", (status_s, heartbeat_s)))
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.dead and not bench.vehicle.backlog  # the backlog was delivered
    result = by_id(data)["link"]
    assert result["status"] == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-9: a script error at ERROR or worse fails the scripts check
# -----------------------------------------------------------------------------


@pytest.mark.parametrize("hook", ["before_ekf", "after_prearm"])
def test_r2_p1_9_critical_script_text_fails_the_scripts_check(bench, hook):
    getattr(bench, hook)(lambda vehicle, lnk: vehicle.send_text("SBG: battery config implausible, CRITICAL", 2))
    code, data = bench.run("--opendroneid", "--interactive")
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL and "SBG: battery config implausible, CRITICAL" in text_of(scripts)
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p1_9_script_fault_texts_grades_severity():
    texts = [
        (2, "SBG: battery config implausible, CRITICAL"),
        (2, "WDG: WDG_CHAN/SYSID/COMPID invalid"),
        (3, "WDG: battery data invalid"),
    ]
    assert checks.script_fault_texts(texts) == [text for _, text in texts]


def test_guard_r2_p1_9_prearm_and_script_warnings_are_not_script_faults():
    """guard: PreArm and arming refusals arrive at CRITICAL by design, and a
    script WARNING or INFO is not a fault."""
    texts = [
        (2, "PreArm: Safety Switch"),
        (2, "Arm: Motors Emergency Stopped"),
        (4, "SBG: reserve warning 25%, rest 3.80 V/cell"),
        (6, "SBG: battery guard ready, LiPo 4S"),
    ]
    assert checks.script_fault_texts(texts) == []


# -----------------------------------------------------------------------------
# R2 P1-10: every EKF variance and every NAMED_VALUE_FLOAT must be finite
# -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    "variances",
    [(0.02, 0.01, 0.03, 0.05, NAN), (0.02, 0.01, 0.03, 0.05, 0.0, NAN), (0.02, 0.01, 0.03, 0.05, INF)],
    ids=["terrain_alt_nan", "airspeed_nan", "terrain_alt_inf"],
)
def test_r2_p1_10_non_finite_terrain_or_airspeed_variance_fails_the_ekf_check(bench, variances):
    bench.vehicle.variances = variances
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "2")
    assert by_id(data)["ekf"]["status"] == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r2_p1_10_nan_ekf_variance_during_the_final_collection_fails_the_ekf_check(bench):
    bench.after_prearm(lambda vehicle, lnk: setattr(vehicle, "variances", (NAN, 0.01, 0.03, 0.05, 0.0)))
    code, data = bench.run("--opendroneid", "--interactive")
    ekf = by_id(data)["ekf"]
    assert ekf["status"] == FAIL and "velocity_variance" in text_of(ekf)
    assert code == 1 and data["valid_for_flight_signoff"] is False


@pytest.mark.parametrize(
    "name, value", [("WDG_ALIVE", NAN), ("SBG_ALIVE", NAN), ("SBG_PCT", NAN), ("SBG_VREST", INF)]
)
def test_r2_p1_10_non_finite_named_value_fails_the_scripts_check(bench, name, value):
    def send(vehicle, lnk) -> None:
        vehicle._send(vehicle.vehicle_tx.named_value_float_encode(vehicle._boot_ms(), name.encode("ascii"), value))

    bench.after_prearm(send)
    code, data = bench.run("--opendroneid", "--interactive")
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL and name in text_of(scripts)
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R2 P1-11: signed MAVLink 2 frames are counted as signed (not verified)
# -----------------------------------------------------------------------------


def test_r2_p1_11_signed_frames_are_reported_as_signed_but_not_verified(bench):
    signing = bench.vehicle.vehicle_tx.signing
    signing.secret_key = bytes(range(32))
    signing.link_id = 1
    signing.timestamp = 1
    signing.sign_outgoing = True
    code, data = bench.run("--opendroneid", "--interactive")
    security = data["link_security"]
    assert security["frames"] > 100
    assert security["signed_frames"] == security["frames"] and security["unsigned_frames"] == 0
    assert security["signing_active"] is True
    assert security["signatures_verified"] is False
    note = next(note for note in data["notes"] if note.startswith("MAVLink 2 signing"))
    assert f"{security['frames']} of {security['frames']} autopilot frames carried a signature" in note
    assert "did not verify" in note


# -----------------------------------------------------------------------------
# R2 P1-12: a parameter flip inside one receive batch of the download fails
# -----------------------------------------------------------------------------


class DownloadFlipVehicle(WatchedVehicle):
    """FS_THR_ENABLE goes to 0 and straight back while the parameter list is
    sent: after the list (where="after") or in the middle of it
    (where="middle"), all in one receive batch."""

    where = "after"

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.flipped = False

    def _flip(self) -> None:
        self.flipped = True
        original = self.params["FS_THR_ENABLE"]
        for value in (0.0, original):
            self.params["FS_THR_ENABLE"] = value
            self._send(param_value(self, "FS_THR_ENABLE", value))

    def _from_ground(self, message) -> None:
        if message.get_type() != "PARAM_REQUEST_LIST" or self.flipped:
            super()._from_ground(message)
            return
        self.sent_types["PARAM_REQUEST_LIST"] += 1
        names = sorted(self.params)
        half = len(names) // 2
        for index, name in enumerate(names):
            if self.where == "middle" and index == half:
                self._flip()
            self._send(
                self.vehicle_tx.param_value_encode(
                    name.encode("ascii"), float(self.params[name]), MAV.MAV_PARAM_TYPE_REAL32, len(names), index
                )
            )
        if self.where == "after":
            self._flip()


@pytest.mark.parametrize("where", ["after", "middle"])
def test_r2_p1_12_parameter_flipped_inside_the_download_batch_fails_params_final(monkeypatch, tmp_path, where):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=DownloadFlipVehicle)
    bench.vehicle.where = where
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.flipped and bench.vehicle.params["FS_THR_ENABLE"] != 0.0
    final = by_id(data)["params_final"]
    assert final["status"] == FAIL and "FS_THR_ENABLE" in text_of(final)
    assert code == 1 and data["valid_for_flight_signoff"] is False


# =============================================================================
# Round 3: blind Astra review of 3def3cf
# =============================================================================


def run_prompts(ui: Operator) -> list[str]:
    """Every prompt that moves the Motor Emergency Stop to RUN (the first
    one and the release after the arm test)."""
    return [
        line for line in ui.lines
        if line.startswith("  -> Motor Emergency Stop switch") and "RUN" in line
    ]


def tx_off_prompts(ui: Operator) -> list[str]:
    return say_lines(ui, "  -> Switch the transmitter OFF")


def strict_json(text: str):
    """RFC 8259 JSON only: NaN, Infinity and -Infinity are not JSON."""

    def reject(token: str):
        raise ValueError(f"not JSON: {token}")

    return json.loads(text, parse_constant=reject)


# -----------------------------------------------------------------------------
# R3 P0-1: a parameter change read inside interlock_on() aborts ARM
# -----------------------------------------------------------------------------


class TamperInInterlockReadVehicle(WatchedVehicle):
    """The arm and stop functions read back as checked. Then, while the tool
    waits in interlock_on() for a fresh RC_CHANNELS frame, the autopilot
    broadcasts RC7_OPTION 0 just before that frame: CH7 still reads STOP, but
    it no longer stops anything, and ARM arms."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.stop_channel = self.channel_for(rc.AUX_MOTOR_ESTOP)
        self.tamper_on_next_rc = False
        self.tampered = False

    def _stream(self, msg_id: int) -> None:
        if msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS and self.tamper_on_next_rc and not self.tampered:
            self.tampered = True
            name = f"RC{self.stop_channel}_OPTION"
            self.params[name] = 0.0
            self._send(param_value(self, name, 0.0))
        super()._stream(msg_id)


def tamper_inside_interlock_on(bench: Bench) -> None:
    bench._wrap("interlock_on", before=lambda vehicle, lnk: setattr(vehicle, "tamper_on_next_rc", True))


def test_r3_p0_1_option_change_read_inside_interlock_on_aborts_before_the_arm_prompt(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=TamperInInterlockReadVehicle)
    tamper_inside_interlock_on(bench)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.tampered  # RC7_OPTION 0 was read inside interlock_on()
    assert bench.vehicle.ever_armed is False
    assert arm_prompts(bench.ui) == []
    arm = steps_of(data)["arm_high"]
    assert arm["status"] == FAIL and arm["detail"].startswith("not run")
    assert "RC7_OPTION" in arm["detail"]
    assert by_id(data)["rc_loss"]["status"] == SKIP
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r3_p0_1_sitl_option_change_read_inside_interlock_on_never_sends_an_arm_override(monkeypatch, tmp_path):
    params = {**vehicle_params(), **SITL_PARAMS}
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls=TamperInInterlockReadVehicle)
    bench.vehicle.tx_on = False
    tamper_inside_interlock_on(bench)
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK)
    arm = bench.vehicle.channel_for(rc.AUX_ARM_DISARM)
    assert bench.vehicle.tampered
    assert bench.vehicle.ever_armed is False
    assert bench.vehicle.override_max.get(arm, 0) < 1700  # ARM (high) was never sent
    assert steps_of(data)["arm_high"]["detail"].startswith("not run")


# -----------------------------------------------------------------------------
# R3 P0-2: no RUN prompt on an armed vehicle (at the start, or armed during
# the last RC wait before the release)
# -----------------------------------------------------------------------------


class StartsArmedVehicle(WatchedVehicle):
    """Armed before the tool connects (a ground station or a script armed it),
    with the arm switch already at DISARM: moving CH5 to DISARM is no
    transition, so it stays armed."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.armed = True


def test_r3_p0_2_vehicle_armed_at_the_start_never_gets_a_run_prompt(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=StartsArmedVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.armed is True
    assert run_prompts(bench.ui) == []
    assert tx_off_prompts(bench.ui) == []
    first = steps_of(data)["estop_low"]
    assert first["status"] == FAIL and first["detail"].startswith("not run") and "ARMED" in first["detail"]
    assert by_id(data)["rc_loss"]["status"] in (SKIP, FAIL)
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r3_p0_2_sitl_vehicle_armed_at_the_start_never_gets_a_run_override(monkeypatch, tmp_path):
    params = {**vehicle_params(), **SITL_PARAMS}
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls=StartsArmedVehicle)
    bench.vehicle.tx_on = False
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK)
    stop = bench.vehicle.channel_for(rc.AUX_MOTOR_ESTOP)
    assert bench.vehicle.armed is True
    assert bench.vehicle.override_min.get(stop, 0) > 1800  # RUN (low) was never sent on the stop channel
    assert steps_of(data)["estop_low"]["detail"].startswith("not run")


class ArmsInLastRcWaitVehicle(WatchedVehicle):
    """Before the emergency stop is released: RC_CHANNELS pauses while the
    tool waits for a fresh heartbeat (disarmed), and the vehicle arms right
    after that heartbeat, before the next RC_CHANNELS frame (CH5 still at
    DISARM)."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.rc_paused = False
        self.armed_in_wait = False

    def _stream(self, msg_id: int) -> None:
        if msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS and self.rc_paused:
            return
        super()._stream(msg_id)


def test_r3_p0_2_vehicle_armed_during_the_last_rc_wait_never_gets_the_run_prompt(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=ArmsInLastRcWaitVehicle)
    vehicle = bench.vehicle
    real = link.MavLink.heartbeat_after

    def heartbeat_after(self, *args, **kwargs):
        hit = self.phase == "rc_switches (estop_back)" and not vehicle.armed_in_wait
        if hit:
            vehicle.rc_paused = True
        result = real(self, *args, **kwargs)
        if hit:
            vehicle.armed_in_wait = True
            vehicle.armed = True
            vehicle._heartbeat()
            vehicle.rc_paused = False
        return result

    monkeypatch.setattr(link.MavLink, "heartbeat_after", heartbeat_after)
    code, data = bench.run("--opendroneid", "--interactive")
    stop = vehicle.channel_for(rc.AUX_MOTOR_ESTOP)
    assert vehicle.armed_in_wait and vehicle.ever_armed
    assert stop_release_prompts(bench.ui) == []
    assert vehicle.transmitter[stop] == 2000  # the stop stayed at STOP
    assert tx_off_prompts(bench.ui) == []
    back = steps_of(data)["estop_back"]
    assert back["status"] == FAIL and back["detail"].startswith("not run") and "ARMED" in back["detail"]
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R3 P0-3: an arming notice before the first heartbeat or split in chunks
# -----------------------------------------------------------------------------


class PreLockArmingNoticeVehicle(WatchedVehicle):
    """Announces "Arming motors" and "Disarming motors" before its first
    heartbeat, so before the tool locks onto it. Every heartbeat is
    disarmed."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.announced = False

    def _generate(self) -> None:
        if not self.announced and not self.closed:
            self.announced = True
            self.ever_armed = True
            self.send_text("Arming motors")
            self.send_text("Disarming motors")
        super()._generate()


def test_r3_p0_3_arming_notice_before_the_first_heartbeat_fails_disarmed(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=PreLockArmingNoticeVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.announced
    disarmed = by_id(data)["disarmed"]
    assert disarmed["status"] == FAIL and "Arming motors" in text_of(disarmed)
    assert code == 1 and data["valid_for_flight_signoff"] is False


SPLIT_PAD = "." * 43  # chunk 0 is a full 50 characters: more chunks follow
SPLIT_NOTICES = {
    # "Arming " | "motors": the last chunk arrives
    "two_chunks": [SPLIT_PAD + "Arming ", "motors"],
    # "Arming " | "motors....": a full second chunk, the last one never comes
    "trailing_chunk_lost": [SPLIT_PAD + "Arming ", "motors" + "." * 44],
}


class SplitNoticeBriefArmVehicle(WatchedVehicle):
    """Arms with the stop on for 300 ms between two heartbeats (no armed
    heartbeat), and announces it in a chunked MAVLink 2 STATUSTEXT whose
    chunks only match "Arming motors" together."""

    chunks = SPLIT_NOTICES["two_chunks"]

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.estop_interlock = False
        self.disarm_at: float | None = None

    def _heartbeat(self) -> None:
        if self.armed and self.disarm_at is None:
            self.ever_armed = True
            for index, chunk in enumerate(self.chunks):
                self._send(self.vehicle_tx.statustext_encode(6, chunk.encode("ascii"), 42, index))
            self.disarm_at = self.clock.now + 0.3
            self.last_hb = self.clock.now
            return
        super()._heartbeat()

    def _generate(self) -> None:
        if self.disarm_at is not None and self.armed and self.clock.now >= self.disarm_at:
            self.armed = False
            self.send_text("Disarming motors")
        super()._generate()


@pytest.mark.parametrize("split", sorted(SPLIT_NOTICES))
def test_r3_p0_3_arming_notice_split_across_statustext_chunks_fails(monkeypatch, tmp_path, split):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=SplitNoticeBriefArmVehicle)
    bench.vehicle.chunks = SPLIT_NOTICES[split]
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True and bench.vehicle.armed is False
    arm = steps_of(data)["arm_high"]
    assert arm["status"] == FAIL and "ARMED" in arm["detail"]
    assert by_id(data)["disarmed"]["status"] == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R3 P0-4: no TX-OFF prompt on a vehicle that armed in the pre-OFF drain
# -----------------------------------------------------------------------------


def test_r3_p0_4_vehicle_armed_in_the_pre_off_drain_never_gets_the_tx_off_prompt(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)
    state = {"rc_loss": False, "armed": False}

    def arm_after_the_gate(vehicle, lnk) -> None:
        if state["rc_loss"] and not state["armed"]:
            state["armed"] = True
            vehicle.armed = True
            vehicle._heartbeat()  # on the link: read in the drain before the OFF prompt

    bench.before_rc_loss(lambda vehicle, lnk: state.update(rc_loss=True))
    bench._wrap("disarmed_problems", after=arm_after_the_gate)
    code, data = bench.run("--opendroneid", "--interactive")
    assert state["armed"] and bench.vehicle.ever_armed
    assert tx_off_prompts(bench.ui) == []
    assert bench.vehicle.tx_on is True
    rc_loss = by_id(data)["rc_loss"]
    assert rc_loss["status"] == FAIL and rc_loss["summary"].startswith("not run")
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R3 P1-5: unhealthy SYS_STATUS queued at the OFF prompt is not the loss
# -----------------------------------------------------------------------------


class StaleStatusAtOffOperator(Operator):
    """Two unhealthy SYS_STATUS (an RC glitch before the prompt) are still on
    the link when the operator switches the transmitter off."""

    def say(self, text: str = "") -> None:
        if text == "  -> Switch the transmitter OFF":
            for _ in range(2):
                self.vehicle._send(unhealthy_rc_status(self.vehicle))
        super().say(text)


def test_r3_p1_5_unhealthy_status_queued_at_the_off_prompt_is_not_the_loss(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)
    bench.vehicle.receiver_holds_last_values = True  # the autopilot never sees the loss
    ui = StaleStatusAtOffOperator(bench.vehicle)
    code, data = bench.run("--opendroneid", "--interactive", ui=ui)
    assert tx_off_prompts(ui)
    rc_loss = by_id(data)["rc_loss"]
    assert rc_loss["status"] == FAIL and "still saw RC input" in rc_loss["summary"]
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R3 P1-6: frames queued before a disconnect never answer the last request
# -----------------------------------------------------------------------------


class GoneWithBacklogVehicle(GoneAfterRereadVehicle):
    """Gone after the end-of-run re-read. The radio still delivers frames
    queued before: SYS_STATUS at +1.2 s, a heartbeat at +1.6 s, PARAM_VALUE
    SYSID_THISMAV at +1.8 s and (stale_timesync) a TIMESYNC reply to an older
    request at +1.7 s."""

    stale_timesync = False

    def die(self, status_s: float = 1.2, heartbeat_s: float = 1.6) -> None:
        super().die(status_s, heartbeat_s)
        now = self.clock.now
        self.backlog.append((now + 1.8, lambda: self._send(param_value(self, "SYSID_THISMAV", 1.0))))
        if self.stale_timesync:
            self.backlog.append((now + 1.7, lambda: self._send(self.vehicle_tx.timesync_encode(5_000_000, 123456789))))


@pytest.mark.parametrize("stale_timesync", [False, True], ids=["astra_backlog", "with_stale_timesync_reply"])
def test_r3_p1_6_status_heartbeat_and_param_value_queued_before_a_disconnect_fail_the_link(
    monkeypatch, tmp_path, stale_timesync
):
    params = {**vehicle_params(), "SYSID_THISMAV": 1.0}
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls=GoneWithBacklogVehicle)
    bench.vehicle.stale_timesync = stale_timesync
    real = link.MavLink.reread_params

    def reread(self, *args, **kwargs):
        answers = real(self, *args, **kwargs)
        if bench.vehicle.die_after_reread:
            bench.vehicle.die_after_reread = None
            bench.vehicle.die()
        return answers

    monkeypatch.setattr(link.MavLink, "reread_params", reread)
    bench.after_prearm(lambda vehicle, lnk: setattr(vehicle, "die_after_reread", (1.2, 1.6)))
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.dead and not bench.vehicle.backlog  # the whole backlog was delivered and read
    result = by_id(data)["link"]
    assert result["status"] == FAIL
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_guard_r3_p1_6_fake_vehicle_echoes_the_timesync_nonce():
    """guard: the simulated autopilot answers a TIMESYNC request (tc1 0) as
    ArduCopter does: tc1 its own time, ts1 the request's value."""
    vehicle = FakeVehicle(VirtualClock(), vehicle_params())
    vehicle.mav.timesync_send(0, 987654321987)
    replies = [m for m in vehicle.queue if m.get_type() == "TIMESYNC"]
    assert len(replies) == 1 and replies[0].tc1 != 0 and replies[0].ts1 == 987654321987


# -----------------------------------------------------------------------------
# R3 P1-7: non-finite telemetry never makes the JSON report invalid
# -----------------------------------------------------------------------------


class NonFiniteAliveVehicle(WatchedVehicle):
    """Every copy of one alive counter carries a non-finite value (a script
    that computes its counter as NaN): the first and the last value of the
    counter in the report are NaN or infinite."""

    bad_name = "SBG_ALIVE"
    bad_value = NAN

    def _send(self, message) -> None:
        if message.get_type() == "NAMED_VALUE_FLOAT":
            name = message.name.decode("ascii") if isinstance(message.name, bytes) else message.name
            if name.rstrip(chr(0)) == self.bad_name:
                message.value = self.bad_value
        super()._send(message)


@pytest.mark.parametrize("name, value", [("SBG_ALIVE", NAN), ("WDG_ALIVE", INF), ("SBG_ALIVE", -INF)])
def test_r3_p1_7_non_finite_alive_counter_still_writes_strict_json(monkeypatch, tmp_path, name, value):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=NonFiniteAliveVehicle)
    bench.vehicle.bad_name, bench.vehicle.bad_value = name, value
    code, data = bench.run("--opendroneid", "--interactive")
    report = sorted(bench.out_dir.glob("bench-signoff-*.json"))[-1]
    strict = strict_json(report.read_text(encoding="utf-8"))
    scripts = by_id(strict)["scripts"]
    assert scripts["status"] == FAIL and name in text_of(scripts)
    assert strict["valid_for_flight_signoff"] is False


def test_r3_p1_7_report_json_replaces_non_finite_floats_at_any_depth():
    from preflight_cli.report import to_json_dict

    data = {"a": NAN, "b": [1.5, INF, {"c": -INF}], "d": (NAN, 2), "e": {"f": {"g": [NAN]}}}
    result = checks.CheckResult("scripts", "scripts", FAIL, "bad", ["x"], data)
    text = json.dumps(to_json_dict(bare_run_info(), [result]), allow_nan=False)
    parsed = strict_json(text)["checks"][0]["data"]
    assert parsed["b"][0] == 1.5 and parsed["d"][1] == 2
    for value in (parsed["a"], parsed["b"][1], parsed["b"][2]["c"], parsed["d"][0], parsed["e"]["f"]["g"][0]):
        assert isinstance(value, str)


# =============================================================================
# Round 4: blind Astra review of d6344d2
# =============================================================================


# -----------------------------------------------------------------------------
# R4 P0-1: a stale RC reading never permits the RUN prompt
# -----------------------------------------------------------------------------


class StaleRcAtRunGateVehicle(WatchedVehicle):
    """At the RUN gate after the arm test: one RC_CHANNELS frame with CH5 at
    DISARM, then no RC_CHANNELS for 3.5 s and no heartbeat for 3 s, and CH5
    moves to ARM right after that one frame."""

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.staged = False
        self.rc_until = -1e9
        self.hb_until = -1e9

    def stage(self) -> None:
        self.staged = True
        super()._stream(MAV.MAVLINK_MSG_ID_RC_CHANNELS)  # the one DISARM frame
        self.rc_until = self.clock.now + 3.5
        self.hb_until = self.clock.now + 3.0
        self.transmitter[self.channel_for(rc.AUX_ARM_DISARM)] = 2000

    def _stream(self, msg_id: int) -> None:
        if msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS and self.clock.now < self.rc_until:
            return
        super()._stream(msg_id)

    def _heartbeat(self) -> None:
        if self.clock.now < self.hb_until:
            return
        super()._heartbeat()


def test_r4_p0_1_stale_disarm_frame_with_a_late_heartbeat_never_gets_the_run_prompt(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=StaleRcAtRunGateVehicle)
    vehicle = bench.vehicle

    def stage(v, lnk) -> None:
        if lnk.phase == "rc_switches (estop_back)" and not v.staged:
            v.stage()

    bench._wrap("disarmed_problems", before=stage)
    code, data = bench.run("--opendroneid", "--interactive")
    stop = vehicle.channel_for(rc.AUX_MOTOR_ESTOP)
    arm = vehicle.channel_for(rc.AUX_ARM_DISARM)
    assert vehicle.staged and vehicle.transmitter[arm] == 2000
    assert stop_release_prompts(bench.ui) == []
    assert vehicle.transmitter[stop] == 2000  # the stop stayed at STOP
    back = steps_of(data)["estop_back"]
    assert back["status"] == FAIL and back["detail"].startswith("not run")
    assert f"CH{arm}" in back["detail"] and "not at DISARM" in back["detail"]
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R4 P0-2: a late second chunk of an arming notice is still joined
# -----------------------------------------------------------------------------


class DelayedChunkBriefArmVehicle(SplitNoticeBriefArmVehicle):
    """SplitNoticeBriefArmVehicle whose second chunk ("motors") comes
    `delay` seconds after the first one ("Arming ")."""

    delay = 2.2

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.late_chunk_at: float | None = None
        self.late_chunk_sent = False

    def _heartbeat(self) -> None:
        if self.armed and self.disarm_at is None:
            self.ever_armed = True
            self._send(self.vehicle_tx.statustext_encode(6, self.chunks[0].encode("ascii"), 42, 0))
            self.late_chunk_at = self.clock.now + self.delay
            self.disarm_at = self.clock.now + 0.3
            self.last_hb = self.clock.now
            return
        WatchedVehicle._heartbeat(self)

    def _generate(self) -> None:
        if self.late_chunk_at is not None and not self.late_chunk_sent and self.clock.now >= self.late_chunk_at:
            self.late_chunk_sent = True
            self._send(self.vehicle_tx.statustext_encode(6, self.chunks[1].encode("ascii"), 42, 1))
        super()._generate()


@pytest.mark.parametrize("delay", [2.2, 20.0])
def test_r4_p0_2_second_chunk_of_an_arming_notice_late_still_fails(monkeypatch, tmp_path, delay):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=DelayedChunkBriefArmVehicle)
    bench.vehicle.delay = delay
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True and bench.vehicle.armed is False
    assert bench.vehicle.late_chunk_sent  # "motors" arrived during the run
    disarmed = by_id(data)["disarmed"]
    assert disarmed["status"] == FAIL and "Arming motors" in text_of(disarmed)
    assert code == 1 and data["valid_for_flight_signoff"] is False


def test_r4_p0_2_link_joins_a_chunk_that_comes_30_s_later(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)
    vehicle = bench.vehicle
    lnk = link.MavLink("/dev/ttyACM0")
    lnk.wait_heartbeat(5.0)
    first, second = SPLIT_NOTICES["two_chunks"]
    vehicle._send(vehicle.vehicle_tx.statustext_encode(6, first.encode("ascii"), 42, 0))
    lnk.pump(30.0)
    assert lnk.armed_events == []
    vehicle._send(vehicle.vehicle_tx.statustext_encode(6, second.encode("ascii"), 42, 1))
    lnk.pump(0.1)
    assert [what for (_, _, _, what) in lnk.armed_events] == [f"STATUSTEXT {first + second!r}"]
    assert cli.armed_problem(lnk)


def test_r4_p0_2_too_many_unfinished_chunked_texts_latch_a_fault(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path)
    vehicle = bench.vehicle
    lnk = link.MavLink("/dev/ttyACM0")
    lnk.wait_heartbeat(5.0)
    assert lnk.evidence_faults() == []
    for msg_id in range(1, link.MAX_PENDING_CHUNKED_TEXTS + 2):
        vehicle._send(vehicle.vehicle_tx.statustext_encode(6, ("x" * 50).encode("ascii"), msg_id, 0))
    lnk.pump(0.1)
    assert lnk.chunk_overflow == 1
    assert len(lnk.incomplete_texts()) == link.MAX_PENDING_CHUNKED_TEXTS
    faults = lnk.evidence_faults()
    assert faults and "chunked STATUSTEXT" in faults[0]
    assert cli.armed_problem(lnk)  # the RUN and arm gates fail closed


# -----------------------------------------------------------------------------
# R4 P0-3: frames lost to the pre-lock cap never pass silently
# -----------------------------------------------------------------------------


class PreLockFloodVehicle(WatchedVehicle):
    """Before its first heartbeat: `lead` texts, then `flood` informational
    texts. Every heartbeat is disarmed."""

    lead = ["Arming motors"]
    flood = link.PRELOCK_MAX_TEXTS

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.flooded = False

    def _generate(self) -> None:
        if not self.flooded and not self.closed:
            self.flooded = True
            for text in self.lead:
                self.send_text(text)
            for index in range(self.flood):
                self.send_text(f"Info {index}")
        super()._generate()


PRELOCK_FLOODS = {
    # "Arming motors", then 1,024 informational texts: the notice is the oldest
    "arming_then_1024": (["Arming motors"], link.PRELOCK_MAX_TEXTS),
    # no arming notice, but frames of the autopilot were evicted
    "informational_only": ([], link.PRELOCK_MAX_TEXTS + 50),
}


@pytest.mark.parametrize("flood", sorted(PRELOCK_FLOODS))
def test_r4_p0_3_prelock_overflow_of_the_autopilot_is_not_a_signoff(monkeypatch, tmp_path, flood):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=PreLockFloodVehicle)
    bench.vehicle.lead, bench.vehicle.flood = PRELOCK_FLOODS[flood]
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.flooded
    checks_by_id = by_id(data)
    for check_id in ("disarmed", "link", "scripts"):
        assert checks_by_id[check_id]["status"] == FAIL, check_id
        assert "before the first autopilot heartbeat" in text_of(checks_by_id[check_id]), check_id
    if bench.vehicle.lead:
        assert "Arming motors" in text_of(checks_by_id["disarmed"])  # the notice itself was kept
    assert run_prompts(bench.ui) == []
    assert code == 1 and data["valid_for_flight_signoff"] is False


# -----------------------------------------------------------------------------
# R5 P0: out-of-order chunked STATUSTEXT (0 -> 2 -> 1) waits for missing chunks
# -----------------------------------------------------------------------------


class OutOfOrderChunkBriefArmVehicle(SplitNoticeBriefArmVehicle):
    """Sends a 3-chunk arming notice in order 0 -> 2 (short final) -> 1 (delayed
    by 2.2 s). Closing on the short chunk 2 before chunk 1 arrives would miss
    'Arming motors'."""

    delay = 2.2
    chunks = ("x" * 43 + " Arming", " " + "motors" + " " + "y" * 42, "done")

    def __init__(self, clock, params) -> None:
        super().__init__(clock, params)
        self.mid_chunk_at: float | None = None
        self.mid_chunk_sent = False

    def _heartbeat(self) -> None:
        if self.armed and self.disarm_at is None:
            self.ever_armed = True
            self._send(self.vehicle_tx.statustext_encode(6, self.chunks[0].encode("ascii"), 43, 0))
            self._send(self.vehicle_tx.statustext_encode(6, self.chunks[2].encode("ascii"), 43, 2))
            self.mid_chunk_at = self.clock.now + self.delay
            self.disarm_at = self.clock.now + 0.3
            self.last_hb = self.clock.now
            return
        WatchedVehicle._heartbeat(self)

    def _generate(self) -> None:
        if self.mid_chunk_at is not None and not self.mid_chunk_sent and self.clock.now >= self.mid_chunk_at:
            self.mid_chunk_sent = True
            self._send(self.vehicle_tx.statustext_encode(6, self.chunks[1].encode("ascii"), 43, 1))
        super()._generate()


def test_r5_p0_out_of_order_chunks_wait_for_contiguous_sequence(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=OutOfOrderChunkBriefArmVehicle)
    code, data = bench.run("--opendroneid", "--interactive")
    assert bench.vehicle.ever_armed is True and bench.vehicle.armed is False
    assert bench.vehicle.mid_chunk_sent is True
    disarmed = by_id(data)["disarmed"]
    assert disarmed["status"] == FAIL and "Arming motors" in text_of(disarmed)
    assert code == 1 and data["valid_for_flight_signoff"] is False
