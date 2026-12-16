"""Regression tests for the blind GPT-6.3 Astra review of the bench sign-off
(P0, P1-2 to P1-11). Each test names the finding and reproduces the exact
counterexample of the review. The CLI tests run the real tool against
tests/fake_vehicle.py with virtual time; the Lua tests run the scripts in
tests/lua_sim.py.

Every test in this file fails on the tool before the fix (4b28192) and
passes after it, except where its docstring says "guard": a guard checks
that the fix did not break the normal case.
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

    def _heartbeat(self) -> None:
        if self.armed:
            self.ever_armed = True
        super()._heartbeat()

    def _from_ground(self, message) -> None:
        super()._from_ground(message)
        if message.get_type() == "RC_CHANNELS_OVERRIDE":
            for channel, pwm in self.override.items():
                self.override_max[channel] = max(pwm, self.override_max.get(channel, 0))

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
