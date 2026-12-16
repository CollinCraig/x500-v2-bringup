"""Regression tests for the bench sign-off safety findings (P1-4 to P1-9,
P2-11, P2-12). Each test names the finding it covers. The CLI tests run the
real tool against tests/fake_vehicle.py with virtual time.

Every test in this file fails on the tool before the fix (52b6375) and
passes after it, except where a test says it guards against an over-fix.
"""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest

from fake_vehicle import CALIBRATED, SITL_PARAMS, FakeVehicle, Operator, VirtualClock
from preflight_cli import checks, cli, link, rc
from preflight_cli.checks import FAIL, PASS, WARN
from preflight_cli.link import MAV
from preflight_cli.profiles import load_profile

REPO = Path(__file__).resolve().parent.parent
PARAMS = REPO / "params"
SIM_PARAMS = SITL_PARAMS  # the SITL fingerprint (Astra P1-9 made two SIM_* names too little)
LOOPBACK = "tcp:127.0.0.1:5760"


def vehicle_params(battery="zeee", env="outdoor", odid=True, params_dir=None) -> dict[str, float]:
    profile = load_profile(battery, env, odid, params_dir)
    params = {name: entry.value for name, entry in profile.expected.items()}
    params.update(CALIBRATED)
    return params


class Bench:
    def __init__(self, monkeypatch, tmp_path, params=None, vehicle_cls=FakeVehicle) -> None:
        self.clock = VirtualClock()
        self.vehicle = vehicle_cls(self.clock, params if params is not None else vehicle_params())
        self.out_dir = tmp_path / "signoffs"
        self.monkeypatch = monkeypatch
        monkeypatch.setattr(link, "time", self.clock)
        monkeypatch.setattr(cli, "time", self.clock)
        monkeypatch.setattr(link.mavutil, "mavlink_connection", lambda device, **kwargs: self.vehicle)

    def before_ekf(self, hook) -> None:
        """Run hook(vehicle, link) just before the EKF step, in the middle of a run."""
        real = cli.step_ekf

        def wrapped(lnk, *args, **kwargs):
            hook(self.vehicle, lnk)
            return real(lnk, *args, **kwargs)

        self.monkeypatch.setattr(cli, "step_ekf", wrapped)

    def run(self, *extra, connect="/dev/ttyACM0", battery="zeee", env="outdoor", ui=None):
        argv = ["--connect", connect, "--battery", battery, "--env", env, "--out-dir", str(self.out_dir), *extra]
        self.ui = ui or Operator(self.vehicle, env=env)
        code = cli.run(cli.build_parser().parse_args(argv), ui=self.ui)
        reports = sorted(self.out_dir.glob("bench-signoff-*.json")) if self.out_dir.is_dir() else []
        data = json.loads(reports[-1].read_text(encoding="utf-8")) if reports else None
        return code, data

    def markdown(self) -> str:
        return sorted(self.out_dir.glob("bench-signoff-*.md"))[-1].read_text(encoding="utf-8")


@pytest.fixture
def bench(monkeypatch, tmp_path) -> Bench:
    return Bench(monkeypatch, tmp_path)


def by_id(data: dict) -> dict[str, dict]:
    return {check["id"]: check for check in data["checks"]}


def inject(vehicle: FakeVehicle, sysid: int, compid: int, message) -> None:
    """Put a frame from another MAVLink sender on the link."""
    other = MAV.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    for parsed in vehicle.to_ground.parse_buffer(message.pack(other)) or []:
        vehicle.queue.append(parsed)


# =============================================================================
# P1-4: --sitl must prove a simulator and confirmed props-off before any override
# =============================================================================


def test_p1_4_simulator_mode_is_refused_on_a_loopback_vehicle_without_sim_parameters(bench):
    # a real autopilot behind MAVProxy on 127.0.0.1 looks like SITL by address alone
    code, data = bench.run("--opendroneid", "--sitl", connect="udpin:127.0.0.1:14550")
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0
    assert bench.vehicle.armed is False
    assert code == 3 and data is None
    assert "no SIM_* parameters" in bench.ui.output()


def test_p1_4_simulator_mode_without_props_off_confirmation_sends_no_override(bench):
    bench.vehicle.params.update(SIM_PARAMS)
    code, data = bench.run("--opendroneid", "--sitl", connect=LOOPBACK, ui=Operator(bench.vehicle, answer="yes"))
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0
    assert code == 3 and data is None
    assert len(bench.ui.questions) == 1 and "PROPS OFF" in bench.ui.questions[0]
    assert "propellers were not confirmed off" in bench.ui.output()


def test_p1_4_simulator_mode_with_typed_props_off_runs_on_a_simulator(bench):
    bench.vehicle.tx_on = False
    bench.vehicle.params.update(SIM_PARAMS)
    code, data = bench.run("--opendroneid", "--sitl", connect=LOOPBACK)
    assert len(bench.ui.questions) == 1 and "PROPS OFF" in bench.ui.questions[0]
    assert code == 0 and by_id(data)["rc_switches"]["status"] == PASS
    assert data["valid_for_flight_signoff"] is False


def test_p1_4_props_off_flag_does_not_replace_the_sim_parameter_proof(bench):
    bench.vehicle.tx_on = False
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK)
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0
    assert code == 3 and data is None


def test_p1_4_props_off_flag_on_a_simulator_needs_no_prompt(bench):
    bench.vehicle.tx_on = False
    bench.vehicle.params.update(SIM_PARAMS)
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect=LOOPBACK, ui=Operator(bench.vehicle, answer="no"))
    assert code == 0 and bench.ui.questions == []
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] > 50


# =============================================================================
# P1-5: a silent link never signs off on cached telemetry
# =============================================================================


def link_dies(vehicle: FakeVehicle, lnk) -> None:
    """The vehicle goes bad AND the cable is pulled before the EKF step."""
    vehicle.ekf_flags = 1024  # EKF uninitialized
    vehicle.unhealthy = 0x20 | 0x04
    vehicle.prearm_texts = ["PreArm: Compass not healthy"]
    vehicle.fence_breach = 1
    vehicle.voltage = 11.0
    vehicle.closed = True
    vehicle.queue.clear()
    vehicle.write = lambda data: None


def test_p1_5_link_silent_from_the_ekf_step_is_not_signed_off(bench):
    bench.vehicle.prearm_texts = []  # flight line: ready to arm before the link dies
    bench.before_ekf(link_dies)
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "5")
    assert code == 1 and data["verdict"] == "FAIL"
    assert data["valid_for_flight_signoff"] is False
    results = by_id(data)
    for key in ("ekf", "prearm", "battery"):
        assert results[key]["status"] == FAIL, key
        assert results[key]["summary"].startswith("no fresh"), key
    assert results["fence"]["status"] == FAIL
    assert any("no fresh FENCE_STATUS" in d for d in results["fence"]["details"])
    assert results["link"]["status"] == FAIL and results["scripts"]["status"] == FAIL


def test_p1_5_one_stream_stopping_is_not_hidden_by_its_cached_copy(bench):
    """Heartbeats keep coming, but EKF_STATUS_REPORT stops after a good copy."""

    def ekf_stops(vehicle, lnk):
        vehicle.ekf_flags = 1024
        real_stream = vehicle._stream
        vehicle._stream = lambda msg_id: None if msg_id == MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT else real_stream(msg_id)

    bench.before_ekf(ekf_stops)
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "5")
    results = by_id(data)
    assert code == 1 and results["ekf"]["status"] == FAIL
    assert results["ekf"]["summary"] == "no fresh EKF_STATUS_REPORT: link silent"
    assert results["link"]["status"] == PASS


# =============================================================================
# P1-6: --skip-rc-loss is recorded and blocks the sign-off
# (the CLI case is in test_cli_offline.py: test_skip_rc_loss_is_recorded_and_blocks_the_signoff)
# =============================================================================


@pytest.mark.parametrize("extra, reason", [
    (["--non-interactive"], "not run: non-interactive mode, run again with --interactive"),
    (["--interactive", "--skip-rc-loss"], "not run: --skip-rc-loss"),
])
def test_p1_6_rc_loss_row_is_always_in_the_report(bench, extra, reason):
    code, data = bench.run("--opendroneid", *extra)
    assert code == 2 and data["valid_for_flight_signoff"] is False
    rc_loss = by_id(data)["rc_loss"]
    assert rc_loss["status"] == "SKIP" and rc_loss["summary"] == reason
    assert any(b.startswith("not done:") and "rc_loss" in b for b in data["signoff_blockers"])


# =============================================================================
# P1-7: a custom profile that weakens a safety setting cannot sign off
# =============================================================================


def doctored_params(tmp_path: Path, edits: dict[str, list[tuple[str, str]]]) -> Path:
    target = tmp_path / "params"
    shutil.copytree(PARAMS, target)
    for name, pairs in edits.items():
        path = target / name
        text = path.read_text(encoding="utf-8")
        for old, new in pairs:
            assert old in text, (name, old)
            text = text.replace(old, new)
        path.write_text(text, encoding="utf-8", newline="\n")
    return target


WEAKENING = {
    "x500_v2_base.param": [
        ("FENCE_ACTION,1", "FENCE_ACTION,0"), ("WDG_TIMEOUT_MS,1500", "WDG_TIMEOUT_MS,10000"),
        ("WDG_ACT_MODE,5", "WDG_ACT_MODE,4"), ("FS_GCS_TIMEOUT,5", "FS_GCS_TIMEOUT,120"),
    ],
    "env_outdoor_dbrca.param": [("FENCE_ACTION,1", "FENCE_ACTION,0"), ("WDG_ACT_MODE,5", "WDG_ACT_MODE,4")],
}


def test_p1_7_weakened_params_dir_fails_the_signoff(monkeypatch, tmp_path):
    doctored = doctored_params(tmp_path, WEAKENING)
    bench = Bench(monkeypatch, tmp_path, vehicle_params(params_dir=doctored))
    code, data = bench.run("--opendroneid", "--interactive", "--params-dir", str(doctored))
    assert code == 1 and data["verdict"] == "FAIL" and data["valid_for_flight_signoff"] is False
    profile = by_id(data)["profile"]
    assert profile["status"] == FAIL
    named = " ".join(profile["details"])
    for name in ("FENCE_ACTION", "WDG_TIMEOUT_MS", "WDG_ACT_MODE", "FS_GCS_TIMEOUT"):
        assert name in named
    assert data["profile"]["overrides"] == [f"--params-dir {doctored}"]
    assert "Not valid as a flight sign-off" in bench.markdown()


def test_p1_7_weakened_profile_base_fails_the_signoff(monkeypatch, tmp_path):
    doctored = doctored_params(tmp_path, {"x500_v2_base.param": [("FS_GCS_TIMEOUT,5", "FS_GCS_TIMEOUT,120")]})
    params = vehicle_params()
    params["FS_GCS_TIMEOUT"] = 120
    bench = Bench(monkeypatch, tmp_path, params)
    code, data = bench.run("--opendroneid", "--interactive", "--profile-base", str(doctored / "x500_v2_base.param"))
    assert code == 1 and data["valid_for_flight_signoff"] is False
    profile = by_id(data)["profile"]
    assert profile["status"] == FAIL
    assert profile["data"]["weakened"] == [
        "FS_GCS_TIMEOUT: 120 in x500_v2_base.param, must be above 0 and at most the canonical 5",
    ]


def test_p1_7_unchanged_custom_profile_is_flagged_and_not_a_signoff(monkeypatch, tmp_path):
    copy = doctored_params(tmp_path, {})
    bench = Bench(monkeypatch, tmp_path, vehicle_params(params_dir=copy))
    code, data = bench.run("--opendroneid", "--interactive", "--params-dir", str(copy))
    assert data["valid_for_flight_signoff"] is False
    profile = by_id(data)["profile"]
    assert profile["status"] == WARN and profile["summary"] == "custom profile, not a flight sign-off"
    assert f"custom profile: --params-dir {copy}" in data["signoff_blockers"]


def test_p1_7_stricter_custom_profile_is_not_called_weaker():
    from preflight_cli.integrity import weakened_settings
    from preflight_cli.params import merge_profiles

    canonical = merge_profiles(load_profile("zeee", "outdoor", True).files)
    stricter = dict(canonical)
    for name, value in {
        "FENCE_ALT_MAX": 30, "FENCE_RADIUS": 40, "FENCE_MARGIN": 5, "FS_GCS_TIMEOUT": 3,
        "BATT_LOW_VOLT": 15.0, "WDG_TIMEOUT_MS": 1000, "SBG_WARN_PCT": 30, "FENCE_TYPE": 7,
    }.items():
        stricter[name] = canonical[name].__class__(**{**canonical[name].__dict__, "value": float(value)})
    assert weakened_settings(canonical, stricter) == []
    weaker = dict(canonical)
    for name, value in {"FENCE_ALT_MAX": 120, "BATT_LOW_VOLT": 13.0, "FENCE_TYPE": 1, "SBG_ACTION": 0}.items():
        weaker[name] = canonical[name].__class__(**{**canonical[name].__dict__, "value": float(value)})
    del weaker["FS_THR_ENABLE"]
    names = sorted(change.name for change in weakened_settings(canonical, weaker))
    expected = ["BATT_LOW_VOLT", "FENCE_ALT_MAX", "FENCE_TYPE", "FS_THR_ENABLE"]
    if canonical["SBG_ACTION"].value > 0:
        expected.append("SBG_ACTION")
    assert names == sorted(expected)


def test_p1_7_file_in_params_edited_after_the_manifest_fails(tmp_path):
    from preflight_cli import integrity

    copy = doctored_params(tmp_path, {"x500_v2_base.param": [("FS_GCS_TIMEOUT,5", "FS_GCS_TIMEOUT,120")]})
    profile = load_profile("zeee", "outdoor", True, copy)
    result = integrity.check_profile_integrity(profile, [], copy)
    assert result.status == FAIL
    assert result.details == [
        "profile file x500_v2_base.param differs from params/MANIFEST.sha256: edited after the manifest was written",
    ]
    clean = integrity.check_profile_integrity(load_profile("zeee", "outdoor", True), [])
    assert clean.status == PASS


def test_p1_7_manifest_is_current_and_safety_rules_name_real_settings():
    from preflight_cli import integrity

    assert (PARAMS / integrity.MANIFEST_NAME).read_text(encoding="utf-8") == integrity.manifest_text(PARAMS)
    profile_names: set[str] = set()
    for battery in ("zeee", "auline"):
        for env in ("outdoor", "indoor"):
            profile_names |= set(load_profile(battery, env, True).expected)
    assert sorted(set(integrity.SAFETY_RULES) - profile_names) == []


# =============================================================================
# P1-8: a Lua script fault or a stopped script fails the sign-off
# =============================================================================


@pytest.mark.parametrize("text", [
    # one STATUSTEXT carries at most 50 characters
    "SBG: internal error: attempt to compare nil",
    "WDG: internal error: bad argument #1",
    "Lua: companion_watchdog.lua:120: index a nil value",
    "Scripting: out of memory",
])
def test_p1_8_script_fault_statustext_fails_the_signoff(bench, text):
    bench.before_ekf(lambda vehicle, lnk: vehicle.send_text(text, 3))
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1 and data["verdict"] == "FAIL"
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL and text in scripts["details"]


@pytest.mark.parametrize("counter, script", [("WDG_ALIVE", "companion_watchdog.lua"), ("SBG_ALIVE", "smart_battery_guard.lua")])
def test_p1_8_script_that_never_runs_fails_the_signoff(bench, counter, script):
    bench.vehicle.scripts_alive[counter] = False
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1 and data["verdict"] == "FAIL"
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL
    assert any(script in d for d in scripts["details"])


def test_p1_8_script_that_stops_mid_run_fails_the_signoff(bench):
    bench.before_ekf(lambda vehicle, lnk: vehicle.scripts_alive.update(SBG_ALIVE=False))
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1 and data["verdict"] == "FAIL"
    scripts = by_id(data)["scripts"]
    assert scripts["status"] == FAIL
    assert any(d.startswith("SBG_ALIVE stopped") for d in scripts["details"])


# =============================================================================
# P1-9: only the locked autopilot (system and component) feeds the checks
# =============================================================================


class SpoofedParams(FakeVehicle):
    """The vehicle has FENCE_ACTION 0. Another sender answers the parameter
    download with FENCE_ACTION 1."""

    sender = (42, 1)

    def _from_ground(self, message):
        super()._from_ground(message)
        if message.get_type() == "PARAM_REQUEST_LIST":
            sysid, compid = self.sender
            answer = self.vehicle_tx.param_value_encode(b"FENCE_ACTION", 1.0, MAV.MAV_PARAM_TYPE_REAL32, len(self.params), 0)
            inject(self, sysid, compid, answer)


class CompanionSpoofedParams(SpoofedParams):
    sender = (1, 191)  # same system ID, the companion computer


@pytest.mark.parametrize("vehicle_cls", [SpoofedParams, CompanionSpoofedParams], ids=["system 42", "component 191"])
def test_p1_9_param_value_from_another_sender_cannot_mask_a_mismatch(monkeypatch, tmp_path, vehicle_cls):
    params = vehicle_params()
    params["FENCE_ACTION"] = 0.0
    bench = Bench(monkeypatch, tmp_path, params, vehicle_cls)
    code, data = bench.run("--opendroneid", "--interactive")
    results = by_id(data)
    assert code == 1 and results["params"]["status"] == FAIL
    assert any(d.startswith("FENCE_ACTION: vehicle 0") for d in results["params"]["details"])
    sysid, compid = vehicle_cls.sender
    assert any(f"{sysid}/{compid}" in note for note in data["notes"])


class SpoofedStatus(FakeVehicle):
    """A second autopilot-like sender (system 42) reports a full battery
    right after every real SYS_STATUS."""

    def _stream(self, msg_id):
        super()._stream(msg_id)
        if msg_id == MAV.MAVLINK_MSG_ID_SYS_STATUS:
            inject(self, 42, 1, self.vehicle_tx.sys_status_encode(
                self.present, self.enabled, self.present, 250, 16700, 30, 95, 0, 0, 0, 0, 0, 0))


def test_p1_9_sys_status_from_another_system_cannot_mask_a_low_pack(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_cls=SpoofedStatus)
    bench.vehicle.voltage = 14.2
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1 and by_id(data)["battery"]["status"] == FAIL


def test_p1_9_companion_heartbeat_is_not_taken_for_the_autopilot():
    from preflight_cli.link import is_autopilot_heartbeat

    tx = MAV.MAVLink(None, srcSystem=1, srcComponent=1)
    rx = MAV.MAVLink(None)

    def heartbeat(mav_type, autopilot, sysid=1, compid=1):
        sender = MAV.MAVLink(None, srcSystem=sysid, srcComponent=compid)
        return rx.parse_buffer(tx.heartbeat_encode(mav_type, autopilot, 0, 0, 0).pack(sender))[0]

    assert is_autopilot_heartbeat(heartbeat(MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA))
    assert not is_autopilot_heartbeat(heartbeat(MAV.MAV_TYPE_ONBOARD_CONTROLLER, MAV.MAV_AUTOPILOT_INVALID, compid=191))
    assert not is_autopilot_heartbeat(heartbeat(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, sysid=255, compid=190))
    assert not is_autopilot_heartbeat(heartbeat(MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, compid=191))


# =============================================================================
# P2-11: RC from overrides, parameters changed mid-run, lost pre-arm texts
# =============================================================================


class JoystickOperator(Operator):
    """No receiver: every switch move is a MAVLink RC override from another ground station."""

    def say(self, text=""):
        self.lines.append(text)
        if not text.startswith("  -> "):
            return
        prompt = text[5:]
        if prompt == "Switch the transmitter OFF":
            self.saved, self.vehicle.override = dict(self.vehicle.override), {}
        elif prompt == "Switch the transmitter ON":
            self.vehicle.override = self.saved
        else:
            step = next(s for s in self.plan if s.prompt == prompt)
            self.vehicle.override[step.channel] = step.target_pwm()


def test_p2_11_rc_from_overrides_only_fails_on_a_real_vehicle(bench):
    bench.vehicle.tx_on = False
    bench.vehicle.override = dict(bench.vehicle.transmitter)
    bench.vehicle.override_time = 1e18  # the other ground station keeps overriding
    code, data = bench.run("--opendroneid", "--interactive", ui=JoystickOperator(bench.vehicle))
    rc_link = by_id(data)["rc_link"]
    assert code == 1 and rc_link["status"] == FAIL
    assert "not from the receiver" in rc_link["details"][0]


def test_p2_11_parameter_changed_during_the_run_fails(bench):
    def other_gcs_writes(vehicle, lnk):
        for name, value in (("FENCE_ACTION", 0.0), ("WDG_TIMEOUT_MS", 10000.0)):
            vehicle.params[name] = value
            vehicle._send(vehicle.vehicle_tx.param_value_encode(name.encode(), value, MAV.MAV_PARAM_TYPE_REAL32, len(vehicle.params), 0))

    bench.before_ekf(other_gcs_writes)
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1 and data["verdict"] == "FAIL"
    final = by_id(data)["params_final"]
    assert final["status"] == FAIL
    assert final["data"]["changed"] == ["FENCE_ACTION", "WDG_TIMEOUT_MS"]
    assert final["data"]["new_mismatches"] == ["FENCE_ACTION", "WDG_TIMEOUT_MS"]


def test_p2_11_lost_prearm_texts_are_not_read_as_safety_switch_only(bench):
    """The pre-arm bit is bad for a second reason, and the link loses its texts
    after the first cycle (ArduPilot repeats them, a lossy radio drops them)."""
    bench.vehicle.prearm_texts = ["PreArm: Safety Switch", "PreArm: Compass not calibrated"]
    original = bench.vehicle.send_text
    sent = {"cycles": 0}

    def lossy(text, severity=6):
        if text.startswith("PreArm:"):
            if text == "PreArm: Safety Switch":
                sent["cycles"] += 1
            if text != "PreArm: Safety Switch" or sent["cycles"] > 1:
                return  # only the very first safety switch text gets through
        original(text, severity)

    bench.vehicle.send_text = lossy
    code, data = bench.run("--opendroneid", "--interactive")
    prearm = by_id(data)["prearm"]
    assert code == 1 and prearm["status"] == FAIL
    assert prearm["summary"] == "pre-arm reasons incomplete"


def test_p2_11_prearm_cycles_unit():
    present = enabled = checks.SYS_STATUS_PREARM | 0x1
    health = 0x1  # pre-arm bit not healthy
    safety = ["PreArm: Safety Switch"]
    ok = checks.check_prearm(present, enabled, health, safety + safety, [safety, safety])
    assert ok.status == WARN
    lost = checks.check_prearm(present, enabled, health, safety, [safety, []])
    assert lost.status == FAIL and lost.summary == "pre-arm reasons incomplete"


# =============================================================================
# P2-12: indoor profile never selects RTL, and its RTL altitude fits the cage
# =============================================================================


def test_p2_12_indoor_profile_has_land_on_position_5_and_a_cage_rtl_altitude():
    for battery in ("zeee", "auline"):
        indoor = load_profile(battery, "indoor", False).expected
        assert indoor["FLTMODE5"].value == 9  # LAND
        assert indoor["RTL_ALT_M"].value == pytest.approx(0.3)
        assert checks.check_failsafes({n: e.value for n, e in indoor.items()}, "indoor").status == PASS
    outdoor = load_profile("zeee", "outdoor", True).expected
    assert outdoor["FLTMODE5"].value == 6  # RTL stays outdoors


def test_p2_12_indoor_rtl_flight_mode_fails_the_failsafe_check():
    params = vehicle_params("auline", "indoor", odid=False)
    params["FLTMODE5"] = 6
    result = checks.check_failsafes(params, "indoor")
    assert result.status == FAIL
    assert any("select RTL" in d for d in result.details)
    params["FLTMODE5"] = 21  # SMART_RTL needs GPS too
    assert checks.check_failsafes(params, "indoor").status == FAIL


def test_p2_12_indoor_rtl_altitude_above_the_cage_fails_the_fence_check():
    params = vehicle_params("auline", "indoor", odid=False)
    assert checks.check_fence(params, "indoor", 0).status == PASS
    params["RTL_ALT_M"] = 15
    result = checks.check_fence(params, "indoor", 0)
    assert result.status == FAIL
    assert any("indoor height limit" in d for d in result.details)


def test_p2_12_indoor_switch_test_expects_land_on_position_5():
    params = vehicle_params("auline", "indoor", odid=False)
    assert rc.read_rc_mapping(params, "indoor").ok
    params["FLTMODE5"] = 6
    mapping = rc.read_rc_mapping(params, "indoor")
    assert not mapping.ok
