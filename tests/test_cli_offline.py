"""End-to-end tests of the preflight CLI against a simulated vehicle
(tests/fake_vehicle.py). Real MAVLink frames, virtual time, no hardware.

The interactive mode needs a person at the transmitter, so SITL cannot test
it. Here a scripted operator follows the prompts of the tool.
"""

from __future__ import annotations

import json

import pytest

from fake_vehicle import (
    CALIBRATED,
    EKF_INDOOR_READY,
    EKF_NO_POSITION,
    SITL_PARAMS,
    FakeVehicle,
    Operator,
    VirtualClock,
)
from preflight_cli import cli, link
from preflight_cli.link import MAV, LinkError, is_loopback, normalise_connect_string
from preflight_cli.profiles import load_profile


# The SITL fingerprint (see fake_vehicle.SITL_PARAMS).
SIM_PARAMS = SITL_PARAMS


def vehicle_params(battery: str = "zeee", env: str = "outdoor", odid: bool = True) -> dict[str, float]:
    params = {name: entry.value for name, entry in load_profile(battery, env, odid).expected.items()}
    params.update(CALIBRATED)
    return params


class Bench:
    """One simulated vehicle, one virtual clock, one CLI run."""

    def __init__(self, monkeypatch, tmp_path, params: dict[str, float] | None = None) -> None:
        self.clock = VirtualClock()
        self.vehicle = FakeVehicle(self.clock, params if params is not None else vehicle_params())
        self.out_dir = tmp_path / "signoffs"
        self.connect_calls: list[str] = []
        monkeypatch.setattr(link, "time", self.clock)
        monkeypatch.setattr(cli, "time", self.clock)

        def fake_connection(device, **kwargs):
            self.connect_calls.append(device)
            return self.vehicle

        monkeypatch.setattr(link.mavutil, "mavlink_connection", fake_connection)

    def run(self, *extra: str, connect: str = "/dev/ttyACM0", battery: str = "zeee", env: str = "outdoor", ui=None) -> tuple[int, dict | None]:
        argv = ["--connect", connect, "--battery", battery, "--env", env, "--out-dir", str(self.out_dir), *extra]
        self.ui = ui or Operator(self.vehicle, env=env)
        code = cli.run(cli.build_parser().parse_args(argv), ui=self.ui)
        reports = sorted(self.out_dir.glob("bench-signoff-*.json")) if self.out_dir.is_dir() else []
        data = json.loads(reports[-1].read_text(encoding="utf-8")) if reports else None
        return code, data


@pytest.fixture
def bench(monkeypatch, tmp_path) -> Bench:
    return Bench(monkeypatch, tmp_path)


def by_id(data: dict) -> dict[str, dict]:
    return {check["id"]: check for check in data["checks"]}


# -- interactive mode ---------------------------------------------------------


def test_interactive_full_pass_writes_both_reports(bench):
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 0
    assert data["verdict"] == "PASS" and data["mode"] == "interactive"
    assert data["valid_for_flight_signoff"] is True
    checks = by_id(data)
    assert [c["id"] for c in data["checks"]] == [
        "profile", "firmware", "params", "calibration", "mtf_range", "mtf_flow", "rc_link", "rc_switches", "rc_loss",
        "ekf", "prearm", "fence", "failsafes", "scripts", "battery", "params_final", "link", "disarmed",
    ]
    assert [c["id"] for c in data["checks"]] == cli.REQUIRED_CHECKS
    assert data["signoff_blockers"] == []
    assert checks["profile"]["status"] == "PASS"
    assert checks["firmware"]["summary"] == "ArduCopter 4.7.2-official (fb773567)"
    assert checks["params"]["summary"] == "172 of 172 profile parameters match"
    assert checks["rc_link"]["summary"] == "16 channels, RSSI 200"
    assert checks["rc_switches"]["summary"] == "13 of 13 switch positions verified"
    assert checks["rc_loss"]["status"] == "PASS"
    assert checks["prearm"]["status"] == "WARN"  # only the safety switch
    assert data["counts"] == {"PASS": 17, "WARN": 1, "FAIL": 0, "SKIP": 0}
    md_files = sorted(bench.out_dir.glob("bench-signoff-*-zeee-outdoor.md"))
    json_files = sorted(bench.out_dir.glob("bench-signoff-*-zeee-outdoor.json"))
    assert len(md_files) == 1 and len(json_files) == 1
    assert "**Verdict: PASS**" in md_files[0].read_text(encoding="utf-8")


def test_interactive_switch_steps_are_recorded(bench):
    _, data = bench.run("--opendroneid", "--interactive")
    steps = by_id(data)["rc_switches"]["data"]["steps"]
    assert [s["key"] for s in steps] == [
        "arm_low", "estop_low", "ekf_low",
        "mode_1", "mode_2", "mode_3", "mode_4", "mode_5", "mode_6", "mode_home",
        "ekf_mid", "ekf_back", "estop_high", "arm_high", "arm_back", "estop_back",
    ]
    assert all(s["status"] == "PASS" for s in steps)
    assert [s["pwm"] for s in steps if s["key"].startswith("mode_")][:6] == [1165, 1295, 1425, 1555, 1685, 1815]
    assert bench.vehicle.armed is False


def test_tool_is_read_only_outside_simulator_mode(bench):
    """On a real vehicle the tool never sets a parameter, never sends an RC
    override and never sends an arm command. PARAM_REQUEST_READ is the
    end-of-run re-read of the safety settings (a read request). TIMESYNC is
    the challenge of the RC loss test and of the end of the run: ArduPilot
    only echoes it, nothing on the vehicle changes."""
    bench.run("--opendroneid", "--interactive")
    sent = bench.vehicle.sent_types
    assert set(sent) == {"HEARTBEAT", "COMMAND_LONG", "PARAM_REQUEST_LIST", "PARAM_REQUEST_READ", "TIMESYNC"}
    assert set(bench.vehicle.commands) == {
        MAV.MAV_CMD_SET_MESSAGE_INTERVAL, MAV.MAV_CMD_REQUEST_MESSAGE, MAV.MAV_CMD_RUN_PREARM_CHECKS,
    }
    assert sent["RC_CHANNELS_OVERRIDE"] == 0 and sent["PARAM_SET"] == 0


def test_interactive_needs_the_props_off_confirmation(bench):
    code, data = bench.run("--opendroneid", "--interactive", ui=Operator(bench.vehicle, answer="yes"))
    assert code == 2 and data["verdict"] == "INCOMPLETE"
    assert by_id(data)["rc_switches"]["status"] == "SKIP"
    assert "PROPS OFF" in bench.ui.questions[0]
    assert bench.vehicle.transmitter[5] == 988  # no switch was moved


def test_interactive_wrong_mix_value_fails_that_position(bench):
    # position 3 of the mode switch sends 1300 us, which is the band of position 2
    operator = Operator(bench.vehicle, mistakes={"mode_3": 1300})
    code, data = bench.run("--opendroneid", "--interactive", "--step-timeout", "5", ui=operator)
    assert code == 1
    switches = by_id(data)["rc_switches"]
    assert switches["status"] == "FAIL"
    assert switches["summary"] == "12 of 13 switch positions verified"
    assert any(d.startswith("mode_3: FAIL: position not reached, last value 1300 us") for d in switches["details"])


def test_interactive_value_near_a_band_edge_is_a_warning(bench):
    operator = Operator(bench.vehicle, mistakes={"mode_2": 1240})
    code, data = bench.run("--opendroneid", "--interactive", ui=operator)
    switches = by_id(data)["rc_switches"]
    assert code == 0 and switches["status"] == "WARN"
    assert any("mode_2: WARN: 1240 us is only 9 us from the band edge" in d for d in switches["details"])


def test_interactive_switch_not_moved_times_out(bench):
    operator = Operator(bench.vehicle, mistakes={"estop_high": None})
    code, data = bench.run("--opendroneid", "--interactive", "--step-timeout", "5", ui=operator)
    assert code == 1
    assert any(d.startswith("estop_high: FAIL") for d in by_id(data)["rc_switches"]["details"])


def test_arming_with_the_emergency_stop_on_is_a_failure(bench):
    bench.vehicle.estop_interlock = False
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1
    details = by_id(data)["rc_switches"]["details"]
    assert any("the vehicle ARMED with the emergency stop on" in d for d in details)


def test_missing_ekf_source_text_is_a_failure(bench):
    bench.vehicle.params["RC8_OPTION"] = 90
    # the switch moves, but the autopilot never confirms the source change
    original = bench.vehicle.send_text
    bench.vehicle.send_text = lambda text, severity=6: None if text.startswith("Using EKF") else original(text, severity)
    code, data = bench.run("--opendroneid", "--interactive")
    assert code == 1
    assert any("no STATUSTEXT 'Using EKF Source Set 2'" in d for d in by_id(data)["rc_switches"]["details"])


def test_mode_refused_on_the_bench_is_a_warning_not_a_failure(bench):
    bench.vehicle.refuse_modes = {5, 4, 6}  # LOITER, GUIDED, RTL need a position
    code, data = bench.run("--opendroneid", "--interactive")
    switches = by_id(data)["rc_switches"]
    assert code == 0 and switches["status"] == "WARN"
    assert sum("normal on a bench without a position estimate" in d for d in switches["details"]) == 3


def test_receiver_that_holds_values_fails_the_rc_loss_test(bench):
    bench.vehicle.receiver_holds_last_values = True
    code, data = bench.run("--opendroneid", "--interactive", "--step-timeout", "5")
    rc_loss = by_id(data)["rc_loss"]
    assert code == 1 and rc_loss["status"] == "FAIL"
    assert "No Pulses" in rc_loss["details"][0]


def test_skip_rc_loss_is_recorded_and_blocks_the_signoff(bench):
    """P1-6: the skip is a NOT DONE row, a note, and an INCOMPLETE report."""
    code, data = bench.run("--opendroneid", "--interactive", "--skip-rc-loss")
    assert code == 2 and data["verdict"] == "INCOMPLETE"
    rc_loss = by_id(data)["rc_loss"]
    assert rc_loss["status"] == "SKIP" and rc_loss["summary"] == "not run: --skip-rc-loss"
    assert data["valid_for_flight_signoff"] is False
    assert "not done: rc_loss" in data["signoff_blockers"]
    assert any("--skip-rc-loss" in note for note in data["notes"])
    md = sorted(bench.out_dir.glob("bench-signoff-*.md"))[-1].read_text(encoding="utf-8")
    assert "| RC loss detection (transmitter off) | NOT DONE | not run: --skip-rc-loss |" in md
    assert "Not valid as a flight sign-off" in md


# -- non-interactive mode -----------------------------------------------------


def test_non_interactive_is_incomplete_and_names_the_switch_positions(bench):
    code, data = bench.run("--opendroneid", "--non-interactive")
    assert code == 2 and data["verdict"] == "INCOMPLETE"
    switches = by_id(data)["rc_switches"]
    assert switches["status"] == "SKIP"
    assert "CH6 (flight mode): 1165 us, position 1" in switches["details"]
    assert "CH5 (arm): 988 us, position low" in switches["details"]
    assert bench.ui.questions == []
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] == 0


def test_default_mode_is_non_interactive(bench):
    code, data = bench.run("--opendroneid")
    assert code == 2 and data["mode"] == "non-interactive"


def test_transmitter_off_fails_the_rc_link(bench):
    bench.vehicle.tx_on = False
    code, data = bench.run("--opendroneid", "--non-interactive")
    checks = by_id(data)
    assert code == 1
    assert checks["rc_link"]["status"] == "FAIL" and checks["rc_link"]["summary"] == "no RC input"
    assert checks["rc_switches"]["status"] == "FAIL"


def test_wrong_switch_mapping_is_reported(bench):
    bench.vehicle.params["RC7_OPTION"] = 0
    code, data = bench.run("--opendroneid", "--non-interactive")
    switches = by_id(data)["rc_switches"]
    assert code == 1 and switches["summary"] == "switch mapping is wrong"
    assert any("Motor Emergency Stop" in d for d in switches["details"])


# -- parameter, sensor and state faults --------------------------------------


def test_parameter_difference_fails_and_is_named(bench):
    bench.vehicle.params["FENCE_RADIUS"] = 80
    code, data = bench.run("--opendroneid", "--non-interactive")
    params = by_id(data)["params"]
    assert code == 1 and params["status"] == "FAIL"
    assert params["details"] == ["FENCE_RADIUS: vehicle 80, profile 60 (env_outdoor_dbrca.param)"]


def test_firmware_without_opendroneid_is_named(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_params(odid=False))
    code, data = bench.run("--opendroneid", "--non-interactive")
    params = by_id(data)["params"]
    assert code == 1 and params["summary"] == "0 different, 6 missing, of 172 profile parameters"
    assert "DID_* missing: this firmware has no OpenDroneID support (docs/04)" in params["details"]


def test_scripts_not_running_is_named(bench):
    for name in [n for n in bench.vehicle.params if n.startswith(("WDG_", "SBG_"))]:
        del bench.vehicle.params[name]
    code, data = bench.run("--opendroneid", "--non-interactive")
    checks = by_id(data)
    assert code == 1
    assert any("script parameters missing" in d for d in checks["params"]["details"])
    assert checks["failsafes"]["status"] == "FAIL"


def test_wrong_battery_profile_is_caught(bench):
    code, data = bench.run("--opendroneid", "--non-interactive", battery="auline")
    params = by_id(data)["params"]
    assert code == 1
    names = {item["name"] for item in params["data"]["mismatched"]}
    assert {"BATT_CAPACITY", "BATT_LOW_VOLT", "SBG_CHEM"} <= names


def test_silent_mtf_01p_fails_both_sensor_checks(bench):
    bench.vehicle.mtf_enabled = False
    bench.vehicle.unhealthy = 0x40 | 0x100
    bench.vehicle.prearm_texts = ["PreArm: Rangefinder 1: No Data"]
    code, data = bench.run("--opendroneid", "--non-interactive", "--sensor-window", "4")
    checks = by_id(data)
    assert code == 1
    assert checks["mtf_range"]["status"] == "FAIL" and checks["mtf_flow"]["status"] == "FAIL"
    assert checks["prearm"]["status"] == "FAIL"
    assert checks["prearm"]["data"]["unhealthy"] == ["optical flow", "rangefinder", "pre-arm check"]


def test_uncalibrated_vehicle_is_a_warning(monkeypatch, tmp_path):
    params = vehicle_params()
    for name in ("INS_ACCOFFS_X", "INS_ACCOFFS_Y", "INS_ACCOFFS_Z"):
        params[name] = 0.0
    bench = Bench(monkeypatch, tmp_path, params)
    _, data = bench.run("--opendroneid", "--non-interactive")
    assert by_id(data)["calibration"]["status"] == "WARN"


def test_outdoor_without_gps(bench):
    bench.vehicle.ekf_flags = EKF_NO_POSITION
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "5")
    assert code == 1 and by_id(data)["ekf"]["status"] == "FAIL"


def test_outdoor_without_gps_can_be_deferred_to_the_flight_line(bench):
    bench.vehicle.ekf_flags = EKF_NO_POSITION
    code, data = bench.run("--opendroneid", "--interactive", "--settle", "5", "--allow-no-gps")
    assert code == 2 and by_id(data)["ekf"]["status"] == "SKIP"


def test_indoor_profile_passes_with_optical_flow_position(monkeypatch, tmp_path):
    bench = Bench(monkeypatch, tmp_path, vehicle_params("auline", "indoor", odid=False))
    bench.vehicle.ekf_flags = EKF_INDOOR_READY
    code, data = bench.run("--interactive", battery="auline", env="indoor")
    assert code == 0
    assert by_id(data)["fence"]["summary"] == "enabled 1, type 1 (altitude only), altitude 10 m"
    assert sorted(bench.out_dir.glob("bench-signoff-*-auline-indoor.md"))


def test_low_pack_fails_the_battery_check(bench):
    bench.vehicle.voltage = 14.2
    code, data = bench.run("--opendroneid", "--non-interactive")
    assert code == 1 and by_id(data)["battery"]["status"] == "FAIL"


def test_fence_breach_fails(bench):
    bench.vehicle.fence_breach = 1
    code, data = bench.run("--opendroneid", "--non-interactive")
    assert code == 1 and by_id(data)["fence"]["status"] == "FAIL"


def test_firmware_version_warning(bench):
    bench.vehicle.sw_version = 4 << 24 | 6 << 16 | 3 << 8 | 255
    _, data = bench.run("--opendroneid", "--interactive")
    firmware = by_id(data)["firmware"]
    assert firmware["status"] == "WARN" and "4.6.3-official" in firmware["summary"]


# -- simulator mode -----------------------------------------------------------


def test_sitl_mode_is_refused_on_a_real_port(bench):
    for connect in ("/dev/ttyACM0", "COM7:57600", "udpin:0.0.0.0:14550", "tcp:192.0.2.20:5760"):
        code, data = bench.run("--sitl", connect=connect)
        assert code == 3 and data is None
    assert bench.connect_calls == []  # refused before any connection
    assert "refused on anything but a loopback" in bench.ui.output()


def test_sitl_mode_plays_the_transmitter_with_overrides(bench):
    bench.vehicle.tx_on = False  # a simulator has no receiver
    bench.vehicle.params.update(SIM_PARAMS)
    code, data = bench.run("--opendroneid", "--sitl", "--props-off", connect="tcp:127.0.0.1:5760")
    checks = by_id(data)
    assert code == 0 and data["valid_for_flight_signoff"] is False
    assert checks["rc_link"]["data"]["source"] == "mavlink_override"
    assert checks["rc_switches"]["summary"] == "13 of 13 switch positions verified"
    assert checks["rc_loss"]["status"] == "PASS"
    assert bench.vehicle.sent_types["RC_CHANNELS_OVERRIDE"] > 50
    assert bench.vehicle.sent_types["PARAM_SET"] == 0
    assert "Simulator run" in data["notes"][0]


def test_extra_overlay_marks_the_report(bench, tmp_path):
    overlay = tmp_path / "rig.param"
    overlay.write_text("BATT_VOLT_PIN,13\n", encoding="utf-8")
    bench.vehicle.params["BATT_VOLT_PIN"] = 13
    code, data = bench.run("--opendroneid", "--interactive", "--extra-overlay", str(overlay))
    assert code == 0 and data["valid_for_flight_signoff"] is False
    assert data["profile"]["extra_overlays"] == ["rig.param"]


# -- link and usage errors ----------------------------------------------------


def test_no_heartbeat_is_a_link_error(bench):
    bench.vehicle.heartbeat_enabled = False
    code, data = bench.run("--non-interactive", "--connect-timeout", "5")
    assert code == 3 and data is None
    assert "link error" in bench.ui.output()


def test_connection_refused_is_a_link_error(bench, monkeypatch):
    def refuse(device, **kwargs):
        raise ConnectionRefusedError("refused")

    monkeypatch.setattr(link.mavutil, "mavlink_connection", refuse)
    code, _ = bench.run("--non-interactive", "--connect-timeout", "2", connect="tcp:127.0.0.1:5760")
    assert code == 3


def test_missing_profile_directory_is_a_usage_error(bench, tmp_path):
    code, _ = bench.run("--non-interactive", "--params-dir", str(tmp_path / "nothing"))
    assert code == 3 and "profile error" in bench.ui.output()
    assert bench.connect_calls == []


def test_serial_port_and_baud_reach_pymavlink(bench):
    bench.run("--non-interactive", connect="COM7:57600")
    assert bench.connect_calls == ["COM7"]


@pytest.mark.parametrize(
    "argv",
    [
        ["--connect", "x", "--battery", "tattu", "--env", "outdoor"],
        ["--connect", "x", "--battery", "zeee", "--env", "garage"],
        ["--connect", "x", "--battery", "zeee", "--env", "outdoor", "--interactive", "--sitl"],
        ["--battery", "zeee", "--env", "outdoor"],
    ],
)
def test_parser_rejects_bad_arguments(argv):
    with pytest.raises(SystemExit) as info:
        cli.build_parser().parse_args(argv)
    assert info.value.code == 2


def test_parser_defaults():
    args = cli.build_parser().parse_args(["--connect", "x", "--battery", "zeee", "--env", "indoor"])
    assert args.out_dir == "./signoffs"
    assert not args.interactive and not args.sitl and not args.opendroneid
    assert args.profile_base is None and args.extra_overlay == []


@pytest.mark.parametrize(
    "connect, baud, expected",
    [
        ("/dev/ttyACM0", None, ("/dev/ttyACM0", 115200)),
        ("/dev/ttyUSB0:57600", None, ("/dev/ttyUSB0", 57600)),
        ("COM7", 57600, ("COM7", 57600)),
        ("com12:921600", None, ("com12", 921600)),
        ("udpin:0.0.0.0:14550", None, ("udpin:0.0.0.0:14550", None)),
        ("udpout:192.0.2.5:14550", None, ("udpout:192.0.2.5:14550", None)),
        ("tcp:127.0.0.1:5760", None, ("tcp:127.0.0.1:5760", None)),
    ],
)
def test_connect_strings(connect, baud, expected):
    assert normalise_connect_string(connect, baud) == expected


def test_unknown_connect_string_is_refused():
    with pytest.raises(LinkError):
        normalise_connect_string("bluetooth:drone")


@pytest.mark.parametrize(
    "connect, loopback",
    [
        ("tcp:127.0.0.1:5760", True), ("tcp:localhost:5762", True), ("udp:127.0.0.1:14550", True),
        ("udpin:127.0.0.1:14550", True), ("tcp:192.0.2.5:5760", False), ("udpin:0.0.0.0:14550", False),
        ("/dev/ttyACM0", False), ("COM7", False), ("tcp:127.0.0.1.evil.example:5760", False),
    ],
)
def test_is_loopback(connect, loopback):
    assert is_loopback(connect) is loopback
