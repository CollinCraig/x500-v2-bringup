"""Regression tests for the 2026-12-16 audit findings M4 (USB bench test of
the companion watchdog) and L4 (Remote ID for an outdoor sign-off). Each test
names the finding it covers. The CLI tests run the real tool against
tests/fake_vehicle.py with virtual time.

Every test in this file fails on the tool before the fix (c86eeed) and
passes after it, except where a test says it guards against an over-fix or
keeps a document in step with the code.
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

from fake_vehicle import CALIBRATED, FakeVehicle, Operator, VirtualClock
from preflight_cli import checks, cli, link
from preflight_cli.checks import FAIL, PASS
from preflight_cli.params import parse_param_file, script_params_from_dir
from preflight_cli.profiles import BASE_FILE, load_profile

REPO = Path(__file__).resolve().parent.parent
PARAMS = REPO / "params"
SCRIPTS = REPO / "scripts"
WATCHDOG = SCRIPTS / "companion_watchdog.lua"
SCRIPTS_README = SCRIPTS / "README.md"

GUIDED, LOITER, LAND = 4, 5, 9
SEV_CRITICAL = 2
NOT_TWO = 1.9999998807907104  # one float32 step below 2


def vehicle_params(battery="zeee", env="outdoor", odid=True) -> dict[str, float]:
    params = {name: entry.value for name, entry in load_profile(battery, env, odid).expected.items()}
    params.update(CALIBRATED)
    return params


def profile_values(battery="zeee", env="outdoor") -> dict[str, float]:
    return {name: entry.value for name, entry in load_profile(battery, env).expected.items()}


class Bench:
    def __init__(self, monkeypatch, tmp_path, params=None) -> None:
        self.clock = VirtualClock()
        self.vehicle = FakeVehicle(self.clock, params if params is not None else vehicle_params())
        self.out_dir = tmp_path / "signoffs"
        monkeypatch.setattr(link, "time", self.clock)
        monkeypatch.setattr(cli, "time", self.clock)
        monkeypatch.setattr(link.mavutil, "mavlink_connection", lambda device, **kwargs: self.vehicle)

    def run(self, *extra, battery="zeee", env="outdoor"):
        argv = ["--connect", "/dev/ttyACM0", "--battery", battery, "--env", env, "--out-dir", str(self.out_dir), *extra]
        code = cli.run(cli.build_parser().parse_args(argv), ui=Operator(self.vehicle, env=env))
        reports = sorted(self.out_dir.glob("bench-signoff-*.json")) if self.out_dir.is_dir() else []
        data = json.loads(reports[-1].read_text(encoding="utf-8")) if reports else None
        return code, data


def by_id(data: dict) -> dict[str, dict]:
    return {check["id"]: check for check in data["checks"]}


def readme_section(heading: str) -> str:
    text = SCRIPTS_README.read_text(encoding="utf-8")
    return text.split(f"\n## {heading}\n", 1)[1].split("\n## ", 1)[0]


# =============================================================================
# M4: the USB bench values of the watchdog never reach a flight sign-off
# =============================================================================


@pytest.mark.parametrize("value", [0, 1, -1, 3, NOT_TWO])
def test_m4_watchdog_channel_other_than_telem2_fails_the_failsafe_check(value):
    params = dict(profile_values(), WDG_CHAN=value)
    result = checks.check_failsafes(params, "outdoor")
    assert result.status == FAIL
    assert any("WDG_CHAN missing or not 2" in detail for detail in result.details), result.details
    assert result.data["WDG_CHAN"] == value


@pytest.mark.parametrize("value", [0, 0.5, 2])
def test_m4_watchdog_armed_only_other_than_1_fails_the_failsafe_check(value):
    params = dict(profile_values(), WDG_ARMED_ONLY=value)
    result = checks.check_failsafes(params, "outdoor")
    assert result.status == FAIL
    assert any("WDG_ARMED_ONLY missing or not 1" in detail for detail in result.details), result.details


@pytest.mark.parametrize("name", ["WDG_CHAN", "WDG_ARMED_ONLY"])
def test_m4_missing_watchdog_channel_or_armed_flag_fails_the_failsafe_check(name):
    """A script from before WDG_CHAN (the 2026-12-14 copy on the SD card)
    leaves WDG_CHAN missing on the vehicle."""
    params = profile_values()
    del params[name]
    assert checks.check_failsafes(params, "outdoor").status == FAIL


@pytest.mark.parametrize("battery", ["zeee", "auline"])
@pytest.mark.parametrize("env", ["outdoor", "indoor"])
def test_m4_guard_flight_values_of_every_profile_still_pass(battery, env):
    """Over-fix guard: the canonical flight values pass the new rules."""
    result = checks.check_failsafes(profile_values(battery, env), env)
    assert result.status == PASS, result.details


def test_m4_guard_flight_channel_agrees_with_the_profile_and_the_script():
    base = parse_param_file(PARAMS / BASE_FILE).as_dict()
    assert checks.WDG_FLIGHT_CHANNEL == base["WDG_CHAN"] == script_params_from_dir(SCRIPTS)["WDG_CHAN"]
    assert base["WDG_ARMED_ONLY"] == script_params_from_dir(SCRIPTS)["WDG_ARMED_ONLY"] == 1


def test_m4_bench_values_left_on_the_vehicle_fail_the_failsafe_check_end_to_end(monkeypatch, tmp_path):
    params = dict(vehicle_params(), WDG_CHAN=0, WDG_ARMED_ONLY=0)
    bench = Bench(monkeypatch, tmp_path, params)
    code, data = bench.run("--opendroneid", "--interactive")
    failsafes = by_id(data)["failsafes"]
    assert code == 1 and data["valid_for_flight_signoff"] is False
    assert failsafes["status"] == FAIL
    assert any("WDG_CHAN missing or not 2" in d for d in failsafes["details"])
    assert any("WDG_ARMED_ONLY missing or not 1" in d for d in failsafes["details"])


def test_m4_bench_values_in_a_matching_overlay_still_fail(monkeypatch, tmp_path):
    """An overlay that expects the bench values makes the parameter diff
    pass. The failsafe check reads the vehicle values and still fails."""
    overlay = tmp_path / "usb_bench.param"
    overlay.write_text("WDG_CHAN,0\nWDG_ARMED_ONLY,0\n", encoding="utf-8")
    bench = Bench(monkeypatch, tmp_path, dict(vehicle_params(), WDG_CHAN=0, WDG_ARMED_ONLY=0))
    code, data = bench.run("--opendroneid", "--interactive", "--extra-overlay", str(overlay))
    assert by_id(data)["params"]["status"] == PASS
    assert by_id(data)["failsafes"]["status"] == FAIL
    assert code == 1 and data["verdict"] == "FAIL"


# -- the procedure in scripts/README.md agrees with the script ----------------


def lua_watchdog(**overrides):
    pytest.importorskip("lupa")
    from lua_sim import LuaSim

    sim = LuaSim(WATCHDOG, {"BATT_LOW_VOLT": 14.4, "BATT_LOW_MAH": 660, **overrides})
    sim.sim.batt.capacity = 3300
    return sim


def guided_on_usb(sim, duration_ms: int, chan: int = 0) -> int:
    """Disarmed in GUIDED with a companion heartbeat each second on `chan`.
    Returns the time of the last heartbeat."""
    from lua_sim import packed_message_stock

    sim.sim.armed = False
    sim.sim.mode = GUIDED
    end = sim.now_ms + duration_ms
    next_hb = last = sim.now_ms
    while sim.now_ms < end:
        if sim.now_ms >= next_hb:
            sim.push_message(packed_message_stock(1, 191), chan)
            last = sim.now_ms
            next_hb += 1000
        sim.step()
    return last


def usb_bench_run():
    """Steps 8 to 11 of the USB bench test: no LiPo (0 V), bench values."""
    from lua_sim import packed_message_stock

    sim = lua_watchdog(WDG_CHAN=0, WDG_ARMED_ONLY=0)
    sim.sim.batt.voltage = 0.0
    sim.run(3000)  # boot
    last_heartbeat = guided_on_usb(sim, 10000)
    quiet = (list(sim.set_mode_calls()), sim.sim.mode)
    trip_ms = sim.run_until_text("WDG: companion lost", 5000)
    tripped = (list(sim.set_mode_calls()), sim.sim.mode)
    sim.push_message(packed_message_stock(1, 191), 0)
    sim.run(500)
    return sim, quiet, tripped, trip_ms - last_heartbeat


def test_m4_guard_usb_bench_test_quiet_with_heartbeats_then_lands_without_a_lipo():
    sim, quiet, tripped, delay_ms = usb_bench_run()
    assert quiet == ([], GUIDED)
    assert tripped == ([LAND], LAND)
    assert delay_ms <= 2000
    lost = [(severity, text) for _, severity, text in sim.texts() if "companion lost" in text]
    assert lost == [(SEV_CRITICAL, "WDG: companion lost 1.6 s, low batt, LAND")]
    assert sim.count_text("WDG: watching companion, timeout 1500 ms") == 1
    assert sim.text_strings()[-1] == "WDG: companion heartbeat back"
    assert sim.sim.mode == LAND  # the script never goes back to GUIDED
    assert sim.count_text("internal error") == 0


def test_m4_guard_flight_values_over_usb_prove_nothing():
    """Why the bench values are needed. With WDG_ARMED_ONLY 1 the watchdog
    never acts disarmed, and with WDG_CHAN 2 a heartbeat over USB does not
    count, so the watchdog acts although the companion talks."""
    sim = lua_watchdog()
    sim.sim.batt.voltage = 0.0
    sim.run(3000)
    guided_on_usb(sim, 10000)
    assert sim.set_mode_calls() == []
    sim = lua_watchdog(WDG_ARMED_ONLY=0)
    sim.sim.batt.voltage = 0.0
    sim.run(3000)
    guided_on_usb(sim, 10000)
    assert sim.set_mode_calls() == [LAND]


def test_m4_readme_usb_bench_test_quotes_what_the_script_sends():
    section = readme_section("USB bench test")
    sim, *_ = usb_bench_run()
    for text in sim.text_strings():
        assert f"`{text}`" in section, text
    for needle in ("`/APM/scripts/`", "`WDG_CHAN,0`", "`WDG_ARMED_ONLY,0`", "`WDG_CHAN,2`", "`WDG_ARMED_ONLY,1`",
                   "`GUIDED to LOITER`", "Propellers OFF", "no LiPo"):
        assert needle in section, needle
    # the steps are numbered 1, 2, 3, ... with no gap
    numbers = [int(n) for n in re.findall(r"^(\d+)\. ", section, re.M)]
    assert numbers == list(range(1, len(numbers) + 1)) and len(numbers) >= 10


@pytest.mark.parametrize("battery", ["zeee", "auline"])
@pytest.mark.parametrize("env", ["outdoor", "indoor"])
def test_m4_readme_parameter_count_of_the_full_profile_is_right(battery, env):
    section = readme_section("USB bench test")
    count = len(load_profile(battery, env, False).expected)
    with_odid = len(load_profile(battery, env, True).expected)
    assert (count, with_odid) == (166, 172)
    assert f"{count} different parameters ({with_odid} with" in section.replace("\n   ", " ")
