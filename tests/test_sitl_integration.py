"""Live ArduCopter SITL integration tests. Each test runs one scenario of
tools/verify_sitl.py and needs every assertion of that scenario to pass.

Skipped when no SITL binary is found. Point ARDUPILOT_SITL_BIN at
build/sitl/bin/arducopter of an ArduPilot tree. The full set takes about
20 minutes at real-time simulation speed.
"""

from __future__ import annotations

import pytest

pytestmark = pytest.mark.sitl


def run_scenario(name: str, tmp_path):
    import verify_sitl

    rec = verify_sitl.Recorder(name, sample_dir=tmp_path / "sample_signoff")
    try:
        data = verify_sitl.SCENARIOS[name](rec)
    except Exception as exc:  # a timeout or a refused command fails the scenario
        rec.check(False, f"scenario aborted: {type(exc).__name__}: {exc}")
        data = {}
    failed = [line for line in rec.lines if "ASSERT FAIL" in line]
    assert failed == [], "\n".join(rec.lines[-40:])
    return rec, data


def test_sitl_loads_every_profile_combination(tmp_path):
    rec, data = run_scenario("params", tmp_path)
    assert rec.asserts == 40  # 8 combinations x 5 assertions


def test_sitl_lua_scripts_boot_without_errors(tmp_path):
    rec, _ = run_scenario("lua_boot", tmp_path)
    assert rec.asserts >= 7


def test_sitl_companion_watchdog(tmp_path):
    rec, _ = run_scenario("watchdog", tmp_path)
    assert rec.asserts >= 19
    text = "\n".join(rec.lines)
    assert "GUIDED to LOITER" in text
    assert "low batt, LAND" in text


def test_sitl_smart_battery_guard_both_chemistries(tmp_path):
    rec, _ = run_scenario("battery", tmp_path)
    assert rec.asserts >= 32
    text = "\n".join(rec.lines)
    for needle in ("SBG: reserve warning", "SBG: reserve CRITICAL", "pack stressed", "SBG: high load", "Li-ion profile", "LiPo profile"):
        assert needle in text


def test_sitl_indoor_profile_flies_without_gps(tmp_path):
    rec, data = run_scenario("indoor", tmp_path)
    assert data["peak_m"] <= data["limit_m"] + 0.6
    assert data["drift_m"] < 1.5


def test_sitl_preflight_cli_pass_fail_and_incomplete(tmp_path):
    rec, _ = run_scenario("preflight", tmp_path)
    assert rec.asserts >= 22
    samples = sorted(p.name for p in (tmp_path / "sample_signoff").glob("*"))
    assert samples == [
        "sitl-fail-example.json", "sitl-fail-example.md",
        "sitl-incomplete-example.json", "sitl-incomplete-example.md",
        "sitl-pass-example.json", "sitl-pass-example.md",
    ]
