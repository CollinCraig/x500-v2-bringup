"""Bench sign-off report: Markdown and JSON."""

from __future__ import annotations

import json
from datetime import datetime, timedelta, timezone

from preflight_cli import __version__
from preflight_cli.checks import FAIL, PASS, SKIP, WARN, CheckResult
from preflight_cli.report import MANDATORY_CHECKS, RunInfo, report_basename, to_json_dict, to_markdown, write_reports

STARTED = datetime(2026, 12, 7, 18, 30, 5, tzinfo=timezone.utc)


def run_info(mode: str = "interactive", extra: list[str] | None = None) -> RunInfo:
    return RunInfo(
        connect="/dev/ttyACM0",
        mode=mode,
        battery="zeee",
        env="outdoor",
        opendroneid=True,
        profile_files=["x500_v2_base.param", "battery_zeee_4s_3300_lipo.param", "env_outdoor_dbrca.param", "opendroneid_template.param"],
        started_utc=STARTED,
        finished_utc=STARTED + timedelta(minutes=4),
        extra_overlays=extra or [],
        notes=["a note"],
    )


RESULTS = [
    CheckResult("firmware", "Firmware (AUTOPILOT_VERSION)", PASS, "ArduCopter 4.7.2-official"),
    CheckResult("params", "Parameters against the selected profile", FAIL, "1 different, 0 missing", ["FENCE_RADIUS: vehicle 80, profile 60"]),
    CheckResult("rc_switches", "RC switches", SKIP, "mapping correct | transitions not tested", ["run again with --interactive"]),
    CheckResult("prearm", "Pre-arm readiness", WARN, "ready except for the hardware safety switch", ["PreArm: Safety Switch"]),
]


def test_basename_is_a_utc_timestamp_with_the_profile():
    assert report_basename(run_info()) == "bench-signoff-20261207T183005Z-zeee-outdoor"


def test_basename_converts_other_time_zones_to_utc():
    info = run_info()
    info.started_utc = datetime(2026, 12, 7, 12, 30, 5, tzinfo=timezone(timedelta(hours=-6)))
    assert report_basename(info) == "bench-signoff-20261207T183005Z-zeee-outdoor"


def test_json_report_content():
    data = to_json_dict(run_info(), RESULTS)
    assert data["tool"] == "x500-preflight" and data["tool_version"] == __version__
    assert data["verdict"] == "FAIL"
    # a FAIL or NOT DONE report is never a flight sign-off
    assert data["valid_for_flight_signoff"] is False
    missing = [c for c in MANDATORY_CHECKS if c not in ("firmware", "params", "rc_switches", "prearm")]
    assert data["signoff_blockers"] == ["verdict FAIL", "not done: rc_switches", "missing checks: " + ", ".join(missing)]
    assert data["counts"] == {"PASS": 1, "WARN": 1, "FAIL": 1, "SKIP": 1}
    assert data["profile"]["battery"] == "zeee" and data["profile"]["opendroneid"] is True
    assert data["started_utc"] == "2026-12-07T18:30:05+00:00"
    assert [c["id"] for c in data["checks"]] == ["firmware", "params", "rc_switches", "prearm"]
    assert data["checks"][1]["details"] == ["FENCE_RADIUS: vehicle 80, profile 60"]
    json.dumps(data)  # must be serialisable


def test_verdicts():
    assert to_json_dict(run_info(), [RESULTS[0], RESULTS[3]])["verdict"] == "PASS"
    assert to_json_dict(run_info(), [RESULTS[0], RESULTS[2]])["verdict"] == "INCOMPLETE"


# every mandatory check, passed (prearm is a WARN: the safety switch)
PASSING = [
    CheckResult(check_id, check_id, WARN if check_id == "prearm" else PASS, "ok") for check_id in MANDATORY_CHECKS
]


def test_simulator_and_overlay_runs_are_not_a_flight_signoff():
    assert to_json_dict(run_info(), PASSING)["valid_for_flight_signoff"] is True
    assert to_json_dict(run_info("sitl"), PASSING)["valid_for_flight_signoff"] is False
    assert to_json_dict(run_info("interactive", ["rig.param"]), PASSING)["valid_for_flight_signoff"] is False
    assert "Not valid as a flight sign-off" in to_markdown(run_info("sitl"), PASSING)
    assert "Not valid as a flight sign-off" in to_markdown(run_info("interactive", ["rig.param"]), PASSING)
    assert "Not valid as a flight sign-off" not in to_markdown(run_info(), PASSING)


def test_markdown_report_content():
    text = to_markdown(run_info(), RESULTS)
    lines = text.splitlines()
    assert lines[0] == "# X500 V2 props-off bench sign-off"
    assert "**Verdict: FAIL**" in lines
    assert "| Started (UTC) | 2026-12-07 18:30:05 |" in lines
    assert "| Battery profile | zeee |" in lines
    assert "| OpenDroneID overlay | yes |" in lines
    assert "| 1 | Firmware (AUTOPILOT_VERSION) | PASS | ArduCopter 4.7.2-official |" in lines
    assert "| 3 | RC switches | NOT DONE | mapping correct / transitions not tested |" in lines
    assert "### Parameters against the selected profile: FAIL" in lines
    assert "- FENCE_RADIUS: vehicle 80, profile 60" in lines
    assert "### RC switches: NOT DONE" in lines
    assert "- a note" in lines
    assert "- [ ] Propellers were OFF for the whole test." in lines
    assert "Operator: ____________________  Date: ____________________" in lines


def test_markdown_table_rows_have_a_constant_column_count():
    text = to_markdown(run_info(), RESULTS)
    rows = [line for line in text.splitlines() if line.startswith("| ") and line[2].isdigit()]
    assert len(rows) == len(RESULTS)
    assert all(row.count("|") == 5 for row in rows)


def test_reports_have_no_em_dash():
    text = to_markdown(run_info(), RESULTS) + json.dumps(to_json_dict(run_info(), RESULTS))
    assert chr(0x2014) not in text


def test_write_reports_creates_both_files(tmp_path):
    out_dir = tmp_path / "signoffs" / "nested"
    md_path, json_path = write_reports(out_dir, run_info(), RESULTS)
    assert md_path.name == "bench-signoff-20261207T183005Z-zeee-outdoor.md"
    assert json_path.name == "bench-signoff-20261207T183005Z-zeee-outdoor.json"
    assert md_path.read_text(encoding="utf-8").startswith("# X500 V2 props-off bench sign-off")
    assert json.loads(json_path.read_text(encoding="utf-8"))["verdict"] == "FAIL"
    assert b"\r\n" not in md_path.read_bytes()
