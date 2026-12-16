"""Bench sign-off report: one Markdown file and one JSON file per run."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Sequence

from . import __version__
from .checks import PASS, SKIP, WARN, CheckResult, overall_verdict

STATUS_MARK = {"PASS": "PASS", "WARN": "WARN", "FAIL": "FAIL", "SKIP": "NOT DONE"}

# Every check that a flight sign-off needs, whatever the caller passes in
# RunInfo.required_checks. A report without one of them, or with one of them
# not passed (FAIL or NOT DONE), is not a flight sign-off. An empty result
# list is never one.
MANDATORY_CHECKS = (
    "profile", "firmware", "params", "calibration", "mtf_range", "mtf_flow", "rc_link", "rc_switches", "rc_loss",
    "ekf", "prearm", "fence", "failsafes", "scripts", "battery", "params_final", "link", "disarmed",
)
# An outdoor flight needs Remote ID. Only a run with --opendroneid checks
# opendroneid_template.param on the vehicle (DID_ENABLE 1, DID_OPTIONS 1), so
# an outdoor run without it is never a flight sign-off.
OUTDOOR_WITHOUT_REMOTE_ID = "outdoor run without --opendroneid: Remote ID (DID_ENABLE 1, DID_OPTIONS 1) not checked"
# A WARN is a passed check with a finding that the operator accepts in
# writing (for example the hardware safety switch on the bench).
PASSED = (PASS, WARN)


@dataclass
class RunInfo:
    connect: str
    mode: str  # interactive, non-interactive, sitl
    battery: str
    env: str
    opendroneid: bool
    profile_files: list[str]
    started_utc: datetime
    finished_utc: datetime
    extra_overlays: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    profile_sha256: dict[str, str] = field(default_factory=dict)  # file name -> SHA-256 (profile and overlays)
    profile_overrides: list[str] = field(default_factory=list)  # --params-dir / --profile-base away from params/
    required_checks: list[str] = field(default_factory=list)  # check ids a flight sign-off needs, on top of MANDATORY_CHECKS
    simulator_params: list[str] = field(default_factory=list)  # SIM_* parameters that the vehicle advertised
    link_security: dict = field(default_factory=dict)  # MAVLink signing and sender checks of the link


def signoff_blockers(info: RunInfo, results: Sequence[CheckResult]) -> list[str]:
    """Every reason why this report is not a flight sign-off. Empty means
    it is one."""
    reasons: list[str] = []
    if not results:
        reasons.append("no check results")
    if info.mode == "sitl":
        reasons.append("simulator run (--sitl)")
    elif info.mode != "interactive":
        reasons.append(f"mode {info.mode}: only an interactive run tests the switches and the RC loss")
    if info.simulator_params and info.mode != "sitl":
        reasons.append(
            f"vehicle advertises {len(info.simulator_params)} SIM_* parameter(s): a simulator or a SIM-on-hardware build"
        )
    if info.extra_overlays:
        reasons.append("extra overlays: " + ", ".join(info.extra_overlays))
    if info.profile_overrides:
        reasons.append("custom profile: " + ", ".join(info.profile_overrides))
    if info.env == "outdoor" and not info.opendroneid:
        reasons.append(OUTDOOR_WITHOUT_REMOTE_ID)
    verdict = overall_verdict(results)
    if verdict == "FAIL":
        reasons.append("verdict FAIL")
    skipped = [r.id for r in results if r.status == SKIP]
    if skipped:
        reasons.append("not done: " + ", ".join(skipped))
    required = list(dict.fromkeys([*MANDATORY_CHECKS, *info.required_checks]))
    present = {r.id for r in results}
    missing = [check_id for check_id in required if check_id not in present]
    if missing:
        reasons.append("missing checks: " + ", ".join(missing))
    not_passed = sorted(
        {r.id for r in results if r.id in required and r.status not in PASSED and r.status != SKIP}
    )
    if not_passed and verdict != "FAIL":
        reasons.append("not passed: " + ", ".join(not_passed))
    return reasons


def utc_stamp(moment: datetime) -> str:
    return moment.astimezone(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def report_basename(info: RunInfo) -> str:
    return f"bench-signoff-{utc_stamp(info.started_utc)}-{info.battery}-{info.env}"


def json_safe(value):
    """The value with every NaN or infinite float, at any depth, replaced by
    the string "NaN", "Infinity" or "-Infinity" (tuples become lists), so
    that the report is strict RFC 8259 JSON. A null would read as "no
    value"; the string keeps what the vehicle sent."""
    if isinstance(value, float) and not math.isfinite(value):
        return "NaN" if math.isnan(value) else ("Infinity" if value > 0 else "-Infinity")
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    return value


def to_json_dict(info: RunInfo, results: Sequence[CheckResult]) -> dict:
    """The JSON report. Strict JSON: non-finite floats are strings (json_safe)."""
    blockers = signoff_blockers(info, results)
    return json_safe({
        "tool": "x500-preflight",
        "tool_version": __version__,
        "verdict": overall_verdict(results),
        "valid_for_flight_signoff": not blockers,
        "signoff_blockers": blockers,
        "started_utc": info.started_utc.astimezone(timezone.utc).isoformat(),
        "finished_utc": info.finished_utc.astimezone(timezone.utc).isoformat(),
        "connect": info.connect,
        "mode": info.mode,
        "profile": {
            "battery": info.battery,
            "env": info.env,
            "opendroneid": info.opendroneid,
            "files": info.profile_files,
            "extra_overlays": info.extra_overlays,
            "sha256": info.profile_sha256,
            "overrides": info.profile_overrides,
        },
        "notes": info.notes,
        "vehicle": {"simulator_params": len(info.simulator_params), "simulator_param_names": info.simulator_params[:10]},
        "link_security": info.link_security,
        "counts": {
            status: sum(1 for r in results if r.status == status) for status in ("PASS", "WARN", "FAIL", "SKIP")
        },
        "checks": [r.to_dict() for r in results],
    })


def to_markdown(info: RunInfo, results: Sequence[CheckResult]) -> str:
    verdict = overall_verdict(results)
    lines: list[str] = []
    lines.append("# X500 V2 props-off bench sign-off")
    lines.append("")
    lines.append(f"**Verdict: {verdict}**")
    lines.append("")
    blockers = signoff_blockers(info, results)
    if blockers:
        lines.append("> Not valid as a flight sign-off: " + "; ".join(blockers) + ".")
        lines.append("")
    lines.append("| Item | Value |")
    lines.append("| --- | --- |")
    lines.append(f"| Started (UTC) | {info.started_utc.astimezone(timezone.utc).strftime('%Y-%m-%d %H:%M:%S')} |")
    lines.append(f"| Finished (UTC) | {info.finished_utc.astimezone(timezone.utc).strftime('%Y-%m-%d %H:%M:%S')} |")
    lines.append(f"| Link | `{info.connect}` |")
    lines.append(f"| Mode | {info.mode} |")
    lines.append(f"| Battery profile | {info.battery} |")
    lines.append(f"| Environment profile | {info.env} |")
    lines.append(f"| OpenDroneID overlay | {'yes' if info.opendroneid else 'no'} |")
    lines.append(f"| Profile files | {', '.join('`' + name + '`' for name in info.profile_files)} |")
    if info.extra_overlays:
        lines.append(f"| Extra overlays | {', '.join('`' + name + '`' for name in info.extra_overlays)} |")
    if info.profile_overrides:
        lines.append(f"| Profile overrides | {', '.join('`' + item + '`' for item in info.profile_overrides)} |")
    for name, digest in info.profile_sha256.items():
        lines.append(f"| SHA-256 `{name}` | `{digest}` |")
    lines.append(f"| Tool | x500-preflight {__version__} |")
    lines.append("")
    lines.append("## Checklist")
    lines.append("")
    lines.append("| # | Check | Result | Summary |")
    lines.append("| --- | --- | --- | --- |")
    for index, result in enumerate(results, start=1):
        summary = result.summary.replace("|", "/")
        lines.append(f"| {index} | {result.title} | {STATUS_MARK[result.status]} | {summary} |")
    lines.append("")
    problems = [r for r in results if r.status != "PASS" and r.details]
    if problems:
        lines.append("## Findings")
        lines.append("")
        for result in problems:
            lines.append(f"### {result.title}: {STATUS_MARK[result.status]}")
            lines.append("")
            for detail in result.details:
                lines.append(f"- {detail}")
            lines.append("")
    if info.notes:
        lines.append("## Notes")
        lines.append("")
        for note in info.notes:
            lines.append(f"- {note}")
        lines.append("")
    lines.append("## Sign-off")
    lines.append("")
    lines.append("- [ ] Propellers were OFF for the whole test.")
    lines.append("- [ ] Every FAIL and NOT DONE item above is closed or accepted in writing.")
    lines.append("- [ ] The battery profile above is the pack that will fly.")
    lines.append("")
    lines.append("Operator: ____________________  Date: ____________________")
    lines.append("")
    return "\n".join(lines)


def write_reports(out_dir: str | Path, info: RunInfo, results: Sequence[CheckResult]) -> tuple[Path, Path]:
    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    base = report_basename(info)
    md_path = out_path / f"{base}.md"
    json_path = out_path / f"{base}.json"
    md_path.write_text(to_markdown(info, results), encoding="utf-8", newline="\n")
    json_path.write_text(
        json.dumps(to_json_dict(info, results), indent=2, sort_keys=False, allow_nan=False) + "\n",
        encoding="utf-8", newline="\n",
    )
    return md_path, json_path
