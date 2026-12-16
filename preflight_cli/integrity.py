"""Profile integrity: are the files of the expected profile the committed
canonical ones, and does a custom profile weaken a safety setting?

`params/MANIFEST.sha256` lists the SHA-256 of each canonical profile file in
`sha256sum` format. The hash is taken over the text with LF line ends, so a
checkout with CRLF line ends hashes the same. Write the manifest again in
the same commit as any change to a profile file:

    python3 tools/profile_manifest.py --write

A run whose profile does not come from those exact files (`--params-dir`,
`--profile-base`, or a file in `params/` edited after the manifest) is never
a flight sign-off. If such a profile also weakens one of SAFETY_RULES
against the canonical profile of the same battery, environment and
OpenDroneID choice, the integrity check FAILS.
"""

from __future__ import annotations

import hashlib
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping, Sequence

from .checks import FAIL, PASS, WARN, CheckResult, worst
from .params import ParamEntry, as_int, is_integer_param, merge_profiles, values_equal
from .profiles import BASE_FILE, Profile, default_params_dir, load_profile

MANIFEST_NAME = "MANIFEST.sha256"
MANIFEST_LINE_RE = re.compile(r"^([0-9a-f]{64})  ([A-Za-z0-9_.-]+)$")

EQUAL = "equal to"
AT_MOST = "at most"
# at most the canonical value AND above 0: for these settings 0 does not mean
# "stricter", it switches the protection off (FS_EKF_THRESH 0 disables the
# EKF check of ArduPilot) or makes it meaningless
AT_MOST_POSITIVE = "above 0 and at most"
AT_LEAST = "at least"
ALL_BITS = "a superset of the bits of"

# What "weaker" means for each safety setting. A custom profile must keep
# each of these at the canonical value or on the stricter side of it.
SAFETY_RULES: dict[str, str] = {
    # geofence
    "FENCE_ENABLE": EQUAL,
    "FENCE_TYPE": ALL_BITS,
    "FENCE_ACTION": EQUAL,
    "FENCE_ALT_MAX": AT_MOST_POSITIVE,
    "FENCE_RADIUS": AT_MOST_POSITIVE,
    "FENCE_MARGIN": AT_LEAST,
    # failsafes
    "FS_THR_ENABLE": EQUAL,
    "FS_THR_VALUE": AT_LEAST,
    "FS_GCS_ENABLE": EQUAL,
    "FS_GCS_TIMEOUT": AT_MOST_POSITIVE,
    "FS_OPTIONS": EQUAL,
    "FS_EKF_ACTION": EQUAL,
    "FS_EKF_THRESH": AT_MOST_POSITIVE,
    "FS_CRASH_CHECK": EQUAL,
    "FS_VIBE_ENABLE": EQUAL,
    # battery
    "BATT_FS_LOW_ACT": EQUAL,
    "BATT_FS_CRT_ACT": EQUAL,
    "BATT_CAPACITY": EQUAL,
    "BATT_LOW_VOLT": AT_LEAST,
    "BATT_CRT_VOLT": AT_LEAST,
    "BATT_LOW_MAH": AT_LEAST,
    "BATT_CRT_MAH": AT_LEAST,
    "BATT_ARM_VOLT": AT_LEAST,
    # arming
    "ARMING_SKIPCHK": EQUAL,
    "ARMING_NEED_LOC": EQUAL,
    "DISARM_DELAY": EQUAL,
    "BRD_SAFETY_DEFLT": EQUAL,
    # switches
    "FLTMODE_CH": EQUAL,
    "FLTMODE1": EQUAL,
    "FLTMODE2": EQUAL,
    "FLTMODE3": EQUAL,
    "FLTMODE4": EQUAL,
    "FLTMODE5": EQUAL,
    "FLTMODE6": EQUAL,
    "RC5_OPTION": EQUAL,
    "RC7_OPTION": EQUAL,
    # Lua safety scripts
    "SCR_ENABLE": EQUAL,
    "WDG_ENABLE": EQUAL,
    "WDG_SYSID": EQUAL,
    "WDG_COMPID": EQUAL,
    "WDG_CHAN": EQUAL,
    "WDG_TIMEOUT_MS": AT_MOST,
    "WDG_ACT_MODE": EQUAL,
    "WDG_LOWB_MODE": EQUAL,
    "WDG_ARMED_ONLY": EQUAL,
    "SBG_ENABLE": EQUAL,
    "SBG_ACTION": AT_LEAST,
    "SBG_CHEM": EQUAL,
    "SBG_CELLS": EQUAL,
    "SBG_WARN_PCT": AT_LEAST,
    "SBG_CRIT_PCT": AT_LEAST,
    # Remote ID (only in a profile with --opendroneid). DID_OPTIONS is a
    # bitmask, but bit 1 (AllowNonGPSPosition) relaxes it, so a superset of
    # the bits is not stricter: the value must be equal.
    "DID_ENABLE": EQUAL,
    "DID_OPTIONS": EQUAL,
}


def file_sha256(path: str | Path) -> str:
    data = Path(path).read_bytes().replace(b"\r\n", b"\n")
    return hashlib.sha256(data).hexdigest()


def manifest_text(params_dir: str | Path) -> str:
    directory = Path(params_dir)
    lines = [f"{file_sha256(path)}  {path.name}" for path in sorted(directory.glob("*.param"))]
    return "\n".join(lines) + "\n"


def read_manifest(params_dir: str | Path) -> dict[str, str]:
    """{file name: sha256}. Raises OSError if the manifest is missing and
    ValueError on a line that is not `<sha256>  <name>`."""
    path = Path(params_dir) / MANIFEST_NAME
    entries: dict[str, str] = {}
    for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        match = MANIFEST_LINE_RE.match(line)
        if match is None:
            raise ValueError(f"{MANIFEST_NAME}:{lineno}: not '<sha256>  <file>': {line!r}")
        entries[match.group(2)] = match.group(1)
    return entries


@dataclass(frozen=True)
class SafetyChange:
    name: str
    rule: str
    canonical: float
    custom: float | None
    source: str = ""

    def __str__(self) -> str:
        if self.custom is None:
            return f"{self.name}: missing from the custom profile (canonical {self.canonical:g})"
        return (
            f"{self.name}: {self.custom:g} in {self.source}, must be {self.rule} the canonical {self.canonical:g}"
        )


def weakened_settings(canonical: Mapping[str, ParamEntry], custom: Mapping[str, ParamEntry]) -> list[SafetyChange]:
    """Every SAFETY_RULES setting of the canonical profile that the custom
    profile drops or moves to the weaker side."""
    changes: list[SafetyChange] = []
    for name, rule in SAFETY_RULES.items():
        if name not in canonical:
            continue
        reference = canonical[name].value
        entry = custom.get(name)
        if entry is None:
            changes.append(SafetyChange(name, rule, reference, None))
            continue
        value = entry.value
        if not math.isfinite(value):
            weaker = True
        elif rule == EQUAL:
            # a whole-number setting (channel, mode, flag) must match exactly
            weaker = not values_equal(reference, value, integer=is_integer_param(name))
        elif rule == AT_MOST:
            weaker = value > reference and not values_equal(reference, value)
        elif rule == AT_MOST_POSITIVE:
            weaker = value <= 0 or (value > reference and not values_equal(reference, value))
        elif rule == AT_LEAST:
            weaker = value < reference and not values_equal(reference, value)
        else:  # ALL_BITS
            bits = as_int(value)
            weaker = bits is None or bits < 0 or bool(int(reference) & ~bits)
        if weaker:
            changes.append(SafetyChange(name, rule, reference, value, entry.source))
    return changes


def profile_overrides(
    params_dir: str | Path | None,
    profile_base: str | Path | None,
    default_dir: str | Path | None = None,
) -> list[str]:
    """The command line options that moved the profile away from params/."""
    directory = Path(default_dir) if default_dir else default_params_dir()
    found = []
    if params_dir is not None and Path(params_dir).resolve() != directory.resolve():
        found.append(f"--params-dir {params_dir}")
    if profile_base is not None and Path(profile_base).resolve() != (directory / BASE_FILE).resolve():
        found.append(f"--profile-base {profile_base}")
    return found


def _manifest_problems(paths: Sequence[Path], manifest: Mapping[str, str], what: str) -> list[str]:
    problems = []
    for path in paths:
        listed = manifest.get(path.name)
        if listed is None:
            problems.append(f"{what} {path.name} is not listed in params/{MANIFEST_NAME}")
        elif listed != file_sha256(path):
            problems.append(f"{what} {path.name} differs from params/{MANIFEST_NAME}: edited after the manifest was written")
    return problems


def check_profile_integrity(
    profile: Profile,
    overrides: Sequence[str] = (),
    default_dir: str | Path | None = None,
) -> CheckResult:
    title = "Profile files (canonical, SHA-256)"
    directory = Path(default_dir) if default_dir else default_params_dir()
    files = [
        {"name": path.name, "sha256": file_sha256(path), "in_params_dir": path.resolve().parent == directory.resolve()}
        for path in profile.paths
    ]
    data: dict = {
        "files": files,
        "extra_overlays": [{"name": path.name, "sha256": file_sha256(path)} for path in profile.extra_paths],
        "overrides": list(overrides),
    }
    try:
        manifest = read_manifest(directory)
    except (OSError, ValueError) as exc:
        return CheckResult("profile", title, FAIL, f"no usable params/{MANIFEST_NAME}", [str(exc)], data)
    for item in files:
        item["canonical"] = item["in_params_dir"] and manifest.get(item["name"]) == item["sha256"]

    statuses: list[str] = []
    details: list[str] = []
    in_dir = [path for path in profile.paths if path.resolve().parent == directory.resolve()]
    tampered = _manifest_problems(in_dir, manifest, "profile file")
    if tampered:
        statuses.append(FAIL)
        details += tampered
    custom = bool(overrides) or not all(item["canonical"] for item in files)
    if custom and not tampered:
        try:
            reference = load_profile(profile.battery, profile.env, profile.opendroneid, directory)
        except (OSError, ValueError) as exc:
            return CheckResult("profile", title, FAIL, "canonical profile cannot be loaded", [str(exc)], data)
        reference_problems = _manifest_problems(reference.paths, manifest, "canonical file")
        if reference_problems:
            statuses.append(FAIL)
            details += reference_problems
        else:
            weakened = weakened_settings(merge_profiles(reference.files), merge_profiles(profile.files))
            data["weakened"] = [str(change) for change in weakened]
            if weakened:
                statuses.append(FAIL)
                origin = ", ".join(overrides) or "files outside params/"
                details.append(f"custom profile ({origin}) weakens {len(weakened)} safety setting(s):")
                details += [str(change) for change in weakened]
            else:
                statuses.append(WARN)
                details.append(
                    f"custom profile ({', '.join(overrides) or 'files outside params/'}): no safety setting is weaker than "
                    "the canonical profile, but this report is not a flight sign-off"
                )
    for item in files:
        if not item["in_params_dir"]:
            details.append(f"{item['name']}: not the file in params/ (SHA-256 {item['sha256'][:12]})")
    status = worst(statuses)
    if status == PASS:
        summary = f"{len(files)} canonical profile files, SHA-256 match params/{MANIFEST_NAME}"
    elif data.get("weakened"):
        summary = f"custom profile weakens {len(data['weakened'])} safety setting(s)"
    elif tampered:
        summary = f"{len(tampered)} profile file(s) differ from params/{MANIFEST_NAME}"
    elif status == FAIL:
        summary = "canonical profile files differ from the manifest"
    else:
        summary = "custom profile, not a flight sign-off"
    data["canonical"] = status == PASS
    return CheckResult("profile", title, status, summary, details, data)
