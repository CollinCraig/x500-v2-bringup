"""Parameter file parsing, profile merging and metadata validation.

The file format is the strict subset that Mission Planner, QGroundControl and
MAVProxy all accept:

    # comment on its own line
    PARAM_NAME,VALUE

No end-of-line comments, no whitespace around the comma, one value per line.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Mapping

PARAM_LINE_RE = re.compile(r"^([A-Z][A-Z0-9_]{0,15}),(-?[0-9]+(?:\.[0-9]+)?)$")
LUA_ADD_TABLE_RE = re.compile(r"param:add_table\(\s*([A-Z_]+|\d+)\s*,\s*([A-Z_]+|\"[A-Z0-9_]+\")\s*,\s*(\d+)\s*\)")
LUA_TABLE_PREFIX_RE = re.compile(r"^local\s+PARAM_TABLE_PREFIX\s*=\s*\"([A-Z0-9_]+)\"", re.M)
LUA_BIND_ADD_RE = re.compile(r"bind_add_param\(\s*\"([A-Z0-9_]+)\"\s*,\s*(\d+)\s*,\s*(-?[0-9.]+)\s*\)")

# Relative tolerance used when a value has made a round trip through a
# MAVLink float32 PARAM_VALUE.
FLOAT32_REL_TOL = 1e-6
FLOAT32_ABS_TOL = 1e-6

# Script parameters (ParamTable, so float on the autopilot) that the Lua
# scripts use as whole numbers: MAVLink channel and IDs, mode numbers, enable
# flags, enumerations and counts. The scripts accept only an exact, finite
# whole number for each of them (anything else counts as invalid), so the
# tool compares them exactly too: 1.9999998807907104 is not 2. Keep this set
# equal to the names that scripts/*.lua read through int_value()
# (tests/test_astra_regressions.py checks it).
SCRIPT_INTEGER_PARAMS = frozenset({
    "WDG_ENABLE", "WDG_SYSID", "WDG_COMPID", "WDG_TIMEOUT_MS", "WDG_ACT_MODE", "WDG_LOWB_MODE",
    "WDG_ARMED_ONLY", "WDG_CHAN",
    "SBG_ENABLE", "SBG_CHEM", "SBG_CELLS", "SBG_ACTION", "SBG_TELEM",
})


class ParamFileError(ValueError):
    """Raised when a .param file does not follow the strict format."""


@dataclass(frozen=True)
class ParamEntry:
    name: str
    value: float
    raw: str
    line: int
    source: str


@dataclass(frozen=True)
class Issue:
    level: str  # "error" or "warning"
    name: str
    message: str
    source: str = ""

    def __str__(self) -> str:
        where = f" [{self.source}]" if self.source else ""
        return f"{self.level.upper()}: {self.name}: {self.message}{where}"


@dataclass
class ParamFile:
    path: str
    entries: list[ParamEntry] = field(default_factory=list)

    def as_dict(self) -> dict[str, float]:
        return {e.name: e.value for e in self.entries}

    def names(self) -> list[str]:
        return [e.name for e in self.entries]


def parse_param_text(text: str, source: str = "<string>") -> ParamFile:
    """Parse the text of a .param file. Raises ParamFileError on any bad line."""
    result = ParamFile(path=source)
    seen: dict[str, int] = {}
    for lineno, raw in enumerate(text.splitlines(), start=1):
        if raw.strip() == "":
            continue
        if raw.startswith("#"):
            continue
        if raw != raw.strip():
            raise ParamFileError(f"{source}:{lineno}: leading or trailing whitespace: {raw!r}")
        match = PARAM_LINE_RE.match(raw)
        if match is None:
            if "#" in raw:
                raise ParamFileError(
                    f"{source}:{lineno}: end-of-line comment is not allowed: {raw!r}"
                )
            raise ParamFileError(f"{source}:{lineno}: not PARAM_NAME,VALUE: {raw!r}")
        name, value_text = match.group(1), match.group(2)
        if name in seen:
            raise ParamFileError(
                f"{source}:{lineno}: duplicate parameter {name} (first on line {seen[name]})"
            )
        seen[name] = lineno
        result.entries.append(
            ParamEntry(name=name, value=float(value_text), raw=value_text, line=lineno, source=source)
        )
    return result


def parse_param_file(path: str | Path) -> ParamFile:
    path = Path(path)
    return parse_param_text(path.read_text(encoding="utf-8"), source=path.name)


def merge_profiles(files: Iterable[ParamFile]) -> dict[str, ParamEntry]:
    """Merge profile files in order. A later file overrides an earlier one."""
    merged: dict[str, ParamEntry] = {}
    for param_file in files:
        for entry in param_file.entries:
            merged[entry.name] = entry
    return merged


def as_int(value: float | None) -> int | None:
    """The value as an int if it is a finite, exact whole number, else None.
    1.9999998807907104 is None, not 1 and not 2: a parameter that must be a
    whole number (a channel, a mode, an enable flag) is invalid otherwise."""
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number) or not number.is_integer():
        return None
    return int(number)


def values_equal(expected: float, actual: float, integer: bool = False) -> bool:
    """Compare a file value with a value read back over MAVLink (float32).
    integer: the parameter is a whole number (see is_integer_param): only an
    exact match counts. Integers up to 2**24 survive float32 exactly, so a
    value loaded from a profile file always matches exactly."""
    if not (math.isfinite(expected) and math.isfinite(actual)):
        return False
    if integer:
        wanted = as_int(expected)
        return wanted is not None and as_int(actual) == wanted
    return math.isclose(expected, actual, rel_tol=FLOAT32_REL_TOL, abs_tol=FLOAT32_ABS_TOL)


# ---------------------------------------------------------------------------
# Metadata
# ---------------------------------------------------------------------------


@dataclass
class Metadata:
    firmware: str
    git_commit: str
    params: Mapping[str, Mapping[str, object]]

    def __contains__(self, name: str) -> bool:
        return name in self.params


def load_metadata(path: str | Path) -> Metadata:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return Metadata(
        firmware=str(data.get("firmware", "")),
        git_commit=str(data.get("git_commit", "")),
        params=data["params"],
    )


def default_metadata_path() -> Path:
    return Path(__file__).resolve().parent.parent / "data" / "arducopter_4_7_2_param_metadata.json"


_METADATA_CACHE: dict[str, Metadata] = {}


def default_metadata() -> Metadata | None:
    """The bundled 4.7.2 metadata, loaded once. None if it cannot be read."""
    key = str(default_metadata_path())
    if key not in _METADATA_CACHE:
        try:
            _METADATA_CACHE[key] = load_metadata(key)
        except (OSError, ValueError, KeyError):
            return None
    return _METADATA_CACHE[key]


def is_integer_param(name: str, metadata: Metadata | None = None) -> bool:
    """True for a parameter that only takes whole numbers: a script
    parameter of SCRIPT_INTEGER_PARAMS, a bitmask, or an enumeration whose
    values are all whole numbers (mode numbers, enable flags, failsafe
    actions, RCx_OPTION). Such a parameter is compared exactly."""
    if name in SCRIPT_INTEGER_PARAMS:
        return True
    meta = metadata if metadata is not None else default_metadata()
    if meta is None or name not in meta:
        return False
    info = meta.params[name]
    if info.get("bits") is not None:
        return True
    values = info.get("values")
    if values and not info.get("range"):
        return all(float(v).is_integer() for v in values)  # type: ignore[union-attr]
    return False


def script_params_from_lua(lua_text: str) -> dict[str, float]:
    """Return {FULL_NAME: default} for a script that uses the repo's
    bind_add_param(name, index, default) helper with PARAM_TABLE_PREFIX."""
    prefix_match = LUA_TABLE_PREFIX_RE.search(lua_text)
    if prefix_match is None:
        return {}
    prefix = prefix_match.group(1)
    found: dict[str, float] = {}
    for name, _idx, default in LUA_BIND_ADD_RE.findall(lua_text):
        found[prefix + name] = float(default)
    return found


def script_params_from_dir(scripts_dir: str | Path) -> dict[str, float]:
    found: dict[str, float] = {}
    for lua in sorted(Path(scripts_dir).glob("*.lua")):
        found.update(script_params_from_lua(lua.read_text(encoding="utf-8")))
    return found


def _is_integer(value: float) -> bool:
    return float(value).is_integer()


def validate_entry(
    entry: ParamEntry,
    metadata: Metadata,
    script_params: Mapping[str, float] | None = None,
) -> list[Issue]:
    """Validate one entry against the metadata. Script-defined parameters
    (ParamTable) are not in the firmware metadata and are checked by name."""
    script_params = script_params or {}
    issues: list[Issue] = []
    if entry.name in script_params:
        if entry.name in SCRIPT_INTEGER_PARAMS and as_int(entry.value) is None:
            issues.append(
                Issue("error", entry.name, f"value {entry.raw} is not a whole number (the script reads a whole number)", entry.source)
            )
        return issues
    if entry.name not in metadata:
        issues.append(
            Issue("error", entry.name, f"not in {metadata.firmware} metadata", entry.source)
        )
        return issues
    meta = metadata.params[entry.name]
    values = meta.get("values")
    bits = meta.get("bits")
    rng = meta.get("range")
    if rng:
        # A documented range wins. Where the metadata has both a range and a
        # value list, the list is a set of named presets inside the range
        # (ATC_ACC_P_MAX) or the single "disabled" value of a pin number
        # (BATT_VOLT_PIN), not a complete enumeration.
        low, high = float(rng[0]), float(rng[1])  # type: ignore[index]
        if not low <= entry.value <= high:
            issues.append(
                Issue("error", entry.name, f"value {entry.raw} is outside the documented range {low} to {high}", entry.source)
            )
    elif values:
        allowed = {float(v) for v in values}  # type: ignore[union-attr]
        if entry.value not in allowed:
            issues.append(
                Issue("error", entry.name, f"value {entry.raw} is not one of {sorted(allowed)}", entry.source)
            )
    elif bits is not None:
        if not _is_integer(entry.value) or entry.value < 0:
            issues.append(
                Issue("error", entry.name, f"bitmask value {entry.raw} is not a non-negative integer", entry.source)
            )
        else:
            allowed_mask = 0
            for bit in bits:  # type: ignore[union-attr]
                allowed_mask |= 1 << int(bit)
            extra = int(entry.value) & ~allowed_mask
            if extra:
                bad = [b for b in range(extra.bit_length()) if extra >> b & 1]
                issues.append(
                    Issue("error", entry.name, f"value {entry.raw} sets undocumented bits {bad}", entry.source)
                )
    return issues


def validate_file(
    param_file: ParamFile,
    metadata: Metadata,
    script_params: Mapping[str, float] | None = None,
) -> list[Issue]:
    issues: list[Issue] = []
    for entry in param_file.entries:
        issues.extend(validate_entry(entry, metadata, script_params))
    return issues


# ---------------------------------------------------------------------------
# Diffing a merged profile against a vehicle
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ParamDiff:
    name: str
    expected: float
    actual: float | None
    source: str

    @property
    def missing(self) -> bool:
        return self.actual is None


def diff_profile(
    expected: Mapping[str, ParamEntry],
    vehicle: Mapping[str, float],
) -> list[ParamDiff]:
    """Return every expected parameter that is missing on the vehicle or has
    a different value. An empty list means the vehicle matches the profile.
    A whole-number parameter (is_integer_param) must match exactly."""
    diffs: list[ParamDiff] = []
    for name, entry in expected.items():
        if name not in vehicle:
            diffs.append(ParamDiff(name, entry.value, None, entry.source))
        elif not values_equal(entry.value, vehicle[name], integer=is_integer_param(name)):
            diffs.append(ParamDiff(name, entry.value, vehicle[name], entry.source))
    return diffs
