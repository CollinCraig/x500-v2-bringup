"""Static checks of the Lua scripts: every autopilot binding that a script
calls must be in the list that was checked against
libraries/AP_Scripting/docs/docs.lua of the ArduPilot tree.

Set ARDUPILOT_SRC to an ArduPilot source tree to check the list against its
docs.lua as well.
"""

from __future__ import annotations

import os
import re
from pathlib import Path

import pytest

SCRIPTS = sorted((Path(__file__).resolve().parent.parent / "scripts").glob("*.lua"))

# Checked against docs.lua (ArduPilot tree at c8dd304, ArduCopter 4.8.0-dev).
VERIFIED_BINDINGS = {
    "param:add_table", "param:add_param",
    "gcs:send_text", "gcs:send_named_float",
    "vehicle:get_mode", "vehicle:set_mode", "vehicle:get_likely_flying",
    "arming:is_armed",
    "battery:num_instances", "battery:healthy", "battery:voltage", "battery:current_amps",
    "battery:consumed_mah", "battery:pack_capacity_mah", "battery:has_failsafed",
    "battery:get_resistance", "battery:capacity_remaining_pct",
    "mavlink:init", "mavlink:register_rx_msgid", "mavlink:receive_chan",
}
SINGLETONS = {"param", "gcs", "vehicle", "arming", "battery", "mavlink"}
CALL = re.compile(r"\b([a-z_]+):([a-z_]+)\(")


def strip_comments(text: str) -> str:
    text = re.sub(r"--\[\[.*?\]\]", "", text, flags=re.S)
    return re.sub(r"--[^\n]*", "", text)


def binding_calls(path: Path) -> set[str]:
    code = strip_comments(path.read_text(encoding="utf-8"))
    return {f"{obj}:{method}" for obj, method in CALL.findall(code) if obj in SINGLETONS}


def test_there_are_two_scripts():
    assert [p.name for p in SCRIPTS] == ["companion_watchdog.lua", "smart_battery_guard.lua"]


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_script_calls_only_verified_bindings(script):
    assert sorted(binding_calls(script) - VERIFIED_BINDINGS) == []


def test_every_verified_binding_is_used():
    used = set().union(*(binding_calls(script) for script in SCRIPTS))
    assert sorted(VERIFIED_BINDINGS - used) == []


def test_verified_bindings_exist_in_the_ardupilot_tree():
    source = os.environ.get("ARDUPILOT_SRC")
    if not source:
        pytest.skip("ARDUPILOT_SRC is not set")
    docs = (Path(source) / "libraries" / "AP_Scripting" / "docs" / "docs.lua").read_text(encoding="utf-8")
    missing = [name for name in sorted(VERIFIED_BINDINGS) if f"function {name}(" not in docs]
    assert missing == []
    assert "function mavlink:init(msg_queue_length, num_rx_msgid)" in docs
    for helper in ("function millis()", "function Parameter("):
        assert helper in docs


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_script_structure(script):
    text = script.read_text(encoding="utf-8")
    code = strip_comments(text)
    # one parameter table, one key, unique between the scripts
    assert len(re.findall(r"param:add_table\(", code)) == 1
    assert re.search(r"^local PARAM_TABLE_KEY = \d+$", text, re.M)
    # the update function runs inside pcall and the script returns it
    assert "pcall(update)" in code
    assert code.rstrip().endswith("return protected_wrapper, 1000")
    # no global assignment by accident: every top-level function is local
    assert not re.search(r"^function ", code, re.M)
    # tabs are not used
    assert "\t" not in text


def test_parameter_table_keys_and_prefixes_are_unique():
    keys = []
    prefixes = []
    for script in SCRIPTS:
        text = script.read_text(encoding="utf-8")
        keys.append(int(re.search(r"^local PARAM_TABLE_KEY = (\d+)$", text, re.M).group(1)))
        prefixes.append(re.search(r'^local PARAM_TABLE_PREFIX = "([A-Z_]+)"$', text, re.M).group(1))
    assert keys == [150, 151]
    assert prefixes == ["WDG_", "SBG_"]


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_parameter_indexes_are_unique_and_fit_the_table(script):
    code = strip_comments(script.read_text(encoding="utf-8"))
    size = int(re.search(r"param:add_table\(PARAM_TABLE_KEY, PARAM_TABLE_PREFIX, (\d+)\)", code).group(1))
    indexes = [int(i) for i in re.findall(r'bind_add_param\("[A-Z_]+", (\d+),', code)]
    assert indexes == list(range(1, len(indexes) + 1))
    assert len(indexes) <= size


@pytest.mark.parametrize("script", SCRIPTS, ids=lambda p: p.name)
def test_statustext_literals_fit_one_chunk(script):
    """Format strings can grow at run time, so the fixed part must leave room."""
    code = strip_comments(script.read_text(encoding="utf-8"))
    literals = re.findall(r'"((?:WDG|SBG): [^"]*)"', code)
    assert len(literals) >= 8
    for literal in literals:
        if "internal error" in literal or "could not" in literal:
            continue
        assert len(literal) <= 50, literal
