#!/usr/bin/env python3
"""Live ArduCopter SITL verification of the parameter profiles, the two Lua
safety scripts and the preflight CLI.

    python3 tools/verify_sitl.py all
    python3 tools/verify_sitl.py params watchdog

Scenarios:
    params      load every profile combination (two passes and a reboot each),
                read every value back, list names this SITL build does not have
    lua_boot    boot with both scripts, require zero Lua errors (with a
                negative control that proves errors are detected)
    watchdog    companion heartbeat loss in GUIDED: LOITER, pilot override,
                re-arm on GUIDED entry, low battery: LAND
    battery     smart_battery_guard.lua with the LiPo and the Li-ion profile
    indoor      indoor profile: arm and hover without GPS, height limit
    preflight   run the preflight CLI against SITL (pass and fail cases)

Each scenario writes a transcript to verification/. Exit code 0 means every
assertion passed. Needs ARDUPILOT_SITL_BIN (see tools/sitl_harness.py).
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "tools"))

from sitl_harness import COPTER_MODES, Link, ParamNotFound, Sitl, SitlError  # noqa: E402

from preflight_cli.checks import FW_TYPE_NAMES, decode_flight_sw_version  # noqa: E402
from preflight_cli.params import (  # noqa: E402
    ParamEntry,
    load_metadata,
    parse_param_file,
    script_params_from_dir,
    values_equal,
)
from preflight_cli.profiles import BASE_FILE, BATTERY_FILES, ENV_FILES, OPENDRONEID_FILE  # noqa: E402

from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v10 import ardupilotmega as mavlink1  # noqa: E402

MAV = mavutil.mavlink
PARAMS_DIR = REPO_ROOT / "params"
SCRIPTS = sorted((REPO_ROOT / "scripts").glob("*.lua"))
BENCH_OVERRIDES = REPO_ROOT / "tests" / "sitl" / "sitl_bench_overrides.param"
FLIGHT_OVERRIDES = REPO_ROOT / "tests" / "sitl" / "sitl_flight_overrides.param"
METADATA = REPO_ROOT / "data" / "arducopter_4_7_2_param_metadata.json"

GUIDED, LOITER, LAND, ALT_HOLD, STABILIZE = (
    COPTER_MODES["GUIDED"],
    COPTER_MODES["LOITER"],
    COPTER_MODES["LAND"],
    COPTER_MODES["ALT_HOLD"],
    COPTER_MODES["STABILIZE"],
)

STREAMS = {
    MAV.MAVLINK_MSG_ID_HEARTBEAT: 5,
    MAV.MAVLINK_MSG_ID_SYS_STATUS: 4,
    MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5,
    MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 2,
    MAV.MAVLINK_MSG_ID_RC_CHANNELS: 5,
    MAV.MAVLINK_MSG_ID_SIMSTATE: 5,
    MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 5,
}


class Recorder:
    """Transcript and assertions of one scenario."""

    def __init__(self, name: str, sample_dir: Path | None = None) -> None:
        self.name = name
        self.t0 = time.time()
        self.lines: list[str] = []
        self.failures = 0
        self.asserts = 0
        # where the preflight scenario keeps one example report of each verdict
        self.sample_dir = sample_dir

    def log(self, text: str) -> None:
        # no local account name or home path in a transcript
        text = text.replace(str(Path.home()), "~")
        line = f"[{time.time() - self.t0:7.2f}] {text}"
        self.lines.append(line)
        print(line, flush=True)

    def check(self, condition: bool, text: str) -> bool:
        self.asserts += 1
        if not condition:
            self.failures += 1
        self.log(f"ASSERT {'PASS' if condition else 'FAIL'}: {text}")
        return bool(condition)

    def save(self, out_dir: Path) -> None:
        out_dir.mkdir(parents=True, exist_ok=True)
        verdict = "PASS" if self.failures == 0 else "FAIL"
        header = [
            f"scenario: {self.name}",
            f"result: {verdict} ({self.asserts - self.failures} of {self.asserts} assertions passed)",
            "",
        ]
        (out_dir / f"sitl_{self.name}.txt").write_text("\n".join(header + self.lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------


def profile_entries(battery: str, env: str, odid: bool = False, extra: tuple[Path, ...] = ()) -> list[ParamEntry]:
    """Every line of every file, in vehicle load order."""
    files = [PARAMS_DIR / BASE_FILE, PARAMS_DIR / BATTERY_FILES[battery], PARAMS_DIR / ENV_FILES[env]]
    if odid:
        files.append(PARAMS_DIR / OPENDRONEID_FILE)
    files += list(extra)
    entries: list[ParamEntry] = []
    for path in files:
        entries.extend(parse_param_file(path).entries)
    return entries


def final_values(entries: list[ParamEntry]) -> dict[str, ParamEntry]:
    return {entry.name: entry for entry in entries}


def load_entries(gcs: Link, entries: list[ParamEntry], patient: bool = False) -> dict[str, list[str]]:
    """PARAM_SET every entry in order with readback. The first pass is quick
    (names of hidden groups do not answer yet); the second pass is patient."""
    outcome: dict[str, list[str]] = {"ok": [], "missing": [], "mismatch": []}
    for entry in entries:
        try:
            readback = gcs.set_param(entry.name, entry.value, timeout=1.5 if patient else 0.5, retries=3 if patient else 2)
        except ParamNotFound:
            outcome["missing"].append(entry.name)
            continue
        if values_equal(entry.value, readback):
            outcome["ok"].append(entry.name)
        else:
            outcome["mismatch"].append(f"{entry.name} sent {entry.value:g} read {readback:g}")
    return outcome


def firmware_string(gcs: Link) -> str:
    """Version and git hash that the running SITL binary reports."""
    for _ in range(8):
        gcs.request_message(MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION)
        try:
            gcs.wait(lambda: gcs.last.get("AUTOPILOT_VERSION"), 2.0, "AUTOPILOT_VERSION")
        except SitlError:
            continue
        msg = gcs.last["AUTOPILOT_VERSION"]
        major, minor, patch, fw_type = decode_flight_sw_version(msg.flight_sw_version)
        git_hash = "".join(chr(c) for c in msg.flight_custom_version if 32 <= c < 127)
        return f"ArduCopter V{major}.{minor}.{patch}-{FW_TYPE_NAMES.get(fw_type, fw_type)} ({git_hash})"
    return "unknown"


def setup_streams(gcs: Link) -> None:
    for msg_id, hz in STREAMS.items():
        gcs.request_interval(msg_id, hz)


def reconnect(sitl: Sitl, gcs: Link | None) -> Link:
    """Reboot: stop the process, start it again on the same eeprom."""
    if gcs is not None:
        gcs.close()
    sitl.stop()
    sitl.start()
    link = sitl.gcs_link()
    setup_streams(link)
    return link


def boot_with_profile(
    rec: Recorder,
    battery: str,
    env: str,
    odid: bool = False,
    extra: tuple[Path, ...] = (),
    post_sets: dict[str, float] | None = None,
    serial_args: dict[int, str] | None = None,
) -> tuple[Sitl, Link]:
    """Wipe, load the profile in two passes with a reboot after each, apply
    scenario-specific values, reboot, return a fresh ground station link."""
    sitl = Sitl(lua_scripts=SCRIPTS, serial_args=serial_args)
    sitl.start(wipe=True)
    gcs = sitl.gcs_link()
    entries = profile_entries(battery, env, odid, extra)
    names = ", ".join(sorted({e.source for e in entries}, key=[e.source for e in entries].index))
    first = load_entries(gcs, entries)
    gcs = reconnect(sitl, gcs)
    second = load_entries(gcs, entries, patient=True)
    rec.log(
        f"profile [{names}] pass 1: {len(first['ok'])} set, {len(first['missing'])} not yet present; "
        f"pass 2: {len(second['ok'])} set, {len(second['missing'])} missing, {len(second['mismatch'])} mismatched"
    )
    for name, value in (post_sets or {}).items():
        gcs.set_param(name, value)
        rec.log(f"scenario value: {name} = {value:g}")
    gcs = reconnect(sitl, gcs)
    return sitl, gcs


def wait_scripts(gcs: Link) -> None:
    """Both scripts print a banner when their parameter tables are ready."""
    gcs.wait_text("WDG: companion watchdog ready", 40.0)
    gcs.wait_text("SBG: battery guard ready", 40.0)


def spin(seconds: float, *links: Link) -> None:
    end = time.time() + seconds
    while time.time() < end:
        for link in links:
            link.pump(0.02)


def baseline_rc() -> dict[int, int]:
    # sticks centred, throttle low, arm low, mode position 1, estop low, EKF source low
    return {1: 1500, 2: 1500, 3: 1000, 4: 1500, 5: 1000, 6: 1165, 7: 1000, 8: 1000}


def prearm_ok(gcs: Link) -> bool:
    status = gcs.last.get("SYS_STATUS")
    return bool(status and status.onboard_control_sensors_health & MAV.MAV_SYS_STATUS_PREARM_CHECK)


def wait_ready_to_arm(rec: Recorder, gcs: Link, timeout: float = 120.0, others: tuple[Link, ...] = ()) -> None:
    # BRD_SAFETY_DEFLT,1: the safety switch blocks arming until it is pressed.
    # SAFETY_SWITCH_STATE_DANGEROUS (1) is the simulator's "press".
    result = gcs.command_long(MAV.MAV_CMD_DO_SET_SAFETY_SWITCH_STATE, 1)
    rec.log(f"safety switch pressed (MAV_CMD_DO_SET_SAFETY_SWITCH_STATE, result {result})")
    start = time.time()
    try:
        gcs.wait(lambda: prearm_ok(gcs), timeout, "pre-arm check healthy", others)
    except SitlError:
        recent = [t for t in gcs.texts_since(0) if t.startswith("PreArm")][-6:]
        rec.log(f"pre-arm never became healthy: {recent}")
        raise
    rec.log(f"pre-arm check healthy after {time.time() - start:.0f} s")


def takeoff_guided(rec: Recorder, gcs: Link, alt_m: float = 5.0, others: tuple[Link, ...] = ()) -> None:
    gcs.set_mode(GUIDED)
    gcs.arm()
    gcs.takeoff(alt_m)
    gcs.wait(lambda: (gcs.rel_alt_m() or 0) >= alt_m - 0.5, 40.0, f"altitude {alt_m} m", others)
    # In GUIDED the sticks are ignored. The pilot keeps the throttle centred so
    # that a change to LOITER holds height.
    gcs.rc_override_values[3] = 1500
    rec.log(f"armed in GUIDED, hovering at {gcs.rel_alt_m():.1f} m, throttle stick centred")


def wdg_texts(gcs: Link, start: int) -> list[str]:
    return [t for t in gcs.texts_since(start) if t.startswith("WDG:")]


def sbg_texts(gcs: Link, start: int) -> list[str]:
    return [t for t in gcs.texts_since(start) if t.startswith("SBG:")]


def lua_error_texts(gcs: Link) -> list[str]:
    return [t for t in gcs.texts_since(0) if t.startswith("Lua:") or "internal error" in t or t.startswith("Scripting:")]


def battery_volts(gcs: Link) -> float:
    return gcs.last["SYS_STATUS"].voltage_battery / 1000.0


def battery_amps(gcs: Link) -> float:
    return gcs.last["SYS_STATUS"].current_battery / 100.0


def companion_link(sitl: Sitl) -> Link:
    """The Raspberry Pi 5 stand-in on SERIAL2 (TELEM2): system 1, component 191."""
    return sitl.serial_link(
        2,
        source_system=1,
        source_component=MAV.MAV_COMP_ID_ONBOARD_COMPUTER,
        heartbeat_type=MAV.MAV_TYPE_ONBOARD_CONTROLLER,
        heartbeat_hz=1.0,
    )


# ---------------------------------------------------------------------------
# scenario: params
# ---------------------------------------------------------------------------


def scenario_params(rec: Recorder) -> dict:
    metadata = load_metadata(METADATA)
    script_params = script_params_from_dir(REPO_ROOT / "scripts")
    summary: dict = {"combinations": []}
    all_missing: set[str] = set()
    combos = [
        (battery, env, odid)
        for battery in sorted(BATTERY_FILES)
        for env in sorted(ENV_FILES)
        for odid in (False, True)
    ]
    for battery, env, odid in combos:
        label = f"base + {battery} + {env}" + (" + opendroneid" if odid else "")
        entries = profile_entries(battery, env, odid)
        expected = final_values(entries)
        with Sitl(lua_scripts=SCRIPTS) as sitl:
            sitl.start(wipe=True)
            gcs = sitl.gcs_link()
            if not summary.get("sitl_version"):
                summary["sitl_version"] = firmware_string(gcs)
                rec.log(f"SITL firmware (AUTOPILOT_VERSION): {summary['sitl_version']}")
                rec.log(f"parameter metadata: {metadata.firmware} ({metadata.git_commit[:8]}), {len(metadata.params)} names")
            first = load_entries(gcs, entries)
            gcs = reconnect(sitl, gcs)
            second = load_entries(gcs, entries, patient=True)
            gcs = reconnect(sitl, gcs)
            vehicle = gcs.fetch_all_params()
            gcs.pump(6.0)
            lua_errors = lua_error_texts(gcs)
            config_errors = [t for t in gcs.texts_since(0) if "Config Error" in t or "Config error" in t]
            gcs.close()
        verified = [n for n, e in expected.items() if n in vehicle and values_equal(e.value, vehicle[n])]
        wrong = [
            f"{n} file {e.value:g} vehicle {vehicle[n]:g}"
            for n, e in expected.items()
            if n in vehicle and not values_equal(e.value, vehicle[n])
        ]
        absent = sorted(n for n in expected if n not in vehicle)
        all_missing.update(absent)
        rec.log(
            f"{label}: {len(expected)} names; pass 1 set {len(set(first['ok']))}, deferred {len(set(first['missing']))}; "
            f"pass 2 set {len(set(second['ok']))}, missing {len(set(second['missing']))}; "
            f"after reboot verified {len(verified)}, wrong {len(wrong)}, absent in SITL {len(absent)}"
        )
        if absent:
            rec.log(f"    absent in this SITL build: {', '.join(absent)}")
        rec.check(not wrong, f"{label}: every value present in SITL reads back as written ({len(verified)} verified)")
        rec.check(not second["mismatch"], f"{label}: zero PARAM_SET readback mismatches")
        rec.check(
            all(name in metadata for name in absent),
            f"{label}: every name absent in SITL is a firmware name in the 4.7.2 metadata (hardware-only)",
        )
        rec.check(
            all(name in vehicle for name in expected if name in script_params),
            f"{label}: all script parameters (WDG_*, SBG_*) exist after the second pass",
        )
        rec.check(not lua_errors and not config_errors, f"{label}: no Lua or config error text after the final boot")
        summary["combinations"].append(
            {
                "label": label,
                "names": len(expected),
                "verified": len(verified),
                "wrong": wrong,
                "absent_in_sitl": absent,
                "pass1_deferred": sorted(set(first["missing"])),
            }
        )
    summary["absent_in_sitl_union"] = sorted(all_missing)
    rec.log(f"names absent in this SITL build, all combinations: {sorted(all_missing) or 'none'}")
    return summary


# ---------------------------------------------------------------------------
# scenario: lua_boot
# ---------------------------------------------------------------------------


def scenario_lua_boot(rec: Recorder) -> dict:
    sitl, gcs = boot_with_profile(rec, "zeee", "outdoor", extra=(BENCH_OVERRIDES,))
    try:
        spin(15.0, gcs)
        texts = gcs.texts_since(0)
        for text in texts:
            if text.startswith(("WDG:", "SBG:", "Lua", "Scripting")):
                rec.log(f"STATUSTEXT: {text}")
        vehicle = gcs.fetch_all_params()
        script_params = script_params_from_dir(REPO_ROOT / "scripts")
        rec.check(vehicle.get("SCR_ENABLE") == 1, "SCR_ENABLE is 1")
        rec.check(any("WDG: companion watchdog ready" in t for t in texts), "companion_watchdog.lua start banner seen")
        rec.check(any("SBG: battery guard ready" in t for t in texts), "smart_battery_guard.lua start banner seen")
        rec.check(all(name in vehicle for name in script_params), f"all {len(script_params)} script parameters registered")
        rec.check(not lua_error_texts(gcs), "zero Lua error STATUSTEXT in 15 s of running")
        stdout = sitl.stdout_text()
        rec.check("Lua:" not in stdout and "lua error" not in stdout.lower(), "no Lua error in SITL stdout")
    finally:
        gcs.close()
        sitl.cleanup()

    # negative control: a script with a syntax error must be reported
    with tempfile.TemporaryDirectory() as tmp:
        broken = Path(tmp) / "broken_on_purpose.lua"
        broken.write_text("local x = = 1\n", encoding="utf-8")
        with Sitl(lua_scripts=[broken]) as sitl2:
            sitl2.start(wipe=True)
            link = sitl2.gcs_link()
            link.set_param("SCR_ENABLE", 1)
            link = reconnect(sitl2, link)
            spin(8.0, link)
            errors = lua_error_texts(link)
            rec.log(f"negative control (broken script): {errors[:2]}")
            rec.check(bool(errors), "negative control: a broken script produces a Lua error STATUSTEXT")
            link.close()
    return {}


# ---------------------------------------------------------------------------
# scenario: watchdog
# ---------------------------------------------------------------------------


def scenario_watchdog(rec: Recorder) -> dict:
    result: dict = {}
    sitl, gcs = boot_with_profile(rec, "zeee", "outdoor", extra=(BENCH_OVERRIDES, FLIGHT_OVERRIDES))
    comp = None
    try:
        gcs.rc_override_values = baseline_rc()
        wait_scripts(gcs)
        gcs.set_param("SIM_BATT_VOLTAGE", 16.6)
        comp = companion_link(sitl)
        others = (comp,)
        timeout_ms = gcs.get_param("WDG_TIMEOUT_MS")
        rec.log(f"WDG_TIMEOUT_MS = {timeout_ms:g}, WDG_SYSID = {gcs.get_param('WDG_SYSID'):g}, WDG_COMPID = {gcs.get_param('WDG_COMPID'):g}")
        rec.log("companion heartbeat running at 1 Hz on SERIAL2 (system 1, component 191)")
        wait_ready_to_arm(rec, gcs, others=others)

        # --- 1. heartbeat loss in GUIDED -> LOITER -------------------------
        mark = len(gcs.statustexts)
        takeoff_guided(rec, gcs, 5.0, others)
        rec.check(any("WDG: watching companion" in t for t in wdg_texts(gcs, mark)), "watchdog reported the GUIDED entry")
        spin(8.0, gcs, comp)
        rec.check(gcs.mode() == GUIDED, "8 s in GUIDED with a 1 Hz companion heartbeat: no false trip")
        mark = len(gcs.statustexts)
        comp.heartbeat_enabled = False
        t_last_hb = comp.last_hb_sent_wall
        rec.log("companion heartbeat STOPPED")
        hit = gcs.wait_text("WDG: companion lost", 6.0, start=mark, others=others)
        latency = hit[0] - t_last_hb
        rec.log(f"STATUSTEXT (severity {hit[1]}): {hit[2]}")
        gcs.wait(lambda: gcs.mode() == LOITER, 3.0, "mode LOITER", others)
        rec.log(f"mode is now LOITER, {latency:.2f} s after the last companion heartbeat")
        rec.check("GUIDED to LOITER" in hit[2], "STATUSTEXT names the transition GUIDED to LOITER")
        rec.check(1.5 < latency <= 2.5, f"transition came more than 1.5 s and at most 2.5 s after the last heartbeat ({latency:.2f} s)")
        rec.check(gcs.armed(), "vehicle still armed and flying in LOITER")
        result["loiter_latency_s"] = round(latency, 2)
        result["loiter_text"] = hit[2]

        # --- 2. no repeated mode switches ----------------------------------
        spin(6.0, gcs, comp)
        after = wdg_texts(gcs, mark)
        rec.check(len(after) == 1, f"6 s later: exactly one watchdog message since the loss ({after})")
        rec.check(gcs.mode() == LOITER, "mode still LOITER, no further switch")

        # --- 3. heartbeat back, pilot returns to GUIDED: watchdog re-arms ---
        mark = len(gcs.statustexts)
        comp.heartbeat_enabled = True
        gcs.wait_text("WDG: companion heartbeat back", 4.0, start=mark, others=others)
        rec.log("companion heartbeat RESUMED: 'WDG: companion heartbeat back'")
        gcs.set_mode(GUIDED)
        gcs.wait_text("WDG: watching companion", 3.0, start=mark, others=others)
        spin(5.0, gcs, comp)
        rec.check(gcs.mode() == GUIDED, "back in GUIDED with the heartbeat present: watchdog re-armed, 5 s without a trip")

        # --- 4. pilot leaves GUIDED before the timeout: watchdog stays quiet -
        mark = len(gcs.statustexts)
        comp.heartbeat_enabled = False
        rec.log("companion heartbeat STOPPED, pilot selects ALT_HOLD within 0.5 s")
        spin(0.4, gcs, comp)
        gcs.set_mode(ALT_HOLD)
        spin(5.0, gcs, comp)
        rec.check(gcs.mode() == ALT_HOLD, "pilot mode ALT_HOLD kept for 5 s with the companion lost")
        rec.check(not any("GUIDED to" in t or "LAND" in t for t in wdg_texts(gcs, mark)), "no watchdog mode change outside GUIDED")

        # --- 5. pilot re-enters GUIDED with the companion still lost --------
        mark = len(gcs.statustexts)
        t_enter = time.time()
        gcs.set_mode(GUIDED)
        hit = gcs.wait_text("WDG: companion lost", 6.0, start=mark, others=others)
        latency = hit[0] - t_enter
        gcs.wait(lambda: gcs.mode() == LOITER, 3.0, "mode LOITER", others)
        rec.log(f"STATUSTEXT: {hit[2]}")
        rec.check(1.3 < latency <= 2.6, f"GUIDED entry without a companion: one full timeout, then LOITER ({latency:.2f} s after entry)")
        spin(4.0, gcs, comp)
        rec.check(len([t for t in wdg_texts(gcs, mark) if "GUIDED to" in t]) == 1, "one switch for this GUIDED entry")

        # --- 6. low battery branch: GUIDED -> LAND --------------------------
        comp.heartbeat_enabled = True
        gcs.wait_text("WDG: companion heartbeat back", 4.0, start=mark, others=others)
        gcs.set_mode(GUIDED)
        spin(3.0, gcs, comp)
        low_volt = gcs.get_param("BATT_LOW_VOLT")
        crt_volt = gcs.get_param("BATT_CRT_VOLT")
        gcs.set_param("SIM_BATT_VOLTAGE", 14.5)
        gcs.wait(lambda: battery_volts(gcs) < low_volt, 6.0, "battery voltage below BATT_LOW_VOLT", others)
        spin(5.5, gcs, comp)
        volts = battery_volts(gcs)
        rec.log(f"simulated pack lowered: {volts:.2f} V measured (BATT_LOW_VOLT {low_volt:g}, BATT_CRT_VOLT {crt_volt:g})")
        rec.check(crt_volt < volts < low_volt, "measured voltage is below the low threshold and above the critical threshold")
        rec.check(gcs.mode() == GUIDED, "still in GUIDED (battery failsafe timer of 10 s has not expired)")
        mark = len(gcs.statustexts)
        comp.heartbeat_enabled = False
        t_last_hb = comp.last_hb_sent_wall
        rec.log("companion heartbeat STOPPED with the battery low")
        hit = gcs.wait_text("WDG: companion lost", 6.0, start=mark, others=others)
        latency = hit[0] - t_last_hb
        gcs.wait(lambda: gcs.mode() == LAND, 3.0, "mode LAND", others)
        rec.log(f"STATUSTEXT (severity {hit[1]}): {hit[2]}")
        rec.log(f"mode is now LAND, {latency:.2f} s after the last companion heartbeat")
        rec.check("low batt, LAND" in hit[2], "STATUSTEXT names the low battery and LAND")
        rec.check(1.5 < latency <= 2.5, f"transition came more than 1.5 s and at most 2.5 s after the last heartbeat ({latency:.2f} s)")
        result["land_latency_s"] = round(latency, 2)
        result["land_text"] = hit[2]
        # the battery failsafe (RTL) fires during the landing: LAND must be kept
        gcs.wait(lambda: not gcs.armed(), 60.0, "landed and disarmed", others)
        fs_texts = [t for t in gcs.texts_since(mark) if "Battery" in t or "Failsafe" in t]
        rec.log(f"landing finished, disarmed. Failsafe texts during the landing: {fs_texts}")
        rec.check(gcs.mode() == LAND, "mode stayed LAND until touchdown (battery failsafe did not pull it into RTL)")
        rec.check(len([t for t in wdg_texts(gcs, mark) if "LAND" in t]) == 1, "one watchdog switch in the low battery case")
        rec.check(not lua_error_texts(gcs), "zero Lua errors during the whole scenario")
    finally:
        if comp is not None:
            comp.close()
        gcs.close()
        sitl.cleanup()
    return result


# ---------------------------------------------------------------------------
# scenario: battery guard
# ---------------------------------------------------------------------------


def settle_guard(gcs: Link, seconds: float = 9.0) -> tuple[float, float, float, float]:
    """Let the 2 s resting voltage filter and the 2 s debounce settle, then
    return (measured V, amps, SBG_VREST, SBG_PCT)."""
    spin(seconds, gcs)
    return battery_volts(gcs), battery_amps(gcs), gcs.named["SBG_VREST"], gcs.named["SBG_PCT"]


def battery_case(rec: Recorder, battery: str, steps: list[tuple[float, str]]) -> dict:
    """steps: (resting pack voltage, expected alert: "none", "warning", "critical")."""
    chem_name = "Li-ion" if battery == "auline" else "LiPo"
    result: dict = {"steps": []}
    sitl, gcs = boot_with_profile(
        rec,
        battery,
        "outdoor",
        extra=(BENCH_OVERRIDES, FLIGHT_OVERRIDES),
        # this scenario flies through low voltages on purpose: the firmware
        # battery failsafe and the companion watchdog are held off
        post_sets={"BATT_FS_LOW_ACT": 0, "BATT_FS_CRT_ACT": 0, "WDG_ENABLE": 0},
    )
    try:
        gcs.rc_override_values = baseline_rc()
        wait_scripts(gcs)
        res_mohm = gcs.get_param("SBG_RES_MOHM")
        gcs.set_param("SIM_BATT_RES_OHM", res_mohm / 1000.0)
        gcs.set_param("SIM_BATT_VOLTAGE", 16.6)
        rec.log(
            f"{chem_name} profile: SBG_CHEM {gcs.get_param('SBG_CHEM'):g}, SBG_RES_MOHM {res_mohm:g}, "
            f"SBG_WARN_PCT {gcs.get_param('SBG_WARN_PCT'):g}, SBG_CRIT_PCT {gcs.get_param('SBG_CRIT_PCT'):g}; "
            f"simulated pack resistance set to {res_mohm / 1000.0:g} ohm"
        )
        rec.check(any(f"SBG: battery guard ready, {chem_name} 4S" in t for t in gcs.texts_since(0)),
                  f"start banner reports {chem_name} 4S")
        wait_ready_to_arm(rec, gcs)
        takeoff_guided(rec, gcs, 5.0)
        spin(12.0, gcs)

        for resting, expected in steps:
            mark = len(gcs.statustexts)
            gcs.set_param("SIM_BATT_VOLTAGE", resting)
            volts, amps, vrest, pct = settle_guard(gcs)
            texts = sbg_texts(gcs, mark)
            alerts = [t for t in texts if "reserve warning" in t or "CRITICAL" in t]
            sag = resting - volts
            rec.log(
                f"resting {resting:.2f} V ({resting / 4:.3f} V/cell): measured {volts:.2f} V at {amps:.1f} A "
                f"(sag {sag:.2f} V), SBG_VREST {vrest:.3f} V/cell, SBG_PCT {pct:.0f}"
            )
            for text in texts:
                rec.log(f"    STATUSTEXT: {text}")
            rec.check(abs(vrest * 4 - resting) < 0.10, f"sag compensation: estimated resting voltage {vrest * 4:.2f} V is within 0.10 V of the true {resting:.2f} V")
            if expected == "none":
                rec.check(not alerts, f"no reserve alert at {resting / 4:.3f} V/cell ({chem_name})")
            elif expected == "warning":
                rec.check(any("reserve warning" in t for t in alerts) and not any("CRITICAL" in t for t in alerts),
                          f"reserve WARNING at {resting / 4:.3f} V/cell ({chem_name})")
            else:
                rec.check(any("CRITICAL" in t for t in alerts), f"reserve CRITICAL at {resting / 4:.3f} V/cell ({chem_name})")
            result["steps"].append(
                {"resting_v": resting, "measured_v": round(volts, 2), "amps": round(amps, 1),
                 "vrest_cell": round(vrest, 3), "pct": round(pct, 1), "expected": expected, "texts": texts}
            )
        rec.check(sag > 0.25, f"the load sag in this run was real ({sag:.2f} V), so the compensation was exercised")

        # sag alert: lower the limit below the present estimated sag
        gcs.set_param("SIM_BATT_VOLTAGE", 16.6)
        spin(9.0, gcs)
        amps = battery_amps(gcs)
        sag_cell_mv = amps * res_mohm / 4.0
        mark = len(gcs.statustexts)
        gcs.set_param("SBG_SAG_MV", round(sag_cell_mv * 0.6))
        hit = gcs.wait_text("SBG: sag", 10.0, start=mark)
        rec.log(f"SBG_SAG_MV set to {round(sag_cell_mv * 0.6)} (present sag {sag_cell_mv:.0f} mV/cell at {amps:.1f} A)")
        rec.log(f"    STATUSTEXT: {hit[2]}")
        rec.check("pack stressed" in hit[2], "sag alert raised when the estimated sag per cell exceeds SBG_SAG_MV")
        gcs.set_param("SBG_SAG_MV", 0)

        # high load. In this SITL frame model a 22 m/s wind changes hover power by
        # about 2 percent, and the model keeps hover power constant when the mass
        # changes. The sustained extra draw of a headwind is therefore produced
        # with the hover current reference of the frame model (17 A to 24 A).
        probe = 14.34 if battery == "auline" else 16.6
        gcs.set_param("SIM_BATT_VOLTAGE", probe)
        mark = len(gcs.statustexts)
        volts, amps, vrest, pct = settle_guard(gcs)
        base_power = volts * amps
        calm_alerts = [t for t in sbg_texts(gcs, mark) if "reserve" in t]
        rec.log(f"normal load: {base_power:.0f} W, resting {probe:.2f} V, SBG_PCT {pct:.0f}, SBG_LOAD {gcs.named.get('SBG_LOAD', 0):.0f}, reserve alerts {calm_alerts}")
        rec.check(not calm_alerts, f"no reserve alert at {pct:.0f} percent under normal load")
        mark = len(gcs.statustexts)
        gcs.set_param("SIM_FRM_REF_AMP", 24)
        hit = gcs.wait_text("SBG: high load", 40.0, start=mark)
        power = battery_volts(gcs) * battery_amps(gcs)
        rec.log(f"simulated hover current reference 17 A -> 24 A: power {base_power:.0f} W -> {power:.0f} W, SBG_LOAD {gcs.named.get('SBG_LOAD', 0):.0f}")
        rec.log(f"    STATUSTEXT (severity {hit[1]}): {hit[2]}")
        rec.check(power > 1.3 * base_power, "the simulated load rose by more than 30 percent")
        rec.check("of hover, reserve x" in hit[2], "high load notice names the load ratio and the reserve factor")
        result["high_load_text"] = hit[2]
        if battery == "auline":
            # 26 percent is above the 20 percent warning level, and below it
            # once the level is multiplied by the load ratio.
            warn = gcs.wait_text("SBG: reserve warning", 15.0, start=mark)
            rec.log(f"    STATUSTEXT: {warn[2]}")
            rec.check(True, "under high load the reserve warning comes earlier (26 percent reserve, level raised above 26)")
        gcs.set_param("SIM_FRM_REF_AMP", 17)
        gcs.wait_text("SBG: load back to normal", 40.0, start=mark)
        rec.log("load removed: 'SBG: load back to normal'")
        rec.check(not lua_error_texts(gcs), "zero Lua errors during the whole scenario")
        gcs.set_mode(LAND)
    finally:
        gcs.close()
        sitl.cleanup()
    return result


def scenario_battery(rec: Recorder) -> dict:
    # 14.60 V (3.65 V/cell) is the same resting voltage in both runs:
    # below the LiPo knee it is critical, on the Li-ion slope it is 35 percent.
    lipo = battery_case(rec, "zeee", [(16.6, "none"), (15.4, "none"), (14.84, "warning"), (14.6, "critical")])
    liion = battery_case(rec, "auline", [(16.6, "none"), (14.6, "none"), (13.9, "warning"), (13.5, "critical")])
    lipo_pct = next(s["pct"] for s in lipo["steps"] if s["resting_v"] == 14.6)
    liion_pct = next(s["pct"] for s in liion["steps"] if s["resting_v"] == 14.6)
    rec.check(
        lipo_pct <= 10 < 30 <= liion_pct,
        f"same 14.60 V resting pack: LiPo curve gives {lipo_pct:.0f} percent (critical), Li-ion curve gives {liion_pct:.0f} percent (no alert)",
    )
    return {"lipo": lipo, "liion": liion}


# ---------------------------------------------------------------------------
# scenario: indoor
# ---------------------------------------------------------------------------


def scenario_indoor(rec: Recorder) -> dict:
    result: dict = {}
    sitl, gcs = boot_with_profile(
        rec, "zeee", "indoor", extra=(BENCH_OVERRIDES, FLIGHT_OVERRIDES), post_sets={"SIM_GPS1_ENABLE": 0, "WDG_ENABLE": 0}
    )
    try:
        gcs.rc_override_values = baseline_rc()
        wait_scripts(gcs)
        gcs.set_param("SIM_BATT_VOLTAGE", 16.6)
        rec.log(f"GPS1_TYPE {gcs.get_param('GPS1_TYPE'):g}, SIM_GPS1_ENABLE 0: no GPS at all")
        rec.log(f"FENCE_ENABLE {gcs.get_param('FENCE_ENABLE'):g}, FENCE_TYPE {gcs.get_param('FENCE_TYPE'):g}, EK3_SRC1_VELXY {gcs.get_param('EK3_SRC1_VELXY'):g}, RNGFND1_MAX {gcs.get_param('RNGFND1_MAX'):g}")
        wait_ready_to_arm(rec, gcs, timeout=120.0)
        gps = gcs.last.get("GPS_RAW_INT")
        rec.log(f"GPS_RAW_INT: {'none received' if gps is None else 'fix_type ' + str(gps.fix_type)}")
        mark = len(gcs.statustexts)
        gcs.rc_override_values[6] = 1425  # mode switch position 3: LOITER
        gcs.wait(lambda: gcs.mode() == LOITER, 5.0, "mode LOITER from the mode switch")
        # Negative control. The simulated rangefinder reads 0.00 m on the
        # ground, which is below RNGFND1_MIN. The EKF then has no terrain
        # height, so it gives no relative position and LOITER cannot arm.
        spin(8.0, gcs)
        refused_text = ""
        try:
            gcs.arm()
        except SitlError as exc:
            refused_text = str(exc)
        rec.log(f"rangefinder below RNGFND1_MIN on the ground: arm in LOITER refused: {'Need Position Estimate' in refused_text}")
        rec.check("Need Position Estimate" in refused_text, "LOITER refuses to arm while the rangefinder reads below RNGFND1_MIN on the ground")
        # The MTF-01P on the X500 V2 sits above the ground on the landing
        # gear. Simulate a 0.12 m reading on the ground.
        gcs.set_param("SIM_SONAR_OFFSET", 0.12)
        mark = len(gcs.statustexts)
        arm_start = time.time()
        refusals = 0
        while True:
            try:
                gcs.arm()
                break
            except SitlError:
                refusals += 1
                if time.time() - arm_start > 60.0:
                    raise
                spin(2.0, gcs)
        rec.log(f"rangefinder reads 0.12 m on the ground: arm accepted after {time.time() - arm_start:.0f} s ({refusals} refusals)")
        prearm = [t for t in gcs.texts_since(mark) if t.startswith("PreArm")]
        rec.check(gcs.armed(), f"armed in LOITER with no GPS and the altitude fence enabled (pre-arm texts: {prearm})")
        gcs.rc_override_values[3] = 1800
        start = time.time()
        peak = 0.0
        while time.time() - start < 25.0:
            gcs.pump(0.2)
            peak = max(peak, gcs.rel_alt_m() or 0.0)
        rng_max = gcs.get_param("RNGFND1_MAX")
        limit = max(rng_max * 0.7 - 1.0, 1.0)
        rec.log(f"25 s of full climb demand in LOITER: peak height {peak:.2f} m (limit {limit:.2f} m from RNGFND1_MAX {rng_max:g})")
        rec.check(1.0 < peak <= limit + 0.6, f"the climb stopped at the optical flow height limit ({peak:.2f} m, limit {limit:.2f} m)")
        gcs.rc_override_values[3] = 1500
        spin(3.0, gcs)
        sim0 = gcs.last["SIMSTATE"]
        spin(15.0, gcs)
        sim1 = gcs.last["SIMSTATE"]
        drift_m = (((sim1.lat - sim0.lat) * 1e-7 * 111319.5) ** 2 + ((sim1.lng - sim0.lng) * 1e-7 * 111319.5 * 0.8155) ** 2) ** 0.5
        rec.log(f"15 s hands-off LOITER on optical flow: true drift {drift_m:.2f} m")
        rec.check(drift_m < 1.5, f"position held on optical flow without GPS (drift {drift_m:.2f} m in 15 s)")
        rec.check(gcs.mode() == LOITER and gcs.armed(), "still in LOITER and armed: no EKF or fence failsafe")
        gcs.set_mode(LAND)
        gcs.wait(lambda: not gcs.armed(), 60.0, "landed and disarmed")
        rec.log("landed and disarmed")
        result = {"peak_m": round(peak, 2), "limit_m": round(limit, 2), "drift_m": round(drift_m, 2)}
        rec.check(not lua_error_texts(gcs), "zero Lua errors during the whole scenario")
    finally:
        gcs.close()
        sitl.cleanup()
    return result


# ---------------------------------------------------------------------------
# scenario: preflight CLI
# ---------------------------------------------------------------------------


class FakeMtf01p:
    """MAVLink 1 stand-in for the MicoAir MTF-01P on SERIAL4 (GPS2 port).
    Sends DISTANCE_SENSOR and OPTICAL_FLOW at 10 Hz, like the sensor does."""

    def __init__(self, sitl: Sitl) -> None:
        self.link = sitl.serial_link(4, heartbeat_type=None)
        self.mav = mavlink1.MAVLink(None, srcSystem=200, srcComponent=MAV.MAV_COMP_ID_PERIPHERAL)
        self.enabled = True
        self.distance_cm = 60
        self._last = 0.0
        self._boot = time.time()

    def pump(self, duration: float = 0.0) -> None:
        now = time.time()
        if self.enabled and now - self._last >= 0.1:
            self._last = now
            ms = int((now - self._boot) * 1000)
            messages = [
                self.mav.distance_sensor_encode(ms, 2, 1200, self.distance_cm, 0, 0, 25, 255),
                self.mav.optical_flow_encode(ms * 1000, 0, 0, 0, 0.0, 0.0, 180, -1.0),
            ]
            for message in messages:
                self.link.conn.write(message.pack(self.mav))
        self.link.pump(duration)

    def close(self) -> None:
        self.link.close()


def run_cli(rec: Recorder, args: list[str], pumps: tuple, timeout: float = 240.0) -> tuple[int, str, dict | None]:
    out_dir = tempfile.mkdtemp(prefix="x500-signoff-")
    cmd = [sys.executable, "-m", "preflight_cli"] + args + ["--out-dir", out_dir]
    rec.log("$ python3 -m preflight_cli " + " ".join(args) + " --out-dir <tmp>")
    proc = subprocess.Popen(cmd, cwd=REPO_ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    deadline = time.time() + timeout
    while proc.poll() is None and time.time() < deadline:
        for pump in pumps:
            pump.pump(0.02)
    if proc.poll() is None:
        proc.kill()
    output = proc.stdout.read()
    for line in output.splitlines():
        rec.log("    | " + re.sub(r"/tmp/x500-signoff-[^/]+/", "<out-dir>/", line))
    reports = sorted(Path(out_dir).glob("bench-signoff-*.json"))
    md_reports = sorted(Path(out_dir).glob("bench-signoff-*.md"))
    data = json.loads(reports[0].read_text(encoding="utf-8")) if reports else None
    rec.log(f"exit code {proc.returncode}; reports written: {[p.name for p in md_reports + reports]}")
    if md_reports and rec.sample_dir is not None:
        saved = rec.sample_dir
        saved.mkdir(parents=True, exist_ok=True)
        tag = {0: "pass", 1: "fail", 2: "incomplete"}.get(proc.returncode, "error")
        (saved / f"sitl-{tag}-example.md").write_text(md_reports[0].read_text(encoding="utf-8"), encoding="utf-8")
        (saved / f"sitl-{tag}-example.json").write_text(reports[0].read_text(encoding="utf-8"), encoding="utf-8")
    return proc.returncode, output, data


def scenario_preflight(rec: Recorder) -> dict:
    result: dict = {}
    sitl, gcs = boot_with_profile(
        rec, "zeee", "outdoor", odid=True, extra=(BENCH_OVERRIDES,), serial_args={4: "tcp:4"}
    )
    mtf = None
    try:
        gcs.set_param("SIM_BATT_VOLTAGE", 16.7)
        mtf = FakeMtf01p(sitl)
        rec.log("fake MTF-01P feeding DISTANCE_SENSOR and OPTICAL_FLOW (MAVLink 1) into SERIAL4; RNGFND1_TYPE 10 and FLOW_TYPE 5 as in the profile")
        spin(40.0, gcs, mtf)
        base_args = [
            "--connect", "tcp:127.0.0.1:5762", "--battery", "zeee", "--env", "outdoor", "--opendroneid",
            "--extra-overlay", str(BENCH_OVERRIDES.relative_to(REPO_ROOT)), "--sitl", "--props-off",
        ]
        code, output, data = run_cli(rec, base_args, (gcs, mtf))
        rec.check(code == 0, f"preflight CLI exit code 0 (PASS) against live SITL, got {code}")
        rec.check(data is not None and data["verdict"] == "PASS", "JSON report verdict is PASS")
        if data:
            by_id = {c["id"]: c for c in data["checks"]}
            for check_id in (
                "profile", "firmware", "params", "mtf_range", "mtf_flow", "rc_link", "rc_switches", "rc_loss", "ekf",
                "prearm", "fence", "failsafes", "scripts", "battery", "params_final", "link",
            ):
                status = by_id.get(check_id, {}).get("status")
                rec.check(status in ("PASS", "WARN"), f"check {check_id}: {status}")
            steps = by_id["rc_switches"]["data"]["steps"]
            rec.check(all(s["status"] == "PASS" for s in steps), f"all {len(steps)} switch steps PASS (arm, 6 modes, emergency stop, EKF source)")
            rec.check(data["valid_for_flight_signoff"] is False, "report is marked as not valid for a flight sign-off (simulator)")
            result["pass_counts"] = data["counts"]

        # failing case: one wrong parameter and no sensor
        gcs.set_param("FENCE_RADIUS", 80)
        mtf.enabled = False
        rec.log("fault injection: FENCE_RADIUS set to 80 on the vehicle, fake MTF-01P stopped")
        spin(6.0, gcs, mtf)
        code, output, data = run_cli(rec, base_args + ["--skip-rc-loss"], (gcs, mtf))
        rec.check(code == 1, f"preflight CLI exit code 1 (FAIL) with the faults, got {code}")
        if data:
            by_id = {c["id"]: c for c in data["checks"]}
            rec.check(by_id["params"]["status"] == "FAIL" and "FENCE_RADIUS" in json.dumps(by_id["params"]), "params check FAILS and names FENCE_RADIUS")
            rec.check(by_id["mtf_range"]["status"] == "FAIL", "rangefinder check FAILS without DISTANCE_SENSOR")
            rec.check(by_id["mtf_flow"]["status"] == "FAIL", "optical flow check FAILS without OPTICAL_FLOW")
            result["fail_counts"] = data["counts"]

        # non-interactive: read-only. The scenario link supplies the RC values,
        # the tool only reports them. Switch transitions are reported as not done.
        gcs.set_param("FENCE_RADIUS", 60)
        mtf.enabled = True
        gcs.rc_override_values = baseline_rc()
        spin(6.0, gcs, mtf)
        non_interactive = [a for a in base_args if a not in ("--sitl", "--props-off")] + ["--non-interactive"]
        code, output, data = run_cli(rec, non_interactive, (gcs, mtf))
        if data:
            by_id = {c["id"]: c for c in data["checks"]}
            rec.check(by_id["rc_switches"]["status"] == "SKIP", "switch transitions reported as NOT DONE in non-interactive mode")
            rec.check(by_id["rc_loss"]["status"] == "SKIP", "RC loss test reported as NOT DONE in non-interactive mode")
            # Outside --sitl, RC values that come only from RC overrides (channel
            # count 0) FAIL the RC link check: a flight sign-off needs the receiver.
            failed = sorted(c["id"] for c in data["checks"] if c["status"] == "FAIL")
            rc_override_only = failed == ["rc_link"] and "not from the receiver" in json.dumps(by_id["rc_link"])
            rec.check(
                (code == 2 and not failed) or (code == 1 and rc_override_only),
                f"--non-interactive exit code 2 (INCOMPLETE), or 1 with only the override-only RC link failing, got {code} {failed}",
            )
            rec.check(data["valid_for_flight_signoff"] is False, "non-interactive report is not a flight sign-off")
    finally:
        if mtf is not None:
            mtf.close()
        gcs.close()
        sitl.cleanup()
    return result


SCENARIOS = {
    "params": scenario_params,
    "lua_boot": scenario_lua_boot,
    "watchdog": scenario_watchdog,
    "battery": scenario_battery,
    "indoor": scenario_indoor,
    "preflight": scenario_preflight,
}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenarios", nargs="+", choices=sorted(SCENARIOS) + ["all"])
    parser.add_argument("--out-dir", default=str(REPO_ROOT / "verification"))
    args = parser.parse_args(argv)
    names = list(SCENARIOS) if "all" in args.scenarios else args.scenarios
    out_dir = Path(args.out_dir)
    summary: dict = {}
    failed = False
    for name in names:
        rec = Recorder(name, sample_dir=out_dir / "sample_signoff")
        rec.log(f"=== scenario {name} ===")
        try:
            data = SCENARIOS[name](rec)
        except Exception as exc:  # a timeout or a refused command is a failure of the scenario
            rec.check(False, f"scenario aborted: {type(exc).__name__}: {exc}")
            data = {}
        rec.save(out_dir)
        summary[name] = {
            "result": "PASS" if rec.failures == 0 else "FAIL",
            "assertions": rec.asserts,
            "failed": rec.failures,
            "data": data,
        }
        failed = failed or rec.failures > 0
    summary_path = out_dir / "sitl_summary.json"
    existing = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.exists() else {}
    existing.update(summary)
    summary_path.write_text(json.dumps(existing, indent=2) + "\n", encoding="utf-8")
    print()
    for name in names:
        item = summary[name]
        print(f"{name:10} {item['result']}  {item['assertions'] - item['failed']}/{item['assertions']} assertions")
    return 1 if failed else 0


if __name__ == "__main__":
    os.environ.setdefault("PYTHONUNBUFFERED", "1")
    sys.exit(main())
