"""Regression tests for the Lua safety script findings (P1-10, P1-11, P2-8,
P2-9, P2-10), in the Lua 5.3 stand-in runtime of tests/lua_sim.py.

Every test here fails on the scripts before the fix (52b6375) and passes
after it, except where a test says it guards against an over-fix.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

pytest.importorskip("lupa")

from lua_sim import LuaSim, packed_message_stock  # noqa: E402

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
WATCHDOG = SCRIPTS / "companion_watchdog.lua"
GUARD = SCRIPTS / "smart_battery_guard.lua"

STABILIZE, AUTO, GUIDED, LOITER, RTL, LAND, SMART_RTL = 0, 3, 4, 5, 6, 9, 21
NAN = float("nan")
LIPO, LIION = 0, 1


# =============================================================================
# smart_battery_guard.lua
# =============================================================================


def guard(chem=LIPO, action=0, mode=LOITER, load_params=None, **overrides) -> LuaSim:
    """Armed and flying. load_params are set before the script loads (the
    script binds non-SBG parameters once, at load)."""
    sim = LuaSim(GUARD, load_params or {})
    params = {"SBG_CHEM": chem, "SBG_CELLS": 4, "SBG_RES_MOHM": 28 if chem == LIPO else 72, "SBG_ACTION": action}
    for name, value in {**params, **overrides}.items():
        sim.set_param(name, value)
    sim.sim.batt.current = 0.0
    sim.sim.batt.remaining_pct = 100
    sim.sim.armed = True
    sim.sim.flying = True
    sim.sim.mode = mode
    return sim


def loaded_volts(rest_cell: float, amps: float, mohm: float, cells: int = 4) -> float:
    return cells * (rest_cell - amps * mohm / 1000.0 / cells)


def criticals(sim: LuaSim) -> list[str]:
    return [t for t in sim.text_strings() if "CRITICAL" in t]


# -- P1-10: the stage-2 cell floor hold must survive a noisy bounce -----------


def test_p1_10_floor_flapping_every_five_seconds_still_lands():
    """3.20 V/cell under load for 4.8 s, one 200 ms bounce to 3.31 V/cell,
    repeated. The old hold restarted on every bounce and never landed."""
    sim = guard(action=1, mode=RTL)
    sim.sim.batt.current = 17.0
    for _ in range(12):  # one minute
        for volts in [12.80] * 24 + [13.24]:
            sim.sim.batt.voltage = volts
            sim.step()
    assert LAND in sim.set_mode_calls()
    assert sim.count_text("SBG: cell floor 5s, switching to LAND") == 1


def test_p1_10_li_ion_rtl_sag_cycle_lands():
    """Li-ion at 8 percent: RTL climb load (30 A for 2 s) and cruise (20 A for
    0.4 s). 83 percent of the samples are under the 2.90 V floor."""
    sim = guard(LIION, action=1)
    sim.sim.batt.remaining_pct = 8
    for _ in range(125):  # five minutes
        for amps, steps in ((30.0, 10), (20.0, 2)):
            sim.sim.batt.current = amps
            sim.sim.batt.voltage = loaded_volts(3.40, amps, 72)
            for _ in range(steps):
                sim.step()
    assert sim.set_mode_calls()[:2] == [RTL, LAND]
    assert sim.count_text("SBG: cell floor 5s, switching to LAND") == 1


def test_p1_10_short_floor_dips_do_not_land():
    """Over-fix guard: 1 s under the floor every 5 s is not a sustained floor."""
    sim = guard(action=1, mode=RTL)
    sim.sim.batt.current = 17.0
    for _ in range(12):
        for volts in [12.80] * 5 + [15.6] * 20:
            sim.sim.batt.voltage = volts
            sim.step()
    assert LAND not in sim.set_mode_calls()


# -- P1-11: flapping between LOW and CRITICAL must not hide the alert ---------


def test_p1_11_reserve_flapping_between_warn_and_critical_is_reported():
    sim = guard()
    sim.sim.batt.voltage = 16.0
    sim.sim.batt.current = 10.0
    for _ in range(15):  # 30 s: 1 s at 15 percent, 1 s at 8 percent
        for pct in (15, 8):
            sim.sim.batt.remaining_pct = pct
            sim.run(1000)
    warnings = [t for t in sim.text_strings() if t.startswith("SBG: reserve warning")]
    assert warnings, sim.text_strings()


def test_p1_11_floor_blip_every_two_seconds_does_not_hide_the_reserve_warning():
    """Li-ion at 15 percent (a WARN), with one 200 ms floor blip (a CRITICAL
    sample) every 1.8 s. The old debounce restarted on each change."""
    sim = guard(LIION)
    sim.sim.batt.remaining_pct = 15
    for _ in range(166):  # five minutes
        for amps, steps in ((8.0, 8), (40.0, 1)):
            sim.sim.batt.current = amps
            sim.sim.batt.voltage = loaded_volts(3.50, amps, 72)
            for _ in range(steps):
                sim.step()
    assert any(t.startswith("SBG: reserve warning") for t in sim.text_strings())


def test_p1_11_one_good_sample_does_not_restart_the_critical_count():
    sim = guard()
    sim.sim.batt.voltage = 16.0
    sim.sim.batt.current = 10.0
    for _ in range(10):  # 1.8 s critical, 0.2 s warning, repeated
        sim.sim.batt.remaining_pct = 8
        for _ in range(9):
            sim.step()
        sim.sim.batt.remaining_pct = 15
        sim.step()
    assert any(t.startswith("SBG: reserve CRITICAL") for t in sim.text_strings())


# -- P2-8: NaN and 0 V never poison the guard ---------------------------------


def test_p2_8_one_nan_voltage_sample_does_not_latch_critical():
    sim = guard(action=1)
    sim.sim.batt.current = 12.0
    sim.sim.batt.voltage = 16.4
    sim.run(5000)
    sim.sim.batt.voltage = NAN
    sim.step()
    sim.sim.batt.voltage = 16.4
    sim.run(60000)
    rest = float(sim.named("SBG_VREST"))
    assert not math.isnan(rest) and 4.0 < rest < 4.3
    assert criticals(sim) == [] and sim.set_mode_calls() == []


def test_p2_8_nan_resistance_estimate_gives_no_compensation():
    sim = guard(SBG_RES_MOHM=0, action=0)
    sim.sim.batt.current = 12.0
    sim.sim.batt.voltage = 16.4
    sim.sim.batt.resistance = NAN
    sim.run(10000)
    rest = float(sim.named("SBG_VREST"))
    assert rest == pytest.approx(4.1, abs=0.01)
    assert criticals(sim) == []


def test_p2_8_nan_current_counts_as_zero_amps():
    sim = guard()
    sim.sim.batt.current = NAN
    sim.sim.batt.voltage = 16.4
    sim.run(10000)
    assert float(sim.named("SBG_VREST")) == pytest.approx(4.1, abs=0.01)
    assert criticals(sim) == []


def test_p2_8_zero_volt_readings_are_invalid_data_not_a_cell_floor():
    sim = guard(action=2)
    sim.sim.batt.voltage = 16.4
    sim.run(5000)
    sim.sim.batt.voltage = 0.0
    sim.run(3000)
    assert sim.count_text("SBG: battery data invalid") == 1
    assert not any("under load, CRITICAL" in t for t in sim.text_strings())
    sim.sim.batt.voltage = 16.4
    sim.run(5000)
    assert float(sim.named("SBG_VREST")) == pytest.approx(4.1, abs=0.01)


# -- P2-10: guard configuration and mode checks --------------------------------


def test_p2_10_wrong_cell_count_hides_an_empty_pack_no_longer():
    """SBG_CELLS 3 on a 4S pack at 3.50 V/cell reads as 4.67 V/cell: full."""
    sim = guard(SBG_CELLS=3)
    sim.sim.batt.voltage = 14.0
    sim.run(5000)
    assert sim.count_text("SBG: 4.67 V/cell implausible, check SBG_CELLS") == 1
    assert sim.count_text("SBG: battery config implausible, CRITICAL") == 1


def test_p2_10_cell_count_must_match_mot_bat_volt_max():
    sim = guard(SBG_CELLS=6, load_params={"MOT_BAT_VOLT_MAX": 16.8})
    sim.sim.batt.voltage = 16.0
    sim.run(5000)
    assert sim.count_text("SBG: SBG_CELLS 6, MOT_BAT_VOLT_MAX says 4") == 1
    ok = guard(load_params={"MOT_BAT_VOLT_MAX": 16.8})
    ok.sim.batt.voltage = 16.0
    ok.run(5000)
    assert ok.count_text("MOT_BAT_VOLT_MAX says") == 0 and criticals(ok) == []


def test_p2_10_unhealthy_monitor_while_armed_is_reported():
    sim = guard()
    sim.sim.batt.healthy = False
    sim.run(12000)
    assert 2 <= sim.count_text("SBG: battery monitor unhealthy") <= 3


def test_p2_10_smart_rtl_is_left_alone():
    sim = guard(action=2, mode=SMART_RTL)
    sim.sim.batt.remaining_pct = 8
    sim.sim.batt.voltage = 15.8
    sim.sim.batt.current = 17.0
    sim.run(10000)
    assert sim.set_mode_calls() == []


def test_p2_10_no_gps_profile_lands_instead_of_rtl():
    sim = guard(action=1, load_params={"GPS1_TYPE": 0})
    sim.sim.batt.remaining_pct = 8
    sim.sim.batt.voltage = 15.8
    sim.sim.batt.current = 17.0
    sim.run(6000)
    assert sim.set_mode_calls() == [LAND]
    assert sim.count_text("SBG: critical reserve, switching to LAND") == 1


# =============================================================================
# companion_watchdog.lua
# =============================================================================


def watchdog(**overrides) -> LuaSim:
    sim = LuaSim(WATCHDOG, {"BATT_LOW_VOLT": 14.4, "BATT_LOW_MAH": 660})
    for name, value in overrides.items():
        sim.set_param(name, value)
    sim.sim.batt.voltage = 16.0
    sim.sim.batt.capacity = 3300
    sim.sim.batt.consumed = 300
    sim.sim.armed = True
    sim.sim.flying = True
    sim.sim.mode = GUIDED
    return sim


def beat(sim: LuaSim, ms: int, chan: int = 2, volts=None) -> None:
    """Companion heartbeat every 500 ms on MAVLink channel chan."""
    for _ in range(ms // 100):
        if volts is not None:
            sim.sim.batt.voltage = volts(sim.now_ms)
        if sim.now_ms % 500 == 0:
            sim.push_message(packed_message_stock(1, 191), chan)
        sim.step()


def companion_lost(sim: LuaSim) -> list[str]:
    return [t for t in sim.text_strings() if "companion lost" in t or "no companion" in t]


# -- P2-8: NaN and 0 V never cost the low-battery LAND -------------------------


def test_p2_8_watchdog_one_nan_sample_does_not_cancel_low_battery_land():
    sim = watchdog()
    beat(sim, 2000)
    sim.sim.batt.voltage = NAN
    beat(sim, 100)
    sim.sim.batt.voltage = 16.0
    beat(sim, 54000)
    sim.sim.batt.voltage = 13.6  # under BATT_LOW_VOLT 14.4
    beat(sim, 6000)
    sim.run(3000)  # companion lost
    assert sim.set_mode_calls() == [LAND]
    assert any("low batt, LAND" in t for t in companion_lost(sim))


def test_p2_8_watchdog_zero_volt_glitches_do_not_restart_the_low_voltage_hold():
    sim = watchdog()
    beat(sim, 60000, volts=lambda ms: 0.0 if (ms // 100) % 25 == 24 else 13.6)
    sim.sim.batt.voltage = 13.6
    sim.run(2000)
    assert sim.set_mode_calls() == [LAND]


def test_p2_8_watchdog_invalid_voltage_lands_and_warns():
    sim = watchdog()
    sim.sim.batt.voltage = NAN
    beat(sim, 4000)
    assert sim.count_text("WDG: battery data invalid") == 1
    sim.run(3000)
    assert sim.set_mode_calls() == [LAND]


# -- P2-9: only allowed target modes, only heartbeats from the companion port --


def test_p2_9_watchdog_target_mode_guided_is_replaced_by_land():
    sim = watchdog(WDG_ACT_MODE=GUIDED)
    beat(sim, 2000)
    sim.run(5000)
    assert sim.set_mode_calls() == [LAND]
    assert sim.sim.mode == LAND
    assert sim.count_text("WDG: WDG_ACT_MODE 4 not allowed, LAND") == 1


def test_p2_9_watchdog_low_battery_mode_stabilize_is_replaced_by_land():
    sim = watchdog(WDG_LOWB_MODE=STABILIZE)
    sim.sim.batt.failsafed = True
    beat(sim, 2000)
    sim.run(5000)
    assert sim.set_mode_calls() == [LAND]
    assert sim.count_text("WDG: WDG_LOWB_MODE 0 not allowed, LAND") == 1


def test_p2_9_watchdog_ignores_a_spoofed_heartbeat_on_another_port():
    """The companion is silent on TELEM2. A heartbeat with its IDs arrives on
    the USB port (channel 0): it must not keep the watchdog quiet."""
    sim = watchdog()
    beat(sim, 2000)
    beat(sim, 10000, chan=0)
    assert sim.set_mode_calls() == [LOITER]
    assert len(companion_lost(sim)) == 1


def test_p2_9_watchdog_chan_minus_one_accepts_every_port():
    """Over-fix guard: WDG_CHAN -1 restores the old behaviour."""
    sim = watchdog(WDG_CHAN=-1)
    beat(sim, 2000)
    beat(sim, 10000, chan=0)
    assert sim.set_mode_calls() == []


@pytest.mark.parametrize("mode", [LOITER, RTL, LAND, 17])  # 17 BRAKE
def test_p2_9_watchdog_allowed_targets_are_kept(mode):
    """Over-fix guard: the allowed targets still work as before."""
    sim = watchdog(WDG_ACT_MODE=mode)
    beat(sim, 2000)
    sim.run(5000)
    assert sim.set_mode_calls() == [mode]
