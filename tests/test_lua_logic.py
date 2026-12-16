"""Logic tests of the two Lua scripts in a plain Lua 5.3 runtime with
stand-in autopilot bindings (tests/lua_sim.py). Needs the `lupa` package.

These cover the branches that a SITL flight cannot reach cheaply: both
mavlink_message_t layouts, the capacity-based low battery branch, refused
mode changes, debounce, hysteresis and the per-chemistry curves.
"""

from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("lupa")

from lua_sim import LuaSim, packed_message_stock, packed_message_wide  # noqa: E402

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
WATCHDOG = SCRIPTS / "companion_watchdog.lua"
GUARD = SCRIPTS / "smart_battery_guard.lua"

STABILIZE, ALT_HOLD, GUIDED, LOITER, RTL, LAND = 0, 2, 4, 5, 6, 9
SEV_CRITICAL, SEV_WARNING, SEV_NOTICE, SEV_INFO = 2, 4, 5, 6


# =============================================================================
# companion_watchdog.lua
# =============================================================================


def watchdog(**overrides) -> LuaSim:
    params = {"BATT_LOW_VOLT": 14.4, "BATT_LOW_MAH": 660}
    params.update(overrides)
    sim = LuaSim(WATCHDOG, params)
    sim.sim.batt.voltage = 16.2
    sim.sim.batt.capacity = 3300
    sim.sim.batt.consumed = 300
    return sim


def fly_guided(sim: LuaSim, heartbeat_ms: int, period_ms: int = 1000, comp: int = 191, sysid: int = 1, wide: bool = False) -> int:
    """Armed in GUIDED with a companion heartbeat every period_ms. Returns the
    time of the last heartbeat."""
    sim.sim.armed = True
    sim.sim.flying = True
    sim.sim.mode = GUIDED
    pack = packed_message_wide if wide else packed_message_stock
    end = sim.now_ms + heartbeat_ms
    next_hb = sim.now_ms
    last_hb = sim.now_ms
    while sim.now_ms < end:
        if sim.now_ms >= next_hb:
            sim.push_message(pack(sysid, comp))
            last_hb = sim.now_ms
            next_hb += period_ms
        sim.step()
    return last_hb


def test_watchdog_registers_its_parameters_and_heartbeat():
    sim = watchdog()
    expected = {
        "WDG_ENABLE": 1, "WDG_SYSID": 1, "WDG_COMPID": 191, "WDG_TIMEOUT_MS": 1500,
        "WDG_ACT_MODE": 5, "WDG_LOWB_MODE": 9, "WDG_ARMED_ONLY": 1, "WDG_CHAN": 2,
    }
    assert sorted(str(n) for n in sim.sim.params.keys() if str(n).startswith("WDG_")) == sorted(expected)
    for name, value in expected.items():
        assert sim.param(name) == value
    assert sim.sim.tables[150].prefix == "WDG_"
    assert list(sim.sim.registered.values()) == [0]
    assert sim.text_strings() == ["WDG: companion watchdog ready sys 1 comp 191"]


def test_watchdog_keeps_profile_values_over_defaults():
    sim = watchdog(WDG_TIMEOUT_MS=2500, WDG_COMPID=0)
    assert sim.param("WDG_TIMEOUT_MS") == 2500
    assert "comp 0" in sim.text_strings()[0]


def test_watchdog_is_quiet_outside_guided():
    sim = watchdog()
    sim.sim.armed = True
    for mode in (STABILIZE, ALT_HOLD, LOITER, RTL, LAND):
        sim.sim.mode = mode
        sim.run(5000)
    assert sim.set_mode_calls() == []
    assert sim.count_text("WDG: companion lost") == 0


def test_watchdog_is_quiet_while_the_companion_talks():
    sim = watchdog()
    fly_guided(sim, 20000)
    assert sim.set_mode_calls() == []
    assert sim.count_text("WDG: watching companion, timeout 1500 ms") == 1
    assert sim.sim.mode == GUIDED


@pytest.mark.parametrize("wide", [False, True], ids=["stock 291 byte message", "32 bit system ID message"])
def test_watchdog_guided_to_loiter_after_the_timeout(wide):
    sim = watchdog()
    last_heartbeat_ms = fly_guided(sim, 5000, wide=wide)
    trip_ms = sim.run_until_text("WDG: companion lost", 5000)
    severity, text = [(s, t) for (_, s, t) in sim.texts() if "companion lost" in t][0]
    assert sim.sim.mode == LOITER
    assert sim.set_mode_calls() == [LOITER]
    assert severity == SEV_WARNING
    assert text.endswith("GUIDED to LOITER")
    assert 1500 < trip_ms - last_heartbeat_ms <= 1700
    lost_s = float(text.split("lost ")[1].split(" s")[0])
    assert 1.5 <= lost_s <= 1.7


def test_watchdog_trips_between_1500_and_1700_ms_after_the_last_heartbeat():
    sim = watchdog()
    sim.sim.armed = True
    sim.sim.mode = GUIDED
    sim.run(2000)  # watch started, companion never seen: already tripped once
    sim.sim.mode = STABILIZE
    sim.run(500)
    sim.sim.mode = GUIDED
    sim.push_message(packed_message_stock(1, 191))
    heartbeat_ms = sim.now_ms
    sim.step()
    trip_ms = sim.run_until_text("WDG: companion lost", 4000)
    assert 1500 < trip_ms - heartbeat_ms <= 1700


def test_watchdog_acts_once_while_the_vehicle_stays_out_of_guided():
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    sim.run(10000)  # LOITER: nothing more to do
    assert sim.set_mode_calls() == [LOITER]
    assert sim.count_text("WDG: companion lost") == 1


def test_watchdog_guided_forced_again_without_a_heartbeat_trips_again():
    """Astra P1-7: a ground station forces GUIDED again before the next update
    (no other mode seen in between). The old watchdog stayed latched and
    silent for the rest of that GUIDED entry."""
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    sim.sim.mode = GUIDED
    sim.step()
    assert sim.set_mode_calls() == [LOITER, LOITER]
    assert sim.sim.mode == LOITER


def test_watchdog_new_guided_entry_after_a_trip_gets_no_new_window():
    """Astra P1-7: after a trip, GUIDED entered again without a companion
    heartbeat since is left at the first update, not after a new timeout."""
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LOITER
    sim.run(3000)
    sim.sim.mode = GUIDED
    entry_ms = sim.now_ms
    trip_ms = sim.run_until_text("WDG: companion lost", 1000)
    assert trip_ms - entry_ms <= 100
    assert sim.set_mode_calls() == [LOITER, LOITER]


def test_watchdog_starts_again_on_a_new_guided_entry_once_the_heartbeat_is_back():
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    sim.push_message(packed_message_stock(1, 191))
    sim.run(500)
    assert sim.count_text("WDG: companion heartbeat back") == 1
    last_hb = fly_guided(sim, 5000)  # GUIDED again with the companion talking: no trip
    assert sim.set_mode_calls() == [LOITER]
    trip_ms = sim.run_until_text("WDG: companion lost", 4000)
    assert 1500 < trip_ms - last_hb <= 1700
    assert sim.set_mode_calls() == [LOITER, LOITER]


def test_watchdog_without_any_heartbeat_trips_one_timeout_after_guided_entry():
    sim = watchdog()
    sim.sim.armed = True
    sim.run(3000)
    sim.sim.mode = GUIDED
    entry_ms = sim.now_ms
    trip_ms = sim.run_until_text("WDG: no companion heartbeat, GUIDED to LOITER", 5000)
    assert 1500 < trip_ms - entry_ms <= 1700
    assert sim.sim.mode == LOITER


def test_watchdog_pilot_mode_change_wins():
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.sim.mode = ALT_HOLD  # the pilot takes over before the timeout
    sim.run(10000)
    assert sim.set_mode_calls() == []
    assert sim.sim.mode == ALT_HOLD


def test_watchdog_reports_the_heartbeat_coming_back():
    sim = watchdog()
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: companion lost", 5000)
    sim.push_message(packed_message_stock(1, 191))
    sim.run(500)
    assert sim.count_text("WDG: companion heartbeat back") == 1
    assert sim.sim.mode == LOITER  # it does not go back to GUIDED by itself


@pytest.mark.parametrize(
    "sysid, compid",
    [(1, 1), (1, 190), (255, 190), (2, 191), (255, 191)],
    ids=["autopilot", "other component", "ground station", "other vehicle", "ground station as 191"],
)
def test_watchdog_ignores_other_heartbeats(sysid, compid):
    sim = watchdog()
    fly_guided(sim, 1000)
    fly_guided(sim, 6000, sysid=sysid, comp=compid)
    assert sim.set_mode_calls() == [LOITER]


def test_watchdog_compid_zero_accepts_any_component_of_the_system():
    sim = watchdog(WDG_COMPID=0)
    fly_guided(sim, 8000, comp=42)
    assert sim.set_mode_calls() == []
    fly_guided(sim, 4000, sysid=7, comp=42)
    assert sim.set_mode_calls() == [LOITER]


def test_watchdog_ignores_other_message_ids():
    sim = watchdog()
    sim.sim.armed = True
    sim.sim.mode = GUIDED
    for _ in range(60):
        sim.push_message(packed_message_stock(1, 191, msgid=30))
        sim.step()
    assert sim.set_mode_calls() == [LOITER]


def test_watchdog_low_voltage_lands():
    sim = watchdog()
    sim.sim.batt.voltage = 14.3  # at or below BATT_LOW_VOLT 14.4
    fly_guided(sim, 4000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LAND
    severity, text = [(s, t) for (_, s, t) in sim.texts() if "companion lost" in t][0]
    assert severity == SEV_CRITICAL
    assert text.endswith("low batt, LAND")


def test_watchdog_voltage_just_above_low_goes_to_loiter():
    sim = watchdog()
    sim.sim.batt.voltage = 14.5
    fly_guided(sim, 4000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LOITER


def test_watchdog_low_capacity_lands():
    sim = watchdog()
    sim.sim.batt.voltage = 15.4
    sim.sim.batt.consumed = 2700  # 600 mAh left, BATT_LOW_MAH 660
    fly_guided(sim, 4000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LAND


def test_watchdog_battery_failsafe_lands():
    sim = watchdog()
    sim.sim.batt.failsafed = True
    fly_guided(sim, 4000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LAND


def test_watchdog_short_voltage_dip_is_filtered():
    sim = watchdog()
    fly_guided(sim, 4000)
    sim.sim.batt.voltage = 13.0  # 200 ms dip
    sim.run(200)
    sim.sim.batt.voltage = 16.2
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LOITER


def test_watchdog_one_second_voltage_dip_at_loss_picks_loiter():
    sim = watchdog()
    fly_guided(sim, 4000)
    # Hard maneuver pulls loaded voltage well below 14.4 V right as companion dies,
    # pushing volt_filt under 14.4 V for ~1.2 s (< 3 s persistence window).
    sim.sim.batt.voltage = 12.8
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LOITER
    assert sim.set_mode_calls() == [LOITER]


def test_watchdog_sustained_three_second_low_voltage_lands():
    sim = watchdog()
    fly_guided(sim, 2000)
    # Filtered voltage crosses below 14.4 V quickly and holds >= 3 s before loss.
    sim.sim.batt.voltage = 13.5
    fly_guided(sim, 4000)
    sim.run_until_text("WDG: companion lost", 5000)
    assert sim.sim.mode == LAND
    assert sim.set_mode_calls() == [LAND]


def test_watchdog_falls_back_to_land_when_loiter_is_refused():
    sim = watchdog()
    sim.sim.refuse_modes[LOITER] = True
    fly_guided(sim, 3000)
    sim.run_until_text("LOITER refused, LAND", 5000)
    assert sim.set_mode_calls() == [LOITER, LAND]
    assert sim.sim.mode == LAND


def test_watchdog_retries_every_second_when_every_mode_is_refused():
    sim = watchdog()
    sim.sim.refuse_modes[LOITER] = True
    sim.sim.refuse_modes[LAND] = True
    fly_guided(sim, 3000)
    sim.run_until_text("WDG: mode change refused, retry every 1 s", 5000)
    sim.run(3500)
    assert sim.count_text("WDG: mode change refused") == 1  # one message, not one per try
    attempts = sim.set_mode_calls()
    assert 6 <= len(attempts) <= 10 and sim.sim.mode == GUIDED
    sim.sim.refuse_modes[LAND] = False
    sim.run(1500)
    assert sim.sim.mode == LAND


def test_watchdog_does_nothing_disarmed_by_default():
    sim = watchdog()
    sim.sim.mode = GUIDED
    sim.run(20000)
    assert sim.set_mode_calls() == []
    # arming starts the window from that moment
    sim.sim.armed = True
    armed_ms = sim.now_ms
    trip_ms = sim.run_until_text("WDG: no companion heartbeat", 5000)
    assert 1500 < trip_ms - armed_ms <= 1800


def test_watchdog_bench_mode_acts_disarmed():
    sim = watchdog(WDG_ARMED_ONLY=0)
    sim.sim.mode = GUIDED
    sim.run(3000)
    assert sim.set_mode_calls() == [LOITER]


def test_watchdog_disabled_does_nothing():
    sim = watchdog(WDG_ENABLE=0)
    sim.sim.armed = True
    sim.sim.mode = GUIDED
    sim.run(20000)
    assert sim.set_mode_calls() == []


def test_watchdog_timeout_parameter_is_live_and_has_a_floor():
    sim = watchdog(WDG_TIMEOUT_MS=3000)
    sim.sim.armed = True
    sim.run(2000)
    sim.sim.mode = GUIDED
    entry_ms = sim.now_ms
    trip_ms = sim.run_until_text("WDG: no companion heartbeat", 8000)
    assert 3000 < trip_ms - entry_ms <= 3200
    fast = watchdog(WDG_TIMEOUT_MS=10)
    fast.sim.armed = True
    fast.run(2000)
    fast.sim.mode = GUIDED
    entry_ms = fast.now_ms
    trip_ms = fast.run_until_text("WDG: no companion heartbeat", 3000)
    assert 200 < trip_ms - entry_ms <= 400  # never faster than two update periods


def test_watchdog_survives_an_internal_error():
    sim = watchdog()
    sim.sim.mode = GUIDED
    sim.sim.armed = True
    sim.sim.batt.voltage = "broken"
    sim.step()
    assert sim.count_text("WDG: internal error") == 1
    assert int(sim.sim.delay) == 1000  # slower retry, the script stays alive
    sim.sim.batt.voltage = 16.2
    sim.run(4000)
    assert sim.set_mode_calls() == [LOITER]


# =============================================================================
# smart_battery_guard.lua
# =============================================================================

LIPO, LIION = 0, 1


def guard(chem: int = LIPO, **overrides) -> LuaSim:
    params = {"SBG_CHEM": chem, "SBG_CELLS": 4, "SBG_RES_MOHM": 28 if chem == LIPO else 72}
    sim = LuaSim(GUARD, {})
    for name, value in {**params, **overrides}.items():
        sim.set_param(name, value)
    sim.sim.batt.current = 0.0
    sim.sim.batt.remaining_pct = 100
    return sim


def settle(sim: LuaSim, volts: float, amps: float = 0.0, ms: int = 15000) -> None:
    sim.sim.batt.voltage = volts
    sim.sim.batt.current = amps
    sim.run(ms)


def hover(sim: LuaSim, volts: float, amps: float, ms: int) -> None:
    sim.sim.armed = True
    sim.sim.flying = True
    settle(sim, volts, amps, ms)


def alerts(sim: LuaSim) -> list[str]:
    return [t for t in sim.text_strings() if t.startswith("SBG: reserve") or "CRITICAL" in t]


def test_guard_registers_twelve_parameters():
    sim = guard()
    names = [name for name in sim.sim.params.keys() if str(name).startswith("SBG_")]
    assert len(names) == 12
    assert sim.sim.tables[151].prefix == "SBG_"
    assert sim.param("SBG_WARN_PCT") == 20 and sim.param("SBG_CRIT_PCT") == 10
    assert sim.param("SBG_WIND_PCT") == 130 and sim.param("SBG_ACTION") == 0


@pytest.mark.parametrize("chem, banner", [(LIPO, "SBG: battery guard ready, LiPo 4S"), (LIION, "SBG: battery guard ready, Li-ion 4S")])
def test_guard_banner_names_the_chemistry(chem, banner):
    sim = guard(chem)
    sim.run(1000)
    assert sim.text_strings() == [banner]


def test_guard_unknown_chemistry_uses_the_lipo_curve():
    sim = guard(7)
    sim.run(1000)
    assert sim.text_strings() == ["SBG: battery guard ready, LiPo 4S"]


@pytest.mark.parametrize(
    "chem, volts_per_cell, expected_pct",
    [
        (LIPO, 4.20, 100), (LIPO, 4.15, 95), (LIPO, 3.95, 70),
        (LIPO, 3.86, 60), (LIPO, 3.80, 60), (LIPO, 3.73, 60),  # plateau: upper bound only
        (LIPO, 3.72, 17.5), (LIPO, 3.71, 15), (LIPO, 3.69, 10), (LIPO, 3.61, 5), (LIPO, 3.20, 0),
        (LIION, 4.20, 100), (LIION, 4.00, 80), (LIION, 3.80, 55), (LIION, 3.65, 35),
        (LIION, 3.60, 28), (LIION, 3.50, 15), (LIION, 3.40, 8), (LIION, 3.30, 4), (LIION, 2.90, 0),
    ],
)
def test_guard_voltage_curve(chem, volts_per_cell, expected_pct):
    sim = guard(chem)
    settle(sim, volts_per_cell * 4)
    assert sim.named("SBG_PCT") == pytest.approx(expected_pct, abs=0.6)
    assert sim.named("SBG_VREST") == pytest.approx(volts_per_cell, abs=0.005)


def test_guard_removes_the_load_sag():
    sim = guard(LIPO)
    # 16.60 V resting, 18 A through 28 mOhm: 16.096 V at the terminals
    hover(sim, 16.60 - 18 * 0.028, 18.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(4.150, abs=0.005)
    assert sim.named("SBG_PCT") == pytest.approx(95, abs=1)
    assert alerts(sim) == []


def test_guard_without_sag_compensation_would_have_alerted():
    """The same loaded voltage, read without compensation, is in the alert range."""
    sim = guard(LIION, SBG_RES_MOHM=72)
    loaded = 14.40 - 20 * 0.072  # 12.96 V at the terminals, 3.24 V per cell
    hover(sim, loaded, 20.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(3.60, abs=0.005)
    assert sim.named("SBG_PCT") == pytest.approx(28, abs=1)
    assert alerts(sim) == []
    naive = guard(LIION, SBG_RES_MOHM=0)
    naive.sim.batt.resistance = 0.0
    hover(naive, loaded, 20.0, 15000)
    assert naive.named("SBG_PCT") < 5
    assert any("CRITICAL" in t for t in alerts(naive))


def test_guard_uses_the_autopilot_resistance_estimate_when_res_is_zero():
    sim = guard(LIPO, SBG_RES_MOHM=0)
    sim.sim.batt.resistance = 0.028
    hover(sim, 16.60 - 18 * 0.028, 18.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(4.150, abs=0.005)
    assert sim.count_text("SBG: batt resistance clamped") == 0


def test_guard_clamps_runaway_high_autopilot_resistance_estimate():
    sim = guard(LIPO, SBG_RES_MOHM=0)
    sim.sim.batt.resistance = 0.500  # 500 mOhm runaway estimate -> clamped to 150 mOhm
    # 14.20 V loaded (3.55 V/cell) at 10 A: with 150 mOhm clamp, sag = 0.375 V/cell -> rest = 3.925 V/cell
    # (unclamped 500 mOhm would add 1.25 V/cell -> bogus 4.80 V/cell / 100%).
    hover(sim, 14.20, 10.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(3.55 + 10.0 * 0.150 / 4.0, abs=0.01)
    assert sim.count_text("SBG: batt resistance clamped to 5-150 mOhm") == 1


def test_guard_clamps_low_positive_autopilot_resistance_estimate():
    sim = guard(LIPO, SBG_RES_MOHM=0)
    sim.sim.batt.resistance = 0.001  # 1 mOhm -> clamped up to 5 mOhm
    hover(sim, 16.0, 20.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(4.0 + 20.0 * 0.005 / 4.0, abs=0.005)
    assert sim.count_text("SBG: batt resistance clamped to 5-150 mOhm") == 1


def test_guard_caps_sag_compensation_at_half_volt_per_cell():
    sim = guard(LIION, SBG_RES_MOHM=100)
    # 24 A * 0.100 Ohm / 4 cells = 0.60 V/cell raw sag -> compensation capped at 0.50 V/cell,
    # while Li-ion sag stress alert (> 500 mV/cell) still triggers.
    hover(sim, 12.80, 24.0, 15000)
    assert sim.named("SBG_VREST") == pytest.approx(3.20 + 0.50, abs=0.01)
    assert sim.count_text("SBG: sag comp capped at 0.50 V/cell") == 1
    assert sim.count_text("pack stressed") >= 1


def test_guard_lipo_warning_then_critical():
    sim = guard(LIPO)
    settle(sim, 16.0)
    assert alerts(sim) == []
    settle(sim, 14.84)
    # reported 2 s after the level is crossed, while the 2 s filter still settles
    assert len(alerts(sim)) == 1 and alerts(sim)[0].startswith("SBG: reserve warning 1")
    assert sim.named("SBG_PCT") == pytest.approx(15, abs=0.6)
    assert sim.texts()[-1][1] == SEV_WARNING
    settle(sim, 14.60)
    assert alerts(sim)[-1].startswith("SBG: reserve CRITICAL")
    assert sim.texts()[-1][1] == SEV_CRITICAL


def test_guard_li_ion_warning_then_critical():
    sim = guard(LIION)
    settle(sim, 14.60)
    assert alerts(sim) == []  # 36 percent on the Li-ion curve
    settle(sim, 13.90)
    assert len(alerts(sim)) == 1 and alerts(sim)[0].startswith("SBG: reserve warning")
    settle(sim, 13.50)
    assert alerts(sim)[-1].startswith("SBG: reserve CRITICAL")


def test_guard_same_voltage_different_chemistry():
    lipo, liion = guard(LIPO), guard(LIION)
    settle(lipo, 14.60)
    settle(liion, 14.60)
    assert lipo.named("SBG_PCT") < 10 < 30 < liion.named("SBG_PCT")
    assert any("CRITICAL" in t for t in alerts(lipo))
    assert alerts(liion) == []


def test_guard_capacity_count_wins_when_it_is_lower():
    sim = guard(LIPO)
    sim.sim.batt.remaining_pct = 18
    settle(sim, 16.0)  # the voltage alone reads about 77 percent
    assert alerts(sim) == ["SBG: reserve warning 18%, rest 4.00 V/cell"]


def test_guard_lipo_plateau_caps_the_capacity_count():
    sim = guard(LIPO)
    sim.sim.batt.remaining_pct = 100  # a pack that was not full at power-on
    settle(sim, 15.2)  # 3.80 V per cell, on the plateau
    assert sim.named("SBG_PCT") == pytest.approx(60)
    sim.sim.batt.remaining_pct = 45
    settle(sim, 15.2, ms=3000)
    assert sim.named("SBG_PCT") == pytest.approx(45)


def test_guard_short_dip_is_debounced():
    sim = guard(LIPO)
    settle(sim, 16.0)
    sim.sim.batt.remaining_pct = 15
    sim.run(1600)  # shorter than the 2 s debounce
    sim.sim.batt.remaining_pct = 80
    sim.run(5000)
    assert alerts(sim) == []


def test_guard_hysteresis_and_recovery():
    sim = guard(LIPO)
    sim.sim.batt.remaining_pct = 19
    settle(sim, 16.0, ms=5000)
    assert len(alerts(sim)) == 1
    sim.sim.batt.remaining_pct = 22  # above 20, inside the 3 percent hysteresis
    sim.run(6000)
    assert sim.count_text("SBG: reserve recovered") == 0
    sim.sim.batt.remaining_pct = 24
    sim.run(6000)
    assert sim.count_text("SBG: reserve recovered 24%") == 1


def test_guard_repeats_an_active_alert():
    sim = guard(LIPO, SBG_REPEAT_S=10)
    sim.sim.batt.remaining_pct = 15
    settle(sim, 16.0, ms=35000)
    assert 3 <= sim.count_text("SBG: reserve warning 15%") <= 4


def test_guard_loaded_voltage_floor():
    sim = guard(LIPO, SBG_RES_MOHM=60)
    # resting 3.95 V per cell (70 percent), but 3.25 V per cell at the terminals
    hover(sim, 13.0, 46.7, 8000)
    assert any(t.startswith("SBG: cell 3.25 V under load, CRITICAL") for t in sim.text_strings())
    liion = guard(LIION, SBG_RES_MOHM=72)
    hover(liion, 13.0, 20.0, 8000)  # 3.25 V per cell is normal for Li-ion under load
    assert not any("under load, CRITICAL" in t for t in liion.text_strings())


def test_guard_sag_alert_needs_three_seconds_armed():
    sim = guard(LIPO, SBG_RES_MOHM=80)  # a tired pack
    settle(sim, 15.0, 18.0, ms=6000)  # disarmed: no alert
    assert sim.count_text("pack stressed") == 0
    hover(sim, 15.0, 18.0, 2500)
    assert sim.count_text("pack stressed") == 0
    sim.run(1500)
    assert sim.text_strings()[-1] == "SBG: sag 0.36 V/cell at 18 A, pack stressed"
    hover(sim, 15.6, 5.0, 2000)  # the load goes away
    hover(sim, 15.0, 18.0, 4000)
    assert sim.count_text("pack stressed") == 2


def test_guard_li_ion_tolerates_more_sag():
    sim = guard(LIION, SBG_RES_MOHM=72)
    hover(sim, 14.4, 18.0, 8000)  # 0.32 V per cell: above the LiPo limit, below the Li-ion limit
    assert sim.count_text("pack stressed") == 0


def test_guard_high_load_raises_the_levels():
    sim = guard(LIPO)
    sim.sim.batt.remaining_pct = 26
    hover(sim, 15.8, 17.0, 30000)  # hover baseline: about 269 W
    assert alerts(sim) == []
    assert sim.named("SBG_LOAD") == pytest.approx(100, abs=3)
    hover(sim, 15.6, 24.0, 16000)  # headwind: about 374 W
    notices = [t for t in sim.text_strings() if t.startswith("SBG: high load")]
    assert len(notices) == 1
    ratio = float(notices[0].split("reserve x")[1])
    assert 1.30 <= ratio <= 1.45
    # 26 percent is above 20, and below 20 x 1.39
    assert alerts(sim) and alerts(sim)[0].startswith("SBG: reserve warning 26%")
    hover(sim, 15.8, 17.0, 8000)
    assert sim.count_text("SBG: load back to normal") == 1


def test_guard_high_load_factor_is_capped_at_two():
    sim = guard(LIPO)
    hover(sim, 15.8, 10.0, 30000)
    hover(sim, 15.2, 40.0, 12000)
    notice = [t for t in sim.text_strings() if t.startswith("SBG: high load")][0]
    assert notice.endswith("reserve x2.00")


def test_guard_load_tracking_can_be_disabled():
    sim = guard(LIPO, SBG_WIND_PCT=0)
    hover(sim, 15.8, 17.0, 30000)
    hover(sim, 15.6, 30.0, 12000)
    assert sim.count_text("SBG: high load") == 0


def test_guard_action_rtl_once():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = LOITER
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == [RTL]
    assert sim.count_text("SBG: critical reserve, switching to RTL") == 1
    sim.sim.mode = LOITER  # the pilot takes over again
    sim.run(10000)
    assert sim.set_mode_calls() == [RTL]


def test_guard_action_rearms_after_grace_period_when_leaving_rtl():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = LOITER
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == [RTL]
    # Pilot or companion leaves RTL while reserve stays critical: respected for 30 s, then re-armed.
    sim.sim.mode = LOITER
    sim.run(28000)
    assert sim.set_mode_calls() == [RTL]
    sim.run(4000)
    assert sim.set_mode_calls() == [RTL, RTL]
    assert sim.sim.mode == RTL


def test_guard_action_cancelled_pilot_rtl_rearms_after_grace_period():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = RTL  # already in RTL when critical hits
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == []
    sim.sim.mode = LOITER  # pilot cancels RTL while still critical
    sim.run(28000)
    assert sim.set_mode_calls() == []
    sim.run(4000)
    assert sim.set_mode_calls() == [RTL]
    assert sim.sim.mode == RTL


def test_guard_stage2_cell_floor_forces_land_past_stage1_latch():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = LOITER
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == [RTL]
    # Pilot leaves RTL and loaded cell voltage drops under 3.30 V floor (3.20 V/cell = 12.8 V).
    sim.sim.mode = LOITER
    hover(sim, 12.8, 17.0, 4000)  # under 5 s hold: no stage-2 LAND yet
    assert sim.set_mode_calls() == [RTL]
    hover(sim, 12.8, 17.0, 2000)  # passes 5 s hold: escalates to LAND regardless of action_done
    assert sim.set_mode_calls() == [RTL, LAND]
    assert sim.sim.mode == LAND
    assert sim.count_text("SBG: cell floor 5s, switching to LAND") == 1


def test_guard_stage2_cell_floor_escalates_rtl_to_land():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = RTL
    hover(sim, 12.8, 17.0, 6000)  # 3.20 V/cell under load for > 5 s while in RTL
    assert sim.set_mode_calls() == [LAND]
    assert sim.sim.mode == LAND
    assert sim.count_text("SBG: cell floor 5s, switching to LAND") == 1
    # Staying in LAND must not trigger repeated set_mode calls.
    hover(sim, 12.8, 17.0, 10000)
    assert sim.set_mode_calls() == [LAND]


def test_guard_action_falls_back_to_land():
    sim = guard(LIPO, SBG_ACTION=1)
    sim.sim.mode = ALT_HOLD
    sim.sim.refuse_modes[RTL] = True
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == [RTL, LAND]
    assert sim.count_text("SBG: critical reserve, switching to LAND") == 1


def test_guard_action_land():
    sim = guard(LIPO, SBG_ACTION=2)
    sim.sim.mode = LOITER
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == [LAND]


@pytest.mark.parametrize("mode", [RTL, LAND])
def test_guard_action_never_overrides_rtl_or_land(mode):
    sim = guard(LIPO, SBG_ACTION=2)
    sim.sim.mode = mode
    sim.sim.batt.remaining_pct = 8
    hover(sim, 15.8, 17.0, 6000)
    assert sim.set_mode_calls() == []


def test_guard_warn_only_by_default_and_never_on_the_ground():
    default = guard(LIPO)
    default.sim.mode = LOITER
    default.sim.batt.remaining_pct = 8
    hover(default, 15.8, 17.0, 6000)
    assert default.set_mode_calls() == []
    ground = guard(LIPO, SBG_ACTION=2)
    ground.sim.batt.remaining_pct = 8
    settle(ground, 15.8, ms=6000)  # disarmed
    assert ground.set_mode_calls() == []
    assert any("CRITICAL" in t for t in alerts(ground))  # it still warns


def test_guard_is_silent_when_disabled_or_without_a_healthy_battery():
    disabled = guard(LIPO, SBG_ENABLE=0)
    settle(disabled, 13.0)
    assert disabled.text_strings() == []
    unhealthy = guard(LIPO)
    unhealthy.sim.batt.healthy = False
    settle(unhealthy, 13.0)
    assert unhealthy.text_strings() == []
    none = guard(LIPO)
    none.sim.batt.instances = 0
    settle(none, 13.0)
    assert none.text_strings() == []


TELEMETRY = ("SBG_PCT", "SBG_VREST", "SBG_LOAD")


def test_guard_telemetry_can_be_switched_off():
    sim = guard(LIPO, SBG_TELEM=0)
    settle(sim, 16.0)
    assert sum(sim.named_count(name) for name in TELEMETRY) == 0
    assert sim.named_count("SBG_ALIVE") >= 14  # the alive counter is not telemetry: it always runs
    on = guard(LIPO)
    settle(on, 16.0, ms=10000)
    assert 27 <= sum(on.named_count(name) for name in TELEMETRY) <= 30  # three values, once per second


def test_guard_survives_an_internal_error():
    sim = guard(LIPO)
    sim.sim.batt.voltage = "broken"
    sim.step()
    assert sim.count_text("SBG: internal error") == 1
    assert int(sim.sim.delay) == 1000
