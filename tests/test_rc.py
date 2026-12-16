"""RC switch logic: flight mode bands, auxiliary switch positions, the bench
switch plan and its grading."""

from __future__ import annotations

import pytest

from preflight_cli import rc
from preflight_cli.profiles import load_profile


@pytest.fixture(scope="module")
def vehicle_params() -> dict[str, float]:
    return {name: entry.value for name, entry in load_profile("zeee", "outdoor").expected.items()}


@pytest.fixture(scope="module")
def mapping(vehicle_params):
    return rc.read_rc_mapping(vehicle_params)


# -- ArduPilot flight mode bands ---------------------------------------------


@pytest.mark.parametrize(
    "pwm, position",
    [
        (801, 1), (1000, 1), (1230, 1),
        (1231, 2), (1360, 2),
        (1361, 3), (1490, 3),
        (1491, 4), (1620, 4),
        (1621, 5), (1749, 5),
        (1750, 6), (2000, 6), (2199, 6),
    ],
)
def test_mode_position_band_edges(pwm, position):
    assert rc.mode_position(pwm) == position


@pytest.mark.parametrize("pwm", [None, 0, 800, 2200, 3000])
def test_invalid_pulse_gives_no_position(pwm):
    assert rc.mode_position(pwm) is None
    assert rc.aux_position(pwm) is None


def test_mode_bands_are_contiguous():
    previous_high = 800
    for position in range(1, 7):
        low, high = rc.mode_band(position)
        assert low == previous_high + 1
        assert rc.mode_position(low) == position and rc.mode_position(high) == position
        previous_high = high
    assert previous_high == 2199


@pytest.mark.parametrize("position, centre", sorted(rc.MODE_CENTRES.items()))
def test_mode_centres_sit_well_inside_their_band(position, centre):
    assert rc.mode_position(centre) == position
    assert rc.mode_margin(centre, position) >= 60


def test_mode_margin():
    assert rc.mode_margin(1295, 2) == 64
    assert rc.mode_margin(1231, 2) == 0
    assert rc.mode_margin(1225, 2) < 0
    assert rc.mode_margin(1000, 1) == 230  # position 1 has only an upper edge
    assert rc.mode_margin(2000, 6) == 250


# -- auxiliary switches -------------------------------------------------------


@pytest.mark.parametrize(
    "pwm, position",
    [(1000, "low"), (1199, "low"), (1200, "mid"), (1500, "mid"), (1800, "mid"), (1801, "high"), (2000, "high")],
)
def test_aux_position(pwm, position):
    assert rc.aux_position(pwm) == position


def test_aux_margin():
    assert rc.aux_margin(1000, "low") == 199
    assert rc.aux_margin(2000, "high") == 199
    assert rc.aux_margin(1500, "mid") == 300
    assert rc.aux_margin(1190, "low") == 9


# -- mapping from parameters --------------------------------------------------


def test_mapping_from_the_base_profile(mapping):
    assert mapping.ok, mapping.problems
    assert mapping.mode_channel == 6
    assert mapping.arm_channels == [5]
    assert mapping.estop_channels == [7]
    assert mapping.ekf_channels == [8]
    assert mapping.fltmodes == [0, 2, 5, 4, 6, 9]
    assert [rc.COPTER_MODE_NAMES[m] for m in mapping.fltmodes] == [
        "STABILIZE", "ALT_HOLD", "LOITER", "GUIDED", "RTL", "LAND",
    ]


@pytest.mark.parametrize(
    "change, fragment",
    [
        ({"FLTMODE_CH": 5}, "FLTMODE_CH is 5"),
        ({"RC5_OPTION": 0}, "Arm/Disarm"),
        ({"RC7_OPTION": 0}, "Motor Emergency Stop"),
        ({"RC8_OPTION": 0}, "EKF source"),
        ({"RC9_OPTION": 31}, "Motor Emergency Stop"),
        ({"FLTMODE4": 3}, "FLTMODE1..6"),
        ({"RC6_OPTION": 90}, "RC6_OPTION is 90"),
    ],
)
def test_mapping_problems_are_named(vehicle_params, change, fragment):
    params = dict(vehicle_params, **change)
    mapping = rc.read_rc_mapping(params)
    assert not mapping.ok
    assert any(fragment in problem for problem in mapping.problems)


def test_plan_is_refused_for_a_bad_mapping(vehicle_params):
    mapping = rc.read_rc_mapping(dict(vehicle_params, RC7_OPTION=0))
    with pytest.raises(ValueError):
        rc.build_switch_plan(mapping)


# -- bench switch plan --------------------------------------------------------


def test_switch_plan_order_and_content(mapping):
    plan = rc.build_switch_plan(mapping)
    keys = [step.key for step in plan]
    assert keys == [
        "arm_low", "estop_low", "ekf_low",
        "mode_1", "mode_2", "mode_3", "mode_4", "mode_5", "mode_6", "mode_home",
        "ekf_mid", "ekf_back", "estop_high", "arm_high", "arm_back", "estop_back",
    ]
    graded = [step for step in plan if not step.restore]
    assert len(plan) == 16 and len(graded) == 13
    modes = [step.expect_mode for step in plan if step.key.startswith("mode_") and not step.restore]
    assert modes == [0, 2, 5, 4, 6, 9]


def test_arm_switch_is_only_tested_with_the_emergency_stop_on(mapping):
    plan = rc.build_switch_plan(mapping)
    keys = [step.key for step in plan]
    assert keys.index("estop_high") < keys.index("arm_high") < keys.index("arm_back") < keys.index("estop_back")
    arm_high = plan[keys.index("arm_high")]
    assert arm_high.expect_not_armed and arm_high.channel == 5 and arm_high.expect == "high"
    # no other step may put the arm channel high
    assert [s.key for s in plan if s.channel == 5 and s.expect == "high"] == ["arm_high"]


def test_ekf_source_steps_expect_the_autopilot_text(mapping):
    plan = {step.key: step for step in rc.build_switch_plan(mapping)}
    assert plan["ekf_mid"].expect_text == "Using EKF Source Set 2"
    assert plan["ekf_back"].expect_text == "Using EKF Source Set 1"
    assert plan["ekf_mid"].channel == 8


def test_step_targets(mapping):
    plan = {step.key: step for step in rc.build_switch_plan(mapping)}
    assert plan["mode_4"].target_pwm() == 1555
    assert plan["estop_high"].target_pwm() == 2000
    assert plan["ekf_mid"].target_pwm() == 1500
    assert plan["mode_4"].matches(1555) and not plan["mode_4"].matches(1425)


def test_simulator_baseline_is_safe(mapping):
    channels = rc.sitl_baseline_channels(mapping)
    assert channels == {1: 1500, 2: 1500, 3: 1000, 4: 1500, 5: 1000, 7: 1000, 8: 1000, 6: 1165}


def test_simulator_starts_with_the_emergency_stop_at_stop(mapping):
    channels = rc.sitl_start_channels(mapping)
    assert channels[mapping.estop_channels[0]] == 2000
    assert channels[mapping.arm_channels[0]] == 1000


# -- sampling and grading -----------------------------------------------------


def test_evaluate_samples_needs_an_unbroken_hold(mapping):
    step = {s.key: s for s in rc.build_switch_plan(mapping)}["mode_3"]
    bouncing = [(0.0, 1165), (0.1, 1425), (0.2, 1425), (0.3, 1165), (0.4, 1425), (0.5, 1425)]
    assert rc.evaluate_samples(step, bouncing) == (False, 1425)
    held = [(0.0, 1165), (0.1, 1425), (0.3, 1425), (0.5, 1425)]
    assert rc.evaluate_samples(step, held) == (True, 1425)
    assert rc.evaluate_samples(step, []) == (False, None)


def test_grade_step(mapping):
    plan = {s.key: s for s in rc.build_switch_plan(mapping)}
    good = rc.grade_step(plan["mode_2"], True, 1295)
    assert good.status == "PASS" and "64 us inside the band" in good.detail
    near_edge = rc.grade_step(plan["mode_2"], True, 1240)
    assert near_edge.status == "WARN" and "only 9 us" in near_edge.detail
    not_reached = rc.grade_step(plan["mode_2"], False, 1165)
    assert not_reached.status == "FAIL" and "1165 us" in not_reached.detail
    no_pulse = rc.grade_step(plan["mode_2"], False, None)
    assert no_pulse.status == "FAIL" and "no valid pulse" in no_pulse.detail
    armed = rc.grade_step(plan["arm_high"], True, 2000, ["the vehicle ARMED with the emergency stop on. Disarm now"])
    assert armed.status == "FAIL" and "ARMED" in armed.detail


def test_edgetx_mix_weights_of_docs_05_land_on_the_band_centres():
    """docs/05 gives six mix weights. With the EdgeTX output range of 988 to
    2012 us, each one must land inside its band with a wide margin."""
    weights = {1: -65, 2: -40, 3: -15, 4: 11, 5: 36, 6: 62}
    for position, weight in weights.items():
        pwm = round(1500 + weight * 5.12)
        assert rc.mode_position(pwm) == position
        assert rc.mode_margin(pwm, position) >= 55
        assert abs(pwm - rc.MODE_CENTRES[position]) <= 3
