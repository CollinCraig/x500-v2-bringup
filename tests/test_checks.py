"""Check evaluators: firmware, parameters, MTF-01P, RC link, EKF, pre-arm,
geofence, failsafes and battery."""

from __future__ import annotations

import pytest

from preflight_cli import checks
from preflight_cli.checks import FAIL, PASS, SKIP, WARN, CheckResult
from preflight_cli.params import ParamDiff
from preflight_cli.profiles import load_profile


def profile_values(battery: str = "zeee", env: str = "outdoor") -> dict[str, float]:
    return {name: entry.value for name, entry in load_profile(battery, env).expected.items()}


def sw_version(major: int, minor: int, patch: int, fw_type: int) -> int:
    return major << 24 | minor << 16 | patch << 8 | fw_type


# -- firmware -----------------------------------------------------------------


def test_firmware_4_7_official_passes():
    result = checks.check_firmware(2, 3, sw_version(4, 7, 2, 255), "fb773567")
    assert result.status == PASS
    assert result.summary == "ArduCopter 4.7.2-official (fb773567)"
    assert result.data["major"] == 4 and result.data["minor"] == 7


def test_firmware_other_version_warns():
    result = checks.check_firmware(2, 3, sw_version(4, 8, 0, 0), "44d4d68b")
    assert result.status == WARN
    assert "4.8.0-dev" in result.summary
    assert "written for 4.7.x names" in result.details[0]


def test_firmware_failures():
    assert checks.check_firmware(None, None, None).status == FAIL
    assert checks.check_firmware(2, 3, None).status == FAIL
    assert checks.check_firmware(1, 3, sw_version(4, 7, 2, 255)).status == FAIL  # a plane
    assert checks.check_firmware(2, 12, sw_version(4, 7, 2, 255)).status == FAIL  # not ArduPilot


# -- parameters ---------------------------------------------------------------


def test_params_all_match():
    result = checks.check_params([], 165, 1400)
    assert result.status == PASS
    assert result.summary == "165 of 165 profile parameters match"


def test_params_wrong_and_missing_are_listed():
    diffs = [
        ParamDiff("FENCE_RADIUS", 60.0, 80.0, "env_outdoor_dbrca.param"),
        ParamDiff("DID_ENABLE", 1.0, None, "opendroneid_template.param"),
        ParamDiff("WDG_ENABLE", 1.0, None, "x500_v2_base.param"),
    ]
    result = checks.check_params(diffs, 171, 1400, ["WDG_ENABLE", "SBG_ENABLE"])
    assert result.status == FAIL
    assert result.summary == "1 different, 2 missing, of 171 profile parameters"
    text = "\n".join(result.details)
    assert "FENCE_RADIUS: vehicle 80, profile 60 (env_outdoor_dbrca.param)" in text
    assert "DID_ENABLE: not on the vehicle" in text
    assert "no OpenDroneID support" in text
    assert "script parameters missing" in text
    assert result.data["mismatched"][0] == {
        "name": "FENCE_RADIUS", "expected": 60.0, "actual": 80.0, "file": "env_outdoor_dbrca.param",
    }


def test_calibration_state():
    untouched = {"COMPASS_ENABLE": 1, "RC1_MIN": 1100, "RC1_MAX": 1900}
    result = checks.check_calibration(untouched)
    assert result.status == WARN and len(result.details) == 3
    done = {
        "INS_ACCOFFS_X": 0.01, "COMPASS_ENABLE": 1, "COMPASS_OFS_X": 12.0,
        "RC1_MIN": 988, "RC1_MAX": 2012, "RC2_MIN": 988, "RC2_MAX": 2012,
        "RC3_MIN": 988, "RC3_MAX": 2012, "RC4_MIN": 988, "RC4_MAX": 2012,
    }
    assert checks.check_calibration(done).status == PASS


# -- MTF-01P ------------------------------------------------------------------


def distance(cm: float, orientation: int = 25, min_cm: float = 8, max_cm: float = 1200) -> dict:
    return {"orientation": orientation, "min_distance": min_cm, "max_distance": max_cm, "current_distance": cm}


def test_rangefinder_pass():
    result = checks.check_rangefinder([distance(58), distance(60), distance(61)], 8, 1200)
    assert result.status == PASS
    assert result.summary == "3 messages, facing down, 58 to 61 cm"
    assert result.data["distance_cm_min"] == 58


def test_rangefinder_no_messages_names_the_wiring():
    result = checks.check_rangefinder([], 8, 1200)
    assert result.status == FAIL
    assert "0 DISTANCE_SENSOR message(s), need 3" in result.summary
    assert "J5 shunts 3-5 and 4-6" in result.details[0]
    assert "SERIAL4_PROTOCOL 1" in result.details[0]


def test_rangefinder_wrong_orientation_fails():
    result = checks.check_rangefinder([distance(60, orientation=0)] * 4, 8, 1200)
    assert result.status == FAIL and "no downward sensor" in result.summary


def test_rangefinder_out_of_range_fails():
    result = checks.check_rangefinder([distance(3)] * 4, 8, 1200)
    assert result.status == FAIL
    assert "no reading inside 8 to 1200 cm" in result.details[0]


def test_rangefinder_limit_difference_is_a_warning():
    result = checks.check_rangefinder([distance(60, max_cm=800)] * 4, 8, 1200)
    assert result.status == WARN
    assert "reported limits 8 to 800 cm, profile 8 to 1200 cm" in result.details[0]


def test_other_sensors_do_not_hide_the_downward_one():
    samples = [distance(200, orientation=0)] * 5 + [distance(60)] * 3
    assert checks.check_rangefinder(samples, 8, 1200).status == PASS


def test_optical_flow():
    assert checks.check_optical_flow([120, 180, 160], "OPTICAL_FLOW").status == PASS
    none = checks.check_optical_flow([], "OPTICAL_FLOW")
    assert none.status == FAIL and "FLOW_TYPE 5" in none.details[0]
    dark = checks.check_optical_flow([0, 0, 0, 0], "OPTICAL_FLOW")
    assert dark.status == WARN and "quality is 0" in dark.details[0]
    rad = checks.check_optical_flow([90, 95, 99], "OPTICAL_FLOW_RAD")
    assert rad.data["message"] == "OPTICAL_FLOW_RAD" and rad.data["quality_max"] == 99


# -- RC link ------------------------------------------------------------------


GOOD_CHANNELS = {1: 1500, 2: 1500, 3: 988, 4: 1500, 5: 988, 6: 1165, 7: 988, 8: 988}


def test_rc_link_pass():
    result = checks.check_rc_link(16, 200, GOOD_CHANNELS)
    assert result.status == PASS and result.summary == "16 channels, RSSI 200"
    assert result.data["source"] == "receiver"


def test_rc_link_no_input_fails():
    assert checks.check_rc_link(0, None, {}).status == FAIL
    assert checks.check_rc_link(None, None, {}).status == FAIL
    assert checks.check_rc_link(0, 0, {ch: 0 for ch in range(1, 17)}).status == FAIL


def test_rc_link_too_few_channels_fails():
    result = checks.check_rc_link(4, 200, GOOD_CHANNELS)
    assert result.status == FAIL and "4 channels, need 8" in result.details[0]


def test_rc_link_stick_positions_warn():
    high_throttle = dict(GOOD_CHANNELS)
    high_throttle[3] = 1500
    assert checks.check_rc_link(16, 200, high_throttle).status == WARN
    off_centre = dict(GOOD_CHANNELS)
    off_centre[1] = 1700
    assert checks.check_rc_link(16, 200, off_centre).status == WARN


def test_rc_override_input_is_named():
    """MAVLink RC overrides fill the channel values and leave the count at 0."""
    simulator = checks.check_rc_link(0, 255, GOOD_CHANNELS, override=True)
    assert simulator.status == PASS and "simulator" in simulator.summary
    assert simulator.data["source"] == "mavlink_override"
    # P2-11: outside --sitl, override-only RC is a FAIL, not a WARN (a WARN counts as a PASS)
    hardware = checks.check_rc_link(0, 255, GOOD_CHANNELS)
    assert hardware.status == FAIL and "not from the receiver" in hardware.details[0]


# -- EKF ----------------------------------------------------------------------

OUTDOOR_READY = 1 | 2 | 4 | 8 | 16 | 32 | 256 | 512
INDOOR_READY = 1 | 2 | 4 | 8 | 32 | 256
NO_POSITION = 1 | 2 | 4 | 32
GOOD_VARIANCES = {"velocity": 0.02, "pos_horiz": 0.01, "pos_vert": 0.03, "compass": 0.05}


def test_ekf_outdoor_ready():
    result = checks.check_ekf(OUTDOOR_READY, GOOD_VARIANCES, "outdoor")
    assert result.status == PASS
    assert "pos_horiz_abs" in result.data["flag_names"]


def test_ekf_outdoor_without_gps():
    fail = checks.check_ekf(NO_POSITION, GOOD_VARIANCES, "outdoor")
    assert fail.status == FAIL and "no absolute horizontal position" in fail.details[0]
    skipped = checks.check_ekf(NO_POSITION, GOOD_VARIANCES, "outdoor", allow_no_gps=True)
    assert skipped.status == SKIP and "repeat at the flight line" in skipped.details[0]


def test_ekf_indoor_needs_relative_position_only():
    assert checks.check_ekf(INDOOR_READY, GOOD_VARIANCES, "indoor").status == PASS
    fail = checks.check_ekf(NO_POSITION, GOOD_VARIANCES, "indoor")
    assert fail.status == FAIL and "optical flow" in fail.details[0]


def test_ekf_flag_and_variance_failures():
    assert checks.check_ekf(None, {}, "outdoor").status == FAIL
    assert checks.check_ekf(OUTDOOR_READY & ~1, GOOD_VARIANCES, "outdoor").status == FAIL  # no attitude
    assert checks.check_ekf(OUTDOOR_READY | 1024, GOOD_VARIANCES, "outdoor").status == FAIL  # uninitialized
    assert checks.check_ekf(OUTDOOR_READY | 32768, GOOD_VARIANCES, "outdoor").status == FAIL  # GPS glitch
    high = dict(GOOD_VARIANCES, compass=0.85)
    assert checks.check_ekf(OUTDOOR_READY, high, "outdoor").status == FAIL
    medium = dict(GOOD_VARIANCES, compass=0.6)
    assert checks.check_ekf(OUTDOOR_READY, medium, "outdoor").status == WARN


def test_decode_ekf_flags():
    assert checks.decode_ekf_flags(39) == ["attitude", "velocity_horiz", "velocity_vert", "pos_vert_abs"]


# -- pre-arm ------------------------------------------------------------------

PRESENT = 0x01 | 0x02 | 0x04 | 0x08 | 0x20 | 0x40 | 0x100 | 0x10000 | 0x200000 | 0x2000000 | 0x10000000
HEALTHY = PRESENT


def test_prearm_all_healthy():
    assert checks.check_prearm(PRESENT, PRESENT, HEALTHY, []).status == PASS


def test_prearm_safety_switch_only_is_a_warning():
    health = HEALTHY & ~0x10000000
    for text in ("PreArm: Safety Switch", "PreArm: Hardware safety switch"):
        result = checks.check_prearm(PRESENT, PRESENT, health, [text])
        assert result.status == WARN, text
        assert result.summary == "ready except for the hardware safety switch"


def test_prearm_real_message_fails():
    health = HEALTHY & ~0x10000000
    result = checks.check_prearm(PRESENT, PRESENT, health, ["PreArm: Safety Switch", "PreArm: Rangefinder 1: No Data"])
    assert result.status == FAIL
    assert result.summary == "0 unhealthy sensor(s), 1 pre-arm message(s)"


def test_prearm_unhealthy_sensor_fails_and_is_named():
    health = HEALTHY & ~0x40 & ~0x100
    result = checks.check_prearm(PRESENT, PRESENT, health, [])
    assert result.status == FAIL
    assert result.data["unhealthy"] == ["optical flow", "rangefinder"]


def test_prearm_disabled_sensor_is_not_counted():
    enabled = PRESENT & ~0x40
    health = HEALTHY & ~0x40
    assert checks.check_prearm(PRESENT, enabled, health, []).status == PASS


def test_prearm_bit_down_without_reason_fails():
    health = HEALTHY & ~0x10000000
    result = checks.check_prearm(PRESENT, PRESENT, health, [])
    assert result.status == FAIL and result.summary == "pre-arm check not passed"


def test_prearm_without_sys_status_fails():
    assert checks.check_prearm(None, None, None, []).status == FAIL


# -- geofence -----------------------------------------------------------------


def test_fence_outdoor_profile_passes():
    result = checks.check_fence(profile_values("zeee", "outdoor"), "outdoor", 0)
    assert result.status == PASS
    assert result.summary == "enabled 1, type 7, radius 60 m, altitude 35 m"


def test_fence_indoor_profile_passes():
    result = checks.check_fence(profile_values("zeee", "indoor"), "indoor", 0)
    assert result.status == PASS
    assert "altitude only" in result.summary


@pytest.mark.parametrize(
    "env, change, fragment",
    [
        ("outdoor", {"FENCE_ENABLE": 0}, "FENCE_ENABLE is not 1"),
        ("outdoor", {"FENCE_TYPE": 2}, "maximum altitude"),
        ("outdoor", {"FENCE_TYPE": 1}, "circle"),
        ("outdoor", {"RTL_ALT_M": 34}, "is not below FENCE_ALT_MAX"),
        ("outdoor", {"FENCE_RADIUS": 1}, "is not above FENCE_MARGIN"),
        ("indoor", {"FENCE_TYPE": 7}, "need GPS and block arming indoors"),
        ("indoor", {"GPS1_TYPE": 1}, "GPS1_TYPE is not 0"),
    ],
)
def test_fence_problems(env, change, fragment):
    params = dict(profile_values("zeee", env), **change)
    result = checks.check_fence(params, env, 0)
    assert result.status == FAIL
    assert any(fragment in detail for detail in result.details)


def test_fence_breach_and_missing_status():
    params = profile_values("zeee", "outdoor")
    assert checks.check_fence(params, "outdoor", 1).status == FAIL
    # P1-5: no fresh FENCE_STATUS means the breach state is unknown: FAIL, not WARN
    missing = checks.check_fence(params, "outdoor", None)
    assert missing.status == FAIL and "no fresh FENCE_STATUS" in " ".join(missing.details)


def test_wrong_environment_file_is_caught():
    """The indoor file on the vehicle with --env outdoor must not pass."""
    assert checks.check_fence(profile_values("zeee", "indoor"), "outdoor", 0).status == FAIL


# -- failsafes ----------------------------------------------------------------


@pytest.mark.parametrize("battery", ["auline", "zeee"])
@pytest.mark.parametrize("env", ["outdoor", "indoor"])
def test_failsafes_pass_for_every_profile(battery, env):
    result = checks.check_failsafes(profile_values(battery, env), env)
    assert result.status == PASS, result.details


@pytest.mark.parametrize(
    "change, fragment",
    [
        ({"FS_THR_ENABLE": 0}, "no radio failsafe"),
        ({"FS_GCS_ENABLE": 0}, "no ground station failsafe"),
        ({"FS_EKF_ACTION": 0}, "EKF failsafe only reports"),
        ({"BATT_FS_LOW_ACT": 0}, "no low battery action"),
        ({"BATT_FS_CRT_ACT": 0}, "no critical battery action"),
        ({"BATT_CAPACITY": 0}, "BATT_CAPACITY is 0"),
        ({"BATT_LOW_VOLT": 13.0}, "BATT_LOW_VOLT must be above BATT_CRT_VOLT"),
        ({"BATT_LOW_MAH": 400}, "percent of capacity, expected 20"),
        ({"BATT_CRT_MAH": 500}, "percent of capacity, expected 10"),
        ({"BATT_ARM_VOLT": 14.0}, "BATT_ARM_VOLT must be above BATT_LOW_VOLT"),
        ({"ARMING_SKIPCHK": 1}, "ARMING_SKIPCHK is not 0"),
        ({"SCR_ENABLE": 0}, "Lua safety scripts do not run"),
        ({"WDG_ENABLE": 0}, "companion watchdog is not active"),
        ({"SBG_ENABLE": 0}, "battery guard is not active"),
    ],
)
def test_failsafe_problems(change, fragment):
    params = dict(profile_values("zeee", "outdoor"), **change)
    result = checks.check_failsafes(params, "outdoor")
    assert result.status == FAIL
    assert any(fragment in detail for detail in result.details), result.details


def test_failsafes_missing_script_parameters_fail():
    params = profile_values("zeee", "outdoor")
    del params["WDG_ENABLE"]
    assert checks.check_failsafes(params, "outdoor").status == FAIL


def test_indoor_failsafes_must_land():
    params = dict(profile_values("zeee", "indoor"), FS_THR_ENABLE=1)
    result = checks.check_failsafes(params, "indoor")
    assert result.status == FAIL and any("RTL needs GPS" in d for d in result.details)
    params = dict(profile_values("zeee", "indoor"), BATT_FS_LOW_ACT=2)
    assert checks.check_failsafes(params, "indoor").status == FAIL


# -- battery ------------------------------------------------------------------


def test_battery_voltage_grades():
    params = profile_values("zeee", "outdoor")  # BATT_ARM_VOLT 14.7
    assert checks.check_battery(16.7, params).status == PASS
    assert checks.check_battery(15.6, params).status == WARN
    assert checks.check_battery(14.5, params).status == FAIL
    assert checks.check_battery(17.5, params).status == FAIL
    assert checks.check_battery(None, params).status == FAIL
    assert checks.check_battery(0.0, params).status == FAIL
    assert checks.check_battery(16.7, params).summary == "16.70 V (4.17 V per cell)"


def test_li_ion_pack_can_arm_lower_than_lipo():
    assert checks.check_battery(14.2, profile_values("auline", "outdoor")).status == WARN
    assert checks.check_battery(14.2, profile_values("zeee", "outdoor")).status == FAIL


# -- verdict ------------------------------------------------------------------


def result(status: str) -> CheckResult:
    return CheckResult("x", "X", status, "")


def test_overall_verdict():
    assert checks.overall_verdict([result(PASS), result(WARN)]) == "PASS"
    assert checks.overall_verdict([result(PASS), result(SKIP)]) == "INCOMPLETE"
    assert checks.overall_verdict([result(SKIP), result(FAIL), result(PASS)]) == "FAIL"
    assert checks.overall_verdict([]) == "PASS"


def test_worst_orders_fail_skip_warn_pass():
    assert checks.worst([PASS, WARN, SKIP, FAIL]) == FAIL
    assert checks.worst([PASS, WARN, SKIP]) == SKIP
    assert checks.worst([PASS, WARN]) == WARN
    assert checks.worst([]) == PASS
