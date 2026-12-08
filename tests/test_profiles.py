"""Profile selection, overlay order and the hardware values of the build."""

from __future__ import annotations

import itertools

import pytest

from preflight_cli.params import diff_profile, parse_param_text
from preflight_cli.profiles import BATTERY_FILES, ENV_FILES, load_profile

COMBINATIONS = list(itertools.product(sorted(BATTERY_FILES), sorted(ENV_FILES), (False, True)))


@pytest.mark.parametrize("battery, env, odid", COMBINATIONS)
def test_every_combination_loads_in_vehicle_order(battery, env, odid):
    profile = load_profile(battery, env, odid)
    expected_files = ["x500_v2_base.param", BATTERY_FILES[battery], ENV_FILES[env]]
    if odid:
        expected_files.append("opendroneid_template.param")
    assert profile.file_names == expected_files
    assert len(profile.expected) == (171 if odid else 165)


def test_there_are_eight_combinations():
    assert len(COMBINATIONS) == 8


def test_unknown_battery_and_environment_are_refused():
    with pytest.raises(ValueError):
        load_profile("tattu", "outdoor")
    with pytest.raises(ValueError):
        load_profile("zeee", "garage")


def test_missing_file_is_reported(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_profile("zeee", "outdoor", params_dir=tmp_path)


def test_profile_base_replaces_the_base_file_only(tmp_path, params_dir):
    custom = tmp_path / "my_base.param"
    custom.write_text("FRAME_CLASS,1\nFENCE_RADIUS,99\n", encoding="utf-8")
    profile = load_profile("zeee", "outdoor", params_dir=params_dir, profile_base=custom)
    assert profile.file_names[0] == "my_base.param"
    assert profile.expected["FENCE_RADIUS"].value == 60  # the environment file still wins
    assert "SERIAL2_BAUD" not in profile.expected


def test_extra_overlay_is_applied_last(tmp_path):
    overlay = tmp_path / "rig.param"
    overlay.write_text("BATT_VOLT_PIN,13\n", encoding="utf-8")
    profile = load_profile("zeee", "outdoor", extra_overlays=[str(overlay)])
    assert profile.expected["BATT_VOLT_PIN"].value == 13
    assert profile.extra_names == ["rig.param"]
    assert profile.file_names[-1] == "env_outdoor_dbrca.param"


# -- overlay design -----------------------------------------------------------


def test_environment_files_set_the_same_names(param_files):
    """One environment file must undo every line of the other one."""
    indoor = set(param_files["env_indoor_cage.param"].names())
    outdoor = set(param_files["env_outdoor_dbrca.param"].names())
    assert indoor == outdoor


def test_battery_files_set_the_same_names(param_files):
    auline = set(param_files["battery_auline_4s_4500_liion.param"].names())
    zeee = set(param_files["battery_zeee_4s_3300_lipo.param"].names())
    assert auline == zeee


def test_switching_environment_and_battery_leaves_nothing_behind():
    first = load_profile("zeee", "indoor").expected
    vehicle = {name: entry.value for name, entry in first.items()}
    second = load_profile("auline", "outdoor").expected
    vehicle.update({name: entry.value for name, entry in second.items()})
    assert diff_profile(second, vehicle) == []
    assert set(vehicle) == set(second)


def test_battery_and_environment_files_do_not_overlap(param_files):
    battery = set(param_files["battery_zeee_4s_3300_lipo.param"].names())
    env = set(param_files["env_outdoor_dbrca.param"].names())
    odid = set(param_files["opendroneid_template.param"].names())
    assert not battery & env
    assert not odid & (battery | env | set(param_files["x500_v2_base.param"].names()))


# -- hardware values of the build --------------------------------------------

HARDWARE = {
    # frame: Quad X, 2216-920KV, 1045, 20 A BLHeli_S on normal PWM
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_TYPE": 0,
    "SERVO1_FUNCTION": 33, "SERVO2_FUNCTION": 34, "SERVO3_FUNCTION": 35, "SERVO4_FUNCTION": 36,
    # PM02 V3 on POWER1
    "BATT_MONITOR": 4, "BATT_VOLT_PIN": 8, "BATT_CURR_PIN": 4, "BATT_VOLT_MULT": 18.182, "BATT_AMP_PERVLT": 36.364,
    # M10 V2 on GPS1
    "SERIAL3_PROTOCOL": 5, "GPS1_TYPE": 1,
    # SiK on TELEM1
    "SERIAL1_PROTOCOL": 2, "SERIAL1_BAUD": 57, "BRD_SER1_RTSCTS": 2,
    # Pi 5 on TELEM2
    "SERIAL2_PROTOCOL": 2, "SERIAL2_BAUD": 921, "SERIAL2_OPTIONS": 0, "BRD_SER2_RTSCTS": 0,
    # MTF-01P on GPS2
    "SERIAL4_PROTOCOL": 1, "SERIAL4_BAUD": 115, "MAV4_OPTIONS": 2, "GPS2_TYPE": 0,
    "RNGFND1_TYPE": 10, "RNGFND1_ORIENT": 25, "RNGFND1_MIN": 0.08, "RNGFND1_MAX": 12.0, "FLOW_TYPE": 5,
    # RP1 V2 ELRS on TELEM3
    "SERIAL5_PROTOCOL": 23, "RSSI_TYPE": 3, "RC_PROTOCOLS": 512, "RC_OPTIONS": 8736,
    # RadioMaster Pocket switches
    "RC5_OPTION": 153, "FLTMODE_CH": 6, "RC6_OPTION": 0, "RC7_OPTION": 31, "RC8_OPTION": 90,
    "FLTMODE1": 0, "FLTMODE2": 2, "FLTMODE3": 5, "FLTMODE4": 4, "FLTMODE5": 6, "FLTMODE6": 9,
    # scripting
    "SCR_ENABLE": 1, "WDG_ENABLE": 1, "WDG_SYSID": 1, "WDG_COMPID": 191, "WDG_TIMEOUT_MS": 1500,
    "WDG_ACT_MODE": 5, "WDG_LOWB_MODE": 9, "SBG_ENABLE": 1,
}


@pytest.mark.parametrize("name, value", sorted(HARDWARE.items()))
def test_outdoor_profile_matches_the_hardware(name, value):
    expected = load_profile("zeee", "outdoor").expected
    assert expected[name].value == pytest.approx(value)


def test_rc_options_bits_are_5_9_and_13():
    value = int(load_profile("zeee", "outdoor").expected["RC_OPTIONS"].value)
    assert [bit for bit in range(16) if value >> bit & 1] == [5, 9, 13]


def test_rc_protocols_is_crsf_only():
    assert int(load_profile("zeee", "outdoor").expected["RC_PROTOCOLS"].value) == 1 << 9


def test_no_flow_control_parameter_for_telem3(param_files):
    """USART2 (TELEM3) has no RTS or CTS pin on the Pixhawk 6C."""
    for param_file in param_files.values():
        assert "BRD_SER5_RTSCTS" not in param_file.names()


def test_opendroneid_overlay():
    expected = load_profile("zeee", "outdoor", True).expected
    assert expected["CAN_P1_DRIVER"].value == 1
    assert expected["CAN_D1_PROTOCOL"].value == 1
    assert expected["DID_ENABLE"].value == 1
    assert expected["DID_CANDRIVER"].value == 1
    assert expected["DID_MAVPORT"].value == -1
    assert "DID_ENABLE" not in load_profile("zeee", "outdoor").expected


def test_opendroneid_template_has_placeholders_only(params_dir):
    text = (params_dir / "opendroneid_template.param").read_text(encoding="utf-8")
    for placeholder in ("<YOUR_UAS_SERIAL>", "<YOUR_OPERATOR_ID>", "<YOUR_FAA_REGISTRATION_NUMBER>"):
        assert placeholder in text


# -- environments -------------------------------------------------------------


def test_outdoor_fence_is_60_m_radius_and_35_m_altitude():
    expected = load_profile("auline", "outdoor").expected
    assert expected["FENCE_ENABLE"].value == 1
    assert expected["FENCE_TYPE"].value == 7
    assert expected["FENCE_RADIUS"].value == 60
    assert expected["FENCE_ALT_MAX"].value == 35
    assert expected["FENCE_ACTION"].value == 1
    assert expected["RTL_ALT_M"].value + expected["FENCE_MARGIN"].value < expected["FENCE_ALT_MAX"].value
    assert expected["EK3_SRC1_POSXY"].value == 3 and expected["EK3_SRC1_VELXY"].value == 3
    assert expected["ARMING_NEED_LOC"].value == 1


def test_indoor_profile_needs_no_gps():
    expected = load_profile("zeee", "indoor").expected
    assert expected["GPS1_TYPE"].value == 0
    assert expected["FENCE_TYPE"].value == 1  # altitude only: circle and polygon need a GPS position
    assert expected["FENCE_ACTION"].value == 2  # always land
    assert expected["ARMING_NEED_LOC"].value == 0
    for index in (1, 2, 3):
        assert expected[f"EK3_SRC{index}_POSXY"].value == 0
        assert expected[f"EK3_SRC{index}_VELXY"].value == 5
        assert expected[f"EK3_SRC{index}_POSZ"].value == 1
    assert expected["FS_THR_ENABLE"].value == 3
    assert expected["BATT_FS_LOW_ACT"].value == 1
    assert expected["BATT_FS_CRT_ACT"].value == 1


def test_indoor_height_limit_is_2_5_m():
    """The EKF limits height to RNGFND1_MAX x 0.7 - 1.0 m with optical flow navigation."""
    expected = load_profile("zeee", "indoor").expected
    limit = max(expected["RNGFND1_MAX"].value * 0.7 - 1.0, 1.0)
    assert limit == pytest.approx(2.5)
    assert limit < expected["FENCE_ALT_MAX"].value


def test_ekf_source_sets_two_and_three_are_optical_flow():
    expected = load_profile("zeee", "outdoor").expected
    for index in (2, 3):
        values = [expected[f"EK3_SRC{index}_{part}"].value for part in ("POSXY", "VELXY", "POSZ", "VELZ", "YAW")]
        assert values == [0, 5, 1, 0, 1]


# -- batteries ----------------------------------------------------------------


@pytest.mark.parametrize("battery, capacity, chem", [("auline", 4500, 1), ("zeee", 3300, 0)])
def test_battery_reserves_are_20_and_10_percent(battery, capacity, chem):
    expected = load_profile(battery, "outdoor").expected
    assert expected["BATT_CAPACITY"].value == capacity
    assert expected["BATT_LOW_MAH"].value == pytest.approx(0.20 * capacity)
    assert expected["BATT_CRT_MAH"].value == pytest.approx(0.10 * capacity)
    assert expected["MOT_BAT_VOLT_MAX"].value == 16.8
    assert expected["SBG_CHEM"].value == chem
    assert expected["SBG_CELLS"].value == 4
    assert expected["SBG_WARN_PCT"].value == 20 and expected["SBG_CRIT_PCT"].value == 10
    assert 16.8 > expected["BATT_ARM_VOLT"].value > expected["BATT_LOW_VOLT"].value > expected["BATT_CRT_VOLT"].value
    assert expected["BATT_CRT_VOLT"].value > expected["MOT_BAT_VOLT_MIN"].value >= 12.0


def test_li_ion_thresholds_are_lower_than_lipo():
    liion = load_profile("auline", "outdoor").expected
    lipo = load_profile("zeee", "outdoor").expected
    for name in ("BATT_ARM_VOLT", "BATT_LOW_VOLT", "BATT_CRT_VOLT", "MOT_BAT_VOLT_MIN"):
        assert liion[name].value < lipo[name].value
    assert liion["SBG_RES_MOHM"].value > lipo["SBG_RES_MOHM"].value


def test_parse_param_text_helper_matches_file_parser(params_dir):
    text = (params_dir / "opendroneid_template.param").read_text(encoding="utf-8")
    assert parse_param_text(text).names() == [
        "CAN_P1_DRIVER", "CAN_D1_PROTOCOL", "DID_ENABLE", "DID_CANDRIVER", "DID_MAVPORT", "DID_OPTIONS",
    ]
