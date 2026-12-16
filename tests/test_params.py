"""Parameter file parser, metadata validator and profile diff."""

from __future__ import annotations

import struct

import pytest

from preflight_cli.params import (
    ParamEntry,
    ParamFileError,
    diff_profile,
    merge_profiles,
    parse_param_text,
    script_params_from_lua,
    validate_entry,
    validate_file,
    values_equal,
)


def entry(name: str, raw: str) -> ParamEntry:
    return ParamEntry(name=name, value=float(raw), raw=raw, line=1, source="test.param")


def float32(value: float) -> float:
    return struct.unpack("<f", struct.pack("<f", value))[0]


# -- parser -------------------------------------------------------------------


def test_parse_reads_names_values_and_line_numbers():
    text = "# header\n\nFRAME_CLASS,1\nBATT_VOLT_MULT,18.182\nDID_MAVPORT,-1\n"
    parsed = parse_param_text(text, "a.param")
    assert parsed.names() == ["FRAME_CLASS", "BATT_VOLT_MULT", "DID_MAVPORT"]
    assert parsed.as_dict() == {"FRAME_CLASS": 1.0, "BATT_VOLT_MULT": 18.182, "DID_MAVPORT": -1.0}
    assert [e.line for e in parsed.entries] == [3, 4, 5]
    assert parsed.entries[1].raw == "18.182"
    assert all(e.source == "a.param" for e in parsed.entries)


def test_parse_accepts_crlf_line_ends():
    parsed = parse_param_text("FRAME_CLASS,1\r\nFRAME_TYPE,1\r\n")
    assert parsed.names() == ["FRAME_CLASS", "FRAME_TYPE"]


@pytest.mark.parametrize(
    "line, fragment",
    [
        ("FRAME_CLASS,1 # quad", "end-of-line comment"),
        ("FRAME_CLASS,1#quad", "end-of-line comment"),
        ("FRAME_CLASS,1 ", "whitespace"),
        (" FRAME_CLASS,1", "whitespace"),
        ("FRAME_CLASS 1", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS=1", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,1,2", "not PARAM_NAME,VALUE"),
        ("frame_class,1", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,1e3", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,.5", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,+1", "not PARAM_NAME,VALUE"),
        ("FRAME_CLASS,0x10", "not PARAM_NAME,VALUE"),
        ("A_NAME_THAT_IS_TOO_LONG,1", "not PARAM_NAME,VALUE"),
        ("1FRAME,1", "not PARAM_NAME,VALUE"),
    ],
)
def test_parse_rejects_bad_lines(line, fragment):
    with pytest.raises(ParamFileError) as info:
        parse_param_text("FRAME_TYPE,1\n" + line + "\n", "bad.param")
    assert fragment in str(info.value)
    assert "bad.param:2" in str(info.value)


def test_parse_rejects_duplicates_and_names_first_line():
    with pytest.raises(ParamFileError) as info:
        parse_param_text("FRAME_CLASS,1\nFRAME_TYPE,1\nFRAME_CLASS,2\n", "dup.param")
    assert "duplicate parameter FRAME_CLASS" in str(info.value)
    assert "first on line 1" in str(info.value)


def test_longest_legal_name_is_16_characters():
    assert parse_param_text("ABCDEFGHIJKLMNOP,1\n").names() == ["ABCDEFGHIJKLMNOP"]


# -- value comparison ---------------------------------------------------------


@pytest.mark.parametrize("value", [0.08, 18.182, 36.364, 0.135, 12.0, 921.0, -1.0, 204800.0, 0.0036])
def test_values_equal_accepts_float32_round_trip(value):
    assert values_equal(value, float32(value))


def test_values_equal_rejects_real_differences_and_nan():
    assert not values_equal(60.0, 80.0)
    assert not values_equal(0.08, 0.081)
    assert not values_equal(1.0, float("nan"))
    assert not values_equal(float("nan"), float("nan"))


# -- merge and diff -----------------------------------------------------------


def test_merge_later_file_wins_and_keeps_source():
    base = parse_param_text("FENCE_RADIUS,30\nFENCE_ENABLE,1\n", "base.param")
    env = parse_param_text("FENCE_RADIUS,60\n", "env.param")
    merged = merge_profiles([base, env])
    assert merged["FENCE_RADIUS"].value == 60
    assert merged["FENCE_RADIUS"].source == "env.param"
    assert merged["FENCE_ENABLE"].source == "base.param"
    assert list(merged) == ["FENCE_RADIUS", "FENCE_ENABLE"]


def test_diff_profile_reports_wrong_and_missing_only():
    expected = merge_profiles([parse_param_text("FENCE_RADIUS,60\nDID_ENABLE,1\nRNGFND1_MIN,0.08\n", "p.param")])
    vehicle = {"FENCE_RADIUS": 80.0, "RNGFND1_MIN": float32(0.08), "OTHER": 5.0}
    diffs = diff_profile(expected, vehicle)
    by_name = {d.name: d for d in diffs}
    assert set(by_name) == {"FENCE_RADIUS", "DID_ENABLE"}
    assert by_name["FENCE_RADIUS"].actual == 80.0 and not by_name["FENCE_RADIUS"].missing
    assert by_name["DID_ENABLE"].missing and by_name["DID_ENABLE"].actual is None
    assert by_name["DID_ENABLE"].source == "p.param"


def test_diff_profile_empty_when_vehicle_matches():
    expected = merge_profiles([parse_param_text("A_ONE,1\nB_TWO,2.5\n")])
    assert diff_profile(expected, {"A_ONE": 1.0, "B_TWO": 2.5}) == []


# -- metadata validation ------------------------------------------------------


def test_metadata_is_arducopter_4_7_2(metadata):
    assert metadata.firmware == "ArduCopter V4.7.2"
    assert metadata.git_commit.startswith("fb773567")
    assert len(metadata.params) == 5687


def test_validate_unknown_name_is_an_error(metadata):
    issues = validate_entry(entry("NOT_A_PARAM", "1"), metadata)
    assert len(issues) == 1 and issues[0].level == "error"
    assert "not in ArduCopter V4.7.2 metadata" in issues[0].message


@pytest.mark.parametrize("old_name", ["RNGFND1_MAX_CM", "ANGLE_MAX", "WPNAV_SPEED", "ARMING_CHECK", "RTL_ALT", "LAND_SPEED", "PILOT_SPEED_UP"])
def test_validate_rejects_pre_4_7_names(metadata, old_name):
    """The 4.5 and 4.6 names of docs/06 must never get into a 4.7 profile."""
    assert validate_entry(entry(old_name, "1"), metadata)


def test_validate_range(metadata):
    assert validate_entry(entry("ATC_RAT_YAW_FLTE", "2.5"), metadata)  # documented range 5 to 50
    assert not validate_entry(entry("ATC_RAT_YAW_FLTE", "5"), metadata)
    assert not validate_entry(entry("BATT_VOLT_PIN", "8"), metadata)  # range wins over the preset list
    assert validate_entry(entry("BATT_VOLT_PIN", "200"), metadata)


def test_validate_value_list(metadata):
    assert not validate_entry(entry("FENCE_ACTION", "1"), metadata)
    issues = validate_entry(entry("FENCE_ACTION", "9"), metadata)
    assert issues and "is not one of" in issues[0].message
    assert validate_entry(entry("ARMING_RUDDER", "3"), metadata)


def test_validate_bitmask(metadata):
    assert not validate_entry(entry("RC_OPTIONS", "8736"), metadata)
    assert not validate_entry(entry("FS_OPTIONS", "24"), metadata)
    issues = validate_entry(entry("FS_OPTIONS", "64"), metadata)
    assert issues and "undocumented bits [6]" in issues[0].message
    assert validate_entry(entry("FENCE_TYPE", "1.5"), metadata)
    assert validate_entry(entry("FENCE_TYPE", "-1"), metadata)


def test_validate_script_parameter_needs_the_script(metadata, script_params):
    assert validate_entry(entry("WDG_TIMEOUT_MS", "1500"), metadata)  # unknown without the scripts
    assert not validate_entry(entry("WDG_TIMEOUT_MS", "1500"), metadata, script_params)
    assert validate_entry(entry("WDG_NOT_THERE", "1"), metadata, script_params)


# -- the profiles of this repository -----------------------------------------


EXPECTED_FILES = [
    "battery_auline_4s_4500_liion.param",
    "battery_zeee_4s_3300_lipo.param",
    "env_indoor_cage.param",
    "env_outdoor_dbrca.param",
    "opendroneid_template.param",
    "x500_v2_base.param",
]


def test_the_six_profile_files_exist(param_files):
    assert sorted(param_files) == EXPECTED_FILES


@pytest.mark.parametrize("name", EXPECTED_FILES)
def test_profile_file_validates_against_4_7_2_metadata(name, param_files, metadata, script_params):
    issues = validate_file(param_files[name], metadata, script_params)
    assert [str(i) for i in issues] == []


@pytest.mark.parametrize("name", EXPECTED_FILES)
def test_profile_file_has_no_inline_comment_and_no_trailing_space(name, params_dir):
    for lineno, line in enumerate((params_dir / name).read_text(encoding="utf-8").splitlines(), start=1):
        if line.startswith("#") or line == "":
            continue
        assert "#" not in line, f"{name}:{lineno}"
        assert line == line.strip(), f"{name}:{lineno}"
        assert line.count(",") == 1, f"{name}:{lineno}"


def test_profile_file_line_counts(param_files):
    counts = {name: len(f.entries) for name, f in param_files.items()}
    assert counts == {
        "battery_auline_4s_4500_liion.param": 13,
        "battery_zeee_4s_3300_lipo.param": 13,
        "env_indoor_cage.param": 46,
        "env_outdoor_dbrca.param": 46,
        "opendroneid_template.param": 6,
        "x500_v2_base.param": 152,
    }


# -- script parameter discovery ----------------------------------------------


def test_script_params_from_lua_text():
    lua = (
        'local PARAM_TABLE_KEY = 150\n'
        'local PARAM_TABLE_PREFIX = "WDG_"\n'
        'local A = bind_add_param("ENABLE", 1, 1)\n'
        'local B = bind_add_param("TIMEOUT_MS", 4, 1500)\n'
        'local C = bind_add_param( "NEG" , 5 , -2.5 )\n'
    )
    assert script_params_from_lua(lua) == {"WDG_ENABLE": 1.0, "WDG_TIMEOUT_MS": 1500.0, "WDG_NEG": -2.5}
    assert script_params_from_lua("gcs:send_text(6, 'no table here')") == {}


def test_repo_scripts_define_20_parameters(script_params):
    assert len(script_params) == 20
    assert sum(1 for n in script_params if n.startswith("WDG_")) == 8
    assert script_params["WDG_CHAN"] == 2
    assert sum(1 for n in script_params if n.startswith("SBG_")) == 12
    assert script_params["WDG_TIMEOUT_MS"] == 1500
    assert script_params["WDG_COMPID"] == 191
    assert script_params["WDG_ACT_MODE"] == 5
    assert script_params["WDG_LOWB_MODE"] == 9
    assert script_params["SBG_WIND_PCT"] == 130
    assert all(len(name) <= 16 for name in script_params)
