"""The documents must agree with the profiles and the metadata: every
parameter name that a document quotes must exist, and every quoted
NAME,VALUE pair must be a value of one of the profile files."""

from __future__ import annotations

import re

import pytest

DOCS = [
    "docs/01-smoke-stopper-and-power-bringup.md",
    "docs/02-motor-order-and-calibration.md",
    "docs/03-day1-tether-and-hover-card.md",
    "docs/04-opendroneid-build-and-flash.md",
    "docs/05-radiomaster-pocket-elrs-setup.md",
    "docs/06-param-version-map.md",
]
OTHER = ["README.md", "scripts/README.md", "data/README.md"]

CODE_SPAN = re.compile(r"`([^`\n]+)`")
PARAM_TOKEN = re.compile(r"^([A-Z][A-Z0-9]*(?:_[A-Z0-9]+)+)(?:,(-?[0-9.]+))?$")

# Names in backticks that are not ArduCopter 4.7 parameters.
NOT_PARAMETERS = {
    # ArduCopter 4.5 and 4.6 names in the version map of docs/06
    "RNGFND1_MAX_CM", "RNGFND1_MIN_CM", "RNGFND1_GNDCLEAR", "GPS_TYPE", "ARMING_CHECK", "RTL_ALT",
    "RTL_ALT_FINAL", "RTL_SPEED", "RTL_CLIMB_MIN", "LAND_SPEED", "WPNAV_SPEED", "WPNAV_SPEED_UP",
    "WPNAV_SPEED_DN", "LOIT_SPEED", "LOIT_ACC_MAX", "PILOT_SPEED_UP", "PILOT_SPEED_DN", "PILOT_ACCEL_Z",
    "ANGLE_MAX", "ATC_ACCEL_P_MAX", "ATC_ACCEL_R_MAX", "ATC_ACCEL_Y_MAX", "SR2_EXT_STAT", "SR2_EXTRA3",
    # removed on purpose, named in docs/06
    "BRD_SER5_RTSCTS",
    # telemetry names, build options, environment variables, MAVLink names
    "SBG_PCT", "SBG_VREST", "SBG_LOAD", "SBG_ALIVE", "WDG_ALIVE", "RANGEFINDER_MAVLINK", "OPTICALFLOW_MAV", "RC_CRSF",
    "AP_OPENDRONEID_ENABLED", "ARDUPILOT_SITL_BIN", "X500_PRIVATE_DENYLIST", "MAV_COMP_ID_ONBOARD_COMPUTER",
    "EXT5V_V", "NAMED_VALUE_FLOAT",
}
OLD_VALUES_DOC = "docs/06-param-version-map.md"  # quotes audit and 4.5 / 4.6 values on purpose

# Values that a procedure tells the operator to set by hand. They are not
# profile values on purpose.
OPERATOR_SET = {
    ("DID_OPTIONS", 0.0),  # indoor cage flights only (docs/04)
    ("WDG_ARMED_ONLY", 0.0),  # bench test of the watchdog
    ("WDG_CHAN", 0.0),  # USB bench test of the watchdog (scripts/README.md)
    ("LOG_DISARMED", 1.0),  # optical flow rock test
    ("FLOW_ORIENT_YAW", 18000.0),
    ("FLOW_ORIENT_YAW", 9000.0),
}


def read(repo_root, name: str) -> str:
    return (repo_root / name).read_text(encoding="utf-8")


def quoted_parameters(text: str) -> list[tuple[str, str | None]]:
    found = []
    for span in CODE_SPAN.findall(text):
        match = PARAM_TOKEN.match(span.strip())
        if match:
            found.append((match.group(1), match.group(2)))
    return found


@pytest.mark.parametrize("name", DOCS + OTHER)
def test_document_exists_and_has_a_title(repo_root, name):
    text = read(repo_root, name)
    assert text.startswith("# ")
    assert len(text.splitlines()) > 5


@pytest.mark.parametrize("name", DOCS + OTHER)
def test_quoted_parameter_names_exist(repo_root, metadata, script_params, name):
    unknown = sorted(
        {
            param
            for param, _ in quoted_parameters(read(repo_root, name))
            if param not in metadata and param not in script_params and param not in NOT_PARAMETERS
        }
    )
    assert unknown == []


@pytest.mark.parametrize("name", [n for n in DOCS + OTHER if n != OLD_VALUES_DOC])
def test_quoted_values_agree_with_a_profile_file(repo_root, param_files, name):
    values: dict[str, set[float]] = {}
    for param_file in param_files.values():
        for entry in param_file.entries:
            values.setdefault(entry.name, set()).add(entry.value)
    wrong = []
    for param, value in quoted_parameters(read(repo_root, name)):
        if value is None or param not in values:
            continue
        if float(value) not in values[param] and (param, float(value)) not in OPERATOR_SET:
            wrong.append(f"{param},{value} (profiles have {sorted(values[param])})")
    assert wrong == []


def test_docs_quote_enough_parameters_to_make_the_check_useful(repo_root):
    total = sum(len(quoted_parameters(read(repo_root, name))) for name in DOCS + OTHER)
    assert total > 150


@pytest.mark.parametrize(
    "name, needles",
    [
        (DOCS[0], ["16.0 V, 0.3 A limit", "16.0 V, 1.5 A limit", "3.0 A limit, then 5.0 A", "| A23 |", "7.5 A MINI blade",
                   "30 mm", "18 V maximum", "20 mV or less", "4.80 to 5.20 V", "60 mV or less", "Below 85 C", "JP1"]),
        (DOCS[1], ["| A | 1 | Front right | Counter-clockwise |", "| B | 4 | Rear right | Clockwise |",
                   "| C | 2 | Rear left | Counter-clockwise |", "| D | 3 | Front left | Clockwise |",
                   "5 to 8", "within 0.1 V", "0.08 m"]),
        (DOCS[2], ["12 or more satellites", "HDOP below 1.0", "below 30 m/s/s", "150 us", "60 m", "35 m", "2.5 m",
                   "660 mAh", "900 mAh", "GUIDED to LOITER"]),
        (DOCS[3], ["./waf configure --board Pixhawk6C --enable-opendroneid", "<YOUR_UAS_SERIAL>", "<YOUR_OPERATOR_ID>",
                   "<YOUR_FAA_REGISTRATION_NUMBER>"]),
        (DOCS[4], ["| CH5 | Arm / disarm |", "| CH7 | Motor Emergency Stop |", "| CH8 | EKF source |", "STABILIZE",
                   "ALT_HOLD", "LOITER", "GUIDED", "RTL", "LAND", "PROPS OFF", "1231 to 1360"]),
        (DOCS[5], ["V4.7.2", "fb773567", "5687", "4.8.0-dev", "166", "172"]),
    ],
)
def test_document_keeps_its_key_numbers(repo_root, name, needles):
    text = read(repo_root, name)
    missing = [needle for needle in needles if needle not in text]
    assert missing == []


def test_mode_table_of_docs_05_agrees_with_the_code(repo_root):
    from preflight_cli import rc

    text = read(repo_root, DOCS[4])
    for position, centre in rc.MODE_CENTRES.items():
        low, high = rc.mode_band(position)
        assert f"| {centre} |" in text
        if 1 < position < 6:
            assert f"{low} to {high}" in text


def test_markdown_tables_are_well_formed(repo_root):
    for name in DOCS + OTHER:
        lines = read(repo_root, name).splitlines()
        in_code = False
        for index, line in enumerate(lines):
            if line.startswith("```"):
                in_code = not in_code
            if in_code or not line.startswith("|"):
                continue
            previous = lines[index - 1] if index else ""
            if previous.startswith("|"):
                assert line.count("|") == previous.count("|"), f"{name}:{index + 1}: column count changes"
        assert not in_code, f"{name}: code block not closed"


# -- docs/REFERENCE.md agrees with the command line parser --------------------

REFERENCE = "docs/REFERENCE.md"


def reference_section(repo_root, heading: str) -> str:
    return read(repo_root, REFERENCE).split(f"\n## {heading}\n", 1)[1].split("\n## ", 1)[0]


def reference_option_rows(repo_root) -> dict[str, str]:
    """Option string -> its table row, from the Options table."""
    rows = {}
    for line in reference_section(repo_root, "Options").splitlines():
        if not line.startswith("| `-"):
            continue
        first_cell = line.split("|")[1]
        for span in CODE_SPAN.findall(first_cell):
            rows[span.split()[0]] = line
    return rows


def test_reference_lists_every_option_of_the_parser_and_no_other(repo_root):
    from preflight_cli import cli

    parser_options = {s for action in cli.build_parser()._actions for s in action.option_strings}
    assert len(parser_options) == 23  # 22 options; -h and --help are one
    assert set(reference_option_rows(repo_root)) == parser_options


def test_reference_option_choices_and_defaults_agree_with_the_parser(repo_root):
    from preflight_cli import cli

    rows = reference_option_rows(repo_root)
    for action in cli.build_parser()._actions:
        row = rows[action.option_strings[-1]]
        if action.choices:
            assert f"{action.option_strings[-1]} {{{','.join(sorted(action.choices))}}}" in row
        if action.required:
            assert "| Required." in row
        if isinstance(action.default, float):
            assert f"Default: {action.default:g}" in row
    assert "Default: `./signoffs`" in rows["--out-dir"]


def test_reference_exit_codes_cover_usage_errors_and_say_which_runs_write_a_report(repo_root):
    table = reference_section(repo_root, "Exit codes and output")
    assert "| 2 | Usage error from the argument parser" in table
    assert "| 3 | Usage" not in table
    for code, meaning in (("0", "PASS"), ("1", "FAIL"), ("2", "INCOMPLETE")):
        assert f"| {code} | {meaning}" in table
    assert "Exits before report writing produce neither file" in table
    assert "truncated `.md` or `.json`, or both files already written" in table
    from preflight_cli import cli

    help_text = cli.build_parser().format_help()
    assert "Ctrl+C exits 3" in help_text
    assert "partial/complete files if raised during or after report writing" in help_text


def test_reference_makes_no_physical_promise_about_arming(repo_root):
    text = read(repo_root, REFERENCE)
    assert "cannot arm" not in text
    assert "The tool cannot stop a vehicle from arming" in text


def test_reference_tables_are_well_formed(repo_root):
    lines = read(repo_root, REFERENCE).splitlines()
    for index, line in enumerate(lines):
        if line.startswith("|") and index and lines[index - 1].startswith("|"):
            assert line.count("|") == lines[index - 1].count("|"), f"{REFERENCE}:{index + 1}: column count changes"
