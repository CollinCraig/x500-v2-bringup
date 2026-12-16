"""Check evaluators. Each takes plain values (already decoded from MAVLink)
and returns a CheckResult, so every rule can be unit tested without a vehicle.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Mapping, Sequence

from .params import ParamDiff, as_int

PASS = "PASS"
WARN = "WARN"
FAIL = "FAIL"
SKIP = "SKIP"

# MAV_SENSOR_ROTATION_PITCH_270: facing down
ROTATION_DOWN = 25

EKF_FLAGS = {
    "attitude": 1,
    "velocity_horiz": 2,
    "velocity_vert": 4,
    "pos_horiz_rel": 8,
    "pos_horiz_abs": 16,
    "pos_vert_abs": 32,
    "pos_vert_agl": 64,
    "const_pos_mode": 128,
    "pred_pos_horiz_rel": 256,
    "pred_pos_horiz_abs": 512,
    "uninitialized": 1024,
    "gps_glitching": 32768,
}

SYS_STATUS_BITS = {
    0x01: "gyro",
    0x02: "accelerometer",
    0x04: "compass",
    0x08: "barometer",
    0x20: "GPS",
    0x40: "optical flow",
    0x100: "rangefinder",
    0x10000: "RC receiver",
    0x200000: "AHRS",
    0x1000000: "logging",
    0x2000000: "battery",
    0x100000: "geofence",
    0x10000000: "pre-arm check",
}
SYS_STATUS_PREARM = 0x10000000
SYS_STATUS_RC = 0x10000

SAFETY_SWITCH_TEXT = "safety switch"

# STATUSTEXT from a failing Lua script: an error of the scripting engine, or
# the "internal error" report of the pcall wrapper in scripts/*.lua, at any
# severity. A text of the safety scripts (prefix WDG: or SBG:) at ERROR or
# worse is a fault too: "SBG: battery config implausible, CRITICAL".
# Severity is not a fault by itself: ArduPilot sends PreArm reasons and
# arming refusals at CRITICAL on every bench run.
SCRIPT_FAULT_PREFIXES = ("Lua:", "Scripting:")
SCRIPT_FAULT_TEXT = "internal error"
SCRIPT_TEXT_PREFIXES = ("WDG:", "SBG:")
MAV_SEVERITY_ERROR = 3  # EMERGENCY 0, ALERT 1, CRITICAL 2, ERROR 3
# NAMED_VALUE_FLOAT counters that each safety script sends once per second
SCRIPT_ALIVE_COUNTERS = {"WDG_ALIVE": "companion_watchdog.lua", "SBG_ALIVE": "smart_battery_guard.lua"}
SCRIPT_ALIVE_MAX_AGE_S = 3.0

MODE_RTL = 6
MODE_SMART_RTL = 21

# MAVLink channel of the companion in flight: TELEM2 (SERIAL2) with SERIAL0
# and SERIAL1 on MAVLink before it. WDG_CHAN in params/x500_v2_base.param.
WDG_FLIGHT_CHANNEL = 2

# RC_CHANNELS.rssi with RSSI_TYPE 3: the signal report of the receiver
# protocol (CRSF link statistics), 1 to 254. 0 means the autopilot has no
# signal report from a receiver, and 255 (UINT8_MAX) is "invalid/unknown" in
# the MAVLink definition of the field: neither is a receiver signal.
RSSI_NO_SIGNAL = 0
RSSI_UNKNOWN = 255
RC_MIN_CHANNELS = 8


def finite(value: object) -> bool:
    """True for a real number that is not NaN and not infinite. A NaN fails
    every < and >, so a check that compares without this passes it."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def ekf_threshold_valid(threshold: object) -> bool:
    """FS_EKF_THRESH must be above 0 (0 switches the EKF check of ArduPilot
    off) and at most 1."""
    return finite(threshold) and 0 < threshold <= 1  # type: ignore[operator]


@dataclass
class CheckResult:
    id: str
    title: str
    status: str
    summary: str
    details: list[str] = field(default_factory=list)
    data: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return asdict(self)


def worst(statuses: Sequence[str]) -> str:
    for level in (FAIL, SKIP, WARN):
        if level in statuses:
            return level
    return PASS


# ---------------------------------------------------------------------------
# firmware
# ---------------------------------------------------------------------------


def decode_flight_sw_version(value: int) -> tuple[int, int, int, int]:
    return (value >> 24) & 0xFF, (value >> 16) & 0xFF, (value >> 8) & 0xFF, value & 0xFF


FW_TYPE_NAMES = {0: "dev", 64: "alpha", 128: "beta", 192: "rc", 255: "official"}


def check_firmware(
    heartbeat_type: int | None,
    heartbeat_autopilot: int | None,
    flight_sw_version: int | None,
    git_hash: str = "",
    expect_major_minor: tuple[int, int] = (4, 7),
) -> CheckResult:
    title = "Firmware (AUTOPILOT_VERSION)"
    if heartbeat_type is None:
        return CheckResult("firmware", title, FAIL, "no autopilot HEARTBEAT")
    details = []
    statuses = []
    # MAV_AUTOPILOT_ARDUPILOTMEGA = 3, MAV_TYPE_QUADROTOR = 2
    if heartbeat_autopilot != 3:
        statuses.append(FAIL)
        details.append(f"autopilot type {heartbeat_autopilot} is not ArduPilot (3)")
    if heartbeat_type != 2:
        statuses.append(FAIL)
        details.append(f"vehicle type {heartbeat_type} is not a quadrotor (2)")
    if flight_sw_version is None:
        statuses.append(FAIL)
        details.append("no AUTOPILOT_VERSION answer")
        return CheckResult("firmware", title, worst(statuses), "firmware version unknown", details)
    major, minor, patch, fw_type = decode_flight_sw_version(flight_sw_version)
    version = f"{major}.{minor}.{patch}-{FW_TYPE_NAMES.get(fw_type, fw_type)}"
    data = {"version": version, "git_hash": git_hash, "major": major, "minor": minor, "patch": patch}
    if (major, minor) != expect_major_minor:
        statuses.append(WARN)
        details.append(
            f"firmware is {version}; the profiles are written for {expect_major_minor[0]}.{expect_major_minor[1]}.x names"
        )
    summary = f"ArduCopter {version}" + (f" ({git_hash})" if git_hash else "")
    return CheckResult("firmware", title, worst(statuses), summary, details, data)


# ---------------------------------------------------------------------------
# parameters
# ---------------------------------------------------------------------------


def check_params(
    diffs: Sequence[ParamDiff],
    expected_count: int,
    vehicle_count: int,
    script_param_names: Sequence[str] = (),
) -> CheckResult:
    title = "Parameters against the selected profile"
    data = {
        "expected": expected_count,
        "vehicle_total": vehicle_count,
        "mismatched": [
            {"name": d.name, "expected": d.expected, "actual": d.actual, "file": d.source} for d in diffs
        ],
    }
    if not diffs:
        return CheckResult(
            "params", title, PASS, f"{expected_count} of {expected_count} profile parameters match", data=data
        )
    details = []
    missing = [d for d in diffs if d.missing]
    wrong = [d for d in diffs if not d.missing]
    for d in wrong:
        details.append(f"{d.name}: vehicle {d.actual:g}, profile {d.expected:g} ({d.source})")
    for d in missing:
        details.append(f"{d.name}: not on the vehicle, profile {d.expected:g} ({d.source})")
    missing_names = {d.name for d in missing}
    if any(name.startswith("DID_") for name in missing_names):
        details.append("DID_* missing: this firmware has no OpenDroneID support (docs/04)")
    if missing_names & set(script_param_names):
        details.append(
            "script parameters missing: check SCR_ENABLE, the files in /APM/scripts/, reboot, then load the profile again"
        )
    summary = f"{len(wrong)} different, {len(missing)} missing, of {expected_count} profile parameters"
    return CheckResult("params", title, FAIL, summary, details, data)


def check_calibration(params: Mapping[str, float]) -> CheckResult:
    """Calibration results never come from a profile file. Flag the ones that
    still have their untouched default."""
    title = "Calibration state"
    details = []
    if all(params.get(f"INS_ACCOFFS_{axis}", 0.0) == 0.0 for axis in "XYZ"):
        details.append("accelerometer offsets are all zero: accelerometer not calibrated")
    if params.get("COMPASS_ENABLE", 1) and all(params.get(f"COMPASS_OFS_{axis}", 0.0) == 0.0 for axis in "XYZ"):
        details.append("compass offsets are all zero: compass not calibrated")
    for channel in (1, 2, 3, 4):
        if params.get(f"RC{channel}_MIN") == 1100 and params.get(f"RC{channel}_MAX") == 1900:
            details.append("RC1 to RC4 MIN/MAX are the defaults 1100/1900: radio not calibrated")
            break
    if details:
        return CheckResult("calibration", title, WARN, f"{len(details)} calibration item(s) look untouched", details)
    return CheckResult("calibration", title, PASS, "accelerometer, compass and radio calibration values are set")


# ---------------------------------------------------------------------------
# MTF-01P
# ---------------------------------------------------------------------------


def check_rangefinder(
    samples: Sequence[Mapping[str, float]],
    expect_min_cm: float,
    expect_max_cm: float,
    min_samples: int = 3,
) -> CheckResult:
    """samples: DISTANCE_SENSOR fields (orientation, min_distance,
    max_distance, current_distance), all distances in centimetres."""
    title = "MTF-01P rangefinder (DISTANCE_SENSOR)"
    if len(samples) < min_samples:
        return CheckResult(
            "mtf_range", title, FAIL, f"{len(samples)} DISTANCE_SENSOR message(s), need {min_samples}",
            ["check carrier power, J5 shunts 3-5 and 4-6, the J6 to GPS2 lead, SERIAL4_PROTOCOL 1, RNGFND1_TYPE 10"],
        )
    down = [s for s in samples if int(s["orientation"]) == ROTATION_DOWN]
    if len(down) < min_samples:
        return CheckResult(
            "mtf_range", title, FAIL,
            f"no downward sensor: orientations seen {sorted({int(s['orientation']) for s in samples})}, need {ROTATION_DOWN}",
        )
    last = down[-1]
    distances = [s["current_distance"] for s in down]
    data = {
        "samples": len(down),
        "min_cm": last["min_distance"],
        "max_cm": last["max_distance"],
        "distance_cm_min": min(distances),
        "distance_cm_max": max(distances),
    }
    details = []
    statuses = []
    if abs(last["min_distance"] - expect_min_cm) > 1 or abs(last["max_distance"] - expect_max_cm) > 1:
        # The driver reports the tighter of the profile limits and the limits
        # that the sensor itself sends, so a difference is not an error.
        statuses.append(WARN)
        details.append(
            f"reported limits {last['min_distance']:g} to {last['max_distance']:g} cm, "
            f"profile {expect_min_cm:g} to {expect_max_cm:g} cm"
        )
    in_range = [d for d in distances if expect_min_cm <= d <= expect_max_cm]
    if not in_range:
        statuses.append(FAIL)
        details.append(
            f"no reading inside {expect_min_cm:g} to {expect_max_cm:g} cm (seen {min(distances):g} to {max(distances):g} cm): "
            "hold the vehicle 0.3 to 1 m above the floor"
        )
    summary = f"{len(down)} messages, facing down, {min(distances):g} to {max(distances):g} cm"
    return CheckResult("mtf_range", title, worst(statuses), summary, details, data)


def check_optical_flow(qualities: Sequence[int], message_name: str, min_samples: int = 3) -> CheckResult:
    title = "MTF-01P optical flow (OPTICAL_FLOW / OPTICAL_FLOW_RAD)"
    if len(qualities) < min_samples:
        return CheckResult(
            "mtf_flow", title, FAIL, f"{len(qualities)} optical flow message(s), need {min_samples}",
            ["check FLOW_TYPE 5, SERIAL4_PROTOCOL 1 and the sensor output protocol (MAVLink, ArduPilot)"],
        )
    data = {"samples": len(qualities), "quality_min": min(qualities), "quality_max": max(qualities), "message": message_name}
    summary = f"{len(qualities)} {message_name} messages, quality {min(qualities)} to {max(qualities)}"
    if max(qualities) == 0:
        return CheckResult(
            "mtf_flow", title, WARN, summary,
            ["quality is 0: point the sensor at a textured, well lit surface 0.3 to 1 m away and run again"], data,
        )
    return CheckResult("mtf_flow", title, PASS, summary, data=data)


# ---------------------------------------------------------------------------
# RC link
# ---------------------------------------------------------------------------


def receiver_frame(chancount: int | None, rssi: int | None) -> bool:
    """An RC_CHANNELS frame that carries receiver evidence: 8 or more
    channels and a signal report from the receiver (RSSI 1 to 254). A channel
    count alone is not evidence: the autopilot keeps the count of the last
    receiver frame, and MAVLink RC overrides fill the values without a
    receiver. RSSI 255 means unknown, not a signal."""
    return (
        bool(chancount) and chancount >= RC_MIN_CHANNELS  # type: ignore[operator]
        and isinstance(rssi, int) and RSSI_NO_SIGNAL < rssi < RSSI_UNKNOWN
    )


def rc_input_present(chancount: int | None, channels: Mapping[int, int]) -> bool:
    """A receiver reports its channel count. MAVLink RC overrides (a
    simulator, or a ground station joystick) leave the count at 0 and fill
    the channel values only."""
    if chancount:
        return True
    return sum(1 for pwm in channels.values() if pwm) >= 8


def check_rc_link(
    chancount: int | None, rssi: int | None, channels: Mapping[int, int], override: bool = False
) -> CheckResult:
    title = "ELRS RC link (RC_CHANNELS)"
    if not rc_input_present(chancount, channels):
        return CheckResult(
            "rc_link", title, FAIL, "no RC input",
            ["transmitter on? receiver bound? SERIAL5_PROTOCOL 23, RC_PROTOCOLS 512, receiver on TELEM3"],
        )
    details = []
    statuses = []
    if not chancount and override:
        details.append("simulator: channel values come from MAVLink RC overrides, there is no receiver")
    elif not chancount:
        statuses.append(FAIL)
        details.append(
            "channel count is 0: the values come from MAVLink RC overrides, not from the receiver. "
            "A flight sign-off needs the receiver"
        )
    elif chancount < RC_MIN_CHANNELS:
        statuses.append(FAIL)
        details.append(f"{chancount} channels, need {RC_MIN_CHANNELS}")
    if chancount and not override and not receiver_frame(max(chancount, RC_MIN_CHANNELS), rssi):
        statuses.append(FAIL)
        meaning = "unknown (255 is the MAVLink 'invalid' value)" if rssi == RSSI_UNKNOWN else "no signal report from the receiver"
        details.append(
            f"RSSI {rssi}: {meaning} (RSSI_TYPE 3 reports the CRSF link as 1 to 254). A channel count "
            "without a receiver signal can be MAVLink RC overrides on a count left over from an earlier receiver frame. "
            "A flight sign-off needs the receiver"
        )
    for channel in (1, 2, 4):
        pwm = channels.get(channel)
        if pwm is None or abs(pwm - 1500) > 60:
            statuses.append(WARN)
            details.append(f"CH{channel} is {pwm} us with the stick released, expected about 1500")
    throttle = channels.get(3)
    if throttle is None or throttle > 1100:
        statuses.append(WARN)
        details.append(f"CH3 (throttle) is {throttle} us, expected the stick at the bottom")
    data = {"chancount": chancount, "rssi": rssi, "channels": {str(k): v for k, v in sorted(channels.items())}}
    data["source"] = "receiver" if chancount else "mavlink_override"
    if chancount:
        summary = f"{chancount} channels, RSSI {rssi}"
    else:
        summary = "RC override input on 8 channels" + (" (simulator)" if override else ", no receiver input")
    return CheckResult("rc_link", title, worst(statuses), summary, details, data)


# ---------------------------------------------------------------------------
# EKF
# ---------------------------------------------------------------------------


def decode_ekf_flags(flags: int) -> list[str]:
    return [name for name, bit in EKF_FLAGS.items() if flags & bit]


def check_ekf(
    flags: int | None,
    variances: Mapping[str, float],
    env: str,
    threshold: float = 0.8,
    allow_no_gps: bool = False,
    finite_only: Mapping[str, float] | None = None,
) -> CheckResult:
    """env is "outdoor" (GPS position needed) or "indoor" (relative position
    from optical flow is enough). variances are graded against
    FS_EKF_THRESH; finite_only (terrain_alt, airspeed) must only be real
    numbers: ArduPilot's EKF failsafe does not use them, but a NaN in them
    is an EKF that is not healthy."""
    finite_only = dict(finite_only or {})
    title = "EKF status (EKF_STATUS_REPORT)"
    if flags is None:
        return CheckResult("ekf", title, FAIL, "no EKF_STATUS_REPORT")
    set_flags = decode_ekf_flags(flags)
    data = {
        "flags": flags, "flag_names": set_flags, "env": env,
        "variances": {
            name: (value if finite(value) else str(value)) for name, value in {**variances, **finite_only}.items()
        },
        "FS_EKF_THRESH": threshold if finite(threshold) else str(threshold),
    }
    details = []
    statuses = []
    if not ekf_threshold_valid(threshold):
        statuses.append(FAIL)
        details.append(
            f"FS_EKF_THRESH {threshold} is not above 0 and at most 1: 0 switches the EKF check off. "
            "The variances are graded against 0.8"
        )
        threshold = 0.8
    required = ["attitude", "pos_vert_abs"]
    for name in required:
        if name not in set_flags:
            statuses.append(FAIL)
            details.append(f"flag {name} is not set")
    if "uninitialized" in set_flags:
        statuses.append(FAIL)
        details.append("EKF is uninitialized")
    if "gps_glitching" in set_flags:
        statuses.append(FAIL)
        details.append("EKF reports GPS glitching")
    if env == "outdoor":
        has_position = "pos_horiz_abs" in set_flags or "pred_pos_horiz_abs" in set_flags
        if not has_position:
            if allow_no_gps:
                statuses.append(SKIP)
                details.append("no absolute position (no GPS fix on the bench): repeat at the flight line")
            else:
                statuses.append(FAIL)
                details.append("no absolute horizontal position: wait for the GPS fix (12 satellites, HDOP under 1.0)")
    else:
        has_position = "pos_horiz_rel" in set_flags or "pred_pos_horiz_rel" in set_flags
        if not has_position:
            statuses.append(FAIL)
            details.append("no relative horizontal position from optical flow: check the floor texture and light")
    for name, value in variances.items():
        if not finite(value):
            statuses.append(FAIL)
            details.append(f"{name} variance is {value}: not a number, the EKF is not healthy")
        elif value >= threshold:
            statuses.append(FAIL)
            details.append(f"{name} variance {value:.2f} is at or above FS_EKF_THRESH {threshold:g}")
        elif value >= 0.5:
            statuses.append(WARN)
            details.append(f"{name} variance {value:.2f} is above 0.5")
    for name, value in finite_only.items():
        if not finite(value):
            statuses.append(FAIL)
            details.append(f"{name} variance is {value}: not a number, the EKF is not healthy")
    summary = "flags: " + ", ".join(set_flags)
    return CheckResult("ekf", title, worst(statuses), summary, details, data)


# ---------------------------------------------------------------------------
# pre-arm
# ---------------------------------------------------------------------------


def unhealthy_sensors(present: int, enabled: int, health: int) -> list[str]:
    bad = []
    for bit, name in SYS_STATUS_BITS.items():
        if present & bit and enabled & bit and not health & bit:
            bad.append(name)
    return bad


def check_prearm(
    present: int | None,
    enabled: int | None,
    health: int | None,
    prearm_texts: Sequence[str],
    cycles: Sequence[Sequence[str]] | None = None,
) -> CheckResult:
    """cycles: the PreArm texts of each MAV_CMD_RUN_PREARM_CHECKS run. When
    given, "only the safety switch" is accepted only if every run reported
    the safety switch: a cycle without it means texts were lost, and a lost
    text may have been a second reason."""
    title = "Pre-arm readiness (SYS_STATUS + STATUSTEXT)"
    if present is None or enabled is None or health is None:
        return CheckResult("prearm", title, FAIL, "no SYS_STATUS")
    bad = unhealthy_sensors(present, enabled, health)
    unique_texts = sorted(set(prearm_texts))
    data = {"unhealthy": bad, "prearm_texts": unique_texts}
    real_texts = [t for t in unique_texts if SAFETY_SWITCH_TEXT not in t.lower()]
    safety_only = bool(unique_texts) and not real_texts
    real_bad = [name for name in bad if name != "pre-arm check"]
    details = [f"unhealthy: {name}" for name in real_bad] + list(unique_texts)
    if real_bad or real_texts:
        return CheckResult("prearm", title, FAIL, f"{len(real_bad)} unhealthy sensor(s), {len(real_texts)} pre-arm message(s)", details, data)
    if "pre-arm check" in bad and not safety_only:
        details.append("the pre-arm bit is not healthy and the autopilot gave no reason: run again in 10 s")
        return CheckResult("prearm", title, FAIL, "pre-arm check not passed", details, data)
    if safety_only and cycles is not None and "pre-arm check" in bad:
        incomplete = [
            index for index, texts in enumerate(cycles, start=1)
            if not any(SAFETY_SWITCH_TEXT in text.lower() for text in texts)
        ]
        if incomplete:
            details.append(
                f"pre-arm cycle(s) {incomplete} of {len(cycles)} gave no reason while the pre-arm bit is unhealthy: "
                "a reason was lost on the link. Run again"
            )
            return CheckResult("prearm", title, FAIL, "pre-arm reasons incomplete", details, data)
    if safety_only:
        details.append("only the safety switch blocks arming: expected on the bench. Press it at the flight line only")
        return CheckResult("prearm", title, WARN, "ready except for the hardware safety switch", details, data)
    return CheckResult("prearm", title, PASS, "all present sensors healthy, pre-arm check passed", data=data)


# ---------------------------------------------------------------------------
# geofence, failsafes, battery
# ---------------------------------------------------------------------------


def check_fence(params: Mapping[str, float], env: str, breach_status: int | None) -> CheckResult:
    title = "Geofence"
    details = []
    statuses = []
    enable = as_int(params.get("FENCE_ENABLE", 0))
    fence_type = as_int(params.get("FENCE_TYPE", 0))
    numbers = {name: params.get(name, 0.0) for name in ("FENCE_ALT_MAX", "FENCE_RADIUS", "FENCE_MARGIN", "RTL_ALT_M", "RNGFND1_MAX")}
    bad_numbers = [name for name, value in numbers.items() if not finite(value)]
    if bad_numbers:
        statuses.append(FAIL)
        details.append(f"not a number: {', '.join(bad_numbers)}")
    numbers = {name: (value if finite(value) else 0.0) for name, value in numbers.items()}
    alt_max = numbers["FENCE_ALT_MAX"]
    radius = numbers["FENCE_RADIUS"]
    margin = numbers["FENCE_MARGIN"]
    rtl_alt = numbers["RTL_ALT_M"]
    data = {
        "FENCE_ENABLE": enable, "FENCE_TYPE": fence_type, "FENCE_ALT_MAX": alt_max,
        "FENCE_RADIUS": radius, "FENCE_MARGIN": margin, "breach_status": breach_status,
    }
    if fence_type is None:
        statuses.append(FAIL)
        details.append(f"FENCE_TYPE {params.get('FENCE_TYPE')} is not a whole number")
        fence_type = 0
    if enable != 1:
        statuses.append(FAIL)
        details.append("FENCE_ENABLE is not 1")
    if not fence_type & 1:
        statuses.append(FAIL)
        details.append("FENCE_TYPE bit 0 (maximum altitude) is not set")
    if rtl_alt + margin >= alt_max:
        statuses.append(FAIL)
        details.append(f"RTL_ALT_M {rtl_alt:g} + FENCE_MARGIN {margin:g} is not below FENCE_ALT_MAX {alt_max:g}")
    if env == "outdoor":
        if not fence_type & 2:
            statuses.append(FAIL)
            details.append("FENCE_TYPE bit 1 (circle) is not set for outdoor flight")
        if radius <= margin:
            statuses.append(FAIL)
            details.append(f"FENCE_RADIUS {radius:g} is not above FENCE_MARGIN {margin:g}")
    else:
        if fence_type & 6:
            statuses.append(FAIL)
            details.append("FENCE_TYPE has circle or polygon bits: these need GPS and block arming indoors")
        if as_int(params.get("GPS1_TYPE", 0)) != 0:
            statuses.append(FAIL)
            details.append("GPS1_TYPE is not 0 for the indoor profile")
        # optical flow height limit (RNGFND1_MAX x 0.7 - 1.0 m, at least 1 m)
        height_limit = max(numbers["RNGFND1_MAX"] * 0.7 - 1.0, 1.0)
        if rtl_alt > height_limit:
            statuses.append(FAIL)
            details.append(f"RTL_ALT_M {rtl_alt:g} is above the indoor height limit {height_limit:.1f} m: an RTL would climb into the net")
    if breach_status is None:
        if enable == 1:
            statuses.append(FAIL)
            details.append("no fresh FENCE_STATUS: the breach state is unknown")
    elif breach_status != 0:
        statuses.append(FAIL)
        details.append("FENCE_STATUS reports a breach")
    if env == "outdoor":
        summary = f"enabled {enable}, type {fence_type}, radius {radius:g} m, altitude {alt_max:g} m"
    else:
        summary = f"enabled {enable}, type {fence_type} (altitude only), altitude {alt_max:g} m"
    return CheckResult("fence", title, worst(statuses), summary, details, data)


def check_failsafes(params: Mapping[str, float], env: str) -> CheckResult:
    title = "Failsafe configuration"
    details = []
    statuses = []

    def need(condition: bool, message: str) -> None:
        if not condition:
            statuses.append(FAIL)
            details.append(message)

    get = lambda name: params.get(name, 0.0)  # noqa: E731
    # flags and actions are whole numbers: NaN or 0.5 is not "on"
    code = lambda name: as_int(params.get(name, 0.0))  # noqa: E731

    def active(name: str) -> bool:
        value = code(name)
        return value is not None and value != 0

    need(active("FS_THR_ENABLE"), "FS_THR_ENABLE is 0 or not a whole number: no radio failsafe")
    need(active("FS_GCS_ENABLE"), "FS_GCS_ENABLE is 0 or not a whole number: no ground station failsafe")
    need(active("FS_EKF_ACTION"), "FS_EKF_ACTION is 0 or not a whole number: the EKF failsafe only reports")
    need(ekf_threshold_valid(params.get("FS_EKF_THRESH", 0.8)), "FS_EKF_THRESH is not above 0 and at most 1: 0 switches the EKF check off")
    need(code("FS_CRASH_CHECK") == 1, "FS_CRASH_CHECK is not 1")
    need(active("BATT_FS_LOW_ACT"), "BATT_FS_LOW_ACT is 0 or not a whole number: no low battery action")
    need(active("BATT_FS_CRT_ACT"), "BATT_FS_CRT_ACT is 0 or not a whole number: no critical battery action")
    need(get("BATT_CAPACITY") > 0, "BATT_CAPACITY is 0")
    need(get("BATT_LOW_VOLT") > get("BATT_CRT_VOLT") > 0, "BATT_LOW_VOLT must be above BATT_CRT_VOLT, both above 0")
    need(get("BATT_LOW_MAH") > get("BATT_CRT_MAH") > 0, "BATT_LOW_MAH must be above BATT_CRT_MAH, both above 0")
    need(get("BATT_ARM_VOLT") > get("BATT_LOW_VOLT"), "BATT_ARM_VOLT must be above BATT_LOW_VOLT")
    capacity = get("BATT_CAPACITY")
    if finite(capacity) and capacity > 0:
        low_pct = 100.0 * get("BATT_LOW_MAH") / capacity
        crt_pct = 100.0 * get("BATT_CRT_MAH") / capacity
        need(abs(low_pct - 20.0) <= 1.0, f"BATT_LOW_MAH is {low_pct:.1f} percent of capacity, expected 20")
        need(abs(crt_pct - 10.0) <= 1.0, f"BATT_CRT_MAH is {crt_pct:.1f} percent of capacity, expected 10")
    if env == "indoor":
        need(code("FS_THR_ENABLE") == 3, "indoor: FS_THR_ENABLE must be 3 (always land), RTL needs GPS")
        need(code("BATT_FS_LOW_ACT") == 1, "indoor: BATT_FS_LOW_ACT must be 1 (land), RTL needs GPS")
        rtl_positions = [
            index for index in range(1, 7) if code(f"FLTMODE{index}") in (MODE_RTL, MODE_SMART_RTL)
        ]
        need(not rtl_positions, f"indoor: flight mode position(s) {rtl_positions} select RTL, which needs GPS and climbs")
    need(code("ARMING_SKIPCHK") == 0, "ARMING_SKIPCHK is not 0: some pre-arm checks are skipped")
    need(code("SCR_ENABLE") == 1, "SCR_ENABLE is not 1: the Lua safety scripts do not run")
    need("WDG_ENABLE" in params and code("WDG_ENABLE") == 1, "WDG_ENABLE missing or not 1: companion watchdog is not active")
    need("SBG_ENABLE" in params and code("SBG_ENABLE") == 1, "SBG_ENABLE missing or not 1: battery guard is not active")
    # The USB bench test of the watchdog (scripts/README.md) sets WDG_CHAN 0
    # and WDG_ARMED_ONLY 0. Neither value may reach a flight sign-off.
    need(
        "WDG_CHAN" in params and code("WDG_CHAN") == WDG_FLIGHT_CHANNEL,
        f"WDG_CHAN missing or not {WDG_FLIGHT_CHANNEL}: the watchdog does not listen to the companion on TELEM2 "
        f"(USB bench value left in?). Set WDG_CHAN,{WDG_FLIGHT_CHANNEL}",
    )
    need(
        "WDG_ARMED_ONLY" in params and code("WDG_ARMED_ONLY") == 1,
        "WDG_ARMED_ONLY missing or not 1: the watchdog acts while disarmed (USB bench value left in?). "
        "Set WDG_ARMED_ONLY,1",
    )
    data = {
        name: params.get(name)
        for name in (
            "FS_THR_ENABLE", "FS_GCS_ENABLE", "FS_EKF_ACTION", "FS_EKF_THRESH", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT",
            "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_LOW_MAH", "BATT_CRT_MAH", "BATT_CAPACITY",
            "WDG_ENABLE", "WDG_TIMEOUT_MS", "WDG_CHAN", "WDG_ARMED_ONLY", "SBG_ENABLE", "SBG_CHEM",
        )
    }
    if statuses:
        return CheckResult("failsafes", title, FAIL, f"{len(details)} failsafe problem(s)", details, data)
    return CheckResult("failsafes", title, PASS, "radio, ground station, EKF, battery and script failsafes are set", data=data)


def script_fault_texts(texts: Sequence[tuple[int | None, str] | str]) -> list[str]:
    """STATUSTEXT lines that show a failing Lua script, in arrival order.

    texts: (severity, text) pairs, or plain text when the severity is not
    known. A fault is an engine error (Lua:, Scripting:) or "internal error"
    at any severity, or a WDG: / SBG: text at ERROR or worse."""
    faults = []
    for item in texts:
        severity, text = item if isinstance(item, tuple) else (None, item)
        stripped = text.strip()
        if stripped.startswith(SCRIPT_FAULT_PREFIXES) or SCRIPT_FAULT_TEXT in stripped.lower():
            faults.append(text)
        elif (
            stripped.startswith(SCRIPT_TEXT_PREFIXES) and isinstance(severity, int)
            and severity <= MAV_SEVERITY_ERROR
        ):
            faults.append(text)
    return faults


@dataclass(frozen=True)
class AliveCounter:
    """What arrived of one script alive counter during the run."""

    count: int
    first: float
    last: float
    age_s: float  # seconds since the last copy, at the time of the check
    advances: int = 0  # copies whose value was above every earlier value
    advance_age_s: float | None = None  # seconds since the last such copy, None if it never rose
    decreases: int = 0  # copies whose value was below the copy before
    nonfinite: int = 0  # copies that were NaN or infinite


def check_scripts(
    fault_texts: Sequence[str],
    counters: Mapping[str, AliveCounter | None],
    nonfinite_named: Mapping[str, int] | None = None,
) -> CheckResult:
    """The Lua safety scripts must run without a fault for the whole run:
    no error STATUSTEXT, each alive counter advanced and is current, and no
    NAMED_VALUE_FLOAT (counters and script telemetry) was NaN or infinite.
    nonfinite_named: name -> non-finite copies during the run."""
    title = "Lua safety scripts running (STATUSTEXT faults, alive counters)"
    details: list[str] = []
    statuses: list[str] = []
    bad_values = {name: count for name, count in sorted((nonfinite_named or {}).items()) if count}
    for name, counter in counters.items():
        if counter is not None and counter.nonfinite:
            bad_values[name] = max(bad_values.get(name, 0), counter.nonfinite)
    distinct = list(dict.fromkeys(fault_texts))
    if distinct:
        statuses.append(FAIL)
        details.append(f"{len(fault_texts)} script fault message(s) during the run:")
        details += distinct[:5]
        if len(distinct) > 5:
            details.append(f"... and {len(distinct) - 5} more")
    for name, script in SCRIPT_ALIVE_COUNTERS.items():
        counter = counters.get(name)
        if counter is None or counter.count == 0:
            statuses.append(FAIL)
            details.append(f"no {name} counter: {script} on the vehicle is missing, stopped, or older than this repository")
        elif counter.count < 2 or counter.advances < 1 or counter.advance_age_s is None:
            statuses.append(FAIL)
            details.append(f"{name} did not advance ({counter.count} message(s)): {script} is not running")
        elif not finite(counter.age_s) or counter.age_s > SCRIPT_ALIVE_MAX_AGE_S:
            statuses.append(FAIL)
            details.append(f"{name} stopped {counter.age_s:.1f} s before the end of the run: {script} has stopped")
        elif counter.advance_age_s > SCRIPT_ALIVE_MAX_AGE_S:
            # still sent, but the value no longer rises: 1, 2, 2, 2, ... is a
            # script whose loop is stuck, or a copy that is not the script
            statuses.append(FAIL)
            details.append(
                f"{name} froze at {counter.last:g}: no rise for {counter.advance_age_s:.1f} s before the end of the run "
                f"({counter.count} message(s)): {script} is stuck"
            )
        elif counter.decreases:
            statuses.append(FAIL)
            details.append(
                f"{name} went backwards {counter.decreases} time(s): {script} restarted, or a second sender uses the name"
            )
        elif not finite(counter.last):
            statuses.append(FAIL)
            details.append(f"{name} ended at {counter.last}: not a number, {script} is not healthy")
    if bad_values:
        statuses.append(FAIL)
        details.append(
            "NAMED_VALUE_FLOAT not a number during the run: "
            + ", ".join(f"{name} ({count} time(s))" for name, count in sorted(bad_values.items()))
            + ": a script computed NaN or infinity"
        )
    data = {
        "faults": distinct[:20],
        "nonfinite_named": dict(sorted(bad_values.items())),
        "counters": {
            name: (None if counters.get(name) is None else asdict(counters[name]))  # type: ignore[arg-type]
            for name in SCRIPT_ALIVE_COUNTERS
        },
    }
    if statuses:
        dead = len(statuses) - (1 if distinct else 0) - (1 if bad_values else 0)
        parts = ([f"{len(fault_texts)} script fault message(s)"] if distinct else []) + (
            [f"{dead} script(s) not proven alive"] if dead else []
        ) + ([f"{len(bad_values)} value(s) not a number"] if bad_values else [])
        return CheckResult("scripts", title, FAIL, ", ".join(parts), details, data)
    return CheckResult(
        "scripts", title, PASS, "both scripts alive for the whole run, no script fault message", data=data
    )


def check_battery(voltage: float | None, params: Mapping[str, float], cells: int | None = 4) -> CheckResult:
    title = "Battery voltage (SYS_STATUS)"
    if voltage is None or not finite(voltage) or voltage <= 0:
        return CheckResult("battery", title, FAIL, "no battery voltage", ["check the PM02 V3 cable on POWER1 and BATT_MONITOR 4"])
    if cells is None or cells < 1:
        return CheckResult("battery", title, FAIL, f"{voltage:.2f} V, cell count unknown", ["SBG_CELLS is not a whole number of 1 or more"])
    arm_volt = params.get("BATT_ARM_VOLT", 0.0)
    if not finite(arm_volt):
        return CheckResult("battery", title, FAIL, f"{voltage:.2f} V", [f"BATT_ARM_VOLT is {arm_volt}: not a number"])
    full = 4.2 * cells
    data = {"voltage": round(voltage, 2), "per_cell": round(voltage / cells, 3), "BATT_ARM_VOLT": arm_volt}
    summary = f"{voltage:.2f} V ({voltage / cells:.2f} V per cell)"
    if voltage > full + 0.25:
        return CheckResult("battery", title, FAIL, summary, [f"above {full + 0.25:.2f} V: wrong pack or wrong BATT_VOLT_MULT"], data)
    if voltage < arm_volt:
        return CheckResult("battery", title, FAIL, summary, [f"below BATT_ARM_VOLT {arm_volt:g} V: charge the pack"], data)
    if voltage < full - 0.4:
        return CheckResult("battery", title, WARN, summary, [f"not a full pack ({full:.1f} V): start a flight with a full pack only"], data)
    return CheckResult("battery", title, PASS, summary, data=data)


def overall_verdict(results: Sequence[CheckResult]) -> str:
    statuses = [r.status for r in results]
    if FAIL in statuses:
        return "FAIL"
    if SKIP in statuses:
        return "INCOMPLETE"
    return "PASS"
