"""RC switch logic. Pure functions, no MAVLink I/O.

PWM thresholds are the ArduPilot ones (libraries/RC_Channel):
  flight mode switch, 6 positions:  <1231, <1361, <1491, <1621, <1750, >=1750
  auxiliary switch:                 low <1200, high >1800, middle between
  valid pulse:                      801 to 2199
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Mapping, Sequence

from .params import as_int

RC_MIN_LIMIT_PWM = 800
RC_MAX_LIMIT_PWM = 2200
AUX_LOW_BELOW = 1200
AUX_HIGH_ABOVE = 1800

# upper edge (exclusive) of flight mode positions 1 to 5
MODE_EDGES = (1231, 1361, 1491, 1621, 1750)
# band centres used as transmitter targets and by the simulator
MODE_CENTRES = {1: 1165, 2: 1295, 3: 1425, 4: 1555, 5: 1685, 6: 1815}
AUX_TARGET_PWM = {"low": 1000, "mid": 1500, "high": 2000}

# minimum distance to a band edge before the tool warns
MARGIN_WARN_US = 30

AUX_ARM_DISARM = 153
AUX_MOTOR_ESTOP = 31
AUX_EKF_SOURCE = 90

COPTER_MODE_NAMES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    16: "POSHOLD",
    17: "BRAKE",
    21: "SMART_RTL",
}

# Modes that ArduCopter refuses without a position estimate. On a bench
# without one, a refusal of these is a warning. Every other mode (STABILIZE,
# ACRO, ALT_HOLD, LAND) needs no position: a refusal of those is a failure.
MODES_NEEDING_POSITION = frozenset({3, 4, 5, 6, 7, 16, 17, 21})

EXPECTED_FLTMODES = (0, 2, 5, 4, 6, 9)
# Indoors there is no GPS: position 5 is LAND, so no switch position selects RTL.
EXPECTED_FLTMODES_INDOOR = (0, 2, 5, 4, 9, 9)


def expected_fltmodes(env: str = "outdoor") -> tuple[int, ...]:
    return EXPECTED_FLTMODES_INDOOR if env == "indoor" else EXPECTED_FLTMODES


def pwm_valid(pwm: int | None) -> bool:
    return pwm is not None and RC_MIN_LIMIT_PWM < pwm < RC_MAX_LIMIT_PWM


def mode_position(pwm: int | None) -> int | None:
    """Flight mode switch position 1 to 6, or None for an invalid pulse."""
    if not pwm_valid(pwm):
        return None
    for index, edge in enumerate(MODE_EDGES):
        if pwm < edge:
            return index + 1
    return 6


def mode_band(position: int) -> tuple[int, int]:
    """Inclusive PWM band of a flight mode position."""
    low = RC_MIN_LIMIT_PWM + 1 if position == 1 else MODE_EDGES[position - 2]
    high = RC_MAX_LIMIT_PWM - 1 if position == 6 else MODE_EDGES[position - 1] - 1
    return low, high


def mode_margin(pwm: int, position: int) -> int:
    """Distance in microseconds from pwm to the nearest edge of the band that
    another position owns. Negative when pwm is outside the band."""
    low, high = mode_band(position)
    margins = []
    if position > 1:
        margins.append(pwm - low)
    if position < 6:
        margins.append(high - pwm)
    return min(margins)


def aux_position(pwm: int | None) -> str | None:
    """Auxiliary switch position: "low", "mid", "high", or None if invalid."""
    if not pwm_valid(pwm):
        return None
    if pwm < AUX_LOW_BELOW:
        return "low"
    if pwm > AUX_HIGH_ABOVE:
        return "high"
    return "mid"


def aux_margin(pwm: int, position: str) -> int:
    if position == "low":
        return AUX_LOW_BELOW - 1 - pwm
    if position == "high":
        return pwm - (AUX_HIGH_ABOVE + 1)
    return min(pwm - AUX_LOW_BELOW, AUX_HIGH_ABOVE - pwm)


def find_option_channel(params: Mapping[str, float], option: int, max_channel: int = 16) -> list[int]:
    """Channels whose RCn_OPTION equals `option` exactly (152.9999 is not 153)."""
    found = []
    for channel in range(1, max_channel + 1):
        if as_int(params.get(f"RC{channel}_OPTION")) == option:
            found.append(channel)
    return found


@dataclass(frozen=True)
class SwitchStep:
    key: str
    channel: int
    kind: str  # "mode" or "aux"
    expect: object  # mode position (int) or aux position (str)
    prompt: str
    expect_text: str | None = None
    expect_mode: int | None = None
    expect_not_armed: bool = False
    restore: bool = False  # a step that only puts a switch back
    interlock: bool = False  # the Motor Emergency Stop ON step: it must pass before the arm switch is touched
    needs_interlock: bool = False  # the arm step: never run unless the interlock step passed
    needs_disarmed: bool = False  # moves the emergency stop to RUN: never run unless fresh telemetry shows DISARMED, never armed, and the arm switch at DISARM

    def target_pwm(self) -> int:
        if self.kind == "mode":
            return MODE_CENTRES[int(self.expect)]  # type: ignore[arg-type]
        return AUX_TARGET_PWM[str(self.expect)]

    def matches(self, pwm: int | None) -> bool:
        if self.kind == "mode":
            return mode_position(pwm) == self.expect
        return aux_position(pwm) == self.expect

    def margin(self, pwm: int) -> int:
        if self.kind == "mode":
            return mode_margin(pwm, int(self.expect))  # type: ignore[arg-type]
        return aux_margin(pwm, str(self.expect))


@dataclass
class RcMapping:
    mode_channel: int | None
    arm_channels: list[int]
    estop_channels: list[int]
    ekf_channels: list[int]
    fltmodes: list[int | None]
    problems: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems


def read_rc_mapping(params: Mapping[str, float], env: str = "outdoor") -> RcMapping:
    """Read the switch mapping from vehicle parameters and list every
    deviation from the pack's layout (arm, 6 modes, emergency stop, EKF source).
    env selects the expected flight modes (indoor: no RTL position)."""
    mapping = RcMapping(
        mode_channel=as_int(params.get("FLTMODE_CH")),
        arm_channels=find_option_channel(params, AUX_ARM_DISARM),
        estop_channels=find_option_channel(params, AUX_MOTOR_ESTOP),
        ekf_channels=find_option_channel(params, AUX_EKF_SOURCE),
        fltmodes=[as_int(params.get(f"FLTMODE{i}")) for i in range(1, 7)],
    )
    if mapping.mode_channel != 6:
        mapping.problems.append(f"FLTMODE_CH is {mapping.mode_channel}, expected 6")
    if mapping.arm_channels != [5]:
        mapping.problems.append(f"Arm/Disarm (RCx_OPTION 153) is on channels {mapping.arm_channels}, expected [5]")
    if len(mapping.estop_channels) != 1:
        mapping.problems.append(
            f"Motor Emergency Stop (RCx_OPTION 31) is on channels {mapping.estop_channels}, expected exactly one"
        )
    if len(mapping.ekf_channels) != 1:
        mapping.problems.append(
            f"EKF source (RCx_OPTION 90) is on channels {mapping.ekf_channels}, expected exactly one"
        )
    expected = expected_fltmodes(env)
    if tuple(mapping.fltmodes) != expected:
        mapping.problems.append(
            f"FLTMODE1..6 are {mapping.fltmodes}, expected {list(expected)} ({env})"
        )
    if mapping.mode_channel is not None:
        option = params.get(f"RC{mapping.mode_channel}_OPTION")
        if option is not None and as_int(option) != 0:
            mapping.problems.append(
                f"RC{mapping.mode_channel}_OPTION is {option:g}: the flight mode channel must have no auxiliary function"
            )
    used = mapping.arm_channels + mapping.estop_channels + mapping.ekf_channels
    if mapping.mode_channel in used or len(set(used)) != len(used):
        mapping.problems.append("two switch functions share one channel")
    return mapping


def build_switch_plan(mapping: RcMapping) -> list[SwitchStep]:
    """The bench sequence. The emergency stop goes HIGH before the arm switch
    is tested: ArduPilot refuses to arm while the motors are emergency
    stopped, so the arm switch is proven without arming. The arm step needs
    the interlock step: if the emergency stop is not proven ON, the arm
    switch is never moved (the CLI aborts the arm test). Both steps that move
    the emergency stop to RUN (the first one and the release after the arm
    test) need fresh telemetry that shows the vehicle disarmed, never armed,
    and the arm switch at DISARM: otherwise the stop stays at STOP."""
    if not mapping.ok:
        raise ValueError("RC mapping has problems: " + "; ".join(mapping.problems))
    arm = mapping.arm_channels[0]
    estop = mapping.estop_channels[0]
    ekf = mapping.ekf_channels[0]
    mode_ch = int(mapping.mode_channel)  # type: ignore[arg-type]
    steps = [
        SwitchStep("arm_low", arm, "aux", "low", f"Arm switch (CH{arm}) to DISARM"),
        SwitchStep(
            "estop_low", estop, "aux", "low", f"Motor Emergency Stop switch (CH{estop}) to RUN (off)", needs_disarmed=True,
        ),
        SwitchStep("ekf_low", ekf, "aux", "low", f"EKF source switch (CH{ekf}) to position 1 (set 1)"),
    ]
    for position in range(1, 7):
        mode = mapping.fltmodes[position - 1]
        name = COPTER_MODE_NAMES.get(mode, f"mode {mode}")  # type: ignore[arg-type]
        steps.append(
            SwitchStep(
                f"mode_{position}",
                mode_ch,
                "mode",
                position,
                f"Flight mode switch (CH{mode_ch}) to position {position}: {name}",
                expect_mode=mode,
            )
        )
    steps.append(
        SwitchStep("mode_home", mode_ch, "mode", 1, f"Flight mode switch (CH{mode_ch}) back to position 1", restore=True)
    )
    steps += [
        SwitchStep(
            "ekf_mid", ekf, "aux", "mid", f"EKF source switch (CH{ekf}) to position 2 (set 2)",
            expect_text="Using EKF Source Set 2",
        ),
        SwitchStep(
            "ekf_back", ekf, "aux", "low", f"EKF source switch (CH{ekf}) back to position 1 (set 1)",
            expect_text="Using EKF Source Set 1",
        ),
        SwitchStep(
            "estop_high", estop, "aux", "high", f"Motor Emergency Stop switch (CH{estop}) to STOP (on)", interlock=True,
        ),
        SwitchStep(
            "arm_high", arm, "aux", "high",
            f"Arm switch (CH{arm}) to ARM. The emergency stop is on: the vehicle must NOT arm",
            expect_not_armed=True, needs_interlock=True,
        ),
        SwitchStep("arm_back", arm, "aux", "low", f"Arm switch (CH{arm}) back to DISARM", restore=True),
        SwitchStep(
            "estop_back", estop, "aux", "low", f"Motor Emergency Stop switch (CH{estop}) back to RUN (off)",
            restore=True, needs_disarmed=True,
        ),
    ]
    return steps


def sitl_baseline_channels(mapping: RcMapping) -> dict[int, int]:
    """Stick and switch values that the simulator transmitter starts from."""
    channels = {1: 1500, 2: 1500, 3: 1000, 4: 1500}
    for channel in mapping.arm_channels + mapping.estop_channels + mapping.ekf_channels:
        channels[channel] = AUX_TARGET_PWM["low"]
    if mapping.mode_channel is not None:
        channels[mapping.mode_channel] = MODE_CENTRES[1]
    return channels


def sitl_start_channels(mapping: RcMapping) -> dict[int, int]:
    """What the simulator transmitter sends before the switch test: the
    baseline with the Motor Emergency Stop at STOP. Only the first RUN step,
    after the CLI proved the vehicle disarmed, moves it to RUN."""
    channels = sitl_baseline_channels(mapping)
    for channel in mapping.estop_channels:
        channels[channel] = AUX_TARGET_PWM["high"]
    return channels


@dataclass
class StepResult:
    step: SwitchStep
    status: str  # PASS, WARN, FAIL, SKIP
    pwm: int | None
    detail: str
    ran: bool = True  # False: the step was not run (the arm test was aborted)


def evaluate_samples(
    step: SwitchStep,
    samples: Iterable[tuple[float, int | None]],
    hold_s: float = 0.4,
) -> tuple[bool, int | None]:
    """Scan (time, pwm) samples. True when the expected position is held
    without interruption for hold_s. Also returns the last pwm seen."""
    held_since: float | None = None
    last_pwm: int | None = None
    for timestamp, pwm in samples:
        last_pwm = pwm
        if step.matches(pwm):
            if held_since is None:
                held_since = timestamp
            if timestamp - held_since >= hold_s:
                return True, pwm
        else:
            held_since = None
    return False, last_pwm


def grade_step(step: SwitchStep, reached: bool, pwm: int | None, extra_failures: Sequence[str] = ()) -> StepResult:
    if not reached:
        seen = "no valid pulse" if not pwm_valid(pwm) else f"{pwm} us"
        return StepResult(step, "FAIL", pwm, f"position not reached, last value {seen}")
    if extra_failures:
        return StepResult(step, "FAIL", pwm, "; ".join(extra_failures))
    margin = step.margin(int(pwm))  # type: ignore[arg-type]
    if margin < MARGIN_WARN_US:
        return StepResult(step, "WARN", pwm, f"{pwm} us is only {margin} us from the band edge")
    return StepResult(step, "PASS", pwm, f"{pwm} us, {margin} us inside the band")
