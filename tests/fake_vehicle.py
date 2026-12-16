"""A small simulated ArduCopter for offline tests of the preflight CLI.

It replaces the object that pymavlink's mavutil.mavlink_connection() returns.
Real MAVLink 2 frames are packed and parsed in both directions, so the CLI
runs its normal code path. Time is virtual: a blocking read with nothing to
deliver advances the clock, so a full bench run takes well under a second.

The model covers what the CLI looks at: parameters, AUTOPILOT_VERSION,
SYS_STATUS, RC_CHANNELS, flight mode switching from the mode channel, the
arm switch with the Motor Emergency Stop interlock, EKF source switching,
EKF_STATUS_REPORT, DISTANCE_SENSOR, OPTICAL_FLOW, FENCE_STATUS, pre-arm
texts, MAV_CMD_REQUEST_MESSAGE for every streamed message, TIMESYNC requests
(answered as ArduCopter 4.7.2 GCS_MAVLINK::handle_timesync does: tc1 its own
time in nanoseconds, ts1 copied from the request) and the WDG_ALIVE /
SBG_ALIVE counters of the two Lua safety scripts. It also records every
message type that the tool sends.
"""

from __future__ import annotations

from collections import Counter, deque

from preflight_cli import rc
from preflight_cli.cli import Ui
from preflight_cli.link import MAV

ALL_SENSORS = 0x01 | 0x02 | 0x04 | 0x08 | 0x20 | 0x40 | 0x100 | 0x10000 | 0x200000 | 0x2000000 | 0x10000000
RC_BIT = 0x10000
PREARM_BIT = 0x10000000
EKF_OUTDOOR_READY = 1 | 2 | 4 | 8 | 16 | 32 | 64 | 256 | 512
EKF_INDOOR_READY = 1 | 2 | 4 | 8 | 32 | 64 | 256
EKF_NO_POSITION = 1 | 2 | 4 | 32

CALIBRATED = {
    "INS_ACCOFFS_X": 0.012, "INS_ACCOFFS_Y": -0.03, "INS_ACCOFFS_Z": 0.08,
    "COMPASS_OFS_X": 35.0, "COMPASS_OFS_Y": -12.0, "COMPASS_OFS_Z": 60.0,
    "RC1_MIN": 988, "RC1_MAX": 2012, "RC2_MIN": 988, "RC2_MAX": 2012,
    "RC3_MIN": 988, "RC3_MAX": 2012, "RC4_MIN": 988, "RC4_MAX": 2012,
}

OVERRIDE_TIMEOUT_S = 3.0

# A SITL parameter table: the fingerprint names of preflight_cli.cli
# (SIM_SPEEDUP, SIM_ENGINE_MUL, SIM_GPS1_TYPE) and more than 20 SIM_* names,
# as ArduPilot SITL has (it has hundreds).
SITL_PARAMS = {
    name: 1.0 for name in (
        "SIM_SPEEDUP", "SIM_ENGINE_MUL", "SIM_ENGINE_FAIL", "SIM_GPS1_TYPE", "SIM_GPS1_ENABLE", "SIM_BATT_CAP_AH",
        "SIM_BARO_RND", "SIM_MAG_RND", "SIM_ACC1_RND", "SIM_GYR1_RND", "SIM_WIND_SPD", "SIM_WIND_DIR", "SIM_RATE_HZ",
        "SIM_SONAR_SCALE", "SIM_SONAR_RND", "SIM_FLOW_ENABLE", "SIM_TERRAIN", "SIM_IMU_COUNT", "SIM_DRIFT_SPEED",
        "SIM_DRIFT_TIME", "SIM_RC_FAIL", "SIM_FRM_REF_AMP", "SIM_BATT_RES_OHM",
    )
}
SITL_PARAMS["SIM_BATT_VOLTAGE"] = 16.7


class VirtualClock:
    """Stands in for the `time` module inside preflight_cli."""

    def __init__(self) -> None:
        self.now = 1_800_000_000.0

    def time(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += seconds


class FakeVehicle:
    def __init__(self, clock: VirtualClock, params: dict[str, float]) -> None:
        self.clock = clock
        self.params = dict(params)
        self.vehicle_tx = MAV.MAVLink(None, srcSystem=1, srcComponent=1)
        self.to_ground = MAV.MAVLink(None)  # parses what the vehicle sends
        self.from_ground = MAV.MAVLink(None)  # parses what the tool sends
        self.to_ground.robust_parsing = True
        self.from_ground.robust_parsing = True
        self.mav = MAV.MAVLink(self, srcSystem=255, srcComponent=MAV.MAV_COMP_ID_MISSIONPLANNER)
        self.queue: deque = deque()
        self.sent_types: Counter = Counter()
        self.commands: Counter = Counter()
        self.streams: dict[int, float] = {}
        self.next_due: dict[int, float] = {}
        self.boot = clock.now
        self.closed = False

        # behaviour switches for the tests
        self.heartbeat_enabled = True
        self.tx_on = True
        self.receiver_holds_last_values = False  # a wrong failsafe setting
        self.transmitter = {1: 1500, 2: 1500, 3: 988, 4: 1500, 5: 988, 6: 1165, 7: 988, 8: 988}
        self.override: dict[int, int] = {}
        self.override_time = -1e9
        self.mtf_enabled = True
        self.distance_cm = 60
        self.flow_quality = 150
        self.ekf_flags = EKF_OUTDOOR_READY
        self.variances = (0.02, 0.01, 0.03, 0.05, 0.0)
        self.present = ALL_SENSORS
        self.enabled = ALL_SENSORS
        self.unhealthy = 0
        self.prearm_texts = ["PreArm: Safety Switch"]
        self.voltage = 16.7
        self.fence_breach = 0
        self.sw_version = 4 << 24 | 7 << 16 | 2 << 8 | 255
        self.git_hash = "fb773567"
        self.refuse_modes: set[int] = set()
        self.estop_interlock = True  # False: a vehicle that arms with the stop on
        self.scripts_alive = {"WDG_ALIVE": True, "SBG_ALIVE": True}  # False: that script has stopped
        self.alive_counts = {"WDG_ALIVE": 0, "SBG_ALIVE": 0}
        self.last_alive = -1e9

        # state
        self.mode = 0
        self.armed = False
        self.last_aux: dict[int, str | None] = {}
        self.last_mode_position: int | None = None
        self.last_hb = -1e9

    # -- link object API that preflight_cli.link uses -----------------------

    def write(self, data: bytes) -> None:
        for message in self.from_ground.parse_buffer(bytes(data)) or []:
            self._from_ground(message)

    def recv_match(self, blocking: bool = False, timeout: float | None = None):
        self._generate()
        if self.queue:
            return self.queue.popleft()
        if blocking:
            self.clock.sleep(timeout or 0.02)
            self._generate()
            if self.queue:
                return self.queue.popleft()
        return None

    def close(self) -> None:
        self.closed = True

    # -- vehicle to tool ----------------------------------------------------

    def _send(self, message) -> None:
        data = message.pack(self.vehicle_tx)
        self.vehicle_tx.seq = (self.vehicle_tx.seq + 1) % 256
        for parsed in self.to_ground.parse_buffer(data) or []:
            self.queue.append(parsed)

    def send_text(self, text: str, severity: int = 6) -> None:
        self._send(self.vehicle_tx.statustext_encode(severity, text.encode("ascii")))

    def _boot_ms(self) -> int:
        return int((self.clock.now - self.boot) * 1000)

    def _rc_values(self) -> tuple[int, dict[int, int]]:
        """Channel count and channel values that the autopilot sees."""
        if self.tx_on or self.receiver_holds_last_values:
            return 16, {ch: self.transmitter.get(ch, 1500) for ch in range(1, 17)}
        if self.clock.now - self.override_time < OVERRIDE_TIMEOUT_S and self.override:
            return 0, {ch: self.override.get(ch, 0) for ch in range(1, 17)}
        return 0, {ch: 0 for ch in range(1, 17)}

    def _update_switches(self) -> None:
        count, channels = self._rc_values()
        if not any(channels.values()):
            return
        mode_channel = int(self.params.get("FLTMODE_CH", 5))
        position = rc.mode_position(channels.get(mode_channel))
        if position is not None and position != self.last_mode_position:
            self.last_mode_position = position
            wanted = int(self.params.get(f"FLTMODE{position}", 0))
            if wanted in self.refuse_modes:
                self.send_text(f"Flight mode change failed: {rc.COPTER_MODE_NAMES.get(wanted, wanted)} requires position", 4)
            elif wanted != self.mode:
                self.mode = wanted
                self._heartbeat()
        for channel in range(1, 17):
            option = int(self.params.get(f"RC{channel}_OPTION", 0))
            if option == 0:
                continue
            position = rc.aux_position(channels.get(channel))
            if position == self.last_aux.get(channel):
                continue
            first = channel not in self.last_aux
            self.last_aux[channel] = position
            if first or position is None:
                continue
            if option == rc.AUX_EKF_SOURCE:
                source_set = {"low": 1, "mid": 2, "high": 3}[position]
                self.send_text(f"Using EKF Source Set {source_set}")
            elif option == rc.AUX_MOTOR_ESTOP:
                self.send_text(f"RC{channel}: MotorEStop {position.upper()}")
            elif option == rc.AUX_ARM_DISARM:
                if position == "high":
                    stop_channels = rc.find_option_channel(self.params, rc.AUX_MOTOR_ESTOP)
                    stopped = any(rc.aux_position(channels.get(ch)) == "high" for ch in stop_channels)
                    if stopped and self.estop_interlock:
                        self.send_text("Arm: Motors Emergency Stopped", 2)
                    else:
                        self.armed = True
                        self._heartbeat()
                elif position == "low" and self.armed:
                    self.armed = False
                    self._heartbeat()

    def _heartbeat(self) -> None:
        base_mode = MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (MAV.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
        self._send(self.vehicle_tx.heartbeat_encode(MAV.MAV_TYPE_QUADROTOR, MAV.MAV_AUTOPILOT_ARDUPILOTMEGA, base_mode, self.mode, MAV.MAV_STATE_STANDBY))
        self.last_hb = self.clock.now

    def _stream(self, msg_id: int) -> None:
        tx = self.vehicle_tx
        if msg_id == MAV.MAVLINK_MSG_ID_SYS_STATUS:
            count, channels = self._rc_values()
            health = self.present & ~self.unhealthy
            if not any(channels.values()):
                health &= ~RC_BIT
            if self.prearm_texts or self.unhealthy:
                health &= ~PREARM_BIT
            self._send(tx.sys_status_encode(self.present, self.enabled, health, 250, int(self.voltage * 1000), 30, 95, 0, 0, 0, 0, 0, 0))
        elif msg_id == MAV.MAVLINK_MSG_ID_RC_CHANNELS:
            count, channels = self._rc_values()
            values = [channels[ch] for ch in range(1, 17)] + [0, 0]
            self._send(tx.rc_channels_encode(self._boot_ms(), count, *values, 200 if count else 255))
        elif msg_id == MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT:
            self._send(tx.ekf_status_report_encode(self.ekf_flags, *self.variances))
        elif msg_id == MAV.MAVLINK_MSG_ID_DISTANCE_SENSOR and self.mtf_enabled:
            min_cm = int(round(self.params.get("RNGFND1_MIN", 0.08) * 100))
            max_cm = int(round(self.params.get("RNGFND1_MAX", 12.0) * 100))
            self._send(tx.distance_sensor_encode(self._boot_ms(), min_cm, max_cm, self.distance_cm, 0, 0, 25, 255))
        elif msg_id == MAV.MAVLINK_MSG_ID_OPTICAL_FLOW and self.mtf_enabled:
            self._send(tx.optical_flow_encode(self._boot_ms() * 1000, 0, 0, 0, 0.0, 0.0, self.flow_quality, -1.0))
        elif msg_id == MAV.MAVLINK_MSG_ID_FENCE_STATUS and int(self.params.get("FENCE_ENABLE", 0)) == 1:
            self._send(tx.fence_status_encode(self.fence_breach, 0, 0, 0))

    def _generate(self) -> None:
        if self.closed:
            return
        now = self.clock.now
        self._update_switches()
        if self.heartbeat_enabled and now - self.last_hb >= 1.0:
            self._heartbeat()
        if now - self.last_alive >= 1.0:
            self.last_alive = now
            for name, running in self.scripts_alive.items():
                if running:
                    self.alive_counts[name] += 1
                    count = float(self.alive_counts[name])
                    self._send(self.vehicle_tx.named_value_float_encode(self._boot_ms(), name.encode("ascii"), count))
        for msg_id, interval in self.streams.items():
            if now >= self.next_due.get(msg_id, 0.0):
                self.next_due[msg_id] = now + interval
                self._stream(msg_id)

    # -- tool to vehicle ----------------------------------------------------

    def _from_ground(self, message) -> None:
        mtype = message.get_type()
        self.sent_types[mtype] += 1
        tx = self.vehicle_tx
        if mtype == "PARAM_REQUEST_LIST":
            names = sorted(self.params)
            for index, name in enumerate(names):
                self._send(tx.param_value_encode(name.encode("ascii"), float(self.params[name]), MAV.MAV_PARAM_TYPE_REAL32, len(names), index))
        elif mtype == "PARAM_REQUEST_READ":
            name = message.param_id
            if name in self.params:
                self._send(tx.param_value_encode(name.encode("ascii"), float(self.params[name]), MAV.MAV_PARAM_TYPE_REAL32, len(self.params), 0))
        elif mtype == "PARAM_SET":
            self.params[message.param_id] = message.param_value
        elif mtype == "TIMESYNC" and message.tc1 == 0:
            # a request: reply with our time (never 0) and the request's ts1, unchanged
            tc1 = int((self.clock.now - self.boot) * 1e9) + 1
            self._send(tx.timesync_encode(tc1, message.ts1))
        elif mtype == "RC_CHANNELS_OVERRIDE":
            self.override = {
                ch: getattr(message, f"chan{ch}_raw") for ch in range(1, 9) if getattr(message, f"chan{ch}_raw") not in (0, 65535)
            }
            self.override_time = self.clock.now
        elif mtype == "COMMAND_LONG":
            self.commands[message.command] += 1
            if message.command == MAV.MAV_CMD_SET_MESSAGE_INTERVAL:
                msg_id = int(message.param1)
                if message.param2 > 0:
                    self.streams[msg_id] = message.param2 / 1e6
                else:
                    self.streams.pop(msg_id, None)
            elif message.command == MAV.MAV_CMD_REQUEST_MESSAGE and int(message.param1) == MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                custom = list(self.git_hash.encode("ascii"))[:8]
                custom += [0] * (8 - len(custom))
                self._send(tx.autopilot_version_encode(0, self.sw_version, 0, 0, 0, custom, [0] * 8, [0] * 8, 0, 0, 0))
            elif message.command == MAV.MAV_CMD_REQUEST_MESSAGE:
                self._stream(int(message.param1))  # ArduPilot answers with one copy
            elif message.command == MAV.MAV_CMD_RUN_PREARM_CHECKS:
                for text in self.prearm_texts:
                    self.send_text(text, 2)


class Operator(Ui):
    """A scripted person at the transmitter. Follows each prompt of the tool."""

    def __init__(
        self, vehicle: FakeVehicle, answer: str = "PROPS OFF", mistakes: dict[str, int | None] | None = None,
        env: str = "outdoor", tty: bool = True,
    ) -> None:
        self.vehicle = vehicle
        self.answer = answer
        self.tty = tty  # a person at a terminal; False: the answers come from a pipe
        self.mistakes = mistakes or {}
        self.lines: list[str] = []
        self.questions: list[str] = []
        # outdoor is the default of read_rc_mapping; passing env only for indoor keeps
        # this harness usable against older versions of preflight_cli
        mapping = rc.read_rc_mapping(vehicle.params, env) if env != "outdoor" else rc.read_rc_mapping(vehicle.params)
        self.plan = rc.build_switch_plan(mapping) if mapping.ok else []

    def say(self, text: str = "") -> None:
        self.lines.append(text)
        if not text.startswith("  -> "):
            return
        prompt = text[5:]
        if prompt == "Switch the transmitter OFF":
            self.vehicle.tx_on = False
        elif prompt == "Switch the transmitter ON":
            self.vehicle.tx_on = True
        else:
            step = next(s for s in self.plan if s.prompt == prompt)
            pwm = self.mistakes.get(step.key, step.target_pwm())
            if pwm is not None:
                self.vehicle.transmitter[step.channel] = pwm

    def ask(self, prompt: str) -> str:
        self.questions.append(prompt)
        return self.answer

    def is_tty(self) -> bool:
        return self.tty

    def output(self) -> str:
        return "\n".join(self.lines)
