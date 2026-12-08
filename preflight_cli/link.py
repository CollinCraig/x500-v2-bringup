"""MAVLink connection wrapper with a simple blocking message pump.

The preflight tool is a listener. Through this class it only ever sends:
heartbeats, parameter read requests, message interval requests and the
"run pre-arm checks" command. The one exception is --sitl mode: the tool
then also sends RC overrides, and the CLI refuses that mode on anything but
a loopback endpoint.
"""

from __future__ import annotations

import os
import re
import time
from typing import Callable, Iterable

# pymavlink speaks MAVLink 1 unless this is set before the first import.
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

MAV = mavutil.mavlink


class LinkError(RuntimeError):
    pass


class LinkTimeout(LinkError):
    pass


def normalise_connect_string(connect: str, baud: int | None = None) -> tuple[str, int | None]:
    """Turn the user's --connect value into a pymavlink device string.

    Accepted forms:
        /dev/ttyACM0, /dev/ttyUSB0, COM7          serial (USB or SiK radio)
        /dev/ttyUSB0:57600, COM7:57600            serial with baud
        udpin:0.0.0.0:14550, udpout:host:port     UDP
        udp:host:port                             UDP (pymavlink semantics)
        tcp:127.0.0.1:5760                        TCP client
    """
    connect = connect.strip()
    lowered = connect.lower()
    for prefix in ("udpin:", "udpout:", "udp:", "tcp:", "tcpin:", "udpbcast:"):
        if lowered.startswith(prefix):
            return connect, None
    serial_match = re.match(r"^(com\d+|/dev/[^:]+)(?::(\d+))?$", connect, re.IGNORECASE)
    if serial_match:
        device = serial_match.group(1)
        file_baud = int(serial_match.group(2)) if serial_match.group(2) else None
        return device, (baud or file_baud or 115200)
    raise LinkError(f"unsupported --connect value: {connect!r}")


def is_loopback(connect: str) -> bool:
    """True only for TCP or UDP endpoints on the local machine."""
    lowered = connect.strip().lower()
    match = re.match(r"^(tcp|udp|udpin|udpout):([^:]+):\d+$", lowered)
    if not match:
        return False
    return match.group(2) in ("127.0.0.1", "localhost", "::1")


class MavLink:
    """One MAVLink connection and the state decoded from it."""

    def __init__(
        self,
        connect: str,
        baud: int | None = None,
        source_system: int = 255,
        source_component: int = MAV.MAV_COMP_ID_MISSIONPLANNER,
        heartbeat_type: int | None = MAV.MAV_TYPE_GCS,
        heartbeat_hz: float = 1.0,
        connect_timeout: float = 30.0,
    ) -> None:
        self.connect = connect
        device, serial_baud = normalise_connect_string(connect, baud)
        self.heartbeat_type = heartbeat_type
        self.heartbeat_enabled = heartbeat_type is not None
        self.heartbeat_period = 1.0 / heartbeat_hz if heartbeat_hz > 0 else None
        self._last_hb = 0.0
        self.last_hb_sent_wall = 0.0
        self.statustexts: list[tuple[float, int, str]] = []
        self._chunks: dict[tuple[int, int, int], dict[int, str]] = {}
        self.last: dict[str, object] = {}
        self.last_time: dict[str, float] = {}
        self.counts: dict[str, int] = {}
        self.params: dict[str, float] = {}
        self.param_count: int | None = None
        self.target_system = 1
        self.target_component = 1
        self.named: dict[str, float] = {}
        self.rc_override_values: dict[int, int] | None = None
        self._last_rc = 0.0
        self.listeners: list[Callable[[object], None]] = []
        deadline = time.time() + connect_timeout
        last_error: Exception | None = None
        self.conn = None
        while time.time() < deadline:
            try:
                kwargs = dict(source_system=source_system, source_component=source_component, autoreconnect=False)
                if serial_baud is not None:
                    kwargs["baud"] = serial_baud
                self.conn = mavutil.mavlink_connection(device, **kwargs)
                break
            except (ConnectionRefusedError, OSError) as exc:
                last_error = exc
                time.sleep(0.25)
        if self.conn is None:
            raise LinkError(f"could not connect to {connect}: {last_error}")

    # -- pump ---------------------------------------------------------------

    def send_heartbeat(self) -> None:
        self.conn.mav.heartbeat_send(
            self.heartbeat_type, MAV.MAV_AUTOPILOT_INVALID, 0, 0, MAV.MAV_STATE_ACTIVE
        )
        self.last_hb_sent_wall = time.time()

    def _send_rc_override(self) -> None:
        values = [65535] * 18
        for channel, pwm in (self.rc_override_values or {}).items():
            values[channel - 1] = pwm
        self.conn.mav.rc_channels_override_send(self.target_system, self.target_component, *values)

    def _handle(self, msg) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        now = time.time()
        self.last[mtype] = msg
        self.last_time[mtype] = now
        self.counts[mtype] = self.counts.get(mtype, 0) + 1
        if mtype == "STATUSTEXT":
            text = msg.text.rstrip("\x00")
            msg_id = getattr(msg, "id", 0)
            if msg_id:
                key = (msg.get_srcSystem(), msg.get_srcComponent(), msg_id)
                parts = self._chunks.setdefault(key, {})
                parts[getattr(msg, "chunk_seq", 0)] = text
                if len(text) < 50:
                    full = "".join(parts[i] for i in sorted(parts))
                    del self._chunks[key]
                    self.statustexts.append((now, msg.severity, full))
            else:
                self.statustexts.append((now, msg.severity, text))
        elif mtype == "PARAM_VALUE":
            self.params[msg.param_id] = msg.param_value
            self.param_count = msg.param_count
        elif mtype == "NAMED_VALUE_FLOAT":
            self.named[msg.name.rstrip(chr(0))] = msg.value
        elif mtype == "HEARTBEAT":
            if msg.get_srcComponent() == MAV.MAV_COMP_ID_AUTOPILOT1 and msg.type != MAV.MAV_TYPE_GCS:
                self.last["AP_HEARTBEAT"] = msg
                self.last_time["AP_HEARTBEAT"] = now
                self.target_system = msg.get_srcSystem()
                self.target_component = msg.get_srcComponent()
        for listener in self.listeners:
            listener(msg)

    def pump(self, duration: float = 0.0) -> None:
        """Read everything available for at least `duration` seconds and keep
        the heartbeat (and, in a simulator, the RC override) going."""
        end = time.time() + duration
        while True:
            now = time.time()
            if self.heartbeat_enabled and self.heartbeat_period and now - self._last_hb >= self.heartbeat_period:
                self.send_heartbeat()
                self._last_hb = now
            if self.rc_override_values is not None and now - self._last_rc >= 0.1:
                self._send_rc_override()
                self._last_rc = now
            msg = self.conn.recv_match(blocking=True, timeout=0.02)
            while msg is not None:
                self._handle(msg)
                msg = self.conn.recv_match(blocking=False)
            if time.time() >= end:
                return

    def wait(self, predicate: Callable[[], object], timeout: float, what: str, others: Iterable["MavLink"] = ()):
        """Pump until predicate() is truthy and return its value."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.pump(0.02)
            for other in others:
                other.pump(0.0)
            value = predicate()
            if value:
                return value
        raise LinkTimeout(f"timeout after {timeout:.0f} s waiting for {what}")

    # -- state --------------------------------------------------------------

    def mode(self) -> int | None:
        hb = self.last.get("AP_HEARTBEAT")
        return None if hb is None else hb.custom_mode

    def armed(self) -> bool:
        hb = self.last.get("AP_HEARTBEAT")
        return bool(hb and hb.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)

    def texts_since(self, index: int) -> list[str]:
        return [text for (_, _, text) in self.statustexts[index:]]

    def find_text(self, needle: str, start: int = 0) -> tuple[float, int, str] | None:
        for item in self.statustexts[start:]:
            if needle in item[2]:
                return item
        return None

    def wait_text(self, needle: str, timeout: float, start: int = 0, others: Iterable["MavLink"] = ()):
        return self.wait(lambda: self.find_text(needle, start), timeout, f"STATUSTEXT containing {needle!r}", others)

    def wait_heartbeat(self, timeout: float = 30.0) -> None:
        self.wait(lambda: self.last.get("AP_HEARTBEAT"), timeout, "autopilot heartbeat")

    # -- read-only requests ---------------------------------------------------

    def get_param(self, name: str, timeout: float = 3.0, retries: int = 3) -> float | None:
        """Read one parameter. Returns None if the vehicle does not have it."""
        for _ in range(retries):
            self.params.pop(name, None)
            self.conn.mav.param_request_read_send(
                self.target_system, self.target_component, name.encode("ascii"), -1
            )
            try:
                self.wait(lambda: name in self.params, timeout, f"PARAM_VALUE {name}")
                return self.params[name]
            except LinkTimeout:
                continue
        return None

    def fetch_all_params(self, timeout: float = 120.0) -> dict[str, float]:
        self.params.clear()
        self.param_count = None
        self.conn.mav.param_request_list_send(self.target_system, self.target_component)
        deadline = time.time() + timeout
        last_len = -1
        last_progress = time.time()
        while time.time() < deadline:
            self.pump(0.1)
            if self.param_count is not None and len(self.params) >= self.param_count:
                break
            if len(self.params) != last_len:
                last_len = len(self.params)
                last_progress = time.time()
            elif time.time() - last_progress > 3.0:
                # the stream stalled (lossy radio link): ask again
                self.conn.mav.param_request_list_send(self.target_system, self.target_component)
                last_progress = time.time()
        if self.param_count is None or len(self.params) < self.param_count:
            raise LinkError(f"parameter download incomplete: {len(self.params)} of {self.param_count}")
        return dict(self.params)

    def request_message(self, msg_id: int) -> None:
        self.conn.mav.command_long_send(
            self.target_system, self.target_component, MAV.MAV_CMD_REQUEST_MESSAGE, 0, msg_id, 0, 0, 0, 0, 0, 0
        )

    def request_interval(self, msg_id: int, hz: float) -> None:
        interval_us = -1 if hz <= 0 else int(1e6 / hz)
        self.conn.mav.command_long_send(
            self.target_system,
            self.target_component,
            MAV.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            interval_us,
            0,
            0,
            0,
            0,
            0,
        )

    def run_prearm_checks(self) -> None:
        self.conn.mav.command_long_send(
            self.target_system, self.target_component, MAV.MAV_CMD_RUN_PREARM_CHECKS, 0, 0, 0, 0, 0, 0, 0, 0
        )

    def close(self) -> None:
        try:
            self.conn.close()
        except Exception:
            pass
