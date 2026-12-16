"""MAVLink connection wrapper with a simple blocking message pump.

The preflight tool is a listener. Through this class it only ever sends:
heartbeats, parameter read requests (the full list, the arm and stop
switch functions before the arm step, and single names at the end of the
run), message interval and message requests, the "run pre-arm checks"
command and TIMESYNC requests (the challenge of `ping()`). The one exception
is --sitl mode: the
tool then also sends RC overrides, and the CLI refuses that mode unless the
endpoint is a loopback one, the vehicle has SIM_* parameters and the
operator confirmed that the propellers are off.

Only the autopilot is listened to. The first HEARTBEAT from an autopilot
(component 1, not a ground station, companion or other peripheral) locks
the link onto that system and component ID. What arrives before that
heartbeat is held, and the frames of the sender that the link locks onto
are read in arrival order before the heartbeat itself: an arming notice
sent before the first heartbeat is not lost. Every message from any other
sender (a companion computer, a second vehicle, another ground station) is
dropped and counted in `foreign` (before the lock: `dropped_before_lock`);
a second autopilot is also counted in `other_autopilots`.

The hold before the lock is bounded (PRELOCK_MAX_TEXTS, PRELOCK_MAX_OTHER).
A STATUSTEXT that the cap pushes out is kept anyway when it is safety
critical (an arming notice, ERROR or worse, a script fault), in a separate
hold of PRELOCK_MAX_CRITICAL. Every frame that is pushed out of the first
two holds, kept or not, is counted per sender in `prelock_evicted`. If the
link then locks onto a sender whose frames overflowed the hold, that is
latched in `prelock_lost` and reported by `evidence_faults()`: the run
cannot prove what every frame said, so the sign-off fails closed. A flood
before the first heartbeat cannot evict the evidence silently.

Threat boundary: on an unsigned MAVLink link the system and component IDs
of a frame are its only sender identity, and any device on the link can
forge them. The lock therefore stops a careless second sender, not a
deliberate one. For the locked sender the link also counts packet sequence
rewinds (a duplicate or older sequence number: a second sender with the
same IDs, a routing loop, or a reboot) and time_boot_ms regressions, and it
records whether the frames carry a MAVLink 2 signature (the signed flag of
the frame header). It holds no signing key, so a signature is reported,
never verified. Only MAVLink 2 signing with a key on both ends
authenticates the sender.

Arming is tracked for the whole run: every autopilot heartbeat with the
armed flag and every arming notice in a STATUSTEXT ("Arming motors") is kept
in `armed_events`, whoever is listening at the time. A brief arm between
two heartbeats shows only in the notice. A MAVLink 2 STATUSTEXT sent in
chunks (same `id`, rising `chunk_seq`) is matched on the chunks joined so
far, so "Arming " + "motors" in two chunks is an arming notice even if the
last chunk never comes. An unfinished chunked text is kept for the whole run,
with no timeout: a chunk that comes 2 s or 30 s late is still joined to the
ones before it. At most MAX_PENDING_CHUNKED_TEXTS unfinished texts are kept;
past that the oldest one is closed as it is and the overflow is latched in
`chunk_overflow`, which `evidence_faults()` reports, so the sign-off fails
closed instead of dropping chunks silently.

`ping()` is a challenge-response: a TIMESYNC request with a fresh random
nonce in ts1, answered only by a TIMESYNC whose ts1 echoes it (ArduPilot
GCS_MAVLINK::handle_timesync copies ts1 into its reply). A frame that was
queued on the link before the nonce was made cannot carry it.

Every stored message carries its receive time. `age()`, `fresh()` and
`request_fresh()` let a check refuse a cached copy from a link that has gone
silent.
"""

from __future__ import annotations

import heapq
import math
import os
import re
import secrets
import time
from collections import Counter, deque
from typing import Callable, Iterable

# pymavlink speaks MAVLink 1 unless this is set before the first import.
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from .checks import MAV_SEVERITY_ERROR, script_fault_texts  # noqa: E402

MAV = mavutil.mavlink

# A check may use a stored message only if it is at most this old, and only
# while the last autopilot heartbeat is at most MAX_HEARTBEAT_AGE_S old.
MAX_MESSAGE_AGE_S = 2.0
MAX_HEARTBEAT_AGE_S = 3.0
# How long a check waits for a copy received after it asked for one.
FRESH_TIMEOUT_S = 3.0

# MAVLink STATUSTEXT text length. A chunk this long may be followed by more
# chunks of the same id; a shorter one (a NUL in the field) is the last.
STATUSTEXT_CHUNK_LEN = 50
# Unfinished chunked STATUSTEXT kept at once, for the whole run (no timeout).
# More than this latches a fault (chunk_overflow) that fails the sign-off.
MAX_PENDING_CHUNKED_TEXTS = 256

# Frames held before the first autopilot heartbeat: at most this many
# STATUSTEXT and this many other frames (the oldest go first). A safety
# critical STATUSTEXT pushed out of the first hold is kept in a third one of
# PRELOCK_MAX_CRITICAL. Every frame pushed out, kept or not, is counted per
# sender: if the link locks onto that sender, the sign-off fails.
PRELOCK_MAX_TEXTS = 1024
PRELOCK_MAX_OTHER = 4096
PRELOCK_MAX_CRITICAL = 256

# HEARTBEAT types that are never the autopilot, even on component 1.
NOT_AUTOPILOT_TYPES = {
    MAV.MAV_TYPE_GCS,
    MAV.MAV_TYPE_ONBOARD_CONTROLLER,
    MAV.MAV_TYPE_GIMBAL,
    MAV.MAV_TYPE_ADSB,
    MAV.MAV_TYPE_CAMERA,
    MAV.MAV_TYPE_ODID,
}


# STATUSTEXT that ArduPilot sends when the vehicle arms: "Arming motors"
# (Copter), "Throttle armed" (Plane). Not "Disarming motors", not an arming
# refusal ("Arm: ...", "PreArm: ...").
ARMING_NOTICE = re.compile(r"(?<![a-z])(?:arming motors|throttle armed|motors armed)\b", re.IGNORECASE)


def arming_notice(text: str) -> bool:
    return bool(ARMING_NOTICE.search(text or ""))


def safety_critical_text(severity: int | None, text: str) -> bool:
    """A STATUSTEXT that a check needs: an arming notice, ERROR or worse, or
    a Lua script fault at any severity."""
    return arming_notice(text) or (isinstance(severity, int) and severity <= MAV_SEVERITY_ERROR) or bool(
        script_fault_texts([(severity, text)])
    )


def frame_signed(msg) -> bool:
    """True when a frame carries a MAVLink 2 signature block: bit 0
    (MAVLINK_IFLAG_SIGNED) of incompat_flags in the frame header.
    pymavlink's get_signed() is True only after it checked the signature
    with a key, so it is always False for a tool that holds none."""
    flags = getattr(getattr(msg, "_header", None), "incompat_flags", 0)
    return isinstance(flags, int) and bool(flags & getattr(MAV, "MAVLINK_IFLAG_SIGNED", 0x01))


def non_finite_fields(msg) -> list[str]:
    """Names of the float fields of a message that are NaN or infinite."""
    found = []
    for name in msg.get_fieldnames():
        value = getattr(msg, name, None)
        values = value if isinstance(value, (list, tuple)) else [value]
        if any(isinstance(v, float) and not math.isfinite(v) for v in values):
            found.append(name)
    return found


def is_autopilot_heartbeat(msg) -> bool:
    return (
        msg.get_type() == "HEARTBEAT"
        and msg.get_srcComponent() == MAV.MAV_COMP_ID_AUTOPILOT1
        and msg.type not in NOT_AUTOPILOT_TYPES
        and msg.autopilot != MAV.MAV_AUTOPILOT_INVALID
    )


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
        self._chunk_severity: dict[tuple[int, int, int], int] = {}
        self._chunk_started: dict[tuple[int, int, int], float] = {}
        self._chunk_final: dict[tuple[int, int, int], int] = {}
        self._chunk_armed: set[tuple[int, int, int]] = set()  # chunked texts already recorded as arming notices
        self.chunk_overflow = 0  # unfinished chunked texts closed early because too many were open (latched)
        # frames before the first autopilot heartbeat: (arrival index, time, message)
        self._prelock_texts: deque = deque()
        self._prelock_other: deque = deque()
        self._prelock_critical: list = []  # safety critical texts pushed out of _prelock_texts
        self._prelock_index = 0
        self.prelock_evicted: Counter = Counter()  # (system, component) -> frames pushed out by the pre-lock caps
        self.prelock_kept: Counter = Counter()  # (system, component) -> of those, safety critical texts kept
        self.prelock_lost = 0  # frames of the locked autopilot pushed out before the lock (latched at the lock)
        self.prelock_lost_kept = 0  # of those, safety critical texts that were kept and read
        # TIMESYNC challenge: every nonce sent, and the receive position of its echo
        self._nonces_sent: set[int] = set()
        self._nonce_replies: dict[int, int] = {}
        self.timesync_unmatched = 0  # TIMESYNC replies that echo no nonce of this link
        self.last: dict[str, object] = {}
        self.last_time: dict[str, float] = {}
        # receive order of accepted messages: "arrived after the request" must not
        # depend on the clock resolution (about 15 ms for time.time() on Windows)
        self.rx_seq = 0
        self.last_seq: dict[str, int] = {}
        self.counts: dict[str, int] = {}
        self.params: dict[str, float] = {}
        self.param_count: int | None = None
        self.target_system = 1
        self.target_component = 1
        self.named: dict[str, float] = {}
        self.named_first: dict[str, tuple[float, float]] = {}  # name -> (time, value) of the first copy
        self.named_count: dict[str, int] = {}
        self.autopilot: tuple[int, int] | None = None  # (system, component) the link is locked onto
        self.foreign: Counter = Counter()  # (system, component) -> messages dropped after the lock
        self.other_autopilots: Counter = Counter()  # (system, component) -> autopilot heartbeats from another sender
        self.dropped_before_lock = 0  # frames of other senders that arrived before the lock, or lost to the caps
        # sender checks of the locked autopilot (see the threat boundary above)
        self._ap_seq: int | None = None
        self.seq_rewinds = 0  # duplicate or older packet sequence numbers
        self.seq_lost = 0  # packets missing from the sequence (loss on the link)
        self._boot_ms: dict[str, int] = {}
        self.time_regressions: Counter = Counter()  # message type -> time_boot_ms went backwards
        self.signed_frames = 0  # frames with a MAVLink 2 signature (not verified: no key)
        self.unsigned_frames = 0
        # every PARAM_VALUE of the autopilot, in receive order: (rx_seq, name, value)
        self.param_history: list[tuple[int, str, float]] = []
        self.params_download_seq: int | None = None  # rx_seq when the full download started
        self.params_complete_seq: int | None = None  # rx_seq of the PARAM_VALUE that completed the download
        self.params_downloaded: dict[str, float] = {}  # the table at that moment, before any later frame
        self._downloading = False
        # the run, for the reports: set by the caller ("rc_switches", "rc_loss", ...)
        self.phase = ""
        self.ap_heartbeats = 0
        # every sign of an armed vehicle: (rx_seq, time, phase, what)
        self.armed_events: list[tuple[int, float, str, str]] = []
        # every NaN or infinite value in EKF_STATUS_REPORT and NAMED_VALUE_FLOAT: (rx_seq, phase, "MSG.field")
        self.nonfinite: list[tuple[int, str, str]] = []
        self.named_nonfinite: Counter = Counter()  # NAMED_VALUE_FLOAT name -> non-finite copies
        self.named_max: dict[str, float] = {}
        self.named_advances: Counter = Counter()  # name -> copies above every earlier value
        self.named_decreases: Counter = Counter()  # name -> copies below the copy before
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

    def _hold_before_lock(self, now: float, msg) -> None:
        """Keep a frame that arrived before the first autopilot heartbeat.
        When a hold is full its oldest frame goes; a safety critical text
        moves to the critical hold instead. Every frame lost is counted for
        its sender."""
        is_text = msg.get_type() == "STATUSTEXT"
        held = self._prelock_texts if is_text else self._prelock_other
        limit = PRELOCK_MAX_TEXTS if is_text else PRELOCK_MAX_OTHER
        if len(held) >= limit:
            item = held.popleft()
            old = item[2]
            sender = (old.get_srcSystem(), old.get_srcComponent())
            self.prelock_evicted[sender] += 1
            if (
                is_text and len(self._prelock_critical) < PRELOCK_MAX_CRITICAL
                and safety_critical_text(old.severity, old.text.rstrip("\x00"))
            ):
                self._prelock_critical.append(item)  # evictions go oldest first: stays in arrival order
                self.prelock_kept[sender] += 1
            else:
                self.dropped_before_lock += 1
        self._prelock_index += 1
        held.append((self._prelock_index, now, msg))

    def _lock(self, msg) -> None:
        """Lock onto the autopilot of this heartbeat, then read the frames
        that it sent before the heartbeat, in arrival order. Frames of every
        other sender are dropped."""
        source = (msg.get_srcSystem(), msg.get_srcComponent())
        self.autopilot = source
        self.target_system, self.target_component = source
        self.prelock_lost = self.prelock_evicted.get(source, 0)
        self.prelock_lost_kept = self.prelock_kept.get(source, 0)
        held = list(heapq.merge(
            self._prelock_critical, self._prelock_texts, self._prelock_other, key=lambda item: item[0],
        ))
        self._prelock_critical.clear()
        self._prelock_texts.clear()
        self._prelock_other.clear()
        for _, then, earlier in held:
            if (earlier.get_srcSystem(), earlier.get_srcComponent()) == source:
                self._process(earlier, earlier.get_type(), then)
            else:
                self.dropped_before_lock += 1

    def _handle(self, msg) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        now = time.time()
        if self.autopilot is None:
            if not is_autopilot_heartbeat(msg):
                self._hold_before_lock(now, msg)
                return
            self._lock(msg)
        else:
            source = (msg.get_srcSystem(), msg.get_srcComponent())
            if source != self.autopilot:
                self.foreign[source] += 1
                if is_autopilot_heartbeat(msg):
                    self.other_autopilots[source] += 1
                return
        self._process(msg, mtype, now)

    def _sender_checks(self, msg, mtype: str) -> None:
        """Sequence, time stamp and signature of a frame of the locked autopilot."""
        try:
            seq = msg.get_seq()
        except AttributeError:
            seq = None
        if isinstance(seq, int):
            if self._ap_seq is not None:
                delta = (seq - self._ap_seq) % 256
                if delta == 0 or delta > 128:
                    self.seq_rewinds += 1
                elif delta > 1:
                    self.seq_lost += delta - 1
            self._ap_seq = seq
        boot_ms = getattr(msg, "time_boot_ms", None)
        if isinstance(boot_ms, int):
            previous = self._boot_ms.get(mtype)
            if previous is not None and boot_ms < previous:
                self.time_regressions[mtype] += 1
            self._boot_ms[mtype] = boot_ms
        if frame_signed(msg):
            self.signed_frames += 1
        else:
            self.unsigned_frames += 1

    def sender_anomalies(self) -> list[str]:
        """What the sender checks found, in words. Empty when nothing was seen."""
        found = []
        if self.seq_rewinds:
            found.append(
                f"{self.seq_rewinds} packet(s) of autopilot {self.autopilot} repeated or went back in the sequence: "
                "a second sender with the same system and component ID, a routing loop, or a reboot"
            )
        if self.time_regressions:
            types = ", ".join(f"{name} ({count})" for name, count in sorted(self.time_regressions.items()))
            found.append(f"time_boot_ms went backwards in {types}: an autopilot reboot or a forged frame")
        if self.other_autopilots:
            others = ", ".join(f"{s}/{c} ({n})" for (s, c), n in sorted(self.other_autopilots.items()))
            found.append(f"another autopilot is on the link: {others}. The lock may be on the wrong vehicle")
        return found

    def evidence_faults(self) -> list[str]:
        """Latched losses of autopilot frames that may have held an arming
        notice or a fault, in words. Any of them means the run cannot prove
        the vehicle stayed disarmed and fault free: the sign-off fails."""
        found = []
        if self.prelock_lost:
            dropped = self.prelock_lost - self.prelock_lost_kept
            found.append(
                f"{self.prelock_lost} frame(s) of autopilot {self.autopilot} overflowed the hold before the first "
                f"autopilot heartbeat (more than {PRELOCK_MAX_TEXTS} STATUSTEXT or {PRELOCK_MAX_OTHER} other frames): "
                f"{self.prelock_lost_kept} safety critical text(s) kept, {dropped} frame(s) lost. A flood before the "
                "lock can hide an arming notice or a fault"
            )
        if self.chunk_overflow:
            found.append(
                f"{self.chunk_overflow} chunked STATUSTEXT reassembly(ies) closed early (more than "
                f"{MAX_PENDING_CHUNKED_TEXTS} unfinished at once): an arming notice split across chunks may have "
                "been missed"
            )
        return found

    def security_summary(self) -> dict:
        total = self.signed_frames + self.unsigned_frames
        return {
            "autopilot": list(self.autopilot) if self.autopilot else None,
            "frames": total,
            "signed_frames": self.signed_frames,
            "unsigned_frames": self.unsigned_frames,
            "signing_active": total > 0 and self.unsigned_frames == 0,
            "signatures_verified": False,
            "seq_rewinds": self.seq_rewinds,
            "seq_lost": self.seq_lost,
            "time_regressions": dict(sorted(self.time_regressions.items())),
            "other_autopilots": {f"{s}/{c}": n for (s, c), n in sorted(self.other_autopilots.items())},
        }

    def _process(self, msg, mtype: str, now: float) -> None:
        """Record one frame of the locked autopilot that arrived at `now`."""
        self._sender_checks(msg, mtype)
        self.rx_seq += 1
        self.last[mtype] = msg
        self.last_time[mtype] = now
        self.last_seq[mtype] = self.rx_seq
        self.counts[mtype] = self.counts.get(mtype, 0) + 1
        if mtype == "STATUSTEXT":
            self._statustext(msg, now)
        elif mtype == "TIMESYNC":
            if msg.tc1 != 0:  # a reply; tc1 0 is a request from the autopilot to us
                if msg.ts1 in self._nonces_sent:
                    self._nonce_replies.setdefault(msg.ts1, self.rx_seq)
                else:
                    self.timesync_unmatched += 1
        elif mtype == "PARAM_VALUE":
            self.params[msg.param_id] = msg.param_value
            self.param_count = msg.param_count
            self.param_history.append((self.rx_seq, msg.param_id, msg.param_value))
            if (
                self._downloading and self.params_complete_seq is None
                and self.param_count is not None and len(self.params) >= self.param_count
            ):
                # the table is complete with this frame: a frame after it, even in
                # the same receive batch, is a change after the download
                self.params_complete_seq = self.rx_seq
                self.params_downloaded = dict(self.params)
        elif mtype == "EKF_STATUS_REPORT":
            for name in non_finite_fields(msg):
                self.nonfinite.append((self.rx_seq, self.phase, f"EKF_STATUS_REPORT.{name}"))
        elif mtype == "NAMED_VALUE_FLOAT":
            name = msg.name.rstrip(chr(0))
            value = msg.value
            if not math.isfinite(value):
                # recorded, never compared: NaN fails every < and >
                self.named_nonfinite[name] += 1
                self.nonfinite.append((self.rx_seq, self.phase, f"NAMED_VALUE_FLOAT.{name}"))
            else:
                previous = self.named.get(name)
                if previous is not None and math.isfinite(previous) and value < previous:
                    self.named_decreases[name] += 1
                if name not in self.named_max:
                    self.named_max[name] = value
                elif value > self.named_max[name]:
                    # a rise above every earlier value: the counter advanced
                    self.named_max[name] = value
                    self.named_advances[name] += 1
                    self.last_time["NAMED_RISE:" + name] = now
            self.named[name] = value
            self.named_first.setdefault(name, (now, value))
            self.named_count[name] = self.named_count.get(name, 0) + 1
            self.last_time["NAMED:" + name] = now
        elif mtype == "HEARTBEAT" and is_autopilot_heartbeat(msg):
            self.last["AP_HEARTBEAT"] = msg
            self.last_time["AP_HEARTBEAT"] = now
            self.last_seq["AP_HEARTBEAT"] = self.rx_seq
            self.ap_heartbeats += 1
            if msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED:
                self.armed_events.append((self.rx_seq, now, self.phase, "HEARTBEAT armed"))
        for listener in self.listeners:
            listener(msg)

    def _arming_text(self, now: float, text: str) -> None:
        self.armed_events.append((self.rx_seq, now, self.phase, f"STATUSTEXT {text!r}"))

    def _statustext(self, msg, now: float) -> None:
        """A STATUSTEXT: whole, or one chunk of a MAVLink 2 chunked text. An
        arming notice is looked for in the chunks joined so far, every time a
        chunk arrives, so a notice split over two chunks is found even if
        the last chunk never comes."""
        text = msg.text.rstrip("\x00")
        msg_id = getattr(msg, "id", 0) or 0
        if not msg_id:
            if arming_notice(text):
                self._arming_text(now, text)
            self.statustexts.append((now, msg.severity, text))
            return
        key = (msg.get_srcSystem(), msg.get_srcComponent(), msg_id)
        chunk_seq = getattr(msg, "chunk_seq", 0) or 0
        if key in self._chunks and chunk_seq in self._chunks[key]:
            self._finish_chunks(key, now)  # the id is used again: the old text never finished
        if key not in self._chunks:
            if len(self._chunks) >= MAX_PENDING_CHUNKED_TEXTS:
                # never drop chunks silently: close the oldest one and latch the overflow
                oldest = min(self._chunk_started, key=self._chunk_started.get)
                self.chunk_overflow += 1
                self._finish_chunks(oldest, now)
            self._chunks[key] = {}
            self._chunk_severity[key] = msg.severity
            self._chunk_started[key] = now
        parts = self._chunks[key]
        parts[chunk_seq] = text
        joined = "".join(parts[i] for i in sorted(parts))
        if key not in self._chunk_armed and arming_notice(joined):
            self._chunk_armed.add(key)
            self._arming_text(now, joined)
        if len(text) < STATUSTEXT_CHUNK_LEN:
            prev_final = self._chunk_final.get(key)
            self._chunk_final[key] = chunk_seq if prev_final is None else min(prev_final, chunk_seq)
        final_seq = self._chunk_final.get(key)
        if (
            final_seq is not None
            and len(parts) == final_seq + 1
            and all(i in parts for i in range(final_seq + 1))
        ):
            self._finish_chunks(key, now)

    def _finish_chunks(self, key: tuple[int, int, int], now: float) -> None:
        parts = self._chunks.pop(key)
        severity = self._chunk_severity.pop(key, 6)
        self._chunk_started.pop(key, None)
        self._chunk_final.pop(key, None)
        full = "".join(parts[i] for i in sorted(parts))
        if key not in self._chunk_armed and arming_notice(full):
            self._arming_text(now, full)
        self._chunk_armed.discard(key)
        self.statustexts.append((now, severity, full))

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

    def age(self, key: str) -> float:
        """Seconds since the last message of this type (or "AP_HEARTBEAT",
        or "NAMED:<name>") arrived. Infinite if it never arrived."""
        stamp = self.last_time.get(key)
        return float("inf") if stamp is None else time.time() - stamp

    def heartbeat_age(self) -> float:
        return self.age("AP_HEARTBEAT")

    def alive(self) -> bool:
        return self.heartbeat_age() <= MAX_HEARTBEAT_AGE_S

    def fresh(self, mtype: str, max_age: float = MAX_MESSAGE_AGE_S):
        """The stored message if it is at most max_age old and the autopilot
        heartbeat is current, else None. Never a copy from a silent link."""
        if self.age(mtype) > max_age or not self.alive():
            return None
        return self.last.get(mtype)

    def request_fresh(self, mtype: str, timeout: float = FRESH_TIMEOUT_S):
        """Ask the autopilot for mtype and return the first copy that arrives
        after the request (from the reply or from the stream). None if the
        link stays silent for `timeout` or the heartbeat is stale."""
        since = self.rx_seq
        msg_id = getattr(MAV, f"MAVLINK_MSG_ID_{mtype}")
        self.request_message(msg_id)
        try:
            self.wait(lambda: self.last_seq.get(mtype, 0) > since, timeout, f"fresh {mtype}")
        except LinkTimeout:
            return None
        if not self.alive():
            return None
        return self.last[mtype]

    def armed_since(self, seq: int) -> list[tuple[int, float, str, str]]:
        """Signs of an armed vehicle (armed heartbeat, arming notice) that
        arrived after receive position seq."""
        return [event for event in self.armed_events if event[0] > seq]

    def incomplete_texts(self) -> list[tuple[int, str]]:
        """(severity, text) of chunked STATUSTEXT whose last chunk never came."""
        return [
            (self._chunk_severity.get(key, 6), "".join(parts[i] for i in sorted(parts)))
            for key, parts in self._chunks.items()
        ]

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

    def heartbeat_after(self, seq: int, timeout: float) -> bool:
        """True once an autopilot heartbeat arrives after receive position
        `seq`. A heartbeat that was already read does not count."""
        try:
            self.wait(lambda: self.last_seq.get("AP_HEARTBEAT", 0) > seq, timeout, "autopilot heartbeat")
            return True
        except LinkTimeout:
            return False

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
        """Download the whole table. Returns it as it was when the frame that
        completed it arrived: a PARAM_VALUE after that frame (even in the same
        receive batch) is a change, and every PARAM_VALUE since the download
        started stays in `param_history`."""
        self.params.clear()
        self.param_count = None
        self.params_download_seq = self.rx_seq
        self.params_complete_seq = None
        self.params_downloaded = {}
        self._downloading = True
        try:
            self.conn.mav.param_request_list_send(self.target_system, self.target_component)
            deadline = time.time() + timeout
            last_len = -1
            last_progress = time.time()
            while time.time() < deadline:
                self.pump(0.1)
                if self.params_complete_seq is not None:
                    break
                if len(self.params) != last_len:
                    last_len = len(self.params)
                    last_progress = time.time()
                elif time.time() - last_progress > 3.0:
                    # the stream stalled (lossy radio link): ask again
                    self.conn.mav.param_request_list_send(self.target_system, self.target_component)
                    last_progress = time.time()
        finally:
            self._downloading = False
        if self.params_complete_seq is None:
            raise LinkError(f"parameter download incomplete: {len(self.params)} of {self.param_count}")
        return dict(self.params_downloaded)

    def reread_params(self, names: Iterable[str], timeout: float = 15.0, chunk: int = 20) -> dict[str, float]:
        """Ask the autopilot for each named parameter again (PARAM_REQUEST_READ)
        and return {name: value} of the answers that arrived after the
        request. An answer to a request sent now is proof that the autopilot
        is still there: a copy queued on the link before cannot be one.
        Names without an answer within `timeout` are missing from the result."""
        wanted = list(dict.fromkeys(names))
        answers: dict[str, float] = {}
        asked: set[str] = set()

        def listener(msg) -> None:
            if msg.get_type() == "PARAM_VALUE" and msg.param_id in asked:
                answers[msg.param_id] = msg.param_value

        self.listeners.append(listener)
        try:
            deadline = time.time() + timeout
            while time.time() < deadline:
                missing = [name for name in wanted if name not in answers]
                if not missing:
                    break
                batch = missing[:chunk]
                for name in batch:
                    asked.add(name)
                    self.conn.mav.param_request_read_send(
                        self.target_system, self.target_component, name.encode("ascii"), -1
                    )
                batch_deadline = min(deadline, time.time() + 1.0)
                while time.time() < batch_deadline and any(name not in answers for name in batch):
                    self.pump(0.02)
        finally:
            self.listeners.remove(listener)
        return answers

    def request_message(self, msg_id: int) -> None:
        self.conn.mav.command_long_send(
            self.target_system, self.target_component, MAV.MAV_CMD_REQUEST_MESSAGE, 0, msg_id, 0, 0, 0, 0, 0, 0
        )

    def _new_nonce(self) -> int:
        """A random non-zero int64 that this link never sent before."""
        while True:
            nonce = secrets.randbits(62) + 1
            if nonce not in self._nonces_sent:
                self._nonces_sent.add(nonce)
                return nonce

    def ping(self, timeout: float = FRESH_TIMEOUT_S, attempts: int = 3) -> int | None:
        """Challenge-response proof that the autopilot is there now. Sends a
        TIMESYNC request (tc1 0) with a nonce made in this call in ts1, up to
        `attempts` times with a new nonce each time (ArduPilot drops a request
        when its send buffer is full), and waits for a TIMESYNC reply of the
        locked autopilot that echoes one of them. Returns the receive position
        of the reply, or None. No frame queued before this call can be it."""
        nonces: list[int] = []
        deadline = time.time() + timeout
        per_attempt = timeout / max(1, attempts)

        def answered() -> int | None:
            seqs = [self._nonce_replies[n] for n in nonces if n in self._nonce_replies]
            return min(seqs) if seqs else None

        while time.time() < deadline:
            nonce = self._new_nonce()
            nonces.append(nonce)
            self.conn.mav.timesync_send(0, nonce)
            attempt_deadline = min(deadline, time.time() + per_attempt)
            while time.time() < attempt_deadline:
                self.pump(0.02)
                seq = answered()
                if seq is not None:
                    return seq
        return None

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
