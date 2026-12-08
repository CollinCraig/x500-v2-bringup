"""Small ArduCopter SITL harness used by tools/verify_sitl.py and the
SITL integration tests.

It starts the prebuilt SITL binary directly (no sim_vehicle.py, no MAVProxy),
talks MAVLink to it with pymavlink, and gives the tests a few blocking
helpers. Everything runs on loopback.

Environment:
    ARDUPILOT_SITL_BIN   path to build/sitl/bin/arducopter
                         (default: ~/ardupilot/build/sitl/bin/arducopter)
    X500_SITL_WORKDIR    directory for eeprom.bin, logs and scripts
                         (default: a fresh temporary directory)
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Iterable

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from preflight_cli.link import LinkError, LinkTimeout, MavLink  # noqa: E402
DEFAULT_HOME = "-35.363261,149.165230,584,353"
BASE_PORT = 5760

COPTER_MODES = {
    "STABILIZE": 0,
    "ALT_HOLD": 2,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}


def find_binary() -> Path:
    env = os.environ.get("ARDUPILOT_SITL_BIN")
    if env:
        return Path(env).expanduser()
    return Path("~/ardupilot/build/sitl/bin/arducopter").expanduser()


def sitl_available() -> bool:
    binary = find_binary()
    return binary.is_file() and os.access(binary, os.X_OK)


def ardupilot_root(binary: Path) -> Path:
    # <root>/build/sitl/bin/arducopter
    return binary.resolve().parents[3]


class SitlError(RuntimeError):
    pass


class ParamNotFound(SitlError):
    pass


class SitlTimeout(SitlError, LinkTimeout):
    pass


class Link(MavLink):
    """MavLink plus the write and flight commands that only the SITL tests use."""

    def __init__(self, url: str, **kwargs) -> None:
        try:
            super().__init__(url, **kwargs)
        except LinkError as exc:
            raise SitlError(str(exc)) from exc

    def wait(self, predicate, timeout, what, others=()):
        try:
            return super().wait(predicate, timeout, what, others)
        except LinkTimeout as exc:
            raise SitlTimeout(str(exc)) from exc

    # -- parameters -----------------------------------------------------------

    def set_param(self, name: str, value: float, timeout: float = 3.0, retries: int = 3) -> float:
        """PARAM_SET with readback. Returns the value the vehicle reports.
        Raises ParamNotFound if the vehicle never answers for this name."""
        for _ in range(retries):
            self.params.pop(name, None)
            self.conn.mav.param_set_send(
                self.target_system,
                self.target_component,
                name.encode("ascii"),
                float(value),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            try:
                self.wait(lambda: name in self.params, timeout, f"PARAM_VALUE {name}")
                return self.params[name]
            except SitlError:
                continue
        raise ParamNotFound(name)

    # -- commands -------------------------------------------------------------

    def command_long(self, command: int, *params: float, timeout: float = 5.0) -> int:
        padded = list(params) + [0.0] * (7 - len(params))
        self.last.pop("COMMAND_ACK", None)
        self.conn.mav.command_long_send(self.target_system, self.target_component, command, 0, *padded)

        def acked():
            ack = self.last.get("COMMAND_ACK")
            return ack if ack is not None and ack.command == command else None

        return self.wait(acked, timeout, f"COMMAND_ACK {command}").result

    def set_mode(self, mode: int, timeout: float = 5.0) -> None:
        self.conn.mav.set_mode_send(
            self.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode
        )
        self.wait(lambda: self.mode() == mode, timeout, f"mode {MODE_NAMES.get(mode, mode)}")

    def arm(self, timeout: float = 10.0) -> None:
        result = self.command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            recent = "; ".join(self.texts_since(max(0, len(self.statustexts) - 6)))
            raise SitlError(f"arm refused (result {result}): {recent}")
        self.wait(self.armed, timeout, "armed")

    def disarm(self, force: bool = False) -> None:
        self.command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196 if force else 0)
        self.wait(lambda: not self.armed(), 10.0, "disarmed")

    def takeoff(self, alt_m: float) -> None:
        result = self.command_long(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)
        if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise SitlError(f"takeoff refused (result {result})")

    def rel_alt_m(self) -> float | None:
        gpi = self.last.get("GLOBAL_POSITION_INT")
        return None if gpi is None else gpi.relative_alt / 1000.0

    def named_float(self, name: str) -> float | None:
        return self.named.get(name)


class Sitl:
    """One SITL process in its own working directory."""

    def __init__(
        self,
        binary: Path | None = None,
        workdir: Path | None = None,
        model: str = "x",
        speedup: int = 1,
        home: str = DEFAULT_HOME,
        extra_defaults: Iterable[Path] = (),
        serial_args: dict[int, str] | None = None,
        lua_scripts: Iterable[Path] = (),
    ) -> None:
        self.binary = Path(binary) if binary else find_binary()
        if not self.binary.is_file():
            raise SitlError(f"SITL binary not found: {self.binary}. Set ARDUPILOT_SITL_BIN.")
        env_workdir = os.environ.get("X500_SITL_WORKDIR")
        self._own_workdir = workdir is None and not env_workdir
        if workdir is None:
            workdir = Path(env_workdir) if env_workdir else Path(tempfile.mkdtemp(prefix="x500-sitl-"))
        self.workdir = Path(workdir)
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.model = model
        self.speedup = speedup
        self.home = home
        self.extra_defaults = [Path(p) for p in extra_defaults]
        self.serial_args = dict(serial_args or {})
        self.proc: subprocess.Popen | None = None
        self.log_path = self.workdir / "sitl_stdout.log"
        self._log_handle = None
        scripts_dir = self.workdir / "scripts"
        if scripts_dir.exists():
            shutil.rmtree(scripts_dir)
        scripts_dir.mkdir()
        for script in lua_scripts:
            shutil.copy2(script, scripts_dir / Path(script).name)

    def command(self, wipe: bool) -> list[str]:
        defaults = [ardupilot_root(self.binary) / "Tools" / "autotest" / "default_params" / "copter.parm"]
        defaults += self.extra_defaults
        cmd = [
            str(self.binary),
            "--model",
            self.model,
            "--speedup",
            str(self.speedup),
            "--home",
            self.home,
            "--defaults",
            ",".join(str(d) for d in defaults),
            "-I0",
        ]
        if wipe:
            cmd.append("--wipe")
        for index, device in sorted(self.serial_args.items()):
            cmd += [f"--serial{index}", device]
        return cmd

    def start(self, wipe: bool = False) -> None:
        if self.proc is not None:
            raise SitlError("SITL already running")
        self._log_handle = open(self.log_path, "ab")
        self.proc = subprocess.Popen(
            self.command(wipe),
            cwd=self.workdir,
            stdout=self._log_handle,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
        )
        time.sleep(0.5)
        if self.proc.poll() is not None:
            raise SitlError(f"SITL exited at start, see {self.log_path}")

    def stop(self) -> None:
        if self.proc is not None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)
            self.proc = None
        if self._log_handle is not None:
            self._log_handle.close()
            self._log_handle = None

    def gcs_link(self) -> Link:
        link = Link(f"tcp:127.0.0.1:{BASE_PORT}")
        link.wait_heartbeat(60.0)
        return link

    def serial_link(self, serial_index: int, **kwargs) -> Link:
        """Connect to the TCP port that SITL opened for SERIALn."""
        return Link(f"tcp:127.0.0.1:{BASE_PORT + serial_index}", **kwargs)

    def stdout_text(self) -> str:
        if self._log_handle is not None:
            self._log_handle.flush()
        return self.log_path.read_text(errors="replace") if self.log_path.exists() else ""

    def cleanup(self) -> None:
        self.stop()
        if self._own_workdir:
            shutil.rmtree(self.workdir, ignore_errors=True)

    def __enter__(self) -> "Sitl":
        return self

    def __exit__(self, *exc) -> None:
        self.cleanup()
