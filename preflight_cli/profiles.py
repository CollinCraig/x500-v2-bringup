"""Profile selection: which .param files make up the expected configuration."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from .params import ParamEntry, ParamFile, merge_profiles, parse_param_file

BASE_FILE = "x500_v2_base.param"
BATTERY_FILES = {
    "auline": "battery_auline_4s_4500_liion.param",
    "zeee": "battery_zeee_4s_3300_lipo.param",
}
ENV_FILES = {
    "outdoor": "env_outdoor_dbrca.param",
    "indoor": "env_indoor_cage.param",
}
OPENDRONEID_FILE = "opendroneid_template.param"


def default_params_dir() -> Path:
    repo_params = Path(__file__).resolve().parent.parent / "params"
    if repo_params.is_dir():
        return repo_params
    return Path.cwd() / "params"


@dataclass
class Profile:
    battery: str
    env: str
    opendroneid: bool
    files: list[ParamFile] = field(default_factory=list)
    extra: list[ParamFile] = field(default_factory=list)
    paths: list[Path] = field(default_factory=list)
    extra_paths: list[Path] = field(default_factory=list)

    @property
    def expected(self) -> dict[str, ParamEntry]:
        return merge_profiles(self.files + self.extra)

    @property
    def file_names(self) -> list[str]:
        return [Path(f.path).name for f in self.files]

    @property
    def extra_names(self) -> list[str]:
        return [Path(f.path).name for f in self.extra]


def load_profile(
    battery: str,
    env: str,
    opendroneid: bool = False,
    params_dir: str | Path | None = None,
    profile_base: str | Path | None = None,
    extra_overlays: list[str] | None = None,
) -> Profile:
    """Load base, battery, environment and optional OpenDroneID files, in the
    order in which they are loaded on the vehicle."""
    if battery not in BATTERY_FILES:
        raise ValueError(f"unknown battery {battery!r}, choose from {sorted(BATTERY_FILES)}")
    if env not in ENV_FILES:
        raise ValueError(f"unknown environment {env!r}, choose from {sorted(ENV_FILES)}")
    directory = Path(params_dir) if params_dir else default_params_dir()
    base_path = Path(profile_base) if profile_base else directory / BASE_FILE
    paths = [base_path, directory / BATTERY_FILES[battery], directory / ENV_FILES[env]]
    if opendroneid:
        paths.append(directory / OPENDRONEID_FILE)
    profile = Profile(battery=battery, env=env, opendroneid=opendroneid)
    for path in paths:
        if not path.is_file():
            raise FileNotFoundError(f"profile file not found: {path}")
        profile.files.append(parse_param_file(path))
        profile.paths.append(path)
    for extra in extra_overlays or []:
        profile.extra.append(parse_param_file(extra))
        profile.extra_paths.append(Path(extra))
    return profile
