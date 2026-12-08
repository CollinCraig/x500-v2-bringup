"""Shared fixtures. The unit tests need no vehicle. Tests marked `sitl` need
a local ArduCopter SITL binary and are skipped when there is none."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
for extra in (REPO_ROOT, REPO_ROOT / "tools", REPO_ROOT / "tests"):
    if str(extra) not in sys.path:
        sys.path.insert(0, str(extra))

from preflight_cli.params import load_metadata, parse_param_file, script_params_from_dir  # noqa: E402

PARAMS_DIR = REPO_ROOT / "params"
SCRIPTS_DIR = REPO_ROOT / "scripts"
METADATA_PATH = REPO_ROOT / "data" / "arducopter_4_7_2_param_metadata.json"


def sitl_binary() -> Path | None:
    candidate = os.environ.get("ARDUPILOT_SITL_BIN")
    path = Path(candidate) if candidate else Path.home() / "ardupilot" / "build" / "sitl" / "bin" / "arducopter"
    return path if path.is_file() else None


def pytest_collection_modifyitems(config, items):
    if sitl_binary() is not None:
        return
    skip = pytest.mark.skip(reason="no ArduCopter SITL binary: set ARDUPILOT_SITL_BIN")
    for item in items:
        if "sitl" in item.keywords:
            item.add_marker(skip)


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return REPO_ROOT


@pytest.fixture(scope="session")
def params_dir() -> Path:
    return PARAMS_DIR


@pytest.fixture(scope="session")
def metadata():
    return load_metadata(METADATA_PATH)


@pytest.fixture(scope="session")
def script_params() -> dict[str, float]:
    return script_params_from_dir(SCRIPTS_DIR)


@pytest.fixture(scope="session")
def param_files():
    return {path.name: parse_param_file(path) for path in sorted(PARAMS_DIR.glob("*.param"))}
