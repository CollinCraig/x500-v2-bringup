#!/usr/bin/env python3
"""Validate every params/*.param file against the ArduCopter 4.7.2 parameter
metadata. No vehicle or simulator is needed.

Checks, per file:
  - strict PARAM_NAME,VALUE format (no end-of-line comments, no duplicates)
  - every firmware name exists in the 4.7.2 metadata
  - enumerated values, bitmask bits and documented ranges
  - script parameters (WDG_*, SBG_*) exist in scripts/*.lua

Exit code 0 means zero errors.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

from preflight_cli.params import (  # noqa: E402
    ParamFileError,
    load_metadata,
    parse_param_file,
    script_params_from_dir,
    validate_file,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--params-dir", default=str(REPO_ROOT / "params"))
    parser.add_argument("--scripts-dir", default=str(REPO_ROOT / "scripts"))
    parser.add_argument("--metadata", default=str(REPO_ROOT / "data" / "arducopter_4_7_2_param_metadata.json"))
    args = parser.parse_args(argv)

    metadata = load_metadata(args.metadata)
    script_params = script_params_from_dir(args.scripts_dir)
    print(f"metadata: {metadata.firmware} ({metadata.git_commit[:8]}), {len(metadata.params)} names")
    print(f"script parameters from {Path(args.scripts_dir).name}/: {len(script_params)}")

    total_errors = 0
    total_lines = 0
    files = sorted(Path(args.params_dir).glob("*.param"))
    if not files:
        print("no .param files found")
        return 2
    for path in files:
        try:
            param_file = parse_param_file(path)
        except ParamFileError as exc:
            print(f"FAIL {path.name}: {exc}")
            total_errors += 1
            continue
        issues = validate_file(param_file, metadata, script_params)
        firmware = [e for e in param_file.entries if e.name not in script_params]
        script = [e for e in param_file.entries if e.name in script_params]
        errors = [i for i in issues if i.level == "error"]
        total_errors += len(errors)
        total_lines += len(param_file.entries)
        status = "OK  " if not errors else "FAIL"
        print(
            f"{status} {path.name}: {len(param_file.entries)} lines, "
            f"{len(firmware)} firmware names in metadata, {len(script)} script names, {len(errors)} errors"
        )
        for issue in issues:
            print(f"     {issue}")
    print(f"total: {len(files)} files, {total_lines} lines, {total_errors} errors")
    return 0 if total_errors == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
