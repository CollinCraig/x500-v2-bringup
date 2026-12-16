#!/usr/bin/env python3
"""Write or check params/MANIFEST.sha256, the SHA-256 list of the canonical
profile files that x500-preflight accepts for a flight sign-off.

    python3 tools/profile_manifest.py           check (exit 1 on a difference)
    python3 tools/profile_manifest.py --write   write it again after a profile change

Hashes are taken over the text with LF line ends.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from preflight_cli.integrity import MANIFEST_NAME, manifest_text  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--params-dir", default=str(REPO_ROOT / "params"))
    parser.add_argument("--write", action="store_true", help="write the manifest instead of checking it")
    args = parser.parse_args(argv)
    params_dir = Path(args.params_dir)
    wanted = manifest_text(params_dir)
    path = params_dir / MANIFEST_NAME
    if args.write:
        path.write_text(wanted, encoding="utf-8", newline="\n")
        print(f"wrote {path.name}: {len(wanted.splitlines())} files")
        return 0
    current = path.read_text(encoding="utf-8") if path.is_file() else ""
    if current.replace("\r\n", "\n") != wanted:
        print(f"{path.name} is out of date: run python3 tools/profile_manifest.py --write")
        return 1
    print(f"{path.name}: {len(wanted.splitlines())} files match")
    return 0


if __name__ == "__main__":
    sys.exit(main())
