#!/usr/bin/env python3
"""Repository hygiene audit: forbidden characters, private data and stray
simulator artefacts.

    python3 tools/hygiene_check.py

Checks every file that git tracks (or, with --all, every file that git does
not ignore) and every commit message:

    1. U+2014 (em dash) must not appear anywhere.
    2. No private data: e-mail addresses, phone numbers, home directory
       paths, street addresses, FAA tracking or registration numbers.
    3. No simulator or flight artefacts: eeprom.bin, logs/, terrain/,
       signoffs/, .venv/, telemetry logs.
    4. Only text files, except PNG images in docs/assets/ (the README
       preview, rendered from the HTML file next to it).

A local deny list can be added without storing it in the repository:

    X500_PRIVATE_DENYLIST="first name,last name,street,town" python3 tools/hygiene_check.py

Exit code 0 means clean.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent

# Written as an escape so that this file passes its own check.
EM_DASH = chr(0x2014)

PUBLIC_EMAIL = "work@collincraig.dev"

PRIVACY_PATTERNS: dict[str, re.Pattern[str]] = {
    "e-mail address": re.compile(r"[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)+"),
    "phone number": re.compile(r"(?<![\w.+-])(?:\+?1[ .-])?(?:\(\d{3}\)[ .-]?|\d{3}[ .-])\d{3}[ .-]\d{4}(?![\w-])"),
    "home directory path": re.compile(r"(?:/home/|/Users/|[A-Za-z]:\\+Users\\+)(?!<)[A-Za-z0-9._-]+", re.IGNORECASE),
    "street address": re.compile(
        r"\b\d{1,5}\s+(?:[NSEW]\.?\s+)?[A-Z][a-z]+(?:\s+[A-Z][a-z]+)?\s+"
        r"(?:Street|St|Avenue|Ave|Road|Rd|Drive|Dr|Boulevard|Blvd|Lane|Ln|Court|Ct|Way|Circle|Cir)\b\.?"
    ),
    "FAA tracking number (FTN)": re.compile(r"\b[ACRX]\d{7}\b"),
    "FAA registration number": re.compile(r"\bFA[A-Z0-9]{8}\b"),
}

FORBIDDEN_PATH_PATTERNS = (
    re.compile(r"(^|/)eeprom\.bin$"),
    re.compile(r"(^|/)logs/"),
    re.compile(r"(^|/)terrain/"),
    re.compile(r"(^|/)signoffs/"),
    re.compile(r"(^|/)\.venv/"),
    re.compile(r"(^|/)__pycache__/"),
    re.compile(r"\.tlog(\.raw)?$"),
    re.compile(r"\.(BIN|bin)$"),
    re.compile(r"(^|/)mav\.parm$"),
)


IMAGE_ASSET = re.compile(r"^docs/assets/[A-Za-z0-9._-]+\.png$")
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def is_image_asset(name: str, data: bytes) -> bool:
    """A PNG in docs/assets/ that really is a PNG. Nothing else may be binary."""
    return bool(IMAGE_ASSET.match(name)) and data.startswith(PNG_SIGNATURE)


@dataclass(frozen=True)
class Finding:
    kind: str
    where: str
    text: str

    def __str__(self) -> str:
        return f"{self.kind}: {self.where}: {self.text}"


def git(*args: str) -> str:
    return subprocess.run(
        ["git", *args], cwd=REPO_ROOT, check=True, capture_output=True, text=True, encoding="utf-8"
    ).stdout


def tracked_files(include_untracked: bool = False) -> list[str]:
    args = ["ls-files", "-z"]
    if include_untracked:
        args += ["--cached", "--others", "--exclude-standard"]
    names = [name for name in git(*args).split("\0") if name]
    return sorted(set(names))


def deny_list() -> list[str]:
    raw = os.environ.get("X500_PRIVATE_DENYLIST", "")
    return [item.strip().lower() for item in raw.split(",") if item.strip()]


def scan_text(text: str, where: str, deny: list[str] | None = None) -> list[Finding]:
    """Scan one text. Returns em dash, privacy and deny list findings."""
    findings: list[Finding] = []
    deny = deny_list() if deny is None else deny
    for lineno, line in enumerate(text.splitlines(), start=1):
        place = f"{where}:{lineno}"
        if EM_DASH in line:
            findings.append(Finding("em dash (U+2014)", place, line.strip()[:120]))
        for kind, pattern in PRIVACY_PATTERNS.items():
            for match in pattern.finditer(line):
                found = match.group(0)
                if kind == "e-mail address" and found.lower() == PUBLIC_EMAIL:
                    continue
                findings.append(Finding(kind, place, found))
        lowered = line.lower()
        for word in deny:
            if word in lowered:
                findings.append(Finding("deny list word", place, word))
    return findings


def scan_paths(names: list[str]) -> list[Finding]:
    findings: list[Finding] = []
    for name in names:
        for pattern in FORBIDDEN_PATH_PATTERNS:
            if pattern.search(name):
                findings.append(Finding("forbidden tracked file", name, pattern.pattern))
                break
    return findings


def scan_files(names: list[str]) -> tuple[list[Finding], int]:
    findings: list[Finding] = []
    scanned = 0
    for name in names:
        path = REPO_ROOT / name
        if not path.is_file():
            continue
        data = path.read_bytes()
        if is_image_asset(name, data):
            scanned += 1
            continue
        if b"\0" in data:
            findings.append(Finding("binary file", name, "NUL byte found: only text files belong in this repository"))
            continue
        try:
            text = data.decode("utf-8")
        except UnicodeDecodeError:
            findings.append(Finding("encoding", name, "not valid UTF-8"))
            continue
        scanned += 1
        findings.extend(scan_text(text, name))
    return findings, scanned


def scan_commits() -> tuple[list[Finding], int]:
    try:
        log = git("log", "--format=%H%x1f%an%x1f%ae%x1f%B%x1e")
    except subprocess.CalledProcessError:
        return [], 0  # no commit yet
    findings: list[Finding] = []
    count = 0
    for record in log.split("\x1e"):
        if not record.strip():
            continue
        commit, author, email, body = record.strip().split("\x1f", 3)
        count += 1
        findings.extend(scan_text(f"{author}\n{email}\n{body}", f"commit {commit[:10]}"))
    return findings, count


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--all", action="store_true", help="also scan untracked files that git does not ignore")
    args = parser.parse_args(argv)

    names = tracked_files(include_untracked=args.all)
    path_findings = scan_paths(names)
    file_findings, scanned = scan_files(names)
    commit_findings, commits = scan_commits()
    remotes = git("remote", "-v").strip()

    findings = path_findings + file_findings + commit_findings
    em = [f for f in findings if f.kind.startswith("em dash")]
    private = [f for f in findings if f not in em and f not in path_findings]
    print(f"files scanned: {scanned} of {len(names)} listed, commits scanned: {commits}")
    print(f"em dash (U+2014) occurrences: {len(em)}")
    print(f"private data findings: {len(private)}")
    print(f"forbidden tracked files: {len(path_findings)}")
    print(f"deny list entries in use: {len(deny_list())}")
    print(f"git remotes: {'none' if not remotes else remotes}")
    for finding in findings:
        print("  " + str(finding))
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
