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
    4. Only text files, except PNG images directly in docs/assets/ (the
       README preview, rendered from the HTML file next to it). Each PNG is
       parsed whole: every chunk CRC, IHDR, the IDAT pixel data, IEND last
       and nothing after it. Only the critical chunks IHDR, PLTE, IDAT and
       IEND are allowed, so no text or metadata chunk can carry an em dash
       or private data past the text scan.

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
import zlib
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


# One file name directly in docs/assets/, matched whole (fullmatch): no
# subdirectory, no "..", no backslash, no trailing newline.
IMAGE_ASSET = re.compile(r"docs/assets/[A-Za-z0-9][A-Za-z0-9._-]*\.png")
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
# Critical chunks only. Every ancillary chunk (tEXt, zTXt, iTXt, eXIf, tIME,
# iCCP, pHYs and the rest) is refused: text and metadata would carry words
# past the text scan, and a rendered preview needs none of them.
PNG_CHUNK_ORDER = re.compile(r"IHDR(?:PLTE)?(?:IDAT)+IEND")
PNG_ALLOWED_CHUNKS = ("IHDR", "PLTE", "IDAT", "IEND")
# colour type: (allowed bit depths, samples per pixel)
PNG_COLOUR_TYPES = {0: ((1, 2, 4, 8, 16), 1), 2: ((8, 16), 3), 3: ((1, 2, 4, 8), 1), 4: ((8, 16), 2), 6: ((8, 16), 4)}
PNG_MAX_PIXEL_BYTES = 64 * 1024 * 1024  # decompressed; refuses a zlib bomb


def is_image_asset_path(name: str) -> bool:
    return IMAGE_ASSET.fullmatch(name) is not None


def png_problem(data: bytes) -> str | None:
    """Why data is not a clean PNG, or None when it is one.

    Clean means: the PNG signature; chunks that each have a length in range,
    a type of four ASCII letters and a matching CRC-32; IHDR first with
    valid fields and no interlacing; PLTE only, and always, in a palette
    image; one run of IDAT whose zlib stream ends exactly at its end and
    holds exactly the rows that IHDR announces, each with a valid filter
    type; IEND last and empty, and not one byte after it. No other chunk is
    allowed, so no text or metadata chunk can hide what the text scan finds.
    """
    if not data.startswith(PNG_SIGNATURE):
        return "no PNG signature"
    chunks: list[tuple[str, bytes]] = []
    pos = len(PNG_SIGNATURE)
    while not chunks or chunks[-1][0] != "IEND":
        if pos == len(data):
            return "no IEND chunk: the file ends early"
        if len(data) - pos < 12:
            return f"truncated chunk at byte {pos}"
        length = int.from_bytes(data[pos:pos + 4], "big")
        raw_type = data[pos + 4:pos + 8]
        if not all(65 <= b <= 90 or 97 <= b <= 122 for b in raw_type):
            return f"chunk type {raw_type!r} at byte {pos} is not four ASCII letters"
        kind = raw_type.decode("ascii")
        if length > 0x7FFFFFFF:
            return f"{kind} chunk at byte {pos}: length {length} out of range"
        end = pos + 8 + length
        if end + 4 > len(data):
            return f"{kind} chunk at byte {pos}: truncated"
        body = data[pos + 8:end]
        if zlib.crc32(raw_type + body) != int.from_bytes(data[end:end + 4], "big"):
            return f"{kind} chunk at byte {pos}: CRC-32 does not match"
        if kind not in PNG_ALLOWED_CHUNKS:
            return f"{kind} chunk at byte {pos}: only IHDR, PLTE, IDAT and IEND are allowed (no text or metadata)"
        chunks.append((kind, body))
        pos = end + 4
    if pos != len(data):
        return f"{len(data) - pos} byte(s) after IEND"

    order = "".join(kind for kind, _ in chunks)
    if not PNG_CHUNK_ORDER.fullmatch(order):
        return "chunks out of order: expected IHDR, PLTE (palette images only), one run of IDAT, IEND"
    if chunks[-1][1]:
        return f"IEND chunk holds {len(chunks[-1][1])} byte(s): it must be empty"
    ihdr = chunks[0][1]
    if len(ihdr) != 13:
        return f"IHDR is {len(ihdr)} bytes, not 13"
    width = int.from_bytes(ihdr[0:4], "big")
    height = int.from_bytes(ihdr[4:8], "big")
    depth, colour, compression, filtering, interlace = ihdr[8:13]
    if not (0 < width <= 0x7FFFFFFF and 0 < height <= 0x7FFFFFFF):
        return f"IHDR size {width}x{height} out of range"
    if colour not in PNG_COLOUR_TYPES or depth not in PNG_COLOUR_TYPES[colour][0]:
        return f"IHDR colour type {colour} with bit depth {depth} is not valid"
    if compression != 0 or filtering != 0:
        return f"IHDR compression {compression} and filter method {filtering}: both must be 0"
    if interlace != 0:
        return "interlaced PNG: only non-interlaced images are accepted"
    palettes = [body for kind, body in chunks if kind == "PLTE"]
    if colour == 3:
        if not palettes:
            return "palette image without a PLTE chunk"
        entries, rest = divmod(len(palettes[0]), 3)
        if rest or not 1 <= entries <= min(256, 1 << depth):
            return f"PLTE of {len(palettes[0])} bytes does not fit bit depth {depth}"
    elif palettes:
        return f"PLTE chunk in a colour type {colour} image: only palette images may have one"

    row_bytes = (width * PNG_COLOUR_TYPES[colour][1] * depth + 7) // 8
    expected = height * (1 + row_bytes)
    if expected > PNG_MAX_PIXEL_BYTES:
        return f"{width}x{height} image: more than {PNG_MAX_PIXEL_BYTES} bytes of pixel data"
    inflater = zlib.decompressobj()
    try:
        pixels = inflater.decompress(b"".join(body for kind, body in chunks if kind == "IDAT"), expected + 1)
    except zlib.error as exc:
        return f"IDAT is not a valid zlib stream ({exc})"
    if len(pixels) > expected or inflater.unconsumed_tail:
        return f"IDAT holds more than the {expected} bytes of pixel data that IHDR announces"
    if not inflater.eof:
        return "IDAT zlib stream is truncated"
    if len(pixels) != expected:
        return f"IDAT holds {len(pixels)} bytes of pixel data, IHDR announces {expected}"
    if inflater.unused_data:
        return f"{len(inflater.unused_data)} byte(s) after the end of the zlib stream in IDAT"
    if max(pixels[::1 + row_bytes]) > 4:
        return "a row has a filter type above 4"
    return None


def is_image_asset(name: str, data: bytes) -> bool:
    """A clean PNG directly in docs/assets/. Nothing else may be binary."""
    return is_image_asset_path(name) and png_problem(data) is None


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
        if is_image_asset_path(name):
            scanned += 1
            problem = png_problem(data)
            if problem:
                findings.append(Finding("invalid PNG", name, problem))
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
    images = [f for f in findings if f.kind == "invalid PNG"]
    private = [f for f in findings if f not in em and f not in images and f not in path_findings]
    print(f"files scanned: {scanned} of {len(names)} listed, commits scanned: {commits}")
    print(f"em dash (U+2014) occurrences: {len(em)}")
    print(f"private data findings: {len(private)}")
    print(f"invalid PNG assets: {len(images)}")
    print(f"forbidden tracked files: {len(path_findings)}")
    print(f"deny list entries in use: {len(deny_list())}")
    print(f"git remotes: {'none' if not remotes else remotes}")
    for finding in findings:
        print("  " + str(finding))
    return 1 if findings else 0


if __name__ == "__main__":
    sys.exit(main())
