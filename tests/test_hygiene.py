"""Guardrails: no em dash, no private data, no simulator artefacts.

The scanner itself is tested first (it must find what it is meant to
find), then it runs over every file that git tracks or would track.
"""

from __future__ import annotations

import subprocess
import zlib

import pytest

import hygiene_check
from hygiene_check import (
    PNG_SIGNATURE, is_image_asset, is_image_asset_path, png_problem, scan_commits, scan_files, scan_paths, scan_text,
    tracked_files,
)

EM_DASH = chr(0x2014)


def kinds(text: str, deny: list[str] | None = None) -> list[str]:
    return [finding.kind for finding in scan_text(text, "sample", deny or [])]


def in_git_repo() -> bool:
    try:
        hygiene_check.git("rev-parse", "--is-inside-work-tree")
        return True
    except (subprocess.CalledProcessError, FileNotFoundError):
        return False


needs_git = pytest.mark.skipif(not in_git_repo(), reason="not a git work tree")


# -- the scanner finds what it must find -------------------------------------


def test_scanner_finds_an_em_dash():
    findings = scan_text("line one\nwait" + EM_DASH + "what\n", "doc.md", [])
    assert [f.kind for f in findings] == ["em dash (U+2014)"]
    assert findings[0].where == "doc.md:2"


def test_scanner_accepts_ascii_hyphens_and_en_dash_free_text():
    assert kinds("GUIDED -> LOITER, 3-5 and 4-6, 0.3 -- 1 m, e-mail") == []


# The samples are joined at run time so that this file passes its own scan.
AT = "@"
PRIVATE_SAMPLES = [
    ("contact: extra" + AT + "collincraig.dev", "e-mail address"),
    ("contact: pilot.name" + AT + "mailbox.test", "e-mail address"),
    ("call 555-867" + "-5309 now", "phone number"),
    ("call (555) 867" + "-5309 now", "phone number"),
    ("call +1 555 867" + " 5309", "phone number"),
    ("log in /home/" + "someone/ardupilot/build", "home directory path"),
    ("C:" + chr(92) + "Users" + chr(92) + "Someone" + chr(92) + "Documents", "home directory path"),
    ("/Users/" + "someone/src", "home directory path"),
    ("ship to 1234 Maple" + " Street", "street address"),
    ("lives at 77 N Oak Ridge" + " Rd.", "street address"),
    ("FTN: A" + "1234567", "FAA tracking number (FTN)"),
    ("registered as FA3ABC" + "12XY", "FAA registration number"),
]


@pytest.mark.parametrize("text, kind", PRIVATE_SAMPLES)
def test_scanner_finds_private_data(text, kind):
    assert kind in kinds(text)


@pytest.mark.parametrize(
    "text",
    [
        "contact: work@collincraig.dev",
        "bench-signoff-20261207T183005Z-zeee-outdoor.md",
        "BATT_VOLT_MULT,18.182",
        "home -35.363261,149.165230,584,353",
        "git fb773567896014da007bca58358704d4a0d8516f",
        "tcp:127.0.0.1:5762",
        "set ARDUPILOT_SITL_BIN to ~/ardupilot/build/sitl/bin/arducopter",
        "UAS ID: <YOUR_UAS_SERIAL>, operator: <YOUR_OPERATOR_ID>",
        "the path /home/<user>/ardupilot is an example",
        "5 A Slo-Blo fuse F1, 7.5 A MINI blade fuse, 16 AWG",
        "J5 shunts 3-5 and 4-6, SKU 21514, D24V50F5, SMBJ18A",
        "range 1000 to 2000 us, 1165 1295 1425 1555 1685 1815",
    ],
)
def test_scanner_has_no_false_alarm_on_repo_style_text(text):
    assert kinds(text) == []


def test_scanner_deny_list_is_case_insensitive():
    assert kinds("built by Jane Example in Springfield", ["jane example", "SPRINGFIELD".lower()]) == [
        "deny list word", "deny list word",
    ]
    assert kinds("built by a pilot", ["jane example"]) == []


@pytest.mark.parametrize(
    "name",
    ["eeprom.bin", "sim/eeprom.bin", "logs/00000001.BIN", "terrain/S36E149.DAT", "signoffs/bench-signoff-x.md",
     ".venv/bin/python", "mav.tlog", "mav.tlog.raw", "flight.BIN", "preflight_cli/__pycache__/cli.cpython-310.pyc"],
)
def test_scanner_flags_forbidden_paths(name):
    assert scan_paths([name])


@pytest.mark.parametrize(
    "name",
    ["params/x500_v2_base.param", "docs/01-smoke-stopper-and-power-bringup.md", "verification/sitl_watchdog.txt",
     "verification/sample_signoff/sitl-pass-example.md", "tests/sitl/sitl_bench_overrides.param", "scripts/README.md"],
)
def test_scanner_allows_repo_paths(name):
    assert scan_paths([name]) == []


# -- PNG assets: parsed whole, critical chunks only ----------------------------


def png_chunk(kind: bytes, body: bytes, crc: int | None = None) -> bytes:
    crc = zlib.crc32(kind + body) if crc is None else crc
    return len(body).to_bytes(4, "big") + kind + body + crc.to_bytes(4, "big")


def make_png(width=3, height=2, colour=2, depth=8, interlace=0, before_idat=b"", pixels=None, idat=None,
             after_idat=b"", iend=None) -> bytes:
    """A small PNG built chunk by chunk, clean unless an argument breaks it."""
    samples = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}.get(colour, 1)
    row = (width * samples * depth + 7) // 8
    if pixels is None:
        pixels = b"".join(bytes([n % 5]) + bytes((n * 37 + i) % 256 for i in range(row)) for n in range(height))
    if idat is None:
        idat = png_chunk(b"IDAT", zlib.compress(pixels))
    ihdr = width.to_bytes(4, "big") + height.to_bytes(4, "big") + bytes([depth, colour, 0, 0, interlace])
    return (PNG_SIGNATURE + png_chunk(b"IHDR", ihdr) + before_idat + idat + after_idat
            + (png_chunk(b"IEND", b"") if iend is None else iend))


CLEAN_PNG = make_png()
PALETTE = png_chunk(b"PLTE", bytes(range(12)))  # 4 entries
# Joined at run time so that this file passes its own scan.
SMUGGLED_TEXT = b"Author\0pilot.name" + AT.encode() + b"mailbox.test " + EM_DASH.encode()


def test_a_clean_png_passes():
    assert png_problem(CLEAN_PNG) is None
    assert is_image_asset("docs/assets/x500-v2-bringup-preview.png", CLEAN_PNG)
    assert png_problem(make_png(colour=3, depth=2, before_idat=PALETTE)) is None
    assert png_problem(make_png(width=5, colour=0, depth=1)) is None
    assert png_problem(make_png(colour=6, depth=16)) is None
    split = zlib.compress(b"".join(b"\0" + bytes(9) for _ in range(2)))
    two_idat = png_chunk(b"IDAT", split[:5]) + png_chunk(b"IDAT", split[5:])
    assert png_problem(make_png(idat=two_idat)) is None


def test_the_committed_preview_is_a_clean_png(repo_root):
    name = "docs/assets/x500-v2-bringup-preview.png"
    data = (repo_root / name).read_bytes()
    assert png_problem(data) is None
    assert data[16:24] == (2800).to_bytes(4, "big") + (1440).to_bytes(4, "big")


@pytest.mark.parametrize(
    "data, problem",
    [
        (b"", "no PNG signature"),
        (b"text\0with a NUL", "no PNG signature"),
        (PNG_SIGNATURE, "the file ends early"),
        (PNG_SIGNATURE + b"\0\0\0\rIHDR", "truncated chunk"),  # the sample that the old check accepted
        (CLEAN_PNG[:-1], "truncated chunk"),
        (CLEAN_PNG[:-12], "the file ends early"),  # IEND cut off
        (CLEAN_PNG[:50], "IDAT chunk at byte 33: truncated"),
        (CLEAN_PNG[:33], "the file ends early"),  # IHDR only
    ],
)
def test_a_truncated_png_fails(data, problem):
    assert problem in png_problem(data)
    assert not is_image_asset("docs/assets/preview.png", data)


def chunk_starts(data: bytes) -> dict[bytes, int]:
    starts, pos = {}, len(PNG_SIGNATURE)
    while pos < len(data):
        starts.setdefault(data[pos + 4:pos + 8], pos)
        pos += 12 + int.from_bytes(data[pos:pos + 4], "big")
    return starts


@pytest.mark.parametrize("kind", [b"IHDR", b"IDAT", b"IEND"])
def test_a_bad_crc_fails(kind):
    start = chunk_starts(CLEAN_PNG)[kind]
    crc_at = start + 8 + int.from_bytes(CLEAN_PNG[start:start + 4], "big")
    broken = CLEAN_PNG[:crc_at] + bytes([CLEAN_PNG[crc_at] ^ 0x01]) + CLEAN_PNG[crc_at + 1:]
    assert "CRC-32 does not match" in png_problem(broken)


def test_a_flipped_data_byte_fails_the_crc():
    at = CLEAN_PNG.index(b"IHDR") + 4  # first byte of the width
    broken = CLEAN_PNG[:at] + bytes([CLEAN_PNG[at] ^ 0x80]) + CLEAN_PNG[at + 1:]
    assert "IHDR chunk at byte 8: CRC-32 does not match" == png_problem(broken)


@pytest.mark.parametrize(
    "tail",
    [b"\0", b"\n", b"contact: pilot.name" + AT.encode() + b"mailbox.test", CLEAN_PNG],
)
def test_bytes_after_iend_fail(tail):
    assert png_problem(CLEAN_PNG + tail) == f"{len(tail)} byte(s) after IEND"


@pytest.mark.parametrize("kind", [b"tEXt", b"zTXt", b"iTXt", b"eXIf", b"tIME", b"iCCP", b"pHYs", b"sRGB", b"prVt"])
@pytest.mark.parametrize("where", ["before_idat", "after_idat"])
def test_smuggled_text_and_metadata_chunks_fail(kind, where):
    body = zlib.compress(SMUGGLED_TEXT) if kind in (b"zTXt", b"iCCP") else SMUGGLED_TEXT
    data = make_png(**{where: png_chunk(kind, body)})
    assert f"{kind.decode()} chunk at byte" in png_problem(data)
    assert "only IHDR, PLTE, IDAT and IEND are allowed" in png_problem(data)


@pytest.mark.parametrize(
    "data, problem",
    [
        (PNG_SIGNATURE + png_chunk(b"IEND", b""), "chunks out of order"),  # no IHDR, no IDAT
        (make_png(idat=b""), "chunks out of order"),  # no IDAT
        (make_png(after_idat=png_chunk(b"IHDR", bytes(13))), "chunks out of order"),
        (make_png(colour=3, depth=2, after_idat=PALETTE), "chunks out of order"),  # PLTE after IDAT
        (make_png(colour=3, depth=2, before_idat=PALETTE + PALETTE), "chunks out of order"),
        (make_png(iend=png_chunk(b"IEND", b"x")), "IEND chunk holds 1 byte(s)"),
        (make_png(colour=3, depth=2), "palette image without a PLTE chunk"),
        (make_png(before_idat=PALETTE), "PLTE chunk in a colour type 2 image"),
        (make_png(colour=3, depth=1, before_idat=PALETTE), "does not fit bit depth 1"),
        (make_png(colour=2, depth=4), "colour type 2 with bit depth 4 is not valid"),
        (make_png(colour=5), "colour type 5"),
        (make_png(width=0, pixels=b"\0\0"), "out of range"),
        (make_png(interlace=1), "interlaced PNG"),
        (make_png(width=100_000, height=100_000, pixels=b""), "more than"),
        (make_png(idat=png_chunk(b"IDAT", b"not zlib")), "not a valid zlib stream"),
        (make_png(idat=png_chunk(b"IDAT", zlib.compress(bytes(20))[:-4])), "zlib stream is truncated"),
        (make_png(pixels=bytes(19)), "IDAT holds 19 bytes of pixel data, IHDR announces 20"),
        (make_png(pixels=bytes(21)), "more than the 20 bytes"),
        (make_png(idat=png_chunk(b"IDAT", zlib.compress(bytes(20)) + SMUGGLED_TEXT)), "after the end of the zlib stream"),
        (make_png(pixels=b"\x05" + bytes(19)), "filter type above 4"),
        (PNG_SIGNATURE + png_chunk(b"IH1R", bytes(13)), "is not four ASCII letters"),
        (PNG_SIGNATURE + b"\x80\0\0\0IHDR" + bytes(20), "out of range"),
    ],
)
def test_a_malformed_png_fails(data, problem):
    assert problem in (png_problem(data) or "")


@pytest.mark.parametrize(
    "name",
    ["params/preview.png", "docs/assets/sub/preview.png", "docs/assets/../preview.png", "docs/assets/eeprom.bin",
     "docs/assets/preview.png\n", "docs/assets/preview.png.txt", "docs/assets/.png", "docs/assets/..png",
     "x/docs/assets/preview.png", "docs\\assets\\preview.png", "docs/assets/preview.PNG", "docs/assets/pre view.png"],
)
def test_png_allowlist_is_one_file_directly_in_docs_assets(name):
    assert not is_image_asset_path(name)
    assert not is_image_asset(name, CLEAN_PNG)


def test_scan_files_reports_a_smuggled_png_and_passes_a_clean_one(tmp_path, monkeypatch):
    monkeypatch.setattr(hygiene_check, "REPO_ROOT", tmp_path)
    (tmp_path / "docs" / "assets").mkdir(parents=True)
    (tmp_path / "docs/assets/clean.png").write_bytes(CLEAN_PNG)
    (tmp_path / "docs/assets/text.png").write_bytes(make_png(before_idat=png_chunk(b"tEXt", SMUGGLED_TEXT)))
    (tmp_path / "docs/assets/tail.png").write_bytes(CLEAN_PNG + SMUGGLED_TEXT)
    (tmp_path / "docs/assets/fake.png").write_bytes(b"plain text, not an image\n")
    (tmp_path / "docs/assets/nested").mkdir()
    (tmp_path / "docs/assets/nested/clean.png").write_bytes(CLEAN_PNG)
    names = ["docs/assets/clean.png", "docs/assets/text.png", "docs/assets/tail.png", "docs/assets/fake.png",
             "docs/assets/nested/clean.png"]
    findings, scanned = scan_files(names)
    assert scanned == 4
    assert [(f.kind, f.where) for f in findings] == [
        ("invalid PNG", "docs/assets/text.png"),
        ("invalid PNG", "docs/assets/tail.png"),
        ("invalid PNG", "docs/assets/fake.png"),
        ("binary file", "docs/assets/nested/clean.png"),
    ]


# -- the repository is clean --------------------------------------------------


@needs_git
def test_repo_files_have_no_em_dash_and_no_private_data():
    names = tracked_files(include_untracked=True)
    assert len(names) >= 40
    findings, scanned = scan_files(names)
    assert scanned == len(names)
    assert [str(f) for f in findings] == []


@needs_git
def test_repo_tracks_no_simulator_or_signoff_artefacts():
    assert scan_paths(tracked_files(include_untracked=True)) == []


@needs_git
def test_commit_messages_are_clean():
    findings, _ = scan_commits()
    assert [str(f) for f in findings] == []


def test_scanner_rejects_an_address_with_the_public_address_as_a_suffix():
    assert kinds("extra.work" + AT + "collincraig.dev") == ["e-mail address"]


@needs_git
def test_gitignore_covers_local_artefacts(repo_root):
    for name in ("eeprom.bin", "logs/x.BIN", "terrain/x.DAT", "signoffs/report.md", ".venv/pyvenv.cfg", "mav.tlog"):
        result = subprocess.run(["git", "check-ignore", "-q", name], cwd=repo_root)
        assert result.returncode == 0, f"{name} is not ignored"


def test_license_is_mit_without_a_personal_name(repo_root):
    text = (repo_root / "LICENSE").read_text(encoding="utf-8")
    assert text.startswith("MIT License")
    assert "x500-v2-bringup contributors" in text


def test_every_text_file_is_ascii_or_plain_utf8(repo_root):
    """No smart quotes or other typographic characters that hide in a diff."""
    if not in_git_repo():
        pytest.skip("not a git work tree")
    odd = {}
    for name in tracked_files(include_untracked=True):
        data = (repo_root / name).read_bytes()
        if is_image_asset(name, data):
            continue
        text = data.decode("utf-8")
        chars = sorted({ch for ch in text if ord(ch) > 126})
        if chars:
            odd[name] = [hex(ord(ch)) for ch in chars]
    assert odd == {}
