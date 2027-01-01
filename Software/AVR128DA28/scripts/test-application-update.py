#!/usr/bin/env python3
"""Verify BL0.13 handoff and a local update separately from release publication."""
from pathlib import Path
import binascii
import hashlib
import json
import re
import subprocess
import sys
import zipfile

root = Path(__file__).resolve().parents[1]
hw = sys.argv[1]
assert hw in ("3.4", "3.5")
app = root / f"tmp/avr-release-relocated-hw-{hw.replace('.', '-')}/SignalSlinger"
boot = root / "tmp/avr-bootloader-release/SignalSlingerBootloader"

# The version string alone cannot establish the register handoff. Pin the
# released HEX and check the boot image fingerprint used by the application.
published = "265d1d3bcc5be22c78558f75451290e13c80acfdf74a5d5634c1bc8e2f629e30"
assert hashlib.sha256(boot.with_suffix(".hex").read_bytes()).hexdigest() == published
binary = boot.with_suffix(".bin").read_bytes()
assert len(binary) == 2718 and binascii.crc_hqx(binary, 0xffff) == 0x5ed9
for address, opcode in [(0x490, 0x80f0), (0x4f4, 0x7023), (0x4f6, 0x2ef2)]:
    assert int.from_bytes(binary[address:address + 2], "little") == opcode


def retained_region(target):
    layout = target.with_suffix(".map").read_text()
    section = re.search(r"^\.noinit\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)", layout, re.M)
    start, length = [int(value, 16) for value in section.groups()]
    return start, start + length


# Ensure startup saves all three registers before copying initialized data,
# and the bootloader's static RAM ends below the application's retained data.
start, end = retained_region(app)
assert start >= retained_region(boot)[1] and end - start >= 18 + 4 + 3
listing = app.with_suffix(".lss").read_text()
startup, boundary, _ = listing.partition("<__do_copy_data>:")
assert boundary
stores = re.findall(r"\bsts\s+(0x[0-9A-Fa-f]+), r(\d+)\s+; .*<legacyEntry", startup)
assert [register for _, register in stores] == ["15", "16", "17"]
assert all(start <= 0x800000 + int(address, 16) < end for address, _ in stores)

version = re.search(r'^#define SW_REVISION "([^"]+)"', (root / "SignalSlinger/defs.h").read_text(), re.M)[1]
assert re.fullmatch(r"\d+\.\d+\.\d+[a-z]+", version)
folder = root / f"release-packages/test-updates/SignalSlinger-{version}-HW-{hw}"
package = ["node", "scripts/package-avr-release.mjs", "--hardware", hw]
subprocess.run([*package, "--test-update"], cwd=root, check=True)
# Neither command may admit a test candidate as a normal release.
validate = ["node", "scripts/validate-avr-release-package.mjs", "--package-dir", folder]
for args, reason in [(package, "SW_REVISION"), (validate, "release version")]:
    result = subprocess.run(args, cwd=root, capture_output=True, text=True)
    assert result.returncode and reason in result.stderr
with zipfile.ZipFile(next(folder.glob("*.zip"))) as bundle:
    names = bundle.namelist()
    assert len(names) == 4 and all((folder / name).read_bytes() == bundle.read(name) for name in names)
    info = json.loads(bundle.read(next(n for n in names if n.endswith(".json"))))
    assert info["version"] == version and info["board"] == f"HW-{hw}"
    assert info["serialSlinger"]["bootloaderVersion"] == "BL0.13"
    assert "firstInstall" not in info and "workshopSetup" not in info
    assert [entry["kind"] for entry in info["files"]] == ["update"]
    image = info["update"]["fileName"]
    assert [n for n in names if n.endswith(".hex")] == [image]
    data = bundle.read(image)
    assert data == app.with_suffix(".hex").read_bytes()
    assert hashlib.sha256(data).hexdigest() == info["files"][0]["sha256"].lower()
print(f"PASS BL0.13 handoff and SerialSlinger application-only test ZIP for HW {hw}")
