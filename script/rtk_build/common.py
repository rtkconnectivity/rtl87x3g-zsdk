#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

"""Helpers shared by the rtk_build scripts.

The scripts take plain file paths and values on the command line and know
nothing about Kconfig or devicetree; the cmake/ files collect those and call
the scripts.
"""

import hashlib
import pathlib
import platform
import re
import subprocess
import sys

REALTEK_APP_DIR = pathlib.Path(__file__).resolve().parents[2]
GADGETS_DIR = REALTEK_APP_DIR / "tools" / "Gadgets"
ECDSA_KEY = GADGETS_DIR / "ecdsa_key.pem"


class BuildError(Exception):
    pass


def main_wrapper(tag, func):
    """Run func(), print a BuildError as "[tag] error: ..." and exit 1."""
    try:
        func()
    except BuildError as e:
        print(f"[{tag}] error: {e}", file=sys.stderr)
        sys.exit(1)


def prepend_header_path():
    system = platform.system()
    if system == "Windows":
        return GADGETS_DIR / "prepend_header.exe"
    if system == "Darwin":
        return GADGETS_DIR / "prepend_header_mac" / "prepend_header"
    if system != "Linux":
        print(f"warning: unsupported OS {system}, using the Linux prepend_header")
    return GADGETS_DIR / "prepend_header"


def run(cmd, cwd=None, timeout=600):
    """Run a tool and return its output, raise BuildError on failure.

    stdin is closed: prepend_header waits for console input when run
    without arguments from a terminal.
    """
    cmd = [str(c) for c in cmd]
    try:
        result = subprocess.run(cmd, cwd=cwd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, errors="replace",
                                timeout=timeout)
    except OSError as e:
        raise BuildError(f"cannot run {cmd[0]}: {e}") from e
    except subprocess.TimeoutExpired as e:
        raise BuildError(f"{cmd[0]} did not finish within {timeout}s: {' '.join(cmd)}") from e
    if result.returncode != 0:
        raise BuildError(f"command failed ({result.returncode}): {' '.join(cmd)}\n"
                         f"{result.stdout}")
    return result.stdout


def md5_of(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def remove_files(directory):
    """Remove the files directly in directory, keep sub-directories."""
    directory = pathlib.Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    for p in directory.iterdir():
        if p.is_file() or p.is_symlink():
            p.unlink()


VERSION_KEYS = ("VERSION_MAJOR", "VERSION_MINOR", "PATCHLEVEL", "VERSION_TWEAK")


def read_version_label(version_file):
    """Return "v<maj>.<min>.<patch>.<tweak>-<gcid>" from a Zephyr VERSION file.

    The numbers keep their spelling in the file, e.g. v01.14.03.198. Return
    None when the file is missing or incomplete.
    """
    path = pathlib.Path(version_file)
    if not path.is_file():
        return None
    text = path.read_text(encoding="utf-8", errors="replace")
    fields = []
    for key in VERSION_KEYS:
        m = re.search(rf"^{key}\s*=\s*([0-9]+)\s*$", text, re.M)
        if not m:
            return None
        fields.append(m.group(1))
    m = re.search(r"^VERSION_GCID\s*=\s*0x([0-9a-fA-F]+)", text, re.M)
    if not m:
        return None
    return f"v{'.'.join(fields)}-{m.group(1)}"
