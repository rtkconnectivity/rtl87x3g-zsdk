#!/usr/bin/env python3
#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

"""Generate a Zephyr application VERSION file from git.

The version comes from the trailing numbers of the nearest tag, so the tag
prefix does not matter:
  v3.7-rtk-01.14.03  -> 01.14.03.<commits since tag>
  watch/v1.14.3.2    -> 1.14.3.2
VERSION_GCID is the first 8 hex digits of HEAD.

VERSION is only rewritten when its content changes, so an unchanged version
does not rebuild app_version.h. Warnings go to stderr, errors exit with 1.
"""

import argparse
import pathlib
import re
import shutil
import subprocess
import sys

from common import BuildError, main_wrapper

# Files that change on commit, checkout, reset or tagging
GIT_DEPENDS = ("logs/HEAD", "packed-refs", "refs/tags")


def warn(msg):
    print(f"[VERSION] warning: {msg}", file=sys.stderr)


def git(source_dir, *args):
    """Return (returncode, stdout, stderr) of a git command, None if git is missing."""
    exe = shutil.which("git")
    if exe is None:
        return None
    result = subprocess.run([exe, *args], cwd=source_dir, stdin=subprocess.DEVNULL,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            errors="replace")
    return result.returncode, result.stdout.strip(), result.stderr.strip()


def parse_tag(describe):
    """Split "git describe --long" output into ([maj, min, patch, tweak], label).

    A three-field tag takes the commit distance as tweak. The label keeps the
    tag's own spelling of the numbers, e.g. v01.14.03.198.
    """
    m = re.fullmatch(r"(.+)-([0-9]+)-g[0-9a-f]+", describe)
    if not m:
        raise BuildError(f"unexpected 'git describe' output: {describe}")
    tag, distance = m.group(1), m.group(2)

    m = re.fullmatch(r"(?:.*[^.0-9])?([0-9]+)\.([0-9]+)\.([0-9]+)\.([0-9]+)", tag)
    if m:
        if int(distance) > 0:
            print(f"[VERSION] {distance} commit(s) after tag {tag}, version is still {tag}")
        return list(m.groups())
    m = re.fullmatch(r"(?:.*[^.0-9])?([0-9]+)\.([0-9]+)\.([0-9]+)", tag)
    if m:
        return [*m.groups(), distance]
    raise BuildError(f"tag '{tag}' does not end with MAJOR.MINOR.PATCH[.TWEAK].\n"
                     "Set -DRTK_VERSION_TAG_MATCH=<glob> to select version tags only.")


def check_fields(fields, strip_zeros):
    # Zephyr copies the numbers into C code as-is, where 08 is an invalid octal literal
    out = []
    for f in fields:
        if strip_zeros:
            f = str(int(f))
        elif re.match(r"0[0-9]*[89]", f):
            raise BuildError(f"'{f}' is an invalid octal literal in C.\n"
                             "Pass -DRTK_VERSION_STRIP_ZEROS=ON to drop leading zeros.")
        out.append(f)
    if int(out[3]) > 255:
        raise BuildError(f"VERSION_TWEAK {out[3]} exceeds the Zephyr limit of 255.\n"
                         "Create a new release tag, or pass "
                         "-DRTK_VERSION_OVERRIDE=MAJOR.MINOR.PATCH.TWEAK.")
    return out


def write_version(path, fields, extra, gcid):
    if not re.fullmatch(r"[a-z0-9]*", extra):
        warn(f"Zephyr only keeps [a-z0-9] of EXTRAVERSION '{extra}'")
    content = (f"VERSION_MAJOR = {fields[0]}\n"
               f"VERSION_MINOR = {fields[1]}\n"
               f"PATCHLEVEL = {fields[2]}\n"
               f"VERSION_TWEAK = {fields[3]}\n"
               f"EXTRAVERSION = {extra}\n"
               f"VERSION_GCID = 0x{gcid}\n")
    if not path.is_file() or path.read_bytes() != content.encode():
        path.write_bytes(content.encode())
    print(f"[VERSION] {'.'.join(fields)}-{extra}, GCID 0x{gcid} -> {path.as_posix()}")


def write_depends(source_dir, depends_file):
    paths = []
    for p in GIT_DEPENDS:
        r = git(source_dir, "rev-parse", "--path-format=absolute", "--git-path", p)
        if r and r[0] == 0 and pathlib.Path(r[1]).exists():
            paths.append(pathlib.Path(r[1]).as_posix())
    depends_file.write_text("".join(f"{p}\n" for p in paths), encoding="utf-8")


def generate(args):
    if args.depends_file:
        args.depends_file.unlink(missing_ok=True)

    head = git(args.source_dir, "rev-parse", "--verify", "HEAD")
    gcid = head[1][:8] if head and head[0] == 0 else None
    if gcid and args.depends_file:
        write_depends(args.source_dir, args.depends_file)

    if args.override:
        m = re.fullmatch(r"([0-9]+)\.([0-9]+)\.([0-9]+)\.([0-9]+)", args.override)
        if not m:
            raise BuildError(f"RTK_VERSION_OVERRIDE '{args.override}' must be MAJOR.MINOR.PATCH.TWEAK")
        fields = check_fields(list(m.groups()), args.strip_zeros)
        write_version(args.version_file, fields, args.extra, gcid or "00000000")
        return

    if not gcid:
        reason = "git not found" if head is None else head[2]
        kept = "keep existing" if args.version_file.is_file() else "no VERSION generated,"
        warn(f"cannot read git info in {args.source_dir} ({reason}), {kept} {args.version_file}")
        return

    describe_args = ["describe", "--long"]
    if args.tag_match:
        describe_args += ["--match", args.tag_match]
    rc, describe, err = git(args.source_dir, *describe_args)
    if rc != 0:
        warn(f"no tag found ({err}), use 0.0.0.0")
        write_version(args.version_file, ["0", "0", "0", "0"], args.extra, gcid)
        return
    fields = check_fields(parse_tag(describe), args.strip_zeros)
    write_version(args.version_file, fields, args.extra, gcid)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source-dir", required=True, type=pathlib.Path,
                        help="directory git runs in, usually the application")
    parser.add_argument("--version-file", required=True, type=pathlib.Path)
    parser.add_argument("--depends-file", type=pathlib.Path,
                        help="write the git files to watch for re-running, one per line")
    parser.add_argument("--tag-match", default="", help="glob for 'git describe --match'")
    parser.add_argument("--extra", default="master", help="EXTRAVERSION")
    parser.add_argument("--override", default="", help="MAJOR.MINOR.PATCH.TWEAK, skips git describe")
    parser.add_argument("--strip-zeros", action="store_true", help="write 01 as 1")
    args = parser.parse_args()
    main_wrapper("VERSION", lambda: generate(args))


if __name__ == "__main__":
    main()
