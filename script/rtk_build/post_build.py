#!/usr/bin/env python3
#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

"""Package a Zephyr build into MP images.

check:   verify at configure time that the host can run the packaging tools
package: run after linking

  1. clean <out-dir>: all of it with --clean-all, otherwise only its files
  2. copy zephyr.bin to <name>.bin and sign it with prepend_header /ecdsa,
     using --ecdsa-key or the SDK default key tools/Gadgets/ecdsa_key.pem
  3. add the MP header from <mp-ini>, giving <name>_MP.bin
  4. rename <name>_MP.bin to <name>_MP-<version>-<md5>.bin, the version
     label comes from --version-file if it is complete
  5. copy lst, map, trace, elf, .config and dts next to it
"""

import argparse
import base64
import pathlib
import re
import shutil

from common import (BuildError, ECDSA_KEY, main_wrapper, md5_of, prepend_header_path,
                    read_version_label, remove_files, run)

# Zephyr outputs copied next to the image, <build-dir>/<source> -> <name>.<suffix>
EXTRA_OUTPUTS = (
    ("zephyr.lst", "lst"),
    ("zephyr.map", "map"),
    ("realtek_log.trace", "trace"),
    ("zephyr.elf", "elf"),
    (".config", "config"),
    ("zephyr.dts", "dts"),
)


# DER encoding of the prime256v1 curve OID 1.2.840.10045.3.1.7, present in both
# "EC PRIVATE KEY" and PKCS#8 "PRIVATE KEY" files of a P-256 key
P256_OID = bytes.fromhex("06082a8648ce3d030107")


def check_key(key):
    """Catch a wrong CONFIG_RTK_POST_BUILD_ECDSA_KEY before linking."""
    hint = "check CONFIG_RTK_POST_BUILD_ECDSA_KEY"
    if not key.is_file():
        raise BuildError(f"ECDSA key {key} not found, {hint}")
    text = key.read_text(encoding="ascii", errors="replace")
    m = re.search(r"-----BEGIN ((?:EC )?PRIVATE KEY)-----(.+?)-----END \1-----", text, re.S)
    if not m:
        raise BuildError(f"{key} is not a PEM private key, {hint}")
    try:
        der = base64.b64decode("".join(m.group(2).split()), validate=True)
    except ValueError as e:
        raise BuildError(f"{key} is not a valid PEM file ({e}), {hint}") from e
    if P256_OID not in der:
        raise BuildError(f"{key} is not a P-256 (prime256v1) key, {hint}")


def check(args):
    tool = prepend_header_path()
    try:
        run([tool], timeout=30)
    except BuildError as e:
        raise BuildError(f"{tool} cannot run on this host: {e}\n"
                         "Set CONFIG_RTK_POST_BUILD=n to build without packaging.") from e
    check_key(args.ecdsa_key)


def package(args):
    build_dir = args.build_dir
    out_dir = args.out_dir
    name = args.name
    tool = prepend_header_path()

    zephyr_bin = build_dir / "zephyr.bin"
    if not zephyr_bin.is_file():
        raise BuildError(f"{zephyr_bin} not found")

    if args.clean_all and out_dir.exists():
        shutil.rmtree(out_dir)
    remove_files(out_dir)

    plain_bin = out_dir / f"{name}.bin"
    mp_bin = out_dir / f"{name}_MP.bin"
    shutil.copyfile(zephyr_bin, plain_bin)
    run([tool, "/app_code", plain_bin, "/ecdsa", args.ecdsa_key], cwd=out_dir)
    run([tool, "/app_code", plain_bin, "/mp_ini", args.mp_ini], cwd=out_dir)
    if not mp_bin.is_file():
        raise BuildError(f"prepend_header did not generate {mp_bin}")

    label = read_version_label(args.version_file) if args.version_file else None
    if args.version_file and label is None:
        print(f"[POST BUILD] warning: no complete version in {args.version_file}, "
              "bin name has no version")
    parts = [mp_bin.stem] + ([label] if label else []) + [md5_of(mp_bin)]
    final_bin = mp_bin.with_name("-".join(parts) + ".bin")
    mp_bin.replace(final_bin)

    for src, suffix in EXTRA_OUTPUTS:
        path = build_dir / src
        if not path.is_file():
            raise BuildError(f"{path} not found")
        shutil.copyfile(path, out_dir / f"{name}.{suffix}")

    print(f"[POST BUILD] {final_bin.as_posix()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("check", help="check that the packaging tools and key can be used")
    p.add_argument("--ecdsa-key", type=pathlib.Path, default=ECDSA_KEY)

    p = sub.add_parser("package", help="package a linked build")
    p.add_argument("--ecdsa-key", type=pathlib.Path, default=ECDSA_KEY,
                   help="PEM private key to sign the image, default the SDK key")
    p.add_argument("--build-dir", required=True, type=pathlib.Path,
                   help="Zephyr build output directory, <build>/zephyr")
    p.add_argument("--out-dir", required=True, type=pathlib.Path)
    p.add_argument("--name", required=True, help="image base name, e.g. app or app_bank0")
    p.add_argument("--mp-ini", required=True, type=pathlib.Path)
    p.add_argument("--version-file", type=pathlib.Path)
    p.add_argument("--clean-all", action="store_true",
                   help="remove the whole output directory instead of only its files")

    args = parser.parse_args()
    for key in ("build_dir", "out_dir", "mp_ini", "version_file", "ecdsa_key"):
        value = getattr(args, key, None)
        if value is not None:
            setattr(args, key, value.resolve())
    main_wrapper("POST BUILD", lambda: check(args) if args.command == "check" else package(args))


if __name__ == "__main__":
    main()
