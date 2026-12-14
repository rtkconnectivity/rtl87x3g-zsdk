#!/usr/bin/env python3
#
# Copyright (c) 2026, Realtek Semiconductor Corporation
#
# SPDX-License-Identifier: LicenseRef-Realtek-5-Clause
#

"""Package a HoneyGUI demo's resources into a userdata image.

The demo resources are copied into a work directory first, so the HoneyGUI
module is never modified except for ui_resource.h: guiLib includes it as
"root_image/ui_resource.h" from the demo source directory, so the regenerated
header is written back there, only when its content changes.

demo: build the image from <honeygui>/example/application/screen_<demo>
  1. copy root_image/root to <work>/root_image/root and drop the files
     listed in honeygui/ui_resource_to_delete.yaml
  2. build root_<addr>.bin with HoneyGUI's mkromfs_for_honeygui.py
  3. add the image header and MP header with prepend_header
  4. rename the MP image to root_<addr>_MP-<md5>.bin in the output directory
  5. write ui_resource.h back to HoneyGUI if it changed
bin:  copy a prebuilt image to the output directory instead

The output directory holds only this one image afterwards.
"""

import argparse
import pathlib
import shutil
import sys

import yaml

from common import BuildError, main_wrapper, md5_of, prepend_header_path, remove_files, run

DATA_DIR = pathlib.Path(__file__).resolve().parent / "honeygui"
MP_INI = DATA_DIR / "mp_userdata1.ini"
DELETE_LIST = DATA_DIR / "ui_resource_to_delete.yaml"


def load_delete_list(demo):
    if not DELETE_LIST.is_file():
        return []
    with DELETE_LIST.open(encoding="utf-8") as f:
        config = yaml.safe_load(f) or {}
    for entry in config.get("ui_resources", []):
        if entry.get("example") == f"screen_{demo}":
            return entry.get("delete", [])
    return []


def build_demo(args):
    if not args.base_addr.lower().startswith("0x"):
        raise BuildError(f"--base-addr must be hex with 0x prefix: {args.base_addr}")

    demo_dir = args.honeygui_dir / "example" / "application" / f"screen_{args.demo}"
    src_root = demo_dir / "root_image" / "root"
    mkromfs = args.honeygui_dir / "tool" / "mkromfs" / "mkromfs_for_honeygui.py"
    tool = prepend_header_path()
    for p in (src_root, mkromfs, tool, MP_INI):
        if not p.exists():
            raise BuildError(f"not found: {p}")

    # 1. Work on a copy, HoneyGUI's resource files stay untouched
    work_image = args.work_dir / "root_image"
    work_root = work_image / "root"
    if args.work_dir.exists():
        shutil.rmtree(args.work_dir)
    shutil.copytree(src_root, work_root)
    # Delete list paths are relative to the demo directory, e.g. root_image/root/video/x.mjpg
    for rel in load_delete_list(args.demo):
        target = args.work_dir / rel
        if target.is_dir():
            shutil.rmtree(target)
        elif target.is_file():
            target.unlink()
        else:
            print(f"[UI Process] warning: {rel} not found in {demo_dir}")

    # 2. mkromfs writes ui_resource.h next to its input dir, i.e. <work>/root_image
    rom_bin = args.work_dir / f"root_{args.base_addr}.bin"
    run([sys.executable, mkromfs, "-i", work_root, "-o", rom_bin, "-b",
         "-a", args.base_addr], cwd=args.work_dir)
    header = work_image / "ui_resource.h"
    if not header.is_file():
        raise BuildError(f"mkromfs did not generate {header}")

    # 3. prepend_header adds the headers in place and writes <name>_MP.bin
    run([tool, "/user_data1", rom_bin, "/ic_type", args.ic_type], cwd=args.work_dir)
    run([tool, "/user_data1", rom_bin, "/mp_ini", MP_INI, "/ic_type", args.ic_type],
        cwd=args.work_dir)
    mp_bin = rom_bin.with_name(f"{rom_bin.stem}_MP.bin")
    if not mp_bin.is_file():
        raise BuildError(f"prepend_header did not generate {mp_bin}")

    # 4. Jenkins picks root*.bin from the output directory by pattern
    remove_files(args.output)
    final_bin = args.output / f"{mp_bin.stem}-{md5_of(mp_bin)}.bin"
    shutil.copyfile(mp_bin, final_bin)

    # 5. guiLib includes the header from the demo directory. mkromfs writes CRLF
    #    on Windows, HoneyGUI keeps it as LF, so compare and write it as LF.
    dst_header = demo_dir / "root_image" / "ui_resource.h"
    content = header.read_bytes().replace(b"\r\n", b"\n")
    if not dst_header.is_file() or dst_header.read_bytes() != content:
        dst_header.write_bytes(content)
        print(f"[UI Process] updated {dst_header}")

    print(f"[UI Process] {final_bin.as_posix()}")


def copy_bin(args):
    if not args.input.is_file():
        raise BuildError(f"{args.input} not found")
    remove_files(args.output)
    shutil.copyfile(args.input, args.output / args.input.name)
    print(f"[UI Copy] {(args.output / args.input.name).as_posix()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("demo", help="build the image from a HoneyGUI demo")
    p.add_argument("--honeygui-dir", required=True, type=pathlib.Path)
    p.add_argument("--demo", required=True, help="e.g. 410_502")
    p.add_argument("--base-addr", required=True, help="hex, e.g. 0x704D1400")
    p.add_argument("--work-dir", required=True, type=pathlib.Path)
    p.add_argument("--output", required=True, type=pathlib.Path)
    p.add_argument("--ic-type", default="8773G")

    p = sub.add_parser("bin", help="copy a prebuilt image")
    p.add_argument("--input", required=True, type=pathlib.Path)
    p.add_argument("--output", required=True, type=pathlib.Path)

    args = parser.parse_args()
    for key in ("honeygui_dir", "work_dir", "output", "input"):
        value = getattr(args, key, None)
        if value is not None:
            setattr(args, key, value.resolve())
    main_wrapper("UI Process", lambda: build_demo(args) if args.command == "demo" else copy_bin(args))


if __name__ == "__main__":
    main()
