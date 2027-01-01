#!/usr/bin/env python3
"""Make a *candidate* DTB for the currently observed RDMA0 scanout.

This host-side preparation does not certify that RDMA0 stays at this base.
The handoff must read RDMA0 again immediately before jumping and reject a
different base, size, format, stride, or disabled channel.
"""
import argparse
import shutil
import subprocess
from pathlib import Path

WIDTH = 800
HEIGHT = 480
STRIDE = WIDTH * 4
SIZE = HEIGHT * STRIDE
HIGH_START = 0x9E400000
HIGH_END = 0xFFFFF000


def run(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout.strip()


def number(value):
    return int(value, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base_dtb", type=Path)
    parser.add_argument("candidate_dtb", type=Path)
    parser.add_argument("--rdma-base", type=number, required=True)
    parser.add_argument("--rdma-ctrl", type=number, required=True)
    parser.add_argument("--rdma-size", type=number, required=True)
    parser.add_argument("--rdma-offset", type=number, required=True)
    args = parser.parse_args()
    base = args.rdma_base
    ctrl = args.rdma_ctrl
    dimensions = args.rdma_size
    offset = args.rdma_offset
    if not (HIGH_START <= base and base + SIZE <= HIGH_END and base % 4096 == 0):
        parser.error("RDMA0 base is not a page-aligned address in the observed high RAM bank")
    if not (ctrl & (1 << 28)) or (ctrl & 31) != 12 or (ctrl & (7 << 12)):
        parser.error("RDMA0 is disabled or is not unswapped 32-bit Telechips RGB888")
    if (dimensions & 0x1FFF, (dimensions >> 16) & 0x1FFF) != (WIDTH, HEIGHT):
        parser.error("RDMA0 dimensions differ from the observed 800x480 panel")
    if (offset & 0xFFFF) != STRIDE:
        parser.error("RDMA0 row stride differs from 3200 bytes")
    if args.base_dtb.resolve() == args.candidate_dtb.resolve():
        parser.error("candidate output must differ from the base DTB")
    memory = run("fdtget", "-t", "x", str(args.base_dtb), "/memory@80000000", "reg")
    if memory != "80000000 4200000":
        parser.error("base DTB must declare only the first 66 MiB RAM bank")
    shutil.copyfile(args.base_dtb, args.candidate_dtb)
    node = f"/chosen/framebuffer@{base:x}"
    run("fdtput", "-c", str(args.candidate_dtb), node)
    for name, values in {
        "compatible": ["simple-framebuffer"],
        "reg": [hex(base), hex(SIZE)],
        "width": [str(WIDTH)],
        "height": [str(HEIGHT)],
        "stride": [str(STRIDE)],
        "format": ["a8r8g8b8"],
    }.items():
        kind = "s" if name in ("compatible", "format") else "x" if name == "reg" else "i"
        run("fdtput", "-t", kind, str(args.candidate_dtb), node, name, *values)
    reg = run("fdtget", "-t", "x", str(args.candidate_dtb), node, "reg")
    if reg != f"{base:x} {SIZE:x}":
        raise RuntimeError(f"candidate DTB reg mismatch: {reg}")
    print(f"candidate={args.candidate_dtb} rdma0=0x{base:08x} bytes=0x{SIZE:x}")
    print("Unverified: RDMA0 must be re-read at the actual handoff.")


if __name__ == "__main__":
    main()
