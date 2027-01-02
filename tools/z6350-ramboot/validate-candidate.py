#!/usr/bin/env python3
"""Offline bounds and format checks for the Z6350BT Linux 7.3 RAM image."""
import argparse
import hashlib
import subprocess
from pathlib import Path

RAM_START, RAM_END = 0x80000000, 0x84200000
OUTPUT_START, OUTPUT_END = 0x80000000, 0x80B00000
ZIMAGE_START, ZIMAGE_END = 0x82000000, 0x82500000
DTB_START, DTB_END = 0x83000000, 0x83020000
GUARD_START, GUARD_END = 0x83400000, 0x83800000
CONTIGUOUS_BYTES = 2 << 20
CONTIGUOUS_IMAGE_MAX = 1 << 20
CONTIGUOUS_WORKSPACE_MARGIN = 128 << 10
PAGE_BYTES = 4096
FB_START, FB_END = 0x9E400000, 0xFFFFF000
FB_WIDTH, FB_HEIGHT, FB_STRIDE = 800, 480, 3200
FB_BYTES = FB_HEIGHT * FB_STRIDE


def tool(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout.strip()


def need(condition, message):
    if not condition:
        raise SystemExit(message)


def check(build: Path, dtb: Path, stage: str, require_framebuffer: bool = False):
    zimage = build / "arch/arm/boot/zImage"
    image = build / "arch/arm/boot/Image"
    init = build / "ram1-init"
    config = (build / ".config").read_text()
    system_map = (build / "System.map").read_text().splitlines()
    z = zimage.read_bytes()
    fdt = dtb.read_bytes()
    need(int.from_bytes(z[0x24:0x28], "little") == 0x016F2818,
         "ARM zImage magic mismatch")
    need(int.from_bytes(z[0x2C:0x30], "little") == len(z),
         "ARM zImage declared length mismatch")
    if stage == "scatter":
        need(ZIMAGE_START + len(z) + 0x20000 < ZIMAGE_END,
             "zImage and conservative decompressor workspace exceed staging window")
    else:
        need(len(z) <= CONTIGUOUS_IMAGE_MAX,
             "zImage exceeds contiguous loader's 1 MiB file limit")
        need(len(z) + CONTIGUOUS_WORKSPACE_MARGIN <=
             CONTIGUOUS_BYTES - 2 * PAGE_BYTES,
             "zImage workspace reaches the contiguous trampoline page")
        need(len(fdt) <= PAGE_BYTES,
             "DTB exceeds the contiguous loader's last page")
    symbols = {line.split()[2]: int(line.split()[0], 16)
               for line in system_map if len(line.split()) == 3}
    need(symbols["_text"] == 0xC0008000, "unexpected 7.3 virtual kernel base")
    physical_end = RAM_START + (symbols["_end"] - 0xC0000000)
    need(OUTPUT_START <= RAM_START + 0x8000 < physical_end < OUTPUT_END,
         "decompressed Image or BSS exceeds output guard")
    need(len(image.read_bytes()) <= physical_end - (RAM_START + 0x8000),
         "Image file larger than text-to-BSS interval")
    if stage == "scatter":
        need(DTB_START + len(fdt) < DTB_END, "DTB exceeds staging window")
        need(OUTPUT_END < ZIMAGE_START < ZIMAGE_END < DTB_START < DTB_END <
             GUARD_START < GUARD_END < RAM_END, "RAM staging windows overlap")
    need(tool("fdtget", "-t", "x", str(dtb), "/memory@80000000", "reg") ==
         "80000000 4200000", "DTB would expose high RAM to 7.3 allocator")
    need(tool("fdtget", "-t", "x", str(dtb), "/chosen", "#address-cells") == "1"
         and tool("fdtget", "-t", "x", str(dtb), "/chosen", "#size-cells") == "1",
         "/chosen framebuffer address and size cells must match the one-cell root")
    need("ranges" in tool("fdtget", "-p", str(dtb), "/chosen").splitlines()
         and tool("fdtget", "-t", "x", str(dtb), "/chosen", "ranges") == "",
         "/chosen needs an empty ranges property for framebuffer reg translation")
    framebuffers = [child for child in
                    tool("fdtget", "-l", str(dtb), "/chosen").splitlines()
                    if child.startswith("framebuffer@")]
    need(len(framebuffers) <= 1, "candidate has multiple framebuffer nodes")
    if require_framebuffer:
        need(len(framebuffers) == 1, "RAM handoff candidate needs one framebuffer")
    for child in framebuffers:
        node = f"/chosen/{child}"
        need(tool("fdtget", "-t", "s", str(dtb), node, "compatible") ==
             "simple-framebuffer", "unexpected framebuffer compatible")
        cells = tool("fdtget", "-t", "x", str(dtb), node, "reg").split()
        need(len(cells) == 2,
             "framebuffer reg must contain one address and one size cell")
        fb_base, fb_size = (int(cell, 16) for cell in cells)
        need(child == f"framebuffer@{fb_base:x}",
             "framebuffer node name differs from its physical base")
        need(fb_base % PAGE_BYTES == 0 and
             FB_START <= fb_base and fb_base + fb_size <= FB_END and
             fb_size == FB_BYTES,
             "framebuffer is not the observed-sized surface in high RAM")
        for prop, expected in (("width", FB_WIDTH), ("height", FB_HEIGHT),
                               ("stride", FB_STRIDE)):
            need(tool("fdtget", "-t", "i", str(dtb), node, prop) == str(expected),
                 f"framebuffer {prop} differs from the observed panel")
        need(tool("fdtget", "-t", "s", str(dtb), node, "format") ==
             "a8r8g8b8", "framebuffer format is not A8R8G8B8")
    need(tool("fdtget", "-t", "x", str(dtb),
              "/reserved-memory/guard@83400000", "reg") == "83400000 400000"
         and tool("fdtget", "-t", "x", str(dtb),
                  "/reserved-memory/guard@83400000", "no-map") == "",
         "first-bank guard is missing or altered")
    need(tool("fdtget", "-t", "x", str(dtb),
              "/interrupt-controller@77101000", "reg") ==
         "77101000 1000 77102000 1000", "GIC register range changed")
    need(tool("fdtget", "-t", "x", str(dtb), "/timer", "interrupts") ==
         "1 d f08 1 e f08 1 b f08 1 a f08", "architected timer PPIs changed")
    need(tool("fdtget", "-t", "s", str(dtb),
              "/interrupt-controller@77101000",
              "telechips,preserve-gic-distributor") == "",
         "missing shared-GIC preservation property")
    for setting in ("CONFIG_FB_SIMPLE=y", "CONFIG_ARM_GIC=y",
                    "CONFIG_ARM_ARCH_TIMER=y", "CONFIG_DEVTMPFS=y"):
        need(setting in config, f"missing {setting}")
    for setting in ("CONFIG_SMP=y", "CONFIG_HIGHMEM=y", "CONFIG_BLOCK=y",
                    "CONFIG_MMC=y", "CONFIG_USB_SUPPORT=y", "CONFIG_MODULES=y",
                    "CONFIG_DMADEVICES=y", "CONFIG_PSTORE=y", "CONFIG_PM=y"):
        need(setting not in config, f"unexpected {setting}")
    need(str(build / "ram1-initramfs.list") in config,
         "wrong or missing embedded initramfs manifest")
    need(b"/dev/fb0" in (build / "ram1-initramfs.list").read_bytes(),
         "marker has no framebuffer device node")
    need(init.read_bytes()[0:4] == b"\x7fELF", "missing marker ELF")
    tool("dtc", "-I", "dtb", "-O", "dts", "-o", "/dev/null", str(dtb))
    for label, content in (("zImage", z), ("DTB", fdt), ("marker", init.read_bytes())):
        print(f"{label}: {len(content)} bytes sha256={hashlib.sha256(content).hexdigest()}")
    if stage == "scatter":
        print(f"output end: 0x{physical_end:08x}; zImage source: "
              f"0x{ZIMAGE_START:08x}..0x{ZIMAGE_START + len(z):08x}; "
              f"DTB source: 0x{DTB_START:08x}..0x{DTB_START + len(fdt):08x}")
    else:
        print(f"output end: 0x{physical_end:08x}; contiguous staging: "
              f"0x{CONTIGUOUS_BYTES:x} allocator-owned bytes in low RAM; "
              f"DTB in final 0x{PAGE_BYTES:x} bytes; source address chosen live")
    print("PASS: offline artifact and bounds checks. Live ownership and reset remain unproved.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("dtb", type=Path)
    parser.add_argument("--stage", choices=("scatter", "contiguous"),
                        default="scatter")
    parser.add_argument("--require-framebuffer", action="store_true",
                        help="reject the display-free base DTB before a RAM jump")
    args = parser.parse_args()
    check(args.build_dir, args.dtb, args.stage, args.require_framebuffer)
