# DMH-Z6350BT Linux 7.3 RAM bring-up

This is an experimental first-stage image for the TCC8971-based Pioneer
DMH-Z6350BT. A guarded RAM-only jump on the unit has reached 7.3 PID 1.
The init program's `73` framebuffer pattern was captured on video, and its
separate RAM trace survived the watchdog reset at 14 of 16 sites. Stock
recovered with all four CPUs online. This demonstrates a temporary RAM
boot, not a sustained 7.3 system. The device tree has
the observed first 66 MiB RAM bank, GIC, architected timer, and no storage
or network peripherals. The GIC property preserves distributor-wide state
used by the co-resident processor.

From the repository root, with `clang`, `lld`, `dtc`, and `fdtput` available:

```sh
make O=/absolute/path/to/build ARCH=arm LLVM=1 z6350_ram_defconfig
tools/z6350-ramboot/prepare-initramfs.sh /absolute/path/to/build
make O=/absolute/path/to/build ARCH=arm LLVM=1 olddefconfig
make O=/absolute/path/to/build ARCH=arm LLVM=1 -j8 zImage \
  telechips/tcc8971-pioneer-dmh-z6350bt.dtb
```

The embedded `/init` locates the current guarded trace block in the second
RAM bank by requiring 8 of 16 exact trampoline and pre-kernel markers plus
an unset PID-1 marker. It caches that block for later diagnostics, then tries
to write a flashing `73` square through `/dev/fb0`. The marker writes within
the selected 2 MiB allocation. A matching QEMU
stock-reset handoff has reached PID 1 and verified all 16 retained markers.

The next test image adds a bounded PMU watchdog keepalive. After each
successful complete framebuffer draw, `/init` verifies the inherited
`0x80003939` watchdog and `0x24000000` TCX clock states, then pulses bit
30 of PMU `0x74400008`. A stock-kernel bench test established that one
such pulse extends the measured reset deadline. `/init` records retained
trace milestones at kicks 1, 30 and 60, then stops servicing the watchdog
so stock recovery remains automatic. This is a test gate for sustained
execution; it has not yet been validated on 7.3 hardware. A live run
reached framebuffer and watchdog setup but never returned from its first
`clock_nanosleep_time64` call. This diagnostic image instead polls
`CLOCK_MONOTONIC` with ARM syscall 403 for one measured second before each
kick. If the clock read fails or stops advancing, the existing watchdog
remains armed and stock recovers. The legacy `nanosleep` syscall 162 is
absent in this build because `CONFIG_COMPAT_32BIT_TIME` is disabled.
The diagnostic build also records retained markers after framebuffer
validation, successful watchdog register validation, successful first
clock wait, and immediately before its first watchdog pulse. These
markers distinguish a display, register, timer, or pulse failure after
the stock watchdog returns the unit.

The base DTB has no framebuffer: the stock VIOC RDMA0 scanout base changes
while the UI runs. `prepare-live-dtb.py` accepts a fresh RDMA0 register
snapshot and makes a candidate simple-framebuffer DTB. The handoff must
read RDMA0 again and reject a mismatch immediately before jumping.

`validate-candidate.py BUILD_DIR CANDIDATE_DTB` checks the exact zImage
header, Image/BSS bounds, low-RAM window, DTB shape, initramfs and hashes.
Use `--stage contiguous --require-framebuffer` on the final display
candidate. That mode requires one framebuffer in the observed high-RAM
range with the captured 800×480, 3200-byte stride, A8R8G8B8 layout;
it also checks the GIC and timer addresses and the first-bank guard.
It does not prove destination ownership, a reliable reset, CPU/DMA
shutdown, or a successful RAM boot. The current bench worklog and live
read-only probes are under `headunit/z6350/work/ramboot` outside this fork.
