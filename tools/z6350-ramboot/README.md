# DMH-Z6350BT Linux 7.3 RAM bring-up

This is an experimental first-stage image for the TCC8971-based Pioneer
DMH-Z6350BT. It has **not** been booted on the unit. The device tree has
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

The embedded `/init` only writes a flashing `73` square through `/dev/fb0`.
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
