#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu

repo_dir=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
build_dir=${1:?pass the absolute kernel output directory}
init_bin="$build_dir/ram1-init"
manifest="$build_dir/ram1-initramfs.list"

clang --target=armv7-linux-gnueabi -march=armv7-a -marm \
    -mfloat-abi=soft -Os -ffreestanding -fno-stack-protector \
    -nostdlib -static -fuse-ld=lld -Wl,-e,_start \
    -Wl,--build-id=none -o "$init_bin" \
    "$repo_dir/tools/z6350-ramboot/init.c"

cat > "$manifest" <<EOF
dir /dev 0755 0 0
dir /proc 0555 0 0
dir /sys 0555 0 0
nod /dev/console 0600 0 0 c 5 1
nod /dev/null 0666 0 0 c 1 3
nod /dev/mem 0600 0 0 c 1 1
nod /dev/fb0 0600 0 0 c 29 0
file /init $init_bin 0755 0 0
EOF

"$repo_dir/scripts/config" --file "$build_dir/.config" \
    --set-str INITRAMFS_SOURCE "$manifest"
printf 'init=%s\nmanifest=%s\n' "$init_bin" "$manifest"
