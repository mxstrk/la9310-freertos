#!/bin/bash
# SPDX-License-Identifier: BSD-3-Clause
# Reproducible M4 build for the la9310-wifi project, no docker (la9310-wifi docs/M4_MAC_BRINGUP.md S0).
#
#   wifi_mac/build.sh OFF|ON [name]     LA9310_WIFI_MAC off / on; LA9310_HOST_OWNS_MBOX0 is always ON (the masked M4)
#   -> wifi_mac/out/<name>.bin (+ .elf .map), md5 and the la9310shiva word checksum printed
#
# Toolchain: the Ubuntu 24.04 (noble) packages the deployed image 398d7283 was built with (docker image
# la9310-m4-toolchain:13.2 of iqplayer-rfnm-bringup), unpacked without root:
#   gcc-arm-none-eabi 15:13.2.rel1-2, binutils-arm-none-eabi 2.42-1ubuntu1+23, libnewlib-arm-none-eabi +
#   libnewlib-dev 4.4.0.20231231-2 (archive.ubuntu.com pool/universe), `dpkg -x` into $TC, plus the two links the
#   packages' alternatives would make: $TC/lib/arm-none-eabi/lib -> newlib, include -> ../../include/newlib.
# With it, OFF reproduces 398d72839b086105f795caf02c48894d byte for byte. Arm's own 13.2.rel1 tarball does not
# (newlib 4.3 / crt differ: memcpy, memset, atexit, crtbegin; 47 212 bytes differ, every later address shifts).
set -eu
MODE=${1:?OFF|ON}
NAME=${2:-wifi-mac-$(echo "$MODE" | tr A-Z a-z)}
TC=${TC:-$HOME/.local/opt/arm-none-eabi-13.2-noble/usr}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$(dirname "$HERE")"
[ -x "$TC/bin/arm-none-eabi-gcc" ] || { echo "no toolchain at $TC" >&2; exit 1; }
cd "$SRC"
rm -rf CMakeCache.txt CMakeFiles release cmake_install.cmake Makefile
CMAKE_POLICY_VERSION_MINIMUM=3.5 ARMGCC_DIR="$TC" LA9310_HOST_OWNS_MBOX0=ON LA9310_WIFI_MAC="$MODE" \
    ./build_release.sh -boot_mode=pcie > "$HERE/build-$NAME.log" 2>&1 || { tail -30 "$HERE/build-$NAME.log"; exit 1; }
mkdir -p "$HERE/out"
for e in bin elf map; do cp "release/la9310.$e" "$HERE/out/$NAME.$e"; done
rm -rf CMakeCache.txt CMakeFiles release cmake_install.cmake Makefile
"$TC/bin/arm-none-eabi-size" "$HERE/out/$NAME.elf" | tail -1
python3 - "$HERE/out/$NAME.bin" <<'PY'
import hashlib, struct, sys
d = open(sys.argv[1], 'rb').read(); s = 0; i = 0
while i + 3 < len(d):
    s = (s + struct.unpack_from('<I', d, i)[0]) & 0xFFFFFFFF; i += 4
while i < len(d):
    s = (s + d[i]) & 0xFFFFFFFF; i += 1
print("%s size=%d md5=%s driver_csum=%08x" % (sys.argv[1], len(d), hashlib.md5(d).hexdigest(), s))
PY
