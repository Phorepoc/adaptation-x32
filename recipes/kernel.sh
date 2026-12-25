#!/usr/bin/env bash
# Copyright The Phorepoc Authors
# SPDX-License-Identifier: EPL-2.0 OR GPL-2.0-or-later

# recipes/kernel.sh -- build the x86-64 (x32) kernel and the bootable GRUB ISO that carries the ROM
# "phe image rom" made. Runs on Linux inside the toolchain container ("phe image recipe kernel -b <board>" does that).
#
#   1. the kernel include shims: the headers the release's build exports to a relocated path (heap_hybrid.h, hal_int.h)
#      or generates (exec_*.h, by the release's own genexec.pl over execs.txt) -> $BUILD/x86/kinc
#   2. the kernel scripts of the x86-64 adaptation (tools/phorepoc-x86/ekern/make_ekern.sh, SECONDARY=rom): nkernSMP,
#      ekern and the flexible memory model from the Symbian source, our amd64 backend, boot stub, link, GRUB ISO
#
# Paths: PHOREPOC_OS_ROOT / PHOREPOC_ADAPTATIONS (the OS tree, merged), PHOREPOC_SYMBIAN (the source),
# PHOREPOC_BUILD (all output: the ROM from $BUILD/rom, the kernel and ISO in $BUILD/x86/ekern).
# Settings of the kernel build (make_ekern.sh): USB_HOST=1 (the FreeBSD USB host on the PCI xHCI controller, tools/phorepoc-x86/usbhost; needs the ARM USB host's sources in the OS tree; default off), DBG=0|1 (default 1), SCREEN=WxH (default 360x640), SCALE=n (default 1), TRACE=<hex>, KCLEAN=1.
# TIER=kernel|files|network: a headless kernel, without display, input, sound, camera or graphics driver, for the ROM of that
# tier (a release build: DBG=0 unless set): kernel = serial port, clock, power; files = + the local media stack; network = +
# the Ethernet drivers. KHEAP_MIN / KHEAP_MAX (bytes), BUILD_ID (the text the monitor's "ver" shows). KOUT = another output
# directory than $BUILD/x86, KROM = another ROM section than $BUILD/rom/romsect.bin.
set -eu
PDK="${PHOREPOC_PDK:?run it with phe image recipe kernel -b <board>}"
export PHOREPOC_CORE="${PHOREPOC_CORE:-$PDK/../core}"
export PHOREPOC_OS_ROOT="${PHOREPOC_OS_ROOT:-$PHOREPOC_CORE/os}"
export PHOREPOC_SYMBIAN="${PHOREPOC_SYMBIAN:-$PHOREPOC_CORE/symbian}"
export PHOREPOC_BUILD="${PHOREPOC_BUILD:-$PHOREPOC_CORE/build}"
OS_ROOT="$PHOREPOC_OS_ROOT"
[ -z "${PHOREPOC_ADAPTATIONS:-}" ] || OS_ROOT="$(python3 "$PDK/tools/emitter/paths.py")"
SYM10="$PHOREPOC_SYMBIAN/symbian-2010"
KHS="$SYM10/oss.FCL.sf.os.kernelhwsrv"
KOUT="${KOUT:-$PHOREPOC_BUILD/x86}"; [ -z "${TIER:-}" ] || export DBG="${DBG:-0}"
KROM="${KROM:-$PHOREPOC_BUILD/rom/romsect.bin}"

[ -d "$KHS/kernel/eka" ] || { echo "no kernel source at $KHS (phe source fetch)" >&2; exit 1; }
[ -f "$OS_ROOT/tools/phorepoc-x86/ekern/make_ekern.sh" ] || { echo "no x86 kernel scripts in $OS_ROOT/tools/phorepoc-x86" >&2; exit 1; }
[ -f "$KROM" ] || { echo "no ROM at $KROM (phe image rom first)" >&2; exit 1; }
mkdir -p "$KOUT"

echo "[kinc] kernel include shims"
KINC="$KOUT/kinc"
rm -rf "$KINC"; mkdir -p "$KINC/kernel"
echo "#include \"$KHS/kernel/eka/include/heap_hybrid.h\"" > "$KINC/kernel/heap_hybrid.h"
echo "#include \"$KHS/halservices/hal/inc/hal_int.h\"" > "$KINC/kernel/hal_int.h"
# genexec.pl pipes its input through `cpp -I- -I. -lang-c++` (flags of a 2004 GCC): a stand-in maps them to g++
SHIM="$(mktemp -d)"; trap 'rm -rf "$SHIM"' EXIT
printf '#!/bin/sh\nargs=""\nfor a in "$@"; do case "$a" in -I-|-lang-c++) ;; *) args="$args $a";; esac; done\nexec g++ -E -x c++ $args\n' > "$SHIM/cpp"
chmod +x "$SHIM/cpp"
( cd "$KHS/kernel/eka/kernel" && PATH="$SHIM:$PATH" perl genexec.pl -i execs.txt \
    -e "$KINC/kernel/exec_enum.h" -u "$KINC/kernel/exec_user.h" -k "$KINC/kernel/exec_kernel.h" )

export KVIEW="$OS_ROOT" KOUT KHS KINC KROM
export KQEMU="$SYM10/oss.FCL.sf.adapt.Qemu"
export KSG="$SYM10/oss.FCL.sf.os.graphics/graphicsresourceservices"   # the Graphics Resource kernel side (make_ekern.sh)
export KSM="$SYM10/oss.FCL.sf.adapt.NokiaGraphics/graphicscompositionref/surfacemgrcommon"   # the NGA surface manager kernel side
export SECONDARY=rom
# a release image traces panics only (the default also prints every ROM page it maps); the phone screen, pixel-doubled
# 1:1 at first boot (no scrollbars in a normal window); the display then refits the window by the largest integer scale.
# SCREEN=640x360 = landscape: the launcher runs, but Phonebook 2 faults (null pointer) at that layout width, so portrait stays
# PHOREPOC_NATIVE=1 (the board's option, set by its release recipe): the display shows the panel's own 720x1440 1:1, no
# pixel doubling; the S60 compatibility mode is then the window server's scaled screen mode (the board's wsini)
if [ "${PHOREPOC_NATIVE:-0}" = 1 ]; then SCREEN="${SCREEN:-720x1440}"; fi
export TRACE="${TRACE:-0x80000000}" SCREEN="${SCREEN:-360x640}" SCALE="${SCALE:-1}"
bash "$OS_ROOT/tools/phorepoc-x86/ekern/make_ekern.sh" > "$KOUT/kernel.log" 2>&1 \
  && echo "kernel ok: $(ls -l "$KOUT/ekern/phorepoc-ekern.iso" | awk '{print $5, $9}')" \
  || { echo "KERNEL FAILED:"; tail -15 "$KOUT/kernel.log"; exit 1; }
