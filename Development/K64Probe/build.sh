#!/bin/sh
# Run from repo root with clang and the ziglang Python package available.
set -eu
out=${1:-/tmp/botdiag}
mkdir -p "$out"
clang -target arm-none-eabi -mcpu=cortex-m4 -mthumb -Oz -ffreestanding -Wall -Werror \
  -c Development/K64Probe/probe.c -o "$out/k.o"
python -m ziglang ld.lld -Ttext=0x20000000 --entry=start "$out/k.o" -o "$out/k.elf"
