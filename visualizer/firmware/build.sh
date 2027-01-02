#!/bin/sh
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
out=${1:-"$here/../.build"}
mkdir -p "$out"
clang -target arm-none-eabi -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -Oz -ffreestanding -fno-math-errno -Wall -Wextra -Werror \
    -c "$here/bench.c" -o "$out/bench.o"
"${BENCH_PYTHON:-python3}" -m ziglang ld.lld -T "$here/ram.ld" "$out/bench.o" -o "$out/bench.elf"
