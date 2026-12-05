#!/usr/bin/env bash
# Flashes the firmware through the J-Link GDB server that runs on the host.
# Usage: scripts/flash-jlink.sh [elf] [host:port]
set -euo pipefail

elf="${1:-build/NUCLEO-WB55RG/targets/cli/Debug/inverted_pendulum_bot.cli.main}"
server="${2:-${JLINK_GDB_SERVER:-host.docker.internal:2334}}"
gdb="$(command -v arm-none-eabi-gdb || command -v gdb-multiarch || true)"

if [[ -z "$gdb" ]]; then
    echo "arm-none-eabi-gdb or gdb-multiarch not found" >&2
    exit 1
fi

if [[ ! -f "$elf" ]]; then
    echo "$elf not found; build with: cmake --build --preset NUCLEO-WB55RG-Debug" >&2
    exit 1
fi

"$gdb" -nx -batch \
    -ex "target extended-remote $server" \
    -ex "monitor reset" \
    -ex "load" \
    -ex "compare-sections" \
    -ex "monitor reset" \
    -ex "monitor go" \
    -ex "detach" \
    "$elf"
