#!/usr/bin/env bash
# Flashes the firmware through a GDB server (ST-LINK or J-Link) reachable over TCP.
# Usage: scripts/flash.sh [elf] [host:port]
set -euo pipefail

elf="${1:-build/NUCLEO-WB55RG/targets/cli/Debug/inverted_pendulum_bot.cli.main.elf}"
server="${2:-${FLASH_GDB_SERVER:-host.docker.internal:61234}}"
gdb="$(command -v arm-none-eabi-gdb || command -v gdb-multiarch || true)"

if [[ -z "$gdb" ]]; then
    echo "arm-none-eabi-gdb or gdb-multiarch not found" >&2
    exit 1
fi

if [[ ! -f "$elf" ]]; then
    echo "$elf not found; build with: cmake --build --preset NUCLEO-WB55RG-Debug" >&2
    exit 1
fi

if ! timeout 5 bash -c "exec 3<>/dev/tcp/${server%:*}/${server##*:}" 2>/dev/null; then
    echo "GDB server $server not reachable; set FLASH_GDB_SERVER=host:port" >&2
    exit 1
fi

# Detach resumes the target on both the ST-LINK and the J-Link GDB servers.
"$gdb" -nx -batch \
    -ex "target extended-remote $server" \
    -ex "monitor reset" \
    -ex "load" \
    -ex "compare-sections" \
    -ex "monitor reset" \
    -ex "detach" \
    "$elf"
