#!/bin/sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
probe=$(python3 "$root/scripts/select-probe.py")
exec sh "$root/scripts/tool.sh" openocd -f "$root/openocd.cfg" \
    -c "adapter serial $probe" "$@"
