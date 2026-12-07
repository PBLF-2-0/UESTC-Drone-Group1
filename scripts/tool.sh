#!/bin/sh
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
tool=$1
shift
if [ -d "$root/.tools/root/usr/bin" ]; then
    export PATH="$root/.tools/root/usr/bin:$PATH"
    export LD_LIBRARY_PATH="$root/.tools/root/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export OPENOCD_SCRIPTS="$root/.tools/root/usr/share/openocd/scripts"
fi
if [ "$tool" = gdb-multiarch ] && [ -d "$root/.tools/root/usr/share/gdb" ]; then
    exec "$tool" --data-directory="$root/.tools/root/usr/share/gdb" "$@"
fi
exec "$tool" "$@"
