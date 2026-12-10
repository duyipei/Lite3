#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
gimp_root="$project_root/dependencies/gimp/rootfs"
export LD_LIBRARY_PATH="$gimp_root/usr/lib:$gimp_root/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export GIMP2_DATADIR="$gimp_root/usr/share/gimp/2.0"
export GIMP2_PLUGINDIR="$gimp_root/usr/lib/gimp/2.0"
export GIMP2_SYSCONFDIR="$gimp_root/etc/gimp/2.0"
export GEGL_PATH="$gimp_root/usr/lib/x86_64-linux-gnu/gegl-0.4"
export BABL_PATH="$gimp_root/usr/lib/x86_64-linux-gnu/babl-0.1"
export XDG_DATA_DIRS="$gimp_root/usr/share:${XDG_DATA_DIRS:-/usr/local/share:/usr/share}"
if [[ $# -eq 0 ]]; then
    map_file="$(cat "$project_root/recovery/current_map_edit")"
    set -- "$map_file"
fi
exec "$gimp_root/usr/bin/gimp" "$@"
