#!/usr/bin/env bash
set -euo pipefail

case "${1:-}" in
    altimeter) device=Ping1D; port=9090 ;;
    ping360) device=Ping360; port=9092 ;;
    *) printf 'Usage: %s {altimeter|ping360} [local IPv4]\n' "$0" >&2; exit 2 ;;
esac

address=${2:-}
if [[ -z "$address" ]]; then
    address=$(hostname -I | awk '{for (i=1; i<=NF; i++) if ($i !~ /:/) {print $i; exit}}')
    address=${address:-127.0.0.1}
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/ping-viewer
appimage="$root/PingViewer-v2.7.0.AppImage"
if [[ ! -x "$appimage" ]]; then
    printf 'Missing executable AppImage: %s\n' "$appimage" >&2
    exit 1
fi

profile="$root/$1"
# Ping360 draws its polar plot with a ShaderEffect, which requires a graphics API.
export QSG_RHI_BACKEND=${QSG_RHI_BACKEND:-opengl}
export LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}
export XDG_CONFIG_HOME="$profile/config"
export XDG_CACHE_HOME="$profile/cache"
export XDG_DATA_HOME="$profile/data"
mkdir -p "$XDG_CONFIG_HOME" "$XDG_CACHE_HOME" "$XDG_DATA_HOME" "$profile/documents"
printf 'XDG_DOCUMENTS_DIR="%s"\n' "$profile/documents" > "$XDG_CONFIG_HOME/user-dirs.dirs"

# UDP is LinkType 3 in the official Ping Viewer release.
exec env -u LD_LIBRARY_PATH -u QT_PLUGIN_PATH -u QML2_IMPORT_PATH -u QT_QUICK_BACKEND \
    "$appimage" --appimage-extract-and-run --connect "$device:3:$address:$port"
