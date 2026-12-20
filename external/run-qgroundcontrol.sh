#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/qgroundcontrol
appimage="$root/QGroundControl-v5.0.8.AppImage"
if [[ ! -x "$appimage" ]]; then
    printf 'Missing executable AppImage: %s\n' "$appimage" >&2
    exit 1
fi
export XDG_CONFIG_HOME="$root/profile/config"
export XDG_CACHE_HOME="$root/profile/cache"
export XDG_DATA_HOME="$root/profile/data"
mkdir -p "$XDG_CONFIG_HOME/QGroundControl" "$XDG_CACHE_HOME" "$XDG_DATA_HOME" "$root/profile/files"
settings="$XDG_CONFIG_HOME/QGroundControl/QGroundControl.ini"
if [[ ! -s "$settings" ]]; then
    printf '[General]\nsavePath=%s\n\n[AutoConnect]\nautoConnectUDP=true\nudpListenPort=14678\n' \
        "$root/profile/files" > "$settings"
    printf '\n[Video]\nvideoSource=UDP h.264 Video Stream\nudpUrl=127.0.0.1:5600\nforceVideoDecoder=1\n' \
        >> "$settings"
fi
exec "$appimage" --appimage-extract-and-run "$@"
