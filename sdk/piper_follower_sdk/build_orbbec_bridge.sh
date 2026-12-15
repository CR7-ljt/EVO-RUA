#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"

if [[ -z "${ORBBEC_SDK_V1_ROOT:-}" ]]; then
    echo "Set ORBBEC_SDK_V1_ROOT to the OrbbecSDK v1.10.x SDK directory (containing include/ and lib/libOrbbecSDK.so*)." >&2
    exit 1
fi

sdk=$(realpath "$ORBBEC_SDK_V1_ROOT")
so_file=$(find "$sdk/lib" -maxdepth 2 -name "libOrbbecSDK.so.1.10*" | head -n 1)
if [[ -z "$so_file" ]]; then
    echo "Could not find libOrbbecSDK.so.1.10* under $sdk/lib" >&2
    exit 1
fi
so_dir=$(dirname "$so_file")
so_name=$(basename "$so_file")

mkdir -p piper_follower/_native
tmp_lib=$(mktemp piper_follower/_native/orbbec_bridge.XXXXXX.so)
trap 'rm -f -- "$tmp_lib"' EXIT

"${CXX:-g++}" -O2 -std=c++17 -Wall -Wextra -fPIC -shared \
    -isystem "$sdk/include" \
    native/orbbec_bridge.cpp \
    -L"$so_dir" -Wl,-rpath,"$so_dir" -Wl,-z,defs \
    -l:"$so_name" \
    -o "$tmp_lib"

chmod 755 "$tmp_lib"
mv -- "$tmp_lib" piper_follower/_native/orbbec_bridge.so
echo "Built piper_follower/_native/orbbec_bridge.so linked against $so_file"
