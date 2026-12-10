#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/build"

if [[ ! -x "${BUILD_DIR}/warehouse_fleet" ]]; then
    "${ROOT_DIR}/scripts/build.sh"
fi

cd "${ROOT_DIR}"
ARGS=("${1:-config/fleet.conf}")
if [[ $# -ge 2 ]]; then
    ARGS+=("$2")
fi
exec "${BUILD_DIR}/warehouse_fleet" "${ARGS[@]}"
