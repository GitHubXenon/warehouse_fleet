#!/usr/bin/env bash
set -Eeuo pipefail

# Resolve all project paths from this script, not from the caller's cwd.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/build"
WORLD_FILE="${ROOT_DIR}/sim/worlds/warehouse_replay.world"
PLUGIN_DIR="${BUILD_DIR}/gazebo"
BACKEND_LOG="${ROOT_DIR}/logs/gazebo_backend.log"
TRACE_FILE="${ROOT_DIR}/logs/gazebo_trace.txt"

mkdir -p "${ROOT_DIR}/logs"

if [[ ! -f "${WORLD_FILE}" ]]; then
    echo "ERROR: Gazebo world file not found: ${WORLD_FILE}" >&2
    exit 1
fi

# Always run the incremental build and tests. This also prevents loading a
# stale plugin shared library after source files have changed.
echo "[run_gazebo] Building project..."
"${ROOT_DIR}/scripts/build.sh"

if [[ ! -x "${BUILD_DIR}/warehouse_fleet" ]]; then
    echo "ERROR: backend executable was not produced: ${BUILD_DIR}/warehouse_fleet" >&2
    exit 1
fi

if [[ ! -f "${PLUGIN_DIR}/libwarehouse_replay_bridge.so" ]]; then
    echo "ERROR: Gazebo replay plugin was not built: ${PLUGIN_DIR}/libwarehouse_replay_bridge.so" >&2
    echo "Install Gazebo 11 development files (libgazebo11-dev), then run ./scripts/build.sh." >&2
    exit 1
fi

# Start from a clean recording. TRACE_FILE is deliberately defined above;
# with 'set -u', referencing an unset variable would abort the launcher.
rm -f "${BACKEND_LOG}" "${TRACE_FILE}"

export GAZEBO_PLUGIN_PATH="${PLUGIN_DIR}:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="${ROOT_DIR}/sim/models:${GAZEBO_MODEL_PATH:-}"

cd "${ROOT_DIR}"

echo "[run_gazebo] Recording a complete fleet run..."
set +e
"${BUILD_DIR}/warehouse_fleet" "config/fleet.conf" --headless >"${BACKEND_LOG}" 2>&1
BACKEND_STATUS=$?
set -e

if [[ ${BACKEND_STATUS} -ne 0 ]]; then
    echo "ERROR: warehouse_fleet backend exited with status ${BACKEND_STATUS}." >&2
    echo "===== backend log: ${BACKEND_LOG} =====" >&2
    cat "${BACKEND_LOG}" >&2 || true
    exit "${BACKEND_STATUS}"
fi

if [[ ! -s "${TRACE_FILE}" ]]; then
    echo "ERROR: backend finished but did not create a non-empty trace: ${TRACE_FILE}" >&2
    echo "===== backend log: ${BACKEND_LOG} =====" >&2
    cat "${BACKEND_LOG}" >&2 || true
    exit 1
fi

FRAME_COUNT="$(grep -c '^frame=' "${TRACE_FILE}" || true)"
echo "[run_gazebo] Trace ready: ${TRACE_FILE} (${FRAME_COUNT} frames)."
echo "[run_gazebo] Launching Gazebo world: ${WORLD_FILE}"

exec gazebo --verbose "${WORLD_FILE}"
