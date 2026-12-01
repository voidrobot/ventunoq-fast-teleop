#!/usr/bin/env bash
# Synchronize host product repository files to the Arduino VENTUNO Q target via rsync over SSH.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_NAME="$(basename "${WORKSPACE_ROOT}")"

TARGET_HOST="${VENTUNO_HOST:-ventuno-q}"
REMOTE_ROOT="${VENTUNO_REMOTE_DIR:-/home/arduino/workspace/${WORKSPACE_NAME}}"
SUBPATH=""
DRY_RUN=0
DELETE_FLAG=0
SSH_CMD="ssh -o BatchMode=yes -o ConnectTimeout=5"

usage() {
    echo "Usage: $0 [--host <alias>] [--remote-dir <dir>] [--path <rel_path>] [--dry-run] [--delete]"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --host)
            TARGET_HOST="$2"
            shift 2
            ;;
        --remote-dir)
            REMOTE_ROOT="$2"
            shift 2
            ;;
        --path)
            SUBPATH="$2"
            shift 2
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --delete)
            DELETE_FLAG=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
    esac
done

if ! command -v rsync >/dev/null 2>&1; then
    echo "Error: rsync is not installed on the host." >&2
    exit 1
fi

if ! ${SSH_CMD} "${TARGET_HOST}" "true" >/dev/null 2>&1; then
    echo "Error: Cannot reach ${TARGET_HOST} via non-interactive SSH." >&2
    exit 1
fi

if [[ "${DRY_RUN}" -eq 0 ]]; then
    ${SSH_CMD} "${TARGET_HOST}" "mkdir -p '${REMOTE_ROOT}'"
fi

RSYNC_ARGS=(
    -azv
    --human-readable
    -e "${SSH_CMD}"
    --exclude ".git/"
    --exclude ".DS_Store"
    --exclude "asset/"
    --exclude "dataset/"
    --exclude "test_output/"
    --exclude "visualize/"
    --include "/tools/"
    --include "/tools/tune_ir_exposure.py"
    --exclude "/tools/*"
    --exclude "docs/"
    --exclude "colcon_ws/"
    --exclude "temp/"
    --exclude "build/"
    --exclude "install/"
    --exclude "log/"
    --exclude ".venv/"
    --exclude "pyproject.toml"
    --exclude "uv.lock"
    --exclude "__pycache__/"
)

if [[ "${DRY_RUN}" -eq 1 ]]; then
    RSYNC_ARGS+=(--dry-run)
fi

if [[ "${DELETE_FLAG}" -eq 1 ]]; then
    RSYNC_ARGS+=(--delete)
fi

if [[ -n "${SUBPATH}" ]]; then
    CLEAN_SUB="${SUBPATH#/}"
    CLEAN_SUB="${CLEAN_SUB%/}"
    SRC="${WORKSPACE_ROOT}/${CLEAN_SUB}"
    if [[ ! -e "${SRC}" ]]; then
        echo "Error: Source path does not exist: ${SRC}" >&2
        exit 1
    fi
    DEST_DIR="${REMOTE_ROOT}/$(dirname "${CLEAN_SUB}")"
    if [[ "${DRY_RUN}" -eq 0 ]]; then
        ${SSH_CMD} "${TARGET_HOST}" "mkdir -p '${DEST_DIR}'"
    fi
    rsync "${RSYNC_ARGS[@]}" "${SRC}" "${TARGET_HOST}:${DEST_DIR}/"
else
    rsync "${RSYNC_ARGS[@]}" "${WORKSPACE_ROOT}/" "${TARGET_HOST}:${REMOTE_ROOT}/"
fi
