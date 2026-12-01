#!/usr/bin/env bash
# Synchronize host workspace files (or lightweight manifest-scoped benchmark dataset)
# to the Arduino VENTUNO Q target via rsync over SSH.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_NAME="$(basename "${WORKSPACE_ROOT}")"

TARGET_HOST="${VENTUNO_HOST:-ventuno-q}"
REMOTE_ROOT="${VENTUNO_REMOTE_DIR:-/home/arduino/workspace/${WORKSPACE_NAME}}"
SUBPATH=""
SYNC_DATASET=0
DRY_RUN=0
DELETE_FLAG=0
SSH_CMD="ssh -o BatchMode=yes -o ConnectTimeout=5"

usage() {
    echo "Usage: $0 [--host <alias>] [--remote-dir <dir>] [--path <rel_path> | --dataset] [--dry-run] [--delete]"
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
        --dataset)
            SYNC_DATASET=1
            shift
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

if [[ "${SYNC_DATASET}" -eq 1 && -n "${SUBPATH}" ]]; then
    echo "Error: --dataset and --path cannot be used together." >&2
    exit 1
fi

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

if [[ "${SYNC_DATASET}" -eq 1 ]]; then
    MANIFEST="${WORKSPACE_ROOT}/archive/gigahands/manifest.json"
    if [[ ! -f "${MANIFEST}" ]]; then
        echo "Error: Dataset manifest not found: ${MANIFEST}" >&2
        exit 1
    fi

    DS_RSYNC_ARGS=(
        -azv
        --human-readable
        --relative
        -e "${SSH_CMD}"
        --files-from=-
    )
    if [[ "${DRY_RUN}" -eq 1 ]]; then
        DS_RSYNC_ARGS+=(--dry-run)
    fi

    python3 - "${WORKSPACE_ROOT}" "${MANIFEST}" <<'PY' | rsync "${DS_RSYNC_ARGS[@]}" "${WORKSPACE_ROOT}/" "${TARGET_HOST}:${REMOTE_ROOT}/"
import json, sys
from pathlib import Path

ws = Path(sys.argv[1])
manifest_path = Path(sys.argv[2])
base = manifest_path.parent
manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

paths = [manifest_path.relative_to(ws)]
for sess, info in manifest["sessions"].items():
    opt = base / "hand_poses" / sess / "optim_params.txt"
    if opt.exists():
        paths.append(opt.relative_to(ws))
    for seq in info["sequences"]:
        sid = seq["seq_id"]
        for rel_vid in seq["videos"].values():
            vp = base / rel_vid
            if vp.exists():
                paths.append(vp.relative_to(ws))
        kp_dir = base / seq["keypoints_3d"]
        if kp_dir.is_dir():
            for f in sorted(kp_dir.iterdir()):
                if f.is_file():
                    paths.append(f.relative_to(ws))
        for cand in [
            base / seq["mano_params"],
            base / "hand_poses" / sess / "keypoints_3d_mano" / f"{sid}.json",
            base / "hand_poses" / sess / "keypoints_3d_mano_align" / f"{sid}.json",
        ]:
            if cand.exists():
                paths.append(cand.relative_to(ws))

for p in paths:
    print(p.as_posix())
PY
    exit 0
fi

RSYNC_ARGS=(
    -azv
    --human-readable
    -e "${SSH_CMD}"
    --exclude ".git/"
    --exclude ".agents/"
    --exclude "AGENTS.md"
    --exclude "references/"
    --exclude "void_agent_toolkit/"
    --exclude "dataset/"
    --exclude "test_output/"
    --exclude "visualize/"
    --include "/tools/"
    --include "/tools/tune_ir_exposure.py"
    --exclude "/tools/*"
    --exclude "archive/"
    --exclude "docs/"
    --exclude "dev_docs/"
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
