#!/usr/bin/env bash
# Run a non-interactive command on the Arduino VENTUNO Q target over SSH.

set -euo pipefail

TARGET_HOST="${VENTUNO_HOST:-ventuno-q}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=5)
REMOTE_CWD=""

usage() {
    echo "Usage: $0 [--host <alias>] [--cwd <remote_dir>] <command>"
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --host)
            TARGET_HOST="$2"
            shift 2
            ;;
        --cwd)
            REMOTE_CWD="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        --)
            shift
            break
            ;;
        -*)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 1
            ;;
        *)
            break
            ;;
    esac
done

if [[ $# -eq 0 ]]; then
    echo "Error: Missing remote command." >&2
    usage >&2
    exit 1
fi

REMOTE_CMD="$*"

if [[ -n "${REMOTE_CWD}" ]]; then
    printf -v QUOTED_CWD '%q' "${REMOTE_CWD}"
    exec ssh "${SSH_OPTS[@]}" "${TARGET_HOST}" "cd ${QUOTED_CWD} && ${REMOTE_CMD}"
else
    exec ssh "${SSH_OPTS[@]}" "${TARGET_HOST}" "${REMOTE_CMD}"
fi
