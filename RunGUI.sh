#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"
if [[ ! -x .venv/bin/python ]]; then
    echo "Run ./RunFirst.sh first to prepare the local Python environment." >&2
    exit 1
fi
if [[ ! -f coding/gui/arm_gui.py || ! -f coding/gui/calibration.json ]]; then
    echo "Missing GUI/calibration files. Restore the complete project folder." >&2
    exit 1
fi
exec "$PROJECT_DIR/.venv/bin/python" "$PROJECT_DIR/coding/gui/arm_gui.py" "$@"
