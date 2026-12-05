#!/usr/bin/env bash
# Optional: replaces the sketch on the selected board. Actuator power must be off.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$PROJECT_DIR/coding/Code/upload.sh" "$@"
