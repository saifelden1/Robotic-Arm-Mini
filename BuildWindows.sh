#!/usr/bin/env bash
# Rebuild the native Windows x64 launcher executables using Zig 0.13.0.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"
ZIG_COMPILER="${ZIG:-zig}"
"$ZIG_COMPILER" cc -target x86_64-windows-gnu -municode -Os -s -DARM_SETUP=1 scripts/windows/launcher.c -o RunFirst.exe
"$ZIG_COMPILER" cc -target x86_64-windows-gnu -municode -Os -s -DARM_SETUP=0 scripts/windows/launcher.c -o RunGUI.exe
echo "Built RunFirst.exe and RunGUI.exe (Windows x64)."
