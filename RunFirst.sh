#!/usr/bin/env bash
# Run once after extracting/cloning the complete project.
set -euo pipefail
PROJECT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"
if [[ ! -f coding/gui/arm_gui.py || ! -f coding/gui/calibration.json ]]; then
    echo "Missing GUI/calibration files. Keep the complete project folder together." >&2
    exit 1
fi
packages=()
if ! command -v python3 >/dev/null 2>&1; then
    packages=(python3 python3-venv python3-tk)
else
    python3 -c 'import tkinter' 2>/dev/null || packages+=(python3-tk)
    python3 -c 'import venv, ensurepip' 2>/dev/null || packages+=(python3-venv)
fi
if (( ${#packages[@]} )); then
    if command -v apt-get >/dev/null 2>&1; then
        echo "Installing required system packages: ${packages[*]}"
        if (( EUID == 0 )); then
            apt-get update
            apt-get install -y "${packages[@]}"
        else
            sudo apt-get update
            sudo apt-get install -y "${packages[@]}"
        fi
    else
        echo "Install Python 3.10-3.14 with Tkinter, venv and pip using your distribution's package manager, then rerun ./RunFirst.sh." >&2
        exit 1
    fi
fi
python3 -c 'import sys; sys.exit(0 if (3,10) <= sys.version_info[:2] < (3,15) else "Python 3.10-3.14 is required.")'
if [[ ! -x .venv/bin/python ]]; then
    python3 -m venv .venv
fi
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -c 'import tkinter, serial, serial.tools.list_ports'
echo
echo "Available serial ports (a disconnected board will not appear):"
.venv/bin/python -m serial.tools.list_ports -v
if getent group dialout >/dev/null 2>&1 && ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    echo "If the Arduino port is not accessible, run: sudo usermod -aG dialout \"$(id -un)\""
    echo "Then log out and log back in. Do not run the GUI with sudo."
fi
echo
echo "Setup complete. Start the GUI with: ./RunGUI.sh"
echo "No firmware was uploaded and no motor commands were sent."
