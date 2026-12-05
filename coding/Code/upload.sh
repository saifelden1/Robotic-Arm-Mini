#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH_DIR="$SCRIPT_DIR/RoboticArmController"
FQBN="arduino:avr:uno"

# Find arduino-cli without downloading anything automatically
if command -v arduino-cli >/dev/null 2>&1; then
  CLI="$(command -v arduino-cli)"
elif [ -x "$HOME/.local/bin/arduino-cli" ]; then
  CLI="$HOME/.local/bin/arduino-cli"
else
  echo "Error: arduino-cli not found."
  echo "To install (~65 MB total with AVR core), run:"
  echo "  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=~/.local/bin sh"
  echo "  export PATH=\"\$HOME/.local/bin:\$PATH\""
  echo "  arduino-cli core update-index && arduino-cli core install arduino:avr"
  exit 1
fi

if ! "$CLI" core list | grep -q "arduino:avr"; then
  echo "Error: arduino:avr core is not installed."
  echo "Run: $CLI core update-index && $CLI core install arduino:avr"
  exit 1
fi

PORT="${1:-}"
if [ -z "$PORT" ]; then
  for dev in /dev/ttyACM* /dev/ttyUSB*; do
    if [ -e "$dev" ]; then
      PORT="$dev"
      break
    fi
  done
fi

if [ -z "$PORT" ]; then
  echo "Error: No Arduino Uno serial port found under /dev/ttyACM* or /dev/ttyUSB*."
  echo "Plug in the Arduino Uno USB cable (keep 12V motor power OFF) and retry."
  exit 1
fi

if [ ! -w "$PORT" ]; then
  echo "Error: No write permission for $PORT."
  echo "Run: sudo usermod -aG dialout \$USER"
  echo "Then log out and log back in before uploading."
  exit 1
fi

echo "Compiling $SKETCH_DIR for $FQBN..."
"$CLI" compile --fqbn "$FQBN" "$SKETCH_DIR"

echo "Uploading to $PORT..."
"$CLI" upload -p "$PORT" --fqbn "$FQBN" "$SKETCH_DIR"

echo "Done! You can now power the arm/belt and launch: ./RunGUI.sh"
