#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SKETCH_DIR="$SCRIPT_DIR/L298NBenchTest"
FQBN="arduino:avr:uno"

if command -v arduino-cli >/dev/null 2>&1; then
  CLI="$(command -v arduino-cli)"
elif [ -x "$HOME/.local/bin/arduino-cli" ]; then
  CLI="$HOME/.local/bin/arduino-cli"
else
  echo "Error: arduino-cli is missing. Nothing downloaded or installed."
  exit 1
fi

PORT="${1:-}"
if [ -z "$PORT" ]; then
  for device in /dev/ttyACM* /dev/ttyUSB*; do
    if [ -e "$device" ]; then
      PORT="$device"
      break
    fi
  done
fi
if [ -z "$PORT" ] || [ ! -w "$PORT" ]; then
  echo "Error: connect the Uno and specify a writable port, e.g. /dev/ttyACM0."
  exit 1
fi

echo "Close the arm GUI. Keep module/motor power off during upload."
echo "Compiling standalone L298N voltmeter test (ENA=D5 IN1=D4 IN2=D7)..."
"$CLI" compile --fqbn "$FQBN" "$SKETCH_DIR"
"$CLI" upload --port "$PORT" --fqbn "$FQBN" "$SKETCH_DIR"
echo "Uploaded. ENA=HIGH, IN1=HIGH, IN2=LOW continuously; a connected motor starts immediately."
echo "Resolve the module 5V fault before attaching Arduino signal wires or a motor."
echo "To restore arm firmware later: bash $SCRIPT_DIR/upload.sh $PORT"
