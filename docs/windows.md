# Windows setup and troubleshooting

Use a writable location such as `Documents\Robotic-Arm-Mini`. Extract the complete download before running anything. Windows 10/11 on x64 is supported by the supplied executables.

## Start

1. Run `RunFirst.exe` or `RunFirst.bat` from the project root.
2. When setup completes, run `RunGUI.exe` or `RunGUI.bat`.
3. Select the Arduino COM port and 115200 baud, then connect.
4. Establish the rail reference and check the taught positions before moving hardware.

Setup requires internet. It locates Python 3.10–3.14 with Tkinter or installs Python 3.13 through WinGet, creates `.venv`, and installs `requirements.txt`. If WinGet is missing, install Python with pip and Tcl/Tk from the official page opened by setup, then rerun Run First. Setup does not change the saved calibration or upload firmware.

The executables are launchers, not standalone Python bundles. Keep `coding/`, `scripts/` and `requirements.txt` alongside them. The GUI uses the local `.venv` and works offline after successful setup. A console window remains available for startup errors; setup waits for Enter before closing.

## USB drivers

PySerial and the hardware USB driver are separate requirements. Setup lists serial ports and checks connected known USB vendor IDs for device errors. If a matching device has a problem, it opens the relevant official help/driver page and Device Manager. Install the signed driver for the exact chip, reconnect the board, and rerun setup. A vendor ID alone does not identify the exact chip model.

A missing port can also mean a disconnected board or charge-only cable. Close Arduino Serial Monitor and other serial programs if the port is busy.

## Settings and recovery

Back up `coding\gui\calibration.json` before teaching new poses. It contains the block jobs and calibration. Arduino EEPROM does not store the full job list. A missing calibration file prevents these launchers from starting the GUI so that it is not silently replaced with defaults.

If dependencies cannot be loaded, rerun Run First and read its output. If `.venv` came from another OS or computer, rename it to `.venv.old` and rerun setup; do not move a Linux environment onto Windows. The project folder must allow your account to write calibration files.

## Official help

- [Python for Windows](https://www.python.org/downloads/windows/)
- [Install WinGet](https://learn.microsoft.com/windows/package-manager/winget/)
- [PySerial](https://pyserial.readthedocs.io/en/latest/pyserial.html)
- [Arduino Device Manager warnings](https://support.arduino.cc/hc/en-us/articles/360016420100-Windows-Device-Manager-shows-a-warning-sign-under-my-device)
