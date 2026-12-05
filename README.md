# Robotic Arm Mini

Arduino Uno robotic arm on an encoder-controlled linear rail, with a Python desktop GUI for manual control, calibration and three-block pick-and-place routines.

**Start here:** run **Run First** once, then **Run GUI**. The launchers are in the project root on both Windows and Linux. The [technical report](report/Two_Link_Robotic_Arm_Technical_Report.pdf) is included.

## Download

Clone the repository, or choose **Code → Download ZIP** on GitHub and extract the complete archive into a writable folder.

```bash
git clone https://github.com/saifelden1/Robotic-Arm-Mini.git
cd Robotic-Arm-Mini
```

Keep the folders together. The Windows executables are native **64-bit launchers** for the supplied setup script and GUI source, rather than standalone bundles of Python. They must stay beside `coding/`, `scripts/` and `requirements.txt`. Do not run them from inside a ZIP.

## Windows 10/11 (64-bit)

1. Double-click **`RunFirst.exe`**. Internet is required for initial setup.
2. When setup completes, double-click **`RunGUI.exe`**.
3. In the GUI, refresh the serial ports, select the Arduino COM port, choose **115200 baud**, and connect.
4. Establish the rail reference in **X Calibration & Home**, then check the saved poses before running **Pick & Place**.

`RunFirst.bat` and `RunGUI.bat` perform the same tasks if you prefer scripts. The original `run.bat` remains as an alias for `RunGUI.bat`.

Setup finds Python 3.10–3.14 with Tkinter, or installs Python 3.13 through WinGet. It creates `.venv`, installs the pinned PySerial dependency, lists serial ports, and checks recognized connected USB devices for driver errors. If WinGet is unavailable, it opens the official Python download page and gives manual instructions. Setup can be rerun without replacing the saved calibration.

Later GUI launches work offline. Python and the local `.venv` must remain installed. The setup executable does not flash the Arduino. See [Windows setup and troubleshooting](docs/windows.md).

## Linux

Ubuntu/Debian setup can install missing Python, Tkinter and venv packages through `apt-get`; this may request your sudo password. On other distributions, install those packages with your package manager first. Python **3.10–3.14** is supported.

```bash
# First-time setup; requires internet.
bash RunFirst.sh

# Normal launch after setup.
bash RunGUI.sh
```

After a Git clone, `./RunFirst.sh` and `./RunGUI.sh` also work because their executable permissions are stored in Git. ZIP tools may not preserve these permissions; `bash` works either way. The scripts resolve their own folder, so they can also be called by absolute path.

If the serial port reports permission denied on Ubuntu/Debian:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in after changing group membership. Do not run the GUI with sudo. A desktop session is required for Tkinter. Setup does not upload firmware or send movement commands.

## Root launchers

| File | Purpose |
| --- | --- |
| `RunFirst.exe` / `RunFirst.bat` | Windows first-time setup |
| `RunGUI.exe` / `RunGUI.bat` | Windows GUI launcher |
| `RunFirst.sh` / `RunGUI.sh` | Linux setup / GUI launcher |
| `UploadFirmware.sh` | Optional Linux upload of the main Arduino firmware |
| `BuildWindows.sh` / `BuildWindows.bat` | Rebuild the Windows executables from the included C source |

## Folder guide

```text
Robotic-Arm-Mini/
├── RunFirst.*                 First-time setup launchers
├── RunGUI.*                   Normal GUI launchers
├── README.md                  Setup, usage and project guide
├── requirements.txt           GUI dependency: PySerial
├── coding/
│   ├── gui/
│   │   ├── arm_gui.py         Desktop application
│   │   └── calibration.json   Saved limits, settings and taught poses
│   └── Code/
│       ├── RoboticArmController/  Main Uno sketch and headers
│       ├── ServoSweepTest/        Optional diagnostic sketch
│       └── L298NBenchTest/        Optional diagnostic sketch
├── scripts/windows/          PowerShell setup helper and executable source
├── mechanical/               Supplied MDF CAD: DXF and STEP
├── pcb/
│   ├── arm robot/            KiCad schematic, PCB and project library tables
│   ├── lib/                  Custom symbols and footprints
│   ├── fab/                  Layout and silkscreen PDF exports
│   └── photos/               PCB schematic, layout and 3D screenshots
├── report/                   Technical PDF and editable draw.io diagrams
│   └── source/               Report generator and report-only dependencies
└── docs/                     Windows troubleshooting and historical project notes
```

The existing GUI and firmware paths are retained. Generated environments, Python caches, report renders, KiCad lock files and editor state are excluded by `.gitignore`. The supplied `calibration.json` is intentionally included; back it up before teaching new poses. Local changes to it will appear in Git.

## Operating the arm

The arm uses four MG90S servos: base, shoulder, reach and gripper. The rail uses a DC motor with quadrature encoder feedback. The GUI supports manual control, safe limits, servo Home, X calibration and three taught pick-and-place jobs.

1. Connect the flashed controller with a USB **data** cable and connect in the GUI.
2. Establish the rail reference, check servo Home and limits, and confirm Gripper Open/Close.
3. Check the shared travel pose and each block's pickup/destination Hover and Down poses.
4. Run one block under observation before using **Run All 3 Blocks**. Use **STOP** or **Esc** to stop commanded motion.

Keep the work area clear: the firmware commands its saved servo Home on startup. Taught poses are specific to the physical setup and must be checked after moving the arm, blocks or rail reference. The GUI reports commanded servo angles, rather than independently measured joint angles.

The PC calibration file stores the block jobs. The Arduino EEPROM stores controller settings such as servo limits and Home; it does not store the full job list. During playback, the existing routine uses the configured gripper Open value and maximum closing value. Recorded per-pose gripper values do not override that behavior. The travel pose changes arm posture and ignores its stored X coordinate.

## Hardware connections

| Connection | Arduino Uno pin / supply |
| --- | --- |
| Base / shoulder / reach / gripper signals | D6 / D9 / D10 / D11 |
| L298N ENA / IN1 / IN2 | D5 / D4 / D7 |
| Encoder A / B | D2 / D3 |
| Left home switch | NO → D8, COM → GND; pressed reads LOW |
| Uno logic, encoder and servo supply | Regulated 5V buck converter; common ground |
| L298N VM / motor | 12V supply / OUT1 and OUT2 |
| PC communication | USB serial, 115200 baud |

The 12V supply feeds the L298N motor-power input and the buck converter. Set the buck output to **5V**; the project specifies at least **3A** for the servo supply. Servo current must come from the converter rather than through the Uno. Join all grounds. Remove the L298N ENA jumper for PWM control. Arrange external Arduino power and USB power to avoid backfeeding.

See the [editable connection diagrams](report/Robotic_Arm_Connections.drawio) and the [current firmware configuration](coding/Code/RoboticArmController/config.h).

## Arduino firmware

For the supplied already-flashed board, no upload is required to run the GUI. For a replacement board, open `coding/Code/RoboticArmController/RoboticArmController.ino` in Arduino IDE, install Arduino AVR Boards and the Servo library, select **Arduino Uno** and the correct port, and upload with actuator power off.

Linux users with `arduino-cli`, the AVR core and Servo library already installed can use:

```bash
bash UploadFirmware.sh /dev/ttyACM0
```

Close the GUI and Serial Monitor before uploading. This replaces the sketch on the selected board. The diagnostic sketches are separate programs: the motor bench sketch commands continuous drive. Restore the main controller sketch before using the GUI.

## Report, PCB and mechanical files

The [technical report](report/Two_Link_Robotic_Arm_Technical_Report.pdf) includes the saved command table, two-link kinematics and dynamics, theoretical control analysis, connection diagrams and PCB screenshots. It simplifies the arm to 180 mm and 150 mm links. Its mounting offsets, masses, payload and timing include stated assumptions; theoretical results are not measured physical accuracy. The actual arm uses position-commanded servos and a separate rail PID.

Open `pcb/arm robot/arm robot.kicad_pro` in a compatible KiCad installation. The supplied schematic identifies KiCad 10.0 as its generator. Custom libraries and project-relative library tables are included; standard KiCad libraries are also required. The fabrication exports document the supplied design rather than a new fabrication approval. Mechanical DXF and STEP files are in `mechanical/MDF_600x600_CAD/`.

The GUI does not require report-generation dependencies. To rebuild the report after setup:

```bash
# Linux
.venv/bin/python -m pip install -r report/source/requirements.txt
.venv/bin/python report/source/build_report.py
```

```powershell
# Windows PowerShell
.\.venv\Scripts\python.exe -m pip install -r .\report\source\requirements.txt
.\.venv\Scripts\python.exe .\report\source\build_report.py
```

The generator reads the current calibration and `pcb/photos/`, overwrites the PDF and draw.io diagrams in `report/`, and writes intermediate files under the ignored `report/source/.build/`. Inspect the generated report before sharing it.

## Rebuild the Windows executables

The executables are already included. Their common source is `scripts/windows/launcher.c`. Rebuild with **Zig 0.13.0**, available from the [official Zig downloads](https://ziglang.org/download/):

```bash
# Linux: Zig on PATH, or specify its full path.
ZIG=/path/to/zig bash BuildWindows.sh
```

```bat
rem Windows Command Prompt: zig.exe on PATH.
BuildWindows.bat
```

Both scripts produce Windows x64 PE executables in the project root. The executables locate the project relative to their own location, preserve Unicode/spaced paths, wait for the child program, and keep error output visible. They use the same Python environment and calibration as the script launchers. Keep `.venv` local to each operating system; do not copy it between Windows and Linux.

The launchers were cross-compiled on Linux. Execution on a Windows PC and physical hardware operation have not been checked as part of this packaging change.

## Troubleshooting

| Symptom | Action |
| --- | --- |
| No COM/serial port | Check the USB data cable, reconnect the board and rerun Run First. Windows setup provides device-specific driver guidance. |
| Port busy | Close Arduino Serial Monitor and other programs using the port. |
| Linux permission denied | Add your user to `dialout` where applicable, then log out and back in. |
| Missing Python/dependency | Rerun Run First; read the setup output before retrying. |
| GUI/calibration file missing | Extract or clone the entire project and keep the root launchers beside its folders. |

Historical development and calibration details are in [project notes](docs/PROJECT_NOTES.md). They describe earlier project states; use this README for the current folder layout and launch commands.
