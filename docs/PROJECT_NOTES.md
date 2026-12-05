# Robotic Arm + Belt System — Project Notes

> Living master document for hardware selection, wiring, firmware protocol, calibration data, kinematics, PID control, and deliverables.

---

## 1. Project Overview

- **Arm Mechanism:** 4-DOF acrylic MeArm-style parallel-linkage robotic arm driven by **4× MG90S** micro servos:
  - Channel 0: **Base** (rotation)
  - Channel 1: **Link 1** (shoulder)
  - Channel 2: **Link 2** (elbow / reach)
  - Channel 3: **Gripper** (open / close)
- **Linear Rail (X-Axis):** Arm base mounted on a timing-belt carriage driven by a **DC motor + quadrature encoder** (forward/backward along X).
- **Controller:** **Arduino Uno** paired with a PC control & calibration GUI over USB Serial (`115200` baud).
- **Application Goal:** Teach and run **three pick-and-place jobs**. Each block has its own pickup and destination, with separate Hover and Down poses and a shared travel-clearance pose.

---

## 2. Hardware, Drivers & Power Architecture

### Servos (4× MG90S)
- **Active Setup (Direct Uno PWM):** Servos wired directly to `D6` (Base), `D9` (Link 1), `D10` (Link 2), `D11` (Gripper) via the installed Arduino `Servo` library with **speed- and acceleration-limited joint motion** in `Code/RoboticArmController/arm_servos.h`.
  - Because `Servo.h` uses **Timer1** (disabling `analogWrite()` on `D9`/`D10`), the belt L298N `ENA` pin uses **`D5` (Timer0)** to avoid any timer conflict.
- **Optional Future Upgrade:** **PCA9685 16-Channel I2C PWM Driver** (`A4` SDA, `A5` SCL) if zero interrupt jitter is ever needed under heavy encoder load.

### Belt DC Motor Driver + Hall Quadrature Encoder
- **Active Driver:** **L298N H-bridge** (`12V` motor supply; **remove `ENA` jumper cap**). Includes live GUI-tunable `Min PWM` deadband compensation, `Max PWM` speed cap, and acceleration ramping (`Code/RoboticArmController/belt_controller.h`).
- **Hall Quadrature Encoder:** Channels A and B wired to **`D2` (INT0)** and **`D3` (INT1)** for 4× quadrature counting (`50 Hz` PID loop with anti-windup and derivative-on-measurement).
- **Left Home Limit Switch:** Enabled (`USE_LIMIT_SWITCH 1`): **NO to D8**, **COM to GND**, using `INPUT_PULLUP` (pressed = LOW).

### Power Architecture (Critical)
- **5V ≥3A Buck Converter:** Powers the **4× MG90S servos**, **Hall encoder**, and Arduino Uno 5V logic cleanly (never draw servo motor current from the Uno `5V` pin or L298N `5V` regulator).
- **12V Motor Supply:** Powers L298N `+12V` (`VM`).
- **Common Ground:** Connect all grounds together (12V PSU GND, 5V Buck GND, L298N GND, Encoder GND, Servo GND, Arduino Uno GND).

---

## 3. Confirmed Arduino Uno Pin Map

| Component | Arduino Uno Pins | Notes |
| --- | --- | --- |
| 4× MG90S Servos | `D6` (Base), `D9` (Link 1), `D10` (Link 2), `D11` (Gripper) | Signal wires only; 5V power from buck converter |
| Hall Encoder (A, B) | `D2` (INT0), `D3` (INT1) | 4× quadrature interrupts (`INPUT_PULLUP`) |
| L298N DC Motor Driver | `D5` (`ENA` PWM), `D4` (`IN1`), `D7` (`IN2`) | Remove `ENA` jumper; `D5` avoids Timer1 conflict |
| Left Belt Home Switch | `D8` (`INPUT_PULLUP`) | NO to D8, COM to GND; enabled, pressed = LOW |
| PC / GUI Link | USB Serial (`D0`/`D1`) | `115200` baud ASCII protocol |

---

## 4. ASCII Serial Protocol (`115200` baud, `\n`-terminated)

### PC → Arduino Commands

| Command | Arguments | Description |
| --- | --- | --- |
| `PING` | — | Connectivity check (expects `PONG`) |
| `STOP` | — | Immediate halt (belt PWM = 0, freeze servos) |
| `S` | `<base> <link1> <link2> <gripper>` | Smoothly move all 4 servos (integer degrees) |
| `J` | `<idx> <deg>` | Smoothly move single servo (`0`=base, `1`=link1, `2`=link2, `3`=gripper) |
| `JOG` | `<pwm>` | Ramped open-loop DC motor belt jog (`-255..255`, `0` stops) |
| `XGO` | `<ticks>` | PID closed-loop belt move to absolute encoder ticks |
| `XSTEP` | `<delta_ticks>` | Relative belt move by `delta_ticks` |
| `XZERO` | — | Set current encoder count as `0` |
| `HOME` | — | Return belt to `0` (or limit switch if enabled) and arm to Home pose |
| `PID` | `<kp> <ki> <kd>` | Update belt PID gains |
| `BELTCFG` | `<min_pwm> <max_pwm> <tol_ticks> <ramp_step>` | Update belt deadband, max speed, arrival tolerance, and accel ramp |
| `SMOOTH` | `<ms_per_deg>` | Set joint speed cap (`1..60 ms/deg`; higher is slower) |
| `STATUS` | — | Request immediate position telemetry |

### Arduino → PC Responses

- `PONG` — Reply to `PING`
- `OK READY` — Boot notification
- `OK ARRIVED <ticks>` — Belt PID move (or homing) settled within tolerance
- `OK SERVOS_DONE` — All servo commanded trajectories reached their targets
- `OK <msg>` — Command accepted/completed
- `ERR <msg>` — Invalid command or safety limit error
- `POS X:<ticks> S:<base>,<link1>,<link2>,<gripper> LIM:<0|1>` — Telemetry update

---

## 5. Calibration Architecture (`gui/calibration.json`)

The desktop GUI (`gui/arm_gui.py`) stores calibration data in `gui/calibration.json`:

1. **Servo Safety Limits & Presets (`servos`):** Channel mapping, `min`/`max` safe degree limits, `home` pose, and gripper `open`/`close` angles.
2. **X-Axis Belt Calibration (`x_axis`):**
   - `zero_ticks` / `zero_mm` and `max_ticks` / `max_mm` (used to calculate `ticks/mm`).
   - Jog PWM, relative step size, and PID gains (`kp`, `ki`, `kd`).
   - Discrete board column steps **`X1`, `X2`, `X3`** (`ticks` + `mm`).
3. **Y-Axis Reach Calibration (`y_axis`):**
   - `zero` and `max` reach (`mm` + `(base, link1, link2)` servo angles).
   - Discrete board row steps **`Y1`, `Y2`, `Y3`**, each with separate **`up` (Hover)** and **`down` (Place)** servo poses.
4. **Special Poses (`poses`) & Cell Overrides (`cell_overrides`):**
   - `home` and `pickup` poses.
   - Optional per-cell fine-tuned overrides keyed `"x,y"` (`"1,1"` through `"3,3"`) with `x_ticks`, `up`, and `down` poses.

---

## 6. Deliverables Tracker

- [x] Hardware, driver, power architecture & Serial protocol design
- [x] Desktop Control & Calibration GUI (`gui/arm_gui.py` + `gui/calibration.json`)
- [x] Arduino Uno firmware (`Code/RoboticArmController/` + `Code/upload.sh`)
- [ ] Bill of Materials (BOM) Excel sheet (`.xlsx`)
- [ ] Engineering Report:
  - [ ] Forward Kinematics (FK) equations & step-by-step derivation
  - [ ] Inverse Kinematics (IK) equations & step-by-step derivation (`(x, y)` → motor degrees; base `(x, y)` coordinate origin TBD)
  - [ ] DC motor PID equation & control block diagram
- [x] Three-block pick-and-place GUI with taught pickup/destination poses and Run All

---

## 7. Open Hardware & Geometry Parameters (TBD)

- [x] DC motor driver (`L298N`, 12V) & Hall encoder (`A` on `D2`, `B` on `D3`, 5V buck) confirmed
- [ ] DC motor rated voltage, stall current, and encoder PPR / gear ratio
- [ ] Timing belt pitch & pulley tooth count (expected `mm/rev`)
- [ ] Acrylic arm link lengths (`L1`, `L2`), shoulder height offset, and gripper offset
- [ ] Base `(x, y)` coordinate frame origin and 3×3 Tic-Tac-Toe board dimensions


## 8. Move-then-Capture Calibration and Startup Home

Manual Control now has **Set Min**, **Set Max**, and **Set Home** beside each servo.
Capture stops motion, waits for the controller's stopped-position telemetry, and records
that commanded angle instead of a slider's unfinished target. The servos do not report
physical position; slipping horns or a stalled joint cannot be detected this way.

1. Upload the updated firmware once with `./Code/upload.sh` (motor power off).
2. Launch `python3 gui/arm_gui.py`, disable Simulation, connect, and wait for settings sync.
3. Enable **Unlock 0°–180° for calibration**, use small nudges, and capture each servo's
   Min/Max before the linkage binds. These individual limits do not prevent every
   possible collision between joints.
4. Move to your preferred rest pose and press **Save All as Home + Save to Arduino**.
   This captures all four servo angles and the GUI Home X coordinate, writes JSON,
   relocks limits, and saves the controller settings after acknowledged commands.
5. Wait for **Saved on PC and Arduino EEPROM**. **Save Limits & Settings** persists
   later edits without replacing the Home pose. Individual Set Home buttons update
   only that servo's Home angle; save afterward to persist them.

EEPROM stores a versioned, checksummed record of servo Min/Max/Home, servo speed,
belt PID, Min/Max PWM, tolerance and ramp. Changed bytes are written only on an
explicit Save, with readback validation. Invalid or incomplete records fall back to
`config.h`. Unlock is temporary and is never stored. Connecting waits for `OK READY`
before syncing the PC profile to Arduino RAM; connecting alone does not write EEPROM.
Settings are sent one at a time after acknowledgements to avoid overflowing the Uno's
serial buffer. Errors/timeouts are shown instead of claiming EEPROM success.

On reset or power-up, the Arduino commands the saved **servo Home** without needing
the PC. Initial motion from an unknown physical position cannot be eased reliably:
these servos have no position feedback to the Uno. The normal speed/acceleration ramp
applies to subsequent moves. The first boot before calibration uses factory angles.

**Belt X remains relative.** There is no automatic belt motion on boot and no saved
absolute encoder position. With no home switch, re-zero at the same physical rail mark
after every reset, including the reset caused by USB connection. The GUI's **Set Current
as X = 0** and **Capture Current as X Max** buttons record calibration references; enter
measured X Max mm in Calibration. Capturing X Max does not add a firmware travel stop.
The serial **HOME** command moves both the belt and arm. In Manual Control,
**Servo Home** sends only a servo pose, while **Return Belt to X = 0** sends only `XGO 0`. The GUI's Home X coordinate is used by its movement workflow.

Additional serial commands:

| Command | Meaning |
| --- | --- |
| `CALIB <0|1>` | Stop motion, enable saved limits (0) or temporary 0°–180° range (1) |
| `LIMITS <idx> <min> <max>` | Set runtime limits for one servo, stop servo motion; no repositioning |
| `SETHOME <b> <l1> <l2> <g>` | Set Home within saved limits; no repositioning |
| `SAVECFG` | Persist settings when idle and locked; `OK SAVECFG` confirms readback |
| `RESETCFG` | Restore and persist factory settings; stops motion without moving to Home |

No downloads or hardware upload were performed during this update. Validation:
Arduino Uno compilation, Python syntax, and an isolated GUI simulation covering
capture, save acknowledgements, JSON round-trip, relocking/clamping, Home and errors.
Physical motion, EEPROM power-cycle behavior and motor tuning still require hardware
validation after uploading.


## 9. Manual Control Fixes (2026-11-24)

- Manual Control opens first. Grid/step calibration is hidden by default; use
  **Show grid and advanced calibration** to access the existing tabs and data.
- Sliders represent requested targets. **Reported** angles show the controller's
  current commanded position, not measured servo feedback. Telemetry no longer
  replaces a pending slider target or interrupts typing an angle.
- Drag targets are sent at most once per 60 ms during movement, plus the final
  target on release. Nudges replace queued drag commands. STOP cancels queued
  slider writes so they cannot restart movement after the stop.
- Firmware retargeting preserves each joint's velocity, with a speed cap, acceleration
  limit and braking near its destination. Changing one joint does not restart another.
  Joints can finish at different times; completion is sent when all have finished.
  Integer degree output remains subject to MG90S mechanical resolution and load.
- **Apply Speed** is now directly on Manual Control. Try 20–25 ms/degree for setup;
  **Save Limits & Settings** persists it. Existing EEPROM records remain compatible.
- **Servo Home** never starts a belt move. Startup behavior remains saved servo Home
  (or factory defaults if no valid record exists). Save a comfortable Home before
  relying on startup; the first physical move still has no position feedback.
- Serial writes have a 250 ms timeout, so a stalled write cannot wait indefinitely.

Validation: Uno firmware compilation; host checks of the real servo class for
retargeting, independent joints, reversal, limits, STOP and completion; isolated GUI
simulation for target/report separation, drag/nudge/STOP ordering, servo-only Home,
speed persistence, capture and hidden tabs; local pseudo-terminal serial timeout;
visual review of Manual Control. No hardware upload or physical motor test was run.


## 10. Three-Block Pick & Place (2026-11-25)

The visible **Pick & Place** tab replaces the X/O board. Manual Control and saved
servo Home remain available. **Show advanced calibration** reveals the existing
axis calibration and tuning controls; it does not hide Pick & Place.

1. Set the same physical X zero after each Arduino reset. Test/save Gripper Open
   and Close in Manual Control. Position the arm at a clear, high travel pose and
   click **Save Current as Travel Pose** in Pick & Place.
2. For each Block 1–3, manually position the belt and joints at its pickup. Capture
   **Save Hover**, then **Save Down**. Each height can have its own belt X.
3. Repeat those two captures at that block's destination. All captures stop motion,
   use the following Arduino-reported angles/count, and automatically save JSON.
4. Start with the arm clear and gripper empty. Confirm the X-reference checkbox,
   then click **Run Block 1/2/3** or **Run All 3 Blocks**.

Each block runs: travel clearance → belt to pickup → open at pickup hover → lower
→ grip → lift → travel clearance → belt to destination → destination hover → lower
→ release → lift → travel clearance. Belt and servo commands are sent separately,
waiting for their completion replies. Grip/release includes a short settling delay.
Run All validates all three blocks before sending the first command. A missing reply,
controller error, connection/mode change, Arduino reset, or STOP aborts the run;
it never advances to a later step after a timeout. Manual movement and teaching
are blocked during playback until STOP or completion.

The new JSON key `pick_place` contains `travel` and `blocks` (`1`, `2`, `3`), with
`pick`/`place`, each containing `up`/`down`. Each capture records X ticks and four
commanded servo angles. Travel ignores its saved X, and playback uses the global
gripper Open preset and configured maximum angle for pickup closing. All required poses start untaught (`null`); no example
board poses are reused. Existing Home, limits, motion settings and legacy cell data
are preserved. Position captures are saved on the PC, while servo Home/limits still
use the existing explicit Arduino EEPROM save. JSON writes replace the file atomically.

Run Block and Run All buttons remain clickable, including with missing poses or
while a routine is active. Clicking validates the data and reports any problem;
an active routine blocks another start. Saved X positions are allowed regardless
of sign or configured X bounds, per the operator's request. Simulation also accepts
negative positions. Missing/invalid poses, servo angles outside current limits,
still block playback. Hover and Down may have different X positions: playback
visits Hover X first, adjusts to Down X while at Hover joint angles, lowers and
grips/releases, lifts to Hover angles, then returns to Hover X. These
checks do not detect obstacles, successful gripping, encoder slips or actual joint
position. Validate taught paths with clearance and monitor the first physical run.
The operator must re-establish the physical X reference each session.

Launch from the workspace root: `python3 coding/gui/arm_gui.py`. No firmware change,
new dependencies or Arduino upload is needed for this feature. Verification uses an
isolated simulation: 13 captures and save/reload, full one- and three-block playback,
missing/invalid-pose checks, completion waits, Stop/error/timeout aborts, manual
interlocks, existing Home persistence, and save-failure rollback. Physical pickup
and placement have not been tested in this session.

Manual Control keyboard nudges: Q/A = Base +/−1°, W/S = Link 1 +/−1°,
E/D = Link 2 +/−1°, R/F = Gripper +/−1°. The corresponding ±1° buttons show
their keys; ±5° mouse buttons remain available. Shortcuts require the Manual
Control or Pick & Place tab, ignore text-entry fields and modified keys, and use the existing
limits and playback interlock. Esc sends emergency STOP. Keyboard behavior was
checked in simulation, including text focus, other tabs and active playback.
Pose changes command Base, Link 1 and Link 2 together; there is no collision
detection or configurable ordering of individual joints within a pose change.

The always-visible encoder monitor requests `STATUS` every 500 ms, including at
rest, and shows GUI X ticks, telemetry freshness, the latest count difference and
time since the last change. Simulation is explicitly marked. No change at rest
does not diagnose an encoder fault; XZERO/count resets can also change the count.
Telemetry older than two seconds is marked stale. Polling pauses during settings
sync and pose capture. This uses the existing firmware and needs no reflash.
The always-visible **Go Home (Servos)** button returns all four servos to their
saved Home angles; belt position is unchanged. Use **Return Belt to X = 0** for
the belt after establishing its physical zero. Home is blocked during playback
and capture. Idle polling, count changes, stale/disconnected display and Home's
target/playback interlock were checked in simulation, without hardware motion.

### X direction convention (2026-11-26)

The operator confirmed manual movement works and only the tick direction needs
reversing. The GUI now uses **Z = Left = decreasing ticks; X = Right = increasing
ticks**. Existing working jog commands are preserved: Z/Left sends positive PWM,
X/Right negative PWM. Only the GUI coordinate convention changes: real serial
`POS X`, XGO/XSTEP targets and arrival/target replies have their signs reversed
at the RobotLink boundary. Step Left is negative in GUI coordinates and Step Right
positive. Simulation uses the same visible convention. Firmware is unchanged by
this correction; no reflash is needed. Earlier physical assumptions from simulated
hardware tests were not a hardware validation.

Saved tick coordinates were negated, backed up as
`coding/gui/calibration.before-gui-x-conversion.json`. Home angles, joint limits
and speed were preserved. X bounds and differing Hover/Down X positions no longer
prevent playback; each recorded X is included in the route.

**Save Home + Zero X + Save to Arduino** captures the stopped position, sends
XZERO and waits for its acknowledgement and zero telemetry before saving Home
with X=0. The standalone Set Current as X=0 follows the same confirmation path.
Saved X positions and the max bound shift by the previous count, preserving
physical locations and the ticks/mm scale. Joint angles remain unchanged except
when explicitly teaching a new Home. Manual movement is blocked during capture
and zero confirmation. Zero must be re-established at the same physical Home
after a reset; encoder counts are not retained through power loss.

Mock serial and simulation checks cover coordinate conversion in both directions,
unchanged jog PWM, right-positive/left-negative telemetry, Home capture/zero/save,
rebasing saved points and failed sends. No physical movement was performed by
these checks; verify signs on the connected arm.

Routine belt moves now allow 60 seconds (formerly 15) for `OK ARRIVED`.
Timeouts still abort and STOP rather than continuing without arrival. The stop
message includes the step, command, expected completion reply and last reported
position; it appears in both tabs' status and the serial log. Serial read failure
clears connected/ready and the connection badge refreshes each poll, preventing
a stale green CONNECTED badge. Exact causes of physical stops require the actual
status/log; the code alone cannot identify which event happened on the arm.

**Belt arrival window:** the saved/default tolerance is now ±20 ticks, previously
±5. Pick & Place exposes a 1–50 tick selector and **Apply & Save**, which saves
the profile and syncs acknowledged settings to Arduino EEPROM. This uses the
existing BELTCFG firmware command; no reflash is required. Firmware completes a
move after three successive 20 ms checks inside the inclusive tolerance window,
with PWM off in the window. Tests against the actual controller code with mocked
Arduino I/O confirmed ±20/50 edges complete for positive and negative targets,
while one tick outside remains moving. GUI simulation checks cover applying,
saving, acknowledged sync and routine/range interlocks. Physical moves were not
tested by these checks. Home and taught poses were preserved.

Every routine closes the gripper to its current configured **Max** immediately
after Pickup Down completes, waits for `OK SERVOS_DONE`, then holds that target
for two seconds before lifting. This currently requests 180° unless the operator
sets a smaller Max. That maximum close target remains in all carry poses until
Destination Down, where the normal Open preset releases the block. The manual
Close preset and saved Home/poses are unchanged. The hold is a commanded position,
not force/grip detection or a motor stall retry. Tests checked all three routines,
both 180° and a reduced 150° maximum, real timer delay and STOP during the hold
in simulation. This GUI change requires no Arduino reflash.

**Keyboard focus and typed pose editing:** An always-visible **Enable Keyboard**
button returns focus from entries/spinboxes to movement controls. Clicking a
non-input control also restores keyboard focus, except while a modal dialog is
open. A status label explains typing/focus, routine, capture/sync or disconnected
pauses. Movement shortcuts still work on Manual and Pick & Place and remain
blocked during routines; Esc stops.

Each of the 12 Pickup/Destination Hover/Down poses and the shared Travel pose has
an **Edit** button. The dialog accepts signed integer X ticks and four integer
joint angles within configured limits; **Save Pose** persists JSON without moving
the arm. Untaught points start from current reported values. Routine gripper
Open/Max behavior still overrides recorded gripper angles, and Travel X remains
unused in playback; the dialog states these rules. Editing is blocked during
playback/capture/sync. Disk failure restores prior data. Tests covered all 13
overrides, reload, real editor Save, validation/rollback and absence of motion
commands, plus keyboard focus recovery and routine interlocks in simulation.
Existing saved positions were not modified by this implementation.

## 11. Left-Switch Startup Homing (2026-11-27)

Wire switch NO to Arduino D8 and COM to Arduino GND. Firmware enables the internal
pull-up: open is HIGH, pressed is LOW. No external switch supply is required.
Every power-up/reset starts belt-only homing, using the same positive jog direction
as the working GUI Z/Left mapping, ramping up to PWM 255. Motor output stops on
contact; three consecutive pressed samples (60 ms) establish X=0. A switch already
pressed at boot is debounced without driving farther left. A missing switch or
unpowered/stalled motor times out after 60 seconds; STOP cancels. Leftward drive
is blocked while the switch is pressed, but rightward escape remains possible.
There is no right/max limit or required X Max for routine playback.

The startup protocol is OK HOMING_X, then OK XHOMED and OK READY only after
success. GUI settings sync waits for READY, so its STOP/CALIB commands do not
interrupt homing. Manual motion is paused during homing. Timeout/cancellation
leaves the controller unready; check wiring/power and retry with **Home Belt Left
to Switch (X = 0)**, which sends XHOME without moving the arm joints. The session
X-reference checkbox is set automatically after successful homing. Startup servo
Home behavior and EEPROM layout are unchanged. **Save Servo Home** now saves only
the arm pose; it no longer resets the belt at an arbitrary carriage position.

Reflash the main firmware and restart the updated GUI. With motor power off,
run `bash coding/Code/upload.sh /dev/ttyACM0` from the project root. Then power the
motor and connect/reset the Arduino to start homing (or retry XHOME if startup
timed out while motor power was off). Opening the serial connection normally
resets the Uno and triggers homing again. Check the first physical homing run.
Existing pose angles and JSON were not changed. Re-teach/check saved pickup and
place X positions once relative to the new fixed switch origin; old arbitrary
zero references cannot be converted without a measured offset.

Validation: Uno firmware compile passed (16838 bytes flash, 632 bytes RAM).
Native tests exercised the real belt controller and full sketch with mocked
Arduino I/O: pin pull-up, working left drive polarity/PWM, immediate stop/debounce,
bounce, already-pressed switch, zeroing, timeout, STOP, left-limit protection,
right escape and the startup/READY protocol. GUI simulation verified that sync
cannot interrupt homing, automatic reference confirmation, retry after timeout,
servo Home without XZERO, and routine planning with unknown X Max. No firmware
upload or physical motor movement was performed by these checks.

## 12. Live Switch Status and X Home Offset (2026-11-27)

The visible **X Calibration & Home** tab and the header show the left switch as
PRESSED / NOT PRESSED, with waiting/disconnected/stale states. The source is the
Arduino's live LIM telemetry, with simulation explicitly marked. Calibration
status stays visible in all tabs: seeking left, switch zero found and moving to
X Home, completed, cancelled or failed.

**X Home** is separate from switch zero and from servo Home. Enter nonnegative
ticks to the right of the switch, or use **Use Current X**, then **Save X Home**.
The same field is available in Manual Control's Home section. Saving changes no
motor target immediately; it syncs XHOMESET and SAVECFG. The new `x_axis.home_ticks`
profile field defaults to 0 without changing existing saved positions. Arduino
stores it in a separate checksummed EEPROM record at address 256, preserving the
original servo/limits/PID record. Older EEPROM data defaults X Home to 0. Factory
reset clears the new offset too.

After switch contact/debounce, firmware zeros the encoder and sends
`OK XZERO_FOUND <controller-target>`, then drives right to the saved X Home using
the normal position controller and arrival tolerance. Only after reaching it does
it send XHOMED and READY. Controls stay locked for both phases. Each phase has a
60-second timeout; position failure reports HOME_POSITION_TIMEOUT. X Home is
stored in controller coordinates (negative right); GUI converts to positive-right
ticks. X=0 remains the switch location. X Home requires no configured X Max.

This feature needs another main firmware upload and GUI restart. Validation:
full sketch with mocked Arduino/EEPROM proved startup ordering, rightward move
after zero, readiness only at X Home, saved offset reload, compatibility with the
old servo record, corrupt/missing offset fallback, and move-to-Home timeout.
GUI simulation checked switch states/freshness, both calibration phases, save/
reload/sync, nonnegative input and retry after error. Uno compilation passed
(17704 bytes program, 646 bytes RAM). Physical movement has not been tested.

## 13. Full-PWM Search and Manual Switch Calibration (2026-11-27)

The operator requested stronger calibration drive. Automatic switch search now
ramps to PWM 255, independent of normal jog/max PWM. The existing Z/Left, X/Right
and encoder coordinate mappings are unchanged, as explicitly requested. Search
uses the same controller sign as Z/Left; native tests verify identical H-bridge
polarity. The reported physical rightward search cannot be identified from the
source alone: check the visible phase and switch state on the installed build.
A rightward move after XZERO_FOUND is the intentional move to saved X Home.

Both modes are available. Automatic startup calibration searches the switch and
then moves to saved X Home. **Manual X Calibration (Z/X)** sends XMANUAL, cancels
automatic motion, and enables manual movement after settings sync. A debounced
switch press sets zero and stops the belt, without moving to X Home. Switch
zeroing also runs during ordinary manual operation, including when the carriage
is stationary. The press is latched until stable release, so holding the switch
does not repeatedly reset the encoder. Left drive is blocked on contact; right
escape remains allowed. A switch interruption of a PID move reports LEFT_LIMIT
instead of pretending the target was reached. Routines still need a confirmed
zero, but no X Max.

XMANUAL is accepted while startup homing is active or after a timeout. The GUI
keeps startup/automatic phase messages distinct from manual calibration and
handles XLIMIT_ZERO telemetry by updating its reference and stopping held jog.
Firmware upload and GUI restart are required. Controller tests cover full PWM,
search/Z polarity agreement, manual cancellation, debounce/one zero per press,
no offset move in manual mode, left blocking/right escape, automatic phases and
timeout. GUI simulation verifies settings acknowledgement, manual switch zero
and automatic X Home arrival. No physical direction test or upload was performed.

## 14. Reverse Automatic Search, PWM 200 (2026-11-27)

Following the operator's report that startup search physically moves right,
automatic switch search now uses the opposite controller polarity (-1) and
ramps to PWM 200. GUI calibration messages show 200. Manual Z/X controls,
encoder signs, saved X Home and normal movement speeds are unchanged.
Manual/PID left-limit protection retains its existing polarity independently
of automatic search; automatic search stops on switch contact in either case.
This supersedes section 13's search direction and PWM 255 description.
Upload the firmware and restart the GUI to use this change. Physical direction
still requires observation on the installed arm; no upload was performed here.

## 15. Start Belt Homing on GUI Connection (2026-11-27)

Arduino setup now leaves the belt idle and announces READY. The GUI Connect
action waits for a PING/PONG handshake (retrying while the Uno boots), syncs
settings including saved X Home, then sends XHOME once. This also works when
serial connection does not reset the board. Search remains reversed at PWM 200;
switch zero and the following move to saved X Home are unchanged. Servo startup
behavior is unchanged. STOP, disconnection, simulation mode changes and settings
errors cancel pending connection homing. No physical upload was performed.

## 16. Reverse Manual Movement and Tick Sign Together (2026-11-27)

Operator requested the opposite Z/X movement and opposite encoder tick sign,
while retaining the current physical calibration direction. INVERT_MOTOR and
INVERT_ENCODER both change from 1 to 0, keeping PID feedback polarity consistent
and reversing jog, step and routine movement together. HOME_SEEK_DIRECTION
changes from -1 to +1 to cancel the motor reversal for switch search only:
the search H-bridge polarity and PWM 200 remain unchanged. GUI labels remain
Z/Left and X/Right, and its coordinate conversion is unchanged. Existing saved
positions were not rewritten; recheck/reteach their X ticks after recalibration.
Firmware upload is required. Physical movement has not been tested here.
