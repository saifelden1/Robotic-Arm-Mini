#!/usr/bin/env python3
"""Desktop GUI for controlling and calibrating the 4-DOF robotic arm and belt axis."""

from __future__ import annotations

import copy
import datetime
import json
import math
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

try:
    import serial
    import serial.tools.list_ports

    HAS_PYSERIAL = True
except ImportError:
    serial = None
    HAS_PYSERIAL = False


SERVO_NAMES = ("base", "link1", "link2", "gripper")
SERVO_KEYS = {"base": ("a", "q"), "link1": ("s", "w"),
              "link2": ("d", "e"), "gripper": ("f", "r")}


def speed_percent_to_ms(value) -> int:
    """Map the speed setting onto the firmware's existing 60..1 ms/degree range."""
    percent = float(value)
    if not math.isfinite(percent) or not 0 <= percent <= 100:
        raise ValueError("Enter a servo speed percentage from 0 to 100.")
    return round(60 - percent * 59 / 100)


def speed_ms_to_percent(value) -> int:
    return round((60 - max(1, min(60, int(value)))) * 100 / 59)


def reverse_x_message(line: str) -> str:
    """Convert signed X coordinates between controller and GUI conventions."""
    parts = line.split()
    try:
        if len(parts) == 2 and parts[0].upper() in {"XGO", "XSTEP", "XHOMESET"}:
            parts[1] = str(-int(parts[1]))
        elif len(parts) == 3 and parts[:2] in (["OK", "ARRIVED"], ["OK", "XGO"], ["OK", "XSTEP"], ["OK", "XZERO_FOUND"]):
            parts[2] = str(-int(parts[2]))
        elif parts and parts[0] == "POS":
            parts = [f"X:{-int(p[2:])}" if p.startswith("X:") else p for p in parts]
        else:
            return line
    except ValueError:
        return line
    return " ".join(parts)


def shift_saved_x(data: dict, offset: int) -> None:
    """Rebase taught coordinates when the current physical location becomes zero."""
    axis = data["x_axis"]
    span = axis["max_ticks"] - axis["zero_ticks"]
    if span:
        mm_per_tick = abs((axis["max_mm"] - axis["zero_mm"]) / span)
        axis["max_mm"] = (axis["max_ticks"] - offset) * mm_per_tick
    data["x_axis"]["max_ticks"] -= offset
    data["x_axis"]["zero_ticks"] = 0
    data["x_axis"]["zero_mm"] = 0.0
    for step in data["x_axis"].get("steps", {}).values():
        step["ticks"] -= offset

    def shift(node):
        if isinstance(node, dict):
            if "x_ticks" in node:
                node["x_ticks"] -= offset
            for child in node.values():
                shift(child)
    for key in ("poses", "pick_place", "cell_overrides"):
        shift(data.get(key))


SERVO_LABELS = {
    "base": "Base",
    "link1": "Link 1",
    "link2": "Link 2",
    "gripper": "Gripper",
}
DEFAULT_CALIBRATION = {
    "servos": {
        "base": {"channel": 0, "min": 0, "max": 180, "home": 90},
        "link1": {"channel": 1, "min": 0, "max": 180, "home": 90},
        "link2": {"channel": 2, "min": 0, "max": 180, "home": 90},
        "gripper": {"channel": 3, "min": 0, "max": 180, "home": 40, "open": 40, "close": 100},
    },
    "x_axis": {
        "zero_ticks": 0,
        "zero_mm": 0.0,
        "home_ticks": 0,
        "home_pwm": 200,
        "max_ticks": 3000,
        "max_mm": 300.0,
        "jog_pwm": 140,
        "step_ticks": 50,
        "pid": {"kp": 1.2, "ki": 0.05, "kd": 0.15},
        "steps": {
            "1": {"ticks": 0, "mm": 0.0},
            "2": {"ticks": 1500, "mm": 150.0},
            "3": {"ticks": 3000, "mm": 300.0},
        },
    },
    "y_axis": {
        "zero": {"mm": 0.0, "base": 90, "link1": 120, "link2": 65},
        "max": {"mm": 150.0, "base": 90, "link1": 60, "link2": 125},
        "steps": {
            "1": {
                "mm": 0.0,
                "up": {"base": 90, "link1": 125, "link2": 75},
                "down": {"base": 90, "link1": 120, "link2": 65},
            },
            "2": {
                "mm": 75.0,
                "up": {"base": 90, "link1": 95, "link2": 100},
                "down": {"base": 90, "link1": 90, "link2": 95},
            },
            "3": {
                "mm": 150.0,
                "up": {"base": 90, "link1": 65, "link2": 130},
                "down": {"base": 90, "link1": 60, "link2": 125},
            },
        },
    },
    "poses": {
        "home": {"x_ticks": 0, "base": 90, "link1": 90, "link2": 90, "gripper": 40},
        "pickup": {"x_ticks": 0, "base": 45, "link1": 100, "link2": 80, "gripper": 40},
    },
    "motion": {
        "servo_ms_per_deg": 15,
        "belt_min_pwm": 85,
        "belt_max_pwm": 180,
        "belt_tol_ticks": 20,
        "belt_ramp_step": 18,
    },
    "cell_overrides": {},
    "pick_place": {
        "travel": None,
        "blocks": {str(i): {"pick": {"up": None, "down": None},
                            "place": {"up": None, "down": None}} for i in (1, 2, 3)},
    },
}


def _deep_merge(base: dict, override: dict) -> dict:
    """Recursively merge override dictionary onto a copy of base."""
    merged = copy.deepcopy(base)
    for key, val in override.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = copy.deepcopy(val)
    return merged


class CalibrationStore:
    """Manages arm/belt calibration limits, axis mapping, step presets, and JSON persistence."""

    def __init__(self, path: Path | str | None = None) -> None:
        self.path = Path(path) if path else Path(__file__).resolve().parent / "calibration.json"
        self.data: dict = copy.deepcopy(DEFAULT_CALIBRATION)
        self.load()

    def load(self, path: Path | str | None = None) -> dict:
        """Load calibration JSON from disk, falling back to defaults for missing keys."""
        target = Path(path) if path else self.path
        if target.exists():
            with target.open("r", encoding="utf-8") as fh:
                loaded = json.load(fh)
            if not isinstance(loaded, dict):
                raise ValueError("Calibration JSON root must be an object.")
            overrides = loaded.get("cell_overrides", {})
            self.data = _deep_merge(DEFAULT_CALIBRATION, loaded)
            if isinstance(overrides, dict):
                self.data["cell_overrides"] = copy.deepcopy(overrides)
        else:
            self.data = copy.deepcopy(DEFAULT_CALIBRATION)
        return self.data

    def save(self, path: Path | str | None = None) -> Path:
        """Persist calibration dictionary to JSON."""
        target = Path(path) if path else self.path
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(f".{target.name}.tmp")
        try:
            with temporary.open("w", encoding="utf-8") as fh:
                json.dump(self.data, fh, indent=2)
                fh.write("\n")
            temporary.replace(target)
        finally:
            temporary.unlink(missing_ok=True)
        return target

    def reset_defaults(self) -> dict:
        """Restore default calibration profile in memory."""
        self.data = copy.deepcopy(DEFAULT_CALIBRATION)
        return self.data

    def clamp_servo(self, name: str, deg: float | int) -> int:
        """Clamp a servo angle (degrees) within configured safe min/max bounds."""
        cfg = self.data["servos"][name]
        lo = int(cfg["min"])
        hi = int(cfg["max"])
        if lo > hi:
            lo, hi = hi, lo
        return max(lo, min(hi, int(round(deg))))

    def ticks_per_mm(self) -> float:
        """Positive GUI X ticks and millimeters increase together; zero spans use 1.0."""
        x = self.data["x_axis"]
        mm_span = float(x["max_mm"]) - float(x["zero_mm"])
        if abs(mm_span) < 1e-9:
            return 1.0
        tick_span = float(x["max_ticks"]) - float(x["zero_ticks"])
        if abs(tick_span) < 1e-9:
            return 1.0
        return abs(tick_span / mm_span)

    def mm_to_ticks(self, mm: float) -> int:
        """Convert an X-axis position in mm to encoder ticks."""
        x = self.data["x_axis"]
        return int(round(float(x["zero_ticks"]) + (float(mm) - float(x["zero_mm"])) * self.ticks_per_mm()))

    def ticks_to_mm(self, ticks: int | float) -> float:
        """Convert an X-axis encoder tick count to millimeters."""
        x = self.data["x_axis"]
        scale = self.ticks_per_mm()
        return float(x["zero_mm"]) + (float(ticks) - float(x["zero_ticks"])) / scale

    def auto_space_x_steps(self) -> None:
        """Evenly distribute discrete steps X1, X2, X3 from X Zero through X Max."""
        x = self.data["x_axis"]
        z_t, m_t = int(x["zero_ticks"]), int(x["max_ticks"])
        z_m, m_m = float(x["zero_mm"]), float(x["max_mm"])
        for idx, frac in (("1", 0.0), ("2", 0.5), ("3", 1.0)):
            x["steps"][idx] = {
                "ticks": int(round(z_t + frac * (m_t - z_t))),
                "mm": round(z_m + frac * (m_m - z_m), 2),
            }

    def auto_space_y_steps(self, up_offset_l1: int = 8, up_offset_l2: int = 8) -> None:
        """Evenly interpolate Y1, Y2, Y3 Up/Down poses from Y Zero through Y Max."""
        y = self.data["y_axis"]
        z, m = y["zero"], y["max"]
        for idx, frac in (("1", 0.0), ("2", 0.5), ("3", 1.0)):
            mm = round(float(z["mm"]) + frac * (float(m["mm"]) - float(z["mm"])), 2)
            down = {
                "base": self.clamp_servo("base", z["base"] + frac * (m["base"] - z["base"])),
                "link1": self.clamp_servo("link1", z["link1"] + frac * (m["link1"] - z["link1"])),
                "link2": self.clamp_servo("link2", z["link2"] + frac * (m["link2"] - z["link2"])),
            }
            up = {
                "base": down["base"],
                "link1": self.clamp_servo("link1", down["link1"] + up_offset_l1),
                "link2": self.clamp_servo("link2", down["link2"] + up_offset_l2),
            }
            y["steps"][idx] = {"mm": mm, "up": up, "down": down}

    def interpolate_y_pose(self, y_mm: float) -> dict[str, int]:
        """Linearly interpolate (base, link1, link2) between Y Zero and Y Max."""
        y = self.data["y_axis"]
        z, m = y["zero"], y["max"]
        span = float(m["mm"]) - float(z["mm"])
        if abs(span) < 1e-9:
            t = 0.0
        else:
            t = max(0.0, min(1.0, (float(y_mm) - float(z["mm"])) / span))
        return {
            "base": self.clamp_servo("base", z["base"] + t * (m["base"] - z["base"])),
            "link1": self.clamp_servo("link1", z["link1"] + t * (m["link1"] - z["link1"])),
            "link2": self.clamp_servo("link2", z["link2"] + t * (m["link2"] - z["link2"])),
        }

def build_pick_place_sequence(
    cal: CalibrationStore, block_ids: list[int], current_gripper: int
) -> list[dict]:
    """Validate every taught point before building any pick/place movement."""
    profile = cal.data.get("pick_place")
    if not isinstance(profile, dict):
        raise ValueError("Teach the travel pose and pickup/destination poses first.")
    if not block_ids or any(i not in (1, 2, 3) for i in block_ids):
        raise ValueError("Choose Block 1, 2 or 3.")

    def angle(name: str, value) -> int:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or int(value) != value:
            raise ValueError(f"{SERVO_LABELS[name]} requires a whole-number angle.")
        cfg = cal.data["servos"][name]
        if not int(cfg["min"]) <= value <= int(cfg["max"]):
            raise ValueError(f"A saved {SERVO_LABELS[name]} angle is outside its current limits. Re-teach the pose.")
        return int(value)

    def pose(raw, label: str, with_x: bool = True) -> dict:
        if not isinstance(raw, dict) or any(n not in raw for n in SERVO_NAMES[:3]):
            raise ValueError(f"Teach {label} first.")
        result = {n: angle(n, raw[n]) for n in SERVO_NAMES[:3]}
        if with_x:
            x = raw.get("x_ticks")
            if isinstance(x, bool) or not isinstance(x, int):
                raise ValueError(f"{label} needs a saved encoder position.")
            result["x_ticks"] = x
        return result

    travel = pose(profile.get("travel"), "the shared travel-clearance pose", False)
    opened = angle("gripper", cal.data["servos"]["gripper"]["open"])
    closed = angle("gripper", cal.data["servos"]["gripper"]["max"])
    held = angle("gripper", current_gripper)
    if opened == closed:
        raise ValueError("Gripper Open must differ from its maximum pickup-close angle.")
    prepared = []
    blocks = profile.get("blocks", {})
    if not isinstance(blocks, dict):
        raise ValueError("The saved block profile is invalid.")
    for number in block_ids:
        block = blocks.get(str(number), {})
        if not isinstance(block, dict):
            raise ValueError(f"Teach Block {number} first.")
        endpoints = {}
        for endpoint in ("pick", "place"):
            raw = block.get(endpoint, {})
            if not isinstance(raw, dict):
                raise ValueError(f"Teach Block {number} {endpoint} first.")
            up = pose(raw.get("up"), f"Block {number} {endpoint} Hover")
            down = pose(raw.get("down"), f"Block {number} {endpoint} Down")
            endpoints[endpoint] = (up, down)
        prepared.append((number, endpoints))

    servo_timeout = int(180 * int(cal.data["motion"]["servo_ms_per_deg"]) + 3000)
    steps = []

    def servo(label: str, target: dict, gripper: int) -> None:
        steps.append({"label": label,
                      "cmds": [f"S {target['base']} {target['link1']} {target['link2']} {gripper}"],
                      "wait_for": "OK SERVOS_DONE", "timeout_ms": servo_timeout, "settle_ms": 250})

    def belt(label: str, ticks: int) -> None:
        steps.append({"label": label, "cmds": [f"XGO {ticks}"],
                      "wait_for": "OK ARRIVED", "timeout_ms": 60000, "settle_ms": 250})

    def grip(label: str, target: int, hold_ms: int = 400) -> None:
        steps.append({"label": label, "cmds": [f"J 3 {target}"],
                      "wait_for": "OK SERVOS_DONE", "timeout_ms": servo_timeout, "settle_ms": hold_ms})

    for number, endpoints in prepared:
        pick_up, pick_down = endpoints["pick"]
        place_up, place_down = endpoints["place"]
        prefix = f"Block {number}: "
        servo(prefix + "move to travel clearance", travel, held)
        belt(prefix + "belt to pickup hover", pick_up["x_ticks"])
        servo(prefix + "pickup hover, open gripper", pick_up, opened)
        if pick_up["x_ticks"] != pick_down["x_ticks"]:
            belt(prefix + "belt to pickup down X at hover height", pick_down["x_ticks"])
        servo(prefix + "lower to pick", pick_down, opened)
        grip(prefix + f"close gripper to maximum {closed}° and hold 1 second", closed, 1000)
        servo(prefix + "lift from pickup", pick_up, closed)
        if pick_up["x_ticks"] != pick_down["x_ticks"]:
            belt(prefix + "belt back to pickup hover X", pick_up["x_ticks"])
        servo(prefix + "travel clearance with block", travel, closed)
        belt(prefix + "belt to destination hover", place_up["x_ticks"])
        servo(prefix + "destination hover", place_up, closed)
        if place_up["x_ticks"] != place_down["x_ticks"]:
            belt(prefix + "belt to destination down X at hover height", place_down["x_ticks"])
        servo(prefix + "lower to place", place_down, closed)
        grip(prefix + "release block", opened)
        servo(prefix + "lift from destination", place_up, opened)
        if place_up["x_ticks"] != place_down["x_ticks"]:
            belt(prefix + "belt back to destination hover X", place_up["x_ticks"])
        servo(prefix + "return to travel clearance", travel, opened)
        held = opened
    return steps




class RobotLink:
    """Thread-safe Serial + Simulation link implementing the Arduino ASCII protocol."""

    def __init__(self) -> None:
        self._ser = None
        self._reader_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._msg_queue: queue.Queue[tuple[str, str]] = queue.Queue()
        self._lock = threading.Lock()

        self.simulation = True
        self.connected = False
        self.belt_busy = False
        self.servo_busy = False
        self.ready = False
        self.homing = False
        self.configuring = False

        # Simulated controller state
        self._sim_home = [90, 90, 90, 40]
        self._sim_home_x = 0
        self._sim_home_pwm = 200
        self._sim_manual_zero_pending = False
        self._sim_limits = [[0, 180] for _ in SERVO_NAMES]
        self._sim_calibrating = False
        self._sim_saved = None
        self._sim_servos = [90, 90, 90, 40]
        self._sim_x_ticks = 0.0
        self._sim_target_x: int | None = None
        self._sim_jog_pwm = 0
        self._sim_pid = (1.2, 0.05, 0.15)
        self._sim_motion = (15, 85, 180, 5, 18)

    @staticmethod
    def list_ports() -> list[str]:
        """Return available serial port device names."""
        if not HAS_PYSERIAL:
            return []
        return [p.device for p in serial.tools.list_ports.comports()]

    def set_simulation(self, enabled: bool) -> None:
        """Enable or disable offline Arduino simulation mode."""
        if enabled and self.connected:
            self.disconnect()
        self.simulation = bool(enabled)
        mode_text = "Simulation mode enabled." if self.simulation else "Simulation mode disabled."
        self._msg_queue.put(("SYS", mode_text))

    def connect(self, port: str, baud: int = 115200) -> None:
        """Open a serial connection to the Arduino Uno and start reader thread."""
        if not HAS_PYSERIAL:
            raise RuntimeError("pyserial is not installed; install pyserial or use Simulation mode.")
        if not port:
            raise ValueError("No serial port selected.")
        self.disconnect()
        self.simulation = False
        self._ser = serial.Serial(port, int(baud), timeout=0.1, write_timeout=0.25)
        time.sleep(0.2)
        self._stop_event.clear()
        self.connected = True
        self._reader_thread = threading.Thread(target=self._read_loop, daemon=True)
        self._reader_thread.start()
        self._msg_queue.put(("SYS", f"Connected to {port} @ {baud} baud."))

    def disconnect(self) -> None:
        """Close the serial port cleanly."""
        self.ready = False
        self.homing = False
        self.belt_busy = False
        self.servo_busy = False
        self._stop_event.set()
        if self._reader_thread and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        self._reader_thread = None
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
        if self.connected:
            self.connected = False
            self._msg_queue.put(("SYS", "Disconnected from serial port."))

    def _read_loop(self) -> None:
        while not self._stop_event.is_set():
            ser = self._ser
            if ser is None:
                break
            try:
                raw = ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self._msg_queue.put(("RX", reverse_x_message(line)))
            except Exception as exc:
                if not self._stop_event.is_set():
                    self.connected = self.ready = False
                    self.homing = False
                    self.belt_busy = self.servo_busy = False
                    self._msg_queue.put(("SYS", f"Serial read error: {exc}"))
                break

    def _note_sent(self, cmd: str) -> None:
        parts = cmd.split()
        op = parts[0].upper()
        if op in {"S", "J"}:
            self.servo_busy = True
        if op in {"XGO", "XSTEP", "HOME", "XHOME"}:
            self.belt_busy = True
        if op in {"XHOME", "HOME"}:
            self.homing = True
            self.ready = False
        if op == "HOME":
            self.servo_busy = True
        if op == "JOG" and len(parts) == 2:
            try:
                self.belt_busy = float(parts[1]) != 0
            except ValueError:
                pass
        if op == "STOP":
            self.belt_busy = self.servo_busy = False

    def send(self, cmd: str, *, settings: bool = False) -> bool:
        """Return whether a command was sent; completion still requires an RX reply."""
        clean = cmd.strip()
        if not clean:
            return False
        if self.configuring and not settings and clean.split()[0].upper() not in {"STOP", "STATUS"}:
            self._msg_queue.put(("SYS", "Wait for settings sync to finish before moving."))
            return False
        self._msg_queue.put(("TX", clean))
        if self.simulation:
            # Jog PWM preserves the real motor wiring; simulated X uses GUI coordinates.
            parts = clean.split()
            sim_command = clean
            if len(parts) == 2 and parts[0].upper() == "JOG":
                try:
                    sim_command = f"JOG {-int(parts[1])}"
                except ValueError:
                    pass
            self._handle_sim_command(sim_command)
            self._note_sent(clean)
            return True
        if not self.ready and clean.split()[0].upper() not in {"STOP", "PING", "STATUS", "XHOME", "XMANUAL"}:
            self._msg_queue.put(("SYS", "Waiting for Arduino OK READY; command not sent."))
            return False
        with self._lock:
            if not self.connected or self._ser is None:
                self._msg_queue.put(("SYS", "Not connected (enable Simulate or Connect to Arduino)."))
                return False
            try:
                payload = (reverse_x_message(clean) + "\n").encode("ascii", errors="ignore")
                if self._ser.write(payload) != len(payload):
                    raise OSError("Incomplete serial write")
            except Exception as exc:
                self._msg_queue.put(("SYS", f"Serial write error: {exc}"))
            else:
                self._note_sent(clean)
                return True
        self.disconnect()
        return False

    def poll_messages(self) -> list[tuple[str, str]]:
        """Drain all pending log/telemetry messages for the UI thread."""
        items: list[tuple[str, str]] = []
        while True:
            try:
                items.append(self._msg_queue.get_nowait())
            except queue.Empty:
                break
        return items

    def _emit_sim_pos(self) -> None:
        x_int = int(round(self._sim_x_ticks))
        lim = 1 if x_int <= 0 else 0
        b, l1, l2, g = self._sim_servos
        self._msg_queue.put(("RX", f"POS X:{x_int} S:{b},{l1},{l2},{g} LIM:{lim}"))

    def _handle_sim_command(self, cmd: str) -> None:
        parts = cmd.split()
        op = parts[0].upper()

        if op == "PING":
            self._msg_queue.put(("RX", "PONG"))
        elif op == "STOP":
            self._sim_jog_pwm = 0
            self._sim_target_x = None
            self._msg_queue.put(("RX", "OK STOPPED"))
            self._emit_sim_pos()
        elif op in {"CALIB", "LIMITS", "SETHOME", "XHOMESET", "XHOMEPWM", "SAVECFG", "RESETCFG"}:
            try:
                if op == "CALIB" and len(parts) == 2:
                    enabled = int(parts[1])
                    if enabled not in (0, 1):
                        raise ValueError("BAD_CALIB")
                    self._sim_calibrating = bool(enabled)
                    self._sim_jog_pwm = 0
                    self._sim_target_x = None
                elif op == "LIMITS" and len(parts) == 4:
                    idx, lo, hi = map(int, parts[1:])
                    if not (0 <= idx < 4 and 0 <= lo <= hi <= 180):
                        raise ValueError("BAD_LIMITS")
                    self._sim_limits[idx] = [lo, hi]
                elif op == "SETHOME" and len(parts) == 5:
                    home = list(map(int, parts[1:]))
                    if any(not lo <= deg <= hi for deg, (lo, hi) in zip(home, self._sim_limits)):
                        raise ValueError("HOME_LIMITS")
                    self._sim_home = home
                elif op == "XHOMEPWM" and len(parts) == 2:
                    pwm = int(parts[1])
                    if not 1 <= pwm <= 255:
                        raise ValueError("BAD_HOME_PWM")
                    self._sim_home_pwm = pwm
                elif op == "XHOMESET" and len(parts) == 2:
                    self._sim_home_x = int(parts[1])
                    if self._sim_home_x < 0:
                        raise ValueError("BAD_XHOME")
                elif op == "SAVECFG" and len(parts) == 1:
                    if self._sim_calibrating:
                        raise ValueError("SAVE_CONFIG")
                    self._sim_saved = copy.deepcopy((self._sim_limits, self._sim_home,
                                                    self._sim_pid, self._sim_motion, self._sim_home_pwm))
                elif op == "RESETCFG" and len(parts) == 1:
                    self._sim_home_pwm = 200
                    self._sim_home_x = 0
                    self._sim_limits = [[0, 180] for _ in SERVO_NAMES]
                    self._sim_home = [90, 90, 90, 40]
                    self._sim_calibrating = False
                    self._sim_pid = (1.2, 0.05, 0.15)
                    self._sim_motion = (15, 85, 180, 5, 18)
                    self._sim_saved = copy.deepcopy((self._sim_limits, self._sim_home,
                                                    self._sim_pid, self._sim_motion, self._sim_home_pwm))
                else:
                    raise ValueError("BAD_CONFIG_ARGS")
            except ValueError as exc:
                self._msg_queue.put(("RX", f"ERR {exc}"))
                return
            self._msg_queue.put(("RX", f"OK {op}"))
        elif op == "S" and len(parts) == 5:
            try:
                self._sim_servos = [int(float(parts[i])) for i in range(1, 5)]
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_SERVO_ARGS"))
                return
            self._sim_servos = [self._sim_clamp(i, deg) for i, deg in enumerate(self._sim_servos)]
            self._msg_queue.put(("RX", "OK SERVOS"))
            self._msg_queue.put(("RX", "OK SERVOS_DONE"))
            self._emit_sim_pos()
        elif op == "J" and len(parts) == 3:
            try:
                idx = int(parts[1])
                deg = int(float(parts[2]))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_J_ARGS"))
                return
            if not (0 <= idx <= 3):
                self._msg_queue.put(("RX", "ERR SERVO_INDEX"))
                return
            self._sim_servos[idx] = self._sim_clamp(idx, deg)
            self._msg_queue.put(("RX", f"OK J {idx} {deg}"))
            self._msg_queue.put(("RX", "OK SERVOS_DONE"))
            self._emit_sim_pos()
        elif op == "JOG" and len(parts) == 2:
            try:
                pwm = max(-255, min(255, int(float(parts[1]))))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_PWM"))
                return
            self._sim_target_x = None
            self._sim_jog_pwm = pwm
            self._msg_queue.put(("RX", f"OK JOG {pwm}"))
            if pwm == 0:
                self._emit_sim_pos()
        elif op == "XGO" and len(parts) == 2:
            try:
                target = int(round(float(parts[1])))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_XGO"))
                return
            self._sim_jog_pwm = 0
            self._sim_target_x = target
            self._msg_queue.put(("RX", f"OK XGO {self._sim_target_x}"))
        elif op == "XSTEP" and len(parts) == 2:
            try:
                delta = int(round(float(parts[1])))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_XSTEP"))
                return
            self._sim_jog_pwm = 0
            self._sim_target_x = int(round(self._sim_x_ticks)) + delta
            self._msg_queue.put(("RX", f"OK XSTEP {delta}"))
        elif op == "XMANUAL":
            self._sim_jog_pwm = 0
            self._sim_target_x = None
            self._sim_manual_zero_pending = True
            self._msg_queue.put(("RX", "OK XMANUAL"))
            self._msg_queue.put(("RX", "OK READY"))
            self._emit_sim_pos()
        elif op in {"XHOME", "HOME"}:
            self._sim_manual_zero_pending = False
            self._sim_jog_pwm = 0
            self._sim_target_x = None
            self._sim_x_ticks = 0.0
            self._msg_queue.put(("RX", "OK HOMING_X"))
            self._msg_queue.put(("RX", f"OK XZERO_FOUND {self._sim_home_x}"))
            self._sim_x_ticks = float(self._sim_home_x)
            self._msg_queue.put(("RX", "OK XHOMED"))
            self._msg_queue.put(("RX", "OK READY"))
            if op == "HOME":
                self._sim_servos = self._sim_home.copy()
                self._msg_queue.put(("RX", "OK SERVOS_DONE"))
            self._emit_sim_pos()
        elif op == "XZERO":
            self._sim_jog_pwm = 0
            self._sim_target_x = None
            self._sim_x_ticks = 0.0
            self._msg_queue.put(("RX", "OK XZERO"))
            self._emit_sim_pos()
        elif op == "PID" and len(parts) == 4:
            try:
                self._sim_pid = (float(parts[1]), float(parts[2]), float(parts[3]))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_PID"))
                return
            self._msg_queue.put(("RX", f"OK PID {self._sim_pid[0]} {self._sim_pid[1]} {self._sim_pid[2]}"))
        elif op == "BELTCFG" and len(parts) == 5:
            try:
                mn, mx, tol, ramp = (int(float(parts[i])) for i in range(1, 5))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_BELTCFG"))
                return
            self._sim_motion = (self._sim_motion[0], mn, mx, tol, ramp)
            self._msg_queue.put(("RX", f"OK BELTCFG {mn} {mx} {tol} {ramp}"))
        elif op == "SMOOTH" and len(parts) == 2:
            try:
                ms = max(1, min(60, int(float(parts[1]))))
            except ValueError:
                self._msg_queue.put(("RX", "ERR BAD_SMOOTH"))
                return
            self._sim_motion = (ms, *self._sim_motion[1:])
            self._msg_queue.put(("RX", f"OK SMOOTH {ms}"))
        elif op == "STATUS":
            self._emit_sim_pos()
        else:
            self._msg_queue.put(("RX", f"ERR UNKNOWN_CMD {op}"))

    def _sim_clamp(self, idx: int, deg: int) -> int:
        lo, hi = (0, 180) if self._sim_calibrating else self._sim_limits[idx]
        return max(lo, min(hi, deg))

    def tick_simulation(self) -> None:
        """Advance simulated belt motion by one 50 ms step and emit telemetry while moving."""
        if not self.simulation:
            return
        moved = False
        if self._sim_jog_pwm != 0:
            step = (self._sim_jog_pwm / 255.0) * 20.0
            next_x = self._sim_x_ticks + step
            if abs(next_x - self._sim_x_ticks) > 1e-6:
                self._sim_x_ticks = next_x
                moved = True
        elif self._sim_target_x is not None:
            diff = self._sim_target_x - self._sim_x_ticks
            if abs(diff) <= 18.0:
                self._sim_x_ticks = float(self._sim_target_x)
                self._sim_target_x = None
                self._msg_queue.put(("RX", f"OK ARRIVED {int(self._sim_x_ticks)}"))
                moved = True
            else:
                step = max(-45.0, min(45.0, diff * 0.25))
                if abs(step) < 6.0:
                    step = 6.0 if diff > 0 else -6.0
                self._sim_x_ticks += step
                moved = True

        if moved:
            self._emit_sim_pos()
        if self._sim_manual_zero_pending and self._sim_x_ticks <= 0:
            self._sim_manual_zero_pending = False
            self._sim_x_ticks = 0.0
            self._sim_jog_pwm = 0
            self._sim_target_x = None
            self._msg_queue.put(("RX", "OK XLIMIT_ZERO"))
            self._emit_sim_pos()


class RoboticArmGUI:
    """Manual control, three-block pick and place, and arm/belt calibration."""

    def __init__(self, root: tk.Tk, cal_path: Path | str | None = None) -> None:
        self.root = root
        self.root.title("Robotic Arm — Pick & Place, Manual Control and Calibration")
        self.root.geometry("1160x820")
        self.root.minsize(980, 680)
        self.root.configure(bg="#f4f6f9")

        self._configure_styles()

        self.cal = CalibrationStore(cal_path)
        self.link = RobotLink()
        self.belt_tol_var = tk.StringVar(value=str(self.cal.data["motion"]["belt_tol_ticks"]))
        self.keyboard_status_var = tk.StringVar(value="Click Enable Keyboard to use movement keys.")
        self._switch_home_confirmed = False
        self._home_on_connect = False
        self._connect_ping_pending = False
        self._connect_ping_time = 0.0
        self.x_home_var = tk.StringVar(value=str(self.cal.data["x_axis"]["home_ticks"]))
        self.home_pwm_var = tk.StringVar(value=str(self.cal.data["x_axis"]["home_pwm"]))
        self.switch_status_var = tk.StringVar(value="Left switch: waiting for telemetry")
        self.x_cal_status_var = tk.StringVar(value="X calibration: waiting for controller")
        self._switch_last_rx = None
        self._switch_pressed = False

        self._updating_ui = False
        self._slider_after_id: dict[str, str | None] = {s: None for s in SERVO_NAMES}
        self._pending_servo_targets: dict[str, int] = {}
        self._dragging_servos: set[str] = set()
        self._editing_servo_entries: set[str] = set()
        self.reported_servo_angles = {n: int(self.cal.data["servos"][n]["home"]) for n in SERVO_NAMES}
        self.reported_servo_vars = {n: tk.StringVar(value=f"Reported: {a}°") for n, a in self.reported_servo_angles.items()}
        self.servo_speed_var = tk.StringVar(value=str(speed_ms_to_percent(self.cal.data["motion"]["servo_ms_per_deg"])))
        self.advanced_var = tk.BooleanVar(value=False)
        self._poll_after_id: str | None = None
        self._seq_after_id: str | None = None
        self._seq_steps: list[dict] = []
        self._seq_index = 0
        self._seq_waiting_for: str | None = None
        self._seq_settle_ms = 180
        self._console_expanded = False
        self._console_lines = 0
        self.calibration_unlocked = tk.BooleanVar(value=False)
        self.manual_status_var = tk.StringVar(value="Move a servo, then capture Min, Max or Home. Save to keep your settings.")
        self.servo_home_labels = {name: tk.StringVar() for name in SERVO_NAMES}
        self._cfg_commands: list[tuple[str, str]] = []
        self._cfg_expected: str | None = None
        self._cfg_after_id: str | None = None
        self._cfg_persist = False
        self._capture_callback = None
        self._capture_stopped = False
        self._capture_after_id = None

        self.servo_vars = {
            name: tk.IntVar(value=int(self.cal.data["servos"][name]["home"])) for name in SERVO_NAMES
        }
        self.servo_min_vars = {
            name: tk.IntVar(value=int(self.cal.data["servos"][name]["min"])) for name in SERVO_NAMES
        }
        self.servo_max_vars = {
            name: tk.IntVar(value=int(self.cal.data["servos"][name]["max"])) for name in SERVO_NAMES
        }
        self.servo_entry_vars = {
            name: tk.StringVar(value=str(self.servo_vars[name].get())) for name in SERVO_NAMES
        }
        self.servo_scales: dict[str, ttk.Scale] = {}

        self.x_ticks = 0
        self.x_ticks_var = tk.StringVar(value="0")
        self.x_mm_var = tk.StringVar(value="0.0 mm")

        self.live_x_var = tk.StringVar()
        self.live_servos_var = tk.StringVar()
        self.live_state_var = tk.StringVar(value="Idle")
        self.encoder_status_var = tk.StringVar(value="Encoder: waiting for telemetry")
        self._encoder_last_rx = None
        self._encoder_last_count = None
        self._encoder_last_change = None
        self._encoder_delta = 0
        self._last_status_request = 0.0
        self._jog_held = False
        self._belt_key = None
        self._belt_release_after = None

        self._build_top_bar()
        self._build_status_strip()
        self._build_notebook()
        self._build_console()
        self._sync_ui_from_calibration()
        self._update_live_status_strip()
        self._refresh_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.bind("<KeyPress>", self._on_manual_key)
        self.root.bind("<KeyRelease>", self._on_manual_key_release)
        self.root.bind("<FocusOut>", lambda _e: self._stop_keyboard_belt())
        self.root.bind("<Button-1>", self._on_control_click, add="+")
        self.notebook.bind("<<NotebookTabChanged>>", lambda _e: self._stop_keyboard_belt())
        self._poll_after_id = self.root.after(50, self._poll_loop)

    @staticmethod
    def _configure_styles() -> None:
        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("TFrame", background="#f4f6f9")
        style.configure("Card.TFrame", background="#ffffff")
        style.configure("TLabelframe", background="#ffffff", padding=8)
        style.configure(
            "TLabelframe.Label",
            background="#ffffff",
            foreground="#1a202c",
            font=("TkDefaultFont", 10, "bold"),
        )
        style.configure("TLabel", background="#f4f6f9", foreground="#1a202c")
        style.configure("Card.TLabel", background="#ffffff", foreground="#1a202c")
        style.configure(
            "Banner.TLabel",
            background="#ebf8ff",
            foreground="#2b6cb0",
            font=("TkDefaultFont", 9, "bold"),
            padding=(10, 6),
        )
        style.configure("TNotebook", background="#f4f6f9")
        style.configure("TNotebook.Tab", padding=(14, 6), font=("TkDefaultFont", 10, "bold"))

    # ------------------------------------------------------------------
    # Top Bar, Always-Visible Live Strip & Collapsible Serial Console
    # ------------------------------------------------------------------
    def _build_top_bar(self) -> None:
        bar = ttk.Frame(self.root, padding=(12, 8))
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Port:").pack(side=tk.LEFT, padx=(0, 4))
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(bar, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(0, 4))

        ttk.Button(bar, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=(0, 8))

        ttk.Label(bar, text="Baud:").pack(side=tk.LEFT, padx=(0, 4))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(
            bar,
            textvariable=self.baud_var,
            values=("115200", "57600", "9600"),
            width=8,
            state="readonly",
        ).pack(side=tk.LEFT, padx=(0, 8))

        self.connect_btn = ttk.Button(bar, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=(0, 10))

        self.sim_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            bar,
            text="Simulate (No Arduino)",
            variable=self.sim_var,
            command=self._on_sim_toggle,
        ).pack(side=tk.LEFT, padx=(0, 10))

        self.conn_status_lbl = tk.Label(
            bar,
            text="SIMULATION",
            bg="#2b6cb0",
            fg="white",
            font=("TkDefaultFont", 9, "bold"),
            padx=10,
            pady=4,
        )
        self.conn_status_lbl.pack(side=tk.LEFT, padx=(0, 8))

        tk.Button(
            bar,
            text="EMERGENCY STOP",
            command=self._emergency_stop,
            bg="#c53030",
            fg="white",
            activebackground="#9b2c2c",
            activeforeground="white",
            font=("TkDefaultFont", 10, "bold"),
            padx=14,
            pady=5,
        ).pack(side=tk.RIGHT)

    def _build_status_strip(self) -> None:
        strip = tk.Frame(self.root, bg="#e2e8f0", padx=12, pady=5)
        strip.pack(fill=tk.X, padx=12, pady=(0, 6))

        tk.Label(
            strip,
            textvariable=self.live_x_var,
            bg="#e2e8f0",
            fg="#1a202c",
            font=("TkFixedFont", 9, "bold"),
        ).pack(side=tk.LEFT, padx=(0, 18))

        tk.Label(
            strip,
            textvariable=self.live_servos_var,
            bg="#e2e8f0",
            fg="#2d3748",
            font=("TkFixedFont", 9),
        ).pack(side=tk.LEFT, padx=(0, 18))

        tk.Label(
            strip,
            textvariable=self.live_state_var,
            bg="#e2e8f0",
            fg="#2b6cb0",
            font=("TkDefaultFont", 9, "bold"),
        ).pack(side=tk.RIGHT)

        monitor = ttk.Frame(self.root, padding=(12, 0, 12, 6))
        monitor.pack(fill=tk.X)
        ttk.Button(monitor, text="Go Home (Servos)", command=self._move_home_pose).pack(side=tk.RIGHT)
        ttk.Label(monitor, textvariable=self.encoder_status_var).pack(side=tk.LEFT)
        calibration = ttk.Frame(self.root, padding=(12, 0, 12, 6))
        calibration.pack(fill=tk.X)
        ttk.Label(calibration, textvariable=self.switch_status_var).pack(side=tk.LEFT, padx=(0, 18))
        ttk.Label(calibration, textvariable=self.x_cal_status_var).pack(side=tk.LEFT)

    def _build_notebook(self) -> None:
        options = ttk.Frame(self.root, padding=(12, 0, 12, 4))
        options.pack(fill=tk.X)
        ttk.Button(options, text="Enable Keyboard", command=self._enable_keyboard).pack(side=tk.LEFT)
        ttk.Label(options, textvariable=self.keyboard_status_var).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(options, text="Show advanced calibration",
                        variable=self.advanced_var, command=self._toggle_advanced_tabs).pack(side=tk.RIGHT)
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill=tk.BOTH, expand=True, padx=12, pady=(0, 6))

        self.tab_pnp = ttk.Frame(self.notebook, padding=10)
        self.tab_manual = ttk.Frame(self.notebook, padding=10)
        self.tab_cal = ttk.Frame(self.notebook, padding=10)
        self.tab_x_home = ttk.Frame(self.notebook, padding=16)

        self.notebook.add(self.tab_manual, text="Manual Control")
        self.notebook.add(self.tab_pnp, text="Pick & Place")
        self.notebook.add(self.tab_x_home, text="X Calibration & Home")
        self.notebook.add(self.tab_cal, text="Calibration (X & Y)")

        self._build_pick_place_tab()
        self._build_manual_tab()
        self._build_calibration_tab()
        self._build_x_home_tab()
        self._toggle_advanced_tabs()

    def _build_x_home_tab(self) -> None:
        ttk.Label(self.tab_x_home, textvariable=self.switch_status_var, font=("TkDefaultFont", 12, "bold")).pack(anchor="w", pady=6)
        ttk.Label(self.tab_x_home, textvariable=self.x_cal_status_var, wraplength=850).pack(anchor="w", pady=6)
        ttk.Label(self.tab_x_home, text="Left switch: NO → D8, COM → GND. Pressed = LOW.\n"
                  "Automatic: move left at the saved PWM → switch defines X=0 → move right to saved X Home.\n"
                  "Manual: move with Z/X or the buttons → switch sets X=0 and stops; no automatic move to X Home.").pack(anchor="w", pady=10)
        row = ttk.Frame(self.tab_x_home)
        row.pack(anchor="w", pady=8)
        ttk.Label(row, text="X Home (ticks right of switch):").pack(side=tk.LEFT)
        ttk.Entry(row, textvariable=self.x_home_var, width=12).pack(side=tk.LEFT, padx=8)
        ttk.Button(row, text="Save X Home", command=self._save_x_home).pack(side=tk.LEFT)
        ttk.Button(row, text="Use Current X", command=lambda: self._capture_current(self._capture_x_home)).pack(side=tk.LEFT, padx=8)
        speed_row = ttk.LabelFrame(self.tab_x_home, text="Calibration speed", padding=8)
        speed_row.pack(anchor="w", pady=8)
        ttk.Label(speed_row, text="Search PWM (1–255):").pack(side=tk.LEFT)
        ttk.Spinbox(speed_row, from_=1, to=255, textvariable=self.home_pwm_var, width=6).pack(side=tk.LEFT, padx=8)
        ttk.Button(speed_row, text="Save Speed to Arduino", command=self._save_home_pwm).pack(side=tk.LEFT)
        ttk.Button(self.tab_x_home, text="Calibrate X & Go to X Home", command=self._home_belt_to_switch).pack(anchor="w", pady=8)
        ttk.Button(self.tab_x_home, text="Manual X Calibration (Z/X)", command=self._manual_x_calibration).pack(anchor="w", pady=8)
        ttk.Label(self.tab_x_home, text="Save X Home stores the offset on the PC and Arduino. It does not move the belt.\n"
                  "X Home must be 0 or positive. X Max is not required for routines.").pack(anchor="w", pady=8)

    def _toggle_advanced_tabs(self) -> None:
        if self.advanced_var.get():
            self.notebook.add(self.tab_cal, text="Calibration (X & Y)")
        else:
            if self.notebook.select() == str(self.tab_cal):
                self.notebook.select(self.tab_manual)
            self.notebook.hide(self.tab_cal)

    def _build_console(self) -> None:
        frame = ttk.Frame(self.root, padding=(12, 4, 12, 8))
        frame.pack(side=tk.BOTTOM, fill=tk.X, before=self.notebook)

        cmd_row = ttk.Frame(frame)
        cmd_row.pack(fill=tk.X)

        self.console_toggle_btn = ttk.Button(
            cmd_row, text="▶ Show Serial Log", command=self._toggle_console, width=18
        )
        self.console_toggle_btn.pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(cmd_row, text="Command:").pack(side=tk.LEFT, padx=(0, 6))
        self.manual_cmd_var = tk.StringVar()
        entry = ttk.Entry(cmd_row, textvariable=self.manual_cmd_var)
        entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))
        entry.bind("<Return>", lambda _e: self._send_manual_cmd())
        ttk.Button(cmd_row, text="Send", command=self._send_manual_cmd).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(cmd_row, text="Clear", command=self._clear_console).pack(side=tk.LEFT)

        self.console_text = scrolledtext.ScrolledText(
            frame, height=6, state=tk.DISABLED, font=("TkFixedFont", 9)
        )

    def _toggle_console(self) -> None:
        self._console_expanded = not self._console_expanded
        if self._console_expanded:
            self.console_text.pack(fill=tk.X, pady=(6, 0))
            self.console_toggle_btn.configure(text="▼ Hide Serial Log")
        else:
            self.console_text.pack_forget()
            self.console_toggle_btn.configure(text="▶ Show Serial Log")

    # ------------------------------------------------------------------
    # Three-block pick and place
    # ------------------------------------------------------------------
    def _build_pick_place_tab(self) -> None:
        self.pnp_progress_var = tk.StringVar(value="Teach the travel pose, then pickup and destination for each block.")
        self.pnp_reference_var = tk.BooleanVar(value=False)
        self.pnp_travel_var = tk.StringVar()
        self.pnp_gripper_var = tk.StringVar()
        self.pnp_pose_vars = {}
        self.pnp_run_buttons = {}
        self.pnp_teach_buttons = []
        self.pnp_status_vars = {}

        ttk.Label(self.tab_pnp, text="1. Position with sliders or keys.  2. Save Hover/Down.  3. Run a block or all three.\n"
                  "Keys +/−: Base Q/A · Link 1 W/S · Link 2 E/D · Gripper R/F · Belt Z left / X right. Paused during routines; Esc = STOP.",
                  style="Banner.TLabel").pack(fill=tk.X, pady=(0, 8))
        travel = ttk.LabelFrame(self.tab_pnp, text="Shared travel clearance", padding=8)
        travel.pack(fill=tk.X, pady=(0, 8))
        button = ttk.Button(travel, text="Save Current as Travel Pose", command=lambda: self._capture_pnp(None, None, None))
        button.pack(side=tk.LEFT, padx=(0, 10))
        self.pnp_teach_buttons.append(button)
        edit = ttk.Button(travel, text="Edit", command=lambda: self._edit_pnp_pose(None, None, None))
        edit.pack(side=tk.LEFT, padx=(0, 10))
        self.pnp_teach_buttons.append(edit)
        ttk.Label(travel, textvariable=self.pnp_travel_var).pack(side=tk.LEFT)
        ttk.Label(self.tab_pnp, text="Teach travel high enough to clear the blocks along the whole belt. Start with the arm clear and the gripper empty.",
                  wraplength=1050).pack(anchor="w", pady=(0, 6))

        cards_area = ttk.Frame(self.tab_pnp)
        cards_area.pack(fill=tk.BOTH, expand=True)
        canvas = tk.Canvas(cards_area, highlightthickness=0, bg="#f4f6f9")
        scrollbar = ttk.Scrollbar(cards_area, orient=tk.VERTICAL, command=canvas.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        cards = ttk.Frame(canvas)
        window_id = canvas.create_window((0, 0), window=cards, anchor="nw")
        cards.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(window_id, width=e.width))
        for number in (1, 2, 3):
            cards.columnconfigure(number - 1, weight=1, uniform="blocks")
            card = ttk.LabelFrame(cards, text=f"Block {number}", padding=10)
            card.grid(row=0, column=number - 1, sticky="nsew", padx=4)
            for endpoint, title in (("pick", "Pickup (X)"), ("place", "Destination (Y)")):
                ttk.Label(card, text=title, style="Card.TLabel", font=("TkDefaultFont", 11, "bold")).pack(anchor="w", pady=(4, 4))
                for height, label in (("up", "Hover"), ("down", "Down")):
                    line = ttk.Frame(card, style="Card.TFrame")
                    line.pack(fill=tk.X, pady=3)
                    button = ttk.Button(line, text=f"Save {label}", width=10,
                                        command=lambda n=number, e=endpoint, h=height: self._capture_pnp(n, e, h))
                    button.pack(side=tk.LEFT)
                    self.pnp_teach_buttons.append(button)
                    edit = ttk.Button(line, text="Edit", width=5,
                                      command=lambda n=number, e=endpoint, h=height: self._edit_pnp_pose(n, e, h))
                    edit.pack(side=tk.LEFT, padx=(4, 0))
                    self.pnp_teach_buttons.append(edit)
                    var = tk.StringVar(value="Not taught")
                    self.pnp_pose_vars[(number, endpoint, height)] = var
                    ttk.Label(line, textvariable=var, style="Card.TLabel", wraplength=130).pack(side=tk.LEFT, padx=(8, 0))
            self.pnp_status_vars[number] = tk.StringVar()
            ttk.Label(card, textvariable=self.pnp_status_vars[number], style="Card.TLabel", wraplength=300).pack(anchor="w", pady=6)
            run = ttk.Button(card, text=f"Run Block {number}", command=lambda n=number: self._start_pick_place([n]))
            run.pack(fill=tk.X, pady=4)
            self.pnp_run_buttons[number] = run
        cards.rowconfigure(0, weight=1)

        footer = ttk.Frame(self.tab_pnp, padding=(0, 8, 0, 0))
        footer.pack(side=tk.BOTTOM, fill=tk.X, before=cards_area)
        tolerance_row = ttk.Frame(footer)
        tolerance_row.pack(fill=tk.X, pady=(0, 5))
        ttk.Label(tolerance_row, text="Belt arrival window: ±").pack(side=tk.LEFT)
        ttk.Entry(tolerance_row, textvariable=self.belt_tol_var, width=8).pack(side=tk.LEFT, padx=4)
        ttk.Label(tolerance_row, text="ticks").pack(side=tk.LEFT)
        ttk.Button(tolerance_row, text="Apply & Save", command=self._apply_belt_tolerance).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(footer, text="Belt X zero is set at the same physical reference for this session",
                        variable=self.pnp_reference_var).pack(anchor="w")
        ttk.Label(footer, textvariable=self.pnp_gripper_var).pack(anchor="w", pady=3)
        actions = ttk.Frame(footer)
        actions.pack(fill=tk.X)
        self.pnp_run_all_btn = ttk.Button(actions, text="Run All 3 Blocks", command=lambda: self._start_pick_place([1, 2, 3]))
        self.pnp_run_all_btn.pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(actions, text="STOP", command=self._emergency_stop).pack(side=tk.LEFT)
        ttk.Label(footer, textvariable=self.pnp_progress_var, wraplength=1050).pack(anchor="w", pady=(5, 0))

    def _build_manual_tab(self) -> None:
        toolbar = ttk.Frame(self.tab_manual, padding=(0, 0, 0, 8))
        toolbar.pack(side=tk.TOP, fill=tk.X)
        ttk.Checkbutton(toolbar, text="Unlock 0°–180° for calibration",
                        variable=self.calibration_unlocked, command=self._toggle_calibration_unlock).grid(row=0, column=0, padx=(0, 12), sticky="w")
        ttk.Button(toolbar, text="Save Servo Home + Save to Arduino",
                   command=lambda: self._capture_current(self._save_all_home)).grid(row=0, column=1, padx=4)
        ttk.Button(toolbar, text="Save Limits & Settings", command=self._save_calibration).grid(row=0, column=2, padx=4)
        speed_row = ttk.Frame(toolbar)
        speed_row.grid(row=1, column=0, columnspan=3, sticky="w", pady=(6, 0))
        ttk.Label(speed_row, text="Servo speed (%):").pack(side=tk.LEFT)
        tk.Scale(speed_row, from_=0, to=100, resolution=1, orient=tk.HORIZONTAL,
                 variable=self.servo_speed_var, showvalue=False, length=200,
                 highlightthickness=0, bg="#f4f6f9").pack(side=tk.LEFT, padx=6)
        ttk.Spinbox(speed_row, from_=0, to=100, textvariable=self.servo_speed_var, width=5).pack(side=tk.LEFT, padx=6)
        ttk.Button(speed_row, text="Apply Speed", command=self._send_servo_speed).pack(side=tk.LEFT)
        ttk.Label(speed_row, text="0% slowest · 100% fastest · STOP/Esc to halt").pack(side=tk.LEFT, padx=8)
        ttk.Label(toolbar, textvariable=self.manual_status_var, wraplength=1000).grid(row=2, column=0, columnspan=3, sticky="w", pady=(6, 0))
        canvas = tk.Canvas(self.tab_manual, highlightthickness=0, bg="#f4f6f9")
        scrollbar = ttk.Scrollbar(self.tab_manual, orient=tk.VERTICAL, command=canvas.yview)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        body = ttk.Frame(canvas)
        window_id = canvas.create_window((0, 0), window=body, anchor="nw")
        body.bind("<Configure>", lambda _e: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(window_id, width=e.width))
        body.columnconfigure(0, weight=3)
        body.columnconfigure(1, weight=2)
        body.rowconfigure(1, weight=1)

        ttk.Label(
            body,
            text="Keyboard +/−: Base Q/A · Link 1 W/S · Link 2 E/D · Gripper R/F (1°). Esc = STOP.\n"
                 "Belt: hold Z = left, X = right. Keys work in Manual and Pick & Place; paused while typing or running a routine.",
            style="Banner.TLabel",
            anchor="w",
        ).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10))

        servo_box = ttk.LabelFrame(
            body, text="Arm Servos: Base, Link 1, Link 2, Gripper", padding=10
        )
        servo_box.grid(row=1, column=0, sticky="nsew", padx=(0, 10))
        servo_box.columnconfigure(1, weight=1)

        for row_idx, name in enumerate(SERVO_NAMES):
            self._build_servo_row(servo_box, row_idx, name)

        preset_row = ttk.Frame(servo_box, style="Card.TFrame")
        preset_row.grid(row=len(SERVO_NAMES), column=0, columnspan=4, sticky="ew", pady=(14, 0))
        for idx, (text, callback) in enumerate((
            ("Gripper Open", self._gripper_open), ("Gripper Close", self._gripper_close),
            ("Servo Home", self._move_home_pose),
            ("Send All Servos", self._send_all_servos),
        )):
            ttk.Button(preset_row, text=text, command=callback).grid(
                row=idx // 3, column=idx % 3, sticky="ew", padx=2, pady=2)
        for idx in range(3):
            preset_row.columnconfigure(idx, weight=1)

        setup_row = ttk.Frame(servo_box, style="Card.TFrame")
        setup_row.grid(row=5, column=0, columnspan=4, sticky="ew", pady=(12, 0))
        ttk.Label(setup_row, text="Use small nudges; stop before links bind. Saved limits apply when locked.",
                  style="Card.TLabel", wraplength=520).pack(anchor="w", pady=4)
        shortcuts = ttk.Frame(setup_row, style="Card.TFrame")
        shortcuts.pack(fill=tk.X, pady=3)
        for label, callback in (("Save Open", lambda: self._save_gripper_preset("open")),
                                ("Save Close", lambda: self._save_gripper_preset("close"))):
            ttk.Button(shortcuts, text=label, command=lambda cb=callback: self._capture_current(cb)).pack(side=tk.LEFT, padx=2)

        belt_box = ttk.LabelFrame(body, text="DC Motor Belt — X Axis", padding=10)
        belt_box.grid(row=1, column=1, sticky="nsew")
        belt_box.columnconfigure(0, weight=1)

        telemetry = ttk.Frame(belt_box, style="Card.TFrame")
        telemetry.pack(fill=tk.X, pady=(0, 10))
        for idx, (lbl, var) in enumerate(
            (("X Ticks:", self.x_ticks_var), ("X (mm):", self.x_mm_var))
        ):
            ttk.Label(telemetry, text=lbl, style="Card.TLabel", font=("TkDefaultFont", 9, "bold")).grid(
                row=idx, column=0, sticky="w", pady=2
            )
            ttk.Label(telemetry, textvariable=var, style="Card.TLabel", font=("TkFixedFont", 10)).grid(
                row=idx, column=1, sticky="w", padx=(8, 0), pady=2
            )

        jog_frame = ttk.LabelFrame(belt_box, text="Belt Jog & Step", padding=8)
        jog_frame.pack(fill=tk.X, pady=(0, 10))

        btn_row = ttk.Frame(jog_frame, style="Card.TFrame")
        btn_row.pack(fill=tk.X, pady=(0, 8))

        btn_fast_neg = ttk.Button(btn_row, text="← Left (hold Z)", width=14)
        btn_fast_neg.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        btn_fast_neg.bind("<ButtonPress-1>", lambda _e: self._start_jog(1))
        btn_fast_neg.bind("<ButtonRelease-1>", lambda _e: self._stop_jog())
        ttk.Button(btn_row, text="STOP", width=7, command=self._stop_jog).pack(
            side=tk.LEFT, expand=True, fill=tk.X, padx=2
        )
        btn_fast_pos = ttk.Button(btn_row, text="Right (hold X) →", width=14)
        btn_fast_pos.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        btn_fast_pos.bind("<ButtonPress-1>", lambda _e: self._start_jog(-1))
        btn_fast_pos.bind("<ButtonRelease-1>", lambda _e: self._stop_jog())

        for button in (btn_fast_neg, btn_fast_pos):
            for event in ("<Leave>", "<FocusOut>", "<Unmap>"):
                button.bind(event, lambda _e: self._stop_held_jog())

        step_row = ttk.Frame(jog_frame, style="Card.TFrame")
        step_row.pack(fill=tk.X, pady=(0, 8))
        for label, direction in (("← Step Left", -1), ("Step Right →", 1)):
            ttk.Button(step_row, text=label, command=lambda d=direction: self._step_x(d)).pack(
                side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Label(jog_frame, text="Hold Z / Left or X / Right; release to stop.",
                  style="Card.TLabel", wraplength=340).pack(anchor="w", pady=(0, 8))

        param_row = ttk.Frame(jog_frame, style="Card.TFrame")
        param_row.pack(fill=tk.X)
        ttk.Label(param_row, text="Jog PWM (60–255):", style="Card.TLabel").pack(side=tk.LEFT)
        self.jog_pwm_var = tk.IntVar(value=int(self.cal.data["x_axis"]["jog_pwm"]))
        ttk.Spinbox(param_row, from_=60, to=255, textvariable=self.jog_pwm_var, width=6).pack(
            side=tk.LEFT, padx=(4, 12)
        )
        ttk.Label(param_row, text="Step Size (ticks):", style="Card.TLabel").pack(side=tk.LEFT)
        self.step_ticks_var = tk.IntVar(value=int(self.cal.data["x_axis"]["step_ticks"]))
        ttk.Spinbox(param_row, from_=1, to=2000, textvariable=self.step_ticks_var, width=7).pack(
            side=tk.LEFT, padx=(4, 0)
        )

        goto_frame = ttk.LabelFrame(belt_box, text="Direct X Move", padding=8)
        goto_frame.pack(fill=tk.X, pady=(0, 10))
        ttk.Label(goto_frame, text="Go To X:", style="Card.TLabel").pack(side=tk.LEFT, padx=(0, 6))
        self.goto_x_var = tk.StringVar(value="0")
        ttk.Entry(goto_frame, textvariable=self.goto_x_var, width=10).pack(side=tk.LEFT, padx=(0, 6))
        self.goto_x_unit_var = tk.StringVar(value="ticks")
        ttk.Combobox(
            goto_frame,
            textvariable=self.goto_x_unit_var,
            values=("ticks", "mm"),
            width=6,
            state="readonly",
        ).pack(side=tk.LEFT, padx=(0, 6))
        ttk.Button(goto_frame, text="Go", command=self._go_to_x).pack(side=tk.LEFT)

        home_frame = ttk.Frame(belt_box, style="Card.TFrame")
        home_frame.pack(fill=tk.X)
        home_row = ttk.Frame(home_frame)
        home_row.pack(fill=tk.X, pady=5)
        ttk.Label(home_row, text="X Home ticks:").pack(side=tk.LEFT)
        ttk.Entry(home_row, textvariable=self.x_home_var, width=9).pack(side=tk.LEFT, padx=5)
        ttk.Button(home_row, text="Save X Home", command=self._save_x_home).pack(side=tk.LEFT)
        ttk.Button(
            home_frame, text="Calibrate X & Go to X Home", command=self._home_belt_to_switch
        ).pack(fill=tk.X, pady=(0, 6))
        ttk.Button(home_frame, text="Manual X Calibration (Z/X)", command=self._manual_x_calibration).pack(fill=tk.X, pady=(0, 6))
        ttk.Button(
            home_frame, text="Return Belt to X = 0", command=lambda: self.link.send("XGO 0")
        ).pack(fill=tk.X)
        ttk.Button(home_frame, text="Capture Current as X Max",
                   command=lambda: self._capture_current(lambda: self._capture_x_bound("max"))).pack(fill=tk.X, pady=6)
        ttk.Label(home_frame, text="D8 switch defines X = 0 at startup. X Max is optional for routines.",
                  style="Card.TLabel", wraplength=340).pack(anchor="w")

    def _build_servo_row(self, parent: ttk.LabelFrame, row_idx: int, name: str) -> None:
        cfg = self.cal.data["servos"][name]
        box = ttk.Frame(parent, padding=(0, 6), style="Card.TFrame")
        box.grid(row=row_idx, column=0, columnspan=4, sticky="ew")
        box.columnconfigure(1, weight=1)

        ttk.Label(box, text=f"{SERVO_LABELS[name]} (CH {cfg['channel']}):", width=15, style="Card.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        scale = ttk.Scale(
            box,
            from_=int(cfg["min"]),
            to=int(cfg["max"]),
            variable=self.servo_vars[name],
            orient=tk.HORIZONTAL,
            command=lambda val, s=name: self._on_servo_slider(s, val),
        )
        scale.grid(row=0, column=1, sticky="ew", padx=8)
        self.servo_scales[name] = scale
        scale.bind("<ButtonPress-1>", lambda _e, n=name: self._dragging_servos.add(n))
        scale.bind("<ButtonRelease-1>", lambda _e, n=name: self._release_servo_slider(n))

        ttk.Label(box, textvariable=self.servo_vars[name], width=4, anchor="e", style="Card.TLabel").grid(
            row=0, column=2, sticky="e"
        )
        ttk.Label(box, text="°", style="Card.TLabel").grid(row=0, column=3, sticky="w", padx=(0, 8))

        ctrl = ttk.Frame(box, style="Card.TFrame")
        ctrl.grid(row=1, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        for delta in (-5, -1, 1, 5):
            sign = "+" if delta > 0 else ""
            shortcut = SERVO_KEYS[name][0 if delta < 0 else 1].upper() if abs(delta) == 1 else None
            ttk.Button(
                ctrl,
                text=f"{sign}{delta}°" + (f" ({shortcut})" if shortcut else ""),
                width=8 if shortcut else 5,
                command=lambda s=name, d=delta: self._nudge_servo(s, d),
            ).pack(side=tk.LEFT, padx=2)

        entry = ttk.Entry(ctrl, textvariable=self.servo_entry_vars[name], width=5)
        entry.pack(side=tk.LEFT, padx=(10, 3))
        entry.bind("<Return>", lambda _e, s=name: self._set_servo_from_entry(s))
        entry.bind("<FocusIn>", lambda _e, n=name: self._editing_servo_entries.add(n))
        entry.bind("<FocusOut>", lambda _e, n=name: self._editing_servo_entries.discard(n))
        ttk.Button(ctrl, text="Set", width=4, command=lambda s=name: self._set_servo_from_entry(s)).pack(
            side=tk.LEFT, padx=(0, 12)
        )

        limits = ttk.Frame(box, style="Card.TFrame")
        limits.grid(row=2, column=0, columnspan=4, sticky="w", pady=(4, 0))
        ttk.Label(limits, text="Min:", style="Card.TLabel").pack(side=tk.LEFT)
        min_spin = ttk.Spinbox(
            limits,
            from_=0,
            to=180,
            width=4,
            textvariable=self.servo_min_vars[name],
            command=lambda s=name: self._update_servo_limits(s),
        )
        min_spin.pack(side=tk.LEFT, padx=(2, 8))
        min_spin.bind("<Return>", lambda _e, s=name: self._update_servo_limits(s))
        min_spin.bind("<FocusOut>", lambda _e, s=name: self._update_servo_limits(s))

        ttk.Label(limits, text="Max:", style="Card.TLabel").pack(side=tk.LEFT)
        max_spin = ttk.Spinbox(
            limits,
            from_=0,
            to=180,
            width=4,
            textvariable=self.servo_max_vars[name],
            command=lambda s=name: self._update_servo_limits(s),
        )
        max_spin.pack(side=tk.LEFT, padx=2)
        max_spin.bind("<Return>", lambda _e, s=name: self._update_servo_limits(s))
        max_spin.bind("<FocusOut>", lambda _e, s=name: self._update_servo_limits(s))

        capture = ttk.Frame(box, style="Card.TFrame")
        capture.grid(row=3, column=0, columnspan=4, sticky="w", pady=(4, 0))
        for field, label in (("min", "Set Min"), ("max", "Set Max"), ("home", "Set Home")):
            ttk.Button(capture, text=label, width=9,
                       command=lambda n=name, f=field: self._capture_current(lambda: self._capture_servo(n, f))).pack(side=tk.LEFT, padx=2)
        ttk.Label(capture, textvariable=self.servo_home_labels[name], style="Card.TLabel").pack(side=tk.LEFT, padx=8)
        ttk.Label(limits, textvariable=self.reported_servo_vars[name], style="Card.TLabel").pack(side=tk.LEFT, padx=12)

    # ------------------------------------------------------------------
    # Tab 3: Calibration (X & Y)
    # ------------------------------------------------------------------
    def _build_calibration_tab(self) -> None:
        self.tab_cal.columnconfigure(0, weight=1)
        self.tab_cal.columnconfigure(1, weight=1)
        self.tab_cal.rowconfigure(1, weight=1)

        ttk.Label(
            self.tab_cal,
            text="Move the arm/belt in Manual Control, capture X Zero/Max & Y Zero/Max (plus X1-X3 / Y1-Y3), then Save calibration.json.",
            style="Banner.TLabel",
            anchor="w",
        ).grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10))

        x_box = ttk.LabelFrame(self.tab_cal, text="X-Axis: DC Motor + Encoder", padding=10)
        x_box.grid(row=1, column=0, sticky="nsew", padx=(0, 10))

        self.x_zero_ticks_var = tk.StringVar()
        self.x_zero_mm_var = tk.StringVar()
        self.x_max_ticks_var = tk.StringVar()
        self.x_max_mm_var = tk.StringVar()
        self.x_scale_lbl_var = tk.StringVar(value="Ticks/mm: 10.00")

        bounds = ttk.Frame(x_box, style="Card.TFrame")
        bounds.pack(fill=tk.X, pady=(0, 8))
        for r, (title, t_var, m_var, kind) in enumerate(
            (
                ("X Zero:", self.x_zero_ticks_var, self.x_zero_mm_var, "zero"),
                ("X Max:", self.x_max_ticks_var, self.x_max_mm_var, "max"),
            )
        ):
            ttk.Label(bounds, text=title, width=8, style="Card.TLabel").grid(row=r, column=0, sticky="w", pady=3)
            ttk.Label(bounds, text="Ticks:", style="Card.TLabel").grid(row=r, column=1, sticky="e", padx=(2, 2))
            ttk.Entry(bounds, textvariable=t_var, width=8).grid(row=r, column=2, padx=(0, 6))
            ttk.Label(bounds, text="mm:", style="Card.TLabel").grid(row=r, column=3, sticky="e", padx=(2, 2))
            ttk.Entry(bounds, textvariable=m_var, width=7).grid(row=r, column=4, padx=(0, 6))
            ttk.Button(
                bounds, text="Capture Current", command=lambda k=kind: self._capture_x_bound(k)
            ).grid(row=r, column=5, padx=2)
            ttk.Button(bounds, text="Go", width=4, command=lambda k=kind: self._go_x_bound(k)).grid(
                row=r, column=6, padx=2
            )

        ttk.Label(
            x_box, textvariable=self.x_scale_lbl_var, style="Card.TLabel", font=("TkDefaultFont", 9, "bold")
        ).pack(anchor="w", pady=(0, 6))
        ttk.Button(
            x_box,
            text="Auto-Fill X1 / X2 / X3 (Zero → Mid → Max)",
            command=self._auto_fill_x_steps,
        ).pack(fill=tk.X, pady=(0, 8))

        steps_frame = ttk.LabelFrame(x_box, text="Discrete Steps (X1, X2, X3)", padding=6)
        steps_frame.pack(fill=tk.X, pady=(0, 10))
        self.x_step_vars: dict[str, tuple[tk.StringVar, tk.StringVar]] = {}
        for r, idx in enumerate(("1", "2", "3")):
            tv = tk.StringVar()
            mv = tk.StringVar()
            self.x_step_vars[idx] = (tv, mv)
            ttk.Label(steps_frame, text=f"X{idx}:", width=4, style="Card.TLabel").grid(row=r, column=0, sticky="w", pady=3)
            ttk.Label(steps_frame, text="Ticks:", style="Card.TLabel").grid(row=r, column=1)
            ttk.Entry(steps_frame, textvariable=tv, width=8).grid(row=r, column=2, padx=(2, 6))
            ttk.Label(steps_frame, text="mm:", style="Card.TLabel").grid(row=r, column=3)
            ttk.Entry(steps_frame, textvariable=mv, width=7).grid(row=r, column=4, padx=(2, 6))
            ttk.Button(
                steps_frame, text="Save Current X", command=lambda i=idx: self._save_x_step(i)
            ).grid(row=r, column=5, padx=2)
            ttk.Button(steps_frame, text="Go", width=4, command=lambda i=idx: self._go_x_step(i)).grid(
                row=r, column=6, padx=2
            )

        pid_frame = ttk.LabelFrame(x_box, text="Belt Motor PID Gains", padding=6)
        pid_frame.pack(fill=tk.X, pady=(0, 10))
        self.kp_var = tk.StringVar()
        self.ki_var = tk.StringVar()
        self.kd_var = tk.StringVar()
        for idx, (lbl, var) in enumerate((("Kp:", self.kp_var), ("Ki:", self.ki_var), ("Kd:", self.kd_var))):
            ttk.Label(pid_frame, text=lbl, style="Card.TLabel").grid(row=0, column=idx * 2, padx=(4, 2))
            ttk.Entry(pid_frame, textvariable=var, width=7).grid(row=0, column=idx * 2 + 1, padx=(0, 8))
        ttk.Button(pid_frame, text="Send PID", command=self._send_pid).grid(row=0, column=6, padx=4)

        motion_frame = ttk.LabelFrame(x_box, text="Motion Smoothness & Accuracy (Live Tuning)", padding=6)
        motion_frame.pack(fill=tk.X)
        self.belt_min_pwm_var = tk.StringVar()
        self.belt_max_pwm_var = tk.StringVar()
        self.belt_ramp_var = tk.StringVar()

        ttk.Label(motion_frame, text="Servo speed %:", style="Card.TLabel").grid(
            row=0, column=0, sticky="w", padx=(2, 2), pady=2
        )
        ttk.Entry(motion_frame, textvariable=self.servo_speed_var, width=6).grid(
            row=0, column=1, padx=(0, 8), pady=2
        )
        ttk.Label(motion_frame, text="Min PWM:", style="Card.TLabel").grid(
            row=0, column=2, sticky="w", padx=(2, 2), pady=2
        )
        ttk.Entry(motion_frame, textvariable=self.belt_min_pwm_var, width=6).grid(
            row=0, column=3, padx=(0, 8), pady=2
        )
        ttk.Label(motion_frame, text="Max PWM:", style="Card.TLabel").grid(
            row=0, column=4, sticky="w", padx=(2, 2), pady=2
        )
        ttk.Entry(motion_frame, textvariable=self.belt_max_pwm_var, width=6).grid(
            row=0, column=5, padx=(0, 4), pady=2
        )

        ttk.Label(motion_frame, text="Accel Ramp:", style="Card.TLabel").grid(
            row=1, column=0, sticky="w", padx=(2, 2), pady=2
        )
        ttk.Entry(motion_frame, textvariable=self.belt_ramp_var, width=6).grid(
            row=1, column=1, padx=(0, 8), pady=2
        )
        ttk.Label(motion_frame, text="Tol (±ticks):", style="Card.TLabel").grid(
            row=1, column=2, sticky="w", padx=(2, 2), pady=2
        )
        ttk.Entry(motion_frame, textvariable=self.belt_tol_var, width=6).grid(
            row=1, column=3, padx=(0, 8), pady=2
        )
        ttk.Button(
            motion_frame, text="Send Motion Settings", command=self._send_motion_settings
        ).grid(row=1, column=4, columnspan=2, sticky="ew", padx=2, pady=2)

        y_box = ttk.LabelFrame(self.tab_cal, text="Y-Axis: Arm Reach & Poses", padding=10)
        y_box.grid(row=1, column=1, sticky="nsew")

        self.y_zero_mm_var = tk.StringVar()
        self.y_max_mm_var = tk.StringVar()
        self.y_zero_pose_var = tk.StringVar()
        self.y_max_pose_var = tk.StringVar()

        y_bounds = ttk.Frame(y_box, style="Card.TFrame")
        y_bounds.pack(fill=tk.X, pady=(0, 8))
        for r, (title, m_var, p_var, kind) in enumerate(
            (
                ("Y Zero:", self.y_zero_mm_var, self.y_zero_pose_var, "zero"),
                ("Y Max:", self.y_max_mm_var, self.y_max_pose_var, "max"),
            )
        ):
            ttk.Label(y_bounds, text=title, width=8, style="Card.TLabel").grid(row=r, column=0, sticky="w", pady=3)
            ttk.Label(y_bounds, text="mm:", style="Card.TLabel").grid(row=r, column=1)
            ttk.Entry(y_bounds, textvariable=m_var, width=7).grid(row=r, column=2, padx=(2, 6))
            ttk.Label(y_bounds, textvariable=p_var, width=18, style="Card.TLabel", font=("TkFixedFont", 8)).grid(
                row=r, column=3, sticky="w", padx=(0, 6)
            )
            ttk.Button(
                y_bounds, text="Capture Pose", command=lambda k=kind: self._capture_y_bound(k)
            ).grid(row=r, column=4, padx=2)
            ttk.Button(y_bounds, text="Go", width=4, command=lambda k=kind: self._go_y_bound(k)).grid(
                row=r, column=5, padx=2
            )

        ttk.Button(
            y_box,
            text="Auto-Fill Y1 / Y2 / Y3 (Zero → Mid → Max)",
            command=self._auto_fill_y_steps,
        ).pack(fill=tk.X, pady=(0, 8))

        y_steps = ttk.LabelFrame(y_box, text="Discrete Steps (Y1, Y2, Y3)", padding=6)
        y_steps.pack(fill=tk.X, pady=(0, 10))
        self.y_step_vars: dict[str, tuple[tk.StringVar, tk.StringVar, tk.StringVar]] = {}
        for r, idx in enumerate(("1", "2", "3")):
            mv = tk.StringVar()
            up_v = tk.StringVar()
            dn_v = tk.StringVar()
            self.y_step_vars[idx] = (mv, up_v, dn_v)
            ttk.Label(y_steps, text=f"Y{idx}:", width=4, style="Card.TLabel").grid(row=r * 2, column=0, sticky="w")
            ttk.Label(y_steps, text="mm:", style="Card.TLabel").grid(row=r * 2, column=1)
            ttk.Entry(y_steps, textvariable=mv, width=7).grid(row=r * 2, column=2, padx=(2, 6))
            ttk.Label(y_steps, text="Up:", style="Card.TLabel").grid(row=r * 2, column=3, sticky="e")
            ttk.Label(y_steps, textvariable=up_v, style="Card.TLabel", font=("TkFixedFont", 8), width=17).grid(
                row=r * 2, column=4, sticky="w"
            )
            ttk.Button(
                y_steps, text="Save Up", command=lambda i=idx: self._save_y_step(i, "up")
            ).grid(row=r * 2, column=5, padx=2, pady=1)
            ttk.Button(
                y_steps, text="Go Up", command=lambda i=idx: self._go_y_step(i, "up")
            ).grid(row=r * 2, column=6, padx=2, pady=1)

            ttk.Label(y_steps, text="Down:", style="Card.TLabel").grid(row=r * 2 + 1, column=3, sticky="e")
            ttk.Label(y_steps, textvariable=dn_v, style="Card.TLabel", font=("TkFixedFont", 8), width=17).grid(
                row=r * 2 + 1, column=4, sticky="w"
            )
            ttk.Button(
                y_steps, text="Save Down", command=lambda i=idx: self._save_y_step(i, "down")
            ).grid(row=r * 2 + 1, column=5, padx=2, pady=(1, 5))
            ttk.Button(
                y_steps, text="Go Down", command=lambda i=idx: self._go_y_step(i, "down")
            ).grid(row=r * 2 + 1, column=6, padx=2, pady=(1, 5))

        poses_box = ttk.LabelFrame(y_box, text="Special Poses & Gripper Calibration", padding=6)
        poses_box.pack(fill=tk.X)
        ttk.Button(
            poses_box, text="Save Gripper Open", command=lambda: self._save_gripper_preset("open")
        ).grid(row=0, column=0, padx=3, pady=3, sticky="ew")
        ttk.Button(
            poses_box, text="Save Gripper Close", command=lambda: self._save_gripper_preset("close")
        ).grid(row=0, column=1, padx=3, pady=3, sticky="ew")
        ttk.Button(
            poses_box, text="Save Servo Home", command=lambda: self._capture_current(self._save_all_home)
        ).grid(row=1, column=0, padx=3, pady=3, sticky="ew")
        ttk.Button(
            poses_box, text="Save Pickup Pose", command=lambda: self._save_named_pose("pickup")
        ).grid(row=1, column=1, padx=3, pady=3, sticky="ew")
        poses_box.columnconfigure(0, weight=1)
        poses_box.columnconfigure(1, weight=1)

        bottom = ttk.Frame(self.tab_cal)
        bottom.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(10, 0))
        ttk.Button(bottom, text="Save calibration.json", command=self._save_calibration).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(bottom, text="Reload", command=self._reload_calibration).pack(
            side=tk.LEFT, padx=(0, 6)
        )
        ttk.Button(bottom, text="Reset Defaults", command=self._reset_calibration).pack(
            side=tk.LEFT, padx=(0, 12)
        )
        self.cal_status_var = tk.StringVar(value=f"File: {self.cal.path}")
        ttk.Label(bottom, textvariable=self.cal_status_var).pack(side=tk.LEFT)

    # ------------------------------------------------------------------
    # Teaching and pick/place movement sequencing
    # ------------------------------------------------------------------
    def _refresh_pnp_ui(self) -> None:
        profile = self.cal.data.get("pick_place", {})
        if not isinstance(profile, dict):
            profile = {}
        travel = profile.get("travel")
        self.pnp_travel_var.set((self._pnp_pose_text(travel).split(" | ", 1)[-1] + " (belt X unchanged)") if travel else "Not taught")
        grip = self.cal.data["servos"]["gripper"]
        self.pnp_gripper_var.set(f"Routine gripper: Open {grip['open']}° / Pickup close to maximum {grip['max']}°, hold 1 second before lifting.")
        busy = bool(self._seq_steps or self._capture_callback)
        blocks = profile.get("blocks", {})
        if not isinstance(blocks, dict):
            blocks = {}
        for (number, endpoint, height), var in self.pnp_pose_vars.items():
            block = blocks.get(str(number), {})
            raw = block.get(endpoint, {}) if isinstance(block, dict) else {}
            saved = raw.get(height) if isinstance(raw, dict) else None
            var.set(self._pnp_pose_text(saved) if saved else "Not taught")
        for number, button in self.pnp_run_buttons.items():
            try:
                build_pick_place_sequence(self.cal, [number], self.reported_servo_angles["gripper"])
            except (ValueError, KeyError, TypeError) as exc:
                self.pnp_status_vars[number].set(str(exc))
            else:
                self.pnp_status_vars[number].set("Ready: pickup → destination")
            button.configure(state=tk.NORMAL)
        self.pnp_run_all_btn.configure(state=tk.NORMAL)
        for button in self.pnp_teach_buttons:
            button.configure(state=tk.DISABLED if busy else tk.NORMAL)

    @staticmethod
    def _pnp_pose_text(pose) -> str:
        if not isinstance(pose, dict) or any(n not in pose for n in SERVO_NAMES[:3]):
            return "Invalid saved pose; re-teach"
        return f"X {pose.get('x_ticks', '—')} ticks | B {pose['base']}°  L1 {pose['link1']}°  L2 {pose['link2']}°"

    def _capture_pnp(self, number, endpoint, height) -> None:
        if self._seq_steps:
            return
        self._capture_current(lambda: self._save_pnp_capture(number, endpoint, height))
        if self._capture_callback is None:
            self.pnp_progress_var.set(self.manual_status_var.get())
        self._refresh_pnp_ui()

    def _save_pnp_capture(self, number, endpoint, height) -> None:
        # _capture_current freezes motion and waits for fresh stopped telemetry.
        pose = {"x_ticks": self.x_ticks, **self.reported_servo_angles}
        self._store_pnp_pose(number, endpoint, height, pose)

    def _store_pnp_pose(self, number, endpoint, height, pose: dict) -> bool:
        before = copy.deepcopy(self.cal.data)
        saved = True
        profile = self.cal.data.setdefault("pick_place", copy.deepcopy(DEFAULT_CALIBRATION["pick_place"]))
        if number is None:
            profile["travel"] = pose
            label = "Travel clearance"
        else:
            profile["blocks"][str(number)][endpoint][height] = pose
            label = f"Block {number} {endpoint} {'Hover' if height == 'up' else 'Down'}"
        try:
            self.cal.save()
        except Exception as exc:
            saved = False
            self.cal.data = before
            messagebox.showerror("Position not saved", str(exc))
            self.pnp_progress_var.set("Save failed; previous positions were kept.")
        else:
            self.pnp_progress_var.set(f"Saved {label} to {self.cal.path.name}.")
        self._refresh_pnp_ui()
        return saved

    def _save_pnp_override(self, number, endpoint, height, values: dict) -> bool:
        if self._seq_steps or self._capture_callback or self.link.configuring:
            self.pnp_progress_var.set("Wait for the routine, capture or settings sync before editing poses.")
            return False
        try:
            pose = {"x_ticks": int(values["x_ticks"])}
            for name in SERVO_NAMES:
                angle = int(values[name])
                cfg = self.cal.data["servos"][name]
                if not int(cfg["min"]) <= angle <= int(cfg["max"]):
                    raise ValueError(f"{SERVO_LABELS[name]} must be within {cfg['min']}–{cfg['max']}°.")
                pose[name] = angle
        except (ValueError, TypeError, KeyError) as exc:
            messagebox.showwarning("Invalid pose", f"Use whole-number ticks and angles. {exc}")
            return False
        return self._store_pnp_pose(number, endpoint, height, pose)

    def _edit_pnp_pose(self, number, endpoint, height) -> None:
        if self._seq_steps or self._capture_callback or self.link.configuring:
            self.pnp_progress_var.set("Wait for the routine, capture or settings sync before editing poses.")
            return
        profile = self.cal.data["pick_place"]
        saved = profile["travel"] if number is None else profile["blocks"][str(number)][endpoint][height]
        initial = saved or {"x_ticks": self.x_ticks, **self.reported_servo_angles}
        title = "Travel pose" if number is None else f"Block {number} {endpoint} {'Hover' if height == 'up' else 'Down'}"
        self._stop_keyboard_belt()
        dialog = tk.Toplevel(self.root)
        dialog.title(f"Edit {title}")
        dialog.transient(self.root)
        dialog.resizable(False, False)
        body = ttk.Frame(dialog, padding=16)
        body.pack(fill=tk.BOTH, expand=True)
        fields = {}
        for row, name in enumerate(("x_ticks", *SERVO_NAMES)):
            label = "X ticks (negative allowed)" if name == "x_ticks" else f"{SERVO_LABELS[name]} angle (°)"
            ttk.Label(body, text=label).grid(row=row, column=0, sticky="w", pady=4)
            fields[name] = tk.StringVar(value=str(initial.get(name, self.reported_servo_angles.get(name, 0))))
            entry = ttk.Entry(body, textvariable=fields[name], width=12)
            entry.grid(row=row, column=1, padx=(12, 0), pady=4)
            if row == 0:
                first_entry = entry
        note = "Saving edits does not move the arm. Routine gripper uses Open / Max presets."
        if number is None:
            note += " Travel playback uses joint angles; its saved X is ignored."
        ttk.Label(body, text=note, wraplength=380).grid(row=5, column=0, columnspan=2, sticky="w", pady=10)

        def close():
            dialog.grab_release()
            dialog.destroy()
            self._enable_keyboard()

        def save():
            if self._save_pnp_override(number, endpoint, height, {n: v.get() for n, v in fields.items()}):
                close()

        buttons = ttk.Frame(body)
        buttons.grid(row=6, column=0, columnspan=2, sticky="e")
        ttk.Button(buttons, text="Cancel", command=close).pack(side=tk.LEFT, padx=4)
        ttk.Button(buttons, text="Save Pose", command=save).pack(side=tk.LEFT)
        dialog.protocol("WM_DELETE_WINDOW", close)
        dialog.bind("<Escape>", lambda _e: close())
        dialog.bind("<Return>", lambda _e: save())
        dialog.grab_set()
        first_entry.focus_set()

    def _set_seq_buttons_state(self, state: str) -> None:
        for button in self.pnp_teach_buttons:
            button.configure(state=state)
        for button in [*self.pnp_run_buttons.values(), self.pnp_run_all_btn]:
            button.configure(state=tk.NORMAL)
        if state == tk.NORMAL:
            self._refresh_pnp_ui()

    def _start_pick_place(self, block_ids: list[int]) -> None:
        if not self._manual_motion_ready():
            self.pnp_progress_var.set(self.manual_status_var.get())
            return
        if self._capture_callback or self._pending_servo_targets or self.link.belt_busy or self.link.servo_busy:
            self.pnp_progress_var.set("Wait for manual motion/capture to finish, or press STOP, before running.")
            return
        if self.calibration_unlocked.get():
            self.pnp_progress_var.set("Turn off calibration Unlock before running pick and place.")
            return
        if not self.pnp_reference_var.get():
            self.pnp_progress_var.set("Set belt X zero at its physical reference, then confirm the reference checkbox.")
            return
        try:
            steps = build_pick_place_sequence(self.cal, block_ids, self.reported_servo_angles["gripper"])
        except (ValueError, KeyError, TypeError) as exc:
            messagebox.showwarning("Teach positions first", str(exc))
            return
        self._seq_steps = steps
        self._seq_index = 0
        self._seq_waiting_for = None
        self._set_seq_buttons_state(tk.DISABLED)
        self._run_next_seq_step()

    def _run_next_seq_step(self) -> None:
        self._seq_after_id = None
        self._seq_waiting_for = None
        if self._seq_index >= len(self._seq_steps):
            self._seq_steps = []
            self._seq_index = 0
            self._set_seq_buttons_state(tk.NORMAL)
            self.pnp_progress_var.set("Pick and place complete. Arm is at travel clearance.")
            self.live_state_var.set("Idle")
            return
        step = self._seq_steps[self._seq_index]
        status = f"{self._seq_index + 1}/{len(self._seq_steps)} — {step['label']}"
        self.pnp_progress_var.set(status)
        self.live_state_var.set(status)
        self._seq_waiting_for = step["wait_for"]
        self._seq_settle_ms = int(step["settle_ms"])
        self._seq_index += 1
        for command in step["cmds"]:
            if not self.link.send(command):
                self._abort_pick_place("Command could not be sent. Check connection and settings sync.")
                return
        self._seq_after_id = self.root.after(int(step["timeout_ms"]), self._on_seq_timeout)

    def _abort_pick_place(self, reason: str) -> None:
        step = self._seq_steps[self._seq_index - 1] if self._seq_steps and self._seq_index else None
        detail = f"{step['label']}: {reason}" if step else reason
        self._emergency_stop()
        text = f"Stopped: {detail}. No later steps were sent."
        self.pnp_progress_var.set(text)
        self.manual_status_var.set(text)
        self._log("SYS", text)

    def _on_seq_timeout(self) -> None:
        self._seq_after_id = None
        step = self._seq_steps[self._seq_index - 1]
        command = "; ".join(step["cmds"])
        position = (f"last X={self.x_ticks} ticks" if self._seq_waiting_for == "OK ARRIVED"
                    else f"last reported angles={self.reported_servo_angles}")
        self._abort_pick_place(f"timed out after {step['timeout_ms'] / 1000:g}s waiting for "
                              f"{self._seq_waiting_for}; sent {command}; {position}")

    def _refresh_ports(self) -> None:
        ports = self.link.list_ports()
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("")

    def _on_sim_toggle(self) -> None:
        self._home_on_connect = False
        self._connect_ping_pending = False
        self._switch_home_confirmed = False
        self.link.homing = False
        self._reset_encoder_monitor()
        if self._seq_steps:
            self._abort_pick_place("Simulation/connection mode changed")
        self.pnp_reference_var.set(False)
        enabled = self.sim_var.get()
        if self.link.connected:
            self._emergency_stop()
            self.link.send("CALIB 0")
        self.calibration_unlocked.set(False)
        self._refresh_servo_ranges()
        self.link.set_simulation(enabled)
        self._update_conn_badge()

    def _toggle_connect(self) -> None:
        self._switch_home_confirmed = False
        self.link.homing = False
        self._reset_encoder_monitor()
        if self._seq_steps:
            self._abort_pick_place("Connection changed")
        self.pnp_reference_var.set(False)
        if self.link.connected:
            self._emergency_stop()
            self.link.send("CALIB 0")
            self.calibration_unlocked.set(False)
            self._refresh_servo_ranges()
            self.link.disconnect()
            self._update_conn_badge()
            return
        port = self.port_var.get().strip()
        baud = int(self.baud_var.get() or 115200)
        try:
            self.sim_var.set(False)
            self.link.connect(port, baud)
            self._home_on_connect = True
            self._connect_ping_pending = True
            self._connect_ping_time = 0.0
            self.manual_status_var.set("Connected; waiting for Arduino, then syncing settings and calibrating X…")
            self.x_cal_status_var.set("Waiting for Arduino connection before X calibration…")
        except Exception as exc:
            self.sim_var.set(True)
            self.link.set_simulation(True)
            messagebox.showerror("Serial Connection Failed", str(exc))
        self._update_conn_badge()

    def _update_conn_badge(self) -> None:
        if self.link.connected:
            self.conn_status_lbl.config(text="HOMING" if self.link.homing else "CONNECTED", bg="#b7791f" if self.link.homing else "#2f855a")
            self.connect_btn.config(text="Disconnect")
        elif self.link.simulation:
            self.conn_status_lbl.config(text="SIMULATION", bg="#2b6cb0")
            self.connect_btn.config(text="Connect")
        else:
            self.conn_status_lbl.config(text="DISCONNECTED", bg="#718096")
            self.connect_btn.config(text="Connect")

    def _emergency_stop(self) -> None:
        self._home_on_connect = False
        self._connect_ping_pending = False
        if self.link.homing:
            self.x_cal_status_var.set("X calibration stopped. Use Calibrate X to retry.")
            self.link.homing = False
            self.link.ready = False
            self._switch_home_confirmed = False
            self.pnp_reference_var.set(False)
        self._clear_belt_key()
        self._jog_held = False
        for name, job in self._slider_after_id.items():
            if job:
                self.root.after_cancel(job)
                self._slider_after_id[name] = None
        if self._cfg_expected:
            self._config_failed("Cancelled by STOP")
        if self._seq_after_id is not None:
            try:
                self.root.after_cancel(self._seq_after_id)
            except Exception:
                pass
            self._seq_after_id = None
        self._seq_steps = []
        self._seq_index = 0
        self._seq_waiting_for = None
        self._set_seq_buttons_state(tk.NORMAL)
        self.pnp_progress_var.set("EMERGENCY STOP triggered.")
        self.live_state_var.set("STOPPED")
        self.link.send("STOP")

    def _poll_loop(self) -> None:
        self.link.tick_simulation()
        for kind, text in self.link.poll_messages():
            self._log(kind, text)
            if kind == "RX":
                if text == "PONG" and self._connect_ping_pending:
                    self._connect_ping_pending = False
                    self.link.ready = True
                    self._sync_controller_settings()
                if text == "OK HOMING_X":
                    self.link.homing = True
                    self.link.ready = False
                    self._switch_home_confirmed = False
                    self.pnp_reference_var.set(False)
                    self.manual_status_var.set(f"Seeking left switch at PWM {self.cal.data['x_axis']['home_pwm']}. STOP cancels.")
                    self.pnp_progress_var.set("Homing belt to left switch. Waiting for X = 0.")
                    self.x_cal_status_var.set(f"Calibrating X… seeking LEFT, PWM {self.cal.data['x_axis']['home_pwm']}, until switch contact.")
                if text == "OK XMANUAL":
                    self.link.homing = False
                    self._switch_home_confirmed = False
                    self.pnp_reference_var.set(False)
                    self.x_cal_status_var.set("Manual X calibration: use Z/Left and X/Right. Switch contact sets X=0 and stops.")
                if text == "OK XLIMIT_ZERO":
                    self._switch_home_confirmed = True
                    self.pnp_reference_var.set(True)
                    self.link.belt_busy = False
                    self._stop_keyboard_belt()
                    self.x_cal_status_var.set("X zero set at left switch. Left travel blocked while pressed; Right is allowed.")
                    self.manual_status_var.set(self.x_cal_status_var.get())
                    self.pnp_progress_var.set(self.x_cal_status_var.get())
                if text.startswith("OK XZERO_FOUND "):
                    target = text.split()[-1]
                    self.x_cal_status_var.set(f"Calibrating X… switch zero found; moving to X Home {target} ticks.")
                if text == "OK XHOMED":
                    self._switch_home_confirmed = True
                    self.link.homing = False
                    self.link.belt_busy = False
                    self.pnp_reference_var.set(True)
                    self.pnp_progress_var.set("X calibration complete. X Home reached; syncing settings…")
                    self.x_cal_status_var.set("X calibration complete — at X Home. Switch remains X = 0.")
                if text == "OK READY" and not self._home_on_connect:
                    self._reset_encoder_monitor()
                    if self._seq_steps:
                        self._abort_pick_place("Arduino reset during the run")
                    self.pnp_reference_var.set(self._switch_home_confirmed)
                    self.link.homing = False
                    self.link.belt_busy = self.link.servo_busy = False
                    self.link.ready = True
                    self.calibration_unlocked.set(False)
                    self._sync_controller_settings()
                if text.startswith("OK ARRIVED"):
                    self.link.belt_busy = False
                if text == "OK SERVOS_DONE":
                    self.link.servo_busy = False
                if text.startswith("ERR "):
                    if text in {"ERR HOME_TIMEOUT", "ERR HOME_CANCELLED", "ERR HOME_POSITION_TIMEOUT"}:
                        self.link.homing = False
                        self.link.ready = False
                        self._switch_home_confirmed = False
                        self.pnp_reference_var.set(False)
                        self.manual_status_var.set(f"{text}: check D8 switch, motor power and wiring; use Home Belt Left to retry.")
                        self.pnp_progress_var.set(self.manual_status_var.get())
                        self.x_cal_status_var.set(f"X calibration failed: {text.removeprefix('ERR ')}. Check wiring/position and retry.")
                    self.link.belt_busy = self.link.servo_busy = False
                    if self._seq_steps:
                        self._abort_pick_place(text)
                self._handle_config_reply(text)
                if text == "OK STOPPED":
                    self._pending_servo_targets.clear()
                    self._dragging_servos.clear()
                    if self._capture_callback is not None:
                        self._capture_stopped = True
                if text == "OK XZERO" and self._capture_callback is not None:
                    self._capture_stopped = True
                if text.startswith("POS "):
                    self._apply_telemetry(text)
                    if self._capture_stopped and self._capture_callback is not None:
                        callback = self._capture_callback
                        self._capture_callback = None
                        self._capture_stopped = False
                        if self._capture_after_id:
                            self.root.after_cancel(self._capture_after_id)
                            self._capture_after_id = None
                        callback()
            if kind == "SYS" and "error" in text.lower():
                self._home_on_connect = False
                self._connect_ping_pending = False
                if self.x_cal_status_var.get().startswith("Calibrating X"):
                    self.x_cal_status_var.set("X calibration interrupted — serial connection error. Reconnect and retry.")
                self.pnp_reference_var.set(False)
                if self._seq_steps:
                    self._abort_pick_place(text)
            if (
                kind == "RX"
                and self._seq_waiting_for is not None
                and text.startswith(self._seq_waiting_for)
            ):
                self._seq_waiting_for = None
                if self._seq_after_id is not None:
                    try:
                        self.root.after_cancel(self._seq_after_id)
                    except Exception:
                        pass
                self._seq_after_id = self.root.after(self._seq_settle_ms, self._run_next_seq_step)
        now = time.monotonic()
        if self._connect_ping_pending and self.link.connected and now - self._connect_ping_time >= 1.0:
            self._connect_ping_time = now
            self.link.send("PING")
        if (now - self._last_status_request >= 0.5
                and (self.link.simulation or (self.link.connected and self.link.ready))
                and not self.link.configuring and self._capture_callback is None):
            self._last_status_request = now
            self.link.send("STATUS")
        self._update_encoder_monitor(now)
        self._update_switch_status(now)
        self._update_conn_badge()
        self._update_keyboard_status()
        self._poll_after_id = self.root.after(50, self._poll_loop)

    def _reset_encoder_monitor(self) -> None:
        self._switch_last_rx = None
        self._encoder_last_rx = self._encoder_last_count = self._encoder_last_change = None
        self._encoder_delta = 0
        self._last_status_request = 0.0

    def _update_encoder_monitor(self, now: float) -> None:
        mode = "SIMULATED" if self.link.simulation else "LIVE"
        if not self.link.simulation and not self.link.connected:
            status = "disconnected"
        elif self._encoder_last_rx is None:
            status = "waiting for telemetry"
        elif now - self._encoder_last_rx > 2.0:
            status = "telemetry stale — check connection"
        else:
            count = self._encoder_last_count
            if self._encoder_last_change is None:
                activity = "no count change observed yet"
            else:
                activity = f"last change {now - self._encoder_last_change:.1f}s ago (Δ {self._encoder_delta:+d})"
            status = f"{count} ticks | telemetry OK | {activity}"
        self.encoder_status_var.set(f"Encoder [{mode}]: {status}")

    def _update_switch_status(self, now: float) -> None:
        mode = "SIMULATED" if self.link.simulation else "LIVE"
        if not self.link.simulation and not self.link.connected:
            state = "disconnected"
        elif self._switch_last_rx is None:
            state = "waiting for telemetry"
        elif now - self._switch_last_rx > 2:
            state = "telemetry stale"
        else:
            state = "PRESSED" if self._switch_pressed else "NOT PRESSED"
        self.switch_status_var.set(f"Left switch [{mode}]: {state}")

    def _update_live_status_strip(self) -> None:
        x_mm = self.cal.ticks_to_mm(self.x_ticks)
        self.live_x_var.set(f"Belt X: {self.x_ticks} ticks ({x_mm:.1f} mm)")
        self.live_servos_var.set(
            f"Base:{self.reported_servo_angles['base']}°  "
            f"Link1:{self.reported_servo_angles['link1']}°  "
            f"Link2:{self.reported_servo_angles['link2']}°  "
            f"Gripper:{self.reported_servo_angles['gripper']}°"
        )

    def _apply_telemetry(self, line: str) -> None:
        tokens = line.split()[1:]
        parsed: dict[str, str] = {}
        for tok in tokens:
            if ":" in tok:
                k, v = tok.split(":", 1)
                parsed[k] = v
        if parsed.get("LIM") in {"0", "1"}:
            self._switch_pressed = parsed["LIM"] == "1"
            self._switch_last_rx = time.monotonic()
        if "X" in parsed:
            try:
                count = int(parsed["X"])
                now = time.monotonic()
                if self._encoder_last_count is not None and count != self._encoder_last_count:
                    self._encoder_delta = count - self._encoder_last_count
                    self._encoder_last_change = now
                self._encoder_last_count = count
                self._encoder_last_rx = now
                self.x_ticks = count
                self.x_ticks_var.set(str(self.x_ticks))
                self.x_mm_var.set(f"{self.cal.ticks_to_mm(self.x_ticks):.1f} mm")
            except ValueError:
                pass
        if "S" in parsed:
            vals = parsed["S"].split(",")
            if len(vals) == 4:
                self._updating_ui = True
                try:
                    for name, raw in zip(SERVO_NAMES, vals):
                        deg = max(0, min(180, int(float(raw))))
                        self.reported_servo_angles[name] = deg
                        self.reported_servo_vars[name].set(f"Reported: {deg}°")
                        pending = self._pending_servo_targets.get(name)
                        if pending == deg and self._slider_after_id[name] is None:
                            self._pending_servo_targets.pop(name, None)
                        if name not in self._pending_servo_targets and name not in self._dragging_servos:
                            self.servo_vars[name].set(deg)
                            if name not in self._editing_servo_entries:
                                self.servo_entry_vars[name].set(str(deg))
                except ValueError:
                    pass
                finally:
                    self._updating_ui = False
        self._update_live_status_strip()

    def _log(self, kind: str, text: str) -> None:
        ts = datetime.datetime.now().strftime("%H:%M:%S")
        prefix = {"TX": "TX >>", "RX": "RX <<", "SYS": "SYS  "}.get(kind, kind)
        self.console_text.config(state=tk.NORMAL)
        self.console_text.insert(tk.END, f"[{ts}] {prefix} {text}\n")
        self._console_lines += 1
        if self._console_lines > 500:
            self.console_text.delete("1.0", "2.0")
            self._console_lines -= 1
        self.console_text.see(tk.END)
        self.console_text.config(state=tk.DISABLED)

    def _clear_console(self) -> None:
        self.console_text.config(state=tk.NORMAL)
        self.console_text.delete("1.0", tk.END)
        self.console_text.config(state=tk.DISABLED)
        self._console_lines = 0

    def _send_manual_cmd(self) -> None:
        cmd = self.manual_cmd_var.get().strip()
        if cmd:
            if self._seq_steps:
                if cmd.upper() == "STOP":
                    self._emergency_stop()
                else:
                    self.manual_status_var.set("Press STOP before sending manual commands during a run.")
                return
            self.link.send(cmd)
            self.manual_cmd_var.set("")

    # ------------------------------------------------------------------
    # Manual Servo & Belt Actions
    # ------------------------------------------------------------------
    def _manual_clamp(self, name: str, deg: float) -> int:
        if self.calibration_unlocked.get():
            return max(0, min(180, int(round(deg))))
        return self.cal.clamp_servo(name, deg)

    def _refresh_servo_ranges(self) -> None:
        self._updating_ui = True
        try:
            for name in SERVO_NAMES:
                cfg = self.cal.data["servos"][name]
                lo, hi = (0, 180) if self.calibration_unlocked.get() else (cfg["min"], cfg["max"])
                self.servo_scales[name].configure(from_=lo, to=hi)
                self.servo_home_labels[name].set(f"Home: {cfg['home']}°")
        finally:
            self._updating_ui = False

    def _toggle_calibration_unlock(self) -> None:
        if self._cfg_expected or (not self.link.simulation and not self.link.ready):
            self.calibration_unlocked.set(False)
            self.manual_status_var.set("Connect and wait for settings sync before unlocking calibration.")
            return
        self._emergency_stop()
        self.link.send(f"CALIB {int(self.calibration_unlocked.get())}")
        self._refresh_servo_ranges()
        self.manual_status_var.set("Calibration unlocked: nudge slowly; capture limits before mechanical stops." if self.calibration_unlocked.get() else "Saved limits enabled. Save settings to keep your calibration.")

    def _capture_current(self, callback) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before teaching or capturing a pose during a run.")
            return
        if self._cfg_expected or self._capture_callback:
            self.manual_status_var.set("Wait for the current capture/settings sync to finish.")
            return
        if not self.link.simulation and not (self.link.connected and self.link.ready):
            self.manual_status_var.set("Connect to Arduino or enable Simulation before capturing a position.")
            return
        # Freeze movement and use the following telemetry, not a slider's future target.
        for name, job in self._slider_after_id.items():
            if job:
                self.root.after_cancel(job)
                self._slider_after_id[name] = None
        self._capture_callback = callback
        self._capture_stopped = False
        self._capture_after_id = self.root.after(3000, self._capture_failed)
        self._emergency_stop()

    def _capture_failed(self) -> None:
        self._capture_callback = None
        self._capture_stopped = False
        self._capture_after_id = None
        self.manual_status_var.set("Capture failed: Arduino did not return a stopped position. Check the connection and retry.")
        self._refresh_pnp_ui()

    def _capture_servo(self, name: str, field: str) -> None:
        deg = self.reported_servo_angles[name]
        cfg = self.cal.data["servos"][name]
        if field == "home":
            cfg["home"] = deg
            self.cal.data["poses"]["home"][name] = deg
        else:
            other = cfg["max" if field == "min" else "min"]
            if (field == "min" and deg > other) or (field == "max" and deg < other):
                self.manual_status_var.set("Min must be ≤ Max. Update the opposite limit first if needed.")
                return
            cfg[field] = deg
            self.servo_min_vars[name].set(cfg["min"])
            self.servo_max_vars[name].set(cfg["max"])
            self.link.send(f"LIMITS {SERVO_NAMES.index(name)} {cfg['min']} {cfg['max']}")
        self._refresh_servo_ranges()
        self.manual_status_var.set(f"Captured {SERVO_LABELS[name]} {field.title()} = {deg}°. Save settings to keep it.")

    def _save_all_home(self) -> None:
        # Belt zero now belongs to the fixed left switch, not the current carriage position.
        self._save_home_at_zero()

    def _home_belt_to_switch(self) -> None:
        if self._seq_steps or self._capture_callback or self.link.configuring:
            self.pnp_progress_var.set("Stop the routine or wait for capture/settings sync before homing.")
            return
        if not self.link.simulation and not self.link.connected:
            self.manual_status_var.set("Connect Arduino before homing the belt.")
            return
        self._switch_home_confirmed = False
        self.pnp_reference_var.set(False)
        self._emergency_stop()
        self.link.send("XHOME")

    def _manual_x_calibration(self) -> None:
        if self._seq_steps or self._capture_callback or self.link.configuring:
            self.manual_status_var.set("Stop the routine or wait for capture/settings sync before manual calibration.")
            return
        if not self.link.simulation and not self.link.connected:
            self.manual_status_var.set("Connect Arduino before manual X calibration.")
            return
        self._emergency_stop()
        self._switch_home_confirmed = False
        self.pnp_reference_var.set(False)
        self.link.send("XMANUAL")

    def _capture_x_home(self) -> None:
        self.x_home_var.set(str(self.x_ticks))
        self._save_x_home()

    def _save_x_home(self) -> None:
        if (self._seq_steps or self._capture_callback or self.link.configuring or self.link.homing
                or self.link.belt_busy or self.link.servo_busy):
            self.manual_status_var.set("Wait for movement/calibration to finish before saving X Home.")
            return
        try:
            home = int(self.x_home_var.get())
            if not 0 <= home <= 2147483647:
                raise ValueError
        except (ValueError, tk.TclError):
            messagebox.showwarning("Invalid X Home", "Enter whole-number ticks, 0 or positive, right of the left switch.")
            return
        previous = self.cal.data["x_axis"]["home_ticks"]
        self.cal.data["x_axis"]["home_ticks"] = home
        try:
            self.cal.save()
        except Exception as exc:
            self.cal.data["x_axis"]["home_ticks"] = previous
            messagebox.showerror("X Home not saved", str(exc))
            return
        self._sync_controller_settings(persist=True)
        self.x_cal_status_var.set(f"X Home saved as {home} ticks. Calibrate X to move there after finding switch zero.")

    def _save_home_pwm(self) -> None:
        if not self._manual_motion_ready() or self.link.belt_busy or self.link.servo_busy:
            return
        try:
            pwm = int(self.home_pwm_var.get())
            if not 1 <= pwm <= 255:
                raise ValueError
        except (ValueError, tk.TclError):
            messagebox.showwarning("Invalid calibration speed", "Enter whole-number PWM from 1 to 255.")
            return
        previous = self.cal.data["x_axis"]["home_pwm"]
        self.cal.data["x_axis"]["home_pwm"] = pwm
        try:
            self.cal.save()
        except Exception as exc:
            self.cal.data["x_axis"]["home_pwm"] = previous
            messagebox.showerror("Calibration speed not saved", str(exc))
            return
        self._sync_controller_settings(persist=True)

    def _save_home_at_zero(self) -> None:
        self._save_named_pose("home")
        self._save_calibration()

    def _set_x_zero(self) -> None:
        self._capture_current(self._zero_captured_x)

    def _zero_captured_x(self, after_zero=None) -> None:
        offset = self.x_ticks
        self.pnp_reference_var.set(False)

        def confirmed():
            if self.x_ticks != 0:
                self.manual_status_var.set("X zero failed: Arduino did not report zero. Retry with the belt stopped.")
                return
            shift_saved_x(self.cal.data, offset)
            self._reset_encoder_monitor()
            self._sync_ui_from_calibration()
            self.pnp_reference_var.set(True)
            self._refresh_pnp_ui()
            if after_zero is not None:
                after_zero()
            else:
                try:
                    self.cal.save()
                except Exception as exc:
                    messagebox.showerror("X reference not saved", str(exc))
                    self.manual_status_var.set("X = 0 confirmed, but the new reference could not be saved to disk.")
                else:
                    self.manual_status_var.set("X = 0 confirmed. Saved positions shifted to the new reference.")

        self._capture_callback = confirmed
        self._capture_stopped = False
        self._capture_after_id = self.root.after(3000, self._capture_failed)
        if not self.link.send("XZERO"):
            self.root.after_cancel(self._capture_after_id)
            self._capture_failed()

    def _manual_motion_ready(self) -> bool:
        if self.link.homing:
            self.manual_status_var.set("Wait for belt homing to finish. STOP cancels.")
            return False
        if self._capture_callback is not None:
            self.manual_status_var.set("Wait for position capture/X zero to finish before moving.")
            return False
        if self._seq_steps:
            self.manual_status_var.set("Pick and place is running. Press STOP before using manual controls.")
            return False
        if self.link.configuring or (not self.link.simulation and not (self.link.connected and self.link.ready)):
            self.manual_status_var.set("Connect and wait for settings sync before moving the servos.")
            return False
        return True

    def _on_servo_slider(self, name: str, raw_val: str) -> None:
        if self._updating_ui:
            return
        if not self._manual_motion_ready():
            self._updating_ui = True
            try:
                self.servo_vars[name].set(self.reported_servo_angles[name])
            finally:
                self._updating_ui = False
            return
        deg = self._manual_clamp(name, float(raw_val))
        self._updating_ui = True
        try:
            self.servo_vars[name].set(deg)
            self.servo_entry_vars[name].set(str(deg))
        finally:
            self._updating_ui = False
        self._update_live_status_strip()

        self._pending_servo_targets[name] = deg
        # Throttle rather than debounce: keep sending the latest target while dragging.
        if self._slider_after_id[name] is None:
            idx = SERVO_NAMES.index(name)
            self._slider_after_id[name] = self.root.after(
                60, lambda s=name, i=idx: self._flush_servo_slider(s, i)
            )

    def _flush_servo_slider(self, name: str, idx: int) -> None:
        self._slider_after_id[name] = None
        target = self._pending_servo_targets.get(name)
        if target is not None:
            self.link.send(f"J {idx} {target}")

    def _release_servo_slider(self, name: str) -> None:
        self._dragging_servos.discard(name)
        job = self._slider_after_id[name]
        if job:
            self.root.after_cancel(job)
        self._flush_servo_slider(name, SERVO_NAMES.index(name))

    @staticmethod
    def _is_text_input(widget) -> bool:
        return widget is not None and widget.winfo_class() in {"Entry", "TEntry", "Spinbox", "TSpinbox", "TCombobox", "Text"}

    def _keyboard_focus(self):
        try:
            return self.root.focus_get()
        except (KeyError, tk.TclError):
            # Ttk dropdown popups exist in Tcl but have no Python widget wrapper.
            return None

    def _enable_keyboard(self) -> None:
        try:
            grabbed = self.root.grab_current()
        except (KeyError, tk.TclError):
            self._update_keyboard_status()
            return
        if grabbed is None:
            self.root.focus_set()
        self._update_keyboard_status()

    def _on_control_click(self, event) -> None:
        if isinstance(event.widget, tk.Misc) and event.widget.winfo_toplevel() == self.root and not self._is_text_input(event.widget):
            self.root.after_idle(self._enable_keyboard)

    def _update_keyboard_status(self) -> None:
        focus = self._keyboard_focus()
        if self.link.homing:
            status = "Keys paused: homing to left switch. Esc = STOP."
        elif self._seq_steps:
            status = "Keys paused: routine running. Esc = STOP."
        elif self._capture_callback or self.link.configuring:
            status = "Keys paused: capture/settings sync in progress."
        elif focus is None or focus.winfo_toplevel() != self.root or self._is_text_input(focus):
            status = "Keys paused for typing/focus — click Enable Keyboard."
        elif self.notebook.select() not in {str(self.tab_manual), str(self.tab_pnp)}:
            status = "Movement keys work in Manual and Pick & Place."
        elif not self.link.simulation and not (self.link.connected and self.link.ready):
            status = "Keys paused: connect Arduino and wait for sync."
        else:
            status = "Keyboard active: Q/A W/S E/D R/F · belt Z/X · Esc STOP."
        self.keyboard_status_var.set(status)

    def _on_manual_key(self, event):
        if event.keysym == "Escape":
            self._emergency_stop()
            return "break"
        if self.notebook.select() not in {str(self.tab_manual), str(self.tab_pnp)}:
            return
        # Keep ordinary text editing, modified shortcuts and dialogs independent of motion.
        focus = self._keyboard_focus()
        if (focus is None or focus.winfo_toplevel() != self.root
                or self._is_text_input(focus)
                or event.state & (0x4 | 0x8 | 0x40 | 0x80)):
            return
        key = event.keysym.lower()
        if key in ("z", "x"):
            if self._belt_release_after is not None:
                self.root.after_cancel(self._belt_release_after)
                self._belt_release_after = None
            if self._belt_key != key:
                self._start_jog(1 if key == "z" else -1)
                if self._jog_held:
                    self._belt_key = key
            return "break"
        for name, (minus, plus) in SERVO_KEYS.items():
            if key in (minus, plus):
                if self._capture_callback is None:
                    self._nudge_servo(name, -1 if key == minus else 1)
                return "break"

    def _on_manual_key_release(self, event):
        if event.keysym.lower() == self._belt_key:
            if self._belt_release_after is not None:
                self.root.after_cancel(self._belt_release_after)
            # Linux auto-repeat can send release/press pairs; the next press cancels this.
            self._belt_release_after = self.root.after(40, self._stop_keyboard_belt)
            return "break"

    def _clear_belt_key(self) -> None:
        if self._belt_release_after is not None:
            self.root.after_cancel(self._belt_release_after)
            self._belt_release_after = None
        self._belt_key = None

    def _stop_keyboard_belt(self) -> None:
        if self._belt_key is not None:
            self._stop_jog()

    def _nudge_servo(self, name: str, delta: int) -> None:
        deg = self._manual_clamp(name, self.servo_vars[name].get() + delta)
        self._set_single_servo(name, deg)

    def _set_servo_from_entry(self, name: str) -> None:
        try:
            raw = float(self.servo_entry_vars[name].get())
        except ValueError:
            messagebox.showwarning("Invalid Angle", f"Enter a numeric angle for {SERVO_LABELS[name]}.")
            return
        self._set_single_servo(name, self._manual_clamp(name, raw))

    def _set_single_servo(self, name: str, deg: int) -> None:
        if not self._manual_motion_ready():
            return
        job = self._slider_after_id[name]
        if job:
            self.root.after_cancel(job)
            self._slider_after_id[name] = None
        self._pending_servo_targets[name] = deg
        self._updating_ui = True
        try:
            self.servo_vars[name].set(deg)
            self.servo_entry_vars[name].set(str(deg))
        finally:
            self._updating_ui = False
        self._update_live_status_strip()
        self.link.send(f"J {SERVO_NAMES.index(name)} {deg}")

    def _update_servo_limits(self, name: str, send: bool = True) -> bool:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        try:
            lo = int(self.servo_min_vars[name].get())
            hi = int(self.servo_max_vars[name].get())
        except (tk.TclError, ValueError):
            return False
        if not 0 <= lo <= hi <= 180:
            self.manual_status_var.set("Limits must satisfy 0 ≤ Min ≤ Max ≤ 180.")
            return False
        self.cal.data["servos"][name].update(min=lo, max=hi)
        self._refresh_servo_ranges()
        if send and not self._cfg_expected:
            self.link.send(f"LIMITS {SERVO_NAMES.index(name)} {lo} {hi}")
        return True

    def _send_all_servos(self) -> None:
        if not self._manual_motion_ready():
            return
        for name, job in self._slider_after_id.items():
            if job:
                self.root.after_cancel(job)
                self._slider_after_id[name] = None
        vals = [self._manual_clamp(n, self.servo_vars[n].get()) for n in SERVO_NAMES]
        self._pending_servo_targets.update(zip(SERVO_NAMES, vals))
        self.link.send(f"S {vals[0]} {vals[1]} {vals[2]} {vals[3]}")

    def _apply_arm_pose(self, base: int, link1: int, link2: int, gripper: int | None = None) -> None:
        if not self._manual_motion_ready():
            return
        g = self.servo_vars["gripper"].get() if gripper is None else gripper
        vals = {
            "base": self._manual_clamp("base", base),
            "link1": self._manual_clamp("link1", link1),
            "link2": self._manual_clamp("link2", link2),
            "gripper": self._manual_clamp("gripper", g),
        }
        for name, job in self._slider_after_id.items():
            if job:
                self.root.after_cancel(job)
                self._slider_after_id[name] = None
        self._pending_servo_targets.update(vals)
        self._updating_ui = True
        try:
            for n in SERVO_NAMES:
                self.servo_vars[n].set(vals[n])
                self.servo_entry_vars[n].set(str(vals[n]))
        finally:
            self._updating_ui = False
        self._update_live_status_strip()
        self.link.send(f"S {vals['base']} {vals['link1']} {vals['link2']} {vals['gripper']}")

    def _gripper_open(self) -> None:
        deg = self.cal.clamp_servo("gripper", self.cal.data["servos"]["gripper"]["open"])
        self._set_single_servo("gripper", deg)

    def _gripper_close(self) -> None:
        deg = self.cal.clamp_servo("gripper", self.cal.data["servos"]["gripper"]["close"])
        self._set_single_servo("gripper", deg)

    def _move_home_pose(self) -> None:
        if self._capture_callback is not None:
            self.manual_status_var.set("Wait for position capture to finish before going Home.")
            return
        p = self.cal.data["poses"]["home"]
        self._apply_arm_pose(p["base"], p["link1"], p["link2"], p["gripper"])

    def _move_pickup_pose(self) -> None:
        p = self.cal.data["poses"]["pickup"]
        self.link.send(f"XGO {int(p['x_ticks'])}")
        self._apply_arm_pose(p["base"], p["link1"], p["link2"], p["gripper"])

    def _start_jog(self, direction: int) -> None:
        if not self._manual_motion_ready():
            return
        if self._capture_callback is not None:
            self.manual_status_var.set("Wait for position capture to finish before moving the belt.")
            return
        try:
            pwm = max(60, min(255, int(self.jog_pwm_var.get())))
        except (tk.TclError, ValueError):
            pwm = 140
        self.cal.data["x_axis"]["jog_pwm"] = pwm
        self._jog_held = self.link.send(f"JOG {direction * pwm}")

    def _stop_jog(self) -> None:
        self._clear_belt_key()
        self._jog_held = False
        self.link.send("JOG 0")

    def _stop_held_jog(self) -> None:
        if self._jog_held:
            self._stop_jog()

    def _step_x(self, direction: int) -> None:
        if not self._manual_motion_ready():
            return
        try:
            step = max(1, int(self.step_ticks_var.get()))
        except (tk.TclError, ValueError):
            step = 50
        self.cal.data["x_axis"]["step_ticks"] = step
        self.link.send(f"XSTEP {direction * step}")

    def _go_to_x(self) -> None:
        if not self._manual_motion_ready():
            return
        try:
            val = float(self.goto_x_var.get())
        except ValueError:
            messagebox.showwarning("Invalid X", "Enter a numeric X target.")
            return
        ticks = self.cal.mm_to_ticks(val) if self.goto_x_unit_var.get() == "mm" else int(round(val))
        self.link.send(f"XGO {ticks}")

    # ------------------------------------------------------------------
    # Calibration Tab Actions
    # ------------------------------------------------------------------
    def _pull_cal_entries(self) -> None:
        """Read editable numeric fields from Calibration tab into self.cal.data."""
        x = self.cal.data["x_axis"]
        try:
            home_ticks = int(self.x_home_var.get())
            if not 0 <= home_ticks <= 2147483647:
                raise ValueError("X Home must be whole-number ticks, 0 or positive.")
            x["home_ticks"] = home_ticks
            x["zero_ticks"] = int(float(self.x_zero_ticks_var.get()))
            x["zero_mm"] = float(self.x_zero_mm_var.get())
            x["max_ticks"] = int(float(self.x_max_ticks_var.get()))
            x["max_mm"] = float(self.x_max_mm_var.get())
            for idx, (tv, mv) in self.x_step_vars.items():
                x["steps"][idx]["ticks"] = int(float(tv.get()))
                x["steps"][idx]["mm"] = float(mv.get())
            x["pid"] = {
                "kp": float(self.kp_var.get()),
                "ki": float(self.ki_var.get()),
                "kd": float(self.kd_var.get()),
            }
            if any(not math.isfinite(value) or value < 0 for value in x["pid"].values()):
                raise ValueError("PID gains must be finite and non-negative.")
            self.cal.data["motion"] = {
                "servo_ms_per_deg": speed_percent_to_ms(self.servo_speed_var.get()),
                "belt_min_pwm": max(0, min(200, int(float(self.belt_min_pwm_var.get())))),
                "belt_max_pwm": max(60, min(255, int(float(self.belt_max_pwm_var.get())))),
                "belt_tol_ticks": int(self.belt_tol_var.get()),
                "belt_ramp_step": max(2, min(100, int(float(self.belt_ramp_var.get())))),
            }
            motion = self.cal.data["motion"]
            if not 1 <= motion["belt_tol_ticks"] <= 32767:
                raise ValueError("Arrival window must be a whole number from 1 to 32767 ticks (Arduino storage range).")
            if motion["belt_min_pwm"] > motion["belt_max_pwm"]:
                raise ValueError("Belt Min PWM must be ≤ Max PWM.")
            y = self.cal.data["y_axis"]
            y["zero"]["mm"] = float(self.y_zero_mm_var.get())
            y["max"]["mm"] = float(self.y_max_mm_var.get())
            for idx, (mv, _u, _d) in self.y_step_vars.items():
                y["steps"][idx]["mm"] = float(mv.get())
        except ValueError as exc:
            raise ValueError(f"Check calibration numeric entries: {exc}") from exc

    def _safe_pull_cal_entries(self, title: str = "Invalid Calibration Entry") -> bool:
        """Pull calibration fields with user-friendly validation warning on parse failure."""
        try:
            self._pull_cal_entries()
            return True
        except ValueError as exc:
            messagebox.showwarning(title, str(exc))
            return False

    def _sync_ui_from_calibration(self) -> None:
        x = self.cal.data["x_axis"]
        self.x_zero_ticks_var.set(str(x["zero_ticks"]))
        self.x_zero_mm_var.set(str(x["zero_mm"]))
        self.x_home_var.set(str(x["home_ticks"]))
        self.x_max_ticks_var.set(str(x["max_ticks"]))
        self.x_max_mm_var.set(str(x["max_mm"]))
        self.x_scale_lbl_var.set(f"Ticks/mm: {self.cal.ticks_per_mm():.3f}")
        self.jog_pwm_var.set(int(x["jog_pwm"]))
        self.step_ticks_var.set(int(x["step_ticks"]))

        for idx, (tv, mv) in self.x_step_vars.items():
            tv.set(str(x["steps"][idx]["ticks"]))
            mv.set(str(x["steps"][idx]["mm"]))

        pid = x["pid"]
        self.kp_var.set(str(pid["kp"]))
        self.ki_var.set(str(pid["ki"]))
        self.kd_var.set(str(pid["kd"]))

        mot = self.cal.data.get("motion", DEFAULT_CALIBRATION["motion"])
        self.servo_speed_var.set(str(speed_ms_to_percent(mot["servo_ms_per_deg"])))
        self.belt_min_pwm_var.set(str(int(mot["belt_min_pwm"])))
        self.belt_max_pwm_var.set(str(int(mot["belt_max_pwm"])))
        self.belt_tol_var.set(str(int(mot["belt_tol_ticks"])))
        self.belt_ramp_var.set(str(int(mot["belt_ramp_step"])))

        y = self.cal.data["y_axis"]
        self.y_zero_mm_var.set(str(y["zero"]["mm"]))
        self.y_max_mm_var.set(str(y["max"]["mm"]))
        self.y_zero_pose_var.set(self._fmt_pose(y["zero"]))
        self.y_max_pose_var.set(self._fmt_pose(y["max"]))

        for idx, (mv, uv, dv) in self.y_step_vars.items():
            st = y["steps"][idx]
            mv.set(str(st["mm"]))
            uv.set(self._fmt_pose(st["up"]))
            dv.set(self._fmt_pose(st["down"]))

        self._updating_ui = True
        try:
            for name in SERVO_NAMES:
                cfg = self.cal.data["servos"][name]
                self.servo_min_vars[name].set(int(cfg["min"]))
                self.servo_max_vars[name].set(int(cfg["max"]))
                self.servo_scales[name].configure(
                    from_=0 if self.calibration_unlocked.get() else int(cfg["min"]),
                    to=180 if self.calibration_unlocked.get() else int(cfg["max"]))
                self.servo_home_labels[name].set(f"Home: {cfg['home']}°")
        finally:
            self._updating_ui = False

        self._refresh_pnp_ui()
        self._update_live_status_strip()

    @staticmethod
    def _fmt_pose(pose: dict) -> str:
        return f"B:{int(pose['base'])} L1:{int(pose['link1'])} L2:{int(pose['link2'])}"

    def _capture_x_bound(self, kind: str) -> None:
        if not self._safe_pull_cal_entries("Invalid X Calibration Entry"):
            return
        x = self.cal.data["x_axis"]
        if kind == "zero":
            x["zero_ticks"] = self.x_ticks
        else:
            x["max_ticks"] = self.x_ticks
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Captured X {kind} = {self.x_ticks} ticks.")

    def _go_x_bound(self, kind: str) -> None:
        if not self._manual_motion_ready():
            return
        if not self._safe_pull_cal_entries("Invalid X Calibration Entry"):
            return
        ticks = self.cal.data["x_axis"][f"{kind}_ticks"]
        self.link.send(f"XGO {int(ticks)}")

    def _auto_fill_x_steps(self) -> None:
        if not self._safe_pull_cal_entries("Invalid X Bounds"):
            return
        self.cal.auto_space_x_steps()
        self._sync_ui_from_calibration()
        self.cal_status_var.set("Auto-filled X1, X2, X3 from X Zero to X Max.")

    def _save_x_step(self, idx: str) -> None:
        if not self._safe_pull_cal_entries("Invalid X Step Entry"):
            return
        mm = round(self.cal.ticks_to_mm(self.x_ticks), 2)
        self.cal.data["x_axis"]["steps"][idx] = {"ticks": self.x_ticks, "mm": mm}
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Saved X{idx} = {self.x_ticks} ticks ({mm} mm).")

    def _go_x_step(self, idx: str) -> None:
        if not self._manual_motion_ready():
            return
        if not self._safe_pull_cal_entries("Invalid X Step Entry"):
            return
        ticks = int(self.cal.data["x_axis"]["steps"][idx]["ticks"])
        self.link.send(f"XGO {ticks}")

    def _send_pid(self) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        if not self._safe_pull_cal_entries("Invalid PID"):
            return
        pid = self.cal.data["x_axis"]["pid"]
        self.link.send(f"PID {pid['kp']} {pid['ki']} {pid['kd']}")

    def _send_servo_speed(self) -> None:
        if not self._manual_motion_ready():
            return
        try:
            value = speed_percent_to_ms(self.servo_speed_var.get())
        except (ValueError, tk.TclError):
            messagebox.showwarning("Invalid speed", "Enter 0–100%. 0% is slowest; 100% is fastest.")
            return
        self.cal.data["motion"]["servo_ms_per_deg"] = value
        self.link.send(f"SMOOTH {value}")
        self.manual_status_var.set(f"Requested servo speed {float(self.servo_speed_var.get()):g}%. Save Limits & Settings to keep it.")

    def _send_motion_settings(self) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        if not self._safe_pull_cal_entries("Invalid Motion Settings"):
            return
        mot = self.cal.data["motion"]
        self.link.send(f"SMOOTH {mot['servo_ms_per_deg']}")
        self.link.send(
            f"BELTCFG {mot['belt_min_pwm']} {mot['belt_max_pwm']} "
            f"{mot['belt_tol_ticks']} {mot['belt_ramp_step']}"
        )
        self.cal_status_var.set("Sent motion smoothness & belt settings to controller.")

    def _apply_belt_tolerance(self) -> None:
        if not self._manual_motion_ready():
            self.pnp_progress_var.set(self.manual_status_var.get())
            return
        if self.link.belt_busy or self.link.servo_busy:
            self.pnp_progress_var.set("Wait for motion to finish before applying the arrival window.")
            return
        try:
            tolerance = int(self.belt_tol_var.get())
            if not 1 <= tolerance <= 32767:
                raise ValueError
        except (ValueError, tk.TclError):
            messagebox.showwarning("Invalid arrival window", "Enter a whole number from 1 to 32767 ticks (Arduino storage range).")
            return
        before = self.cal.data["motion"]["belt_tol_ticks"]
        self.cal.data["motion"]["belt_tol_ticks"] = tolerance
        try:
            self.cal.save()
        except Exception as exc:
            self.cal.data["motion"]["belt_tol_ticks"] = before
            messagebox.showerror("Arrival window not saved", str(exc))
            return
        self._sync_controller_settings(persist=True)
        self.pnp_progress_var.set(f"Saved arrival window ±{tolerance} ticks; syncing to Arduino. Wait for settings confirmation.")

    def _sync_controller_settings(self, persist: bool = False) -> None:
        if self._cfg_expected:
            self.manual_status_var.set("Wait for the current settings sync to finish.")
            return
        if not self.link.simulation and not (self.link.connected and self.link.ready):
            self.manual_status_var.set("Saved on PC only. Connect the Arduino, then Save to persist its startup pose.")
            return
        self.link.configuring = True
        self._cfg_persist = persist
        self.calibration_unlocked.set(False)
        self._refresh_servo_ranges()
        commands = [("STOP", "OK STOPPED"), ("CALIB 0", "OK CALIB")]
        for i, name in enumerate(SERVO_NAMES):
            cfg = self.cal.data["servos"][name]
            commands.append((f"LIMITS {i} {cfg['min']} {cfg['max']}", "OK LIMITS"))
        home = self.cal.data["poses"]["home"]
        commands.append(("SETHOME " + " ".join(str(int(home[n])) for n in SERVO_NAMES), "OK SETHOME"))
        commands.append((f"XHOMESET {self.cal.data['x_axis']['home_ticks']}", "OK XHOMESET"))
        commands.append((f"XHOMEPWM {self.cal.data['x_axis']['home_pwm']}", "OK XHOMEPWM"))
        pid = self.cal.data["x_axis"]["pid"]
        mot = self.cal.data["motion"]
        commands.extend([
            (f"PID {pid['kp']} {pid['ki']} {pid['kd']}", "OK PID"),
            (f"SMOOTH {mot['servo_ms_per_deg']}", "OK SMOOTH"),
            (f"BELTCFG {mot['belt_min_pwm']} {mot['belt_max_pwm']} {mot['belt_tol_ticks']} {mot['belt_ramp_step']}", "OK BELTCFG"),
        ])
        if persist:
            commands.append(("SAVECFG", "OK SAVECFG"))
        self._cfg_commands = commands
        self.manual_status_var.set("Syncing settings to Arduino…")
        self._send_next_config_command()

    def _send_next_config_command(self) -> None:
        if not self._cfg_commands:
            self.link.configuring = False
            self._cfg_expected = None
            if self._cfg_persist:
                text = ("Saved on PC and in simulated memory." if self.link.simulation else
                        "Saved on PC and Arduino EEPROM. Servo Home is now the startup pose.")
            else:
                text = "Settings synced. Move sliders, capture limits/Home, then Save to keep them."
            self.manual_status_var.set(text)
            self.cal_status_var.set(text)
            self.link.send("STATUS")
            if self._home_on_connect:
                self._home_on_connect = False
                self._home_belt_to_switch()
            return
        command, self._cfg_expected = self._cfg_commands.pop(0)
        self._cfg_after_id = self.root.after(5000, self._config_failed)
        self.link.send(command, settings=True)

    def _handle_config_reply(self, text: str) -> None:
        if not self._cfg_expected:
            return
        if text.startswith("ERR "):
            self._config_failed(text)
        elif text.startswith(self._cfg_expected):
            if self._cfg_after_id:
                self.root.after_cancel(self._cfg_after_id)
                self._cfg_after_id = None
            self._send_next_config_command()

    def _config_failed(self, reason: str = "Arduino did not acknowledge settings within 5 seconds") -> None:
        self._home_on_connect = False
        self._connect_ping_pending = False
        if self._cfg_after_id:
            self.root.after_cancel(self._cfg_after_id)
            self._cfg_after_id = None
        self.link.configuring = False
        self._cfg_commands.clear()
        self._cfg_expected = None
        text = f"Arduino settings NOT confirmed: {reason}. Re-upload firmware if commands are unsupported."
        self.manual_status_var.set(text)
        self.cal_status_var.set(text)

    def _capture_y_bound(self, kind: str) -> None:
        if not self._safe_pull_cal_entries("Invalid Y Calibration Entry"):
            return
        entry = self.cal.data["y_axis"][kind]
        entry["base"] = self.servo_vars["base"].get()
        entry["link1"] = self.servo_vars["link1"].get()
        entry["link2"] = self.servo_vars["link2"].get()
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Captured Y {kind} pose: {self._fmt_pose(entry)}")

    def _go_y_bound(self, kind: str) -> None:
        p = self.cal.data["y_axis"][kind]
        self._apply_arm_pose(p["base"], p["link1"], p["link2"])

    def _auto_fill_y_steps(self) -> None:
        if not self._safe_pull_cal_entries("Invalid Y Bounds"):
            return
        self.cal.auto_space_y_steps()
        self._sync_ui_from_calibration()
        self.cal_status_var.set("Auto-filled Y1, Y2, Y3 Up/Down poses from Y Zero to Y Max.")

    def _save_y_step(self, idx: str, height: str) -> None:
        if not self._safe_pull_cal_entries("Invalid Y Step Entry"):
            return
        self.cal.data["y_axis"]["steps"][idx][height] = {
            "base": self.servo_vars["base"].get(),
            "link1": self.servo_vars["link1"].get(),
            "link2": self.servo_vars["link2"].get(),
        }
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Saved Y{idx} ({height}) pose.")

    def _go_y_step(self, idx: str, height: str) -> None:
        p = self.cal.data["y_axis"]["steps"][idx][height]
        self._apply_arm_pose(p["base"], p["link1"], p["link2"])

    def _save_gripper_preset(self, key: str) -> None:
        deg = self.reported_servo_angles["gripper"]
        self.cal.data["servos"]["gripper"][key] = deg
        self.cal_status_var.set(f"Saved Gripper {key} = {deg}°.")
        self._refresh_pnp_ui()

    def _save_named_pose(self, key: str) -> None:
        self.cal.data["poses"][key] = {
            "x_ticks": self.x_ticks,
            "base": self.reported_servo_angles["base"],
            "link1": self.reported_servo_angles["link1"],
            "link2": self.reported_servo_angles["link2"],
            "gripper": self.reported_servo_angles["gripper"],
        }
        if key == "home":
            for name in SERVO_NAMES:
                self.cal.data["servos"][name]["home"] = self.reported_servo_angles[name]
                self.servo_home_labels[name].set(f"Home: {self.reported_servo_angles[name]}°")
        self.cal_status_var.set(f"Saved {key} pose (X={self.x_ticks} ticks).")

    def _save_calibration(self) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        if not self._safe_pull_cal_entries("Save Failed"):
            return
        if self._cfg_expected:
            self.manual_status_var.set("Wait for the current settings sync to finish, then Save again.")
            return
        for name in SERVO_NAMES:
            if not self._update_servo_limits(name, send=False):
                messagebox.showwarning("Invalid limits", f"Check Min/Max for {SERVO_LABELS[name]} (0 ≤ Min ≤ Max ≤ 180).")
                return
            cfg = self.cal.data["servos"][name]
            home = int(self.cal.data["poses"]["home"][name])
            if not cfg["min"] <= home <= cfg["max"]:
                messagebox.showwarning("Home outside limits", f"{SERVO_LABELS[name]} Home ({home}°) must be inside {cfg['min']}°–{cfg['max']}°. Capture a new Home first.")
                return
            cfg["home"] = home
        try:
            out = self.cal.save()
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))
            return
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Saved to {out}")
        self._sync_controller_settings(persist=True)

    def _reload_calibration(self) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        try:
            self.cal.load()
        except Exception as exc:
            messagebox.showerror("Reload Failed", str(exc))
            return
        self._sync_ui_from_calibration()
        self.cal_status_var.set(f"Reloaded {self.cal.path}")

    def _reset_calibration(self) -> None:
        if self._seq_steps:
            self.manual_status_var.set("Press STOP before changing calibration during a run.")
            return
        if not messagebox.askyesno("Reset Calibration", "Reset all calibration settings to defaults?"):
            return
        self.cal.reset_defaults()
        self._sync_ui_from_calibration()
        self.cal_status_var.set("Reset to defaults (click Save calibration.json to persist).")

    def on_close(self) -> None:
        """Stop motion, cancel timers, close serial port cleanly, and exit."""
        self._seq_waiting_for = None
        for attr in ("_poll_after_id", "_seq_after_id", "_cfg_after_id", "_capture_after_id"):
            job_id = getattr(self, attr, None)
            if job_id is not None:
                try:
                    self.root.after_cancel(job_id)
                except Exception:
                    pass
                setattr(self, attr, None)
        for name, job_id in self._slider_after_id.items():
            if job_id is not None:
                try:
                    self.root.after_cancel(job_id)
                except Exception:
                    pass
                self._slider_after_id[name] = None
        try:
            self.link.send("STOP")
            self.link.send("CALIB 0")
        except Exception:
            pass
        self.link.disconnect()
        self.root.destroy()


def main() -> None:
    """Launch the Robotic Arm Control & Calibration GUI."""
    root = tk.Tk()
    RoboticArmGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
