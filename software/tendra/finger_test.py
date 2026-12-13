"""Keyboard control for the finger test bench (firmware env `finger_test`, 3 steppers).

Run:  uv run python -m tendra.finger_test [--port COM5]

Keys (motor shaft degrees, + should close the finger):
    q / a   motor 1  index_mcp_abd   (sideways)    + / -
    w / s   motor 2  index_mcp_flex  (knuckle)     + / -
    e / d   motor 3  index_pip       (middle + tip, linked)
    1 2 3   step size 2 / 10 / 30 deg
    t       test sequence (80 % of the limits)   z   current pose = 0
    space   stop                                  r   release (coils off)
    0       go back to 0 0 0                      i   info
    l       limit setup on / off (see below)
    :       type a raw command (e.g. "V 40", "T 50")
    x / Esc quit (releases the coils)

Limit setup (start with the finger straight and zeroed with z):
    l       start: limits open to +-360 deg and the step drops to 2 deg. Careful!
    jog one motor a few degrees at a time until the joint reaches its end, then
    ]       mark that position as the motor's MAX (closed end)
    [       mark it as the motor's MIN (open end)
            (the marks apply to the motor you jogged last; do all three motors)
    l       finish: the limits go to the firmware and are saved to
            ~/tendra-data/finger_test_limits.json, loaded again next time.
Limits count from the zero pose: straighten the finger and press z first. t and l only work
after z in this session. In limit setup, only the jog keys, [ ], space, r, i, l and x work.

Windows only (uses msvcrt for single key presses).
"""

import argparse
import json
import msvcrt
import queue
import sys
import threading
import time
from pathlib import Path

import serial

from tendra.real_hand import find_port

MOTORS = ("index_mcp_abd", "index_mcp_flex", "index_pip")
# Firmware defaults, used until limits are set and saved.
DEFAULT_LIMITS = {
    "index_mcp_abd": [-45.0, 45.0],
    "index_mcp_flex": [-15.0, 120.0],
    "index_pip": [-15.0, 120.0],
}
# Per-rig calibration, outside the repo (like the datasets).
LIMITS_FILE = Path.home() / "tendra-data" / "finger_test_limits.json"
SETUP_RANGE = 360.0  # the firmware's hard limit
SETUP_STEP = 2.0

JOG_KEYS = {"q": (1, 1), "a": (1, -1), "w": (2, 1), "s": (2, -1), "e": (3, 1), "d": (3, -1)}
STEP_KEYS = {"1": 2.0, "2": 10.0, "3": 30.0}
SIMPLE_KEYS = {"t": "T", "z": "Z", " ": "X", "r": "R", "0": "G 0 0 0", "i": "I"}
# Keys allowed during limit setup (limits are open to +-360 there).
SETUP_KEYS = set(JOG_KEYS) | {"[", "]", " ", "r", "i", "l", "x", "\x1b"}


class Bench:
    """Serial link to the finger_test firmware. Prints every reply; can wait for a reply."""

    def __init__(self, port_name: str) -> None:
        self.port = serial.Serial(port_name, 921600, timeout=0.2)
        time.sleep(0.3)
        self.port.reset_input_buffer()
        self.lines: queue.Queue[str] = queue.Queue()
        self.stop = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        while not self.stop.is_set():
            try:
                line = self.port.readline().decode(errors="replace").strip()
            except serial.SerialException:
                return
            if line:
                print(f"  < {line}")
                self.lines.put(line)

    def send(self, cmd: str) -> None:
        print(f"> {cmd}")
        self.port.write((cmd + "\n").encode())

    def ask(self, cmd: str, prefixes: tuple[str, ...], timeout: float = 1.0) -> str | None:
        """Send `cmd` and return the first reply starting with one of `prefixes`."""
        while not self.lines.empty():
            self.lines.get_nowait()
        self.send(cmd)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                line = self.lines.get(timeout=0.05)
            except queue.Empty:
                continue
            if line.startswith(prefixes):
                return line
        return None

    def positions(self) -> list[float] | None:
        """Motor positions [deg] from `S`, once nothing moves."""
        for _ in range(100):
            reply = self.ask("S", ("S ",))
            if reply is None:
                return None
            parts = reply.split()
            if int(parts[4]) == 0:  # moving mask
                return [float(p) for p in parts[1:4]]
            time.sleep(0.1)
        return None

    def set_limit(self, motor: int, lo: float, hi: float) -> bool:
        reply = self.ask(f"L {motor} {lo:.1f} {hi:.1f}", ("OK", "ERR"))
        return reply is not None and reply.startswith("OK")

    def inverts(self) -> list[bool] | None:
        """Each motor's direction flag, from the `I M<n> ... invert=<0|1>` lines."""
        found = self.ask("I", ("I M1",))
        if found is None:
            return None
        lines = [found]
        end = time.monotonic() + 0.5
        while len(lines) < 3 and time.monotonic() < end:
            try:
                lines.append(self.lines.get(timeout=0.05))
            except queue.Empty:
                continue
        flags = [
            part.split("=")[1] == "1"
            for line in lines
            for part in line.split()
            if part.startswith("invert=")
        ]
        return flags if len(flags) == 3 else None

    def close(self) -> None:
        self.send("R")
        time.sleep(0.2)
        self.stop.set()
        self.port.close()


def load_saved() -> dict | None:
    """The saved limits file, or None if missing or malformed."""
    try:
        saved = json.loads(LIMITS_FILE.read_text())
        for m in MOTORS:
            lo, hi = (float(v) for v in saved[m])
            if not lo <= 0 <= hi:
                raise ValueError(m)
        if len(saved["invert"]) != 3:
            raise ValueError("invert")
        return saved
    except FileNotFoundError:
        return None
    except (ValueError, KeyError, TypeError) as err:
        print(f"!! ignoring {LIMITS_FILE} (malformed: {err})")
        return None


def send_limits(bench: Bench, limits: dict[str, list[float]]) -> bool:
    """Send all three limits; False (with a message) if the firmware refused one."""
    ok = True
    for i, name in enumerate(MOTORS, start=1):
        lo, hi = limits[name]
        if not bench.set_limit(i, lo, hi):
            ok = False
            print(f"!! {name}: limits {lo:g}..{hi:g} refused (motor outside them? jog it inside)")
    return ok


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter
    )
    parser.add_argument("--port", help="serial port (default: first ESP32-S3 found)")
    args = parser.parse_args()

    bench = Bench(args.port or find_port())
    print(__doc__)
    inverts = bench.inverts()
    if inverts is None:
        print("!! no info from the firmware: is the finger_test firmware flashed?")
        inverts = [False, False, False]
    limits = {m: list(v) for m, v in DEFAULT_LIMITS.items()}
    saved = load_saved()
    if saved is not None:
        for i, m in enumerate(MOTORS):
            if saved["invert"][i] == inverts[i]:
                limits[m] = [float(v) for v in saved[m]]
            else:
                print(f"!! {m}: saved for the other direction (invert changed), using defaults")
    print("limits: " + ", ".join(f"{m} {lo:g}..{hi:g}" for m, (lo, hi) in limits.items()))
    send_limits(bench, limits)
    print("\nStraighten the finger by hand and press z before t or l.\n")

    step = 10.0
    setup = False
    zeroed = False  # z pressed this session: the limits are measured from here
    marks: dict[str, list[float]] = {}
    last_motor = 0  # 1..3, the motor jogged last
    try:
        while True:
            key = msvcrt.getwch().lower()
            if setup and key not in SETUP_KEYS:
                print("(limit setup: only jog keys, [ ], space, r, i, l, x)")
                continue
            if key in ("x", "\x1b"):
                break
            if key in JOG_KEYS:
                motor, sign = JOG_KEYS[key]
                last_motor = motor
                bench.send(f"{motor} {sign * step:g}")
            elif key in STEP_KEYS:
                step = STEP_KEYS[key]
                print(f"step = {step:g} deg")
            elif key in ("t", "l") and not setup and not zeroed:
                print("!! straighten the finger and press z first")
            elif key == "z":
                zeroed = bench.ask("Z", ("OK", "ERR")) == "OK zero" or zeroed
            elif key in SIMPLE_KEYS:
                bench.send(SIMPLE_KEYS[key])
            elif key == ":":
                cmd = input("command: ").strip()
                if cmd.upper().startswith(("D", "Z")):
                    zeroed = False  # the pose was re-zeroed by hand command: press z again
                if cmd:
                    bench.send(cmd)
                if cmd.upper().startswith("D"):
                    time.sleep(0.2)
                    inverts = bench.inverts() or inverts  # saved limits must match the direction
                    parts = cmd.split()
                    if len(parts) == 2 and parts[1] in ("1", "2", "3"):
                        limits[MOTORS[int(parts[1]) - 1]] = [-15.0, 15.0]  # D resets them to +-15
            elif key == "l" and not setup:
                setup, marks, step = True, {m: list(limits[m]) for m in MOTORS}, SETUP_STEP
                if not all(bench.set_limit(i, -SETUP_RANGE, SETUP_RANGE) for i in range(1, 4)):
                    print("!! could not open the limits (motor moving?)")
                print(
                    "\nLIMIT SETUP: limits are open now, step = 2 deg. Jog a motor slowly to the end of\n"
                    "its joint, press ] (max, closed) or [ (min, open). Stop before a tendon strains.\n"
                    "Press l when all three motors are done.\n"
                )
            elif key in "[]" and setup:
                if last_motor == 0:
                    print("!! jog a motor first, the mark applies to the motor you jogged last")
                    continue
                pos = bench.positions()
                if pos is None:
                    print("!! no position from the firmware")
                    continue
                name = MOTORS[last_motor - 1]
                # S prints 0.1 deg; widen by 0.1 so the motor is surely inside its own limit.
                # The firmware needs min <= 0 <= max (limits count from the straight pose).
                if key == "]":
                    marks[name][1] = max(0.0, round(pos[last_motor - 1] + 0.1, 1))
                else:
                    marks[name][0] = min(0.0, round(pos[last_motor - 1] - 0.1, 1))
                print(f"marked {name}: min {marks[name][0]:g}, max {marks[name][1]:g}")
            elif key == "l" and setup:
                bad = [m for m, (lo, hi) in marks.items() if lo >= hi]
                if bad:
                    print(
                        f"!! min must be below max for {', '.join(bad)}: mark again, then press l"
                    )
                    continue
                if not send_limits(bench, marks):
                    bench.send("X")
                    print(
                        "!! still in limit setup: jog that motor inside its marks (or re-mark), press l"
                    )
                    continue
                setup, limits = False, marks
                LIMITS_FILE.parent.mkdir(parents=True, exist_ok=True)
                LIMITS_FILE.write_text(json.dumps({**limits, "invert": inverts}, indent=2) + "\n")
                print(f"limits saved to {LIMITS_FILE}")
                for m, (lo, hi) in limits.items():
                    print(f"  {m}: {lo:g} .. {hi:g} deg")
    except KeyboardInterrupt:
        pass
    finally:
        bench.close()


if __name__ == "__main__":
    sys.exit(main())
