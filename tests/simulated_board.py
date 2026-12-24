"""Runs the two Arduino programs on this computer, on a simulated ESP32.

Needs a C++ compiler (g++ or clang++). See simulated_esp32/simulated_esp32.cpp.
"""

import atexit
import functools
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
ARM = "RoboticArmControl"
CALIBRATION = "Servo_BLE_Serial_Callibration_Code_ESP32DevModule"

# Instructions for run() that teach everything SORT needs. PICK, BIN1 and BIN2
# are taught in steps 2, 4 and 6. The gripper is open at 130 and closed at 70.
TEACH_ALL = ["usb IK,X=5,Y=-7,Z=1", "usb TEACH,PICK", "usb IK,X=0,Y=8,Z=3", "usb TEACH,BIN1",
             "usb IK,X=5,Y=6,Z=3", "usb TEACH,BIN2", "usb 3,=130", "usb TEACH,OPEN", "usb 3,=70", "usb TEACH,CLOSED"]

_folder = tempfile.TemporaryDirectory(prefix="simulated-esp32-")
atexit.register(_folder.cleanup)


def scratch_file(name):
    """A path for a file that does not exist yet and is removed at the end."""
    return Path(tempfile.mkdtemp(dir=_folder.name)) / name


@functools.lru_cache(maxsize=None)
def build(program=ARM, board_package=4, **settings):
    """Compiles a program, with other values for the settings at its top."""
    code = (REPO / program / f"{program}.ino").read_text(encoding="utf-8")
    for name, value in settings.items():
        code, found = re.subn(rf"(\b{name}(?:\[NUM_SERVOS\])?\s*=) [^;]+;", rf"\1 {value};", code)
        assert found == 1, f"{program}.ino has {found} settings with the name {name}"

    compiler = shutil.which("g++") or shutil.which("clang++")
    if not compiler:
        raise RuntimeError("These tests need a C++ compiler: install g++ or clang++.")
    sketch, runnable = scratch_file(f"{program}.cpp"), scratch_file("arm")
    sketch.write_text(code, encoding="utf-8")
    done = subprocess.run(
        [compiler, "-std=c++17", "-O1", f"-DESP_ARDUINO_VERSION_MAJOR={board_package}", f'-DSKETCH="{sketch}"',
         "-I", REPO / "tests/simulated_esp32", "-I", REPO / program,
         "-o", runnable, REPO / "tests/simulated_esp32/simulated_esp32.cpp"],
        capture_output=True, text=True)
    if done.returncode:
        raise AssertionError(f"{program}.ino does not compile:\n{done.stderr}")
    return runnable


@dataclass
class Step:
    """What happened from one instruction to the next."""
    usb: list = field(default_factory=list)     # answers over the USB cable
    bt: list = field(default_factory=list)      # answers over Bluetooth
    moves: list = field(default_factory=list)   # (time, [four servo angles]) after every move
    angles: list = None                         # the four servo angles at the end
    time: int = 0                               # in ms, at the end


def run(runnable, *instructions, flash=None):
    """Switches the board on, gives it the instructions, returns the Steps.

    The first Step is the start. "flash" is the file that keeps what the
    program stores, use it again to switch the same board on again.
    """
    text = "".join(line + "\n" for line in instructions)
    done = subprocess.run([runnable, flash or scratch_file("flash")], input=text,
                          capture_output=True, text=True, timeout=100)
    if done.returncode:
        raise AssertionError(done.stdout[-500:] + done.stderr[-500:])
    steps = [Step()]
    for line in done.stdout.splitlines():
        kind, _, rest = line.partition(" ")
        if kind in ("~", "@"):
            time, *angles = map(int, rest.split())
            if kind == "~":
                steps[-1].moves.append((time, angles))
            else:
                steps[-1].time, steps[-1].angles = time, angles
                steps.append(Step())
        else:
            getattr(steps[-1], kind.rstrip(":")).append(rest)
    return steps[:-1]
