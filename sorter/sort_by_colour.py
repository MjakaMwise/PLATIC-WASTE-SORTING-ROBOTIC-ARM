#!/usr/bin/env python3
"""Looks at the pick place through a camera and lets the arm sort by colour.

  python sort_by_colour.py learn 1            learn the colour for bin 1
  python sort_by_colour.py learn 2            learn the colour for bin 2
  python sort_by_colour.py look               show what it would do, without the arm
  python sort_by_colour.py run --port COM5    sort with the arm

It only sees colours. It cannot tell which plastic a thing is made of.
"""

import argparse
import configparser
import getpass
import sys
import time
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import cv2
import numpy as np
import serial
from serial.tools import list_ports

# The box in the middle of the picture, as a part of its width and height
SORT_BOX = 0.3      # the pick place must be inside it
LEARN_BOX = 0.1     # the thing to learn from must fill it

ENOUGH = 0.15       # a colour counts when it fills this part of the box
PICTURES = 10       # so many pictures in a row must show the same
MOVE_SECONDS = 120  # the arm must be done after this time


class Problem(Exception):
    """Something the user has to know. The program ends with this text."""


# --- Colours ---------------------------------------------------------------

@dataclass
class Colour:
    """A range of colours, in the units of OpenCV."""
    hue_from: int           # 0 to 179. Red is at both ends: from 170 to 10 is fine.
    hue_to: int
    min_saturation: int     # 0 to 255, grey is low
    min_brightness: int     # 0 to 255, black is low

    def covers(self, hue):
        if self.hue_from <= self.hue_to:
            return self.hue_from <= hue <= self.hue_to
        return hue >= self.hue_from or hue <= self.hue_to

    def is_like(self, other):
        return any(self.covers(hue) and other.covers(hue) for hue in range(180))


def cut_box(picture, part):
    """The middle of the picture, in hue, saturation and brightness."""
    height, width = picture.shape[:2]
    h, w = max(1, round(height * part)), max(1, round(width * part))
    top, left = (height - h) // 2, (width - w) // 2
    box = cv2.GaussianBlur(picture, (5, 5), 0)[top:top + h, left:left + w]
    return cv2.cvtColor(box, cv2.COLOR_BGR2HSV)


def decide(picture, colours):
    """Which bin? 0 means nothing is there, None means that both colours are there."""
    box = cut_box(picture, SORT_BOX)
    hues, saturation, brightness = cv2.split(box)
    filled = {0: 0.0}
    for number, colour in colours.items():
        covered = np.array([colour.covers(hue) for hue in range(256)])
        there = covered[hues] & (saturation >= colour.min_saturation) & (brightness >= colour.min_brightness)
        filled[number] = there.mean()
    *_, second, first = sorted(filled, key=filled.get)
    if filled[first] < ENOUGH:
        return 0
    return first if filled[second] < filled[first] / 2 else None


def measure(picture):
    """Works out the colour range of the thing that fills the small box."""
    hue, saturation, brightness = (part.ravel().astype(float) for part in cv2.split(cut_box(picture, LEARN_BOX)))
    if np.median(brightness) < 50:
        raise Problem("It is too dark. Use more light and try again.")
    if np.percentile(saturation, 10) < 60:
        raise Problem("I see white, grey or something clear in the box, and I can only learn strong colours. "
                      "Fill the whole box with the thing and try again.")
    # Hues go round in a circle, so the middle is the direction in which most of them point
    angles = hue * np.pi / 90
    middle = np.arctan2(np.sin(angles).mean(), np.cos(angles).mean()) * 90 / np.pi
    spread = np.percentile(np.abs((hue - middle + 90) % 180 - 90), 95)
    if spread > 15:
        raise Problem("I see more than one colour in the box. Fill the whole box with the thing and try again.")
    margin = max(8, spread + 5)
    return Colour(round(middle - margin) % 180, round(middle + margin) % 180,
                  max(50, round(np.percentile(saturation, 5) * 0.6)),
                  max(40, round(np.percentile(brightness, 5) * 0.5)))


def load_colours(file):
    """Reads the colours of the bins: {1: Colour, 2: Colour}, or only one of them."""
    settings = configparser.ConfigParser()
    colours = {}
    try:
        settings.read(file, encoding="utf-8-sig")       # some editors put a mark at the start
        for number in (1, 2):
            if settings.has_section(f"bin {number}"):
                section = settings[f"bin {number}"]
                values = {field.name: int(section[field.name]) for field in fields(Colour)}
                for name, value in values.items():
                    if not 0 <= value <= (179 if name.startswith("hue") else 255):
                        raise ValueError(f"{name} = {value}")
                colours[number] = Colour(**values)
    except (configparser.Error, KeyError, ValueError) as error:
        raise Problem(f"Cannot read {file}: {error}. Correct it, or delete it and learn the colours again.")
    return colours


def save_colours(file, colours):
    settings = configparser.ConfigParser()
    for number, colour in sorted(colours.items()):
        settings[f"bin {number}"] = {name: str(value) for name, value in asdict(colour).items()}
    with open(file, "w", encoding="utf-8") as f:
        f.write("# The colours of the bins. Hue goes from 0 to 179, saturation and brightness to 255.\n\n")
        settings.write(f)


# --- The arm ---------------------------------------------------------------

class Arm:
    """Talks to RoboticArmControl over a serial port."""

    def __init__(self, port):
        self.port = port
        self.received = b""
        self.busy_until = None      # a time while it is moving

    def lines(self):
        """The lines that have come in, without waiting for more."""
        self.received += self.port.read(self.port.in_waiting)
        *lines, self.received = self.received.split(b"\n")
        return [line.decode("utf-8", "replace").strip() for line in lines]

    def ask(self, command, seconds):
        """Sends a command and waits for the line that ends its answer."""
        self.port.write(command.encode() + b"\n")
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for line in self.lines():
                if line.startswith(("OK", "ERR")):
                    return line
            time.sleep(0.02)
        return None

    def connect(self):
        """Waits for the arm. The board often starts again when the port is opened."""
        print("Waiting for the arm...")
        for _ in range(8):
            answer = self.ask("STATUS", 2)
            if answer:
                break
        else:
            raise Problem("The arm does not answer. Is it the right port, and is RoboticArmControl on the board?")
        time.sleep(0.5)             # an answer to an earlier try may still be on its way
        self.lines()
        if "Locked" in answer:
            answer = self.ask("PIN," + getpass.getpass("PIN of the arm: "), 5)
        if not (answer or "").startswith("OK"):
            raise Problem(f"The arm says: {answer}")

    def start(self, command):
        self.lines()
        self.port.write(command.encode() + b"\n")
        self.busy_until = time.monotonic() + MOVE_SECONDS

    def is_busy(self):
        """True while it is moving. A Problem if the movement went wrong."""
        if self.busy_until is None:
            return False
        for line in self.lines():
            if line.startswith("OK"):
                self.busy_until = None
                return False
            if line.startswith("ERR"):
                self.busy_until = None
                raise Problem(f"The arm says: {line}")
            if line.startswith("Ready!"):
                self.busy_until = None
                raise Problem("The board started again in the middle of a movement. "
                              "Often the power supply is too weak for the servos.")
        if time.monotonic() > self.busy_until:
            raise Problem("The arm did not say that it is done.")
        return True

    def stop(self):
        """Stops the arm if it is still moving."""
        if self.busy_until is None:
            return
        try:
            self.port.write(b"STOP\n")
            print("The arm was told to stop.")
        except OSError:
            print("The arm could not be told to stop, the connection is gone.")


def open_port(name):
    try:
        return serial.Serial(name, 115200)
    except serial.SerialException as error:
        there = ", ".join(port.device for port in list_ports.comports()) or "none"
        raise Problem(f"{error}\nSerial ports on this computer: {there}. "
                      "Close the Serial Monitor of the Arduino IDE, only one program can use the port.")


# --- Camera and window -----------------------------------------------------

def open_camera(name):
    camera = cv2.VideoCapture(int(name) if name.isdigit() else name)
    if not camera.isOpened():
        raise Problem(f"Cannot open camera {name}. Is it connected? With several cameras, try --camera 1.")
    return camera


def take_picture(camera):
    good, picture = camera.read()
    if not good:
        raise Problem("The camera gives no more pictures.")
    return picture


def show(picture, box, text):
    """Shows the picture with the box in it. Returns the pressed key, "q" also for a closed window."""
    height, width = picture.shape[:2]
    h, w = round(height * box / 2), round(width * box / 2)
    picture = picture.copy()
    for colour, thickness in ((0, 0, 0), 4), ((255, 255, 255), 2):
        cv2.rectangle(picture, (width // 2 - w, height // 2 - h), (width // 2 + w, height // 2 + h), colour, thickness)
    cv2.rectangle(picture, (0, height - 40), (width, height), (0, 0, 0), cv2.FILLED)
    cv2.putText(picture, text, (10, height - 13), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imshow("Sort by colour", picture)
    key = chr(cv2.waitKey(1) & 0xFF).lower()    # Q also counts with Caps Lock on
    return "q" if cv2.getWindowProperty("Sort by colour", cv2.WND_PROP_VISIBLE) < 1 else key


# --- The three commands ----------------------------------------------------

def learn(camera, number, file):
    colours = load_colours(file)
    print(f"Fill the box in the window with a thing for bin {number}, then press the space bar there. Q ends.")
    key = ""
    while key != " ":
        picture = take_picture(camera)
        key = show(picture, LEARN_BOX, f"Bin {number}: fill the box, then press space")
        if key == "q":
            print("Nothing was learned.")
            return
    colour = measure(picture)
    other = colours.get(3 - number)
    if other and colour.is_like(other):
        raise Problem(f"That is too much like the colour of bin {3 - number}. Nothing was changed.")
    colours[number] = colour
    save_colours(file, colours)
    print(f"Bin {number} has its colour now. It is stored in {file}")


def sort(camera, colours, arm, window):
    """Sends SORT to the arm for every thing it sees. Without an arm it only says what it sees.

    After each thing, and at the start, the pick place must be empty once. So
    the arm never grabs at the same thing again and again.
    """
    print("Wait until the pick place is empty..." if arm else "Only looking, the arm does not move.")
    same, last, empty_seen, text = 0, None, False, ""
    while True:
        picture = take_picture(camera)
        seen = decide(picture, colours)
        if window and show(picture, SORT_BOX, text) == "q":
            return
        if arm and arm.is_busy():
            same = 0
            continue
        same = same + 1 if seen == last else 1
        last = seen
        if same != PICTURES:
            continue
        if seen is None:
            text = "I see both colours. Only one thing at a time."
        elif seen == 0:
            empty_seen, text = True, "Empty. Put something down."
        elif empty_seen:
            empty_seen, text = False, f"Bin {seen}"
            if arm:
                arm.start(f"SORT,{seen}")
        else:
            text = f"Bin {seen} colour still there. Take it away first."
        print(text)


def main(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--camera", default="0", help="number of the camera, or a video file (default: 0)")
    parser.add_argument("--colours", type=Path, default=Path(__file__).with_name("colours.ini"),
                        help="file with the learned colours (default: colours.ini next to this program)")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("learn", help="learn the colour for a bin").add_argument("bin", type=int, choices=(1, 2))
    for name, text in ("look", "show what it would do, without the arm"), ("run", "sort with the arm"):
        command = commands.add_parser(name, help=text)
        command.add_argument("--no-window", action="store_true", help="only print, for a computer without a screen")
        if name == "run":
            command.add_argument("--port", required=True, help="serial port of the arm, such as COM5 or /dev/ttyUSB0")
    options = parser.parse_args(arguments)

    arm = None
    try:
        if options.command == "learn":
            learn(open_camera(options.camera), options.bin, options.colours)
            return 0
        colours = load_colours(options.colours)
        if not colours:
            raise Problem("There are no colours yet. Start with: sort_by_colour.py learn 1")
        camera = open_camera(options.camera)
        if options.command == "run":
            arm = Arm(open_port(options.port))
            arm.connect()
        sort(camera, colours, arm, window=not options.no_window)
        return 0
    except KeyboardInterrupt:
        return 0
    except (Problem, OSError) as problem:
        print(problem, file=sys.stderr)
        return 1
    finally:
        if arm:
            arm.stop()


if __name__ == "__main__":
    sys.exit(main())
