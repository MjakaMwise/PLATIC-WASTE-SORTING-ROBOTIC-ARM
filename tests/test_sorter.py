"""Tests for the camera program, with generated pictures and a simulated serial port.

They show that the decisions and the talking to the arm are right. They cannot
show how well it works with a real camera, real light and real things.
"""

import contextlib
import io
import os
import signal
import subprocess
import sys
import time
import unittest
from unittest import mock

import cv2
import numpy as np

from tests.simulated_board import REPO, TEACH_ALL, build, run, scratch_file

sys.path.insert(0, str(REPO / "sorter"))
import sort_by_colour  # noqa: E402
from sort_by_colour import Arm, Colour, Problem  # noqa: E402

BLUE, RED, GREEN, ORANGE = (110, 220, 200), (179, 220, 200), (60, 200, 180), (12, 230, 220)
GREY, CLEAR, BLACK = (110, 20, 160), (100, 12, 240), (110, 220, 25)
noise = np.random.default_rng(1)


def picture(*things, light=1.0, size=70):
    """Things on a white sheet of paper, as (hue, saturation, brightness), with uneven light and noise."""
    image = np.full((480, 640, 3), 235, np.uint8)
    for number, colour in enumerate(things):
        paint = cv2.cvtColor(np.uint8([[colour]]), cv2.COLOR_HSV2BGR)[0, 0].tolist()
        middle = 320 + round((number - (len(things) - 1) / 2) * 1.5 * size)
        cv2.ellipse(image, (middle, 240), (size, round(size * 0.8)), 20, 0, 360, paint, -1)
    image = image * light * np.linspace(0.85, 1.15, 640)[None, :, None] + noise.normal(0, 8, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)


EMPTY = picture()
COLOURS = {1: sort_by_colour.measure(picture(BLUE)), 2: sort_by_colour.measure(picture(RED))}


def make_video(file, *shown):
    """A film from (number, picture), a quarter of the size to keep it small."""
    film = cv2.VideoWriter(str(file), cv2.VideoWriter_fourcc(*"MJPG"), 25, (160, 120))
    for number, image in shown:
        image = cv2.resize(image, (160, 120))
        for _ in range(number):
            film.write(image)
    film.release()


class Camera:
    """Shows one picture after the other, and then nothing any more."""

    def __init__(self, *pictures):
        self.pictures = list(pictures)

    def read(self):
        return (True, self.pictures.pop(0)) if self.pictures else (False, None)


class Port:
    """Behaves like an open serial port. Answers come after a few looks."""

    def __init__(self, answers, looks=20):
        self.answers, self.looks = answers, looks
        self.sent, self.on_the_way, self.arrived = [], [], b""

    @property
    def in_waiting(self):
        self.on_the_way = [(looks - 1, text) for looks, text in self.on_the_way]
        while self.on_the_way and self.on_the_way[0][0] <= 0:
            self.arrived += self.on_the_way.pop(0)[1]
        return len(self.arrived)

    def read(self, size):
        data, self.arrived = self.arrived[:size], self.arrived[size:]
        return data

    def write(self, data):
        self.sent.append(data.decode())
        answer = self.answers.get(data.decode().strip())
        if answer:
            self.on_the_way.append((self.looks, answer.encode() + b"\r\n"))


class Quiet(unittest.TestCase):
    """Keeps what the program prints away from the test output."""

    def setUp(self):
        self.printed = io.StringIO()
        quiet = contextlib.redirect_stdout(self.printed)
        quiet.__enter__()
        self.addCleanup(quiet.__exit__, None, None, None)


class Colours(Quiet):
    def test_decides_by_colour(self):
        for light in (0.6, 0.8, 1.0, 1.2):
            for things, answer in (((), 0), ((BLUE,), 1), ((RED,), 2), ((GREEN,), 0), ((ORANGE,), 0),
                                   ((GREY,), 0), ((CLEAR,), 0), ((BLACK,), 0), ((BLUE, RED), None), ((BLUE, GREEN), 1)):
                with self.subTest(light=light, things=things):
                    self.assertEqual(sort_by_colour.decide(picture(*things, light=light), COLOURS), answer)
        self.assertEqual(sort_by_colour.decide(picture(BLUE, size=20), COLOURS), 0, "too small")
        self.assertEqual(sort_by_colour.decide(picture(RED), {1: COLOURS[1]}), 0)

    def test_learns_every_hue_also_around_red(self):
        for hue in range(0, 180, 6):
            with self.subTest(hue=hue):
                colour = sort_by_colour.measure(picture((hue, 200, 190)))
                self.assertTrue(colour.covers(hue))
                self.assertFalse(colour.covers((hue + 25) % 180))
                self.assertFalse(colour.covers((hue - 25) % 180))
                self.assertEqual(sort_by_colour.decide(picture((hue, 200, 190), light=0.8), {2: colour}), 2)

    def test_refuses_to_learn_what_it_could_not_recognise(self):
        two_colours = picture(BLUE)
        two_colours[:, 320:] = picture(GREEN)[:, 320:]
        for name, bad in (("grey", picture(GREY)), ("clear", picture(CLEAR)), ("dark", picture(BLACK)),
                          ("empty", EMPTY), ("too small", picture(BLUE, size=15)), ("two colours", two_colours)):
            with self.subTest(name), self.assertRaises(Problem):
                sort_by_colour.measure(bad)

    def learn(self, file, number, image, keys=("", "", " ")):
        with mock.patch.object(sort_by_colour, "show", side_effect=list(keys)):
            sort_by_colour.learn(Camera(*[image] * len(keys)), number, file)

    def test_learned_colours_are_stored(self):
        file = scratch_file("colours.ini")
        self.assertEqual(sort_by_colour.load_colours(file), {})
        self.learn(file, 1, picture(BLUE))
        self.assertEqual(list(sort_by_colour.load_colours(file)), [1])
        self.learn(file, 2, picture(RED))
        colours = sort_by_colour.load_colours(file)
        self.assertEqual([sort_by_colour.decide(picture(thing), colours) for thing in (BLUE, RED)], [1, 2])

        before = file.read_text()
        with self.assertRaisesRegex(Problem, "bin 1"):      # nearly the same blue
            self.learn(file, 2, picture((104, 220, 200)))
        with self.assertRaises(Problem):
            self.learn(file, 2, EMPTY)
        self.learn(file, 2, picture(GREEN), keys=("", "q"))
        self.assertEqual(file.read_text(), before)
        self.learn(file, 2, picture(GREEN))
        self.assertEqual(sort_by_colour.decide(picture(GREEN), sort_by_colour.load_colours(file)), 2)

    def test_a_file_with_mistakes_is_explained(self):
        file = scratch_file("colours.ini")
        sort_by_colour.save_colours(file, COLOURS)
        good = file.read_text()
        for old, new in (("hue_from = ", "hue_from = x"), ("hue_to = ", "hue_to = 999"), ("min_saturation", "saturation"),
                         ("[bin 2]", "[bin 1]"), ("[bin 1]", "bin 1")):
            with self.subTest(new=new), self.assertRaisesRegex(Problem, "colours.ini"):
                file.write_text(good.replace(old, new, 1))
                sort_by_colour.load_colours(file)

    def test_a_file_that_was_saved_by_another_editor(self):
        file = scratch_file("colours.ini")
        sort_by_colour.save_colours(file, COLOURS)
        file.write_text(file.read_text(encoding="utf-8"), encoding="utf-8-sig")
        self.assertEqual(sort_by_colour.load_colours(file), COLOURS)


class Window(unittest.TestCase):
    def test_q_ends_it_also_as_a_capital_letter(self):
        for pressed, visible, key in (("q", 1, "q"), ("Q", 1, "q"), (" ", 1, " "), ("x", 0, "q")):
            with self.subTest(pressed=pressed), mock.patch.multiple(
                    sort_by_colour.cv2, imshow=mock.DEFAULT, waitKey=mock.Mock(return_value=ord(pressed)),
                    getWindowProperty=mock.Mock(return_value=visible)):
                self.assertEqual(sort_by_colour.show(EMPTY, 0.3, ""), key)


class Sorts(Quiet):
    DONE = "OK: SORT finished"

    def watch(self, *shown, answers=None, window_keys=None):
        """Lets the program watch pictures, given as (number, picture). Returns what it sent to the arm."""
        self.port = Port(answers or {"SORT,1": self.DONE, "SORT,2": self.DONE})
        self.arm = Arm(self.port)
        camera = Camera(*(image for number, image in shown for _ in range(number)))
        with mock.patch.object(sort_by_colour, "show", side_effect=window_keys):
            sort_by_colour.sort(camera, COLOURS, self.arm, window=bool(window_keys))

    def assertSent(self, *commands):
        self.assertEqual(self.port.sent, [command + "\n" for command in commands])

    def until_the_end(self, *shown, **options):
        with self.assertRaisesRegex(Problem, "no more pictures"):
            self.watch(*shown, **options)

    def test_one_movement_for_every_thing(self):
        self.until_the_end((15, EMPTY), (100, picture(BLUE)), (15, EMPTY), (100, picture(RED)), (15, EMPTY),
                           (40, picture(RED)))
        self.assertSent("SORT,1", "SORT,2", "SORT,2")

    def test_nothing_moves_before_the_place_was_empty(self):
        self.until_the_end((100, picture(BLUE)), (5, EMPTY), (50, picture(BLUE)))
        self.assertSent()

    def test_what_it_sees_during_a_movement_does_not_count(self):
        # The arm needs 20 pictures. It is done when the red thing is there already.
        self.until_the_end((15, EMPTY), (12, picture(BLUE)), (15, EMPTY), (60, picture(RED)))
        self.assertSent("SORT,1")

    def test_a_short_look_is_not_enough(self):
        self.until_the_end((15, EMPTY), *[(9, picture(BLUE)), (3, EMPTY)] * 5, *[(9, picture(BLUE)), (9, picture(RED))] * 5)
        self.assertSent()

    def test_two_things_or_other_things_move_nothing(self):
        self.until_the_end((15, EMPTY), (50, picture(BLUE, RED)), (50, picture(GREEN)), (50, picture(CLEAR)))
        self.assertSent()
        self.assertIn("both colours", self.printed.getvalue())

    def test_it_stops_when_the_arm_refuses(self):
        with self.assertRaisesRegex(Problem, "BIN2 is missing"):
            self.watch((15, EMPTY), (100, picture(RED)), answers={"SORT,2": "ERR: BIN2 is missing"})
        self.arm.stop()
        self.assertSent("SORT,2")

    def test_it_stops_when_the_arm_says_nothing(self):
        with mock.patch.object(sort_by_colour, "MOVE_SECONDS", 0.2), self.assertRaisesRegex(Problem, "did not say"):
            self.watch((15, EMPTY), (5000, picture(RED)), answers={"SORT,2": "still moving"})
        self.arm.stop()
        self.assertSent("SORT,2", "STOP")

    def test_it_notices_that_the_board_started_again(self):
        start = "\r\n".join(run(build())[0].usb)
        with self.assertRaisesRegex(Problem, "power supply"):
            self.watch((15, EMPTY), (100, picture(RED)), answers={"SORT,2": start})

    def test_quitting_stops_the_arm(self):
        self.watch((15, EMPTY), (100, picture(RED)), window_keys=[""] * 30 + ["q"])
        self.arm.stop()
        self.assertSent("SORT,2", "STOP")
        self.watch((15, EMPTY), (100, picture(RED)), window_keys=[""] * 60 + ["q"])
        self.arm.stop()                                     # it is done already
        self.assertSent("SORT,2")


class Connecting(Quiet):
    def setUp(self):
        super().setUp()
        speed = mock.patch.object(sort_by_colour.time, "sleep")
        speed.start()
        self.addCleanup(speed.stop)

    def test_the_arm_answers(self):
        port = Port({"STATUS": "=== ARM STATUS ===\r\nTaught:\r\nOK"})
        Arm(port).connect()
        self.assertEqual(port.sent, ["STATUS\n"])

    def test_the_arm_is_locked(self):
        # The words of the real program, over Bluetooth
        locked = run(build(), "usb SETPIN,480513", "connect", "bt STATUS")[3].bt[0]
        for typed, accepted in ("480513", True), ("1111", False):
            port = Port({"STATUS": locked, "PIN,480513": "OK: Unlocked.", "PIN,1111": "ERR: Wrong PIN."})
            with mock.patch.object(sort_by_colour.getpass, "getpass", return_value=typed):
                if accepted:
                    Arm(port).connect()
                else:
                    with self.assertRaisesRegex(Problem, "Wrong PIN"):
                        Arm(port).connect()
            self.assertEqual(port.sent, ["STATUS\n", f"PIN,{typed}\n"])
            self.assertNotIn(typed, self.printed.getvalue())

    def test_nobody_answers(self):
        clock = iter(range(1000))
        with mock.patch.object(sort_by_colour.time, "monotonic", side_effect=lambda: next(clock)):
            with self.assertRaisesRegex(Problem, "does not answer"):
                Arm(Port({})).connect()

    def test_strange_bytes_from_a_board_that_starts(self):
        port = Port({"STATUS": "OK"})
        port.arrived = b"\xff\x00ets Jul 29 2019\r\n\xfe\xfd"
        Arm(port).connect()


@unittest.skipIf(sys.platform == "win32", "needs a pseudo terminal, use WSL on Windows")
class WithTheSimulatedArm(Quiet):
    """The camera program and the Arduino program together, over a pseudo serial port."""

    def start_board(self, speed):
        """Starts an arm that knows its places, and runs "speed" times faster than a real one."""
        import pty
        import tty

        flash = scratch_file("flash")
        steps = run(build(), *TEACH_ALL, flash=flash)
        self.bins = {tuple(steps[4].angles[:3]): 1, tuple(steps[6].angles[:3]): 2}

        board_side, computer_side = pty.openpty()
        tty.setraw(computer_side)
        self.addCleanup(os.close, computer_side)
        self.port_name = os.ttyname(computer_side)
        self.log = scratch_file("moves")
        with open(self.log, "w") as log:
            board = subprocess.Popen([build(), flash, str(speed)], stdin=board_side, stdout=board_side, stderr=log)
        self.addCleanup(board.wait)
        self.addCleanup(board.kill)
        os.close(board_side)

    def moves(self):
        """The four servo angles after every move."""
        return [[int(n) for n in line.split()[2:]] for line in self.log.read_text().splitlines()]

    def test_three_things_go_into_their_bins(self):
        self.start_board(speed=100)
        port = sort_by_colour.open_port(self.port_name)
        self.addCleanup(port.close)
        arm = Arm(port)
        arm.connect()

        class PickPlace:
            """Somebody puts down the next thing when the arm is done with the one before."""
            things, looks = [BLUE, RED, BLUE], 0

            def read(self):
                if arm.busy_until is not None:
                    if self.looks:                          # the arm takes it away
                        self.things.pop(0)
                    self.looks = 0
                    return True, EMPTY
                self.looks += 1
                if self.looks < 15:
                    return True, EMPTY
                return (True, picture(self.things[0])) if self.things else (False, None)

        with self.assertRaisesRegex(Problem, "no more pictures"):
            sort_by_colour.sort(PickPlace(), COLOURS, arm, window=False)

        moves = self.moves()
        let_go = [self.bins[tuple(after[:3])] for before, after in zip(moves, moves[1:])
                  if (before[3], after[3]) == (70, 71)]
        self.assertEqual(let_go, [1, 2, 1])

    def test_ctrl_c_stops_the_program_and_the_arm(self):
        self.start_board(speed=5)
        colours, video = scratch_file("colours.ini"), scratch_file("blue.avi")
        sort_by_colour.save_colours(colours, COLOURS)
        make_video(video, (15, EMPTY), (4000, picture(BLUE)))
        program = subprocess.Popen(
            [sys.executable, "-u", REPO / "sorter/sort_by_colour.py", "--camera", video, "--colours", colours,
             "run", "--no-window", "--port", self.port_name], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.addCleanup(program.stdout.close)
        self.addCleanup(program.kill)
        for line in program.stdout:
            if line == "Bin 1\n":
                break
        for _ in range(3000):
            if self.moves()[-1] != [90, 90, 90, 90]:
                break
            time.sleep(0.01)
        program.send_signal(signal.SIGINT)
        rest = program.communicate(timeout=30)[0]
        self.assertEqual((program.returncode, rest), (0, "The arm was told to stop.\n"))

        # Without STOP it would go on until it is back at HOME
        before, moves = [], self.moves()
        while moves != before:
            time.sleep(1)
            before, moves = moves, self.moves()
        self.assertNotEqual(moves[-1], [90, 90, 90, 90])


class CommandLine(unittest.TestCase):
    def start(self, *arguments):
        return subprocess.run([sys.executable, REPO / "sorter/sort_by_colour.py", *arguments],
                              capture_output=True, text=True, timeout=100)

    def test_look_at_a_video(self):
        colours, video = scratch_file("colours.ini"), scratch_file("things.avi")
        sort_by_colour.save_colours(colours, COLOURS)
        make_video(video, (15, EMPTY), (15, picture(RED)), (15, EMPTY), (15, picture(BLUE)))
        done = self.start("--camera", str(video), "--colours", str(colours), "look", "--no-window")
        self.assertEqual([line for line in done.stdout.splitlines() if "Bin" in line], ["Bin 2", "Bin 1"], done)
        self.assertNotIn("Traceback", done.stderr)

    def test_what_is_missing_is_explained(self):
        colours = scratch_file("colours.ini")
        self.assertEqual(self.start("run").returncode, 2)
        for arguments, reason in ((["look", "--no-window"], "no colours yet"),
                                  (["--camera", "nowhere.avi", "learn", "1"], "Cannot open camera")):
            done = self.start("--colours", str(colours), *arguments)
            self.assertEqual(done.returncode, 1)
            self.assertIn(reason, done.stderr)
            self.assertNotIn("Traceback", done.stderr)

        sort_by_colour.save_colours(colours, COLOURS)
        video = scratch_file("empty.avi")
        make_video(video, (1, EMPTY))
        done = self.start("--camera", str(video), "--colours", str(colours), "run", "--port", "no-such-port")
        self.assertEqual(done.returncode, 1)
        self.assertIn("Serial ports on this computer", done.stderr)
        self.assertNotIn("Traceback", done.stderr)


if __name__ == "__main__":
    unittest.main()
