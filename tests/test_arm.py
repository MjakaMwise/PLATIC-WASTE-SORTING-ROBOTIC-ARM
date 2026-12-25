"""Tests for the two Arduino programs, on a simulated board with simulated servos.

They show that the arithmetic and the commands are right. They cannot show how
a real arm behaves.
"""

import math
import random
import re
import unittest

from tests.simulated_board import ARM, CALIBRATION, REPO, TEACH_ALL, build, run, scratch_file

HOME = [90, 90, 90, 90]


def pointing(degrees):
    return complex(math.cos(math.radians(degrees)), math.sin(math.radians(degrees)))


def body(angles, straight_at=90, lengths=(5, 5, 5)):
    """Where elbow and hand of the real arm are, in cm: (elbow height, (x, y, z)).

    Seen from the side the upper arm points up by "shoulder - 90" degrees. The
    forearm continues in that direction, bent at the elbow.
    """
    base, shoulder, elbow, _ = angles
    base_height, upper_arm, forearm = lengths
    bend = elbow - 90 if straight_at == 90 else -elbow
    elbow_at = base_height * 1j + upper_arm * pointing(shoulder - 90)
    hand_at = elbow_at + forearm * pointing(shoulder - 90 + bend)
    turned = hand_at.real * pointing(base - 90)     # 0 = forward, to the left is positive
    return elbow_at.imag, (turned.real, turned.imag, hand_at.imag)


def lowest_on_the_way(step, straight_at, lengths=(5, 5, 5)):
    """The height of the lowest part of the arm, after every degree of a movement."""
    heights = []
    for (time, angles), (next_time, _) in zip(step.moves, step.moves[1:] + [(None, None)]):
        if time != next_time:       # all servos have taken this step
            elbow_height, (_, _, z) = body(angles, straight_at, lengths)
            heights.append(min(elbow_height, z))
    return min(heights, default=0)


class ArmTest(unittest.TestCase):
    def assertRefused(self, step, answers=None):
        """One answer that starts with ERR, and no servo moved."""
        answers = step.usb if answers is None else answers
        self.assertEqual(len(answers), 1, answers)
        self.assertRegex(answers[0], r"^ERR: \w+")
        self.assertEqual(step.moves, [], answers)

    def assertDone(self, step):
        self.assertRegex(step.usb[-1], "^OK", step.usb)


class Positions(ArmTest):
    def check_all_points(self, straight_at, lengths=(5, 5, 5)):
        """Asks for points all over the place and compares with what is possible."""
        base_height, upper_arm, forearm = lengths
        reach = upper_arm + forearm

        # Every place (distance from the middle, height) that the arm can get to
        # with whole degrees and without touching the table, in small squares
        squares = {}
        for shoulder in range(181):
            for elbow in range(181):
                elbow_height, (r, _, z) = body([90, shoulder, elbow, 90], straight_at, lengths)
                if min(elbow_height, z, r) >= 0:
                    squares.setdefault((round(r), round(z)), []).append((r, z))

        def possible(x, y, z):
            r = math.hypot(x, y)
            return x >= 0 and any(math.dist((r, z), place) < 0.02 for i in (-1, 0, 1) for j in (-1, 0, 1)
                                  for place in squares.get((round(r) + i, round(z) + j), []))

        targets = [(x, y, z) for x in range(-reach, reach + 1, 2) for y in range(-reach, reach + 1, 2)
                   for z in range(0, base_height + reach + 1)]
        random.Random(1).shuffle(targets)
        steps = run(build(ELBOW_STRAIGHT_AT=straight_at, BASE_HEIGHT=base_height, UPPER_ARM=upper_arm, FOREARM=forearm),
                    *(f"usb IK,X={x},Y={y},Z={z}" for x, y, z in targets))

        reached = right = 0
        for target, step in zip(targets, steps[1:]):
            with self.subTest(target=target, answer=step.usb[-1]):
                if step.usb[-1].startswith("ERR"):
                    self.assertRefused(step)
                    self.assertFalse(possible(*target))
                    continue
                self.assertDone(step)
                _, hand = body(step.angles, straight_at, lengths)
                self.assertLess(math.dist(hand, target), 0.02 * reach)
                said = [float(n) for n in re.findall(r"-?\d+\.\d+", step.usb[-1])]
                self.assertLess(math.dist(said, hand), 0.1)
                reached += 1
                right += target[1] < 0
        self.assertGreater(reached, 150)
        self.assertGreater(right, 60)

        # On all the ways between them, no part of the arm went into the table
        self.assertGreater(min(lowest_on_the_way(step, straight_at, lengths) for step in steps[1:]), -0.021 * reach)

    def test_every_point_with_an_elbow_that_is_straight_at_90(self):
        self.check_all_points(90)

    def test_every_point_with_an_elbow_that_is_straight_at_0(self):
        self.check_all_points(0)

    def test_every_point_with_other_lengths(self):
        self.check_all_points(90, (7, 6, 8))
        self.check_all_points(0, (5, 10, 4))

    def test_home_and_status(self):
        for straight_at, place in ((90, "X=10.0 Y=0.0 Z=5.0"), (0, "X=5.0 Y=0.0 Z=0.0")):
            start, moved, status, home, at_home = run(
                build(ELBOW_STRAIGHT_AT=straight_at),
                "usb IK,X=0,Y=8,Z=5,G=45", "usb status", "usb home", "usb STATUS")
            self.assertEqual(start.angles, HOME)
            self.assertEqual((moved.angles[0], moved.angles[3]), (180, 45))
            self.assertIn("Position: X=0.0 Y=8.0 Z=5.0 cm", status.usb)
            self.assertEqual(home.angles, HOME)
            self.assertIn(f"Position: {place} cm", at_home.usb)

    def test_the_gripper_only_moves_when_asked(self):
        steps = run(build(), "usb 3,=30", "usb IK,X=8,Y=0,Z=5", "usb IK,X=5,Y=-5,Z=10,G=120")
        self.assertEqual([step.angles[3] for step in steps[1:]], [30, 30, 120])


class Commands(ArmTest):
    def test_single_servos(self):
        steps = run(build(), "usb 0,=120", "usb 1,+45", "usb 13,-20", "usb 27,=0",
                    "usb 0,=150;1,-20 ; 26,+30;", "usb  2 , = 45 ")
        self.assertEqual([step.angles for step in steps[1:]],
                         [[120, 90, 90, 90], [120, 135, 90, 90], [100, 135, 90, 90], [100, 135, 90, 0],
                          [150, 115, 120, 0], [150, 115, 45, 0]])
        for step in steps[1:]:
            self.assertDone(step)

    def test_0_to_3_are_the_servos_whatever_the_pins_are(self):
        steps = run(build(SERVO_PINS="{13, 2, 26, 27}"), "usb 2,=45", "usb 1,=100", "usb 26,=60", "usb 13,=80")
        self.assertEqual([step.angles for step in steps[1:]],
                         [[90, 90, 45, 90], [90, 100, 45, 90], [90, 100, 60, 90], [80, 100, 60, 90]])

    def test_what_cannot_be_read_moves_nothing(self):
        servo_lines = ["foo", "0", "0,", "0,=", "0,+", "0,45", "0,=abc", "0,=12x", "0,=4 5", "0,=1.5", "0,==5",
                       "0,=99999999999", ",=45", "4,=45", "99,=45", "-1,=45", "x,=45", "0.=45", ";", ";;",
                       "0,=100;1", "1,=100;x,=5", "0,=100;0,=110", "0,+5;13,+5",
                       "0,=181", "0,+91", "0,-91", "0,=-1", "0,=100;1,=200"]
        for program in (ARM, CALIBRATION):
            for line, step in zip(servo_lines, run(build(program), *("usb " + line for line in servo_lines))[1:]):
                with self.subTest(program=program, line=line):
                    self.assertRefused(step)

        ik_lines = ["IK", "IK,", "IK,foo", "IK X=8 Y=0 Z=5", "IKAX=8,Y=0,Z=5", "IK,X=8", "IK,X=8,Y=0", "IK,Y=0,Z=5",
                    "IK,X=8,Y=0,Z=", "IK,X=8,Y=0,Z=5,", "IK,X=8,Y=0,Z=abc", "IK,X=8,Y=0,Z=5x", "IK,X=8,Y=0,Z=5,G=",
                    "IK,X=8,Y=0,Z=5,G=x", "IK,X=8,X=8,Y=0,Z=5", "IK,X=8,Y=0,Z=5,Q=1", "IK,X=8,Y=0,5", "IK,X=8,Y=0,Z=1e1",
                    "IK,X=8,Y=0,Z=nan", "IK,X=8,Y=-,Z=5", "IK,X=8,Y=.,Z=5", "IK,X=8,Y=0,Z=5.0.0", "IK,X=8,Y=0,Z=5,G=200",
                    "IK,X=8,Y=0,Z=5,G=-1"]
        for line, step in zip(ik_lines, run(build(), *("usb " + line for line in ik_lines))[1:]):
            with self.subTest(line=line):
                self.assertRefused(step)

    def test_other_ways_to_write_a_command(self):
        steps = run(build(), "usb  ik, x=+8 ,y = -0.0, z=5.0 , g=+45 ", "usb Home", "usb IK Z=5,Y=0,X=8")
        self.assertEqual([step.angles for step in steps[1:]], [[90, 127, 16, 45], HOME, [90, 127, 16, 90]])

    def test_a_line_that_is_too_long_is_refused_as_a_whole(self):
        steps = run(build(), "usb " + ";" * 199 + "0,=100", "usb " + " " * 5000 + "0,=100", "usb 0,=100")
        self.assertRefused(steps[1])
        self.assertRefused(steps[2])
        self.assertDone(steps[3])

    def test_a_reminder_when_enter_is_missing(self):
        steps = run(build(), "usb 0,=100\\", "wait 2000", "wait 5000", "usb ")
        self.assertEqual(steps[2].usb, [])
        self.assertEqual(len(steps[3].usb), 1)
        self.assertIn("Enter", steps[3].usb[0])
        self.assertEqual(steps[4].angles, [100, 90, 90, 90])

    def test_nothing_moves_the_arm_into_the_table(self):
        steps = run(build(), "usb 1,=0", "usb 1,=65", "usb 1,-10", "usb 1,=40;2,=170", "usb IK,X=9,Y=0,Z=-1", "usb HOME")
        self.assertRefused(steps[1])
        self.assertDone(steps[2])
        self.assertRefused(steps[3])
        self.assertRefused(steps[4])
        self.assertRefused(steps[5])
        self.assertEqual(steps[6].angles, HOME)

        # Not even in many small steps
        for step in run(build(), *["usb 1,-1"] * 60)[1:]:
            self.assertGreater(body(step.angles)[1][2], -0.25)

    def test_the_hand_goes_behind_the_base_only_above_the_shoulder(self):
        _, high, *_ = steps = run(build(), "usb 1,=150;2,=170", "usb HOME")
        self.assertDone(high)
        self.assertLess(body(high.angles)[1][0], -1)
        self.assertEqual(steps[2].angles, HOME)

        # Folded together, the upper arm can hang down. Then it must not open to the back.
        steps = run(build(ELBOW_STRAIGHT_AT=0), "usb 2,=180", "usb 1,=0", "usb 2,=100", *["usb 2,-1"] * 80)
        self.assertDone(steps[2])
        self.assertRefused(steps[3])
        for step in steps[4:]:
            self.assertGreater(body(step.angles, 0)[1][0], -0.25)

    def test_no_mix_of_commands_moves_the_arm_into_the_table(self):
        chance = random.Random(1)

        def any_command():
            shoulder, elbow = chance.randrange(0, 181, 10), chance.randrange(0, 181, 10)
            x, y, z = (chance.randrange(low, 11) for low in (0, -10, 0))
            return chance.choice([f"usb 1,={shoulder}", f"usb 2,={elbow}", f"usb 1,={shoulder};2,={elbow}"] * 3 + [
                f"usb IK,X={x},Y={y},Z={z}", "usb HOME", "usb TEACH,PICK", "usb GO,PICK",
                f"after {chance.randrange(50, 3000)} usb STOP"])

        for straight_at in (90, 0):
            steps = run(build(ELBOW_STRAIGHT_AT=straight_at), *(any_command() for _ in range(1500)))[1:]
            self.assertGreater(sum(1 for step in steps if step.moves), 300)
            for step in steps:
                self.assertGreater(lowest_on_the_way(step, straight_at), -0.21, step)

    def test_the_reason_fits(self):
        for straight_at, command, reason in ((90, "IK,X=10,Y=5,Z=8", "7.1 to 10.0 cm"),
                                             (0, "IK,X=10,Y=5,Z=8", "0.0 to 10.0 cm"),
                                             (90, "IK,X=3,Y=0,Z=5", "7.1 to 10.0 cm"),
                                             (90, "IK,X=9,Y=0,Z=-1", "Z=0 is the table"),
                                             (90, "IK,X=-8,Y=1,Z=5", "Base"),
                                             (90, "IK,X=8,Y=0,Z=5,G=200", "Gripper"),
                                             (90, "1,=0", "into the table"),
                                             (90, "5,=20", "0 to 3"),
                                             (90, "TEACH PICK", "HELP")):
            with self.subTest(command=command, straight_at=straight_at):
                _, step = run(build(ELBOW_STRAIGHT_AT=straight_at), f"usb {command}")
                self.assertRefused(step)
                self.assertIn(reason, step.usb[0])

    def test_commands_in_the_readme(self):
        text = (REPO / "README.md").read_text(encoding="utf-8")
        a_command = r"(?:IK|TEACH|GO|SORT|HOME|STATUS|STOP|HELP|\d+,[=+-])[^`\n]*"
        for straight_at in (90, 0):
            board = build(ELBOW_STRAIGHT_AT=straight_at)

            # Every one of them works, on an arm that stands at HOME and knows its places
            for command in sorted(set(re.findall(f"`({a_command})`", text))):
                with self.subTest(command=command, straight_at=straight_at):
                    self.assertDone(run(board, *TEACH_ALL, "usb HOME", f"usb {command}")[-1])

            # The example for teaching works from the first line to the last
            example = re.findall(f"^{a_command}$", text, re.M)
            self.assertEqual((example[0][:3], example[-1]), ("IK,", "SORT,1"))
            for command, step in zip(example, run(board, *(f"usb {command}" for command in example))[1:]):
                with self.subTest(command=command, straight_at=straight_at):
                    self.assertDone(step)


class Movement(ArmTest):
    def test_slow_and_in_steps_of_one_degree(self):
        start, step = run(build(), "usb 0,=180;1,=130")
        before = HOME
        for _, angles in step.moves:
            self.assertEqual(sum(abs(a - b) for a, b in zip(angles, before)), 1)
            before = angles
        self.assertGreaterEqual(step.time - start.time, 90 * 20)
        self.assertLess(step.time - start.time, 90 * 25)

    def test_stop_and_no_other_command_on_the_way(self):
        for program, command in ((ARM, "IK,X=0,Y=8,Z=5"), (ARM, "0,=180"), (CALIBRATION, "0,=180")):
            with self.subTest(program=program, command=command):
                steps = run(build(program), "after 300 usb 3,=0", "after 600 usb STOP", "usb " + command,
                            "wait 1000", "usb 0,=100")
                step = steps[3]
                self.assertTrue(any(line.startswith("ERR: The arm is still moving") for line in step.usb))
                self.assertRegex(step.usb[-1], "^ERR: Stopped")
                self.assertTrue(110 < step.angles[0] < 130, step.angles)
                self.assertEqual(step.angles[3], 90)
                self.assertEqual(steps[4].moves, [])
                self.assertEqual(steps[5].angles[0], 100)

    def test_stop_while_nothing_moves_does_not_stop_the_next_command(self):
        steps = run(build(), "usb STOP", "usb 0,=100")
        self.assertDone(steps[1])
        self.assertEqual(steps[2].angles[0], 100)

    def test_the_limits_in_the_settings(self):
        runnable = build(SERVO_MIN="{45, 0, 0, 60}", SERVO_MAX="{135, 160, 180, 120}")
        steps = run(runnable, "usb 0,=44", "usb 0,=45", "usb 3,=121", "usb IK,X=2,Y=8,Z=5", "usb IK,X=8,Y=0,Z=5,G=59",
                    "usb IK,X=6,Y=6,Z=5,G=60")
        self.assertRefused(steps[1])
        self.assertDone(steps[2])
        self.assertRefused(steps[3])
        self.assertRefused(steps[4])
        self.assertRefused(steps[5])
        self.assertEqual((steps[6].angles[0], steps[6].angles[3]), (135, 60))

    def test_a_servo_that_turns_the_wrong_way(self):
        steps = run(build(SERVO_REVERSED="{true, false, true, false}"), "usb IK,X=5,Y=5,Z=10", "usb HOME")
        normal = run(build(), "usb IK,X=5,Y=5,Z=10")
        base, shoulder, elbow, gripper = normal[1].angles
        self.assertEqual(steps[1].angles, [180 - base, shoulder, 180 - elbow, gripper])
        self.assertEqual(steps[1].usb, normal[1].usb)
        self.assertEqual(steps[2].angles, HOME)

    def test_limits_of_a_reversed_servo_are_turned_around(self):
        # As the README says. The servo itself must still not go below 40.
        steps = run(build(SERVO_REVERSED="{false, false, true, false}", SERVO_MAX="{180, 180, 140, 180}"),
                    "usb 2,=140", "usb 2,=141")
        self.assertEqual(steps[1].angles[2], 40)
        self.assertRefused(steps[2])

    def test_settings_that_cannot_work_do_not_compile(self):
        for settings in ({"ELBOW_STRAIGHT_AT": 45}, {"ELBOW_STRAIGHT_AT": 0, "FOREARM": 6},
                         {"SERVO_MIN": "{0, 0, 0, 100}"}, {"SERVO_MAX": "{180, 140, 180, 180}"}):
            with self.subTest(settings=settings), self.assertRaisesRegex(AssertionError, "static assertion failed"):
                build(**settings)

    def test_a_servo_that_does_not_start(self):
        steps = run(build(SERVO_PINS="{13, 14, 34, 27}"), "usb 0,=100")
        self.assertTrue(any(line.startswith("ERR") and "34" in line for line in steps[0].usb), steps[0].usb)
        self.assertRefused(steps[1])


class Sorting(ArmTest):
    def setUp(self):
        self.flash = scratch_file("flash")

    def play(self, *instructions, **settings):
        return run(build(**settings), *instructions, flash=self.flash)

    def teach(self, **settings):
        """Teaches everything and returns the angles of base, shoulder and elbow."""
        steps = self.play(*TEACH_ALL, **settings)
        for step in steps[1:]:
            self.assertDone(step)
        return {name: steps[number].angles[:3] for name, number in (("PICK", 2), ("BIN1", 4), ("BIN2", 6))}

    def test_sort_carries_the_thing_from_the_pick_place_to_the_bin(self):
        for straight_at in (90, 0):
            self.flash.unlink(missing_ok=True)
            places = self.teach(ELBOW_STRAIGHT_AT=straight_at)
            for number in (1, 2):
                with self.subTest(straight_at=straight_at, bin=number):
                    # On a new day, the positions are still there
                    _, step = self.play(f"usb SORT,{number}", ELBOW_STRAIGHT_AT=straight_at)
                    self.assertRegex(step.usb[-1], f"^OK: SORT {number} ")

                    times = [time for time, _ in step.moves]
                    moves = [angles for _, angles in step.moves]

                    def first(start, wanted):
                        return next(i for i in range(start, len(moves)) if wanted(moves[i]))

                    # It comes with the gripper open, closes it, and waits a moment
                    at_pick = first(0, lambda angles: angles[:3] == places["PICK"])
                    closed = first(at_pick, lambda angles: angles[3] == 70)
                    self.assertEqual(moves[at_pick][3], 130)
                    self.assertEqual(moves[closed][:3], places["PICK"])
                    self.assertGreater(times[closed + 1] - times[closed], 300)

                    # It keeps the gripper closed until it is at the bin
                    letting_go = first(closed, lambda angles: angles[3] > 70)
                    opened = first(closed, lambda angles: angles[3] == 130)
                    self.assertEqual(moves[letting_go][:3], places[f"BIN{number}"])
                    self.assertEqual(moves[opened][:3], places[f"BIN{number}"])
                    self.assertGreater(times[opened + 1] - times[opened], 300)

                    # It only turns with the hand high above the table, and ends at HOME
                    for before, angles in zip(moves, moves[1:]):
                        if angles[0] != before[0]:
                            self.assertGreater(body(angles, straight_at)[1][2], 4)
                    self.assertEqual(step.angles, HOME)

    def test_go_returns_to_what_was_taught(self):
        places = self.teach()
        steps = self.play("usb 3,=100", "usb go, pick ", "usb GO,BIN1", "usb GO,BIN2", "usb GO,OPEN", "usb GO,CLOSED")
        for step, name in zip(steps[2:5], ("PICK", "BIN1", "BIN2")):
            self.assertDone(step)
            self.assertEqual(step.angles, places[name] + [100])
        for step, gripper in zip(steps[5:], (130, 70)):     # only the gripper moves
            self.assertDone(step)
            self.assertEqual(step.angles[3], gripper)
            self.assertEqual({tuple(angles[:3]) for _, angles in step.moves}, {tuple(places["BIN2"])})

    def test_status_names_what_is_taught(self):
        steps = self.play("usb TEACH,PICK", "usb TEACH,OPEN", "usb STATUS")
        self.assertIn("Taught: PICK OPEN", steps[3].usb)

    def test_sort_needs_everything_it_uses(self):
        for forgotten in ("PICK", "BIN1", "OPEN", "CLOSED"):
            with self.subTest(forgotten=forgotten):
                self.flash.unlink(missing_ok=True)
                steps = self.play(*(line for line in TEACH_ALL if line != f"usb TEACH,{forgotten}"), "usb SORT,1")
                self.assertRefused(steps[-1])
                self.assertIn(forgotten, steps[-1].usb[0])
        self.flash.unlink()
        steps = self.play(*(line for line in TEACH_ALL if line != "usb TEACH,BIN2"), "usb SORT,1", "usb SORT,2")
        self.assertDone(steps[-2])
        self.assertRefused(steps[-1])

    def test_a_gripper_that_would_not_move_is_refused(self):
        self.teach()
        steps = self.play("usb 3,=130", "usb TEACH,CLOSED", "usb SORT,1")
        self.assertRefused(steps[3])

    def test_what_is_not_a_place_or_a_bin(self):
        self.teach()
        lines = ["TEACH", "TEACH,", "TEACH,FOO", "TEACH,PICK,BIN1", "GO", "GO,", "GO,HOME", "GOING,PICK", "SORT",
                 "SORT,", "SORT,0", "SORT,3", "SORT,12", "SORT,1,2", "SORT 1"]
        for line, step in zip(lines, self.play(*("usb " + line for line in lines))[1:]):
            with self.subTest(line=line):
                self.assertRefused(step)

    def test_limits_that_were_narrowed_after_teaching(self):
        self.teach()
        steps = self.play("usb SORT,1", "usb GO,BIN1", "usb SORT,2", SERVO_MAX="{170, 180, 180, 180}")
        self.assertRefused(steps[1])
        self.assertRefused(steps[2])
        self.assertDone(steps[3])

    def test_stop_at_any_moment_of_a_sort(self):
        self.teach()
        length = self.play("usb SORT,1")[1].time
        for moment in range(100, length - 1000, 700):
            with self.subTest(moment=moment):
                steps = self.play(f"after {moment} usb STOP", "usb SORT,1", "wait 1000", "usb SORT,1")
                self.assertRegex(steps[2].usb[-1], "^ERR: Stopped")
                self.assertLess(steps[2].time - steps[1].time, moment + 100)
                self.assertEqual(steps[3].moves, [])
                self.assertRegex(steps[4].usb[-1], "^OK: SORT 1")


class Bluetooth(ArmTest):
    PIN = "480513"

    def setUp(self):
        self.flash = scratch_file("flash")

    def play(self, *instructions, board_package=4, program=ARM):
        return run(build(program, board_package), *instructions, flash=self.flash)

    def for_both_libraries(self):
        """Version 3 and 4 of the ESP32 board package have different Bluetooth libraries."""
        for board_package in (3, 4):
            with self.subTest(board_package=board_package):
                self.flash.unlink(missing_ok=True)
                yield board_package

    def assertUnlocked(self, step):
        self.assertRegex(step.bt[-1], "^OK")
        self.assertNotEqual(step.moves, [])

    def assertLocked(self, step):
        self.assertRefused(step, step.bt)

    def test_nothing_works_without_a_pin(self):
        for program in (ARM, CALIBRATION):
            for version in self.for_both_libraries():
                steps = self.play("connect", "bt 0,=100", "bt PIN,", "bt PIN,1234", "bt PIN", "bt HOME", "bt HELP",
                                  "usb 0,=100", board_package=version, program=program)
                self.assertIn("SETPIN", steps[1].bt[0])
                for step in steps[2:8]:
                    self.assertLocked(step)
                self.assertDone(steps[8])

    def test_the_pin_is_set_over_the_cable_only(self):
        for version in self.for_both_libraries():
            steps = self.play("connect", f"bt SETPIN,{self.PIN}", f"bt PIN,{self.PIN}", f"usb SETPIN,{self.PIN}",
                              f"bt PIN,{self.PIN}", "bt SETPIN,1111", "bt 0,=100", board_package=version)
            self.assertLocked(steps[2])
            self.assertLocked(steps[3])
            self.assertDone(steps[4])
            self.assertLocked(steps[6])
            self.assertUnlocked(steps[7])
            self.assertNotIn(self.PIN, str(steps))

    def test_a_pin_that_is_not_good_changes_nothing(self):
        bad = ["SETPIN", "SETPIN,", "SETPIN,123", "SETPIN,123456789", "SETPIN,12a4", "SETPIN 1234", "SETPINX1234"]
        steps = self.play(f"usb SETPIN,{self.PIN}", *("usb " + line for line in bad),
                          "connect", f"bt pin, {self.PIN} ", "bt 0,=100")
        for step in steps[2:2 + len(bad)]:
            self.assertRefused(step)
        self.assertUnlocked(steps[-1])

    def test_the_pin_stays_when_the_power_is_off(self):
        for program in (ARM, CALIBRATION):
            self.play(f"usb SETPIN,{self.PIN}", program=program)
            for next_program in (ARM, CALIBRATION):
                steps = self.play("connect", "bt PIN,1111", f"bt PIN,{self.PIN}", "bt 0,=100", program=next_program)
                self.assertNotIn("SETPIN", str(steps))
                self.assertLocked(steps[2])
                self.assertUnlocked(steps[4])

    def test_a_new_pin_locks_the_device_again(self):
        steps = self.play(f"usb SETPIN,{self.PIN}", "connect", f"bt PIN,{self.PIN}", "usb SETPIN,2468",
                          "bt 0,=100", f"bt PIN,{self.PIN}", "bt PIN,2468", "bt 0,=100")
        self.assertLocked(steps[5])
        self.assertLocked(steps[6])
        self.assertUnlocked(steps[8])

    def test_the_next_device_is_locked(self):
        for version in self.for_both_libraries():
            self.play(f"usb SETPIN,{self.PIN}", board_package=version)
            steps = self.play("connect", f"bt PIN,{self.PIN}", "bt 0,=100", "disconnect", "connect", "bt 0,=110",
                              board_package=version)
            self.assertUnlocked(steps[3])
            self.assertLocked(steps[6])

            # The same when the change is so quick that nobody was ever missing.
            # What the first device left half typed is gone, so the PIN works at once.
            steps = self.play("connect", f"bt PIN,{self.PIN}", "bt 0,=1\\", "after 5 disconnect", "after 5 connect",
                              "wait 10", f"bt PIN,{self.PIN}", "bt 0,=100", "bt 0,=1\\", "after 5 disconnect",
                              "after 5 connect", "wait 10", "bt 10", board_package=version)
            self.assertUnlocked(steps[8])
            self.assertLocked(steps[13])

            # The same when it happens while the program is just reading the line
            steps = self.play("connect", f"bt PIN,{self.PIN}", "after 20 disconnect", "after 20 connect",
                              "after 20 bt 0,=100", "bt " + ";" * 60 + "\\", "wait 100", board_package=version)
            self.assertEqual([step.moves for step in steps[1:]], [[]] * 7)

    def test_a_second_device_locks_both(self):
        for version in self.for_both_libraries():
            self.play(f"usb SETPIN,{self.PIN}", board_package=version)
            steps = self.play("connect", f"bt PIN,{self.PIN}", "connect", "bt 0,=100", board_package=version)
            self.assertLocked(steps[4])

        steps = self.play("connect", "connect", f"bt PIN,{self.PIN}", "disconnect", "bt 0,=100",
                          f"bt PIN,{self.PIN}", "bt 0,=100")
        self.assertLocked(steps[3])
        self.assertLocked(steps[5])
        self.assertUnlocked(steps[7])

    def test_guessing_the_pin_takes_long(self):
        self.play(f"usb SETPIN,{self.PIN}")
        guesses = [f"bt PIN,{n}" for n in range(1000, 1005)]
        steps = self.play("connect", *guesses, f"bt PIN,{self.PIN}", "disconnect", "connect", f"bt PIN,{self.PIN}",
                          "bt 0,=100", "wait 61000", "bt PIN,1005", f"bt PIN,{self.PIN}", "wait 61000",
                          f"bt PIN,{self.PIN}", "bt 0,=100")
        for number in (7, 10, 11, 13, 14):
            self.assertLocked(steps[number])
        self.assertUnlocked(steps[17])

    def test_anybody_can_stop_the_arm(self):
        for version in self.for_both_libraries():
            steps = self.play("connect", "after 500 bt STOP", "usb 0,=180", board_package=version)
            self.assertRegex(steps[3].bt[-1], "^OK")
            self.assertRegex(steps[3].usb[-1], "^ERR: Stopped")
            self.assertTrue(110 < steps[3].angles[0] < 130, steps[3].angles)

    def test_the_device_goes_away_during_a_movement(self):
        for version in self.for_both_libraries():
            self.play(f"usb SETPIN,{self.PIN}", board_package=version)
            steps = self.play("connect", f"bt PIN,{self.PIN}", "after 500 disconnect", "bt 0,=180", "connect",
                              "bt 0,=90", board_package=version)
            self.assertEqual(steps[4].angles[0], 180)
            self.assertLocked(steps[6])

    def test_answers_go_to_the_one_who_asked(self):
        steps = self.play(f"usb SETPIN,{self.PIN}", "connect", f"bt PIN,{self.PIN}", "bt 0,=100", "usb 0,=90")
        self.assertEqual((steps[4].usb, steps[5].bt), ([], []))
        self.assertUnlocked(steps[4])
        self.assertDone(steps[5])


class Files(unittest.TestCase):
    def test_the_arduino_ide_can_open_both_programs(self):
        programs = sorted(path.relative_to(REPO).as_posix() for path in REPO.rglob("*.ino"))
        self.assertEqual(programs, [f"{ARM}/{ARM}.ino", f"{CALIBRATION}/{CALIBRATION}.ino"])

    def test_the_two_copies_of_the_shared_part_are_the_same(self):
        self.assertEqual((REPO / ARM / "arm_basics.h").read_bytes(), (REPO / CALIBRATION / "arm_basics.h").read_bytes())


if __name__ == "__main__":
    unittest.main()
