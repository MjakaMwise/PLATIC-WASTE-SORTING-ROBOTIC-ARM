"""Tests for the two Arduino programs, on a simulated board with simulated servos.

They show that the commands are right. They cannot show how
a real arm behaves.
"""

import unittest

from tests.simulated_board import ARM, CALIBRATION, REPO, build, run, scratch_file

HOME = [90, 90, 90, 90]


class ArmTest(unittest.TestCase):
    def assertRefused(self, step, answers=None):
        """One answer that starts with ERR, and no servo moved."""
        answers = step.usb if answers is None else answers
        self.assertEqual(len(answers), 1, answers)
        self.assertRegex(answers[0], r"^ERR: \w+")
        self.assertEqual(step.moves, [], answers)

    def assertDone(self, step):
        self.assertRegex(step.usb[-1], "^OK", step.usb)


class Commands(ArmTest):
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
