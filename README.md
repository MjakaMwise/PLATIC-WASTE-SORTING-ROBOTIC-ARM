# Plastic Sorting Robotic Arm 🤖♻️

## Overview

The goal of this project is a **robotic arm** that **detects, picks and sorts plastic waste** by colour, type or size, to show how robotics and automation can support **sustainable recycling**.

**It does not detect or sort anything yet.** What is in this repository today is the first step: firmware that moves the arm on command. Detection and sorting are [planned work](#planned).

## What is here now

| Part | File | State |
|---|---|---|
| Move each servo by a Bluetooth command | `RoboticArmControl.ino` | In the code |
| Move the tip of the arm to a point given in centimetres (inverse kinematics) | `RoboticArmControl.ino` | In the code |
| `HOME` and `STATUS` commands | `RoboticArmControl.ino` | In the code |
| Sketch for trying out and calibrating the servos | `Servo_BLE_Serial_Callibration_Code_ESP32DevModule.ino` | In the code |
| Detecting plastic with a sensor or a camera | | Planned |
| Deciding what kind of plastic it is | | Planned |
| Picking items up and sorting them into bins | | Planned |

## Hardware, as the code has it

* **Board**: ESP32 Dev Module.
* **Servos**: four hobby servos, driven at 50 Hz with pulses from 500 to 2400 µs (the usual values for an SG90).
* **Library**: `ESP32Servo`, from the Arduino Library Manager.
* **Bluetooth**: classic Bluetooth serial (the `BluetoothSerial` library), not BLE, even though one file name says BLE. The device shows up as **MjakaMwise**.

| Servo | Joint | GPIO pin |
|---|---|---|
| 0 | Base | 13 |
| 1 | Shoulder | 14 |
| 2 | Elbow | 26 |
| 3 | Gripper | 27 |

If your wiring differs, change `SERVO_PINS` at the top of each sketch.

## Getting started

1. In the Arduino IDE, install the ESP32 boards and the `ESP32Servo` library.
2. Open one of the two `.ino` files. The IDE wants every sketch in a folder with the same name as the file. If it offers to make that folder, accept.
3. In `RoboticArmControl.ino`, set `BASE_HEIGHT`, `UPPER_ARM` and `FOREARM` to your arm, measured in centimetres. They are 5 cm each until you change them, and every position the firmware works out depends on them.
4. Choose the board **ESP32 Dev Module** and upload.
5. Pair with **MjakaMwise**, open a Bluetooth serial terminal, and send one command per line.

When the board starts, it moves all four servos to 90°. Keep the arm clear of everything when you switch it on.

## Commands

### Move servos directly

Both sketches understand these.

| Command | What it does |
|---|---|
| `0,+45` | Servo 0 turns 45° further |
| `1,=120` | Servo 1 goes to 120° |
| `0,=150;1,+20;2,-30` | Several servos in one command, moving together |
| `0,=120;1,=110;2,=80` | Three servos to set angles |

The first number is the servo (0 to 3) or its GPIO pin. Angles stop at 0° and 180°. The firmware does not check these moves against the table or the arm itself, so go in small steps.

### Move to a point, go home, ask where the arm is

Only `RoboticArmControl.ino` understands these.

| Command | What it does |
|---|---|
| `IK,X=6,Y=3,Z=8` | Moves the tip of the arm to X = 6 cm, Y = 3 cm, Z = 8 cm |
| `IK,X=6,Y=3,Z=8,G=45` | The same, and sets the gripper servo to 45° |
| `IK,X=8,Y=0,Z=5` | Reaches straight forward |
| `IK,X=5,Y=5,Z=10` | Reaches up and to the left |
| `IK,X=0,Y=7,Z=5` | Reaches directly to the left |
| `HOME` | Moves all four servos to 90° |
| `STATUS` | Prints the four angles and the position worked out from them |

These points are within reach with the default lengths of 5 cm. With your own lengths, other points are.

After an `IK` command the firmware prints the angles it chose and where those angles put the tip:

```
IK: Target (6.00, 3.00, 8.00) -> Base=26° Shoulder=156° Elbow=85°
OK: Reached (6.08, 2.96, 7.94)
```

`Reached` is arithmetic, not a measurement, because the arm has no sensors. It differs a little from the target because the servo angles are whole degrees.

## Coordinates and angles

* **Origin**: the centre of the base, on the table. **X** is forward, **Y** is left, **Z** is up, all in centimetres.
* **Base** (servo 0): 0° points along +X, 90° along +Y.
* **Shoulder** (servo 1): 90° holds the upper arm level, 180° points it straight up.
* **Elbow** (servo 2): 0° keeps the forearm in line with the upper arm. A larger angle folds the forearm down by that many degrees.

### Check this on your arm first

These angle meanings are the ones `inverseKinematics()` works with. The two kinematics functions were checked against each other by arithmetic on a computer, which cannot show whether the meanings match a real arm. To check that, look at the arm at `HOME`, which is also the pose it takes when the board starts:

* **Upper arm level, forearm pointing straight down**: the meanings are right. With the default lengths, `STATUS` then reports `Y=5.00 Z=0.00`, the tip 5 cm to the left at table height.
* **Whole arm in one level line**: your elbow servo reads the other way, with 90° as straight. Then `IK` sends the arm to the wrong places, and the elbow arithmetic in both `inverseKinematics()` and `forwardKinematics()` has to change.
* **Anything else**: neither function matches your arm yet.

## How a point becomes angles

1. **Base**: `atan2(Y, X)` turns the arm toward the target.
2. **Shoulder and elbow**: the law of cosines, in the upright plane through the target. Of the two possible solutions the firmware takes the one with the elbow above the line from the shoulder to the target.
3. The angles are cut to whole degrees, and the servos move there one degree at a time.

## What the arm can reach, and what the firmware does not check

With the default lengths the shoulder joint is 5 cm above the centre of the base, and the tip can be at most 10 cm from that joint (5 cm upper arm + 5 cm forearm). The distance is measured from the shoulder, not from the origin.

* **Too far**: the command is refused and nothing moves. The firmware answers with the distance, for example `IK: Target unreachable. Distance=11.58cm (min=0.00, max=10.00)`.
* **Negative Y is not handled.** The base servo covers +X, +Y and −X. A point with a negative Y is not refused: the base stops at 0° and the arm goes somewhere else. Asked for the point (5, −5, 10), the firmware answers `OK: Reached (7.09, 0.00, 10.05)`.
* **The same happens when the shoulder would have to go past 180°**, for points high up and close to the base. Asked for the point (0, 1, 14), it answers `OK: Reached (-0.00, 3.83, 13.21)`.
* So compare the `Reached` line with what you asked for.
* **No check for the table or the arm itself.** A point below the table is accepted if it is within reach, and nothing stops the arm on its way to a point.
* **Whole degrees**: with the default lengths, `Reached` is about 0.1 cm from the target on average and at most about 0.2 cm.
* `X`, `Y` or `Z` left out of an `IK` command counts as 0.

## Planned

None of this is in the repository yet:

* 🔍 **Detection**: a sensor or a camera that notices a plastic item.
* 🧠 **Classification**: deciding its kind by colour, type or size, for example PET, HDPE or LDPE.
* ♻️ **Sorting**: picking the item up and placing it in the right bin, with a log or LEDs to confirm.
* A program for the image side, for example Python with OpenCV on a computer or a Raspberry Pi, that tells the arm where to go.
* Later: AI-based classification, data on what was sorted, energy-efficient operation.

## Tech stack

* **Now**: ESP32 Dev Module, four hobby servos, Arduino C++ with `ESP32Servo` and `BluetoothSerial`.
* **Planned**: sensors or a camera, Raspberry Pi, Python and OpenCV.

## Where it could be used, once it sorts

* ✅ Recycling centres.
* ✅ Teaching projects in robotics and AI.
* ✅ Showing real-world use of automation for the environment.

---

⚡ *This project is a step toward merging robotics with sustainability, showing how technology can make recycling smarter and more efficient.*
