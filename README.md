# Plastic Sorting Robotic Arm

A small robotic arm that picks things up and puts them into one of two bins, **sorted by colour**. An ESP32 moves four hobby servos. A Python program can look through a camera and tell the arm which bin to use.

**What it cannot do:** it sees colours, not materials. It cannot tell PET from HDPE, and it does not see clear, white or grey plastic. The arm has no sensors, so it does not notice when it missed something.

**Status:** everything was tested on a computer, with simulated servos and generated pictures, and both programs compile for the ESP32. It has **not been tried on a real arm yet**, so go through the first start step by step.

## 1. Parts and wiring

This is what the code uses:

- an ESP32 board of the type "ESP32 Dev Module" (an ESP32-S3 or ESP32-C3 does not have the Bluetooth that is needed here)
- four hobby servos such as the SG90 (50 Hz, pulses of 500 to 2400 µs)
- a USB cable that carries data
- only for sorting with the camera: a computer with a webcam

| Servo | Part of the arm | Signal wire goes to |
| --- | --- | --- |
| 0 | Base, turns the arm | GPIO 13 |
| 1 | Shoulder, moves the upper arm | GPIO 14 |
| 2 | Elbow, moves the forearm | GPIO 26 |
| 3 | Gripper | GPIO 27 |

For other pins, change `SERVO_PINS` at the top of both programs. The code does not say how the servos get their power. In general, four servos need their own 5 V supply, and its GND must be connected to the GND of the ESP32.

## 2. Put the program on the board

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. In the Boards Manager, install **esp32** by Espressif Systems. In the Library Manager, install **ESP32Servo**. The programs were compiled with esp32 3.3.13 and 4.0.0 and with ESP32Servo 6.0.0.
3. Open `RoboticArmControl/RoboticArmControl.ino`. Measure your arm and fill in `BASE_HEIGHT`, `UPPER_ARM` and `FOREARM` at the top.
4. Choose the board **ESP32 Dev Module** and your port, and click Upload.
5. Open the Serial Monitor, choose **115200 baud** and **New Line**, and send `HELP`.

## 3. First start

**Keep your hands away when the board gets power or restarts.** All servos then jump to 90° at once. After that, the arm only moves slowly. Many boards also restart when a program opens the serial port.

If the arm is new, use the program in `Servo_BLE_Serial_Callibration_Code_ESP32DevModule` first. It only moves single servos, so you can find out how far each one can go before something touches. Write these limits into `SERVO_MIN` and `SERVO_MAX` at the top of `RoboticArmControl.ino`.

### How is your elbow mounted? (one minute)

The program has to know at which angle of the elbow servo your arm is straight. Send `HOME` and look at the arm from the side:

| What you see | What to do |
| --- | --- |
| Upper arm and forearm are in one level line | Nothing, `ELBOW_STRAIGHT_AT = 90` is already set |
| The forearm hangs straight down | Set `ELBOW_STRAIGHT_AT = 0` at the top of `RoboticArmControl.ino` and upload again |
| Something else | Take that part off its servo and put it back so that the arm looks as in the first row. Keep 90 |

Then see if the servos turn the right way:

| Send | The arm must |
| --- | --- |
| `0,+10` | turn to its left |
| `1,+10` | lift the upper arm |
| `2,+10` | lift the forearm (with 90), or bend it further down (with 0) |

If one of them goes the other way, set its place in `SERVO_REVERSED` to `true`. If you already found limits for that servo, turn them around too: 40 to 180 becomes 0 to 140.

To finish, send `IK,X=8,Y=0,Z=5` and measure: the gripper must be 8 cm in front of the middle of the base and 5 cm above the table. If that is out of reach for your arm, take another point.

## 4. Commands

Every answer ends with a line that starts with `OK` or `ERR`. A command that the program cannot read or that the arm cannot reach is refused with the reason, and nothing moves.

| Command | What it does |
| --- | --- |
| `IK,X=8,Y=0,Z=5` | Moves the hand to a point, in cm |
| `IK,X=5,Y=-5,Z=10,G=45` | The same, and turns the gripper servo to 45° |
| `0,=120` or `1,+45` | Moves one servo to an angle, or by a step. You can also use its pin: `13,-20` |
| `0,=150;1,+20;2,-30` | Moves several servos together |
| `TEACH,PICK` | Stores where the arm is now. Also: `TEACH,BIN1`, `TEACH,BIN2` |
| `TEACH,OPEN` | Stores the angle of the gripper. Also: `TEACH,CLOSED` |
| `GO,PICK` | Goes to what is stored under a name |
| `SORT,1` or `SORT,2` | Picks up and puts into bin 1 or 2 |
| `HOME` | Moves all servos to 90° |
| `STATUS` | Shows angles, position and what is taught |
| `STOP` | Stops at once, also in the middle of a movement |

**X** is forward, where the arm points at `HOME`. **Y** is left, so points on the right have a negative Y. **Z** is up from the table. The arm reaches the half circle in front of it. How far a point may be from the shoulder depends on your arm: with the lengths in the code that is 7.1 to 10 cm with `ELBOW_STRAIGHT_AT = 90`, and 0 to 10 cm with 0.

The arm moves one degree every 20 ms. For another speed, change `STEP_DELAY_MS`.

## 5. Bluetooth

The commands also work over Bluetooth, for example with a Bluetooth terminal app on an Android phone. Bluetooth stays locked until you choose a PIN. Send `SETPIN,<4 to 8 digits>` over the USB cable once.

Then pair the phone with **MjakaMwise**, connect, and send `PIN,<your digits>`. This is needed again for every new connection. `STOP` works without the PIN.

## 6. Teach the arm and sort

Move the arm with commands, not by hand: it does not feel where you push it. Choose a pick place that is free when the arm is at `HOME`, for example on the right. The angles and points here are only examples, use the ones that fit your arm:

```
IK,X=5,Y=-7,Z=1
TEACH,PICK
IK,X=0,Y=8,Z=3
TEACH,BIN1
IK,X=5,Y=6,Z=3
TEACH,BIN2
3,=130
TEACH,OPEN
3,=70
TEACH,CLOSED
SORT,1
```

Teach `CLOSED` with a thing in the gripper, and only close it until it holds. The board remembers all this without power. `SORT,1` lifts the arm, goes to the pick place, closes the gripper, carries the thing over to the bin with the arm raised, lets go, and returns to `HOME`.

## 7. Sort with the camera

You need Python 3.9 or newer. In the folder `sorter` (on Linux and macOS, write `python3` instead of `python`):

```
python -m pip install -r requirements.txt
python sort_by_colour.py learn 1
python sort_by_colour.py learn 2
python sort_by_colour.py look
python sort_by_colour.py run --port COM5
```

If pip says that Python is "externally managed", first run `python3 -m venv venv` and `source venv/bin/activate`.

1. Put white paper under the pick place. Point the camera so that the pick place is in the middle of the picture.
2. `learn` shows a small box. Fill it with a thing for that bin and press the space bar. The colours are stored in `colours.ini`, and you can also change the numbers there.
3. `look` shows what the program would do, without the arm. Try it with your things first.
4. `run` sends `SORT,1` or `SORT,2` to the arm. Before you start it, send `HOME` and close the Serial Monitor. Use the port of your board. Q in the window, or Ctrl+C, ends the program and stops the arm.

The pick place must be empty at the start and after every thing. So the arm never grabs at the same thing again and again. Learn the colours again when the light changes. For another camera, write `--camera 1` before the command: `python sort_by_colour.py --camera 1 look`.

## 8. Tests

With Python and a C++ compiler (g++ or clang++, on Windows inside WSL):

```
python -m pip install -r sorter/requirements.txt
python -m unittest
```

The tests run both ESP32 programs on a simulated board. They move the simulated arm to points all around it, work out with separate arithmetic where the hand really is, and check that nothing goes into the table. They also try commands with mistakes, the PIN, `STOP`, and sorting with generated pictures over a simulated serial port. They cannot show how strong, how exact or how reliable a real arm is.
