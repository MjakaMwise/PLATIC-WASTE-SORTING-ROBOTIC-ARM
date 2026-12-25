// ESP32 4x SG90 Controller for wiring and calibration (50 Hz, fixed 4 channels)
// Library: ESP32Servo (Library Manager)
// Board: ESP32 Dev Module
//
// It moves single servos and knows nothing about the shape of the arm. Use it
// to test the wiring, and to find out how far each servo can go before the arm
// hits something. Keep the arm free of the table while you do that.
//
// Commands come in over the USB cable (Serial Monitor, 115200 baud) or over
// Bluetooth. Bluetooth needs a PIN first, see the README.
//
// Command format (newline-terminated):
//   By INDEX (0..3):
//     "0,+45"   -> servo[0] +45° relative
//     "1,=120"  -> servo[1] to 120° absolute
//   By PIN (matches configured pins below):
//     "13,+10"  -> move servo on GPIO 13 by +10°
//   "STOP" stops at once, "HELP" prints the commands.
//
// Batch multiple ops with ';' (all moved in one synchronized glide):
//   "0,=150;1,-20;26,+30"
//
// Notes:
// - A command that cannot be read, or that leaves the limits, is refused and
//   nothing moves.
// - SG90 pulse window typical: 500..2400 µs
// - Change SERVO_PINS[] to match your wiring.

// --- Settings --------------------------------------------------------------

constexpr const char* BLUETOOTH_NAME = "MjakaMwise";

constexpr int SERVO_MIN_US = 500;   // SG90 typical
constexpr int SERVO_MAX_US = 2400;  // SG90 typical
constexpr int NUM_SERVOS   = 4;

// >>>> EDIT THESE PINS TO MATCH YOUR WIRING <<<<
const int SERVO_PINS[NUM_SERVOS] = {13, 14, 26, 27}; // Base, Shoulder, Elbow, Gripper

// How far each servo may go, in degrees. A servo that turns the wrong way gets
// "true". Its angles then count from the other end, so turn limits that you
// found before around: 40 to 180 becomes 0 to 140. Copy what you find out to the
// top of RoboticArmControl.ino.
constexpr int  SERVO_MIN[NUM_SERVOS]      = {0, 0, 0, 0};
constexpr int  SERVO_MAX[NUM_SERVOS]      = {180, 180, 180, 180};
constexpr bool SERVO_REVERSED[NUM_SERVOS] = {false, false, false, false};

// Speed: the time for one degree. A larger number is slower.
constexpr int STEP_DELAY_MS = 20;

#include "arm_basics.h" // uses the settings above

void handleLine(const String& cmd, Print& out) {
  if (cmd == "HELP") {
    out.println("Commands:");
    out.println("  0,=120 or 1,+45        - Move one servo to an angle or by a step");
    out.println("  0,=150;1,-20;26,+30    - Move several together");
    out.println("  STOP                   - Stop at once, also in the middle of a movement");
    out.println("  SETPIN,<4 to 8 digits> - Set the PIN for Bluetooth (USB cable only)");
    out.println("OK");
    return;
  }

  int targets[NUM_SERVOS];
  if (parseServoCommand(cmd, targets, out)) report(glideMany(targets), "OK: Moved", out);
}

// --- Arduino lifecycle -----------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println("=== SERVO CALIBRATION ===");

  // Attach 4 servos once at boot (prevents channel exhaustion)
  startServos();
  startBluetooth();
  Serial.println("Ready! Send HELP to see the commands.");
}

void loop() {
  listen();
}
