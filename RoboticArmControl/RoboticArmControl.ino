// ESP32 3-DOF Arm + Gripper with Inverse Kinematics
// Library: ESP32Servo (Library Manager)
// Board: ESP32 Dev Module
//
// Commands come in over the USB cable (Serial Monitor, 115200 baud) or over
// Bluetooth. Bluetooth needs a PIN first, see the README.
//
// Command formats:
//   DIRECT CONTROL:
//     "0,+45"   -> servo[0] +45° relative
//     "1,=120"  -> servo[1] to 120° absolute
//     "0,=150;1,+20;2,-30" -> batch operations
//
//   INVERSE KINEMATICS:
//     "IK,X=8,Y=0,Z=5"      -> Move end effector to (8,0,5) in cm
//     "IK,X=8,Y=0,Z=5,G=45" -> Same + set gripper to 45°
//
//   UTILITIES:
//     "HOME"    -> Move to home position (all 90°)
//     "STATUS"  -> Print current angles and position
//     "STOP"    -> Stop at once, also in the middle of a movement
//     "HELP"    -> Print the commands
//
// A command that cannot be read or reached is refused with a reason, and then
// nothing moves.
//
// Coordinate system:
//   Origin at base center
//   X: forward, Y: left, Z: up
//   All distances in cm

#include <math.h>

// --- Settings --------------------------------------------------------------

constexpr const char* BLUETOOTH_NAME = "MjakaMwise";

constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2400;
constexpr int NUM_SERVOS   = 4;

// >>>> EDIT THESE PINS TO MATCH YOUR WIRING <<<<
const int SERVO_PINS[NUM_SERVOS] = {13, 14, 26, 27}; // Base, Shoulder, Elbow, Gripper

// Arm dimensions (in cm)
constexpr float BASE_HEIGHT = 5.0;   // Height from base to shoulder
constexpr float UPPER_ARM   = 5.0;   // Shoulder to elbow
constexpr float FOREARM     = 5.0;   // Elbow to end effector

// How far each servo may go, in degrees. Narrow this down if your arm hits
// itself or something else. A servo that turns the wrong way gets "true".
constexpr int  SERVO_MIN[NUM_SERVOS]      = {0, 0, 0, 0};
constexpr int  SERVO_MAX[NUM_SERVOS]      = {180, 180, 180, 180};
constexpr bool SERVO_REVERSED[NUM_SERVOS] = {false, false, false, false};

// Speed: the time for one degree. A larger number is slower.
constexpr int STEP_DELAY_MS = 20;

#include "arm_basics.h" // uses the settings above

// --- Math Utilities --------------------------------------------------------

float radToDeg(float rad) { return rad * 180.0 / PI; }
float degToRad(float deg) { return deg * PI / 180.0; }

static inline int clampAngle(long a) {
  if (a < 0)   return 0;
  if (a > 180) return 180;
  return (int)a;
}

// --- Forward Kinematics ----------------------------------------------------
// Calculate end effector position from current servo angles
void forwardKinematics(float& x, float& y, float& z) {
  float baseAngle = degToRad(s[0].angle);      // Base rotation
  float shoulderAngle = degToRad(s[1].angle);  // Shoulder pitch
  float elbowAngle = degToRad(s[2].angle);     // Elbow pitch
  
  // Calculate in 2D plane first (ignoring base rotation)
  float shoulderZ = BASE_HEIGHT;
  float elbowZ = shoulderZ + UPPER_ARM * sin(shoulderAngle - PI/2);
  float elbowR = UPPER_ARM * cos(shoulderAngle - PI/2);
  
  float endZ = elbowZ + FOREARM * sin(shoulderAngle + elbowAngle - PI);
  float endR = elbowR + FOREARM * cos(shoulderAngle + elbowAngle - PI);
  
  // Apply base rotation to get 3D coordinates
  x = endR * cos(baseAngle);
  y = endR * sin(baseAngle);
  z = endZ;
}

// --- Inverse Kinematics ----------------------------------------------------
// Calculate servo angles needed to reach target position
// Returns true if solution found, false if unreachable
bool inverseKinematics(float targetX, float targetY, float targetZ, 
                       int& baseAngle, int& shoulderAngle, int& elbowAngle, Print& out) {
  
  // Step 1: Calculate base angle (rotation around Z-axis)
  float baseRad = atan2(targetY, targetX);
  baseAngle = clampAngle((long)radToDeg(baseRad));
  
  // Step 2: Work in 2D plane (cylindrical coordinates)
  float targetR = sqrt(targetX * targetX + targetY * targetY); // Horizontal distance
  float targetH = targetZ - BASE_HEIGHT;  // Height relative to shoulder
  
  // Distance from shoulder to target
  float distance = sqrt(targetR * targetR + targetH * targetH);
  
  // Check if target is reachable
  float maxReach = UPPER_ARM + FOREARM;
  float minReach = fabs(UPPER_ARM - FOREARM);
  
  if (distance > maxReach || distance < minReach) {
    out.printf("ERR: Out of reach. That point is %.1f cm from the shoulder, the arm reaches %.1f to %.1f cm. Nothing was moved.\n",
               distance, minReach, maxReach);
    return false;
  }
  
  // Step 3: Calculate elbow angle using law of cosines
  // cos(elbow) = (upper² + forearm² - distance²) / (2 * upper * forearm)
  float cosElbow = (UPPER_ARM * UPPER_ARM + FOREARM * FOREARM - distance * distance) 
                   / (2.0 * UPPER_ARM * FOREARM);
  cosElbow = constrain(cosElbow, -1.0, 1.0);
  
  float elbowRad = acos(cosElbow);
  // For "elbow down" configuration (more natural), use PI - elbowRad
  elbowRad = PI - elbowRad;
  
  // Step 4: Calculate shoulder angle
  float alpha = atan2(targetH, targetR);  // Angle to target from shoulder
  float beta = acos((UPPER_ARM * UPPER_ARM + distance * distance - FOREARM * FOREARM) 
                    / (2.0 * UPPER_ARM * distance));
  
  float shoulderRad = alpha + beta;
  
  // Convert to servo angles (90° = horizontal)
  shoulderAngle = clampAngle((long)radToDeg(shoulderRad + PI/2));
  elbowAngle = clampAngle((long)radToDeg(elbowRad));
  
  return true;
}

// --- Command Parsing -------------------------------------------------------

// Reads a number such as 8, -2.5 or +0.5, and says no to anything else
bool readNumber(const String& text, float& value) {
  int digits = 0, dots = 0;
  for (unsigned int i = 0; i < text.length(); ++i) {
    if (isDigit(text[i])) ++digits;
    else if (text[i] == '.') ++dots;
    else if (i > 0 || (text[i] != '-' && text[i] != '+')) return false;
  }
  if (digits == 0 || digits > 6 || dots > 1) return false;
  value = text.toFloat();
  return true;
}

// Parse IK command: "IK,X=8,Y=0,Z=5" or "IK,X=8,Y=0,Z=5,G=45"
// X, Y and Z must each be there once. Without G the gripper stays as it is.
bool parseIKCommand(const String& cmd, float& x, float& y, float& z, int& gripperAngle) {
  bool hasX = false, hasY = false, hasZ = false, hasG = false;

  int start = 3; // Skip "IK,"
  while (start <= (int)cmd.length()) {
    int comma = cmd.indexOf(',', start);
    String pair = (comma < 0) ? cmd.substring(start) : cmd.substring(start, comma);

    int eq = pair.indexOf('=');
    if (eq < 0) return false;
    String key = pair.substring(0, eq);  key.trim();
    String val = pair.substring(eq + 1); val.trim();

    bool ok = false;
    if (key == "X" && !hasX) ok = hasX = readNumber(val, x);
    else if (key == "Y" && !hasY) ok = hasY = readNumber(val, y);
    else if (key == "Z" && !hasZ) ok = hasZ = readNumber(val, z);
    else if (key == "G" && !hasG) ok = hasG = readWhole(val, gripperAngle);
    if (!ok) return false;

    if (comma < 0) break;
    start = comma + 1;
  }

  return hasX && hasY && hasZ;
}

void showHelp(Print& out) {
  out.println("Commands:");
  out.println("  IK,X=8,Y=0,Z=5[,G=45]  - Move the hand to a point in cm [and the gripper to 45°]");
  out.println("  0,=120 or 1,+45        - Move one servo to an angle or by a step");
  out.println("  HOME                   - Move to home position");
  out.println("  STATUS                 - Show current state");
  out.println("  STOP                   - Stop at once, also in the middle of a movement");
  out.println("  SETPIN,<4 to 8 digits> - Set the PIN for Bluetooth (USB cable only)");
  out.println("OK");
}

void showStatus(Print& out) {
  float x, y, z;
  forwardKinematics(x, y, z);
  out.println("=== ARM STATUS ===");
  out.printf("Position: X=%.2f Y=%.2f Z=%.2f cm\n", x, y, z);
  report(true, "OK", out);
}

void handleLine(const String& cmd, Print& out) {
  int targets[NUM_SERVOS];
  currentAngles(targets);

  if (cmd == "HELP") {
    showHelp(out);
  } else if (cmd == "STATUS") {
    showStatus(out);
  } else if (cmd == "HOME") {
    report(glideMany(HOME_ANGLES), "OK: Moved to HOME position", out);
  } else if (cmd.startsWith("IK")) {
    float x, y, z;
    if (!parseIKCommand(cmd, x, y, z, targets[3])) {
      out.println("ERR: Cannot read that. Use: IK,X=8,Y=0,Z=5[,G=45]. Nothing was moved.");
      return;
    }
    if (!inverseKinematics(x, y, z, targets[0], targets[1], targets[2], out)) return;
    if (refuseOutsideLimits(targets, out)) return;
    out.printf("IK: Target (%.2f, %.2f, %.2f) -> Base=%d° Shoulder=%d° Elbow=%d°\n",
               x, y, z, targets[0], targets[1], targets[2]);
    if (!glideMany(targets)) {
      out.println("ERR: Stopped on the way.");
      return;
    }
    // Verify with forward kinematics
    forwardKinematics(x, y, z);
    out.printf("OK: Reached (%.2f, %.2f, %.2f)\n", x, y, z);
  } else if (parseServoCommand(cmd, targets, out)) {
    report(glideMany(targets), "OK: Moved", out);
  }
}

// --- Arduino Lifecycle -----------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println("=== 3-DOF ARM WITH IK ===");

  startServos();
  startBluetooth();
  Serial.println("Ready! Send HELP to see the commands.");
}

void loop() {
  listen();
}
