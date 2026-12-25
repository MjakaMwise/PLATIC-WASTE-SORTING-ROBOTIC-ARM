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
//   SORTING:
//     "TEACH,PICK"   -> Store this position as the pick place, also BIN1 and BIN2
//     "TEACH,OPEN"   -> Store this gripper angle as open, also CLOSED
//     "GO,PICK"      -> Go to a stored position or gripper angle
//     "SORT,1"       -> Pick up and put into bin 1, or 2 with "SORT,2"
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
//   Origin on the table, under the center of the base
//   X: forward (where the arm points at HOME), Y: left, Z: up
//   All distances in cm

#include <math.h>

// --- Settings --------------------------------------------------------------

constexpr const char* BLUETOOTH_NAME = "MjakaMwise";

constexpr int SERVO_MIN_US = 500;
constexpr int SERVO_MAX_US = 2400;
constexpr int NUM_SERVOS   = 4;

// >>>> EDIT THESE PINS TO MATCH YOUR WIRING <<<<
const int SERVO_PINS[NUM_SERVOS] = {13, 14, 26, 27}; // Base, Shoulder, Elbow, Gripper

// >>>> HOW IS YOUR ELBOW MOUNTED? 90 or 0 <<<<
// This is the angle of the elbow servo at which the arm is straight.
//   90: at HOME the forearm is in line with the upper arm. It can bend up and down.
//    0: at HOME the forearm hangs down at a right angle. It can only bend down.
// The one-minute check in the README shows which one is right for your arm.
constexpr int ELBOW_STRAIGHT_AT = 90;

// Arm dimensions (in cm)
constexpr float BASE_HEIGHT = 5.0;   // Height from table to shoulder
constexpr float UPPER_ARM   = 5.0;   // Shoulder to elbow
constexpr float FOREARM     = 5.0;   // Elbow to end effector

// How far each servo may go, in degrees. Narrow this down if your arm hits
// itself or something else. A servo that turns the wrong way gets "true". Its
// angles then count from the other end, so turn limits that you found before
// around: 40 to 180 becomes 0 to 140.
constexpr int  SERVO_MIN[NUM_SERVOS]      = {0, 0, 0, 0};
constexpr int  SERVO_MAX[NUM_SERVOS]      = {180, 180, 180, 180};
constexpr bool SERVO_REVERSED[NUM_SERVOS] = {false, false, false, false};

// Speed: the time for one degree. A larger number is slower.
constexpr int STEP_DELAY_MS = 20;

#include "arm_basics.h" // uses the settings above

static_assert(ELBOW_STRAIGHT_AT == 90 || ELBOW_STRAIGHT_AT == 0, "ELBOW_STRAIGHT_AT must be 90 or 0.");
static_assert(ELBOW_STRAIGHT_AT == 90 || FOREARM <= BASE_HEIGHT,
              "The forearm hangs down at HOME and would hit the table. Put the arm on a box and add its height to BASE_HEIGHT.");

// The shoulder angle for turning with the hand high above the table
constexpr int RAISED_SHOULDER = 150;
static_assert(RAISED_SHOULDER <= SERVO_MAX[1],
              "The shoulder cannot go up to RAISED_SHOULDER. Lower it, but keep it so high that the arm passes above your bins.");

// Time for the gripper to take hold or let go before the arm moves on
constexpr int GRIP_TIME_MS = 400;

// Servos go to whole degrees, so a height can be off by this much (in cm)
constexpr float ROUNDING = 0.02 * (UPPER_ARM + FOREARM);

// --- Math Utilities --------------------------------------------------------

float radToDeg(float rad) { return rad * 180.0 / PI; }
float degToRad(float deg) { return deg * PI / 180.0; }

// How the elbow is mounted decides what its servo angle means. The bend is
// 0° when the arm is straight and positive when the forearm points up from there.
float elbowBend(float servoAngle) { return ELBOW_STRAIGHT_AT == 90 ? servoAngle - 90 : -servoAngle; }
float elbowServo(float bend)      { return ELBOW_STRAIGHT_AT == 90 ? bend + 90 : -bend; }

// --- Forward Kinematics ----------------------------------------------------
// Calculate end effector position from servo angles
void forwardKinematics(const int angles[NUM_SERVOS], float& x, float& y, float& z) {
  float baseAngle = degToRad(angles[0] - 90);      // 0 = forward, positive = left
  float shoulderAngle = degToRad(angles[1] - 90);  // 0 = level, positive = up
  float forearmAngle = shoulderAngle + degToRad(elbowBend(angles[2]));

  // Calculate in 2D plane first (ignoring base rotation)
  float endR = UPPER_ARM * cos(shoulderAngle) + FOREARM * cos(forearmAngle);
  float endZ = BASE_HEIGHT + UPPER_ARM * sin(shoulderAngle) + FOREARM * sin(forearmAngle);

  // Apply base rotation to get 3D coordinates
  x = endR * cos(baseAngle);
  y = endR * sin(baseAngle);
  z = endZ;
}

// Rounds for printing, so that nobody has to read "-0.0"
float shown(float cm) { return round(cm * 10) / 10 + 0.0f; }

// How high the lowest part of the arm is: the elbow or the hand
float lowestPoint(const int angles[NUM_SERVOS]) {
  float x, y, z;
  forwardKinematics(angles, x, y, z);
  return min(z, (float)(BASE_HEIGHT + UPPER_ARM * sin(degToRad(angles[1] - 90))));
}

// How far the hand is in front of the middle of the base, less than 0 is behind.
// Only a hand below the shoulder counts, because it could hit the base.
float inFrontOfBase(const int angles[NUM_SERVOS]) {
  const int forward[NUM_SERVOS] = {90, angles[1], angles[2], angles[3]};
  float x, y, z;
  forwardKinematics(forward, x, y, z);
  return z < BASE_HEIGHT ? x : 0;
}

// --- Inverse Kinematics ----------------------------------------------------
// Calculate servo angles needed to reach target position
// If it is unreachable, this says why and returns false
bool inverseKinematics(float targetX, float targetY, float targetZ,
                       int targets[NUM_SERVOS], Print& out) {
  if (targetZ < 0) {
    out.println("ERR: Z=0 is the table, so Z cannot be smaller than 0. Nothing was moved.");
    return false;
  }

  // Step 1: Calculate base angle (rotation around Z-axis)
  float baseDeg = 90 + radToDeg(atan2(targetY, targetX));

  // Step 2: Work in 2D plane (cylindrical coordinates)
  float targetR = sqrt(targetX * targetX + targetY * targetY); // Horizontal distance
  float targetH = targetZ - BASE_HEIGHT;  // Height relative to shoulder

  // Distance from shoulder to target
  float distance = sqrt(targetR * targetR + targetH * targetH);

  // Check if target is reachable. How near it can be depends on how far the elbow bends.
  float maxBend = degToRad(max(fabs(elbowBend(SERVO_MIN[2])), fabs(elbowBend(SERVO_MAX[2]))));
  float maxReach = UPPER_ARM + FOREARM;
  float minReach = sqrt(UPPER_ARM * UPPER_ARM + FOREARM * FOREARM + 2 * UPPER_ARM * FOREARM * cos(maxBend));

  if (distance > maxReach + 0.01 || distance < minReach - 0.01) {
    out.printf("ERR: Out of reach. That point is %.1f cm from the shoulder, the arm reaches %.1f to %.1f cm. Nothing was moved.\n",
               distance, minReach, maxReach);
    return false;
  }

  // Step 3: Calculate how far the elbow is bent using law of cosines
  float cosBend = (distance * distance - UPPER_ARM * UPPER_ARM - FOREARM * FOREARM)
                  / (2.0 * UPPER_ARM * FOREARM);
  float bend = acos(constrain(cosBend, -1.0, 1.0));

  // Step 4: Calculate shoulder angle. The elbow can be above the line from
  // shoulder to hand (side -1) or below it (side 1). Above is better, because
  // it keeps the arm away from the table.
  float alpha = atan2(targetH, targetR);  // Angle to target from shoulder
  int angles[NUM_SERVOS];
  memcpy(angles, targets, sizeof angles);
  for (int side = -1; side <= 1; side += 2) {
    float shoulderRad = alpha - side * atan2(FOREARM * sin(bend), UPPER_ARM + FOREARM * cos(bend));

    // Convert to servo angles (90° = horizontal)
    angles[0] = lround(baseDeg);
    angles[1] = lround(90 + radToDeg(shoulderRad));
    angles[2] = lround(elbowServo(side * radToDeg(bend)));

    bool possible = outsideLimits(angles) < 0 && lowestPoint(angles) >= -ROUNDING;
    if (possible || side < 0) memcpy(targets, angles, sizeof angles);
    if (possible) return true;
  }

  // Neither of the two works. Say what is wrong with the first one.
  if (!refuseOutsideLimits(targets, out)) {
    out.println("ERR: The elbow would have to go below the table. Nothing was moved.");
  }
  return false;
}

// --- Moving without hitting the table or the base ---------------------------

// Goes through the steps of glideMany() without moving anything
bool wayIsFree(const int targets[NUM_SERVOS]) {
  int angles[NUM_SERVOS];
  currentAngles(angles);
  // If it is too low or too far back already, that may only get better
  float lowest = min(lowestPoint(angles), -ROUNDING);
  float back   = min(inFrontOfBase(angles), -ROUNDING);
  while (stepTowards(angles, targets)) {
    if (lowestPoint(angles) < lowest || inFrontOfBase(angles) < back) return false;
  }
  return true;
}

// Goes there with the arm raised on the way: up, turn, down.
// Returns false if STOP came.
bool travelTo(const int targets[NUM_SERVOS]) {
  int angles[NUM_SERVOS];
  currentAngles(angles);
  angles[1] = max(angles[1], RAISED_SHOULDER);
  if (!glideMany(angles)) return false;
  for (int i = 0; i < NUM_SERVOS; ++i) if (i != 1) angles[i] = targets[i];
  return glideMany(angles) && glideMany(targets);
}

// Straight there if the way is free, otherwise with the arm raised
bool moveTo(const int targets[NUM_SERVOS]) {
  return wayIsFree(targets) ? glideMany(targets) : travelTo(targets);
}

// --- Taught positions and sorting ------------------------------------------
// Positions are stored as servo angles, and stay when the power is off.

constexpr int NUM_PLACES = 5;
enum { AT_PICK, AT_BIN1, AT_BIN2, GRIP_OPEN, GRIP_CLOSED };
const char* const PLACE_NAMES[NUM_PLACES] = {"PICK", "BIN1", "BIN2", "OPEN", "CLOSED"};

int  places[NUM_PLACES][NUM_SERVOS];
bool taught[NUM_PLACES];

void loadPlaces() {
  for (int i = 0; i < NUM_PLACES; ++i) {
    taught[i] = memory.isKey(PLACE_NAMES[i]) &&
                memory.getBytes(PLACE_NAMES[i], places[i], sizeof places[i]) == sizeof places[i];
  }
}

// Returns -1 if there is no place with that name
int placeNamed(const String& name) {
  for (int i = 0; i < NUM_PLACES; ++i) if (name == PLACE_NAMES[i]) return i;
  return -1;
}

// PICK, BIN1 and BIN2 are about the arm, OPEN and CLOSED only about the gripper
bool isGrip(int place) { return place == GRIP_OPEN || place == GRIP_CLOSED; }

void usePlace(int place, int targets[NUM_SERVOS]) {
  if (isGrip(place)) targets[3] = places[place][3];
  else for (int i = 0; i < 3; ++i) targets[i] = places[place][i];
}

void teach(int place, Print& out) {
  currentAngles(places[place]);
  taught[place] = memory.putBytes(PLACE_NAMES[place], places[place], sizeof places[place]) == sizeof places[place];
  if (taught[place]) out.printf("OK: %s is stored\n", PLACE_NAMES[place]);
  else out.println("ERR: The board could not store that.");
}

// Names everything that is not taught yet. Returns false if there is something.
bool allTaught(std::initializer_list<int> needed, Print& out) {
  bool all = true;
  for (int place : needed) {
    if (taught[place]) continue;
    out.print(all ? "ERR: Not taught yet: " : ", ");
    out.print(PLACE_NAMES[place]);
    all = false;
  }
  if (!all) out.println(". Nothing was moved.");
  return all;
}

void goTo(int place, Print& out) {
  int targets[NUM_SERVOS];
  currentAngles(targets);
  if (!allTaught({place}, out)) return;
  usePlace(place, targets);
  if (refuseOutsideLimits(targets, out)) return;
  report(isGrip(place) ? glideMany(targets) : travelTo(targets), "OK: Moved", out);
}

// Picks something up and puts it into a bin. The arm cannot feel whether it
// really holds something.
void sortInto(int bin, Print& out) {
  // Check everything before the first movement
  if (!allTaught({AT_PICK, bin, GRIP_OPEN, GRIP_CLOSED}, out)) return;

  int openAtPick[NUM_SERVOS], closedAtPick[NUM_SERVOS], closedAtBin[NUM_SERVOS], openAtBin[NUM_SERVOS];
  usePlace(AT_PICK, openAtPick);   usePlace(GRIP_OPEN, openAtPick);
  usePlace(AT_PICK, closedAtPick); usePlace(GRIP_CLOSED, closedAtPick);
  usePlace(bin, closedAtBin);      usePlace(GRIP_CLOSED, closedAtBin);
  usePlace(bin, openAtBin);        usePlace(GRIP_OPEN, openAtBin);
  if (refuseOutsideLimits(openAtPick, out) || refuseOutsideLimits(closedAtBin, out)) return;
  if (openAtPick[3] == closedAtPick[3]) {
    out.println("ERR: OPEN and CLOSED are the same gripper angle. Teach one of them again. Nothing was moved.");
    return;
  }

  bool finished = travelTo(openAtPick) && glideMany(closedAtPick) && waitAndListen(GRIP_TIME_MS)
               && travelTo(closedAtBin) && glideMany(openAtBin) && waitAndListen(GRIP_TIME_MS)
               && travelTo(HOME_ANGLES);
  report(finished, bin == AT_BIN1 ? "OK: SORT 1 movement finished" : "OK: SORT 2 movement finished", out);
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
  if (cmd[2] != ',' && cmd[2] != ' ') return false;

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
  out.println("  TEACH,PICK             - Store this position. Also: BIN1, BIN2");
  out.println("  TEACH,OPEN             - Store this gripper angle. Also: CLOSED");
  out.println("  GO,PICK                - Go to what is stored under a name");
  out.println("  SORT,1 or SORT,2       - Pick up and put into bin 1 or 2");
  out.println("  HOME                   - Move to home position");
  out.println("  STATUS                 - Show current state");
  out.println("  STOP                   - Stop at once, also in the middle of a movement");
  out.println("  SETPIN,<4 to 8 digits> - Set the PIN for Bluetooth (USB cable only)");
  out.println("OK");
}

void showStatus(Print& out) {
  int angles[NUM_SERVOS];
  float x, y, z;
  currentAngles(angles);
  forwardKinematics(angles, x, y, z);
  out.println("=== ARM STATUS ===");
  out.printf("Position: X=%.1f Y=%.1f Z=%.1f cm\n", shown(x), shown(y), shown(z));
  out.print("Taught:");
  for (int i = 0; i < NUM_PLACES; ++i) if (taught[i]) out.printf(" %s", PLACE_NAMES[i]);
  out.println();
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
    report(moveTo(HOME_ANGLES), "OK: Moved to HOME position", out);
  } else if (cmd.startsWith("TEACH,") || cmd.startsWith("GO,")) {
    String name = cmd.substring(cmd.indexOf(',') + 1);
    name.trim();
    int place = placeNamed(name);
    if (place < 0) out.println("ERR: There is no such name. Use PICK, BIN1, BIN2, OPEN or CLOSED. Nothing was moved.");
    else if (cmd.startsWith("GO,")) goTo(place, out);
    else teach(place, out);
  } else if (cmd.startsWith("SORT")) {
    if (cmd == "SORT,1") sortInto(AT_BIN1, out);
    else if (cmd == "SORT,2") sortInto(AT_BIN2, out);
    else out.println("ERR: Use SORT,1 or SORT,2. Nothing was moved.");
  } else if (cmd.startsWith("IK")) {
    float x, y, z;
    if (!parseIKCommand(cmd, x, y, z, targets[3])) {
      out.println("ERR: Cannot read that. Use: IK,X=8,Y=0,Z=5[,G=45]. Nothing was moved.");
      return;
    }
    if (!inverseKinematics(x, y, z, targets, out)) return;
    out.printf("IK: Target (%.1f, %.1f, %.1f) -> Base=%d° Shoulder=%d° Elbow=%d°\n",
               x, y, z, targets[0], targets[1], targets[2]);
    if (!moveTo(targets)) {
      out.println("ERR: Stopped on the way.");
      return;
    }
    // Verify with forward kinematics
    forwardKinematics(targets, x, y, z);
    out.printf("OK: Reached (%.1f, %.1f, %.1f)\n", shown(x), shown(y), shown(z));
  } else if (parseServoCommand(cmd, targets, out)) {
    if (!wayIsFree(targets)) {
      out.println("ERR: That would push the arm into the table or into its own base. Nothing was moved.");
      return;
    }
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
  loadPlaces();
  Serial.println("Ready! Send HELP to see the commands.");
}

void loop() {
  listen();
}
