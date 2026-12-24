// The part that both programs share: moving the servos, reading commands from
// the USB cable and from Bluetooth, and the Bluetooth PIN.
//
// The Arduino IDE only finds files that are next to the program, so there is a
// copy in each of the two folders. Keep the copies the same.
// Include it below the settings, because it uses them.
#pragma once

#include <BluetoothSerial.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <atomic>

BluetoothSerial SerialBT;
Preferences memory;            // keeps its contents when the power is off

// --- Servos ----------------------------------------------------------------

const char* const SERVO_NAMES[NUM_SERVOS] = {"Base", "Shoulder", "Elbow", "Gripper"};
constexpr int HOME_ANGLES[NUM_SERVOS] = {90, 90, 90, 90};

constexpr bool limitsAreGood(int i = 0) {
  return i == NUM_SERVOS ||
         (0 <= SERVO_MIN[i] && SERVO_MIN[i] <= HOME_ANGLES[i] &&
          HOME_ANGLES[i] <= SERVO_MAX[i] && SERVO_MAX[i] <= 180 && limitsAreGood(i + 1));
}
static_assert(limitsAreGood(),
              "Use 0 to 90 in SERVO_MIN and 90 to 180 in SERVO_MAX. Every servo starts at 90.");

struct ServoSlot {
  Servo servo;
  int   pin     = -1;
  int   angle   = 90;
  int   channel = -1; // returned by attach()
};

ServoSlot s[NUM_SERVOS];
bool servosReady = true;       // false if one of them could not be started
bool stopAsked   = false;      // STOP came in while the arm was busy

void listen();                 // reads new commands, see below

void writeAngle(int i, int angle) {
  s[i].angle = angle;
  s[i].servo.write(SERVO_REVERSED[i] ? 180 - angle : angle);
}

void startServos() {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    s[i].pin = SERVO_PINS[i];
    s[i].servo.setPeriodHertz(50); // 50 Hz for SG90
    s[i].channel = s[i].servo.attach(s[i].pin, SERVO_MIN_US, SERVO_MAX_US);
    if (!s[i].servo.attached()) {
      Serial.printf("ERR: The servo on pin %d did not start. Choose another pin in SERVO_PINS.\n", s[i].pin);
      servosReady = false;
    }
    writeAngle(i, HOME_ANGLES[i]);
    delay(150);
  }
}

// Waits, but keeps listening, so that STOP works at any time.
// Returns false if STOP came.
bool waitAndListen(unsigned long ms) {
  unsigned long start = millis();
  do {
    listen();
    delay(1);
  } while (!stopAsked && millis() - start < ms);
  return !stopAsked;
}

// Brings all angles one degree closer to the targets. Returns false if they were there.
bool stepTowards(int angles[NUM_SERVOS], const int targets[NUM_SERVOS]) {
  bool anyMoving = false;
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (angles[i] == targets[i]) continue;
    angles[i] += (targets[i] > angles[i]) ? 1 : -1;
    anyMoving = true;
  }
  return anyMoving;
}

void currentAngles(int angles[NUM_SERVOS]) {
  for (int i = 0; i < NUM_SERVOS; ++i) angles[i] = s[i].angle;
}

// Synchronized glide: moves all servos together. Returns false if STOP came.
bool glideMany(const int targets[NUM_SERVOS]) {
  int angles[NUM_SERVOS];
  currentAngles(angles);
  while (stepTowards(angles, targets)) {
    for (int i = 0; i < NUM_SERVOS; ++i) if (s[i].angle != angles[i]) writeAngle(i, angles[i]);
    if (!waitAndListen(STEP_DELAY_MS)) return false;
  }
  return true;
}

// The first servo that would leave its limits, or -1 if all stay inside
int outsideLimits(const int targets[NUM_SERVOS]) {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (targets[i] < SERVO_MIN[i] || targets[i] > SERVO_MAX[i]) return i;
  }
  return -1;
}

// Says which servo would leave its limits. Returns false if none does.
bool refuseOutsideLimits(const int targets[NUM_SERVOS], Print& out) {
  int i = outsideLimits(targets);
  if (i < 0) return false;
  out.printf("ERR: The %s servo would have to go to %d°, but only %d° to %d° is allowed. Nothing was moved.\n",
             SERVO_NAMES[i], targets[i], SERVO_MIN[i], SERVO_MAX[i]);
  return true;
}

// Ends the answer to a movement: the angles now, and then OK or ERR
void report(bool finished, const char* done, Print& out) {
  for (int i = 0; i < NUM_SERVOS; ++i) out.printf("  Servo %d (%s): %d°\n", i, SERVO_NAMES[i], s[i].angle);
  out.println(finished ? done : "ERR: Stopped on the way.");
}

// --- Commands for single servos --------------------------------------------
// "<id>,<+/-steps>" or "<id>,=<angle>", several of them with ';' in between.
// <id> is a servo index (0..3) or its pin (e.g. 13). 0 to 3 always mean the index.

// Reads a whole number such as 45, +45 or -45, and says no to anything else
bool readWhole(const String& text, int& value) {
  unsigned int digits = (text[0] == '+' || text[0] == '-') ? 1 : 0;
  if (text.length() == digits || text.length() > digits + 3) return false;
  for (unsigned int i = digits; i < text.length(); ++i) if (!isDigit(text[i])) return false;
  value = text.toInt();
  return true;
}

int indexFromPin(int pin) {
  for (int i = 0; i < NUM_SERVOS; ++i) if (SERVO_PINS[i] == pin) return i;
  return -1;
}

// Accept either an index "0..3" or a pin number matching SERVO_PINS[]
// Returns servo index or -1 on error.
int parseTargetId(const String& id) {
  int v;
  if (!readWhole(id, v)) return -1;
  return (v >= 0 && v < NUM_SERVOS) ? v : indexFromPin(v);
}

bool parseOp(const String& op, int& idx, int& target) {
  int comma = op.indexOf(',');
  if (comma < 0) return false;

  String idStr = op.substring(0, comma); idStr.trim();
  String valStr = op.substring(comma + 1); valStr.trim();

  idx = parseTargetId(idStr);
  if (idx < 0) return false;

  // Without a sign it is not clear whether an angle or a step is meant
  bool absolute = valStr[0] == '=';
  if (!absolute && valStr[0] != '+' && valStr[0] != '-') return false;
  if (absolute) { valStr = valStr.substring(1); valStr.trim(); }

  int value;
  if (!readWhole(valStr, value)) return false;
  target = absolute ? value : s[idx].angle + value;
  return true;
}

// Works out the angles for a whole line. If any part of it is wrong, it says
// what, returns false, and nothing is moved.
bool parseServoCommand(const String& cmd, int targets[NUM_SERVOS], Print& out) {
  bool used[NUM_SERVOS] = {};
  currentAngles(targets);

  int start = 0;
  bool any = false;
  while (start < (int)cmd.length()) {
    int sep = cmd.indexOf(';', start);
    String op = (sep < 0) ? cmd.substring(start) : cmd.substring(start, sep);
    op.trim();
    if (op.length() > 0) {
      int idx, target;
      if (!parseOp(op, idx, target)) {
        out.printf("ERR: Cannot read '%s'. %s Nothing was moved.\n", op.c_str(),
                   isDigit(op[0]) ? "Use 0,=120 for an angle or 0,+45 for a step. The servo is 0 to 3, or its pin."
                                  : "Send HELP to see the commands.");
        return false;
      }
      if (used[idx]) {
        out.printf("ERR: Servo %d is in that line twice. Nothing was moved.\n", idx);
        return false;
      }
      targets[idx] = target;
      used[idx] = any = true;
    }
    if (sep < 0) break;
    start = sep + 1;
  }

  if (!any) out.println("ERR: There is no command in that line. Send HELP to see the commands.");
  return any && !refuseOutsideLimits(targets, out);
}

// --- Bluetooth -------------------------------------------------------------
// Everything but STOP needs the PIN first. The PIN is set over the USB cable.

String pin;                               // empty until it is set
bool unlocked = false;                    // the connected device gave the right PIN
std::atomic<uint32_t> connections{0};     // counts every device that connects

#if ESP_ARDUINO_VERSION_MAJOR >= 4
void countConnections() { SerialBT.onConnect([](const BTAddress&) { ++connections; }); }
size_t deviceCount() { return SerialBT.peerCount(); }
#else
void countConnections() {
  SerialBT.register_callback([](esp_spp_cb_event_t event, esp_spp_cb_param_t*) {
    if (event == ESP_SPP_SRV_OPEN_EVT) ++connections;
  });
}
size_t deviceCount() { return SerialBT.hasClient() ? 1 : 0; }
#endif

// Text for Bluetooth. Without a device to read it, sending would only hold up the arm.
struct BluetoothText : public Print {
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* text, size_t length) override {
    return SerialBT.hasClient() ? SerialBT.write(text, length) : 0;
  }
} bluetoothText;

void startBluetooth() {
  memory.begin("arm");
  if (memory.isKey("pin")) pin = memory.getString("pin");

  countConnections();
  if (!SerialBT.begin(BLUETOOTH_NAME)) {
    Serial.println("Bluetooth did not start. The USB cable still works.");
    return;
  }
  Serial.printf("Bluetooth started as '%s'\n", BLUETOOTH_NAME);
  if (pin.length() == 0) {
    Serial.println("Bluetooth is locked until you choose a PIN. Send SETPIN,<4 to 8 digits> over this cable.");
  }
}

void setPin(const String& digits, Print& out) {
  bool good = digits.length() >= 4 && digits.length() <= 8;
  for (unsigned int i = 0; i < digits.length(); ++i) if (!isDigit(digits[i])) good = false;
  if (!good) {
    out.println("ERR: Send SETPIN,<4 to 8 digits>. The PIN was not changed.");
  } else if (memory.putString("pin", digits) != digits.length()) {
    out.println("ERR: The board could not store the PIN.");
  } else {
    pin = digits;
    unlocked = false;
    out.println("OK: The PIN is stored. Over Bluetooth, first send PIN,<your digits>.");
  }
}

// What has to happen before commands from Bluetooth count
const char* whyLocked() {
  if (deviceCount() > 1) return "Two devices are connected. Disconnect one of them.";
  if (pin.length() == 0) return "There is no PIN yet. Send SETPIN,<4 to 8 digits> over the USB cable.";
  return "Locked. First send PIN,<your digits>.";
}

// A line from a device that has not given the PIN yet
void unlock(const String& cmd, Print& out) {
  static int wrongPins = 0;
  static unsigned long lastWrong = 0;
  String digits = cmd.substring(4);
  digits.trim();

  if (!cmd.startsWith("PIN,") || pin.length() == 0 || deviceCount() > 1) {
    out.printf("ERR: %s\n", whyLocked());
  } else if (wrongPins >= 5 && millis() - lastWrong < 60000) {
    out.println("ERR: Too many wrong PINs. Wait a minute, then try again.");
  } else if (digits != pin) {
    ++wrongPins;
    lastWrong = millis();
    out.println("ERR: Wrong PIN.");
  } else {
    wrongPins = 0;
    unlocked = true;
    out.println("OK: Unlocked. Send HELP to see the commands.");
  }
}

// --- Reading lines ---------------------------------------------------------

constexpr unsigned int MAX_LINE = 200;

struct Link {
  Stream& in;
  Print&  out;
  bool    isBluetooth;
  String  line = "";                      // what has come in so far
  unsigned long lastChar = 0;
  bool    reminded = false;
};

Link usb       = {Serial, Serial, false};
Link bluetooth = {SerialBT, bluetoothText, true};

bool busy = false;                        // a command is being carried out

void handleLine(const String& cmd, Print& out); // in the program itself

// Locks Bluetooth again when a device comes or goes, and forgets what came in
// before that. Returns true if there was a change.
bool deviceChanged() {
  static uint32_t knownConnections = 0;
  static size_t knownDevices = 0;
  if (connections == knownConnections && deviceCount() == knownDevices) return false;
  knownConnections = connections;
  knownDevices = deviceCount();

  unlocked = false;
  bluetooth.line = "";
  while (SerialBT.available()) SerialBT.read();
  bluetoothText.printf("This is '%s'. %s\n", BLUETOOTH_NAME, whyLocked());
  return true;
}

// Returns true when a whole line is there
bool readLine(Link& link, String& line) {
  while (link.in.available()) {
    char c = (char)link.in.read();
    link.lastChar = millis();
    link.reminded = false;
    if (c != '\n' && c != '\r') {
      if (link.line.length() <= MAX_LINE) link.line += c; // one too many shows that it is too long
    } else if (link.line.length() > 0) {
      line = link.line;
      link.line = "";
      return true;
    }
  }
  if (link.line.length() > 0 && !link.reminded && millis() - link.lastChar > 3000) {
    link.reminded = true;
    link.out.println("Press Enter to send the command. If that does not help, switch on 'New Line' in your serial monitor or app.");
  }
  return false;
}

void takeLine(const String& line, Link& link) {
  String cmd = line;
  cmd.trim();
  cmd.toUpperCase();

  if (line.length() > MAX_LINE) {
    link.out.printf("ERR: That line is longer than %u characters. Nothing was moved.\n", MAX_LINE);
  } else if (cmd.length() == 0) {
    return;
  } else if (cmd == "STOP") {             // from anybody, at any time
    stopAsked = true;
    link.out.println(busy ? "OK: Stopping." : "OK: The arm is standing still.");
  } else if (link.isBluetooth && !unlocked) {
    unlock(cmd, link.out);
  } else if (cmd.startsWith("PIN,")) {
    link.out.println("OK: Not locked.");
  } else if (cmd.startsWith("SETPIN")) {
    if (link.isBluetooth) link.out.println("ERR: The PIN can only be changed over the USB cable.");
    else setPin(cmd[6] == ',' ? cmd.substring(7) : String(""), link.out);
  } else if (busy) {
    link.out.println("ERR: The arm is still moving. Wait, or send STOP.");
  } else if (!servosReady) {
    link.out.println("ERR: A servo did not start. Restart the board with the USB cable connected to see which one.");
  } else {
    busy = true;
    stopAsked = false;
    handleLine(cmd, link.out);
    busy = false;
  }
}

void listen() {
  String line;
  deviceChanged();
  if (readLine(usb, line)) takeLine(line, usb);
  // Ask again: the line may be from a device that connected just now
  if (readLine(bluetooth, line) && !deviceChanged()) takeLine(line, bluetooth);
}
