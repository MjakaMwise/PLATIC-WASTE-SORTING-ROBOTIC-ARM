// The part that both programs share: reading commands from the USB cable and
// from Bluetooth, and the Bluetooth PIN.
//
// The Arduino IDE only finds files that are next to the program, so there is a
// copy in each of the two folders. Keep the copies the same.
// Include it below the settings, because it uses them.
#pragma once

#include <BluetoothSerial.h>
#include <Preferences.h>
#include <atomic>

BluetoothSerial SerialBT;
Preferences memory;            // keeps its contents when the power is off

// --- Bluetooth -------------------------------------------------------------
// Every command needs the PIN first. The PIN is set over the USB cable.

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
  } else if (link.isBluetooth && !unlocked) {
    unlock(cmd, link.out);
  } else if (cmd.startsWith("PIN,")) {
    link.out.println("OK: Not locked.");
  } else if (cmd.startsWith("SETPIN")) {
    if (link.isBluetooth) link.out.println("ERR: The PIN can only be changed over the USB cable.");
    else setPin(cmd[6] == ',' ? cmd.substring(7) : String(""), link.out);
  } else {
    handleLine(cmd, link.out);
  }
}

void listen() {
  String line;
  deviceChanged();
  if (readLine(usb, line)) takeLine(line, usb);
  // Ask again: the line may be from a device that connected just now
  if (readLine(bluetooth, line) && !deviceChanged()) takeLine(line, bluetooth);
}
