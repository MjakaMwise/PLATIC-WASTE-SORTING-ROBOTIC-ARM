// Runs one of the two programs on a normal computer, with four simulated servos.
//
//   simulated_esp32 FLASHFILE          reads instructions, one per line:
//       usb TEXT          type TEXT and Enter in the Serial Monitor
//       bt TEXT           send TEXT and Enter over Bluetooth
//                         (with a \ at the end of TEXT: without Enter)
//       connect           a Bluetooth device connects
//       disconnect        a Bluetooth device goes away
//       wait MS           let time pass
//       after MS ...      do one of the above that much later, while the arm is busy
//     Answers are printed as "usb: ..." and "bt: ...", every move of a servo
//     as "~ MS BASE SHOULDER ELBOW GRIPPER", and the same with "@" at the end
//     of every instruction. MS is the time since the start.
//
//   simulated_esp32 FLASHFILE SPEED    the program itself: what comes in is the
//     USB cable, what goes out are its answers. Time runs SPEED times faster.
//     The moves of the servos go to the error output.

#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

#include SKETCH

HardwareSerial Serial;
std::map<std::string, std::string> flashMemory;

static std::string flashFile;
static unsigned long now = 0;
static int speed = 0;                 // 0 = working through instructions
static std::vector<std::pair<unsigned long, std::string>> later;
static int servoAngle[NUM_SERVOS] = {-1, -1, -1, -1};

static void obey(const std::string& instruction);

static void readCable() {
  char text[256];
  ssize_t n = read(0, text, sizeof text);
  for (ssize_t i = 0; i < n; ++i) Serial.typed.push_back(text[i]);
  if (n == 0 || (n < 0 && errno != EAGAIN)) exit(0);   // the cable is unplugged
}

static void letTimePass(unsigned long ms) {
  for (; ms > 0; --ms) {
    ++now;
    if (speed) {
      if (now % speed == 0) usleep(1000);
      if (now % 10 == 0) readCable();
    }
    for (size_t i = 0; i < later.size();) {
      if (later[i].first > now) { ++i; continue; }
      std::string instruction = later[i].second;
      later.erase(later.begin() + i);
      obey(instruction);
    }
  }
}

unsigned long millis() { letTimePass(1); return now; }
void delay(unsigned long ms) { letTimePass(ms); }

static void showMove(const char* mark) {
  std::ostream& out = speed ? std::cerr : std::cout;
  out << mark << " " << now;
  for (int angle : servoAngle) out << " " << angle;
  out << std::endl;
}

void servoMoved(int pin, int angle) {
  for (int i = 0; i < NUM_SERVOS; ++i) {
    if (SERVO_PINS[i] != pin || servoAngle[i] == angle) continue;
    servoAngle[i] = angle;
    showMove("~");
  }
}

static void showAnswer(const char* from, uint8_t c) {
  static std::map<std::string, std::string> line;
  if (c == '\n') { std::cout << from << line[from] << std::endl; line[from].clear(); }
  else if (c != '\r') line[from] += (char)c;
}

size_t HardwareSerial::write(uint8_t c) {
  if (speed) std::cout << (char)c << std::flush;
  else showAnswer("usb: ", c);
  return 1;
}

size_t BluetoothSerial::write(uint8_t c) {
  if (!hasClient()) {
    // The real library waits up to a second here for every piece of text
    std::cout << "The program wrote to Bluetooth while nobody was connected." << std::endl;
    exit(4);
  }
  if (!speed) showAnswer("bt: ", c);
  return 1;
}

void saveFlashMemory() {
  std::ofstream file(flashFile);
  for (const auto& [key, value] : flashMemory) {
    file << key;
    for (unsigned char c : value) file << " " << (int)c;
    file << "\n";
  }
}

static void loadFlashMemory() {
  std::ifstream file(flashFile);
  for (std::string line; std::getline(file, line);) {
    std::istringstream words(line);
    std::string key;
    words >> key;
    std::string& value = flashMemory[key];
    for (int c; words >> c;) value += (char)c;
  }
}

static void obey(const std::string& instruction) {
  size_t space = instruction.find(' ');
  std::string what = instruction.substr(0, space);
  std::string text = space == std::string::npos ? "" : instruction.substr(space + 1);
  if (what == "usb" || what == "bt") {
    if (!text.empty() && text.back() == '\\') text.pop_back(); else text += '\n';
    std::deque<char>& queue = what == "usb" ? Serial.typed : SerialBT.received;
    queue.insert(queue.end(), text.begin(), text.end());
  }
  else if (what == "connect") SerialBT.connectDevice();
  else if (what == "disconnect") { if (SerialBT.devices) --SerialBT.devices; }
  else if (what == "wait") for (unsigned long end = now + atol(text.c_str()); now < end;) { loop(); letTimePass(1); }
  else if (what == "after") {
    size_t next = text.find(' ');
    later.push_back({now + atol(text.c_str()), text.substr(next + 1)});
  } else { std::cout << "Unknown instruction: " << instruction << std::endl; exit(2); }
}

int main(int count, char** words) {
  if (count < 2) { std::cerr << "Which file is the flash memory?" << std::endl; return 2; }
  flashFile = words[1];
  loadFlashMemory();

  if (count > 2) {
    speed = atoi(words[2]);
    fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    setup();
    for (;;) { loop(); letTimePass(1); }
  }

  setup();
  showMove("@");
  for (std::string instruction; std::getline(std::cin, instruction);) {
    obey(instruction);
    do loop(); while (Serial.available() || SerialBT.available());
    showMove("@");
  }
}
