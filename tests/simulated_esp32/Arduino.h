// A small stand-in for the Arduino parts that the two programs use, so that
// they can run on a normal computer. Only the tests use this folder.
#pragma once

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <algorithm>
#include <deque>
#include <string>

#define PI 3.1415926535897932384626433832795
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))
using std::max;
using std::min;

typedef uint8_t byte;
inline bool isDigit(int c) { return c >= '0' && c <= '9'; }

unsigned long millis();
void delay(unsigned long ms);

class String {
 public:
  String(const char* text = "") : t(text) {}
  String(const std::string& text) : t(text) {}
  unsigned int length() const { return t.size(); }
  const char* c_str() const { return t.c_str(); }
  char operator[](unsigned int i) const { return i < t.size() ? t[i] : 0; }
  String& operator+=(char c) { t += c; return *this; }
  bool operator==(const String& other) const { return t == other.t; }
  bool operator!=(const String& other) const { return t != other.t; }
  int indexOf(char c, unsigned int from = 0) const { return from > t.size() ? -1 : (int)t.find(c, from); }
  bool startsWith(const String& start) const { return t.compare(0, start.t.size(), start.t) == 0; }
  String substring(unsigned int from) const { return substring(from, t.size()); }
  String substring(unsigned int from, unsigned int to) const {
    if (from > to) std::swap(from, to);
    if (from >= t.size()) return String();
    return t.substr(from, to - from);
  }
  long toInt() const { return atol(t.c_str()); }
  float toFloat() const { return atof(t.c_str()); }
  void toUpperCase() { for (char& c : t) c = toupper(c); }
  void trim() {
    const char* spaces = " \t\r\n\v\f";
    t.erase(0, t.find_first_not_of(spaces));
    t.erase(t.find_last_not_of(spaces) + 1);
  }
 private:
  std::string t;
};

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t* text, size_t length) {
    for (size_t i = 0; i < length; ++i) write(text[i]);
    return length;
  }
  size_t print(const char* text) { return write((const uint8_t*)text, strlen(text)); }
  size_t print(const String& text) { return print(text.c_str()); }
  size_t println(const char* text = "") { size_t n = print(text); return n + print("\r\n"); }
  size_t println(const String& text) { return println(text.c_str()); }
  size_t printf(const char* format, ...) {
    char text[512];
    va_list values;
    va_start(values, format);
    vsnprintf(text, sizeof text, format, values);
    va_end(values);
    return print(text);
  }
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
};

// The USB cable
class HardwareSerial : public Stream {
 public:
  std::deque<char> typed;
  void begin(unsigned long) {}
  int available() override { return typed.size(); }
  int read() override {
    if (typed.empty()) return -1;
    char c = typed.front();
    typed.pop_front();
    return (uint8_t)c;
  }
  size_t write(uint8_t c) override;
  using Print::write;
};
extern HardwareSerial Serial;
