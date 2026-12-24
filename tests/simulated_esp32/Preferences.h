// Stand-in for the flash memory that keeps its contents without power.
// It is a small text file with one line per key.
#pragma once

#include <Arduino.h>
#include <map>

extern std::map<std::string, std::string> flashMemory;
void saveFlashMemory();

class Preferences {
 public:
  bool begin(const char* name) { prefix = std::string(name) + "."; return true; }
  bool isKey(const char* key) { return flashMemory.count(prefix + key); }
  size_t putString(const char* key, const String& value) { return putBytes(key, value.c_str(), value.length()); }
  String getString(const char* key) { return flashMemory[prefix + key]; }
  size_t putBytes(const char* key, const void* value, size_t length) {
    flashMemory[prefix + key] = std::string((const char*)value, length);
    saveFlashMemory();
    return length;
  }
  size_t getBytes(const char* key, void* value, size_t length) {
    const std::string& found = flashMemory[prefix + key];
    if (found.size() > length) return 0;
    std::copy(found.begin(), found.end(), (char*)value);
    return found.size();
  }
 private:
  std::string prefix;
};
