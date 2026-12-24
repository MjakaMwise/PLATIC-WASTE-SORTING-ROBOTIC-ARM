// Stand-in for the Bluetooth library, as in version 4 or in version 3 of the
// ESP32 board package. As in the real one, what several devices send ends up
// in one queue. Version 4 lets two devices connect, version 3 only one.
#pragma once

#include <Arduino.h>
#include <functional>

#if ESP_ARDUINO_VERSION_MAJOR >= 4
struct BTAddress {};
#else
enum esp_spp_cb_event_t { ESP_SPP_CLOSE_EVT = 27, ESP_SPP_DATA_IND_EVT = 30, ESP_SPP_SRV_OPEN_EVT = 34 };
struct esp_spp_cb_param_t {};
typedef void (*esp_spp_cb_t)(esp_spp_cb_event_t event, esp_spp_cb_param_t* param);
#endif

class BluetoothSerial : public Stream {
 public:
  std::deque<char> received;
  size_t devices = 0;

  bool begin(const String&) { return true; }
  bool hasClient() const { return devices > 0; }
  int available() override { return received.size(); }
  int read() override {
    if (received.empty()) return -1;
    char c = received.front();
    received.pop_front();
    return (uint8_t)c;
  }
  size_t write(uint8_t c) override;
  using Print::write;

#if ESP_ARDUINO_VERSION_MAJOR >= 4
  size_t peerCount() const { return devices; }
  void onConnect(std::function<void(const BTAddress&)> listener) { connected = listener; }
  void connectDevice() { if (devices < 2) { ++devices; if (connected) connected(BTAddress()); } }
 private:
  std::function<void(const BTAddress&)> connected;
#else
  int register_callback(esp_spp_cb_t listener) { connected = listener; return 0; }
  // A second device is sent away again, but the program hears about it
  void connectDevice() { devices = 1; if (connected) { esp_spp_cb_param_t p; connected(ESP_SPP_SRV_OPEN_EVT, &p); } }
 private:
  esp_spp_cb_t connected = nullptr;
#endif
};
