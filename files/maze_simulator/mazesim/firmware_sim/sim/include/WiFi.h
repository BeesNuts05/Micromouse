// Fake WiFi: nothing is transmitted over the air. UDP packets the sketch sends are
// forwarded to the simulator window, which draws them as the mouse's own belief (ghost outline).
#pragma once
#include "Arduino.h"
class IPAddress {
 public:
  uint8_t b[4] = {0, 0, 0, 0};
  IPAddress() {}
  IPAddress(uint8_t a, uint8_t c, uint8_t d, uint8_t e) { b[0] = a; b[1] = c; b[2] = d; b[3] = e; }
  IPAddress(uint32_t v) { memcpy(b, &v, 4); }
  uint8_t operator[](int i) const { return b[i]; }
  uint8_t& operator[](int i) { return b[i]; }
  String toString() const { char s[20]; snprintf(s, sizeof s, "%u.%u.%u.%u", b[0], b[1], b[2], b[3]); return String(s); }
  operator uint32_t() const { uint32_t v; memcpy(&v, b, 4); return v; }
};
typedef enum { WL_IDLE_STATUS = 0, WL_NO_SSID_AVAIL = 1, WL_CONNECTED = 3, WL_CONNECT_FAILED = 4, WL_DISCONNECTED = 6 } wl_status_t;
typedef enum { WIFI_OFF = 0, WIFI_STA = 1, WIFI_AP = 2, WIFI_AP_STA = 3 } wifi_mode_t;
class WiFiClass {
 public:
  bool mode(wifi_mode_t m) { mode_ = m; return true; }
  bool softAP(const char* ssid, const char* pass = nullptr, int ch = 1, int hidden = 0, int max = 4) { (void)ssid; (void)pass; (void)ch; (void)hidden; (void)max; ap_ = true; return true; }
  IPAddress softAPIP() { return IPAddress(192, 168, 4, 1); }
  wl_status_t begin(const char* ssid, const char* pass = nullptr) { (void)ssid; (void)pass; sta_ = true; return WL_CONNECTED; }
  wl_status_t status() { return (sta_ || ap_) ? WL_CONNECTED : WL_DISCONNECTED; }
  IPAddress localIP() { return IPAddress(192, 168, 4, 1); }
  IPAddress subnetMask() { return IPAddress(255, 255, 255, 0); }
  bool setSleep(bool) { return true; }
  void disconnect(bool = false) { sta_ = false; }
 private:
  wifi_mode_t mode_ = WIFI_OFF; bool ap_ = false, sta_ = false;
};
extern WiFiClass WiFi;
