#pragma once
#include "WiFi.h"
class WiFiUDP : public Print {
 public:
  uint8_t begin(uint16_t port) { (void)port; return 1; }
  void stop() {}
  int beginPacket(IPAddress ip, uint16_t port) { (void)ip; (void)port; buf_.clear(); return 1; }
  int beginPacket(const char* host, uint16_t port) { (void)host; (void)port; buf_.clear(); return 1; }
  size_t write(uint8_t c) override { buf_ += (char)c; return 1; }
  size_t write(const uint8_t* d, size_t n) override { buf_.append((const char*)d, n); return n; }
  using Print::write;
  int endPacket();
  int parsePacket() { return 0; }
  int available() { return 0; }
  int read() { return -1; }
  int read(unsigned char*, size_t) { return 0; }
 private:
  std::string buf_;
};
