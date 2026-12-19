// Simulator stand-in for the ESP32 Arduino BLE library (BLEDevice / BLEServer / BLE2902).
// Lets BLE sketches compile and run on the PC. Nothing is sent over the air: no PC ever
// "connects", so a sketch should also print its data to Serial (the simulator shows Serial).
#pragma once
#include <Arduino.h>
#include <string>
#include <vector>

class BLECharacteristic;
class BLEServer;

class BLECharacteristicCallbacks {
 public:
  virtual ~BLECharacteristicCallbacks() {}
  virtual void onWrite(BLECharacteristic*) {}
  virtual void onRead(BLECharacteristic*) {}
};

class BLEServerCallbacks {
 public:
  virtual ~BLEServerCallbacks() {}
  virtual void onConnect(BLEServer*) {}
  virtual void onDisconnect(BLEServer*) {}
};

class BLEDescriptor { public: virtual ~BLEDescriptor() {} };
class BLE2902 : public BLEDescriptor {};

class BLECharacteristic {
 public:
  static const uint32_t PROPERTY_READ = 1 << 0, PROPERTY_WRITE = 1 << 1, PROPERTY_NOTIFY = 1 << 2,
                        PROPERTY_INDICATE = 1 << 3, PROPERTY_WRITE_NR = 1 << 5;
  void addDescriptor(BLEDescriptor*) {}
  void setCallbacks(BLECharacteristicCallbacks* c) { cb_ = c; }
  void setValue(uint8_t* d, size_t n) { val_.s.assign((const char*)d, n); }
  void setValue(const char* s) { val_ = String(s); }
  void setValue(const String& s) { val_ = s; }
  String getValue() { return val_; }
  void notify() {}
  void indicate() {}
 private:
  BLECharacteristicCallbacks* cb_ = nullptr;
  String val_;
};

class BLEService {
 public:
  BLECharacteristic* createCharacteristic(const char*, uint32_t) { chars_.push_back(new BLECharacteristic()); return chars_.back(); }
  void start() {}
 private:
  std::vector<BLECharacteristic*> chars_;
};

class BLEServer {
 public:
  void setCallbacks(BLEServerCallbacks* c) { cb_ = c; }
  BLEService* createService(const char*) { return new BLEService(); }
  uint16_t getConnId() { return 0; }
  uint16_t getPeerMTU(uint16_t) { return 23; }
  uint32_t getConnectedCount() { return 0; }
  void startAdvertising() {}
 private:
  BLEServerCallbacks* cb_ = nullptr;
};

class BLEAdvertising {
 public:
  void addServiceUUID(const char*) {}
  void setScanResponse(bool) {}
  void setMinPreferred(uint16_t) {}
  void start() {}
  void stop() {}
};

class BLEDevice {
 public:
  static void init(const char* name) { printf("[sim] BLE \"%s\" advertising (simulated - no PC can connect; data shows in Serial)\n", name); fflush(stdout); }
  static void init(const String& name) { init(name.c_str()); }
  static BLEServer* createServer() { static BLEServer s; return &s; }
  static BLEAdvertising* getAdvertising() { static BLEAdvertising a; return &a; }
  static void startAdvertising() {}
  static void setMTU(uint16_t) {}
  static void deinit(bool = false) {}
};
