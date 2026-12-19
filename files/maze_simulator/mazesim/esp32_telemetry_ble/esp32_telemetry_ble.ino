// micromouse -> PC telemetry over Bluetooth Low Energy, for maze_sim.py
// (ESP32-S3 has BLE only - no classic Bluetooth / BluetoothSerial.)
//
// Uses the Nordic UART Service (NUS). In maze_sim.py pick "Bluetooth (BLE)",
// name "Micromouse", Connect. The PC needs Bluetooth on and: pip install bleak
// No pairing needed - the simulator finds the mouse by name.
//
// Same JSON line as the WiFi sketch, sent every 50 ms:
// {"xmm":630.0,"ymm":990.0,"h":90.0,"ml":312.0,"mr":309.5,"fan":75,
//  "front":120,"left45":85,"right45":90,"left":42,"right":44,"rear":1500}
// See esp32_telemetry.ino for what each field means.

// Arduino-ESP32 core 4.x: built-in BLEStream (Nordic UART). Core 3.x: the old BLEDevice API.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 4
  #define BLE_V4 1
  #include <BLE.h>
#else
  #define BLE_V4 0
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLE2902.h>
#endif

const char* DEVICE_NAME = "Micromouse";
const uint32_t SEND_EVERY_MS = 50;

#if BLE_V4
BLEStream bleSerial;
#else
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // PC -> ESP32 (unused here)
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP32 -> PC (notify)
BLEServer* server = nullptr;
BLECharacteristic* txChar = nullptr;
volatile bool connected = false;
#endif

// ---- hook these up to your real code -----------------------------------
float posXmm = 90, posYmm = 90;   // mm from the maze's bottom-left corner
float headingDeg = 0;          // 0 = north
float speedLeftMms = 0, speedRightMms = 0, fanPct = 0;
uint16_t distFront, distLeft45, distRight45, distLeft, distRight, distRear;  // mm
// --------------------------------------------------------------------------

#if BLE_V4
void setup() {
  Serial.begin(115200);
  BLE.begin(DEVICE_NAME);
  BLE.setMTU(247);
  BTStatus st = bleSerial.begin(DEVICE_NAME);
  Serial.printf("BLE advertising as \"%s\" (%s)\n", DEVICE_NAME, st.toString());
}

void sendLine(const char* buf, int n) {
  if (bleSerial.isConnected()) bleSerial.write((const uint8_t*)buf, n);   // BLEStream splits into packets
}
#else
class ConnCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override { connected = true; }
  void onDisconnect(BLEServer* s) override {
    connected = false;
    BLEDevice::startAdvertising();          // let the PC reconnect
  }
};

void setup() {
  Serial.begin(115200);
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(247);                   // ask for big packets so a line fits in 1-2 notifications
  server = BLEDevice::createServer();
  server->setCallbacks(new ConnCallbacks());
  BLEService* svc = server->createService(NUS_SERVICE);
  txChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE);
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("BLE advertising as \"%s\"\n", DEVICE_NAME);
}

void sendLine(const char* buf, int n) {
  if (!connected) return;
  // split into pieces that fit the negotiated packet size; the PC re-joins them at the '\n'
  int chunk = server->getPeerMTU(server->getConnId()) - 3;
  if (chunk < 20) chunk = 20;
  for (int i = 0; i < n; i += chunk) {
    int len = min(chunk, n - i);
    txChar->setValue((uint8_t*)buf + i, len);
    txChar->notify();
  }
}
#endif

void sendTelemetry() {
  char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"xmm\":%.1f,\"ymm\":%.1f,\"h\":%.1f,\"ml\":%.1f,\"mr\":%.1f,\"fan\":%.0f,"
    "\"front\":%u,\"left45\":%u,\"right45\":%u,\"left\":%u,\"right\":%u,\"rear\":%u}\n",
    posXmm, posYmm, headingDeg, speedLeftMms, speedRightMms, fanPct,
    distFront, distLeft45, distRight45, distLeft, distRight, distRear);
  sendLine(buf, n);
}

void loop() {
  // ... your maze solving / motor / sensor code updates the variables above ...

  static uint32_t last = 0;
  if (millis() - last >= SEND_EVERY_MS) { last = millis(); sendTelemetry(); }
}
