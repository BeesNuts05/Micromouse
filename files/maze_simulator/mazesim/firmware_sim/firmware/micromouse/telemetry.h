// Telemetry: where the mouse thinks it is, which cell it's in, and the walls it has found.
//   WiFi      -> PC Maze Simulator (input "WiFi UDP", port 4210). The mouse makes its own WiFi
//                network "Micromouse" (password "micromouse").
//   Bluetooth -> phone Maze Tracker (Nordic UART, same service as the sensor test).
//                The phone can also send its maze setup:  setup <w> <h> <startX> <startY> <startDir 0-3> <x,y;x,y;...goal>
// Pick with TELEMETRY_LINK in settings_comms.h. The PC simulator always uses its own link.
//
// Two kinds of line (JSON, one per line):
//   pose: {"xmm","ymm","h","ml","mr","fan","front".."rear","vbat"}            every 50 ms (Bluetooth: 100 ms)
//   map:  {"map":1,"w","h","mm","cx","cy","hd","st","sx","sy","goal","walls","dist"}           every new cell + every 0.5 s
//         walls: 2 hex digits per cell, row by row from y = 0: high nibble = sides it has looked at,
//         low nibble = walls (bit 0 N, 1 E, 2 S, 3 W). dist: flood distance per cell (ff = unknown).
#pragma once
#include "settings_comms.h"   // TELEMETRY_LINK, BLE_NAME (also in settings.h; included here too for older settings.h files)
#include "motion.h"
#ifndef TELEMETRY_LINK
#define TELEMETRY_LINK 2
#endif
#ifndef BLE_NAME
#define BLE_NAME "Micromouse"
#endif

#ifdef MM_SIM
  #define TELE_WIFI 1
  #define TELE_BLE  0
#else
  #define TELE_WIFI ((TELEMETRY_LINK) & 1)
  #define TELE_BLE  (((TELEMETRY_LINK) & 2) ? 1 : 0)
#endif

#if TELE_WIFI
#include <WiFi.h>
#include <WiFiUdp.h>
#define TELEMETRY_PORT 4210
static WiFiUDP udp;
static const IPAddress TELE_TARGET(192, 168, 4, 255);   // broadcast on the mouse's network
#endif

#if TELE_BLE
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 4
    #define TELE_BLE_V4 1
    #include <BLE.h>
    static BLEStream bleTele;                // Nordic UART Service, splits long lines itself
  #else
    #define TELE_BLE_V4 0
    #include <BLEDevice.h>
    #include <BLEServer.h>
    #include <BLE2902.h>
    static BLEServer* bleServer = nullptr;
    static BLECharacteristic* bleTx = nullptr;
    static volatile bool bleUp = false;
    class TeleConn : public BLEServerCallbacks {
      void onConnect(BLEServer*) override { bleUp = true; }
      void onDisconnect(BLEServer*) override { bleUp = false; BLEDevice::startAdvertising(); }
    };
    static char bleRxBuf[200]; static volatile bool bleRxReady = false;
    class TeleRx : public BLECharacteristicCallbacks {
      void onWrite(BLECharacteristic* c) override {
        String v = String(c->getValue().c_str()); v.trim();
        if (v.length() && !bleRxReady) { strncpy(bleRxBuf, v.c_str(), sizeof bleRxBuf - 1); bleRxBuf[sizeof bleRxBuf - 1] = 0; bleRxReady = true; }
      }
    };
  #endif
#endif

static uint32_t lastTeleMs = 0, lastMapMs = 0;
static bool teleOn = false;

static void telemetryInit() {
#if TELE_WIFI
  WiFi.mode(WIFI_AP);
  WiFi.softAP("Micromouse", "micromouse");
  udp.begin(TELEMETRY_PORT);
#endif
#if TELE_BLE
  #if TELE_BLE_V4
  BLE.begin(BLE_NAME);
  BLE.setMTU(247);
  bleTele.begin(BLE_NAME);
  #else
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(247);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new TeleConn());
  BLEService* svc = bleServer->createService("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  bleTx = svc->createCharacteristic("6E400003-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_NOTIFY);
  bleTx->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic("6E400002-B5A3-F393-E0A9-E50E24DCCA9E", BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new TeleRx());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E");
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  #endif
  Serial.printf("Bluetooth telemetry on: open the phone Maze Tracker and connect to \"%s\"\n", BLE_NAME);
#endif
  teleOn = TELE_WIFI || TELE_BLE;
}

static bool bleConnectedNow() {
#if TELE_BLE
  #if TELE_BLE_V4
  return bleTele.isConnected();
  #else
  return bleUp;
  #endif
#else
  return false;
#endif
}

static void teleSend(const char* b, int n) {
#if TELE_WIFI
  udp.beginPacket(TELE_TARGET, TELEMETRY_PORT); udp.write((const uint8_t*)b, n); udp.endPacket();
#endif
#if TELE_BLE
  if (!bleConnectedNow()) return;
  #if TELE_BLE_V4
  bleTele.write((const uint8_t*)b, n);
  #else
  int chunk = bleServer->getPeerMTU(bleServer->getConnId()) - 3;
  if (chunk < 20) chunk = 20;
  for (int i = 0; i < n; i += chunk) { bleTx->setValue((uint8_t*)b + i, min(chunk, n - i)); bleTx->notify(); delay(2); }
  #endif
#endif
}

// A line the phone sent (e.g. its maze setup). Returns true and copies it into out.
static bool teleTakeLine(char* out, int len) {
#if TELE_BLE
  #if TELE_BLE_V4
  static char buf[200]; static int n = 0;
  while (bleTele.available()) {
    char c = (char)bleTele.read();
    if (c == '\n' || c == '\r') { if (n) { buf[n] = 0; strncpy(out, buf, len - 1); out[len - 1] = 0; n = 0; return true; } }
    else if (n < (int)sizeof buf - 1) buf[n++] = c;
  }
  #else
  if (bleRxReady) { strncpy(out, bleRxBuf, len - 1); out[len - 1] = 0; bleRxReady = false; return true; }
  #endif
#endif
  (void)out; (void)len;
  return false;
}

static void teleMsg(const char* text) {          // a message line for the phone / PC log
  if (!teleOn) return;
  char b[200]; int n = snprintf(b, sizeof b, "{\"msg\":\"%s\"}\n", text);
  teleSend(b, n);
}

static const char* teleState() {
  switch (ledMode) { case LED_SEARCH: return "search"; case LED_SPEED: return "speed"; case LED_GOAL: return "goal";
                     case LED_FAIL: return "stopped"; default: return "idle"; }
}

static void sendMap() {          // the mouse's map: walls it knows + flood distances + where it is
  if (!teleOn) return;
  lastMapMs = millis();
  static char b[MAZE_MAX * MAZE_MAX * 4 + 400];
  int n = snprintf(b, sizeof b, "{\"map\":1,\"w\":%d,\"h\":%d,\"mm\":%.0f,\"cx\":%d,\"cy\":%d,\"hd\":%d,\"st\":\"%s\",\"sx\":%d,\"sy\":%d,\"goal\":\"",
                   mazeW, mazeH, CELL_MM, cellX, cellY, heading, teleState(), startX, startY);
  for (int i = 0; i < goalCount; i++) n += snprintf(b + n, sizeof b - n, "%s%d,%d", i ? ";" : "", goalX[i], goalY[i]);
  n += snprintf(b + n, sizeof b - n, "\",\"walls\":\"");
  for (int y = 0; y < mazeH; y++) for (int x = 0; x < mazeW; x++)
    n += snprintf(b + n, sizeof b - n, "%02x", (seenBits[x][y] << 4) | wallBits[x][y]);
  n += snprintf(b + n, sizeof b - n, "\",\"dist\":\"");
  for (int y = 0; y < mazeH; y++) for (int x = 0; x < mazeW; x++)
    n += snprintf(b + n, sizeof b - n, "%02x", floodDist[x][y] > 254 ? 255 : floodDist[x][y]);
  n += snprintf(b + n, sizeof b - n, "\"}\n");
  teleSend(b, n);
}

static void telemetryTick() {
  if (!teleOn) return;
  uint32_t ms = millis();
  if (ms - lastTeleMs < (TELE_BLE ? 100u : 50u)) return;
  lastTeleMs = ms;
  char b[320];
  float h = fmodf(poseTh * RAD_TO_DEG, 360.0f); if (h < 0) h += 360.0f;
  int n = snprintf(b, sizeof b,
           "{\"xmm\":%.1f,\"ymm\":%.1f,\"h\":%.1f,\"ml\":%.1f,\"mr\":%.1f,\"fan\":%.0f,"
           "\"front\":%u,\"left\":%u,\"right\":%u,\"left45\":%u,\"right45\":%u,\"rear\":%u,\"vbat\":%.2f}\n",
           poseX, poseY, h, measL, measR, fanNow * 100,   // ml/mr = wheel speed mm/s
           dist[S_FRONT], dist[S_LEFT], dist[S_RIGHT], dist[S_LEFT45], dist[S_RIGHT45], dist[S_REAR], lastVolts);
  teleSend(b, n);
  if (ms - lastMapMs >= 500) sendMap();
}
