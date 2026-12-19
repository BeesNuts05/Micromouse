// micromouse -> PC telemetry over WiFi (UDP), for maze_sim.py
//
// Default: the ESP32 makes its own WiFi network ("Micromouse"). Join it from the
// laptop, open maze_sim.py, pick "WiFi UDP", port 4210, Connect.
// This avoids campus WiFi blocking device-to-device traffic.
//
// Sends one JSON line every 50 ms:
// {"xmm":630.0,"ymm":990.0,"h":90.0,"ml":312.0,"mr":309.5,"fan":75,
//  "front":120,"left45":85,"right45":90,"left":42,"right":44,"rear":1500}
//   xmm, ymm : position in mm from the maze's outer bottom-left corner
//              (start cell centre = 90, 90 with 180 mm cells).
//   h     : heading in degrees, 0 = north (up the maze), 90 = east (clockwise).
//   ml/mr : left / right wheel speed in mm/s. fan = fan speed in %.
//   sensors: VL53L1X distances in mm.

#include <WiFi.h>
#include <WiFiUdp.h>

#define USE_OWN_NETWORK 1          // 1 = ESP32 is the access point, 0 = join your router
const char* AP_SSID = "Micromouse";
const char* AP_PASS = "micromouse";   // 8+ characters
const char* STA_SSID = "your-router";
const char* STA_PASS = "your-password";
const uint16_t PORT = 4210;
const uint32_t SEND_EVERY_MS = 50;

WiFiUDP udp;
IPAddress target;

// ---- hook these up to your real code -----------------------------------
float posXmm = 90, posYmm = 90;   // mm from the maze's bottom-left corner
float headingDeg = 0;          // 0 = north
float speedLeftMms = 0, speedRightMms = 0, fanPct = 0;
uint16_t distFront, distLeft45, distRight45, distLeft, distRight, distRear;  // mm
// --------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
#if USE_OWN_NETWORK
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  target = IPAddress(192, 168, 4, 255);             // broadcast to everyone on the mouse's network
  Serial.printf("AP up: join \"%s\" (pass %s)\n", AP_SSID, AP_PASS);
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(STA_SSID, STA_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(250); Serial.print("."); }
  IPAddress ip = WiFi.localIP(), mask = WiFi.subnetMask();
  target = IPAddress(ip[0] | ~mask[0], ip[1] | ~mask[1], ip[2] | ~mask[2], ip[3] | ~mask[3]);
  Serial.printf("\nWiFi IP %s, broadcasting to %s\n", ip.toString().c_str(), target.toString().c_str());
#endif
  udp.begin(PORT);
}

void sendTelemetry() {
  char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"xmm\":%.1f,\"ymm\":%.1f,\"h\":%.1f,\"ml\":%.1f,\"mr\":%.1f,\"fan\":%.0f,"
    "\"front\":%u,\"left45\":%u,\"right45\":%u,\"left\":%u,\"right\":%u,\"rear\":%u}\n",
    posXmm, posYmm, headingDeg, speedLeftMms, speedRightMms, fanPct,
    distFront, distLeft45, distRight45, distLeft, distRight, distRear);
  udp.beginPacket(target, PORT);
  udp.write((const uint8_t*)buf, n);
  udp.endPacket();
  // Serial.print(buf);   // uncomment to also use "USB Serial" mode in the simulator
}

void loop() {
  // ... your maze solving / motor / sensor code updates the variables above ...

  static uint32_t last = 0;
  if (millis() - last >= SEND_EVERY_MS) { last = millis(); sendTelemetry(); }
}
