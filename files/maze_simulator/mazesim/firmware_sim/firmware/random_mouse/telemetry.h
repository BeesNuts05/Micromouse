// WiFi telemetry for maze_sim.py (input "WiFi UDP", port 4210).
// The mouse makes its own WiFi network "Micromouse" (password "micromouse").
// In the simulator these packets show up as the mouse's own belief: a dashed outline
// and its map of the maze (walls it has found + flood-fill numbers).
#pragma once
#include <WiFi.h>
#include <WiFiUdp.h>
#include "motion.h"

#define TELEMETRY_PORT 4210
static WiFiUDP udp;
static const IPAddress TELE_TARGET(192, 168, 4, 255);   // broadcast on the mouse's network
static uint32_t lastTeleMs = 0, lastMapMs = 0;
static bool teleOn = false;

static void telemetryInit() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("Micromouse", "micromouse");
  udp.begin(TELEMETRY_PORT);
  teleOn = true;
}

static void sendMap() {          // the mouse's map: walls it knows + flood distances
  if (!teleOn) return;
  lastMapMs = millis();
  static char b[MAZE_MAX * MAZE_MAX * 4 + 200];
  int n = snprintf(b, sizeof b, "{\"map\":1,\"w\":%d,\"h\":%d,\"cx\":%d,\"cy\":%d,\"walls\":\"", mazeW, mazeH, cellX, cellY);
  for (int y = 0; y < mazeH; y++) for (int x = 0; x < mazeW; x++)
    n += snprintf(b + n, sizeof b - n, "%02x", (seenBits[x][y] << 4) | wallBits[x][y]);
  n += snprintf(b + n, sizeof b - n, "\",\"dist\":\"");
  for (int y = 0; y < mazeH; y++) for (int x = 0; x < mazeW; x++)
    n += snprintf(b + n, sizeof b - n, "%02x", floodDist[x][y] > 254 ? 255 : floodDist[x][y]);
  snprintf(b + n, sizeof b - n, "\"}\n");
  udp.beginPacket(TELE_TARGET, TELEMETRY_PORT); udp.print(b); udp.endPacket();
}

static void telemetryTick() {
  if (!teleOn) return;
  uint32_t ms = millis();
  if (ms - lastTeleMs < 50) return;
  lastTeleMs = ms;
  char b[320];
  float h = fmodf(poseTh * RAD_TO_DEG, 360.0f); if (h < 0) h += 360.0f;
  snprintf(b, sizeof b,
           "{\"xmm\":%.1f,\"ymm\":%.1f,\"h\":%.1f,\"ml\":%.1f,\"mr\":%.1f,\"fan\":%.0f,"
           "\"front\":%u,\"left\":%u,\"right\":%u,\"left45\":%u,\"right45\":%u,\"rear\":%u,\"vbat\":%.2f}\n",
           poseX, poseY, h, measL, measR, fanNow * 100,   // ml/mr = wheel speed mm/s
           dist[S_FRONT], dist[S_LEFT], dist[S_RIGHT], dist[S_LEFT45], dist[S_RIGHT45], dist[S_REAR], lastVolts);
  udp.beginPacket(TELE_TARGET, TELEMETRY_PORT); udp.print(b); udp.endPacket();
  if (ms - lastMapMs >= 500) sendMap();
}
