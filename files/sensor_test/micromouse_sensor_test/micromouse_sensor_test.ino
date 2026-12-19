// =====================================================================
//  Micromouse - SENSOR + MOTOR TEST over Bluetooth (BLE)
//  Streams the six VL53L1X distances, both wheel speeds/encoders, battery and
//  buttons to the PC app sensor_test.py (Bluetooth (BLE), name Micromouse, Connect).
//  Motors and fan can be test-driven from the window or the Serial Monitor.
//
//  Board: ESP32-S3-WROOM-1 (ESP32S3 Dev Module), Arduino-ESP32 core 4.x (3.x also works)
//  Library: "VL53L1X" by Pololu (Library Manager). BLE and the encoder counter (PCNT)
//  are built into the core - no other libraries.
//  The ESP32-S3 has Bluetooth LE only (no classic Bluetooth / BluetoothSerial).
//
//  ALL settings (calibration, thresholds, wheel size, encoders, motor directions...)
//  are in settings.h - the tab next to this one. Everything is in mm.
//
//  Pins (from PRB2_electronics_Diagram.sch):
//    I2C SDA 13, SCL 14 -> TCA9548A mux at 0x70
//    mux ch 0 front, 1 left, 2 right, 3 left45, 4 right45, 5 rear
//    Motors (DRV8833): left AIN1 4 / AIN2 5, right BIN1 6 / BIN2 7, fan AIN1 15
//    Encoders: left A 16 / B 17, right A 18 / B 8
//    LEDs: green 9 (R1 100), yellow 10 (R2 220), red 11 (R3 220)
//    Battery divider R4 100k / R5 47k -> GPIO 2
//    Buttons S1..S8 -> 1, 42, 41, 40, 12, 47, 21, 39 (to GND, pull-ups on)
//
//  Data, one JSON line per send (also over USB Serial at 115200):
//    {"t":1234,"raw":[f,l,r,l45,r45,rear],"mm":[...],"wall":"110110","st":[...],
//     "encL":1234,"encR":1230,"spdL":250.3,"spdR":248.9,"duty":[30,30,0],
//     "vbat":7.81,"btn":"00000000","mode":"S","budget":20,"rate":50}
//    raw = straight from the sensor (mm), mm = calibrated, wall = 1 if closer than WALL_THRESHOLD_MM
//    st  = range status (0 = valid, 3 = valid but very close, 6 = valid no wrap check,
//          2 = nothing seen / too far, others = bad, 255 = sensor missing)
//    encL/encR = encoder counts, spdL/spdR = wheel speed mm/s (+ = forward), duty = % left, right, fan
//  Every 2 s also {"cfg":{...}} with everything from settings.h (shown in the window).
//
//  Commands (window command box, buttons, or the Serial Monitor):
//    motor <L%> <R%>   drive the wheels, -100..100 (+ = forward). Stops after MOTOR_TEST_MAX_MS
//    fan <%>           run the fan 0..100 (also stops after MOTOR_TEST_MAX_MS)
//    turn <deg> [%]    spin in place by encoder counts: + = right (clockwise), - = left, e.g. turn 90, turn -90 25
//                      reports the counts and the angle the encoders think it turned (uses TRACK_MM)
//    stop              motors + fan off (S2 on the mouse does the same)
//    zero              encoder counts back to 0
//    cal <mm>          wall <mm> from the sensors -> prints a calibrated offset line
//    rate <ms> / mode S|M|L / budget <ms>   change sensor timing until the next reset
//    info              print the current setup
//
//  LEDs: green = PC connected over BLE, yellow = blinks each send,
//        red solid = a sensor is missing, red flashing = battery below 7.0 V
// =====================================================================
#include <Wire.h>
#include <VL53L1X.h>
#include "settings.h"

// Core 4.x replaced the old BLEDevice library with BLE.h; BLEStream is its built-in
// Nordic UART Service (same service the PC app talks to). Core 3.x uses the old API.
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 4
  #define BLE_V4 1
  #include <BLE.h>
#else
  #define BLE_V4 0
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLE2902.h>
#endif

// Encoders: the ESP32's PCNT hardware counter (driver/pulse_cnt.h, built into the core).
// The PC simulator has no PCNT, so there it uses its ESP32Encoder stand-in instead.
#if defined(MM_SIM)
  #include <ESP32Encoder.h>
#else
  #include "driver/pulse_cnt.h"
  #include "driver/gpio.h"
#endif

const uint8_t SDA_PIN = 13, SCL_PIN = 14, MUX_ADDR = 0x70;
const uint8_t MUX_CH[6] = {0, 1, 2, 3, 4, 5};
const char* NAMES[6] = {"front", "left", "right", "left45", "right45", "rear"};
const uint8_t BUTTONS[8] = {1, 42, 41, 40, 12, 47, 21, 39};
const uint8_t LED_GREEN = 9, LED_YELLOW = 10, LED_RED = 11;
const uint8_t PIN_VBAT = 2;
const float VBAT_SCALE = 147.0f / 47.0f;    // R4 100k + R5 47k
const uint8_t MOT_L_IN1 = 4, MOT_L_IN2 = 5, MOT_R_IN1 = 6, MOT_R_IN2 = 7, FAN_PIN = 15;
const uint8_t ENC_L_A = 16, ENC_L_B = 17, ENC_R_A = 18, ENC_R_B = 8;
const int PWM_BITS = 10, PWM_MAX = (1 << PWM_BITS) - 1;
const float MM_PER_COUNT = 3.14159265f * WHEEL_DIA_MM / (ENCODER_PPR * 4.0f * GEAR_RATIO);

VL53L1X tof[6];
bool tofOk[6];
uint16_t raw[6];
uint8_t status[6];
int mm[6];                                                     // calibrated
uint32_t calSum[6]; uint16_t calCount[6]; int calKnown = 0;    // 'cal' command (mm)

uint32_t sendEveryMs = SEND_EVERY_MS;      // start from settings.h; 'rate' / 'mode' / 'budget'
char distMode = DIST_MODE;                 // commands can still change them until the next reset
uint32_t budgetMs = TIMING_BUDGET_MS;

int dutyL = 0, dutyR = 0, dutyFan = 0;     // %, + = forward
uint32_t motorStartMs = 0;
// spin-in-place test (turn command)
int turnState = 0;                          // 0 = off, 1 = turning, 2 = stopped, waiting for the wheels to settle
long turnStartL = 0, turnStartR = 0, turnTarget = 0;
int turnDeg = 0, turnDuty = 0;
uint32_t turnStopMs = 0;
long encZeroL = 0, encZeroR = 0;
float speedL = 0, speedR = 0;              // mm/s

volatile bool bleConnected = false;
String bleCmd;                     // command from the PC, handled in loop()
volatile bool bleCmdReady = false;

// ---------------------------------------------------------------- distance sensors
void muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}

void configureSensor(int i) {
  muxSelect(MUX_CH[i]);
  tof[i].stopContinuous();
  tof[i].setDistanceMode(distMode == 'L' ? VL53L1X::Long : distMode == 'M' ? VL53L1X::Medium : VL53L1X::Short);
  tof[i].setMeasurementTimingBudget(budgetMs * 1000);
  tof[i].startContinuous(budgetMs + 5);          // period must be >= budget
}

void initSensors() {
  for (int i = 0; i < 6; i++) {
    muxSelect(MUX_CH[i]);
    tof[i].setBus(&Wire);
    tof[i].setTimeout(100);
    tofOk[i] = tof[i].init();
    raw[i] = 0;
    status[i] = 255;
    if (!tofOk[i]) { Serial.printf("{\"msg\":\"%s sensor (mux ch %d) NOT FOUND\"}\n", NAMES[i], MUX_CH[i]); continue; }
    configureSensor(i);
  }
}

void pollSensors() {
  for (int i = 0; i < 6; i++) {
    if (!tofOk[i]) continue;
    muxSelect(MUX_CH[i]);
    if (!tof[i].dataReady()) continue;
    raw[i] = tof[i].read(false);
    status[i] = (uint8_t)tof[i].ranging_data.range_status;
    mm[i] = (int)lroundf(raw[i] * SENSOR_SCALE[i]) + SENSOR_OFFSET_MM[i];
    if (calKnown && calCount[i] < 30 && (status[i] == 0 || status[i] == 3 || status[i] == 6)) { calSum[i] += raw[i]; calCount[i]++; }
  }
}

// ---------------------------------------------------------------- motors (DRV8833)
void driveOne(uint8_t in1, uint8_t in2, int pct) {
  uint32_t d = (uint32_t)(abs(constrain(pct, -100, 100)) * PWM_MAX / 100);
  if (pct >= 0) { ledcWrite(in1, d); ledcWrite(in2, 0); }   // PWM one input, other low
  else          { ledcWrite(in1, 0); ledcWrite(in2, d); }
}

void setMotors(int l, int r) {
  dutyL = constrain(l, -100, 100); dutyR = constrain(r, -100, 100);
  driveOne(MOT_L_IN1, MOT_L_IN2, LEFT_MOTOR_REVERSED ? -dutyL : dutyL);
  driveOne(MOT_R_IN1, MOT_R_IN2, RIGHT_MOTOR_REVERSED ? -dutyR : dutyR);
}

void setFan(int pct) {
  dutyFan = constrain(pct, 0, 100);
  ledcWrite(FAN_PIN, (uint32_t)(dutyFan * PWM_MAX / 100));
}

void initMotors() {
  const uint8_t pins[5] = {MOT_L_IN1, MOT_L_IN2, MOT_R_IN1, MOT_R_IN2, FAN_PIN};
  for (uint8_t p : pins) ledcAttach(p, PWM_FREQ_HZ, PWM_BITS);
  setMotors(0, 0); setFan(0);
}

// ---------------------------------------------------------------- encoders
#if defined(MM_SIM)
ESP32Encoder encLeftHw, encRightHw;
void initEncoders() {
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encLeftHw.attachFullQuad(ENC_L_A, ENC_L_B);
  encRightHw.attachFullQuad(ENC_R_A, ENC_R_B);
  encLeftHw.clearCount(); encRightHw.clearCount();
}
long rawCountL() { return (long)encLeftHw.getCount(); }
long rawCountR() { return (long)encRightHw.getCount(); }
#else
pcnt_unit_handle_t pcntL = nullptr, pcntR = nullptr;

// x4 quadrature on one PCNT unit: both channels count every edge, direction from the other pin
bool initQuad(int a, int b, pcnt_unit_handle_t* unit) {
  pcnt_unit_config_t uc = {};
  uc.low_limit = -30000; uc.high_limit = 30000;
  uc.flags.accum_count = 1;                                   // keep counting past +-30000
  if (pcnt_new_unit(&uc, unit) != ESP_OK) return false;
  pcnt_glitch_filter_config_t fc = {};
  fc.max_glitch_ns = 1000;
  pcnt_unit_set_glitch_filter(*unit, &fc);
  pcnt_chan_config_t ca = {}; ca.edge_gpio_num = a; ca.level_gpio_num = b;
  pcnt_chan_config_t cb = {}; cb.edge_gpio_num = b; cb.level_gpio_num = a;
  pcnt_channel_handle_t cha = nullptr, chb = nullptr;
  pcnt_new_channel(*unit, &ca, &cha);
  pcnt_new_channel(*unit, &cb, &chb);
  pcnt_channel_set_edge_action(cha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(cha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_add_watch_point(*unit, uc.low_limit);
  pcnt_unit_add_watch_point(*unit, uc.high_limit);
  gpio_pullup_en((gpio_num_t)a); gpio_pullup_en((gpio_num_t)b);
  pcnt_unit_enable(*unit);
  pcnt_unit_clear_count(*unit);
  pcnt_unit_start(*unit);
  return true;
}

void initEncoders() {
  if (!initQuad(ENC_L_A, ENC_L_B, &pcntL)) Serial.println("{\"msg\":\"left encoder: PCNT setup failed\"}");
  if (!initQuad(ENC_R_A, ENC_R_B, &pcntR)) Serial.println("{\"msg\":\"right encoder: PCNT setup failed\"}");
}
long rawCountL() { int c = 0; if (pcntL) pcnt_unit_get_count(pcntL, &c); return c; }
long rawCountR() { int c = 0; if (pcntR) pcnt_unit_get_count(pcntR, &c); return c; }
#endif

long encLeft()  { long c = rawCountL(); return (LEFT_ENCODER_REVERSED ? -c : c) - encZeroL; }
long encRight() { long c = rawCountR(); return (RIGHT_ENCODER_REVERSED ? -c : c) - encZeroR; }

// ---------------------------------------------------------------- BLE
#if BLE_V4
BLEStream bleSerial;               // Nordic UART Service, splits long lines into packets itself

void initBle() {
  BLE.begin(DEVICE_NAME);
  BLE.setMTU(247);                 // ask for big packets so a data line fits in one or two
  BTStatus st = bleSerial.begin(DEVICE_NAME);
  if (!st) Serial.printf("{\"msg\":\"BLE start failed: %s\"}\n", st.toString());
}

void pollBle() {
  bool was = bleConnected;
  bleConnected = bleSerial.isConnected();
  if (was && !bleConnected) { setMotors(0, 0); setFan(0); }       // PC gone: stop any motor test
  static String line;
  while (bleSerial.available()) {
    char c = (char)bleSerial.read();
    if (c == '\n' || c == '\r') { if (line.length()) { bleCmd = line; bleCmdReady = true; } line = ""; }
    else if (line.length() < 60) line += c;
  }
}

// send a line to the PC over BLE and over USB Serial
void sendLine(const char* buf, int n) {
  Serial.write((const uint8_t*)buf, n);
  if (bleConnected) bleSerial.write((const uint8_t*)buf, n);
}
#else
#define NUS_SERVICE "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // PC -> ESP32 commands
#define NUS_TX      "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // ESP32 -> PC data (notify)
BLEServer* server = nullptr;
BLECharacteristic* txChar = nullptr;
volatile bool bleDropped = false;

class ConnCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override { bleConnected = true; }
  void onDisconnect(BLEServer*) override { bleConnected = false; bleDropped = true; BLEDevice::startAdvertising(); }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    bleCmd = String(c->getValue().c_str());
    bleCmdReady = true;
  }
};

void initBle() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setMTU(247);
  server = BLEDevice::createServer();
  server->setCallbacks(new ConnCallbacks());
  BLEService* svc = server->createService(NUS_SERVICE);
  txChar = svc->createCharacteristic(NUS_TX, BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  BLECharacteristic* rx = svc->createCharacteristic(NUS_RX, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(NUS_SERVICE);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void pollBle() {
  if (bleDropped) { bleDropped = false; setMotors(0, 0); setFan(0); }   // PC gone: stop any motor test
}

// send a line to the PC over BLE (split into packets) and over USB Serial
void sendLine(const char* buf, int n) {
  Serial.write((const uint8_t*)buf, n);
  if (!bleConnected) return;
  int chunk = server->getPeerMTU(server->getConnId()) - 3;
  if (chunk < 20) chunk = 20;
  for (int i = 0; i < n; i += chunk) {
    int len = min(chunk, n - i);
    txChar->setValue((uint8_t*)buf + i, len);
    txChar->notify();
  }
}
#endif

// everything from settings.h, for the window's settings box (every 2 s, so a late PC gets it)
void sendConfig() {
  char buf[1024];
  int n = snprintf(buf, sizeof buf, "{\"cfg\":{\"thr\":[%d,%d,%d,%d,%d,%d],\"mount\":[",
                   WALL_THRESHOLD_MM[0], WALL_THRESHOLD_MM[1], WALL_THRESHOLD_MM[2],
                   WALL_THRESHOLD_MM[3], WALL_THRESHOLD_MM[4], WALL_THRESHOLD_MM[5]);
  for (int i = 0; i < 6; i++)
    n += snprintf(buf + n, sizeof buf - n, "[%.1f,%.1f,%.0f]%s", SENSOR_MOUNT_MM[i][0], SENSOR_MOUNT_MM[i][1], SENSOR_MOUNT_MM[i][2], i < 5 ? "," : "");
  n += snprintf(buf + n, sizeof buf - n,
    "],\"info\":{\"DEVICE_NAME\":\"%s\",\"SENSOR_OFFSET_MM\":\"%d %d %d %d %d %d\",\"SENSOR_SCALE\":\"%.2f %.2f %.2f %.2f %.2f %.2f\","
    "\"WALL_THRESHOLD_MM\":\"%d %d %d %d %d %d\",\"DIST_MODE\":\"%c\",\"TIMING_BUDGET_MS\":%lu,\"SEND_EVERY_MS\":%lu,"
    "\"WHEEL_DIA_MM\":%.1f,\"GEAR_RATIO\":%.0f,\"ENCODER_PPR\":%.0f,\"mm per count\":%.5f,\"TRACK_MM\":%.1f,"
    "\"MOTOR_REVERSED L/R\":\"%s / %s\",\"ENCODER_REVERSED L/R\":\"%s / %s\",\"MOTOR_TEST_MAX_MS\":%lu}}}\n",
    DEVICE_NAME, SENSOR_OFFSET_MM[0], SENSOR_OFFSET_MM[1], SENSOR_OFFSET_MM[2], SENSOR_OFFSET_MM[3], SENSOR_OFFSET_MM[4], SENSOR_OFFSET_MM[5],
    SENSOR_SCALE[0], SENSOR_SCALE[1], SENSOR_SCALE[2], SENSOR_SCALE[3], SENSOR_SCALE[4], SENSOR_SCALE[5],
    WALL_THRESHOLD_MM[0], WALL_THRESHOLD_MM[1], WALL_THRESHOLD_MM[2], WALL_THRESHOLD_MM[3], WALL_THRESHOLD_MM[4], WALL_THRESHOLD_MM[5],
    distMode, (unsigned long)budgetMs, (unsigned long)sendEveryMs,
    WHEEL_DIA_MM, GEAR_RATIO, ENCODER_PPR, MM_PER_COUNT, TRACK_MM,
    LEFT_MOTOR_REVERSED ? "yes" : "no", RIGHT_MOTOR_REVERSED ? "yes" : "no",
    LEFT_ENCODER_REVERSED ? "yes" : "no", RIGHT_ENCODER_REVERSED ? "yes" : "no", (unsigned long)MOTOR_TEST_MAX_MS);
  sendLine(buf, n);
}

void sendMsg(const char* text) {
  char buf[200];
  int n = snprintf(buf, sizeof buf, "{\"msg\":\"%s\"}\n", text);
  sendLine(buf, n);
}

// ---------------------------------------------------------------- commands
void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char msg[160];
  if (cmd.startsWith("motor")) {
    int l = 0, r = 0;
    sscanf(cmd.c_str() + 5, "%d %d", &l, &r);
    setMotors(l, r); motorStartMs = millis();
    snprintf(msg, sizeof msg, "motors L %d%% R %d%% (stops in %lu ms)", dutyL, dutyR, (unsigned long)MOTOR_TEST_MAX_MS);
  } else if (cmd.startsWith("fan")) {
    setFan(cmd.substring(3).toInt()); motorStartMs = millis();
    snprintf(msg, sizeof msg, "fan %d%%", dutyFan);
  } else if (cmd.startsWith("turn")) {
    int deg = 90, duty = 30;
    sscanf(cmd.c_str() + 4, "%d %d", &deg, &duty);
    deg = constrain(deg, -720, 720); duty = constrain(abs(duty), 10, 100);
    if (deg == 0) { sendMsg("turn: give an angle, e.g. turn 90 or turn -90"); return; }
    // each wheel travels pi * TRACK * deg / 360 mm, in opposite directions
    turnTarget = lround(3.14159265f * TRACK_MM * abs(deg) / 360.0f / MM_PER_COUNT);
    turnStartL = encLeft(); turnStartR = encRight();
    turnDeg = deg; turnDuty = duty; turnState = 1;
    int sgn = deg > 0 ? 1 : -1;
    setMotors(sgn * duty, -sgn * duty); motorStartMs = millis();
    snprintf(msg, sizeof msg, "turning %d deg %s at %d%%: target %ld counts per wheel", abs(deg), deg > 0 ? "right" : "left", duty, turnTarget);
  } else if (cmd.startsWith("stop")) {
    turnState = 0;
    setMotors(0, 0); setFan(0);
    snprintf(msg, sizeof msg, "motors and fan stopped");
  } else if (cmd.startsWith("zero")) {
    encZeroL += encLeft(); encZeroR += encRight();
    snprintf(msg, sizeof msg, "encoder counts zeroed");
  } else if (cmd.startsWith("rate")) {
    int v = cmd.substring(4).toInt();
    sendEveryMs = constrain(v, 20, 1000);
    snprintf(msg, sizeof msg, "send rate %lu ms", (unsigned long)sendEveryMs);
  } else if (cmd.startsWith("mode")) {
    String m = cmd.substring(4); m.trim(); m.toUpperCase();
    distMode = m.length() ? m[0] : 'S';
    if (distMode != 'M' && distMode != 'L') distMode = 'S';
    if (distMode != 'S' && budgetMs < 33) budgetMs = 33;
    for (int i = 0; i < 6; i++) if (tofOk[i]) configureSensor(i);
    snprintf(msg, sizeof msg, "distance mode %c, budget %lu ms", distMode, (unsigned long)budgetMs);
  } else if (cmd.startsWith("budget")) {
    int v = cmd.substring(6).toInt();
    budgetMs = constrain(v, distMode == 'S' ? 20 : 33, 500);
    for (int i = 0; i < 6; i++) if (tofOk[i]) configureSensor(i);
    snprintf(msg, sizeof msg, "timing budget %lu ms", (unsigned long)budgetMs);
  } else if (cmd.startsWith("cal")) {
    calKnown = cmd.substring(3).toInt();
    if (calKnown <= 0) calKnown = 100;
    for (int i = 0; i < 6; i++) { calSum[i] = 0; calCount[i] = 0; }
    snprintf(msg, sizeof msg, "calibrating: hold a wall %d mm from the sensors...", calKnown);
  } else if (cmd.startsWith("info")) {
    int found = 0; for (int i = 0; i < 6; i++) found += tofOk[i];
    snprintf(msg, sizeof msg, "%d of 6 sensors, mode %c, budget %lu ms, rate %lu ms, %.4f mm/count, BLE %s",
             found, distMode, (unsigned long)budgetMs, (unsigned long)sendEveryMs, MM_PER_COUNT, bleConnected ? "connected" : "waiting");
  } else {
    snprintf(msg, sizeof msg, "unknown command: %s", cmd.c_str());
  }
  sendMsg(msg);
}

void finishCal() {
  char line[160];
  int n = snprintf(line, sizeof line, "const int   SENSOR_OFFSET_MM[6] = {");
  for (int i = 0; i < 6; i++) {
    int off = calCount[i] ? (int)lroundf(calKnown - (float)calSum[i] / calCount[i] * SENSOR_SCALE[i]) : SENSOR_OFFSET_MM[i];
    n += snprintf(line + n, sizeof line - n, " %d%s", off, i < 5 ? "," : " };");
  }
  sendMsg("calibration done - paste this over the offset line in settings_sensors.h:");
  sendMsg(line);
  calKnown = 0;
}

// ---------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  for (uint8_t b : BUTTONS) pinMode(b, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT); pinMode(LED_YELLOW, OUTPUT); pinMode(LED_RED, OUTPUT);
  initMotors();
  initEncoders();
  if (distMode != 'S' && budgetMs < 33) budgetMs = 33;     // Medium/Long need 33 ms or more
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  initSensors();
  initBle();
  int found = 0; for (int i = 0; i < 6; i++) found += tofOk[i];
  char msg[100];
  snprintf(msg, sizeof msg, "Micromouse sensor + motor test ready: %d of 6 sensors, BLE name %s", found, DEVICE_NAME);
  sendMsg(msg);
}

void loop() {
  pollSensors();
  pollBle();
  if (calKnown) {
    bool done = true;
    for (int i = 0; i < 6; i++) if (tofOk[i] && calCount[i] < 30) done = false;
    if (done) finishCal();
  }

  // commands from BLE or the USB Serial Monitor
  if (bleCmdReady) { bleCmdReady = false; handleCommand(bleCmd); }
  static String serialLine;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { handleCommand(serialLine); serialLine = ""; }
    else if (serialLine.length() < 60) serialLine += c;
  }

  // safety: motor / fan tests stop by themselves; S2 stops them too
  if ((dutyL || dutyR || dutyFan) && (millis() - motorStartMs > MOTOR_TEST_MAX_MS || digitalRead(BUTTONS[1]) == LOW)) {
    setMotors(0, 0); setFan(0); turnState = 0;
    sendMsg("motor test stopped");
  }

  // turn test: spin until both wheels have gone turnTarget counts, slow down near the end, then report
  if (turnState == 1) {
    long dl = labs(encLeft() - turnStartL), dr = labs(encRight() - turnStartR);
    long done = (dl + dr) / 2;
    int sgn = turnDeg > 0 ? 1 : -1;
    static long prevDone = 0; static uint32_t prevMs = 0; static float cps = 0;   // wheel speed, counts per second
    uint32_t nowMs = millis();
    if (done < prevDone || nowMs - prevMs > 500) { prevDone = done; prevMs = nowMs; cps = 0; }
    else if (nowMs - prevMs >= 10) { cps = 0.6f * cps + 0.4f * (done - prevDone) * 1000.0f / (nowMs - prevMs); prevDone = done; prevMs = nowMs; }
    if (done + cps * TURN_COAST_S >= turnTarget) {
      setMotors(0, 0); turnState = 2; turnStopMs = millis();
    } else if (done > turnTarget * 3 / 4) {
      int slow = max(12, turnDuty / 2);
      if (abs(dutyL) != slow) setMotors(sgn * slow, -sgn * slow);
    }
  } else if (turnState == 2 && millis() - turnStopMs > 400) {   // wheels have coasted to a stop
    turnState = 0;
    long dl = encLeft() - turnStartL, dr = encRight() - turnStartR;
    float avg = (labs(dl) + labs(dr)) / 2.0f;
    float angle = avg * MM_PER_COUNT * 360.0f / (3.14159265f * TRACK_MM);
    char m[170];
    snprintf(m, sizeof m, "turn %d deg done: L %+ld R %+ld counts (target %ld) = %.1f deg by the encoders, overshoot %.1f deg",
             turnDeg, dl, dr, turnTarget, angle, angle - abs(turnDeg));
    sendMsg(m);
  }

  static uint32_t lastSend = 0;
  static long lastL = 0, lastR = 0;
  uint32_t now = millis();
  if (now - lastSend >= sendEveryMs) {
    float dt = (now - lastSend) / 1000.0f;
    lastSend = now;
    long cl = encLeft(), cr = encRight();
    if (dt > 0 && dt < 1.0f) { speedL = (cl - lastL) * MM_PER_COUNT / dt; speedR = (cr - lastR) * MM_PER_COUNT / dt; }
    lastL = cl; lastR = cr;

    float vbat = analogReadMilliVolts(PIN_VBAT) / 1000.0f * VBAT_SCALE;
    char wall[7];
    for (int i = 0; i < 6; i++) {
      bool ok = tofOk[i] && (status[i] == 0 || status[i] == 3 || status[i] == 6);
      wall[i] = ok && mm[i] < WALL_THRESHOLD_MM[i] ? '1' : '0';
    }
    wall[6] = 0;
    char btn[9];
    for (int i = 0; i < 8; i++) btn[i] = digitalRead(BUTTONS[i]) == LOW ? '1' : '0';
    btn[8] = 0;
    char buf[400];
    int n = snprintf(buf, sizeof buf,
      "{\"t\":%lu,\"raw\":[%u,%u,%u,%u,%u,%u],\"mm\":[%d,%d,%d,%d,%d,%d],\"wall\":\"%s\",\"st\":[%u,%u,%u,%u,%u,%u],"
      "\"encL\":%ld,\"encR\":%ld,\"spdL\":%.1f,\"spdR\":%.1f,\"duty\":[%d,%d,%d],"
      "\"vbat\":%.2f,\"btn\":\"%s\",\"mode\":\"%c\",\"budget\":%lu,\"rate\":%lu}\n",
      (unsigned long)now, raw[0], raw[1], raw[2], raw[3], raw[4], raw[5], mm[0], mm[1], mm[2], mm[3], mm[4], mm[5], wall,
      status[0], status[1], status[2], status[3], status[4], status[5],
      cl, cr, speedL, speedR, dutyL, dutyR, dutyFan,
      vbat, btn, distMode, (unsigned long)budgetMs, (unsigned long)sendEveryMs);
    sendLine(buf, n);
    static uint32_t lastCfg = 0; static bool cfgSent = false;
    if (!cfgSent || now - lastCfg >= 2000) { lastCfg = now; cfgSent = true; sendConfig(); }

    // LEDs
    bool missing = false; for (int i = 0; i < 6; i++) missing |= !tofOk[i];
    digitalWrite(LED_GREEN, bleConnected ? HIGH : LOW);
    digitalWrite(LED_YELLOW, !digitalRead(LED_YELLOW));
    bool lowBatt = vbat > 3.0f && vbat < WARN_BATTERY_V;          // > 3 V: ignore when running from USB only
    digitalWrite(LED_RED, missing ? HIGH : lowBatt ? ((millis() / 250) & 1) : LOW);
  }
}
