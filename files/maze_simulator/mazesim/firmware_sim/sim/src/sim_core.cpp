// Micromouse firmware simulator core: fake ESP32-S3 + mouse physics + link to maze_sim.py
//
// Your sketch is compiled together with this file. The sketch's setup()/loop() run on a
// virtual clock: millis(), delay(), sensor reads etc. move simulated time forward and the
// physics (motors, wheels, encoders, collisions, sensors) is stepped every 1 ms of that time.
#include "Arduino.h"
#include "Wire.h"
#include "VL53L1X.h"
#include "ESP32Encoder.h"
#include "WiFi.h"
#include "WiFiUdp.h"
#include "sim_api.h"
#include "wiring.h"
#include "json_mini.h"

#include <chrono>
#include <vector>
#include <deque>
#include <random>
#include <fstream>
#include <sstream>
#include "net.h"

namespace sim {
// ------------------------------------------------------------------ state
static uint64_t now_us = 0, next_phys_us = 1000;
static double speed = 1.0;
static bool paused = false;
static std::chrono::steady_clock::time_point wall_base;
static uint64_t sim_base = 0;
static std::chrono::steady_clock::time_point last_tele_wall, last_ping_wall;
static std::mt19937 rng(12345);

struct Pin { int mode = -1; int out = 0; bool ledc = false; uint32_t ledc_max = 255; uint32_t duty = 0; bool analog = false; };
static Pin pins[64];
static bool button_down[8] = {false};
static double vbat = 7.8;

struct Maze {
  int w = 16, h = 16; double cell = 180.0;
  std::vector<char> hw, vw;   // hw[(j)*w + i] line y=j col i ; vw[j*(w+1) + i] line x=i row j
  int sx = 0, sy = 0, sdir = 0;
  std::vector<std::pair<int, int>> goal;
  bool H(int i, int j) const { return i >= 0 && i < w && j >= 0 && j <= h && hw[j * w + i]; }
  bool V(int i, int j) const { return i >= 0 && i <= w && j >= 0 && j < h && vw[j * (w + 1) + i]; }
} maze;

struct Robot {
  double x = 90, y = 90, th = 0;      // mm, mm, rad (compass: 0 = +y/north, clockwise +)
  double rpmL = 0, rpmR = 0;          // wheel rpm, + = forward
  double edgesL = 0, edgesR = 0;      // quadrature edges (x4) the encoders have seen, physical sign
  int crashes = 0; bool touching = false;
  double fan = 0;
} bot;

struct SensorState { bool started = false; uint64_t start_us = 0, period_us = 50000; int64_t last_idx = -1;
                     uint16_t range = 0; uint8_t status = 255; int mode = 2; bool booted = false; };
static SensorState sensors[6];
static uint8_t mux_mask = 0;
static std::deque<char> serial_rx;
static std::vector<std::pair<double, double>> body_pts;

static bool net_ok = false;

// ------------------------------------------------------------------ helpers
static double gauss(double s) { std::normal_distribution<double> d(0, s); return d(rng); }

static void send_line(const std::string& line) {
  if (!net_ok) return;
  net_send(line.c_str(), (int)line.size());
}

static double duty_of(int pin) {           // 0..1 average output of a pin
  if (pin < 0 || pin >= 64) return 0;
  const Pin& p = pins[pin];
  if (p.mode != OUTPUT && p.mode != OUTPUT_OPEN_DRAIN && !p.ledc && !p.analog) return 0;
  if (p.ledc || p.analog) return p.ledc_max ? (double)p.duty / p.ledc_max : 0;
  return p.out ? 1.0 : 0.0;
}

static bool post_exists(int i, int j) {
  return maze.H(i - 1, j) || maze.H(i, j) || maze.V(i, j - 1) || maze.V(i, j);
}

static bool in_wall(double px, double py) {
  const double c = maze.cell, t = 6.0;
  if (px < -t || py < -t || px > maze.w * c + t || py > maze.h * c + t) return true;
  int i = (int)std::lround(px / c), j = (int)std::lround(py / c);
  double dx = fabs(px - i * c), dy = fabs(py - j * c);
  if (dx <= t && dy <= t && post_exists(i, j)) return true;
  if (dx <= t && maze.V(i, (int)floor(py / c))) return true;
  if (dy <= t && maze.H((int)floor(px / c), j)) return true;
  return false;
}

static void to_world(double lx, double ly, double x, double y, double th, double& wx, double& wy) {
  double c = cos(th), s = sin(th);
  wx = x + lx * c + ly * s;
  wy = y - lx * s + ly * c;
}

static double raycast(int idx, double maxr = 4000) {
  const auto& m = wiring::SENSOR[idx];
  double sx, sy; to_world(m.x, m.y, bot.x, bot.y, bot.th, sx, sy);
  double a = bot.th + m.angle_deg * DEG_TO_RAD, dx = sin(a), dy = cos(a);
  if (in_wall(sx, sy)) return 0;
  for (double d = 0.5; d < maxr; d += 0.5)
    if (in_wall(sx + dx * d, sy + dy * d)) return d;
  return maxr;
}

static void build_body() {
  using namespace wiring;
  std::vector<std::pair<double, double>> poly;
  double hw = BOT_WIDTH / 2, front = AXLE_FROM_FRONT, back = front - BOT_LENGTH;
  poly.push_back({-hw, back}); poly.push_back({hw, back}); poly.push_back({hw, front - NOSE_ROUND});
  for (int k = 1; k < 18; k++) { double t = PI * k / 18; poly.push_back({hw * cos(t), front - NOSE_ROUND + NOSE_ROUND * sin(t)}); }
  poly.push_back({-hw, front - NOSE_ROUND});
  for (size_t k = 0; k < poly.size(); k++) {
    auto a = poly[k], b = poly[(k + 1) % poly.size()];
    double L = hypot(b.first - a.first, b.second - a.second); int n = std::max(1, (int)(L / 6));
    for (int q = 0; q < n; q++) body_pts.push_back({a.first + (b.first - a.first) * q / n, a.second + (b.second - a.second) * q / n});
  }
}

static bool body_hits(double x, double y, double th) {
  for (auto& p : body_pts) { double wx, wy; to_world(p.first, p.second, x, y, th, wx, wy); if (in_wall(wx, wy)) return true; }
  return false;
}

// ------------------------------------------------------------------ physics (1 ms)
static void motor_step(double in1, double in2, double gain, double& rpm, double dt) {
  double vm = std::min(6.0, vbat - 0.25); if (vm < 0) vm = 0;           // 6 V regulator drops out on a flat battery
  bool brake = in1 > 0.95 && in2 > 0.95;
  double drive = brake ? 0 : in1 - in2;
  double target = drive * wiring::NO_LOAD_RPM * wiring::LOADED_FRACTION * (vm / 6.0) * gain;
  double tau = brake ? 0.012 : (fabs(drive) < 0.02 ? 0.15 : 0.035);
  rpm += (target - rpm) * std::min(1.0, dt / tau);
}

static void physics_step() {
  const double dt = 0.001;
  using namespace wiring;
  double l1 = duty_of(MOTOR_L_IN1), l2 = duty_of(MOTOR_L_IN2);
  double r1 = duty_of(MOTOR_R_IN1), r2 = duty_of(MOTOR_R_IN2);
  if (RIGHT_MOTOR_MIRRORED) std::swap(r1, r2);
  motor_step(l1, l2, MOTOR_GAIN_L, bot.rpmL, dt);
  motor_step(r1, r2, MOTOR_GAIN_R, bot.rpmR, dt);
  bot.fan = std::max(0.0, duty_of(FAN_IN1) - duty_of(FAN_IN2));

  double circ = PI * WHEEL_DIA_MM;
  double dl = bot.rpmL / 60.0 * circ * dt, dr = bot.rpmR / 60.0 * circ * dt;
  double dth = (dl - dr) / TRACK_MM, ds = (dl + dr) / 2;
  double nth = bot.th + dth, mid = bot.th + dth / 2;
  double nx = bot.x + sin(mid) * ds, ny = bot.y + cos(mid) * ds;
  if (body_hits(nx, ny, nth)) {
    if (!bot.touching) { bot.crashes++; bot.touching = true;
      printf("[sim] BUMP! mouse hit a wall at t=%.2fs (x=%.0f y=%.0f mm)\n", now_us / 1e6, bot.x, bot.y); fflush(stdout); }
    bot.rpmL *= 0.2; bot.rpmR *= 0.2;   // stalled against the wall: wheels barely turn
    return;
  }
  bot.touching = false;
  bot.x = nx; bot.y = ny; bot.th = nth;
  double edges_per_mm = ENCODER_PPR * 4 * GEAR_RATIO / circ;
  bot.edgesL += dl * edges_per_mm;
  bot.edgesR += dr * edges_per_mm * (RIGHT_ENCODER_MIRRORED ? -1 : 1);
}

// ------------------------------------------------------------------ viewer link
static std::string fmt(const char* f, ...) { char b[1024]; va_list ap; va_start(ap, f); vsnprintf(b, sizeof b, f, ap); va_end(ap); return b; }

static void send_telemetry() {
  double d[6];
  for (int k = 0; k < 6; k++) d[k] = std::min(4000.0, raycast(k));
  using namespace wiring;
  std::string led = std::string(duty_of(LED_RED) > 0.05 ? "1" : "0") + (duty_of(LED_YELLOW) > 0.05 ? "1" : "0") + (duty_of(LED_GREEN) > 0.05 ? "1" : "0");
  double h = fmod(bot.th * RAD_TO_DEG, 360.0); if (h < 0) h += 360;
  send_line(fmt("{\"sim\":1,\"t\":%.3f,\"xmm\":%.1f,\"ymm\":%.1f,\"h\":%.1f,\"ml\":%.1f,\"mr\":%.1f,\"fan\":%.0f,"
                "\"front\":%.0f,\"left\":%.0f,\"right\":%.0f,\"left45\":%.0f,\"right45\":%.0f,\"rear\":%.0f,"
                "\"led\":\"%s\",\"crash\":%d,\"encl\":%lld,\"encr\":%lld,\"vbat\":%.2f}\n",
                now_us / 1e6, bot.x, bot.y, h, bot.rpmL * M_PI * WHEEL_DIA_MM / 60.0, bot.rpmR * M_PI * WHEEL_DIA_MM / 60.0, bot.fan * 100,   // wheel speed mm/s
                d[0], d[1], d[2], d[3], d[4], d[5], led.c_str(), bot.crashes,
                (long long)bot.edgesL, (long long)bot.edgesR, vbat));
}

static bool load_maze_json(const std::string& txt);

static void handle_cmd(const std::string& line) {
  std::istringstream ss(line); std::string cmd; ss >> cmd;
  if (cmd == "ping") { last_ping_wall = std::chrono::steady_clock::now(); }
  else if (cmd == "btn") { int n, v; if (ss >> n >> v && n >= 1 && n <= 8) button_down[n - 1] = v != 0; }
  else if (cmd == "vbat") { double v; if (ss >> v) vbat = v; }
  else if (cmd == "speed") { double v; if (ss >> v && v > 0) { speed = v; wall_base = std::chrono::steady_clock::now(); sim_base = now_us; } }
  else if (cmd == "pause") { int v; if (ss >> v) { paused = v != 0; wall_base = std::chrono::steady_clock::now(); sim_base = now_us; } }
  else if (cmd == "maze") { std::string rest; std::getline(ss, rest); load_maze_json(rest); }
  else if (cmd == "serial") { std::string rest; std::getline(ss, rest); if (!rest.empty() && rest[0] == ' ') rest.erase(0, 1);
                              for (char c : rest) serial_rx.push_back(c); serial_rx.push_back('\n'); }
  else if (cmd == "pose") { double x, y, h; if (ss >> x >> y >> h) { bot.x = x; bot.y = y; bot.th = h * DEG_TO_RAD; } }
}

static void poll_net() {
  if (!net_ok) return;
  char buf[65536];
  for (;;) {
    int n = net_recv(buf, sizeof buf - 1);
    if (n <= 0) break;
    buf[n] = 0; std::string s(buf);
    size_t a = 0;
    while (a < s.size()) { size_t b = s.find('\n', a); if (b == std::string::npos) b = s.size();
      std::string l = s.substr(a, b - a); if (!l.empty() && l.back() == '\r') l.pop_back();
      if (!l.empty()) handle_cmd(l); a = b + 1; }
  }
}

static void housekeeping() {
  using clk = std::chrono::steady_clock;
  poll_net();
  auto now = clk::now();
  if (net_ok && std::chrono::duration<double>(now - last_ping_wall).count() > 8.0) {
    printf("[sim] simulator window closed - stopping\n"); fflush(stdout); exit(0);
  }
  if (std::chrono::duration<double>(now - last_tele_wall).count() >= 0.03) { last_tele_wall = now; send_telemetry(); }
  while (paused) {
    sleep_us(20000); poll_net();
    auto n2 = clk::now(); if (std::chrono::duration<double>(n2 - last_tele_wall).count() >= 0.1) { last_tele_wall = n2; send_telemetry(); }
    if (std::chrono::duration<double>(n2 - last_ping_wall).count() > 8.0) exit(0);
    wall_base = clk::now(); sim_base = now_us;
  }
  // keep simulated time in step with real time * speed
  double wall_s = std::chrono::duration<double>(clk::now() - wall_base).count();
  double target_us = sim_base + wall_s * 1e6 * speed;
  if ((double)now_us > target_us + 500)
    sleep_us((long long)(((double)now_us - target_us) / speed));
}

static uint64_t next_house_us = 0;
void advance(uint64_t us) {
  now_us += us;
  while (now_us >= next_phys_us) { physics_step(); next_phys_us += 1000; }
  if (now_us >= next_house_us) { next_house_us = now_us + 2000; housekeeping(); }
}

// ------------------------------------------------------------------ maze loading
static bool load_maze_json(const std::string& txt) {
  jm::Value v;
  try { v = jm::parse(txt); } catch (...) { printf("[sim] could not read maze JSON\n"); return false; }
  Maze m;
  m.w = (int)v["width"].num(16); m.h = (int)v["height"].num(16); m.cell = v["cell_mm"].num(180);
  m.hw.assign(m.w * (m.h + 1), 0); m.vw.assign((m.w + 1) * m.h, 0);
  for (auto& p : v["walls_h"].arr) { int i = (int)p.arr[0].num(), j = (int)p.arr[1].num(); if (i >= 0 && i < m.w && j >= 0 && j <= m.h) m.hw[j * m.w + i] = 1; }
  for (auto& p : v["walls_v"].arr) { int i = (int)p.arr[0].num(), j = (int)p.arr[1].num(); if (i >= 0 && i <= m.w && j >= 0 && j < m.h) m.vw[j * (m.w + 1) + i] = 1; }
  if (v["start"].arr.size() == 2) { m.sx = (int)v["start"].arr[0].num(); m.sy = (int)v["start"].arr[1].num(); }
  std::string sd = v["start_dir"].str("N"); m.sdir = sd == "E" ? 1 : sd == "S" ? 2 : sd == "W" ? 3 : 0;
  for (auto& g : v["goal"].arr) m.goal.push_back({(int)g.arr[0].num(), (int)g.arr[1].num()});
  bool first = maze.hw.empty();
  maze = m;
  if (first) { bot.x = (m.sx + 0.5) * m.cell; bot.y = (m.sy + 0.5) * m.cell; bot.th = m.sdir * HALF_PI; }
  return true;
}
}  // namespace sim

// =================================================================== Arduino API
using namespace sim;
HardwareSerial Serial, Serial0;
EspClass ESP;
TwoWire Wire, Wire1;
WiFiClass WiFi;
puType ESP32Encoder::useInternalWeakPullResistors = up;
static std::string serial_line;

static void cost(uint64_t us) { advance(us); }

void pinMode(uint8_t pin, uint8_t mode) { if (pin < 64) { pins[pin].mode = mode; pins[pin].analog = false; } cost(1); }
void digitalWrite(uint8_t pin, uint8_t val) { if (pin < 64) { pins[pin].out = val ? 1 : 0; pins[pin].ledc = false; pins[pin].analog = false; } cost(1); }
int digitalRead(uint8_t pin) {
  cost(1);
  if (pin >= 64) return 0;
  for (int k = 0; k < 8; k++) if (wiring::BUTTON[k] == pin) {
    if (button_down[k]) return LOW;
    if (pins[pin].mode == INPUT_PULLUP) return HIGH;
    if (pins[pin].mode == INPUT_PULLDOWN) return LOW;
    return (int)(rng() & 1);   // floating input: the schematic has no pull-up resistor on the buttons
  }
  if (pins[pin].mode == OUTPUT) return pins[pin].out;
  if (pins[pin].mode == INPUT_PULLUP) return HIGH;
  return LOW;
}
static int adc_bits = 12;
uint32_t analogReadMilliVolts(uint8_t pin) {
  cost(20);
  if (pin == wiring::VBAT) { double mv = vbat * wiring::VBAT_RATIO * 1000.0 + gauss(8); return (uint32_t)std::max(0.0, std::min(3100.0, mv)); }
  return 0;
}
uint16_t analogRead(uint8_t pin) {
  double mv = analogReadMilliVolts(pin);
  double raw = mv / 3100.0 * ((1 << adc_bits) - 1);
  return (uint16_t)std::max(0.0, std::min((double)((1 << adc_bits) - 1), raw));
}
void analogReadResolution(uint8_t bits) { adc_bits = std::max(9, std::min(12, (int)bits)); }
void analogSetAttenuation(int) {}
void analogSetPinAttenuation(uint8_t, int) {}
static uint32_t aw_max = 255;
void analogWrite(uint8_t pin, int value) { if (pin < 64) { pins[pin].analog = true; pins[pin].ledc = false; pins[pin].ledc_max = aw_max; pins[pin].duty = (uint32_t)std::max(0, value); } cost(2); }
void analogWriteResolution(uint8_t bits) { aw_max = (1u << bits) - 1; }
void analogWriteFrequency(uint32_t) {}
bool ledcAttach(uint8_t pin, uint32_t freq, uint8_t res) { (void)freq; if (pin >= 64 || res < 1 || res > 20) return false; pins[pin].ledc = true; pins[pin].analog = false; pins[pin].ledc_max = (1u << res) - 1; pins[pin].duty = 0; return true; }
bool ledcAttachChannel(uint8_t pin, uint32_t freq, uint8_t res, int8_t) { return ledcAttach(pin, freq, res); }
bool ledcWrite(uint8_t pin, uint32_t duty) {
  cost(2);
  if (pin >= 64 || !pins[pin].ledc) {
    static bool warned = false;
    if (!warned) { printf("[sim] ledcWrite(%d) before ledcAttach(%d, freq, bits) - nothing happens (core 3.x API)\n", pin, pin); warned = true; }
    return false;
  }
  pins[pin].duty = std::min(duty, pins[pin].ledc_max + 1); return true;
}
uint32_t ledcRead(uint8_t pin) { return pin < 64 ? pins[pin].duty : 0; }
bool ledcDetach(uint8_t pin) { if (pin < 64) pins[pin].ledc = false; return true; }
void attachInterrupt(uint8_t, void (*)(void), int) { printf("[sim] note: attachInterrupt() is not simulated - use ESP32Encoder for the encoders\n"); }
void detachInterrupt(uint8_t) {}

unsigned long millis() { cost(1); return (unsigned long)(now_us / 1000); }
unsigned long micros() { cost(1); return (unsigned long)now_us; }
int64_t esp_timer_get_time() { cost(1); return (int64_t)now_us; }
void delay(uint32_t ms) { advance((uint64_t)ms * 1000); }
void delayMicroseconds(uint32_t us) { advance(us); }
void yield() { cost(5); }
long random(long howbig) { return howbig <= 0 ? 0 : (long)(rng() % (unsigned long)howbig); }
long random(long a, long b) { return b <= a ? a : a + random(b - a); }
void randomSeed(unsigned long s) { rng.seed(s); }
long map(long x, long in_min, long in_max, long out_min, long out_max) {
  return in_max == in_min ? out_min : (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min; }

void HardwareSerial::begin(unsigned long, uint32_t, int8_t, int8_t) {}
size_t HardwareSerial::write(uint8_t c) {
  serial_line += (char)c;
  if (c == '\n' || serial_line.size() > 400) { fwrite(serial_line.data(), 1, serial_line.size(), stdout); fflush(stdout); serial_line.clear(); }
  return 1;
}
int HardwareSerial::available() { cost(1); return (int)serial_rx.size(); }
int HardwareSerial::read() { cost(1); if (serial_rx.empty()) return -1; char c = serial_rx.front(); serial_rx.pop_front(); return (uint8_t)c; }
int HardwareSerial::peek() { return serial_rx.empty() ? -1 : (uint8_t)serial_rx.front(); }
String HardwareSerial::readStringUntil(char term) { std::string r; while (!serial_rx.empty()) { char c = serial_rx.front(); serial_rx.pop_front(); if (c == term) break; r += c; } return String(r); }
void EspClass::restart() { printf("[sim] ESP.restart()\n"); fflush(stdout); exit(42); }

// ---- I2C -------------------------------------------------------------------------
bool TwoWire::begin(int sda, int scl, uint32_t) {
  if (sda >= 0) sda_ = sda; if (scl >= 0) scl_ = scl;
  if (sda_ < 0) sda_ = 8; if (scl_ < 0) scl_ = 9;   // ESP32-S3 Arduino defaults
  started_ = true;
  if (this == &Wire && !busOk())
    printf("[sim] Wire.begin(SDA=%d, SCL=%d): the schematic wires I2C to SDA=%d, SCL=%d - nothing will answer\n", sda_, scl_, wiring::I2C_SDA, wiring::I2C_SCL);
  return true;
}
bool TwoWire::busOk() const { return this == &Wire && started_ && sda_ == wiring::I2C_SDA && scl_ == wiring::I2C_SCL; }
void TwoWire::beginTransmission(uint8_t a) { addr_ = a; txn_ = 0; }
size_t TwoWire::write(uint8_t b) { if (txn_ < 32) txbuf_[txn_++] = b; return 1; }
uint8_t TwoWire::endTransmission(bool) {
  cost(60 + 25 * txn_);
  if (!busOk()) return 2;
  if (addr_ == wiring::MUX_ADDR) { if (txn_ >= 1) mux_mask = txbuf_[0]; return 0; }
  if (addr_ == wiring::VL53_ADDR) { for (int ch = 0; ch < 8; ch++) if ((mux_mask >> ch & 1) && wiring::MUX_SENSOR[ch] >= 0) return 0; }
  return 2;   // NACK: nobody at that address
}
uint8_t TwoWire::requestFrom(uint8_t a, uint8_t q, bool) {
  cost(60 + 25 * q);
  if (!busOk()) { rxn_ = 0; return 0; }
  if (a == wiring::MUX_ADDR) { rxn_ = 1; return 1; }
  rxn_ = 0; return 0;
}
int TwoWire::available() { return rxn_; }
int TwoWire::read() { if (rxn_ <= 0) return -1; rxn_--; return mux_mask; }

// ---- VL53L1X -------------------------------------------------------------------
int VL53L1X::channel() {
  if (!bus_ || !bus_->busOk() || address_ != wiring::VL53_ADDR) return -1;
  int found = -1, n = 0;
  for (int ch = 0; ch < 8; ch++) if ((mux_mask >> ch & 1) && wiring::MUX_SENSOR[ch] >= 0) { found = wiring::MUX_SENSOR[ch]; n++; }
  if (n > 1) return -2;   // two sensors with the same address on the bus at once
  return found;
}
bool VL53L1X::init(bool) {
  cost(3000);
  int s = channel();
  if (s == -2) { printf("[sim] VL53L1X init: more than one mux channel open - all sensors answer at 0x29 and collide\n"); last_status = 4; return false; }
  if (s < 0) { last_status = 2; did_timeout_ = timeout_ms_ > 0; return false; }
  sensors[s].booted = true; sensors[s].mode = mode_; last_status = 0; return true;
}
bool VL53L1X::setDistanceMode(DistanceMode m) { cost(200); mode_ = m; int s = channel(); if (s >= 0) sensors[s].mode = m; return s >= 0; }
bool VL53L1X::setMeasurementTimingBudget(uint32_t us) { cost(200); if (us < 20000 && mode_ != Short) return false; budget_us_ = us; return channel() >= 0; }
void VL53L1X::startContinuous(uint32_t period_ms) {
  cost(300); int s = channel(); if (s < 0) return;
  auto& st = sensors[s]; st.started = true; st.start_us = now_us;
  st.period_us = std::max<uint64_t>((uint64_t)period_ms * 1000, budget_us_ + 4000); st.last_idx = 0;
}
void VL53L1X::stopContinuous() { cost(200); int s = channel(); if (s >= 0) sensors[s].started = false; }
bool VL53L1X::dataReady() {
  cost(150); int s = channel(); if (s < 0) return false;
  auto& st = sensors[s]; if (!st.started) return false;
  int64_t idx = (int64_t)((now_us - st.start_us) / st.period_us);
  return idx > st.last_idx;
}
static uint16_t measure(int s, uint8_t& status) {
  double maxr = sensors[s].mode == VL53L1X::Short ? 1300 : sensors[s].mode == VL53L1X::Medium ? 3000 : 4000;
  double d = raycast(s, maxr + 50);
  if (d > maxr) { status = VL53L1X::SignalFail; return (uint16_t)(maxr + 200 + random(300)); }
  double noise = gauss(1.5 + d * 0.004);
  status = d < 30 ? VL53L1X::RangeValidMinRangeClipped : VL53L1X::RangeValid;
  return (uint16_t)std::max(0.0, d + noise);
}
uint16_t VL53L1X::read(bool blocking) {
  int s = channel();
  if (s < 0) { cost(500); did_timeout_ = true; ranging_data.range_status = HardwareFail; return 0; }
  auto& st = sensors[s];
  if (!st.started) { cost(500); did_timeout_ = true; return 0; }
  if (blocking) {
    uint64_t t0 = now_us;
    while (!dataReady()) { advance(200); if (timeout_ms_ && now_us - t0 > (uint64_t)timeout_ms_ * 1000) { did_timeout_ = true; return 0; } }
  }
  cost(350);
  int64_t idx = (int64_t)((now_us - st.start_us) / st.period_us);
  if (idx > st.last_idx) { st.last_idx = idx; st.range = measure(s, st.status); }
  ranging_data.range_mm = st.range; ranging_data.range_status = (RangeStatus)st.status;
  ranging_data.peak_signal_count_rate_MCPS = 10; ranging_data.ambient_count_rate_MCPS = 0.2;
  return st.range;
}
uint16_t VL53L1X::readSingle(bool blocking) { int s = channel(); if (s < 0) { cost(500); did_timeout_ = true; return 0; }
  bool was = sensors[s].started; if (!was) startContinuous(0); uint16_t r = read(blocking); if (!was) stopContinuous(); return r; }
const char* VL53L1X::rangeStatusToString(RangeStatus s) {
  switch (s) { case RangeValid: return "range valid"; case SigmaFail: return "sigma fail"; case SignalFail: return "signal fail";
    case RangeValidMinRangeClipped: return "range valid, min range clipped"; case OutOfBoundsFail: return "out of bounds fail";
    case HardwareFail: return "hardware fail"; default: return "unknown status"; } }

// ---- encoders --------------------------------------------------------------------
void ESP32Encoder::attach(int a, int b, int mult) {
  mult_ = mult; wheel_ = -1; sign_ = 1;
  if (a == wiring::ENC_L_A && b == wiring::ENC_L_B) { wheel_ = 0; sign_ = 1; }
  else if (a == wiring::ENC_L_B && b == wiring::ENC_L_A) { wheel_ = 0; sign_ = -1; }
  else if (a == wiring::ENC_R_A && b == wiring::ENC_R_B) { wheel_ = 1; sign_ = 1; }
  else if (a == wiring::ENC_R_B && b == wiring::ENC_R_A) { wheel_ = 1; sign_ = -1; }
  else printf("[sim] encoder attached to pins %d/%d - the schematic's encoders are on 16/17 (left) and 18/8 (right); this one will read 0\n", a, b);
  offset_ = 0;
}
static double raw_edges(int wheel) { return wheel == 0 ? bot.edgesL : bot.edgesR; }
int64_t ESP32Encoder::getCount() {
  cost(2); if (wheel_ < 0) return 0;
  double e = paused_ ? pausedAt_ : raw_edges(wheel_);
  return (int64_t)floor((e * sign_ - offset_) * mult_ / 4.0);
}
int64_t ESP32Encoder::clearCount() { if (wheel_ >= 0) offset_ = raw_edges(wheel_) * sign_; return 0; }
int64_t ESP32Encoder::setCount(int64_t v) { if (wheel_ >= 0) offset_ = raw_edges(wheel_) * sign_ - v * 4.0 / mult_; return v; }

int WiFiUDP::endPacket() {
  cost(400);
  std::string b = buf_; while (!b.empty() && (b.back() == '\n' || b.back() == '\r')) b.pop_back();
  size_t a = 0;
  while (a <= b.size()) { size_t e = b.find('\n', a); if (e == std::string::npos) e = b.size();
    std::string l = b.substr(a, e - a); if (!l.empty()) send_line("FW " + l + "\n"); a = e + 1; }
  return 1;
}

// ---- simulator-only API for the sketch ---------------------------------------------
int simMazeWidth() { return maze.w; }
int simMazeHeight() { return maze.h; }
void simStart(int* x, int* y, int* dir) { *x = maze.sx; *y = maze.sy; *dir = maze.sdir; }
int simGoalCount() { return (int)maze.goal.size(); }
void simGoal(int i, int* x, int* y) { *x = maze.goal[i].first; *y = maze.goal[i].second; }

// =================================================================== main
int main(int argc, char** argv) {
  std::string maze_path; int viewer_port = 4310, cmd_port = 4311;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--maze" && i + 1 < argc) maze_path = argv[++i];
    else if (a == "--viewer-port" && i + 1 < argc) viewer_port = atoi(argv[++i]);
    else if (a == "--cmd-port" && i + 1 < argc) cmd_port = atoi(argv[++i]);
    else if (a == "--speed" && i + 1 < argc) speed = atof(argv[++i]);
    else if (a == "--vbat" && i + 1 < argc) vbat = atof(argv[++i]);
  }
  net_ok = net_open(cmd_port, viewer_port);
  if (!net_ok) printf("[sim] could not open UDP port %d (simulator window link off)\n", cmd_port);

  std::string txt;
  if (!maze_path.empty()) { std::ifstream f(maze_path); std::stringstream ss; ss << f.rdbuf(); txt = ss.str(); }
  if (txt.empty() || !load_maze_json(txt)) {
    // fallback: empty 16x16 with border
    load_maze_json("{\"width\":16,\"height\":16,\"walls_h\":[],\"walls_v\":[],\"goal\":[[7,7],[7,8],[8,7],[8,8]]}");
    for (int i = 0; i < maze.w; i++) { maze.hw[i] = 1; maze.hw[maze.h * maze.w + i] = 1; }
    for (int j = 0; j < maze.h; j++) { maze.vw[j * (maze.w + 1)] = 1; maze.vw[j * (maze.w + 1) + maze.w] = 1; }
  }
  build_body();
  last_tele_wall = last_ping_wall = wall_base = std::chrono::steady_clock::now();
  printf("[sim] Micromouse firmware simulator: %dx%d maze, start (%d,%d), battery %.2f V\n", maze.w, maze.h, maze.sx, maze.sy, vbat);
  fflush(stdout);
  setup();
  for (;;) { loop(); advance(10); }
}
