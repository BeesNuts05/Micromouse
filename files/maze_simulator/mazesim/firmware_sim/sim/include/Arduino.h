// Fake Arduino-ESP32 core for the Micromouse firmware simulator.
// Your sketch includes this instead of the real core when built with build_sim.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <string>
#include <algorithm>

#ifndef MM_SIM
#define MM_SIM 1
#endif

typedef uint8_t byte;
typedef bool boolean;
typedef unsigned int word;

#define HIGH 0x1
#define LOW  0x0
#define INPUT          0x01
#define OUTPUT         0x03
#define PULLUP         0x04
#define INPUT_PULLUP   0x05
#define PULLDOWN       0x08
#define INPUT_PULLDOWN 0x09
#define OPEN_DRAIN     0x10
#define OUTPUT_OPEN_DRAIN 0x13
#define RISING  0x01
#define FALLING 0x02
#define CHANGE  0x03

#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define HALF_PI 1.5707963267948966192313216916398
#define TWO_PI 6.283185307179586476925286766559
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)
#define sq(x) ((x) * (x))
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define IRAM_ATTR
#define ARDUINO_ISR_ATTR
#define F(s) (s)
#define PROGMEM
using std::min;
using std::max;

// ---- digital / analog --------------------------------------------------
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
uint16_t analogRead(uint8_t pin);
uint32_t analogReadMilliVolts(uint8_t pin);
void analogReadResolution(uint8_t bits);
void analogSetAttenuation(int atten);
void analogSetPinAttenuation(uint8_t pin, int atten);
void analogWrite(uint8_t pin, int value);
void analogWriteResolution(uint8_t bits);
void analogWriteFrequency(uint32_t freq);
enum { ADC_0db, ADC_2_5db, ADC_6db, ADC_11db };

// LEDC PWM (Arduino-ESP32 core 3.x API: everything is by pin)
bool ledcAttach(uint8_t pin, uint32_t freq, uint8_t resolution);
bool ledcAttachChannel(uint8_t pin, uint32_t freq, uint8_t resolution, int8_t channel);
bool ledcWrite(uint8_t pin, uint32_t duty);
uint32_t ledcRead(uint8_t pin);
bool ledcDetach(uint8_t pin);

void attachInterrupt(uint8_t pin, void (*isr)(void), int mode);
void detachInterrupt(uint8_t pin);
#define digitalPinToInterrupt(p) (p)
inline void interrupts() {}
inline void noInterrupts() {}

// ---- time ----------------------------------------------------------------
unsigned long millis();
unsigned long micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void yield();
int64_t esp_timer_get_time();

// ---- math helpers --------------------------------------------------------
long random(long howbig);
long random(long howsmall, long howbig);
void randomSeed(unsigned long seed);
long map(long x, long in_min, long in_max, long out_min, long out_max);

// ---- String (small subset) -------------------------------------------------
class String {
 public:
  std::string s;
  String() {}
  String(const char* c) : s(c ? c : "") {}
  String(const std::string& x) : s(x) {}
  String(char c) : s(1, c) {}
  String(int v) : s(std::to_string(v)) {}
  String(unsigned int v) : s(std::to_string(v)) {}
  String(long v) : s(std::to_string(v)) {}
  String(unsigned long v) : s(std::to_string(v)) {}
  String(float v, int dec = 2) { char b[48]; snprintf(b, sizeof b, "%.*f", dec, v); s = b; }
  String(double v, int dec = 2) { char b[48]; snprintf(b, sizeof b, "%.*f", dec, v); s = b; }
  const char* c_str() const { return s.c_str(); }
  unsigned int length() const { return (unsigned)s.size(); }
  char operator[](unsigned i) const { return s[i]; }
  String& operator+=(const String& o) { s += o.s; return *this; }
  String& operator+=(const char* o) { s += o; return *this; }
  String& operator+=(char c) { s += c; return *this; }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator==(const char* o) const { return s == o; }
  int toInt() const { return atoi(s.c_str()); }
  float toFloat() const { return (float)atof(s.c_str()); }
  void trim() { size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
                s = (a == std::string::npos) ? "" : s.substr(a, b - a + 1); }
  bool startsWith(const char* p) const { return s.rfind(p, 0) == 0; }
  int indexOf(char c) const { size_t i = s.find(c); return i == std::string::npos ? -1 : (int)i; }
  String substring(unsigned a, unsigned b = 0xFFFFFFFF) const { return String(s.substr(a, b == 0xFFFFFFFF ? std::string::npos : b - a)); }
  void toUpperCase() { for (auto& c : s) c = (char)toupper(c); }
  void toLowerCase() { for (auto& c : s) c = (char)tolower(c); }
};
inline String operator+(String a, const String& b) { a += b; return a; }
inline String operator+(String a, const char* b) { a += b; return a; }
inline String operator+(const char* a, const String& b) { String r(a); r += b; return r; }

// ---- Serial ----------------------------------------------------------------
#define DEC 10
#define HEX 16
#define BIN 2
class Print {
 public:
  virtual size_t write(uint8_t c) = 0;
  virtual size_t write(const uint8_t* buf, size_t n) { for (size_t i = 0; i < n; i++) write(buf[i]); return n; }
  size_t write(const char* str) { return write((const uint8_t*)str, strlen(str)); }
  size_t print(const char* s) { return write(s); }
  size_t print(const String& s) { return write(s.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(int v, int base = DEC) { return printNum((long)v, base); }
  size_t print(unsigned int v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(long v, int base = DEC) { return printNum(v, base); }
  size_t print(unsigned long v, int base = DEC) { return printNum(v, base); }
  size_t print(long long v, int base = DEC) { return printNum((long)v, base); }
  size_t print(unsigned long long v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(double v, int digits = 2) { char b[64]; snprintf(b, sizeof b, "%.*f", digits, v); return write(b); }
  template <typename T> size_t println(const T& v) { size_t n = print(v); return n + write("\n"); }
  template <typename T> size_t println(const T& v, int f) { size_t n = print(v, f); return n + write("\n"); }
  size_t println() { return write("\n"); }
  size_t printf(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char b[512]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    write((const uint8_t*)b, strlen(b)); return n; }
 private:
  size_t printNum(long v, int base) { char b[72]; if (base == HEX) snprintf(b, sizeof b, "%lX", v);
    else if (base == BIN) { std::string r; unsigned long u = (unsigned long)v; do { r.insert(r.begin(), char('0' + (u & 1))); u >>= 1; } while (u); return write(r.c_str()); }
    else snprintf(b, sizeof b, "%ld", v); return write(b); }
  size_t printNum(unsigned long v, int base) { char b[72]; if (base == HEX) snprintf(b, sizeof b, "%lX", v); else snprintf(b, sizeof b, "%lu", v); return write(b); }
};

class HardwareSerial : public Print {
 public:
  void begin(unsigned long baud, uint32_t config = 0, int8_t rx = -1, int8_t tx = -1);
  void end() {}
  size_t write(uint8_t c) override;
  using Print::write;
  int available();
  int read();
  int peek();
  String readStringUntil(char term);
  void flush() {}
  void setTimeout(unsigned long) {}
  operator bool() const { return true; }
};
extern HardwareSerial Serial;
extern HardwareSerial Serial0;
#define SERIAL_8N1 0x800001c

// ---- ESP object --------------------------------------------------------------
class EspClass {
 public:
  void restart();
  uint32_t getFreeHeap() { return 300000; }
  uint32_t getCpuFreqMHz() { return 240; }
};
extern EspClass ESP;

// sketch entry points
void setup();
void loop();
