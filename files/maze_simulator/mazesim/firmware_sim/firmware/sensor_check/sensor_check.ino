// Test sketch: print all six VL53L1X distances, the buttons and the battery.
// Works on the real mouse and in the simulator (Input: Firmware sim, Sketch: this folder).
#include <Wire.h>
#include <VL53L1X.h>

const uint8_t SDA_PIN = 13, SCL_PIN = 14, MUX = 0x70;
const char* NAMES[6] = {"front", "left", "right", "left45", "right45", "rear"};   // mux channels 0-5
const uint8_t BUTTONS[8] = {1, 42, 41, 40, 12, 47, 21, 39};                       // S1..S8
VL53L1X tof[6];

void mux(uint8_t ch) { Wire.beginTransmission(MUX); Wire.write(1 << ch); Wire.endTransmission(); }

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  for (uint8_t b : BUTTONS) pinMode(b, INPUT_PULLUP);
  pinMode(9, OUTPUT); pinMode(10, OUTPUT); pinMode(11, OUTPUT);   // green, yellow, red LEDs
  for (int i = 0; i < 6; i++) {
    mux(i);
    tof[i].setTimeout(100);
    if (!tof[i].init()) { Serial.printf("%s sensor not found!\n", NAMES[i]); continue; }
    tof[i].setDistanceMode(VL53L1X::Short);
    tof[i].setMeasurementTimingBudget(20000);
    tof[i].startContinuous(25);
  }
}

void loop() {
  for (int i = 0; i < 6; i++) {
    mux(i);
    uint16_t d = tof[i].read();
    Serial.printf("%s %4u  ", NAMES[i], d);
  }
  Serial.print(" buttons ");
  for (int i = 0; i < 8; i++) Serial.print(digitalRead(BUTTONS[i]) == LOW ? '1' : '0');
  Serial.printf("  battery %.2f V\n", analogReadMilliVolts(2) / 1000.0 * 147.0 / 47.0);
  digitalWrite(10, !digitalRead(10));   // blink yellow
  delay(250);
}
