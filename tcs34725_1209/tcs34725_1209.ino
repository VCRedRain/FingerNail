

#include <Wire.h>
#include "Adafruit_TCS34725.h"


const uint8_t LED_EN_PIN   = 7;    
const uint8_t LED_ON_LEVEL = HIGH;  

#define INT_TIME   TCS34725_INTEGRATIONTIME_50MS
#define GAIN       TCS34725_GAIN_4X
const uint16_t INT_MS = 50;        

Adafruit_TCS34725 tcs = Adafruit_TCS34725(INT_TIME, GAIN);

const uint8_t TCS_ADDR    = 0x29;
const uint8_t REG_ENABLE  = 0x00;
const uint8_t REG_CDATAL  = 0x14;
const uint8_t CMD         = 0x80;   // 命令位元
const uint8_t CMD_AUTOINC = 0x20;   // 連續讀取（自動遞增位址）

bool ambientMode = false;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(TCS_ADDR);
  Wire.write(CMD | reg);
  Wire.write(val);
  Wire.endTransmission();
}

void setLed(bool on) {
  digitalWrite(LED_EN_PIN, on ? LED_ON_LEVEL : !LED_ON_LEVEL);
}

// 重新開始一次積分，等它完整結束後才讀值。
// 這樣 LED 切換之後讀到的一定是「切換後」的光，不會混到切換前的半個週期。
bool readFresh(uint16_t &r, uint16_t &g, uint16_t &b, uint16_t &c) {
  writeReg(REG_ENABLE, 0x01);       // PON，關閉 AEN → 停止目前的積分
  delay(3);
  writeReg(REG_ENABLE, 0x03);       // PON | AEN → 從頭開始新的積分
  delay(INT_MS + 6);                // 2.4 ms 初始化 + 一個完整積分週期 + 餘裕

  Wire.beginTransmission(TCS_ADDR);
  Wire.write(CMD | CMD_AUTOINC | REG_CDATAL);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom(TCS_ADDR, (uint8_t)8) != 8) return false;
  uint8_t d[8];
  for (uint8_t i = 0; i < 8; i++) d[i] = Wire.read();
  c = d[0] | (d[1] << 8);
  r = d[2] | (d[3] << 8);
  g = d[4] | (d[5] << 8);
  b = d[6] | (d[7] << 8);
  return true;
}

void handleSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'A' || ch == 'a') {
      ambientMode = true;
      Serial.println("# MODE AMBIENT");
    } else if (ch == 'N' || ch == 'n') {
      ambientMode = false;
      setLed(true);
      Serial.println("# MODE NORMAL");
    }
  }
}

void printKV(const char *key, long v, bool comma = true) {
  Serial.print(key); Serial.print(": "); Serial.print(v);
  if (comma) Serial.print(",");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_EN_PIN, OUTPUT);
  setLed(true);

  if (tcs.begin()) {
    Serial.println("# TCS34725 sensor found");
  } else {
    Serial.println("# TCS34725 is not found");
    while (1);
  }
  Serial.print("# INT_MS "); Serial.print(INT_MS);
  Serial.println("  GAIN 4X  MODE NORMAL");
}

void loop() {
  handleSerial();
  uint16_t r, g, b, c;

  if (!ambientMode) {
    setLed(true);
    if (!readFresh(r, g, b, c)) { Serial.println("# I2C read error"); return; }
    printKV("M", 0);
    printKV("R", r); printKV("G", g); printKV("B", b); printKV("C", c, false);
    Serial.println();
  } else {
    uint16_t r1, g1, b1, c1, r0, g0, b0, c0;
    setLed(true);
    if (!readFresh(r1, g1, b1, c1)) { Serial.println("# I2C read error"); return; }
    setLed(false);
    if (!readFresh(r0, g0, b0, c0)) { setLed(true); Serial.println("# I2C read error"); return; }
    setLed(true);

    printKV("M", 1);
    printKV("R", (long)r1 - r0); printKV("G", (long)g1 - g0);
    printKV("B", (long)b1 - b0); printKV("C", (long)c1 - c0);
    printKV("Ron", r1);  printKV("Gon", g1);  printKV("Bon", b1);  printKV("Con", c1);
    printKV("Roff", r0); printKV("Goff", g0); printKV("Boff", b0); printKV("Coff", c0, false);
    Serial.println();
  }
}
