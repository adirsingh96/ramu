#include <Wire.h>

static const uint8_t kMuxAddr = 0x70;
static const int kSda = 40;
static const int kScl = 41;

static bool ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool selectChannel(uint8_t channel) {
  Wire.beginTransmission(kMuxAddr);
  Wire.write(1 << channel);
  return Wire.endTransmission() == 0;
}

static uint8_t readReg(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0xFF;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return 0xFF;
  return Wire.read();
}

static void scanBus(const char* label) {
  Serial.printf("%s:", label);
  bool any = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (!ping(addr)) continue;
    Serial.printf(" 0x%02X", addr);
    any = true;
  }
  if (!any) Serial.print(" none");
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println();
  Serial.println("Ramu I2C scan");
  Wire.begin(kSda, kScl);
  Wire.setClock(100000);

  Serial.printf("TCA9548A 0x70: %s\n", ping(kMuxAddr) ? "found" : "missing");
  scanBus("main bus");

  for (uint8_t ch = 0; ch < 8; ch++) {
    if (!selectChannel(ch)) {
      Serial.printf("channel %u: select failed\n", ch);
      continue;
    }
    char label[24];
    snprintf(label, sizeof(label), "channel %u", ch);
    scanBus(label);
    if (ch == 0 && ping(0x68)) {
      Serial.printf("GY-521 WHO_AM_I: 0x%02X\n", readReg(0x68, 0x75));
    }
    if (ch >= 1 && ch <= 6 && ping(0x29)) {
      uint8_t id = readReg(0x29, 0xC0);
      Serial.printf("  ch %u VL53L0X model id: 0x%02X (%s)\n", ch, id, id == 0xEE ? "OK" : "CHECK");
    }
  }
  selectChannel(0);
  Serial.println("scan done");
}

void loop() {
  delay(2000);
  Serial.println("scan idle");
}
