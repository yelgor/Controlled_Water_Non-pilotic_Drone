// Скан I2C для будь-якого IMU: адреси на шині + ID-регістри поширених чипів.
// Пробує обидва порядки пінів (SDA 9 / SCL 8 і навпаки), раз на 3 с.
#include <Arduino.h>
#include <Wire.h>

int rd(uint8_t a, uint8_t r) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return -1;
  if (Wire.requestFrom(a, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void lineState(int p, const char *name) {
  pinMode(p, INPUT_PULLDOWN); delay(2); int dn = digitalRead(p);
  pinMode(p, INPUT_PULLUP);   delay(2); int up = digitalRead(p);
  Serial.printf("  %s GPIO %d: %s\n", name, p,
    dn == up ? (dn ? "HIGH (є підтяжка на модулі - живлення є)" : "притиснута до LOW!")
             : "висить (нема підтяжки - модуль без живлення / обрив)");
}

void setup() { Serial.begin(115200); delay(2000); }

void loop() {
  Serial.println(F("\n===== I2C скан ====="));
  lineState(9, "SDA?");
  lineState(8, "SCL?");
  const int pairs[2][2] = {{9, 8}, {8, 9}};
  for (auto &pr : pairs) {
    Wire.end();
    Wire.begin(pr[0], pr[1], 100000);
    Wire.setTimeOut(20);
    int n = 0;
    for (uint8_t a = 1; a < 0x7F; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() != 0) continue;
      n++;
      Serial.printf("SDA=%d SCL=%d  0x%02X: reg00=%02X 0A=%02X 0D=%02X 0F=%02X 75=%02X D0=%02X\n", pr[0], pr[1], a,
                    rd(a, 0x00) & 0xFF, rd(a, 0x0A) & 0xFF, rd(a, 0x0D) & 0xFF, rd(a, 0x0F) & 0xFF,
                    rd(a, 0x75) & 0xFF, rd(a, 0xD0) & 0xFF);
      Serial.print("      регістри 00..0F:");
      for (uint8_t r = 0; r < 0x10; r++) Serial.printf(" %02X", rd(a, r) & 0xFF);
      Serial.println();
    }
    if (!n) Serial.printf("SDA=%d SCL=%d: нічого\n", pr[0], pr[1]);
  }
  delay(3000);
}
