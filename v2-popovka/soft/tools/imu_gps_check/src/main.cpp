// Перевірка IMU (MPU-6050/6500/9250, ICM-20948) і GPS NEO-6M без основної прошивки.
// IMU: шукає на I2C в обох порядках пінів 8/9, визначає чип за ID, друкує акселерометр (g) і гіро (°/с).
// GPS: слухає 9600 бод на RX=15 (TX=16); якщо за цикл 0 байт - пробує навпаки RX=16.
// Друкує раз на 1 с.
#include <Arduino.h>
#include <Wire.h>
#include <utility>

enum Chip { NONE, MPU, ICM };
Chip chip = NONE;
uint8_t addr = 0;
int sdaPin = -1, sclPin = -1;
const char *chipName = "";

int gpsRx = 15, gpsTx = 16;
uint32_t gpsBytes = 0, gpsLines = 0;
String gpsLine, lastGGA, lastRMC;

int rd1(uint8_t a, uint8_t r) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return -1;
  if (Wire.requestFrom(a, (uint8_t)1) != 1) return -1;
  return Wire.read();
}
int rd(uint8_t a, uint8_t r) {          // перший запит після Wire.begin на S3 іноді збоїть - пробуємо 3 рази
  for (int i = 0; i < 3; i++) { int v = rd1(a, r); if (v >= 0) return v; delay(2); }
  return -1;
}
void wr(uint8_t a, uint8_t r, uint8_t v) { Wire.beginTransmission(a); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool rdN(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
int16_t be(const uint8_t *p) { return (int16_t)(p[0] << 8 | p[1]); }

void findImu() {
  const int pairs[2][2] = {{9, 8}, {8, 9}};   // спершу SDA 9 / SCL 8 - як підключено
  for (auto &pr : pairs) {
    Wire.end(); Wire.begin(pr[0], pr[1], 100000); Wire.setTimeOut(20);
    for (uint8_t a : {0x68, 0x69}) {
      int who = rd(a, 0x75), icm = rd(a, 0x00);
      if (icm == 0xEA) { chip = ICM; chipName = "ICM-20948"; }
      else if (who == 0x68) { chip = MPU; chipName = "MPU-6050"; }
      else if (who == 0x70) { chip = MPU; chipName = "MPU-6500"; }
      else if (who == 0x71) { chip = MPU; chipName = "MPU-9250"; }
      else if (who == 0x73) { chip = MPU; chipName = "MPU-9255"; }
      else if (who == 0x98) { chip = MPU; chipName = "MPU клон (0x98)"; }
      else if (who >= 0) { Serial.printf("I2C SDA=%d SCL=%d 0x%02X: невідомий чип, 0x75=%02X 0x00=%02X\n", pr[0], pr[1], a, who, icm); continue; }
      else continue;
      addr = a; sdaPin = pr[0]; sclPin = pr[1];
      if (chip == MPU) { wr(a, 0x6B, 0x00); wr(a, 0x1B, 0x00); wr(a, 0x1C, 0x00); }   // розбудити, ±250°/с, ±2g
      else { wr(a, 0x7F, 0x00); wr(a, 0x06, 0x01); wr(a, 0x07, 0x00); }               // ICM: bank0, wake, все ввімкнено
      delay(100);
      Serial.printf("IMU знайдено: %s на 0x%02X, SDA=%d SCL=%d\n", chipName, a, sdaPin, sclPin);
      return;
    }
  }
}

void gpsBegin() { Serial1.end(); Serial1.begin(9600, SERIAL_8N1, gpsRx, gpsTx); }

void setup() {
  Serial.begin(115200); delay(2000);
  Serial.println(F("\n=== Перевірка IMU + GPS ==="));
  findImu();
  if (chip == NONE) {
    Serial.println(F("IMU не знайдено на 0x68/0x69. Стан ліній і повний скан:"));
    for (int p : {8, 9}) {
      pinMode(p, INPUT_PULLDOWN); delay(2); int dn = digitalRead(p);
      pinMode(p, INPUT_PULLUP);   delay(2); int up = digitalRead(p);
      Serial.printf("  GPIO %d: %s\n", p, dn == up ? (dn ? "HIGH (є підтяжка модуля)" : "притиснута до LOW") : "висить (модуль не під'єднаний / без живлення)");
    }
    for (auto pr : {std::pair<int,int>{8, 9}, std::pair<int,int>{9, 8}}) {
      Wire.end(); Wire.begin(pr.first, pr.second, 100000);
      Serial.printf("  SDA=%d SCL=%d:", pr.first, pr.second);
      for (uint8_t a = 1; a < 0x7F; a++) { Wire.beginTransmission(a); if (!Wire.endTransmission()) Serial.printf(" 0x%02X", a); }
      Serial.println();
    }
  }
  for (int p : {15, 16}) {
    pinMode(p, INPUT_PULLDOWN); delay(2); int dn = digitalRead(p);
    pinMode(p, INPUT_PULLUP);   delay(2); int up = digitalRead(p);
    Serial.printf("GPS лінія GPIO %d: %s\n", p, dn == up ? (dn ? "HIGH (тримає GPS - TX живий)" : "притиснута до LOW") : "висить (нічого не під'єднано / GPS без живлення)");
  }
  gpsBegin();
}

void loop() {
  while (Serial1.available()) {
    char c = Serial1.read(); gpsBytes++;
    if (c == '\n') {
      gpsLines++;
      if (gpsLine.indexOf("GGA") == 3) lastGGA = gpsLine;
      if (gpsLine.indexOf("RMC") == 3) lastRMC = gpsLine;
      gpsLine = "";
    } else if (c != '\r' && gpsLine.length() < 120) gpsLine += c;
  }

  static uint32_t last = 0, cycle = 0;
  if (millis() - last < 1000) return;
  last = millis(); cycle++;

  if (chip == NONE) { if (cycle % 10 == 0) findImu(); }
  else {
    uint8_t b[14];
    bool ok;
    float ax, ay, az, gx, gy, gz;
    if (chip == MPU) {
      ok = rdN(addr, 0x3B, b, 14);                 // accel 0..5, temp 6..7, gyro 8..13
      ax = be(&b[0]) / 16384.0f; ay = be(&b[2]) / 16384.0f; az = be(&b[4]) / 16384.0f;
      gx = be(&b[8]) / 131.0f;   gy = be(&b[10]) / 131.0f;  gz = be(&b[12]) / 131.0f;
    } else {
      ok = rdN(addr, 0x2D, b, 12);                 // accel 0..5, gyro 6..11
      ax = be(&b[0]) / 16384.0f; ay = be(&b[2]) / 16384.0f; az = be(&b[4]) / 16384.0f;
      gx = be(&b[6]) / 131.0f;   gy = be(&b[8]) / 131.0f;   gz = be(&b[10]) / 131.0f;
    }
    if (ok) Serial.printf("IMU %s: a=(%+.2f %+.2f %+.2f) |a|=%.2f g  гіро=(%+6.1f %+6.1f %+6.1f) °/с\n",
                          chipName, ax, ay, az, sqrtf(ax * ax + ay * ay + az * az), gx, gy, gz);
    else Serial.printf("IMU %s: помилка читання I2C\n", chipName);
  }

  Serial.printf("GPS RX=GPIO %d: %lu байт, %lu рядків NMEA\n", gpsRx, (unsigned long)gpsBytes, (unsigned long)gpsLines);
  if (lastGGA.length()) Serial.println("   " + lastGGA);
  if (lastRMC.length()) Serial.println("   " + lastRMC);
  if (gpsLines == 0 && cycle % 4 == 0) {           // 4 с без жодного рядка - міняємо піни місцями
    int t = gpsRx; gpsRx = gpsTx; gpsTx = t;
    Serial.printf("GPS мовчить - пробую RX=GPIO %d\n", gpsRx);
    gpsBegin();
  }
}
