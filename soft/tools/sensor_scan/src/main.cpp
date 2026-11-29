// Перевірка сенсорів катера без основної прошивки.
// IMU: FXOS8700 (0x1F) + FXAS21002 (0x21) на I2C SDA 9 / SCL 8 (скан пробує обидва порядки).
// GPS NEO-6M: TX GPS -> GPIO 15, RX GPS <- GPIO 16, 9600 бод.
// Друкує раз на 0.5 с: акселерометр (g), компас (uT), гіро (°/с) і статистику GPS.
#include <Arduino.h>
#include <Wire.h>

constexpr int SDA_PIN = 9, SCL_PIN = 8, GPS_RX = 15, GPS_TX = 16;
constexpr uint8_t FXOS = 0x1F, FXAS = 0x21;

int rd(uint8_t a, uint8_t r) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return -1;
  if (Wire.requestFrom(a, (uint8_t)1) != 1) return -1;
  return Wire.read();
}
void wr(uint8_t a, uint8_t r, uint8_t v) { Wire.beginTransmission(a); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
bool rdN(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

uint32_t gpsBytes = 0, gpsLines = 0;
String gpsLine, lastRmc, lastGga;

void setup() {
  Serial.begin(115200); delay(2500);
  Serial.println("\n=== SENSOR SCAN ===");
  // пробуємо обидва порядки пінів: SDA=9/SCL=8 і SDA=8/SCL=9
  const int pairs[2][2] = {{9, 8}, {8, 9}};
  int id1 = -1, id2 = -1;
  for (auto &pr : pairs) {
    Wire.end();
    Wire.begin(pr[0], pr[1], 400000);
    Wire.setTimeOut(20);
    id1 = rd(FXOS, 0x0D); id2 = rd(FXAS, 0x0C);
    int n = 0;
    for (uint8_t a = 8; a < 0x78; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { if (!n) Serial.printf("I2C SDA=%d SCL=%d: ", pr[0], pr[1]); Serial.printf("0x%02X ", a); n++; } }
    Serial.printf("%s\n", n ? "" : "");
    if (!n) Serial.printf("I2C SDA=%d SCL=%d: нічого\n", pr[0], pr[1]);
    if (n) break;
  }
  Serial.printf("FXOS8700 WHO_AM_I=%02X (%s)\n", id1 & 0xFF, id1 == 0xC7 ? "OK" : "НЕМАЄ");
  Serial.printf("FXAS21002 WHO_AM_I=%02X (%s)\n", id2 & 0xFF, id2 == 0xD7 ? "OK" : "НЕМАЄ");
  // FXOS: standby, hybrid accel+mag, ±2g, active 100 Гц
  wr(FXOS, 0x2A, 0x00); wr(FXOS, 0x5B, 0x1F); wr(FXOS, 0x5C, 0x20); wr(FXOS, 0x0E, 0x00); wr(FXOS, 0x2A, 0x0D);
  // FXAS: standby, ±250 °/с, active
  wr(FXAS, 0x13, 0x00); wr(FXAS, 0x0D, 0x03); wr(FXAS, 0x13, 0x0E);

  pinMode(GPS_RX, INPUT_PULLDOWN); delay(5); int dn = digitalRead(GPS_RX);
  pinMode(GPS_RX, INPUT_PULLUP);   delay(5); int up = digitalRead(GPS_RX);
  Serial.printf("GPS RX pin %d: %s\n", GPS_RX,
                (dn == up) ? "лінію тримає GPS (живлення є)" : "лінія висить — GPS не підключений/без живлення");
  Serial1.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
}

void loop() {
  while (Serial1.available()) {
    char c = Serial1.read(); gpsBytes++;
    if (c == '\n') {
      gpsLines++;
      if (gpsLine.indexOf("RMC") > 0) lastRmc = gpsLine;
      if (gpsLine.indexOf("GGA") > 0) lastGga = gpsLine;
      gpsLine = "";
    } else if (c != '\r' && gpsLine.length() < 120) gpsLine += c;
  }

  static uint32_t t = 0;
  if (millis() - t < 500) return;
  t = millis();

  uint8_t b[12];
  if (rdN(FXOS, 0x01, b, 12)) {   // hybrid autoinc: accel XYZ (0x01..0x06), mag XYZ (0x07..0x0C)
    float ax = (int16_t)(b[0] << 8 | b[1]) / 4 * 0.000244f;
    float ay = (int16_t)(b[2] << 8 | b[3]) / 4 * 0.000244f;
    float az = (int16_t)(b[4] << 8 | b[5]) / 4 * 0.000244f;
    float mx = (int16_t)(b[6] << 8 | b[7]) * 0.1f;
    float my = (int16_t)(b[8] << 8 | b[9]) * 0.1f;
    float mz = (int16_t)(b[10] << 8 | b[11]) * 0.1f;
    Serial.printf("acc(g) %+.2f %+.2f %+.2f |a|=%.2f | mag(uT) %+6.1f %+6.1f %+6.1f",
                  ax, ay, az, sqrtf(ax * ax + ay * ay + az * az), mx, my, mz);
  } else Serial.print("FXOS: помилка читання");
  if (rdN(FXAS, 0x01, b, 6)) {
    Serial.printf(" | gyro(°/с) %+6.2f %+6.2f %+6.2f",
                  (int16_t)(b[0] << 8 | b[1]) * 0.0078125f,
                  (int16_t)(b[2] << 8 | b[3]) * 0.0078125f,
                  (int16_t)(b[4] << 8 | b[5]) * 0.0078125f);
  } else Serial.print(" | FXAS: помилка");
  Serial.printf(" | GPS байт=%lu рядків=%lu\n", (unsigned long)gpsBytes, (unsigned long)gpsLines);

  static uint32_t tg = 0;
  if (millis() - tg > 3000) {
    tg = millis();
    if (lastGga.length()) Serial.println("  " + lastGga);
    if (lastRmc.length()) Serial.println("  " + lastRmc);
  }
}
