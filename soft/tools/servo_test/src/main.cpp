// Тест серво з пульта ELRS.
// Сигнал серво тільки на GPIO 4. GPIO 5 (там драйвер мотора) тримається в LOW - мотор не крутиться.
// Серво йде за CH1 (правий стік X), хід SERVO_MIN_US..SERVO_MAX_US. Немає пульта -> центр.
// Монітор 115200: "w" + Enter - повний хід туди-назад без пульта, "c" + Enter - центр.
// ELRS: TX приймача -> GPIO 18, RX приймача -> GPIO 17, CRSF 420000.
// Живлення серво - окремо (BEC/батарея 5-6 В), GND серво спільний з ESP.
#include <Arduino.h>
#include <ESP32Servo.h>

constexpr int SERVO_PIN = 4;
constexpr int DRIVER_PIN = 5;   // драйвер мотора: тримаємо LOW
constexpr int CRSF_RX_PIN = 18, CRSF_TX_PIN = 17;
constexpr int CH_STEER = 1;
constexpr int SERVO_MIN_US = 1100, SERVO_CENTER_US = 1500, SERVO_MAX_US = 1900;
constexpr int CRSF_MIN = 172, CRSF_MID = 992, CRSF_MAX = 1811;
constexpr uint32_t FAILSAFE_MS = 500;

Servo servo;
uint16_t channels[16];
uint32_t lastFrameMs = 0, frames = 0;
bool gotFrame = false;
uint32_t sweepUntil = 0;

uint8_t crc8(const uint8_t *d, uint8_t len) {
  uint8_t crc = 0;
  while (len--) { crc ^= *d++; for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1); }
  return crc;
}

void readCrsf() {
  static uint8_t buf[64], pos = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (pos == 0) { if (b == 0xC8 || b == 0xEE || b == 0xEA || b == 0xEC) buf[pos++] = b; continue; }
    if (pos == 1) { if (b < 2 || b > 62) { pos = 0; continue; } buf[pos++] = b; continue; }
    buf[pos++] = b;
    uint8_t len = buf[1] + 2;
    if (pos < len) continue;
    if (crc8(&buf[2], buf[1] - 1) == buf[len - 1] && buf[2] == 0x16 && buf[1] == 24) {
      uint32_t acc = 0; int bits = 0, idx = 0;
      for (int i = 0; i < 22; i++) {
        acc |= (uint32_t)buf[3 + i] << bits; bits += 8;
        while (bits >= 11 && idx < 16) { channels[idx++] = acc & 0x7FF; acc >>= 11; bits -= 11; }
      }
      lastFrameMs = millis(); gotFrame = true; frames++;
    }
    pos = 0;
  }
}

bool linkOk() { return gotFrame && millis() - lastFrameMs < FAILSAFE_MS; }

int stickToUs(int v) {
  v = constrain(v, CRSF_MIN, CRSF_MAX);
  if (v < CRSF_MID) return map(v, CRSF_MIN, CRSF_MID, SERVO_MIN_US, SERVO_CENTER_US);
  return map(v, CRSF_MID, CRSF_MAX, SERVO_CENTER_US, SERVO_MAX_US);
}

void setup() {
  Serial.begin(115200);
  for (auto &c : channels) c = CRSF_MID;
  pinMode(DRIVER_PIN, OUTPUT); digitalWrite(DRIVER_PIN, LOW);
  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, 1000, 2000);
  servo.writeMicroseconds(SERVO_CENTER_US);
  Serial1.begin(420000, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);
  delay(1500);
  Serial.println(F("\n=== Тест серво: GPIO 4 (GPIO 5 = LOW), кермо CH1. 'w'+Enter - прогін, 'c'+Enter - центр ==="));
}

void loop() {
  readCrsf();
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'w') { sweepUntil = millis() + 6000; Serial.println(F("Прогін серво 6 с")); }
    if (c == 'c') { sweepUntil = 0; Serial.println(F("Центр")); }
  }

  int us;
  const char *src;
  if (millis() < sweepUntil) {                       // повний хід туди-назад за 3 с
    float ph = (millis() % 3000) / 3000.0f;
    float k = ph < 0.5f ? ph * 2 : 2 - ph * 2;
    us = SERVO_MIN_US + (int)(k * (SERVO_MAX_US - SERVO_MIN_US));
    src = "ПРОГІН";
  } else if (linkOk()) {
    us = stickToUs(channels[CH_STEER - 1]);
    src = "ПУЛЬТ ";
  } else {
    us = SERVO_CENTER_US;
    src = "ЦЕНТР (нема пульта)";
  }
  servo.writeMicroseconds(us);

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 200) {
    lastPrint = millis();
    Serial.printf("link:%s | кермо CH1=%4u | серво %4d мкс | %s | frames=%lu\n",
                  linkOk() ? "OK  " : "LOST", channels[CH_STEER - 1], us, src, (unsigned long)frames);
  }
}
