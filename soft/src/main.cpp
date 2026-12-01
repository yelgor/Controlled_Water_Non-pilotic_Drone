// Катер з двома моторами: керування різницею тяги (diff thrust). Перший тестовий варіант.
//
// Залізо:
//   ESC лівого мотора  -> GPIO 4   (Skywalker 40A V2, тільки вперед, PWM 1000..2000 мкс)
//   ESC правого мотора -> GPIO 5
//   ELRS приймач TX    -> GPIO 18 (ESP отримує), RX -> GPIO 17. CRSF 420000.
//   GND ESC, приймача й ESP32 - спільний.
//   IMU і GPS немає - курс тримаємо вручну через TRIM.
//
// Як керуємо:
//   CH3 (лівий стік, газ)   -> загальна тяга обох моторів.
//   CH1 (правий стік, X)    -> поворот: один мотор сильніше, інший слабше.
//                              Різниця тяги створює момент, і катер повертає.
//   Без газу мотори стоять навіть при відхиленому кермі.
//
// TRIM (щоб плив прямо): мотори й пропелери ніколи не однакові, тож при однаковому
// сигналі катер трохи заносить убік. TRIM послаблює сильніший мотор:
//   trim > 0 -> правий мотор слабше  -> катер довертає вправо
//   trim < 0 -> лівий мотор слабше   -> катер довертає вліво
//   Отже: при кермі по центру катер ЗАНОСИТЬ ВЛІВО -> натисни ']' кілька разів,
//         заносить ВПРАВО -> '['.
// Значення зберігається у flash командою 's' і переживає перезавантаження.
//
// Команди монітора порту (115200):
//   [ / ]   trim -1% / +1%        0  trim = 0
//   l / L   мін. оберти лівого -5 / +5 мкс    r / R  те саме для правого
//   s       зберегти trim і мін. оберти        ?  допомога
//   1 / 2   тест лівого / правого мотора: 1.5 с на малих обертах
//           (тільки коли мотори не заармлені з пульта)

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <Wire.h>

// ===================== НАЛАШТУВАННЯ =====================
constexpr int LEFT_PIN    = 4;
constexpr int RIGHT_PIN   = 5;
constexpr int CRSF_RX_PIN = 18;    // сюди йде TX приймача
constexpr int CRSF_TX_PIN = 17;    // сюди йде RX приймача
constexpr int IMU_SDA_PIN = 9;     // IMU FXOS8700 (0x1F) + FXAS21002 (0x21)
constexpr int IMU_SCL_PIN = 8;
constexpr int GPS_RX_PIN  = 16;    // сюди йде TX GPS (2026-12-01, програмно - дроти не міняли)
constexpr int GPS_TX_PIN  = 15;    // сюди йде RX GPS; 9600 бод, модуль шле $GN... (мульти-GNSS)

// --- Канали пульта (нумерація як на пульті, з 1) ---
constexpr int  CH_STEER = 1;       // правий стік X
constexpr int  CH_THR   = 3;       // лівий стік Y
constexpr bool STEER_REVERSE = true;    // true, якщо катер повертає не в той бік

// --- ESC ---
constexpr int MOTOR_STOP_US = 1000;
constexpr int MOTOR_MAX_US  = 1500;     // ліміт для тестів (~50 %), далі можна до 2000
constexpr int MOTOR_TEST_ABOVE_MIN_US = 20;  // тест '1'/'2': трохи вище мінімальних обертів мотора
// Мінімальні оберти: з якого сигналу мотор упевнено крутиться (виміряно 2026-11-29:
// правий стартує з ~1068, лівий з ~1155 - лівий вал у дейдвуді йде туге).
// Будь-яка тяга > 0 починається з цієї точки, тож немає мертвої зони й запізнення.
constexpr int MOTOR_MIN_L_DEFAULT = 1160;
constexpr int MOTOR_MIN_R_DEFAULT = 1075;
constexpr float MOTOR_SLEW_PER_S = 1.5f; // наскільки швидко росте тяга (частка 0..1 за секунду)

// --- Змішування ---
constexpr float TURN_GAIN     = 0.5f;   // скільки тяги перекидає повне кермо (0.5 = ±50 %)
constexpr int   THR_DEADBAND  = 30;     // мертва зона газу знизу (одиниці CRSF)
constexpr int   STEER_DEADBAND = 20;    // мертва зона керма біля центру
constexpr float TRIM_LIMIT    = 0.30f;  // trim не більше ±30 %

// --- Безпека ---
constexpr int      ARM_BELOW   = 300;   // заармитись можна тільки з газом нижче цього
constexpr uint32_t FAILSAFE_MS = 500;   // немає кадрів довше - стоп
constexpr uint32_t ESC_INIT_MS = 3000;  // скільки тримати 1000 мкс після старту (ESC пищить і армиться)
// ========================================================

constexpr uint32_t CRSF_BAUD = 420000;
constexpr uint8_t  CRSF_TYPE_RC_CHANNELS = 0x16;
constexpr int      CRSF_MIN = 172, CRSF_MID = 992, CRSF_MAX = 1811;

Servo escL, escR;
Preferences prefs;
HardwareSerial &crsfSerial = Serial1;

uint16_t channels[16];
uint32_t lastFrameMs = 0, frameCount = 0, crcErrors = 0;
bool gotFrame = false;

float trim = 0.0f;              // >0: правий слабше, <0: лівий слабше
int   minL = MOTOR_MIN_L_DEFAULT, minR = MOTOR_MIN_R_DEFAULT;
bool  armed = false;
float outL = 0, outR = 0;       // поточна тяга 0..1 (після плавного розгону)
uint32_t testUntil = 0;         // тест одного мотора
int      testMotor = 0;         // 0 - немає, 1 - лівий, 2 - правий
uint32_t lastLoopUs = 0, lastPrintMs = 0;

// ---------------- CRSF ----------------
uint8_t crc8(const uint8_t *d, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    crc ^= *d++;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : (crc << 1);
  }
  return crc;
}

void unpackChannels(const uint8_t *p) {
  uint32_t acc = 0;
  int bits = 0, idx = 0;
  for (int i = 0; i < 22; i++) {
    acc |= (uint32_t)p[i] << bits;
    bits += 8;
    while (bits >= 11 && idx < 16) {
      channels[idx++] = acc & 0x7FF;
      acc >>= 11;
      bits -= 11;
    }
  }
}

void readCrsf() {
  static uint8_t buf[64];
  static uint8_t pos = 0;
  while (crsfSerial.available()) {
    uint8_t b = crsfSerial.read();
    if (pos == 0) { if (b == 0xC8 || b == 0xEE || b == 0xEA || b == 0xEC) buf[pos++] = b; continue; }
    if (pos == 1) { if (b < 2 || b > 62) { pos = 0; continue; } buf[pos++] = b; continue; }
    buf[pos++] = b;
    uint8_t frameLen = buf[1] + 2;
    if (pos < frameLen) continue;
    if (crc8(&buf[2], buf[1] - 1) == buf[frameLen - 1]) {
      if (buf[2] == CRSF_TYPE_RC_CHANNELS && buf[1] == 24) {
        unpackChannels(&buf[3]);
        lastFrameMs = millis();
        gotFrame = true;
        frameCount++;
      }
    } else {
      crcErrors++;
    }
    pos = 0;
  }
}

bool linkOk() { return gotFrame && millis() - lastFrameMs < FAILSAFE_MS; }

// ---------------- IMU (поки тільки показуємо, в керування не втручається) ----------------
constexpr uint8_t FXOS = 0x1F, FXAS = 0x21;
bool  imuOk = false;              // IMU відповідає
int   imuFails = 0;                // помилок підряд
uint32_t imuRetryMs = 0;           // коли пробувати перепідключитись
float gyroBiasZ = 0, gz = 0, yawDeg = 0, magHeading = 0, ax = 0, ay = 0, az = 0;
uint32_t lastImuUs = 0;

void imuWrite(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v); Wire.endTransmission();
}
bool imuRead(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
int16_t be16(const uint8_t *p) { return (int16_t)(p[0] << 8 | p[1]); }

bool readGyroZ(float &dps) {
  uint8_t b[6];
  if (!imuRead(FXAS, 0x01, b, 6)) return false;
  dps = be16(&b[4]) * 0.0078125f;               // ±250 °/с
  return true;
}

// Ініціалізація IMU. calibrate=true - ще й міряти зміщення гіро (тільки на старті, катер нерухомий).
bool imuInit(bool calibrate) {
  uint8_t id1 = 0, id2 = 0;
  imuRead(FXOS, 0x0D, &id1, 1);
  imuRead(FXAS, 0x0C, &id2, 1);
  imuOk = (id1 == 0xC7 && id2 == 0xD7);
  imuFails = 0;
  if (!imuOk) return false;
  // FXOS: standby, акселерометр + компас (hybrid), ±2g, active
  imuWrite(FXOS, 0x2A, 0x00); imuWrite(FXOS, 0x5B, 0x1F); imuWrite(FXOS, 0x5C, 0x20);
  imuWrite(FXOS, 0x0E, 0x00); imuWrite(FXOS, 0x2A, 0x0D);
  // FXAS: standby, ±250 °/с, active 100 Гц
  imuWrite(FXAS, 0x13, 0x00); imuWrite(FXAS, 0x0D, 0x03); imuWrite(FXAS, 0x13, 0x0E);
  delay(100);
  lastImuUs = micros();
  if (!calibrate) return true;
  // зміщення нуля гіроскопа: 1 с, катер має стояти нерухомо
  float sum = 0; int n = 0;
  for (uint32_t t = millis(); millis() - t < 1000; delay(10)) { float v; if (readGyroZ(v)) { sum += v; n++; } }
  gyroBiasZ = n ? sum / n : 0;
  Serial.printf("IMU OK, зміщення гіро Z = %+.2f °/с (%d вимірів)\n", gyroBiasZ, n);
  lastImuUs = micros();
  return true;
}

void imuBegin() {
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
  Wire.setTimeOut(5);
  if (!imuInit(true)) Serial.println(F("IMU не знайдено - мотори працюють і без нього, пробую перепідключитись раз на секунду"));
}

void imuUpdate() {
  if (!imuOk) {                                          // зв'язку немає: пробуємо раз на секунду
    if (millis() - imuRetryMs > 1000) {
      imuRetryMs = millis();
      if (imuInit(false)) Serial.println(F("IMU знову на зв'язку"));
    }
    return;
  }
  if (micros() - lastImuUs < 10000) return;             // 100 Гц
  float dt = (micros() - lastImuUs) / 1e6f;
  lastImuUs = micros();
  float v;
  bool ok = readGyroZ(v);
  if (!ok && ++imuFails >= 10) {                         // 10 помилок підряд = 0.1 с без даних
    imuOk = false; gz = 0;
    Serial.println(F("IMU не відповідає (перевір дроти SDA/SCL/живлення)"));
    return;
  }
  if (ok) {
    imuFails = 0;
    gz = v - gyroBiasZ;
    yawDeg += gz * dt;                                   // кут повороту від старту
    if (yawDeg > 180) yawDeg -= 360;
    if (yawDeg < -180) yawDeg += 360;
  }
  uint8_t b[12];
  if (imuRead(FXOS, 0x01, b, 12)) {                      // accel X/Y/Z + mag X/Y/Z
    ax = (be16(&b[0]) >> 2) * 0.000244f;
    ay = (be16(&b[2]) >> 2) * 0.000244f;
    az = (be16(&b[4]) >> 2) * 0.000244f;
    float mx = be16(&b[6]) * 0.1f, my = be16(&b[8]) * 0.1f;
    magHeading = atan2f(my, mx) * 57.2958f;              // без калібрування - грубо
    if (magHeading < 0) magHeading += 360;
  }
}

// ---------------- Змішування ----------------
// Газ 0..1 і кермо -1..1 -> тяга лівого й правого мотора 0..1.
void mix(float thr, float steer, float &l, float &r) {
  if (thr <= 0.0f) { l = r = 0.0f; return; }   // без газу - стоїмо

  float d = steer * TURN_GAIN;
  l = thr + d;           // кермо вправо -> лівий сильніше -> катер повертає вправо
  r = thr - d;

  // Якщо один мотор просить більше 100 %, опускаємо обидва, щоб різниця (поворот) збереглась.
  float over = max(l, r) - 1.0f;
  if (over > 0) { l -= over; r -= over; }
  l = constrain(l, 0.0f, 1.0f);
  r = constrain(r, 0.0f, 1.0f);

  // TRIM: послаблюємо сильніший мотор, щоб при кермі по центру катер плив прямо.
  if (trim > 0) r *= 1.0f - trim;
  else          l *= 1.0f + trim;
}

float stickThrottle() {
  int t = channels[CH_THR - 1];
  if (t <= CRSF_MIN + THR_DEADBAND) return 0.0f;
  return constrain((t - (CRSF_MIN + THR_DEADBAND)) / float(CRSF_MAX - CRSF_MIN - THR_DEADBAND), 0.0f, 1.0f);
}

float stickSteer() {
  int s = channels[CH_STEER - 1] - CRSF_MID;
  if (abs(s) < STEER_DEADBAND) return 0.0f;
  float v = constrain(s / float(CRSF_MAX - CRSF_MID), -1.0f, 1.0f);
  return STEER_REVERSE ? -v : v;
}

// Тяга 0..1 -> мкс: 0 = стоп, далі від мінімальних обертів мотора до MOTOR_MAX_US.
int toUs(float v, int minUs) {
  if (v <= 0.0f) return MOTOR_STOP_US;
  return minUs + (int)(v * (MOTOR_MAX_US - minUs) + 0.5f);
}

// ---------------- Команди з монітора ----------------
void printHelp() {
  Serial.println(F("\n--- Команди ---"));
  Serial.println(F("[ / ]  trim -1% / +1%   |  0  trim = 0   |  s  зберегти trim і мін. оберти"));
  Serial.println(F("l / L  мін. оберти лівого -5/+5 мкс   |  r / R  те саме для правого"));
  Serial.println(F("1 / 2  тест лівого / правого мотора (1.5 с, малі оберти)   |  z  обнулити кут   |  ?  допомога"));
  Serial.println(F("Катер заносить ВЛІВО -> ']'   заносить ВПРАВО -> '['"));
  Serial.println(F("Команди виконуються після Enter (можна кілька: ']]]' + Enter)."));
}

// Команди виконуються тільки після Enter (кінець рядка). Рядки, що починаються з "AT",
// ігноруємо: ModemManager у Linux шле такі команди (ATE0, AT+CGMR...) у кожен новий
// USB-порт, і без цього фільтра вони скидали trim ('0') і міняли мін. оберти ('r'/'R').
void runCommand(char c);

void handleSerial() {
  static char line[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') {
      if (len < sizeof(line) - 1) line[len++] = ch;
      continue;
    }
    line[len] = 0;
    bool modemProbe = len >= 2 && (line[0] == 'A' || line[0] == 'a') && (line[1] == 'T' || line[1] == 't');
    if (!modemProbe) for (uint8_t i = 0; i < len; i++) runCommand(line[i]);
    len = 0;
  }
}

void runCommand(char c) {
  {
    switch (c) {
      case '[': trim = max(trim - 0.01f, -TRIM_LIMIT); break;
      case ']': trim = min(trim + 0.01f,  TRIM_LIMIT); break;
      case '0': trim = 0; break;
      case 'l': case 'L': case 'r': case 'R': {
        int &m = (c == 'l' || c == 'L') ? minL : minR;
        m = constrain(m + ((c == 'L' || c == 'R') ? 5 : -5), MOTOR_STOP_US, MOTOR_MAX_US - 50);
        Serial.printf("мін. оберти: лівий %d, правий %d мкс\n", minL, minR);
        return;
      }
      case 's':
        prefs.putFloat("trim", trim); prefs.putInt("minL", minL); prefs.putInt("minR", minR);
        Serial.println(F("trim і мін. оберти збережено"));
        return;
      case '1': case '2':
        if (armed) { Serial.println(F("Тест тільки коли мотори не заармлені з пульта")); return; }
        testMotor = c - '0';
        testUntil = millis() + 1500;
        Serial.printf("Тест %s мотора\n", testMotor == 1 ? "ЛІВОГО (GPIO 4)" : "ПРАВОГО (GPIO 5)");
        return;
      case 'z': yawDeg = 0; Serial.println(F("кут повороту обнулено")); return;
      case '?': printHelp(); return;
      default: return;
    }
    Serial.printf("trim = %+d%% (%s)\n", (int)lroundf(trim * 100),
                  trim > 0 ? "правий слабше" : trim < 0 ? "лівий слабше" : "рівно");
  }
}

// ---------------- Основне ----------------
void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 16; i++) channels[i] = CRSF_MID;
  channels[CH_THR - 1] = CRSF_MIN;          // газ внизу до першого кадру

  ESP32PWM::allocateTimer(0);
  escL.setPeriodHertz(50);
  escR.setPeriodHertz(50);
  escL.attach(LEFT_PIN, MOTOR_STOP_US, 2000);
  escR.attach(RIGHT_PIN, MOTOR_STOP_US, 2000);
  escL.writeMicroseconds(MOTOR_STOP_US);   // ESC армиться, лише коли бачить "стоп" після ввімкнення
  escR.writeMicroseconds(MOTOR_STOP_US);

  prefs.begin("kater", false);
  trim = constrain(prefs.getFloat("trim", 0.0f), -TRIM_LIMIT, TRIM_LIMIT);
  minL = constrain(prefs.getInt("minL", MOTOR_MIN_L_DEFAULT), MOTOR_STOP_US, MOTOR_MAX_US - 50);
  minR = constrain(prefs.getInt("minR", MOTOR_MIN_R_DEFAULT), MOTOR_STOP_US, MOTOR_MAX_US - 50);

  crsfSerial.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);
  delay(300);
  imuBegin();

  Serial.println(F("\n=== Катер: 2 мотори, керування різницею тяги ==="));
  Serial.printf("Лівий GPIO %d, правий GPIO %d, газ CH%d, кермо CH%d\n", LEFT_PIN, RIGHT_PIN, CH_THR, CH_STEER);
  Serial.printf("Ліміт газу %d мкс, поворот ±%d%%, trim %+d%%, мін. оберти L=%d R=%d мкс\n",
                MOTOR_MAX_US, (int)(TURN_GAIN * 100), (int)lroundf(trim * 100), minL, minR);
  Serial.println(F("Мотори армляться, коли є пульт і газ опущений вниз."));
  printHelp();
  lastLoopUs = micros();
}

void loop() {
  readCrsf();
  handleSerial();
  imuUpdate();

  uint32_t now = millis();
  float dt = (micros() - lastLoopUs) / 1e6f;
  lastLoopUs = micros();
  if (dt > 0.1f) dt = 0.1f;

  // --- безпека: арм/дізарм ---
  bool escReady = now > ESC_INIT_MS;
  if (!linkOk() || !escReady) armed = false;
  else if (!armed && channels[CH_THR - 1] <= ARM_BELOW) armed = true;

  // --- що хоче пілот ---
  float wantL = 0, wantR = 0;
  if (armed) mix(stickThrottle(), stickSteer(), wantL, wantR);

  // --- плавний розгін, зупинка миттєва ---
  float step = MOTOR_SLEW_PER_S * dt;
  outL = (wantL < outL) ? wantL : min(wantL, outL + step);
  outR = (wantR < outR) ? wantR : min(wantR, outR + step);

  int usL = toUs(outL, minL), usR = toUs(outR, minR);

  // --- тест одного мотора з монітора ---
  if (testMotor && (armed || !escReady || now > testUntil)) testMotor = 0;
  if (testMotor == 1) usL = minL + MOTOR_TEST_ABOVE_MIN_US;
  if (testMotor == 2) usR = minR + MOTOR_TEST_ABOVE_MIN_US;

  escL.writeMicroseconds(usL);
  escR.writeMicroseconds(usR);

  // --- статус 5 разів на секунду ---
  if (now - lastPrintMs >= 200) {
    lastPrintMs = now;
    Serial.printf("link:%s %s | газ CH%d=%4u кермо CH%d=%4u | L=%4d R=%4d мкс | trim %+d%% | "
                  "IMU%s: поворот %+6.1f°/с кут %+5.0f° компас %3.0f° нахил x%+.2f y%+.2f | frames=%lu crcErr=%lu\n",
                  linkOk() ? "OK  " : "LOST", !escReady ? "INIT" : armed ? "ARM " : "SAFE",
                  CH_THR, channels[CH_THR - 1], CH_STEER, channels[CH_STEER - 1],
                  usL, usR, (int)lroundf(trim * 100),
                  imuOk ? "" : " НЕМАЄ ЗВ'ЯЗКУ", gz, yawDeg, magHeading, ax, ay,
                  (unsigned long)frameCount, (unsigned long)crcErrors);
  }
}
