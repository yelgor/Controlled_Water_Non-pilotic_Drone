// Катер з двома моторами: керування різницею тяги (diff thrust). Перший тестовий варіант.
//
// Залізо:
//   ESC лівого мотора  -> GPIO 4   (Skywalker 40A V2, тільки вперед, PWM 1000..2000 мкс)
//   ESC правого мотора -> GPIO 5   (2026-12-11 перевірено кермом: стік вправо -> сильніше GPIO 4 -> катер вправо)
//   ELRS приймач TX    -> GPIO 18 (ESP отримує), RX -> GPIO 17. CRSF 420000.
//   GND ESC, приймача й ESP32 - спільний.
//   IMU ICM-20948 (I2C 0x68 або 0x69 - пробуємо обидві; SDA GPIO 9, SCL GPIO 8, NCS -> 3V3, AD0 -> GND).
//   Курс з IMU потрібен для утримання курсу, розвороту і повернення. Без IMU мотори працюють
//   як і раніше (ручне керування). GPS не використовується.
//
// IMU:
//   На старті 2 с калібрується гіро - катер має СТОЯТИ нерухомо (команда 'g' - повторити).
//   Компас: 'm' - почати калібрування, повільно обертай катер по колу (і нахиляй), 'm' - закінчити.
//   Курс рахує фільтр Калмана (стани: курс і зміщення гіро): гіро + компас, стрибки компаса
//   більше 3σ (від струмів моторів) відкидаються. Комплементарний фільтр рахується у фоні ('f' - перемкнути).
//   Перевірка: повертаєш катер ВПРАВО (за годинниковою, якщо дивитись зверху) - курс має РОСТИ.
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
// ПОВЕРНЕННЯ ПО СТІКАХ (CH6, 3-позиційний тумблер):
//   ВНИЗУ   - звичайне керування + ЗАПИС: 20 разів на секунду пишемо газ і кермо.
//   СЕРЕДИНА- звичайне керування, запис НА ПАУЗІ: тут вручну розвертаємо катер на 180°.
//   ВГОРУ   - ПОВЕРНЕННЯ: запис програється задом наперед. Газ той самий, а кермує PID: на кожному
//             відрізку тримає курс, протилежний записаному (+180°) - течія й неточний розворот
//             виправляються. Без IMU - по-старому, дзеркальним кермом
//             (їхали вправо -> назад іде вліво), газ той самий, час той самий.
//   Запис - це стек: повернення "з'їдає" його з кінця. Перервав повернення (тумблер вниз),
//   поїздив - нові рухи допишуться, і наступне повернення програє їх теж.
//   Стоянка без газу не пишеться. Під час повернення кермо стіком більше ніж на 50 %
//   - повернення скасовується (ручне керування, доки тумблер не опустиш і не піднімеш знову).
//   Втрата зв'язку = стоп, як і раніше. Течія й вітер не враховуються - це грубо.
//
// Команди монітора порту (115200):
//   [ / ]   trim -1% / +1%        0  trim = 0
//   l / L   мін. оберти лівого -5 / +5 мкс    r / R  те саме для правого
//   s       зберегти trim і мін. оберти        ?  допомога
//   1 / 2   тест лівого / правого мотора: 1.5 с на малих обертах
//           (тільки коли мотори не заармлені з пульта)
//   c       стерти запис маршруту
//   g       перекалібрувати гіро (катер нерухомо, мотори не заармлені)
//   m       калібрування компаса: старт / стоп і збереження
//   p / P   Kp утримання курсу -/+    i / I  Ki -/+    d / D  Kd -/+   (зберегти - 's')
//   log list | log dump N | log clear   - логи заїздів (качати: python3 tools/get_log.py)
//
// УТРИМАННЯ КУРСУ (HOLD) - працює завжди, перемикач не потрібен (HOLD_ALWAYS):
//   Кермо стіком по центру - катер сам тримає курс (PID по курсу IMU -> різниця тяги моторів).
//   Повів стіком - керуєш вручну; відпустив - катер тримає новий курс, на якому відпустив.
//   Працює тільки з газом; без IMU - звичайне ручне керування. Під час ПОВЕРНЕННЯ (CH6) не діє.
//
// АВТО-РОЗВОРОТ на 180° (тумблер CH_TURN, лівий бік пульта): клацнув ВГОРУ - катер на газі TURN_THR
//   одним мотором розвертається вправо на 180° (рахує по гіро), доводить курс PID-ом і зупиняється.
//   Під час розвороту маршрут не пишеться. Скасувати: тумблер вниз або кермо стіком більше 50 %.
//   Наступний розворот - тумблер вниз і знову вгору. Команда 'k' - показати всі канали пульта.
//
// ЛОГИ: на кожен ARM новий файл /logNNN.csv у flash, 10 разів на секунду
//   (час, режим, газ, кермо, курс, заданий курс, компас, швидкість повороту, складові PID, мотори).

#include <Arduino.h>
#include <ESP32Servo.h>
#include <Preferences.h>
#include <Wire.h>
#include <LittleFS.h>

// ===================== НАЛАШТУВАННЯ =====================
constexpr int LEFT_PIN    = 4;
constexpr int RIGHT_PIN   = 5;
constexpr int CRSF_RX_PIN = 18;    // сюди йде TX приймача
constexpr int CRSF_TX_PIN = 17;    // сюди йде RX приймача

// --- Канали пульта (нумерація як на пульті, з 1) ---
constexpr int  CH_STEER = 1;       // правий стік X
constexpr int  CH_THR   = 3;       // лівий стік Y
constexpr int  CH_RETURN = 6;      // 3-позиційний тумблер: вниз запис, середина пауза, вгору повернення
constexpr bool STEER_REVERSE = false;    // true, якщо катер повертає не в той бік

// --- Повернення по стіках ---
constexpr uint32_t REC_PERIOD_MS = 50;        // 20 записів на секунду
constexpr int      REC_MAX = 24000;           // 24000 * 50 мс = 20 хв руху з газом (96 КБ RAM)
constexpr int      SWITCH_BAND = 300;         // |CH - 992| < 300 -> середина тумблера
constexpr float    RETURN_ABORT_STEER = 0.5f; // кермо стіком більше 50 % під час повернення -> скасувати

// --- ESC ---
constexpr int MOTOR_STOP_US = 1000;
constexpr int MOTOR_MAX_US  = 1500;     // ліміт для тестів (~50 %), далі можна до 2000
constexpr int MOTOR_TEST_ABOVE_MIN_US = 20;  // тест '1'/'2': трохи вище мінімальних обертів мотора
// Мінімальні оберти: з якого сигналу мотор упевнено крутиться (виміряно 2026-11-29:
// правий стартує з ~1068, лівий з ~1155 - лівий вал у дейдвуді йде туге).
// Будь-яка тяга > 0 починається з цієї точки, тож немає мертвої зони й запізнення.
constexpr int MOTOR_MIN_L_DEFAULT = 1175;  // 2026-12-11: GPIO 4
constexpr int MOTOR_MIN_R_DEFAULT = 1180;  // 2026-12-11: GPIO 5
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

// --- IMU ICM-20948 ---
constexpr int      IMU_SDA_PIN = 9;
constexpr int      IMU_SCL_PIN = 8;
constexpr uint32_t IMU_PERIOD_US = 10000;  // 100 Гц
constexpr float    YAW_SIGN = -1.0f;       // гіро Z додатне проти годинникової -> мінус, щоб курс ріс при повороті вправо
constexpr float    MAG_SIGN = 1.0f;        // -1, якщо курс компаса крутиться не в той бік, що курс гіро
constexpr float    MAG_TAU_S = 2.0f;       // комплементарний фільтр: за скільки секунд компас підтягує курс гіро
// Фільтр Калмана курсу: стан = [курс, залишкове зміщення гіро]. Кермує ним, якщо useKalman (команда 'f').
constexpr float    KF_Q_HDG  = 0.05f;      // °²/с - наскільки гіро «пливе» за секунду (шум + вібрація)
constexpr float    KF_Q_BIAS = 1e-4f;      // (°/с)²/с - наскільки повільно може повзти зміщення гіро
constexpr float    KF_R_MAG  = 25.0f;      // °² - шум компаса (5°)
constexpr float    KF_GATE   = 3.0f;       // компас далі за 3 сигми від очікуваного - відкидаємо (перешкоди моторів)
constexpr uint32_t KF_REJECT_RESET_MS = 5000;  // компас відкидається довше 5 с поспіль - віримо йому заново
constexpr uint32_t GYRO_CAL_MS = 2000;     // скільки міряти зміщення гіро
constexpr float    GYRO_STILL_DPS = 0.5f;  // розкид гіро, при якому катер вважається нерухомим
constexpr float    MAG_CAL_MIN_RANGE = 25; // мкТл: менший розмах X/Y - катер не провернули повністю
constexpr uint32_t MAG_CAL_MS = 60000;     // калібрування компаса само закінчується й зберігається через 60 с

// --- Утримання курсу (HOLD) ---
constexpr bool  HOLD_ALWAYS = true;        // true - курс тримається завжди, коли кермо по центру; false - тільки з тумблером CH_HOLD
constexpr int   CH_HOLD = 8;               // 2-позиційний тумблер, вгору = тримати курс (якщо HOLD_ALWAYS = false)
constexpr float HOLD_STICK = 0.05f;        // кермо стіком більше 5 % -> ручне керування
constexpr float HOLD_MIN_THR = 0.05f;      // нижче цього газу інтеграл не накопичується
constexpr float HOLD_I_LIMIT = 0.5f;       // інтеграл не більше половини повного керма
constexpr float KP_DEFAULT = 0.020f;       // керма на 1° помилки: 30° -> 60 % керма
constexpr float KI_DEFAULT = 0.008f;       // вчить різницю моторів (правий слабший) за 2-3 с; не скидається - працює як авто-trim
constexpr float KD_DEFAULT = 0.005f;       // гальмує поворот: 40 °/с -> -20 % керма

// --- Логи ---
constexpr uint32_t LOG_PERIOD_MS = 100;    // 10 рядків на секунду

// --- Авто-розворот на 180° ---
constexpr int      CH_TURN = 5;            // лівий тумблер (знайдено 2026-12-11: вниз 191, вгору 1792); 0 = вимкнено
constexpr float    TURN_THR = 0.22f;       // газ під час розвороту (0.30 було забагато)
constexpr float    TURN_DIR = 1.0f;        // +1 - розвертаємось вправо, -1 - вліво
constexpr float    TURN_LEAD = 40.0f;      // за скільки градусів до кінця перестати крутити на повну (інерція)
constexpr uint32_t TURN_TIMEOUT_MS = 15000;
constexpr float    RTH_WAIT_DEG = 45.0f;   // повернення: більше за цю помилку курсу - маршрут на паузі, доки довернеться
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

// ---------------- IMU ICM-20948 + компас AK09916 ----------------
uint8_t  imuAddr = 0;
bool     imuOk = false, magOk = false;
int      imuFails = 0;
uint32_t imuRetryMs = 0, lastImuUs = 0;
float    gyroBias[3] = {0, 0, 0};
float    yawRate = 0;                       // °/с, + = поворот вправо
float    hdgGyro = 0, hdgMag = NAN, hdg = 0; // курс: тільки гіро / тільки компас / об'єднаний
bool     hdgInit = false;
float    hdgCf = 0;                         // курс з комплементарного фільтра
bool     useKalman = true;
float    kfHdg = 0, kfBias = 0;             // Калман: курс і залишкове зміщення гіро (°/с)
float    kfP[2][2] = {{1000, 0}, {0, 1}};   // невизначеність: курс поки невідомий
bool     kfInit = false;
uint32_t kfRejected = 0, kfRejectSinceMs = 0;
float    magOff[3] = {0, 0, 0}, magScale[2] = {1, 1};
bool     magCal = false;                    // компас відкалібрований
bool     magCalRunning = false;
uint32_t magCalStartMs = 0;
float    mMin[3], mMax[3];

void i2cWrite(uint8_t a, uint8_t r, uint8_t v) {
  Wire.beginTransmission(a); Wire.write(r); Wire.write(v); Wire.endTransmission();
}
bool i2cRead(uint8_t a, uint8_t r, uint8_t *b, uint8_t n) {
  Wire.beginTransmission(a); Wire.write(r);
  if (Wire.endTransmission(false)) return false;
  if (Wire.requestFrom(a, n) != n) return false;
  for (int i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
float wrap360(float a) { a = fmodf(a, 360.0f); return a < 0 ? a + 360.0f : a; }
float wrap180(float a) { a = wrap360(a); return a > 180.0f ? a - 360.0f : a; }

// Гіро (°/с) і акселерометр (g), осі чипа.
bool imuReadRaw(float g[3], float a[3]) {
  uint8_t b[12];
  if (!i2cRead(imuAddr, 0x2D, b, 12)) return false;   // ACCEL_XOUT_H..GYRO_ZOUT_L
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]) / 16384.0f;
    g[i] = (int16_t)(b[6 + 2 * i] << 8 | b[7 + 2 * i]) / 131.0f;
  }
  return true;
}

bool imuInit() {
  imuOk = magOk = false;
  imuAddr = 0;
  for (uint8_t a : {0x69, 0x68}) {
    uint8_t id = 0;
    i2cWrite(a, 0x7F, 0x00);                               // bank 0
    if (i2cRead(a, 0x00, &id, 1) && id == 0xEA) { imuAddr = a; break; }   // WHO_AM_I
  }
  if (!imuAddr) return false;
  i2cWrite(imuAddr, 0x06, 0x80); delay(50);               // скидання
  i2cWrite(imuAddr, 0x7F, 0x00);
  i2cWrite(imuAddr, 0x06, 0x01);                          // прокинутись, найкращий тактовий
  i2cWrite(imuAddr, 0x07, 0x00);                          // гіро й аксель увімкнені
  delay(20);
  i2cWrite(imuAddr, 0x7F, 0x20);                          // bank 2
  i2cWrite(imuAddr, 0x01, 0x19);                          // гіро ±250 °/с, фільтр ~51 Гц
  i2cWrite(imuAddr, 0x14, 0x19);                          // аксель ±2 g, фільтр ~50 Гц
  i2cWrite(imuAddr, 0x7F, 0x00);
  i2cWrite(imuAddr, 0x03, 0x00);                          // свій I2C master вимкнено
  i2cWrite(imuAddr, 0x0F, 0x02);                          // bypass: компас видно на 0x0C
  delay(10);
  uint8_t wia = 0;
  if (i2cRead(0x0C, 0x01, &wia, 1) && wia == 0x09) {
    i2cWrite(0x0C, 0x32, 0x01); delay(10);                // скидання компаса
    i2cWrite(0x0C, 0x31, 0x08);                           // безперервно, 100 Гц
    magOk = true;
  }
  imuOk = true;
  imuFails = 0;
  lastImuUs = micros();
  return true;
}

// Міряє зміщення гіро. true - катер стояв нерухомо.
bool gyroCalibrate() {
  float sum[3] = {0, 0, 0}, sum2[3] = {0, 0, 0};
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < GYRO_CAL_MS) {
    readCrsf();                                           // не губимо кадри пульта
    float g[3], a[3];
    if (imuReadRaw(g, a)) {
      for (int i = 0; i < 3; i++) { sum[i] += g[i]; sum2[i] += g[i] * g[i]; }
      n++;
    }
    delay(5);
  }
  if (n < 50) { Serial.println(F("Гіро: замало вимірів, IMU не відповідає")); return false; }
  float worst = 0;
  for (int i = 0; i < 3; i++) {
    float mean = sum[i] / n;
    worst = max(worst, sqrtf(max(0.0f, sum2[i] / n - mean * mean)));
  }
  bool still = worst < GYRO_STILL_DPS;
  if (still) for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / n;
  Serial.printf("Гіро: зміщення (%+.2f %+.2f %+.2f) °/с, розкид %.2f °/с, %d вимірів - %s\n",
                sum[0] / n, sum[1] / n, sum[2] / n, worst, n,
                still ? "OK" : "катер РУХАВСЯ, не зберіг (команда 'g' - ще раз)");
  hdgGyro = 0;
  lastImuUs = micros();
  return still;
}

void magCalStart() {
  for (int i = 0; i < 3; i++) { mMin[i] = 1e9f; mMax[i] = -1e9f; }
  magCalRunning = true;
  magCalStartMs = millis();
  Serial.println(F("Калібрування компаса: повільно повертай катер по колу 2-3 оберти (можна ще нахиляти)."));
  Serial.println(F("Тримай подалі від заліза. Саме закінчиться й збережеться через 60 с ('m' - закінчити раніше)."));
}

void magCalStop() {
  magCalRunning = false;
  float rx = mMax[0] - mMin[0], ry = mMax[1] - mMin[1];
  Serial.printf("Компас: розмах X %.0f, Y %.0f, Z %.0f мкТл\n", rx, ry, mMax[2] - mMin[2]);
  if (rx < MAG_CAL_MIN_RANGE || ry < MAG_CAL_MIN_RANGE) {
    Serial.println(F("Замалий розмах - катер не провернули повністю. Не зберіг, старе калібрування лишилось."));
    return;
  }
  for (int i = 0; i < 3; i++) magOff[i] = (mMax[i] + mMin[i]) / 2;
  float avg = (rx + ry) / 4;                              // середній радіус кола
  magScale[0] = avg / (rx / 2);
  magScale[1] = avg / (ry / 2);
  magCal = true;
  prefs.putFloat("mox", magOff[0]); prefs.putFloat("moy", magOff[1]); prefs.putFloat("moz", magOff[2]);
  prefs.putFloat("msx", magScale[0]); prefs.putFloat("msy", magScale[1]);
  prefs.putBool("magCal", true);
  hdgInit = false;                                        // курс заново візьметься з компаса
  Serial.printf("Компас відкалібровано і збережено: зміщення (%.1f %.1f %.1f), масштаб X %.2f Y %.2f\n",
                magOff[0], magOff[1], magOff[2], magScale[0], magScale[1]);
}

extern bool turning;                        // авто-розворот (нижче); вимикаємо, якщо IMU відпав

void imuUpdate() {
  if (magCalRunning && millis() - magCalStartMs > MAG_CAL_MS) magCalStop();   // працює і без USB
  if (!imuOk) {
    if (millis() > imuRetryMs) {
      imuRetryMs = millis() + 1000;
      if (imuInit()) Serial.println(F("IMU знову на зв'язку"));
    }
    return;
  }
  uint32_t nowUs = micros();
  if (nowUs - lastImuUs < IMU_PERIOD_US) return;
  float dt = (nowUs - lastImuUs) / 1e6f;
  lastImuUs = nowUs;
  if (dt > 0.1f) dt = 0.1f;

  float g[3], a[3];
  // Перевірка на «мертві» дані: у спокої й на ходу акселерометр бачить гравітацію ~1 g.
  // 2026-12-11 у басейні IMU віддавав самі нулі - курс «застиг», розворот крутив наосліп.
  bool readOk = imuReadRaw(g, a);
  if (readOk) {
    float aMag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (aMag < 0.3f || aMag > 3.0f) readOk = false;
  }
  if (!readOk) {
    if (++imuFails >= 10) {
      imuOk = false;
      imuRetryMs = millis() + 1000;
      turning = false;                      // без курсу розворот небезпечний
      Serial.println(F("IMU: немає даних (обрив I2C або самі нулі) - перевір дроти, пробую перепідключитись"));
    }
    return;
  }
  imuFails = 0;
  yawRate = YAW_SIGN * (g[2] - gyroBias[2]);
  hdgGyro = wrap360(hdgGyro + yawRate * dt);

  bool magNew = false;
  if (magOk) {
    uint8_t m[9];                                         // ST1, X, Y, Z (молодший байт першим), TMPS, ST2
    if (i2cRead(0x0C, 0x10, m, 9) && (m[0] & 0x01)) {
      float v[3];
      for (int i = 0; i < 3; i++) v[i] = (int16_t)(m[2 + 2 * i] << 8 | m[1 + 2 * i]) * 0.15f;   // мкТл
      if (magCalRunning)
        for (int i = 0; i < 3; i++) { mMin[i] = min(mMin[i], v[i]); mMax[i] = max(mMax[i], v[i]); }
      if (magCal) {
        float x = (v[0] - magOff[0]) * magScale[0];
        float y = (v[1] - magOff[1]) * magScale[1];
        // У компаса AK09916 осі Y і Z протилежні осям гіро/акселя. Катер вважаємо рівним (без нахилу).
        hdgMag = wrap360(MAG_SIGN * atan2f(-y, x) * 180.0f / PI);
        magNew = true;
      }
    }
  }

  // --- 1) комплементарний фільтр: гіро + повільне підтягування до компаса ---
  if (magCal && !isnan(hdgMag)) {
    if (!hdgInit) { hdgCf = hdgMag; hdgInit = true; }
    hdgCf = wrap360(hdgCf + yawRate * dt + wrap180(hdgMag - hdgCf) * dt / MAG_TAU_S);
  } else {
    hdgCf = hdgGyro;
  }

  // --- 2) фільтр Калмана ---
  // Прогноз: курс += (гіро - зміщення) * dt. Невизначеність курсу росте.
  float rate = yawRate - kfBias;
  kfHdg = wrap360(kfHdg + rate * dt);
  {
    float p00 = kfP[0][0], p01 = kfP[0][1], p11 = kfP[1][1];
    kfP[0][0] = p00 - 2 * dt * p01 + dt * dt * p11 + KF_Q_HDG * dt;
    kfP[0][1] = p01 - dt * p11;
    kfP[1][0] = kfP[0][1];
    kfP[1][1] = p11 + KF_Q_BIAS * dt;
  }
  // Корекція компасом (тільки свіже вимірювання і відкалібрований компас).
  if (magNew && magCal) {
    if (!kfInit) { kfHdg = hdgMag; kfInit = true; }
    float y = wrap180(hdgMag - kfHdg);      // наскільки компас не згоден з прогнозом
    float S = kfP[0][0] + KF_R_MAG;         // очікуваний розкид цієї різниці
    bool outlier = y * y > KF_GATE * KF_GATE * S;
    if (!outlier) kfRejectSinceMs = 0;      // компас знову згоден - перевірка стрибків працює як звичайно
    else {
      if (!kfRejectSinceMs) kfRejectSinceMs = millis();
      if (millis() - kfRejectSinceMs > KF_REJECT_RESET_MS) {
        // Довго не згодні - мабуть, з'їхав курс, а не компас: враховуємо компас зі звичайною вагою,
        // курс підтягнеться плавно (~2 с), без ривка.
        static uint32_t lastMsg = 0;
        if (millis() - lastMsg > 5000) { lastMsg = millis(); Serial.println(F("Калман: компас довго не згоден з гіро - плавно підтягую курс до компаса")); }
        outlier = false;
      } else {
        kfRejected++;
      }
    }
    if (!outlier) {
      float k0 = kfP[0][0] / S, k1 = kfP[1][0] / S;
      kfHdg = wrap360(kfHdg + k0 * y);
      kfBias = constrain(kfBias + k1 * y, -3.0f, 3.0f);
      float p00 = kfP[0][0], p01 = kfP[0][1];
      kfP[0][0] -= k0 * p00;
      kfP[0][1] -= k0 * p01;
      kfP[1][0] = kfP[0][1];
      kfP[1][1] -= k1 * p01;
    }
  }
  if (!magCal) kfHdg = hdgGyro;

  hdg = (useKalman && magCal) ? kfHdg : hdgCf;
  if (useKalman && magCal) yawRate = rate;  // для D-складової - швидкість без зміщення
}

void imuBegin() {
  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN, 400000);
  Wire.setTimeOut(5);
  magCal = prefs.getBool("magCal", false);
  magOff[0] = prefs.getFloat("mox", 0); magOff[1] = prefs.getFloat("moy", 0); magOff[2] = prefs.getFloat("moz", 0);
  magScale[0] = prefs.getFloat("msx", 1); magScale[1] = prefs.getFloat("msy", 1);
  if (!imuInit()) {
    Serial.println(F("IMU не знайдено - мотори працюють і без нього, пробую раз на секунду"));
    imuRetryMs = millis() + 1000;
    return;
  }
  Serial.printf("IMU ICM-20948 на 0x%02X, компас %s, калібрування компаса: %s\n", imuAddr,
                magOk ? "OK" : "НЕ відповідає", magCal ? "є" : "немає (команда 'm')");
  Serial.println(F("Калібрую гіро 2 с - НЕ РУХАЙ катер..."));
  for (int i = 0; i < 3 && !gyroCalibrate(); i++) Serial.println(F("Ще раз..."));
}

// ---------------- Утримання курсу ----------------
float kp = KP_DEFAULT, ki = KI_DEFAULT, kd = KD_DEFAULT;
float hdgSp = 0, holdP = 0, holdI = 0, holdD = 0, holdOut = 0;
bool  holdLocked = false;                 // курс запам'ятовано, PID працює

float headingPid(float thr, float dt);
float stickThrottle();

bool holdSwitch() { return HOLD_ALWAYS || channels[CH_HOLD - 1] > CRSF_MID + SWITCH_BAND; }

// Повертає true, якщо PID кермує; тоді steer замінено на вихід PID (-1..1, + = вправо).
bool holdUpdate(float thr, float &steer, float dt) {
  if (!holdSwitch() || !imuOk) { holdLocked = false; return false; }
  if (thr <= 0.0f || fabsf(steer) > HOLD_STICK) {   // стоїмо або пілот кермує сам
    holdLocked = false;
    return false;
  }
  if (!holdLocked) {                        // щойно відпустили стік / дали газ - тримаємо цей курс
    hdgSp = hdg;
    holdLocked = true;                      // holdI НЕ скидаємо: у ньому вивчена різниця моторів (авто-trim)
  }
  steer = headingPid(thr, dt);
  return true;
}

// PID курсу до hdgSp. Вихід -1..1, + = вправо (лівий мотор сильніше).
float headingPid(float thr, float dt) {
  float e = wrap180(hdgSp - hdg);           // + = заданий курс правіше -> треба вправо
  holdP = kp * e;
  if (thr >= HOLD_MIN_THR) {
    float cand = holdI + ki * e * dt;
    if (fabsf(holdP + cand) < 1.0f) holdI = cand;   // anti-windup: не копимо, коли кермо в упорі
  }
  holdI = constrain(holdI, -HOLD_I_LIMIT, HOLD_I_LIMIT);
  holdD = -kd * yawRate;                    // від швидкості повороту з гіро - без шуму від похідної курсу
  holdOut = constrain(holdP + holdI + holdD, -1.0f, 1.0f);
  return holdOut;
}

void printPid() { Serial.printf("PID курсу: kp=%.3f ki=%.4f kd=%.3f\n", kp, ki, kd); }

// ---------------- Авто-розворот на 180° ----------------
bool  turning = false;
float turnTurned = 0, turnTarget = 0;
uint32_t turnStartMs = 0, turnSettleMs = 0;

bool turnSwitch() { return CH_TURN > 0 && channels[CH_TURN - 1] > CRSF_MID + SWITCH_BAND; }

void turnStart() {
  turning = true;
  turnTurned = 0;
  turnTarget = wrap360(hdg + 180.0f);
  turnStartMs = millis();
  turnSettleMs = 0;
  Serial.printf("РОЗВОРОТ: курс %d° -> %d°\n", (int)lroundf(hdg) % 360, (int)lroundf(turnTarget) % 360);
}

void turnStop(const __FlashStringHelper *why) {
  if (!turning) return;
  turning = false;
  Serial.print(F("РОЗВОРОТ: ")); Serial.println(why);
}

// Кермо під час розвороту: спершу на повну в бік TURN_DIR, ближче до кінця - PID на цільовий курс.
float turnStep(float dt) {
  turnTurned += TURN_DIR * yawRate * dt;    // скільки вже повернули (по гіро, без стрибків компаса)
  if (millis() - turnStartMs > TURN_TIMEOUT_MS) { turnStop(F("не встиг за 15 с - зупинка")); return 0; }
  if (turnTurned < 180.0f - TURN_LEAD) return TURN_DIR;
  hdgSp = turnTarget;
  float st = headingPid(TURN_THR, dt);
  if (fabsf(wrap180(turnTarget - hdg)) < 10.0f && fabsf(yawRate) < 15.0f) {
    if (!turnSettleMs) turnSettleMs = millis();
    else if (millis() - turnSettleMs > 500) turnStop(F("готово"));
  } else {
    turnSettleMs = 0;
  }
  return st;
}

// ---------------- Логи у flash (LittleFS) ----------------
// Запис іде окремою задачею на ядрі 0: запис у flash може гальмувати десятки мс, а цикл
// керування (мотори, пульт) не повинен чекати. Цикл тільки кладе рядок у чергу.
constexpr int LOG_LINE_MAX = 200;
struct LogMsg { uint8_t type; char text[LOG_LINE_MAX]; };   // type: 0 - новий файл, 1 - рядок, 2 - закрити
QueueHandle_t logQ = nullptr;
SemaphoreHandle_t fsLock = nullptr;
bool logMounted = false, logActive = false;
uint32_t logDropped = 0, lastLogMs = 0;
File logFile;

int logIndex(const char *name) {
  if (name[0] == '/') name++;
  unsigned idx;
  return sscanf(name, "log%3u.csv", &idx) == 1 ? (int)idx : -1;
}

void logOpenNext(const char *header) {
  if (logFile) logFile.close();
  if (LittleFS.usedBytes() > 0.95f * LittleFS.totalBytes()) { Serial.println(F("лог: пам'ять заповнена - log clear")); return; }
  int maxIdx = -1;
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) maxIdx = max(maxIdx, logIndex(f.name()));
  if (maxIdx >= 999) { Serial.println(F("лог: забагато файлів - log clear")); return; }
  char path[16];
  snprintf(path, sizeof(path), "/log%03d.csv", maxIdx + 1);
  logFile = LittleFS.open(path, FILE_WRITE);
  if (!logFile) { Serial.println(F("лог: не вдалося створити файл")); return; }
  logFile.print(header);
  Serial.printf("лог %03d: запис\n", maxIdx + 1);
}

void logTask(void *) {
  static LogMsg m;
  uint32_t lastFlush = 0;
  for (;;) {
    bool got = xQueueReceive(logQ, &m, pdMS_TO_TICKS(200)) == pdTRUE;
    xSemaphoreTake(fsLock, portMAX_DELAY);
    if (got) {
      if (m.type == 0) logOpenNext(m.text);
      else if (m.type == 1) { if (logFile && logFile.print(m.text) == 0) logFile.close(); }   // пам'ять скінчилась
      else if (logFile) logFile.close();
    }
    if (logFile && millis() - lastFlush > 2000) { logFile.flush(); lastFlush = millis(); }
    xSemaphoreGive(fsLock);
  }
}

bool logSend(uint8_t type, const char *text) {
  if (!logQ) return false;
  static LogMsg m;                          // великий - не на стеку
  m.type = type;
  strlcpy(m.text, text ? text : "", sizeof(m.text));
  if (xQueueSend(logQ, &m, 0) != pdTRUE) { logDropped++; return false; }
  return true;
}

void logBegin() {
  logMounted = LittleFS.begin(false);
  if (!logMounted) {
    Serial.println(F("Перший запуск логів: форматую пам'ять, до 1 хв, не вимикай..."));
    logMounted = LittleFS.begin(true);
  }
  if (!logMounted) { Serial.println(F("Логи: flash не змонтувалась - логи вимкнено")); return; }
  fsLock = xSemaphoreCreateMutex();
  logQ = xQueueCreate(30, sizeof(LogMsg));
  if (!fsLock || !logQ || xTaskCreatePinnedToCore(logTask, "log", 6144, nullptr, 1, nullptr, 0) != pdPASS) {
    logMounted = false; logQ = nullptr;
    Serial.println(F("Логи: не вдалося запустити задачу"));
    return;
  }
  Serial.printf("Логи: зайнято %u з %u КБ\n", (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
}

void logStart() {
  if (!logMounted || logActive) return;
  logActive = logSend(0, "t_ms,mode,throttle,steer,hdg,hdg_sp,hdg_mag,yaw_rate,hdg_p,hdg_i,hdg_d,rudder,usL,usR,hdg_kf,hdg_cf,kf_bias,kf_rej\n");
}

void logStop() {
  if (!logActive) return;
  logActive = false;
  for (int i = 0; i < 5 && !logSend(2, nullptr); i++) vTaskDelay(1);
}

// Команди "log list", "log dump N", "log clear" (для tools/get_log.py).
void logCommand(const char *line) {
  if (!logMounted) { Serial.println(F("ERR логи вимкнено")); return; }
  unsigned n;
  if (!strcmp(line, "log list")) {
    xSemaphoreTake(fsLock, portMAX_DELAY);
    File root = LittleFS.open("/");
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      int idx = logIndex(f.name());
      if (idx >= 0) Serial.printf("%3d  %8u байт\n", idx, (unsigned)f.size());
    }
    Serial.printf("зайнято %u з %u КБ, відкинуто рядків: %u\n", (unsigned)(LittleFS.usedBytes() / 1024),
                  (unsigned)(LittleFS.totalBytes() / 1024), (unsigned)logDropped);
    xSemaphoreGive(fsLock);
  } else if (sscanf(line, "log dump %u", &n) == 1) {
    // Поки віддаємо лог, цикл стоїть, а ESC тримають останній сигнал - тому тільки коли мотори стоять.
    if (outL > 0 || outR > 0 || (armed && stickThrottle() > 0)) { Serial.println(F("ERR мотори крутяться - опусти газ")); return; }
    char path[16];
    snprintf(path, sizeof(path), "/log%03u.csv", n);
    xSemaphoreTake(fsLock, portMAX_DELAY);
    File f = LittleFS.open(path, FILE_READ);
    if (!f) { xSemaphoreGive(fsLock); Serial.println(F("ERR немає такого логу")); return; }
    Serial.printf("BEGIN_LOG %s %u\n", path + 1, (unsigned)f.size());
    uint8_t buf[256];
    while (f.available()) {
      size_t k = f.read(buf, sizeof(buf));
      uint32_t w = millis();                // чекаємо місце в буфері USB, інакше дані губляться
      while (Serial.availableForWrite() < (int)k && millis() - w < 2000) delay(1);
      Serial.write(buf, k);
    }
    f.close();
    xSemaphoreGive(fsLock);
    Serial.println(F("\nEND_LOG"));
  } else if (!strcmp(line, "log clear")) {
    if (logActive) { Serial.println(F("ERR іде запис (ARM) - спершу DISARM")); return; }
    xSemaphoreTake(fsLock, portMAX_DELAY);
    File root = LittleFS.open("/");
    char names[64][16]; int cnt = 0;
    for (File f = root.openNextFile(); f && cnt < 64; f = root.openNextFile())
      if (logIndex(f.name()) >= 0) snprintf(names[cnt++], 16, "/%s", f.name()[0] == '/' ? f.name() + 1 : f.name());
    root.close();
    for (int i = 0; i < cnt; i++) LittleFS.remove(names[i]);
    xSemaphoreGive(fsLock);
    Serial.printf("логи стерто (%d файлів)\n", cnt);
  } else {
    Serial.println(F("ERR команди: log list | log dump N | log clear"));
  }
}

// ---------------- Запис маршруту (стек газ/кермо) ----------------
struct RecSample { uint8_t thr; int8_t steer; uint16_t hdg10; };   // газ 0..255, кермо -127..127, курс*10 (0xFFFF - немає IMU)
constexpr uint16_t NO_HDG = 0xFFFF;
RecSample rec[REC_MAX];
int  recCount = 0;
uint32_t lastRecMs = 0;
bool recFullWarned = false;
bool returnAborted = false;
enum Mode { MODE_RECORD, MODE_PAUSE, MODE_RETURN };

Mode switchMode() {
  int v = channels[CH_RETURN - 1] - CRSF_MID;
  if (v < -SWITCH_BAND) return MODE_RECORD;
  if (v >  SWITCH_BAND) return MODE_RETURN;
  return MODE_PAUSE;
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
  Serial.println(F("1 / 2  тест лівого / правого мотора (1.5 с, малі оберти)   |  c  стерти маршрут   |  ?  допомога"));
  Serial.println(F("g  перекалібрувати гіро (катер нерухомо)   |  m  калібрування компаса: старт / стоп"));
  Serial.println(F("f  перемкнути фільтр курсу: Калман <-> комплементарний (в лог пишуться обидва)"));
  if (CH_TURN > 0) Serial.printf("k  показати всі канали пульта   |  розворот на 180°: тумблер CH%d вгору\n", CH_TURN);
  else Serial.println(F("k  показати всі канали пульта   |  розворот на 180° вимкнено (CH_TURN = 0)"));
  Serial.println(F("p/P i/I d/D  PID утримання курсу -/+ (s - зберегти)   |  log list | log dump N | log clear"));
  if (HOLD_ALWAYS) Serial.print(F("Утримання курсу: завжди, коли кермо по центру. "));
  else Serial.printf("Утримання курсу: тумблер CH%d вгору. ", CH_HOLD);
  printPid();
  Serial.println(F("Катер заносить ВЛІВО -> ']'   заносить ВПРАВО -> '['"));
  Serial.println(F("Команди виконуються після Enter (можна кілька: ']]]' + Enter)."));
}

// Команди виконуються тільки після Enter (кінець рядка). Рядки, що починаються з "AT",
// ігноруємо: ModemManager у Linux шле такі команди (ATE0, AT+CGMR...) у кожен новий
// USB-порт, і без цього фільтра вони скидали trim ('0') і міняли мін. оберти ('r'/'R').
void runCommand(char c);

void handleSerial() {
  static char line[32];   // довші рядки обрізаються до 31 символу
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') {
      if (len < sizeof(line) - 1) line[len++] = ch;
      continue;
    }
    line[len] = 0;
    bool modemProbe = len >= 2 && (line[0] == 'A' || line[0] == 'a') && (line[1] == 'T' || line[1] == 't');
    if (modemProbe) { len = 0; continue; }
    // "log ..." - слова, а не однолітерні команди. Шукаємо будь-де в рядку: якщо перед командою
    // в буфері лишилось сміття, інакше "log list" виконався б по літерах (l, o, g, s...).
    const char *lg = strstr(line, "log");
    if (lg) logCommand(lg);
    else for (uint8_t i = 0; i < len; i++) runCommand(line[i]);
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
        prefs.putFloat("kp", kp); prefs.putFloat("ki", ki); prefs.putFloat("kd", kd);
        Serial.println(F("trim, мін. оберти і PID збережено"));
        return;
      case '1': case '2':
        if (armed) { Serial.println(F("Тест тільки коли мотори не заармлені з пульта")); return; }
        testMotor = c - '0';
        testUntil = millis() + 1500;
        Serial.printf("Тест %s мотора (GPIO %d)\n", testMotor == 1 ? "ЛІВОГО" : "ПРАВОГО", testMotor == 1 ? LEFT_PIN : RIGHT_PIN);
        return;
      case 'c': recCount = 0; recFullWarned = false; Serial.println(F("запис маршруту стерто")); return;
      case 'g':
        if (armed) { Serial.println(F("Калібрування гіро тільки коли мотори не заармлені")); return; }
        if (!imuOk) { Serial.println(F("IMU немає")); return; }
        Serial.println(F("Калібрую гіро 2 с - НЕ РУХАЙ катер..."));
        gyroCalibrate();
        return;
      case 'm':
        if (!imuOk || !magOk) { Serial.println(F("Компас не відповідає")); return; }
        if (magCalRunning) magCalStop(); else magCalStart();
        return;
      case 'p': case 'P': kp = constrain(kp + (c == 'P' ? 0.002f : -0.002f), 0.0f, 0.2f);   printPid(); return;
      case 'i': case 'I': ki = constrain(ki + (c == 'I' ? 0.0005f : -0.0005f), 0.0f, 0.05f); printPid(); return;
      case 'd': case 'D': kd = constrain(kd + (c == 'D' ? 0.001f : -0.001f), 0.0f, 0.1f);    printPid(); return;
      case 'f':
        useKalman = !useKalman;
        Serial.printf("Курсом кермує: %s\n", useKalman ? "фільтр Калмана" : "комплементарний фільтр");
        return;
      case 'k':
        Serial.print(F("канали:"));
        for (int i = 0; i < 16; i++) Serial.printf(" %d=%u", i + 1, channels[i]);
        Serial.println();
        return;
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
  kp = prefs.getFloat("kp", KP_DEFAULT); ki = prefs.getFloat("ki", KI_DEFAULT); kd = prefs.getFloat("kd", KD_DEFAULT);

  crsfSerial.begin(CRSF_BAUD, SERIAL_8N1, CRSF_RX_PIN, CRSF_TX_PIN);
  delay(300);
  imuBegin();                               // ~2 с калібрування гіро, ESC тим часом армляться на 1000 мкс
  logBegin();

  Serial.println(F("\n=== Катер: 2 мотори, керування різницею тяги ==="));
  Serial.printf("Лівий GPIO %d, правий GPIO %d, газ CH%d, кермо CH%d\n", LEFT_PIN, RIGHT_PIN, CH_THR, CH_STEER);
  Serial.printf("Ліміт газу %d мкс, поворот ±%d%%, trim %+d%%, мін. оберти L=%d R=%d мкс\n",
                MOTOR_MAX_US, (int)(TURN_GAIN * 100), (int)lroundf(trim * 100), minL, minR);
  Serial.println(F("Мотори армляться, коли є пульт і газ опущений вниз."));
  Serial.printf("Повернення: CH%d вниз = запис, середина = пауза (розвернутись), вгору = повернення\n", CH_RETURN);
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
  if (armed) logStart(); else logStop();   // новий файл логу на кожен ARM

  // --- що хоче пілот ---
  Mode mode = switchMode();
  if (mode != MODE_RETURN) returnAborted = false;
  bool returning = armed && mode == MODE_RETURN && !returnAborted;
  if (returning && fabsf(stickSteer()) > RETURN_ABORT_STEER) {
    returnAborted = true; returning = false;
    Serial.println(F("Повернення скасовано стіком - ручне керування"));
  }

  // --- авто-розворот: тумблер вгору (фронт) ---
  static bool turnSwPrev = true;            // true: якщо тумблер уже вгорі при старті - не розвертатись
  bool turnSw = turnSwitch();
  if (turnSw && !turnSwPrev && armed && imuOk && !returning) turnStart();
  turnSwPrev = turnSw;
  if (turning) {
    if (!turnSw) turnStop(F("скасовано тумблером"));
    else if (!armed) turnStop(F("скасовано - немає зв'язку / DISARM"));
    else if (!imuOk) turnStop(F("скасовано - IMU відпав"));
    else if (returning) turnStop(F("скасовано - увімкнули повернення"));
    else if (fabsf(stickSteer()) > RETURN_ABORT_STEER) turnStop(F("скасовано стіком"));
  }

  float thr = 0, steer = 0;
  bool holding = false;
  bool tick = now - lastRecMs >= REC_PERIOD_MS;
  if (tick) lastRecMs = now;
  static RecSample cur = {0, 0, NO_HDG};  // що зараз програємо
  if (!returning) cur = {0, 0, NO_HDG};   // нове повернення починається з чистого
  bool rthPid = false;
  if (turning) {
    thr = TURN_THR;
    steer = turnStep(dt);                   // маршрут під час розвороту не пишеться
    if (!turning) { thr = 0; steer = 0; }
  } else if (returning) {
    // Якщо катер ще не довернув на потрібний курс - маршрут не крутимо далі (чекаємо, поки довернеться).
    // 2026-12-11: без цього курс-ціль «тікав» швидше, ніж катер повертав, PID весь час кермо в упор,
    // і правий мотор стояв.
    bool waitTurn = cur.hdg10 != NO_HDG && imuOk && cur.thr > 0 &&
                    fabsf(wrap180(hdgSp - hdg)) > RTH_WAIT_DEG;
    if (tick && !waitTurn) {
      if (recCount > 0) cur = rec[--recCount];
      else              cur = {0, 0, NO_HDG};   // маршрут скінчився - стоп
    }
    thr = cur.thr / 255.0f;
    if (cur.hdg10 != NO_HDG && imuOk && thr > 0) {
      hdgSp = wrap360(cur.hdg10 / 10.0f + 180.0f);   // назад - протилежним курсом
      steer = headingPid(thr, dt);
      rthPid = true;
    } else {
      steer = -cur.steer / 127.0f;         // без IMU: дзеркально, туди вправо -> назад вліво
    }
  } else if (armed) {
    thr = stickThrottle();
    steer = stickSteer();
    holding = holdUpdate(thr, steer, dt);   // HOLD: кермо від PID замість стіка
    if (tick && mode == MODE_RECORD && thr > 0) {
      if (recCount < REC_MAX)
        rec[recCount++] = {(uint8_t)lroundf(thr * 255), (int8_t)lroundf(steer * 127),
                           imuOk ? (uint16_t)(lroundf(hdg * 10) % 3600) : NO_HDG};
      else if (!recFullWarned) { recFullWarned = true; Serial.println(F("Запис повний (20 хв) - далі не пишу")); }
    }
  }


  float wantL = 0, wantR = 0;
  if (armed) mix(thr, steer, wantL, wantR);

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
  if (!holding) holdLocked = false;        // наступне ввімкнення HOLD візьме курс заново

  // --- лог 10 разів на секунду ---
  if (logActive && now - lastLogMs >= LOG_PERIOD_MS) {
    lastLogMs = now;
    char ln[LOG_LINE_MAX];
    snprintf(ln, sizeof(ln), "%lu,%s,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%d,%d,%.1f,%.1f,%.3f,%lu\n",
             (unsigned long)now, turning ? "AUTO" : returning ? "RTH" : holding ? "HOLD" : "MANUAL", thr, steer,
             hdg, (holding || rthPid || turning) ? hdgSp : NAN, hdgMag, yawRate, holdP, holdI, holdD,
             (holding || rthPid || turning) ? holdOut : 0.0f, usL, usR,
             kfHdg, hdgCf, kfBias, (unsigned long)kfRejected);
    logSend(1, ln);
  }

  // --- статус 5 разів на секунду ---
  if (now - lastPrintMs >= 200) {
    lastPrintMs = now;
    const char *modeName = returning ? "ПОВЕРНЕННЯ" : returnAborted ? "СКАСОВАНО " :
                           mode == MODE_RECORD ? "ЗАПИС     " : mode == MODE_RETURN ? "ПОВЕРН.(ні)" : "ПАУЗА     ";
    char holdTxt[32];
    if (turning) snprintf(holdTxt, sizeof(holdTxt), "РОЗВОРОТ %3d°", (int)lroundf(turnTurned));
    else if (holding || rthPid) snprintf(holdTxt, sizeof(holdTxt), "%s %3d°", rthPid ? "RTH" : "HOLD", (int)lroundf(hdgSp) % 360);
    else strlcpy(holdTxt, holdSwitch() ? "HOLD(руч)" : "ручне", sizeof(holdTxt));
    Serial.printf("link:%s %s | газ CH%d=%4u кермо CH%d=%4u CH%d=%4u CH%d=%4u | L=%4d R=%4d мкс | trim %+d%% | "
                  "%s | %s маршрут %.1f с | frames=%lu crcErr=%lu%s\n",
                  linkOk() ? "OK  " : "LOST", !escReady ? "INIT" : armed ? "ARM " : "SAFE",
                  CH_THR, channels[CH_THR - 1], CH_STEER, channels[CH_STEER - 1],
                  CH_RETURN, channels[CH_RETURN - 1], CH_TURN > 0 ? CH_TURN : 8, channels[(CH_TURN > 0 ? CH_TURN : 8) - 1],
                  usL, usR, (int)lroundf(trim * 100), holdTxt,
                  modeName, recCount * REC_PERIOD_MS / 1000.0f,
                  (unsigned long)frameCount, (unsigned long)crcErrors, logActive ? " | ЛОГ" : "");
    // IMU - окремим рядком, раз на секунду
    static uint8_t imuPrint = 0;
    if (++imuPrint >= 5) {
      imuPrint = 0;
      if (!imuOk) Serial.println(F("IMU: немає зв'язку"));
      else if (magCalRunning)
        Serial.printf("IMU: КАЛІБРУВАННЯ компаса - розмах X %.0f  Y %.0f  Z %.0f мкТл (треба X і Y хоча б %.0f)\n",
                      mMax[0] - mMin[0], mMax[1] - mMin[1], mMax[2] - mMin[2], MAG_CAL_MIN_RANGE);
      else {
        auto deg = [](float a) { return (int)lroundf(a) % 360; };   // 359.7 -> 0, а не 360
        char mag[8] = "  -";
        if (magCal && !isnan(hdgMag)) snprintf(mag, sizeof(mag), "%3d", deg(hdgMag));
        Serial.printf("IMU: курс %3d° (%s) | Калман %3d° компл. %3d° компас %s° | поворот %+6.1f °/с | "
                      "зміщ. гіро %+.2f °/с, компас відкинуто %lu%s\n",
                      deg(hdg), useKalman ? "Калман" : "компл.", deg(kfHdg), deg(hdgCf), mag, yawRate,
                      kfBias, (unsigned long)kfRejected, magCal ? "" : " | компас не відкалібрований ('m')");
      }
    }
  }
}
