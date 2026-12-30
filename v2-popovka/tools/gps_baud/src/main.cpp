// Пошук швидкості GPS: слухає RX=GPIO 15, потім 16, на різних швидкостях по 2 с,
// рахує байти, символи '$' і кінці рядків, показує шматок тексту.
#include <Arduino.h>
const long bauds[] = {9600, 38400, 115200, 4800, 57600};

void setup() { Serial.begin(115200); delay(2000); Serial.println(F("\n=== Пошук GPS: піни 15/16, різні швидкості ===")); }

void loop() {
  for (int p : {15, 16}) {
    pinMode(p, INPUT_PULLDOWN); delay(2); int dn = digitalRead(p);
    pinMode(p, INPUT_PULLUP);   delay(2); int up = digitalRead(p);
    Serial.printf("лінія GPIO %d: %s\n", p, dn == up ? (dn ? "HIGH (тут TX живого GPS)" : "притиснута до LOW") : "висить");
  }
  for (int rx : {15, 16})
  for (long b : bauds) {
    int GPS_RX = rx, GPS_TX = (rx == 15 ? 16 : 15);
    Serial1.end(); Serial1.begin(b, SERIAL_8N1, GPS_RX, GPS_TX); delay(50);
    while (Serial1.available()) Serial1.read();
    uint32_t t = millis(), n = 0, dollars = 0, nl = 0, printable = 0; String sample;
    while (millis() - t < 2000) while (Serial1.available()) {
      char c = Serial1.read(); n++;
      if (c == '$') dollars++;
      if (c == '\n') nl++;
      if (isPrintable(c)) printable++;
      if (sample.length() < 120) sample += isPrintable(c) ? c : (c == '\n' ? '|' : '.');
    }
    Serial.printf("RX=%d %6ld бод: %4lu байт, '$'=%lu, рядків=%lu, текст %lu%% | %s\n", rx, b, (unsigned long)n,
                  (unsigned long)dollars, (unsigned long)nl, n ? (unsigned long)(printable * 100 / n) : 0UL, sample.c_str());
  }
  Serial.println();
}
