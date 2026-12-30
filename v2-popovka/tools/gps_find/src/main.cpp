// Шукає, на якому піні йде сигнал GPS: на кожному вільному GPIO рахує перемикання лінії за 1 с.
// TX живого GPS (9600 бод) дає сотні перемикань за секунду; тиша = 0.
// Пропускаємо: 0, 3, 19/20 (USB), 26-37 (flash/PSRAM на N16R8), 45, 46 (strap), 43/44 (UART0).
#include <Arduino.h>
const int pins[] = {1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 47, 48};

void setup() { Serial.begin(115200); delay(2000); Serial.println(F("\n=== Пошук сигналу GPS на всіх вільних пінах ===")); }

void loop() {
  String active;
  for (int p : pins) {
    pinMode(p, INPUT);
    int last = digitalRead(p), edges = 0, highs = 0, n = 0;
    uint32_t t = micros();
    while (micros() - t < 300000) { int v = digitalRead(p); if (v != last) { edges++; last = v; } highs += v; n++; }
    if (edges > 20) active += String(" GPIO") + p + "(" + edges + ")";
  }
  Serial.printf("активні піни (перемикань за 0.3 с):%s\n", active.length() ? active.c_str() : " НЕМАЄ");
}
