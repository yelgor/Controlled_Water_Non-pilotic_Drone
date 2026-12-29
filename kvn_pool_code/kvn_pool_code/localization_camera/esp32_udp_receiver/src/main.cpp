// Приймач координат від pool_sim.py --udp IP:4210
// Рядки "x,y,курс\n" -> друкує x=… y=… heading=…, кількість пакетів за секунду
// і попередження, якщо даних немає понад 1 с (тут потім буде зупинка моторів).
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

const char* WIFI_SSID = "НАЗВА_МЕРЕЖІ";   // точка доступу телефона, 2,4 ГГц
const char* WIFI_PASS = "ПАРОЛЬ";
const uint16_t PORT = 4210;

WiFiUDP udp;
unsigned long lastPacket = 0, lastReport = 0;
int packetsThisSecond = 0;
bool warned = false;

void setup() {
  Serial.begin(115200);
  delay(2000);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // без енергозбереження: менша затримка
  Serial.printf("Підключення до Wi-Fi \"%s\"", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.printf("\nIP ESP32: %s   (у pool_sim: --udp %s:%u)\n",
                WiFi.localIP().toString().c_str(),
                WiFi.localIP().toString().c_str(), PORT);
  udp.begin(PORT);
  lastPacket = millis();
}

void loop() {
  int size = udp.parsePacket();
  if (size > 0) {
    char buf[64];
    int n = udp.read(buf, sizeof(buf) - 1);
    buf[n] = 0;
    float x, y, h;
    if (sscanf(buf, "%f,%f,%f", &x, &y, &h) == 3) {
      Serial.printf("x=%.3f y=%.3f heading=%.1f\n", x, y, h);
      lastPacket = millis();
      packetsThisSecond++;
      warned = false;
    }
  }
  if (millis() - lastPacket > 1000 && !warned) {
    Serial.println("Немає даних > 1 с!   (тут катер зупинить мотори)");
    warned = true;
  }
  if (millis() - lastReport >= 5000) {
    Serial.printf("--- пакетів/с: %.1f, Wi-Fi RSSI %d dBm ---\n",
                  packetsThisSecond / 5.0, WiFi.RSSI());
    packetsThisSecond = 0;
    lastReport = millis();
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi втрачено, перепідключення...");
    WiFi.reconnect();
    delay(1000);
  }
}

