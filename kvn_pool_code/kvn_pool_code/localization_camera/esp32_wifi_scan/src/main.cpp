// Сканер Wi-Fi для ESP32-S3: які мережі бачить плата, сила сигналу, канал, тип захисту.
// Якщо задати TEST_SSID/TEST_PASS (мережа з простим паролем, НЕ університетський логін),
// плата ще й спробує підключитись і надрукує свою IP-адресу.
#include <Arduino.h>
#include <WiFi.h>

const char* TEST_SSID = "";   // напр. "Br1_IoT"; порожньо = лише сканування
const char* TEST_PASS = "";

const char* authName(wifi_auth_mode_t a) {
  switch (a) {
    case WIFI_AUTH_OPEN:            return "OPEN (без пароля)";
    case WIFI_AUTH_WEP:             return "WEP";
    case WIFI_AUTH_WPA_PSK:         return "WPA-PSK";
    case WIFI_AUTH_WPA2_PSK:        return "WPA2-PSK";
    case WIFI_AUTH_WPA_WPA2_PSK:    return "WPA/WPA2-PSK";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-ENTERPRISE (логін+пароль)";
    case WIFI_AUTH_WPA3_PSK:        return "WPA3-PSK";
    case WIFI_AUTH_WPA2_WPA3_PSK:   return "WPA2/WPA3-PSK";
    default:                        return "інше";
  }
}

void scan() {
  Serial.println("\n=== Сканування (ESP32 бачить лише 2,4 ГГц) ===");
  int n = WiFi.scanNetworks();
  if (n <= 0) { Serial.println("Мереж не знайдено"); return; }
  for (int i = 0; i < n; i++) {
    Serial.printf("%2d) %-32s  RSSI %4d dBm  канал %2d  %s\n", i + 1,
                  WiFi.SSID(i).c_str(), WiFi.RSSI(i), WiFi.channel(i),
                  authName(WiFi.encryptionType(i)));
  }
  WiFi.scanDelete();
}

void tryConnect() {
  if (strlen(TEST_SSID) == 0) return;
  Serial.printf("\nПідключення до \"%s\"", TEST_SSID);
  WiFi.begin(TEST_SSID, TEST_PASS);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nOK! IP ESP32: %s  шлюз: %s  RSSI %d dBm\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.printf("\nНЕ підключилась (статус %d)\n", WiFi.status());
    WiFi.disconnect();
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  WiFi.mode(WIFI_STA);
  Serial.printf("MAC ESP32: %s\n", WiFi.macAddress().c_str());
  scan();
  tryConnect();
}

void loop() {
  delay(15000);
  if (WiFi.status() != WL_CONNECTED) scan();
  else Serial.printf("На зв'язку, IP %s, RSSI %d dBm\n",
                     WiFi.localIP().toString().c_str(), WiFi.RSSI());
}
