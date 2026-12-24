// Step 1: join home Wi-Fi and list every nearby network, so we can find the drone's own AP.
#include <WiFi.h>
#include "secrets.h"

void scan() {
  int n = WiFi.scanNetworks(false, true);
  Serial.printf("SCAN %d networks\n", n);
  for (int i = 0; i < n; i++)
    Serial.printf("NET ssid=\"%s\" bssid=%s ch=%d rssi=%d open=%d\n", WiFi.SSID(i).c_str(),
                  WiFi.BSSIDstr(i).c_str(), WiFi.channel(i), WiFi.RSSI(i),
                  WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
  WiFi.scanDelete();
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA);
  WiFi.begin(HOME_SSID, HOME_PASS);
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last > 8000) {
    last = millis();
    Serial.printf("HOME status=%d ip=%s rssi=%d\n", WiFi.status(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    scan();
  }
}
