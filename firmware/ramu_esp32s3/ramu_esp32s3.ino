#include <WiFi.h>
#include <WiFiUdp.h>

#include "secrets.h"

// Broadcast so the Ubuntu server can hear this before we know its address.
static const uint16_t kHeartbeatPort = 3333;
static const uint32_t kHeartbeatMs = 1000;

static WiFiUDP udp;
static uint32_t lastBeatMs = 0;
static uint32_t beatCount = 0;

static void joinWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Joining %s\n", WIFI_SSID);
  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 20000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected, IP ");
    Serial.println(WiFi.localIP());
    Serial.printf("RSSI %d dBm\n", WiFi.RSSI());
  } else {
    Serial.println("Wi-Fi join failed");
  }
}

void setup() {
  Serial.begin(115200);
  delay(400);
  Serial.println();
  Serial.println("Ramu ESP32-S3 heartbeat");
  joinWifi();
  udp.begin(kHeartbeatPort);
}

void loop() {
  if (millis() - lastBeatMs < kHeartbeatMs) {
    return;
  }
  lastBeatMs = millis();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi down, retrying");
    WiFi.disconnect();
    joinWifi();
    return;
  }

  beatCount++;
  char message[96];
  snprintf(message, sizeof(message), "ramu-esp32s3 alive n=%lu ip=%s rssi=%d",
           static_cast<unsigned long>(beatCount),
           WiFi.localIP().toString().c_str(), WiFi.RSSI());

  udp.beginPacket(IPAddress(255, 255, 255, 255), kHeartbeatPort);
  udp.write(reinterpret_cast<const uint8_t*>(message), strlen(message));
  udp.endPacket();
  Serial.println(message);
}
