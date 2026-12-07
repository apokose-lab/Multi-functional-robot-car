
#include <Arduino.h>
#include <WiFi.h>
#include "CameraManager.h"
#include "CameraStreamServer.h"
#if __has_include(<RobotSecrets.h>)
#include <RobotSecrets.h>
#else
#error "Missing lib/RobotSecrets/RobotSecrets.h: copy lib/RobotSecrets/RobotSecrets.example.h to RobotSecrets.h and fill in the Wi-Fi credentials"
#endif

// Credentials come from the untracked RobotSecrets.h (see RobotSecrets.example.h).
const char* ssid = RobotSecrets::WIFI_STA_SSID;
const char* password = RobotSecrets::WIFI_STA_PASS;

CameraManager camera;
CameraStreamServer streamServer;

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n[1] ESP32 STARTED");

    Serial.println("[2] Initializing camera...");
    if (!camera.begin()) {
        Serial.println("[ERROR] Camera initialization failed!");
        return;
    }
    Serial.println("[OK] Camera initialized!");

    Serial.println("[3] Starting Wi-Fi...");
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("robot-camera");
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_17dBm);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(1000);
        Serial.printf("Wi-Fi status: %d\n", WiFi.status());
        attempts++;
    }

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[ERROR] Wi-Fi connection failed!");
        return;
    }

    Serial.println("[OK] Wi-Fi connected!");
    Serial.println(WiFi.localIP());
    Serial.printf("Wi-Fi RSSI: %d dBm\n", WiFi.RSSI());

    Serial.println("[4] Starting streaming server...");
    if (!streamServer.begin(camera)) {
        Serial.println("[ERROR] Streaming server failed!");
        return;
    }

    Serial.println("[OK] STREAMING READY!");
}

void loop() {
    delay(100);
}
