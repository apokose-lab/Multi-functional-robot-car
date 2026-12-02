
#include <Arduino.h>
#include <WiFi.h>
#include "CameraManager.h"
#include "CameraStreamServer.h"

const char* ssid = "Robot-SLAM";
const char* password = "RobotSlam27";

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
    // Fixed IP on Windows Mobile Hotspot (192.168.137.0/24) so camera URL is always http://192.168.137.51/stream
    const IPAddress staticIp(192, 168, 137, 51);
    const IPAddress gateway(192, 168, 137, 1);
    const IPAddress subnet(255, 255, 255, 0);
    WiFi.config(staticIp, gateway, subnet, gateway);
    WiFi.begin(ssid, password);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED) {
        delay(1000);
        attempts++;
        Serial.printf("Waiting for Wi-Fi '%s' (%ds, status=%d)...\n", ssid, attempts, WiFi.status());
        if (attempts % 30 == 0) {
            WiFi.reconnect();
        }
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
