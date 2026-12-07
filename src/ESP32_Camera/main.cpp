
#include <Arduino.h>
#include <WiFi.h>
#include "CameraManager.h"
#include "CameraStreamServer.h"
#if __has_include(<RobotSecrets.h>)
#include <RobotSecrets.h>
#else
#error                                                                                                                 \
    "Missing lib/RobotSecrets/RobotSecrets.h: copy lib/RobotSecrets/RobotSecrets.example.h to RobotSecrets.h and fill in the Wi-Fi credentials"
#endif

// Credentials come from the untracked RobotSecrets.h (see RobotSecrets.example.h).
const char* ssid     = RobotSecrets::WIFI_STA_SSID;
const char* password = RobotSecrets::WIFI_STA_PASS;

CameraManager      camera;
CameraStreamServer streamServer;

// Start-up retry policy: each step is tried INIT_MAX_ATTEMPTS times with a growing pause.
// If a step still fails the board restarts, instead of idling without a stream until
// someone power-cycles it.
constexpr uint8_t       INIT_MAX_ATTEMPTS                  = 3;
constexpr unsigned long INIT_BACKOFF_MS[INIT_MAX_ATTEMPTS] = {1000, 2000, 4000};
constexpr unsigned long WIFI_CONNECT_TIMEOUT_MS            = 30000;
constexpr unsigned long WIFI_STATUS_POLL_MS                = 1000;

// Runs step() until it succeeds; restarts the ESP32 after the last failed attempt.
template <typename Step> static void runWithRetryOrRestart(const char* name, Step step)
{
    for (uint8_t attempt = 1; attempt <= INIT_MAX_ATTEMPTS; ++attempt)
    {
        if (step())
        {
            return;
        }
        Serial.printf("[ERROR] %s failed (attempt %u/%u)\n", name, attempt, INIT_MAX_ATTEMPTS);
        delay(INIT_BACKOFF_MS[attempt - 1]);
    }
    Serial.printf("[ERROR] %s failed %u times, restarting\n", name, INIT_MAX_ATTEMPTS);
    Serial.flush();
    ESP.restart();
}

static bool connectWifi()
{
    WiFi.disconnect();
    WiFi.begin(ssid, password);
    const unsigned long startMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startMs < WIFI_CONNECT_TIMEOUT_MS)
    {
        delay(WIFI_STATUS_POLL_MS);
        Serial.printf("Wi-Fi status: %d\n", WiFi.status());
    }
    return WiFi.status() == WL_CONNECTED;
}

void setup()
{
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n[1] ESP32 STARTED");

    Serial.println("[2] Initializing camera...");
    runWithRetryOrRestart("Camera initialization", [] { return camera.begin(); });
    Serial.println("[OK] Camera initialized!");

    Serial.println("[3] Starting Wi-Fi...");
    WiFi.mode(WIFI_STA);
    WiFi.setHostname("robot-camera");
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_POWER_17dBm);
    WiFi.setAutoReconnect(true);
    runWithRetryOrRestart("Wi-Fi connection", [] { return connectWifi(); });

    Serial.println("[OK] Wi-Fi connected!");
    Serial.println(WiFi.localIP());
    Serial.printf("Wi-Fi RSSI: %d dBm\n", WiFi.RSSI());

    Serial.println("[4] Starting streaming server...");
    runWithRetryOrRestart("Streaming server", [] { return streamServer.begin(camera); });

    Serial.println("[OK] STREAMING READY!");
}

void loop()
{
    delay(100);
}
