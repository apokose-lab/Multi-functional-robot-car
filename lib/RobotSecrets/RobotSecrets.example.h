#pragma once

// Template for the Wi-Fi credentials used by the Brain and Camera firmware.
//
// Copy this file to lib/RobotSecrets/RobotSecrets.h and replace the placeholders.
// RobotSecrets.h is listed in .gitignore so the real values never enter git.

namespace RobotSecrets
{
// Station mode: the Wi-Fi network (hotspot of the Mission Control PC) that both boards join.
constexpr const char* WIFI_STA_SSID = "your-network-ssid";
constexpr const char* WIFI_STA_PASS = "your-network-password";

// Brain fallback access point, started when the station network is not found after boot.
constexpr const char* WIFI_AP_SSID = "your-robot-ap-ssid";
constexpr const char* WIFI_AP_PASS = "your-robot-ap-password"; // at least 8 characters (WPA2)
} // namespace RobotSecrets
