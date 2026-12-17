// Copy this file to include/secrets.h and fill it in. secrets.h is git-ignored:
// NEVER commit your WiFi password (the repository is public).
#pragma once

#define WIFI_SSID "your-mifi-name"
#define WIFI_PASSWORD "your-mifi-password"

// Optional: a fixed address so the serial_bridge always finds the robot.
// Pick one inside your MiFi's subnet (and outside its DHCP range, or reserve it in the MiFi).
// #define WIFI_USE_STATIC_IP
// #define WIFI_IP 192,168,43,50
// #define WIFI_GATEWAY 192,168,43,1
// #define WIFI_SUBNET 255,255,255,0
