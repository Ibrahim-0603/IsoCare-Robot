// WiFi transport: the ESP32 joins the MiFi network and runs a TCP server on cfg::TCP_PORT.
// ROS (the serial_bridge) connects OUT to it, so it works from a VM in NAT mode too.
// Compiled only in the "wifi" environment (-DLINK_WIFI).
//
// Needs include/secrets.h (git-ignored); copy include/secrets.example.h and fill it in.
#ifdef LINK_WIFI

#include <Arduino.h>
#include <WiFi.h>

#include "config.h"
#include "debug_log.h"
#include "link.h"
#include "secrets.h"  // WIFI_SSID, WIFI_PASSWORD, optionally the static IP settings

namespace {

class WifiLink : public Link {
 public:
  WifiLink() : server_(cfg::TCP_PORT), server_started_(false) {}

  void begin() override {
    WiFi.persistent(false);       // do not wear out flash by saving credentials
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);         // modem sleep adds bursts of 100 ms+ delay
    WiFi.setAutoReconnect(true);
#ifdef WIFI_USE_STATIC_IP
    WiFi.config(IPAddress(WIFI_IP), IPAddress(WIFI_GATEWAY), IPAddress(WIFI_SUBNET));
#endif
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    DBG("wifi: joining '%s'\n", WIFI_SSID);
  }

  void service() override {
    if (WiFi.status() != WL_CONNECTED) {
      // Network gone: drop the client so the comms task reports the link as lost.
      if (client_) client_.stop();
      server_started_ = false;
      return;
    }

    if (!server_started_) {
      server_.begin();
      server_started_ = true;
      DBG("wifi: up, ip %s, tcp port %u\n", WiFi.localIP().toString().c_str(), cfg::TCP_PORT);
    }

    // A new connection replaces the old one. This also clears a half-open connection
    // left behind by a laptop that vanished without saying goodbye.
    WiFiClient fresh = server_.accept();
    if (fresh) {
      if (client_) client_.stop();
      client_ = fresh;
      client_.setNoDelay(true);   // send small frames at once instead of waiting to batch them
      DBG("wifi: client connected\n");
    }
  }

  bool connected() override { return client_ && client_.connected(); }

  size_t read(uint8_t* buf, size_t cap) override {
    if (!connected()) return 0;
    int avail = client_.available();
    if (avail <= 0) return 0;
    size_t n = static_cast<size_t>(avail);
    if (n > cap) n = cap;
    int got = client_.read(buf, n);
    return got > 0 ? static_cast<size_t>(got) : 0;
  }

  size_t write(const uint8_t* buf, size_t len) override {
    if (!connected()) return 0;
    return client_.write(buf, len);
  }

 private:
  WiFiServer server_;
  WiFiClient client_;
  bool server_started_;
};

WifiLink g_link;

}  // namespace

Link& transport() { return g_link; }

#endif  // LINK_WIFI
