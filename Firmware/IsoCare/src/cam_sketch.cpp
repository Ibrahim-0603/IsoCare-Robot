// IsoCare camera firmware for the AI-Thinker ESP32-CAM.
// GET http://<ip>/capture returns one JPEG (640x480).
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_timer.h>

#include "secrets.h"

// Image orientation. Set these BEFORE calibrating.
static const int CAM_VFLIP = 0;
static const int CAM_HMIRROR = 0;

static const int FLASH_LED_PIN = 4;
static const uint32_t WIFI_RETRY_MS = 10000;
static const uint32_t IP_PRINT_MS = 5000;

static WebServer server(80);

static bool startCamera()
{
  camera_config_t config = {};

  // AI-Thinker pin map
  config.pin_pwdn = 32;
  config.pin_reset = -1;
  config.pin_xclk = 0;
  config.pin_sccb_sda = 26;
  config.pin_sccb_scl = 27;
  config.pin_d7 = 35;
  config.pin_d6 = 34;
  config.pin_d5 = 39;
  config.pin_d4 = 36;
  config.pin_d3 = 21;
  config.pin_d2 = 19;
  config.pin_d1 = 18;
  config.pin_d0 = 5;
  config.pin_vsync = 25;
  config.pin_href = 23;
  config.pin_pclk = 22;

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.xclk_freq_hz = 20000000;

  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12; // lower number = better quality
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST; // drop old frames

  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK)
  {
    Serial.printf("Camera init failed: 0x%x\n", static_cast<unsigned>(err));
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_vflip(sensor, CAM_VFLIP);
  sensor->set_hmirror(sensor, CAM_HMIRROR);
  return true;
}

static void handleCapture()
{
  camera_fb_t *frame = esp_camera_fb_get();
  if (frame == nullptr)
  {
    server.send(503, "text/plain", "capture failed");
    return;
  }

  // How old the frame already is when we start sending it.
  const int64_t takenUs =
      static_cast<int64_t>(frame->timestamp.tv_sec) * 1000000 + frame->timestamp.tv_usec;
  const long ageMs = static_cast<long>((esp_timer_get_time() - takenUs) / 1000);

  server.sendHeader("Cache-Control", "no-store");
  server.sendHeader("X-Frame-Age-Ms", String(ageMs));
  server.setContentLength(frame->len);
  server.send(200, "image/jpeg", "");
  server.sendContent(reinterpret_cast<const char *>(frame->buf), frame->len);

  esp_camera_fb_return(frame);
}

void setup()
{
  Serial.begin(115200);

  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!psramFound())
  {
    Serial.println("No PSRAM found, check the board setting");
  }
  if (!startCamera())
  {
    delay(3000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // power saving adds delay
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  server.on("/capture", HTTP_GET, handleCapture);
  server.begin();
}

void loop()
{
  static uint32_t lastOkMs = 0;
  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();

  if (WiFi.status() == WL_CONNECTED)
  {
    lastOkMs = now;
    server.handleClient();
  }
  else if (now - lastOkMs >= WIFI_RETRY_MS)
  {
    lastOkMs = now;
    WiFi.reconnect();
  }

  if (now - lastPrintMs >= IP_PRINT_MS)
  {
    lastPrintMs = now;
    if (WiFi.status() == WL_CONNECTED)
    {
      Serial.printf("http://%s/capture  RSSI %d dBm\n",
                    WiFi.localIP().toString().c_str(), static_cast<int>(WiFi.RSSI()));
    }
    else
    {
      Serial.println("Waiting for Wi-Fi...");
    }
  }

  delay(2);
}