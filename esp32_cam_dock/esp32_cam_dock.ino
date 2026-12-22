/*
 * AI-Thinker ESP32-CAM Docking Streamer
 *
 * Wiring: 5 V + GND only (independent from STM32 / ESP32 UART bridge).
 *
 * Endpoints on HTTP port 80 (concurrent via WiFiServer + FreeRTOS):
 *   - GET /stream   : multipart/x-mixed-replace MJPEG stream (~10-15 fps)
 *                     Optional query: ?res=vga or ?res=qvga (when PSRAM present)
 *   - GET /capture  : single image/jpeg snapshot (< 30 ms inline, non-blocking)
 *   - GET /health   : JSON { "ok": true, "ip": "...", "rssi": ..., "psram": ... }
 *
 * mDNS: http://rover-cam.local/
 */

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_wifi.h>
#include <stdlib.h>
#include <string.h>

#if __has_include("config.h")
#include "config.h"
#else
#include "config.example.h"
#warning "Using config.example.h placeholders; copy to config.h before flashing."
#endif

// AI-Thinker ESP32-CAM pinout (SPEC.md §6.2)
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27

#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

#ifndef CAM_DEFAULT_FRAMESIZE
#define CAM_DEFAULT_FRAMESIZE FRAMESIZE_QVGA
#endif

#define STREAM_BOUNDARY "frame"
#define STREAM_TARGET_INTERVAL_MS 20U  // Let sensor/Wi-Fi pace FPS (low latency)

static WiFiServer server(80);
static SemaphoreHandle_t camMutex = nullptr;
static TaskHandle_t streamTaskHandle = nullptr;
static volatile bool streamStopRequested = false;
static bool camInitialized = false;
static bool hasPsram = false;
static framesize_t currentFrameSize = CAM_DEFAULT_FRAMESIZE;
static volatile float streamFps = 0.0f;
static volatile uint32_t streamFrameCount = 0;

static bool initCamera() {
  hasPsram = psramFound();

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_quality = 16;

  if (hasPsram) {
    config.frame_size  = CAM_DEFAULT_FRAMESIZE;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count    = 3;
    config.grab_mode   = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size  = FRAMESIZE_QVGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count    = 1;
    config.grab_mode   = CAMERA_GRAB_WHEN_EMPTY;
  }

  currentFrameSize = config.frame_size;

  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM][ERR] esp_camera_init failed: 0x%x\n", (unsigned)err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_framesize(s, currentFrameSize);
    s->set_quality(s, 15);
    // Keep indoor frame rate high for robot ArUco docking (disable night-mode AEC slowdown)
    s->set_exposure_ctrl(s, 1);
    s->set_aec2(s, 0);
    s->set_ae_level(s, 0);
    s->set_gain_ctrl(s, 1);
    s->set_gainceiling(s, GAINCEILING_8X);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_bpc(s, 0);
    s->set_wpc(s, 0);
    s->set_raw_gma(s, 1);
    // Bypass OV2640 internal clock prescaler (bank 1, reg 0x11 = 0x00) for full indoor FPS
    s->set_reg(s, 0xff, 0xff, 0x01);
    s->set_reg(s, 0x11, 0xff, 0x00);
    s->set_reg(s, 0xff, 0xff, 0x00);
  }
  return true;
}

static void applyRequestedResolution(const String &reqLine) {
  if (!hasPsram || camMutex == nullptr) {
    return;
  }
  framesize_t target = currentFrameSize;
  if (reqLine.indexOf("res=vga") >= 0) {
    target = FRAMESIZE_VGA;
  } else if (reqLine.indexOf("res=qvga") >= 0) {
    target = FRAMESIZE_QVGA;
  } else {
    return;
  }
  if (target == currentFrameSize) {
    return;
  }
  if (xSemaphoreTake(camMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr && s->set_framesize(s, target) == 0) {
      currentFrameSize = target;
    }
    xSemaphoreGive(camMutex);
  }
}

static void sendHttpError(WiFiClient &client, int code, const char *status,
                          const char *body) {
  client.printf("HTTP/1.1 %d %s\r\n"
                "Content-Type: text/plain\r\n"
                "Connection: close\r\n"
                "Content-Length: %u\r\n\r\n%s",
                code, status, (unsigned)strlen(body), body);
  client.stop();
}

static void handleHealth(WiFiClient &client) {
  const String ipStr = (WiFi.status() == WL_CONNECTED)
                         ? WiFi.localIP().toString()
                         : String("0.0.0.0");
  const int32_t rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;

  char jsonBuf[256];
  const int n = snprintf(
      jsonBuf, sizeof(jsonBuf),
      "{\"ok\":%s,\"ip\":\"%s\",\"rssi\":%ld,\"psram\":%s,\"fps\":%.1f,\"frames\":%lu}",
      camInitialized ? "true" : "false",
      ipStr.c_str(),
      (long)rssi,
      hasPsram ? "true" : "false",
      (double)streamFps,
      (unsigned long)streamFrameCount);

  client.printf("HTTP/1.1 200 OK\r\n"
                "Content-Type: application/json\r\n"
                "Cache-Control: no-store\r\n"
                "Connection: close\r\n"
                "Content-Length: %d\r\n\r\n",
                n);
  if (n > 0) {
    client.write((const uint8_t *)jsonBuf, (size_t)n);
  }
  client.stop();
}

static void handleCapture(WiFiClient &client) {
  if (!camInitialized || camMutex == nullptr) {
    sendHttpError(client, 503, "Service Unavailable", "Camera not ready\n");
    return;
  }

  if (xSemaphoreTake(camMutex, pdMS_TO_TICKS(250)) != pdTRUE) {
    sendHttpError(client, 503, "Service Unavailable", "Camera busy\n");
    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();
  if (fb == nullptr) {
    xSemaphoreGive(camMutex);
    sendHttpError(client, 500, "Internal Server Error", "Capture failed\n");
    return;
  }

  // Copy frame out immediately so camMutex is held for < 1 ms during streaming
  const size_t len = fb->len;
  uint8_t *copyBuf = (uint8_t *)malloc(len);
  if (copyBuf != nullptr) {
    memcpy(copyBuf, fb->buf, len);
    esp_camera_fb_return(fb);
    xSemaphoreGive(camMutex);

    client.printf("HTTP/1.1 200 OK\r\n"
                  "Content-Type: image/jpeg\r\n"
                  "Content-Disposition: inline; filename=capture.jpg\r\n"
                  "Cache-Control: no-store\r\n"
                  "Connection: close\r\n"
                  "Content-Length: %u\r\n\r\n",
                  (unsigned)len);
    client.write(copyBuf, len);
    free(copyBuf);
    client.stop();
  } else {
    // Low-DRAM fallback: transmit directly before returning frame buffer
    client.printf("HTTP/1.1 200 OK\r\n"
                  "Content-Type: image/jpeg\r\n"
                  "Content-Disposition: inline; filename=capture.jpg\r\n"
                  "Cache-Control: no-store\r\n"
                  "Connection: close\r\n"
                  "Content-Length: %u\r\n\r\n",
                  (unsigned)len);
    client.write(fb->buf, len);
    esp_camera_fb_return(fb);
    xSemaphoreGive(camMutex);
    client.stop();
  }
}

static void streamTask(void *arg) {
  WiFiClient *clientPtr = (WiFiClient *)arg;
  WiFiClient client = *clientPtr;
  delete clientPtr;

  client.setNoDelay(true);
  client.print(
      "HTTP/1.1 200 OK\r\n"
      "Content-Type: multipart/x-mixed-replace; boundary=" STREAM_BOUNDARY "\r\n"
      "Cache-Control: no-store\r\n"
      "Access-Control-Allow-Origin: *\r\n"
      "Connection: close\r\n\r\n");

  char partHeader[96];

  // Build a single contiguous packet (header + JPEG + "\r\n") in a reusable buffer
  // to eliminate per-frame malloc/free churn and 3x tiny TCP writes.
  uint8_t *txBuf = nullptr;
  size_t txCap = 0;
  uint32_t fpsWinStart = millis();
  uint32_t fpsWinFrames = 0;

  while (client.connected() && !streamStopRequested) {
    const uint32_t t0 = millis();

    if (xSemaphoreTake(camMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
      vTaskDelay(pdMS_TO_TICKS(2));
      continue;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (fb == nullptr) {
      xSemaphoreGive(camMutex);
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }

    const size_t len = fb->len;
    const int hLen = snprintf(
        partHeader, sizeof(partHeader),
        "--" STREAM_BOUNDARY "\r\n"
        "Content-Type: image/jpeg\r\n"
        "Content-Length: %u\r\n\r\n",
        (unsigned)len);
    const size_t totalLen = (hLen > 0) ? ((size_t)hLen + len + 2U) : 0U;

    if (totalLen > 0 && totalLen > txCap) {
      const size_t newCap = totalLen + 4096U;
      uint8_t *nb = (uint8_t *)realloc(txBuf, newCap);
      if (nb != nullptr) {
        txBuf = nb;
        txCap = newCap;
      }
    }

    if (totalLen > 0 && txBuf != nullptr && txCap >= totalLen) {
      memcpy(txBuf, partHeader, (size_t)hLen);
      memcpy(txBuf + hLen, fb->buf, len);
      txBuf[hLen + len] = '\r';
      txBuf[hLen + len + 1] = '\n';
      esp_camera_fb_return(fb);
      xSemaphoreGive(camMutex);

      if (client.write(txBuf, totalLen) == 0) {
        break;
      }
    } else {
      const bool writeOk = (hLen > 0) &&
                           (client.write((const uint8_t *)partHeader, (size_t)hLen) > 0) &&
                           (client.write(fb->buf, len) > 0) &&
                           (client.write((const uint8_t *)"\r\n", 2) > 0);
      esp_camera_fb_return(fb);
      xSemaphoreGive(camMutex);
      if (!writeOk) {
        break;
      }
    }

    streamFrameCount++;
    fpsWinFrames++;
    const uint32_t winElapsed = (uint32_t)(millis() - fpsWinStart);
    if (winElapsed >= 1000U) {
      streamFps = (float)fpsWinFrames * 1000.0f / (float)winElapsed;
      fpsWinFrames = 0;
      fpsWinStart = millis();
    }

    const uint32_t elapsed = (uint32_t)(millis() - t0);
    if (elapsed < STREAM_TARGET_INTERVAL_MS) {
      vTaskDelay(pdMS_TO_TICKS(STREAM_TARGET_INTERVAL_MS - elapsed));
    } else {
      vTaskDelay(pdMS_TO_TICKS(1));
    }
  }

  free(txBuf);

  client.stop();
  if (streamTaskHandle == xTaskGetCurrentTaskHandle()) {
    streamTaskHandle = nullptr;
  }
  vTaskDelete(NULL);
}

static void startStreamTask(WiFiClient &client) {
  if (!camInitialized || camMutex == nullptr) {
    sendHttpError(client, 503, "Service Unavailable", "Camera not ready\n");
    return;
  }

  // Enforce 1 active stream task at a time: ask previous stream to exit
  if (streamTaskHandle != nullptr) {
    streamStopRequested = true;
    const uint32_t waitStart = millis();
    while (streamTaskHandle != nullptr &&
           (uint32_t)(millis() - waitStart) < 300U) {
      delay(5);
    }
  }
  streamStopRequested = false;

  WiFiClient *heapClient = new WiFiClient(client);
  if (heapClient == nullptr) {
    sendHttpError(client, 500, "Internal Server Error", "OOM\n");
    return;
  }

  const BaseType_t created = xTaskCreatePinnedToCore(
      streamTask,
      "cam_stream",
      4096,
      heapClient,
      1,
      &streamTaskHandle,
      1);

  if (created != pdPASS) {
    delete heapClient;
    streamTaskHandle = nullptr;
    sendHttpError(client, 503, "Service Unavailable", "Stream task failed\n");
  }
}

static void dispatchClient(WiFiClient &client) {
  client.setTimeout(100);
  const uint32_t startMs = millis();
  while (client.connected() && !client.available() &&
         (uint32_t)(millis() - startMs) < 100U) {
    delay(1);
  }
  if (!client.available()) {
    client.stop();
    return;
  }

  const String reqLine = client.readStringUntil('\n');
  // Drain remaining HTTP request headers
  while (client.available()) {
    const String hdr = client.readStringUntil('\n');
    if (hdr.length() <= 1 || hdr == "\r") {
      break;
    }
  }

  if (reqLine.startsWith("GET /health")) {
    handleHealth(client);
  } else if (reqLine.startsWith("GET /capture")) {
    applyRequestedResolution(reqLine);
    handleCapture(client);
  } else if (reqLine.startsWith("GET /stream")) {
    applyRequestedResolution(reqLine);
    startStreamTask(client);
  } else {
    sendHttpError(client, 404, "Not Found", "Not Found\n");
  }
}

void setup() {
  Serial.begin(115200);
  delay(50);

  if (strcmp(WIFI_SSID, "YOUR_HOTSPOT_SSID") == 0) {
    Serial.println("[CAM][WARN] Using placeholder WIFI_SSID from config.example.h; copy to config.h before flashing!");
  }

  camMutex = xSemaphoreCreateMutex();
  camInitialized = initCamera();

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const uint32_t wifiStartMs = millis();
  while (WiFi.status() != WL_CONNECTED &&
         (uint32_t)(millis() - wifiStartMs) < 10000U) {
    delay(100);
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[CAM] Wi-Fi connected. IP=");
    Serial.println(WiFi.localIP());
    if (MDNS.begin(CAM_MDNS_HOST)) {
      MDNS.addService("http", "tcp", 80);
      Serial.printf("[CAM] mDNS started: http://%s.local/\n", CAM_MDNS_HOST);
    }
  } else {
    Serial.println("[CAM][WARN] Wi-Fi connecting asynchronously...");
  }

  server.begin();
}

void loop() {
  static bool mdnsStarted = (WiFi.status() == WL_CONNECTED);
  if (!mdnsStarted && WiFi.status() == WL_CONNECTED) {
    mdnsStarted = true;
    Serial.print("[CAM] Wi-Fi connected. IP=");
    Serial.println(WiFi.localIP());
    if (MDNS.begin(CAM_MDNS_HOST)) {
      MDNS.addService("http", "tcp", 80);
      Serial.printf("[CAM] mDNS started: http://%s.local/\n", CAM_MDNS_HOST);
    }
  }

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  WiFiClient client = server.accept();
#else
  WiFiClient client = server.available();
#endif
  if (client) {
    dispatchClient(client);
  }
  delay(2);
}
