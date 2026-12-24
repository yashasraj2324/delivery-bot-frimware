/*
 * ESP32 DevKit UART2 <-> UDP4 HDLC Bridge for micro-ROS XRCE-DDS
 *
 * Wiring (SPEC.md):
 *   ESP32 GPIO16 (RX2) <- STM32 PA9  (USART1_TX)
 *   ESP32 GPIO17 (TX2) -> STM32 PA10 (USART1_RX)
 *   Common GND
 *
 * Framing (1:1 parity with stm32_rover_fw/Core/Src/hdlc.c):
 *   - Flag byte: 0x7E
 *   - Escape byte: 0x7D (escaped byte XOR 0x20)
 *   - CRC-16-CCITT: poly 0x1021, init 0xFFFF, MSB-first, no final XOR,
 *     appended little-endian (crc_lo, crc_hi)
 *   - Max unescaped HDLC frame (payload + 2-byte CRC): 4096 bytes
 *   - UART2 -> UDP4: emits 1 unframed XRCE-DDS packet per UDP4 datagram
 *   - UDP4 -> UART2: wraps 1 UDP4 datagram in HDLC and writes atomically
 *
 * NOTE: No HTTP / WebServer on this bridge ESP32.
 */

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <soc/soc.h>
#include <soc/rtc_cntl_reg.h>
#include <string.h>

#if __has_include("config.h")
#include "config.h"
#else
#include "config.example.h"
#warning "Using config.example.h placeholders; copy to config.h before flashing."
#endif

#ifndef LED_PIN
#define LED_PIN 2
#endif

static constexpr uint8_t  HDLC_FLAG_BYTE       = 0x7E;
static constexpr uint8_t  HDLC_ESC_BYTE        = 0x7D;
static constexpr uint8_t  HDLC_ESC_XOR         = 0x20;
static constexpr size_t   HDLC_MAX_FRAME_BYTES = 4096;
static constexpr uint16_t HDLC_CRC_INIT        = 0xFFFFU;
static constexpr uint16_t HDLC_CRC_POLY        = 0x1021U;

static constexpr uint32_t WDT_TIMEOUT_MS       = 5000U;
static constexpr uint32_t WIFI_RETRY_MS        = 5000U;
static constexpr uint32_t LED_BLINK_MS         = 250U;
static constexpr uint32_t OLED_REFRESH_MS      = 250U;
static constexpr uint32_t OLED_STATUS_MS       = 5000U;
static constexpr uint32_t OLED_FACE_MS         = 8000U;
static constexpr int      OLED_SDA_PIN         = 21;
static constexpr int      OLED_SCL_PIN         = 22;

struct HdlcDecoder {
  uint8_t  buf[HDLC_MAX_FRAME_BYTES];
  size_t   len;
  bool     in_frame;
  bool     escape_next;
  bool     overflow;
  uint32_t crc_errors;
  uint32_t overflow_errors;
};

static WiFiUDP     udp;
static IPAddress   agentIp;
static HdlcDecoder rxDec;
static uint8_t     udpRxBuf[HDLC_MAX_FRAME_BYTES];
static uint8_t     uartTxBuf[HDLC_MAX_FRAME_BYTES * 2U + 2U];

static bool        wifiWasConnected = false;
static uint32_t    lastReconnectAttemptMs = 0;
static uint32_t    lastLedToggleMs = 0;
static bool        ledState = false;

static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool        oledReady = false;
static uint32_t    lastOledMs = 0;
static uint32_t    txUdpPkts = 0;
static uint32_t    rxUdpPkts = 0;
static uint32_t    lastBridgeActivityMs = 0;
static uint32_t    udpTxFail = 0;
static uint32_t    maxLoopGapMs = 0;
static uint32_t    lastLoopMs = 0;
static uint32_t    lastStatsMs = 0;
static constexpr uint32_t STATS_PERIOD_MS = 2000U;

static void initOled() {
  Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
  Wire.setClock(400000);
  const uint8_t addrs[2] = {0x3C, 0x3D};
  for (uint8_t i = 0; i < 2; ++i) {
    Wire.beginTransmission(addrs[i]);
    if (Wire.endTransmission() == 0 && oled.begin(SSD1306_SWITCHCAPVCC, addrs[i])) {
      oledReady = true;
      oled.clearDisplay();
      oled.setTextColor(SSD1306_WHITE);
      oled.setTextSize(1);
      oled.setCursor(0, 0);
      oled.println("ROVER UART-UDP BRIDGE");
      oled.println("WiFi connecting...");
      oled.display();
      Serial.printf("[BRIDGE] SSD1306 OLED ready at 0x%02X (SDA=%d, SCL=%d)\n",
                    addrs[i], OLED_SDA_PIN, OLED_SCL_PIN);
      return;
    }
  }
  Serial.println("[BRIDGE] No SSD1306 OLED detected on I2C (21/22); continuing headless.");
}

static void drawBotFace(uint32_t nowMs, bool wifiOk, bool active) {
  oled.clearDisplay();

  // Tiny top-right link badge
  oled.setTextSize(1);
  oled.setCursor(98, 0);
  oled.print(active ? "ROS" : (wifiOk ? "NET" : "..."));

  // Periodic blink every ~2.75 s and gentle eye glance
  const uint32_t phase = nowMs % 2800U;
  const bool blinking = (phase >= 2600U);
  int16_t gazeX = 0;
  if ((nowMs / 1500U) % 4U == 1U) gazeX = -3;
  else if ((nowMs / 1500U) % 4U == 3U) gazeX = 3;

  const int16_t lx = 38 + gazeX;
  const int16_t rx = 90 + gazeX;
  const int16_t ey = 24;

  if (!wifiOk) {
    // Sleepy / searching eyes
    oled.fillRoundRect(lx - 13, ey - 2, 26, 5, 2, SSD1306_WHITE);
    oled.fillRoundRect(rx - 13, ey - 2, 26, 5, 2, SSD1306_WHITE);
    // Small 'o' mouth
    oled.drawCircle(64, 48, 5, SSD1306_WHITE);
  } else if (blinking) {
    oled.fillRoundRect(lx - 14, ey - 2, 28, 4, 2, SSD1306_WHITE);
    oled.fillRoundRect(rx - 14, ey - 2, 28, 4, 2, SSD1306_WHITE);
    oled.fillRoundRect(52, 47, 24, 4, 2, SSD1306_WHITE);
  } else {
    // Expressive rounded eyes
    oled.fillRoundRect(lx - 13, ey - 13, 26, 26, 7, SSD1306_WHITE);
    oled.fillRoundRect(rx - 13, ey - 13, 26, 26, 7, SSD1306_WHITE);
    // Cute pupils (happy crescent when active)
    if (active) {
      oled.fillCircle(lx + gazeX, ey + 7, 9, SSD1306_BLACK);
      oled.fillCircle(rx + gazeX, ey + 7, 9, SSD1306_BLACK);
    } else {
      oled.fillCircle(lx + gazeX, ey + 1, 5, SSD1306_BLACK);
      oled.fillCircle(rx + gazeX, ey + 1, 5, SSD1306_BLACK);
    }
    // Smile mouth
    oled.fillRoundRect(50, 46, 28, 6, 3, SSD1306_WHITE);
    oled.fillRect(52, 45, 24, 3, SSD1306_BLACK);
  }

  oled.display();
}

static void updateOled(uint32_t nowMs, bool wifiOk) {
  if (!oledReady || (uint32_t)(nowMs - lastOledMs) < OLED_REFRESH_MS) {
    return;
  }
  lastOledMs = nowMs;

  const bool active = wifiOk && lastBridgeActivityMs != 0 &&
                      ((uint32_t)(nowMs - lastBridgeActivityMs) < 2000U);

  // Alternate: 5s connection status -> 8s animated bot face
  const uint32_t cyclePos = nowMs % (OLED_STATUS_MS + OLED_FACE_MS);
  if (cyclePos >= OLED_STATUS_MS) {
    drawBotFace(nowMs, wifiOk, active);
    return;
  }

  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("ROVER BRIDGE ");
  oled.println(wifiOk ? "WIFI:OK" : "WIFI:..");

  oled.print("SSID: ");
  oled.println(WIFI_SSID);

  if (wifiOk) {
    oled.print("IP:   ");
    oled.println(WiFi.localIP());
    oled.print("AG:   ");
    oled.print(agentIp);
    oled.print(":");
    oled.println(AGENT_UDP_PORT);
    oled.printf("RSSI: %ld dBm\n", (long)WiFi.RSSI());
  } else {
    oled.println("IP:   ---.---.---.---");
    oled.println("Connecting WiFi...");
    oled.println("");
  }

  oled.printf("TX:%lu RX:%lu E:%lu\n",
              (unsigned long)txUdpPkts,
              (unsigned long)rxUdpPkts,
              (unsigned long)rxDec.crc_errors);
  oled.print("LINK: ");
  oled.println(active ? "ACTIVE (STM32<->ROS)" : (wifiOk ? "IDLE (WAIT STM32)" : "OFFLINE"));
  oled.display();
}

static uint16_t hdlcCrc16Ccitt(const uint8_t *data, size_t len) {
  uint16_t crc = HDLC_CRC_INIT;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x8000U) {
        crc = (uint16_t)((crc << 1) ^ HDLC_CRC_POLY);
      } else {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

static size_t hdlcEncode(const uint8_t *payload, size_t payloadLen,
                         uint8_t *outBuf, size_t outCap) {
  if (payload == nullptr || outBuf == nullptr || payloadLen == 0 ||
      payloadLen > (HDLC_MAX_FRAME_BYTES - 2U) || outCap < 4U) {
    return 0;
  }

  const uint16_t crc = hdlcCrc16Ccitt(payload, payloadLen);
  const uint8_t crcLo = (uint8_t)(crc & 0xFFU);
  const uint8_t crcHi = (uint8_t)((crc >> 8) & 0xFFU);

  size_t pos = 0;
  outBuf[pos++] = HDLC_FLAG_BYTE;

  auto emitStuffed = [&](uint8_t b) -> bool {
    if (b == HDLC_FLAG_BYTE || b == HDLC_ESC_BYTE) {
      if (pos + 2U > outCap) {
        return false;
      }
      outBuf[pos++] = HDLC_ESC_BYTE;
      outBuf[pos++] = (uint8_t)(b ^ HDLC_ESC_XOR);
    } else {
      if (pos + 1U > outCap) {
        return false;
      }
      outBuf[pos++] = b;
    }
    return true;
  };

  for (size_t i = 0; i < payloadLen; ++i) {
    if (!emitStuffed(payload[i])) {
      return 0;
    }
  }
  if (!emitStuffed(crcLo) || !emitStuffed(crcHi)) {
    return 0;
  }

  if (pos + 1U > outCap) {
    return 0;
  }
  outBuf[pos++] = HDLC_FLAG_BYTE;
  return pos;
}

static void hdlcDecoderInit(HdlcDecoder *dec) {
  if (dec == nullptr) {
    return;
  }
  dec->len = 0;
  dec->in_frame = false;
  dec->escape_next = false;
  dec->overflow = false;
  dec->crc_errors = 0;
  dec->overflow_errors = 0;
}

static void hdlcDecoderResetFrame(HdlcDecoder *dec, bool inFrame) {
  dec->len = 0;
  dec->in_frame = inFrame;
  dec->escape_next = false;
  dec->overflow = false;
}

/*
 * Feed one byte into the HDLC decoder.
 * Returns:
 *   1  if a complete, CRC-verified frame closed (outPayload/outLen populated)
 *   0  if still accumulating or empty 0x7E 0x7E flag sequence
 *  -1  on CRC, escape, or overflow error (auto-resets state while treating a
 *      closing 0x7E as the potential start of the next frame)
 */
static int hdlcDecoderFeed(HdlcDecoder *dec, uint8_t byte,
                           const uint8_t **outPayload, size_t *outLen) {
  if (dec == nullptr || outPayload == nullptr || outLen == nullptr) {
    return -1;
  }

  if (byte == HDLC_FLAG_BYTE) {
    if (!dec->in_frame) {
      hdlcDecoderResetFrame(dec, true);
      return 0;
    }

    if (dec->len == 0 && !dec->escape_next && !dec->overflow) {
      // Consecutive 0x7E flags; remain ready for next frame body
      return 0;
    }

    if (dec->overflow) {
      dec->overflow_errors++;
      hdlcDecoderResetFrame(dec, true);
      return -1;
    }

    if (dec->escape_next || dec->len < 2U) {
      dec->crc_errors++;
      hdlcDecoderResetFrame(dec, true);
      return -1;
    }

    const size_t payloadLen = dec->len - 2U;
    const uint16_t rxCrc = (uint16_t)dec->buf[payloadLen] |
                           ((uint16_t)dec->buf[payloadLen + 1U] << 8);
    const uint16_t calcCrc = hdlcCrc16Ccitt(dec->buf, payloadLen);

    if (rxCrc != calcCrc) {
      dec->crc_errors++;
      hdlcDecoderResetFrame(dec, true);
      return -1;
    }

    *outPayload = dec->buf;
    *outLen = payloadLen;
    hdlcDecoderResetFrame(dec, true);
    return 1;
  }

  if (!dec->in_frame) {
    return 0;
  }

  if (byte == HDLC_ESC_BYTE) {
    if (dec->escape_next) {
      // Invalid consecutive escape bytes; reset frame and wait for next 0x7E
      dec->crc_errors++;
      hdlcDecoderResetFrame(dec, false);
      return -1;
    }
    dec->escape_next = true;
    return 0;
  }

  if (dec->escape_next) {
    byte ^= HDLC_ESC_XOR;
    dec->escape_next = false;
  }

  if (!dec->overflow) {
    if (dec->len < HDLC_MAX_FRAME_BYTES) {
      dec->buf[dec->len++] = byte;
    } else {
      dec->overflow = true;
    }
  }
  return 0;
}

static void drainSerial2Rx() {
  while (Serial2.available() > 0) {
    (void)Serial2.read();
  }
}

static void initTaskWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  esp_task_wdt_config_t wdtCfg = {
    .timeout_ms = WDT_TIMEOUT_MS,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  (void)esp_task_wdt_reconfigure(&wdtCfg);
  if (esp_task_wdt_status(NULL) == ESP_ERR_NOT_FOUND) {
    (void)esp_task_wdt_add(NULL);
  }
#else
  (void)esp_task_wdt_init(WDT_TIMEOUT_MS / 1000U, true);
  (void)esp_task_wdt_add(NULL);
#endif
}

static IPAddress resolveAgentIp() {
#ifdef AGENT_IP
  if (strlen(AGENT_IP) > 0) {
    IPAddress overrideIp;
    if (overrideIp.fromString(AGENT_IP)) {
      return overrideIp;
    }
    Serial.printf("[BRIDGE][WARN] Invalid AGENT_IP '%s'; falling back to gateway.\n", AGENT_IP);
  }
#endif
  return WiFi.gatewayIP();
}

static void onWifiConnected() {
  agentIp = resolveAgentIp();
  udp.stop();
  udp.begin(AGENT_UDP_PORT);

  hdlcDecoderInit(&rxDec);
  drainSerial2Rx();

  ledState = true;
  digitalWrite(LED_PIN, HIGH);

  Serial.print("[BRIDGE] Wi-Fi connected. IP=");
  Serial.print(WiFi.localIP());
#ifdef AGENT_IP
  Serial.print(" Agent(override)=");
#else
  Serial.print(" Agent(GW)=");
#endif
  Serial.print(agentIp);
  Serial.print(":");
  Serial.println(AGENT_UDP_PORT);
}

static void handleWifiState(uint32_t nowMs) {
  const bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected) {
    if (!wifiWasConnected) {
      wifiWasConnected = true;
      onWifiConnected();
    }
    return;
  }

  if (wifiWasConnected) {
    wifiWasConnected = false;
    udp.stop();
    Serial.println("[BRIDGE] Wi-Fi disconnected; pausing UDP TX and reconnecting...");
  }

  // Blink onboard LED while disconnected
  if ((uint32_t)(nowMs - lastLedToggleMs) >= LED_BLINK_MS) {
    lastLedToggleMs = nowMs;
    ledState = !ledState;
    digitalWrite(LED_PIN, ledState ? HIGH : LOW);
  }

  // Non-blocking reconnect attempt
  if ((uint32_t)(nowMs - lastReconnectAttemptMs) >= WIFI_RETRY_MS) {
    lastReconnectAttemptMs = nowMs;
    WiFi.disconnect(false, false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Serial.begin(115200);
  delay(50);

  if (strcmp(WIFI_SSID, "YOUR_HOTSPOT_SSID") == 0) {
    Serial.println("[BRIDGE][WARN] Using placeholder WIFI_SSID from config.example.h; copy to config.h before flashing!");
  }

  initOled();
  delay(150);

  Serial2.setRxBufferSize(4096);
  Serial2.begin(UART_BAUD, SERIAL_8N1, 16, 17);
  drainSerial2Rx();

  hdlcDecoderInit(&rxDec);

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastReconnectAttemptMs = millis();

  initTaskWatchdog();
}

void loop() {
  const uint32_t nowMs = millis();
  if (lastLoopMs != 0 && (uint32_t)(nowMs - lastLoopMs) > maxLoopGapMs) {
    maxLoopGapMs = nowMs - lastLoopMs;
  }
  lastLoopMs = nowMs;
  handleWifiState(nowMs);

  const bool wifiOk = (WiFi.status() == WL_CONNECTED);

  // 1) UART2 -> UDP4 (1 valid HDLC frame -> 1 unframed UDP4 datagram)
  if (wifiOk) {
    if (agentIp == IPAddress(0, 0, 0, 0)) {
      agentIp = resolveAgentIp();
    }

    while (Serial2.available() > 0) {
      const int ch = Serial2.read();
      if (ch < 0) {
        break;
      }
      const uint8_t *payload = nullptr;
      size_t payloadLen = 0;
      const int res = hdlcDecoderFeed(&rxDec, (uint8_t)ch, &payload, &payloadLen);
      if (res == 1 && payloadLen > 0) {
        if (agentIp != IPAddress(0, 0, 0, 0)) {
          udp.beginPacket(agentIp, AGENT_UDP_PORT);
          udp.write(payload, payloadLen);
          if (!udp.endPacket()) {
            udpTxFail++;
          }
          txUdpPkts++;
          lastBridgeActivityMs = nowMs;
        }
      }
    }

    // 2) UDP4 -> UART2 (1 UDP4 datagram -> 1 HDLC frame written atomically)
    int pktSize = udp.parsePacket();
    while (pktSize > 0) {
      if ((size_t)pktSize <= (HDLC_MAX_FRAME_BYTES - 2U)) {
        const int readLen = udp.read(udpRxBuf, sizeof(udpRxBuf));
        if (readLen > 0) {
          const size_t frameLen = hdlcEncode(udpRxBuf, (size_t)readLen,
                                             uartTxBuf, sizeof(uartTxBuf));
          if (frameLen > 0) {
            Serial2.write(uartTxBuf, frameLen);
            rxUdpPkts++;
            lastBridgeActivityMs = nowMs;
          }
        }
      } else {
        // Oversized datagram: drain cleanly without overflowing buffers
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        udp.clear();
#else
        udp.flush();
#endif
      }
      pktSize = udp.parsePacket();
    }
  } else {
    // Discard stale incoming UART2 bytes while Wi-Fi is down so reconnect starts clean
    drainSerial2Rx();
    hdlcDecoderInit(&rxDec);
  }

  if ((uint32_t)(nowMs - lastStatsMs) >= STATS_PERIOD_MS) {
    lastStatsMs = nowMs;
    Serial.printf("[STATS] wifi=%d rssi=%ld tx=%lu rx=%lu txFail=%lu crc=%lu ovf=%lu maxLoopGap=%lums\n",
                  wifiOk ? 1 : 0, (long)WiFi.RSSI(), (unsigned long)txUdpPkts,
                  (unsigned long)rxUdpPkts, (unsigned long)udpTxFail,
                  (unsigned long)rxDec.crc_errors, (unsigned long)rxDec.overflow_errors,
                  (unsigned long)maxLoopGapMs);
    maxLoopGapMs = 0;
  }
  updateOled(nowMs, wifiOk);
  esp_task_wdt_reset();
  delay(1);
}
