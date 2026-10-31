/*
 * Ground Station - Heltec WiFi LoRa 32 V4
 *
 * Receives telemetry on XBee (GPIO44 RX / GPIO43 TX) and built-in SX1262 LoRa.
 * Also relays operator commands entered on USB Serial ("CMD_...") to the
 * flight computer over BOTH radios. The flight computer de-duplicates command
 * copies so a command received on both links executes only once.
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <string.h>
#include "LoRaWan_APP.h"

#define TEAM_ID "009"
#define XBEE_RX_PIN 44
#define XBEE_TX_PIN 43
#define MAX_PACKET_LEN 256

#define RF_FREQUENCY 865500000
#define LORA_TX_OUTPUT_POWER 14
#define LORA_BANDWIDTH 0
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 12
#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false
#define RX_TIMEOUT_VALUE 0

// Send each command twice over each radio; flight dedup suppresses repeats.
#define CMD_REPEAT_COUNT 2

HardwareSerial XBeeSerial(1);

struct RxLine {
  char data[MAX_PACKET_LEN];
  uint16_t len;
};

struct CmdPacket {
  char data[MAX_PACKET_LEN];
  uint16_t len;
};

static RadioEvents_t RadioEvents;
QueueHandle_t qPrint;
QueueHandle_t qXbeeCmdTx;
QueueHandle_t qLoraCmdTx;

volatile bool loraIdle = true;
volatile uint32_t lastLoraRxMs = 0;
#define LORA_PREFERRED_WINDOW_MS 1200

// Ground station XBEE test mode - only enabled by typing TEST on USB Serial
volatile bool gsXbeeTestActive = false;
volatile uint32_t gsXbeeTestStartMs = 0;
#define GS_XBEE_TEST_DURATION_MS 10000UL

#define GS_NO_DATA_TIMEOUT_MS 2000UL
#define GS_HEARTBEAT_INTERVAL_MS 1000UL
static const char NO_DATA_PACKET[] =
    "009,0,0,0.0,0.0,0.0,0.00,000000,0.000000,0.000000,0.0,0,"
    "0.0;0.0;0.0,0.0,0,0,0.0,0.0,0";
volatile uint32_t lastFlightRxMs = 0;

void enqueueLine(const char *data, uint16_t len) {
  if (qPrint == NULL || len == 0 || len >= MAX_PACKET_LEN) return;

  RxLine line;
  memcpy(line.data, data, len);
  line.len = len;
  xQueueSend(qPrint, &line, 0);
}

void PrintTask(void *pvParameters) {
  RxLine line;
  uint32_t lastOutputMs = 0;

  for (;;) {
    if (xQueueReceive(qPrint, &line, pdMS_TO_TICKS(100)) == pdTRUE) {
      Serial.write((const uint8_t *)line.data, line.len);
      Serial.write('\n');
      lastOutputMs = millis();
    } else {
      uint32_t now = millis();
      if ((now - lastFlightRxMs >= GS_NO_DATA_TIMEOUT_MS) &&
          (now - lastOutputMs >= GS_HEARTBEAT_INTERVAL_MS)) {
        Serial.write((const uint8_t *)NO_DATA_PACKET, strlen(NO_DATA_PACKET));
        Serial.write('\n');
        lastOutputMs = now;
      }
    }
  }
}

void OnLoRaRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  (void)snr;

  // In XBEE test mode, turn LoRa OFF - ignore all LoRa packets
  if (gsXbeeTestActive) {
    return;
  }

  if (size < 4 || size >= MAX_PACKET_LEN) return;
  if (memcmp(payload, "009,", 4) != 0) return;

  char pkt[MAX_PACKET_LEN];
  memcpy(pkt, payload, size);
  pkt[size] = '\0';

  // Replace last RSSI field with measured LoRa RSSI
  // Find last comma
  char *lastComma = strrchr(pkt, ',');
  if (lastComma != NULL) {
    // replace from lastComma+1 to end
    snprintf(lastComma + 1, MAX_PACKET_LEN - (lastComma - pkt + 1), "%d", (int)rssi);
  }

  uint32_t now = millis();
  lastFlightRxMs = now;
  lastLoraRxMs = now;
  enqueueLine((const char *)pkt, (uint16_t)strlen(pkt));
}

void OnLoRaTxDone() {
  loraIdle = true;
  Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnLoRaTxTimeout() {
  loraIdle = true;
  Radio.Rx(RX_TIMEOUT_VALUE);
}

void LoRaRxTask(void *pvParameters) {
  RadioEvents.RxDone = OnLoRaRxDone;
  RadioEvents.TxDone = OnLoRaTxDone;
  RadioEvents.TxTimeout = OnLoRaTxTimeout;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, LORA_TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);
  Radio.Rx(RX_TIMEOUT_VALUE);

  for (;;) {
    Radio.IrqProcess();

    CmdPacket cp;
    if (loraIdle && xQueueReceive(qLoraCmdTx, &cp, 0) == pdTRUE) {
      if (!gsXbeeTestActive && cp.len > 0) {
        loraIdle = false;
        Radio.Standby();
        Radio.Send((uint8_t *)cp.data, (uint8_t)cp.len);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void XBeeRxTask(void *pvParameters) {
  char line[MAX_PACKET_LEN];
  size_t idx = 0;
  bool overflow = false;

  for (;;) {
    while (XBeeSerial.available()) {
      char c = (char)XBeeSerial.read();

      if (c == '\n') {
        if (!overflow && idx >= 4 && memcmp(line, "009,", 4) == 0) {
          lastFlightRxMs = millis();
          if (gsXbeeTestActive) {
            // XBEE ONLY test mode - print the exact same packet as received
            enqueueLine(line, (uint16_t)idx);
          } else {
            // Prefer LoRa by default. If we received a LoRa packet recently,
            // drop the duplicate coming over XBee to avoid screaming both.
            if (lastLoraRxMs == 0 || (millis() - lastLoraRxMs) > LORA_PREFERRED_WINDOW_MS) {
              enqueueLine(line, (uint16_t)idx);
            }
            // else: ignore XBee duplicate while LoRa is active
          }
        }
        idx = 0;
        overflow = false;
      } else if (c != '\r') {
        if (idx < MAX_PACKET_LEN - 1) {
          line[idx++] = c;
        } else {
          overflow = true;
        }
      }
    }

    // Relay queued commands to the flight computer over XBee.
    CmdPacket cp;
    while (xQueueReceive(qXbeeCmdTx, &cp, 0) == pdTRUE) {
      if (cp.len > 0) XBeeSerial.println(cp.data);
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void GSSerialCmdTask(void *pvParameters) {
  char line[MAX_PACKET_LEN];
  int idx = 0;

  for (;;) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        line[idx] = '\0';
        if (idx > 0 && strcmp(line, "TEST_XBEE") == 0) {
          if (!gsXbeeTestActive) {
            gsXbeeTestActive = true;
            gsXbeeTestStartMs = millis();
            const char *msg1 = "[GS] XBEE ONLY test enabled (LoRa OFF) for 10s\n";
            enqueueLine(msg1, (uint16_t)strlen(msg1));
          } else {
            gsXbeeTestStartMs = millis(); // extend/reset
            const char *msg2 = "[GS] XBEE ONLY test reset to 10s\n";
            enqueueLine(msg2, (uint16_t)strlen(msg2));
          }
        } else if (idx > 0 && strcmp(line, "TEST") == 0) {
          // TEST means simulated flight on the flight computer. Keep the
          // ground-station XBee-only diagnostic under TEST_XBEE.
          CmdPacket cp;
          strcpy(cp.data, "CMD_SET_TEST_MODE");
          cp.len = (uint16_t)strlen(cp.data);
          for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
            xQueueSend(qXbeeCmdTx, &cp, 0);
            xQueueSend(qLoraCmdTx, &cp, 0);
          }
          const char *msg = "[GS] simulated-flight command relayed\n";
          enqueueLine(msg, (uint16_t)strlen(msg));
        } else if (idx > 0 && strcmp(line, "XBEE_ONLY") == 0) {
          // Ask the flight computer to pause LoRa telemetry TX for 10s while
          // preserving normal dual-radio operation outside the test window.
          CmdPacket cp;
          strcpy(cp.data, "CMD_XBEE_ONLY");
          cp.len = (uint16_t)strlen(cp.data);
          for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
            xQueueSend(qXbeeCmdTx, &cp, 0);
            if (!gsXbeeTestActive) xQueueSend(qLoraCmdTx, &cp, 0);
          }
          const char *msg = "[GS] XBEE_ONLY (10s) request relayed\n";
          enqueueLine(msg, (uint16_t)strlen(msg));
        } else if (idx > 0 && strcmp(line, "DEPLOY") == 0) {
          // Bare operator command maps to the flight computer's explicit
          // one-shot P2 release override.
          CmdPacket cp;
          strcpy(cp.data, "CMD_P2_DEPLOY");
          cp.len = (uint16_t)strlen(cp.data);
          for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
            xQueueSend(qXbeeCmdTx, &cp, 0);
            if (!gsXbeeTestActive) xQueueSend(qLoraCmdTx, &cp, 0);
          }
          const char *msg = "[GS] DEPLOY request relayed; awaiting flight/S3 acknowledgement\n";
          enqueueLine(msg, (uint16_t)strlen(msg));
        } else if (idx > 0 && strcmp(line, "HARDTEST") == 0) {
          CmdPacket cp;
          strcpy(cp.data, "CMD_HARDTEST");
          cp.len = (uint16_t)strlen(cp.data);
          for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
            xQueueSend(qXbeeCmdTx, &cp, 0);
            if (!gsXbeeTestActive) xQueueSend(qLoraCmdTx, &cp, 0);
          }
          const char *msg = "[GS] HARDTEST request relayed; awaiting flight/S3 acknowledgement\n";
          enqueueLine(msg, (uint16_t)strlen(msg));
        } else if (idx > 4 && strncmp(line, "CMD_", 4) == 0) {
          CmdPacket cp;
          strncpy(cp.data, line, MAX_PACKET_LEN - 1);
          cp.data[MAX_PACKET_LEN - 1] = '\0';
          cp.len = (uint16_t)strlen(cp.data);

          // Repeat for link reliability. The flight computer suppresses
          // duplicates received on XBee + LoRa within CMD_DEDUP_WINDOW_MS.
          for (int i = 0; i < CMD_REPEAT_COUNT; i++) {
            xQueueSend(qXbeeCmdTx, &cp, 0);
            if (!gsXbeeTestActive) xQueueSend(qLoraCmdTx, &cp, 0);
          }

          char msg[96];
          snprintf(msg, sizeof(msg), "[GS] relayed %s (x%d)\n",
                   cp.data, CMD_REPEAT_COUNT);
          enqueueLine(msg, (uint16_t)strlen(msg));
        }
        idx = 0;
      } else if (idx < MAX_PACKET_LEN - 1) {
        line[idx++] = c;
      }
    }

    if (gsXbeeTestActive) {
      if (millis() - gsXbeeTestStartMs >= GS_XBEE_TEST_DURATION_MS) {
        gsXbeeTestActive = false;
        const char *msg3 = "[GS] XBEE ONLY test disabled (LoRa ON)\n";
        enqueueLine(msg3, (uint16_t)strlen(msg3));
      }
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  Serial.begin(115200);

  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  XBeeSerial.begin(115200, SERIAL_8N1, XBEE_RX_PIN, XBEE_TX_PIN);

  qPrint = xQueueCreate(32, sizeof(RxLine));
  qXbeeCmdTx = xQueueCreate(16, sizeof(CmdPacket));
  qLoraCmdTx = xQueueCreate(16, sizeof(CmdPacket));

  xTaskCreate(PrintTask, "PrintTask", 4096, NULL, 1, NULL);
  xTaskCreate(GSSerialCmdTask, "GSSerialCmdTask", 3072, NULL, 2, NULL);
  xTaskCreate(XBeeRxTask, "XBeeRxTask", 4096, NULL, 3, NULL);
  xTaskCreate(LoRaRxTask, "LoRaRxTask", 4096, NULL, 4, NULL);
}

void loop() {
  vTaskDelete(NULL);
}
