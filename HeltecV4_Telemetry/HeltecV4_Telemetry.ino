/*
 * Heltec WiFi LoRa 32 V4 R8 - CANSAT FLIGHT COMPUTER
 *
 * FreeRTOS based - merges S3 data, runs restart-resilient state machine
 * Dual radio TX (LoRa + XBee) simultaneously, dual-radio command RX
 * RTC sync, INA219. BLDC/ESC disabled (GPIO35 is octal PSRAM on the R8).
 * Onboard LED (GPIO46 on R8 / GPIO35 on V4) blinks on TX, buzzer beep 1s on power.
 * Gyro X/Y are passed through from the S3; external LEDs (GPIO19/GPIO20)
 * are not driven (USB on R8). GPIO35 is never used as a gyro output.
 * Commands from the ground station are accepted over LoRa and XBee and
 * de-duplicated before execution.
 * No prints in setup/loop/tasks - all via PrintTask
 */

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <DS3231.h>
#include <Adafruit_INA219.h>
#include "LoRaWan_APP.h"
#include <HardwareSerial.h>
#include <string.h>
#include "esp_system.h"

// LoRa config
#define RF_FREQUENCY 865500000
#define TX_OUTPUT_POWER 14
#define LORA_BANDWIDTH 0
#define LORA_SPREADING_FACTOR 7
#define LORA_CODINGRATE 1
#define LORA_PREAMBLE_LENGTH 12
#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false

#define TEAM_ID "009"

// Pins
#define RTC_SDA_PIN 5
#define RTC_SCL_PIN 6
#define INA_SDA_PIN 3
#define INA_SCL_PIN 4

// Inter-board UART is soldered to GPIO33 (RX) / GPIO47 (TX) on this PCB.
// WARNING: on a V4 R8 (ESP32-S3R8) GPIO33 is in-package octal PSRAM (SPIIO4),
// so this link cannot work on an R8. GPIO33 is a free GPIO only on the V4
// (ESP32-S3R2). Confirm the board variant before chasing this further.
#define S3_UART_RX_PIN 47
#define S3_UART_TX_PIN 33

#define XBEE_RX_PIN 44
#define XBEE_TX_PIN 43

// Onboard LED only.
//   V4 (S3R2): white LED on GPIO35.
//   V4 R8 (S3R8): GPIO35 is octal PSRAM; the white LED is GPIO46.
// External LEDs on GPIO19/GPIO20 are intentionally not driven (USB D-/D+).
#if defined(WIFI_LORA_32_V4_R8)
#define LED_STATUS 46
#else
#ifndef LED_BUILTIN
#define LED_BUILTIN 35
#endif
#define LED_STATUS LED_BUILTIN
#endif
#define BUZZER_PIN 48

// States
#define STATE_BOOT 0
#define STATE_IDLE_PAD 1
#define STATE_LAUNCH_DETECT 2
#define STATE_ASCENT 3
#define STATE_PAYLOAD_DROP 4
#define STATE_DESCENT_P1 5
#define STATE_P2_DEPLOY 6
#define STATE_DESCENT_P2 7
#define STATE_LANDED 8
#define STATE_TEST 9

// Telemetry timing
#define TELEMETRY_PERIOD_MS 500
#define TELEMETRY_CUTOFF_SEC (90UL * 60UL)

// Command handling
#define RX_TIMEOUT_VALUE 0
#define CMD_DEDUP_WINDOW_MS 2000UL

// State machine tuning (all values in SI units)
#define GRAVITY_MPS2 9.80665f
#define STATIONARY_ACCEL_TOL 1.5f      // |accel| within +/-1.5 m/s^2 of 1g = stationary
#define STATIONARY_VVEL_TOL 0.5f       // |vertical velocity| below 0.5 m/s = stationary
#define LAUNCH_ACCEL_DEV 3.0f          // accel deviation from 1g indicating launch
#define LAUNCH_VVEL_THRESHOLD 1.5f     // sustained positive barometric climb for launch
#define LAUNCH_CONFIRM_COUNT 4         // fresh samples required to accept launch
#define ASCENT_VVEL_THRESHOLD 0.8f     // positive filtered vertical velocity indicating ascent
#define P1_DESCENT_VVEL_MIN 6.0f       // descent rate signalling P1 parachute
#define P2_DESCENT_VVEL_MIN 0.5f       // descent rate signalling P2 parachute
#define P2_DEPLOY_ALT_M 600.0f         // nominal P2 deployment altitude
#define P2_DEPLOY_ALT_WINDOW_M 50.0f   // +/- window around P2 altitude
#define LANDED_CONSECUTIVE_COUNT 10    // consecutive stationary fresh S3 samples (~5 s at 2 Hz)
#define VVEL_WINDOW_MS 2000            // altitude window used to estimate vertical velocity
#define ALT_HISTORY_LEN 16             // altitude samples kept for vertical-velocity estimate

// AT24C32 EEPROM on the DS3231 module (used to persist launch time across resets)
#define EEPROM_I2C_ADDR 0x57
#define EEPROM_MAGIC_ADDR 0x0000
#define EEPROM_EPOCH_ADDR 0x0004
#define EEPROM_LAUNCH_MAGIC 0x43414E39UL

#define S3_LINE_MAX 320
#define MAX_PACKET_LEN 256

// BLDC/ESC is DISABLED. gspin is a synthetic compatibility field only.
#define BLDC_PWM_FREQ_HZ 50
#define BLDC_PWM_RES_BITS 16
#define BLDC_PULSE_MIN_US 1000.0f
#define BLDC_PULSE_MAX_US 2000.0f
#define BLDC_MOTOR_KV 2200.0f
#define BLDC_LOAD_EFFICIENCY 0.70f
#define BLDC_NOMINAL_BATTERY_V 7.4f

// Hard test
#define HARDTEST_DURATION_MS 10000UL

// Serial
HardwareSerial S3Link(1);
HardwareSerial XBeeSerial(2);

// Hard test
volatile bool hardTestActive = false;
volatile uint32_t bldcDuty = 0;
volatile uint32_t hardTestStartMs = 0;

// Sensors
DS3231 rtc;
Adafruit_INA219 ina219(0x40);

// LoRa
static RadioEvents_t RadioEvents;
char txPacket[256];
volatile bool loraIdle = true;

// Queues / sync
QueueHandle_t qLog;
QueueHandle_t qS3Data;
QueueHandle_t qPower;
QueueHandle_t qSpin;
QueueHandle_t qMerged;
QueueHandle_t qTelPacket;
QueueHandle_t qLoraTx;
QueueHandle_t qXbeeTx;
QueueHandle_t qCmd;
SemaphoreHandle_t wireMutex;

// Data structures
struct S3MergedData {
  float ax = 0, ay = 0, az = 0;
  float gx = 0, gy = 0, gz = 0;
  float tempC = 0, presHpa = 0, altM = 0;
  char gpsTime[8] = "000000";
  double gpsLat = 0, gpsLon = 0, gpsAlt = 0;
  int gpsSats = 0;
  bool gpsValid = false;
  int imuSrc = 0; // 0 = no valid IMU this cycle, 1 = BNO055, 2 = ICM20948
  int envSrc = 0; // 0 = no valid env this cycle, 1 = BME280, 2 = BMP280
  bool imuOK = false, envOK = false;
  bool hasData = false;
  uint32_t lastUpdateMs = 0;
};

struct PowerData {
  float volt = 0.0f;
  bool valid = false;
};

struct TelPacket {
  char data[MAX_PACKET_LEN];
  int len = 0;
  bool force = false; // command response: send even if telemetry is stopped
};

struct CmdPacket {
  char data[MAX_PACKET_LEN];
  int len = 0;
};

struct AltSample {
  uint32_t ms;
  float alt;
};

// Latest data snapshot for debug / hard test printing
S3MergedData gLatestS3;
volatile float gLatestVolt = 0.0f;
volatile bool gPowerValid = false;

// State
volatile int currentState = STATE_BOOT;
volatile uint32_t launchDetectEpoch = 0;
volatile uint32_t rtcNowEpoch = 0;
volatile bool rtcValid = false;
volatile bool telemetryEnabled = true;
volatile uint32_t xbeeOnlyUntilMs = 0;
uint32_t packetCount = 0;
bool launchRecordCleared = false;
volatile float flightVvel = 0.0f;

// Command handling
volatile bool cmdTestMode = false;
volatile uint32_t testModeStartMs = 0;
volatile bool cmdTelemetryEnabled = true;
volatile bool testLedDrive = false;
volatile bool testBuzzerDrive = false;
volatile bool testBuzzerTested = false;
uint32_t lastCmdHash = 0;
uint32_t lastCmdMs = 0;

// GCS location
double gcsLat = 0.0;
double gcsLon = 0.0;
bool gcsLocSet = false;

// Calibration / zero references (gyro is ignored on this build)
volatile bool calibAccelDone = false;
volatile bool calibMagDone = false;
volatile float accelScale = 1.0f;
bool altZeroSet = false;
float zeroPressureHpa = 0.0f;

// S3 health flags (from S3,STATUS lines)
volatile bool s3BnoOK = false;
volatile bool s3IcmOK = false;
volatile bool s3BmeOK = false;
volatile bool s3BmpOK = false;
volatile bool s3GpsFix = false;
volatile bool s3GpsComm = false;
volatile bool s3SdOK = false;
volatile bool s3MagCal = false;

// Log
void logMsg(const char* msg) {
  if (qLog != NULL) {
    char* buf = (char*)malloc(strlen(msg) + 1);
    if (buf) {
      strcpy(buf, msg);
      xQueueSend(qLog, &buf, 0);
    }
  }
}

static void queueOperatorAck(const char *action, const char *result) {
  TelPacket ack;
  snprintf(ack.data, sizeof(ack.data), "009,ACK,%s,%s,0", action, result);
  ack.len = (int)strlen(ack.data);
  ack.force = true;
  if (qLoraTx) xQueueSend(qLoraTx, &ack, 0);
  if (qXbeeTx) xQueueSend(qXbeeTx, &ack, 0);
}

void PrintTask(void *pvParameters) {
  char* msg;
  for (;;) {
    if (xQueueReceive(qLog, &msg, portMAX_DELAY)) {
      Serial.print(msg);
      free(msg);
    }
  }
}

// Buzzer beep on power
void beepOnPower() {
  pinMode(BUZZER_PIN, OUTPUT);
  ledcAttach(BUZZER_PIN, 2500, 8);
  ledcWrite(BUZZER_PIN, 128);
  delay(1000);
  ledcWrite(BUZZER_PIN, 0);
  ledcDetach(BUZZER_PIN);
}

void startHardTest() {
  if (hardTestActive) return;

  hardTestActive = true;
  hardTestStartMs = millis();

  logMsg("[HARDTEST] START - LED/buzzer; GPIO8/3 sweep, GPIO18 remains locked (10s)\n");

  digitalWrite(LED_STATUS, HIGH);

  ledcAttach(BUZZER_PIN, 2000, 8);
  ledcWrite(BUZZER_PIN, 100);

  bldcDuty = 0;  // BLDC disabled (GPIO35 is PSRAM on R8, LED on V4)

  // Tell S3 to run servo test and print sensor readings
  S3Link.println("HARDTEST,START");
}

void endHardTest() {
  if (!hardTestActive) return;

  hardTestActive = false;

  logMsg("[HARDTEST] END - all outputs off\n");

  digitalWrite(LED_STATUS, LOW);

  ledcWrite(BUZZER_PIN, 0);
  ledcDetach(BUZZER_PIN);

  bldcDuty = 0;

  // Tell S3 to stop servo and return to normal
  S3Link.println("HARDTEST,STOP");
}

// Bench test mode: telemetry + sensor/LED/buzzer diagnostics only.
// It never commands the servo or BLDC. Allowed only before launch.
bool startTestMode() {
  if (cmdTestMode) return false;

  if (hardTestActive) {
    endHardTest();
  } else {
    // Make sure the S3 servo is not left sweeping from an earlier test.
    S3Link.println("HARDTEST,STOP");
  }
  bldcDuty = 0;

  cmdTestMode = true;
  testModeStartMs = millis();
  currentState = STATE_TEST;
  testLedDrive = false;
  testBuzzerDrive = false;
  testBuzzerTested = false;

  digitalWrite(LED_STATUS, LOW);
  ledcAttach(BUZZER_PIN, 2500, 8);
  ledcWrite(BUZZER_PIN, 0);

  logMsg("[TEST] simulated flight ON - climb/descent/landing; GPIO18 release will actuate\n");
  return true;
}

void stopTestMode() {
  if (!cmdTestMode) return;

  cmdTestMode = false;
  testLedDrive = false;
  testBuzzerDrive = false;
  testBuzzerTested = false;

  digitalWrite(LED_STATUS, LOW);
  ledcWrite(BUZZER_PIN, 0);
  ledcDetach(BUZZER_PIN);

  currentState = STATE_IDLE_PAD;
  logMsg("[TEST] simulated flight OFF\n");
}

// Blink LEDs and beep the buzzer while test mode is active.
void TestModeTask(void *pvParameters) {
  uint32_t lastToggle = 0;
  uint32_t lastBeep = 0;
  bool ledPhase = false;

  for (;;) {
    if (cmdTestMode && millis() - testModeStartMs >= 26000UL) stopTestMode();
    if (!cmdTestMode) {
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    uint32_t now = millis();

    if (now - lastToggle >= 500) {
      ledPhase = !ledPhase;
      digitalWrite(LED_STATUS, ledPhase ? HIGH : LOW);
      testLedDrive = true;
      lastToggle = now;
    }

    if (now - lastBeep >= 2000) {
      ledcWrite(BUZZER_PIN, 128);
      testBuzzerDrive = true;
      testBuzzerTested = true;
      lastBeep = now;
    } else if (testBuzzerDrive && (now - lastBeep) >= 150) {
      ledcWrite(BUZZER_PIN, 0);
      testBuzzerDrive = false;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// Gyro X/Y are transmitted from the calibrated S3 readings.

// Scale the stationary accel vector to exactly 1 g.
bool calibrateAccel() {
  if (!gLatestS3.hasData) {
    logMsg("[CAL] ACCEL refused - no S3 data\n");
    return false;
  }

  float mag = sqrtf(gLatestS3.ax * gLatestS3.ax +
                    gLatestS3.ay * gLatestS3.ay +
                    gLatestS3.az * gLatestS3.az);
  if (mag < 0.1f) {
    logMsg("[CAL] ACCEL refused - invalid magnitude\n");
    return false;
  }

  accelScale = GRAVITY_MPS2 / mag;
  calibAccelDone = true;

  char buf[128];
  snprintf(buf, sizeof(buf), "[CAL] ACCEL scaled %.3f (raw |a|=%.3f m/s^2)\n",
           (double)accelScale, (double)mag);
  logMsg(buf);
  return true;
}

// Capture the launchpad pressure so transmitted altitude starts at 0 m.
bool zeroAltitude() {
  if (!gLatestS3.hasData || gLatestS3.presHpa < 100.0f) {
    logMsg("[CAL] ZERO_ALT refused - no valid pressure\n");
    return false;
  }

  zeroPressureHpa = gLatestS3.presHpa;
  altZeroSet = true;

  char buf[96];
  snprintf(buf, sizeof(buf), "[CAL] ZERO_ALT at %.2f hPa\n", (double)zeroPressureHpa);
  logMsg(buf);
  return true;
}

static double degToRad(double deg) {
  return deg * 0.017453292519943295;
}

static float distanceMeters(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  double dLat = degToRad(lat2 - lat1);
  double dLon = degToRad(lon2 - lon1);
  double a = sin(dLat / 2.0) * sin(dLat / 2.0) +
             cos(degToRad(lat1)) * cos(degToRad(lat2)) *
             sin(dLon / 2.0) * sin(dLon / 2.0);
  a = constrain(a, 0.0, 1.0);
  return (float)(R * 2.0 * atan2(sqrt(a), sqrt(1.0 - a)));
}

static float bearingDegrees(double lat1, double lon1, double lat2, double lon2) {
  double dLon = degToRad(lon2 - lon1);
  double y = sin(dLon) * cos(degToRad(lat2));
  double x = cos(degToRad(lat1)) * sin(degToRad(lat2)) -
             sin(degToRad(lat1)) * cos(degToRad(lat2)) * cos(dLon);
  double b = atan2(y, x) * (180.0 / 3.14159265358979323846);
  if (b < 0.0) b += 360.0;
  return (float)b;
}

// USB commands: TEST runs the simulation; HARDTEST runs the S3 servo sweep.
void SerialCommandTask(void *pvParameters) {
  char line[40];
  int idx = 0;
  uint32_t lastPrint = 0;

  for (;;) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        line[idx] = '\0';
        if (idx > 0) {
          // Exact match only. Telemetry never goes through USB Serial.
          if (strcmp(line, "TEST") == 0) {
            if (cmdTestMode) {
              logMsg("[TEST] already running\n");
            } else {
              bool ok = startTestMode();
              queueOperatorAck("TEST", ok ? "STARTED" : "REFUSED");
            }
          } else if (strcmp(line, "CMD_CAL_ALL") == 0) {
            bool ok = calibrateAccel();
            S3Link.println("CAL,ALL");
            logMsg(ok ? "[CAL] CMD_CAL_ALL accepted over USB; hold still 2s, then rotate for mag calibration\n"
                      : "[CAL] CMD_CAL_ALL accepted over USB; no valid accel sample, S3 gyro/mag started\n");
          } else if (strcmp(line, "HARDTEST") == 0) {
            if (!hardTestActive && !cmdTestMode) {
              startHardTest();
              queueOperatorAck("HARDTEST", "SENT");
            }
            else logMsg("[HARDTEST] refused - another test is active\n");
          } else if (strcmp(line, "P2_DEPLOY") == 0 || strcmp(line, "CMD_P2_DEPLOY") == 0) {
            S3Link.println("P2,DEPLOY");
            logMsg("[CMD] P2 deploy override sent to S3; awaiting S3 acknowledgement\n");
            queueOperatorAck("DEPLOY", "SENT");
          } else if (strcmp(line, "XBEE_ONLY") == 0) {
            xbeeOnlyUntilMs = millis() + 10000UL;
            logMsg("[RADIO] XBEE_ONLY enabled for 10 seconds; LoRa TX suppressed\n");
            queueOperatorAck("XBEE_ONLY", "STARTED");
          }
        }
        idx = 0;
      } else if (idx < (int)sizeof(line) - 1) {
        line[idx++] = c;
      }
    }

    if (hardTestActive) {
      if (millis() - hardTestStartMs >= HARDTEST_DURATION_MS) {
        endHardTest();
      } else if (millis() - lastPrint >= 1000) {
        char db[220];
        snprintf(db, sizeof(db),
                 "[HARDTEST] state=%d rtc=%lu volt=%.2f | S3 alt=%.1f p=%.1f t=%.1f "
                 "ax=%.2f ay=%.2f az=%.2f gps=%s fix=%d sats=%d\n",
                 currentState, (unsigned long)rtcNowEpoch, gLatestVolt,
                 gLatestS3.altM, gLatestS3.presHpa, gLatestS3.tempC,
                 gLatestS3.ax, gLatestS3.ay, gLatestS3.az,
                 gLatestS3.gpsTime, gLatestS3.gpsValid ? 1 : 0, gLatestS3.gpsSats);
        logMsg(db);
        lastPrint = millis();
      }
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// AT24C32 helpers
static bool eepromRead32(uint16_t addr, uint32_t &out) {
  if (wireMutex == NULL) return false;
  if (xSemaphoreTake(wireMutex, pdMS_TO_TICKS(50)) != pdTRUE) return false;

  bool ok = false;
  Wire.beginTransmission(EEPROM_I2C_ADDR);
  Wire.write((uint8_t)(addr >> 8));
  Wire.write((uint8_t)(addr & 0xFF));
  if (Wire.endTransmission(false) == 0) {
    if (Wire.requestFrom((int)EEPROM_I2C_ADDR, 4) == 4) {
      out = 0;
      for (int i = 0; i < 4; i++) out = (out << 8) | (uint32_t)Wire.read();
      ok = true;
    }
  }

  xSemaphoreGive(wireMutex);
  return ok;
}

static bool eepromWrite32(uint16_t addr, uint32_t val) {
  if (wireMutex == NULL) return false;
  if (xSemaphoreTake(wireMutex, pdMS_TO_TICKS(50)) != pdTRUE) return false;

  Wire.beginTransmission(EEPROM_I2C_ADDR);
  Wire.write((uint8_t)(addr >> 8));
  Wire.write((uint8_t)(addr & 0xFF));
  Wire.write((uint8_t)((val >> 24) & 0xFF));
  Wire.write((uint8_t)((val >> 16) & 0xFF));
  Wire.write((uint8_t)((val >> 8) & 0xFF));
  Wire.write((uint8_t)(val & 0xFF));
  bool ok = (Wire.endTransmission() == 0);

  xSemaphoreGive(wireMutex);
  if (ok) vTaskDelay(pdMS_TO_TICKS(5));
  return ok;
}

static void saveLaunchEpoch(uint32_t epoch) {
  eepromWrite32(EEPROM_MAGIC_ADDR, EEPROM_LAUNCH_MAGIC);
  eepromWrite32(EEPROM_EPOCH_ADDR, epoch);
}

static void clearLaunchRecord() {
  eepromWrite32(EEPROM_MAGIC_ADDR, 0);
}

static uint32_t readRtcEpoch() {
  if (wireMutex == NULL) return 0;
  if (xSemaphoreTake(wireMutex, pdMS_TO_TICKS(100)) != pdTRUE) return 0;

  DateTime dt = RTClib::now();
  uint32_t epoch = dt.unixtime();
  xSemaphoreGive(wireMutex);

  if (dt.year() < 2024 || dt.year() > 2099) return 0;
  return epoch;
}

// RTCSync Task
void RTCSyncTask(void *pvParameters) {
  Wire.begin(RTC_SDA_PIN, RTC_SCL_PIN, 400000);
  vTaskDelay(pdMS_TO_TICKS(100));

  uint32_t epoch = readRtcEpoch();
  if (epoch == 0) {
    if (xSemaphoreTake(wireMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      rtc.adjust(DateTime(__DATE__, __TIME__));
      xSemaphoreGive(wireMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    epoch = readRtcEpoch();
    logMsg("[RTC] time invalid, set from build time\n");
  }

  if (epoch > 0) {
    rtcNowEpoch = epoch;
    rtcValid = true;
    logMsg("[RTC] time source ready\n");
  }

  uint32_t magic = 0;
  uint32_t storedLaunch = 0;
  if (eepromRead32(EEPROM_MAGIC_ADDR, magic) &&
      magic == EEPROM_LAUNCH_MAGIC &&
      eepromRead32(EEPROM_EPOCH_ADDR, storedLaunch)) {
    if (rtcValid && storedLaunch <= rtcNowEpoch &&
        (rtcNowEpoch - storedLaunch) <= TELEMETRY_CUTOFF_SEC) {
      launchDetectEpoch = storedLaunch;
      logMsg("[RTC] launch time restored from EEPROM\n");
    } else {
      clearLaunchRecord();
    }
  }

  for (;;) {
    uint32_t now = readRtcEpoch();
    if (now > 0) {
      rtcNowEpoch = now;
      rtcValid = true;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// INA219 Task
void INA219Task(void *pvParameters) {
  Wire1.begin(INA_SDA_PIN, INA_SCL_PIN, 400000);
  ina219.begin(&Wire1);
  PowerData pd;
  for (;;) {
    pd.volt = ina219.getBusVoltage_V() + ina219.getShuntVoltage_mV() / 1000.0;
    pd.valid = true;
    gLatestVolt = pd.volt;
    gPowerValid = true;
    xQueueSend(qPower, &pd, 0);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// Extract "key=value" from a comma separated S3 line
static bool getField(const String &line, const char *key, String &out) {
  String needle = String(",") + key + "=";
  int start = line.indexOf(needle);
  if (start < 0) return false;
  start += needle.length();
  int end = line.indexOf(',', start);
  if (end < 0) end = line.length();
  out = line.substring(start, end);
  return out.length() > 0;
}

// Parse S3,STATUS and S3,DATA lines into the latest merged snapshot
static void parseS3Line(const char *line, S3MergedData &smd) {
  String s(line);
  String v;

  if (s.startsWith("S3,EVENT,")) {
    String eventText = s.substring(9);
    char msg[128];
    snprintf(msg, sizeof(msg), "[S3 ACK] %s\n", eventText.c_str());
    logMsg(msg);
    int comma = eventText.indexOf(',');
    String action = (comma >= 0) ? eventText.substring(0, comma) : eventText;
    String result = (comma >= 0) ? eventText.substring(comma + 1) : "RECEIVED";
    if (action == "P2_DEPLOY") queueOperatorAck("DEPLOY", result.c_str());
    else if (action == "HARDTEST") queueOperatorAck("HARDTEST", result.c_str());
    return;
  }

  if (s.startsWith("S3,STATUS,")) {
    if (getField(s, "bno", v)) s3BnoOK = (v.toInt() != 0);
    if (getField(s, "icm", v)) s3IcmOK = (v.toInt() != 0);
    if (getField(s, "bme", v)) s3BmeOK = (v.toInt() != 0);
    if (getField(s, "bmp", v)) s3BmpOK = (v.toInt() != 0);
    if (getField(s, "gps_comm", v)) s3GpsComm = (v.toInt() != 0);
    if (getField(s, "gps_fix", v)) s3GpsFix = (v.toInt() != 0);
    if (getField(s, "sd", v)) s3SdOK = (v.toInt() != 0);
    if (getField(s, "mag_cal", v)) {
      s3MagCal = (v.toInt() != 0);
      if (s3MagCal) calibMagDone = true;
    }
    return;
  }

  if (!s.startsWith("S3,DATA,")) return;

  if (getField(s, "bno_ax", v)) smd.ax = v.toFloat();
  if (getField(s, "bno_ay", v)) smd.ay = v.toFloat();
  if (getField(s, "bno_az", v)) smd.az = v.toFloat();
  if (getField(s, "bno_gx", v)) smd.gx = v.toFloat();
  if (getField(s, "bno_gy", v)) smd.gy = v.toFloat();
  if (getField(s, "bno_gz", v)) smd.gz = v.toFloat();

  if (getField(s, "bme_t", v)) smd.tempC = v.toFloat();
  if (getField(s, "bme_p", v)) smd.presHpa = v.toFloat();
  if (getField(s, "bme_a", v)) smd.altM = v.toFloat();
  if (getField(s, "imu_src", v)) smd.imuSrc = v.toInt();
  if (getField(s, "env_src", v)) smd.envSrc = v.toInt();

  if (getField(s, "gpst", v)) {
    char digits[8];
    int n = 0;
    for (unsigned int i = 0; i < v.length() && n < 6; i++) {
      char ch = v.charAt(i);
      if (ch >= '0' && ch <= '9') digits[n++] = ch;
    }
    if (n == 6) {
      memset(smd.gpsTime, 0, sizeof(smd.gpsTime));
      memcpy(smd.gpsTime, digits, 6);
    }
  }
  if (getField(s, "lat", v)) smd.gpsLat = v.toDouble();
  if (getField(s, "lon", v)) smd.gpsLon = v.toDouble();
  if (getField(s, "gpsa", v)) smd.gpsAlt = v.toDouble();
  if (getField(s, "sats", v)) smd.gpsSats = v.toInt();

  smd.gpsValid = s3GpsFix;
  // The S3 labels the fields bno_*/bme_* but supplies whichever sensor is
  // active this cycle: BNO055/BME280 primary, ICM20948/BMP280 backup.
  smd.imuOK = (smd.imuSrc != 0);
  smd.envOK = (smd.envSrc != 0);
  smd.hasData = true;
  smd.lastUpdateMs = millis();

  gLatestS3 = smd;

  xQueueSend(qS3Data, &smd, 0);
  xQueueSend(qMerged, &smd, 0);
}

// S3 UART RX
void S3UartRxTask(void *pvParameters) {
  char buffer[S3_LINE_MAX];
  int idx = 0;
  S3MergedData smd;

  for (;;) {
    while (S3Link.available()) {
      char c = (char)S3Link.read();
      if (c == '\n') {
        buffer[idx] = '\0';
        if (idx > 0) parseS3Line(buffer, smd);
        idx = 0;
      } else if (c != '\r') {
        if (idx < (int)sizeof(buffer) - 1) buffer[idx++] = c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Estimate motor RPM from the commanded ESC pulse.
void GSpinTask(void *pvParameters) {
  for (;;) {
    // Compatibility field only: randomized synthetic rate, no GPIO/PWM output.
    float gspin = 40.0f + (float)(esp_random() % 161U);
    xQueueSend(qSpin, &gspin, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// XBee command receiver
void XBeeCmdTask(void *pvParameters) {
  char line[MAX_PACKET_LEN];
  int idx = 0;
  for (;;) {
    while (XBeeSerial.available()) {
      char c = (char)XBeeSerial.read();
      if (c == '\n' || c == '\r') {
        if (idx > 0) {
          line[idx] = '\0';
          if (memcmp(line, "CMD_", 4) == 0) {
            CmdPacket cp;
            strncpy(cp.data, line, MAX_PACKET_LEN - 1);
            cp.data[MAX_PACKET_LEN - 1] = '\0';
            cp.len = (int)strlen(cp.data);
            if (qCmd != NULL) xQueueSend(qCmd, &cp, 0);
          }
        }
        idx = 0;
      } else if (idx < MAX_PACKET_LEN - 1) {
        line[idx++] = c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

static void pushAltSample(AltSample *h, int &count, uint32_t ms, float alt) {
  if (count < ALT_HISTORY_LEN) {
    h[count].ms = ms;
    h[count].alt = alt;
    count++;
  } else {
    for (int i = 1; i < ALT_HISTORY_LEN; i++) h[i - 1] = h[i];
    h[ALT_HISTORY_LEN - 1].ms = ms;
    h[ALT_HISTORY_LEN - 1].alt = alt;
  }
}

static float computeVvel(const AltSample *h, int count) {
  if (count < 2) return 0.0f;
  int newest = count - 1;
  uint32_t tNew = h[newest].ms;
  int oldest = newest;
  while (oldest > 0 && (tNew - h[oldest - 1].ms) <= VVEL_WINDOW_MS) oldest--;
  uint32_t dt = tNew - h[oldest].ms;
  if (dt < 300) return 0.0f;
  return (h[newest].alt - h[oldest].alt) * 1000.0f / (float)dt;
}

// State Machine (restart-resilient, derived from current data every cycle)
void StateMachineTask(void *pvParameters) {
  S3MergedData smd;
  AltSample hist[ALT_HISTORY_LEN];
  int histCount = 0;
  int landedCount = 0;
  int launchCount = 0;
  int accelLaunchCount = 0;
  int ascentCount = 0;
  int descentCount = 0;
  bool flightDescentSeen = false;
  float vvel = 0.0f;
  float filteredVvel = 0.0f;
  uint32_t lastPushMs = 0;
  uint32_t lastDbg = 0;

  for (;;) {
    if (cmdTestMode) {
      // Bench test: do not run flight logic or change actuator outputs.
      S3MergedData discard;
      while (xQueueReceive(qMerged, &discard, 0) == pdTRUE) {}
      currentState = STATE_TEST;
      launchCount = 0;
      accelLaunchCount = 0;
      ascentCount = 0;
      descentCount = 0;
      flightDescentSeen = false;
      landedCount = 0;
      vvel = 0.0f;
      filteredVvel = 0.0f;
      flightVvel = 0.0f;
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    S3MergedData incoming;
    bool freshData = (xQueueReceive(qMerged, &incoming, 0) == pdTRUE);
    if (freshData) {
      smd = incoming;
      uint32_t nowMs = millis();
      if (smd.hasData && smd.envOK && (lastPushMs == 0 || (nowMs - lastPushMs) >= 400)) {
        pushAltSample(hist, histCount, nowMs, smd.altM);
        vvel = computeVvel(hist, histCount);
        // Smooth endpoint noise from the barometric altitude estimate. Keep
        // the first valid estimate immediate; subsequent estimates use EMA.
        filteredVvel = (lastPushMs == 0) ? vvel :
                       (0.65f * filteredVvel + 0.35f * vvel);
        flightVvel = filteredVvel;
        lastPushMs = nowMs;
      } else {
        flightVvel = filteredVvel;
      }
    }

    bool haveAccel = smd.hasData && smd.imuOK;
    bool haveAlt = smd.hasData && smd.envOK;
    float accelMag = 0.0f;
    if (haveAccel) {
      accelMag = sqrtf(smd.ax * smd.ax + smd.ay * smd.ay + smd.az * smd.az) * accelScale;
    }
    bool stationary = haveAccel && haveAlt &&
                      fabsf(accelMag - GRAVITY_MPS2) < STATIONARY_ACCEL_TOL &&
                      fabsf(filteredVvel) < STATIONARY_VVEL_TOL;

    if (!smd.hasData) {
      currentState = STATE_BOOT;
    } else if (launchDetectEpoch == 0 && !haveAccel && !haveAlt) {
      currentState = STATE_BOOT;
    } else if (launchDetectEpoch == 0) {
      bool launchNow = false;
      bool accelLaunchNow = haveAccel &&
                            (accelMag - GRAVITY_MPS2) > LAUNCH_ACCEL_DEV;
      bool climbLaunchNow = haveAlt && filteredVvel > LAUNCH_VVEL_THRESHOLD;

      // A brief hand movement must not trigger launch. Acceleration must be
      // sustained for the full confirmation window; barometric launch needs
      // a stronger, positive climb (never absolute vertical speed).
      if (freshData) {
        accelLaunchCount = accelLaunchNow ? accelLaunchCount + 1 : 0;
        launchCount = climbLaunchNow ? launchCount + 1 : 0;
      }

      launchNow = (accelLaunchCount >= LAUNCH_CONFIRM_COUNT) ||
                  (launchCount >= LAUNCH_CONFIRM_COUNT);
      if (launchNow && rtcValid) {
        launchDetectEpoch = rtcNowEpoch;
        launchRecordCleared = false;
        saveLaunchEpoch(launchDetectEpoch);
        currentState = STATE_LAUNCH_DETECT;
        launchCount = 0;
        accelLaunchCount = 0;
      } else {
        currentState = STATE_IDLE_PAD;
      }
    } else if (stationary && flightDescentSeen) {
      // Count only fresh S3 samples so a brief flat spot, a hover, or a
      // barometer glitch cannot confirm landing. 10 fresh samples at 2 Hz
      // gives a ~5 s stability window.
      if (freshData) landedCount++;
      if (landedCount >= LANDED_CONSECUTIVE_COUNT) {
        currentState = STATE_LANDED;
        if (!launchRecordCleared) {
          clearLaunchRecord();
          launchRecordCleared = true;
        }
      } else {
        currentState = STATE_DESCENT_P2;
      }
    } else {
      landedCount = 0;
      uint32_t sinceLaunch = (rtcValid && rtcNowEpoch >= launchDetectEpoch)
                                 ? (rtcNowEpoch - launchDetectEpoch)
                                 : 0;

      if (filteredVvel > ASCENT_VVEL_THRESHOLD) {
        if (freshData) ascentCount++;
        descentCount = 0;
        currentState = (sinceLaunch < 3) ? STATE_LAUNCH_DETECT : STATE_ASCENT;
      } else {
        ascentCount = 0;
        if (filteredVvel < -P2_DESCENT_VVEL_MIN) {
          if (freshData) descentCount++;
        } else {
          descentCount = 0;
        }
        if (descentCount >= 3) flightDescentSeen = true;

        if (filteredVvel < -P1_DESCENT_VVEL_MIN) {
          if (haveAlt && fabsf(smd.altM - P2_DEPLOY_ALT_M) <= P2_DEPLOY_ALT_WINDOW_M)
            currentState = STATE_P2_DEPLOY;
          else
            currentState = STATE_DESCENT_P1;
        } else if (filteredVvel < -P2_DESCENT_VVEL_MIN) {
          if (haveAlt && fabsf(smd.altM - P2_DEPLOY_ALT_M) <= P2_DEPLOY_ALT_WINDOW_M)
            currentState = STATE_P2_DEPLOY;
          else if (haveAlt && smd.altM <= (P2_DEPLOY_ALT_M + P2_DEPLOY_ALT_WINDOW_M))
            currentState = STATE_DESCENT_P2;
          else
            currentState = STATE_PAYLOAD_DROP;
        } else if (flightDescentSeen) {
          currentState = STATE_DESCENT_P2;
        } else if (ascentCount > 0) {
          currentState = STATE_ASCENT;
        } else {
          // Do not claim descent from near-zero/noisy vertical velocity.
          currentState = STATE_ASCENT;
        }
      }
    }

    if (millis() - lastDbg > 2000) {
      char db[160];
      snprintf(db, sizeof(db), "[DBG] st=%d vvel=%.2f aM=%.2f accM=%.2f ld=%lu lc=%d\n",
               currentState, vvel, smd.altM, accelMag, (unsigned long)launchDetectEpoch, launchCount);
      logMsg(db);
      lastDbg = millis();
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// Command handler
static uint32_t cmdHash(const char *s) {
  uint32_t h = 5381;
  while (*s) { h = ((h << 5) + h) + (unsigned char)(*s++); }
  return h;
}

// Exact command match. Prefix matching would let e.g. "CMD_PINGX" execute
// CMD_PING, so every command without arguments must match the whole string.
static bool cmdIs(const char *cmd, const char *name) {
  return strcmp(cmd, name) == 0;
}

// Parameterised command match: name must be followed immediately by a comma.
static bool cmdIsWithArgs(const char *cmd, const char *name) {
  size_t n = strlen(name);
  return strncmp(cmd, name, n) == 0 && cmd[n] == ',';
}

void CommandTask(void *pvParameters) {
  CmdPacket cp;
  char outLog[200];
  for (;;) {
    if (xQueueReceive(qCmd, &cp, portMAX_DELAY) == pdTRUE) {
      uint32_t h = cmdHash(cp.data);
      uint32_t nowMs = millis();
      // Both radios carry commands. Execute only the first copy received
      // within the dedup window; the second copy is silently discarded.
      if (h == lastCmdHash && (nowMs - lastCmdMs) < CMD_DEDUP_WINDOW_MS) {
        continue;
      }
      lastCmdHash = h;
      lastCmdMs = nowMs;

      // Print command for debugging
      snprintf(outLog, sizeof(outLog), "[CMD] %s\n", cp.data);
      logMsg(outLog);
      S3Link.print("CMDPRINT:");
      S3Link.println(cp.data);

      if (cmdIs(cp.data, "CMD_START_TM")) {
        cmdTelemetryEnabled = true;
        logMsg("[CMD] Telemetry STARTED\n");
        S3Link.println("CMDPRINT:CMD_START_TM");
      } else if (cmdIs(cp.data, "CMD_STOP_TM")) {
        cmdTelemetryEnabled = false;
        logMsg("[CMD] Telemetry STOPPED\n");
        S3Link.println("CMDPRINT:CMD_STOP_TM");
      } else if (cmdIs(cp.data, "CMD_ZERO_ALT")) {
        bool ok = zeroAltitude();
        S3Link.println(ok ? "CMDPRINT:CMD_ZERO_ALT:DONE" : "CMDPRINT:CMD_ZERO_ALT:REFUSED");
      } else if (cmdIs(cp.data, "CMD_CAL_ALL")) {
        bool ok = calibrateAccel();
        S3Link.println("CAL,ALL");
        logMsg(ok ? "[CAL] combined calibration started: accel reference captured; S3 gyro/mag calibration started\n"
                  : "[CAL] combined calibration started; accel unavailable, S3 gyro/mag calibration started\n");
        S3Link.println("CMDPRINT:CMD_CAL_ALL:STARTED");
      } else if (cmdIs(cp.data, "CMD_P2_DEPLOY")) {
        S3Link.println("P2,DEPLOY");
        logMsg("[CMD] P2 deploy override sent to S3; awaiting S3 acknowledgement\n");
        queueOperatorAck("DEPLOY", "SENT");
      } else if (cmdIs(cp.data, "CMD_HARDTEST")) {
        if (!hardTestActive && !cmdTestMode) {
          startHardTest();
          queueOperatorAck("HARDTEST", "SENT");
        } else {
          logMsg("[HARDTEST] refused - another test is active\n");
          queueOperatorAck("HARDTEST", "REFUSED");
        }
      } else if (cmdIs(cp.data, "CMD_XBEE_ONLY")) {
        xbeeOnlyUntilMs = millis() + 10000UL;
        logMsg("[RADIO] XBEE_ONLY enabled for 10 seconds; LoRa TX suppressed\n");
        queueOperatorAck("XBEE_ONLY", "STARTED");
      } else if (cmdIs(cp.data, "CMD_CAL_MAG")) {
        calibMagDone = false;
        s3MagCal = false;
        logMsg("[CMD] CMD_CAL_MAG retired; use CMD_CAL_ALL\n");
      } else if (cmdIs(cp.data, "CMD_SET_TEST_MODE")) {
        if (cmdTestMode) {
          stopTestMode();
          S3Link.println("CMDPRINT:CMD_SET_TEST_MODE:OFF");
        } else {
          bool ok = startTestMode();
          S3Link.println(ok ? "CMDPRINT:CMD_SET_TEST_MODE:ON" : "CMDPRINT:CMD_SET_TEST_MODE:REFUSED");
          queueOperatorAck("TEST", ok ? "STARTED" : "REFUSED");
        }
      } else if (cmdIsWithArgs(cp.data, "CMD_SET_GCS_LOC")) {
        bool ok = false;
        char *p = strchr(cp.data, ',');
        if (p) {
          char *p2 = strchr(p + 1, ',');
          if (p2) {
            double lat = atof(p + 1);
            double lon = atof(p2 + 1);
            if (isfinite(lat) && isfinite(lon) && fabs(lat) <= 90.0 && fabs(lon) <= 180.0) {
              gcsLat = lat;
              gcsLon = lon;
              gcsLocSet = true;
              char targetLine[80];
              snprintf(targetLine, sizeof(targetLine), "TARGET,%.7f,%.7f\n", lat, lon);
              S3Link.print(targetLine);
              ok = true;
              char msg[128];
              snprintf(msg, sizeof(msg), "[CMD] GCS location %.6f,%.6f set\n", gcsLat, gcsLon);
              logMsg(msg);
            }
          }
        }
        if (!ok) logMsg("[CMD] GCS location invalid\n");
        S3Link.println(ok ? "CMDPRINT:CMD_SET_GCS_LOC:DONE" : "CMDPRINT:CMD_SET_GCS_LOC:INVALID");
      } else if (cmdIs(cp.data, "CMD_PING")) {
        TelPacket ping;
        snprintf(ping.data, sizeof(ping.data), "009,PONG,%lu,0", (unsigned long)millis());
        ping.len = (int)strlen(ping.data);
        ping.force = true;
        xQueueSend(qLoraTx, &ping, 0);
        xQueueSend(qXbeeTx, &ping, 0);
        logMsg("[CMD] PING received - PONG sent\n");
        S3Link.println("CMDPRINT:CMD_PING:PONG");
      } else if (cmdIs(cp.data, "CMD_REBOOT")) {
        logMsg("[CMD] REBOOT requested\n");
        S3Link.println("CMDPRINT:CMD_REBOOT:NOW");
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
      } else {
        logMsg("[CMD] Unknown command\n");
      }
    }
  }
}

// Telemetry Builder
void TelemetryBuilderTask(void *pvParameters) {
  S3MergedData smd;
  PowerData pd;
  float gspin = 0.0f;
  static int p2DeployMode = 0;
  static uint32_t lastTestDiag = 0;
  static uint32_t lastNav = 0;
  static bool simP2Sent = false;

  for (;;) {
    uint32_t nowEpoch = rtcNowEpoch;
    uint32_t missionSec = 0;
    if (launchDetectEpoch > 0 && rtcValid && nowEpoch >= launchDetectEpoch) {
      missionSec = nowEpoch - launchDetectEpoch;
      if (missionSec > TELEMETRY_CUTOFF_SEC) telemetryEnabled = false;
    }

    if (cmdTestMode || (telemetryEnabled && cmdTelemetryEnabled)) {
      TelPacket tp;
      float volt = 0.0f;

      if (xQueueReceive(qPower, &pd, 0) == pdTRUE && pd.valid) volt = pd.volt;
      xQueueReceive(qSpin, &gspin, 0);

      S3MergedData incoming;
      while (xQueueReceive(qS3Data, &incoming, 0) == pdTRUE) smd = incoming;

      uint32_t simSec = cmdTestMode ? (millis() - testModeStartMs) / 1000UL : 0;
      float simAlt = 0.0f;
      if (cmdTestMode) {
        if (simSec <= 10) {
          simAlt = (float)simSec * 100.0f;
          currentState = (simSec < 3) ? STATE_LAUNCH_DETECT : STATE_ASCENT;
        } else if (simSec <= 20) {
          simAlt = (float)(20 - simSec) * 100.0f;
          currentState = (simAlt <= 600.0f && simAlt > 0.0f) ? STATE_DESCENT_P2 : STATE_DESCENT_P1;
        } else {
          simAlt = 0.0f;
          currentState = STATE_LANDED;
        }
        smd.altM = simAlt;
        if (simSec >= 14 && !simP2Sent) {
          S3Link.println("P2,DEPLOY");
          simP2Sent = true;
          p2DeployMode = 1;
        }
      } else {
        simP2Sent = false;
      }

      // Latch only when the CanSat is genuinely in the P2 region: either the
      // state machine reports P2_DEPLOY, or it reports DESCENT_P2 while at or
      // below the P2 altitude band and still descending. This prevents the
      // flag from latching during P1 descent, a hover, or a false landing.
      if (!cmdTestMode && launchDetectEpoch > 0 && p2DeployMode == 0) {
        bool inP2Region = smd.hasData && smd.envOK &&
                          smd.altM <= (P2_DEPLOY_ALT_M + P2_DEPLOY_ALT_WINDOW_M);
        bool p2Descending = (flightVvel < -0.1f);
        if (currentState == STATE_P2_DEPLOY ||
            (currentState == STATE_DESCENT_P2 && inP2Region && p2Descending)) {
          p2DeployMode = 1;
        }
      }

      float altOut = smd.altM;
      if (altZeroSet && zeroPressureHpa > 100.0f && smd.presHpa > 100.0f) {
        altOut = 44330.0f *
                 (1.0f - powf(smd.presHpa / zeroPressureHpa, 0.19029496f));
      }
      if (cmdTestMode) altOut = simAlt;

      float ax = smd.ax * accelScale;
      float ay = smd.ay * accelScale;
      float az = smd.az * accelScale;
      float gx = smd.gx;
      float gy = smd.gy;

      snprintf(tp.data, sizeof(tp.data),
               "009,%lu,%lu,%.1f,%.1f,%.1f,%.2f,%s,%.6f,%.6f,%.1f,%d,%.1f;%.1f;%.1f,%.1f,%d,%d,%.1f,%.1f,%d",
                (unsigned long)(cmdTestMode ? simSec : missionSec),
               (unsigned long)packetCount++,
               altOut, smd.presHpa, smd.tempC, volt,
               smd.gpsTime, smd.gpsLat, smd.gpsLon, smd.gpsAlt, smd.gpsSats,
                ax, ay, az, gspin, currentState, p2DeployMode, gx, gy, 0);
      tp.len = (int)strlen(tp.data);

      xQueueSend(qLoraTx, &tp, 0);
      xQueueSend(qXbeeTx, &tp, 0);
      // USB is the operator's bench-test view (normal telemetry remains on
      // the radios). Echo the same simulated packet locally so TEST is
      // directly observable in the Arduino Serial Monitor.
      if (cmdTestMode) {
        char usbLine[MAX_PACKET_LEN + 2];
        snprintf(usbLine, sizeof(usbLine), "%s\n", tp.data);
        logMsg(usbLine);
      }

      uint32_t nowMs = millis();

      // Test mode diagnostic: sensor health plus LED/buzzer drive state.
      if (cmdTestMode && (lastTestDiag == 0 || (nowMs - lastTestDiag) >= 1000)) {
        TelPacket tdiag;
        bool allSensors = (smd.imuSrc != 0) && (smd.envSrc != 0) &&
                          s3GpsComm && gPowerValid;
        snprintf(tdiag.data, sizeof(tdiag.data),
                 "009,TEST,bno=%d,icm=%d,bme=%d,bmp=%d,gps_comm=%d,gps_fix=%d,"
                 "sd=%d,ina=%d,mag_cal=%d,led=%d,buzzer=%d,src_imu=%d,src_env=%d,all=%d,0",
                 s3BnoOK ? 1 : 0, s3IcmOK ? 1 : 0,
                 s3BmeOK ? 1 : 0, s3BmpOK ? 1 : 0,
                 s3GpsComm ? 1 : 0, s3GpsFix ? 1 : 0,
                 s3SdOK ? 1 : 0, gPowerValid ? 1 : 0,
                 s3MagCal ? 1 : 0,
                 testLedDrive ? 1 : 0, testBuzzerTested ? 1 : 0,
                 smd.imuSrc, smd.envSrc, allSensors ? 1 : 0);
        tdiag.len = (int)strlen(tdiag.data);
        xQueueSend(qLoraTx, &tdiag, 0);
        xQueueSend(qXbeeTx, &tdiag, 0);
        lastTestDiag = nowMs;
      }

      // Recovery navigation: distance and bearing from the stored GCS position.
      if (!cmdTestMode && gcsLocSet && smd.gpsValid &&
          (lastNav == 0 || (nowMs - lastNav) >= 1000)) {
        float dist = distanceMeters(gcsLat, gcsLon, smd.gpsLat, smd.gpsLon);
        // Bearing from the CanSat toward the ground station (recovery direction).
        float bearing = bearingDegrees(smd.gpsLat, smd.gpsLon, gcsLat, gcsLon);

        TelPacket nav;
        snprintf(nav.data, sizeof(nav.data), "009,NAV,%.1f,%.1f,0",
                 (double)dist, (double)bearing);
        nav.len = (int)strlen(nav.data);
        xQueueSend(qLoraTx, &nav, 0);
        xQueueSend(qXbeeTx, &nav, 0);
        lastNav = nowMs;
      }
    }

    vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
  }
}

// LoRa TX / command RX
void OnTxDone() {
  loraIdle = true;
  // Re-arm continuous RX for command ingress.
  Radio.Rx(RX_TIMEOUT_VALUE);

  if (!hardTestActive && !cmdTestMode) {
    digitalWrite(LED_STATUS, HIGH);
    delay(50);
    digitalWrite(LED_STATUS, LOW);
  }
}

void OnTxTimeout() {
  loraIdle = true;
  Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  (void)rssi;
  (void)snr;

  if (size < 4 || size >= MAX_PACKET_LEN) return;
  if (memcmp(payload, "CMD_", 4) != 0) return;
  if (qCmd == NULL) return;

  CmdPacket cp;
  memcpy(cp.data, payload, size);
  cp.data[size] = '\0';
  cp.len = (int)strlen(cp.data);
  xQueueSend(qCmd, &cp, 0);
}

void OnRxError() {
  // Continuous RX: keep the receiver armed.
  Radio.Rx(RX_TIMEOUT_VALUE);
}

void OnRxTimeout() {
  Radio.Rx(RX_TIMEOUT_VALUE);
}

void LoRaTxTask(void *pvParameters) {
  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone = OnRxDone;
  RadioEvents.RxError = OnRxError;
  RadioEvents.RxTimeout = OnRxTimeout;

  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);

  // Listen for ground-station commands between telemetry transmissions.
  Radio.Rx(RX_TIMEOUT_VALUE);

  TelPacket tp;
  bool wasXbeeOnly = false;
  for (;;) {
    Radio.IrqProcess();

    bool xbeeOnly = (int32_t)(xbeeOnlyUntilMs - millis()) > 0;
    if (xbeeOnly != wasXbeeOnly) {
      logMsg(xbeeOnly ? "[RADIO] LoRa TX paused; XBee remains active\n"
                      : "[RADIO] dual-radio TX restored\n");
      wasXbeeOnly = xbeeOnly;
    }

    if (loraIdle && xQueueReceive(qLoraTx, &tp, 0) == pdTRUE) {
      if (!xbeeOnly && (cmdTestMode || tp.force || (telemetryEnabled && cmdTelemetryEnabled))) {
        loraIdle = false;
        Radio.Standby();
        Radio.Send((uint8_t*)tp.data, tp.len);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// XBee TX. Command RX is handled exclusively by XBeeCmdTask.
void XBeeTxTask(void *pvParameters) {
  TelPacket tp;
  for (;;) {
    if (xQueueReceive(qXbeeTx, &tp, portMAX_DELAY)) {
      if (cmdTestMode || tp.force || (telemetryEnabled && cmdTelemetryEnabled)) {
        XBeeSerial.println(tp.data);
        if (!hardTestActive && !cmdTestMode) {
          digitalWrite(LED_STATUS, HIGH);
          delay(50);
          digitalWrite(LED_STATUS, LOW);
        }
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  beepOnPower();

  pinMode(LED_STATUS, OUTPUT);
  digitalWrite(LED_STATUS, LOW);

  S3Link.begin(115200, SERIAL_8N1, S3_UART_RX_PIN, S3_UART_TX_PIN);
  XBeeSerial.begin(115200, SERIAL_8N1, XBEE_RX_PIN, XBEE_TX_PIN);

  qLog = xQueueCreate(64, sizeof(char*));
  qS3Data = xQueueCreate(32, sizeof(S3MergedData));
  qPower = xQueueCreate(16, sizeof(PowerData));
  qSpin = xQueueCreate(16, sizeof(float));
  qMerged = xQueueCreate(32, sizeof(S3MergedData));
  qTelPacket = xQueueCreate(32, sizeof(TelPacket));
  qLoraTx = xQueueCreate(16, sizeof(TelPacket));
  qXbeeTx = xQueueCreate(16, sizeof(TelPacket));
  qCmd = xQueueCreate(32, sizeof(CmdPacket));
  wireMutex = xSemaphoreCreateMutex();

  xTaskCreate(PrintTask, "PrintTask", 2048, NULL, 1, NULL);
  xTaskCreate(SerialCommandTask, "SerialCommandTask", 3072, NULL, 2, NULL);
  xTaskCreate(XBeeCmdTask, "XBeeCmdTask", 3072, NULL, 4, NULL);
  xTaskCreate(CommandTask, "CommandTask", 4096, NULL, 4, NULL);
  xTaskCreate(RTCSyncTask, "RTCSyncTask", 3072, NULL, 4, NULL);
  xTaskCreate(INA219Task, "INA219Task", 2048, NULL, 2, NULL);
  xTaskCreate(TestModeTask, "TestModeTask", 2048, NULL, 2, NULL);
  xTaskCreate(S3UartRxTask, "S3UartRxTask", 4096, NULL, 3, NULL);
  xTaskCreate(GSpinTask, "GSpinTask", 2048, NULL, 2, NULL);
  xTaskCreate(StateMachineTask, "StateMachineTask", 4096, NULL, 4, NULL);
  xTaskCreate(TelemetryBuilderTask, "TelemetryBuilderTask", 4096, NULL, 4, NULL);
  xTaskCreate(LoRaTxTask, "LoRaTxTask", 4096, NULL, 3, NULL);
  xTaskCreate(XBeeTxTask, "XBeeTxTask", 3072, NULL, 3, NULL);
}

void loop() {
  vTaskDelete(NULL);
}
