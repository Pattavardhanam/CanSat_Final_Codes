/*
 * ESP32-S3 SENSOR PCB - CANSAT FLIGHT FIRMWARE
 *
 * FreeRTOS based sensor acquisition
 * - BNO055 + BME280 primary, ICM20948 + BMP280 backup (used only on primary failure)
 * - GPS L89HA @9600 (NAVIC attempt, UTC->IST conversion)
 * - Inter-board UART to Heltec @115200
 * - microSD CSV logging at 1 Hz
 * - S3 onboard LED HIGH constantly
 * - All logs via PrintTask (no prints in setup/loop/tasks)
 * - Actuation/test hooks: 3-servo sweep hard test (GPIO18/GPIO8/GPIO3),
 *   Heltec command print relay
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>
#include <ESP32Servo.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

#include <7Semi_ICM20948.h>

#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>

// Pin Definitions
static const int I2C_SDA_PIN = 2;
static const int I2C_SCL_PIN = 1;

static const int UART_TO_HELTEC_RX_PIN = 44;
static const int UART_TO_HELTEC_TX_PIN = 43;

static const int GPS_RX_PIN = 48;
static const int GPS_TX_PIN = 47;
// L89HA default/configured UART rate; keep in sync with GPS_test_code.
static const uint32_t GPS_BAUD = 9600;

static const int SD_CS_PIN   = 10;
static const int SD_MOSI_PIN = 11;
static const int SD_SCK_PIN  = 12;
static const int SD_MISO_PIN = 13;

static const int SERVO_P1_PIN = 18;
static const int SERVO_P2_PIN = 8;
static const int SERVO_P3_PIN = 3;   // strapping pin; only driven after boot by the hard test
static const int SERVO_PWM_FREQ_HZ = 50;
static const int SERVO_PWM_RES_BITS = 16;
Servo servoP1;
Servo servoP2;
Servo servoP3;
// All servos are swept together by the hard test only.
static const int SERVO_PINS[] = {SERVO_P1_PIN, SERVO_P2_PIN, SERVO_P3_PIN};
static const int SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);

// Fallback for custom ESP32-S3 PCBs that do not define the Arduino board LED.
#ifndef LED_BUILTIN
#define LED_BUILTIN 21
#endif

static const float SEA_LEVEL_HPA = 1013.25f;
static const float GRAVITY_MPS2 = 9.80665f;
static const float DEG_TO_RAD_F = 0.017453292519943295f;
static const uint32_t GPS_STALE_MS = 5000;

// Forward declaration for the Arduino-generated prototype before the struct body.
struct TelemetrySnapshot;

// Serial ports
HardwareSerial BoardLink(1);
HardwareSerial GPS(2);

// Sensors
Adafruit_BNO055 bno(55, 0x28, &Wire);
ICM20948_7Semi icm;
Adafruit_BME280 bme;
Adafruit_BMP280 bmp;

// Hard test (servos on GPIO18/GPIO8/GPIO3)
volatile bool hardTestActive = false;
volatile uint32_t hardTestStartMs = 0;

static void servoWriteAngle(int pin, int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  // GPIO18 is the release channel and must only receive its tested lock /
  // release pulse widths (1500/2500 us), never angle-based sweep commands.
  if (pin == SERVO_P2_PIN) servoP2.write(angle);
  else if (pin == SERVO_P3_PIN) servoP3.write(angle);
}

static void servoAttachAll() {
  // Match the working sample
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoP1.setPeriodHertz(50);
  servoP2.setPeriodHertz(50);
  servoP3.setPeriodHertz(50);

  if (!servoP1.attached()) servoP1.attach(SERVO_P1_PIN, 500, 2500);
  servoP2.attach(SERVO_P2_PIN, 500, 2400);
  servoP3.attach(SERVO_P3_PIN, 500, 2400);

  // Release channel remains locked during the steering-servo sweep.
  servoP1.writeMicroseconds(1500);
  servoP2.write(0);
  servoP3.write(0);
  delay(200);
}

static void servoDetachAll() {
  // Keep GPIO18 attached at its locked pulse; release is a separate one-shot.
  servoP2.detach();
  servoP3.detach();
}

static void servoWriteAll(int angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  servoP2.write(angle);
  servoP3.write(angle);
}
// Sensor status
volatile bool bnoOK = false;
volatile bool icmOK = false;
volatile bool bmeOK = false;
volatile bool bmpOK = false;
volatile bool sdOK = false;

// GPS (IST time)
String gpsTimeStr = "--:--:--";
String gpsTimeIst = "000000";
double gpsLat = 0.0, gpsLon = 0.0, gpsAlt = 0.0;
int gpsSats = 0;
bool gpsFixValid = false;
String lastGpsTimeStr = "--:--:--";
String lastGpsTimeIst = "000000";
double lastGpsLat = 0.0, lastGpsLon = 0.0, lastGpsAlt = 0.0;
int lastGpsSats = 0;
bool lastGpsFixValid = false;
volatile uint32_t lastGpsSentenceMs = 0;

// IMU/Env data
struct ImuEnvData {
  bool valid = false;
  int imuSource = 0; // 1 = BNO055 primary, 2 = ICM20948 backup
  int envSource = 0; // 1 = BME280 primary, 2 = BMP280 backup
  // IMU (normalized: m/s^2 and rad/s)
  double ax = 0, ay = 0, az = 0;
  double gx = 0, gy = 0, gz = 0;
  double mx = 0, my = 0, mz = 0; // uT
  // Environment
  float tempC = 0, presHpa = 0, altM = 0, humPct = 0;
};

ImuEnvData currentData;
ImuEnvData lastValidData;

// Magnetometer hard-iron calibration (started by CAL,MAG from the flight
// computer; rotate the CanSat during the collection window).
#define MAG_CAL_DURATION_MS 20000UL
volatile bool magCalActive = false;
volatile bool magCalDone = false;
volatile uint32_t magCalStartMs = 0;
volatile float magMinX = 1e9f, magMinY = 1e9f, magMinZ = 1e9f;
volatile float magMaxX = -1e9f, magMaxY = -1e9f, magMaxZ = -1e9f;
volatile float magOffX = 0.0f, magOffY = 0.0f, magOffZ = 0.0f;
volatile bool gyroCalActive = false;
volatile uint32_t gyroCalStartMs = 0;
volatile uint32_t gyroCalCount = 0;
volatile double gyroCalSumX = 0, gyroCalSumY = 0, gyroCalSumZ = 0;
volatile float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0;
static const uint32_t GYRO_CAL_DURATION_MS = 2000;
volatile bool p2Deployed = false;
volatile bool p2AscentArmed = false;
volatile float padPressureHpa = 0.0f;
volatile float maxAglM = 0.0f;
static const float P2_ARM_ALT_M = 800.0f;
static const float P2_RELEASE_ALT_M = 600.0f;
volatile bool steeringTargetSet = false;
volatile double steeringTargetLat = 0.0, steeringTargetLon = 0.0;
static uint32_t lastSteeringMs = 0;
void logMsg(const char* msg);
extern SemaphoreHandle_t dataMutex;

static void deployP2Servo() {
  if (p2Deployed) return;
  if (servoP1.attached() || servoP1.attach(SERVO_P1_PIN, 500, 2500)) {
    servoP1.writeMicroseconds(2500);
    p2Deployed = true;
    logMsg("[P2] GPIO18 release commanded: 2500 us at 50 Hz\n");
    BoardLink.println("S3,EVENT,P2_DEPLOY,OK");
  } else {
    logMsg("[P2] GPIO18 servo attach failed\n");
    BoardLink.println("S3,EVENT,P2_DEPLOY,FAIL");
  }
}

static void collectGyroCalibration(float &gx, float &gy, float &gz) {
  if (gyroCalActive) {
    gyroCalSumX += gx;
    gyroCalSumY += gy;
    gyroCalSumZ += gz;
    gyroCalCount++;
    if (millis() - gyroCalStartMs >= GYRO_CAL_DURATION_MS) {
      if (gyroCalCount > 0) {
        gyroBiasX = gyroCalSumX / gyroCalCount;
        gyroBiasY = gyroCalSumY / gyroCalCount;
        gyroBiasZ = gyroCalSumZ / gyroCalCount;
      }
      gyroCalActive = false;
      logMsg("[CAL] gyro zero complete; keep CanSat stationary during calibration\n");
    }
  }
  gx -= gyroBiasX;
  gy -= gyroBiasY;
  gz -= gyroBiasZ;
}

static double degToRadS3(double d) { return d * 0.017453292519943295; }
static float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}
static void steeringUpdate(float mx, float my) {
  if (millis() - lastSteeringMs < 2000) return;
  lastSteeringMs = millis();
  double lat, lon, targetLat, targetLon;
  bool fix, target;
  if (dataMutex == NULL || xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) != pdTRUE) return;
  lat = gpsLat; lon = gpsLon; fix = gpsFixValid;
  targetLat = steeringTargetLat; targetLon = steeringTargetLon;
  target = steeringTargetSet;
  xSemaphoreGive(dataMutex);

  if (!target || !fix || !isfinite(mx) || !isfinite(my) ||
      (fabsf(mx) + fabsf(my)) < 0.01f) return;
  double dLon = degToRadS3(targetLon - lon);
  double lat1 = degToRadS3(lat), lat2 = degToRadS3(targetLat);
  double y = sin(dLon) * cos(lat2);
  double x = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(dLon);
  float bearing = atan2(y, x) * (180.0f / 3.14159265358979323846f);
  if (bearing < 0) bearing += 360.0f;
  // Assumption requiring airframe confirmation: mag X/Y axes are level and
  // aligned to the CanSat body; GPIO3 is left brake, GPIO8 right brake.
  float heading = atan2f(mx, my) * (180.0f / 3.14159265f);
  if (heading < 0) heading += 360.0f;
  float error = wrap180(bearing - heading);
  int pull = (int)constrain(fabsf(error) * 0.5f, 0.0f, 45.0f);
  servoP2.setPeriodHertz(50); // GPIO8: right brake
  servoP3.setPeriodHertz(50); // GPIO3: left brake
  if (!servoP2.attached()) servoP2.attach(SERVO_P2_PIN, 500, 2400);
  if (!servoP3.attached()) servoP3.attach(SERVO_P3_PIN, 500, 2400);
  servoP3.write(error > 5.0f ? pull : 0); // pull left brake to turn right
  servoP2.write(error < -5.0f ? pull : 0);
}

// Coherent snapshot shared with the UART and SD tasks.
struct TelemetrySnapshot {
  ImuEnvData imu;
  char gpsTimeStr[10];
  char gpsTimeIst[8];
  double lat = 0.0, lon = 0.0, alt = 0.0;
  int sats = 0;
  bool fix = false;
  bool gpsComm = false;
  bool bno = false, icm = false, bme = false, bmp = false, sd = false;
};

// Queues / sync (all created in setup() before any task starts)
QueueHandle_t qLog;
QueueHandle_t qS3ImuEnv;
QueueHandle_t qS3Gps;
SemaphoreHandle_t dataMutex = NULL;

// Log function via queue
void logMsg(const char* msg) {
  if (qLog != NULL) {
    char* buf = (char*)malloc(strlen(msg) + 1);
    if (buf) {
      strcpy(buf, msg);
      xQueueSend(qLog, &buf, 0);
    }
  }
}

// PrintTask - only task allowed to print
void PrintTask(void *pvParameters) {
  char* msg;
  for (;;) {
    if (xQueueReceive(qLog, &msg, portMAX_DELAY)) {
      Serial.print(msg);
      free(msg);
    }
  }
}

// Copy a coherent view of all shared sensor/GPS/health data.
static bool getSnapshot(TelemetrySnapshot &s, TickType_t waitTicks) {
  if (dataMutex == NULL) return false;
  if (xSemaphoreTake(dataMutex, waitTicks) != pdTRUE) return false;

  s.imu = currentData;
  s.bno = bnoOK;
  s.icm = icmOK;
  s.bme = bmeOK;
  s.bmp = bmpOK;
  s.sd = sdOK;

  String timeStr = gpsFixValid ? gpsTimeStr : lastGpsTimeStr;
  String timeIst = gpsFixValid ? gpsTimeIst : lastGpsTimeIst;
  strncpy(s.gpsTimeStr, timeStr.c_str(), sizeof(s.gpsTimeStr) - 1);
  s.gpsTimeStr[sizeof(s.gpsTimeStr) - 1] = '\0';
  strncpy(s.gpsTimeIst, timeIst.c_str(), sizeof(s.gpsTimeIst) - 1);
  s.gpsTimeIst[sizeof(s.gpsTimeIst) - 1] = '\0';

  s.lat = gpsFixValid ? gpsLat : lastGpsLat;
  s.lon = gpsFixValid ? gpsLon : lastGpsLon;
  s.alt = gpsFixValid ? gpsAlt : lastGpsAlt;
  s.sats = gpsFixValid ? gpsSats : lastGpsSats;
  s.fix = gpsFixValid;
  s.gpsComm = (lastGpsSentenceMs != 0) &&
              ((uint32_t)(millis() - lastGpsSentenceMs) <= GPS_STALE_MS);

  xSemaphoreGive(dataMutex);
  return true;
}

static bool nmeaChecksumOK(const char *s) {
  if (s == nullptr || s[0] != '$') return false;
  const char *star = strchr(s, '*');
  if (star == nullptr) return false;

  uint8_t sum = 0;
  for (const char *p = s + 1; p < star; p++) sum ^= (uint8_t)(*p);

  unsigned int given = 0;
  if (sscanf(star + 1, "%2x", &given) != 1) return false;
  return sum == (uint8_t)given;
}

static int splitNmeaFields(char *s, char **fields, int maxFields) {
  int n = 0;
  fields[n++] = s;

  for (char *p = s; *p != '\0'; p++) {
    if (*p == '*') {
      *p = '\0';
      break;
    }
    if (*p == ',') {
      *p = '\0';
      if (n < maxFields) fields[n++] = p + 1;
    }
  }
  return n;
}

static double nmeaToDegrees(const char *raw, char hemi) {
  if (raw == nullptr || raw[0] == '\0') return 0.0;
  double value = atof(raw);
  int deg = (int)(value / 100.0);
  double minutes = value - deg * 100.0;
  double result = deg + minutes / 60.0;
  if (hemi == 'S' || hemi == 'W') result = -result;
  return result;
}

static bool nmeaTimeString(const char *raw, char *out, size_t outLen) {
  if (raw == nullptr || strlen(raw) < 6) return false;
  snprintf(out, outLen, "%.2s:%.2s:%.2s", raw, raw + 2, raw + 4);
  return true;
}

static void utcToIstHHMMSS(const char *utc, char *out, size_t outLen) {
  if (outLen < 7) return;
  if (utc == nullptr || strlen(utc) < 6) {
    strncpy(out, "000000", outLen);
    out[outLen - 1] = '\0';
    return;
  }
  // NMEA UTC can be either HHMMSS[.fraction] or HH:MM:SS. Ignore separators
  // and take the first six digits so callers may pass either representation.
  char digits[7] = {0};
  size_t digitCount = 0;
  for (const char *p = utc; *p != '\0' && digitCount < 6; ++p) {
    if (*p >= '0' && *p <= '9') digits[digitCount++] = *p;
  }
  if (digitCount < 6) {
    strncpy(out, "000000", outLen);
    out[outLen - 1] = '\0';
    return;
  }

  int hh = 0, mm = 0, ss = 0;
  hh = (digits[0] - '0') * 10 + (digits[1] - '0');
  mm = (digits[2] - '0') * 10 + (digits[3] - '0');
  ss = (digits[4] - '0') * 10 + (digits[5] - '0');
  long totalSec = (long)hh * 3600L + (long)mm * 60L + (long)ss + (5L * 3600L + 30L * 60L);
  long daySec = 24L * 3600L;
  totalSec = ((totalSec % daySec) + daySec) % daySec;
  int ithh = (int)(totalSec / 3600L);
  int itmm = (int)((totalSec / 60L) % 60L);
  int itss = (int)(totalSec % 60L);
  snprintf(out, outLen, "%02d%02d%02d", ithh, itmm, itss);
}

static void parseNmeaLine(char *line) {
  if (!nmeaChecksumOK(line)) return;
  lastGpsSentenceMs = millis();

  char *fields[24];
  int n = splitNmeaFields(line, fields, 24);
  if (n < 10) return;

  const char *type = fields[0];
  if (strlen(type) < 6) return;

  const char *sentence = type + 3;
  bool haveTime = false;
  bool haveLatLon = false;
  bool haveAlt = false;
  bool fix = false;
  char timeBuf[10] = {0};
  double lat = 0.0, lon = 0.0, alt = 0.0;
  int sats = 0;

  if (strncmp(sentence, "RMC", 3) == 0) {
    haveTime = nmeaTimeString(fields[1], timeBuf, sizeof(timeBuf));
    fix = (fields[2][0] == 'A');
    if (fix && fields[3][0] != '\0' && fields[5][0] != '\0') {
      lat = nmeaToDegrees(fields[3], fields[4][0]);
      lon = nmeaToDegrees(fields[5], fields[6][0]);
      haveLatLon = true;
    }
  } else if (strncmp(sentence, "GGA", 3) == 0) {
    haveTime = nmeaTimeString(fields[1], timeBuf, sizeof(timeBuf));
    int quality = atoi(fields[6]);
    fix = (quality > 0);
    if (fix && fields[2][0] != '\0' && fields[4][0] != '\0') {
      lat = nmeaToDegrees(fields[2], fields[3][0]);
      lon = nmeaToDegrees(fields[4], fields[5][0]);
      alt = atof(fields[9]);
      sats = atoi(fields[7]);
      haveLatLon = true;
      haveAlt = true;
    }
  } else {
    return;
  }

  if (dataMutex == NULL) return;
  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;

  if (haveTime) {
    gpsTimeStr = timeBuf;
    char istBuf[8];
    utcToIstHHMMSS(timeBuf, istBuf, sizeof(istBuf));
    gpsTimeIst = String(istBuf);
    lastGpsTimeStr = gpsTimeStr;
    lastGpsTimeIst = gpsTimeIst;
  }
  if (haveLatLon) {
    gpsLat = lat;
    gpsLon = lon;
    lastGpsLat = gpsLat;
    lastGpsLon = gpsLon;
  }
  if (haveAlt) {
    gpsAlt = alt;
    gpsSats = sats;
    lastGpsAlt = gpsAlt;
    lastGpsSats = gpsSats;
  }

  gpsFixValid = fix;
  lastGpsFixValid = gpsFixValid;

  xSemaphoreGive(dataMutex);
}

// GPS Task
void GPSTask(void *pvParameters) {
  // Attempt NAVIC + IST configuration
  // Try common L89HA config commands
  delay(100);
  GPS.println("$PCAS04,3*1A"); // Try to set GNSS systems (NAVIC/GPS/GLONASS/Galileo)
  delay(100);
  GPS.println("$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02"); // Enable NMEA
  delay(100);

  char line[128];
  int idx = 0;

  for (;;) {
    while (GPS.available()) {
      char c = (char)GPS.read();
      if (c == '\n' || c == '\r') {
        if (idx > 0) {
          line[idx] = '\0';
          parseNmeaLine(line);
          idx = 0;
        }
      } else if (idx < (int)sizeof(line) - 1) {
        line[idx++] = c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// Collect min/max while the operator rotates the CanSat, then remove the
// hard-iron offset from future magnetometer samples.
static void applyMagCalibration(float &x, float &y, float &z) {
  if (!isfinite(x) || !isfinite(y) || !isfinite(z)) return;

  if (magCalActive) {
    if (x < magMinX) magMinX = x;
    if (y < magMinY) magMinY = y;
    if (z < magMinZ) magMinZ = z;
    if (x > magMaxX) magMaxX = x;
    if (y > magMaxY) magMaxY = y;
    if (z > magMaxZ) magMaxZ = z;

    if (millis() - magCalStartMs >= MAG_CAL_DURATION_MS) {
      magOffX = (magMinX + magMaxX) / 2.0f;
      magOffY = (magMinY + magMaxY) / 2.0f;
      magOffZ = (magMinZ + magMaxZ) / 2.0f;
      magCalActive = false;
      magCalDone = true;
      logMsg("[MAG] calibration complete, offsets stored\n");
    }
  }

  if (magCalDone) {
    x -= magOffX;
    y -= magOffY;
    z -= magOffZ;
  }
}

// I2C Sensor Task
void SensorI2CTask(void *pvParameters) {
  for (;;) {
    ImuEnvData data;
    bool imuValid = false;
    bool envValid = false;

    // BNO055 is primary. Fall back to ICM20948 only if BNO data is bad.
    if (bnoOK) {
      sensors_event_t accelEvent, gyroEvent, magEvent;
      bno.getEvent(&accelEvent, Adafruit_BNO055::VECTOR_ACCELEROMETER);
      bno.getEvent(&gyroEvent, Adafruit_BNO055::VECTOR_GYROSCOPE);
      bno.getEvent(&magEvent, Adafruit_BNO055::VECTOR_MAGNETOMETER);

      float ax = accelEvent.acceleration.x;
      float ay = accelEvent.acceleration.y;
      float az = accelEvent.acceleration.z;
      float gx = gyroEvent.gyro.x;
      float gy = gyroEvent.gyro.y;
      float gz = gyroEvent.gyro.z;
      collectGyroCalibration(gx, gy, gz);

      bool accelSane = isfinite(ax) && isfinite(ay) && isfinite(az) &&
                       (fabsf(ax) + fabsf(ay) + fabsf(az) > 0.01f);

      if (accelSane) {
        data.ax = ax;
        data.ay = ay;
        data.az = az;
        data.gx = gx;
        data.gy = gy;
        data.gz = gz;
        float mx = magEvent.magnetic.x;
        float my = magEvent.magnetic.y;
        float mz = magEvent.magnetic.z;
        applyMagCalibration(mx, my, mz);
        data.mx = mx;
        data.my = my;
        data.mz = mz;
        data.imuSource = 1;
        imuValid = true;
      }
    }

    if (!imuValid && icmOK) {
      float axg = 0, ayg = 0, azg = 0;
      float gxd = 0, gyd = 0, gzd = 0;
      float mx = 0, my = 0, mz = 0;

      bool ar = icm.readAccel(axg, ayg, azg);
      bool gr = icm.readGyro(gxd, gyd, gzd);
      bool mr = icm.readMag(mx, my, mz);

      if (ar && gr &&
          isfinite(axg) && isfinite(ayg) && isfinite(azg) &&
          isfinite(gxd) && isfinite(gyd) && isfinite(gzd)) {
        // ICM20948 returns g and deg/s; normalize to m/s^2 and rad/s.
        data.ax = axg * GRAVITY_MPS2;
        data.ay = ayg * GRAVITY_MPS2;
        data.az = azg * GRAVITY_MPS2;
        float gx = gxd * DEG_TO_RAD_F;
        float gy = gyd * DEG_TO_RAD_F;
        float gz = gzd * DEG_TO_RAD_F;
        collectGyroCalibration(gx, gy, gz);
        data.gx = gx;
        data.gy = gy;
        data.gz = gz;
        if (mr && isfinite(mx) && isfinite(my) && isfinite(mz)) {
          applyMagCalibration(mx, my, mz);
          data.mx = mx;
          data.my = my;
          data.mz = mz;
        }
        data.imuSource = 2;
        imuValid = true;
      }
    }
    data.valid = imuValid;

    // BME280 is primary. Fall back to BMP280 only for invalid BME readings.
    if (bmeOK) {
      float t = bme.readTemperature();
      float p = bme.readPressure() / 100.0F;
      float a = bme.readAltitude(SEA_LEVEL_HPA);
      float h = bme.readHumidity();
      if (isfinite(t) && isfinite(p) && p > 100.0f) {
        data.tempC = t;
        data.presHpa = p;
        data.altM = isfinite(a) ? a : 0.0f;
        data.humPct = isfinite(h) ? h : 0.0f;
        data.envSource = 1;
        envValid = true;
      }
    }

    if (!envValid && bmpOK) {
      float t = bmp.readTemperature();
      float p = bmp.readPressure() / 100.0F;
      float a = bmp.readAltitude(SEA_LEVEL_HPA);
      if (isfinite(t) && isfinite(p) && p > 100.0f) {
        data.tempC = t;
        data.presHpa = p;
        data.altM = isfinite(a) ? a : 0.0f;
        data.humPct = 0.0f;
        data.envSource = 2;
        envValid = true;
      }
    }

    // Local pressure-relative AGL release backup: arm only after reaching
    // 800 m above the pressure baseline, then release once on descent through
    // 600 m. The flight computer may also request the same one-shot event.
    if (envValid && data.presHpa > 100.0f) {
      if (padPressureHpa <= 100.0f) padPressureHpa = data.presHpa;
      float agl = 44330.0f * (1.0f - powf(data.presHpa / padPressureHpa, 0.19029496f));
      if (agl > maxAglM) maxAglM = agl;
      if (maxAglM >= P2_ARM_ALT_M) p2AscentArmed = true;
      if (p2AscentArmed && agl <= P2_RELEASE_ALT_M && !p2Deployed)
        deployP2Servo();
    }
    if (imuValid) steeringUpdate((float)data.mx, (float)data.my);

    if (imuValid || envValid) {
      if (dataMutex != NULL &&
          xSemaphoreTake(dataMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        currentData = data;
        lastValidData = data;
        xSemaphoreGive(dataMutex);
      }
      xQueueSend(qS3ImuEnv, &data, 0);
    }

    vTaskDelay(pdMS_TO_TICKS(100)); // 10 Hz sensor read
  }
}

// S3 to Heltec UART Task
void S3UartTxTask(void *pvParameters) {
  uint32_t lastStatus = 0;
  uint32_t lastDbg = 0;
  uint32_t lastData = 0;
  for (;;) {
    uint32_t now = millis();

    TelemetrySnapshot snap;
    if (!getSnapshot(snap, pdMS_TO_TICKS(5))) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    // Send status every 1s
    if (now - lastStatus >= 1000) {
      char statusBuf[192];
      snprintf(statusBuf, sizeof(statusBuf),
               "S3,STATUS,bno=%d,icm=%d,bme=%d,bmp=%d,gps_comm=%d,gps_fix=%d,sd=%d,src_imu=%d,src_env=%d,mag_cal=%d,all=%d\n",
               snap.bno ? 1 : 0, snap.icm ? 1 : 0,
               snap.bme ? 1 : 0, snap.bmp ? 1 : 0,
               snap.gpsComm ? 1 : 0, snap.fix ? 1 : 0, snap.sd ? 1 : 0,
               snap.imu.imuSource, snap.imu.envSource, magCalDone ? 1 : 0,
               ((snap.bno || snap.icm) && (snap.bme || snap.bmp)) ? 1 : 0);
      BoardLink.print(statusBuf);
      lastStatus = now;
    }

    // Send data every 500ms (2 Hz)
    if (now - lastData >= 500) {
      char dataBuf[320];
      snprintf(dataBuf, sizeof(dataBuf),
               "S3,DATA,bno_ax=%.3f,bno_ay=%.3f,bno_az=%.3f,bno_gx=%.3f,bno_gy=%.3f,bno_gz=%.3f,"
               "bme_t=%.2f,bme_p=%.2f,bme_a=%.2f,gpst=%s,lat=%.6f,lon=%.6f,gpsa=%.2f,sats=%d,"
               "imu_src=%d,env_src=%d\n",
               snap.imu.ax, snap.imu.ay, snap.imu.az,
               snap.imu.gx, snap.imu.gy, snap.imu.gz,
               snap.imu.tempC, snap.imu.presHpa, snap.imu.altM,
               snap.gpsTimeIst, snap.lat, snap.lon, snap.alt, snap.sats,
               snap.imu.imuSource, snap.imu.envSource);
      BoardLink.print(dataBuf);
      lastData = now;
    }

    if (now - lastDbg > 2000) {
      char db[200];
      snprintf(db, sizeof(db),
               "[S3DBG] ax=%.2f ay=%.2f az=%.2f t=%.1f p=%.1f alt=%.1f gpsIST=%s fix=%d sats=%d src=%d/%d\n",
               snap.imu.ax, snap.imu.ay, snap.imu.az,
               snap.imu.tempC, snap.imu.presHpa, snap.imu.altM,
               snap.gpsTimeIst, snap.fix ? 1 : 0, snap.sats,
               snap.imu.imuSource, snap.imu.envSource);
      logMsg(db);
      lastDbg = now;
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// SD Task - append a CSV snapshot at 1 Hz. Kept low priority and non-critical.
void SDTask(void *pvParameters) {
  for (;;) {
    if (sdOK) {
      TelemetrySnapshot snap;
      if (getSnapshot(snap, pdMS_TO_TICKS(50))) {
        File f = SD.open("/cansat_log.csv", FILE_APPEND);
        if (f) {
          if (f.size() == 0) {
            f.println("millis,ax_mps2,ay_mps2,az_mps2,gx_rads,gy_rads,gz_rads,"
                      "temp_c,pres_hpa,alt_m,gps_ist,lat,lon,gps_alt_m,sats,fix,"
                      "imu_src,env_src,bno,icm,bme,bmp");
          }
          char buf[300];
          snprintf(buf, sizeof(buf),
                   "%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                   "%.2f,%.2f,%.2f,%s,%.6f,%.6f,%.2f,%d,%d,%d,%d,%d,%d,%d,%d",
                   (unsigned long)millis(),
                   snap.imu.ax, snap.imu.ay, snap.imu.az,
                   snap.imu.gx, snap.imu.gy, snap.imu.gz,
                   snap.imu.tempC, snap.imu.presHpa, snap.imu.altM,
                   snap.gpsTimeIst, snap.lat, snap.lon, snap.alt, snap.sats,
                   snap.fix ? 1 : 0, snap.imu.imuSource, snap.imu.envSource,
                   snap.bno ? 1 : 0, snap.icm ? 1 : 0,
                   snap.bme ? 1 : 0, snap.bmp ? 1 : 0);
          f.println(buf);
          f.close();
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// Sole reader of the Heltec UART. Handles hard-test control and command
// echoes. Do not add another BoardLink reader: two readers race and drop bytes.
void HardTestTask(void *pvParameters) {
  char line[128];
  int idx = 0;
  int angle = 0;
  int dir = 1;
  uint32_t lastSweep = 0;
  uint32_t lastPrint = 0;

  for (;;) {
    while (BoardLink.available()) {
      char c = (char)BoardLink.read();
      if (c == '\r' || c == '\n') {
        line[idx] = '\0';
        if (memcmp(line, "CMDPRINT:", 9) == 0) {
          logMsg("[H-CMD] ");
          logMsg(line + 9);
          logMsg("\n");
        } else if (strcmp(line, "HARDTEST,START") == 0) {
          if (!hardTestActive) {
            hardTestActive = true;
            hardTestStartMs = millis();
            angle = 0;
            dir = 1;
            servoAttachAll();
            logMsg("[HARDTEST] steering-servo sweep start (GPIO8/3); GPIO18 stays locked\n");
            BoardLink.println("S3,EVENT,HARDTEST,STARTED");
          }
        } else if (strcmp(line, "HARDTEST,STOP") == 0) {
          if (hardTestActive) {
            hardTestActive = false;
            servoDetachAll();
            logMsg("[HARDTEST] servo sweep stop\n");
            BoardLink.println("S3,EVENT,HARDTEST,STOPPED");
          }
        } else if (strcmp(line, "CAL,MAG") == 0) {
          magMinX = magMinY = magMinZ = 1e9f;
          magMaxX = magMaxY = magMaxZ = -1e9f;
          magOffX = magOffY = magOffZ = 0.0f;
          magCalStartMs = millis();
          magCalActive = true;
          magCalDone = false;
          logMsg("[MAG] calibration started - rotate CanSat for 20s\n");
        } else if (strcmp(line, "CAL,ALL") == 0) {
          magMinX = magMinY = magMinZ = 1e9f;
          magMaxX = magMaxY = magMaxZ = -1e9f;
          magOffX = magOffY = magOffZ = 0.0f;
          magCalStartMs = millis();
          magCalActive = true;
          magCalDone = false;
          gyroCalSumX = gyroCalSumY = gyroCalSumZ = 0;
          gyroCalCount = 0;
          gyroCalStartMs = millis();
          gyroCalActive = true;
          logMsg("[CAL] all started: keep still 2s for gyro, then rotate for mag (20s)\n");
        } else if (strcmp(line, "P2,DEPLOY") == 0) {
          p2AscentArmed = true;
          maxAglM = P2_ARM_ALT_M;
          deployP2Servo();
        } else if (strncmp(line, "TARGET,", 7) == 0) {
          double lat, lon;
          if (sscanf(line + 7, "%lf,%lf", &lat, &lon) == 2 &&
              isfinite(lat) && isfinite(lon) && fabs(lat) <= 90.0 && fabs(lon) <= 180.0) {
            if (dataMutex && xSemaphoreTake(dataMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
              steeringTargetLat = lat;
              steeringTargetLon = lon;
              steeringTargetSet = true;
              xSemaphoreGive(dataMutex);
            }
          }
        }
        idx = 0;
      } else if (c != '\0' && idx < (int)sizeof(line) - 1) {
        line[idx++] = c;
      }
    }

    if (hardTestActive) {
      if (millis() - hardTestStartMs >= 10000UL) {
        hardTestActive = false;
        servoDetachAll();
        logMsg("[HARDTEST] servo sweep timeout stop\n");
        BoardLink.println("S3,EVENT,HARDTEST,TIMEOUT");
      } else {
        if (millis() - lastSweep >= 20) {
          angle += dir * 5;
          if (angle >= 180) { angle = 180; dir = -1; }
          if (angle <= 0)   { angle = 0;   dir = 1;  }
          servoWriteAll(angle);
          lastSweep = millis();
        }
        if (millis() - lastPrint >= 1000) {
          char db[220];
          snprintf(db, sizeof(db),
                   "[HARDTEST] servo=%d ax=%.2f ay=%.2f az=%.2f gx=%.2f gy=%.2f gz=%.2f "
                   "t=%.1f p=%.1f alt=%.1f gps=%s fix=%d sats=%d\n",
                   angle, currentData.ax, currentData.ay, currentData.az,
                   currentData.gx, currentData.gy, currentData.gz,
                   currentData.tempC, currentData.presHpa, currentData.altM,
                   (gpsFixValid ? gpsTimeStr.c_str() : lastGpsTimeStr.c_str()),
                   gpsFixValid ? 1 : 0, (gpsFixValid ? gpsSats : lastGpsSats));
          logMsg(db);
          lastPrint = millis();
        }
      }
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void setup() {
  Serial.begin(115200);
  // S3 onboard LED HIGH constantly
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  // Establish GPIO18's known locked position exactly as in the proven bench
  // sample. Its only operational commands are 1500 us (locked) and 2500 us
  // (release); GPIO18 is excluded from every sweep.
  servoP1.setPeriodHertz(50);
  if (servoP1.attach(SERVO_P1_PIN, 500, 2500)) {
    servoP1.writeMicroseconds(1500);
  }
  BoardLink.begin(115200, SERIAL_8N1, UART_TO_HELTEC_RX_PIN, UART_TO_HELTEC_TX_PIN);
  GPS.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  
  // Init sensors
  if (bno.begin()) {
    bno.setExtCrystalUse(true);
    bnoOK = true;
  }
  if (icm.begin(Wire, 0x69)) {
    icmOK = icm.applyBasicDefaults();
  }
  // BME280 is primary; BMP280 is an independent fallback on a different
  // address. Both must be initialised even when the BME280 is present,
  // otherwise the fallback is unavailable if BME reads fail later.
  if (bme.begin(0x76)) {
    bmeOK = true;
  }
  if (bmp.begin(0x77, 0x58)) {
    bmpOK = true;
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X4,
                    Adafruit_BMP280::STANDBY_MS_1);
  }

  // SD
  SPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, SPI, 4000000)) {
    sdOK = true;
  }

  // Create queues and mutex before starting any task
  qLog = xQueueCreate(64, sizeof(char*));
  qS3ImuEnv = xQueueCreate(16, sizeof(ImuEnvData));
  qS3Gps = xQueueCreate(16, sizeof(int));
  dataMutex = xSemaphoreCreateMutex();

  // Create tasks
  xTaskCreate(PrintTask, "PrintTask", 2048, NULL, 1, NULL);
  xTaskCreate(GPSTask, "GPSTask", 4096, NULL, 2, NULL);
  xTaskCreate(SensorI2CTask, "SensorI2CTask", 4096, NULL, 3, NULL);
  xTaskCreate(S3UartTxTask, "S3UartTxTask", 4096, NULL, 3, NULL);
  xTaskCreate(SDTask, "SDTask", 2048, NULL, 1, NULL);
  xTaskCreate(HardTestTask, "HardTestTask", 3072, NULL, 2, NULL);
}

void loop() {
  vTaskDelete(NULL);
}
