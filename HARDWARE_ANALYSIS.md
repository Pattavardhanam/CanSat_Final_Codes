# CANSAT Hardware & Firmware Analysis

## System Architecture

Two microcontrollers:
1. **ESP32-S3 Sensor PCB** - sensor acquisition and microSD logging board
2. **Heltec WiFi LoRa 32 V4 R8 (ESP32-S3R8 based)** - flight computer with RTC, battery monitoring, radio, onboard LED/buzzer, and command handling

They communicate over UART. The S3 sends `S3,STATUS,...` and `S3,DATA,...` lines to the Heltec at 115200 baud. The Heltec adds its own data (RTC, battery), runs the state machine, and handles both telemetry downlink and command uplink on **LoRa and XBee simultaneously**. Commands are de-duplicated so a command arriving on both radios executes only once. The S3 also writes a 1 Hz CSV log to microSD.

## ESP32-S3 Sensor Board Pins

| Function | Pins | Notes |
|----------|------|-------|
| I2C (shared) | SDA=GPIO2, SCL=GPIO1 | 400kHz. BNO055(0x28), ICM20948(0x69), BME280(0x76), BMP280(0x77) |
| GPS L89HA | S3 TX=GPIO47, S3 RX=GPIO48 | 9600 8N1. S3 TX(GPIO47)->GPS RX, S3 RX(GPIO48)<-GPS TX; `7semi_L89HA` parser on UART2 |
| Inter-board UART to Heltec | S3 TX=GPIO43, S3 RX=GPIO44 | 115200 8N1 |
| microSD SPI | CS=GPIO10, MOSI=GPIO11, SCK=GPIO12, MISO=GPIO13 | 4MHz init |
| Status LED | GPIO21 | ON when all required sensors OK |
| P2 release servo | GPIO18 | Automatic S3-local trigger after pressure altitude reaches 1000 m then descends through 600 m; backup `CMD_P2_DEPLOY` bypasses gate. Moves to 90°, then sweeps 0°–180° over 60 s. |
| Left/right brake servos | GPIO3 / GPIO8 | GPS/compass target steering, updated about every 2 s; neutral 0°, pull 90°. Disabled while simulated altitude is active. GPIO3 is a strapping pin, attached after boot. |

## Heltec WiFi LoRa 32 V4 / V4 R8 Pins

The flight sketch configures the inter-board UART as RX=GPIO47, TX=GPIO33. The project owner
reports the installed Heltec/S3 link works. Earlier variant-conflict notes are obsolete; preserve
the existing wiring and configuration.

| Function | Pins | Notes |
|----------|------|-------|
| RTC DS3231 (Wire) | SDA=GPIO5, SCL=GPIO6 | 0x68, AT24C32 EEPROM @ 0x57. |
| INA219 Battery Monitor (Wire1) | SDA=GPIO3, SCL=GPIO4 | 0x40, separate I2C bus |
| Inter-board UART from S3 | RX=GPIO47, TX=GPIO33 (firmware config) | 115200 8N1, existing installed link; reads sensor data and transmits commands to S3. |
| XBee Pro | TX=GPIO43, RX=GPIO44 | 115200 8N1 (standalone XBEE_transmitter.ino test) |
| LoRa (inbuilt) | Internal (SX1262) | 865.5 MHz, SF7, BW125, CR4/5, 14 dBm |
| External LED 1/2 | GPIO19 / GPIO20 | Not driven. On the R8 these are USB D-/D+ (native USB-C). |
| Buzzer | GPIO48 | LEDC PWM 2500 Hz, 8-bit, 50% duty (ledcAttach/ledcWrite) |
| Status LED | GPIO46 (R8) / GPIO35 (V4) | R8 white LED is GPIO46; GPIO35 is PSRAM on R8. |
| BLDC ESC PWM | Disabled | No ESC/motor output. `gspin` is synthetic telemetry (~40–200), not RPM. |

**Removed:** Vext. Not part of this hardware; ignore ENABLE_VEXT/VEXT_CTRL_PIN in heltec_monitor.ino.
(On the R8, Vext is GPIO40 if ever needed.)

**Status LED note:** the flight firmware drives only the onboard LED (`LED_STATUS`, GPIO46 on R8 /
GPIO35 on V4). External LEDs on GPIO19/GPIO20 are not driven (USB D-/D+ on R8). On the S3,
`LED_BUILTIN` is used with a GPIO21 fallback for custom boards.

### Actuation status
Normal operation includes S3-local release and brake steering. Heltec reports flight
state and sends commands; the S3 actuates locally.

- **GPIO18 release:** pressure altitude must reach at least 1000 m and then descend across 600 m; backup `CMD_P2_DEPLOY` bypasses the gate. Servo moves to 90°, then sweeps 0°–180° over 60 s.
- **GPIO3/GPIO8 steering:** GCS GPS target plus compass heading; simple control updates every 2 s. Near target, both servos can pull; otherwise steering selects a side. Simulated-altitude mode suppresses steering.
- **GPIO3:** ESP32-S3 strapping pin; attached after boot.
- **No motor actuator:** ESC is not driven. `gspin` is synthetic telemetry only.
- **`CMD_SET_TEST_MODE`:** simulated climb/descent, P2 at 600 m, landing, and GPIO18 release exercise; not GPIO3/GPIO8 steering. Auto-exits after 25 s.

## Ground Station (Heltec WiFi LoRa 32 V4)

Dedicated receiver/relay board:
- **XBee Pro**: UART `RX=GPIO44`, `TX=GPIO43`, 115200 8N1 via `HardwareSerial`.
- **Built-in LoRa SX1262**: 865.5 MHz, SF7, BW125, CR4/5. Receives the same packet; transmits relayed commands half-duplex.
- Relays operator `CMD_...` lines entered on USB Serial to the flight computer over **both** XBee and LoRa (twice per radio). The flight computer suppresses duplicates within 2 seconds.
- Normal telemetry output prefers LoRa and drops the duplicate XBee copy received within 1.2 seconds. The `TEST` command switches to XBee-only telemetry for 10 seconds for link debugging.
- If no valid telemetry is received from either radio for 2 seconds, the ground station prints a zero-filled telemetry-shaped heartbeat at 1 Hz:
  `009,0,0,0.0,0.0,0.0,0.00,000000,0.000000,0.000000,0.0,0,0.0;0.0;0.0,0.0,0,0,0.0,0.0,0`
  This is local USB debug output only; it is not transmitted.
- Build the ground station with **USB CDC On Boot: Enabled** (`CDCOnBoot=cdc`) so `Serial` uses native USB. With CDC disabled, UART0 uses GPIO43/44 and conflicts with the XBee.

### XBee UART wiring (flight and ground)
| Heltec | XBee module | Note |
| :-- | :-- | :-- |
| `GPIO43` (TX) | `DIN` (pin 3) | Data from Heltec into XBee. On a breakout labelled TX/RX, this is usually the **RX/DIN** pin. |
| `GPIO44` (RX) | `DOUT` (pin 2) | Data from XBee into Heltec. On a breakout labelled TX/RX, this is usually the **TX/DOUT** pin. |
| `GND` | `GND` | Common ground is required. |
| `3.3V` | `VCC` | **3.3 V only.** XBee Pro can draw several hundred mA during transmit, so use a supply/regulator rated for it. |

Both flight and ground use the same mapping and 115200 8N1. Do not connect a 5 V
UART directly to XBee DIN/DOUT.

## Libraries

### ESP32-S3
```cpp
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <7Semi_ICM20948.h>
#include <Adafruit_BME280.h>
#include <Adafruit_BMP280.h>
```
Servo:
```cpp
// LEDC built into the ESP32 Arduino core; no ESP32Servo library needed.
// S3 uses these pins for local release / steering and hard tests.
ledcAttach(18, 50, 16);
ledcWrite(18, duty);
```
GPIO18 is the P2 release output; GPIO3/GPIO8 are brake steering outputs.

### Heltec
```cpp
#include <Wire.h>
#include <math.h>
#include <DS3231.h>             // Andrew Wickert (NorthernWidget)
#include <Adafruit_INA219.h>    // + Adafruit BusIO
#include "Arduino.h"
#include "LoRaWan_APP.h"        // Heltec LoRaWAN/Radio framework
```
- LEDC for the buzzer is built into the ESP32 Arduino core (`ledcAttach`, `ledcWrite`).
- XBee uses plain `HardwareSerial`.

## Communication

### S3 -> Heltec UART (115200)
Status (1 Hz):
```
S3,STATUS,bno=,icm=,bme=,bmp=,gps_comm=,gps_fix=,sd=,src_imu=,src_env=,mag_cal=,all=
```
Data (2 Hz):
```
S3,DATA,bno_ax=,bno_ay=,bno_az=,bno_gx=,bno_gy=,bno_gz=,
bme_t=,bme_p=,bme_a=,gpst=HH:MM:SS,lat=,lon=,gpsa=,sats=,imu_src=,env_src=
```

### Downlink packet format (LoRa and XBee)

Both radios transmit the exact same packet simultaneously:
```
009,<missionSec>,<packetCount>,<alt>,<pres>,<temp>,<volt>,<gnssTimeHHMMSS>,
<lat>,<lon>,<gnssAlt>,<sats>,<ax>;<ay>;<az>,<gspin>,<state>,<p2DeployMode>,
<gx>,<gy>,<rssi>
```
- `gnssTimeHHMMSS` is six digits (colons stripped by the Heltec) and represents **IST** time (+5:30 converted on the S3).
- `gspin` is a synthetic varying compatibility field (~40–200), not actual RPM; no ESC is driven.
- `p2DeployMode` is latched to 1 when the state machine reports `P2_DEPLOY`, or `DESCENT_P2` while at/below the P2 altitude band and still descending. It is not latched by a slow P1 descent or a hover.
- `rssi` is transmitted as `0` by the flight computer. The ground receiver replaces it with measured LoRa RSSI from `OnRxDone(...)` for LoRa packets; XBee packets keep the packet value.

Diagnostic packets also start with `009,` and end with a `0` RSSI placeholder:
```
009,PONG,<millis>,<rssi>
009,TEST,bno,icm,bme,bmp,gps_comm,gps_fix,sd,ina,mag_cal,led,buzzer,src_imu,src_env,all,<rssi>
009,NAV,<distance_m>,<bearing_deg>,<rssi>
```
`TEST` is sent at 1 Hz only in bench test mode. `led`/`buzzer` mean
commanded/tested, not electrically sensed. `NAV` is sent at 1 Hz after
`CMD_SET_GCS_LOC` when GPS is valid; bearing is from the CanSat toward the
ground station.

## Sensor Programming

- **BNO055**: `Adafruit_BNO055 bno(55, 0x28, &Wire)`, `begin()`, `setExtCrystalUse(true)`, read accel/gyro/mag via `sensors_event_t`. **Primary IMU.**
- **ICM20948 (7Semi)**: `begin(Wire, 0x69)`, `applyBasicDefaults()`, WHO_AM_I expected 0xEA, `readAccel/readGyro/readMag`. **Backup only**: used only when the BNO055 read is invalid. Returns g and deg/s, converted to m/s^2 and rad/s for the packet.
- **BME280**: `begin(0x76, &Wire)`, `setSampling()`. **Primary environment sensor.**
- **BMP280**: check presence at 0x77, `begin(0x77, 0x58)`, `setSampling(MODE_NORMAL, X2, X16, FILTER_X4, STANDBY_MS_1)`. Initialised independently of the BME280 so the fallback is always available. **Backup only**: used only when the BME280 read is invalid.
- **Source reporting**: every S3 data line carries `imu_src`/`env_src` (0=none, 1=primary, 2=backup). The flight state machine uses those flags, so launch/landing detection continues on the backup sensors.
- **Calibration**: `CMD_CAL_ALL` captures accel XYZ, gyro X/Y and pressure telemetry references, then starts a 20 s S3 magnetometer calibration. `CMD_CAL_GYRO` is ignored. Raw S3 values for state estimation are unchanged.
- **Mag usage**: S3 magnetometer data supports hard-iron calibration and basic compass heading for brake steering; mag is not downlinked.
- **GPS L89HA**: 9600 baud, RX GPIO48/TX GPIO47, 7semi L89HA parser with checksum and fix validation. Time is converted from UTC to **IST** (+5:30) on the S3. `gps_comm` goes true when NMEA is seen within 5 seconds.
- **microSD**: SPI at 4 MHz, `/cansat_log.csv`, appended at 1 Hz from a mutex-protected snapshot. SD is optional and never blocks telemetry.
- **DS3231**: DS3231 library, set from compile time only if invalid, read time and temperature. Launch epoch persisted in AT24C32.
- **INA219**: on Wire1, `begin(&Wire1)`, default 32V/2A calibration, `loadV = busV + shuntmV/1000`, 1S LiPo voltage-to-percent table.
- **BLDC**: no ESC output. `gspin` is synthetic and must not be interpreted as measured motor RPM.

## Commands

- Ground station accepts `CMD_...` lines on USB Serial and relays them over **XBee and LoRa** (twice per radio for reliability; XBee only during the ground `TEST` mode).
- Flight computer receives commands on XBee (`XBeeCmdTask`) and LoRa (`OnRxDone`) into one queue.
- `CommandTask` de-duplicates by hash within a 2-second window, so the same command arriving on both radios executes once.
- `CMD_PING` sends `009,PONG,<millis>,<rssi>` on both radios.
- `CMD_START_TM` / `CMD_STOP_TM` enable/disable normal telemetry.
- `CMD_CAL_ALL` captures accel/gyro/pressure telemetry references and starts S3 magnetometer calibration. `CMD_CAL_GYRO` is ignored.
- `CMD_CAL_MAG` starts a 20 s S3 hard-iron calibration; rotate the CanSat during the window.
- `CMD_ZERO_ALT` stores launchpad pressure and reports transmitted altitude as 0 m at the pad.
- `CMD_SET_TEST_MODE` runs simulated climb/descent (100 m/s to 1000 m, descending by 100 m/s, P2 at 600 m, then five seconds landed), exercises GPIO18 release and auto-exits after 25 s; it does not exercise steering servos.

## Build and upload targets (verified)

Arduino CLI compilation succeeded for the operational sketches. Use ESP32 core 3.3.12 for the S3 (`ESP32S3 Dev Module`) and Heltec core 3.3.8 for both Heltec V4 R8 boards (`Heltec WiFi LoRa 32 (V4)`, USB CDC On Boot enabled).

| Board role | Sketch |
|---|---|
| S3 sensor PCB | `ESP32-S3_Telemetry/ESP32-S3_Telemetry.ino` |
| Flight computer Heltec | `HeltecV4_Telemetry/HeltecV4_Telemetry.ino` |
| Ground station Heltec | `GroundStation_HeltecV4/GroundStation_HeltecV4.ino` |

Both Heltec builds passed with `CDCOnBoot=cdc`. The flight sketch was uploaded to `/dev/ttyACM0`; flash hash verification passed and the board reset. Compilation/upload does not validate physical actuator operation; no physical mission test was performed.
- `CMD_SET_GCS_LOC,<lat>,<lon>` enables a 1 Hz `009,NAV,<distance_m>,<bearing_deg>,<rssi>` recovery line.
- `CMD_REBOOT` restarts the flight computer.
