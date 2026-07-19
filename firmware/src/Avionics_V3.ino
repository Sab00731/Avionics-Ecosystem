/*
  ============================================================================
  Avionics — V3 "Bulletproof & Simple" Flight Firmware
  ============================================================================

  Why V3 exists: V2's hardware-FIFO + 3-state-Kalman sensor path caused
  repeated I2C lockups on the bench. This version rips that out entirely and
  goes back to the simplest thing that reliably works — plain register polls
  and an EWMA velocity filter — while keeping the RTOS architecture (double-
  buffered SD logging, lock-minimal critical sections, TWDT) professional.

  THE GOLDEN RULE: sensorTask polls MPU6050::getMotion6() once per 100Hz
  tick. No FIFO. No Kalman filter. BMP280 is polled at 50Hz. Vertical
  velocity comes from differentiating a lightly-smoothed altitude signal and
  running that through an EWMA — two lines of math, heavily commented below.

  ARCHITECTURE AT A GLANCE:
    - sensorTask (100Hz, core 1, high priority): polls sensors, runs the
      state machine, appends binary log records.
    - sdWriterTask (core 1, low priority): drains the SD queue, does the
      actual (potentially slow) file I/O, off the sensor task's back.
    - loop() (core 1, default priority): serial console + Telnet server +
      1Hz telemetry broadcast. None of this is timing-critical.
    - TWDT watches sensorTask and sdWriterTask; either one hanging reboots
      the MCU rather than freezing flight logic silently.

  STORAGE: SD card only (no LittleFS in this build). The flight-file counter
  itself is persisted on the SD card in a tiny "/_counter.dat" file, so no
  second flash filesystem is needed at all.

  TELNET CONTROL (AP mode — connect directly to the rocket's own hotspot,
  no launch-site WiFi router required):
    SSID: see AP_SSID / AP_PASS below
    Port: 23
    Commands: launch, stop, servo, zero, cal, status
    While armed & logging, telemetry (time, altitude, velocity, state) is
    broadcast to the connected client once per second.
  ============================================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <Adafruit_BMP280.h>
#include <MPU6050.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <string.h>
#include <ESP32Servo.h>
// ============================================================================
// HARDWARE CONFIG
// ============================================================================
#define I2C_SDA_PIN 22
#define I2C_SCL_PIN 21

// SD (VSPI)
#define SD_CS_PIN 5
#define SD_MOSI 23
#define SD_MISO 19
#define SD_SCK  18

// Servo
Servo myServo;
#define SERVO_PIN 27
// Status LED
#define STATUS_LED 2

// Wi-Fi Telnet (AP mode: rocket broadcasts its own hotspot for bench/pad use)
const char *WIFI_SSID = "S007";          // Your Wi-Fi Network Name
const char *WIFI_PASS = "Shriramajayam7";  // Your Wi-Fi Password
const uint16_t TELNET_PORT = 23;

// ============================================================================
// TUNING & CONSTANTS
// ============================================================================
const int SERVO_STOP    = 90;
const int SERVO_EJECT   = 160;
const int SERVO_RETRACT = 45;

const uint32_t SERVO_EJECT_TIME = 500;
const uint32_t SERVO_RETRACT_TIME = 500;

const uint32_t LAUNCH_DEBOUNCE_MS  = 40;
const uint32_t BURNOUT_DEBOUNCE_MS = 60;
const float LAUNCH_ACCEL_G  = 3.0f;
const float BURNOUT_ACCEL_G = 1.5f;

const int IMU_HZ  = 100;
const int BARO_HZ = 50;
const uint32_t IMU_PERIOD_MS = 1000 / IMU_HZ;

// Boost phase safety net — force COAST if burnout debounce somehow never
// fires (e.g. a very long-burning motor). Independent of the apogee timeout.
const uint32_t BOOST_TIMEOUT_MS = 3000;

// Mach lockout: ignore baro-based apogee triggers for this long after launch,
// to ride out rail-exit / transonic pressure transients.
const float MACH_LOCKOUT_S = 0.75f;  // tune between 0.5 - 1.0s

// Apogee detection (100m-flight tuned — no sliding window, just peak-tracking)
const float APOGEE_DROP_METERS   = 1.5f;   // must drop this far below tracked peak
const float VZ_NEG_THRESHOLD     = -0.4f;  // m/s, EWMA velocity must be below this
const uint32_t APOGEE_CONFIRM_MS = 100;    // debounce before acting on a candidate
const uint32_t APOGEE_TIMEOUT_MS = 20000;   // absolute fallback: deploy regardless, 20s after launch

// Baro pre-filter + velocity filtering
const float BARO_SPIKE_THRESHOLD_M = 20.0f; // reject single-sample spikes bigger than this
const float ALT_ALPHA = 0.40f;              // EWMA coefficient: altitude smoothing (higher = less lag, more noise)
const float VZ_ALPHA  = 0.25f;              // EWMA coefficient: velocity smoothing
const float SEALEVEL_HPA = 1013.25f;

const uint32_t SD_FLUSH_TIMEOUT_MS = 800;

// Single defensive line against an indefinite I2C hang (no bit-bang recovery
// machinery in this build — see the V3 design note at the top of the file).
const uint32_t I2C_TIMEOUT_MS = 50;

// Task Watchdog
const uint32_t TWDT_TIMEOUT_S = 5;

// Double buffer for binary SD logging
#define BUFFER_SIZE (4 * 1024)
static uint8_t bufA[BUFFER_SIZE];
static uint8_t bufB[BUFFER_SIZE];
static uint8_t *curBuf = bufA;
static size_t curPos = 0;

#define SD_QUEUE_DEPTH 12
#define WRITER_STACK 4096
#define SENSOR_STACK 8192

const uint32_t LOG_MAGIC = 0x524C464C; // 'R','L','F','L'
const char *COUNTER_FN = "/_counter.dat";

// ============================================================================
// SENSORS
// ============================================================================
Adafruit_BMP280 bmp;
MPU6050 mpu;

float accel_bias_x = 0.0f, accel_bias_y = 0.0f, accel_bias_z = 0.0f;
float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f;

float base_altitude = 0.0f;
bool base_alt_calibrated = false;

// ============================================================================
// FLIGHT STATE MACHINE
// ============================================================================
enum FlightState { ARMED = 0, BOOST, COAST, EJECTED };
volatile FlightState state = ARMED;
volatile bool flightActive = false;  // gates launch-detection + SD logging; toggled by "launch"/"stop"
volatile bool ejected_flag = false;

unsigned long t_arm_ms = 0;
unsigned long t_launch_ms = 0;
volatile float peak_altitude = 0.0f;
uint32_t seq_counter = 0;

// Live telemetry, updated by sensorTask, read by loop()/Telnet. Plain 32-bit
// values are read/written atomically on ESP32, so no mutex is needed for
// this loose-consistency telemetry use.
volatile float g_alt_filt   = 0.0f;
volatile float g_vz_smooth  = 0.0f;

// Per-record event flags — set by the state machine, consumed (and cleared)
// by the next log record built in sensorTask. This replaces a separate
// event-log subsystem: transitions are simply flagged inline in the normal
// SD binary stream.
#define EVT_LAUNCH  0x01
#define EVT_BURNOUT 0x02
#define EVT_APOGEE  0x04
#define EVT_EJECTED 0x08
volatile uint8_t pendingEventFlags = 0;

// ============================================================================
// LOG RECORD (binary, written to SD)
// ============================================================================
#pragma pack(push,1)
typedef struct {
  uint32_t t_ms;
  int32_t  alt_cm;
  int16_t  vz_cms;
  int16_t  ax_mg;
  int16_t  ay_mg;
  int16_t  az_mg;
  int16_t  gx_raw;
  int16_t  gy_raw;
  int16_t  gz_raw;
  uint8_t  state;
  uint8_t  events;
} LogRecord;
#pragma pack(pop)

// ============================================================================
// CRC32 — SD chunk integrity (MAGIC | LEN | CRC32 | payload)
// ============================================================================
uint32_t crc32_table[256];
void init_crc32_table() {
  const uint32_t poly = 0xEDB88320UL;
  for (uint32_t i = 0; i < 256; ++i) {
    uint32_t crc = i;
    for (uint32_t j = 0; j < 8; ++j)
      crc = (crc & 1) ? (crc >> 1) ^ poly : crc >> 1;
    crc32_table[i] = crc;
  }
}
uint32_t crc32(const uint8_t *buf, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; ++i)
    crc = (crc >> 8) ^ crc32_table[(crc ^ buf[i]) & 0xFF];
  return crc ^ 0xFFFFFFFFUL;
}

// ============================================================================
// QUEUE MESSAGE + RTOS PRIMITIVES
// ============================================================================
typedef struct {
  uint8_t *buf;
  size_t len;
  bool is_flush;
} BufferMsg;

QueueHandle_t sdQueue = NULL;
SemaphoreHandle_t sdFlushAck = NULL;
portMUX_TYPE bufferMux = portMUX_INITIALIZER_UNLOCKED;

char current_flight_fname[64] = {0};

// Wi-Fi Telnet
WiFiServer telnetServer(TELNET_PORT);
WiFiClient telnetClient;

// ============================================================================
// PROTOTYPES
// ============================================================================
void sdWriterTask(void *pvParameters);
void sensorTask(void *pvParameters);
bool flushSDBuffered(uint32_t timeout_ms = 700);
void appendLogRecordSafely(const LogRecord &rec);
void fireEjection();
void calibrateSensors();
void calibrateBaroBase();
bool ensureFlightFilenameOnce();
bool configureMPU();
void initWatchdog();
void processCommand(String cmd, Stream &out);
void handleTelnet();

// ============================================================================
// TASK WATCHDOG TIMER SETUP
// ============================================================================
// API differs between Arduino-ESP32 core 2.x (IDF4) and core 3.x (IDF5).
// Both complete code paths are provided; the correct one is auto-selected.
void initWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  esp_task_wdt_config_t twdt_config = {
    .timeout_ms = TWDT_TIMEOUT_S * 1000,
    .idle_core_mask = 0,
    .trigger_panic = true,
  };
  esp_task_wdt_reconfigure(&twdt_config);
#else
  esp_task_wdt_init(TWDT_TIMEOUT_S, true);
#endif
}

// ============================================================================
// MPU6050 CONFIGURATION — plain register setup, NO FIFO
// ============================================================================
bool configureMPU() {
  mpu.initialize();
  if (!mpu.testConnection()) return false;
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_16); // ±16g
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);  // ±2000 dps
  mpu.setDLPFMode(3);  // ~44 Hz low-pass, cheap hardware noise rejection
  mpu.setRate(9);      // 1kHz / (1+9) = 100Hz internal sample rate
  return true;
}

// ============================================================================
// SD RING BUFFER — lock-minimal append
// ============================================================================
// The critical section below does ONLY pointer/index bookkeeping and the
// buffer-swap decision — no memcpy, no I/O while the spinlock is held. The
// actual copy happens after the lock is released, into a slot that was
// exclusively reserved (via curPos) before release — still race-free.
void appendLogRecordSafely(const LogRecord &rec) {
  uint8_t *reservedPtr = nullptr;
  BufferMsg toSend = {0};
  bool didSwap = false;

  portENTER_CRITICAL(&bufferMux);
  if (curPos + sizeof(LogRecord) > BUFFER_SIZE) {
    toSend.buf = curBuf;
    toSend.len = curPos;
    toSend.is_flush = false;
    curBuf = (curBuf == bufA) ? bufB : bufA;
    curPos = 0;
    didSwap = true;
  }
  reservedPtr = curBuf + curPos;
  curPos += sizeof(LogRecord);
  portEXIT_CRITICAL(&bufferMux);

  memcpy(reservedPtr, &rec, sizeof(LogRecord)); // outside the lock

  if (didSwap) {
    if (xQueueSend(sdQueue, &toSend, pdMS_TO_TICKS(10)) != pdTRUE) {
      BufferMsg dropped;
      if (xQueueReceive(sdQueue, &dropped, 0) == pdTRUE) {
        xQueueSend(sdQueue, &toSend, 0);
      } else {
        xQueueSend(sdQueue, &toSend, pdMS_TO_TICKS(50));
      }
    }
  }
}

// Swap out whatever is in the active buffer (even if not full) and block
// until sdWriterTask has processed it. Used for: apogee ejection (must not
// lose data), "stop" command, and the "servo" bench-test command.
bool flushSDBuffered(uint32_t timeout_ms) {
  BufferMsg m = {0};
  bool dataToSend = false;

  portENTER_CRITICAL(&bufferMux);
  if (curPos > 0) {
    m.buf = curBuf;
    m.len = curPos;
    m.is_flush = false;
    curBuf = (curBuf == bufA) ? bufB : bufA;
    curPos = 0;
    dataToSend = true;
  }
  portEXIT_CRITICAL(&bufferMux);

  if (dataToSend) {
    if (xQueueSend(sdQueue, &m, pdMS_TO_TICKS(200)) != pdTRUE) {
      BufferMsg dropped;
      if (xQueueReceive(sdQueue, &dropped, 0) == pdTRUE) {
        xQueueSend(sdQueue, &m, 0);
      }
    }
  }

  BufferMsg marker = {NULL, 0, true};
  xQueueSend(sdQueue, &marker, pdMS_TO_TICKS(200));

  return xSemaphoreTake(sdFlushAck, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

// ============================================================================
// SD WRITER TASK
// ============================================================================
void sdWriterTask(void *pvParameters) {
  esp_task_wdt_add(NULL);
  BufferMsg msg;

  while (1) {
    // Timed receive so we always reach esp_task_wdt_reset() at least every
    // 500ms even when idle — the watchdog only fires on a genuine hang
    // (e.g. stuck inside SD.open()/write()/flush()), not on quiet periods.
    if (xQueueReceive(sdQueue, &msg, pdMS_TO_TICKS(500)) == pdTRUE) {
      digitalWrite(STATUS_LED, LOW);
      if (msg.is_flush) {
        xSemaphoreGive(sdFlushAck);
        digitalWrite(STATUS_LED, HIGH);
        esp_task_wdt_reset();
        continue;
      }

      uint32_t crc = crc32(msg.buf, msg.len);
      uint32_t len32 = (uint32_t)msg.len;

      File f = SD.open(current_flight_fname, FILE_APPEND);
      if (!f) f = SD.open(current_flight_fname, FILE_WRITE);
      if (!f) {
        Serial.println("SD write open failed");
        xSemaphoreGive(sdFlushAck);
        digitalWrite(STATUS_LED, HIGH);
        esp_task_wdt_reset();
        continue;
      }
      f.write((uint8_t*)&LOG_MAGIC, 4);
      f.write((uint8_t*)&len32, 4);
      f.write((uint8_t*)&crc, 4);
      f.write(msg.buf, msg.len);
      f.flush();
      f.close();

      xSemaphoreGive(sdFlushAck);
      digitalWrite(STATUS_LED, HIGH);
    }
    esp_task_wdt_reset();
  }
}

// ============================================================================
// EJECTION
// ============================================================================
// ============================================================================
// EJECTION
// ============================================================================
void fireEjection()
{
    Serial.println("EJECTION triggered");

    // FIRE FIRST
    myServo.write(SERVO_EJECT);

    vTaskDelay(pdMS_TO_TICKS(SERVO_EJECT_TIME));

    myServo.write(SERVO_STOP);

    ejected_flag = true;
    state = EJECTED;
    pendingEventFlags |= EVT_EJECTED;

    // Save logs AFTER deployment
    if (!flushSDBuffered(SD_FLUSH_TIMEOUT_MS))
    {
        Serial.println("Warning: SD flush timeout");
    }
}

// ============================================================================
// SENSOR TASK (100Hz) — plain polling, EWMA velocity, THE GOLDEN RULE
// ============================================================================
void sensorTask(void *pvParameters) {
  esp_task_wdt_add(NULL);

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(IMU_PERIOD_MS);

  int baroCounter = 0;
  float alt_filt = 0.0f;      // EWMA-smoothed altitude
  float lastAltFilt = 0.0f;   // previous cycle's smoothed altitude, for differentiation
  float vz_smooth = 0.0f;     // EWMA-smoothed vertical velocity
  float lastRawAlt = 0.0f;
  bool firstBaroSample = true;

  unsigned long launchCandidateTime = 0;
  unsigned long burnoutCandidateTime = 0;
  unsigned long apogeeCandidateTime = 0;

  int16_t raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;

  for (;;) {
    vTaskDelayUntil(&lastWake, period);
    esp_task_wdt_reset();
    unsigned long now = millis();

    // ---- IMU: one plain polled read per tick. No FIFO. ----
    mpu.getMotion6(&raw_ax, &raw_ay, &raw_az, &raw_gx, &raw_gy, &raw_gz);

    float ax_g = ((float)raw_ax - accel_bias_x) / 2048.0f; // ±16g -> 2048 LSB/g
    float ay_g = ((float)raw_ay - accel_bias_y) / 2048.0f;
    float az_g = ((float)raw_az - accel_bias_z) / 2048.0f;
    float total_g = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);

    // ---- Launch / burnout detection — every 100Hz tick, plain threshold + debounce ----
    if (flightActive) {
      if (state == ARMED) {
        if (total_g >= LAUNCH_ACCEL_G) {
          if (launchCandidateTime == 0) launchCandidateTime = now;
          else if (now - launchCandidateTime >= LAUNCH_DEBOUNCE_MS) {
            state = BOOST;
            t_launch_ms = now;
            peak_altitude = alt_filt;
            pendingEventFlags |= EVT_LAUNCH;
            Serial.println("LAUNCH");
          }
        } else {
          launchCandidateTime = 0;
        }
      } else if (state == BOOST) {
        if (total_g <= BURNOUT_ACCEL_G) {
          if (burnoutCandidateTime == 0) burnoutCandidateTime = now;
          else if (now - burnoutCandidateTime >= BURNOUT_DEBOUNCE_MS) {
            state = COAST;
            pendingEventFlags |= EVT_BURNOUT;
            Serial.println("BURNOUT -> COAST");
          }
        } else {
          burnoutCandidateTime = 0;
        }
        if (now - t_launch_ms > BOOST_TIMEOUT_MS) {
          state = COAST;
          pendingEventFlags |= EVT_BURNOUT;
        }
      }
    }

    // ---- BMP280 at 50Hz (every other 100Hz tick) ----
    baroCounter++;
    if (baroCounter >= IMU_HZ / BARO_HZ) {
      baroCounter = 0;

      float rawAlt = bmp.readAltitude(SEALEVEL_HPA);
      bool baroOk = !isnan(rawAlt) && rawAlt > -500.0f && rawAlt < 12000.0f;

      if (baroOk) {
        // Spike pre-filter: reject a single wildly-off sample.
        if (!firstBaroSample && fabsf(rawAlt - lastRawAlt) > BARO_SPIKE_THRESHOLD_M) {
          rawAlt = lastRawAlt;
        }
        lastRawAlt = rawAlt;

        float measAlt = base_alt_calibrated ? (rawAlt - base_altitude) : rawAlt;

        // ------------------------------------------------------------
        // VELOCITY FILTERING — the entire "sensor fusion" in this build.
        //
        // Step 1) Altitude EWMA (low-pass filter):
        //   alt_filt[k] = ALT_ALPHA * measAlt + (1-ALT_ALPHA) * alt_filt[k-1]
        //   A higher ALT_ALPHA tracks the raw signal more closely (less
        //   lag) but passes through more baro noise; lower ALT_ALPHA is
        //   smoother but lags real altitude changes more. 0.4 is a good
        //   middle ground at 50Hz.
        //
        // Step 2) Differentiate the SMOOTHED altitude to get raw velocity:
        //   vz_raw = (alt_filt[k] - alt_filt[k-1]) * BARO_HZ
        //   (delta-altitude over one baro period, in m/s)
        //
        // Step 3) EWMA the velocity too, for a second stage of smoothing:
        //   vz_smooth[k] = VZ_ALPHA * vz_raw + (1-VZ_ALPHA) * vz_smooth[k-1]
        //
        // This two-stage EWMA is simple, cheap, and has no matrix math —
        // exactly what was asked for. Its only real cost is a small,
        // predictable lag (a few filter time-constants), which is why the
        // deployment logic below waits for both a velocity AND an
        // altitude-drop condition rather than trusting velocity alone.
        // ------------------------------------------------------------
        if (firstBaroSample) {
          alt_filt = measAlt;
          lastAltFilt = measAlt;
          firstBaroSample = false;
        } else {
          alt_filt = ALT_ALPHA * measAlt + (1.0f - ALT_ALPHA) * alt_filt;
        }
        float vz_raw = (alt_filt - lastAltFilt) * (float)BARO_HZ;
        vz_smooth = VZ_ALPHA * vz_raw + (1.0f - VZ_ALPHA) * vz_smooth;
        lastAltFilt = alt_filt;

        g_alt_filt = alt_filt;
        g_vz_smooth = vz_smooth;

        if (flightActive && (state == BOOST || state == COAST)) {
          if (alt_filt > peak_altitude) peak_altitude = alt_filt;
        }

        // ---- APOGEE / DEPLOYMENT LOGIC (COAST only) ----
        if (flightActive && state == COAST) {
          bool machLockoutActive = (now - t_launch_ms) < (uint32_t)(MACH_LOCKOUT_S * 1000.0f);
          bool trigger = false;

          if (!machLockoutActive) {
            // No sliding window — just: has altitude visibly fallen off the
            // tracked peak, AND is smoothed velocity clearly negative.
            bool altitudeDropped = (peak_altitude - alt_filt) >= APOGEE_DROP_METERS;
            bool velocityNegative = (vz_smooth <= VZ_NEG_THRESHOLD);
            if (altitudeDropped && velocityNegative) {
              if (apogeeCandidateTime == 0) apogeeCandidateTime = now;
              else if (now - apogeeCandidateTime >= APOGEE_CONFIRM_MS) {
                pendingEventFlags |= EVT_APOGEE;
                Serial.println("APOGEE detected");
                trigger = true;
              }
            } else {
              apogeeCandidateTime = 0;
            }
          }

          // Absolute fallback — fires regardless of mach lockout or sensor
          // health, 8 seconds after launch. For a 100m flight this is well
          // past any plausible real apogee, so it's a pure safety net.
          if (now - t_launch_ms > APOGEE_TIMEOUT_MS) {
            Serial.println("APOGEE fallback (timeout)");
            trigger = true;
          }

          if (trigger && !ejected_flag) {
            fireEjection();
          }
        }
      }
    }

    // ---- Build log record + append (only while actively logging) ----
    if (flightActive) {
      LogRecord rec;
      rec.t_ms = now;
      rec.alt_cm = (int32_t)(alt_filt * 100.0f);
      rec.vz_cms = (int16_t)(vz_smooth * 100.0f);
      rec.ax_mg = (int16_t)(ax_g * 1000.0f);
      rec.ay_mg = (int16_t)(ay_g * 1000.0f);
      rec.az_mg = (int16_t)(az_g * 1000.0f);
      rec.gx_raw = raw_gx;
      rec.gy_raw = raw_gy;
      rec.gz_raw = raw_gz;
      rec.state = (uint8_t)state;
      rec.events = pendingEventFlags;
      pendingEventFlags = 0;

      appendLogRecordSafely(rec);
      seq_counter++;
    }
  }
}

// ============================================================================
// SERVO HELPERS
// ============================================================================


// ============================================================================
// CALIBRATION
// ============================================================================
void calibrateSensors() {
  const int N = 100;
  long sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0;
  for (int i = 0; i < N; ++i) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    sax += ax; say += ay; saz += az;
    sgx += gx; sgy += gy; sgz += gz;
    delay(10);
  }
  float ax_mean = (float)sax / N, ay_mean = (float)say / N, az_mean = (float)saz / N;
  float gx_mean = (float)sgx / N, gy_mean = (float)sgy / N, gz_mean = (float)sgz / N;

  accel_bias_x = ax_mean;
  accel_bias_y = ay_mean;
  accel_bias_z = az_mean - 2048.0f; // subtract 1g raw
  gyro_bias_x = gx_mean;
  gyro_bias_y = gy_mean;
  gyro_bias_z = gz_mean;

  Serial.printf("Accel bias raw: %.2f, %.2f, %.2f\n", accel_bias_x, accel_bias_y, accel_bias_z);
  Serial.printf("Gyro bias raw: %.2f, %.2f, %.2f\n", gyro_bias_x, gyro_bias_y, gyro_bias_z);

  if (fabs(az_mean - 2048.0f) > 200.0f) {
    Serial.println("WARNING: accel Z mean deviates >200 LSB from 1g. Check orientation.");
  }
}

void calibrateBaroBase() {
  float s = 0.0f;
  const int N = 50;
  for (int i = 0; i < N; ++i) {
    s += bmp.readAltitude(SEALEVEL_HPA);
    delay(20);
  }
  base_altitude = s / (float)N;
  base_alt_calibrated = true;
  Serial.printf("Base altitude set to %.2f m\n", base_altitude);
}

// Persist an incrementing flight-file counter on the SD card itself (no
// LittleFS dependency). Called fresh on every "launch" command, so multiple
// bench-test flights in one power cycle each get their own file.
bool ensureFlightFilenameOnce() {
  uint8_t counter = 0;
  if (SD.exists(COUNTER_FN)) {
    File f = SD.open(COUNTER_FN, FILE_READ);
    if (f) {
      int c = f.read();
      if (c >= 0) counter = (uint8_t)c;
      f.close();
    }
  }
  snprintf(current_flight_fname, sizeof(current_flight_fname), "/flight%03u.bin", (unsigned int)counter);
  counter = (counter + 1) & 0xFF;
  File fw = SD.open(COUNTER_FN, FILE_WRITE);
  if (!fw) return false;
  fw.write(counter);
  fw.close();
  return true;
}

// ============================================================================
// COMMAND PROCESSING — shared by Serial and Telnet
// ============================================================================
void processCommand(String cmd, Stream &out) {
  cmd.trim();
  cmd.toLowerCase();

  if (cmd == "launch") {
    if (flightActive) {
      out.println("❌ Rejected: System is already armed and recording data.");
      return;
    }
    if (!ensureFlightFilenameOnce()) {
      out.println("⚠️ Warning: Could not create binary log entry on SD card.");
    }
    state = ARMED;
    ejected_flag = false;
    t_launch_ms = 0;
    peak_altitude = 0.0f;
    pendingEventFlags = 0;
    t_arm_ms = millis();
    flightActive = true;
    
    out.print("🚀 SYSTEM ARMED — Recording flight telemetry to: ");
    out.println(current_flight_fname);
  } 
  else if (cmd == "stop") {
    flightActive = false;
    bool flushed = flushSDBuffered(SD_FLUSH_TIMEOUT_MS);
    out.println(flushed ? "🛑 DISARMED — Memory arrays safely flushed to SD Card." : "⚠️ DISARMED — Storage flush TIMEOUT occurred!");
  } 
  else if (cmd == "servo") {
    myServo.write(SERVO_EJECT);

    vTaskDelay(pdMS_TO_TICKS(SERVO_EJECT_TIME));

    myServo.write(SERVO_STOP);  
  } 
  else if (cmd == "zero") {
    myServo.write(SERVO_RETRACT);

    vTaskDelay(pdMS_TO_TICKS(SERVO_RETRACT_TIME));

    myServo.write(SERVO_STOP);
  }
  else if (cmd == "cal") {
    out.println("⚖ Beginning sensor bias nullification...");
    calibrateSensors();
    calibrateBaroBase();
    out.println("✅ Calibration successful. Reference metrics locked.");
  } 
  else if (cmd == "status") {
    out.printf("📋 STATUS -> State:%d | Active:%d | Alt:%.2fm | Vz:%.2fm/s | Peak:%.2fm | Blocks:%u\n",
               (int)state, (int)flightActive, g_alt_filt, g_vz_smooth, peak_altitude, seq_counter);
  } 
  else if (cmd.length() > 0) {
    out.println("❌ Invalid command. Options: launch, stop, servo, zero, cal, status");
  }
}

// ============================================================================
// TELNET SERVER — accept one client, relay commands, broadcast telemetry
// ============================================================================
// ============================================================================
// TELNET SERVER — Station Mode connection management & telemetry
// ============================================================================
void handleTelnet() {
  // 1. Clean up stale or disconnected client instances safely
  if (telnetClient) { 
    if (!telnetClient.connected()) {
      telnetClient.stop();
      Serial.println("\n[Network] ❌ Telnet terminal connection closed.");
      digitalWrite(STATUS_LED, LOW);
    }
  }

  // 2. Accept a new incoming connection if the slot is currently free
  if (telnetServer.hasClient()) {
    // Check if we don't have a valid active client right now
    if (!telnetClient || !telnetClient.connected()) {
      if (telnetClient) telnetClient.stop();
      
      telnetClient = telnetServer.available();
      
      // Welcome header pushed straight down to the user's terminal window
      telnetClient.printf("▶ Avionics V3 Connected via network: %s\n", WIFI_SSID);
      telnetClient.println("System commands available: launch, stop, servo, zero, cal, status");
      
      // Solid LED feedback confirming network interaction is live
      digitalWrite(STATUS_LED, HIGH); 
      Serial.println("\n[Network] ▶ Success: Device handshake completed over Telnet!");
    } else {
      // Decline secondary connection attempts safely
      WiFiClient reject = telnetServer.available();
      reject.println("Error: System busy. Another terminal client is already in control.");
      reject.stop();
    }
  }

  // 3. Process commands incoming from the terminal link
  if (telnetClient && telnetClient.connected() && telnetClient.available()) {
    String cmd = telnetClient.readStringUntil('\n');
    processCommand(cmd, telnetClient);
  }

  // 4. Live 1Hz telemetry updates during an active flight recording session
  static unsigned long lastTelemetry = 0;
  if (telnetClient && telnetClient.connected() && flightActive) {
    if (millis() - lastTelemetry >= 1000) {
      lastTelemetry = millis();
      unsigned long elapsed_ms = millis() - t_arm_ms;
      telnetClient.printf("T:+%.1fs | Alt:%.2fm | Vz:%.2fm/s | State:%d\n",
                           (float)elapsed_ms / 1000.0f, g_alt_filt, g_vz_smooth, (int)state);
    }
  }
  
  // 5. Blinking activity marker showing the system is waiting for a terminal to log in
  if ((!telnetClient || !telnetClient.connected()) && !flightActive) {
    digitalWrite(STATUS_LED, (millis() / 200) % 2); 
  }
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(10);
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(I2C_TIMEOUT_MS); // guard against an indefinite hang on a missed ACK

  init_crc32_table();
  initWatchdog();

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS_PIN);
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("SD init FAILED - HALT");
    while (1) { digitalWrite(STATUS_LED, HIGH); delay(200); digitalWrite(STATUS_LED, LOW); delay(200); }
  }
  Serial.println("SD mounted");

  if (!bmp.begin(0x76)) {
    Serial.println("BMP280 not found!");
  } else {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_1);
    Serial.println("BMP280 OK");
  }

  if (!configureMPU()) {
    Serial.println("MPU6050 not responding");
  } else {
    Serial.println("MPU6050 OK (plain polling, no FIFO)");
  }

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  myServo.setPeriodHertz(50);
  myServo.attach(SERVO_PIN, 500, 2500);

  myServo.write(SERVO_STOP);
  delay(200);

  sdQueue = xQueueCreate(SD_QUEUE_DEPTH, sizeof(BufferMsg));
  sdFlushAck = xSemaphoreCreateBinary();
  curBuf = bufA; curPos = 0;

  xTaskCreatePinnedToCore(sdWriterTask, "sdWriter", WRITER_STACK, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(sensorTask, "sensor", SENSOR_STACK, NULL, 3, NULL, 1);

  // System boots dormant: not armed, not logging. Issue "launch" via Serial
  // or Telnet to begin a flight session.
  state = ARMED;
  flightActive = false;

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  
  Serial.printf("\nConnecting to Wi-Fi network: %s ", WIFI_SSID);
  
  // Wait up to 15 seconds (30 * 500ms) for a connection
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30) {
    delay(500);
    Serial.print(".");
    // Blink the LED to show it is actively trying to connect
    digitalWrite(STATUS_LED, !digitalRead(STATUS_LED)); 
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ Wi-Fi CONNECTED successfully!");
    Serial.print("Target IP Address: ");
    Serial.println(WiFi.localIP());
    
    telnetServer.begin();
    telnetServer.setNoDelay(true);
    Serial.println("Telnet Server started on Port 23.");
    
    // Solid light indicates connected and ready for Telnet client
    digitalWrite(STATUS_LED, HIGH); 
  } else {
    Serial.println("\n❌ Wi-Fi Connection FAILED! Checking credentials/range...");
    // Fast stutter-blink to indicate a critical connection error
    for(int i=0; i<10; i++) {
      digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
      delay(100);
    }
    digitalWrite(STATUS_LED, LOW);
  }
  // ------------------------------------------------
  }
// ============================================================================
// MAIN LOOP — serial console + Telnet
// ============================================================================
void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    processCommand(cmd, Serial);
  }

  handleTelnet();

  delay(20); // loop() is not timing-critical; sensorTask carries all real-time work
}
