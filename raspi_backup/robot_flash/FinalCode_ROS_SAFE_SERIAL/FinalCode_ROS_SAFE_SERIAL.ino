// FINAL ROS CLEAN + CMD_VEL MOTOR RECEIVER\n// Preserves EKF/ZUPT/IMU/encoder/ROS output.\n\n// ===== FINAL ROS CLEAN VERSION =====
// Preserves EKF + ZUPT + Encoder logic from ROS integration firmware.
// ROS packet output only: ROS,timestamp,left_ticks,right_ticks,...

// ===== BEGIN Distance.ino =====
//it includes everything and all tested it cover normal run, zupt 2m run, 1m square territorial run

// Safety limit for indoor operation
#define MAX_PWM 255

#include <Arduino.h>
#include <EEPROM.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

WebServer server(80);

#define IN1 16
#define IN2 17
#define IN3 18
#define IN4 19
#define ENA 27
#define ENB 14

#define LEFT_ENCODER_A 32
#define LEFT_ENCODER_B 33
#define RIGHT_ENCODER_A 25
#define RIGHT_ENCODER_B 26

#define MPU6050_ADDR 0x68
#define MPU6050_PWR_MGMT_1 0x6B
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_ACCEL_CONFIG 0x1C

const char* WIFI_SSID = "Atiq";
const char* WIFI_PASSWORD = "asdfghjkl";
const char* AP_NAME = "AdvancedCar_Distance";

const float ENCODER_CPR = 374.0f;
const float WHEEL_DIAMETER_M = 0.065f;
const float WHEEL_CIRCUMFERENCE_M = PI * WHEEL_DIAMETER_M;
const float DISTANCE_PER_TICK_M = WHEEL_CIRCUMFERENCE_M / ENCODER_CPR;
const int DRIVE_PWM = 180;
const int MANUAL_TURN_PWM = 150;
const int DEFAULT_REVERSE_SLIP_PWM = 110;
const int DEFAULT_REVERSE_SLIP_MS = 260;
const int DEFAULT_LEFT_PWM_TRIM = 0;
const int DEFAULT_RIGHT_PWM_TRIM = 20;
const int PWM_FREQ = 1000;
const int PWM_RESOLUTION = 8;

// -- Passive-motion / wheel-slip detection tuning --
// All four of these are starting points, not measured values: they need
// verification/adjustment against this specific car and MPU6050 unit.
const float PASSIVE_PUSH_ACCEL_THRESHOLD = 0.5f;    // m/s^2, sustained -> "someone pushed it"
const unsigned long PASSIVE_PUSH_SUSTAIN_MS = 50;   // how long the push must hold to count
const float COAST_JITTER_THRESHOLD = 0.15f;         // m/s^2 EMA jitter; above this = still shaking/coasting
const unsigned long COAST_STILL_CONFIRM_MS = 200;   // jitter must stay below threshold this long to call it stopped
const unsigned long SLIP_CHECK_INTERVAL_MS = 1000;  // how often to compare commanded drive vs. actual encoder ticks
const long SLIP_TICK_THRESHOLD = 8;                 // fewer ticks than this per interval while driving = stuck/slipping
const float ACCEL_TRUST_MARGIN = 2.0f;              // m/s^2; total accel must be within GRAVITY +/- this to trust its tilt implication
const float ACCEL_SANITY_MAX_MPS2 = 20.0f;          // discard a single sample outright above this -- physically impossible for this car, must be a glitch

const float ACCEL_SCALE = 4096.0f;  // +/-8g full-scale range, see mpuInitialize()'s ACCEL_CONFIG write
const float GYRO_SCALE = 131.0f;
const float GRAVITY = 9.80665f;
const uint32_t EEPROM_MAGIC = 0x4B414C31;
const int EEPROM_SIZE = 128;

struct KalmanAxisState {
  float x[2];
  float P[2][2];
};

struct KalmanSettings {
  uint32_t magic;
  float qAngle;
  float qBias;
  float rMeasure;
  float rollOffsetDeg;
  float pitchOffsetDeg;
  float stillAccelThreshold;
  float stillVelocityThreshold;
  float velocityDecay;
  float gyroStillThreshold;
  int leftMotorTrim;
  int rightMotorTrim;
  int reverseSlipPwm;
  int reverseSlipMs;
};

// Car frame: +X forward, -X reverse, +Y left, -Y right, +Z up.
struct MotionState {
  float rollDeg;
  float pitchDeg;
  float yawDeg;
  float velocityMps;
  float distanceM;
  float accelMagnitudeMps2;
  bool velocityLocked;    // true while holding at exactly 0 after a braking zero-crossing
  float smoothedAccelMps2;  // low-pass filter state, see integrateMotion()
};

#define DISTANCE_SHARED_TYPES 1

volatile long leftEncoderTicks = 0;
volatile long rightEncoderTicks = 0;

bool autoRunActive = false;
bool slipCorrectionActive = false;
bool manualDriveActive = false;

enum ZuptRunStage {
  ZUPT_RUN_IDLE = 0,
  ZUPT_RUN_FIRST_LEG,
  ZUPT_RUN_FIRST_SLIP,
  ZUPT_RUN_CALIBRATION,
  ZUPT_RUN_SECOND_LEG,
  ZUPT_RUN_SECOND_SLIP,
  ZUPT_RUN_COMPLETE
};
volatile ZuptRunStage zuptRunStage = ZUPT_RUN_IDLE;
volatile bool zuptRunActive = false;
volatile bool zuptCalibrationRequested = false;
volatile bool zuptCalibrationCompleted = false;
volatile unsigned long zuptCalibrationStartMillis = 0;
static const int ZUPT_RECALIBRATION_SECONDS = 15;

enum ZuptTerritoryStage {
  TERRITORY_IDLE = 0,
  TERRITORY_SIDE_RUN,
  TERRITORY_SIDE_SLIP,
  TERRITORY_SIDE_SETTLE,
  TERRITORY_TURN_LEFT,
  TERRITORY_TURN_SETTLE,
  TERRITORY_CALIBRATION,
  TERRITORY_COMPLETE
};
volatile ZuptTerritoryStage zuptTerritoryStage = TERRITORY_IDLE;
volatile bool zuptTerritoryActive = false;
volatile uint8_t zuptTerritorySide = 0;
volatile float zuptTerritoryTurnStartYaw = 0.0f;
volatile unsigned long zuptTerritoryTurnStartMillis = 0;
volatile unsigned long zuptTerritorySettleStartMillis = 0;

// The robot was overshooting the commanded 90° turn by about 30°.
// Keep the turn yaw-based, but stop the drive command early enough for
// the measured inertia to carry the chassis to approximately 90°.
// The previous 50/35/22 PWM was below the useful turning range for this
// chassis, so the turn timed out around 25 degrees. Use a stronger command
// with a longer timeout, while still stopping from the IMU yaw measurement.
static const float ZUPT_TERRITORY_TURN_TARGET_DEG = 70.0f;
static const unsigned long ZUPT_TERRITORY_TURN_TIMEOUT_MS = 4500UL;
static const unsigned long ZUPT_TERRITORY_SETTLE_MS = 1000UL;
static const int ZUPT_TERRITORY_TURN_PWM_FAST = 78;
static const int ZUPT_TERRITORY_TURN_PWM_SLOW = 58;
static const int ZUPT_TERRITORY_TURN_PWM_FINE = 42;

// Forward declaration: stopZuptRun() is defined before stopAutoRun().
void stopAutoRun();
unsigned long motionStartMillis = 0;
unsigned long slipCorrectionStartMillis = 0;
float targetDistanceM = 1.0f;
int leftMotorTrim = DEFAULT_LEFT_PWM_TRIM;
int rightMotorTrim = DEFAULT_RIGHT_PWM_TRIM;
int reverseSlipPwm = DEFAULT_REVERSE_SLIP_PWM;
int reverseSlipMs = DEFAULT_REVERSE_SLIP_MS;

float accelXBiasG = 0.0f;
float accelYBiasG = 0.0f;
float accelZBiasG = 0.0f;
float gyroXBiasDps = 0.0f;
float gyroYBiasDps = 0.0f;
float gyroZBiasDps = 0.0f;

KalmanSettings kalmanSettings;
KalmanAxisState rollKalmanState;
KalmanAxisState pitchKalmanState;
MotionState rawMotion;
MotionState kalmanMotion;

// Guards rawMotion/kalmanMotion, since the IMU task (Core 0) writes them
// while the web server (Core 1, inside loop()) reads them for /api/status.
portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t imuTaskHandle = NULL;

unsigned long lastImuMicros = 0;
unsigned long lastStatusMillis = 0;
bool calibrationInProgress = false;
unsigned long calibrationEndMillis = 0;
int calibrationDurationSec = 0;

// Calibration is *requested* from Core 1 (HTTP handler) but *executed* on
// Core 0 inside imuTask, so it never shares the I2C bus with a concurrently
// running updateImuEstimates() call on the other core.
volatile bool calibrationRequested = false;
volatile int calibrationRequestedSeconds = 60;

// Passive-motion (external push), coast-down, and wheel-slip detection state.
// Owned entirely by imuTask (Core 0) -- see updateImuEstimates().
float accelJitterMetric = 0.0f;
float lastAccelMagForJitter = GRAVITY;
bool pushActive = false;
unsigned long pushStartMs = 0;
unsigned long stillCandidateStartMs = 0;
bool slipWarning = false;
long slipCheckLeftTicksSnapshot = 0;
long slipCheckRightTicksSnapshot = 0;
unsigned long lastSlipCheckMs = 0;


// ============================================================================
// EXPERIMENT DATA LOGGER
// Logger-only code. It does not modify the encoder/IMU/EKF/odometry/motor
// algorithms. Samples are snapshots of values already produced by firmware.
// ============================================================================

#include <LittleFS.h>

static const uint32_t LOGGER_RATE_HZ = 100;
static const uint32_t LOGGER_PERIOD_US = 10000UL;
static const size_t LOGGER_BUFFER_SAMPLES = 512;

// Fixed-size ring buffer: no malloc/String/vector in the 100 Hz sampling path.
struct LoggerSample {
  uint32_t sampleIndex;
  uint64_t timestampUs;
  int32_t leftTicks;
  int32_t rightTicks;

  float ax;
  float ay;
  float az;
  float gx;
  float gy;
  float gz;

  float roll;
  float pitch;
  float yaw;

  float ekfDistance;
  float ekfVelocity;
  float ekfAccelBias;

  float rawDistance;
  float rawVelocity;
  float rawAccel;

  uint8_t isStill;
  char event[16];
};

// Single-producer/single-consumer ring buffer.
// Producer: Core 0 IMU task. Consumer: Core 1 loop().
// No mutex is used here, so the IMU task never waits for filesystem/WebServer work.
static LoggerSample loggerBuffer[LOGGER_BUFFER_SAMPLES];
static volatile uint16_t loggerHead = 0;
static volatile uint16_t loggerTail = 0;

static volatile bool loggerLogging = false;
static volatile bool loggerStopRequested = false;

static volatile uint32_t loggerDroppedSamples = 0;
static volatile uint32_t loggerRecordedSamples = 0;
static uint32_t loggerNextSampleIndex = 0;
static uint64_t loggerStartUs = 0;
static uint64_t loggerStopUs = 0;
static uint32_t loggerLastSampleUs = 0;
static char loggerRunId[16] = "";

// Event flag is single-writer (WebServer/Core 1) and single-reader (IMU/Core 0).
static volatile uint32_t loggerMarkSequence = 0;
static volatile uint32_t loggerMarkConsumed = 0;
static char loggerEventNext[16] = "";

static File loggerFile;
static bool loggerStorageReady = false;
static uint32_t loggerStorageRemainingCached = 0;
static uint32_t loggerStorageTotalCached = 0;
static uint32_t loggerStorageUsedCached = 0;
static uint32_t loggerStorageCacheMs = 0;
static uint32_t loggerNextDueUs = 0;
static bool loggerSchedulerPrimed = false;

struct LoggerLiveSnapshot {
  uint64_t timestampUs;
  int32_t leftTicks;
  int32_t rightTicks;
  float ax, ay, az;
  float gx, gy, gz;
  float roll, pitch, yaw;
  float ekfDistance;
  float ekfVelocity;
  float ekfAccelBias;
  float rawDistance;
  float rawVelocity;
  float rawAccel;
  bool isStill;
};

static LoggerLiveSnapshot loggerLive = {};
// Seqlock for the live dashboard snapshot. Writer is Core 0, reader is Core 1.
static volatile uint32_t loggerLiveSequence = 0;

// ROS 2 USB serial output. Reads the existing synchronized logger snapshot.
// No existing sensor, EKF, ZUPT, territory, motor, or logger calculations change.
static unsigned long lastRosSerialMillis = 0;
static const unsigned long ROS_SERIAL_PERIOD_MS = 50;  // 20 Hz

static bool loggerRunIdValid(const String &id) {
  if (id.length() != 7 || !id.startsWith("RUN_")) return false;
  for (int i = 4; i < 7; ++i) {
    if (id[i] < '0' || id[i] > '9') return false;
  }
  return true;
}

static int loggerNextRunNumber() {
  int highest = 0;
  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) return 1;

  File f = root.openNextFile();
  while (f) {
    String name = f.name();
    if (name.startsWith("/RUN_") && name.endsWith(".csv") && name.length() == 12) {
      int n = name.substring(5, 8).toInt();
      if (n > highest) highest = n;
    }
    f.close();
    f = root.openNextFile();
  }
  root.close();

  return highest + 1;
}

static bool loggerMakeRunId(char *outId, size_t outSize) {
  int n = loggerNextRunNumber();
  if (n > 999) return false;
  snprintf(outId, outSize, "RUN_%03d", n);
  return true;
}

static String loggerCsvPath(const char *runId) {
  return String("/") + String(runId) + ".csv";
}

static String loggerMetaPath(const char *runId) {
  return String("/") + String(runId) + ".meta";
}

static void loggerResetRing() {
  loggerHead = 0;
  loggerTail = 0;
  __sync_synchronize();
}

static bool loggerPushSample(const LoggerSample &sample) {
  const uint16_t head = loggerHead;
  const uint16_t next = (uint16_t)((head + 1U) & (LOGGER_BUFFER_SAMPLES - 1U));

  // One slot is deliberately left empty to distinguish full from empty.
  if (next == loggerTail) {
    loggerDroppedSamples++;
    return false;
  }

  loggerBuffer[head] = sample;
  __sync_synchronize();
  loggerHead = next;
  return true;
}

static size_t loggerPopBatch(LoggerSample *dst, size_t maxItems) {
  size_t n = 0;
  uint16_t tail = loggerTail;
  const uint16_t head = loggerHead;

  while (n < maxItems && tail != head) {
    dst[n++] = loggerBuffer[tail];
    tail = (uint16_t)((tail + 1U) & (LOGGER_BUFFER_SAMPLES - 1U));
  }

  if (n > 0) {
    __sync_synchronize();
    loggerTail = tail;
  }
  return n;
}

static size_t loggerQueuedSamples() {
  const uint16_t head = loggerHead;
  const uint16_t tail = loggerTail;
  return (size_t)((head - tail) & (LOGGER_BUFFER_SAMPLES - 1U));
}

static void loggerWriteHeader() {
  if (!loggerFile) return;

  loggerFile.println(
    "run_id,sample_index,timestamp_us,left_ticks,right_ticks,"
    "ax,ay,az,gx,gy,gz,roll,pitch,yaw,"
    "raw_distance,raw_velocity,raw_accel,"
    "ekf_distance,ekf_velocity,ekf_accel_bias,is_still,event"
  );
  loggerFile.flush();
}

static void loggerWriteSample(const LoggerSample &s) {
  if (!loggerFile) return;

  char line[512];

  // Fixed-size formatting. No Arduino String allocation in the flush task.
  int n = snprintf(
    line, sizeof(line),
    "%s,%lu,%llu,%ld,%ld,"
    "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
    "%.6f,%.6f,%.6f,"
    "%.6f,%.6f,%.6f,"
    "%.6f,%.6f,%.6f,"
    "%u,%s\n",
    loggerRunId,
    (unsigned long)s.sampleIndex,
    (unsigned long long)s.timestampUs,
    (long)s.leftTicks,
    (long)s.rightTicks,
    s.ax, s.ay, s.az,
    s.gx, s.gy, s.gz,
    s.roll, s.pitch, s.yaw,
    s.rawDistance, s.rawVelocity, s.rawAccel,
    s.ekfDistance, s.ekfVelocity, s.ekfAccelBias,
    (unsigned)s.isStill,
    s.event
  );

  if (n > 0 && n < (int)sizeof(line)) {
    loggerFile.write((const uint8_t *)line, (size_t)n);
  }
}

static void loggerRefreshStorageCache() {
  if (!loggerStorageReady) {
    loggerStorageTotalCached = 0;
    loggerStorageUsedCached = 0;
    loggerStorageRemainingCached = 0;
    return;
  }

  loggerStorageTotalCached = LittleFS.totalBytes();
  loggerStorageUsedCached = LittleFS.usedBytes();

  loggerStorageRemainingCached =
      (loggerStorageTotalCached >= loggerStorageUsedCached)
        ? (loggerStorageTotalCached - loggerStorageUsedCached)
        : 0;

  loggerStorageCacheMs = millis();
}

static void loggerWriteMetadata(bool finalRecord) {
  if (!loggerStorageReady || loggerRunId[0] == '\0') return;

  String path = loggerMetaPath(loggerRunId);
  File meta = LittleFS.open(path, "w");
  if (!meta) return;

  uint64_t endUs = finalRecord ? loggerStopUs : (uint64_t)millis() * 1000ULL;
  double elapsed = (endUs >= loggerStartUs)
                     ? (double)(endUs - loggerStartUs) / 1000000.0
                     : 0.0;
  double hz = (elapsed > 0.0) ? ((double)loggerRecordedSamples / elapsed) : 0.0;

  meta.printf("run_id=%s\n", loggerRunId);
  // The firmware has no RTC/NTP timestamp variable; this is ESP32 uptime.
  meta.printf("start_timestamp=%llu\n", (unsigned long long)loggerStartUs);
  meta.printf("stop_timestamp=%llu\n", (unsigned long long)(finalRecord ? loggerStopUs : 0ULL));
  meta.printf("sample_rate=%.6f\n", hz);
  meta.printf("target_sample_rate=%lu\n", (unsigned long)LOGGER_RATE_HZ);
  meta.printf("wheel_radius=%.6f\n", WHEEL_DIAMETER_M * 0.5f);
  meta.printf("encoder_resolution=%.3f\n", ENCODER_CPR);
  meta.printf("total_samples=%lu\n", (unsigned long)loggerRecordedSamples);
  meta.printf("dropped_samples=%lu\n", (unsigned long)loggerDroppedSamples);
  meta.printf("buffer_bytes=%lu\n", (unsigned long)(LOGGER_BUFFER_SAMPLES * sizeof(LoggerSample)));
  meta.close();
}

// IMPORTANT: storage is serviced only from loop() on Core 1.
// The IMU task on Core 0 ONLY copies samples into the fixed ring buffer.
// This avoids cross-core LittleFS/File access, which can cause LoadProhibited
// crashes when the filesystem object is touched by two tasks at once.
static void loggerService(bool drainAll = false) {
  if (!loggerStorageReady || !loggerFile) return;

  LoggerSample batch[16];
  size_t n;

  do {
    n = loggerPopBatch(batch, 16);
    for (size_t i = 0; i < n; ++i) {
      loggerWriteSample(batch[i]);
    }

    if (n > 0) {
      // Flush periodically from the normal loop context, never from the
      // 100 Hz sampling path.
      loggerFile.flush();
    }
  } while (drainAll && n > 0);

  loggerRefreshStorageCache();

  if (loggerStopRequested && drainAll) {
    loggerStopRequested = false;
    loggerLogging = false;
    loggerStopUs = (uint64_t)micros();

    loggerFile.flush();
    loggerFile.close();
    loggerWriteMetadata(true);
  }
}

void experimentLoggerInit() {
  // Never format the flash automatically at boot. A filesystem mount failure
  // must NOT turn into a flash-format operation during robot startup.
  // Logging remains disabled until the filesystem is valid.
  loggerStorageReady = LittleFS.begin(false);

  if (!loggerStorageReady) {
    Serial.println("Experiment logger: LittleFS unavailable; LOGGER DISABLED.");
    Serial.println("Robot firmware continues without touching the filesystem.");
    Serial.println("Fix the ESP32 filesystem/partition separately, then reboot.");
  } else {
    loggerRefreshStorageCache();

    Serial.printf(
      "Experiment logger: LittleFS ready, total=%lu used=%lu free=%lu bytes\n",
      (unsigned long)loggerStorageTotalCached,
      (unsigned long)loggerStorageUsedCached,
      (unsigned long)loggerStorageRemainingCached
    );
  }

  // Do NOT create a second filesystem/flush task here. File I/O stays on the
  // same Core-1 loop that owns WebServer.
  // No logger FreeRTOS task is created. Filesystem access stays in loop().
}

bool experimentLoggerStart() {
  if (!loggerStorageReady) return false;
  if (loggerLogging) return false;

  if (!loggerMakeRunId(loggerRunId, sizeof(loggerRunId))) return false;

  String csvPath = loggerCsvPath(loggerRunId);
  loggerFile = LittleFS.open(csvPath, "w");
  if (!loggerFile) {
    loggerRunId[0] = '\0';
    return false;
  }

  loggerResetRing();

  loggerRecordedSamples = 0;
  loggerDroppedSamples = 0;
  loggerNextSampleIndex = 0;
  loggerStartUs = micros();
  loggerStopUs = 0;
  loggerLastSampleUs = 0;
  // Fixed 100 Hz schedule: first sample occurs 10 ms after START,
  // then every 10 ms thereafter. The IMU task runs much faster than 100 Hz,
  // so this deadline scheduler does not require a delay in the sampling path.
  loggerSchedulerPrimed = true;
  loggerNextDueUs = (uint32_t)loggerStartUs + LOGGER_PERIOD_US;
  loggerMarkSequence = 0;
  loggerMarkConsumed = 0;
  loggerEventNext[0] = '\0';

  loggerWriteHeader();
  loggerWriteMetadata(false);

  loggerStopRequested = false;
  loggerLogging = true;
  return true;
}

void experimentLoggerStop() {
  if (!loggerLogging) return;

  // Stop sampling immediately. The CSV file is NOT touched here because
  // this function is called from the WebServer task and must never perform
  // LittleFS I/O while the robot is moving.
  loggerStopRequested = true;
  loggerLogging = false;

  // Capture the user-requested stop time for the dashboard. The final metadata
  // timestamp is replaced by the actual close time when the buffer is drained.
  loggerStopUs = (uint64_t)micros();
}

void experimentLoggerMark(const char *eventText) {
  if (!loggerLogging) return;

  strncpy(loggerEventNext, eventText, sizeof(loggerEventNext) - 1);
  loggerEventNext[sizeof(loggerEventNext) - 1] = '\0';
  __sync_synchronize();
  loggerMarkSequence++;
}

static void loggerCopyLiveSnapshot(const LoggerLiveSnapshot &s) {
  loggerLiveSequence++;
  __sync_synchronize();
  loggerLive = s;
  __sync_synchronize();
  loggerLiveSequence++;
}

// Called from the existing IMU sampling function after the existing state
// updates are complete. This is the synchronized sampling point.
void experimentLoggerSample(
    uint64_t timestampUs,
    int32_t leftTicks,
    int32_t rightTicks,
    float ax,
    float ay,
    float az,
    float gx,
    float gy,
    float gz,
    float roll,
    float pitch,
    float yaw,
    float ekfDistance,
    float ekfVelocity,
    float ekfAccelBias,
    float rawDistance,
    float rawVelocity,
    float rawAccel,
    bool isStill
) {
  LoggerLiveSnapshot live = {};
  live.timestampUs = timestampUs;
  live.leftTicks = leftTicks;
  live.rightTicks = rightTicks;
  live.ax = ax;
  live.ay = ay;
  live.az = az;
  live.gx = gx;
  live.gy = gy;
  live.gz = gz;
  live.roll = roll;
  live.pitch = pitch;
  live.yaw = yaw;
  live.ekfDistance = ekfDistance;
  live.ekfVelocity = ekfVelocity;
  live.ekfAccelBias = ekfAccelBias;
  live.rawDistance = rawDistance;
  live.rawVelocity = rawVelocity;
  live.rawAccel = rawAccel;
  live.isStill = isStill;
  loggerCopyLiveSnapshot(live);

  if (!loggerLogging) return;

  // Territory Run: CSV is recorded ONLY while driving the active 1 m side.
  // During reverse jerk, 1 s settle, 90° rotation, second settle, and
  // 15 s calibration, samples are intentionally not queued.
  if (zuptTerritoryActive && !territoryLoggerSamplingAllowed()) {
    return;
  }

  uint32_t nowUs = (uint32_t)timestampUs;

  // Fixed 10 ms / 100 Hz scheduler. The scheduler is driven by the existing
  // IMU task, which runs every ~1 ms. No delay or filesystem operation is
  // performed here.
  if (!loggerSchedulerPrimed) {
    loggerSchedulerPrimed = true;
    loggerNextDueUs = nowUs + LOGGER_PERIOD_US;
  }

  if ((int32_t)(nowUs - loggerNextDueUs) < 0) return;

  // The IMU task is normally much faster than 100 Hz. If it is temporarily
  // delayed, count the missing scheduled instants and resume from the next
  // exact 10 ms deadline. Never duplicate a sample.
  uint32_t lateUs = nowUs - loggerNextDueUs;
  uint32_t missed = lateUs / LOGGER_PERIOD_US;
  if (missed > 0) {
    loggerDroppedSamples += missed;
  }

  loggerNextDueUs += (missed + 1UL) * LOGGER_PERIOD_US;

  LoggerSample sample = {};
  sample.sampleIndex = loggerNextSampleIndex++;
  sample.timestampUs = timestampUs;
  sample.leftTicks = leftTicks;
  sample.rightTicks = rightTicks;
  sample.ax = ax;
  sample.ay = ay;
  sample.az = az;
  sample.gx = gx;
  sample.gy = gy;
  sample.gz = gz;
  sample.roll = roll;
  sample.pitch = pitch;
  sample.yaw = yaw;
  sample.ekfDistance = ekfDistance;
  sample.ekfVelocity = ekfVelocity;
  sample.ekfAccelBias = ekfAccelBias;
  sample.rawDistance = rawDistance;
  sample.rawVelocity = rawVelocity;
  sample.rawAccel = rawAccel;
  sample.isStill = isStill ? 1 : 0;
  sample.event[0] = '\0';

  uint32_t markSeq = loggerMarkSequence;
  if (markSeq != loggerMarkConsumed) {
    __sync_synchronize();
    strncpy(sample.event, loggerEventNext, sizeof(sample.event) - 1);
    sample.event[sizeof(sample.event) - 1] = '\0';
    loggerMarkConsumed = markSeq;
  }

  if (loggerPushSample(sample)) {
    loggerRecordedSamples++;
    loggerLastSampleUs = nowUs;
  }
}

String buildLoggerStatusJson() {
  uint64_t nowUs = loggerLogging ? micros() : loggerStopUs;
  double elapsed = 0.0;
  if (loggerStartUs > 0 && nowUs >= loggerStartUs) {
    elapsed = (double)(nowUs - loggerStartUs) / 1000000.0;
  }

  double actualHz = elapsed > 0.0
                      ? (double)loggerRecordedSamples / elapsed
                      : 0.0;

  size_t usedSamples = loggerQueuedSamples();

  uint32_t totalExpected = loggerRecordedSamples + loggerDroppedSamples;
  double droppedPct = totalExpected
                        ? (100.0 * (double)loggerDroppedSamples / (double)totalExpected)
                        : 0.0;

  uint32_t totalBytes = (uint32_t)(LOGGER_BUFFER_SAMPLES * sizeof(LoggerSample));
  uint32_t usedBytes = (uint32_t)(usedSamples * sizeof(LoggerSample));

  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t storageRemaining =
      loggerStorageReady ? loggerStorageRemainingCached : 0;

  String json = "{";
  json += "\"logging\":" + String(loggerLogging ? "true" : "false") + ",";
  json += "\"run_id\":\"" + String(loggerRunId) + "\",";
  json += "\"samples\":" + String(loggerRecordedSamples) + ",";
  json += "\"elapsed\":" + String(elapsed, 2) + ",";
  json += "\"actual_hz\":" + String(actualHz, 2) + ",";
  json += "\"target_hz\":" + String(LOGGER_RATE_HZ) + ",";
  json += "\"dropped\":" + String(loggerDroppedSamples) + ",";
  json += "\"dropped_pct\":" + String(droppedPct, 2) + ",";
  json += "\"buffer_used\":" + String(usedBytes) + ",";
  json += "\"buffer_total\":" + String(totalBytes) + ",";
  json += "\"free_heap\":" + String(freeHeap) + ",";
  json += "\"storage_remaining\":" + String(storageRemaining) + ",";
  json += "\"storage_ready\":" + String(loggerStorageReady ? "true" : "false");
  json += "}";
  return json;
}

String buildLoggerLiveJson() {
  LoggerLiveSnapshot s = {};
  for (int attempt = 0; attempt < 5; ++attempt) {
    uint32_t v1 = loggerLiveSequence;
    if (v1 & 1U) continue;
    __sync_synchronize();
    s = loggerLive;
    __sync_synchronize();
    uint32_t v2 = loggerLiveSequence;
    if (v1 == v2 && !(v2 & 1U)) break;
  }

  String json = "{";
  json += "\"timestamp_us\":" + String((unsigned long long)s.timestampUs) + ",";
  json += "\"left_ticks\":" + String(s.leftTicks) + ",";
  json += "\"right_ticks\":" + String(s.rightTicks) + ",";
  json += "\"ax\":" + String(s.ax, 6) + ",";
  json += "\"ay\":" + String(s.ay, 6) + ",";
  json += "\"az\":" + String(s.az, 6) + ",";
  json += "\"gx\":" + String(s.gx, 6) + ",";
  json += "\"gy\":" + String(s.gy, 6) + ",";
  json += "\"gz\":" + String(s.gz, 6) + ",";
  json += "\"roll\":" + String(s.roll, 4) + ",";
  json += "\"pitch\":" + String(s.pitch, 4) + ",";
  json += "\"yaw\":" + String(s.yaw, 4) + ",";
  json += "\"ekf_distance\":" + String(s.ekfDistance, 6) + ",";
  json += "\"ekf_velocity\":" + String(s.ekfVelocity, 6) + ",";
  json += "\"ekf_accel_bias\":" + String(s.ekfAccelBias, 6) + ",";
  json += "\"raw_distance\":" + String(s.rawDistance, 6) + ",";
  json += "\"raw_velocity\":" + String(s.rawVelocity, 6) + ",";
  json += "\"raw_accel\":" + String(s.rawAccel, 6) + ",";
  json += "\"is_still\":" + String(s.isStill ? "true" : "false");
  json += "}";
  return json;
}


// ================================================================
// ROS 2 SERIAL OUTPUT
// ================================================================
// Packet:
// ROS,timestamp_us,left_ticks,right_ticks,
// ax,ay,az,gx,gy,gz,roll,pitch,yaw,
// ekf_distance,ekf_velocity,is_still
//
// Runs from loop() on Core 1. No Serial printing is added to imuTask.
void serviceRosSerialOutput() {

  const unsigned long now = millis();

  if (now - lastRosSerialMillis < ROS_SERIAL_PERIOD_MS) {
    return;
  }

  lastRosSerialMillis = now;

  LoggerLiveSnapshot s = {};
  bool gotSnapshot = false;

  for (int attempt = 0; attempt < 5; ++attempt) {

    uint32_t v1 = loggerLiveSequence;

    if (v1 & 1U) {
      continue;
    }

    __sync_synchronize();
    s = loggerLive;
    __sync_synchronize();

    uint32_t v2 = loggerLiveSequence;

    if (v1 == v2 && !(v2 & 1U)) {
      gotSnapshot = true;
      break;
    }
  }

  if (!gotSnapshot) {
    return;
  }

  Serial.printf(
    "ROS,%llu,%ld,%ld,"
    "%.5f,%.5f,%.5f,"
    "%.5f,%.5f,%.5f,"
    "%.4f,%.4f,%.4f,"
    "%.5f,%.5f,%u\n",
    (unsigned long long)s.timestampUs,
    (long)s.leftTicks,
    (long)s.rightTicks,
    s.ax, s.ay, s.az,
    s.gx, s.gy, s.gz,
    s.roll, s.pitch, s.yaw,
    s.ekfDistance, s.ekfVelocity,
    (unsigned)(s.isStill ? 1 : 0)
  );
}

static String loggerReadMetaValue(const String &runId, const char *key) {
  File f = LittleFS.open(loggerMetaPath(runId.c_str()), "r");
  if (!f) return "";

  String prefix = String(key) + "=";
  String result = "";

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.startsWith(prefix)) {
      result = line.substring(prefix.length());
      break;
    }
  }
  f.close();
  return result;
}

String buildLoggerRunListJson() {
  if (!loggerStorageReady) return "[]";

  String json = "[";
  bool first = true;

  File root = LittleFS.open("/");
  if (!root || !root.isDirectory()) return "[]";

  File f = root.openNextFile();
  while (f) {
    String name = f.name();

    if (name.startsWith("/RUN_") && name.endsWith(".csv")) {
      String runId = name.substring(1, name.length() - 4);

      if (!first) json += ",";
      first = false;

      String startTs = loggerReadMetaValue(runId, "start_timestamp");
      String stopTs = loggerReadMetaValue(runId, "stop_timestamp");
      String samples = loggerReadMetaValue(runId, "total_samples");
      String dropped = loggerReadMetaValue(runId, "dropped_samples");

      double duration = 0.0;
      uint64_t st = strtoull(startTs.c_str(), nullptr, 10);
      uint64_t sp = strtoull(stopTs.c_str(), nullptr, 10);
      if (sp >= st && st > 0) duration = (double)(sp - st) / 1000000.0;

      json += "{";
      json += "\"run_id\":\"" + runId + "\",";
      json += "\"start_time\":\"" + startTs + "\",";
      json += "\"duration\":" + String(duration, 2) + ",";
      json += "\"samples\":" + String(samples) + ",";
      json += "\"dropped\":" + String(dropped) + ",";
      json += "\"file_size\":" + String((unsigned long)f.size());
      json += "}";
    }

    f.close();
    f = root.openNextFile();
  }

  root.close();
  json += "]";
  return json;
}

void handleLoggerStart() {
  if (loggerLogging) {
    server.send(409, "application/json", "{\"logging\":true,\"error\":\"already recording\"}");
    return;
  }

  if (!experimentLoggerStart()) {
    server.send(500, "application/json", "{\"logging\":false,\"error\":\"unable to start logger/storage\"}");
    return;
  }

  String json = "{\"logging\":true,\"run_id\":\"" + String(loggerRunId) + "\"}";
  server.send(200, "application/json", json);
}

void handleLoggerStop() {
  if (!loggerLogging) {
    server.send(200, "application/json", "{\"logging\":false,\"run_id\":\"\",\"samples\":0}");
    return;
  }

  experimentLoggerStop();

  // IMPORTANT: do not drain LittleFS here. This HTTP handler can be invoked
  // while the robot is moving. The loop() will service the motion target first
  // and drain/close the file only after the robot has stopped.
  String json = "{\"logging\":false,\"run_id\":\"" + String(loggerRunId) +
                "\",\"samples\":" + String(loggerRecordedSamples) +
                ",\"stop_requested\":true}";
  server.send(200, "application/json", json);
}

bool experimentLoggerFormatStorage() {
  if (loggerLogging) return false;

  // This is intentionally NOT called during boot. It is only invoked by an
  // explicit dashboard request, so a corrupt/unformatted filesystem cannot
  // interfere with robot startup.
  loggerStorageReady = false;
  LittleFS.end();

  bool formatted = LittleFS.format();
  if (!formatted) {
    return false;
  }

  loggerStorageReady = LittleFS.begin(false);
  return loggerStorageReady;
}

void handleLoggerFormatStorage() {
  if (loggerLogging) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"stop logging first\"}");
    return;
  }

  bool ok = experimentLoggerFormatStorage();

  if (ok) {
    uint32_t total = LittleFS.totalBytes();
    uint32_t used = LittleFS.usedBytes();
    String json = "{\"ok\":true,\"storage_ready\":true,\"total\":" +
                  String(total) + ",\"used\":" + String(used) +
                  ",\"free\":" + String(total - used) + "}";
    server.send(200, "application/json", json);
  } else {
    server.send(500, "application/json",
                "{\"ok\":false,\"storage_ready\":false,"
                "\"error\":\"LittleFS format/mount failed; check the ESP32 partition scheme\"}");
  }
}

void handleLoggerStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildLoggerStatusJson());
}

void handleLoggerLive() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildLoggerLiveJson());
}

void handleLoggerList() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildLoggerRunListJson());
}

void handleLoggerDownload() {
  if (!server.hasArg("run")) {
    server.send(400, "text/plain", "missing run");
    return;
  }

  String runId = server.arg("run");
  if (!loggerRunIdValid(runId)) {
    server.send(400, "text/plain", "invalid run id");
    return;
  }

  if (loggerLogging && runId == String(loggerRunId)) {
    server.send(409, "text/plain", "stop logging before download");
    return;
  }

  String path = loggerCsvPath(runId.c_str());
  File f = LittleFS.open(path, "r");
  if (!f) {
    server.send(404, "text/plain", "run not found");
    return;
  }

  server.sendHeader("Content-Disposition", "attachment; filename=" + runId + ".csv");
  server.streamFile(f, "text/csv");
  f.close();
}

void handleLoggerDelete() {
  if (!server.hasArg("run")) {
    server.send(400, "application/json", "{\"error\":\"missing run\"}");
    return;
  }

  String runId = server.arg("run");
  if (!loggerRunIdValid(runId)) {
    server.send(400, "application/json", "{\"error\":\"invalid run id\"}");
    return;
  }

  if (loggerLogging && runId == String(loggerRunId)) {
    server.send(409, "application/json", "{\"error\":\"cannot delete active run\"}");
    return;
  }

  bool csvOk = LittleFS.remove(loggerCsvPath(runId.c_str()));
  bool metaOk = LittleFS.remove(loggerMetaPath(runId.c_str()));

  if (!csvOk && !metaOk) {
    server.send(404, "application/json", "{\"error\":\"run not found\"}");
    return;
  }

  server.send(200, "application/json", "{\"ok\":true}");
}

void handleLoggerMark() {
  if (!loggerLogging) {
    server.send(409, "application/json", "{\"ok\":false,\"error\":\"not recording\"}");
    return;
  }

  String eventText = server.hasArg("event") ? server.arg("event") : "EVENT";
  if (eventText.length() == 0) eventText = "EVENT";

  eventText.replace(",", "_");
  eventText.replace("\r", "_");
  eventText.replace("\n", "_");

  experimentLoggerMark(eventText.c_str());

  server.send(
    200,
    "application/json",
    "{\"ok\":true,\"event\":\"" + eventText + "\",\"applied_to\":\"next_sample\"}"
  );
}

void readLeftEncoder();
void readRightEncoder();
void resetMotionEstimates();
float readAverageEncoderDistanceM(long &leftTicksOut, long &rightTicksOut);
void updateImuEstimates();
float getFusedDistanceM();

void beginZuptRun() {
  if (autoRunActive || slipCorrectionActive || manualDriveActive ||
      zuptRunActive || calibrationInProgress) return;

  zuptRunActive = true;
  zuptRunStage = ZUPT_RUN_FIRST_LEG;
  zuptCalibrationRequested = false;
  zuptCalibrationCompleted = false;
  zuptCalibrationStartMillis = 0;

  beginForwardRun(1.0f);
}

void stopZuptRun() {
  zuptRunActive = false;
  zuptRunStage = ZUPT_RUN_IDLE;
  zuptCalibrationRequested = false;
  zuptCalibrationCompleted = false;
  calibrationRequested = false;
  stopAutoRun();
}

void serviceZuptRun() {
  if (!zuptRunActive) return;

  // First 1 m completed: let the EXISTING reverse-slip jerk finish.
  if (zuptRunStage == ZUPT_RUN_FIRST_SLIP) {
    if (slipCorrectionActive) return;

    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;

    // Only now start the 15-second stationary recalibration.
    zuptRunStage = ZUPT_RUN_CALIBRATION;
    zuptCalibrationRequested = false;
    zuptCalibrationCompleted = false;
    zuptCalibrationStartMillis = millis();
    return;
  }

  // Stationary recalibration.
  if (zuptRunStage == ZUPT_RUN_CALIBRATION) {
    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;

    if (!zuptCalibrationRequested &&
        !calibrationInProgress &&
        !zuptCalibrationCompleted) {
      calibrationDurationSec = ZUPT_RECALIBRATION_SECONDS;
      calibrationRequestedSeconds = ZUPT_RECALIBRATION_SECONDS;
      calibrationRequested = true;
      zuptCalibrationRequested = true;
      zuptCalibrationStartMillis = millis();
      return;
    }

    if (zuptCalibrationCompleted && !calibrationInProgress) {
      // Existing calibration routine has updated the global accel/gyro
      // biases. Start the second leg from zero.
      resetEncoderTicks();
      resetMotionEstimates();

      zuptCalibrationCompleted = false;
      zuptRunStage = ZUPT_RUN_SECOND_LEG;
      beginForwardRun(1.0f);
    }
    return;
  }

  // Second 1 m completed: let the SAME reverse-slip jerk finish.
  if (zuptRunStage == ZUPT_RUN_SECOND_SLIP) {
    if (slipCorrectionActive) return;

    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;
    zuptRunStage = ZUPT_RUN_COMPLETE;
    zuptRunActive = false;
    return;
  }

  if (zuptRunStage == ZUPT_RUN_COMPLETE) {
    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;
  }
}

bool territoryLoggerSamplingAllowed() {
  if (!zuptTerritoryActive) return true;

  // During Territory Run, CSV records are allowed ONLY while the robot is
  // travelling a 1 m side. No samples are queued during reverse jerk,
  // 1-second settle, 90° turn, 1-second settle, or 15-second calibration.
  return zuptTerritoryStage == TERRITORY_SIDE_RUN;
}

float normalizeAngle180(float angleDeg) {
  while (angleDeg > 180.0f) angleDeg -= 360.0f;
  while (angleDeg < -180.0f) angleDeg += 360.0f;
  return angleDeg;
}

float getKalmanYawDegSnapshot() {
  float yaw = 0.0f;
  portENTER_CRITICAL(&motionMux);
  yaw = kalmanMotion.yawDeg;
  portEXIT_CRITICAL(&motionMux);
  return yaw;
}

void startZuptTerritoryTurn() {
  stopMotors();

  zuptTerritoryTurnStartYaw = getKalmanYawDegSnapshot();
  zuptTerritoryTurnStartMillis = millis();

  // Left turn: left wheel reverse, right wheel forward.
  setLeftMotor(-ZUPT_TERRITORY_TURN_PWM_FAST);
  setRightMotor(ZUPT_TERRITORY_TURN_PWM_FAST);

  zuptTerritoryStage = TERRITORY_TURN_LEFT;
}



void beginZuptTerritoryRun() {
  if (zuptRunActive || zuptTerritoryActive ||
      autoRunActive || slipCorrectionActive ||
      manualDriveActive || calibrationInProgress) {
    return;
  }

  zuptTerritoryActive = true;
  zuptTerritorySide = 0;
  zuptTerritoryStage = TERRITORY_SIDE_RUN;

  // Existing startup calibration is already active at this point.
  beginForwardRun(1.0f);
}

void stopZuptTerritoryRun() {
  zuptTerritoryActive = false;
  zuptTerritoryStage = TERRITORY_IDLE;
  zuptTerritorySide = 0;
  calibrationRequested = false;

  stopMotors();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = false;
}

void serviceZuptTerritoryRun() {
  if (!zuptTerritoryActive) return;

  // ---------------------------------------------------------------
  // 1 m completed -> existing reverse jerk -> 1 s stationary settle.
  // ---------------------------------------------------------------
  if (zuptTerritoryStage == TERRITORY_SIDE_SLIP) {
    if (slipCorrectionActive) return;

    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;

    zuptTerritorySettleStartMillis = millis();
    zuptTerritoryStage = TERRITORY_SIDE_SETTLE;
    return;
  }

  if (zuptTerritoryStage == TERRITORY_SIDE_SETTLE) {
    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;

    if (millis() - zuptTerritorySettleStartMillis >=
        ZUPT_TERRITORY_SETTLE_MS) {
      // Start the 90° left turn only after the 1 s stop.
      startZuptTerritoryTurn();
    }
    return;
  }

  // ---------------------------------------------------------------
  // Closed-loop left turn.
  // Use absolute shortest angular difference so +/-180 wrap-around
  // cannot make the robot spin multiple rotations.
  // ---------------------------------------------------------------
  if (zuptTerritoryStage == TERRITORY_TURN_LEFT) {
    float currentYaw = getKalmanYawDegSnapshot();

    // Positive delta = LEFT in this firmware's yaw convention.
    // Do not use fabs(): a right turn must never satisfy the left-turn target.
    float deltaYaw =
        normalizeAngle180(currentYaw - zuptTerritoryTurnStartYaw);

    unsigned long turnElapsed =
        millis() - zuptTerritoryTurnStartMillis;

    if (deltaYaw >= ZUPT_TERRITORY_TURN_TARGET_DEG ||
        turnElapsed >= ZUPT_TERRITORY_TURN_TIMEOUT_MS) {
      stopMotors();

      zuptTerritorySettleStartMillis = millis();
      zuptTerritoryStage = TERRITORY_TURN_SETTLE;
      return;
    }

    // Progressive reduction of turn PWM as the robot approaches 90°.
    float error = ZUPT_TERRITORY_TURN_TARGET_DEG - deltaYaw;
    if (error < 0.0f) error = 0.0f;
    int turnPwm;

    if (error > 30.0f) {
      turnPwm = ZUPT_TERRITORY_TURN_PWM_FAST;
    } else if (error > 12.0f) {
      turnPwm = ZUPT_TERRITORY_TURN_PWM_SLOW;
    } else {
      turnPwm = ZUPT_TERRITORY_TURN_PWM_FINE;
    }

    setLeftMotor(-turnPwm);
    setRightMotor(turnPwm);
    return;
  }

  // ---------------------------------------------------------------
  // 1 s stationary settle after the 90° turn.
  // Then perform the 15 s recalibration.
  // ---------------------------------------------------------------
  if (zuptTerritoryStage == TERRITORY_TURN_SETTLE) {
    stopMotors();

    if (millis() - zuptTerritorySettleStartMillis >=
        ZUPT_TERRITORY_SETTLE_MS) {
      zuptTerritoryStage = TERRITORY_CALIBRATION;
      zuptCalibrationRequested = false;
      zuptCalibrationCompleted = false;
      zuptCalibrationStartMillis = millis();
    }
    return;
  }

  // ---------------------------------------------------------------
  // 15 s stationary recalibration.
  // Existing calibration routine updates accel/gyro biases.
  // ---------------------------------------------------------------
  if (zuptTerritoryStage == TERRITORY_CALIBRATION) {
    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;

    if (!zuptCalibrationRequested &&
        !calibrationInProgress &&
        !zuptCalibrationCompleted) {
      calibrationDurationSec = ZUPT_RECALIBRATION_SECONDS;
      calibrationRequestedSeconds = ZUPT_RECALIBRATION_SECONDS;
      calibrationRequested = true;
      zuptCalibrationRequested = true;
      zuptCalibrationStartMillis = millis();
      return;
    }

    if (zuptCalibrationCompleted && !calibrationInProgress) {
      // IMPORTANT:
      // calibrateMpuBiasDuration() has already replaced the active global
      // accel/gyro calibration values. Reset the motion states and start
      // the next side using those newly updated values.
      resetEncoderTicks();
      resetMotionEstimates();

      zuptCalibrationCompleted = false;

      if (zuptTerritorySide >= 3) {
        // Side 4 + final turn + final calibration complete.
        zuptTerritoryStage = TERRITORY_COMPLETE;
        zuptTerritoryActive = false;
        stopMotors();
      } else {
        // Advance to next 1 m side.
        zuptTerritorySide++;
        zuptTerritoryStage = TERRITORY_SIDE_RUN;
        beginForwardRun(1.0f);
      }
    }
    return;
  }

  if (zuptTerritoryStage == TERRITORY_COMPLETE) {
    stopMotors();
    autoRunActive = false;
    slipCorrectionActive = false;
    zuptTerritoryActive = false;
  }
}


String buildZuptTerritoryStatusJson() {
  unsigned long remaining = 0;
  if (zuptTerritoryStage == TERRITORY_CALIBRATION) {
    unsigned long elapsed = millis() - zuptCalibrationStartMillis;
    unsigned long total = (unsigned long)ZUPT_RECALIBRATION_SECONDS * 1000UL;
    remaining = (elapsed < total) ? (total - elapsed) : 0;
  }

  const char *stage = "idle";
  if (zuptTerritoryStage == TERRITORY_SIDE_RUN) stage = "side_run";
  else if (zuptTerritoryStage == TERRITORY_SIDE_SLIP) stage = "reverse_slip";
  else if (zuptTerritoryStage == TERRITORY_SIDE_SETTLE) stage = "side_settle";
  else if (zuptTerritoryStage == TERRITORY_TURN_LEFT) stage = "turn_left_90";
  else if (zuptTerritoryStage == TERRITORY_TURN_SETTLE) stage = "turn_settle";
  else if (zuptTerritoryStage == TERRITORY_CALIBRATION) stage = "recalibrating";
  else if (zuptTerritoryStage == TERRITORY_COMPLETE) stage = "complete";

  String json = "{";
  json += "\"active\":" + String(zuptTerritoryActive ? "true" : "false") + ",";
  json += "\"stage\":\"" + String(stage) + "\",";
  json += "\"side\":" +
          String(zuptTerritoryActive ? ((int)zuptTerritorySide + 1) : 0) + ",";
  json += "\"completed_sides\":" +
          String((int)zuptTerritorySide) + ",";
  json += "\"total_sides\":4,";
  json += "\"calibration_remaining_s\":" + String((remaining + 999UL) / 1000UL) + ",";
  float currentYaw = getKalmanYawDegSnapshot();
  float turnDelta = normalizeAngle180(currentYaw - zuptTerritoryTurnStartYaw);
  json += "\"yaw_deg\":" + String(currentYaw, 2) + ",";
  json += "\"turn_start_yaw_deg\":" + String(zuptTerritoryTurnStartYaw, 2) + ",";
  json += "\"turn_delta_yaw_deg\":" + String(turnDelta, 2) + ",";
  json += "\"turn_stop_target_deg\":" + String(ZUPT_TERRITORY_TURN_TARGET_DEG, 1) + ",";
  json += "\"accel_x_bias_g\":" + String(accelXBiasG, 6) + ",";
  json += "\"accel_y_bias_g\":" + String(accelYBiasG, 6) + ",";
  json += "\"accel_z_bias_g\":" + String(accelZBiasG, 6) + ",";
  json += "\"gyro_x_bias_dps\":" + String(gyroXBiasDps, 5) + ",";
  json += "\"gyro_y_bias_dps\":" + String(gyroYBiasDps, 5) + ",";
  json += "\"gyro_z_bias_dps\":" + String(gyroZBiasDps, 5);
  json += "}";
  return json;
}

void handleZuptTerritoryStart() {
  if (zuptTerritoryActive || zuptRunActive ||
      autoRunActive || slipCorrectionActive ||
      manualDriveActive || calibrationInProgress) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"robot busy\"}");
    return;
  }
  beginZuptTerritoryRun();
  if (!zuptTerritoryActive) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"unable to start territory run\"}");
    return;
  }
  server.send(200, "application/json",
              "{\"ok\":true,\"message\":\"ZUPT Territory Run started\","
              "\"sides\":4,\"side_length_m\":1.0,"
              "\"turn_deg\":90,\"recalibration_seconds\":15}");
}

void handleZuptTerritoryStop() {
  stopZuptTerritoryRun();
  server.send(200, "application/json",
              "{\"ok\":true,\"message\":\"ZUPT Territory Run stopped\"}");
}

void handleZuptTerritoryStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildZuptTerritoryStatusJson());
}

String buildZuptStatusJson() {
  unsigned long remaining = 0;
  if (zuptRunStage == ZUPT_RUN_CALIBRATION) {
    unsigned long elapsed = millis() - zuptCalibrationStartMillis;
    unsigned long total = (unsigned long)ZUPT_RECALIBRATION_SECONDS * 1000UL;
    remaining = (elapsed < total) ? (total - elapsed) : 0;
  }

  const char *stage = "idle";
  if (zuptRunStage == ZUPT_RUN_FIRST_LEG) stage = "first_1m";
  else if (zuptRunStage == ZUPT_RUN_FIRST_SLIP) stage = "first_slip";
  else if (zuptRunStage == ZUPT_RUN_CALIBRATION) stage = "recalibrating";
  else if (zuptRunStage == ZUPT_RUN_SECOND_LEG) stage = "second_1m";
  else if (zuptRunStage == ZUPT_RUN_SECOND_SLIP) stage = "second_slip";
  else if (zuptRunStage == ZUPT_RUN_COMPLETE) stage = "complete";

  String json = "{";
  json += "\"active\":" + String(zuptRunActive ? "true" : "false") + ",";
  json += "\"stage\":\"" + String(stage) + "\",";
  json += "\"calibration_running\":" + String(calibrationInProgress ? "true" : "false") + ",";
  json += "\"calibration_remaining_s\":" + String((remaining + 999UL) / 1000UL) + ",";
  json += "\"accel_x_bias_g\":" + String(accelXBiasG, 6) + ",";
  json += "\"accel_y_bias_g\":" + String(accelYBiasG, 6) + ",";
  json += "\"accel_z_bias_g\":" + String(accelZBiasG, 6) + ",";
  json += "\"gyro_x_bias_dps\":" + String(gyroXBiasDps, 5) + ",";
  json += "\"gyro_y_bias_dps\":" + String(gyroYBiasDps, 5) + ",";
  json += "\"gyro_z_bias_dps\":" + String(gyroZBiasDps, 5);
  json += "}";
  return json;
}

void handleZuptStart() {
  if (zuptTerritoryActive || zuptRunActive || autoRunActive || manualDriveActive ||
      slipCorrectionActive || calibrationInProgress) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"robot busy\"}");
    return;
  }
  beginZuptRun();
  if (!zuptRunActive) {
    server.send(500, "application/json",
                "{\"ok\":false,\"error\":\"unable to start ZUPT run\"}");
    return;
  }
  server.send(200, "application/json",
              "{\"ok\":true,\"message\":\"ZUPT run started\","
              "\"stage\":\"first_1m\",\"recalibration_seconds\":15}");
}

void handleZuptStop() {
  stopZuptRun();
  server.send(200, "application/json",
              "{\"ok\":true,\"message\":\"ZUPT run stopped\"}");
}

void handleZuptStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildZuptStatusJson());
}

void beginForwardRun(float distanceMeters) {
  if (distanceMeters <= 0.0f) {
    distanceMeters = 1.0f;
  }

  targetDistanceM = distanceMeters;

  // If logging is already active, empty any pre-run RAM backlog BEFORE
  // starting the motors. During the actual distance run, no filesystem I/O
  // is permitted so logging cannot delay the target-distance stop.
  if (loggerLogging && loggerStorageReady) {
    loggerService(true);
  }

  resetEncoderTicks();
  resetMotionEstimates();
  slipCorrectionActive = false;
  manualDriveActive = false;
  driveForward();
  autoRunActive = true;
  motionStartMillis = millis();
}

void beginForwardOneMeterRun() {
  beginForwardRun(1.0f);
}

void beginSlipCorrection() {
  stopMotors();
  setLeftMotor(-reverseSlipPwm);
  setRightMotor(-reverseSlipPwm);
  slipCorrectionActive = true;
  slipCorrectionStartMillis = millis();
}

void applyMotorTrim() {
  if (autoRunActive) {
    setLeftMotor(DRIVE_PWM + leftMotorTrim);
    setRightMotor(DRIVE_PWM + rightMotorTrim);
  }
}

void stopAutoRun() {
  stopMotors();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = false;
}

// Manual "RC-style" drive: cancels any auto run/slip-correction in progress
// and drives directly off the dashboard D-pad. +X forward, -X reverse; a
// left/right turn is a simple differential pivot, not part of the distance
// state machine, so it does not touch autoRunActive's target-distance logic.
void driveManualForward() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = true;
  setLeftMotor(DRIVE_PWM + leftMotorTrim);
  setRightMotor(DRIVE_PWM + rightMotorTrim);
}

void driveManualBackward() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = true;
  setLeftMotor(-(DRIVE_PWM + leftMotorTrim));
  setRightMotor(-(DRIVE_PWM + rightMotorTrim));
}

void driveManualLeft() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = true;
  setLeftMotor(-MANUAL_TURN_PWM);
  setRightMotor(MANUAL_TURN_PWM);
}

void driveManualRight() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  autoRunActive = false;
  slipCorrectionActive = false;
  manualDriveActive = true;
  setLeftMotor(MANUAL_TURN_PWM);
  setRightMotor(-MANUAL_TURN_PWM);
}

void driveManualStop() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  manualDriveActive = false;
  stopMotors();
}

void attachEncoderInterrupts() {
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A), readLeftEncoder, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A), readRightEncoder, RISING);
}

// Core 0 task: MPU6050 sampling + double-integration math, kept off Core 1 so
// WebServer/Serial handling in loop() can never stretch its Delta-t. Also the
// sole owner of the I2C bus -- calibration is requested from Core 1 but runs
// here so it never races updateImuEstimates()'s own I2C transactions.
void imuTask(void *pvParameters) {
  for (;;) {
    if (calibrationRequested) {
      int seconds = calibrationRequestedSeconds;
      calibrationRequested = false;

      calibrationInProgress = true;

      if (zuptRunActive && zuptRunStage == ZUPT_RUN_CALIBRATION) {
        zuptCalibrationRequested = false;
        zuptCalibrationCompleted = false;
        zuptCalibrationStartMillis = millis();
      }

      calibrationEndMillis = millis() + (unsigned long)seconds * 1000UL;
      calibrateMpuBiasDuration(seconds);
      calibrationInProgress = false;
      lastImuMicros = micros();

      if (zuptRunActive && zuptRunStage == ZUPT_RUN_CALIBRATION) {
        zuptCalibrationCompleted = true;
      }

      if (zuptTerritoryActive &&
          zuptTerritoryStage == TERRITORY_CALIBRATION) {
        zuptCalibrationCompleted = true;
      }

      Serial.println("MPU calibration complete.");
    } else {
      updateImuEstimates();
    }
    vTaskDelay(1);
  }
}

void setup() {
  Serial.begin(115200);

  experimentLoggerInit();

  pinMode(LEFT_ENCODER_A, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B, INPUT_PULLUP);

  attachEncoderInterrupts();

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION);

  stopMotors();

  mpuInitialize();
  loadKalmanSettings();
  resetKalmanAxis(rollKalmanState);
  resetKalmanAxis(pitchKalmanState);

  connectWiFi();
  calibrateMpuBias();

  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/kalman", HTTP_GET, handleKalmanSettingsGet);
  server.on("/api/kalman", HTTP_POST, handleKalmanSettings);
  server.on("/api/calibrate", HTTP_POST, handleCalibrate);
  server.on("/api/start", HTTP_POST, handleStart);
  server.on("/api/stop", HTTP_POST, handleStop);
  server.on("/api/reset", HTTP_POST, handleReset);
  server.on("/api/drive", HTTP_POST, handleDrive);

  server.on("/api/zupt/start", HTTP_POST, handleZuptStart);
  server.on("/api/zupt/stop", HTTP_POST, handleZuptStop);
  server.on("/api/zupt/status", HTTP_GET, handleZuptStatus);

  server.on("/api/zupt-territory/start", HTTP_POST, handleZuptTerritoryStart);
  server.on("/api/zupt-territory/stop", HTTP_POST, handleZuptTerritoryStop);
  server.on("/api/zupt-territory/status", HTTP_GET, handleZuptTerritoryStatus);

  server.on("/api/log/start", HTTP_POST, handleLoggerStart);
  server.on("/api/log/stop", HTTP_POST, handleLoggerStop);
  server.on("/api/log/status", HTTP_GET, handleLoggerStatus);
  server.on("/api/log/storage/format", HTTP_POST, handleLoggerFormatStorage);
  server.on("/api/log/live", HTTP_GET, handleLoggerLive);
  server.on("/api/log/list", HTTP_GET, handleLoggerList);
  server.on("/api/log/download", HTTP_GET, handleLoggerDownload);
  server.on("/api/log/delete", HTTP_POST, handleLoggerDelete);
  server.on("/api/log/mark", HTTP_POST, handleLoggerMark);
  server.begin();

  lastImuMicros = micros();

  // Priority 2 sits above the default loop()/WebServer task (priority 1) but
  // well below the WiFi/system tasks, so networking still gets serviced.
  xTaskCreatePinnedToCore(imuTask, "IMUTask", 4096, NULL, 2, &imuTaskHandle, 0);

  Serial.println("ESP32 ready.");
}

void serviceAutoMotionControl() {
  // This function contains the SAME target-distance condition that existed
  // previously. It is simply serviced before any potentially blocking
  // WebServer/LittleFS work.
  if (slipCorrectionActive) {
    if (millis() - slipCorrectionStartMillis >= (unsigned long)reverseSlipMs) {
      stopMotors();
      slipCorrectionActive = false;
    }
    return;
  }

  if (autoRunActive) {
    long leftTicks = 0;
    long rightTicks = 0;
    float encoderDistance =
        readAverageEncoderDistanceM(leftTicks, rightTicks);

    if (encoderDistance >= targetDistanceM) {
      if (zuptTerritoryActive &&
          zuptTerritoryStage == TERRITORY_SIDE_RUN) {
        autoRunActive = false;
        beginSlipCorrection();
        zuptTerritoryStage = TERRITORY_SIDE_SLIP;
      } else if (zuptRunActive && zuptRunStage == ZUPT_RUN_FIRST_LEG) {
        autoRunActive = false;
        beginSlipCorrection();
        zuptRunStage = ZUPT_RUN_FIRST_SLIP;
      } else if (zuptRunActive && zuptRunStage == ZUPT_RUN_SECOND_LEG) {
        autoRunActive = false;
        beginSlipCorrection();
        zuptRunStage = ZUPT_RUN_SECOND_SLIP;
      } else {
        autoRunActive = false;
        beginSlipCorrection();
      }
    }
  }
}



// ==================================================
// ROS CMD_VEL MOTOR COMMAND RECEIVER
// Receives: MOTOR,left_pwm,right_pwm
// Example: MOTOR,120,120
// ==================================================
// Nonblocking receiver: no readStringUntil delay; watchdog runs on loop visits.
#include <stdlib.h>
#include <errno.h>
static char rosMotorLine[64];
static size_t rosMotorLineLength = 0;
static bool rosMotorLineOverflow = false;
static bool rosMotorCommandActive = false;
static unsigned long rosMotorLastCommandMs = 0;
static const unsigned long ROS_MOTOR_TIMEOUT_MS = 500;

static void applyRosMotorLine(char *line) {
  if (strncmp(line, "MOTOR,", 6) != 0) return;
  char *endLeft;
  char *endRight;
  errno = 0;
  long left = strtol(line + 6, &endLeft, 10);
  if (errno == ERANGE || endLeft == line + 6 || *endLeft != ',') return;
  errno = 0;
  long right = strtol(endLeft + 1, &endRight, 10);
  if (errno == ERANGE || endRight == endLeft + 1 || *endRight != '\0') return;
  setLeftMotor((int)constrain(left, (long)-MAX_PWM, (long)MAX_PWM));
  setRightMotor((int)constrain(right, (long)-MAX_PWM, (long)MAX_PWM));
  rosMotorLastCommandMs = millis();
  rosMotorCommandActive = true;
}

void serviceRosMotorCommand() {
  unsigned int budget = 128;
  while (budget-- && Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (!rosMotorLineOverflow) {
        rosMotorLine[rosMotorLineLength] = '\0';
        applyRosMotorLine(rosMotorLine);
      }
      rosMotorLineLength = 0;
      rosMotorLineOverflow = false;
    } else if (!rosMotorLineOverflow) {
      if (rosMotorLineLength < sizeof(rosMotorLine) - 1) {
        rosMotorLine[rosMotorLineLength++] = c;
      } else {
        rosMotorLineOverflow = true;
      }
    }
  }
  if (rosMotorCommandActive &&
      (unsigned long)(millis() - rosMotorLastCommandMs) >= ROS_MOTOR_TIMEOUT_MS) {
    setLeftMotor(0);
    setRightMotor(0);
    rosMotorCommandActive = false;
  }
}
void loop() {
  // ROS /cmd_vel motor command receiver
  serviceRosMotorCommand();

  // Highest priority: target-distance control and ZUPT state machine.
  serviceAutoMotionControl();
  serviceZuptRun();
  serviceZuptTerritoryRun();

  // Browser requests are independent of the 100 Hz logger.
  server.handleClient();

  // Check AGAIN immediately after the web request.
  serviceAutoMotionControl();
  serviceZuptRun();
  serviceZuptTerritoryRun();

  // CRITICAL RULE:
  // Never perform LittleFS/File I/O while the robot is moving.
  //
  // This is the fix for the observed behavior:
  // logger OFF  -> loop is responsive -> car stops at 1 m
  // logger ON   -> old code performed flush() before target checking
  //                -> motor kept running during flash I/O -> overshoot
  //
  // Now all CSV writes happen only after autoRun/slipCorrection are inactive.
  if (!autoRunActive && !slipCorrectionActive) {
    if (loggerStopRequested) {
      // Drain every remaining 10 ms sample and close the run.
      loggerService(true);
    } else if (loggerLogging) {
      size_t queued = loggerQueuedSamples();

      if (queued >= 16) {
        loggerService(false);
      }
    }

    // Refresh storage statistics only while the robot is stopped.
    if (loggerStorageReady &&
        millis() - loggerStorageCacheMs >= 1000UL) {
      loggerRefreshStorageCache();
    }
  }

  if (millis() - lastStatusMillis >= 1000) {
    lastStatusMillis = millis();
    long leftTicks = 0;
    long rightTicks = 0;
    float encoderDistance = readAverageEncoderDistanceM(leftTicks, rightTicks);

    MotionState rawCopy;
    MotionState kalmanCopy;
    portENTER_CRITICAL(&motionMux);
    rawCopy = rawMotion;
    kalmanCopy = kalmanMotion;
    portEXIT_CRITICAL(&motionMux);

    Serial.print("Run=");
    Serial.print(autoRunActive ? "ON" : "OFF");
    Serial.print(" Enc=");
    Serial.print(encoderDistance, 3);
    Serial.print("m Raw=");
    Serial.print(rawCopy.distanceM, 3);
    Serial.print("m EKF=");
    Serial.print(getFusedDistanceM(), 3);
    Serial.print("m RawR=");
    Serial.print(rawCopy.rollDeg, 1);
    Serial.print(" RawP=");
    Serial.print(rawCopy.pitchDeg, 1);
    Serial.print(" RawY=");
    Serial.print(rawCopy.yawDeg, 1);
    Serial.print(" KalR=");
    Serial.print(kalmanCopy.rollDeg, 1);
    Serial.print(" KalP=");
    Serial.print(kalmanCopy.pitchDeg, 1);
    Serial.print(" KalY=");
    Serial.println(kalmanCopy.yawDeg, 1);
  }
  // Machine-readable stream for Raspberry Pi ROS 2 bridge.
  serviceRosSerialOutput();
}


// ===== END Distance.ino =====

// ===== BEGIN Encoder.ino =====

// Shared declarations for the split Distance project.
void IRAM_ATTR readLeftEncoder() {
  if (digitalRead(LEFT_ENCODER_B) == HIGH) {
    leftEncoderTicks++;
  } else {
    leftEncoderTicks--;
  }
}

void IRAM_ATTR readRightEncoder() {
  if (digitalRead(RIGHT_ENCODER_B) == HIGH) {
    rightEncoderTicks++;
  } else {
    rightEncoderTicks--;
  }
}

void resetEncoderTicks() {
  noInterrupts();
  leftEncoderTicks = 0;
  rightEncoderTicks = 0;
  interrupts();
}

float readAverageEncoderDistanceM(long &leftTicksOut, long &rightTicksOut) {
  noInterrupts();
  leftTicksOut = leftEncoderTicks;
  rightTicksOut = rightEncoderTicks;
  interrupts();

  float leftDistance = fabs((float)leftTicksOut) * DISTANCE_PER_TICK_M;
  float rightDistance = fabs((float)rightTicksOut) * DISTANCE_PER_TICK_M;
  return (leftDistance + rightDistance) * 0.5f;
}

// ===== END Encoder.ino =====

// ===== BEGIN Kalman.ino =====

#include <Arduino.h>
#include <EEPROM.h>

#ifndef DISTANCE_SHARED_TYPES
#define DISTANCE_SHARED_TYPES 1
struct KalmanAxisState {
	float x[2];
	float P[2][2];
};

struct KalmanSettings {
	uint32_t magic;
	float qAngle;
	float qBias;
	float rMeasure;
	float rollOffsetDeg;
	float pitchOffsetDeg;
	float stillAccelThreshold;
	float stillVelocityThreshold;
	float velocityDecay;
	float gyroStillThreshold;
	int leftMotorTrim;
	int rightMotorTrim;
	int reverseSlipPwm;
	int reverseSlipMs;
};

struct MotionState {
	float rollDeg;
	float pitchDeg;
	float yawDeg;
	float velocityMps;
	float distanceM;
	float accelMagnitudeMps2;
	bool velocityLocked;
	float smoothedAccelMps2;
};
#endif

extern KalmanSettings kalmanSettings;
extern MotionState rawMotion;
extern MotionState kalmanMotion;
extern KalmanAxisState rollKalmanState;
extern KalmanAxisState pitchKalmanState;
extern float accelXBiasG;
extern float gyroXBiasDps;
extern float gyroYBiasDps;
extern float gyroZBiasDps;
extern unsigned long lastImuMicros;
extern const float GRAVITY;
extern const float ACCEL_SCALE;
extern const float GYRO_SCALE;
extern const int EEPROM_SIZE;
extern const uint32_t EEPROM_MAGIC;
extern int leftMotorTrim;
extern int rightMotorTrim;
extern int reverseSlipPwm;
extern int reverseSlipMs;
extern const int DEFAULT_LEFT_PWM_TRIM;
extern const int DEFAULT_RIGHT_PWM_TRIM;
extern const int DEFAULT_REVERSE_SLIP_PWM;
extern const int DEFAULT_REVERSE_SLIP_MS;
extern const float ACCEL_SANITY_MAX_MPS2;
extern portMUX_TYPE motionMux;

// ============================================================================
// ENCODER + RAW IMU FUSED DISTANCE
// State = [distance, velocity, IMU_accel_bias]
// Prediction = raw gravity-compensated IMU acceleration
// Measurement = encoder travelled distance
// ============================================================================
struct DistanceEKFState {
  float x[3];
  float P[3][3];
  float innovationM;
  bool initialized;
};

static DistanceEKFState distanceEKF;

static const float EKF_ENCODER_R_M2 = 0.0004f; // encoder measurement variance
static const float EKF_Q_DISTANCE = 0.000001f;
static const float EKF_Q_VELOCITY = 0.035f;
static const float EKF_Q_BIAS = 0.00008f;

void resetDistanceEKF(float initialDistanceM = 0.0f) {
  distanceEKF.x[0] = initialDistanceM;
  distanceEKF.x[1] = 0.0f;
  distanceEKF.x[2] = 0.0f;

  memset(distanceEKF.P, 0, sizeof(distanceEKF.P));
  distanceEKF.P[0][0] = 0.0025f; // 5 cm initial position sigma
  distanceEKF.P[1][1] = 0.25f;     // 0.5 m/s sigma
  distanceEKF.P[2][2] = 0.04f;     // 0.2 m/s2 sigma

  distanceEKF.innovationM = 0.0f;
  distanceEKF.initialized = true;
}

void predictDistanceEKF(float accelMps2, float dt) {
  if (!distanceEKF.initialized) resetDistanceEKF();
  if (!isfinite(accelMps2)) accelMps2 = 0.0f;

  dt = constrain(dt, 0.001f, 0.05f);

  const float a = accelMps2 - distanceEKF.x[2];

  distanceEKF.x[0] += distanceEKF.x[1] * dt + 0.5f * a * dt * dt;
  distanceEKF.x[1] += a * dt;

  // F matrix for:
  // d' = d + v*dt - 0.5*bias*dt^2
  // v' = v       - bias*dt
  // b' = b
  const float F[3][3] = {
    {1.0f, dt, -0.5f * dt * dt},
    {0.0f, 1.0f, -dt},
    {0.0f, 0.0f, 1.0f}
  };

  float FP[3][3] = {};
  float Pnew[3][3] = {};

  for (int i=0; i<3; i++)
    for (int j=0; j<3; j++)
      for (int k=0; k<3; k++)
        FP[i][j] += F[i][k] * distanceEKF.P[k][j];

  for (int i=0; i<3; i++)
    for (int j=0; j<3; j++)
      for (int k=0; k<3; k++)
        Pnew[i][j] += FP[i][k] * F[j][k];

  Pnew[0][0] += EKF_Q_DISTANCE * dt;
  Pnew[1][1] += EKF_Q_VELOCITY * dt;
  Pnew[2][2] += EKF_Q_BIAS * dt;

  memcpy(distanceEKF.P, Pnew, sizeof(Pnew));
}

void updateDistanceEKFWithEncoder(float encoderDistanceM) {
  if (!distanceEKF.initialized) {
    resetDistanceEKF(encoderDistanceM);
    return;
  }
  if (!isfinite(encoderDistanceM)) return;

  // h(x) = x[0]
  const float innovation = encoderDistanceM - distanceEKF.x[0];
  const float S = distanceEKF.P[0][0] + EKF_ENCODER_R_M2;
  if (S <= 0.0f || !isfinite(S)) return;

  const float K[3] = {
    distanceEKF.P[0][0] / S,
    distanceEKF.P[1][0] / S,
    distanceEKF.P[2][0] / S
  };

  float Pold[3][3];
  memcpy(Pold, distanceEKF.P, sizeof(Pold));

  for (int i=0; i<3; i++)
    distanceEKF.x[i] += K[i] * innovation;

  // P = (I-KH)P, H=[1 0 0]
  for (int i=0; i<3; i++)
    for (int j=0; j<3; j++)
      distanceEKF.P[i][j] = Pold[i][j] - K[i] * Pold[0][j];

  distanceEKF.innovationM = innovation;

  if (!isfinite(distanceEKF.x[0]) ||
      !isfinite(distanceEKF.x[1]) ||
      !isfinite(distanceEKF.x[2])) {
    resetDistanceEKF(encoderDistanceM);
    return;
  }

  if (distanceEKF.x[0] < 0.0f) distanceEKF.x[0] = 0.0f;
}

float getFusedDistanceM() {
  return distanceEKF.initialized ? distanceEKF.x[0] : 0.0f;
}

float getFusedVelocityMps() {
  return distanceEKF.initialized ? distanceEKF.x[1] : 0.0f;
}

float getFusedAccelBiasMps2() {
  return distanceEKF.initialized ? distanceEKF.x[2] : 0.0f;
}

float getFusedInnovationM() {
  return distanceEKF.initialized ? distanceEKF.innovationM : 0.0f;
}

// Dedicated 1-D Kalman filter for longitudinal acceleration.
// This is separate from the roll/pitch attitude Kalman filter.
static float longitudinalAccelKalman = 0.0f;
static float longitudinalAccelKalmanP = 1.0f;

// Acceleration-domain process/measurement noise.
static const float LONG_ACCEL_Q = 0.25f;
static const float LONG_ACCEL_R = 0.040f;

void resetLongitudinalAccelKalman() {
  longitudinalAccelKalman = 0.0f;
  longitudinalAccelKalmanP = 1.0f;
}

float updateLongitudinalAccelKalman(float measurement, float dt, bool isStill) {
  if (isStill) {
    resetLongitudinalAccelKalman();
    return 0.0f;
  }

  if (!isfinite(measurement)) measurement = 0.0f;

  float dtSafe = constrain(dt, 0.001f, 0.05f);

  // Predict acceleration as approximately constant over one sample.
  longitudinalAccelKalmanP += LONG_ACCEL_Q * dtSafe;

  float S = longitudinalAccelKalmanP + LONG_ACCEL_R;
  if (S <= 0.0f || !isfinite(S)) {
    return longitudinalAccelKalman;
  }

  float K = longitudinalAccelKalmanP / S;

  longitudinalAccelKalman +=
      K * (measurement - longitudinalAccelKalman);

  longitudinalAccelKalmanP =
      (1.0f - K) * longitudinalAccelKalmanP;

  return longitudinalAccelKalman;
}


void resetKalmanAxis(KalmanAxisState &state) {
	state.x[0] = 0.0f;
	state.x[1] = 0.0f;
	state.P[0][0] = 1.0f;
	state.P[0][1] = 0.0f;
	state.P[1][0] = 0.0f;
	state.P[1][1] = 1.0f;
}

// A stationary accelerometer reading is trustworthy (no linear acceleration to
// confound it with tilt), so snap the tracked angle straight to it instead of
// waiting for the filter to gradually converge -- this is what collapses any
// residual "phantom gravity" acceleration back to zero once the car stops.
void snapKalmanAngle(KalmanAxisState &state, float angleDeg) {
	state.x[0] = angleDeg;
}

void loadKalmanSettings() {
	EEPROM.begin(EEPROM_SIZE);
	EEPROM.get(0, kalmanSettings);

	if (kalmanSettings.magic != EEPROM_MAGIC || isnan(kalmanSettings.qAngle) || isnan(kalmanSettings.qBias) || isnan(kalmanSettings.rMeasure)) {
		kalmanSettings.magic = EEPROM_MAGIC;
		kalmanSettings.qAngle = 0.01f;
		kalmanSettings.qBias = 0.003f;
		kalmanSettings.rMeasure = 0.7f;
		kalmanSettings.rollOffsetDeg = 0.0f;
		kalmanSettings.pitchOffsetDeg = 0.0f;
		kalmanSettings.stillAccelThreshold = 0.12f;
		kalmanSettings.stillVelocityThreshold = 0.02f;
		kalmanSettings.velocityDecay = 0.90f;
		kalmanSettings.gyroStillThreshold = 2.0f;
		kalmanSettings.leftMotorTrim = DEFAULT_LEFT_PWM_TRIM;
		kalmanSettings.rightMotorTrim = DEFAULT_RIGHT_PWM_TRIM;
		kalmanSettings.reverseSlipPwm = DEFAULT_REVERSE_SLIP_PWM;
		kalmanSettings.reverseSlipMs = DEFAULT_REVERSE_SLIP_MS;
		EEPROM.put(0, kalmanSettings);
		EEPROM.commit();
	}

	if (abs(kalmanSettings.leftMotorTrim) > 200 || abs(kalmanSettings.rightMotorTrim) > 200) {
		kalmanSettings.leftMotorTrim = DEFAULT_LEFT_PWM_TRIM;
		kalmanSettings.rightMotorTrim = DEFAULT_RIGHT_PWM_TRIM;
	}
	if (kalmanSettings.reverseSlipPwm <= 0 || kalmanSettings.reverseSlipPwm > 255 || kalmanSettings.reverseSlipMs <= 0 || kalmanSettings.reverseSlipMs > 3000) {
		kalmanSettings.reverseSlipPwm = DEFAULT_REVERSE_SLIP_PWM;
		kalmanSettings.reverseSlipMs = DEFAULT_REVERSE_SLIP_MS;
	}

	leftMotorTrim = kalmanSettings.leftMotorTrim;
	rightMotorTrim = kalmanSettings.rightMotorTrim;
	reverseSlipPwm = kalmanSettings.reverseSlipPwm;
	reverseSlipMs = kalmanSettings.reverseSlipMs;
}

void saveKalmanSettings() {
	kalmanSettings.magic = EEPROM_MAGIC;
	kalmanSettings.leftMotorTrim = leftMotorTrim;
	kalmanSettings.rightMotorTrim = rightMotorTrim;
	kalmanSettings.reverseSlipPwm = reverseSlipPwm;
	kalmanSettings.reverseSlipMs = reverseSlipMs;
	EEPROM.put(0, kalmanSettings);
	EEPROM.commit();
}

String buildKalmanSettingsJson() {
	String json = "{";
	json += "\"qAngle\":" + String(kalmanSettings.qAngle, 4) + ",";
	json += "\"qBias\":" + String(kalmanSettings.qBias, 4) + ",";
	json += "\"rMeasure\":" + String(kalmanSettings.rMeasure, 4) + ",";
	json += "\"rollOffsetDeg\":" + String(kalmanSettings.rollOffsetDeg, 3) + ",";
	json += "\"pitchOffsetDeg\":" + String(kalmanSettings.pitchOffsetDeg, 3) + ",";
	json += "\"stillAccelThreshold\":" + String(kalmanSettings.stillAccelThreshold, 4) + ",";
	json += "\"stillVelocityThreshold\":" + String(kalmanSettings.stillVelocityThreshold, 4) + ",";
	json += "\"velocityDecay\":" + String(kalmanSettings.velocityDecay, 4);
	json += ",\"gyroStillThreshold\":" + String(kalmanSettings.gyroStillThreshold, 4);
	json += "}";
	return json;
}

// applyCorrection=false runs predict-only (pure gyro integration, no
// accelerometer blend) -- used while the sensor is under real linear
// acceleration, where the accelerometer's implied tilt angle is not
// trustworthy. Without this gate, a single strong acceleration/braking event
// can pull the filter's angle toward a wrong value that then only recovers
// gradually, which is what produced sustained ~1g of un-cancelled gravity
// showing up as phantom "acceleration" even once the car had physically
// stopped.
float kalmanUpdateAxis(KalmanAxisState &state, float accAngle, float gyroRate, float dt, bool applyCorrection) {
	float A00 = 1.0f;
	float A01 = -dt;
	float A10 = 0.0f;
	float A11 = 1.0f;

	float x0 = A00 * state.x[0] + A01 * state.x[1] + dt * gyroRate;
	float x1 = A10 * state.x[0] + A11 * state.x[1];
	state.x[0] = x0;
	state.x[1] = x1;

	float P00 = A00 * state.P[0][0] + A01 * state.P[1][0];
	float P01 = A00 * state.P[0][1] + A01 * state.P[1][1];
	float P10 = A10 * state.P[0][0] + A11 * state.P[1][0];
	float P11 = A10 * state.P[0][1] + A11 * state.P[1][1];

	float Ppred00 = P00 * A00 + P01 * A01 + kalmanSettings.qAngle;
	float Ppred01 = P00 * A10 + P01 * A11;
	float Ppred10 = P10 * A00 + P11 * A01;
	float Ppred11 = P10 * A10 + P11 * A11 + kalmanSettings.qBias;

	state.P[0][0] = Ppred00;
	state.P[0][1] = Ppred01;
	state.P[1][0] = Ppred10;
	state.P[1][1] = Ppred11;

	if (!applyCorrection) {
		return state.x[0];
	}

	float innovation = accAngle - state.x[0];
	float s = state.P[0][0] + kalmanSettings.rMeasure;
	float k0 = state.P[0][0] / s;
	float k1 = state.P[1][0] / s;

	state.x[0] += k0 * innovation;
	state.x[1] += k1 * innovation;

	float P00Old = state.P[0][0];
	float P01Old = state.P[0][1];

	state.P[0][0] -= k0 * P00Old;
	state.P[0][1] -= k0 * P01Old;
	state.P[1][0] -= k1 * P00Old;
	state.P[1][1] -= k1 * P01Old;

	return state.x[0];
}

// Step 1 (3D tilt correction): project gravity into the body frame with pitch
// (theta) and roll (phi), then subtract it from the raw reading. Sign
// convention: theta/phi are derived (in MPUMotion.ino) so that at rest
// a_raw_x = g*sin(theta) and a_raw_y = -g*sin(phi)*cos(theta) -- matching
// exactly the a_pure_x/a_pure_y formulas below.
void computeGravityCompensatedAccel(float axG, float ayG, float azG, float rollDeg, float pitchDeg, float &linX, float &linY, float &linZ) {
	float rollRad = rollDeg * PI / 180.0f;
	float pitchRad = pitchDeg * PI / 180.0f;

	float gravityX = GRAVITY * sinf(pitchRad);
	float gravityY = GRAVITY * sinf(rollRad) * cosf(pitchRad);
	float gravityZ = GRAVITY * cosf(rollRad) * cosf(pitchRad);

	linX = (axG * GRAVITY) - gravityX;
	linY = (ayG * GRAVITY) + gravityY;
	linZ = (azG * GRAVITY) - gravityZ;
}

float vectorMagnitude(float x, float y, float z) {
	return sqrt((x * x) + (y * y) + (z * z));
}

// Steps 2-4: sign-safe velocity/displacement integration for a car that can
// speed up, brake, coast, get pushed, and reverse.
//
// `isStill` is not simply "motor off" -- it is computed once per sample in
// updateImuEstimates() from three signals together: whether the wheels are
// confirmed actually turning (via encoder ticks, not just commanded PWM),
// whether the car has been pushed by an external force, and whether the
// accelerometer has *settled* (not just instantaneously quiet) after the
// motor stopped. See updateImuEstimates() for the full state machine.
void integrateMotion(
    MotionState &state,
    float accelPure,
    float dt,
    bool isStill
) {
  if (dt <= 0.0f || dt > 0.05f) return;

  if (!isfinite(accelPure) ||
      fabs(accelPure) > ACCEL_SANITY_MAX_MPS2) {
    accelPure = 0.0f;
  }

  // Gentle final smoothing after the acceleration Kalman filter.
  const float ALPHA = 0.35f;

  state.smoothedAccelMps2 =
      state.smoothedAccelMps2 * (1.0f - ALPHA) +
      accelPure * ALPHA;

  float a = state.smoothedAccelMps2;

  if (isStill) {
    state.velocityMps = 0.0f;
    state.velocityLocked = false;
    state.accelMagnitudeMps2 = 0.0f;
    state.smoothedAccelMps2 = 0.0f;
    return;
  }

  const float DEAD_BAND = 0.035f;

  if (fabs(a) < DEAD_BAND) {
    a = 0.0f;
  }

  float previousVelocity = state.velocityMps;
  float currentVelocity = previousVelocity + a * dt;

  bool crossedZero =
      (previousVelocity > 0.0f && currentVelocity < 0.0f) ||
      (previousVelocity < 0.0f && currentVelocity > 0.0f);

  if (crossedZero) {
    currentVelocity = 0.0f;
    state.velocityLocked = true;
  }

  // Correct kinematic integration: use OLD velocity.
  // Using currentVelocity here double-counts acceleration.
  state.distanceM +=
      previousVelocity * dt +
      0.5f * a * dt * dt;

  state.velocityMps = currentVelocity;
  state.accelMagnitudeMps2 = a;
}

void resetMotionEstimates() {
	resetDistanceEKF(0.0f);
	// Runs on Core 1 (HTTP handlers) while imuTask on Core 0 may be mid-update
	// on the same structs -- must take the same lock imuTask uses.
	portENTER_CRITICAL(&motionMux);
	rawMotion = {};
	kalmanMotion = {};
	resetLongitudinalAccelKalman();
	resetKalmanAxis(rollKalmanState);
	resetKalmanAxis(pitchKalmanState);
	lastImuMicros = micros();
	portEXIT_CRITICAL(&motionMux);
}

// ===== END Kalman.ino =====

// ===== BEGIN MPUMotion.ino =====

// Shared declarations for the split Distance project.
extern portMUX_TYPE motionMux;
void experimentLoggerSample(uint64_t timestampUs, int32_t leftTicks, int32_t rightTicks, float ax, float ay, float az, float gx, float gy, float gz, float roll, float pitch, float yaw, float ekfDistance, float ekfVelocity, float ekfAccelBias, float rawDistance, float rawVelocity, float rawAccel, bool isStill);

void mpuWriteRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

int16_t mpuRead16(uint8_t reg) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, (uint8_t)2, (uint8_t)true);

  int16_t value = 0;
  if (Wire.available() >= 2) {
    value = (int16_t)(Wire.read() << 8) | Wire.read();
  }
  return value;
}

bool mpuInitialize() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  delay(100);
  mpuWriteRegister(MPU6050_PWR_MGMT_1, 0x00);
  delay(100);
  // AFS_SEL=2 (bits 4:3 = 0b10) -> +/-8g full-scale range, matching
  // ACCEL_SCALE. Default +/-2g clips during hard braking/the reverse jerk;
  // 8g trades some resolution for headroom against that clipping.
  mpuWriteRegister(MPU6050_ACCEL_CONFIG, 0x10);
  delay(10);
  return true;
}

void calibrateMpuBiasDuration(int seconds) {
  const unsigned long endMs = millis() + (unsigned long)seconds * 1000UL;
  double ax=0, ay=0, az=0, gx=0, gy=0, gz=0;
  unsigned long n=0;

  while (millis() < endMs) {
    ax += (float)mpuRead16(MPU6050_ACCEL_XOUT_H) / ACCEL_SCALE;
    ay += (float)mpuRead16(MPU6050_ACCEL_XOUT_H + 2) / ACCEL_SCALE;
    az += (float)mpuRead16(MPU6050_ACCEL_XOUT_H + 4) / ACCEL_SCALE;
    gx += (float)mpuRead16(MPU6050_ACCEL_XOUT_H + 8) / GYRO_SCALE;
    gy += (float)mpuRead16(MPU6050_ACCEL_XOUT_H + 10) / GYRO_SCALE;
    gz += (float)mpuRead16(MPU6050_ACCEL_XOUT_H + 12) / GYRO_SCALE;
    n++;
    delay(5);
  }
  if (!n) return;

  float mx=ax/n, my=ay/n, mz=az/n;
  float gzExpected=(mz>=0.0f)?1.0f:-1.0f;

  // Preserve gravity; remove only sensor offset.
  accelXBiasG=mx;
  accelYBiasG=my;
  accelZBiasG=mz-gzExpected;

  gyroXBiasDps=gx/n;
  gyroYBiasDps=gy/n;
  gyroZBiasDps=gz/n;

  float cx=mx-accelXBiasG;
  float cy=my-accelYBiasG;
  float cz=mz-accelZBiasG;

  float pitch=atan2f(cx,sqrtf(cy*cy+cz*cz))*180.0f/PI;
  float roll=atan2f(-cy,sqrtf(cx*cx+cz*cz))*180.0f/PI;

  kalmanSettings.rollOffsetDeg=roll;
  kalmanSettings.pitchOffsetDeg=pitch;
  saveKalmanSettings();

  Serial.println("=================================");
  Serial.println("MPU CALIBRATION COMPLETE");
  Serial.printf("Accel bias: X=%.5f Y=%.5f Z=%.5f g\n",accelXBiasG,accelYBiasG,accelZBiasG);
  Serial.printf("Gyro bias:  X=%.4f Y=%.4f Z=%.4f dps\n",gyroXBiasDps,gyroYBiasDps,gyroZBiasDps);
  Serial.printf("Mount angle: Roll=%.2f Pitch=%.2f deg\n",roll,pitch);
  Serial.println("=================================");
}

void calibrateMpuBias() {
  const int N=1000;
  double ax=0, ay=0, az=0, gx=0, gy=0, gz=0;

  for(int i=0;i<N;i++){
    ax += (float)mpuRead16(MPU6050_ACCEL_XOUT_H) / ACCEL_SCALE;
    ay += (float)mpuRead16(MPU6050_ACCEL_XOUT_H+2) / ACCEL_SCALE;
    az += (float)mpuRead16(MPU6050_ACCEL_XOUT_H+4) / ACCEL_SCALE;
    gx += (float)mpuRead16(MPU6050_ACCEL_XOUT_H+8) / GYRO_SCALE;
    gy += (float)mpuRead16(MPU6050_ACCEL_XOUT_H+10) / GYRO_SCALE;
    gz += (float)mpuRead16(MPU6050_ACCEL_XOUT_H+12) / GYRO_SCALE;
    delay(3);
  }

  float mx=ax/N, my=ay/N, mz=az/N;
  float gzExpected=(mz>=0.0f)?1.0f:-1.0f;

  accelXBiasG=mx;
  accelYBiasG=my;
  accelZBiasG=mz-gzExpected;

  gyroXBiasDps=gx/N;
  gyroYBiasDps=gy/N;
  gyroZBiasDps=gz/N;

  float cx=mx-accelXBiasG;
  float cy=my-accelYBiasG;
  float cz=mz-accelZBiasG;

  float pitch=atan2f(cx,sqrtf(cy*cy+cz*cz))*180.0f/PI;
  float roll=atan2f(-cy,sqrtf(cx*cx+cz*cz))*180.0f/PI;

  kalmanSettings.rollOffsetDeg=roll;
  kalmanSettings.pitchOffsetDeg=pitch;
  saveKalmanSettings();

  Serial.println("=================================");
  Serial.println("STARTUP MPU CALIBRATION COMPLETE");
  Serial.printf("Accel bias: X=%.5f Y=%.5f Z=%.5f g\n",accelXBiasG,accelYBiasG,accelZBiasG);
  Serial.printf("Gyro bias:  X=%.4f Y=%.4f Z=%.4f dps\n",gyroXBiasDps,gyroYBiasDps,gyroZBiasDps);
  Serial.printf("Mount angle: Roll=%.2f Pitch=%.2f deg\n",roll,pitch);
  Serial.println("=================================");
}

// ---------------- RAW/KALMAN FINAL DISTANCE FIX ----------------
// Raw and Kalman longitudinal distance now use the same physically
// calibrated gravity-compensated forward acceleration.
// RAW = direct filtered acceleration integration.
// KALMAN = responsive 1-D Kalman filtered acceleration integration.
// The attitude Kalman (roll/pitch) is NOT used to calculate longitudinal
// gravity during acceleration.
// Do not derive raw gravity compensation from instantaneous accelerometer
// pitch during acceleration: forward acceleration would look like tilt.
static float rawMountRollDeg=0.0f;
static float rawMountPitchDeg=0.0f;
static float rawAccelFilteredMps2=0.0f;
static float rawAccelBiasMps2=0.0f;

// Previous tests showed forward encoder distance positive while raw IMU
// longitudinal distance was negative.
const float RAW_IMU_FORWARD_SIGN=1.0f;

void resetRawImuDistanceState(){
  rawAccelFilteredMps2=0.0f;
  rawAccelBiasMps2=0.0f;
}

void integrateRawImuMotion(MotionState &state,float accel,float dt,bool isStill){
  if(dt<=0.0f || dt>0.05f) return;

  if(!isfinite(accel) || fabs(accel)>ACCEL_SANITY_MAX_MPS2) accel=0.0f;

  // Keep more of the short acceleration/deceleration pulse than the old
  // 0.10 filter, which was causing systematic underestimation.
  const float ALPHA=0.25f;
  rawAccelFilteredMps2 =
      rawAccelFilteredMps2*(1.0f-ALPHA)+accel*ALPHA;

  float a=rawAccelFilteredMps2;

  if(isStill){
    rawAccelBiasMps2=rawAccelBiasMps2*0.98f+a*0.02f;
    state.velocityMps=0.0f;
    state.accelMagnitudeMps2=0.0f;
    state.velocityLocked=false;
    rawAccelFilteredMps2=0.0f;
    return;
  }

  a-=rawAccelBiasMps2;

  const float DEAD_BAND=0.035f;
  if(fabs(a)<DEAD_BAND) a=0.0f;

  float v0=state.velocityMps;
  float v1=v0+a*dt;

  if((v0>0.0f && v1<0.0f)||(v0<0.0f && v1>0.0f)){
    v1=0.0f;
    state.velocityLocked=true;
  }

  // Correct kinematic integration: use OLD velocity.
  state.distanceM += v0*dt + 0.5f*a*dt*dt;
  state.velocityMps=v1;
  state.accelMagnitudeMps2=a;
}

// Runs inside imuTask on Core 0. Sensor read + all pure math happens lock-free;
// only the final commit into the shared rawMotion/kalmanMotion structs is
// wrapped in the critical section, since Core 1 (the web server) also reads
// them for /api/status and can reset them via resetMotionEstimates().
void resetDistanceEKF(float initialDistanceM);
void predictDistanceEKF(float accelMps2, float dt);
void updateDistanceEKFWithEncoder(float encoderDistanceM);
float getFusedDistanceM();
float getFusedVelocityMps();
float getFusedAccelBiasMps2();
float getFusedInnovationM();

void updateImuEstimates() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastImuMicros) / 1000000.0f;
  lastImuMicros = nowMicros;

  if (dt <= 0.0f || dt > 0.2f) {
    return;
  }

  int16_t axRaw = mpuRead16(MPU6050_ACCEL_XOUT_H);
  int16_t ayRaw = mpuRead16(MPU6050_ACCEL_XOUT_H + 2);
  int16_t azRaw = mpuRead16(MPU6050_ACCEL_XOUT_H + 4);
  int16_t gxRaw = mpuRead16(MPU6050_ACCEL_XOUT_H + 8);
  int16_t gyRaw = mpuRead16(MPU6050_ACCEL_XOUT_H + 10);
  int16_t gzRaw = mpuRead16(MPU6050_ACCEL_XOUT_H + 12);

  float axG = (float)axRaw / ACCEL_SCALE - accelXBiasG;
  float ayG = (float)ayRaw / ACCEL_SCALE - accelYBiasG;
  float azG = (float)azRaw / ACCEL_SCALE - accelZBiasG;

  float gxDps = (float)gxRaw / GYRO_SCALE - gyroXBiasDps;
  float gyDps = (float)gyRaw / GYRO_SCALE - gyroYBiasDps;
  float gzDps = (float)gzRaw / GYRO_SCALE - gyroZBiasDps;

  // Total sensed accel magnitude, computed once and reused below both to
  // gate the Kalman correction (accelTrustworthy) and to drive the
  // coast-down jitter metric. At true rest this reads ~GRAVITY regardless of
  // orientation; anything else means real linear acceleration is present.
  float rawAccelMag = vectorMagnitude(axG * GRAVITY, ayG * GRAVITY, azG * GRAVITY);
  bool accelTrustworthy = fabs(rawAccelMag - GRAVITY) < ACCEL_TRUST_MARGIN;

  // Step 1 orientation input (theta = pitch, phi = roll). Sign convention is
  // chosen so that, at rest, a_raw_x = g*sin(theta) and
  // a_raw_y = -g*sin(phi)*cos(theta) -- i.e. it matches
  // computeGravityCompensatedAccel()'s a_pure formulas exactly. If roll/pitch
  // reads backwards on your specific mount, flip the sign here to match.
  float rawPitchAcc = atan2(axG, sqrt(ayG * ayG + azG * azG)) * 180.0f / PI;
  float rawRollAcc = atan2(-ayG, sqrt(axG * axG + azG * azG)) * 180.0f / PI;

  float filteredRollInput = rawRollAcc - kalmanSettings.rollOffsetDeg;
  float filteredPitchInput = rawPitchAcc - kalmanSettings.pitchOffsetDeg;

  // "Commanded to drive" is not the same as "actually moving" -- wheels can
  // spin uselessly against an obstacle. autoRun/manualDrive are the sustained
  // power states worth slip-checking; the brief reverse jerk is too short for
  // a 1-second tick-count comparison to mean anything.
  bool drivingUnderPower = autoRunActive || manualDriveActive;
  unsigned long nowMs = millis();

  if (drivingUnderPower) {
    if (nowMs - lastSlipCheckMs >= SLIP_CHECK_INTERVAL_MS) {
      noInterrupts();
      long leftNow = leftEncoderTicks;
      long rightNow = rightEncoderTicks;
      interrupts();
      long leftDelta = labs(leftNow - slipCheckLeftTicksSnapshot);
      long rightDelta = labs(rightNow - slipCheckRightTicksSnapshot);
      slipWarning = (leftDelta < SLIP_TICK_THRESHOLD && rightDelta < SLIP_TICK_THRESHOLD);
      slipCheckLeftTicksSnapshot = leftNow;
      slipCheckRightTicksSnapshot = rightNow;
      lastSlipCheckMs = nowMs;
    }
  } else {
    slipWarning = false;
    noInterrupts();
    slipCheckLeftTicksSnapshot = leftEncoderTicks;
    slipCheckRightTicksSnapshot = rightEncoderTicks;
    interrupts();
    lastSlipCheckMs = nowMs;
  }

  float gyroMag = fabs(gxDps) + fabs(gyDps) + fabs(gzDps);
  // Gyro-quiet + not driving means the accelerometer's angle reading is
  // trustworthy right now (no linear acceleration to confuse it with tilt).
  bool imuStationary =
      !drivingUnderPower &&
      !slipCorrectionActive &&
      gyroMag < kalmanSettings.gyroStillThreshold &&
      fabs(rawAccelMag - GRAVITY) < 0.35f;

  // Snapshot encoder ticks BEFORE entering motionMux. The encoder helper
  // disables interrupts internally and must never be called from inside
  // this critical section.
  long ekfLeftTicks = 0;
  long ekfRightTicks = 0;
  float ekfEncoderDistance =
      readAverageEncoderDistanceM(ekfLeftTicks, ekfRightTicks);

  portENTER_CRITICAL(&motionMux);

  rawMotion.rollDeg = filteredRollInput;
  rawMotion.pitchDeg = filteredPitchInput;
  rawMotion.yawDeg += gzDps * dt;

  float rawLinearX = 0.0f;
  float rawLinearY = 0.0f;
  float rawLinearZ = 0.0f;
  // RAW DISTANCE: fixed calibrated mounting angle prevents forward
  // acceleration from being interpreted as a pitch change.
  computeGravityCompensatedAccel(
      axG, ayG, azG,
      rawMountRollDeg, rawMountPitchDeg,
      rawLinearX, rawLinearY, rawLinearZ);

  rawLinearX *= RAW_IMU_FORWARD_SIGN;

  if (imuStationary) {
    // Lock the filter's angle onto the accelerometer instead of letting it
    // drift/converge gradually -- this is what makes the "gravity leak" (and
    // the resulting phantom acceleration reading) collapse to zero the
    // instant the car actually stops.
    snapKalmanAngle(rollKalmanState, filteredRollInput);
    snapKalmanAngle(pitchKalmanState, filteredPitchInput);
    kalmanMotion.rollDeg = filteredRollInput;
    kalmanMotion.pitchDeg = filteredPitchInput;
  } else {
    // Predict-only (skip the accelerometer correction) while under real
    // acceleration -- see kalmanUpdateAxis()'s comment for why.
    kalmanMotion.rollDeg = kalmanUpdateAxis(rollKalmanState, filteredRollInput, gxDps, dt, accelTrustworthy);
    kalmanMotion.pitchDeg = kalmanUpdateAxis(pitchKalmanState, filteredPitchInput, gyDps, dt, accelTrustworthy);
  }
  kalmanMotion.yawDeg += gzDps * dt;

  // Kalman distance does NOT use Kalman roll/pitch for longitudinal
  // gravity compensation. During acceleration, accelerometer pitch is
  // contaminated by the very acceleration we are trying to measure, while
  // gyro-only attitude can drift. That creates false gravity and huge
  // double-integration errors.
  //
  // The raw path already uses calibrated mounting-angle compensation and is
  // matching the encoder. We use that physically-correct longitudinal
  // acceleration as the measurement for a dedicated 1-D acceleration Kalman.
  float kalmanLinearX = 0.0f;
  float kalmanLinearY = 0.0f;
  float kalmanLinearZ = 0.0f;

  // -- Decide isStill using the Kalman (better-filtered) linear accel as the
  // signal, applied to both raw and Kalman integration alike -- the car is
  // either physically at rest or it isn't, regardless of which display path
  // we're computing.

  // Cheap O(1) "shakiness" proxy instead of a literal windowed variance: an
  // exponential moving average of sample-to-sample change in raw accel
  // magnitude (computed earlier as rawAccelMag). High while coasting/
  // vibrating, settles once truly still.
  float instantJitter = fabs(rawAccelMag - lastAccelMagForJitter);
  lastAccelMagForJitter = rawAccelMag;
  accelJitterMetric = (accelJitterMetric * 0.9f) + (instantJitter * 0.1f);

  bool stuckOrSlipping = drivingUnderPower && slipWarning;

  // External-push detection: only meaningful while the motor isn't the one
  // producing the force.
  bool strongPassiveAccel = !drivingUnderPower && !slipCorrectionActive && fabs(kalmanLinearX) > PASSIVE_PUSH_ACCEL_THRESHOLD;
  if (strongPassiveAccel) {
    if (!pushActive) {
      pushActive = true;
      pushStartMs = nowMs;
    }
  } else {
    pushActive = false;
  }
  bool pushConfirmed = pushActive && (nowMs - pushStartMs >= PASSIVE_PUSH_SUSTAIN_MS);

  // Coast-down settle timer: reset any time it's still shaking, so only a
  // *sustained* calm period counts as "really stopped."
  if (accelJitterMetric > COAST_JITTER_THRESHOLD) {
    stillCandidateStartMs = nowMs;
  }
  bool settledLongEnough = (nowMs - stillCandidateStartMs) >= COAST_STILL_CONFIRM_MS;

  bool isStill;
  if (slipCorrectionActive) {
    isStill = false;  // the deliberate reverse jerk -- always let it integrate
  } else if (drivingUnderPower && !slipWarning) {
    isStill = false;  // genuinely driving, wheels confirmed turning -- never still
  } else if (stuckOrSlipping) {
    isStill = true;  // wheels spinning against something -- force ZUPT immediately
  } else {
    // Motor fully off: still only once settled AND not mid external-push --
    // this is what preserves coast-down/slide distance and lets a hand-push
    // register, instead of a hard cutoff the instant PWM drops to 0.
    isStill = settledLongEnough && !pushConfirmed;
  }

  integrateRawImuMotion(rawMotion, rawLinearX, dt, isStill);

  // ================= ENCODER + IMU EKF =================
  // Raw IMU acceleration is the prediction.
  // Encoder travelled distance is the measurement.
  // The encoder snapshot was taken before motionMux was entered.
  predictDistanceEKF(rawLinearX, dt);
  updateDistanceEKFWithEncoder(ekfEncoderDistance);

  // The attitude Kalman remains for Roll/Pitch/Yaw only.
  // No Kalman distance integration is used anymore.

  // Take the synchronized logger snapshot while the existing motion state is
  // locked, but DO NOT enter any logger critical section or filesystem code
  // while motionMux is held. The logger itself is serviced by Core 1 loop().
  long loggerLeftTicks = leftEncoderTicks;
  long loggerRightTicks = rightEncoderTicks;
  float loggerRoll = rawMotion.rollDeg;
  float loggerPitch = rawMotion.pitchDeg;
  float loggerYaw = rawMotion.yawDeg;
  float loggerRawDistance = rawMotion.distanceM;
  float loggerRawVelocity = rawMotion.velocityMps;
  float loggerRawAccel = rawMotion.accelMagnitudeMps2;
  float loggerEkfDistance = getFusedDistanceM();
  float loggerEkfVelocity = getFusedVelocityMps();
  float loggerEkfBias = getFusedAccelBiasMps2();

  portEXIT_CRITICAL(&motionMux);

  // Logger is now completely outside motionMux. It only performs a fixed-size
  // RAM copy into an SPSC ring; no flash, LittleFS, String, or filesystem call.
  experimentLoggerSample(
    (uint64_t)nowMicros,
    (int32_t)loggerLeftTicks,
    (int32_t)loggerRightTicks,
    axG, ayG, azG,
    gxDps, gyDps, gzDps,
    loggerRoll,
    loggerPitch,
    loggerYaw,
    loggerEkfDistance,
    loggerEkfVelocity,
    loggerEkfBias,
    loggerRawDistance,
    loggerRawVelocity,
    loggerRawAccel,
    isStill
  );

  (void)rawLinearY;
  (void)rawLinearZ;
  (void)kalmanLinearY;
  (void)kalmanLinearZ;
}

// ===== END MPUMotion.ino =====

// ===== BEGIN MotorControl.ino =====

// Shared declarations for the split Distance project.
void setLeftMotor(int speedValue) {
  speedValue = constrain(speedValue, -MAX_PWM, MAX_PWM);

  if (speedValue > 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, speedValue);
  } else if (speedValue < 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    ledcWrite(ENA, -speedValue);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    ledcWrite(ENA, 0);
  }
}

void setRightMotor(int speedValue) {
  speedValue = constrain(speedValue, -MAX_PWM, MAX_PWM);

  if (speedValue > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, speedValue);
  } else if (speedValue < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    ledcWrite(ENB, -speedValue);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    ledcWrite(ENB, 0);
  }
}

void stopMotors() {
  setLeftMotor(0);
  setRightMotor(0);
}

void driveForward() {
  setLeftMotor(DRIVE_PWM + leftMotorTrim);
  setRightMotor(DRIVE_PWM + rightMotorTrim);
}

// ===== END MotorControl.ino =====

// ===== BEGIN WebServerRoutes.ino =====

// Shared declarations for the split Distance project.
#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>

extern WebServer server;
extern const char* WIFI_SSID;
extern const char* WIFI_PASSWORD;
extern const char* AP_NAME;
extern float targetDistanceM;
extern bool autoRunActive;
extern bool slipCorrectionActive;
extern bool calibrationInProgress;
extern volatile bool calibrationRequested;
extern volatile int calibrationRequestedSeconds;
extern bool slipWarning;
extern int leftMotorTrim;
extern int rightMotorTrim;
extern int reverseSlipPwm;
extern int reverseSlipMs;
extern unsigned long motionStartMillis;
extern unsigned long slipCorrectionStartMillis;
extern unsigned long calibrationEndMillis;
extern int calibrationDurationSec;
extern MotionState rawMotion;
extern MotionState kalmanMotion;
float getFusedDistanceM();
float getFusedVelocityMps();
float getFusedAccelBiasMps2();
float getFusedInnovationM();
extern KalmanSettings kalmanSettings;
extern portMUX_TYPE motionMux;

float readAverageEncoderDistanceM(long &leftTicksOut, long &rightTicksOut);
String buildKalmanSettingsJson();
void beginForwardOneMeterRun();
void beginZuptRun();
void stopZuptRun();
void serviceZuptRun();
String buildZuptStatusJson();
void handleZuptStart();
void handleZuptStop();
void handleZuptStatus();

void beginZuptTerritoryRun();
void stopZuptTerritoryRun();
void serviceZuptTerritoryRun();
String buildZuptTerritoryStatusJson();
void handleZuptTerritoryStart();
void handleZuptTerritoryStop();
void handleZuptTerritoryStatus();
void startZuptTerritoryTurn();
float getKalmanYawDegSnapshot();

void stopAutoRun();
void resetMotionEstimates();
void driveManualForward();
void driveManualBackward();
void driveManualLeft();
void driveManualRight();
void driveManualStop();
String buildLoggerStatusJson();
String buildLoggerLiveJson();
String buildLoggerRunListJson();
void handleLoggerStart();
void handleLoggerStop();
void handleLoggerStatus();
void handleLoggerFormatStorage();
void handleLoggerLive();
void handleLoggerList();
void handleLoggerDownload();
void handleLoggerDelete();
void handleLoggerMark();

String buildJsonStatus() {
  long leftTicks = 0;
  long rightTicks = 0;
  float encoderDistance = readAverageEncoderDistanceM(leftTicks, rightTicks);
  IPAddress currentIp = (WiFi.getMode() == WIFI_AP) ? WiFi.softAPIP() : WiFi.localIP();
  String currentSsid = (WiFi.getMode() == WIFI_AP) ? AP_NAME : WIFI_SSID;

  // Snapshot under lock so the IMU task (Core 0) can't hand us a torn read
  // mid-update; the JSON string building below happens outside the lock.
  MotionState rawMotionCopy;
  MotionState kalmanMotionCopy;
  portENTER_CRITICAL(&motionMux);
  rawMotionCopy = rawMotion;
  kalmanMotionCopy = kalmanMotion;
  portEXIT_CRITICAL(&motionMux);

  String json = "{";
  json += "\"running\":" + String(autoRunActive ? "true" : "false") + ",";
  json += "\"wifiMode\":\"" + String(WiFi.getMode() == WIFI_AP ? "AP" : "STA") + "\",";
  json += "\"ip\":\"" + currentIp.toString() + "\",";
  json += "\"ssid\":\"" + currentSsid + "\",";
  json += "\"leftTicks\":" + String(leftTicks) + ",";
  json += "\"rightTicks\":" + String(rightTicks) + ",";
  json += "\"encoderDistanceM\":" + String(encoderDistance, 3) + ",";
  json += "\"targetDistanceM\":" + String(targetDistanceM, 3) + ",";
  json += "\"leftMotorTrim\":" + String(leftMotorTrim) + ",";
  json += "\"rightMotorTrim\":" + String(rightMotorTrim) + ",";
  json += "\"reverseSlipPwm\":" + String(reverseSlipPwm) + ",";
  json += "\"reverseSlipMs\":" + String(reverseSlipMs) + ",";
  json += "\"slipWarning\":" + String(slipWarning ? "true" : "false") + ",";
  json += "\"slipCorrectionActive\":" + String(slipCorrectionActive ? "true" : "false") + ",";
  json += "\"calibrationInProgress\":" + String(calibrationInProgress ? "true" : "false") + ",";
  json += "\"calibrationSecondsRemaining\":" + String(calibrationInProgress ? (int)((calibrationEndMillis - millis()) / 1000UL) : 0) + ",";
  json += "\"rawRollDeg\":" + String(rawMotionCopy.rollDeg, 2) + ",";
  json += "\"rawPitchDeg\":" + String(rawMotionCopy.pitchDeg, 2) + ",";
  json += "\"rawYawDeg\":" + String(rawMotionCopy.yawDeg, 2) + ",";
  json += "\"rawVelocityMps\":" + String(rawMotionCopy.velocityMps, 3) + ",";
  json += "\"encoderDistanceM\":" + String(encoderDistance, 6) + ",";
  json += "\"rawDistanceM\":" + String(rawMotionCopy.distanceM, 3) + ",";
  json += "\"rawAccelMps2\":" + String(rawMotionCopy.accelMagnitudeMps2, 3) + ",";
  json += "\"kalmanRollDeg\":" + String(kalmanMotionCopy.rollDeg, 2) + ",";
  json += "\"kalmanPitchDeg\":" + String(kalmanMotionCopy.pitchDeg, 2) + ",";
  json += "\"kalmanYawDeg\":" + String(kalmanMotionCopy.yawDeg, 2) + ",";
  json += "\"fusedDistanceM\":" + String(getFusedDistanceM(), 6) + ",";
  json += "\"fusedEncoderDifferenceM\":" +
          String(getFusedDistanceM() - encoderDistance, 6) + ",";
  json += "\"fusedVelocityMps\":" + String(getFusedVelocityMps(), 3) + ",";
  json += "\"fusedAccelBiasMps2\":" + String(getFusedAccelBiasMps2(), 3) + ",";
  json += "\"fusedInnovationM\":" + String(getFusedInnovationM(), 3) + ",";
  json += "\"motionTimeMs\":" + String(autoRunActive ? (millis() - motionStartMillis) : 0) + ",";
  json += "\"qAngle\":" + String(kalmanSettings.qAngle, 4) + ",";
  json += "\"qBias\":" + String(kalmanSettings.qBias, 4) + ",";
  json += "\"rMeasure\":" + String(kalmanSettings.rMeasure, 4) + ",";
  json += "\"rollOffsetDeg\":" + String(kalmanSettings.rollOffsetDeg, 3) + ",";
  json += "\"pitchOffsetDeg\":" + String(kalmanSettings.pitchOffsetDeg, 3) + ",";
  json += "\"stillAccelThreshold\":" + String(kalmanSettings.stillAccelThreshold, 3) + ",";
  json += "\"stillVelocityThreshold\":" + String(kalmanSettings.stillVelocityThreshold, 3) + ",";
  json += "\"velocityDecay\":" + String(kalmanSettings.velocityDecay, 3);
  json += "}";
  return json;
}

void handleStatus() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buildJsonStatus());
}

void handleKalmanSettingsGet() {
  server.send(200, "application/json", buildKalmanSettingsJson());
}

void handleKalmanSettings() {
  if (server.hasArg("qAngle")) {
    kalmanSettings.qAngle = server.arg("qAngle").toFloat();
  }
  if (server.hasArg("qBias")) {
    kalmanSettings.qBias = server.arg("qBias").toFloat();
  }
  if (server.hasArg("rMeasure")) {
    kalmanSettings.rMeasure = server.arg("rMeasure").toFloat();
  }
  if (server.hasArg("rollOffsetDeg")) {
    kalmanSettings.rollOffsetDeg = server.arg("rollOffsetDeg").toFloat();
  }
  if (server.hasArg("pitchOffsetDeg")) {
    kalmanSettings.pitchOffsetDeg = server.arg("pitchOffsetDeg").toFloat();
  }
  if (server.hasArg("stillAccelThreshold")) {
    kalmanSettings.stillAccelThreshold = server.arg("stillAccelThreshold").toFloat();
  }
  if (server.hasArg("stillVelocityThreshold")) {
    kalmanSettings.stillVelocityThreshold = server.arg("stillVelocityThreshold").toFloat();
  }
  if (server.hasArg("velocityDecay")) {
    kalmanSettings.velocityDecay = server.arg("velocityDecay").toFloat();
  }
  if (server.hasArg("gyroStillThreshold")) {
    kalmanSettings.gyroStillThreshold = server.arg("gyroStillThreshold").toFloat();
  }
  if (server.hasArg("leftMotorTrim")) {
    leftMotorTrim = server.arg("leftMotorTrim").toInt();
  }
  if (server.hasArg("rightMotorTrim")) {
    rightMotorTrim = server.arg("rightMotorTrim").toInt();
  }
  if (server.hasArg("reverseSlipPwm")) {
    reverseSlipPwm = server.arg("reverseSlipPwm").toInt();
  }
  if (server.hasArg("reverseSlipMs")) {
    reverseSlipMs = server.arg("reverseSlipMs").toInt();
  }

  saveKalmanSettings();
  server.send(200, "application/json", buildKalmanSettingsJson());
}

void handleStart() {
  float requestedDistance = 1.0f;
  if (server.hasArg("distance")) {
    requestedDistance = server.arg("distance").toFloat();
  }
  beginForwardRun(requestedDistance);
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"started\",\"distance\":" + String(requestedDistance, 3) + "}");
}

void handleStop() {
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  else if (zuptRunActive) stopZuptRun();
  else stopAutoRun();
  server.send(200, "application/json", "{\"ok\":true,\"message\":\"stopped\"}");
}

void handleReset() {
  // Reset EVERYTHING related to an experiment/path.
  if (zuptTerritoryActive) stopZuptTerritoryRun();
  else if (zuptRunActive) stopZuptRun();
  else stopAutoRun();

  zuptTerritoryActive = false;
  zuptTerritoryStage = TERRITORY_IDLE;
  zuptTerritorySide = 0;
  zuptTerritoryTurnStartYaw = 0.0f;
  zuptTerritoryTurnStartMillis = 0;
  zuptTerritorySettleStartMillis = 0;

  zuptRunActive = false;
  zuptRunStage = ZUPT_RUN_IDLE;
  zuptCalibrationRequested = false;
  zuptCalibrationCompleted = false;
  calibrationRequested = false;

  resetEncoderTicks();
  resetMotionEstimates();

  server.send(200, "application/json",
              "{\"ok\":true,\"message\":\"all path progress reset\","
              "\"territory_side\":0}");
}

void handleDrive() {
  String dir = server.hasArg("dir") ? server.arg("dir") : "stop";

  if (dir == "forward") {
    driveManualForward();
  } else if (dir == "backward") {
    driveManualBackward();
  } else if (dir == "left") {
    driveManualLeft();
  } else if (dir == "right") {
    driveManualRight();
  } else {
    dir = "stop";
    driveManualStop();
  }

  server.send(200, "application/json", "{\"ok\":true,\"dir\":\"" + dir + "\"}");
}

void handleCalibrate() {
  int duration = 60;
  if (server.hasArg("duration")) {
    duration = server.arg("duration").toInt();
    if (duration <= 0) duration = 60;
  }

  // Actual sampling runs on Core 0 inside imuTask (see loop there) so it
  // never shares the I2C bus with a concurrently running sensor read.
  calibrationDurationSec = duration;
  calibrationRequestedSeconds = duration;
  calibrationRequested = true;

  Serial.printf("Calibrating MPU for %d seconds ...\n", duration);
  String out = "{\"ok\":true,\"message\":\"calibration started\",\"duration\":" + String(duration) + "}";
  server.send(200, "application/json", out);
}

void connectWiFi() {
  Serial.printf("Connecting to SSID '%s'...\n", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long startMillis = millis();
  const unsigned long timeoutMs = 30000; // 30s
  while (WiFi.status() != WL_CONNECTED && millis() - startMillis < timeoutMs) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected to WiFi. IP: ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.println(WiFi.RSSI());
    return;
  }

  Serial.print("WiFi connect failed, status=");
  Serial.println(WiFi.status());
  Serial.println("WiFi STA failed, starting fallback AP.");

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_NAME);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
}

// ===== END WebServerRoutes.ino =====

