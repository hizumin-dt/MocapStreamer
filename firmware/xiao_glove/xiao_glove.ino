/*
 * MocapStreamer - Data Glove Firmware for Seeed Studio XIAO nRF52840 Sense
 *
 * Pin mapping (both left and right gloves):
 *   A0 (D0) : Thumb  (親指)
 *   A1 (D1) : Index  (人差し指)
 *   A2 (D2) : Middle (中指)
 *   A3 (D3) : Ring   (薬指)
 *   A4 (D4) : Pinky  (小指)
 *   D6      : Motor driver AIN1 (PWM / digital)
 *   D7      : Motor driver AIN2 (PWM / digital)
 *
 * Output (USB Serial, 115200 baud, ~60Hz, JSON Lines):
 *   {"side":"right","seq":1,"fingers":{"thumb":0.123,"index":0.456,"middle":0.234,"ring":0.012,"pinky":0.000},"raw":[1520,2100,1800,1200,1150],"motor":0}
 *
 * Incoming serial commands (newline-terminated):
 *   o / OPEN          : Calibrate current pose as OPEN (0.0)
 *   b / BENT          : Calibrate current pose as BENT (1.0)
 *   p / PRINT         : Print current calibration values
 *   m <-255..255>     : Drive motor (positive=AIN1, negative=AIN2, 0=stop)
 *   MOTOR <-255..255> : Alias for 'm'
 *   s / STOP          : Coast stop (AIN1=LOW, AIN2=LOW)
 *   BRAKE             : Active brake (AIN1=HIGH, AIN2=HIGH)
 *   h / HELP          : Show command help
 */

#include <Arduino.h>
#include <ArduinoBLE.h>

// Persist finger calibration (calOpen/calBent) across reboots via mbed KVStore flash
#define ENABLE_FLASH_CAL true
#if ENABLE_FLASH_CAL && defined(ARDUINO_ARCH_MBED)
  #include "kvstore_global_api.h"
  #define HAS_MBED_KVSTORE 1
#else
  #define HAS_MBED_KVSTORE 0
#endif

// Set to false only if compiling without the "Seeed Arduino LSM6DS3" library
#define ENABLE_ONBOARD_IMU true
#if ENABLE_ONBOARD_IMU
  #include <Wire.h>
  #include <LSM6DS3.h>
#endif

// ============================================================================
// Hand selection (change this before flashing each glove)
// ============================================================================
//   false -> Right hand ("right" / BLE name: "MocapGlove-R")
//   true  -> Left hand  ("left"  / BLE name: "MocapGlove-L")
#ifndef HAND_IS_LEFT
#define HAND_IS_LEFT false
#endif

#if HAND_IS_LEFT
  static const char*   HAND_SIDE       = "left";
  static const uint8_t HAND_SIDE_ID    = 1;
  static const char*   BLE_DEVICE_NAME = "MocapGlove-L";
  // Set to true if the left glove's motor is mounted in mirror orientation
  static const bool MOTOR_INVERT = false;
#else
  static const char*   HAND_SIDE       = "right";
  static const uint8_t HAND_SIDE_ID    = 0;
  static const char*   BLE_DEVICE_NAME = "MocapGlove-R";
  static const bool MOTOR_INVERT = false;
#endif

// ============================================================================
// BLE GATT Service & Characteristics (27-byte little-endian binary packet)
//   Format: <BB5HBh6h>
//     [0]      uint8   side   (0=right, 1=left)
//     [1]      uint8   seq    (wrapping 0..255)
//     [2..11]  uint16  fingers[5] scaled 0..1000 (thumb,index,middle,ring,pinky)
//     [12]     uint8   flags  (bit0: shot event, bit1: imu_ok)
//     [13..14] int16   motor  (-255..255)
//     [15..20] int16   accel[3] in milli-g (ax, ay, az * 1000)
//     [21..26] int16   gyro[3]  in 0.1 deg/s (gx, gy, gz * 10)
// ============================================================================
static const uint8_t BLE_PACKET_SIZE = 27;
static const uint8_t BLE_FLAG_SHOT   = 0x01;
static const uint8_t BLE_FLAG_IMU_OK = 0x02;

static BLEService gloveService("19b10000-e8f2-537e-4f6c-d104768a1214");
static BLECharacteristic gloveDataChar(
  "19b10001-e8f2-537e-4f6c-d104768a1214",
  BLERead | BLENotify,
  BLE_PACKET_SIZE
);
static BLECharacteristic gloveCmdChar(
  "19b10002-e8f2-537e-4f6c-d104768a1214",
  BLEWrite | BLEWriteWithoutResponse,
  32
);

#if ENABLE_ONBOARD_IMU
  // XIAO nRF52840 Sense onboard IMU (LSM6DS3TR-C) uses internal I2C (0x6A),
  // separate from external A4/A5 pins.
  static LSM6DS3 onboardImu(I2C_MODE, 0x6A);
#endif

// ============================================================================
// Pin definitions
// ============================================================================
static const uint8_t NUM_FINGERS = 5;
static const uint8_t FLEX_PINS[NUM_FINGERS] = { A0, A1, A2, A3, A4 };
static const char* FINGER_NAMES[NUM_FINGERS] = {
  "thumb", "index", "middle", "ring", "pinky"
};

static const uint8_t PIN_MOTOR_AIN1 = D6;
static const uint8_t PIN_MOTOR_AIN2 = D7;

// ============================================================================
// Sampling / Filtering configuration (tuned for low-latency BLE streaming)
// ============================================================================
static const uint32_t SERIAL_BAUD       = 115200;
static const uint32_t SEND_INTERVAL_US  = 8333;    // ~120 Hz (matches 7.5-15ms BLE interval)
static const float    EMA_ALPHA         = 0.50f;   // 0..1 (~8ms time constant at 120Hz)
static const uint8_t  ADC_OVERSAMPLES   = 4;       // Fast oversampling per finger per frame
static const uint16_t BLE_CONN_MIN_ITVL = 0x0006;  // 7.5 ms (units of 1.25 ms)
static const uint16_t BLE_CONN_MAX_ITVL = 0x000C;  // 15.0 ms (units of 1.25 ms)

// Default 12-bit ADC calibration values (0..4095).
// Works whether bending INCREASES or DECREASES the ADC value.
// Tune with the serial commands 'o' (OPEN) and 'b' (BENT), then paste here if desired.
#if HAND_IS_LEFT
  static float calOpen[NUM_FINGERS] = { 399.0f, 423.0f, 380.0f, 385.0f, 356.0f };
  static float calBent[NUM_FINGERS] = { 385.0f, 396.0f, 362.0f, 372.0f, 333.0f };
#else
  static float calOpen[NUM_FINGERS] = { 399.0f, 423.0f, 380.0f, 385.0f, 356.0f };
  static float calBent[NUM_FINGERS] = { 385.0f, 396.0f, 362.0f, 372.0f, 333.0f };
#endif

// ============================================================================
// Gunshot trigger -> Motor recoil pulse configuration
// ============================================================================
static const uint8_t  TRIGGER_FINGER_INDEX  = 1;     // 0:thumb, 1:index, 2:middle, 3:ring, 4:pinky
static const float    TRIGGER_ON_THRESHOLD  = 0.70f; // Fire when bent >= this
static const float    TRIGGER_OFF_THRESHOLD = 0.50f; // Re-arm when released <= this
static const int16_t  SHOT_MOTOR_PWM        = 220;   // -255..255 (change sign to reverse)
static const uint32_t SHOT_PULSE_MS         = 80;    // Recoil pulse duration (ms)
static const uint32_t SHOT_COOLDOWN_MS      = 120;   // Minimum time between shots (ms)

// ============================================================================
// Runtime state
// ============================================================================
static float    filteredRaw[NUM_FINGERS] = { 0.0f };
static float    fingerNorm[NUM_FINGERS]  = { 0.0f };
static bool     filterInitialized        = false;
static bool     autoCalEnabled           = false;
static bool     triggerEnabled           = true;
static bool     triggerLatched           = false;
static bool     pulseActive              = false;
static bool     pendingBleShot           = false;
static bool     bleReady                 = false;
static bool     imuReady                 = false;
static float    imuAccel[3]              = { 0.0f, 0.0f, 0.0f }; // g
static float    imuGyro[3]               = { 0.0f, 0.0f, 0.0f }; // deg/s
static uint32_t pulseEndMs               = 0;
static uint32_t lastShotMs               = 0;
static uint32_t seqNum                   = 0;
static uint32_t lastSendUs               = 0;
static int16_t  currentMotorSpeed        = 0;

static char     cmdBuf[64];
static uint8_t  cmdLen = 0;

// ============================================================================
// Motor control helpers (H-bridge: AIN1 = D6, AIN2 = D7)
// ============================================================================
static void motorStop() {
  digitalWrite(PIN_MOTOR_AIN1, LOW);
  digitalWrite(PIN_MOTOR_AIN2, LOW);
  currentMotorSpeed = 0;
  pulseActive = false;
}

static void motorBrake() {
  digitalWrite(PIN_MOTOR_AIN1, HIGH);
  digitalWrite(PIN_MOTOR_AIN2, HIGH);
  currentMotorSpeed = 0;
  pulseActive = false;
}

static void motorSet(int16_t speed) {
  speed = constrain(speed, -255, 255);
  currentMotorSpeed = speed;

  int16_t applied = MOTOR_INVERT ? -speed : speed;

  if (applied > 0) {
    analogWrite(PIN_MOTOR_AIN1, applied);
    analogWrite(PIN_MOTOR_AIN2, 0);
  } else if (applied < 0) {
    analogWrite(PIN_MOTOR_AIN1, 0);
    analogWrite(PIN_MOTOR_AIN2, -applied);
  } else {
    motorStop();
  }
}

static void triggerShot(int16_t pwm, uint32_t durationMs) {
  uint32_t nowMs = millis();
  motorSet(pwm);
  pulseActive = true;
  pendingBleShot = true;
  pulseEndMs = nowMs + durationMs;
  lastShotMs = nowMs;

  Serial.print("{\"event\":\"shot\",\"side\":\"");
  Serial.print(HAND_SIDE);
  Serial.print("\",\"pwm\":");
  Serial.print(pwm);
  Serial.print(",\"ms\":");
  Serial.print(durationMs);
  Serial.print(",\"index\":");
  Serial.print(fingerNorm[TRIGGER_FINGER_INDEX], 3);
  Serial.println('}');
}

static void updateMotorPulse() {
  if (pulseActive && static_cast<int32_t>(millis() - pulseEndMs) >= 0) {
    motorStop();
  }
}

static void updateTrigger() {
  if (!triggerEnabled || !filterInitialized) {
    return;
  }

  float val = fingerNorm[TRIGGER_FINGER_INDEX];
  if (!triggerLatched) {
    if (val >= TRIGGER_ON_THRESHOLD) {
      uint32_t nowMs = millis();
      if (static_cast<uint32_t>(nowMs - lastShotMs) >= SHOT_COOLDOWN_MS) {
        triggerLatched = true;
        triggerShot(SHOT_MOTOR_PWM, SHOT_PULSE_MS);
      }
    }
  } else if (val <= TRIGGER_OFF_THRESHOLD) {
    triggerLatched = false;
  }
}

// ============================================================================
// Flex sensor helpers
// ============================================================================
static float readFlexOversampled(uint8_t pin) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < ADC_OVERSAMPLES; ++i) {
    sum += analogRead(pin);
  }
  return static_cast<float>(sum) / static_cast<float>(ADC_OVERSAMPLES);
}

static float normalizeFinger(float raw, float openVal, float bentVal) {
  float span = bentVal - openVal;
  if (fabsf(span) < 1.0f) {
    return 0.0f;
  }
  float t = (raw - openVal) / span;
  return constrain(t, 0.0f, 1.0f);
}

static void sampleSensors() {
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    float raw = readFlexOversampled(FLEX_PINS[i]);
    if (!filterInitialized) {
      filteredRaw[i] = raw;
    } else {
      filteredRaw[i] = EMA_ALPHA * raw + (1.0f - EMA_ALPHA) * filteredRaw[i];
    }
    if (autoCalEnabled && filterInitialized) {
      if (calOpen[i] >= calBent[i]) {
        if (filteredRaw[i] > calOpen[i]) calOpen[i] = filteredRaw[i];
        if (filteredRaw[i] < calBent[i]) calBent[i] = filteredRaw[i];
      } else {
        if (filteredRaw[i] < calOpen[i]) calOpen[i] = filteredRaw[i];
        if (filteredRaw[i] > calBent[i]) calBent[i] = filteredRaw[i];
      }
    }
    fingerNorm[i] = normalizeFinger(filteredRaw[i], calOpen[i], calBent[i]);
  }
  filterInitialized = true;
}

// ============================================================================
// Serial command handling
// ============================================================================
static const float    CAL_DEFAULT_OPEN[NUM_FINGERS] = { 399.0f, 423.0f, 380.0f, 385.0f, 356.0f };
static const float    CAL_DEFAULT_BENT[NUM_FINGERS] = { 385.0f, 396.0f, 362.0f, 372.0f, 333.0f };
static const uint32_t CAL_FLASH_MAGIC               = 0x4D474331UL; // "MGC1"
static const char*    CAL_FLASH_KEY                 = "/kv/mocap_glove_cal";

struct FlashCalibrationRecord {
  uint32_t magic;
  float    open[NUM_FINGERS];
  float    bent[NUM_FINGERS];
};

static bool loadCalibrationFromFlash() {
#if HAS_MBED_KVSTORE
  FlashCalibrationRecord rec;
  size_t actualSize = 0;
  int rc = kv_get(CAL_FLASH_KEY, &rec, sizeof(rec), &actualSize);
  if (rc == 0 && actualSize == sizeof(rec) && rec.magic == CAL_FLASH_MAGIC) {
    for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
      calOpen[i] = rec.open[i];
      calBent[i] = rec.bent[i];
    }
    return true;
  }
#endif
  return false;
}

static void saveCalibrationToFlash() {
#if HAS_MBED_KVSTORE
  FlashCalibrationRecord rec;
  rec.magic = CAL_FLASH_MAGIC;
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    rec.open[i] = calOpen[i];
    rec.bent[i] = calBent[i];
  }
  int rc = kv_set(CAL_FLASH_KEY, &rec, sizeof(rec), 0);
  if (rc == 0) {
    Serial.println("{\"event\":\"cal_saved\",\"storage\":\"flash\"}");
  } else {
    Serial.print("{\"event\":\"cal_save_error\",\"rc\":");
    Serial.print(rc);
    Serial.println('}');
  }
#endif
}

static void resetCalibrationToDefault() {
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    calOpen[i] = CAL_DEFAULT_OPEN[i];
    calBent[i] = CAL_DEFAULT_BENT[i];
  }
#if HAS_MBED_KVSTORE
  kv_remove(CAL_FLASH_KEY);
#endif
}

static void printCalibration() {
  Serial.print("{\"event\":\"cal\",\"side\":\"");
  Serial.print(HAND_SIDE);
  Serial.print("\",\"open\":[");
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print(static_cast<int>(lroundf(calOpen[i])));
  }
  Serial.print("],\"bent\":[");
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print(static_cast<int>(lroundf(calBent[i])));
  }
  Serial.println("]}");
}

static void printHelp() {
  Serial.println("# Commands:");
  Serial.println("#   o / OPEN [0..4]   - save all (or one) finger as OPEN (0.0) & store in flash");
  Serial.println("#   b / BENT [0..4]   - save all (or one) finger as BENT (1.0) & store in flash");
  Serial.println("#   RESETCAL          - clear saved flash calibration and restore defaults");
  Serial.println("#   a / AUTO          - toggle per-finger auto-calibration");
  Serial.println("#   p / PRINT         - print calibration values");
  Serial.println("#   t / TRIG          - toggle index-finger shot trigger");
  Serial.println("#   SHOT              - fire one motor recoil pulse");
  Serial.println("#   m <-255..255>     - set motor PWM (0=stop)");
  Serial.println("#   MOTOR <-255..255> - alias for m");
  Serial.println("#   s / STOP          - coast stop (AIN1=LOW, AIN2=LOW)");
  Serial.println("#   BRAKE             - active brake (AIN1=HIGH, AIN2=HIGH)");
  Serial.println("#   h / HELP          - show this help");
}

static void handleCommand(const char* line) {
  // Skip leading spaces
  while (*line == ' ' || *line == '\t') {
    ++line;
  }
  if (*line == '\0') {
    return;
  }

  if (strcasecmp(line, "o") == 0 || strcasecmp(line, "OPEN") == 0) {
    for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
      calOpen[i] = filteredRaw[i];
    }
    saveCalibrationToFlash();
    printCalibration();
    return;
  }

  if ((line[0] == 'o' || line[0] == 'O') && (line[1] == ' ' || line[1] == '\t')) {
    int idx = atoi(line + 2);
    if (idx >= 0 && idx < NUM_FINGERS) {
      calOpen[idx] = filteredRaw[idx];
      saveCalibrationToFlash();
      printCalibration();
      return;
    }
  }

  if (strncasecmp(line, "OPEN ", 5) == 0 || strncasecmp(line, "OPEN\t", 5) == 0) {
    int idx = atoi(line + 5);
    if (idx >= 0 && idx < NUM_FINGERS) {
      calOpen[idx] = filteredRaw[idx];
      saveCalibrationToFlash();
      printCalibration();
      return;
    }
  }

  if (strcasecmp(line, "b") == 0 || strcasecmp(line, "BENT") == 0) {
    for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
      calBent[i] = filteredRaw[i];
    }
    saveCalibrationToFlash();
    printCalibration();
    return;
  }

  if ((line[0] == 'b' || line[0] == 'B') && (line[1] == ' ' || line[1] == '\t')) {
    int idx = atoi(line + 2);
    if (idx >= 0 && idx < NUM_FINGERS) {
      calBent[idx] = filteredRaw[idx];
      saveCalibrationToFlash();
      printCalibration();
      return;
    }
  }

  if (strncasecmp(line, "BENT ", 5) == 0 || strncasecmp(line, "BENT\t", 5) == 0) {
    int idx = atoi(line + 5);
    if (idx >= 0 && idx < NUM_FINGERS) {
      calBent[idx] = filteredRaw[idx];
      saveCalibrationToFlash();
      printCalibration();
      return;
    }
  }

  if (strcasecmp(line, "RESETCAL") == 0) {
    resetCalibrationToDefault();
    Serial.println("{\"event\":\"cal_reset\"}");
    printCalibration();
    return;
  }

  if (strcasecmp(line, "a") == 0 || strcasecmp(line, "AUTO") == 0) {
    autoCalEnabled = !autoCalEnabled;
    if (autoCalEnabled) {
      for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
        // Initialize range around current reading while preserving bend direction
        bool openHigher = (calOpen[i] >= calBent[i]);
        calOpen[i] = filteredRaw[i];
        calBent[i] = openHigher ? (filteredRaw[i] - 1.0f) : (filteredRaw[i] + 1.0f);
      }
    }
    Serial.print("{\"event\":\"auto_cal\",\"enabled\":");
    Serial.print(autoCalEnabled ? "true" : "false");
    Serial.println('}');
    if (!autoCalEnabled) {
      printCalibration();
    }
    return;
  }

  if (strcasecmp(line, "p") == 0 || strcasecmp(line, "PRINT") == 0) {
    printCalibration();
    return;
  }

  if (strcasecmp(line, "s") == 0 || strcasecmp(line, "STOP") == 0) {
    motorStop();
    Serial.println("{\"event\":\"motor\",\"state\":\"stop\",\"value\":0}");
    return;
  }

  if (strcasecmp(line, "BRAKE") == 0) {
    motorBrake();
    Serial.println("{\"event\":\"motor\",\"state\":\"brake\",\"value\":0}");
    return;
  }

  if (strcasecmp(line, "t") == 0 || strcasecmp(line, "TRIG") == 0) {
    triggerEnabled = !triggerEnabled;
    triggerLatched = false;
    Serial.print("{\"event\":\"trigger\",\"enabled\":");
    Serial.print(triggerEnabled ? "true" : "false");
    Serial.println('}');
    return;
  }

  if (strcasecmp(line, "SHOT") == 0) {
    triggerShot(SHOT_MOTOR_PWM, SHOT_PULSE_MS);
    return;
  }

  if (strcasecmp(line, "h") == 0 || strcasecmp(line, "HELP") == 0) {
    printHelp();
    return;
  }

  if ((line[0] == 'm' || line[0] == 'M') && (line[1] == ' ' || line[1] == '\t')) {
    int speed = atoi(line + 2);
    motorSet(static_cast<int16_t>(speed));
    Serial.print("{\"event\":\"motor\",\"value\":");
    Serial.print(currentMotorSpeed);
    Serial.println('}');
    return;
  }

  if (strncasecmp(line, "MOTOR ", 6) == 0 || strncasecmp(line, "MOTOR\t", 6) == 0) {
    int speed = atoi(line + 6);
    motorSet(static_cast<int16_t>(speed));
    Serial.print("{\"event\":\"motor\",\"value\":");
    Serial.print(currentMotorSpeed);
    Serial.println('}');
    return;
  }

  Serial.print("{\"event\":\"error\",\"msg\":\"unknown command: ");
  Serial.print(line);
  Serial.println("\"}");
}

static void pollSerial() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// ============================================================================
// Onboard IMU (LSM6DS3TR-C) helpers
// ============================================================================
static void initImu() {
#if ENABLE_ONBOARD_IMU
  if (onboardImu.begin() == 0) {
    Wire.setClock(400000); // Fast-mode I2C (400 kHz) to reduce IMU readout time
    imuReady = true;
    Serial.println("{\"event\":\"imu_ready\",\"chip\":\"LSM6DS3\"}");
  } else {
    imuReady = false;
    Serial.println("{\"event\":\"imu_error\",\"msg\":\"LSM6DS3.begin() failed\"}");
  }
#else
  imuReady = false;
#endif
}

static void sampleImu() {
#if ENABLE_ONBOARD_IMU
  if (!imuReady) {
    return;
  }
  imuAccel[0] = onboardImu.readFloatAccelX();
  imuAccel[1] = onboardImu.readFloatAccelY();
  imuAccel[2] = onboardImu.readFloatAccelZ();
  imuGyro[0]  = onboardImu.readFloatGyroX();
  imuGyro[1]  = onboardImu.readFloatGyroY();
  imuGyro[2]  = onboardImu.readFloatGyroZ();
#endif
}

// ============================================================================
// JSON packet output
// ============================================================================
static void sendPacket(uint32_t currentSeq) {
  // Never let USB CDC Serial stall the BLE loop when no serial monitor is reading.
  if (!Serial) {
    return;
  }
  if (bleReady && BLE.connected() && Serial.availableForWrite() < 64) {
    return;
  }

  Serial.print("{\"side\":\"");
  Serial.print(HAND_SIDE);
  Serial.print("\",\"seq\":");
  Serial.print(currentSeq);
  Serial.print(",\"fingers\":{");
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print('"');
    Serial.print(FINGER_NAMES[i]);
    Serial.print("\":");
    Serial.print(fingerNorm[i], 3);
  }
  Serial.print("},\"imu\":{\"ok\":");
  Serial.print(imuReady ? "true" : "false");
  Serial.print(",\"ax\":");
  Serial.print(imuAccel[0], 3);
  Serial.print(",\"ay\":");
  Serial.print(imuAccel[1], 3);
  Serial.print(",\"az\":");
  Serial.print(imuAccel[2], 3);
  Serial.print(",\"gx\":");
  Serial.print(imuGyro[0], 1);
  Serial.print(",\"gy\":");
  Serial.print(imuGyro[1], 1);
  Serial.print(",\"gz\":");
  Serial.print(imuGyro[2], 1);
  Serial.print("},\"raw\":[");
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    if (i > 0) Serial.print(',');
    Serial.print(static_cast<int>(lroundf(filteredRaw[i])));
  }
  Serial.print("],\"motor\":");
  Serial.print(currentMotorSpeed);
  Serial.println('}');
}

// ============================================================================
// BLE transport helpers
// ============================================================================
static inline void writeInt16LE(uint8_t* dst, int16_t value) {
  uint16_t u = static_cast<uint16_t>(value);
  dst[0] = static_cast<uint8_t>(u & 0xFF);
  dst[1] = static_cast<uint8_t>((u >> 8) & 0xFF);
}

static inline int16_t clampScaleInt16(float value, float scale) {
  float scaled = constrain(value * scale, -32767.0f, 32767.0f);
  return static_cast<int16_t>(lroundf(scaled));
}

static void initBle() {
  if (!BLE.begin()) {
    Serial.println("{\"event\":\"ble_error\",\"msg\":\"BLE.begin() failed\"}");
    bleReady = false;
    return;
  }

  BLE.setLocalName(BLE_DEVICE_NAME);
  BLE.setDeviceName(BLE_DEVICE_NAME);
  BLE.setConnectionInterval(BLE_CONN_MIN_ITVL, BLE_CONN_MAX_ITVL);
  BLE.setAdvertisedService(gloveService);

  gloveService.addCharacteristic(gloveDataChar);
  gloveService.addCharacteristic(gloveCmdChar);
  BLE.addService(gloveService);

  uint8_t zeroPkt[BLE_PACKET_SIZE] = { 0 };
  gloveDataChar.writeValue(zeroPkt, BLE_PACKET_SIZE);

  BLE.advertise();
  bleReady = true;

  Serial.print("{\"event\":\"ble_ready\",\"name\":\"");
  Serial.print(BLE_DEVICE_NAME);
  Serial.println("\"}");
}

static void pollBleCommands() {
  if (!bleReady || !gloveCmdChar.written()) {
    return;
  }

  char buf[33];
  int len = gloveCmdChar.readValue(reinterpret_cast<uint8_t*>(buf), sizeof(buf) - 1);
  if (len <= 0) {
    return;
  }
  buf[len] = '\0';

  // Trim trailing CR/LF
  while (len > 0 && (buf[len - 1] == '\r' || buf[len - 1] == '\n')) {
    buf[--len] = '\0';
  }
  if (len > 0) {
    handleCommand(buf);
  }
}

static void sendBlePacket(uint32_t currentSeq) {
  if (!bleReady || !BLE.connected() || !gloveDataChar.subscribed()) {
    return;
  }

  uint8_t pkt[BLE_PACKET_SIZE];
  pkt[0] = HAND_SIDE_ID;
  pkt[1] = static_cast<uint8_t>(currentSeq & 0xFF);

  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    uint16_t scaled = static_cast<uint16_t>(lroundf(constrain(fingerNorm[i], 0.0f, 1.0f) * 1000.0f));
    pkt[2 + i * 2] = static_cast<uint8_t>(scaled & 0xFF);
    pkt[3 + i * 2] = static_cast<uint8_t>((scaled >> 8) & 0xFF);
  }

  uint8_t flags = 0;
  if (pendingBleShot) {
    flags |= BLE_FLAG_SHOT;
    pendingBleShot = false;
  }
  if (imuReady) {
    flags |= BLE_FLAG_IMU_OK;
  }
  pkt[12] = flags;

  writeInt16LE(&pkt[13], currentMotorSpeed);
  writeInt16LE(&pkt[15], clampScaleInt16(imuAccel[0], 1000.0f));
  writeInt16LE(&pkt[17], clampScaleInt16(imuAccel[1], 1000.0f));
  writeInt16LE(&pkt[19], clampScaleInt16(imuAccel[2], 1000.0f));
  writeInt16LE(&pkt[21], clampScaleInt16(imuGyro[0], 10.0f));
  writeInt16LE(&pkt[23], clampScaleInt16(imuGyro[1], 10.0f));
  writeInt16LE(&pkt[25], clampScaleInt16(imuGyro[2], 10.0f));

  gloveDataChar.writeValue(pkt, BLE_PACKET_SIZE);
}

// ============================================================================
// Arduino entry points
// ============================================================================
void setup() {
  pinMode(PIN_MOTOR_AIN1, OUTPUT);
  pinMode(PIN_MOTOR_AIN2, OUTPUT);
  motorStop();

  analogReadResolution(12);
  for (uint8_t i = 0; i < NUM_FINGERS; ++i) {
    pinMode(FLEX_PINS[i], INPUT);
  }

  Serial.begin(SERIAL_BAUD);
  uint32_t waitStart = millis();
  while (!Serial && (millis() - waitStart < 1500)) {
    delay(10);
  }

  Serial.print("{\"event\":\"boot\",\"side\":\"");
  Serial.print(HAND_SIDE);
  Serial.println("\",\"pins\":\"A0-A4,AIN1=D6,AIN2=D7\"}");
  if (loadCalibrationFromFlash()) {
    Serial.println("{\"event\":\"cal_loaded\",\"storage\":\"flash\"}");
  }
  printCalibration();

  initImu();
  initBle();

  lastSendUs = micros();
}

void loop() {
  if (bleReady) {
    BLE.poll();
    pollBleCommands();
  }
  pollSerial();
  updateMotorPulse();

  uint32_t nowUs = micros();
  if (static_cast<uint32_t>(nowUs - lastSendUs) >= SEND_INTERVAL_US) {
    lastSendUs = nowUs;
    sampleSensors();
    sampleImu();
    updateTrigger();
    uint32_t frameSeq = seqNum++;
    sendBlePacket(frameSeq);
    sendPacket(frameSeq);
  }
}
