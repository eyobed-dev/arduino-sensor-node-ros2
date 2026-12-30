// ============================================================================
// Arduino Mega 2560 Sensor Node for ROS 2
// ============================================================================
// Hardware:
//   1. Nexus Robot 16002 encoder      (Ch A -> D2 [INT4], Ch B -> D4)
//   2. Devantech SRF08 ultrasonic     (I2C 0x70: SDA/SCL near AREF, 5V, GND)
//   3. Pololu MinIMU-9 v5 (LSM6DS33)  (I2C 0x6B: D20 SDA, D21 SCL, 5V, GND)
//
// Required Arduino Library:
//   - "LSM6" by Pololu (Arduino IDE -> Library Manager)
//
// Serial output every 70 ms (~14.3 Hz) at 115200 baud:
//   t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
//   - dist_m: distance [m], -1.0 if valid ping got no echo, NAN on I2C fault
//   - IMU fields & yaw_rad: NAN if IMU failed to initialize
// ============================================================================

#include <Wire.h>
#include <LSM6.h>

// --- Pin definitions ---
const int ENCODER_PIN_A = 2;   // Hardware interrupt pin INT4 on Arduino Mega 2560
const int ENCODER_PIN_B = 4;   // Quadrature direction pin

// --- Devantech SRF08 Ultrasonic (I2C) ---
// Datasheet 8-bit address 0xE0 -> 7-bit Arduino Wire address 0x70
const uint8_t SRF08_ADDR      = 0x70;
const uint8_t SRF08_CMD_REG   = 0x00;
const uint8_t SRF08_RANGE_REG = 0x02;
const uint8_t SRF08_CMD_CM    = 0x51;  // Ranging mode: result in centimeters

// --- Pololu LSM6 IMU ---
LSM6 imu;
bool imuReady = false;

// Stationary gyro bias offsets (measured in setup() while board is still)
float gyroBiasX = 0.0;
float gyroBiasY = 0.0;
float gyroBiasZ = 0.0;

// LSM6 enableDefault() sensitivities: +/-2g (0.061 mg/LSB), +/-245 dps (8.75 mdps/LSB)
const float GRAVITY_M_S2      = 9.80665;
const float ACCEL_RAW_TO_M_S2 = 0.000061 * GRAVITY_M_S2;
const float GYRO_RAW_TO_RAD_S = 0.00875 * DEG_TO_RAD;

// --- Dual-rate loop timing ---
// Gyro integrated at 100 Hz (10 ms, matching LSM6DS33's 104 Hz default ODR).
// SRF08 + full CSV frame run every 70 ms (> 65 ms SRF08 acoustic settle time).
const unsigned long GYRO_INTERVAL_MS    = 10;
const unsigned long PUBLISH_INTERVAL_MS = 70;
unsigned long lastGyroTimeMs    = 0;
unsigned long lastPublishTimeMs = 0;
float integratedYawRad          = 0.0;  // Cumulative gyro Z angle [rad]

// --- Encoder tick counter (volatile: updated inside ISR) ---
volatile long encoderTicks = 0;

void onEncoderPulse() {
  if (digitalRead(ENCODER_PIN_B) == HIGH) encoderTicks++;
  else encoderTicks--;
}

// ============================================================================
// SRF08 I2C helpers
// Avoids pulseIn() echo-wait blocking by triggering on cycle k and reading on k+1.
// Returns: distance [m], -1.0 if valid ACK but no echo (0 cm), NAN on I2C fault.
// ============================================================================
void triggerSrf08() {
  Wire.beginTransmission(SRF08_ADDR);
  Wire.write(SRF08_CMD_REG);
  Wire.write(SRF08_CMD_CM);
  Wire.endTransmission();
}

float readSrf08Meters() {
  Wire.beginTransmission(SRF08_ADDR);
  Wire.write(SRF08_RANGE_REG);
  if (Wire.endTransmission(false) != 0) {
    return NAN;  // I2C NACK / unplugged sensor (Pi publishes REP-117 NaN)
  }

  if (Wire.requestFrom(SRF08_ADDR, (uint8_t)2) != 2) {
    return NAN;  // Incomplete I2C read
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte  = Wire.read();
  uint16_t rangeCm = ((uint16_t)highByte << 8) | lowByte;

  if (rangeCm == 0) {
    return -1.0;  // Sensor healthy, no echo within 6 m (Pi publishes REP-117 +inf)
  }

  return rangeCm / 100.0;
}

// ============================================================================
// Stationary gyro bias calibration (100 samples x 10 ms = ~1 s at ~100 Hz)
// Matches LSM6DS33's 104 Hz ODR so each sample is fresh (no duplicates).
// Keep the IMU stationary on startup/reset!
// ============================================================================
void calibrateGyroBias() {
  const int NUM_SAMPLES = 100;
  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  delay(100);  // Let gyro output settle after enableDefault()

  for (int i = 0; i < NUM_SAMPLES; i++) {
    imu.readGyro();
    sumX += imu.g.x;
    sumY += imu.g.y;
    sumZ += imu.g.z;
    delay(10);
  }

  gyroBiasX = ((float)sumX / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
  gyroBiasY = ((float)sumY / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
  gyroBiasZ = ((float)sumZ / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // 3 ms timeout + auto-reset prevents I2C lockup

  if (imu.init()) {
    imu.enableDefault();
    imuReady = true;
    calibrateGyroBias();
  } else {
    imuReady = false;
  }

  pinMode(ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER_PIN_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), onEncoderPulse, RISING);

  triggerSrf08();
  lastGyroTimeMs    = millis();
  lastPublishTimeMs = millis();
}

void loop() {
  unsigned long currentTimeMs = millis();

  // 1. High-rate gyro integration (100 Hz), decoupled from 70 ms SRF08 cycle
  if (imuReady && (currentTimeMs - lastGyroTimeMs >= GYRO_INTERVAL_MS)) {
    float dtSec = (currentTimeMs - lastGyroTimeMs) / 1000.0;
    lastGyroTimeMs = currentTimeMs;
    imu.readGyro();
    float gz = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
    integratedYawRad += gz * dtSec;
  }

  // 2. Publish full sensor frame + re-trigger SRF08 every 70 ms (~14.3 Hz)
  if (currentTimeMs - lastPublishTimeMs < PUBLISH_INTERVAL_MS) {
    return;
  }
  lastPublishTimeMs = currentTimeMs;

  // Atomic copy of volatile 32-bit encoder counter
  noInterrupts();
  long currentEncoderTicks = encoderTicks;
  interrupts();

  float accelX = NAN, accelY = NAN, accelZ = NAN;
  float gyroX  = NAN, gyroY  = NAN, gyroZ  = NAN;
  float yawOut = NAN;

  if (imuReady) {
    imu.read();
    accelX = imu.a.x * ACCEL_RAW_TO_M_S2;
    accelY = imu.a.y * ACCEL_RAW_TO_M_S2;
    accelZ = imu.a.z * ACCEL_RAW_TO_M_S2;
    gyroX  = (imu.g.x * GYRO_RAW_TO_RAD_S) - gyroBiasX;
    gyroY  = (imu.g.y * GYRO_RAW_TO_RAD_S) - gyroBiasY;
    gyroZ  = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
    yawOut = integratedYawRad;
  }

  // Read SRF08 result from ping triggered 70 ms ago, then start the next ping
  float ultrasonicMeters = readSrf08Meters();
  triggerSrf08();

  // Emit 10-field CSV: t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
  Serial.print(currentTimeMs);
  Serial.print(",");
  Serial.print(currentEncoderTicks);
  Serial.print(",");
  Serial.print(ultrasonicMeters, 3);
  Serial.print(",");
  Serial.print(accelX, 3);
  Serial.print(",");
  Serial.print(accelY, 3);
  Serial.print(",");
  Serial.print(accelZ, 3);
  Serial.print(",");
  Serial.print(gyroX, 4);
  Serial.print(",");
  Serial.print(gyroY, 4);
  Serial.print(",");
  Serial.print(gyroZ, 4);
  Serial.print(",");
  Serial.println(yawOut, 5);
}
