// ============================================================================
// Arduino Mega 2560 Sensor Node for ROS 2
// ============================================================================
// Reads:
//   1. One quadrature wheel encoder  (Channel A -> D2, Channel B -> D4)
//   2. One Devantech SRF08 ultrasonic (I2C: SDA -> D20, SCL -> D21, 5V, GND)
//   3. One Pololu MinIMU-9 v5 IMU     (I2C: SDA -> D20, SCL -> D21, VIN -> 5V, GND)
//
// Required Arduino Library:
//   - "LSM6" by Pololu (install via Arduino IDE -> Sketch -> Include Library -> Manage Libraries)
//
// Sends one CSV line over USB Serial every 70 ms (~14 Hz) at 115200 baud:
//   t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad (IMU fields are nan if IMU failed)
// Gyro Z is integrated at 100 Hz (every 10 ms) into cumulative yaw_rad.
// ============================================================================

#include <Wire.h>
#include <LSM6.h>

// --- Pin definitions ---
const int ENCODER_PIN_A = 2;   // Hardware interrupt pin INT4 on Arduino Mega 2560
const int ENCODER_PIN_B = 4;   // Direction pin for quadrature encoder

// --- Devantech SRF08 Ultrasonic (I2C) ---
// Default 8-bit address in SRF08 datasheet is 0xE0 -> 7-bit Arduino Wire address is 0x70
const uint8_t SRF08_ADDR = 0x70;
const uint8_t SRF08_CMD_REG = 0x00;
const uint8_t SRF08_RANGE_REG = 0x02;
const uint8_t SRF08_CMD_CM = 0x51;  // Start ranging in centimeters

// --- Pololu LSM6 IMU object ---
LSM6 imu;
bool imuReady = false;

// Stationary gyro bias offsets (measured automatically in setup() while still)
float gyroBiasX = 0.0;
float gyroBiasY = 0.0;
float gyroBiasZ = 0.0;

// Conversion factors from LSM6 enableDefault() raw values to SI units:
//   Accelerometer default (+/-2g):      0.061 mg/LSB  -> m/s^2
//   Gyroscope default (+/-245 deg/s):   8.75 mdps/LSB -> rad/s
const float GRAVITY_M_S2 = 9.80665;
const float ACCEL_RAW_TO_M_S2 = 0.000061 * GRAVITY_M_S2;
const float GYRO_RAW_TO_RAD_S = 0.00875 * DEG_TO_RAD;  // DEG_TO_RAD is built into Arduino

// --- Timing ---
// Gyro is integrated at 100 Hz (10 ms, matching LSM6DS33's 104 Hz default ODR).
// Full packet + SRF08 ultrasonic cycle runs every 70 ms (> 65 ms SRF08 ranging time).
const unsigned long GYRO_INTERVAL_MS    = 10;
const unsigned long PUBLISH_INTERVAL_MS = 70;
unsigned long lastGyroTimeMs    = 0;
unsigned long lastPublishTimeMs = 0;
float integratedYawRad          = 0.0;  // Cumulative heading angle [rad]

// --- Encoder tick counter (volatile because it changes inside an interrupt) ---
volatile long encoderTicks = 0;

// ============================================================================
// Interrupt Service Routine (ISR): runs every time Encoder Channel A rises
// ============================================================================
void onEncoderPulse() {
  if (digitalRead(ENCODER_PIN_B) == HIGH) encoderTicks++;
  else encoderTicks--;
}

// ============================================================================
// SRF08 Helpers: trigger a new measurement, and read the finished result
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
    return -1.0;  // I2C error
  }

  if (Wire.requestFrom(SRF08_ADDR, (uint8_t)2) != 2) {
    return -1.0;
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte  = Wire.read();
  uint16_t rangeCm = ((uint16_t)highByte << 8) | lowByte;

  if (rangeCm == 0) {
    return -1.0;  // Out of range / no echo (Pi maps this to +inf per REP-117)
  }

  return rangeCm / 100.0;
}

// ============================================================================
// Helper: measure stationary gyro bias over ~1 second (keep robot still!)
// ============================================================================
void calibrateGyroBias() {
  const int NUM_SAMPLES = 200;
  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  delay(100);  // Let gyro output settle after enableDefault()

  for (int i = 0; i < NUM_SAMPLES; i++) {
    imu.readGyro();
    sumX += imu.g.x;
    sumY += imu.g.y;
    sumZ += imu.g.z;
    delay(5);
  }

  gyroBiasX = ((float)sumX / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
  gyroBiasY = ((float)sumY / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
  gyroBiasZ = ((float)sumZ / NUM_SAMPLES) * GYRO_RAW_TO_RAD_S;
}

// ============================================================================
// Arduino setup(): runs once on power-up or reset
// ============================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);  // 3 ms timeout + auto-reset prevents I2C lockup

  // Initialize the Pololu MinIMU-9 v5 (LSM6DS33 at 0x6B)
  if (imu.init()) {
    imu.enableDefault();
    imuReady = true;
    calibrateGyroBias();  // Keep IMU stationary for 1 second on startup
  } else {
    imuReady = false;
  }

  // Set up encoder pins and attach hardware interrupt on Channel A
  pinMode(ENCODER_PIN_A, INPUT_PULLUP);
  pinMode(ENCODER_PIN_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN_A), onEncoderPulse, RISING);

  // Trigger the first SRF08 ping so it is ready 70 ms later
  triggerSrf08();
  lastGyroTimeMs = millis();
  lastPublishTimeMs = millis();
}

// ============================================================================
// Arduino loop(): runs continuously
// ============================================================================
void loop() {
  unsigned long currentTimeMs = millis();

  // 1. High-rate gyro integration (100 Hz / every 10 ms), decoupled from SRF08
  if (imuReady && (currentTimeMs - lastGyroTimeMs >= GYRO_INTERVAL_MS)) {
    float dtSec = (currentTimeMs - lastGyroTimeMs) / 1000.0;
    lastGyroTimeMs = currentTimeMs;
    imu.readGyro();
    float gz = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
    integratedYawRad += gz * dtSec;
  }

  // 2. Publish full sensor frame + re-trigger SRF08 every 70 ms (~14 Hz)
  if (currentTimeMs - lastPublishTimeMs < PUBLISH_INTERVAL_MS) {
    return;
  }
  lastPublishTimeMs = currentTimeMs;

  // Safely copy the volatile encoder tick count while interrupts are paused
  noInterrupts();
  long currentEncoderTicks = encoderTicks;
  interrupts();

  // Read IMU values in SI units (leave as NAN if IMU failed to initialize)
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

  // Read the SRF08 ping triggered 70 ms ago, then start the next ping (zero blocking!)
  float ultrasonicMeters = readSrf08Meters();
  triggerSrf08();

  // Send 10 values: t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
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
