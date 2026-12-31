// File:    sensor_node.ino
// Project: Arduino Sensor Node for ROS 2 (ROBa, FIT BUT)
// Authors: Eyobed Awel Nuri, Adar Otineo, Kapembwa Mupundu
// Brief:   Calibrates the IMU at startup, then reads the encoder, gyro and
//          SRF08 ultrasonic sensor before sending a CSV line every 70 ms.
//
// CSV format (115200 baud):
//   t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad

#include <Wire.h>
#include <LSM6.h>

const int ENCODER_PIN_A = 2;  // INT4 on Mega 2560
const int ENCODER_PIN_B = 4;  // quadrature direction

// The SRF08 uses 7-bit I2C address 0x70 (listed as 0xE0 in the datasheet).
const uint8_t SRF08_ADDR      = 0x70;
const uint8_t SRF08_CMD_REG   = 0x00;
const uint8_t SRF08_RANGE_REG = 0x02;
const uint8_t SRF08_CMD_CM    = 0x51;  // ranging result in cm

LSM6 imu;
bool imuReady = false;

float gyroBiasX = 0.0;
float gyroBiasY = 0.0;
float gyroBiasZ = 0.0;

// Convert default LSM6 readings (+/-2g, +/-245 dps) into SI units.
const float GRAVITY_M_S2      = 9.80665;
const float ACCEL_RAW_TO_M_S2 = 0.000061 * GRAVITY_M_S2;  // m/s^2 per LSB
const float GYRO_RAW_TO_RAD_S = 0.00875 * DEG_TO_RAD;     // rad/s per LSB

const unsigned long GYRO_INTERVAL_MS    = 10;  // 100 Hz gyro loop
const unsigned long PUBLISH_INTERVAL_MS = 70;  // >65 ms SRF08 cycle
unsigned long lastGyroTimeMs    = 0;
unsigned long lastPublishTimeMs = 0;
float integratedYawRad          = 0.0;  // cumulative yaw [rad]

volatile long encoderTicks = 0;

void onEncoderPulse() {
  if (digitalRead(ENCODER_PIN_B) == HIGH) encoderTicks++;
  else encoderTicks--;
}

// Start an SRF08 measurement in centimetres so it is ready on the next 70 ms cycle.
void triggerSrf08() {
  Wire.beginTransmission(SRF08_ADDR);
  Wire.write(SRF08_CMD_REG);
  Wire.write(SRF08_CMD_CM);
  Wire.endTransmission();
}

// Return distance in metres, -1.0 when there is no echo, or NAN on an I2C error.
float readSrf08Meters() {
  Wire.beginTransmission(SRF08_ADDR);
  Wire.write(SRF08_RANGE_REG);
  if (Wire.endTransmission(false) != 0) {
    return NAN;
  }

  if (Wire.requestFrom(SRF08_ADDR, (uint8_t)2) != 2) {
    return NAN;
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte  = Wire.read();
  uint16_t rangeCm = ((uint16_t)highByte << 8) | lowByte;

  if (rangeCm == 0) {
    return -1.0;  // no echo within 6 m
  }

  return rangeCm / 100.0;
}

// Wait 100 ms for the gyro to settle, then average 100 still samples over 1 s.
void calibrateGyroBias() {
  const int NUM_SAMPLES = 100;
  long sumX = 0;
  long sumY = 0;
  long sumZ = 0;

  delay(100);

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
  Wire.setWireTimeout(3000, true);  // 3 ms timeout with auto-reset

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

  // Integrate the Z-axis gyro every 10 ms to track turns between slower serial frames.
  if (imuReady && (currentTimeMs - lastGyroTimeMs >= GYRO_INTERVAL_MS)) {
    float dtSec = (currentTimeMs - lastGyroTimeMs) / 1000.0;
    lastGyroTimeMs = currentTimeMs;
    imu.readGyro();
    float gz = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
    integratedYawRad += gz * dtSec;
  }

  if (currentTimeMs - lastPublishTimeMs < PUBLISH_INTERVAL_MS) {
    return;
  }
  lastPublishTimeMs = currentTimeMs;

  // Pause interrupts briefly while copying the 32-bit encoder counter.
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

  // Read the ping started 70 ms ago, then trigger the next measurement.
  float ultrasonicMeters = readSrf08Meters();
  triggerSrf08();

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
