// ============================================================================
// Arduino Mega 2560 Sensor Node for ROS 2
// ============================================================================
// Reads:
//   1. One quadrature wheel encoder  (Channel A -> D2, Channel B -> D4)
//   2. One HC-SR04 ultrasonic sensor (TRIG -> D8, ECHO -> D9)
//   3. One Pololu MinIMU-9 v5 IMU    (SDA -> D20, SCL -> D21, VIN -> 5V, GND -> GND)
//
// Required Arduino Library:
//   - "LSM6" by Pololu (install via Arduino IDE -> Sketch -> Include Library -> Manage Libraries)
//
// Sends one CSV line over USB Serial every 50 ms (20 Hz) at 115200 baud:
//   enc,dist_m,ax,ay,az,gx,gy,gz
// ============================================================================

#include <Wire.h>
#include <LSM6.h>

// --- Pin definitions ---
const int ENCODER_PIN_A = 2;   // Hardware interrupt pin INT0 on Arduino Mega
const int ENCODER_PIN_B = 4;   // Direction pin for quadrature encoder

const int ULTRASONIC_TRIG_PIN = 8;
const int ULTRASONIC_ECHO_PIN = 9;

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
const unsigned long PUBLISH_INTERVAL_MS = 50;  // 50 ms = 20 Hz
unsigned long lastPublishTimeMs = 0;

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
// Helper: measure obstacle distance in meters using the HC-SR04 ultrasonic
// ============================================================================
float readUltrasonicDistanceMeters() {
  // Send a clean 10-microsecond trigger pulse
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  // Measure echo pulse width in microseconds (timeout after 25,000 us ~ 4.3 m)
  unsigned long echoDurationUs = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 25000);

  if (echoDurationUs == 0) {
    // No echo received within timeout -> report max range (4.0 meters)
    return 4.0;
  }

  // Speed of sound is ~0.000343 meters/microsecond; divide by 2 for round trip
  float distanceMeters = (echoDurationUs * 0.000343) / 2.0;
  return distanceMeters;
}

// ============================================================================
// Helper: measure stationary gyro bias over ~1 second (keep robot still!)
// ============================================================================
void calibrateGyroBias() {
  const int NUM_SAMPLES = 200;
  float sumX = 0.0;
  float sumY = 0.0;
  float sumZ = 0.0;

  for (int i = 0; i < NUM_SAMPLES; i = i + 1) {
    imu.read();
    sumX = sumX + (imu.g.x * GYRO_RAW_TO_RAD_S);
    sumY = sumY + (imu.g.y * GYRO_RAW_TO_RAD_S);
    sumZ = sumZ + (imu.g.z * GYRO_RAW_TO_RAD_S);
    delay(5);
  }

  gyroBiasX = sumX / NUM_SAMPLES;
  gyroBiasY = sumY / NUM_SAMPLES;
  gyroBiasZ = sumZ / NUM_SAMPLES;
}

// ============================================================================
// Arduino setup(): runs once on power-up or reset
// ============================================================================
void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Initialize the Pololu MinIMU-9 v5 (LSM6DS33)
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

  // Set up ultrasonic pins
  pinMode(ULTRASONIC_TRIG_PIN, OUTPUT);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  lastPublishTimeMs = millis();
}

// ============================================================================
// Arduino loop(): runs continuously
// ============================================================================
void loop() {
  unsigned long currentTimeMs = millis();
  unsigned long elapsedMs = currentTimeMs - lastPublishTimeMs;

  // Wait until 50 ms have passed since the last packet
  if (elapsedMs < PUBLISH_INTERVAL_MS) {
    return;
  }
  lastPublishTimeMs = currentTimeMs;

  // Safely copy the volatile encoder tick count while interrupts are paused
  noInterrupts();
  long currentEncoderTicks = encoderTicks;
  interrupts();

  // Read ultrasonic distance in meters
  float ultrasonicMeters = readUltrasonicDistanceMeters();

  // Read IMU values in SI units
  float accelX = 0.0;
  float accelY = 0.0;
  float accelZ = 9.81;
  float gyroX  = 0.0;
  float gyroY  = 0.0;
  float gyroZ  = 0.0;

  if (imuReady) {
    imu.read();
    accelX = imu.a.x * ACCEL_RAW_TO_M_S2;
    accelY = imu.a.y * ACCEL_RAW_TO_M_S2;
    accelZ = imu.a.z * ACCEL_RAW_TO_M_S2;
    gyroX  = (imu.g.x * GYRO_RAW_TO_RAD_S) - gyroBiasX;
    gyroY  = (imu.g.y * GYRO_RAW_TO_RAD_S) - gyroBiasY;
    gyroZ  = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
  }

  // Send all 8 values as one comma-separated line to the Raspberry Pi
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
  Serial.println(gyroZ, 4);
}
