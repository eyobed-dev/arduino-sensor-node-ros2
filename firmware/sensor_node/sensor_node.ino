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
// Sends one CSV line over USB Serial every 70 ms (~14 Hz) at 115200 baud:
//   t_ms,enc,dist_m,ax,ay,az,gx,gy,gz (IMU fields are nan if IMU failed)
// ============================================================================

#include <Wire.h>
#include <LSM6.h>

// --- Pin definitions ---
const int ENCODER_PIN_A = 2;   // Hardware interrupt pin INT4 on Arduino Mega 2560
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

// --- Timing (70 ms > 60 ms HC-SR04 echo settle rule) ---
const unsigned long PUBLISH_INTERVAL_MS = 70;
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
// Returns -1.0 on timeout (out of range / open space / disconnected ECHO)
// ============================================================================
float readUltrasonicDistanceMeters() {
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(ULTRASONIC_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);

  // Timeout after 25,000 us (~4.29 m max)
  unsigned long echoDurationUs = pulseIn(ULTRASONIC_ECHO_PIN, HIGH, 25000);

  if (echoDurationUs == 0) {
    return -1.0;  // Sentinel: out of range (Pi maps this to +inf per REP-117)
  }

  float distanceMeters = (echoDurationUs * 0.000343) / 2.0;
  return distanceMeters;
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
  Wire.setWireTimeout(3000, true);  // 3 ms timeout + auto-reset prevents I2C lockup if a wire comes loose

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
  digitalWrite(ULTRASONIC_TRIG_PIN, LOW);
  pinMode(ULTRASONIC_ECHO_PIN, INPUT);

  lastPublishTimeMs = millis();
}

// ============================================================================
// Arduino loop(): runs continuously
// ============================================================================
void loop() {
  unsigned long currentTimeMs = millis();
  if (currentTimeMs - lastPublishTimeMs < PUBLISH_INTERVAL_MS) {
    return;
  }
  lastPublishTimeMs = currentTimeMs;

  // Safely copy the volatile encoder tick count while interrupts are paused
  noInterrupts();
  long currentEncoderTicks = encoderTicks;
  interrupts();

  // Read IMU right away (before ultrasonic pulseIn) so encoder & IMU share the same timestamp
  float accelX = NAN, accelY = NAN, accelZ = NAN;
  float gyroX  = NAN, gyroY  = NAN, gyroZ  = NAN;

  if (imuReady) {
    imu.read();
    accelX = imu.a.x * ACCEL_RAW_TO_M_S2;
    accelY = imu.a.y * ACCEL_RAW_TO_M_S2;
    accelZ = imu.a.z * ACCEL_RAW_TO_M_S2;
    gyroX  = (imu.g.x * GYRO_RAW_TO_RAD_S) - gyroBiasX;
    gyroY  = (imu.g.y * GYRO_RAW_TO_RAD_S) - gyroBiasY;
    gyroZ  = (imu.g.z * GYRO_RAW_TO_RAD_S) - gyroBiasZ;
  }

  // Read ultrasonic distance last (pulseIn can block up to 25 ms)
  float ultrasonicMeters = readUltrasonicDistanceMeters();

  // Send 9 values: t_ms,enc,dist_m,ax,ay,az,gx,gy,gz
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
  Serial.println(gyroZ, 4);
}
