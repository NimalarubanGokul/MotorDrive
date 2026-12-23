#include <Wire.h>
#include <MotorDrive.h>

#if MOTORDRIVE_HAS_NEWPING
const int TRIG_PIN = 11;
const int ECHO_PIN = 12;
const int MAX_DIST_CM = 200;

MotorDrive drive(3, 5, 6, 9, TRIG_PIN, ECHO_PIN, MAX_DIST_CM, DRIVER_MX1508);
#else
MotorDrive drive(3, 5, 6, 9, DRIVER_MX1508);
#endif

const int PATROL_SPEED = 60;
const int MIN_OBSTACLE_CM = 25;
bool gyroReady = false;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  drive.begin();
  drive.setTrim(200, 175);

  // Optional non-blocking MPU-6050 / MPU-6500 / MPU-9250 gyro setup
  if (drive.beginGyro(0x68, Wire)) {
    gyroReady = true;
    drive.startGyroCalibration(150, 5);
    Serial.println("Gyro detected; calibrating...");
  } else {
    Serial.println("No IMU detected; using timed fallback navigation.");
  }
}

void loop() {
  drive.update();

  if (gyroReady && drive.isCalibrating()) {
    return;
  }

#if MOTORDRIVE_HAS_NEWPING
  drive.smartNavigate(PATROL_SPEED, MIN_OBSTACLE_CM);
#else
  // Non-sonar fallback: demonstrate non-blocking gyro turn once every 4 seconds
  static unsigned long lastTurnMs = 0;
  unsigned long now = millis();

  if (!drive.isTurning()) {
    if (now - lastTurnMs >= 4000) {
      lastTurnMs = now;
      if (gyroReady) {
        drive.turnAngle(90.0f, 50, 2500);
      } else {
        drive.left(PATROL_SPEED);
        delay(400);
        drive.stop(true);
      }
    } else {
      drive.forward(PATROL_SPEED);
    }
  }
#endif
}
