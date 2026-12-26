// Drive a square: straight with heading hold, then a 90 degree right turn.
// Keep the robot still while the gyro calibrates.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive drive(3, 5, 6, 9, DRIVER_MX1508);

enum Phase { DRIVING, TURNING };
Phase phase = DRIVING;
unsigned long phaseStart = 0;
bool ready = false;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  drive.begin();

  if (!drive.beginGyro()) {
    Serial.println("No IMU found");
    while (true) delay(100);
  }

  // drive.setGyroInverted(true);  // if the IMU is mounted chip-side down
  drive.setHeadingGain(2.0f);
  drive.setTurnSlowdown(25.0f, 40);
  drive.startGyroCalibration(150, 5);
}

void loop() {
  drive.update();
  if (drive.isCalibrating()) return;

  if (!ready) {
    ready = true;
    phaseStart = millis();
  }

  if (phase == DRIVING) {
    drive.driveStraight(55);
    if (millis() - phaseStart >= 1500) {
      drive.turnAngle(90.0f, 55);
      phase = TURNING;
    }
  } else if (!drive.isTurning()) {
    phase = DRIVING;
    phaseStart = millis();
  }
}
