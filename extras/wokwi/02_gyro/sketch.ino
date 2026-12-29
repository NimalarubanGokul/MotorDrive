// The simulated rover cannot turn itself: click the MPU6050 and drag "rotation Z".
// Driving straight: a positive value (drift left) brightens the left forward LED (IN1).
// Turning: set -60 to make the 90 degree right turn finish, then return to 0.
#define MOTORDRIVE_NO_NEWPING
#include "MotorDrive.h"

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
unsigned long phaseStart = 0, lastPrint = 0;
bool turning = false;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  robot.begin();
  if (!robot.beginGyro()) {
    Serial.println(F("No IMU found"));
    while (true) delay(100);
  }
  robot.startGyroCalibration(150, 5);  // leave the sliders at 0 here
  while (robot.isCalibrating()) robot.update();
  phaseStart = millis();
}

void loop() {
  robot.update();

  if (!turning) {
    robot.driveStraight(55);
    if (millis() - phaseStart >= 8000) {
      Serial.println(F("Turning right 90"));
      robot.turnAngle(90, 55, 8000);
      turning = true;
    }
  } else if (!robot.isTurning()) {
    Serial.println(F("Driving straight"));
    turning = false;
    phaseStart = millis();
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print(F("yaw="));
    Serial.println(robot.getYawDeg());
  }
}
