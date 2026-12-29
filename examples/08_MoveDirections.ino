// MPU-9250 only. Drives north, east, south, west for 2 s each.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9, DRIVER_MX1508);
uint8_t leg = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  robot.begin();
  if (!robot.beginGyro() || !robot.beginCompass()) {
    Serial.println(F("No MPU-9250 compass found"));
    while (true) delay(100);
  }
  robot.startGyroCalibration(150, 5);
  while (robot.isCalibrating()) robot.update();
  robot.startCompassCalibration();
  while (robot.isCompassCalibrating()) robot.update();

  robot.setRampRate(200);
}

void loop() {
  robot.update();
  if (robot.isMovingToHeading()) return;

  if (robot.headingFailed()) {
    Serial.println(F("Heading failed; stopping"));
    while (true) delay(100);
  }

  switch (leg) {
    case 0: robot.moveNorth(55, 2000); break;
    case 1: robot.moveEast(55, 2000);  break;
    case 2: robot.moveSouth(55, 2000); break;
    case 3: robot.moveWest(55, 2000);  break;
  }
  leg = (leg + 1) % 4;
}
