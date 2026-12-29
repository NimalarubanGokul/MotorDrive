// MPU-9250 only. Send n, ne, e, se, s, sw, w or nw in the Serial Monitor (newline on).
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9, DRIVER_MX1508);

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

  // Paste your line from 06_CompassCalibration here instead of calibrating each boot
  robot.startCompassCalibration();
  while (robot.isCompassCalibrating()) robot.update();

  Serial.println(F("Ready"));
}

void loop() {
  robot.update();
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if      (cmd == "n")  robot.pointNorth();
  else if (cmd == "ne") robot.pointNorthEast();
  else if (cmd == "e")  robot.pointEast();
  else if (cmd == "se") robot.pointSouthEast();
  else if (cmd == "s")  robot.pointSouth();
  else if (cmd == "sw") robot.pointSouthWest();
  else if (cmd == "w")  robot.pointWest();
  else if (cmd == "nw") robot.pointNorthWest();
  else                  robot.stop(true);
}
