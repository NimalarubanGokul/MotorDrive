// MPU-9250 only. Put the robot on the floor, away from metal. It stays still for the
// gyro, then spins for 15 s. Copy the printed line into your other sketches.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9, DRIVER_MX1508);
bool done = false;
unsigned long lastPrint = 0;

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

  robot.startCompassCalibration(45, 15000);
}

void loop() {
  robot.update();
  if (robot.isCompassCalibrating()) return;

  if (!done) {
    done = true;
    if (robot.isCompassCalibrated()) {
      CompassCalibration c = robot.getCompassCalibration();
      Serial.print(F("robot.setCompassCalibration({"));
      Serial.print(c.offsetX); Serial.print(F(", ")); Serial.print(c.offsetY); Serial.print(F(", "));
      Serial.print(c.scaleX, 3); Serial.print(F(", ")); Serial.print(c.scaleY, 3);
      Serial.println(F("});"));
    } else {
      Serial.println(F("Failed: did the robot turn at least one full circle?"));
    }
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print(F("Heading: "));
    Serial.println(robot.getHeading());
  }
}
