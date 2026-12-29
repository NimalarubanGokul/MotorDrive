// Green LEDs = forward pins, red = reverse pins. Brightness follows PWM.
#define MOTORDRIVE_NO_NEWPING
#include "MotorDrive.h"

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);

void run(const __FlashStringHelper* name, int left, int right) {
  Serial.println(name);
  robot.driveTank(left, right);
  unsigned long start = millis();
  while (millis() - start < 2000) robot.update();
}

void setup() {
  Serial.begin(115200);
  robot.begin();
  robot.setRampRate(100);  // watch the LEDs fade in
}

void loop() {
  run(F("Forward"), 80, 80);
  run(F("Backward"), -80, -80);
  run(F("Spin right"), 70, -70);
  run(F("Curve right"), 90, 30);
  run(F("Stop"), 0, 0);
}
