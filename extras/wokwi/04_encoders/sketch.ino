// No simulated wheels: wires feed the PWM of D5 and D6 back into D2 and D3 as
// fake encoder pulses. This shows moveDistance() and the pose; it does not test
// speed control, because the pulse rate does not change with motor power.
#define MOTORDRIVE_NO_NEWPING
#include "MotorDrive.h"

MotorDrive robot(5, 9, 6, 10, DRIVER_MX1508);
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  robot.begin();
  robot.attachEncoders(2, 3);
  robot.setOdometry(6.5f, 1000, 13.0f);  // about 20 cm/s with these fake pulses
  robot.moveDistance(100, 60);
}

void loop() {
  robot.update();
  if (millis() - lastPrint < 500) return;
  lastPrint = millis();

  Serial.print(F("distance cm="));
  Serial.print(robot.getDistanceCm());
  if (robot.moveFailed()) Serial.print(F("  move failed"));
  else if (!robot.isMovingDistance()) Serial.print(F("  done"));
  Serial.println();
}
