// Drive 100 cm and print the pose. Uno: encoders on D2/D3, motors on D5, D6, D9, D10.
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  robot.begin();
  if (!robot.attachEncoders(2, 3)) {   // add B pins here for quadrature encoders
    Serial.println(F("Encoder A pins must support interrupts"));
    while (true) delay(100);
  }
  // wheel diameter (cm), pulses per wheel turn, distance between wheels (cm)
  robot.setOdometry(6.5f, 20, 13.0f);
  robot.moveDistance(100, 55);
}

void loop() {
  robot.update();
  if (millis() - lastPrint < 250) return;
  lastPrint = millis();

  Pose p = robot.getPose();
  Serial.print(F("x="));      Serial.print(p.x);
  Serial.print(F(" y="));     Serial.print(p.y);
  Serial.print(F(" theta=")); Serial.print(p.theta);
  if (robot.moveFailed()) Serial.print(F("  MOVE FAILED: check encoders"));
  Serial.println();
}
