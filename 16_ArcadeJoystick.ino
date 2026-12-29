// Analog joystick: throttle on A1, steering on A0.
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);

int stick(int pin) {
  int v = map(analogRead(pin), 0, 1023, -100, 100);
  return abs(v) < 8 ? 0 : v;  // centre deadband
}

void setup() {
  robot.begin();
  robot.setMinDuty(70);
}

void loop() {
  robot.driveArcade(stick(A1), stick(A0));
  delay(20);
}
