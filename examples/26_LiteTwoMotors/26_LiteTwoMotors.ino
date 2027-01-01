// Two-wheel robot with the lightweight class.
#include <MotorDriveLite.h>

#if defined(ARDUINO_ARCH_ESP32)
MotorLite motors[] = { MotorLite(25, 26), MotorLite(27, 14) };    // left, right
#else
MotorLite motors[] = { MotorLite(5, 6), MotorLite(9, 10) };       // left, right
#endif
MotorDriveLite drive(motors, DRIVER_MX1508);

void run(int left, int right) {
  drive.driveTank(left, right);
  unsigned long start = millis();
  while (millis() - start < 1500) drive.update();
}

void setup() {
  drive.begin();
  drive.setRamp(150);
}

void loop() {
  run(70, 70);     // forward
  run(-70, -70);   // backward
  run(60, -60);    // spin right
  run(80, 40);     // curve right
  drive.stop(true);
  delay(1500);
}
