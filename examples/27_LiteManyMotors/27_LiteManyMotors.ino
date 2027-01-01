// Any number of motors: add a line per motor. Here, four with enable pins
// (IN1, IN2, EN), so each motor needs only one PWM pin.
#include <MotorDriveLite.h>

#if defined(ARDUINO_ARCH_ESP32)
MotorLite motors[] = {
  MotorLite(13, 16, 25), MotorLite(17, 18, 26),
  MotorLite(19, 21, 27), MotorLite(22, 23, 14),
};
#else
MotorLite motors[] = {
  MotorLite(2, 4, 3),   MotorLite(7, 8, 5),
  MotorLite(12, 13, 6), MotorLite(A0, A1, 9),
};
#endif
MotorDriveLite drive(motors);

void setup() {
  drive.begin();
  drive.setRamp(100);
}

void loop() {
  // Start the motors one after another
  for (uint8_t i = 0; i < drive.count(); i++) {
    drive.setSpeed(i, 70);
    unsigned long start = millis();
    while (millis() - start < 800) drive.update();
  }
  drive.stop();
  delay(1500);
}
