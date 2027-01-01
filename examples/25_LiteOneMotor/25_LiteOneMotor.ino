// One motor: speed up, slow down, reverse. Two driver inputs on PWM pins.
#include <MotorDriveLite.h>

#if defined(ARDUINO_ARCH_ESP32)
MotorLite motor(25, 26);
#else
MotorLite motor(5, 6);
#endif
MotorDriveLite drive(motor, DRIVER_MX1508);

const int speeds[] = {100, 0, -100, 0};
uint8_t step = 0;
unsigned long stepStart = 0;

void setup() {
  drive.begin();
  drive.setRamp(80);             // percent per second
  drive.setAllLimits(60, 255);   // raise 60 until 1% just turns your motor
  drive.setSpeed(0, speeds[0]);
}

void loop() {
  drive.update();                // needed for ramping

  if (millis() - stepStart >= 2500) {
    stepStart = millis();
    step = (step + 1) % 4;
    drive.setSpeed(0, speeds[step]);
  }
}
