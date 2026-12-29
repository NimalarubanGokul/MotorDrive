// Analog joystick: throttle on A1 (or 35 on ESP32), steering on A0 (or 34 on ESP32).
#include <MotorDrive.h>

#if defined(ESP32)
  #ifndef A0
    #define A0 34
  #endif
  #ifndef A1
    #define A1 35
  #endif
  static const int ADC_MAX = 4095;
  MotorDrive robot(25, 26, 27, 14, DRIVER_MX1508);
#else
  static const int ADC_MAX = 1023;
  MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
#endif

int stick(int pin) {
  int raw = analogRead(pin);
  int v = map(raw, 0, ADC_MAX, -100, 100);
  v = constrain(v, -100, 100);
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
