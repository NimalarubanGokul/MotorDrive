#include <MotorDrive.h>

#if defined(ESP32)
  MotorDrive robot(25, 26, 27, 14, DRIVER_MX1508);
#else
  MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
#endif

void setup() {
  Serial.begin(115200);
  robot.begin();

  MotorDrive::DeadzoneResult dz = robot.calibrateDeadzone(40, 160, 120);
  Serial.print(F("Deadzone L="));
  Serial.print(dz.leftMinPwm);
  Serial.print(F(" R="));
  Serial.print(dz.rightMinPwm);
  Serial.print(F(" valid="));
  Serial.println(dz.valid ? F("yes") : F("no"));

  if (dz.valid) {
    uint8_t minPwm = (dz.leftMinPwm < dz.rightMinPwm) ? dz.leftMinPwm : dz.rightMinPwm;
    robot.setMinPwm(minPwm);
  }
  robot.setMotorTrim(255, 255);
  robot.forward(50);
}

void loop() {
  robot.update();
  static unsigned long lastLog = 0;
  if (millis() - lastLog >= 200) {
    lastLog = millis();
    robot.printDiagnostics(Serial, MotorDrive::DiagnosticsFormat::DIAGRAM);
  }
}
