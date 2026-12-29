// Hold a wheel speed in RPM. Watch the values in the Serial Plotter while tuning.
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
const float TARGET_RPM = 80;
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  robot.begin();
  robot.attachEncoders(2, 3);
  robot.setOdometry(6.5f, 20, 13.0f);
  robot.setMaxWheelSpeed(50);        // cm/s your robot reaches at full power
  robot.setVelocityPID(1.0f, 2.0f);  // kp, ki
  robot.setWheelRPM(TARGET_RPM, TARGET_RPM);
}

void loop() {
  robot.update();
  if (millis() - lastPrint < 100) return;
  lastPrint = millis();

  Serial.print(TARGET_RPM);      Serial.print(' ');
  Serial.print(robot.leftRPM()); Serial.print(' ');
  Serial.println(robot.rightRPM());
}
