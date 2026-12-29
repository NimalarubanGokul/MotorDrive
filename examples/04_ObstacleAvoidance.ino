// Needs NewPing. On non-AVR boards, define MOTORDRIVE_USE_NEWPING above the include.
#include <Wire.h>
#include <MotorDrive.h>

#if MOTORDRIVE_HAS_NEWPING
MotorDrive drive(3, 5, 6, 9, 11, 12, 200, DRIVER_MX1508);  // trig 11, echo 12
#else
MotorDrive drive(3, 5, 6, 9, DRIVER_MX1508);
#endif

void setup() {
  Serial.begin(115200);
  Wire.begin();
  drive.begin();

#if !MOTORDRIVE_HAS_NEWPING
  Serial.println("Sonar disabled: the robot will not detect obstacles.");
#endif

  if (drive.beginGyro()) drive.startGyroCalibration(150, 5);
}

void loop() {
  drive.update();
  if (drive.isCalibrating()) return;

#if MOTORDRIVE_HAS_NEWPING
  drive.smartNavigate(60, 25);  // speed %, obstacle distance in cm
#endif
}
