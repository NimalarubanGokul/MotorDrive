// MPU-9250 only. The servo keeps facing north while you turn the robot by hand.
// Mount the sensor far from the servo: its motor and gears disturb the compass.
#define MOTORDRIVE_NO_NEWPING
#include <Wire.h>
#include <MotorDriveServo.h>

#if defined(ARDUINO_ARCH_ESP32)
MotorDrive robot(25, 26, 27, 14, DRIVER_MX1508);
const int SERVO_PIN = 13, TRIG_PIN = 18, ECHO_PIN = 19;
#else
// Motors avoid D9/D10: on an Uno the Servo library takes their timer
MotorDrive robot(3, 5, 6, 11, DRIVER_MX1508);
const int SERVO_PIN = 9, TRIG_PIN = 7, ECHO_PIN = 2;
#endif
MotorDriveServo servo;
MotorDriveTurret turret(robot, servo);
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  robot.begin();
  servo.attach(SERVO_PIN, SERVO_MG90, &robot);
  if (!robot.beginGyro() || !robot.beginCompass()) {
    Serial.println(F("No MPU-9250 compass found"));
    while (true) delay(100);
  }
  robot.startGyroCalibration(150, 5);
  while (robot.isCalibrating()) robot.update();

  // Spins the robot for 15 s. Or use setCompassCalibration() with saved values.
  robot.startCompassCalibration();
  while (robot.isCompassCalibrating()) robot.update();

  turret.faceNorth();
}

void loop() {
  turret.update();

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print(F("heading "));
    Serial.print(robot.getHeading());
    if (turret.outOfRange()) Serial.print(F("  (north is behind the servo's reach)"));
    Serial.println();
  }
}
