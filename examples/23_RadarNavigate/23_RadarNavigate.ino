// Drive, and when blocked scan and turn toward the widest gap.
// An MPU-6050/6500/9250 gives accurate turns; without one they are timed.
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
MotorDriveRadar radar(robot, servo);
bool started = false;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  robot.begin();
  robot.beginEchoSensor(TRIG_PIN, ECHO_PIN);
  servo.attach(SERVO_PIN, SERVO_SG90, &robot);
  radar.setArc(-90, 90, 15);
  if (robot.beginGyro()) robot.startGyroCalibration(150, 5);
}

void loop() {
  radar.update();
  if (robot.isCalibrating() || started) return;

  started = true;
  if (!radar.navigate(55, 25)) Serial.println(F("Check sonar and servo"));
}
