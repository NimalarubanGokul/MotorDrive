// Sonar radar. Each reading is sent as "servoAngle,cm." for serial radar displays.
#define MOTORDRIVE_NO_NEWPING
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

void setup() {
  Serial.begin(115200);
  robot.begin();
  if (!robot.beginEchoSensor(TRIG_PIN, ECHO_PIN) ||
      !servo.attach(SERVO_PIN, SERVO_SG90, &robot)) {
    Serial.println(F("Check echo and servo pins"));
    while (true) delay(100);
  }
  radar.setArc(-75, 75, 5);
  radar.streamTo(&Serial);
  radar.startScan();
}

void loop() {
  radar.update();

  if (radar.sweepComplete()) {
    Serial.println();
    Serial.print(F("Nearest "));
    Serial.print(radar.nearestDistance());
    Serial.print(F(" cm at bearing "));
    Serial.println(radar.nearestBearing());
  }
}
