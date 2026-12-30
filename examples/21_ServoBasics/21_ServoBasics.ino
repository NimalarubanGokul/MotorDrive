// Smooth sweep with any hobby servo. Power MG995/MG996R from their own 5-6 V supply.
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

void setup() {
  Serial.begin(115200);
  robot.begin();
  if (!servo.attach(SERVO_PIN, SERVO_SG90, &robot)) {
    Serial.print(F("Servo error "));
    Serial.println(servo.lastError());
    while (true) delay(100);
  }
  // servo.setPulseRange(500, 2500);  // calibrate: stop widening if it buzzes at an end
  servo.setLimits(10, 170);
  servo.startSweep(10, 170, 60);      // degrees per second
}

void loop() {
  servo.update();
}
