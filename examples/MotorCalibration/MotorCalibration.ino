#include <MotorDrive.h>

// Pins: IN1, IN2, IN3, IN4
// Switch to DRIVER_MX1508 when using an MX1508 dual H-bridge
MotorDrive drive(3, 5, 6, 9, DRIVER_CLASSIC_PWM);

void setup() {
  Serial.begin(115200);
  drive.begin();

  // Optional left/right PWM trim (0-255 max duty)
  drive.setTrim(200, 175);

  Serial.println("MotorDrive v2.0.0 Calibration Started");

  Serial.println("Forward");
  drive.forward(65);
  delay(1200);
  drive.stop(true);
  delay(600);

  Serial.println("Backward");
  drive.backward(65);
  delay(1200);
  drive.stop(true);
  delay(600);

  Serial.println("Left");
  drive.left(65);
  delay(800);
  drive.stop(true);
  delay(600);

  Serial.println("Right");
  drive.right(65);
  delay(800);
  drive.stop(true);
  delay(600);

  Serial.println("Calibration Complete");
}

void loop() {
  // Idle after one-shot calibration pass
}
