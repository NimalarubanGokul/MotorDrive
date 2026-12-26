// Lift the wheels off the ground for the first run and check each direction.
#include <MotorDrive.h>

// IN1, IN2, IN3, IN4 (use DRIVER_MX1508 for MX1508 / TC1508A boards)
MotorDrive drive(3, 5, 6, 9, DRIVER_CLASSIC_PWM);

void setup() {
  Serial.begin(115200);

  // For ENA/ENB wiring, uncomment and match your pins:
  // drive.setEnablePins(10, 11);

  drive.begin();
  drive.setTrim(200, 175);  // max PWM per side
  drive.setMinDuty(70);     // raise until 1% just moves the wheels

  Serial.println("Forward");  drive.forward(65);  delay(1200); drive.stop(true); delay(600);
  Serial.println("Backward"); drive.backward(65); delay(1200); drive.stop(true); delay(600);
  Serial.println("Left");     drive.left(65);     delay(800);  drive.stop(true); delay(600);
  Serial.println("Right");    drive.right(65);    delay(800);  drive.stop(true);
}

void loop() {}
