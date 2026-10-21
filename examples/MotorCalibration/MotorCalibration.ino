/*
  MotorCalibration Example
  Use this to verify motor wiring and direction.
*/

#include <MotorDrive.h>

// Pins: IN1, IN2, IN3, IN4
MotorDrive bot(8, 10, 11, 12); 

void setup() {
  bot.begin();
  delay(2000); // Time to clear the bench
}

void loop() {
  // Test forward
  bot.forward(50); delay(1000);
  bot.stop(); delay(500);

  // Test backward
  bot.backward(50); delay(1000);
  bot.stop(); delay(500);

  // Test pivot left
  bot.left(50); delay(1000);
  bot.stop(); delay(500);

  // Test pivot right
  bot.right(50); delay(1000);
  bot.stop(); delay(2000);
}
