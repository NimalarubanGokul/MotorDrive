/*
  PatrolAndScan Example
  Uses the MotorDrive library to navigate based on ultrasonic sensor input.
*/

#include <MotorDrive.h>

// Initialize: IN1=8, IN2=10, IN3=11, IN4=12, TRIG=5, ECHO=6
MotorDrive bot(8, 10, 11, 12, 5, 6, 200);

void setup() {
  bot.begin();
  delay(2000); // Startup delay to clear the desk
}

void loop() {
  // Use library's built-in smart navigation
  bot.smartNavigate(70, 25);
  delay(20);
}
