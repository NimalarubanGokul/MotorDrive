/*
  DistanceMonitor Example
  Verifies ultrasonic sensor readings and median filtering.
*/

#include <MotorDrive.h>

// Pins: IN1, IN2, IN3, IN4, TRIG, ECHO, MAX_DIST
MotorDrive bot(8, 10, 11, 12, 5, 6, 200);

void setup() {
  Serial.begin(9600);
  bot.begin();
}

void loop() {
  // Request median distance from 7 samples for high stability
  int dist = bot.distance(7); 
  
  Serial.print("Distance: ");
  Serial.print(dist);
  Serial.println(" cm");
  
  delay(100);
}
