// MPU-6500 / 9250 over SPI. Uno: SCK 13, MISO 12 (AD0/SDO), MOSI 11 (SDA/SDI), CS 10.
// The sensor uses 3.3 V logic: use a level shifter unless your breakout has one.
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9);

void setup() {
  Serial.begin(115200);
  if (!robot.beginGyroSPI(10)) {
    Serial.println(F("No IMU on SPI"));
    while (true) delay(100);
  }
  if (robot.beginCompass()) Serial.println(F("Compass ready (uncalibrated)"));
  robot.startGyroCalibration(150, 5);
}

void loop() {
  robot.update();
  static unsigned long last = 0;
  if (robot.isCalibrating() || millis() - last < 500) return;
  last = millis();

  Serial.print(F("yaw="));     Serial.print(robot.getYawDeg());
  Serial.print(F(" heading=")); Serial.print(robot.getHeading());
  Serial.print(F(" temp="));    Serial.println(robot.imu.temperatureC());
}
