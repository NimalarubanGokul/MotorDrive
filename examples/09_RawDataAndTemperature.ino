// Raw counts, scaled values and chip temperature.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9);

void setup() {
  Serial.begin(115200);
  Wire.begin();
  if (!robot.imu.begin()) {
    Serial.println(F("No IMU found"));
    while (true) delay(100);
  }
  robot.imu.setAccelRange(4);
  robot.imu.setGyroRange(500);
}

void loop() {
  ImuRaw raw;
  if (robot.imu.readRaw(raw)) {
    ImuData d;
    robot.imu.convert(raw, d);
    Serial.print(F("raw az=")); Serial.print(raw.az);
    Serial.print(F("  g="));    Serial.print(d.az);
    Serial.print(F("  gz="));   Serial.print(d.gz);
    Serial.print(F(" dps  chip temp=")); Serial.println(d.tempC);
  }
  delay(500);
}
