// Sample into the IMU's FIFO at a fixed rate and drain it in batches.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9);
uint16_t frames = 0;
long sumZ = 0;
unsigned long lastReport = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin();
  if (!robot.imu.begin()) {
    Serial.println(F("No IMU found"));
    while (true) delay(100);
  }
  robot.imu.setBusClock(400000);   // fast I2C
  robot.imu.setSampleRate(100);    // samples per second
  robot.imu.enableFifo(true, true, false);
}

void loop() {
  ImuRaw s;
  while (robot.imu.readFifo(s)) {
    frames++;
    sumZ += s.az;
  }

  if (millis() - lastReport >= 1000 && frames > 0) {
    lastReport = millis();
    Serial.print(frames);
    Serial.print(F(" frames, average az raw "));
    Serial.print(sumZ / frames);
    Serial.print(F(", overflows "));
    Serial.println(robot.imu.fifoOverflows());
    frames = 0;
    sumZ = 0;
  }
}
