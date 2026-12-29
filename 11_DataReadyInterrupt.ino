// Connect IMU INT to D2.
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive robot(3, 5, 6, 9);
const uint8_t INT_PIN = 2;
volatile bool dataReady = false;
uint8_t counter = 0;

#if defined(ARDUINO_ARCH_ESP32)
void IRAM_ATTR onImu() { dataReady = true; }
#else
void onImu() { dataReady = true; }
#endif

void setup() {
  Serial.begin(115200);
  Wire.begin();
  if (!robot.imu.begin()) {
    Serial.println(F("No IMU found"));
    while (true) delay(100);
  }
  robot.imu.setSampleRate(50);
  pinMode(INT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), onImu, RISING);
  robot.imu.enableDataReadyInterrupt();
}

void loop() {
  if (!dataReady) return;
  dataReady = false;

  ImuData d;
  if (robot.imu.read(d) && ++counter >= 50) {  // print once a second
    counter = 0;
    Serial.println(d.gz);
  }
}
