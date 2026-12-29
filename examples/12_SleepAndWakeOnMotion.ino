// Sleeps until the robot is bumped. Connect IMU INT to D2.
// On AVR the microcontroller also powers down; other boards just wait.
#include <Wire.h>
#include <MotorDrive.h>
#if defined(ARDUINO_ARCH_AVR)
  #include <avr/sleep.h>
#endif

MotorDrive robot(3, 5, 6, 9, DRIVER_MX1508);
const uint8_t INT_PIN = 2;

void wakeIsr() {
  detachInterrupt(digitalPinToInterrupt(INT_PIN));  // level interrupt: fire once
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  robot.begin();
  if (!robot.beginGyro()) {
    Serial.println(F("No IMU found"));
    while (true) delay(100);
  }
  pinMode(INT_PIN, INPUT);
}

void loop() {
  Serial.println(F("Sleeping"));
  Serial.flush();
  robot.stop();
  robot.imu.enableWakeOnMotion(150, true);  // threshold in mg, INT active low

#if defined(ARDUINO_ARCH_AVR)
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  noInterrupts();
  attachInterrupt(digitalPinToInterrupt(INT_PIN), wakeIsr, LOW);
  sleep_enable();
  interrupts();
  sleep_cpu();
  sleep_disable();
#else
  while (digitalRead(INT_PIN) == HIGH) delay(10);
#endif

  robot.imu.interruptStatus();  // release INT
  robot.wake();
  Serial.println(F("Awake"));
  delay(5000);
}
