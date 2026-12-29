// HC-SR04 timed by interrupt, no NewPing calls. Uno: trig D11, echo D2.
// Echo on a non-interrupt AVR pin (e.g. D12): uncomment the next line.
// #define MOTORDRIVE_USE_PCINT
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);

void setup() {
  Serial.begin(115200);
  robot.begin();
  if (!robot.beginEchoSensor(11, 2, 200)) {
    Serial.println(F("This echo pin has no interrupt"));
    while (true) delay(100);
  }
}

void loop() {
  robot.update();

  if (robot.distanceReady()) {
    int cm = robot.lastDistance();
    if (cm < 20) robot.stop(true);
    else         robot.forward(55);
  }
  robot.startDistance(3);  // ignored while a reading is in progress
}
