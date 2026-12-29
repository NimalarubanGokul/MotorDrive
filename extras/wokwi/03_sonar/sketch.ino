// Click the HC-SR04 and drag the distance below 20 cm: the rover stops.
#define MOTORDRIVE_NO_NEWPING
#include "MotorDrive.h"

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(115200);
  robot.begin();
  robot.beginEchoSensor(11, 2);
}

void loop() {
  robot.update();

  if (robot.distanceReady()) {
    int cm = robot.lastDistance();
    if (cm < 20) robot.stop(true);
    else         robot.forward(70);

    if (millis() - lastPrint >= 500) {
      lastPrint = millis();
      Serial.println(cm);
    }
  }
  robot.startDistance(3);
}
