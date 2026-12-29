// Velocity commands for a ROS or SLAM bridge.
// Send "linear angular" in m/s and rad/s, e.g. "0.2 0.5". Positive angular = left.
// Replies with "x y theta" (cm, cm, degrees). Stops if commands stop for 500 ms.
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
unsigned long lastReport = 0;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  robot.begin();
  robot.attachEncoders(2, 3);
  robot.setOdometry(6.5f, 20, 13.0f);
  robot.setMaxWheelSpeed(50);
  robot.setCommandTimeout(500);
}

void loop() {
  robot.update();

  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    int space = line.indexOf(' ');
    if (space > 0) {
      robot.setWheelVelocity(line.substring(0, space).toFloat(),
                             line.substring(space + 1).toFloat());
    }
  }

  if (millis() - lastReport >= 100) {
    lastReport = millis();
    Pose p = robot.getPose();
    Serial.print(p.x); Serial.print(' ');
    Serial.print(p.y); Serial.print(' ');
    Serial.println(p.theta);
  }
}
