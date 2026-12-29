// Feed yaw from any source. Here it arrives over Serial, one angle per line (degrees,
// counter-clockwise positive). Replace readYaw() with your BNO085 or filter code,
// and call setExternalYaw() at least every 250 ms.
#include <MotorDrive.h>

MotorDrive robot(5, 6, 9, 10, DRIVER_MX1508);
bool started = false;

bool readYaw(float &yawDeg) {
  if (!Serial.available()) return false;
  yawDeg = Serial.parseFloat();
  while (Serial.available() && !isDigit(Serial.peek()) && Serial.peek() != '-') Serial.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  robot.begin();
}

void loop() {
  float yaw;
  if (readYaw(yaw)) {
    robot.setExternalYaw(yaw);
    if (!started) {
      started = true;
      robot.turnAngle(90);  // turn right 90 degrees
    }
  }
  robot.update();
}
