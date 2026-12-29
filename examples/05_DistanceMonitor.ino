// Non-blocking median distance readout.
#include <MotorDrive.h>

#if MOTORDRIVE_HAS_NEWPING
MotorDrive drive(3, 5, 6, 9, 11, 12, 200);  // trig 11, echo 12
#else
MotorDrive drive(3, 5, 6, 9);
#endif

unsigned long lastStartMs = 0;
bool waiting = false;

void setup() {
  Serial.begin(115200);
  drive.begin();
#if !MOTORDRIVE_HAS_NEWPING
  Serial.println("Define MOTORDRIVE_USE_NEWPING before MotorDrive.h if your core supports NewPing.");
#endif
}

void loop() {
  drive.update();

  if (!waiting && millis() - lastStartMs >= 250) {
    lastStartMs = millis();
    waiting = drive.startDistance(5);
  }

  if (waiting && drive.distanceReady()) {
    waiting = false;
    Serial.print("Median distance (cm): ");
    Serial.println(drive.lastDistance());
  }
}
