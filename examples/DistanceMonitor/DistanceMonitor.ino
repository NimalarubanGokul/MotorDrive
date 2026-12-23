#include <MotorDrive.h>

#if MOTORDRIVE_HAS_NEWPING
const int TRIG_PIN = 11;
const int ECHO_PIN = 12;
const int MAX_DIST_CM = 200;

MotorDrive drive(3, 5, 6, 9, TRIG_PIN, ECHO_PIN, MAX_DIST_CM, DRIVER_CLASSIC_PWM);
#else
MotorDrive drive(3, 5, 6, 9, DRIVER_CLASSIC_PWM);
#endif

unsigned long lastPrintMs = 0;

void setup() {
  Serial.begin(115200);
  drive.begin();

#if !MOTORDRIVE_HAS_NEWPING
  Serial.println("NewPing disabled on this core (MOTORDRIVE_HAS_NEWPING == 0).");
  Serial.println("Define MOTORDRIVE_USE_NEWPING before MotorDrive.h if your core supports it.");
#endif
}

void loop() {
  unsigned long now = millis();
  if (now - lastPrintMs >= 250) {
    lastPrintMs = now;

#if MOTORDRIVE_HAS_NEWPING
    int medianCm = drive.distance(5);
    Serial.print("Median distance (cm): ");
    Serial.println(medianCm);
#else
    Serial.print("Fallback distance(): ");
    Serial.println(drive.distance(1));
#endif
  }
}
