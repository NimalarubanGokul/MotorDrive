// Curves with driveTank(), raw PWM, and smooth acceleration.
#include <MotorDrive.h>

MotorDrive drive(3, 5, 6, 9);

const unsigned long STEP_MS = 2000;
unsigned long stepStart = 0;
uint8_t step = 0;

void runStep() {
  switch (step) {
    case 0: drive.driveTank(70, 40);  break;  // curve right
    case 1: drive.driveTank(40, 70);  break;  // curve left
    case 2: drive.setPWM(150, 150);   break;  // raw PWM
    case 3: drive.setPWM(-150, -150); break;  // ramps through zero
    default: drive.stop();            break;
  }
}

void setup() {
  drive.begin();
  drive.setRampRate(150);  // percent per second
  runStep();
  stepStart = millis();
}

void loop() {
  drive.update();  // required for ramping

  if (millis() - stepStart >= STEP_MS) {
    stepStart = millis();
    step = (step + 1) % 5;
    runStep();
  }
}
