#include "MotorDrive.h"

// Constructors & Destructor
MotorDrive::MotorDrive(int in1, int in2, int in3, int in4) : _in1(in1), _in2(in2), _in3(in3), _in4(in4), _sonar(nullptr) {}

MotorDrive::MotorDrive(int in1, int in2, int in3, int in4, int trig, int echo, int maxDist) : _in1(in1), _in2(in2), _in3(in3), _in4(in4) {
    _sonar = new NewPing(trig, echo, maxDist);
    _hasSensor = true;
}

MotorDrive::~MotorDrive() { if (_sonar) delete _sonar; }

void MotorDrive::begin() { 
  pinMode(_in1, OUTPUT); 
  pinMode(_in2, OUTPUT); 
  pinMode(_in3, OUTPUT); 
  pinMode(_in4, OUTPUT); 
}

int MotorDrive::distance(int samples) {
  if (!_hasSensor) return 999;
  // Single non-blocking reading to prevent execution stalls
  return _sonar->ping_cm();
}

void MotorDrive::smartNavigate(int speed, int minDistance) {
  if (!_hasSensor) { 
    forward(speed); 
    return; 
  }

  unsigned long currentMillis = millis();

  switch (_navState) {
    case NAV_FORWARD:
      if (distance() < minDistance && distance() > 0) {
        stop();
        backward(speed);
        _movenetTimer = currentMillis;
        _navState = NAV_BACKING_UP;
      } else {
        forward(speed);
      }
      break;

    case NAV_BACKING_UP:
      if (currentMillis - _movenetTimer >= 500) {
        left(speed);
        _movenetTimer = currentMillis;
        _navState = NAV_TURNING_LEFT;
      }
      break;

    case NAV_TURNING_LEFT:
      if (currentMillis - _movenetTimer >= 400) {
        forward(speed);
        _navState = NAV_FORWARD;
      }
      break;
  }
}

// Basic Motor Control
void MotorDrive::forward(int p) { p = constrain(p, 0, 100); analogWrite(_in1, map(p, 0, 100, 0, _leftMax)); digitalWrite(_in2, LOW); analogWrite(_in3, map(p, 0, 100, 0, _rightMax)); digitalWrite(_in4, LOW); }
void MotorDrive::backward(int p) { p = constrain(p, 0, 100); digitalWrite(_in1, LOW); analogWrite(_in2, map(p, 0, 100, 0, _leftMax)); digitalWrite(_in3, LOW); analogWrite(_in4, map(p, 0, 100, 0, _rightMax)); }
void MotorDrive::left(int p) { p = constrain(p, 0, 100); digitalWrite(_in1, LOW); analogWrite(_in2, map(p, 0, 100, 0, _leftMax)); analogWrite(_in3, map(p, 0, 100, 0, _rightMax)); digitalWrite(_in4, LOW); }
void MotorDrive::right(int p) { p = constrain(p, 0, 100); analogWrite(_in1, map(p, 0, 100, 0, _leftMax)); digitalWrite(_in2, LOW); digitalWrite(_in3, LOW); analogWrite(_in4, map(p, 0, 100, 0, _rightMax)); }
void MotorDrive::stop() { digitalWrite(_in1, LOW); digitalWrite(_in2, LOW); digitalWrite(_in3, LOW); digitalWrite(_in4, LOW); }