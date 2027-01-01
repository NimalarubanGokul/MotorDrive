#include "MotorDriveLite.h"

MotorDriveLite::MotorDriveLite(MotorLite* motors, uint8_t count, DriverMode mode)
  : _m(motors), _count(count), _mode((uint8_t)mode) {
  for (uint8_t i = 1; i < _count; i += 2) _m[i].flags |= RIGHT;
}

void MotorDriveLite::begin() {
  for (uint8_t i = 0; i < _count; i++) {
    const MotorLite &m = _m[i];
    if (m.pinA == MOTORLITE_NO_PIN) continue;
#if defined(ARDUINO_ARCH_ZEPHYR)
    // UNO Q / VENTUNO Q: pinMode() on a PWM pin takes it away from the timer
    if (m.pinEn != MOTORLITE_NO_PIN) {
      pinMode(m.pinA, OUTPUT);
      pinMode(m.pinB, OUTPUT);
    }
#else
    pinMode(m.pinA, OUTPUT);
    pinMode(m.pinB, OUTPUT);
    if (m.pinEn != MOTORLITE_NO_PIN) pinMode(m.pinEn, OUTPUT);
#endif
  }
  stop();
}

void MotorDriveLite::level(uint8_t pin, bool high, bool pwmPin) {
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ZEPHYR)
  // A pin used by analogWrite() stays on the PWM peripheral
  if (pwmPin) {
    analogWrite(pin, high ? 255 : 0);
    return;
  }
#else
  (void)pwmPin;
#endif
  digitalWrite(pin, high ? HIGH : LOW);
}

void MotorDriveLite::write(const MotorLite &m, uint8_t index) {
  int8_t speed = (m.flags & INVERTED) ? -m.current : m.current;
  uint8_t mag = speed < 0 ? -speed : speed;

  int duty = 0;
  if (mag) {
    duty = m.minPwm ? m.minPwm + (int)((mag - 1) * (unsigned)(m.maxPwm - m.minPwm) / 99u)
                    : (int)(mag * (unsigned)m.maxPwm / 100u);
  }

  if (m.pinA == MOTORLITE_NO_PIN) {
    if (_writer) _writer(index, speed < 0 ? -duty : duty, false);
    return;
  }

  if (m.pinEn != MOTORLITE_NO_PIN) {
    level(m.pinA, speed > 0, false);
    level(m.pinB, speed < 0, false);
    analogWrite(m.pinEn, duty);
  } else if (duty == 0) {
    level(m.pinA, false, true);
    level(m.pinB, false, true);
  } else {
    level(speed > 0 ? m.pinB : m.pinA, false, true);
    analogWrite(speed > 0 ? m.pinA : m.pinB, duty);
  }
}

void MotorDriveLite::aim(uint8_t motor, int speed) {
  if (motor >= _count) return;
  if (speed > 100) speed = 100;
  if (speed < -100) speed = -100;
  MotorLite &m = _m[motor];
  m.target = (int8_t)speed;
  if (_rate == 0) {
    m.current = m.target;
    write(m, motor);
  }
}

void MotorDriveLite::setSpeed(uint8_t motor, int speed) {
  if (!isRamping()) {          // start the ramp clock fresh
    _last = (uint16_t)millis();
    _acc = 0;
  }
  aim(motor, speed);
}

void MotorDriveLite::setAll(int speed) {
  for (uint8_t i = 0; i < _count; i++) setSpeed(i, speed);
}

void MotorDriveLite::driveTank(int leftSpeed, int rightSpeed) {
  for (uint8_t i = 0; i < _count; i++) {
    setSpeed(i, (_m[i].flags & RIGHT) ? rightSpeed : leftSpeed);
  }
}

void MotorDriveLite::stopMotor(uint8_t motor, bool brake) {
  if (motor >= _count) return;
  MotorLite &m = _m[motor];
  m.current = m.target = 0;

  if (!brake) {
    write(m, motor);
  } else if (m.pinA == MOTORLITE_NO_PIN) {
    if (_writer) _writer(motor, 0, true);
  } else if (m.pinEn != MOTORLITE_NO_PIN) {
    level(m.pinA, true, false);
    level(m.pinB, true, false);
    analogWrite(m.pinEn, 255);
  } else {
    // Two-pin wiring: MX1508 brakes, classic drivers coast (as in MotorDrive)
    bool high = (_mode == DRIVER_MX1508);
    level(m.pinA, high, true);
    level(m.pinB, high, true);
  }
}

void MotorDriveLite::stop(bool brake) {
  for (uint8_t i = 0; i < _count; i++) stopMotor(i, brake);
}

void MotorDriveLite::setRightSide(uint8_t motor, bool isRight) {
  if (motor >= _count) return;
  if (isRight) _m[motor].flags |= RIGHT;
  else         _m[motor].flags &= ~RIGHT;
}

void MotorDriveLite::setInverted(uint8_t motor, bool inverted) {
  if (motor >= _count) return;
  if (inverted) _m[motor].flags |= INVERTED;
  else          _m[motor].flags &= ~INVERTED;
}

void MotorDriveLite::setLimits(uint8_t motor, uint8_t minPwm, uint8_t maxPwm) {
  if (motor >= _count) return;
  _m[motor].maxPwm = maxPwm;
  _m[motor].minPwm = minPwm > maxPwm ? maxPwm : minPwm;
}

void MotorDriveLite::setAllLimits(uint8_t minPwm, uint8_t maxPwm) {
  for (uint8_t i = 0; i < _count; i++) setLimits(i, minPwm, maxPwm);
}

void MotorDriveLite::setRamp(uint16_t percentPerSecond) {
  _rate = percentPerSecond > 1000 ? 1000 : percentPerSecond;
  _last = (uint16_t)millis();
  _acc = 0;
  if (_rate == 0) {            // finish any ramp in progress
    for (uint8_t i = 0; i < _count; i++) {
      if (_m[i].current != _m[i].target) aim(i, _m[i].target);
    }
  }
}

void MotorDriveLite::update() {
  if (_rate == 0) return;
  uint16_t now = (uint16_t)millis();
  uint16_t dt = now - _last;
  if (dt == 0) return;
  _last = now;
  if (dt > 60) dt = 60;        // no big jump after a slow loop; keeps 16-bit maths

  _acc += dt * _rate;
  uint8_t step = (uint8_t)(_acc / 1000);
  _acc %= 1000;
  if (step == 0) return;

  for (uint8_t i = 0; i < _count; i++) {
    MotorLite &m = _m[i];
    int diff = m.target - m.current;
    if (diff == 0) continue;
    if (diff > step) diff = step;
    if (diff < -(int)step) diff = -(int)step;
    m.current += diff;
    write(m, i);
  }
}

bool MotorDriveLite::isRamping() const {
  for (uint8_t i = 0; i < _count; i++) {
    if (_m[i].current != _m[i].target) return true;
  }
  return false;
}

int MotorDriveLite::speed(uint8_t motor) const { return motor < _count ? _m[motor].current : 0; }
int MotorDriveLite::targetSpeed(uint8_t motor) const { return motor < _count ? _m[motor].target : 0; }
