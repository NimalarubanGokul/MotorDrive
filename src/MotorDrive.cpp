// The .cpp never calls NewPing directly (see MotorDrive.h).
#ifndef MOTORDRIVE_NO_NEWPING
  #define MOTORDRIVE_NO_NEWPING
#endif
#include "MotorDrive.h"

namespace {
  constexpr unsigned long PING_INTERVAL_MS = 30;  // lets old echoes die out
  constexpr unsigned long MAX_RAMP_STEP_MS = 100; // no big jump after a long stall

  float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
  }

  float wrap360(float a) {
    while (a >= 360.0f) a -= 360.0f;
    while (a < 0.0f) a += 360.0f;
    return a;
  }

  int clampPct(int p) {
    if (p > 100) return 100;
    if (p < -100) return -100;
    return p;
  }

  float approach(float current, long target, float step, long floorDuty) {
    float t = (float)target;
    float next = current;
    if (current < t)      next = (current + step > t) ? t : current + step;
    else if (current > t) next = (current - step < t) ? t : current - step;
    // Skip the stall region when speeding up
    if (target > 0 && next >= 0 && next < floorDuty) next = (float)floorDuty;
    if (target < 0 && next <= 0 && next > -floorDuty) next = (float)-floorDuty;
    return next;
  }
}

MotorDrive::MotorDrive(int in1, int in2, int in3, int in4, DriverMode mode)
  : _in1(in1), _in2(in2), _in3(in3), _in4(in4), _driverMode(mode) {}

MotorDrive::MotorDrive(int flIn1, int flIn2, int frIn1, int frIn2,
                       int rlIn1, int rlIn2, int rrIn1, int rrIn2,
                       DriverMode mode)
  : _in1(flIn1), _in2(flIn2), _in3(frIn1), _in4(frIn2),
    _has4WD(true), _rlIn1(rlIn1), _rlIn2(rlIn2), _rrIn1(rrIn1), _rrIn2(rrIn2),
    _driverMode(mode) {}

MotorDrive::~MotorDrive() {
  if (_sonar && _freeSonar) _freeSonar(_sonar);
  _sonar = nullptr;
}

// ---------------- Setup ----------------

// UNO Q / VENTUNO Q (Zephyr): pinMode() on a PWM pin takes it away from the timer
void MotorDrive::outputPin(int pin, bool pwmPin) {
  if (pin < 0) return;
#if defined(ARDUINO_ARCH_ZEPHYR)
  if (pwmPin) return;
#else
  (void)pwmPin;
#endif
  pinMode(pin, OUTPUT);
}

void MotorDrive::begin() {
  outputPin(_in1, _enA < 0);
  outputPin(_in2, _enA < 0);
  outputPin(_in3, _enB < 0);
  outputPin(_in4, _enB < 0);
  outputPin(_enA, true);
  outputPin(_enB, true);

  if (_has4WD) {
    outputPin(_rlIn1, _enRL < 0);
    outputPin(_rlIn2, _enRL < 0);
    outputPin(_rrIn1, _enRR < 0);
    outputPin(_rrIn2, _enRR < 0);
    outputPin(_enRL, true);
    outputPin(_enRR, true);
  }

  for (uint8_t i = 0; i < _channelCount; i++) {
    if (!_channels[i].active || _channels[i].useI2C) continue;
    bool pwm = _channels[i].enPin < 0;
    outputPin(_channels[i].pinA, pwm);
    outputPin(_channels[i].pinB, pwm);
    outputPin(_channels[i].enPin, true);
  }

  _begun = true;
  stop(false);
}

bool MotorDrive::usesPwmPin(int pin) const {
  if (pin < 0) return false;
  auto side = [pin](int a, int b, int en) {
    return en >= 0 ? pin == en : (pin == a || pin == b);
  };
  if (_driverMode != DRIVER_I2C) {
    if (side(_in1, _in2, _enA) || side(_in3, _in4, _enB)) return true;
    if (_has4WD && (side(_rlIn1, _rlIn2, _enRL) || side(_rrIn1, _rrIn2, _enRR))) return true;
  }
  for (uint8_t i = 0; i < _channelCount; i++) {
    const MotorChannel &ch = _channels[i];
    if (ch.active && !ch.useI2C && side(ch.pinA, ch.pinB, ch.enPin)) return true;
  }
  return false;
}

void MotorDrive::primePwm() {
  if (!_begun || _curL != 0 || _curR != 0 || _driverMode == DRIVER_I2C) return;
  int pins[] = {_enA >= 0 ? _enA : _in1, _enA >= 0 ? -1 : _in2,
                _enB >= 0 ? _enB : _in3, _enB >= 0 ? -1 : _in4};
  for (uint8_t i = 0; i < 4; i++) {
    if (pins[i] >= 0) analogWrite(pins[i], 0);
  }
}

void MotorDrive::setEnablePins(int enA, int enB) {
  _enA = enA;
  _enB = enB;
  if (_begun) begin();
}

void MotorDrive::setRearEnablePins(int enRL, int enRR) {
  _enRL = enRL;
  _enRR = enRR;
  if (_begun) {
    outputPin(_enRL, true);
    outputPin(_enRR, true);
  }
}

void MotorDrive::setDriverMode(DriverMode mode) {
  _driverMode = mode;
  stop(false);
}

void MotorDrive::setI2CDriver(TwoWire &wire, uint8_t addr, I2CWriteCallback cb, void *ctx) {
  _i2cWire = &wire;
  _i2cAddr = addr;
  _i2cCb = cb;
  _i2cCtx = ctx;
}

void MotorDrive::clearMotors() {
  _channelCount = 0;
  for (uint8_t i = 0; i < MOTORDRIVE_MAX_CHANNELS; i++) {
    _channels[i] = MotorChannel{};
  }
}

bool MotorDrive::addMotor(int pinA, int pinB, uint8_t side, int enPin, bool invert) {
  if (_channelCount >= MOTORDRIVE_MAX_CHANNELS) return false;
  MotorChannel &ch = _channels[_channelCount++];
  ch.pinA = pinA;
  ch.pinB = pinB;
  ch.enPin = enPin;
  ch.side = (side != 0) ? 1 : 0;
  ch.i2cChannel = 0;
  ch.invert = invert;
  ch.useI2C = false;
  ch.active = true;
  if (_begun) {
    outputPin(pinA, enPin < 0);
    outputPin(pinB, enPin < 0);
    outputPin(enPin, true);
  }
  return true;
}

bool MotorDrive::addI2CMotor(uint8_t i2cChannel, uint8_t side, bool invert) {
  if (_channelCount >= MOTORDRIVE_MAX_CHANNELS) return false;
  MotorChannel &ch = _channels[_channelCount++];
  ch.pinA = -1;
  ch.pinB = -1;
  ch.enPin = -1;
  ch.side = (side != 0) ? 1 : 0;
  ch.i2cChannel = i2cChannel;
  ch.invert = invert;
  ch.useI2C = true;
  ch.active = true;
  return true;
}

void MotorDrive::setTrim(uint8_t leftMax, uint8_t rightMax) {
  _leftMax  = leftMax;
  _rightMax = rightMax;
}

void MotorDrive::setMinDuty(uint8_t minPwm) { _minDuty = minPwm; }

void MotorDrive::setRampRate(uint16_t pctPerSec) {
  _rampRate = pctPerSec;
  if (_rampRate == 0 && (_curL != _tgtL || _curR != _tgtR)) {
    _curL = _tgtL;
    _curR = _tgtR;
    writeOutputs();
  }
}

void MotorDrive::setPwmRange(uint16_t maxValue) {
  _pwmRange = maxValue ? maxValue : 255;
  stop(false);
}

// ---------------- Phase 2: Calibration & Diagnostics ----------------

void MotorDrive::setMinPwm(uint8_t minPwm) {
  setMinDuty(minPwm);
}

void MotorDrive::setMotorTrim(uint8_t leftMax, uint8_t rightMax) {
  setTrim(leftMax, rightMax);
}

MotorDrive::DeadzoneResult MotorDrive::calibrateDeadzone(uint8_t startPwm,
                                                       uint8_t maxPwm,
                                                       uint16_t stepMs) {
  DeadzoneResult res{0, 0, _hasEncoders, false};
  if (maxPwm < startPwm) {
    uint8_t tmp = startPwm;
    startPwm = maxPwm;
    maxPwm = tmp;
  }

  stop(true);
  uint8_t savedMin = _minDuty;
  uint16_t savedRamp = _rampRate;
  _minDuty = 0;
  _rampRate = 0;

  // Channel 0 (Left)
  long startL = leftTicks();
  float startYaw = _yawDeg;
  for (uint16_t pwm = startPwm; pwm <= maxPwm; pwm += 2) {
    setPWM(scalePwm((uint8_t)pwm), 0);  // 0-255 scale -> PWM range
    unsigned long t0 = millis();
    while (millis() - t0 < stepMs) {
      update();
      yield();
    }
    bool moved = _hasEncoders
                     ? (labs(leftTicks() - startL) >= 3)
                     : (_hasGyro && fabsf(_yawDeg - startYaw) >= 2.0f);
    if (moved) {
      res.leftMinPwm = (uint8_t)pwm;
      break;
    }
  }
  stop(true);
  delay(150);

  // Channel 1 (Right)
  long startR = rightTicks();
  startYaw = _yawDeg;
  for (uint16_t pwm = startPwm; pwm <= maxPwm; pwm += 2) {
    setPWM(0, scalePwm((uint8_t)pwm));
    unsigned long t0 = millis();
    while (millis() - t0 < stepMs) {
      update();
      yield();
    }
    bool moved = _hasEncoders
                     ? (labs(rightTicks() - startR) >= 3)
                     : (_hasGyro && fabsf(_yawDeg - startYaw) >= 2.0f);
    if (moved) {
      res.rightMinPwm = (uint8_t)pwm;
      break;
    }
  }
  stop(true);

  _rampRate = savedRamp;
  uint8_t detectedMin = 0;
  if (res.leftMinPwm > 0 && res.rightMinPwm > 0) {
    detectedMin = (res.leftMinPwm < res.rightMinPwm) ? res.leftMinPwm : res.rightMinPwm;
    res.valid = true;
  } else if (res.leftMinPwm > 0) {
    detectedMin = res.leftMinPwm;
    res.valid = true;
  } else if (res.rightMinPwm > 0) {
    detectedMin = res.rightMinPwm;
    res.valid = true;
  }

  _minDuty = (detectedMin > 0) ? detectedMin : savedMin;
  return res;
}

void MotorDrive::printDiagnostics(Stream &out, DiagnosticsFormat fmt) const {
  float spdL = leftSpeed();
  float spdR = rightSpeed();
  bool commanded = (_tgtL != 0 || _tgtR != 0);
  bool slip = commanded && _hasEncoders && (fabsf(spdL) < 0.5f && fabsf(spdR) < 0.5f);

  if (fmt == DiagnosticsFormat::CSV) {
    out.print(millis());
    out.print(',');
    out.print(_curL, 1);
    out.print(',');
    out.print(_curR, 1);
    out.print(',');
    out.print(_tgtL);
    out.print(',');
    out.print(_tgtR);
    out.print(',');
    out.print(spdL, 2);
    out.print(',');
    out.print(spdR, 2);
    out.print(',');
    out.print(_yawDeg, 2);
    out.print(',');
    out.println(slip ? 1 : 0);
    return;
  }

  out.print(F("MD | L:"));
  out.print((long)_curL);
  out.print(F("->"));
  out.print(_tgtL);
  out.print(F(" ("));
  out.print(spdL, 1);
  out.print(F("cm/s) | R:"));
  out.print((long)_curR);
  out.print(F("->"));
  out.print(_tgtR);
  out.print(F(" ("));
  out.print(spdR, 1);
  out.print(F("cm/s) | yaw:"));
  out.print(_yawDeg, 1);
  out.print(F(" | slip:"));
  out.println(slip ? F("YES") : F("NO"));
}

// ---------------- Positional PID ----------------

void MotorDrive::setPositionPID(float kp, float ki, float kd, long toleranceTicks) {
  _posKp = kp;
  _posKi = ki;
  _posKd = kd;
  _posTolTicks = toleranceTicks < 0 ? 0 : toleranceTicks;
}

bool MotorDrive::moveToTicks(long leftTargetTicks, long rightTargetTicks, int maxSpeed) {
  if (!_hasEncoders) return false;
  cancelModes();
  _posTarget[0] = leftTargetTicks;
  _posTarget[1] = rightTargetTicks;
  _posPrevMeas[0] = leftTicks();
  _posPrevMeas[1] = rightTicks();
  _posInteg[0] = 0.0f;
  _posInteg[1] = 0.0f;
  _posMaxSpeed = constrain(abs(maxSpeed), 1, 100);
  _posLastMs = millis();
  _posPidActive = true;
  servicePositionPID(_posLastMs);
  return true;
}

bool MotorDrive::isMovingToPosition() const {
  return _posPidActive;
}

void MotorDrive::cancelPositionMove() {
  _posPidActive = false;
  stop(true);
}

void MotorDrive::servicePositionPID(unsigned long nowMs) {
  if (!_posPidActive) return;

  unsigned long dtMs = nowMs - _posLastMs;
  if (dtMs < 20) return;
  _posLastMs = nowMs;
  float dt = dtMs / 1000.0f;

  long meas[2] = {leftTicks(), rightTicks()};
  long err[2] = {_posTarget[0] - meas[0], _posTarget[1] - meas[1]};

  if (labs(err[0]) <= _posTolTicks && labs(err[1]) <= _posTolTicks) {
    _posPidActive = false;
    stop(true);
    return;
  }

  int outPct[2] = {0, 0};
  for (uint8_t i = 0; i < 2; i++) {
    if (labs(err[i]) <= _posTolTicks) {
      _posInteg[i] = 0.0f;
      outPct[i] = 0;
    } else {
      float pTerm = _posKp * (float)err[i];
      float dTerm = -_posKd * ((float)(meas[i] - _posPrevMeas[i]) / dt);
      float candidateInteg = _posInteg[i] + _posKi * (float)err[i] * dt;
      candidateInteg = constrain(candidateInteg, -(float)_posMaxSpeed, (float)_posMaxSpeed);

      float raw = pTerm + candidateInteg + dTerm;
      float clamped = constrain(raw, -(float)_posMaxSpeed, (float)_posMaxSpeed);
      if ((raw == clamped) || (raw > clamped && err[i] < 0) || (raw < clamped && err[i] > 0)) {
        _posInteg[i] = candidateInteg;
      }
      outPct[i] = (int)(clamped >= 0 ? clamped + 0.5f : clamped - 0.5f);
    }
    _posPrevMeas[i] = meas[i];
  }

  commandPct(outPct[0], outPct[1], false);
}

// ---------------- Output ----------------

long MotorDrive::scalePwm(uint8_t pwm) const {
  return ((long)pwm * (long)_pwmRange) / 255L;
}

long MotorDrive::pctToDuty(int pct, uint8_t maxPwm) const {
  int mag = abs(clampPct(pct));
  if (mag == 0) return 0;

  long maxD = scalePwm(maxPwm);
  long minD = scalePwm(_minDuty);
  if (minD > maxD) minD = maxD;

  long duty = (minD == 0)
                ? (mag * maxD) / 100L                          // same as 2.0.x
                : minD + ((long)(mag - 1) * (maxD - minD)) / 99L; // 1..100 -> min..max
  return (pct < 0) ? -duty : duty;
}

void MotorDrive::writeLevel(int pin, bool high, bool pwmPin) {
  if (pin < 0) return;
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ZEPHYR)
  // A pin used by analogWrite() stays on the PWM peripheral, so set levels the same way
  if (pwmPin) {
    analogWrite(pin, high ? _pwmRange : 0);
    return;
  }
#else
  (void)pwmPin;
#endif
  digitalWrite(pin, high ? HIGH : LOW);
}

void MotorDrive::writeChannel(int pinA, int pinB, int en, long signedDuty) {
  long duty = labs(signedDuty);
  int active = (signedDuty >= 0) ? pinA : pinB;
  int idle   = (signedDuty >= 0) ? pinB : pinA;

  if (en >= 0) {
    writeLevel(active, duty > 0, false);
    writeLevel(idle, false, false);
    analogWrite(en, (int)duty);
    return;
  }

  if (duty == 0) {
    writeLevel(pinA, false, true);
    writeLevel(pinB, false, true);
    return;
  }
  writeLevel(idle, false, true);
  analogWrite(active, (int)duty);
}

void MotorDrive::writeOutputs() {
  if (_curL != 0) MotorDriveISR::direction[0] = _curL > 0 ? 1 : -1;
  if (_curR != 0) MotorDriveISR::direction[1] = _curR > 0 ? 1 : -1;

  long dutyL = (long)_curL;
  long dutyR = (long)_curR;

  if (_driverMode == DRIVER_I2C && _i2cCb != nullptr && _i2cWire != nullptr) {
    _i2cCb(*_i2cWire, _i2cAddr, 0, (int16_t)constrain(dutyL, -32767L, 32767L), _i2cCtx);
    _i2cCb(*_i2cWire, _i2cAddr, 1, (int16_t)constrain(dutyR, -32767L, 32767L), _i2cCtx);
  } else {
    writeChannel(_in1, _in2, _enA, dutyL);
    writeChannel(_in3, _in4, _enB, dutyR);
    if (_has4WD) {
      writeChannel(_rlIn1, _rlIn2, _enRL, dutyL);
      writeChannel(_rrIn1, _rrIn2, _enRR, dutyR);
    }
  }

  for (uint8_t i = 0; i < _channelCount; i++) {
    const MotorChannel &ch = _channels[i];
    if (!ch.active) continue;
    long d = (ch.side == 0) ? dutyL : dutyR;
    if (ch.invert) d = -d;
    if (ch.useI2C) {
      if (_i2cCb != nullptr && _i2cWire != nullptr) {
        _i2cCb(*_i2cWire, _i2cAddr, ch.i2cChannel, (int16_t)constrain(d, -32767L, 32767L), _i2cCtx);
      }
    } else {
      writeChannel(ch.pinA, ch.pinB, ch.enPin, d);
    }
  }
}

void MotorDrive::command(long l, long r, long floorL, long floorR, bool ramped) {
  // Restart the ramp clock only if the previous ramp had finished
  if (_curL == _tgtL && _curR == _tgtR) _lastRampMs = millis();

  _tgtL = l;
  _tgtR = r;
  _floorL = floorL;
  _floorR = floorR;

  if (!ramped || _rampRate == 0) {
    _curL = l;
    _curR = r;
    writeOutputs();
  } else {
    serviceRamp(millis());
  }
}

void MotorDrive::commandPct(int leftPct, int rightPct, bool ramped) {
  long minD = scalePwm(_minDuty);
  long l = pctToDuty(leftPct, _leftMax);
  long r = pctToDuty(rightPct, _rightMax);
  long fl = min(minD, labs(l));
  long fr = min(minD, labs(r));
  command(l, r, fl, fr, ramped);
}

void MotorDrive::serviceRamp(unsigned long nowMs) {
  if (_rampRate == 0 || (_curL == _tgtL && _curR == _tgtR)) return;

  unsigned long dt = nowMs - _lastRampMs;
  if (dt == 0) return;
  _lastRampMs = nowMs;
  if (dt > MAX_RAMP_STEP_MS) dt = MAX_RAMP_STEP_MS;

  float step = (float)_rampRate * (float)_pwmRange * (float)dt / 100000.0f;
  _curL = approach(_curL, _tgtL, step, _floorL);
  _curR = approach(_curR, _tgtR, step, _floorR);
  writeOutputs();
}

// ---------------- Motion ----------------

void MotorDrive::cancelModes() {
  _turnState = TURN_IDLE;
  _straight = false;
  _headingMode = HEADING_IDLE;
  _magCal = false;
  _velocityActive = false;
  _posPidActive = false;
  _distActive = false;
}

void MotorDrive::driveTank(int leftPct, int rightPct) {
  cancelModes();
  commandPct(leftPct, rightPct, true);
}

void MotorDrive::forward(int p)  { driveTank(p, p); }
void MotorDrive::backward(int p) { driveTank(-p, -p); }
void MotorDrive::left(int p)     { driveTank(-p, p); }
void MotorDrive::right(int p)    { driveTank(p, -p); }

void MotorDrive::setPWM(long leftPwm, long rightPwm) {
  cancelModes();
  long m = _pwmRange;
  command(constrain(leftPwm, -m, m), constrain(rightPwm, -m, m), 0, 0, true);
}

void MotorDrive::stop(bool brake) {
  cancelModes();
  _curL = _curR = 0;
  _tgtL = _tgtR = 0;

  bool hasEn = (_enA >= 0);
  // 4-pin classic drivers coast, as in 2.0.x
  bool doBrake = brake && (hasEn || _driverMode == DRIVER_MX1508);

  if (_driverMode == DRIVER_I2C && _i2cCb != nullptr && _i2cWire != nullptr) {
    _i2cCb(*_i2cWire, _i2cAddr, 0, 0, _i2cCtx);
    _i2cCb(*_i2cWire, _i2cAddr, 1, 0, _i2cCtx);
  } else {
    writeLevel(_in1, doBrake, _enA < 0);
    writeLevel(_in2, doBrake, _enA < 0);
    writeLevel(_in3, doBrake, _enB < 0);
    writeLevel(_in4, doBrake, _enB < 0);
    if (_enA >= 0) analogWrite(_enA, doBrake ? _pwmRange : 0);
    if (_enB >= 0) analogWrite(_enB, doBrake ? _pwmRange : 0);

    if (_has4WD) {
      writeLevel(_rlIn1, doBrake, _enRL < 0);
      writeLevel(_rlIn2, doBrake, _enRL < 0);
      writeLevel(_rrIn1, doBrake, _enRR < 0);
      writeLevel(_rrIn2, doBrake, _enRR < 0);
      if (_enRL >= 0) analogWrite(_enRL, doBrake ? _pwmRange : 0);
      if (_enRR >= 0) analogWrite(_enRR, doBrake ? _pwmRange : 0);
    }
  }

  for (uint8_t i = 0; i < _channelCount; i++) {
    const MotorChannel &ch = _channels[i];
    if (!ch.active) continue;
    if (ch.useI2C) {
      if (_i2cCb != nullptr && _i2cWire != nullptr) {
        _i2cCb(*_i2cWire, _i2cAddr, ch.i2cChannel, 0, _i2cCtx);
      }
    } else {
      bool chBrake = brake && (ch.enPin >= 0 || _driverMode == DRIVER_MX1508);
      writeLevel(ch.pinA, chBrake, ch.enPin < 0);
      writeLevel(ch.pinB, chBrake, ch.enPin < 0);
      if (ch.enPin >= 0) analogWrite(ch.enPin, chBrake ? _pwmRange : 0);
    }
  }
}

bool MotorDrive::driveStraight(int speed) {
  speed = clampPct(speed);
  if (!headingAvailable() || speed == 0) {
    driveTank(speed, speed);
    return false;
  }
  if (!_straight) {  // latch the heading once, so calling this every loop is fine
    cancelModes();
    _straightHeading = _yawDeg;
    _straight = true;
  }
  _straightSpeed = speed;
  serviceStraight();
  return true;
}

void MotorDrive::serviceStraight() {
  if (!_straight) return;

  // Positive error = drifted left, so speed up the left wheel
  float corr = _headingGain * (_yawDeg - _straightHeading);
  float limit = min((float)_maxCorrection, (float)abs(_straightSpeed));
  corr = constrain(corr, -limit, limit);

  int c = (int)(corr >= 0 ? corr + 0.5f : corr - 0.5f);
  commandPct(_straightSpeed + c, _straightSpeed - c, true);
}

void MotorDrive::setHeadingGain(float pctPerDeg, uint8_t maxCorrectionPct) {
  _headingGain = pctPerDeg;
  _maxCorrection = maxCorrectionPct;
}

void MotorDrive::setGyroInverted(bool inverted) {
  _gyroInverted = inverted;
  _headingValid = false;
}

// ---------------- Sonar ----------------

int MotorDrive::median(int* buf, int count) {
  for (int i = 0; i < count - 1; i++) {
    for (int j = 0; j < count - i - 1; j++) {
      if (buf[j] > buf[j + 1]) {
        int tmp = buf[j];
        buf[j] = buf[j + 1];
        buf[j + 1] = tmp;
      }
    }
  }
  return buf[count / 2];
}

int MotorDrive::distance(int samples) {
  if (!_hasSensor) return 999;
  int count = constrain(samples, 1, (int)MAX_SAMPLES);

  if (_echoMode) {  // same result, but motion keeps updating while we wait
    _pingActive = false;
    startDistance(count);
    while (_pingActive) {
      update();
      yield();
    }
    return _lastDistance;
  }

  int buf[MAX_SAMPLES];
  for (int i = 0; i < count; i++) {
    int cm = _ping(_sonar);
    buf[i] = (cm == 0) ? 999 : cm;
    _lastPingMs = millis();
    if (i + 1 < count) {
      // Wait between pings while gyro, turn and ramp keep running
      while (millis() - _lastPingMs < 12) {
        update();
        yield();
      }
    }
  }
  return median(buf, count);
}

bool MotorDrive::startDistance(int samples) {
  if (!_hasSensor || _pingActive) return false;
  _pingTarget = (uint8_t)constrain(samples, 1, (int)MAX_SAMPLES);
  _pingCount = 0;
  _pingReady = false;
  _pingActive = true;
  servicePing();
  return true;
}

void MotorDrive::servicePing() {
  if (_echoMode) {
    serviceEcho();
    return;
  }
  if (!_pingActive || millis() - _lastPingMs < PING_INTERVAL_MS) return;

  int cm = _ping(_sonar);
  _lastPingMs = millis();
  storePing((cm == 0) ? 999 : cm);
}

void MotorDrive::storePing(int cm) {
  _pingBuf[_pingCount++] = cm;

  if (_pingCount >= _pingTarget) {
    _lastDistance = median(_pingBuf, _pingCount);
    _pingActive = false;
    _pingReady = true;
  }
}

bool MotorDrive::distanceReady() const { return _pingReady; }
int MotorDrive::lastDistance() const { return _lastDistance; }

void MotorDrive::smartNavigate(int speed, int minDistance) {
  update();
  if (!_hasSensor) {
    forward(speed);
    return;
  }

  unsigned long now = millis();

  switch (_navState) {
    case NAV_FORWARD: {
      if (!_navPinging) _navPinging = startDistance(1) || _pingActive;
      if (_navPinging && _pingReady) {
        _navPinging = false;
        if (_lastDistance < minDistance && _lastDistance > 0) {
          stop(true);
          backward(speed);
          _movementTimer = now;
          _navState = NAV_BACKING_UP;
          break;
        }
      }
      forward(speed);
      break;
    }

    case NAV_BACKING_UP:
      if (now - _movementTimer >= 500) {
        _navGyroTurn = headingAvailable();
        if (_navGyroTurn) turnAngle(-90.0f, speed);
        else              left(speed);
        _movementTimer = now;
        _navState = NAV_TURNING_LEFT;
      }
      break;

    case NAV_TURNING_LEFT: {
      bool done = _navGyroTurn ? !isTurning() : (now - _movementTimer >= 400);
      if (done) {
        forward(speed);
        _navState = NAV_FORWARD;
      }
      break;
    }
  }
}

// ---------------- IMU ----------------

void MotorDrive::finishGyroBegin() {
  _hasGyro = true;
  _hasCompass = false;
  _headingValid = false;
  _yawDeg = _odomYaw = 0.0f;
  _lastGyroMs = millis();
}

bool MotorDrive::beginGyro(uint8_t mpuAddr, TwoWire &wirePort) {
  _hasGyro = false;
  if (!imu.begin(mpuAddr, wirePort)) return false;
  finishGyroBegin();
  return true;
}

bool MotorDrive::beginGyroSPI(int csPin, SPIClass &spiPort, uint32_t dataHz) {
  _hasGyro = false;
  if (!imu.beginSPI(csPin, spiPort, dataHz)) return false;
  finishGyroBegin();
  return true;
}

void MotorDrive::sleep() {
  stop(false);
  _calibrating = false;
  imu.sleep();
}

void MotorDrive::wake() {
  imu.wake();
  _lastGyroMs = millis();
  _headingValid = false;
}

void MotorDrive::startGyroCalibration(uint16_t samples, uint16_t intervalMs) {
  if (!_hasGyro) return;
  stop(true);
  _calibrating = true;
  _calibTargetSamples = (samples == 0) ? 1 : samples;
  _calibCount = 0;
  _calibIntervalMs = intervalMs;
  _calibSumRaw = 0;
  _lastCalibMs = millis();
}

void MotorDrive::turnAngle(float targetDeg, int speed, unsigned long fallbackMs) {
  _turnTargetDeg = targetDeg;
  _turnAccumDeg = 0.0f;
  _turnSpeed = speed;
  _fallbackMs = fallbackMs;
  _turnStartMs = millis();
  _lastGyroMs = _turnStartMs;

  if (!headingAvailable() || fabsf(targetDeg) < 0.5f) {
    _turnState = TURN_IDLE;
    return;
  }

  cancelModes();
  _turnState = TURN_IN_PROGRESS;
  int s = (targetDeg > 0.0f) ? speed : -speed;
  commandPct(s, -s, false);
}

void MotorDrive::cancelTurn() {
  _calibrating = false;
  stop(true);
}

void MotorDrive::updateGyroIntegration(unsigned long nowMs) {
  if (!_hasGyro) return;
  if (imu.isSleeping()) {
    _lastGyroMs = nowMs;
    return;
  }
  int16_t raw = 0;

  if (_calibrating) {
    if (nowMs - _lastCalibMs < _calibIntervalMs) return;
    _lastCalibMs = nowMs;
    if (!imu.readGyroZRaw(raw)) return;
    _calibSumRaw += raw;
    if (++_calibCount >= _calibTargetSamples) {
      _gyroZOffsetDps = ((float)_calibSumRaw / _calibCount) / imu.gyroLsbPerDps();
      _calibrating = false;
      if (!_extActive) _yawDeg = _odomYaw = 0.0f;
      _lastGyroMs = nowMs;
    }
    return;
  }

  if (_extActive) return;  // setExternalYaw() supplies rotation

  unsigned long dtMs = nowMs - _lastGyroMs;
  if (dtMs == 0) return;
  _lastGyroMs = nowMs;
  if (!imu.readGyroZRaw(raw)) return;

  float dps = ((float)raw / imu.gyroLsbPerDps()) - _gyroZOffsetDps;
  if (fabsf(dps) < _deadbandDps) dps = 0.0f;
  if (_gyroInverted) dps = -dps;

  applyYawDelta(dps * ((float)dtMs / 1000.0f));
}

void MotorDrive::updateTurnState(unsigned long nowMs) {
  if (_turnState != TURN_IN_PROGRESS) return;

  float remaining = fabsf(_turnTargetDeg) - fabsf(_turnAccumDeg);

  if (remaining <= _toleranceDeg || nowMs - _turnStartMs >= _fallbackMs) {
    stop(true);
    return;
  }

  int s = _turnSpeed;
  if (remaining < _slowAngleDeg && s > _slowSpeed) s = _slowSpeed;
  if (_turnTargetDeg < 0.0f) s = -s;
  commandPct(s, -s, false);
}

void MotorDrive::update() {
  unsigned long nowMs = millis();
  updateGyroIntegration(nowMs);
  checkYawSource();
  updateTurnState(nowMs);
  serviceCompass(nowMs);
  serviceHeading(nowMs);
  serviceStraight();
  serviceOdometry();
  serviceVelocity(millis());
  servicePositionPID(millis());
  serviceDistance(millis());
  serviceRamp(millis());  // fresh time: the steps above can restart the ramp clock
  servicePing();
}

void MotorDrive::setGyroDeadband(float dps) { _deadbandDps = fabsf(dps); }

void MotorDrive::setTurnSlowdown(float angleDeg, int speed) {
  _slowAngleDeg = angleDeg;
  _slowSpeed = constrain(speed, 0, 100);
}

void MotorDrive::setTurnTolerance(float deg) { _toleranceDeg = fabsf(deg); }

bool MotorDrive::isCalibrating() const { return _calibrating; }
bool MotorDrive::isTurning() const { return _turnState == TURN_IN_PROGRESS; }
bool MotorDrive::isDrivingStraight() const { return _straight; }
bool MotorDrive::hasGyro() const { return _hasGyro; }
ImuModel MotorDrive::imuModel() const { return imu.model(); }
float MotorDrive::getYawDeg() const { return _yawDeg; }

// ---------------- Compass ----------------

bool MotorDrive::beginCompass() {
  _hasCompass = _hasGyro && imu.beginMag();
  _headingValid = false;
  return _hasCompass;
}

void MotorDrive::startCompassCalibration(int spinSpeed, unsigned long durationMs) {
  if (!_hasCompass) return;
  stop(false);
  _calibrating = false;
  _magCal = true;
  _magSamples = 0;
  _magCalStartMs = millis();
  _magCalDurationMs = durationMs;
  int s = clampPct(spinSpeed);
  if (s != 0) commandPct(s, -s, false);
}

void MotorDrive::finishCompassCalibration() {
  float rx = (_maxX - _minX) / 2.0f;
  float ry = (_maxY - _minY) / 2.0f;
  // Too small a swing means the robot did not turn far enough: keep the old values
  if (_magSamples > 20 && rx > 5.0f && ry > 5.0f) {
    float avg = (rx + ry) / 2.0f;
    _cal.offsetX = (_maxX + _minX) / 2.0f;
    _cal.offsetY = (_maxY + _minY) / 2.0f;
    _cal.scaleX = avg / rx;
    _cal.scaleY = avg / ry;
    _magCalibrated = true;
  }
  _headingValid = false;
  stop(true);
}

void MotorDrive::serviceCompass(unsigned long nowMs) {
  if (_magCal && nowMs - _magCalStartMs >= _magCalDurationMs) finishCompassCalibration();
  if (!_hasCompass || imu.isSleeping() || nowMs - _lastPollMs < 10) return;
  _lastPollMs = nowMs;

  float x, y, z;
  if (!imu.readMag(x, y, z)) return;
  if (_gyroInverted) y = -y;  // chip mounted face down
  _lastMagMs = nowMs;

  if (_magCal) {
    if (_magSamples == 0) { _minX = _maxX = x; _minY = _maxY = y; }
    if (x < _minX) _minX = x;
    if (x > _maxX) _maxX = x;
    if (y < _minY) _minY = y;
    if (y > _maxY) _maxY = y;
    _magSamples++;
    return;
  }

  // Robot level, X forward, Y left
  float hx = (x - _cal.offsetX) * _cal.scaleX;
  float hy = (y - _cal.offsetY) * _cal.scaleY;
  float mag = wrap360(atan2(hy, hx) * 57.29578f);

  if (!_headingValid) {
    _heading = mag;
    _headingValid = true;
  } else {
    _heading = wrap360(_heading + _filterWeight * wrap180(mag - _heading));
  }
}

bool MotorDrive::pointTo(float headingDeg, int speed, unsigned long timeoutMs) {
  if (!_hasCompass || imu.isSleeping() || _calibrating || _magCal) return false;
  if (isPointing() && fabsf(wrap180(headingDeg - _targetHeading)) < 0.5f) {
    _headingSpeed = constrain(speed, 0, 100);  // repeat call: keep the timeout running
    return true;
  }
  cancelModes();
  _targetHeading = wrap360(headingDeg);
  _headingSpeed = constrain(speed, 0, 100);
  _headingLimitMs = timeoutMs;
  _headingStartMs = millis();
  if (!_headingValid) _lastMagMs = _headingStartMs;
  _moveAfterAlign = false;
  _headingFailed = false;
  _headingMode = HEADING_ALIGN;
  return true;
}

bool MotorDrive::moveTo(float headingDeg, int speed, unsigned long durationMs) {
  if (isMovingToHeading() && fabsf(wrap180(headingDeg - _targetHeading)) < 0.5f) {
    _headingSpeed = constrain(speed, 0, 100);  // repeat call: don't realign or restart the timer
    _moveDurationMs = durationMs;
    return true;
  }
  if (!pointTo(headingDeg, speed)) return false;
  _moveAfterAlign = true;
  _moveDurationMs = durationMs;
  return true;
}

void MotorDrive::serviceHeading(unsigned long nowMs) {
  if (_headingMode == HEADING_IDLE) return;

  if (nowMs - _lastMagMs > 500) {  // never steer on stale data
    stop(true);
    _headingFailed = true;
    return;
  }
  if (!_headingValid) return;

  float err = wrap180(_targetHeading - getHeading());  // positive = turn right

  if (_headingMode == HEADING_ALIGN) {
    if (fabsf(err) <= _headingTolDeg) {
      if (!_moveAfterAlign) {
        stop(true);
        return;
      }
      _headingMode = HEADING_MOVE;
      _headingStartMs = nowMs;
    } else if (nowMs - _headingStartMs >= _headingLimitMs) {
      stop(true);
      _headingFailed = true;
      return;
    } else {
      int s = _headingSpeed;
      if (fabsf(err) < _slowAngleDeg && s > _slowSpeed) s = _slowSpeed;
      if (err < 0.0f) s = -s;
      commandPct(s, -s, false);
      return;
    }
  }

  if (_moveDurationMs != 0 && nowMs - _headingStartMs >= _moveDurationMs) {
    stop(true);
    return;
  }
  float limit = min((float)_maxCorrection, (float)_headingSpeed);
  float corr = constrain(_headingGain * err, -limit, limit);
  int k = (int)(corr >= 0 ? corr + 0.5f : corr - 0.5f);
  commandPct(_headingSpeed + k, _headingSpeed - k, true);
}

void MotorDrive::setMoveSpeed(int speed) { _headingSpeed = constrain(speed, 0, 100); }

float MotorDrive::getHeading() const {
  if (!_headingValid) return -1.0f;
  return wrap360(_heading + _declination + _compassOffset);
}

void MotorDrive::setCompassCalibration(const CompassCalibration &cal) {
  _cal = cal;
  _magCalibrated = true;
  _headingValid = false;
}

void MotorDrive::setCompassFilter(float weight) { _filterWeight = constrain(weight, 0.01f, 1.0f); }
void MotorDrive::setDeclination(float deg) { _declination = deg; }
void MotorDrive::setCompassOffset(float deg) { _compassOffset = deg; }
void MotorDrive::setHeadingTolerance(float deg) { _headingTolDeg = fabsf(deg); }
CompassCalibration MotorDrive::getCompassCalibration() const { return _cal; }
bool MotorDrive::hasCompass() const { return _hasCompass; }
bool MotorDrive::headingReady() const { return _headingValid; }
bool MotorDrive::isCompassCalibrating() const { return _magCal; }
bool MotorDrive::isCompassCalibrated() const { return _magCalibrated; }
bool MotorDrive::isPointing() const { return _headingMode == HEADING_ALIGN && !_moveAfterAlign; }
bool MotorDrive::isMovingToHeading() const { return _headingMode != HEADING_IDLE && _moveAfterAlign; }
bool MotorDrive::headingFailed() const { return _headingFailed; }
