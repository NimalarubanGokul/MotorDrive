// Encoders, odometry, closed-loop motion, kinematics, external yaw and echo sensor.
#ifndef MOTORDRIVE_NO_NEWPING
  #define MOTORDRIVE_NO_NEWPING
#endif
#include "MotorDrive.h"

using namespace MotorDriveISR;

namespace {
  constexpr float CM_PI = 3.14159265f;
  constexpr unsigned long SPEED_INTERVAL_MS = 50;
  constexpr unsigned long STALL_MS = 1000;
  constexpr unsigned long ECHO_GAP_MS = 30;

  float wrapAngle(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
  }

  int roundInt(float v) { return (int)(v >= 0 ? v + 0.5f : v - 0.5f); }

  void readEncoder(uint8_t i, long &count, unsigned long &lastUs) {
    noInterrupts();
    count = ticks[i];
    lastUs = tickUs[i];
    interrupts();
  }
}

// ---------------- External yaw ----------------

void MotorDrive::setExternalYaw(float yawDeg) {
  if (!isfinite(yawDeg)) return;
  unsigned long now = millis();

  if (_extActive) {
    float delta = wrapAngle(yawDeg - _extLast);
    if (_extInverted) delta = -delta;
    applyYawDelta(delta);
  }
  _extActive = true;
  _extLast = yawDeg;
  _extMs = now;
}

void MotorDrive::setExternalYawInverted(bool inverted) { _extInverted = inverted; }
void MotorDrive::setExternalYawTimeout(unsigned long ms) { _extTimeoutMs = ms; }

void MotorDrive::useInternalYaw() {
  _extActive = false;
  _lastGyroMs = millis();
}

bool MotorDrive::headingAvailable() const {
  if (_extActive) return millis() - _extMs <= _extTimeoutMs;
  return _hasGyro && !_calibrating && !imu.isSleeping();
}

void MotorDrive::applyYawDelta(float deltaDeg) {
  _yawDeg += deltaDeg;
  _heading -= deltaDeg;  // yaw is CCW, compass is CW
  while (_heading >= 360.0f) _heading -= 360.0f;
  while (_heading < 0.0f) _heading += 360.0f;
  if (_turnState == TURN_IN_PROGRESS) _turnAccumDeg += deltaDeg;
}

// Never steer on a yaw source that has stopped reporting
void MotorDrive::checkYawSource() {
  bool usingYaw = _turnState == TURN_IN_PROGRESS || _straight || (_distActive && _distUsesYaw);
  if (usingYaw && !headingAvailable()) stop(true);
}

// ---------------- Encoders and odometry ----------------

bool MotorDrive::attachEncoders(int leftA, int rightA, int leftB, int rightB) {
  int irqL = digitalPinToInterrupt(leftA);
  int irqR = digitalPinToInterrupt(rightA);
  if (irqL < 0 || irqR < 0 || leftA == rightA) return false;

  pinB[0] = leftB;
  pinB[1] = rightB;
  pinMode(leftA, INPUT_PULLUP);
  pinMode(rightA, INPUT_PULLUP);
  if (leftB >= 0) pinMode(leftB, INPUT_PULLUP);
  if (rightB >= 0) pinMode(rightB, INPUT_PULLUP);

  attachInterrupt(irqL, leftTick, RISING);
  attachInterrupt(irqR, rightTick, RISING);
  _hasEncoders = true;
  resetEncoders();
  return true;
}

void MotorDrive::setEncoderInverted(bool leftInv, bool rightInv) {
  inverted[0] = leftInv;
  inverted[1] = rightInv;
}

void MotorDrive::setEncoderDebounce(unsigned long us) { debounceUs = us; }

void MotorDrive::setOdometry(float wheelDiameterCm, float ticksPerRev, float trackWidthCm) {
  if (wheelDiameterCm <= 0 || ticksPerRev <= 0) return;
  _circumferenceCm = CM_PI * wheelDiameterCm;
  _cmPerTick = _circumferenceCm / ticksPerRev;
  setTrackWidth(trackWidthCm);
  resetOdometry();
}

void MotorDrive::setTrackWidth(float cm) { _trackCm = cm > 0 ? cm : 0; }

void MotorDrive::resetEncoders() {
  noInterrupts();
  ticks[0] = 0;
  ticks[1] = 0;
  interrupts();
  _odomTicks[0] = _odomTicks[1] = 0;
  _speedTicks[0] = _speedTicks[1] = 0;
  _speed[0] = _speed[1] = 0;
}

void MotorDrive::resetOdometry() {
  resetEncoders();
  _x = _y = _theta = _travelCm = 0;
  _odomYaw = _yawDeg;
}

long MotorDrive::leftTicks() const {
  long c; unsigned long t;
  readEncoder(0, c, t);
  return c;
}

long MotorDrive::rightTicks() const {
  long c; unsigned long t;
  readEncoder(1, c, t);
  return c;
}

Pose MotorDrive::getPose() const {
  Pose p = {_x, _y, _theta};
  return p;
}

float MotorDrive::getDistanceCm() const { return _travelCm; }
float MotorDrive::leftSpeed() const { return _speed[0]; }
float MotorDrive::rightSpeed() const { return _speed[1]; }
float MotorDrive::leftRPM() const  { return _circumferenceCm > 0 ? _speed[0] * 60.0f / _circumferenceCm : 0; }
float MotorDrive::rightRPM() const { return _circumferenceCm > 0 ? _speed[1] * 60.0f / _circumferenceCm : 0; }

void MotorDrive::serviceOdometry() {
  if (!_hasEncoders || _cmPerTick <= 0) return;

  long l = leftTicks(), r = rightTicks();
  float dl = (l - _odomTicks[0]) * _cmPerTick;
  float dr = (r - _odomTicks[1]) * _cmPerTick;
  _odomTicks[0] = l;
  _odomTicks[1] = r;

  // Prefer the gyro / external yaw for rotation; wheels slip
  float dTheta = 0;
  if (headingAvailable()) dTheta = _yawDeg - _odomYaw;
  else if (_trackCm > 0)  dTheta = (dr - dl) / _trackCm * 57.29578f;
  _odomYaw = _yawDeg;

  if (dl != 0 || dr != 0) {
    float d = (dl + dr) * 0.5f;
    float mid = (_theta + dTheta * 0.5f) / 57.29578f;
    _x += d * cos(mid);
    _y += d * sin(mid);
    _travelCm += d;
  }
  _theta = wrapAngle(_theta + dTheta);
}

// ---------------- Wheel speed control ----------------

void MotorDrive::setMaxWheelSpeed(float cmPerSec) { if (cmPerSec > 0) _maxSpeed = cmPerSec; }

void MotorDrive::setVelocityPID(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
}

void MotorDrive::setCommandTimeout(unsigned long ms) { _cmdTimeoutMs = ms; }

void MotorDrive::setWheelSpeed(float leftCmS, float rightCmS) {
  // Scale both sides together so the curve keeps its shape
  float peak = max(fabsf(leftCmS), fabsf(rightCmS));
  if (peak > _maxSpeed) {
    leftCmS *= _maxSpeed / peak;
    rightCmS *= _maxSpeed / peak;
  }

  if (!_velocityActive) {
    cancelModes();
    _velocityActive = true;
    _speedFault = false;
    _integ[0] = _integ[1] = 0;
    _target[0] = _target[1] = 0;
    _pidPrev[0] = _speed[0];
    _pidPrev[1] = _speed[1];
  }

  float wanted[2] = {leftCmS, rightCmS};
  for (uint8_t i = 0; i < 2; i++) {
    if (wanted[i] == 0 || wanted[i] * _target[i] < 0) _integ[i] = 0;
    if (wanted[i] != 0 && _target[i] == 0) _targetStartMs[i] = millis();
    _target[i] = wanted[i];
  }
  _cmdMs = millis();
  driveVelocity(0);  // apply feed-forward now
}

void MotorDrive::setWheelRPM(float leftRpm, float rightRpm) {
  if (_circumferenceCm <= 0) return;
  setWheelSpeed(leftRpm * _circumferenceCm / 60.0f, rightRpm * _circumferenceCm / 60.0f);
}

bool MotorDrive::setWheelVelocity(float linearMps, float angularRadps) {
  if (angularRadps != 0 && _trackCm <= 0) return false;
  float v = linearMps * 100.0f;
  float diff = angularRadps * _trackCm * 0.5f;  // positive = turn left (ROS)
  setWheelSpeed(v - diff, v + diff);
  return true;
}

void MotorDrive::driveVelocity(float dt) {
  int out[2];
  bool closed = _hasEncoders && _cmPerTick > 0;

  for (uint8_t i = 0; i < 2; i++) {
    float t = _target[i];
    if (t == 0) {
      out[i] = 0;
      _integ[i] = 0;
      continue;
    }
    float u = t / _maxSpeed * 100.0f;  // feed-forward
    if (closed) {
      float err = t - _speed[i];
      if (dt > 0) _integ[i] = constrain(_integ[i] + _ki * err * dt, -50.0f, 50.0f);
      u += _kp * err + _integ[i];
      if (dt > 0) u -= _kd * (_speed[i] - _pidPrev[i]) / dt;
    }
    if (dt > 0) _pidPrev[i] = _speed[i];
    u = (t > 0) ? constrain(u, 0.0f, 100.0f) : constrain(u, -100.0f, 0.0f);
    out[i] = roundInt(u);
  }
  commandPct(out[0], out[1], false);
}

void MotorDrive::serviceVelocity(unsigned long nowMs) {
  // Speed is measured whenever encoders are fitted
  unsigned long elapsed = nowMs - _speedMs;
  bool sampled = false;
  float dt = elapsed / 1000.0f;

  if (elapsed >= SPEED_INTERVAL_MS) {
    _speedMs = nowMs;
    sampled = true;
    for (uint8_t i = 0; _hasEncoders && i < 2; i++) {
      long c; unsigned long t;
      readEncoder(i, c, t);
      long delta = c - _speedTicks[i];
      if (delta != 0) {
        // Time between ticks is far more precise than ticks per interval
        unsigned long span = t - _speedTickUs[i];
        if (span == 0 || span > 500000UL) span = elapsed * 1000UL;
        float v = delta * _cmPerTick * 1000000.0f / span;
        _speed[i] = (_speed[i] == 0) ? v : 0.5f * (_speed[i] + v);
        _speedTicks[i] = c;
        _speedTickUs[i] = t;
      } else {
        unsigned long quiet = micros() - _speedTickUs[i];
        if (quiet > 500000UL) {
          _speed[i] = 0;
        } else if (quiet > 0) {
          float bound = _cmPerTick * 1000000.0f / quiet;
          _speed[i] = constrain(_speed[i], -bound, bound);
        }
      }
    }
  }

  if (!_velocityActive) return;

  if (_cmdTimeoutMs != 0 && nowMs - _cmdMs > _cmdTimeoutMs) {
    stop(false);
    return;
  }
  if (!sampled) return;

  // A dead encoder would wind the PID up to full power
  if (_hasEncoders && _cmPerTick > 0) {
    for (uint8_t i = 0; i < 2; i++) {
      long duty = labs((long)(i == 0 ? _curL : _curR));
      bool pushing = _target[i] != 0 && duty * 5 >= (long)_pwmRange * 2;  // 40 %
      unsigned long sinceTickMs = (micros() - tickTime(i)) / 1000UL;
      if (pushing && nowMs - _targetStartMs[i] > STALL_MS && sinceTickMs > STALL_MS) {
        stop(true);
        _speedFault = true;
        return;
      }
    }
  }
  driveVelocity(dt > 0.2f ? 0.2f : dt);
}

unsigned long MotorDrive::tickTime(uint8_t i) const {
  long c; unsigned long t;
  readEncoder(i, c, t);
  return t;
}

bool MotorDrive::speedFault() const { return _speedFault; }

// ---------------- Distance moves ----------------

bool MotorDrive::moveDistance(float cm, int speed) {
  if (!_hasEncoders || _cmPerTick <= 0 || cm == 0) return false;
  cancelModes();
  _distActive = true;
  _moveFailed = false;
  _distGoalCm = fabsf(cm);
  _distSign = cm > 0 ? 1 : -1;
  _distSpeed = constrain(abs(speed), 1, 100);
  _distStart[0] = leftTicks();
  _distStart[1] = rightTicks();
  _distLast[0] = _distStart[0];
  _distLast[1] = _distStart[1];
  _distTickMs[0] = _distTickMs[1] = millis();
  _distUsesYaw = headingAvailable();
  _distYaw = _yawDeg;
  direction[0] = _distSign;
  direction[1] = _distSign;
  serviceDistance(millis());
  return true;
}

void MotorDrive::serviceDistance(unsigned long nowMs) {
  if (!_distActive) return;

  long now[2] = {leftTicks(), rightTicks()};
  float done[2];
  for (uint8_t i = 0; i < 2; i++) {
    done[i] = labs(now[i] - _distStart[i]) * _cmPerTick;
    if (now[i] != _distLast[i]) {
      _distLast[i] = now[i];
      _distTickMs[i] = nowMs;
    } else if (nowMs - _distTickMs[i] > STALL_MS) {
      stop(true);
      _moveFailed = true;  // stalled or encoder disconnected
      return;
    }
  }

  float remaining = _distGoalCm - (done[0] + done[1]) * 0.5f;
  if (remaining <= 0) {
    stop(true);
    return;
  }

  int s = _distSpeed;
  if (remaining < 8.0f && s > _slowSpeed) s = _slowSpeed;

  int left = s * _distSign, right = s * _distSign;
  float limit = min((float)_maxCorrection, (float)s);
  if (_distUsesYaw) {
    int c = roundInt(constrain(_headingGain * (_yawDeg - _distYaw), -limit, limit));
    left += c;
    right -= c;
  } else {
    // Balance the wheels: speed up whichever side has covered less
    int c = roundInt(constrain(5.0f * (done[1] - done[0]), -limit, limit));
    left += c * _distSign;
    right -= c * _distSign;
  }
  commandPct(left, right, true);
}

bool MotorDrive::isMovingDistance() const { return _distActive; }
bool MotorDrive::moveFailed() const { return _moveFailed; }

// ---------------- Arcade ----------------

void MotorDrive::driveArcade(int throttle, int turn) {
  int t = constrain(throttle, -100, 100);
  int s = constrain(turn, -100, 100);
  int l = t + s, r = t - s;  // positive turn = right
  int peak = max(abs(l), abs(r));
  if (peak > 100) {
    l = (long)l * 100 / peak;
    r = (long)r * 100 / peak;
  }
  driveTank(l, r);
}

// ---------------- Non-blocking echo sensor ----------------

bool MotorDrive::beginEchoImpl(int trig, int echo, int maxDistCm, bool pinChange) {
  int irq = digitalPinToInterrupt(echo);
  echoPin = echo;
  echoState = 0;
  pinMode(trig, OUTPUT);
  digitalWrite(trig, LOW);
  pinMode(echo, INPUT);

  if (irq >= 0) {
    attachInterrupt(irq, echoChange, CHANGE);
  } else {
#if defined(ARDUINO_ARCH_AVR) && defined(digitalPinToPCICR)
    if (!pinChange || digitalPinToPCICR(echo) == 0) return false;
    *digitalPinToPCMSK(echo) |= _BV(digitalPinToPCMSKbit(echo));
    *digitalPinToPCICR(echo) |= _BV(digitalPinToPCICRbit(echo));
#else
    (void)pinChange;
    return false;
#endif
  }

  _trigPin = trig;
  _maxDistCm = constrain(maxDistCm, 2, 400);
  _echoMode = true;
  _hasSensor = true;
  _pingActive = false;
  return true;
}

void MotorDrive::serviceEcho() {
  if (!_pingActive) return;
  int cm = -1;

  if (echoState == 0) {
    // Start the next ping once old echoes have died and the echo line is low
    if (millis() - _lastPingMs < ECHO_GAP_MS || digitalRead(echoPin)) {
      if (millis() - _lastPingMs > 300) cm = 999;  // echo stuck high
      if (cm < 0) return;
    } else {
      echoState = 1;
      digitalWrite(_trigPin, HIGH);
      delayMicroseconds(10);
      digitalWrite(_trigPin, LOW);
      _trigUs = micros();
      return;
    }
  } else if (echoState == 3) {
    noInterrupts();
    unsigned long width = echoWidthUs;
    interrupts();
    cm = (int)(width / 58UL);
    if (cm <= 0 || cm > _maxDistCm) cm = 999;
  } else if (micros() - _trigUs > (unsigned long)_maxDistCm * 58UL + 5000UL) {
    cm = 999;  // nothing in range
  } else {
    return;
  }

  echoState = 0;
  _lastPingMs = millis();
  storePing(cm);
}
