#include "MotorDrive.h"

namespace {
  constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
  constexpr uint8_t REG_CONFIG       = 0x1A;
  constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
  constexpr uint8_t REG_GYRO_ZOUT_H  = 0x47;
  constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
  constexpr uint8_t REG_WHO_AM_I     = 0x75;

  constexpr uint8_t MAX_MEDIAN_SAMPLES = 9;

  uint8_t percentToDuty(int pct, uint8_t maxDuty) {
    int clamped = pct;
    if (clamped < 0) clamped = 0;
    if (clamped > 100) clamped = 100;
    return (uint8_t)(((long)clamped * (long)maxDuty) / 100L);
  }
}

MotorDrive::MotorDrive(int in1, int in2, int in3, int in4, DriverMode mode)
  : _in1(in1), _in2(in2), _in3(in3), _in4(in4), _driverMode(mode) {
#if MOTORDRIVE_HAS_NEWPING
  _sonar = nullptr;
#endif
  _hasSensor = false;
}

#if MOTORDRIVE_HAS_NEWPING
MotorDrive::MotorDrive(int in1, int in2, int in3, int in4,
                       int trig, int echo, int maxDist,
                       DriverMode mode)
  : _in1(in1), _in2(in2), _in3(in3), _in4(in4), _driverMode(mode) {
  _sonar = new NewPing(trig, echo, maxDist);
  _hasSensor = (_sonar != nullptr);
}
#endif

MotorDrive::~MotorDrive() {
#if MOTORDRIVE_HAS_NEWPING
  if (_sonar) {
    delete _sonar;
    _sonar = nullptr;
  }
#endif
}

void MotorDrive::begin() {
  pinMode(_in1, OUTPUT);
  pinMode(_in2, OUTPUT);
  pinMode(_in3, OUTPUT);
  pinMode(_in4, OUTPUT);
  stop(false);
}

void MotorDrive::setTrim(uint8_t leftMax, uint8_t rightMax) {
  _leftMax  = leftMax;
  _rightMax = rightMax;
}

void MotorDrive::setDriverMode(DriverMode mode) {
  _driverMode = mode;
  stop(false);
}

void MotorDrive::writeChannel(int pinA, int pinB, uint8_t duty, bool brakeOnZero) {
  if (duty == 0) {
    if (_driverMode == DRIVER_MX1508 && brakeOnZero) {
      digitalWrite(pinA, HIGH);
      digitalWrite(pinB, HIGH);
    } else {
      digitalWrite(pinA, LOW);
      digitalWrite(pinB, LOW);
    }
    return;
  }

  if (_driverMode == DRIVER_MX1508) {
    analogWrite(pinA, duty);
    digitalWrite(pinB, LOW);
  } else {
    analogWrite(pinA, duty);
    digitalWrite(pinB, LOW);
  }
}

void MotorDrive::driveTank(int leftSignedPct, int rightSignedPct) {
  uint8_t lDuty = percentToDuty(abs(leftSignedPct), _leftMax);
  uint8_t rDuty = percentToDuty(abs(rightSignedPct), _rightMax);

  if (leftSignedPct >= 0) {
    writeChannel(_in1, _in2, lDuty, false);
  } else {
    writeChannel(_in2, _in1, lDuty, false);
  }

  if (rightSignedPct >= 0) {
    writeChannel(_in3, _in4, rDuty, false);
  } else {
    writeChannel(_in4, _in3, rDuty, false);
  }
}

void MotorDrive::forward(int p) {
  driveTank(p, p);
}

void MotorDrive::backward(int p) {
  driveTank(-p, -p);
}

void MotorDrive::left(int p) {
  driveTank(-p, p);
}

void MotorDrive::right(int p) {
  driveTank(p, -p);
}

void MotorDrive::stop(bool brake) {
  if (_driverMode == DRIVER_MX1508 && brake) {
    digitalWrite(_in1, HIGH);
    digitalWrite(_in2, HIGH);
    digitalWrite(_in3, HIGH);
    digitalWrite(_in4, HIGH);
  } else {
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, LOW);
    digitalWrite(_in3, LOW);
    digitalWrite(_in4, LOW);
  }
}

int MotorDrive::distance(int samples) {
#if MOTORDRIVE_HAS_NEWPING
  if (!_hasSensor || !_sonar) return 999;

  int count = samples;
  if (count < 1) count = 1;
  if (count > MAX_MEDIAN_SAMPLES) count = MAX_MEDIAN_SAMPLES;

  if (count == 1) {
    int cm = (int)_sonar->ping_cm();
    return (cm == 0) ? 999 : cm;
  }

  int buf[MAX_MEDIAN_SAMPLES];
  for (int i = 0; i < count; i++) {
    int cm = (int)_sonar->ping_cm();
    buf[i] = (cm == 0) ? 999 : cm;
    if (i + 1 < count) delay(12);
  }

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
#else
  (void)samples;
  return 999;
#endif
}

void MotorDrive::smartNavigate(int speed, int minDistance) {
#if MOTORDRIVE_HAS_NEWPING
  if (!_hasSensor) {
    forward(speed);
    return;
  }

  unsigned long now = millis();

  switch (_navState) {
    case NAV_FORWARD: {
      int distCm = distance(1);
      if (distCm < minDistance && distCm > 0) {
        stop(true);
        backward(speed);
        _movementTimer = now;
        _navState = NAV_BACKING_UP;
      } else {
        forward(speed);
      }
      break;
    }

    case NAV_BACKING_UP:
      if (now - _movementTimer >= 500) {
        if (_hasGyro && !_calibrating) {
          turnAngle(-90.0f, speed);
        } else {
          left(speed);
        }
        _movementTimer = now;
        _navState = NAV_TURNING_LEFT;
      }
      break;

    case NAV_TURNING_LEFT: {
      bool doneTurning = _hasGyro ? !isTurning() : (now - _movementTimer >= 400);
      if (doneTurning) {
        forward(speed);
        _navState = NAV_FORWARD;
      }
      break;
    }
  }
#else
  (void)minDistance;
  forward(speed);
#endif
}

bool MotorDrive::writeRegister(uint8_t reg, uint8_t val) {
  _wire->beginTransmission(_mpuAddr);
  _wire->write(reg);
  _wire->write(val);
  return (_wire->endTransmission(true) == 0);
}

bool MotorDrive::readRegisters(uint8_t startReg, uint8_t count, uint8_t* dest) {
  _wire->beginTransmission(_mpuAddr);
  _wire->write(startReg);
  if (_wire->endTransmission(false) != 0) return false;

  uint8_t got = _wire->requestFrom(_mpuAddr, count, (uint8_t)true);
  if (got < count) return false;

  for (uint8_t i = 0; i < count; i++) {
    dest[i] = _wire->read();
  }
  return true;
}

bool MotorDrive::beginGyro(uint8_t mpuAddr, TwoWire &wirePort) {
  _mpuAddr = mpuAddr;
  _wire = &wirePort;
  _hasGyro = false;
  _imuModel = IMU_NONE;

  uint8_t who = 0;
  if (!readRegisters(REG_WHO_AM_I, 1, &who)) {
    return false;
  }

  // Wake device & select PLL clock source
  if (!writeRegister(REG_PWR_MGMT_1, 0x01)) {
    return false;
  }
  delay(10);

  // Configure DLPF (~42 Hz) and +/-250 dps gyro range
  writeRegister(REG_SMPLRT_DIV, 0x04);
  writeRegister(REG_CONFIG, 0x03);
  if (!writeRegister(REG_GYRO_CONFIG, 0x00)) {
    return false;
  }

  _gyroScaleLsbPerDps = 131.0f;

  switch (who) {
    case 0x68:
      _imuModel = IMU_MPU6050;
      break;
    case 0x70:
      _imuModel = IMU_MPU6500;
      break;
    case 0x71:
    case 0x73:
      _imuModel = IMU_MPU9250;
      break;
    default:
      // Allow clone breakouts that report 0x68 on WHO_AM_I or custom addresses
      _imuModel = IMU_MPU6050;
      break;
  }

  _hasGyro = true;
  _yawDeg = 0.0f;
  _lastGyroMs = millis();
  return true;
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

bool MotorDrive::readGyroZRateDps(float &dpsOut) {
  uint8_t buf[2];
  if (!readRegisters(REG_GYRO_ZOUT_H, 2, buf)) {
    return false;
  }
  int16_t rawZ = (int16_t)((buf[0] << 8) | buf[1]);
  dpsOut = ((float)rawZ / _gyroScaleLsbPerDps) - _gyroZOffsetDps;
  return true;
}

void MotorDrive::turnAngle(float targetDeg, int speed, unsigned long fallbackMs) {
  _turnTargetDeg = targetDeg;
  _turnAccumDeg = 0.0f;
  _turnSpeed = speed;
  _fallbackMs = fallbackMs;
  _turnStartMs = millis();
  _lastGyroMs = _turnStartMs;

  if (!_hasGyro || _calibrating || fabsf(targetDeg) < 0.5f) {
    _turnState = TURN_IDLE;
    return;
  }

  _turnState = TURN_IN_PROGRESS;
  if (targetDeg > 0.0f) {
    right(speed);
  } else {
    left(speed);
  }
}

void MotorDrive::cancelTurn() {
  _turnState = TURN_IDLE;
  _calibrating = false;
  stop(true);
}

void MotorDrive::updateGyroIntegration(unsigned long nowMs) {
  if (!_hasGyro) return;

  if (_calibrating) {
    if (nowMs - _lastCalibMs >= _calibIntervalMs) {
      _lastCalibMs = nowMs;
      uint8_t buf[2];
      if (readRegisters(REG_GYRO_ZOUT_H, 2, buf)) {
        int16_t rawZ = (int16_t)((buf[0] << 8) | buf[1]);
        _calibSumRaw += rawZ;
        _calibCount++;
        if (_calibCount >= _calibTargetSamples) {
          float avgRaw = (float)_calibSumRaw / (float)_calibCount;
          _gyroZOffsetDps = avgRaw / _gyroScaleLsbPerDps;
          _calibrating = false;
          _yawDeg = 0.0f;
          _lastGyroMs = nowMs;
        }
      }
    }
    return;
  }

  unsigned long dtMs = nowMs - _lastGyroMs;
  if (dtMs == 0) return;
  _lastGyroMs = nowMs;

  float dps = 0.0f;
  if (!readGyroZRateDps(dps)) return;

  // Small deadband to suppress stationary noise
  if (fabsf(dps) < 0.35f) dps = 0.0f;

  float deltaDeg = dps * ((float)dtMs / 1000.0f);
  _yawDeg += deltaDeg;

  if (_turnState == TURN_IN_PROGRESS) {
    _turnAccumDeg += deltaDeg;
  }
}

void MotorDrive::updateTurnState(unsigned long nowMs) {
  if (_turnState != TURN_IN_PROGRESS) return;

  float remaining = fabsf(_turnTargetDeg) - fabsf(_turnAccumDeg);
  bool reached = (remaining <= 2.0f);
  bool timedOut = (nowMs - _turnStartMs >= _fallbackMs);

  if (reached || timedOut) {
    stop(true);
    _turnState = TURN_IDLE;
    return;
  }

  // Gentle taper near target angle to reduce overshoot
  int cmdSpeed = _turnSpeed;
  if (remaining < 20.0f && cmdSpeed > 38) {
    cmdSpeed = 38;
  }

  if (_turnTargetDeg > 0.0f) {
    right(cmdSpeed);
  } else {
    left(cmdSpeed);
  }
}

void MotorDrive::update() {
  unsigned long nowMs = millis();
  updateGyroIntegration(nowMs);
  updateTurnState(nowMs);
}

bool MotorDrive::isCalibrating() const {
  return _calibrating;
}

bool MotorDrive::isTurning() const {
  return _turnState == TURN_IN_PROGRESS;
}

bool MotorDrive::hasGyro() const {
  return _hasGyro;
}

ImuModel MotorDrive::imuModel() const {
  return _imuModel;
}

float MotorDrive::getYawDeg() const {
  return _yawDeg;
}
