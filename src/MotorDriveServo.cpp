#include "MotorDriveServo.h"

namespace {
  int nextEsp32Channel() {
    static int s_channel = 0;
    if (s_channel >= 16) s_channel = 0;
    return s_channel++;
  }
}

MotorDriveServo::MotorDriveServo() {
  setProfile(SERVO_PROFILE_SG90);
  rebuildRadarBins();
}

void MotorDriveServo::setProfile(MotorDriveServoProfile profile) {
  switch (profile) {
    case SERVO_PROFILE_MG90:
      setPulseRange(500, 2400, 180, 50);
      break;
    case SERVO_PROFILE_MG995:
    case SERVO_PROFILE_MG996:
    case SERVO_PROFILE_MG996R:
      setPulseRange(500, 2500, 180, 50);
      break;
    case SERVO_PROFILE_DS3218:
      setPulseRange(500, 2500, 270, 50);
      break;
    case SERVO_PROFILE_SG90:
    case SERVO_PROFILE_CUSTOM:
    default:
      setPulseRange(544, 2400, 180, 50);
      break;
  }
}

void MotorDriveServo::setPulseRange(uint16_t minUs, uint16_t maxUs, uint16_t maxAngleDeg, uint16_t freqHz) {
  if (maxUs <= minUs) maxUs = minUs + 1000;
  if (maxAngleDeg == 0) maxAngleDeg = 180;
  if (freqHz == 0) freqHz = 50;
  _minUs = minUs;
  _maxUs = maxUs;
  _maxAngleDeg = maxAngleDeg;
  _freqHz = freqHz;
  _maxAngle = (uint8_t)min<uint16_t>(255, maxAngleDeg);
}

bool MotorDriveServo::attach(int pin, int channelOrTimer, int initialAngle) {
  _pin = pin;
  int clampedInit = constrain(initialAngle, (int)_minAngle, (int)_maxAngle);
  _currentAngle = (float)clampedInit;
  _targetAngle = (float)clampedInit;
  _currentUs = angleToPulseUs(_currentAngle);
  _lastMoveMs = millis();

#if MOTORDRIVE_SERVO_ESP32_LEDC
  _channel = (channelOrTimer >= 0) ? channelOrTimer : nextEsp32Channel();
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    if (!ledcAttach((uint8_t)_pin, _freqHz, 16)) {
      _attached = false;
      return false;
    }
  #else
    ledcSetup((uint8_t)_channel, _freqHz, 16);
    ledcAttachPin((uint8_t)_pin, (uint8_t)_channel);
  #endif
  _attached = true;
  writePulseHardware(_currentUs);
  return true;
#else
  (void)channelOrTimer;
  if (_servo.attached()) _servo.detach();
  int8_t ch = _servo.attach(_pin, _minUs, _maxUs);
  _attached = (ch >= 0);
  if (_attached) {
    writePulseHardware(_currentUs);
  }
  return _attached;
#endif
}

void MotorDriveServo::detach() {
#if MOTORDRIVE_SERVO_ESP32_LEDC
  if (_attached && _pin >= 0) {
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcDetach((uint8_t)_pin);
  #else
    ledcDetachPin((uint8_t)_pin);
  #endif
  }
#else
  if (_servo.attached()) {
    _servo.detach();
  }
#endif
  _attached = false;
}

bool MotorDriveServo::isAttached() const {
  return _attached;
}

void MotorDriveServo::write(int angleDeg) {
  int clamped = constrain(angleDeg, (int)_minAngle, (int)_maxAngle);
  _targetAngle = (float)clamped;
  _currentAngle = (float)clamped;
  _currentUs = angleToPulseUs(_currentAngle);
  writePulseHardware(_currentUs);
}

void MotorDriveServo::writeMicroseconds(uint16_t pulseUs) {
  uint16_t clampedUs = pulseUs;
  if (clampedUs < _minUs) clampedUs = _minUs;
  if (clampedUs > _maxUs) clampedUs = _maxUs;
  _currentUs = clampedUs;
  float ratio = (float)(clampedUs - _minUs) / (float)(_maxUs - _minUs);
  _currentAngle = ratio * (float)_maxAngleDeg;
  _targetAngle = _currentAngle;
  writePulseHardware(_currentUs);
}

int MotorDriveServo::read() const {
  return (int)lroundf(_currentAngle);
}

uint16_t MotorDriveServo::readMicroseconds() const {
  return _currentUs;
}

void MotorDriveServo::setLimits(uint8_t minAngleDeg, uint8_t maxAngleDeg) {
  if (maxAngleDeg < minAngleDeg) {
    uint8_t tmp = minAngleDeg;
    minAngleDeg = maxAngleDeg;
    maxAngleDeg = tmp;
  }
  _minAngle = minAngleDeg;
  _maxAngle = maxAngleDeg;
  rebuildRadarBins();
}

void MotorDriveServo::setTrim(int8_t trimDeg) {
  _trimDeg = trimDeg;
}

void MotorDriveServo::setInvert(bool invert) {
  _invert = invert;
}

void MotorDriveServo::setMaxSpeedDegPerSec(float degPerSec) {
  _maxSpeedDegPerSec = (degPerSec < 0.0f) ? 0.0f : degPerSec;
}

void MotorDriveServo::moveTo(int targetAngleDeg) {
  _targetAngle = (float)constrain(targetAngleDeg, (int)_minAngle, (int)_maxAngle);
  if (_maxSpeedDegPerSec <= 0.0f) {
    write((int)lroundf(_targetAngle));
  }
}

bool MotorDriveServo::isMoving() const {
  return fabsf(_targetAngle - _currentAngle) > 0.5f;
}

void MotorDriveServo::setMountYawOffset(float offsetDeg) {
  _mountYawOffsetDeg = offsetDeg;
}

void MotorDriveServo::setHeadingDeadband(float deadbandDeg) {
  _headingDeadbandDeg = (deadbandDeg < 0.0f) ? 0.0f : deadbandDeg;
}

void MotorDriveServo::faceWorldHeading(float targetWorldHeadingDeg, float currentYawDeg) {
  float delta = wrapDeg180(targetWorldHeadingDeg - currentYawDeg + _mountYawOffsetDeg);
  if (fabsf(delta) <= _headingDeadbandDeg) return;
  float servoAngle = (_maxAngleDeg * 0.5f) + delta;
  moveTo((int)lroundf(servoAngle));
}

void MotorDriveServo::faceRelativeBearing(float relativeBearingDeg, float currentYawDeg) {
  float worldTarget = wrapDeg360(currentYawDeg + relativeBearingDeg);
  faceWorldHeading(worldTarget, currentYawDeg);
}

void MotorDriveServo::trackTargetHeading(float targetHeadingDeg, float currentYawDeg, float kp) {
  float err = wrapDeg180(targetHeadingDeg - currentYawDeg + _mountYawOffsetDeg);
  if (fabsf(err) <= _headingDeadbandDeg) return;
  float nextAngle = _currentAngle + (err * kp);
  moveTo((int)lroundf(nextAngle));
}

void MotorDriveServo::setDistanceProvider(DistanceProviderCm provider) {
  _distanceProvider = provider;
}

void MotorDriveServo::configureRadar(uint8_t minAngleDeg,
                                     uint8_t maxAngleDeg,
                                     uint8_t stepDeg,
                                     uint16_t dwellMs,
                                     float detectionThresholdCm) {
  if (maxAngleDeg < minAngleDeg) {
    uint8_t tmp = minAngleDeg;
    minAngleDeg = maxAngleDeg;
    maxAngleDeg = tmp;
  }
  _radarMinDeg = constrain(minAngleDeg, _minAngle, _maxAngle);
  _radarMaxDeg = constrain(maxAngleDeg, _minAngle, _maxAngle);
  _radarStepDeg = (stepDeg == 0) ? 1 : stepDeg;
  _radarDwellMs = dwellMs;
  _radarThresholdCm = (detectionThresholdCm <= 0.0f) ? 60.0f : detectionThresholdCm;
  rebuildRadarBins();
}

void MotorDriveServo::startRadarSweep() {
  _radarMode = RADAR_MODE_SWEEP;
  _radarCurrentDeg = _radarMinDeg;
  _radarDir = 1;
  _lastRadarStepMs = millis();
  _awaitingSampleAtAngle = true;
  moveTo(_radarCurrentDeg);
}

void MotorDriveServo::startSectorScan(uint8_t centerAngleDeg, uint8_t halfSpanDeg, uint8_t stepDeg, uint16_t dwellMs) {
  int lo = (int)centerAngleDeg - (int)halfSpanDeg;
  int hi = (int)centerAngleDeg + (int)halfSpanDeg;
  configureRadar((uint8_t)constrain(lo, (int)_minAngle, (int)_maxAngle),
                 (uint8_t)constrain(hi, (int)_minAngle, (int)_maxAngle),
                 stepDeg,
                 dwellMs,
                 _radarThresholdCm);
  _sectorCenterDeg = centerAngleDeg;
  _sectorHalfSpanDeg = halfSpanDeg;
  _radarMode = RADAR_MODE_SECTOR_SCAN;
  _radarCurrentDeg = _radarMinDeg;
  _radarDir = 1;
  _lastRadarStepMs = millis();
  _awaitingSampleAtAngle = true;
  moveTo(_radarCurrentDeg);
}

void MotorDriveServo::lockRadarTarget(uint8_t angleDeg) {
  _radarMode = RADAR_MODE_LOCK_TARGET;
  _radarCurrentDeg = constrain(angleDeg, _minAngle, _maxAngle);
  moveTo(_radarCurrentDeg);
}

void MotorDriveServo::stopRadar() {
  _radarMode = RADAR_MODE_IDLE;
  _awaitingSampleAtAngle = false;
}

MotorDriveRadarMode MotorDriveServo::getRadarMode() const {
  return _radarMode;
}

void MotorDriveServo::submitRadarSample(uint8_t angleDeg, float distanceCm, uint32_t nowMs) {
  if (nowMs == 0) nowMs = millis();
  uint8_t idx = angleToBinIndex(angleDeg);
  if (idx < _binCount) {
    _bins[idx].distanceCm = distanceCm;
    _bins[idx].timestampMs = nowMs;
    _bins[idx].occupied = (distanceCm > 0.0f && distanceCm <= _radarThresholdCm);
  }

  _latestHit.valid = (distanceCm > 0.0f);
  _latestHit.angleDeg = angleDeg;
  _latestHit.distanceCm = distanceCm;
  _latestHit.timestampMs = nowMs;

  if (distanceCm > 0.0f && distanceCm <= _radarThresholdCm) {
    if (!_closestHit.valid || distanceCm < _closestHit.distanceCm || (nowMs - _closestHit.timestampMs) > 2500) {
      _closestHit.valid = true;
      _closestHit.angleDeg = angleDeg;
      _closestHit.distanceCm = distanceCm;
      _closestHit.timestampMs = nowMs;
    }
  }
}

MotorDriveRadarHit MotorDriveServo::getClosestHit() const {
  return _closestHit;
}

MotorDriveRadarHit MotorDriveServo::getLatestHit() const {
  return _latestHit;
}

const MotorDriveRadarBin* MotorDriveServo::getRadarBins(uint8_t& outCount) const {
  outCount = _binCount;
  return _bins;
}

bool MotorDriveServo::hasObstacleInSector(uint8_t startDeg, uint8_t endDeg, float maxDistanceCm, float* outClosestCm) const {
  if (endDeg < startDeg) {
    uint8_t tmp = startDeg;
    startDeg = endDeg;
    endDeg = tmp;
  }
  bool found = false;
  float best = maxDistanceCm;
  for (uint8_t i = 0; i < _binCount; i++) {
    uint8_t binAngle = (uint8_t)(_radarMinDeg + ((uint16_t)i * (_radarMaxDeg - _radarMinDeg)) / (_binCount > 1 ? (_binCount - 1) : 1));
    if (binAngle >= startDeg && binAngle <= endDeg) {
      float d = _bins[i].distanceCm;
      if (d > 0.0f && d <= maxDistanceCm) {
        found = true;
        if (d < best) best = d;
      }
    }
  }
  if (outClosestCm != nullptr && found) {
    *outClosestCm = best;
  }
  return found;
}

uint8_t MotorDriveServo::findClearHeading(uint8_t preferredDeg, float minClearanceCm) const {
  uint8_t bestAngle = preferredDeg;
  float bestScore = -1.0f;
  for (uint8_t i = 0; i < _binCount; i++) {
    uint8_t binAngle = (uint8_t)(_radarMinDeg + ((uint16_t)i * (_radarMaxDeg - _radarMinDeg)) / (_binCount > 1 ? (_binCount - 1) : 1));
    float d = _bins[i].distanceCm;
    if (d <= 0.0f) d = minClearanceCm * 2.0f;
    float penalty = fabsf((float)binAngle - (float)preferredDeg) * 0.25f;
    float score = d - penalty;
    if (d >= minClearanceCm && score > bestScore) {
      bestScore = score;
      bestAngle = binAngle;
    }
  }
  return bestAngle;
}

void MotorDriveServo::update(uint32_t nowMs) {
  if (nowMs == 0) nowMs = millis();

  // 1. Slew-rate / smooth servo motion
  if (_maxSpeedDegPerSec > 0.0f && isMoving()) {
    uint32_t dtMs = nowMs - _lastMoveMs;
    if (dtMs > 0) {
      float maxStep = (_maxSpeedDegPerSec * (float)dtMs) / 1000.0f;
      float diff = _targetAngle - _currentAngle;
      if (fabsf(diff) <= maxStep) {
        _currentAngle = _targetAngle;
      } else {
        _currentAngle += (diff > 0.0f) ? maxStep : -maxStep;
      }
      _currentUs = angleToPulseUs(_currentAngle);
      writePulseHardware(_currentUs);
      _lastMoveMs = nowMs;
    }
  } else {
    _lastMoveMs = nowMs;
  }

  // 2. Non-blocking radar sweep / sector scan
  if (_radarMode == RADAR_MODE_SWEEP || _radarMode == RADAR_MODE_SECTOR_SCAN) {
    if (!isMoving() && (uint32_t)(nowMs - _lastRadarStepMs) >= _radarDwellMs) {
      if (_awaitingSampleAtAngle && _distanceProvider != nullptr) {
        float distCm = _distanceProvider();
        submitRadarSample((uint8_t)_radarCurrentDeg, distCm, nowMs);
      }

      int nextDeg = _radarCurrentDeg + (_radarDir * (int)_radarStepDeg);
      if (nextDeg >= (int)_radarMaxDeg) {
        nextDeg = _radarMaxDeg;
        _radarDir = -1;
      } else if (nextDeg <= (int)_radarMinDeg) {
        nextDeg = _radarMinDeg;
        _radarDir = 1;
      }
      _radarCurrentDeg = nextDeg;
      _lastRadarStepMs = nowMs;
      _awaitingSampleAtAngle = true;
      moveTo(_radarCurrentDeg);
    }
  }
}

uint16_t MotorDriveServo::angleToPulseUs(float angleDeg) const {
  float eff = angleDeg + (float)_trimDeg;
  if (eff < 0.0f) eff = 0.0f;
  if (eff > (float)_maxAngleDeg) eff = (float)_maxAngleDeg;
  if (_invert) eff = (float)_maxAngleDeg - eff;
  float ratio = eff / (float)_maxAngleDeg;
  return (uint16_t)lroundf((float)_minUs + ratio * (float)(_maxUs - _minUs));
}

void MotorDriveServo::writePulseHardware(uint16_t pulseUs) {
  if (!_attached) return;
#if MOTORDRIVE_SERVO_ESP32_LEDC
  uint32_t periodUs = 1000000UL / _freqHz;
  uint32_t duty = ((uint32_t)pulseUs * 65535UL) / periodUs;
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite((uint8_t)_pin, duty);
  #else
    ledcWrite((uint8_t)_channel, duty);
  #endif
#else
  _servo.writeMicroseconds(pulseUs);
#endif
}

uint8_t MotorDriveServo::angleToBinIndex(uint8_t angleDeg) const {
  if (_binCount <= 1 || _radarMaxDeg <= _radarMinDeg) return 0;
  int clamped = constrain((int)angleDeg, (int)_radarMinDeg, (int)_radarMaxDeg);
  float ratio = (float)(clamped - _radarMinDeg) / (float)(_radarMaxDeg - _radarMinDeg);
  return (uint8_t)lroundf(ratio * (float)(_binCount - 1));
}

void MotorDriveServo::rebuildRadarBins() {
  uint8_t span = (_radarMaxDeg >= _radarMinDeg) ? (_radarMaxDeg - _radarMinDeg) : 0;
  uint8_t needed = (uint8_t)((span / (_radarStepDeg ? _radarStepDeg : 1)) + 1);
  if (needed < 2) needed = 2;
  if (needed > RADAR_MAX_BINS) needed = RADAR_MAX_BINS;
  _binCount = needed;
  for (uint8_t i = 0; i < RADAR_MAX_BINS; i++) {
    _bins[i].distanceCm = -1.0f;
    _bins[i].timestampMs = 0;
    _bins[i].occupied = false;
  }
}

float MotorDriveServo::wrapDeg180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

float MotorDriveServo::wrapDeg360(float deg) {
  while (deg >= 360.0f) deg -= 360.0f;
  while (deg < 0.0f) deg += 360.0f;
  return deg;
}
