// Servo, turret and ultrasonic radar support for MotorDrive.
// Header-only on purpose: the Servo library (and its timer) is only pulled in
// by sketches that include this file.
#ifndef MOTORDRIVE_SERVO_H
#define MOTORDRIVE_SERVO_H

#include "MotorDrive.h"

#if defined(ARDUINO_ARCH_ESP32)
  #include <soc/soc_caps.h>
  #include <esp_arduino_version.h>   // LEDC is driven directly: no Servo library
#else
  #include <Servo.h>
  #if defined(ARDUINO_ARCH_STM32)
    #include <PeripheralPins.h>
  #endif
#endif

#ifndef MOTORDRIVE_RADAR_MAX_POINTS
  #define MOTORDRIVE_RADAR_MAX_POINTS 37   // 180 degrees in 5 degree steps
#endif

// Starting values only. Clones differ, so calibrate with setPulseRange().
enum ServoModel {
  SERVO_GENERIC,     // cautious 1000-2000 us
  SERVO_SG90,
  SERVO_MG90,        // MG90, MG90S
  SERVO_MG995,
  SERVO_MG996R,      // MG996, MG996R
  SERVO_CONTINUOUS   // any 360 degree continuous-rotation version
};

enum ServoError { SERVO_OK, SERVO_BAD_PIN, SERVO_TIMER_CONFLICT, SERVO_NO_CHANNEL };

class MotorDriveServo {
  public:
    // Pass the robot so motor/servo timer clashes are caught.
    bool attach(int pin, ServoModel model = SERVO_SG90, MotorDrive* robot = nullptr) {
      detach();
      applyModel(model);
      _error = SERVO_OK;
      if (pin < 0) return fail(SERVO_BAD_PIN);
      if (robot) {
        if (robot->usesPwmPin(pin)) return fail(SERVO_BAD_PIN);
        if (timerClash(*robot)) return fail(SERVO_TIMER_CONFLICT);
        robot->primePwm();  // let the motors claim their timers first
      }
      _pin = pin;
      if (!hwAttach()) { _pin = -1; return fail(SERVO_NO_CHANNEL); }
      if (_continuous) {
        stopSpin();
      } else {
        _angle = constrain(_range / 2.0f, _minAngle, _maxAngle);
        output(angleToUs(_angle));
        startSettle(_range);
      }
      return true;
    }

    void detach() {
      if (_pin < 0) return;
      _ramping = _sweeping = false;
      hwDetach();
      _pin = -1;
    }

    bool attached() const { return _pin >= 0; }
    ServoError lastError() const { return _error; }

    // Positional control (degrees). False if detached or continuous.
    bool write(float deg) {
      if (!attached() || _continuous) return false;
      _ramping = _sweeping = false;
      setAngle(deg);
      return true;
    }

    // Smooth, non-blocking move. Needs update().
    bool moveTo(float deg, float degPerSec = 90) {
      if (!attached() || _continuous) return false;
      _sweeping = false;
      beginRamp(deg, degPerSec);
      return true;
    }

    bool startSweep(float fromDeg, float toDeg, float degPerSec = 60) {
      if (!attached() || _continuous) return false;
      _sweepA = fromDeg;
      _sweepB = toDeg;
      _sweeping = true;
      _towardB = false;
      beginRamp(fromDeg, degPerSec);
      return true;
    }
    void stopSweep() { _sweeping = _ramping = false; }
    bool isSweeping() const { return _sweeping; }

    void center() { write(_range / 2.0f); }
    float read() const { return _angle; }                 // commanded, not measured
    int readMicroseconds() const { return _us; }
    bool isMoving() const { return _ramping || millis() - _settleStart < _settleMs; }

    void writeMicroseconds(int us) {
      if (!attached()) return;
      _ramping = _sweeping = false;
      output(constrain(us, _minUs, _maxUs));
    }

    // Continuous-rotation servos: -100..100
    bool spin(int pct) {
      if (!attached() || !_continuous) return false;
      pct = constrain(pct, -100, 100);
      if (_inverted) pct = -pct;
      long half = (_maxUs - _minUs) / 2;
      output(constrain((int)(_stopUs + (long)pct * half / 100), _minUs, _maxUs));
      return true;
    }
    void stopSpin() { if (attached() && _continuous) output(_stopUs); }
    void setStopPulse(int us) { _stopUs = us; stopSpin(); }  // trim out creeping

    // Calibration
    void setPulseRange(int minUs, int maxUs) {
      if (minUs < 400) minUs = 400;
      if (maxUs > 2600) maxUs = 2600;
      if (maxUs <= minUs) return;
      _minUs = minUs;
      _maxUs = maxUs;
      if (attached()) {
        hwDetach();
        hwAttach();
        if (_continuous) stopSpin(); else output(angleToUs(_angle));
      }
    }
    void setRange(float degrees) {         // e.g. 180 or 270
      if (degrees <= 0) return;
      _range = degrees;
      _minAngle = 0;
      _maxAngle = degrees;
    }
    void setLimits(float minDeg, float maxDeg) {
      _minAngle = constrain(minDeg, 0.0f, _range);
      _maxAngle = constrain(maxDeg, _minAngle, _range);
    }
    void setTrim(float deg) { _trim = deg; }
    void setInverted(bool inverted) { _inverted = inverted; }
    void setTravelTime(float msPerDegree) { _msPerDeg = msPerDegree; }
    float minAngle() const { return _minAngle; }
    float maxAngle() const { return _maxAngle; }

    void update() {
      if (!_ramping) return;
      unsigned long now = millis();
      unsigned long dt = now - _rampMs;
      if (dt < 20) return;                 // one servo frame
      _rampMs = now;
      if (dt > 100) dt = 100;
      float step = _rate * dt / 1000.0f;
      float left = _target - _angle;
      if (fabsf(left) <= step) {
        setAngle(_target);
        _ramping = false;
        if (_sweeping) {
          _towardB = !_towardB;
          beginRamp(_towardB ? _sweepB : _sweepA, _rate);
        }
      } else {
        _angle += left > 0 ? step : -step;
        output(angleToUs(_angle));
      }
    }

  private:
#if !defined(ARDUINO_ARCH_ESP32)
    Servo _servo;
#else
    int _channel = -1;
#endif
    int _pin = -1;
    int _minUs = 1000, _maxUs = 2000, _us = 1500, _stopUs = 1500;
    float _range = 180, _minAngle = 0, _maxAngle = 180, _angle = 90, _trim = 0;
    float _msPerDeg = 3.5f, _target = 90, _rate = 90, _sweepA = 0, _sweepB = 180;
    bool _inverted = false, _continuous = false, _ramping = false, _sweeping = false, _towardB = false;
    unsigned long _rampMs = 0, _settleStart = 0, _settleMs = 0;
    ServoError _error = SERVO_OK;

    bool fail(ServoError e) { _error = e; return false; }

    void applyModel(ServoModel m) {
      _continuous = (m == SERVO_CONTINUOUS);
      _range = 180;
      _minAngle = 0;
      _maxAngle = 180;
      _trim = 0;
      switch (m) {
        case SERVO_SG90:
        case SERVO_MG90:       _minUs = 544;  _maxUs = 2400; _msPerDeg = 2.0f; break;
        case SERVO_MG995:      _minUs = 600;  _maxUs = 2400; _msPerDeg = 3.5f; break;
        case SERVO_MG996R:     _minUs = 600;  _maxUs = 2400; _msPerDeg = 3.0f; break;
        case SERVO_CONTINUOUS: _minUs = 1000; _maxUs = 2000; _msPerDeg = 3.5f; break;
        default:               _minUs = 1000; _maxUs = 2000; _msPerDeg = 3.5f; break;
      }
    }

    bool timerClash(const MotorDrive& robot) const {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega328PB__) || defined(__AVR_ATmega168__)
      // The Servo library takes Timer1, which drives PWM on D9 and D10
      return robot.usesPwmPin(9) || robot.usesPwmPin(10);
#elif defined(__AVR_ATmega2560__) || defined(__AVR_ATmega1280__)
      // First servo timer on a Mega is Timer5: D44-D46
      return robot.usesPwmPin(44) || robot.usesPwmPin(45) || robot.usesPwmPin(46);
#elif defined(ARDUINO_ARCH_STM32) && defined(TIM2)
      // STM32duino Servo uses TIMER_SERVO (TIM2 unless overridden)
  #if defined(TIMER_SERVO)
      TIM_TypeDef* servoTimer = TIMER_SERVO;
  #else
      TIM_TypeDef* servoTimer = TIM2;
  #endif
      for (int p = 0; p < (int)NUM_DIGITAL_PINS; p++) {
        if (robot.usesPwmPin(p) &&
            pinmap_peripheral(digitalPinToPinName(p), PinMap_TIM) == (void*)servoTimer) return true;
      }
      return false;
#else
      (void)robot;
      return false;
#endif
    }

    float angleToUs(float deg) const {
      float a = _inverted ? _range - deg : deg;
      a = constrain(a + _trim, 0.0f, _range);
      return _minUs + a * (float)(_maxUs - _minUs) / _range;
    }

    void startSettle(float travelDeg) {
      _settleStart = millis();
      _settleMs = (unsigned long)(fabsf(travelDeg) * _msPerDeg) + 30;
    }

    void setAngle(float deg) {
      deg = constrain(deg, _minAngle, _maxAngle);
      float travel = deg - _angle;
      _angle = deg;
      output(angleToUs(deg));
      if (travel != 0) startSettle(travel);
    }

    void beginRamp(float deg, float degPerSec) {
      _target = constrain(deg, _minAngle, _maxAngle);
      _rate = degPerSec > 1 ? degPerSec : 1;
      _ramping = true;
      _rampMs = millis();
    }

    void output(float us) {
      _us = (int)(us + 0.5f);
#if defined(ARDUINO_ARCH_ESP32)
      uint32_t duty = (uint32_t)_us * 16384UL / 20000UL;   // 14 bit, 50 Hz
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcWrite(_pin, duty);
  #else
      ledcWrite(_channel, duty);
  #endif
#else
      _servo.writeMicroseconds(_us);
#endif
    }

    bool hwAttach() {
#if defined(ARDUINO_ARCH_ESP32)
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
      // 50 Hz gets its own LEDC timer, apart from the 1 kHz analogWrite() one
      return ledcAttach(_pin, 50, 14);
  #else
      // Core 2.x analogWrite() takes channels from the top, so take ours from 0
      for (int ch = 0; ch < SOC_LEDC_CHANNEL_NUM; ch++) {
        if (channelMask() & (1UL << ch)) continue;
        if (ledcSetup(ch, 50, 14) == 0) return false;
        ledcAttachPin(_pin, ch);
        channelMask() |= (1UL << ch);
        _channel = ch;
        return true;
      }
      return false;
  #endif
#else
      _servo.attach(_pin, _minUs, _maxUs);
      return _servo.attached();
#endif
    }

    void hwDetach() {
#if defined(ARDUINO_ARCH_ESP32)
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcDetach(_pin);
  #else
      ledcDetachPin(_pin);
      channelMask() &= ~(1UL << _channel);
  #endif
#else
      _servo.detach();
#endif
    }

#if defined(ARDUINO_ARCH_ESP32) && ESP_ARDUINO_VERSION_MAJOR < 3
    static uint32_t& channelMask() { static uint32_t mask = 0; return mask; }
#endif
};

// ---------------- Turret: aim a servo ----------------
// Bearings are relative to the robot's front: positive = right, like turnAngle().
class MotorDriveTurret {
  public:
    MotorDriveTurret(MotorDrive& robot, MotorDriveServo& servo) : _robot(robot), _servo(servo) {}

    void setForwardAngle(float servoDeg) { _forward = servoDeg; }  // default 90

    bool faceBearing(float bearingDeg) {
      _hold = HOLD_NONE;
      return aim(bearingDeg);
    }
    bool faceFront() { return faceBearing(0); }
    bool faceLeft()  { return faceBearing(-90); }
    bool faceRight() { return faceBearing(90); }

    // Compass heading (MPU-9250). Keeps facing it while the robot turns.
    bool faceHeading(float headingDeg) {
      if (!_robot.hasCompass()) return false;
      _hold = HOLD_HEADING;
      _holdValue = headingDeg;
      _outOfRange = false;
      track();
      return true;
    }
    bool faceNorth()     { return faceHeading(DIR_NORTH); }
    bool faceNorthEast() { return faceHeading(DIR_NORTHEAST); }
    bool faceEast()      { return faceHeading(DIR_EAST); }
    bool faceSouthEast() { return faceHeading(DIR_SOUTHEAST); }
    bool faceSouth()     { return faceHeading(DIR_SOUTH); }
    bool faceSouthWest() { return faceHeading(DIR_SOUTHWEST); }
    bool faceWest()      { return faceHeading(DIR_WEST); }
    bool faceNorthWest() { return faceHeading(DIR_NORTHWEST); }

    // Keep looking the same way while the robot turns (any gyro or external yaw)
    bool holdDirection() {
      if (!_robot.headingAvailable()) return false;
      _hold = HOLD_YAW;
      _holdValue = _robot.getYawDeg() - (_forward - _servo.read());
      return true;
    }

    void release() { _hold = HOLD_NONE; }
    bool outOfRange() const { return _outOfRange; }   // servo cannot reach: turn the robot
    bool onTarget() const { return !_outOfRange && !_servo.isMoving(); }

    void update() {
      _robot.update();
      _servo.update();
      track();
    }

  protected:
    MotorDrive& _robot;
    MotorDriveServo& _servo;
    float _forward = 90;

    static float wrap180(float a) {
      while (a > 180.0f) a -= 360.0f;
      while (a < -180.0f) a += 360.0f;
      return a;
    }

    bool aim(float bearingDeg) {
      float angle = _forward - wrap180(bearingDeg);
      _outOfRange = angle < _servo.minAngle() - 0.5f || angle > _servo.maxAngle() + 0.5f;
      // Out of reach: rest at the nearer end
      return _servo.write(angle) && !_outOfRange;
    }

  private:
    enum Hold { HOLD_NONE, HOLD_HEADING, HOLD_YAW };
    Hold _hold = HOLD_NONE;
    float _holdValue = 0;
    bool _outOfRange = false;

    void track() {
      float bearing;
      if (_hold == HOLD_HEADING) {
        if (!_robot.headingReady()) return;
        bearing = wrap180(_holdValue - _robot.getHeading());
      } else if (_hold == HOLD_YAW) {
        if (!_robot.headingAvailable()) return;
        bearing = wrap180(_robot.getYawDeg() - _holdValue);
      } else {
        return;
      }
      float angle = constrain(_forward - bearing, _servo.minAngle(), _servo.maxAngle());
      if (fabsf(angle - _servo.read()) >= 2.0f) aim(bearing);  // deadband stops buzzing
    }
};

// ---------------- Radar: sweep the sonar ----------------
typedef void (*RadarPointCallback)(int bearingDeg, int cm);

class MotorDriveRadar : public MotorDriveTurret {
  public:
    static const int NO_READING = 999;

    MotorDriveRadar(MotorDrive& robot, MotorDriveServo& servo)
      : MotorDriveTurret(robot, servo) { setArc(-90, 90, 10); }

    // Arc in bearings. The step is widened if it needs too many points.
    void setArc(int fromBearing, int toBearing, int stepDeg = 10) {
      if (toBearing < fromBearing) { int t = fromBearing; fromBearing = toBearing; toBearing = t; }
      if (stepDeg < 1) stepDeg = 1;
      while ((toBearing - fromBearing) / stepDeg + 1 > MOTORDRIVE_RADAR_MAX_POINTS) stepDeg++;
      _from = fromBearing;
      _step = stepDeg;
      _count = (uint8_t)((toBearing - fromBearing) / stepDeg + 1);
      clear();
    }
    void setSamples(uint8_t samples) { _samples = samples ? samples : 1; }
    void onPoint(RadarPointCallback cb) { _callback = cb; }
    void streamTo(Stream* out) { _out = out; }     // "servoAngle,cm." for radar displays

    void clear() {
      for (uint8_t i = 0; i < MOTORDRIVE_RADAR_MAX_POINTS; i++) _data[i] = _base[i] = NO_READING;
      _hasBaseline = false;
      _phase = PHASE_MOVE;
      _index = 0;
      _dir = 1;
      _lo = 0;
      _hi = _count ? _count - 1 : 0;
      _sweepDone = false;
    }

    // Needs a sonar on the robot (NewPing constructor or beginEchoSensor)
    bool startScan() { return start(false); }
    bool scanOnce()  { return start(true); }
    void stopScan()  { _scanning = false; _tracking = false; _nav = NAV_OFF; }
    bool isScanning() const { return _scanning; }
    bool sweepComplete() { bool d = _sweepDone; _sweepDone = false; return d; }  // true once
    unsigned int sweepCount() const { return _sweeps; }

    // Follow the nearest object within maxCm; searches again when it is lost
    bool trackNearest(int maxCm = 60) {
      if (!start(false)) return false;
      _tracking = true;
      _trackMax = maxCm;
      return true;
    }

    // Results
    uint8_t pointCount() const { return _count; }
    int bearingAt(uint8_t i) const { return _from + (int)i * _step; }
    int distanceAt(uint8_t i) const { return i < _count ? (int)_data[i] : (int)NO_READING; }
    int distanceAtBearing(int bearing) const {
      int i = (bearing - _from + _step / 2) / _step;
      return distanceAt((uint8_t)constrain(i, 0, (int)_count - 1));
    }
    int nearestDistance() const { return distanceAt(nearestIndex()); }
    int nearestBearing() const { return bearingAt(nearestIndex()); }
    int farthestBearing() const {
      uint8_t best = 0;
      for (uint8_t i = 1; i < _count; i++) if (_data[i] > _data[best]) best = i;
      return bearingAt(best);
    }
    bool obstacleWithin(int cm, int fromBearing = -30, int toBearing = 30) const {
      for (uint8_t i = 0; i < _count; i++) {
        int b = bearingAt(i);
        if (b >= fromBearing && b <= toBearing && (int)_data[i] < cm) return true;
      }
      return false;
    }
    // Middle of the widest gap where every reading is at least minCm
    bool clearestBearing(int minCm, int &bearing) const {
      int bestStart = 0, bestLen = 0, start = 0, len = 0;
      for (uint8_t i = 0; i < _count; i++) {
        if ((int)_data[i] >= minCm) {
          if (len == 0) start = i;
          if (++len > bestLen) { bestLen = len; bestStart = start; }
        } else {
          len = 0;
        }
      }
      if (bestLen == 0) return false;
      bearing = bearingAt((uint8_t)bestStart) + (bestLen - 1) * _step / 2;
      return true;
    }

    // Motion detection against a stored sweep (keep the robot still)
    void saveBaseline() {
      for (uint8_t i = 0; i < _count; i++) _base[i] = _data[i];
      _hasBaseline = true;
    }
    int changedPoints(int thresholdCm = 15) const {
      int n = 0;
      for (uint8_t i = 0; _hasBaseline && i < _count; i++)
        if (abs((int)_data[i] - (int)_base[i]) > thresholdCm) n++;
      return n;
    }
    bool motionBearing(int thresholdCm, int &bearing) const {
      int best = thresholdCm;
      bool found = false;
      for (uint8_t i = 0; _hasBaseline && i < _count; i++) {
        int d = abs((int)_data[i] - (int)_base[i]);
        if (d > best) { best = d; bearing = bearingAt(i); found = true; }
      }
      return found;
    }

    // Mapping. x forward, y left, in cm.
    bool pointXY(uint8_t i, float &x, float &y) const {
      if (distanceAt(i) >= NO_READING) return false;
      float b = bearingAt(i) / 57.29578f;
      x = _data[i] * cos(b);
      y = -(float)_data[i] * sin(b);
      return true;
    }
    bool worldXY(uint8_t i, float &x, float &y) const {   // needs odometry
      float rx, ry;
      if (!pointXY(i, rx, ry)) return false;
      Pose p = _robot.getPose();
      float t = p.theta / 57.29578f;
      x = p.x + rx * cos(t) - ry * sin(t);
      y = p.y + rx * sin(t) + ry * cos(t);
      return true;
    }
    float headingAt(uint8_t i) const {                    // needs compass; -1 if unknown
      if (!_robot.headingReady()) return -1;
      float h = _robot.getHeading() + bearingAt(i);
      while (h >= 360) h -= 360;
      while (h < 0) h += 360;
      return h;
    }
    void printSweep(Stream &out) const {
      for (uint8_t i = 0; i < _count; i++) {
        out.print(bearingAt(i));
        out.print(',');
        out.println((int)_data[i]);
      }
    }

    // Drive forward; when blocked, scan and turn toward the widest gap
    bool navigate(int speed, int stopCm) {
      if (_count < 3 || !start(false)) return false;
      _nav = NAV_DRIVE;
      _navSpeed = speed;
      _navStop = stopCm;
      frontWindow();
      _index = _lo;
      _robot.forward(speed);
      return true;
    }
    void stopNavigate() { stopScan(); _robot.stop(true); }
    bool isNavigating() const { return _nav != NAV_OFF; }
    void setTurnTiming(float msPerDegree) { _turnMsPerDeg = msPerDegree; }  // without a gyro

    void update() {
      MotorDriveTurret::update();
      if (_nav == NAV_TURN) { serviceTurn(); return; }
      if (_scanning) serviceScan();
    }

  private:
    enum Phase { PHASE_MOVE, PHASE_SETTLE, PHASE_PING_START, PHASE_PING_WAIT };
    enum Nav { NAV_OFF, NAV_DRIVE, NAV_LOOK, NAV_TURN };

    uint16_t _data[MOTORDRIVE_RADAR_MAX_POINTS];
    uint16_t _base[MOTORDRIVE_RADAR_MAX_POINTS];
    int _from = -90, _step = 10;
    uint8_t _count = 19, _index = 0, _lo = 0, _hi = 18, _samples = 1;
    int8_t _dir = 1;
    Phase _phase = PHASE_MOVE;
    bool _scanning = false, _once = false, _sweepDone = false, _hasBaseline = false;
    bool _tracking = false, _timedTurn = false;
    int _trackMax = 60;
    unsigned int _sweeps = 0;
    unsigned long _pingMs = 0, _turnStart = 0, _turnMs = 0;
    RadarPointCallback _callback = nullptr;
    Stream* _out = nullptr;
    Nav _nav = NAV_OFF;
    int _navSpeed = 50, _navStop = 25;
    float _turnMsPerDeg = 6.0f;

    bool start(bool once) {
      if (!_robot.hasSensor() || !_servo.attached()) return false;
      release();
      _scanning = true;
      _once = once;
      _tracking = false;
      _nav = NAV_OFF;
      _lo = 0;
      _hi = _count - 1;
      _index = 0;
      _dir = 1;
      _phase = PHASE_MOVE;
      _sweepDone = false;
      return true;
    }

    uint8_t nearestIndex() const {
      uint8_t best = 0;
      for (uint8_t i = 1; i < _count; i++) if (_data[i] < _data[best]) best = i;
      return best;
    }

    // Points within 30 degrees of straight ahead
    void frontWindow() {
      _lo = _count - 1;
      _hi = 0;
      for (uint8_t i = 0; i < _count; i++) {
        if (abs(bearingAt(i)) <= 30) {
          if (i < _lo) _lo = i;
          if (i > _hi) _hi = i;
        }
      }
      if (_lo > _hi) { _lo = 0; _hi = _count - 1; }
      _index = constrain(_index, _lo, _hi);
    }

    void serviceScan() {
      switch (_phase) {
        case PHASE_MOVE:
          aim((float)bearingAt(_index));
          _phase = PHASE_SETTLE;
          break;
        case PHASE_SETTLE:
          if (!_servo.isMoving()) _phase = PHASE_PING_START;
          break;
        case PHASE_PING_START:
          // Only a ping started after the servo arrived belongs to this angle
          if (_robot.startDistance(_samples)) { _pingMs = millis(); _phase = PHASE_PING_WAIT; }
          break;
        case PHASE_PING_WAIT:
          if (_robot.distanceReady()) record(_robot.lastDistance());
          else if (millis() - _pingMs > 1000) record(NO_READING);
          break;
      }
    }

    void record(int cm) {
      _data[_index] = (uint16_t)constrain(cm, 0, (int)NO_READING);
      if (_callback) _callback(bearingAt(_index), cm);
      if (_out) {
        _out->print((int)_servo.read());
        _out->print(',');
        _out->print(cm);
        _out->print('.');
      }
      _phase = PHASE_MOVE;

      if (_nav == NAV_DRIVE && cm < _navStop && abs(bearingAt(_index)) <= 30) {
        _robot.stop(true);            // blocked: look everywhere
        _nav = NAV_LOOK;
        _lo = 0;
        _hi = _count - 1;
        _index = 0;
        _dir = 1;
        return;
      }

      bool atEnd = (_dir > 0) ? _index >= _hi : _index <= _lo;
      if (!atEnd) { _index += _dir; return; }

      _sweeps++;
      _sweepDone = true;
      _dir = -_dir;
      if (_lo < _hi) _index += _dir;

      if (_nav == NAV_LOOK) { chooseTurn(); return; }
      if (_nav == NAV_DRIVE) { frontWindow(); _robot.forward(_navSpeed); }
      if (_tracking) retarget();
      if (_once) _scanning = false;
    }

    void retarget() {
      uint8_t n = nearestIndex();
      if ((int)_data[n] <= _trackMax) {
        _lo = n > 2 ? n - 2 : 0;
        _hi = n + 2 < _count ? n + 2 : _count - 1;
      } else {
        _lo = 0;
        _hi = _count - 1;
      }
      _index = constrain(_index, _lo, _hi);
    }

    void chooseTurn() {
      int bearing = 180;                      // nothing clear: turn around
      clearestBearing(_navStop + 10, bearing);
      aim(0);
      _nav = NAV_TURN;
      _turnStart = millis();
      _timedTurn = !_robot.headingAvailable();
      _turnMs = 0;
      if (abs(bearing) < 3) return;
      if (_timedTurn) {
        _turnMs = (unsigned long)(abs(bearing) * _turnMsPerDeg);
        if (bearing > 0) _robot.right(_navSpeed); else _robot.left(_navSpeed);
      } else {
        _robot.turnAngle((float)bearing, _navSpeed, 4000);
      }
    }

    void serviceTurn() {
      bool done = _timedTurn ? millis() - _turnStart >= _turnMs : !_robot.isTurning();
      if (!done) return;
      clear();                                // old readings point the wrong way now
      _nav = NAV_DRIVE;
      frontWindow();
      _index = _lo;
      _robot.forward(_navSpeed);
    }
};

#endif
