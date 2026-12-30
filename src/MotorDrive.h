#ifndef MOTORDRIVE_H
#define MOTORDRIVE_H

#include <Arduino.h>
#include <Wire.h>
#include "MotorDriveIMU.h"
#include "MotorDriveISR.h"

#ifndef MOTORDRIVE_MAX_CHANNELS
  #define MOTORDRIVE_MAX_CHANNELS 8
#endif

// Non-blocking echo on a pin without an external interrupt (AVR only). Define before
// the include, in one file only. Conflicts with SoftwareSerial.
#if defined(MOTORDRIVE_USE_PCINT) && defined(ARDUINO_ARCH_AVR)
  #include <avr/interrupt.h>
  #ifdef PCINT0_vect
    ISR(PCINT0_vect) { MotorDriveISR::echoChange(); }
  #endif
  #ifdef PCINT1_vect
    ISR(PCINT1_vect) { MotorDriveISR::echoChange(); }
  #endif
  #ifdef PCINT2_vect
    ISR(PCINT2_vect) { MotorDriveISR::echoChange(); }
  #endif
  #define MOTORDRIVE_PCINT_ENABLED true
#else
  #define MOTORDRIVE_PCINT_ENABLED false
#endif

// NewPing is only used by code in this header, so these switches work when
// defined in the sketch before #include <MotorDrive.h>.
#if !defined(MOTORDRIVE_NO_NEWPING)
  #if defined(ARDUINO_ARCH_AVR) || defined(MOTORDRIVE_USE_NEWPING)
    #include <NewPing.h>
    #define MOTORDRIVE_HAS_NEWPING 1
  #else
    #define MOTORDRIVE_HAS_NEWPING 0
  #endif
#else
  #define MOTORDRIVE_HAS_NEWPING 0
#endif

#if MOTORDRIVE_HAS_NEWPING
namespace MotorDriveDetail {
  inline int ping(void* s)  { return (int)static_cast<NewPing*>(s)->ping_cm(); }
  inline void destroy(void* s) { delete static_cast<NewPing*>(s); }
}
#endif

enum NavState {
  NAV_FORWARD,
  NAV_BACKING_UP,
  NAV_TURNING_LEFT
};

enum TurnState {
  TURN_IDLE,
  TURN_CALIBRATING,
  TURN_IN_PROGRESS
};

enum DriverMode {
  DRIVER_CLASSIC_PWM, // L298N / L293D / TB6612 style
  DRIVER_MX1508,      // MX1508 dual H-bridge (brake/coast)
  DRIVER_I2C          // Custom I2C expander / PWM controller callback
};

enum Direction {  // compass headings in degrees
  DIR_NORTH = 0,   DIR_NORTHEAST = 45,  DIR_EAST = 90,  DIR_SOUTHEAST = 135,
  DIR_SOUTH = 180, DIR_SOUTHWEST = 225, DIR_WEST = 270, DIR_NORTHWEST = 315
};

enum HeadingMode { HEADING_IDLE, HEADING_ALIGN, HEADING_MOVE };

struct Pose { float x, y, theta; };  // cm, cm, degrees (CCW)

struct CompassCalibration { float offsetX, offsetY, scaleX, scaleY; };

class MotorDrive {
  public:
    enum class DiagnosticsFormat : uint8_t {
      CSV,
      DIAGRAM
    };

    struct DeadzoneResult {
      uint8_t leftMinPwm;
      uint8_t rightMinPwm;
      bool usedEncoders;
      bool valid;
    };

    typedef void (*I2CWriteCallback)(TwoWire &wire, uint8_t addr, uint8_t channel,
                                     int16_t signedDuty, void *ctx);

    struct MotorChannel {
      int pinA = -1;
      int pinB = -1;
      int enPin = -1;
      uint8_t side = 0;       // 0 = left, 1 = right
      uint8_t i2cChannel = 0;
      bool invert = false;
      bool useI2C = false;
      bool active = false;
    };

    MotorDriveIMU imu;  // raw data, FIFO, interrupts, temperature, sleep

    MotorDrive(int in1, int in2, int in3, int in4,
               DriverMode mode = DRIVER_CLASSIC_PWM);

    // 4-wheel (4WD) constructor: mirrors left/right PWM to front and rear axles.
    MotorDrive(int flIn1, int flIn2, int frIn1, int frIn2,
               int rlIn1, int rlIn2, int rrIn1, int rrIn2,
               DriverMode mode = DRIVER_CLASSIC_PWM);

#if MOTORDRIVE_HAS_NEWPING
    MotorDrive(int in1, int in2, int in3, int in4,
               int trig, int echo, int maxDist = 200,
               DriverMode mode = DRIVER_CLASSIC_PWM)
      : MotorDrive(in1, in2, in3, in4, mode) {
      _sonar = new NewPing(trig, echo, maxDist);
      _ping = MotorDriveDetail::ping;
      _freeSonar = MotorDriveDetail::destroy;
      _hasSensor = (_sonar != nullptr);
    }
#endif

    ~MotorDrive();

    void begin();

    // Drivers with dedicated enable pins (PWM goes to ENA/ENB, IN pins are digital).
    void setEnablePins(int enA, int enB);
    void setRearEnablePins(int enRL, int enRR);
    void setDriverMode(DriverMode mode);
    bool is4WD() const { return _has4WD; }

    // v2.4.0: used by MotorDriveServo.h
    bool usesPwmPin(int pin) const;   // is this pin driving a motor with PWM?
    void primePwm();                  // claim motor PWM timers (motors must be stopped)
    bool hasSensor() const { return _hasSensor; }

    // v2.3.2: I2C motor driver hook
    void setI2CDriver(TwoWire &wire, uint8_t addr, I2CWriteCallback cb, void *ctx = nullptr);

    // v2.3.2: 1-to-N multi-motor registry (bounded by MOTORDRIVE_MAX_CHANNELS)
    void clearMotors();
    uint8_t motorCount() const { return _channelCount; }
    bool addMotor(int pinA, int pinB, uint8_t side, int enPin = -1, bool invert = false);
    bool addI2CMotor(uint8_t i2cChannel, uint8_t side, bool invert = false);

    // Output shaping. All PWM values here use the 0-255 scale.
    void setTrim(uint8_t leftMax, uint8_t rightMax);
    void setMinDuty(uint8_t minPwm);       // 0 = off
    void setRampRate(uint16_t pctPerSec);  // 0 = off; needs update() in loop()
    void setPwmRange(uint16_t maxValue);   // default 255; match analogWriteResolution()

    // Phase 2: Calibration & Diagnostics API
    void setMinPwm(uint8_t minPwm);
    void setMotorTrim(uint8_t leftMax, uint8_t rightMax);
    DeadzoneResult calibrateDeadzone(uint8_t startPwm = 40,
                                     uint8_t maxPwm = 160,
                                     uint16_t stepMs = 120);
    void printDiagnostics(Stream &out,
                          DiagnosticsFormat fmt = DiagnosticsFormat::CSV) const;

    // Positional PID (tick-based closed-loop positioning)
    void setPositionPID(float kp, float ki, float kd, long toleranceTicks = 3);
    bool moveToTicks(long leftTargetTicks, long rightTargetTicks, int maxSpeed = 70);
    bool isMovingToPosition() const;
    void cancelPositionMove();

    // Motion, in percent
    void forward(int p);
    void backward(int p);
    void left(int p);
    void right(int p);
    void driveTank(int leftPct, int rightPct);  // -100..100
    void setPWM(long leftPwm, long rightPwm);   // raw: no trim, no min duty
    void stop(bool brake = false);              // immediate, never ramped

    // Gyro heading hold. Returns false (and drives uncorrected) without a ready gyro.
    bool driveStraight(int speed);
    void setHeadingGain(float pctPerDeg, uint8_t maxCorrectionPct = 25);
    void setGyroInverted(bool inverted);

    // Sonar. distance() blocks; the other three do not.
    int distance(int samples = 1);
    bool startDistance(int samples = 1);
    bool distanceReady() const;
    int lastDistance() const;
    void smartNavigate(int speed, int minDistance);

    // MPU-6050 / MPU-6500 / MPU-9250 non-blocking gyro turning
    bool beginGyro(uint8_t mpuAddr = 0x68, TwoWire &wirePort = Wire);
    void startGyroCalibration(uint16_t samples = 100, uint16_t intervalMs = 5);
    void turnAngle(float targetDeg, int speed = 55, unsigned long fallbackMs = 2500);
    void cancelTurn();
    void update();

    bool beginGyroSPI(int csPin, SPIClass &spiPort = SPI, uint32_t dataHz = 8000000UL);
    void sleep();   // stops the motors and sleeps the IMU
    void wake();

    // Compass (MPU-9250 / 9255). Call after beginGyro() or beginGyroSPI().
    bool beginCompass();
    bool hasCompass() const;
    void startCompassCalibration(int spinSpeed = 45, unsigned long durationMs = 15000);
    bool isCompassCalibrating() const;
    bool isCompassCalibrated() const;
    CompassCalibration getCompassCalibration() const;
    void setCompassCalibration(const CompassCalibration &cal);
    void setDeclination(float deg);       // east positive
    void setCompassOffset(float deg);     // if the chip's X axis is not the robot's front
    void setCompassFilter(float weight);  // 0.01 smooth .. 1.0 magnetometer only
    void setHeadingTolerance(float deg);
    bool headingReady() const;
    float getHeading() const;             // 0-359.9, clockwise from north; -1 if unknown

    // All non-blocking: keep calling update()
    bool pointTo(float headingDeg, int speed = 45, unsigned long timeoutMs = 6000);
    bool moveTo(float headingDeg, int speed = 55, unsigned long durationMs = 0);  // 0 = until stop()
    void setMoveSpeed(int speed);         // change speed during moveTo()
    bool isPointing() const;
    bool isMovingToHeading() const;
    bool headingFailed() const;           // timed out or compass data lost

    bool pointNorth(int speed = 45) { return pointTo(DIR_NORTH, speed); }
    bool pointNorthEast(int speed = 45) { return pointTo(DIR_NORTHEAST, speed); }
    bool pointEast(int speed = 45) { return pointTo(DIR_EAST, speed); }
    bool pointSouthEast(int speed = 45) { return pointTo(DIR_SOUTHEAST, speed); }
    bool pointSouth(int speed = 45) { return pointTo(DIR_SOUTH, speed); }
    bool pointSouthWest(int speed = 45) { return pointTo(DIR_SOUTHWEST, speed); }
    bool pointWest(int speed = 45) { return pointTo(DIR_WEST, speed); }
    bool pointNorthWest(int speed = 45) { return pointTo(DIR_NORTHWEST, speed); }

    bool moveNorth(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_NORTH, speed, ms); }
    bool moveNorthEast(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_NORTHEAST, speed, ms); }
    bool moveEast(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_EAST, speed, ms); }
    bool moveSouthEast(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_SOUTHEAST, speed, ms); }
    bool moveSouth(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_SOUTH, speed, ms); }
    bool moveSouthWest(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_SOUTHWEST, speed, ms); }
    bool moveWest(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_WEST, speed, ms); }
    bool moveNorthWest(int speed = 55, unsigned long ms = 0) { return moveTo(DIR_NORTHWEST, speed, ms); }

    // Arcade and kinematics
    void driveArcade(int throttle, int turn);                  // -100..100, +turn = right
    bool setWheelVelocity(float linearMps, float angularRadps);  // +angular = left (ROS)
    void setWheelSpeed(float leftCmS, float rightCmS);
    void setWheelRPM(float leftRpm, float rightRpm);
    void setMaxWheelSpeed(float cmPerSec);   // measured speed at full power
    void setVelocityPID(float kp, float ki, float kd = 0);
    void setCommandTimeout(unsigned long ms);  // stop if velocity commands stop; 0 = off
    bool speedFault() const;

    // Encoders and odometry. A pins must support attachInterrupt().
    bool attachEncoders(int leftA, int rightA, int leftB = -1, int rightB = -1);
    void setEncoderInverted(bool left, bool right);  // quadrature only
    void setEncoderDebounce(unsigned long us);
    void setOdometry(float wheelDiameterCm, float ticksPerRev, float trackWidthCm);
    void setTrackWidth(float cm);
    void resetEncoders();
    void resetOdometry();
    long leftTicks() const;
    long rightTicks() const;
    float leftSpeed() const;   // cm/s
    float rightSpeed() const;
    float leftRPM() const;
    float rightRPM() const;
    Pose getPose() const;
    float getDistanceCm() const;
    bool moveDistance(float cm, int speed = 55);  // non-blocking; negative = backward
    bool isMovingDistance() const;
    bool moveFailed() const;

    // External yaw (BNO085, ICM-20948, your own filter...). Degrees, CCW positive.
    void setExternalYaw(float yawDeg);
    void setExternalYawInverted(bool inverted);  // for clockwise-positive sources
    void setExternalYawTimeout(unsigned long ms);
    void useInternalYaw();
    bool headingAvailable() const;

    // HC-SR04 style sensor timed by interrupt (no NewPing needed)
    bool beginEchoSensor(int trig, int echo, int maxDistCm = 200) {
      return beginEchoImpl(trig, echo, maxDistCm, MOTORDRIVE_PCINT_ENABLED);
    }

    // Turn tuning
    void setGyroDeadband(float dps);
    void setTurnSlowdown(float angleDeg, int speed);
    void setTurnTolerance(float deg);

    bool isCalibrating() const;
    bool isTurning() const;
    bool isDrivingStraight() const;
    bool hasGyro() const;
    ImuModel imuModel() const;
    float getYawDeg() const;

  private:
    static const uint8_t MAX_SAMPLES = 9;

    int _in1, _in2, _in3, _in4;
    int _enA = -1, _enB = -1;
    bool _has4WD = false;
    int _rlIn1 = -1, _rlIn2 = -1, _rrIn1 = -1, _rrIn2 = -1;
    int _enRL = -1, _enRR = -1;
    DriverMode _driverMode = DRIVER_CLASSIC_PWM;
    bool _begun = false;

    // I2C driver state
    TwoWire *_i2cWire = &Wire;
    uint8_t _i2cAddr = 0;
    I2CWriteCallback _i2cCb = nullptr;
    void *_i2cCtx = nullptr;

    // Multi-motor channels (1..MOTORDRIVE_MAX_CHANNELS)
    MotorChannel _channels[MOTORDRIVE_MAX_CHANNELS];
    uint8_t _channelCount = 0;

    // Sonar (members exist in every build so the class layout never changes)
    void* _sonar = nullptr;
    int (*_ping)(void*) = nullptr;
    void (*_freeSonar)(void*) = nullptr;
    bool _hasSensor = false;
    bool _pingActive = false;
    bool _pingReady = false;
    uint8_t _pingTarget = 1;
    uint8_t _pingCount = 0;
    int _pingBuf[MAX_SAMPLES];
    int _lastDistance = 999;
    unsigned long _lastPingMs = 0;

    // Output shaping
    uint8_t _leftMax  = 255;
    uint8_t _rightMax = 255;
    uint8_t _minDuty  = 0;
    uint16_t _pwmRange = 255;
    uint16_t _rampRate = 0;

    // Signed duty in PWM units
    float _curL = 0, _curR = 0;
    long _tgtL = 0, _tgtR = 0;
    long _floorL = 0, _floorR = 0;
    unsigned long _lastRampMs = 0;

    // Heading hold
    bool _straight = false;
    int _straightSpeed = 0;
    float _straightHeading = 0.0f;
    float _headingGain = 2.0f;
    uint8_t _maxCorrection = 25;
    bool _gyroInverted = false;

    // Navigation
    NavState _navState = NAV_FORWARD;
    unsigned long _movementTimer = 0;
    bool _navPinging = false;
    bool _navGyroTurn = false;

    // Compass
    bool _hasCompass = false;
    bool _headingValid = false;
    bool _magCal = false;
    bool _magCalibrated = false;
    float _heading = 0.0f;        // fused magnetic heading
    float _declination = 0.0f, _compassOffset = 0.0f;
    float _filterWeight = 0.05f, _headingTolDeg = 5.0f;
    CompassCalibration _cal = {0.0f, 0.0f, 1.0f, 1.0f};
    float _minX = 0, _maxX = 0, _minY = 0, _maxY = 0;
    uint16_t _magSamples = 0;
    unsigned long _lastMagMs = 0, _lastPollMs = 0, _magCalStartMs = 0, _magCalDurationMs = 0;

    HeadingMode _headingMode = HEADING_IDLE;
    bool _moveAfterAlign = false;
    bool _headingFailed = false;
    float _targetHeading = 0.0f;
    int _headingSpeed = 45;
    unsigned long _headingStartMs = 0, _headingLimitMs = 0, _moveDurationMs = 0;

    // Gyro
    bool _hasGyro = false;
    float _gyroZOffsetDps = 0.0f;
    float _yawDeg = 0.0f;
    float _deadbandDps = 0.35f;

    bool _calibrating = false;
    uint16_t _calibTargetSamples = 0;
    uint16_t _calibCount = 0;
    uint16_t _calibIntervalMs = 5;
    long _calibSumRaw = 0;
    unsigned long _lastCalibMs = 0;

    TurnState _turnState = TURN_IDLE;
    float _turnTargetDeg = 0.0f;
    float _turnAccumDeg = 0.0f;
    float _slowAngleDeg = 20.0f;
    float _toleranceDeg = 2.0f;
    int _slowSpeed = 38;
    int _turnSpeed = 55;
    unsigned long _lastGyroMs = 0;
    unsigned long _turnStartMs = 0;
    unsigned long _fallbackMs = 2500;

    // External yaw
    bool _extActive = false, _extInverted = false;
    float _extLast = 0;
    unsigned long _extMs = 0, _extTimeoutMs = 250;

    // Encoders and odometry
    bool _hasEncoders = false;
    float _cmPerTick = 0, _circumferenceCm = 0, _trackCm = 0;
    float _x = 0, _y = 0, _theta = 0, _travelCm = 0, _odomYaw = 0;
    long _odomTicks[2] = {0, 0};
    long _speedTicks[2] = {0, 0};
    unsigned long _speedTickUs[2] = {0, 0};
    unsigned long _speedMs = 0;
    float _speed[2] = {0, 0};

    // Velocity control
    bool _velocityActive = false, _speedFault = false;
    float _target[2] = {0, 0}, _integ[2] = {0, 0}, _pidPrev[2] = {0, 0};
    float _kp = 1.0f, _ki = 2.0f, _kd = 0.0f, _maxSpeed = 50.0f;
    unsigned long _targetStartMs[2] = {0, 0};
    unsigned long _cmdMs = 0, _cmdTimeoutMs = 0;

    // Positional PID
    bool _posPidActive = false;
    long _posTarget[2] = {0, 0};
    long _posPrevMeas[2] = {0, 0};
    float _posInteg[2] = {0.0f, 0.0f};
    unsigned long _posLastMs = 0;
    float _posKp = 0.35f, _posKi = 0.02f, _posKd = 0.08f;
    long _posTolTicks = 3;
    int _posMaxSpeed = 70;

    // Distance moves
    bool _distActive = false, _moveFailed = false, _distUsesYaw = false;
    float _distGoalCm = 0, _distYaw = 0;
    int _distSign = 1, _distSpeed = 55;
    long _distStart[2] = {0, 0}, _distLast[2] = {0, 0};
    unsigned long _distTickMs[2] = {0, 0};

    // Echo sensor
    bool _echoMode = false;
    int _trigPin = -1, _maxDistCm = 200;
    unsigned long _trigUs = 0;

    bool beginEchoImpl(int trig, int echo, int maxDistCm, bool pinChange);
    void serviceEcho();
    void storePing(int cm);
    void applyYawDelta(float deltaDeg);
    void checkYawSource();
    void serviceOdometry();
    void serviceVelocity(unsigned long nowMs);
    void servicePositionPID(unsigned long nowMs);
    void driveVelocity(float dt);
    unsigned long tickTime(uint8_t i) const;
    void serviceDistance(unsigned long nowMs);

    long pctToDuty(int pct, uint8_t maxPwm) const;
    long scalePwm(uint8_t pwm) const;
    void command(long l, long r, long floorL, long floorR, bool ramped);
    void commandPct(int leftPct, int rightPct, bool ramped);
    void writeOutputs();
    void writeChannel(int pinA, int pinB, int en, long signedDuty);
    void writeLevel(int pin, bool high, bool pwmPin);
    static void outputPin(int pin, bool pwmPin);
    void serviceRamp(unsigned long nowMs);
    void serviceStraight();
    void servicePing();
    void cancelModes();
    static int median(int* buf, int count);

    void finishGyroBegin();
    void serviceCompass(unsigned long nowMs);
    void serviceHeading(unsigned long nowMs);
    void finishCompassCalibration();
    void updateGyroIntegration(unsigned long nowMs);
    void updateTurnState(unsigned long nowMs);
};

#endif
