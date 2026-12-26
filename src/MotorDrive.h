#ifndef MOTORDRIVE_H
#define MOTORDRIVE_H

#include <Arduino.h>
#include <Wire.h>
#include "MotorDriveIMU.h"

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
  DRIVER_MX1508       // MX1508 dual H-bridge (brake/coast)
};

enum Direction {  // compass headings in degrees
  DIR_NORTH = 0,   DIR_NORTHEAST = 45,  DIR_EAST = 90,  DIR_SOUTHEAST = 135,
  DIR_SOUTH = 180, DIR_SOUTHWEST = 225, DIR_WEST = 270, DIR_NORTHWEST = 315
};

enum HeadingMode { HEADING_IDLE, HEADING_ALIGN, HEADING_MOVE };

struct CompassCalibration { float offsetX, offsetY, scaleX, scaleY; };

class MotorDrive {
  public:
    MotorDriveIMU imu;  // raw data, FIFO, interrupts, temperature, sleep

    MotorDrive(int in1, int in2, int in3, int in4,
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
    void setDriverMode(DriverMode mode);

    // Output shaping. All PWM values here use the 0-255 scale.
    void setTrim(uint8_t leftMax, uint8_t rightMax);
    void setMinDuty(uint8_t minPwm);       // 0 = off
    void setRampRate(uint16_t pctPerSec);  // 0 = off; needs update() in loop()
    void setPwmRange(uint16_t maxValue);   // default 255; match analogWriteResolution()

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
    DriverMode _driverMode = DRIVER_CLASSIC_PWM;
    bool _begun = false;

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

    long pctToDuty(int pct, uint8_t maxPwm) const;
    long scalePwm(uint8_t pwm) const;
    void command(long l, long r, long floorL, long floorR, bool ramped);
    void commandPct(int leftPct, int rightPct, bool ramped);
    void writeOutputs();
    void writeChannel(int pinA, int pinB, int en, long signedDuty);
    void writeLevel(int pin, bool high);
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
