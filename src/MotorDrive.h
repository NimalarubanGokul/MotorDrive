#ifndef MOTORDRIVE_H
#define MOTORDRIVE_H

#include <Arduino.h>
#include <Wire.h>

// Allows users to disable NewPing to avoid pin conflicts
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
  DRIVER_CLASSIC_PWM, // L298N / L293D / TB6612 style (PWM on active pin, LOW on opposite)
  DRIVER_MX1508       // MX1508 dual H-bridge (supports PWM decay & brake/coast)
};

enum ImuModel {
  IMU_NONE = 0,
  IMU_MPU6050,
  IMU_MPU6500,
  IMU_MPU9250
};

class MotorDrive {
  public:
    MotorDrive(int in1, int in2, int in3, int in4,
               DriverMode mode = DRIVER_CLASSIC_PWM);

#if MOTORDRIVE_HAS_NEWPING
    MotorDrive(int in1, int in2, int in3, int in4,
               int trig, int echo, int maxDist = 200,
               DriverMode mode = DRIVER_CLASSIC_PWM);
#endif

    ~MotorDrive();

    void begin();
    void setTrim(uint8_t leftMax, uint8_t rightMax);
    void setDriverMode(DriverMode mode);

    void forward(int p);
    void backward(int p);
    void left(int p);
    void right(int p);
    void stop(bool brake = false);

    int distance(int samples = 1);
    void smartNavigate(int speed, int minDistance);

    // MPU-6050 / MPU-6500 / MPU-9250 non-blocking gyro turning
    bool beginGyro(uint8_t mpuAddr = 0x68, TwoWire &wirePort = Wire);
    void startGyroCalibration(uint16_t samples = 100, uint16_t intervalMs = 5);
    void turnAngle(float targetDeg, int speed = 55, unsigned long fallbackMs = 2500);
    void cancelTurn();
    void update();

    bool isCalibrating() const;
    bool isTurning() const;
    bool hasGyro() const;
    ImuModel imuModel() const;
    float getYawDeg() const;

  private:
    int _in1, _in2, _in3, _in4;
    DriverMode _driverMode = DRIVER_CLASSIC_PWM;

#if MOTORDRIVE_HAS_NEWPING
    NewPing* _sonar = nullptr;
#endif
    bool _hasSensor = false;

    uint8_t _leftMax  = 200;
    uint8_t _rightMax = 175;

    // Non-blocking navigation state
    NavState _navState = NAV_FORWARD;
    unsigned long _movementTimer = 0;

    // IMU / Gyro state
    TwoWire* _wire = &Wire;
    uint8_t _mpuAddr = 0x68;
    bool _hasGyro = false;
    ImuModel _imuModel = IMU_NONE;
    float _gyroScaleLsbPerDps = 131.0f; // +/-250 dps default
    float _gyroZOffsetDps = 0.0f;
    float _yawDeg = 0.0f;

    // Non-blocking calibration state
    bool _calibrating = false;
    uint16_t _calibTargetSamples = 0;
    uint16_t _calibCount = 0;
    uint16_t _calibIntervalMs = 5;
    long _calibSumRaw = 0;
    unsigned long _lastCalibMs = 0;

    // Non-blocking turn state
    TurnState _turnState = TURN_IDLE;
    float _turnTargetDeg = 0.0f;
    float _turnAccumDeg = 0.0f;
    int _turnSpeed = 55;
    unsigned long _lastGyroMs = 0;
    unsigned long _turnStartMs = 0;
    unsigned long _fallbackMs = 2500;

    void writeChannel(int pinA, int pinB, uint8_t duty, bool brakeOnZero = false);
    void driveTank(int leftSignedPct, int rightSignedPct);

    bool writeRegister(uint8_t reg, uint8_t val);
    bool readRegisters(uint8_t startReg, uint8_t count, uint8_t* dest);
    bool readGyroZRateDps(float &dpsOut);
    void updateGyroIntegration(unsigned long nowMs);
    void updateTurnState(unsigned long nowMs);
};

#endif
