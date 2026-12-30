#ifndef MOTOR_DRIVE_SERVO_H
#define MOTOR_DRIVE_SERVO_H

#include <Arduino.h>
#include <math.h>

#if defined(ESP32)
  #include <esp_arduino_version.h>
  #define MOTORDRIVE_SERVO_ESP32_LEDC 1
#else
  #include <Servo.h>
  #define MOTORDRIVE_SERVO_ESP32_LEDC 0
#endif

enum MotorDriveServoProfile : uint8_t {
  SERVO_PROFILE_SG90 = 0,
  SERVO_PROFILE_MG90,
  SERVO_PROFILE_MG995,
  SERVO_PROFILE_MG996,
  SERVO_PROFILE_MG996R,
  SERVO_PROFILE_DS3218,
  SERVO_PROFILE_CUSTOM
};

enum MotorDriveRadarMode : uint8_t {
  RADAR_MODE_IDLE = 0,
  RADAR_MODE_SWEEP,
  RADAR_MODE_SECTOR_SCAN,
  RADAR_MODE_LOCK_TARGET
};

struct MotorDriveRadarHit {
  bool valid = false;
  uint8_t angleDeg = 90;
  float distanceCm = -1.0f;
  uint32_t timestampMs = 0;
};

struct MotorDriveRadarBin {
  float distanceCm = -1.0f;
  uint32_t timestampMs = 0;
  bool occupied = false;
};

class MotorDriveServo {
  public:
    static const uint8_t RADAR_MAX_BINS = 37; // 0..180 deg in 5-deg steps

    MotorDriveServo();

    // Servo profile & attachment
    void setProfile(MotorDriveServoProfile profile);
    void setPulseRange(uint16_t minUs, uint16_t maxUs, uint16_t maxAngleDeg = 180, uint16_t freqHz = 50);
    bool attach(int pin, int channelOrTimer = -1, int initialAngle = 90);
    void detach();
    bool isAttached() const;

    // Standard Servo-compatible API
    void write(int angleDeg);
    void writeMicroseconds(uint16_t pulseUs);
    int read() const;
    uint16_t readMicroseconds() const;

    // Smooth & constrained motion
    void setLimits(uint8_t minAngleDeg, uint8_t maxAngleDeg);
    void setTrim(int8_t trimDeg);
    void setInvert(bool invert);
    void setMaxSpeedDegPerSec(float degPerSec); // 0 = instant
    void moveTo(int targetAngleDeg);
    bool isMoving() const;

    // IMU / MPU9250 heading-lock helpers (pass headingDeg in [0, 360) or [-180, 180])
    void setMountYawOffset(float offsetDeg);
    void setHeadingDeadband(float deadbandDeg);
    void faceWorldHeading(float targetWorldHeadingDeg, float currentYawDeg);
    void faceRelativeBearing(float relativeBearingDeg, float currentYawDeg = 0.0f);
    void trackTargetHeading(float targetHeadingDeg, float currentYawDeg, float kp = 0.85f);

    // Ultrasonic radar / sweeping API (attach external distance callback or cm reading)
    typedef float (*DistanceProviderCm)();
    void setDistanceProvider(DistanceProviderCm provider);
    void configureRadar(uint8_t minAngleDeg = 15,
                        uint8_t maxAngleDeg = 165,
                        uint8_t stepDeg = 5,
                        uint16_t dwellMs = 45,
                        float detectionThresholdCm = 60.0f);
    void startRadarSweep();
    void startSectorScan(uint8_t centerAngleDeg, uint8_t halfSpanDeg, uint8_t stepDeg = 5, uint16_t dwellMs = 45);
    void lockRadarTarget(uint8_t angleDeg);
    void stopRadar();
    MotorDriveRadarMode getRadarMode() const;

    // Feed readings manually (or let update() pull from DistanceProviderCm)
    void submitRadarSample(uint8_t angleDeg, float distanceCm, uint32_t nowMs = 0);
    MotorDriveRadarHit getClosestHit() const;
    MotorDriveRadarHit getLatestHit() const;
    const MotorDriveRadarBin* getRadarBins(uint8_t& outCount) const;
    bool hasObstacleInSector(uint8_t startDeg, uint8_t endDeg, float maxDistanceCm, float* outClosestCm = nullptr) const;
    uint8_t findClearHeading(uint8_t preferredDeg = 90, float minClearanceCm = 50.0f) const;

    // Non-blocking tick (call inside loop())
    void update(uint32_t nowMs = 0);

  private:
    int _pin = -1;
    int _channel = -1;
    bool _attached = false;

    uint16_t _minUs = 544;
    uint16_t _maxUs = 2400;
    uint16_t _maxAngleDeg = 180;
    uint16_t _freqHz = 50;

    uint8_t _minAngle = 0;
    uint8_t _maxAngle = 180;
    int8_t _trimDeg = 0;
    bool _invert = false;

    float _currentAngle = 90.0f;
    float _targetAngle = 90.0f;
    uint16_t _currentUs = 1500;
    float _maxSpeedDegPerSec = 0.0f;
    uint32_t _lastMoveMs = 0;

    // MPU9250 heading compensation
    float _mountYawOffsetDeg = 0.0f;
    float _headingDeadbandDeg = 1.5f;

    // Radar state
    DistanceProviderCm _distanceProvider = nullptr;
    MotorDriveRadarMode _radarMode = RADAR_MODE_IDLE;
    uint8_t _radarMinDeg = 15;
    uint8_t _radarMaxDeg = 165;
    uint8_t _sectorCenterDeg = 90;
    uint8_t _sectorHalfSpanDeg = 35;
    uint8_t _radarStepDeg = 5;
    uint16_t _radarDwellMs = 45;
    float _radarThresholdCm = 60.0f;
    int16_t _radarCurrentDeg = 90;
    int8_t _radarDir = 1;
    uint32_t _lastRadarStepMs = 0;
    bool _awaitingSampleAtAngle = false;

    MotorDriveRadarBin _bins[RADAR_MAX_BINS];
    uint8_t _binCount = 0;
    MotorDriveRadarHit _latestHit;
    MotorDriveRadarHit _closestHit;

#if !MOTORDRIVE_SERVO_ESP32_LEDC
    Servo _servo;
#endif

    uint16_t angleToPulseUs(float angleDeg) const;
    void writePulseHardware(uint16_t pulseUs);
    uint8_t angleToBinIndex(uint8_t angleDeg) const;
    void rebuildRadarBins();
    static float wrapDeg180(float deg);
    static float wrapDeg360(float deg);
};

#endif
