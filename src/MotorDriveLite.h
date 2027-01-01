// MotorDriveLite: speed and ramping for 1..N DC motors, and nothing else.
// Needs only Arduino.h: no Wire, SPI, Servo, NewPing, floats or heap.
#ifndef MOTORDRIVE_LITE_H
#define MOTORDRIVE_LITE_H

#include <Arduino.h>

#ifndef MOTORDRIVE_DRIVERMODE_DEFINED   // shared with MotorDrive.h
#define MOTORDRIVE_DRIVERMODE_DEFINED
enum DriverMode {
  DRIVER_CLASSIC_PWM, // L298N / L293D / TB6612 style
  DRIVER_MX1508,      // MX1508 dual H-bridge (brake/coast)
  DRIVER_I2C          // Custom I2C expander / PWM controller callback
};
#endif

const uint8_t MOTORLITE_NO_PIN = 255;

// One motor (8 bytes of RAM). Two pins: IN1, IN2 (both PWM).
// Three pins: IN1, IN2 (digital), EN (PWM). No pins: driven by setWriter().
struct MotorLite {
  MotorLite(uint8_t in1 = MOTORLITE_NO_PIN, uint8_t in2 = MOTORLITE_NO_PIN,
            uint8_t en = MOTORLITE_NO_PIN)
    : pinA(in1), pinB(in2), pinEn(en) {}

  uint8_t pinA, pinB, pinEn;
  uint8_t minPwm = 0, maxPwm = 255;
  int8_t current = 0, target = 0;   // percent
  uint8_t flags = 0;
};

// duty is -255..255. Used for motors created without pins.
typedef void (*MotorLiteWriter)(uint8_t motor, int16_t duty, bool brake);

class MotorDriveLite {
  public:
    // An array of motors: the count is worked out for you
    template <uint8_t N>
    MotorDriveLite(MotorLite (&motors)[N], DriverMode mode = DRIVER_CLASSIC_PWM)
      : MotorDriveLite(static_cast<MotorLite*>(motors), N, mode) {}
    // A single motor
    MotorDriveLite(MotorLite &motor, DriverMode mode = DRIVER_CLASSIC_PWM)
      : MotorDriveLite(&motor, (uint8_t)1, mode) {}
    MotorDriveLite(MotorLite* motors, uint8_t count, DriverMode mode = DRIVER_CLASSIC_PWM);

    void begin();
    uint8_t count() const { return _count; }

    // Speeds are percent, -100..100
    void setSpeed(uint8_t motor, int speed);
    void setAll(int speed);
    void stop(bool brake = false);                  // immediate, never ramped
    void stopMotor(uint8_t motor, bool brake = false);

    // Differential drive. Motors alternate left, right, left, right...
    void driveTank(int leftSpeed, int rightSpeed);
    void forward(int speed)  { driveTank(speed, speed); }
    void backward(int speed) { driveTank(-speed, -speed); }
    void left(int speed)     { driveTank(-speed, speed); }
    void right(int speed)    { driveTank(speed, -speed); }
    void setRightSide(uint8_t motor, bool isRight);

    // Setup per motor. PWM values are 0..255.
    void setInverted(uint8_t motor, bool inverted);
    void setLimits(uint8_t motor, uint8_t minPwm, uint8_t maxPwm);
    void setAllLimits(uint8_t minPwm, uint8_t maxPwm);
    void setWriter(MotorLiteWriter writer) { _writer = writer; }

    // Ramping, in percent per second (up to 1000). 0 = off. Needs update().
    void setRamp(uint16_t percentPerSecond);
    void update();
    bool isRamping() const;
    int speed(uint8_t motor) const;        // what the motor is doing now
    int targetSpeed(uint8_t motor) const;

  private:
    static const uint8_t RIGHT = 1, INVERTED = 2;

    MotorLite* _m;
    MotorLiteWriter _writer = nullptr;
    uint8_t _count;
    uint8_t _mode;
    uint16_t _rate = 0, _acc = 0, _last = 0;

    void aim(uint8_t motor, int speed);
    void write(const MotorLite &m, uint8_t index);
    static void level(uint8_t pin, bool high, bool pwmPin);
};

#endif
