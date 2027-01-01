# Changelog

## 2.5.0
- Added `MotorDriveLite.h/.cpp`: speed control and ramping for 1 to N motors, with no dependencies beyond `Arduino.h`. Per-motor PWM limits and inversion, differential drive helpers, and a callback for I2C drivers.
- Examples 25-27.

## 2.4.1
- Fixed: `calibrateDeadzone()` mixed two PWM scales when `setPwmRange()` was not 255, so the saved minimum duty was too high. Arguments and results are now always 0-255.
## 2.4.0
- Added `MotorDriveServo.h`: servo presets (SG90, MG90, MG995, MG996R, continuous), turret aiming by bearing or compass heading, and ultrasonic radar (scan, track, motion detection, mapping, navigation).
- Added STM32 and Zephyr (UNO Q, VENTUNO Q) architectures. New dependency: Servo.
- Fixed: Zephyr boards no longer call `pinMode()` on motor PWM pins.
- Fixed: ESP32 pin levels are chosen per motor channel, not from `enA` alone.
- Added `usesPwmPin()`, `primePwm()`, `hasSensor()`. Examples 21-24.

## 2.3.2
- Added custom I2C motor driver hook (`DRIVER_I2C`, `setI2CDriver()`) without adding external library dependencies.
- Added bounded 1-to-N multi-motor channel registry (`clearMotors()`, `addMotor()`, `addI2CMotor()`, `motorCount()`, `MOTORDRIVE_MAX_CHANNELS`).
- Updated `library.properties` to `2.3.2`.

## 2.3.1
- Added mirrored 4WD constructor, `setRearEnablePins()`, `is4WD()`, and non-blocking tick-based positional PID (`setPositionPID()`, `moveToTicks()`, `isMovingToPosition()`, `cancelPositionMove()`).
- Added `setMinPwm()`, `setMotorTrim()`, `calibrateDeadzone()`, and `printDiagnostics()` (`CSV` and `DIAGRAM` formats).
- Fixed ESP32 `-Wvolatile` warnings in `src/MotorDriveMotion.cpp` and `examples/16_ArcadeJoystick/16_ArcadeJoystick.ino`.
