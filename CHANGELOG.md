# Changelog

## 2.3.2
- Added custom I2C motor driver hook (`DRIVER_I2C`, `setI2CDriver()`) without adding external library dependencies.
- Added bounded 1-to-N multi-motor channel registry (`clearMotors()`, `addMotor()`, `addI2CMotor()`, `motorCount()`, `MOTORDRIVE_MAX_CHANNELS`).
- Updated `library.properties` to `2.3.2`.

## 2.3.1
- Added mirrored 4WD constructor, `setRearEnablePins()`, `is4WD()`, and non-blocking tick-based positional PID (`setPositionPID()`, `moveToTicks()`, `isMovingToPosition()`, `cancelPositionMove()`).
- Added `setMinPwm()`, `setMotorTrim()`, `calibrateDeadzone()`, and `printDiagnostics()` (`CSV` and `DIAGRAM` formats).
- Fixed ESP32 `-Wvolatile` warnings in `src/MotorDriveMotion.cpp` and `examples/16_ArcadeJoystick/16_ArcadeJoystick.ino`.
