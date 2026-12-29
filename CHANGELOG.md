# Changelog

## 2.4.0
- Added mirrored 4WD constructor and `setRearEnablePins()` / `is4WD()` support.
- Added non-blocking tick-based positional PID (`setPositionPID()`, `moveToTicks()`, `isMovingToPosition()`, `cancelPositionMove()`).
- Updated `library.properties` to `2.4.0` and expanded `keywords.txt` and `README.md`.

## 2.3.0
- Added `setMinPwm()`, `setMotorTrim()`, `calibrateDeadzone()`, and `printDiagnostics()` (`CSV` and `DIAGRAM` formats).
- Fixed ESP32 `-Wvolatile` warnings in `src/MotorDriveMotion.cpp`.
- Added GitHub Actions CI matrix (`avr-uno`, `esp32-devkit`, `renesas-uno-r4-wifi`) and fixed `examples/16_ArcadeJoystick/16_ArcadeJoystick.ino` for ESP32.
