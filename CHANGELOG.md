# Changelog

All notable changes to **MotorDrive** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [2.3.0] - 2026-12-29

### Added
- GitHub Actions CI workflow (`.github/workflows/arduino-ci.yml`) validating metadata and compiling examples across AVR (`uno`), ESP32 (`esp32`), and Renesas (`unor4wifi`).
- Phase 2 calibration and diagnostics API in `MotorDrive`: `setMinPwm()`, `setMotorTrim()`, `calibrateDeadzone()`, and `printDiagnostics()` (`CSV` and `DIAGRAM` formats with slip detection).
- Example `20_DeadzoneCalibration` demonstrating bench deadzone calibration, trim setup, and live diagnostics output.
- Comparison table and CI status badge in `README.md`.

### Fixed
- `examples/16_ArcadeJoystick/16_ArcadeJoystick.ino` ESP32 ADC pin guards and resolution scaling.
- Deprecated `volatile` chained assignments in `src/MotorDriveMotion.cpp`.

## [2.2.1] - Baseline

### Included
- Modular C++ core across `MotorDrive.h`/`.cpp`, `MotorDriveIMU.h`/`.cpp`, `MotorDriveISR.h`/`.cpp`, and `MotorDriveMotion.cpp`.
- 19 progressive examples (`01_BasicDrive` through `19_NonBlockingSonar`).
- Wokwi simulation rigs under `extras/wokwi/` and Arduino IDE metadata.
