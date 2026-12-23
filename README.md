```markdown
# MotorDrive

**MotorDrive** is an Arduino library for controlling dual DC motor drivers (**L298N**, **L293D**, **TB6612FNG**, and **MX1508**) with optional **NewPing** ultrasonic distance filtering and non-blocking **MPU-6050 / MPU-6500 / MPU-9250** gyro turning.

## Key Features

* **Driver Modes & Braking:** Supports `DRIVER_CLASSIC_PWM` and `DRIVER_MX1508`, per-side PWM trim (`setTrim()`), and coast or active brake `stop(bool brake = false)`.
* **Non-Blocking Navigation:** Uses `millis()` state machines in `smartNavigate()` with single-tick distance caching to avoid blocking loops.
* **Bounded Median Filtering:** `distance(samples)` samples up to 9 readings with bubble-sort median filtering (and skips extra delays when `samples <= 1`).
* **Core-Safe `NewPing` Guards:** Automatically guards `NewPing` via `MOTORDRIVE_HAS_NEWPING` and supports `MOTORDRIVE_NO_NEWPING` / `MOTORDRIVE_USE_NEWPING` for non-AVR boards (such as STM32U585 / UNO Q targets).
* **Non-Blocking IMU Turning:** Auto-detects `MPU-6050`, `MPU-6500`, and `MPU-9250` over I2C (`Wire` or a custom `TwoWire` bus) with `beginGyro()`, `startGyroCalibration()`, `turnAngle()`, `getYawDeg()`, and `update()`.

## Quick Start

### MX1508 + MPU-6500 (Non-Blocking Gyro Turn)

```cpp
#include <Wire.h>
#include <MotorDrive.h>

MotorDrive drive(3, 5, 6, 9, DRIVER_MX1508);

void setup() {
  Wire.begin();
  drive.begin();
  drive.setTrim(200, 175);

  if (drive.beginGyro(0x68, Wire)) {
    drive.startGyroCalibration(150, 5);
  }
}

void loop() {
  drive.update();

  if (!drive.isCalibrating() && !drive.isTurning()) {
    // Example: queue a 90-degree turn once calibrated
    // drive.turnAngle(90.0f, 55, 2500);
  }
}

```

### Guarding `NewPing` on Non-AVR Cores

```cpp
#define MOTORDRIVE_NO_NEWPING
#include <MotorDrive.h>

```

Or explicitly opt in when your core supports `NewPing`:

```cpp
#define MOTORDRIVE_USE_NEWPING
#include <MotorDrive.h>

```

## Library Examples

Included sketches under **File > Examples > MotorDrive**:

1. **`MotorCalibration`:** Directional verification and motor speed mapping.
2. **`DistanceMonitor`:** Real-time median distance filtering readout.
3. **`UltrasonicPatrol`:** Autonomous navigation and obstacle handling.

## Dependencies & Licensing

* **Dependencies:** [NewPing Library](https://github.com/teckel12/arduino-new-ping) (guarded for AVR / explicit opt-in builds) and `Wire`.
* **License:** Released under the [MIT License](LICENSE).

```

```
