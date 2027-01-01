[![Arduino CI](https://github.com/NimalarubanGokul/MotorDrive/actions/workflows/arduino-ci.yml/badge.svg)](https://github.com/NimalarubanGokul/MotorDrive/actions/workflows/arduino-ci.yml)


# MotorDrive

**Latest release:** [download the newest version](https://github.com/NimalarubanGokul/MotorDrive/releases/latest)

## Links

- [MotorDrive documentation website](https://nimalarubangokul.github.io/MotorDrive/)
- [MotorDrive source code on GitHub](https://github.com/NimalarubanGokul/MotorDrive)
- [All releases and downloads](https://github.com/NimalarubanGokul/MotorDrive/releases)
- [Changelog](https://github.com/NimalarubanGokul/MotorDrive/blob/main/CHANGELOG.md)
- [Example sketches](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples)
- [Report a bug or ask for a feature](https://github.com/NimalarubanGokul/MotorDrive/issues)
- [MotorDrive on arduinolibraries.info](https://www.arduinolibraries.info/libraries/motor-drive)

Install from the Arduino IDE: open **Library Manager**, search for `MotorDrive` and choose the one by Nimalaruban Gokul.

Arduino library for dual DC motor drivers (**L298N**, **L293D**, **TB6612FNG**, **MX1508 / TC1508A**,
custom **I2C** callbacks, and 1-to-N channel arrays) with optional **NewPing** ultrasonic sensing
and **MPU-6050 / 6500 / 9250** gyro control.

## MotorDriveLite (v2.5.0)

For sketches that only need to turn motors: speed and ramping for 1 to N motors, on the same
L298N, L293D, TB6612FNG, MX1508 and I2C drivers. Each motor uses 8 bytes of RAM.

```cpp
#include <MotorDriveLite.h>

MotorLite motors[] = { MotorLite(5, 6), MotorLite(9, 10) };   // add as many as you need
MotorDriveLite drive(motors, DRIVER_MX1508);

void setup() {
  drive.begin();
  drive.setRamp(150);        // percent per second
  drive.forward(70);
}

void loop() {
  drive.update();            // runs the ramp
}
```

| Wiring | Declare as |
|---|---|
| IN1, IN2 on PWM pins | `MotorLite(in1, in2)` |
| IN1, IN2 plus a PWM enable pin | `MotorLite(in1, in2, en)` |
| I2C or other custom driver | `MotorLite()` plus `setWriter(fn)` |

| Method | Notes |
|---|---|
| `setSpeed(motor, pct)`, `setAll(pct)` | -100 to 100; motors are numbered from 0 |
| `driveTank(l, r)`, `forward`, `backward`, `left`, `right` | Even motors are left, odd are right; change with `setRightSide()` |
| `stop(brake)`, `stopMotor(motor, brake)` | Immediate |
| `setLimits(motor, min, max)`, `setAllLimits(min, max)` | 0-255 PWM, per motor |
| `setInverted(motor, true)` | Fixes a motor wired backwards |
| `setRamp(pctPerSec)`, `update()`, `isRamping()` | 0 turns ramping off |
| `speed(motor)`, `targetSpeed(motor)` | Current and requested speed |

A custom driver callback receives `(motor, duty from -255 to 255, brake)`.

**Smallest build on AVR:** Arduino compiles every file in a library, so installing the full
library can still link `Wire` buffers into a Lite sketch. To avoid that, copy `MotorDriveLite.h`
and `MotorDriveLite.cpp` into your sketch folder and use `#include "MotorDriveLite.h"`.

Lite uses 8-bit PWM and has no sensor, servo or navigation features. It does not check timer
clashes with other libraries. On UNO Q, avoid PWM on D12/D13 and D20/D21.

## Quick start

```cpp
#include <MotorDrive.h>

MotorDrive drive(3, 5, 6, 9, DRIVER_MX1508);

void setup() {
  drive.begin();
  drive.setMinDuty(70);
  drive.setRampRate(150);
}

void loop() {
  drive.update();
  drive.driveTank(60, 40);  // gentle right curve
}
```

## Calibration, diagnostics, I2C & multi-motor (v2.3.2)

```cpp
robot.begin();
MotorDrive::DeadzoneResult dz = robot.calibrateDeadzone(40, 160, 120);
robot.setMotorTrim(255, 255);
robot.setPositionPID(0.35f, 0.02f, 0.08f, 3);
robot.moveToTicks(400, 400, 70);

// Optional 1..N extra PWM or I2C channels (bounded by MOTORDRIVE_MAX_CHANNELS, default 8)
robot.addMotor(11, 12, 0);          // extra left-side channel
robot.addI2CMotor(2, 1, false);     // extra right-side I2C channel

// In loop():
robot.update();
robot.printDiagnostics(Serial, MotorDrive::DiagnosticsFormat::CSV);
```

## Servos and radar (v2.4.0)

```cpp
#include <MotorDriveServo.h>

MotorDriveServo servo;
MotorDriveRadar radar(robot, servo);

robot.begin();                              // before attach()
robot.beginEchoSensor(7, 2);
servo.attach(9, SERVO_SG90, &robot);        // checks for timer clashes
radar.startScan();                          // then call radar.update() in loop()
```

| Model | Use for |
|---|---|
| `SERVO_SG90`, `SERVO_MG90` | SG90, MG90, MG90S |
| `SERVO_MG995`, `SERVO_MG996R` | MG995, MG996, MG996R |
| `SERVO_CONTINUOUS` | 360 degree versions (`spin()`, `setStopPulse()`) |
| `SERVO_GENERIC` | Anything else; then `setPulseRange()` and `setRange()` |

**Power:** MG995 / MG996R can draw over an amp. Use a separate 5-6 V supply with a common ground.

| Class | Methods |
|---|---|
| `MotorDriveServo` | `write`, `moveTo`, `startSweep`, `spin`, `writeMicroseconds`, `setPulseRange`, `setLimits`, `setTrim`, `setInverted`, `detach` |
| `MotorDriveTurret` | `faceBearing`, `faceHeading`, `faceNorth` ... `faceNorthWest`, `holdDirection`, `outOfRange` |
| `MotorDriveRadar` | `startScan`, `scanOnce`, `trackNearest`, `navigate`, `nearestDistance`, `clearestBearing`, `obstacleWithin`, `saveBaseline`, `changedPoints`, `motionBearing`, `pointXY`, `worldXY`, `headingAt`, `printSweep`, `streamTo` |

Bearings are relative to the robot: 0 is ahead, positive is right. Servo angle 90 faces front
(`setForwardAngle()`); if left and right are swapped, call `servo.setInverted(true)`.

### Timer clashes

| Board | What happens | What to do |
|---|---|---|
| Uno / Nano (ATmega328) | Servo library stops PWM on D9, D10 | Keep motor PWM off D9/D10 |
| Mega | Stops PWM on D44-D46 | Keep motor PWM off those pins |
| ESP32 | None expected: servos get a 50 Hz LEDC timer | Call `robot.begin()` first |
| STM32 | Servo uses TIM2 by default | Keep motor PWM off TIM2 pins |
| UNO R4, UNO Q, VENTUNO Q | Handled by the Servo library (1.3.0+ for the Q boards) | Call `robot.begin()` first |

`attach()` returns false with `SERVO_TIMER_CONFLICT` for the AVR and STM32 cases when given the robot.

On UNO Q, `analogWrite()` currently misroutes D12/D13 and D20/D21, so use D3, D5, D6, D9-D11.
The Q boards use 3.3 V logic; check your sonar echo voltage.

## Examples

| Sketch | What it shows |
|---|---|
| [01_BasicDrive](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/01_BasicDrive) | Check motor directions and set minimum duty |
| [02_TankAndCurves](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/02_TankAndCurves) | Tank drive, curves, raw PWM and acceleration ramping |
| [03_GyroTurn90](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/03_GyroTurn90) | Gyro straight-line driving and 90 degree turns |
| [04_ObstacleAvoidance](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/04_ObstacleAvoidance) | Ultrasonic obstacle avoidance |
| [05_DistanceMonitor](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/05_DistanceMonitor) | Non-blocking median distance readout |
| [06_CompassCalibration](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/06_CompassCalibration) | MPU9250 magnetometer calibration |
| [07_PointDirections](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/07_PointDirections) | Point the rover in 8 compass directions |
| [08_MoveDirections](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/08_MoveDirections) | Drive north, east, south and west |
| [09_RawDataAndTemperature](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/09_RawDataAndTemperature) | Raw IMU data and chip temperature |
| [10_FifoAndSpeed](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/10_FifoAndSpeed) | IMU FIFO buffer and sample rate |
| [11_DataReadyInterrupt](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/11_DataReadyInterrupt) | IMU data-ready interrupt |
| [12_SleepAndWakeOnMotion](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/12_SleepAndWakeOnMotion) | Sleep and wake-on-motion |
| [13_SPI](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/13_SPI) | MPU6500 / MPU9250 over SPI |
| [14_EncoderOdometry](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/14_EncoderOdometry) | Wheel encoders, odometry and distance moves |
| [15_VelocityPID](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/15_VelocityPID) | Wheel RPM control with PID |
| [16_ArcadeJoystick](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/16_ArcadeJoystick) | Arcade drive with an analog joystick |
| [17_SerialCmdVel](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/17_SerialCmdVel) | Velocity commands for ROS and SLAM bridges |
| [18_ExternalYaw](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/18_ExternalYaw) | Use yaw from an external IMU or filter |
| [19_NonBlockingSonar](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/19_NonBlockingSonar) | Interrupt-timed HC-SR04 ultrasonic sensor |
| [20_DeadzoneCalibration](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/20_DeadzoneCalibration) | Motor deadzone calibration |
| [21_ServoBasics](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/21_ServoBasics) | SG90, MG90, MG995 and MG996R servo control |
| [22_ServoRadar](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/22_ServoRadar) | Ultrasonic servo radar |
| [23_RadarNavigate](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/23_RadarNavigate) | Radar-guided obstacle navigation |
| [24_CompassTurret](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/24_CompassTurret) | Servo turret that keeps facing north |
| [25_LiteOneMotor](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/25_LiteOneMotor) | MotorDriveLite with one motor |
| [26_LiteTwoMotors](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/26_LiteTwoMotors) | MotorDriveLite two-wheel robot |
| [27_LiteManyMotors](https://github.com/NimalarubanGokul/MotorDrive/tree/main/examples/27_LiteManyMotors) | MotorDriveLite with four or more motors |

## Source files

- [MotorDriveLite.cpp](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveLite.cpp)
- [MotorDriveLite.h](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveLite.h)
- [MotorDrive.cpp](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDrive.cpp)
- [MotorDrive.h](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDrive.h)
- [MotorDriveIMU.cpp](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveIMU.cpp)
- [MotorDriveIMU.h](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveIMU.h)
- [MotorDriveISR.cpp](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveISR.cpp)
- [MotorDriveISR.h](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveISR.h)
- [MotorDriveMotion.cpp](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveMotion.cpp)
- [MotorDriveServo.h](https://github.com/NimalarubanGokul/MotorDrive/blob/main/src/MotorDriveServo.h)

## Wokwi simulations

Ready-made Arduino Uno projects are in `extras/wokwi/`. LEDs stand in for the motor driver
inputs (green = forward, red = reverse).

| Folder | Shows | Interact with | Run in browser |
|---|---|---|---|
| `01_motors` | Tank drive and ramping | Watch the LEDs | [Open](https://wokwi.com/projects/484729017192721409) |
| `02_gyro` | `driveStraight()` and `turnAngle()` with an MPU6050 | MPU6050 rotation Z slider | [Open](https://wokwi.com/projects/484729415443046401) |
| `03_sonar` | Non-blocking ultrasonic stop | HC-SR04 distance slider | [Open](https://wokwi.com/projects/484729687084052481) |
| `04_encoders` | `moveDistance()` with fake encoder pulses | Serial Monitor | [Open](https://wokwi.com/projects/484729992140028929) |

To build one yourself:

1. Create a new Arduino Uno project on [wokwi.com](https://wokwi.com).
2. Replace `sketch.ino` and `diagram.json` with the two files from the folder.
3. Upload every file from the library's `src/` folder into the project.
4. Press the play button.

## Wiring

The pins below match the examples on an Uno. Always connect the driver ground to the board ground,
and power the motors from their own supply rather than the board's 5 V pin.

### MX1508 / TC1508A (4-pin)

| Driver | Arduino |
|---|---|
| IN1, IN2 (left motor) | D3, D5 |
| IN3, IN4 (right motor) | D6, D9 |

All four pins must support PWM. Use `DRIVER_MX1508`.

### L298N with enable pins (6-pin)

| Driver | Arduino |
|---|---|
| ENA, ENB (remove the jumpers) | D5, D6 (PWM) |
| IN1, IN2 | D7, D8 |
| IN3, IN4 | D4, D2 |

```cpp
MotorDrive drive(7, 8, 4, 2);

void setup() {
  drive.setEnablePins(5, 6);
  drive.begin();
}
```

With the jumpers left on, wire it as 4-pin (IN pins on PWM) and skip `setEnablePins()`.
**L293D** and **TB6612FNG** work the same way (TB6612: PWMA/PWMB are the enables; tie STBY to VCC).

### 4WD & 1-to-N multi-motor channels

Use the 8-pin constructor `MotorDrive(flIn1, flIn2, frIn1, frIn2, rlIn1, rlIn2, rrIn1, rrIn2, mode)` and optional `setRearEnablePins(enRL, enRR)` to mirror left/right outputs to rear motors. For additional channels, call `addMotor()` or `addI2CMotor()` (up to `MOTORDRIVE_MAX_CHANNELS`, default `8`).

### I2C motor driver callback

Pass a `TwoWire` bus, 7-bit address, and callback via `setI2CDriver(Wire, addr, writeFn, ctx)` and select `DRIVER_I2C` or `addI2CMotor()`.

### MPU-6050 / MPU-6500

| IMU | Uno |
|---|---|
| SDA | A4 |
| SCL | A5 |
| GND | GND |
| VCC | Check your breakout's rating |

Mount it flat, chip facing up (or call `setGyroInverted(true)`). Call `Wire.begin()` first.

## API

| Method | Notes |
|---|---|
| `forward / backward / left / right(pct)` | 0-100 % |
| `driveTank(l, r)` | -100 to 100 per side |
| `setPWM(l, r)` | Raw PWM; ignores trim and min duty, still ramped |
| `stop(brake)` | Immediate. Brakes on MX1508 and on ENA/ENB wiring |
| `setTrim(l, r)` / `setMotorTrim(l, r)` | Max PWM per side, 0-255 (default 255, 255) |
| `setMinDuty(pwm)` / `setMinPwm(pwm)` | Maps 1-100 % onto min..max |
| `calibrateDeadzone(start, max, stepMs)` | Finds breakout PWM using encoders or gyro yaw; values are 0-255 at any PWM range |
| `printDiagnostics(stream, fmt)` | Streams `CSV` or `DIAGRAM` telemetry |
| `setPositionPID(kp, ki, kd, tol)` | Configures closed-loop tick positioning |
| `moveToTicks(l, r, maxSpeed)` | Non-blocking tick-target PID move |
| `setI2CDriver(wire, addr, cb, ctx)` | Registers custom I2C driver writer |
| `addMotor(...)` / `addI2CMotor(...)` | Adds extra left/right motor channels |
| `setRampRate(pctPerSec)` | Needs `update()`. Gyro turns are not ramped |
| `setPwmRange(max)` | For 10/12-bit PWM; also call your core's `analogWriteResolution()` |
| `driveStraight(speed)` | Holds the heading at the first call; negative = backward |
| `setHeadingGain(gain, maxCorr)` | Default 2.0 % per degree, max 25 % |
| `turnAngle(deg, speed, timeoutMs)` | Positive = right. Does nothing without a gyro |
| `setTurnSlowdown(deg, speed)` | Default 20 degrees, 38 % |
| `setTurnTolerance(deg)` | Default 2 degrees |
| `setGyroDeadband(dps)` | Default 0.35 |
| `distance(n)` | Blocking median of up to 9 |
| `startDistance(n)`, `distanceReady()`, `lastDistance()` | Non-blocking; each ping still waits for its echo |

## Capability comparison (informational)

Notes below reflect repository inspection and local CI configuration rather than a live third-party benchmark.

| Capability | `MotorDrive` | `AlashMotorControlLite` | `PWMMotorControl` |
|---|---|---|---|
| Driver support | Classic PWM, MX1508, 4WD, I2C hook, 1..N | Multi-mode PWM control | PWM motor control |
| CI build matrix | AVR, ESP32, Renesas UNO R4, STM32, UNO Q | Workflow included | Varies by release |
| Calibration & diagnostics | Deadzone scan, CSV/diagram stream | Example-focused | Telemetry/IMU focus |
| Browser simulation | `extras/wokwi/` rigs | Not verified here | Not verified here |

## Compass (MPU-9250 / 9255)

```cpp
robot.beginGyro();
robot.beginCompass();                  // false if there is no magnetometer
robot.startCompassCalibration();       // spins for 15 s; keep calling update()

robot.pointNorth();                    // turn to face north
robot.moveSouthWest(55, 3000);         // face south-west, then drive for 3 s
robot.pointTo(137.0f);                 // any heading
```

All of these are non-blocking, so keep calling `update()`.

* Many boards sold as "MPU9250" are really MPU-6500 and have no magnetometer. `beginCompass()` returns false on them.
* Mount the sensor level, chip up, X axis forward (or use `setCompassOffset()`), raised well away from motors and battery wires.
* Calibrate on the finished robot. Calibration is lost at power-off unless you save the values.
* Headings are magnetic. Use `setDeclination()` for true north.
* A heading command stops the robot if compass data stops arriving for 0.5 s.

| Method | Notes |
|---|---|
| `pointNorth() ... pointNorthWest()` | 8 directions, optional speed |
| `moveNorth() ... moveNorthWest()` | speed, duration in ms (0 = until `stop()`) |
| `pointTo(deg)`, `moveTo(deg)` | Any heading |
| `setMoveSpeed(pct)` | Change speed while moving |
| `getHeading()` | 0-359.9 clockwise from north, -1 if unknown |
| `isPointing()`, `isMovingToHeading()`, `headingFailed()` | Status |
| `setHeadingTolerance(deg)` | Default 5 |
| `setCompassFilter(w)` | Default 0.05; lower resists motor noise, higher follows the magnetometer |

## Advanced IMU (`robot.imu`)

| Feature | Methods |
|---|---|
| Raw and scaled data | `readRaw()`, `read()`, `convert()`, `readMag()` |
| Temperature (chip, not room) | `temperatureC()` |
| Speed and range | `setSampleRate()`, `setBusClock()`, `setGyroRange()`, `setAccelRange()` |
| FIFO | `enableFifo()`, `readFifo()`, `fifoCount()`, `resetFifo()`, `fifoOverflows()` |
| Interrupts | `enableDataReadyInterrupt()`, `enableFifoOverflowInterrupt()`, `interruptStatus()` |
| Power | `sleep()`, `wake()`, `enableWakeOnMotion()` |
| SPI (6500 / 9250) | `robot.beginGyroSPI(csPin)` |
| Registers | `readRegisters()`, `writeRegister()` |

For driving, use `robot.sleep()` / `robot.wake()` so the motors stop too. Wake-on-motion threshold
steps are approximate and vary by chip. `beginGyro()` resets the IMU, so set ranges and rates
with the `set...` methods rather than raw register writes before it.

On an Uno, SPI uses D10-D13, which clashes with the sonar pins in examples 04 and 05 (D11, D12).
Move the sonar if you need both. SPI needs 3.3 V logic levels.

## Encoders, distance and speed

```cpp
robot.attachEncoders(2, 3);            // or (2, 3, leftB, rightB) for quadrature
robot.setOdometry(6.5f, 20, 13.0f);    // wheel cm, pulses per turn, track cm
robot.moveDistance(100);               // non-blocking
robot.setWheelRPM(80, 80);             // PID speed hold
Pose p = robot.getPose();              // x forward, y left, theta CCW
```

* Keep calling `update()`. One encoder pair per sketch.
* The A pins need external interrupts (Uno: D2 and D3 only), so move motor pins off them.
* Single-channel encoders take direction from the last command; pushing the robot by hand
  is not measured correctly. With quadrature, roll forward and check both counts rise,
  otherwise use `setEncoderInverted()`.
* Measure `setMaxWheelSpeed()` on your robot; it sets the feed-forward.
* Missing ticks stop the motors: see `moveFailed()` and `speedFault()`.
* Odometry takes rotation from the gyro or external yaw when available, else from the wheels.

## Arcade and velocity commands

| Method | Units |
|---|---|
| `driveArcade(throttle, turn)` | -100 to 100; positive turn = right |
| `setWheelVelocity(linear, angular)` | m/s, rad/s; positive angular = left (ROS convention) |
| `setWheelSpeed(left, right)` | cm/s |
| `setCommandTimeout(ms)` | Stops if velocity commands stop arriving |

Without encoders these run open loop from `setMaxWheelSpeed()`. Angular velocity needs
`setTrackWidth()` or `setOdometry()`.

## External yaw

Call `setExternalYaw(deg)` with each new reading (counter-clockwise positive, any wrap range).
`driveStraight()`, `turnAngle()`, `moveDistance()` and odometry then use it. Steering stops if
readings are older than 250 ms. `useInternalYaw()` switches back.

## Non-blocking sonar

```cpp
robot.beginEchoSensor(11, 2);   // trig, echo (interrupt pin)
```

`startDistance()` then never waits for the echo (only the 10 us trigger pulse). On AVR pins
without an external interrupt, `#define MOTORDRIVE_USE_PCINT` before the include, in one file.
This conflicts with SoftwareSerial. An HC-SR04 echo is 5 V: divide it down for 3.3 V boards.

## NewPing on non-AVR boards

Sonar is on by default for AVR. Elsewhere, opt in before the include:

```cpp
#define MOTORDRIVE_USE_NEWPING
#include <MotorDrive.h>
```

Use `MOTORDRIVE_NO_NEWPING` the same way to turn it off.

## License

[MIT](https://github.com/NimalarubanGokul/MotorDrive/blob/main/LICENSE)
