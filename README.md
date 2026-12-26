# MotorDrive

Arduino library for dual DC motor drivers (**L298N**, **L293D**, **TB6612FNG**, **MX1508 / TC1508A**)
with optional **NewPing** ultrasonic sensing and **MPU-6050 / 6500 / 9250** gyro control.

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
| `setTrim(l, r)` | Max PWM per side, 0-255 (default 200, 175) |
| `setMinDuty(pwm)` | Maps 1-100 % onto min..max |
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

## NewPing on non-AVR boards

Sonar is on by default for AVR. Elsewhere, opt in before the include:

```cpp
#define MOTORDRIVE_USE_NEWPING
#include <MotorDrive.h>
```

Use `MOTORDRIVE_NO_NEWPING` the same way to turn it off.

## License

[MIT](LICENSE)
