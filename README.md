**MotorDrive** is an efficient Arduino library for controlling 4-pin dual DC motor drivers (such as L298N, L293D, or TB6612FNG) with optional HC-SR04 ultrasonic sensor integration for autonomous obstacle avoidance.
---
## Key Features
* **PWM Speed Control:** Direct directional motor control with percentage-based speed mapping ($0–100\%$).
* **Median Distance Filtering:** Multi-sample distance measurement using bubble-sort filtering to eliminate ultrasonic noise spikes.
* **Smart Navigation Routine:** Built-in autonomous obstacle-avoidance logic for mobile rovers.
* **Flexible Initialization:** Modular constructors allowing operation with or without sonar hardware attached.
---
## Library Examples

Included sketches accessible under **File > Examples > MotorDrive**:
1. **`MotorCalibration`:** Directional verification and motor speed mapping.
2. **`DistanceMonitor`:** Real-time median distance filtering readout.
3. **`UltrasonicPatrol`:** Autonomous navigation and obstacle handling.
---
## Dependencies & Licensing

* **Dependencies:** [NewPing Library](https://github.com/teckel12/arduino-new-ping) (required for sonar functionality).
* **License:** Released under the [MIT License](LICENSE).