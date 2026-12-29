#ifndef MOTORDRIVE_ISR_H
#define MOTORDRIVE_ISR_H

#include <Arduino.h>

// Interrupt state for encoders and the echo sensor (one robot per sketch).
namespace MotorDriveISR {
  extern volatile long ticks[2];
  extern volatile unsigned long tickUs[2];
  extern volatile int8_t direction[2];   // used by single-channel encoders
  extern int pinB[2];
  extern bool inverted[2];
  extern unsigned long debounceUs;

  extern int echoPin;
  extern volatile uint8_t echoState;     // 0 idle, 1 wait rise, 2 wait fall, 3 done
  extern volatile unsigned long echoRiseUs, echoWidthUs;

  void leftTick();
  void rightTick();
  void echoChange();
}

#endif
