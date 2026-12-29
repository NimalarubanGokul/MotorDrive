#include "MotorDriveISR.h"

#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266)
  #define MD_ISR_ATTR IRAM_ATTR
#else
  #define MD_ISR_ATTR
#endif

namespace MotorDriveISR {
  volatile long ticks[2] = {0, 0};
  volatile unsigned long tickUs[2] = {0, 0};
  volatile int8_t direction[2] = {1, 1};
  int pinB[2] = {-1, -1};
  bool inverted[2] = {false, false};
  unsigned long debounceUs = 500;

  int echoPin = -1;
  volatile uint8_t echoState = 0;
  volatile unsigned long echoRiseUs = 0, echoWidthUs = 0;

  static void MD_ISR_ATTR tick(uint8_t i) {
    unsigned long now = micros();
    if (now - tickUs[i] < debounceUs) return;
    int8_t step;
    if (pinB[i] >= 0) {
      step = digitalRead(pinB[i]) ? -1 : 1;
      if (inverted[i]) step = -step;
    } else {
      step = direction[i];
    }
    ticks[i] += step;
    tickUs[i] = now;
  }

  void MD_ISR_ATTR leftTick()  { tick(0); }
  void MD_ISR_ATTR rightTick() { tick(1); }

  void MD_ISR_ATTR echoChange() {
    bool high = digitalRead(echoPin);
    if (echoState == 1 && high) {
      echoRiseUs = micros();
      echoState = 2;
    } else if (echoState == 2 && !high) {
      echoWidthUs = micros() - echoRiseUs;
      echoState = 3;
    }
  }
}
