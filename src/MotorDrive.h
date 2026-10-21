#ifndef MOTORDRIVE_H
#define MOTORDRIVE_H

#include <Arduino.h>
#include <NewPing.h>

enum NavState {
  NAV_FORWARD,
  NAV_BACKING_UP,
  NAV_TURNING_LEFT
};

class MotorDrive {
  public:
    MotorDrive(int in1, int in2, int in3, int in4);
    MotorDrive(int in1, int in2, int in3, int in4, int trig, int echo, int maxDist = 200);
    ~MotorDrive();

    void begin();
    void forward(int p);
    void backward(int p);
    void left(int p);
    void right(int p);
    void stop();
    
    int distance(int samples = 1);
    void smartNavigate(int speed, int minDistance);

  private:
    int _in1, _in2, _in3, _in4;
    NewPing* _sonar; 
    bool _hasSensor = false;
    const int _leftMax = 200;
    const int _rightMax = 175;

    // Non-blocking timer and state variables
    NavState _navState = NAV_FORWARD;
    unsigned long _movenetTimer = 0;
};
#endif