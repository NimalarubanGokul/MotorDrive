#ifndef MOTORDRIVE_IMU_H
#define MOTORDRIVE_IMU_H

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>

enum ImuModel {
  IMU_NONE = 0,
  IMU_MPU6050,
  IMU_MPU6500,
  IMU_MPU9250
};

struct ImuRaw  { int16_t ax, ay, az, temp, gx, gy, gz; };  // sensor counts
struct ImuData { float ax, ay, az, tempC, gx, gy, gz; };   // g, deg C, deg/s

class MotorDriveIMU {
  public:
    bool begin(uint8_t addr = 0x68, TwoWire &wirePort = Wire);
    bool beginSPI(int csPin, SPIClass &spiPort = SPI, uint32_t dataHz = 8000000UL);  // not MPU-6050
    bool connected() const { return _model != IMU_NONE; }
    ImuModel model() const { return _model; }

    // Speed and range
    void setGyroRange(uint16_t dps);      // 250, 500, 1000, 2000
    void setAccelRange(uint8_t g);        // 2, 4, 8, 16
    void setSampleRate(uint16_t hz);      // 4-1000
    void setBusClock(uint32_t hz);        // I2C clock, or SPI data-read clock
    float gyroLsbPerDps() const;
    float accelLsbPerG() const;

    // Data
    bool readRaw(ImuRaw &out);
    bool read(ImuData &out);              // no gyro offset removed
    void convert(const ImuRaw &in, ImuData &out) const;
    bool readGyroZRaw(int16_t &raw);
    float temperatureC();                 // chip temperature; NAN on failure

    // FIFO
    void enableFifo(bool accel = true, bool gyro = true, bool temp = false);
    void disableFifo();
    void resetFifo();
    uint16_t fifoCount();                 // bytes
    uint8_t fifoFrameSize() const;
    bool readFifo(ImuRaw &out);           // one frame; unselected fields are 0
    uint16_t fifoOverflows() const { return _overflows; }

    // Interrupts (INT pin). Attach your own handler with attachInterrupt().
    void enableDataReadyInterrupt();
    void enableFifoOverflowInterrupt();
    // Low-power accelerometer-only mode. Call wake() before using the IMU again.
    // activeLow: INT is held LOW until interruptStatus() is read (AVR power-down wake).
    void enableWakeOnMotion(uint16_t thresholdMg = 100, bool activeLow = false);
    void disableInterrupts();
    uint8_t interruptStatus();            // reading clears the flags

    // Power
    void sleep();
    void wake();
    bool isSleeping() const { return _sleeping; }

    // Magnetometer (MPU-9250 / 9255 only). Values in uT, same axes as accel/gyro.
    bool beginMag();
    bool hasMag() const { return _hasMag; }
    bool readMag(float &x, float &y, float &z);  // false if no new or valid sample

    bool writeRegister(uint8_t reg, uint8_t val);
    bool readRegisters(uint8_t reg, uint8_t count, uint8_t* dest);

  private:
    TwoWire* _wire = nullptr;
    SPIClass* _spi = nullptr;
    int _cs = -1;
    uint8_t _addr = 0x68;
    uint32_t _spiDataHz = 8000000UL;

    ImuModel _model = IMU_NONE;
    uint8_t _gyroSel = 0, _accelSel = 0, _rateDiv = 4;
    uint8_t _userCtrl = 0, _intPinCfg = 0, _intEnable = 0, _fifoMask = 0;
    uint16_t _overflows = 0;
    bool _sleeping = false;
    bool _hasMag = false;
    float _magAdj[3] = {1.0f, 1.0f, 1.0f};

    bool start();
    void applyConfig();
    bool magWrite(uint8_t reg, uint8_t val);
    bool magRead(uint8_t reg, uint8_t count, uint8_t* dest);
    void magStartContinuous();
};

#endif
