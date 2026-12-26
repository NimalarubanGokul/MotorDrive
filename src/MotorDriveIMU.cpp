#include "MotorDriveIMU.h"

namespace {
  constexpr uint8_t SMPLRT_DIV = 0x19, CONFIG = 0x1A, GYRO_CONFIG = 0x1B, ACCEL_CONFIG = 0x1C,
    ACCEL_CONFIG2 = 0x1D, LP_ACCEL_ODR = 0x1E, WOM_THR = 0x1F, MOT_DUR = 0x20, FIFO_EN = 0x23,
    I2C_MST_CTRL = 0x24, SLV0_ADDR = 0x25, SLV0_REG = 0x26, SLV0_CTRL = 0x27,
    INT_PIN_CFG = 0x37, INT_ENABLE = 0x38, INT_STATUS = 0x3A, ACCEL_XOUT_H = 0x3B,
    TEMP_OUT_H = 0x41, GYRO_ZOUT_H = 0x47, EXT_SENS_00 = 0x49, SLV0_DO = 0x63,
    SIGNAL_PATH_RESET = 0x68, MOT_DETECT_CTRL = 0x69, USER_CTRL = 0x6A,
    PWR_MGMT_1 = 0x6B, PWR_MGMT_2 = 0x6C, FIFO_COUNT_H = 0x72, FIFO_R_W = 0x74, WHO_AM_I = 0x75;

  constexpr uint8_t AK_ADDR = 0x0C, AK_WIA = 0x00, AK_ST1 = 0x02, AK_HXL = 0x03,
    AK_CNTL1 = 0x0A, AK_ASAX = 0x10;

  constexpr uint32_t SPI_CONFIG_HZ = 1000000UL;

  int16_t be16(const uint8_t* p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }
  int16_t le16(const uint8_t* p) { return (int16_t)(((uint16_t)p[1] << 8) | p[0]); }
}

// ---------------- Bus ----------------

bool MotorDriveIMU::writeRegister(uint8_t reg, uint8_t val) {
  if (_spi) {
    _spi->beginTransaction(SPISettings(SPI_CONFIG_HZ, MSBFIRST, SPI_MODE3));
    digitalWrite(_cs, LOW);
    _spi->transfer(reg & 0x7F);
    _spi->transfer(val);
    digitalWrite(_cs, HIGH);
    _spi->endTransaction();
    return true;
  }
  if (!_wire) return false;
  _wire->beginTransmission(_addr);
  _wire->write(reg);
  _wire->write(val);
  return _wire->endTransmission(true) == 0;
}

bool MotorDriveIMU::readRegisters(uint8_t reg, uint8_t count, uint8_t* dest) {
  if (_spi) {
    // Only the sensor data registers are rated for fast SPI
    uint32_t hz = (reg >= INT_STATUS && reg <= 0x60) ? _spiDataHz : SPI_CONFIG_HZ;
    _spi->beginTransaction(SPISettings(hz, MSBFIRST, SPI_MODE3));
    digitalWrite(_cs, LOW);
    _spi->transfer(reg | 0x80);
    for (uint8_t i = 0; i < count; i++) dest[i] = _spi->transfer(0);
    digitalWrite(_cs, HIGH);
    _spi->endTransaction();
    return true;
  }
  if (!_wire) return false;
  _wire->beginTransmission(_addr);
  _wire->write(reg);
  if (_wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(_addr, count, (uint8_t)true) < count) return false;
  for (uint8_t i = 0; i < count; i++) dest[i] = _wire->read();
  return true;
}

// ---------------- Setup ----------------

bool MotorDriveIMU::begin(uint8_t addr, TwoWire &wirePort) {
  _addr = addr;
  _wire = &wirePort;
  _spi = nullptr;
  return start();
}

bool MotorDriveIMU::beginSPI(int csPin, SPIClass &spiPort, uint32_t dataHz) {
  _cs = csPin;
  _spi = &spiPort;
  _wire = nullptr;
  _spiDataHz = dataHz;
  pinMode(_cs, OUTPUT);
  digitalWrite(_cs, HIGH);
  _spi->begin();
  return start();
}

bool MotorDriveIMU::start() {
  _model = IMU_NONE;
  _hasMag = false;
  _sleeping = false;
  _intPinCfg = _intEnable = _fifoMask = 0;
  _userCtrl = _spi ? 0x10 : 0x00;  // I2C_IF_DIS when on SPI

  uint8_t who = 0;
  if (!readRegisters(WHO_AM_I, 1, &who) || who == 0x00 || who == 0xFF) return false;

  // Reset, so settings left by an earlier sketch (e.g. wake-on-motion) are cleared
  if (!writeRegister(PWR_MGMT_1, 0x80)) return false;
  delay(100);
  if (_spi) {
    writeRegister(USER_CTRL, _userCtrl);
    writeRegister(SIGNAL_PATH_RESET, 0x07);
    delay(100);
  }
  if (!writeRegister(PWR_MGMT_1, 0x01)) return false;
  delay(10);

  switch (who) {
    case 0x70: _model = IMU_MPU6500; break;
    case 0x71:
    case 0x73: _model = IMU_MPU9250; break;
    default:   _model = IMU_MPU6050; break;  // 0x68 and clones
  }
  applyConfig();
  return true;
}

void MotorDriveIMU::applyConfig() {
  writeRegister(SMPLRT_DIV, _rateDiv);
  writeRegister(CONFIG, 0x03);             // ~42 Hz low-pass
  writeRegister(GYRO_CONFIG, _gyroSel << 3);
  writeRegister(ACCEL_CONFIG, _accelSel << 3);
  if (_model != IMU_MPU6050) writeRegister(ACCEL_CONFIG2, 0x03);
  writeRegister(USER_CTRL, _userCtrl);
}

// ---------------- Speed and range ----------------

void MotorDriveIMU::setGyroRange(uint16_t dps) {
  _gyroSel = (dps <= 250) ? 0 : (dps <= 500) ? 1 : (dps <= 1000) ? 2 : 3;
  if (connected()) writeRegister(GYRO_CONFIG, _gyroSel << 3);
}

void MotorDriveIMU::setAccelRange(uint8_t g) {
  _accelSel = (g <= 2) ? 0 : (g <= 4) ? 1 : (g <= 8) ? 2 : 3;
  if (connected()) writeRegister(ACCEL_CONFIG, _accelSel << 3);
}

void MotorDriveIMU::setSampleRate(uint16_t hz) {
  hz = constrain(hz, 4, 1000);
  _rateDiv = (uint8_t)(1000 / hz - 1);
  if (connected()) writeRegister(SMPLRT_DIV, _rateDiv);
}

void MotorDriveIMU::setBusClock(uint32_t hz) {
  if (_spi) _spiDataHz = hz;
  else if (_wire) _wire->setClock(hz);
}

float MotorDriveIMU::gyroLsbPerDps() const { return 131.0f / (float)(1 << _gyroSel); }
float MotorDriveIMU::accelLsbPerG() const  { return (float)(16384 >> _accelSel); }

// ---------------- Data ----------------

bool MotorDriveIMU::readRaw(ImuRaw &out) {
  uint8_t b[14];
  if (!readRegisters(ACCEL_XOUT_H, 14, b)) return false;
  out.ax = be16(b);     out.ay = be16(b + 2);  out.az = be16(b + 4);
  out.temp = be16(b + 6);
  out.gx = be16(b + 8); out.gy = be16(b + 10); out.gz = be16(b + 12);
  return true;
}

void MotorDriveIMU::convert(const ImuRaw &in, ImuData &out) const {
  float a = accelLsbPerG(), g = gyroLsbPerDps();
  out.ax = in.ax / a; out.ay = in.ay / a; out.az = in.az / a;
  out.tempC = (_model == IMU_MPU6050) ? in.temp / 340.0f + 36.53f
                                      : in.temp / 333.87f + 21.0f;
  out.gx = in.gx / g; out.gy = in.gy / g; out.gz = in.gz / g;
}

bool MotorDriveIMU::read(ImuData &out) {
  ImuRaw raw;
  if (!readRaw(raw)) return false;
  convert(raw, out);
  return true;
}

bool MotorDriveIMU::readGyroZRaw(int16_t &raw) {
  uint8_t b[2];
  if (!readRegisters(GYRO_ZOUT_H, 2, b)) return false;
  raw = be16(b);
  return true;
}

float MotorDriveIMU::temperatureC() {
  uint8_t b[2];
  if (!connected() || !readRegisters(TEMP_OUT_H, 2, b)) return NAN;
  ImuRaw raw = {0, 0, 0, be16(b), 0, 0, 0};
  ImuData d;
  convert(raw, d);
  return d.tempC;
}

// ---------------- FIFO ----------------

void MotorDriveIMU::enableFifo(bool accel, bool gyro, bool temp) {
  _fifoMask = (temp ? 0x80 : 0) | (gyro ? 0x70 : 0) | (accel ? 0x08 : 0);
  writeRegister(FIFO_EN, 0);
  _userCtrl |= 0x40;
  resetFifo();
  writeRegister(FIFO_EN, _fifoMask);
}

void MotorDriveIMU::disableFifo() {
  _fifoMask = 0;
  writeRegister(FIFO_EN, 0);
  _userCtrl &= ~0x40;
  writeRegister(USER_CTRL, _userCtrl);
}

void MotorDriveIMU::resetFifo() {
  writeRegister(USER_CTRL, _userCtrl | 0x04);
  writeRegister(USER_CTRL, _userCtrl);
}

uint16_t MotorDriveIMU::fifoCount() {
  uint8_t b[2];
  if (!readRegisters(FIFO_COUNT_H, 2, b)) return 0;
  return (uint16_t)be16(b) & 0x1FFF;
}

uint8_t MotorDriveIMU::fifoFrameSize() const {
  return ((_fifoMask & 0x08) ? 6 : 0) + ((_fifoMask & 0x80) ? 2 : 0) + ((_fifoMask & 0x70) ? 6 : 0);
}

bool MotorDriveIMU::readFifo(ImuRaw &out) {
  uint8_t size = fifoFrameSize();
  if (size == 0) return false;

  uint16_t count = fifoCount();
  uint16_t capacity = (_model == IMU_MPU6050) ? 1024 : 512;
  if (count >= capacity) {  // overflowed: frames are no longer aligned
    _overflows++;
    resetFifo();
    return false;
  }
  if (count < size) return false;

  uint8_t b[14];
  if (!readRegisters(FIFO_R_W, size, b)) return false;

  out = ImuRaw{0, 0, 0, 0, 0, 0, 0};
  uint8_t i = 0;
  if (_fifoMask & 0x08) { out.ax = be16(b); out.ay = be16(b + 2); out.az = be16(b + 4); i = 6; }
  if (_fifoMask & 0x80) { out.temp = be16(b + i); i += 2; }
  if (_fifoMask & 0x70) { out.gx = be16(b + i); out.gy = be16(b + i + 2); out.gz = be16(b + i + 4); }
  return true;
}

// ---------------- Interrupts and power ----------------

void MotorDriveIMU::enableDataReadyInterrupt() {
  _intEnable |= 0x01;
  writeRegister(INT_PIN_CFG, _intPinCfg);
  writeRegister(INT_ENABLE, _intEnable);
}

void MotorDriveIMU::enableFifoOverflowInterrupt() {
  _intEnable |= 0x10;
  writeRegister(INT_PIN_CFG, _intPinCfg);
  writeRegister(INT_ENABLE, _intEnable);
}

void MotorDriveIMU::disableInterrupts() {
  _intEnable = 0;
  writeRegister(INT_ENABLE, 0);
}

uint8_t MotorDriveIMU::interruptStatus() {
  uint8_t s = 0;
  readRegisters(INT_STATUS, 1, &s);
  return s;
}

void MotorDriveIMU::enableWakeOnMotion(uint16_t thresholdMg, bool activeLow) {
  if (!connected()) return;
  if (_hasMag) magWrite(AK_CNTL1, 0x00);

  uint8_t pinCfg = _intPinCfg | (activeLow ? 0xA0 : 0x00);  // active low + latched
  writeRegister(INT_ENABLE, 0);
  writeRegister(PWR_MGMT_1, 0x01);
  writeRegister(PWR_MGMT_2, 0x00);
  delay(10);

  if (_model == IMU_MPU6050) {
    uint16_t thr = thresholdMg / 2;
    writeRegister(ACCEL_CONFIG, 0x01);                    // high-pass on
    writeRegister(WOM_THR, (uint8_t)constrain(thr, 1, 255));
    writeRegister(MOT_DUR, 1);
    writeRegister(MOT_DETECT_CTRL, 0x15);
    writeRegister(INT_PIN_CFG, pinCfg);
    writeRegister(INT_ENABLE, 0x40);
    delay(5);
    writeRegister(ACCEL_CONFIG, 0x07);                    // hold the reference
    writeRegister(PWR_MGMT_2, 0x47);                      // 5 Hz wake, gyro off
  } else {
    uint16_t thr = thresholdMg / 4;
    writeRegister(PWR_MGMT_2, 0x07);                      // gyro off
    writeRegister(ACCEL_CONFIG2, 0x01);
    writeRegister(INT_PIN_CFG, pinCfg);
    writeRegister(INT_ENABLE, 0x40);
    writeRegister(MOT_DETECT_CTRL, 0xC0);
    writeRegister(WOM_THR, (uint8_t)constrain(thr, 1, 255));
    writeRegister(LP_ACCEL_ODR, 0x06);                    // ~16 Hz
  }
  writeRegister(PWR_MGMT_1, 0x20);                        // cycle mode
  _sleeping = true;
  uint8_t ignored;
  readRegisters(INT_STATUS, 1, &ignored);
}

void MotorDriveIMU::sleep() {
  if (!connected()) return;
  if (_hasMag) magWrite(AK_CNTL1, 0x00);
  writeRegister(PWR_MGMT_1, 0x40);
  _sleeping = true;
}

void MotorDriveIMU::wake() {
  if (!connected()) return;
  writeRegister(PWR_MGMT_1, 0x01);
  delay(10);
  writeRegister(PWR_MGMT_2, 0x00);
  writeRegister(MOT_DETECT_CTRL, 0x00);
  writeRegister(INT_ENABLE, 0x00);
  uint8_t ignored;
  readRegisters(INT_STATUS, 1, &ignored);
  applyConfig();
  writeRegister(INT_PIN_CFG, _intPinCfg);
  writeRegister(INT_ENABLE, _intEnable);
  delay(50);  // gyro start-up
  _sleeping = false;
  if (_hasMag) magStartContinuous();
  if (_fifoMask) resetFifo();
}

// ---------------- Magnetometer ----------------

bool MotorDriveIMU::magWrite(uint8_t reg, uint8_t val) {
  if (_spi) {  // through the MPU's own I2C master
    writeRegister(SLV0_CTRL, 0);
    writeRegister(SLV0_ADDR, AK_ADDR);
    writeRegister(SLV0_REG, reg);
    writeRegister(SLV0_DO, val);
    writeRegister(SLV0_CTRL, 0x81);
    delay(_rateDiv + 6);
    writeRegister(SLV0_CTRL, 0);
    return true;
  }
  if (!_wire) return false;
  _wire->beginTransmission(AK_ADDR);
  _wire->write(reg);
  _wire->write(val);
  bool ok = _wire->endTransmission(true) == 0;
  delay(1);
  return ok;
}

bool MotorDriveIMU::magRead(uint8_t reg, uint8_t count, uint8_t* dest) {
  if (_spi) {
    writeRegister(SLV0_CTRL, 0);
    writeRegister(SLV0_ADDR, AK_ADDR | 0x80);
    writeRegister(SLV0_REG, reg);
    writeRegister(SLV0_CTRL, 0x80 | count);
    delay(_rateDiv + 6);
    bool ok = readRegisters(EXT_SENS_00, count, dest);
    writeRegister(SLV0_CTRL, 0);
    return ok;
  }
  if (!_wire) return false;
  _wire->beginTransmission(AK_ADDR);
  _wire->write(reg);
  if (_wire->endTransmission(false) != 0) return false;
  if (_wire->requestFrom(AK_ADDR, count, (uint8_t)true) < count) return false;
  for (uint8_t i = 0; i < count; i++) dest[i] = _wire->read();
  return true;
}

void MotorDriveIMU::magStartContinuous() {
  magWrite(AK_CNTL1, 0x16);  // 16-bit, 100 Hz
  if (_spi) {                // keep ST1..ST2 mirrored into EXT_SENS_DATA
    writeRegister(SLV0_ADDR, AK_ADDR | 0x80);
    writeRegister(SLV0_REG, AK_ST1);
    writeRegister(SLV0_CTRL, 0x88);
  }
}

bool MotorDriveIMU::beginMag() {
  _hasMag = false;
  if (_model != IMU_MPU9250 || _sleeping) return false;

  if (_spi) {
    _userCtrl |= 0x20;                    // I2C master on
    writeRegister(USER_CTRL, _userCtrl);
    writeRegister(I2C_MST_CTRL, 0x0D);    // 400 kHz
  } else {
    _intPinCfg |= 0x02;                   // bypass: magnetometer joins the main bus
    writeRegister(USER_CTRL, _userCtrl);
    writeRegister(INT_PIN_CFG, _intPinCfg);
  }
  delay(10);

  uint8_t id = 0;
  if (!magRead(AK_WIA, 1, &id) || id != 0x48) return false;

  uint8_t asa[3];
  magWrite(AK_CNTL1, 0x00);
  magWrite(AK_CNTL1, 0x0F);               // fuse ROM
  if (!magRead(AK_ASAX, 3, asa)) return false;
  for (uint8_t i = 0; i < 3; i++) _magAdj[i] = (asa[i] - 128) / 256.0f + 1.0f;
  magWrite(AK_CNTL1, 0x00);
  magStartContinuous();
  _hasMag = true;
  return true;
}

bool MotorDriveIMU::readMag(float &x, float &y, float &z) {
  if (!_hasMag || _sleeping) return false;
  uint8_t b[8];  // ST1, X, Y, Z (little endian), ST2
  if (_spi) {
    if (!readRegisters(EXT_SENS_00, 8, b)) return false;
  } else {
    if (!magRead(AK_ST1, 1, b) || !(b[0] & 0x01)) return false;
    if (!magRead(AK_HXL, 7, b + 1)) return false;
  }
  if (b[7] & 0x08) return false;          // magnetic overflow

  float mx = le16(b + 1) * _magAdj[0] * 0.15f;
  float my = le16(b + 3) * _magAdj[1] * 0.15f;
  float mz = le16(b + 5) * _magAdj[2] * 0.15f;
  if (mx == 0.0f && my == 0.0f && mz == 0.0f) return false;

  // AK8963 axes are swapped relative to the accel/gyro
  x = my;
  y = mx;
  z = -mz;
  return true;
}
