/*
 * STC42A.cpp - implementation of the Arduino library for the Sensirion STC42A
 * hydrogen sensor. See STC42A.h for the public API and datasheet references.
 *
 * Licensed under the MIT License.
 */

#include "STC42A.h"

// ---------------------------------------------------------------------------
// Command codes (datasheet Table 12).
// ---------------------------------------------------------------------------
static const uint16_t CMD_START_MEASUREMENT      = 0x2152;
static const uint16_t CMD_READ_MEASUREMENT       = 0xEC05;
static const uint16_t CMD_STOP_MEASUREMENT       = 0x3FF9;
static const uint16_t CMD_ENABLE_LOW_POWER       = 0x3F90;
static const uint16_t CMD_SET_ALERT_UPPER        = 0x2787;
static const uint16_t CMD_SET_ALERT_LOWER        = 0x278C;
static const uint16_t CMD_EXIT_LOW_POWER         = 0x3F11;
static const uint16_t CMD_COMPENSATE_RH_WITH_SHT = 0x2657;
static const uint16_t CMD_COMPENSATE_T_WITH_SHT  = 0x2628;
static const uint16_t CMD_ENABLE_MANUAL_RH       = 0x264A;
static const uint16_t CMD_SET_HUMIDITY           = 0xE00B;
static const uint16_t CMD_ENABLE_MANUAL_T        = 0x2623;
static const uint16_t CMD_SET_TEMPERATURE        = 0xE000;
static const uint16_t CMD_ENABLE_PRESSURE        = 0x2698;
static const uint16_t CMD_SET_PRESSURE           = 0xE016;
static const uint16_t CMD_FORCED_RECALIBRATION   = 0xE01D;
static const uint16_t CMD_ENABLE_ASC             = 0x3F86;
static const uint16_t CMD_DISABLE_ASC            = 0x3F07;
static const uint16_t CMD_ENTER_SLEEP            = 0x36E0;
static const uint16_t CMD_EXIT_SLEEP             = 0x36F6;
static const uint16_t CMD_READ_PRODUCT_INFO      = 0x365B;
static const uint16_t CMD_GET_SHT_SERIAL         = 0x2A01;

// I2C general-call address and soft-reset command (Section 3.4.10).
static const uint8_t GENERAL_CALL_ADDRESS = 0x00;
static const uint8_t SOFT_RESET_COMMAND   = 0x06;

// The sensor only ACKs again once the previous command has finished (Section
// 3.2). Most commands take < 1 ms (Table 12); starting a measurement ~78 ms.
static const unsigned int COMMAND_TIME_US = 1000;
static const uint16_t MEASUREMENT_TIME_MS = 80;

// True if value lies within [low, high]. NaN and infinities return false.
static bool inRange(float value, float low, float high) {
  return value >= low && value <= high;
}

// ---------------------------------------------------------------------------
// Construction / lifecycle
// ---------------------------------------------------------------------------
STC42A::STC42A(uint8_t address)
    : _address(address), _wire(&Wire), _scaleFactor(STC42A_DEFAULT_SCALE_FACTOR) {}

bool STC42A::begin(TwoWire &wire) {
  _wire = &wire;

  // After an MCU-only reset the sensor may still be asleep, in low-power mode or
  // measuring, and Read Product Info is not executed while measuring (Table 12).
  // Bring it back to idle first. Failures are ignored: the read below decides.
  exitSleepMode();
  exitLowPowerMode();
  stopMeasurement();

  uint32_t productNumber = 0;
  if (readProductNumber(productNumber) != STC42A_OK) {
    return false;
  }
  // The low byte is a revision number that may change; compare the top 24 bits.
  return (productNumber >> 8) == STC42A_PRODUCT_ID;
}

// ---------------------------------------------------------------------------
// Measurement control
// ---------------------------------------------------------------------------
STC42A_Status STC42A::startContinuousMeasurement(uint32_t intervalMs) {
  if (intervalMs < 1000) intervalMs = 1000;    // datasheet lower limit
  if (intervalMs > 65535) intervalMs = 65535;  // datasheet upper limit
  STC42A_Status status =
      _sendCommandWithArg(CMD_START_MEASUREMENT, (uint16_t)intervalMs);
  if (status == STC42A_OK) delay(MEASUREMENT_TIME_MS);
  return status;
}

STC42A_Status STC42A::startSingleMeasurement() {
  return _sendCommandWithArg(CMD_START_MEASUREMENT, 0);
}

STC42A_Status STC42A::measureSingleShot(STC42A_Measurement &m) {
  STC42A_Status status = startSingleMeasurement();
  if (status != STC42A_OK) return status;
  delay(MEASUREMENT_TIME_MS);  // measurement duration tME ~= 78 ms
  return readMeasurement(m);
}

STC42A_Status STC42A::readMeasurement(STC42A_Measurement &m) {
  uint16_t w[6];
  STC42A_Status status = _readCommand(CMD_READ_MEASUREMENT, w, 6, 2);
  if (status != STC42A_OK) return status;

  m.scaleFactor = w[5] & 0x0FFF;  // SF is carried in bits 0..11
  // Fall back to the last known SF if the sensor reports 0 (see scaleFactor).
  float sf = (m.scaleFactor != 0) ? (float)m.scaleFactor : _scaleFactor;
  _scaleFactor = sf;  // cache the live SF for later input conversions

  m.h2          = h2TicksToVolPercent(w[0], sf);
  m.temperature = ticksToTemperature(w[1]);
  m.humidity    = ticksToHumidity(w[2]);
  m.pressure    = (float)w[3];  // pressure tick == hPa
  m.status      = w[4];
  return STC42A_OK;
}

STC42A_Status STC42A::stopMeasurement() {
  return _sendCommand(CMD_STOP_MEASUREMENT);
}

// ---------------------------------------------------------------------------
// Automatic environmental compensation (SHT41A-AD1B)
// ---------------------------------------------------------------------------
STC42A_Status STC42A::compensateHumidityWithSHT() {
  return _sendCommand(CMD_COMPENSATE_RH_WITH_SHT);
}

STC42A_Status STC42A::compensateTemperatureWithSHT() {
  return _sendCommand(CMD_COMPENSATE_T_WITH_SHT);
}

STC42A_Status STC42A::useSHTCompensation() {
  STC42A_Status status = compensateHumidityWithSHT();
  if (status != STC42A_OK) return status;
  return compensateTemperatureWithSHT();
}

// ---------------------------------------------------------------------------
// Manual environmental compensation
// ---------------------------------------------------------------------------
STC42A_Status STC42A::enableManualHumidityCompensation() {
  return _sendCommand(CMD_ENABLE_MANUAL_RH);
}

STC42A_Status STC42A::setHumidity(float relativeHumidity) {
  // Encodable range; the sensor itself clips to 0..100 %RH (Section 3.5).
  if (!inRange(relativeHumidity, -6.0f, 119.0f)) return STC42A_ERR_BAD_ARG;
  return _sendCommandWithArg(CMD_SET_HUMIDITY, humidityToTicks(relativeHumidity));
}

STC42A_Status STC42A::enableManualTemperatureCompensation() {
  return _sendCommand(CMD_ENABLE_MANUAL_T);
}

STC42A_Status STC42A::setTemperature(float temperatureC) {
  // Encodable range; the sensor itself clips to -42.5..+107.5 degC.
  if (!inRange(temperatureC, -45.0f, 130.0f)) return STC42A_ERR_BAD_ARG;
  return _sendCommandWithArg(CMD_SET_TEMPERATURE, temperatureToTicks(temperatureC));
}

STC42A_Status STC42A::enablePressureCompensation() {
  return _sendCommand(CMD_ENABLE_PRESSURE);
}

STC42A_Status STC42A::setPressure(float pressureHpa) {
  if (!inRange(pressureHpa, 500.0f, 1200.0f)) return STC42A_ERR_BAD_ARG;
  // pressure input tick == hPa
  return _sendCommandWithArg(CMD_SET_PRESSURE, (uint16_t)lround(pressureHpa));
}

// ---------------------------------------------------------------------------
// Low-power mode & alert thresholds
// ---------------------------------------------------------------------------
STC42A_Status STC42A::enableLowPowerMode() {
  return _sendCommand(CMD_ENABLE_LOW_POWER);
}

STC42A_Status STC42A::exitLowPowerMode() {
  return _sendCommand(CMD_EXIT_LOW_POWER);
}

STC42A_Status STC42A::setAlertUpperThreshold(float h2VolPercent) {
  return _setAlertThreshold(CMD_SET_ALERT_UPPER, h2VolPercent);
}

STC42A_Status STC42A::setAlertLowerThreshold(float h2VolPercent) {
  return _setAlertThreshold(CMD_SET_ALERT_LOWER, h2VolPercent);
}

STC42A_Status STC42A::disableAlerts() {
  STC42A_Status status = _sendCommandWithArg(CMD_SET_ALERT_UPPER, 0x0000);
  if (status != STC42A_OK) return status;
  return _sendCommandWithArg(CMD_SET_ALERT_LOWER, 0x0000);
}

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------
STC42A_Status STC42A::performForcedRecalibration(float referenceVolPercent) {
  // Limit to the sensor's measuring range: the result is written to EEPROM.
  if (!inRange(referenceVolPercent, 0.0f, 40.0f)) return STC42A_ERR_BAD_ARG;
  return _sendCommandWithArg(CMD_FORCED_RECALIBRATION,
                             h2VolPercentToTicks(referenceVolPercent, _scaleFactor));
}

STC42A_Status STC42A::enableAutomaticSelfCalibration() {
  return _sendCommand(CMD_ENABLE_ASC);
}

STC42A_Status STC42A::disableAutomaticSelfCalibration() {
  return _sendCommand(CMD_DISABLE_ASC);
}

// ---------------------------------------------------------------------------
// Power & reset
// ---------------------------------------------------------------------------
STC42A_Status STC42A::enterSleepMode() {
  return _sendCommand(CMD_ENTER_SLEEP);
}

STC42A_Status STC42A::exitSleepMode() {
  // Waking the device generates bus activity; the first byte may not be
  // acknowledged, so any NACK on this command is expected and ignored.
  _wire->beginTransmission(_address);
  _wire->write((uint8_t)(CMD_EXIT_SLEEP >> 8));
  _wire->write((uint8_t)(CMD_EXIT_SLEEP & 0xFF));
  _wire->endTransmission();
  delay(21);  // tSR: up to 20 ms until ready (+1: delay() may end a tick early)
  return STC42A_OK;
}

STC42A_Status STC42A::softReset() {
  // I2C general-call reset. WARNING: every general-call-capable device on the
  // bus will reset. The command is not acknowledged by the sensor.
  _wire->beginTransmission(GENERAL_CALL_ADDRESS);
  _wire->write(SOFT_RESET_COMMAND);
  _wire->endTransmission();
  delay(20);  // allow the sensor to complete the reset (~6 ms typ.)
  return STC42A_OK;
}

// ---------------------------------------------------------------------------
// Sensor information
// ---------------------------------------------------------------------------
STC42A_Status STC42A::readProductInfo(uint32_t &productNumber,
                                      uint64_t &serialNumber) {
  uint16_t w[6];
  STC42A_Status status = _readCommand(CMD_READ_PRODUCT_INFO, w, 6, 5);
  if (status != STC42A_OK) return status;

  productNumber = ((uint32_t)w[0] << 16) | w[1];
  serialNumber  = ((uint64_t)w[2] << 48) | ((uint64_t)w[3] << 32) |
                  ((uint64_t)w[4] << 16) | (uint64_t)w[5];
  return STC42A_OK;
}

STC42A_Status STC42A::readProductNumber(uint32_t &productNumber) {
  uint64_t serialNumber;
  return readProductInfo(productNumber, serialNumber);
}

STC42A_Status STC42A::readSHTSerialNumber(uint32_t &serialNumber) {
  uint16_t w[2];
  STC42A_Status status = _readCommand(CMD_GET_SHT_SERIAL, w, 2, 20);  // ~13 ms typ.
  if (status != STC42A_OK) return status;
  serialNumber = ((uint32_t)w[0] << 16) | w[1];
  return STC42A_OK;
}

// ---------------------------------------------------------------------------
// Scale factor handling
// ---------------------------------------------------------------------------
void  STC42A::setScaleFactor(float sf) { _scaleFactor = sf; }
float STC42A::scaleFactor() const { return _scaleFactor; }

// ---------------------------------------------------------------------------
// Static conversion helpers (datasheet Section 3.5)
// ---------------------------------------------------------------------------
float STC42A::h2TicksToVolPercent(uint16_t ticks, float sf) {
  return ((float)ticks - 16384.0f) / 32768.0f * sf;
}

uint16_t STC42A::h2VolPercentToTicks(float volPercent, float sf) {
  if (sf == 0.0f) sf = STC42A_DEFAULT_SCALE_FACTOR;
  long ticks = lround(volPercent * 32768.0f / sf + 16384.0f);
  if (ticks < 0) ticks = 0;
  if (ticks > 65535) ticks = 65535;
  return (uint16_t)ticks;
}

float STC42A::ticksToHumidity(uint16_t ticks) {
  return 125.0f * (float)ticks / 65535.0f - 6.0f;
}

uint16_t STC42A::humidityToTicks(float relativeHumidity) {
  long ticks = lround((relativeHumidity + 6.0f) * 65535.0f / 125.0f);
  if (ticks < 0) ticks = 0;
  if (ticks > 65535) ticks = 65535;
  return (uint16_t)ticks;
}

float STC42A::ticksToTemperature(uint16_t ticks) {
  return 175.0f * (float)ticks / 65535.0f - 45.0f;
}

uint16_t STC42A::temperatureToTicks(float temperatureC) {
  long ticks = lround((temperatureC + 45.0f) * 65535.0f / 175.0f);
  if (ticks < 0) ticks = 0;
  if (ticks > 65535) ticks = 65535;
  return (uint16_t)ticks;
}

// ---------------------------------------------------------------------------
// CRC-8: poly 0x31, init 0xFF, no reflection, final XOR 0x00.
// ---------------------------------------------------------------------------
uint8_t STC42A::crc8(const uint8_t *data, uint8_t len) {
  uint8_t crc = 0xFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x31);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }
  return crc;
}

const char *STC42A::errorToString(STC42A_Status status) {
  switch (status) {
    case STC42A_OK:            return "OK";
    case STC42A_ERR_I2C_WRITE: return "I2C write error (NACK)";
    case STC42A_ERR_I2C_READ:  return "I2C read error (short read)";
    case STC42A_ERR_CRC:       return "CRC mismatch";
    case STC42A_ERR_NO_DATA:   return "no measurement data available";
    case STC42A_ERR_BAD_ARG:   return "argument out of range";
    default:                   return "unknown error";
  }
}

// ---------------------------------------------------------------------------
// Private I2C primitives
// ---------------------------------------------------------------------------
STC42A_Status STC42A::_sendCommand(uint16_t cmd) {
  _wire->beginTransmission(_address);
  _wire->write((uint8_t)(cmd >> 8));
  _wire->write((uint8_t)(cmd & 0xFF));
  if (_wire->endTransmission() != 0) return STC42A_ERR_I2C_WRITE;
  delayMicroseconds(COMMAND_TIME_US);
  return STC42A_OK;
}

STC42A_Status STC42A::_sendCommandWithArg(uint16_t cmd, uint16_t arg) {
  uint8_t argBytes[2] = {(uint8_t)(arg >> 8), (uint8_t)(arg & 0xFF)};
  _wire->beginTransmission(_address);
  _wire->write((uint8_t)(cmd >> 8));
  _wire->write((uint8_t)(cmd & 0xFF));
  _wire->write(argBytes[0]);
  _wire->write(argBytes[1]);
  _wire->write(crc8(argBytes, 2));
  if (_wire->endTransmission() != 0) return STC42A_ERR_I2C_WRITE;
  delayMicroseconds(COMMAND_TIME_US);
  return STC42A_OK;
}

STC42A_Status STC42A::_setAlertThreshold(uint16_t cmd, float h2VolPercent) {
  // Raw 0x0000 switches the test off, whereas 0 vol% would convert to 16384.
  if (h2VolPercent == 0.0f) return _sendCommandWithArg(cmd, 0x0000);

  // Reject values that cannot be encoded, including any that would become raw 0
  // and silently disable the alarm.
  float lowest  = h2TicksToVolPercent(1, _scaleFactor);
  float highest = h2TicksToVolPercent(65535, _scaleFactor);
  if (!inRange(h2VolPercent, lowest, highest)) return STC42A_ERR_BAD_ARG;
  return _sendCommandWithArg(cmd, h2VolPercentToTicks(h2VolPercent, _scaleFactor));
}

STC42A_Status STC42A::_readWords(uint16_t *words, uint8_t count) {
  uint8_t numBytes = count * 3;
  // Some cores (e.g. mbed RP2040) append to the RX buffer, so bytes left over
  // from an aborted read would shift every later frame. Always start empty.
  while (_wire->available() > 0) _wire->read();
  uint8_t received = _wire->requestFrom(_address, numBytes);
  if (received == 0) {
    return STC42A_ERR_NO_DATA;  // address NACK -> no data / sensor busy
  }
  if (received < numBytes) {
    return STC42A_ERR_I2C_READ;
  }
  for (uint8_t i = 0; i < count; i++) {
    uint8_t b0  = _wire->read();
    uint8_t b1  = _wire->read();
    uint8_t crc = _wire->read();
    uint8_t buf[2] = {b0, b1};
    if (crc8(buf, 2) != crc) {
      return STC42A_ERR_CRC;
    }
    words[i] = ((uint16_t)b0 << 8) | b1;
  }
  return STC42A_OK;
}

STC42A_Status STC42A::_readCommand(uint16_t cmd, uint16_t *words, uint8_t count,
                                   uint16_t delayMs) {
  STC42A_Status status = _sendCommand(cmd);
  if (status != STC42A_OK) return status;
  if (delayMs) delay(delayMs);
  return _readWords(words, count);
}
