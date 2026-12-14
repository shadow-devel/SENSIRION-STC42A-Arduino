/*
 * STC42A.h - Arduino library for the Sensirion STC42A hydrogen (H2) sensor.
 *
 * The STC42A is an automotive-grade thermal-conductivity hydrogen sensor with a
 * digital I2C interface. This library targets the SEK-STC42A evaluation kit,
 * which pairs an STC42A with an on-board SHT41A-AD1B humidity/temperature sensor
 * for automatic absolute-humidity compensation.
 *
 * Datasheet: TC_DS_STC42A_D1.pdf (Version 1.2, April 2026).
 *
 * Communication: I2C, up to 1 MHz (Standard / Fast / Fast-mode Plus).
 *                Clock stretching is NOT used by the device.
 *                16-bit words, MSB first, each data word followed by a CRC-8.
 *
 * Licensed under the MIT License.
 */

#ifndef STC42A_H
#define STC42A_H

#include <Arduino.h>
#include <Wire.h>

// ---------------------------------------------------------------------------
// I2C addresses (selected on the sensor by the ADDR-pin resistor).
// ---------------------------------------------------------------------------
#define STC42A_I2C_ADDR_DEFAULT 0x29  // ADDR tied to GND (factory default)
#define STC42A_I2C_ADDR_39K     0x2A  // ADDR via 39 kOhm to VDD
#define STC42A_I2C_ADDR_18K     0x2B  // ADDR via 18 kOhm to VDD

// Nominal scale factor (SF). The device reports the live SF in every
// measurement frame; this value is used for threshold/FRC conversions until
// the first measurement has been read. Matches the datasheet examples.
#define STC42A_DEFAULT_SCALE_FACTOR 40.0f

// Expected 24-bit product identifier (the low byte is a revision and is
// ignored when probing). Full product number of the STC42A is 0x08030103.
#define STC42A_PRODUCT_ID 0x080301UL

// ---------------------------------------------------------------------------
// Status-word bit masks. The status word is word index 4 of the measurement
// frame returned by readMeasurement(). See datasheet Section 3.4.2.
// ---------------------------------------------------------------------------
#define STC42A_STATUS_SHT_COMM_ERROR (1u << 8)   // I2C error with SHT41A-AD1B
#define STC42A_STATUS_RANGE_ERROR    (1u << 9)   // T, dew point or P out of range
#define STC42A_STATUS_MEAS_ERROR     (1u << 10)  // Measurement error limit (< -10%)
#define STC42A_STATUS_VDD_ERROR      (1u << 11)  // VDD out of limits (<2.9 V / >5.5 V)
#define STC42A_STATUS_NO_BASELINE    (1u << 12)  // No baseline found; ASC disabled
#define STC42A_STATUS_MEMORY_ERROR   (1u << 13)  // EEPROM error; ASC & FRC disabled
#define STC42A_STATUS_BASELINE_ERROR (1u << 14)  // Baseline outside error limits
#define STC42A_STATUS_BASELINE_WARN  (1u << 15)  // Baseline outside warning limits

// Any of these flags (except the baseline *warning*) indicates the H2 reading
// may be unreliable and/or will trigger the low-power alert pin.
#define STC42A_STATUS_ERROR_MASK                                            \
  (STC42A_STATUS_SHT_COMM_ERROR | STC42A_STATUS_RANGE_ERROR |               \
   STC42A_STATUS_MEAS_ERROR | STC42A_STATUS_VDD_ERROR |                     \
   STC42A_STATUS_NO_BASELINE | STC42A_STATUS_MEMORY_ERROR |                 \
   STC42A_STATUS_BASELINE_ERROR)

// ---------------------------------------------------------------------------
// Return / error codes. Every command method returns one of these.
// ---------------------------------------------------------------------------
enum STC42A_Status : uint8_t {
  STC42A_OK = 0,         // success
  STC42A_ERR_I2C_WRITE,  // NACK or bus error while writing
  STC42A_ERR_I2C_READ,   // fewer bytes received than expected
  STC42A_ERR_CRC,        // CRC mismatch on a received word
  STC42A_ERR_NO_DATA,    // sensor NACKed a read: no measurement available yet
  STC42A_ERR_BAD_ARG     // an argument was out of the allowed range
};

// ---------------------------------------------------------------------------
// Decoded measurement frame returned by readMeasurement().
// ---------------------------------------------------------------------------
struct STC42A_Measurement {
  float    h2;           // H2 concentration [vol%]
  float    temperature;  // T used for absolute-humidity compensation [degC]: the SHT
                         // value, the last setTemperature() value, or (default)
                         // the internal sensor
  float    humidity;     // relative humidity used for compensation [%RH]
  float    pressure;     // pressure used for compensation [hPa]
  uint16_t status;       // raw status word (see STC42A_STATUS_* masks)
  uint16_t scaleFactor;  // raw scale factor (SF), bits 0..11. If 0, h2 was
                         // computed with the last known SF instead
};

class STC42A {
 public:
  // Construct a driver for the sensor at the given 7-bit I2C address.
  explicit STC42A(uint8_t address = STC42A_I2C_ADDR_DEFAULT);

  // Bind to a TwoWire bus and probe the sensor by reading its product number.
  // Wakes the sensor, leaves low-power mode and stops any running measurement
  // first, so it also works after an MCU-only reset.
  // Call Wire.begin() (optionally with custom pins) BEFORE this.
  // Returns true if an STC42A responded with the expected product ID.
  bool begin(TwoWire &wire = Wire);

  // ---- Measurement control (Section 3.4.1 - 3.4.3) ----
  // Start continuous measurement. intervalMs is the sampling period in
  // milliseconds; values outside 1000..65535 are clamped to that range.
  // Blocks ~80 ms, because the sensor accepts no commands while starting.
  STC42A_Status startContinuousMeasurement(uint32_t intervalMs = 1000);
  // Trigger a single measurement (argument 0). Data is ready after ~78 ms.
  STC42A_Status startSingleMeasurement();
  // Convenience: start a single measurement, wait, then read it back.
  STC42A_Status measureSingleShot(STC42A_Measurement &m);
  // Read and decode the latest measurement frame (6 words / 18 bytes).
  // Returns STC42A_ERR_NO_DATA if no fresh data is available.
  STC42A_Status readMeasurement(STC42A_Measurement &m);
  // Stop continuous measurement and put the sensor into snooze mode.
  STC42A_Status stopMeasurement();

  // ---- Automatic environmental compensation via SHT41A-AD1B (Section 3.4.5) ----
  STC42A_Status compensateHumidityWithSHT();      // pull RH from the SHT
  STC42A_Status compensateTemperatureWithSHT();   // pull T from the SHT
  STC42A_Status useSHTCompensation();             // both of the above

  // ---- Manual environmental compensation (Sections 3.4.5 / 3.4.6) ----
  // The setters return STC42A_ERR_BAD_ARG, and send nothing, for NaN or values
  // outside -6..119 %RH, -45..130 degC or 500..1200 hPa.
  STC42A_Status enableManualHumidityCompensation();
  STC42A_Status setHumidity(float relativeHumidity);     // %RH
  STC42A_Status enableManualTemperatureCompensation();
  STC42A_Status setTemperature(float temperatureC);      // degC
  STC42A_Status enablePressureCompensation();
  STC42A_Status setPressure(float pressureHpa);          // hPa

  // ---- Low-power mode & alert thresholds (Section 3.4.4) ----
  STC42A_Status enableLowPowerMode();
  STC42A_Status exitLowPowerMode();
  // Thresholds are in vol%; exactly 0 disables that side. Values that cannot be
  // encoded (about -20..60 vol% at SF 40) return STC42A_ERR_BAD_ARG.
  STC42A_Status setAlertUpperThreshold(float h2VolPercent);
  STC42A_Status setAlertLowerThreshold(float h2VolPercent);
  STC42A_Status disableAlerts();   // clear both thresholds (0x0000)

  // ---- Calibration (Sections 3.4.7 / 3.4.8) ----
  // Apply a forced recalibration to a known reference (default 0 vol% H2).
  // The reference must be 0..40 vol%, otherwise STC42A_ERR_BAD_ARG is returned.
  STC42A_Status performForcedRecalibration(float referenceVolPercent = 0.0f);
  STC42A_Status enableAutomaticSelfCalibration();
  STC42A_Status disableAutomaticSelfCalibration();

  // ---- Power & reset (Sections 3.4.9 / 3.4.10) ----
  STC42A_Status enterSleepMode();
  STC42A_Status exitSleepMode();   // wakes the device; ~20 ms until ready
  STC42A_Status softReset();       // I2C general-call reset (ALL devices!)

  // ---- Sensor information (Sections 3.4.11 / 3.4.12) ----
  STC42A_Status readProductNumber(uint32_t &productNumber);
  // serialNumber holds 8 ASCII characters, first character in the top byte.
  STC42A_Status readProductInfo(uint32_t &productNumber, uint64_t &serialNumber);
  STC42A_Status readSHTSerialNumber(uint32_t &serialNumber);

  // ---- Scale factor (SF) handling ----
  void  setScaleFactor(float sf);   // override SF used for input conversions
  float scaleFactor() const;        // last known SF

  // ---- Static conversion helpers (datasheet Section 3.5) ----
  static float    h2TicksToVolPercent(uint16_t ticks, float sf);
  static uint16_t h2VolPercentToTicks(float volPercent, float sf);
  static float    ticksToHumidity(uint16_t ticks);
  static uint16_t humidityToTicks(float relativeHumidity);
  static float    ticksToTemperature(uint16_t ticks);
  static uint16_t temperatureToTicks(float temperatureC);

  // CRC-8 (poly 0x31, init 0xFF, no reflection, final XOR 0x00).
  static uint8_t crc8(const uint8_t *data, uint8_t len);

  // Human-readable description of a status code (for logging).
  static const char *errorToString(STC42A_Status status);

 private:
  uint8_t  _address;
  TwoWire *_wire;
  float    _scaleFactor;

  STC42A_Status _sendCommand(uint16_t cmd);
  STC42A_Status _sendCommandWithArg(uint16_t cmd, uint16_t arg);
  STC42A_Status _setAlertThreshold(uint16_t cmd, float h2VolPercent);
  STC42A_Status _readWords(uint16_t *words, uint8_t count);
  STC42A_Status _readCommand(uint16_t cmd, uint16_t *words, uint8_t count,
                             uint16_t delayMs);
};

#endif  // STC42A_H
