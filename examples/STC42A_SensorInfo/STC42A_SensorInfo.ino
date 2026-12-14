/*
 * STC42A_SensorInfo.ino
 *
 * Reads identity information and demonstrates the maintenance commands:
 *   - product number & 64-bit serial number of the STC42A
 *   - serial number of the on-board SHT41A-AD1B
 *   - Forced Recalibration (FRC) to 0 vol% H2 in clean air (off by default,
 *     see RUN_FRC below)
 *   - enabling / disabling Automatic Self-Calibration (ASC)
 *   - decoding the status word into human-readable flags
 *
 * Board: Seeed XIAO ESP32 (SDA=D4, SCL=D5).
 *
 * Expected Serial Monitor output:
 *
 *   STC42A product number : 0x08030103
 *   STC42A serial number  : 12345678
 *   SHT41A-AD1B serial    : 0x1234ABCD
 *   ASC enabled (default).
 *   FRC skipped (set RUN_FRC to 1 to recalibrate in clean air).
 *   ... (then one decoded measurement)
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;

// Set to 1 ONLY in known hydrogen-free air. FRC overwrites the zero point stored
// in the sensor's EEPROM; with H2 present, all later readings will be too low.
#define RUN_FRC 0

const float PRESSURE_HPA = 1013.0f;  // set to your actual ambient pressure

void setup() {
  Serial.begin(115200);
  // Wait up to 3 s for USB serial, then carry on so it also runs without a PC.
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL
  Wire.setClock(100000);

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring.");
    while (true) delay(1000);
  }

  // --- Identity ---
  uint32_t product;
  uint64_t serial;
  if (sensor.readProductInfo(product, serial) == STC42A_OK) {
    Serial.print("STC42A product number : 0x");
    Serial.println(product, HEX);
    Serial.print("STC42A serial number  : ");
    printSerialNumber(serial);
    Serial.println();
  } else {
    Serial.println("Reading the STC42A product info failed.");
  }

  uint32_t shtSerial;
  if (sensor.readSHTSerialNumber(shtSerial) == STC42A_OK) {
    Serial.print("SHT41A-AD1B serial    : 0x");
    Serial.println(shtSerial, HEX);
  }

  // --- Calibration controls ---
  // ASC is ON by default. Disable it for environments with a constant H2
  // background; re-enable for clean-air-most-of-the-time applications.
  sensor.enableAutomaticSelfCalibration();
  Serial.println("ASC enabled (default).");

  // Correct RH/T/P must be configured before measuring (and before any FRC).
  STC42A_Status status = sensor.useSHTCompensation();
  if (status == STC42A_OK) status = sensor.enablePressureCompensation();
  if (status == STC42A_OK) status = sensor.setPressure(PRESSURE_HPA);
  if (status == STC42A_OK) status = sensor.startContinuousMeasurement(1000);
  if (status != STC42A_OK) {
    Serial.print("Sensor setup failed: ");
    Serial.println(STC42A::errorToString(status));
    return;
  }

#if RUN_FRC
  // Forced Recalibration: run this in known clean air (0 vol% H2) after
  // soldering, with stable RH/T/P. The correction is stored in EEPROM and
  // survives power cycles.
  delay(1200);                                       // let one measurement complete
  status = sensor.performForcedRecalibration(0.0f);  // current reading = 0 vol% H2
  if (status == STC42A_OK) {
    Serial.println("FRC applied (reference 0 vol% H2).");
  } else {
    Serial.print("FRC failed: ");
    Serial.println(STC42A::errorToString(status));
  }
#else
  Serial.println("FRC skipped (set RUN_FRC to 1 to recalibrate in clean air).");
#endif

  // --- One decoded measurement with status flags ---
  STC42A_Measurement m;
  delay(1200);
  if (sensor.readMeasurement(m) == STC42A_OK) {
    Serial.print("H2: ");  Serial.print(m.h2, 2);
    Serial.print(" vol%  SF: "); Serial.print(m.scaleFactor);
    Serial.print("  status: 0x"); Serial.println(m.status, HEX);
    printStatusFlags(m.status);
  }
}

void loop() {
  // nothing - this is a one-shot info sketch
}

void printStatusFlags(uint16_t status) {
  // Bits 0-7 are reserved and can be non-zero on a healthy sensor.
  if ((status & 0xFF00) == 0) { Serial.println("  status: all clear"); return; }
  if (status & STC42A_STATUS_SHT_COMM_ERROR) Serial.println("  - SHT41A-AD1B I2C communication error");
  if (status & STC42A_STATUS_RANGE_ERROR)    Serial.println("  - T / dew point / P out of range");
  if (status & STC42A_STATUS_MEAS_ERROR)     Serial.println("  - measurement error limit (< -10%)");
  if (status & STC42A_STATUS_VDD_ERROR)      Serial.println("  - VDD out of limits");
  if (status & STC42A_STATUS_NO_BASELINE)    Serial.println("  - no baseline found (ASC disabled; try FRC)");
  if (status & STC42A_STATUS_MEMORY_ERROR)   Serial.println("  - EEPROM/memory error (replace sensor)");
  if (status & STC42A_STATUS_BASELINE_ERROR) Serial.println("  - baseline outside error limits (replace sensor)");
  if (status & STC42A_STATUS_BASELINE_WARN)  Serial.println("  - baseline outside warning limits (replace soon)");
}

// Helper: the 64-bit serial number holds 8 ASCII characters, first one on top.
void printSerialNumber(uint64_t value) {
  for (int shift = 56; shift >= 0; shift -= 8) {
    char c = (char)((value >> shift) & 0xFF);
    if (c == 0) continue;  // unused position
    Serial.print((c >= 32 && c < 127) ? c : '?');
  }
}
