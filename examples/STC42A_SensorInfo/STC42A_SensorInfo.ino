/*
 * STC42A_SensorInfo.ino
 *
 * Reads identity information and demonstrates the maintenance commands:
 *   - product number & 64-bit serial number of the STC42A
 *   - serial number of the on-board SHT41A-AD1B
 *   - Forced Recalibration (FRC) to 0 vol% H2 in clean air
 *   - enabling / disabling Automatic Self-Calibration (ASC)
 *   - decoding the status word into human-readable flags
 *
 * Board: Seeed XIAO ESP32 (SDA=D4, SCL=D5).
 *
 * Expected Serial Monitor output:
 *
 *   STC42A product number : 0x08030103
 *   STC42A serial number  : 0x0000A1B2C3D4E5F6
 *   SHT41A-AD1B serial    : 0x1234ABCD
 *   ASC enabled (default).
 *   ... (then one decoded measurement)
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;

void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL
  Wire.setClock(100000);

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring.");
    while (true) delay(1000);
  }

  // --- Identity ---
  uint32_t product;
  uint64_t serial;
  sensor.readProductInfo(product, serial);
  Serial.print("STC42A product number : 0x");
  Serial.println(product, HEX);
  Serial.print("STC42A serial number  : 0x");
  printHex64(serial);
  Serial.println();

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

  // Forced Recalibration: run this in known clean air (0 vol% H2) after
  // soldering, with stable RH/T/P already configured. The correction is
  // stored in EEPROM and survives power cycles.
  sensor.useSHTCompensation();
  sensor.startContinuousMeasurement(1000);
  delay(1200);                              // let one measurement complete
  sensor.performForcedRecalibration(0.0f);  // set current reading to 0 vol% H2
  Serial.println("FRC applied (reference 0 vol% H2).");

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
  if (status == 0) { Serial.println("  status: all clear"); return; }
  if (status & STC42A_STATUS_SHT_COMM_ERROR) Serial.println("  - SHT41A-AD1B I2C communication error");
  if (status & STC42A_STATUS_RANGE_ERROR)    Serial.println("  - T / dew point / P out of range");
  if (status & STC42A_STATUS_MEAS_ERROR)     Serial.println("  - measurement error limit (< -10%)");
  if (status & STC42A_STATUS_VDD_ERROR)      Serial.println("  - VDD out of limits");
  if (status & STC42A_STATUS_NO_BASELINE)    Serial.println("  - no baseline found (ASC disabled; try FRC)");
  if (status & STC42A_STATUS_MEMORY_ERROR)   Serial.println("  - EEPROM/memory error (replace sensor)");
  if (status & STC42A_STATUS_BASELINE_ERROR) Serial.println("  - baseline outside error limits (replace sensor)");
  if (status & STC42A_STATUS_BASELINE_WARN)  Serial.println("  - baseline outside warning limits (replace soon)");
}

void printHex64(uint64_t value) {
  for (int shift = 60; shift >= 0; shift -= 4) {
    Serial.print((int)((value >> shift) & 0xF), HEX);
  }
}
