/*
 * STC42A_Continuous.ino
 *
 * Quickstart: continuous H2 measurement on the SEK-STC42A evaluation kit using
 * AUTOMATIC humidity/temperature compensation from the on-board SHT41A-AD1B.
 *
 * Board:  Seeed XIAO ESP32 (C3/S3/C6) - 3.3 V logic, connects directly to the bus.
 * Wiring: STC42A SDA -> D4,  STC42A SCL -> D5,
 *         VDD -> 3V3,  VSS -> GND.  (The SEK-STC42A board carries the I2C pull-ups.)
 *
 * Expected Serial Monitor output (115200 baud), once per second:
 *
 *   STC42A found. Product 0x08030103  Serial 12345678
 *   H2: 0.02 vol%  T: 24.86 C  RH: 41.3 %  P: 1013 hPa  status: 0x0000
 *   H2: 0.01 vol%  T: 24.88 C  RH: 41.2 %  P: 1013 hPa  status: 0x0000
 *   ...
 */

#include <Wire.h>
#include "STC42A.h"

STC42A sensor;  // default I2C address 0x29

const uint32_t INTERVAL_MS = 1000;                   // sample once per second
const uint32_t NO_DATA_LIMIT_MS = 3 * INTERVAL_MS;   // then assume a fault
uint32_t lastSampleMs = 0;

// Configure compensation and start measuring. Also used to recover from a fault:
// a sensor reset clears the compensation settings as well as the measurement.
void startSensor() {
  sensor.stopMeasurement();  // the setup commands are not allowed while measuring

  // Tell the STC42A to pull RH and T from the on-board SHT41A-AD1B itself.
  // (Compensation must be configured BEFORE starting the measurement.)
  STC42A_Status status = sensor.useSHTCompensation();

  // Optionally provide ambient pressure for best accuracy (defaults to 1013 hPa).
  if (status == STC42A_OK) status = sensor.enablePressureCompensation();
  if (status == STC42A_OK) status = sensor.setPressure(1013.0f);

  if (status == STC42A_OK) status = sensor.startContinuousMeasurement(INTERVAL_MS);
  if (status != STC42A_OK) {
    Serial.print("Sensor setup failed: ");
    Serial.println(STC42A::errorToString(status));
  }
  lastSampleMs = millis();
}

void setup() {
  Serial.begin(115200);
  // Wait up to 3 s for USB serial, then carry on so it also runs without a PC.
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 3000;) delay(10);

  Wire.begin(SDA, SCL);  // XIAO I2C: D4=SDA, D5=SCL (resolved by the board's macros)
  Wire.setClock(100000); // 100 kHz Standard-mode (raise to 400000 if wiring allows)

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found - check wiring and I2C address.");
    while (true) delay(1000);
  }

  uint32_t product;
  uint64_t serial;
  if (sensor.readProductInfo(product, serial) == STC42A_OK) {
    Serial.print("STC42A found. Product 0x");
    Serial.print(product, HEX);
    Serial.print("  Serial ");
    printSerialNumber(serial);
    Serial.println();
  } else {
    Serial.println("STC42A found, but reading its product info failed.");
  }

  startSensor();
}

void loop() {
  STC42A_Measurement m;
  STC42A_Status status = sensor.readMeasurement(m);

  if (status != STC42A_OK && millis() - lastSampleMs > NO_DATA_LIMIT_MS) {
    // A missing sample now and then is normal; a long gap is not. The sensor has
    // probably reset or lost power, so set it up again.
    Serial.println("No data from the sensor - restarting it.");
    startSensor();
    return;
  }
  if (status == STC42A_ERR_NO_DATA) {
    // No fresh sample yet; poll again shortly.
    delay(50);
    return;
  }
  if (status != STC42A_OK) {
    Serial.print("Read error: ");
    Serial.println(STC42A::errorToString(status));
    delay(1000);
    return;
  }
  lastSampleMs = millis();

  Serial.print("H2: ");   Serial.print(m.h2, 2);          Serial.print(" vol%  ");
  Serial.print("T: ");    Serial.print(m.temperature, 2); Serial.print(" C  ");
  Serial.print("RH: ");   Serial.print(m.humidity, 1);    Serial.print(" %  ");
  Serial.print("P: ");    Serial.print(m.pressure, 0);    Serial.print(" hPa  ");
  Serial.print("status: 0x");
  if (m.status < 0x1000) Serial.print("0");
  if (m.status < 0x0100) Serial.print("0");
  if (m.status < 0x0010) Serial.print("0");
  Serial.println(m.status, HEX);

  if (m.status & STC42A_STATUS_ERROR_MASK) {
    Serial.println("  ! status flag set - reading may be unreliable");
  }

  delay(INTERVAL_MS);  // match the sampling interval
}

// Helper: the 64-bit serial number holds 8 ASCII characters, first one on top.
void printSerialNumber(uint64_t value) {
  for (int shift = 56; shift >= 0; shift -= 8) {
    char c = (char)((value >> shift) & 0xFF);
    if (c == 0) continue;  // unused position
    Serial.print((c >= 32 && c < 127) ? c : '?');
  }
}
