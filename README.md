# STC42A Arduino Library

An Arduino C++ library for the **Sensirion STC42A** automotive-grade hydrogen
(H₂) thermal-conductivity sensor, targeting the **SEK-STC42A evaluation kit**
over I²C.

The STC42A measures H₂ concentration from **0–40 vol%** with ±(0.4 vol% + 2 %m.v.)
accuracy. The evaluation kit includes an on-board **SHT41A-AD1B** humidity/
temperature sensor, which the STC42A reads autonomously through its own I²C
controller interface to compensate the H₂ reading for absolute humidity.

- Datasheet: Sensirion STC42A datasheet (v1.2, April 2026) — available from the product page below
- Product page: https://sensirion.com/products/catalog/STC42A

---

## Contents

1. [Hardware & Wiring](#hardware--wiring)
2. [Installation](#installation)
3. [Quickstart](#quickstart)
4. [Data Types](#data-types)
5. [API Reference](#api-reference)
   - [Construction & Setup](#construction--setup)
   - [Measurement Control](#measurement-control)
   - [Automatic Compensation (SHT41A-AD1B)](#automatic-compensation-sht41a-ad1b)
   - [Manual Compensation](#manual-compensation)
   - [Low-Power Mode & Alerts](#low-power-mode--alerts)
   - [Calibration (FRC & ASC)](#calibration-frc--asc)
   - [Power & Reset](#power--reset)
   - [Sensor Information](#sensor-information)
   - [Scale Factor](#scale-factor)
   - [Static Helpers (Conversions & CRC)](#static-helpers-conversions--crc)
6. [Status Word Reference](#status-word-reference)
7. [Error Codes](#error-codes)
8. [Conversion Formulas](#conversion-formulas)
9. [Notes & Gotchas](#notes--gotchas)

---

## Hardware & Wiring

The examples target the **Seeed Studio XIAO ESP32** (C3 / S3 / C6) — 3.3 V logic,
which matches the STC42A I²C bus directly. Any board with a `Wire`-compatible I²C
peripheral works; only the pin numbers change.

Wire the sensor to the XIAO **silkscreen pads** (identical on every XIAO board by
the XIAO pinout standard):

| STC42A pin | Signal | XIAO pad |
|-----------|--------|----------|
| SDA       | I²C data (target interface) | **D4** |
| SCL       | I²C clock (target interface) | **D5** |
| VDD       | 3.15–5.25 V supply | 3V3 |
| VSS       | Ground | GND |
| INTR      | Alert interrupt (low-power mode) | **D2** (optional) |
| ADDR      | Address select resistor | see below |

`Wire.begin(SDA, SCL)` resolves the correct GPIOs automatically, so you normally
don't need the raw numbers. For reference, the pads map to these GPIOs per variant:

| XIAO pad | ESP32-C3 | ESP32-S3 | ESP32-C6 |
|----------|----------|----------|----------|
| D4 (SDA)  | GPIO6 | GPIO5 | GPIO22 |
| D5 (SCL)  | GPIO7 | GPIO6 | GPIO23 |
| D2 (INTR) | GPIO4 | GPIO3 | GPIO2  |

**Important wiring notes**

- Place a **100 nF decoupling capacitor** as close to VDD as possible.
- The STC42A target-interface SDA/SCL pins have **no internal pull-ups**, and the
  XIAO has none either — add external pull-ups (e.g. 4.7 kΩ to 3.3 V). On the
  SEK-STC42A eval-kit board these are already populated.
- The **I²C bus voltage must not exceed VDD.** The XIAO ESP32 is 3.3 V, matching
  the sensor directly. A 5 V board (e.g. Arduino Uno) would require level shifting
  and a 3.3 V supply.
- Clock stretching is **not** used by the device; up to 1 MHz is supported.

**I²C address** (set by the ADDR-pin resistor, datasheet §2.6):

| Address | ADDR configuration | Constant |
|---------|--------------------|----------|
| `0x29`  | ADDR to GND (default) | `STC42A_I2C_ADDR_DEFAULT` |
| `0x2A`  | ADDR via 39 kΩ to VDD | `STC42A_I2C_ADDR_39K` |
| `0x2B`  | ADDR via 18 kΩ to VDD | `STC42A_I2C_ADDR_18K` |

---

## Installation

1. Copy the `arduino` folder into your Arduino `libraries` directory and rename
   it to `STC42A` (so the path is `.../libraries/STC42A/STC42A.h`), **or** drop
   `STC42A.h` and `STC42A.cpp` directly next to your sketch.
2. Restart the Arduino IDE. The example sketches appear under
   **File ▸ Examples ▸ STC42A**.
3. Include it in your sketch:

   ```cpp
   #include <Wire.h>
   #include "STC42A.h"
   ```

---

## Quickstart

Continuous measurement with automatic SHT41A-AD1B compensation:

```cpp
#include <Wire.h>
#include "STC42A.h"

STC42A sensor;  // default address 0x29

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA, SCL);         // XIAO: D4=SDA, D5=SCL (resolved by board macros)

  if (!sensor.begin(Wire)) {
    Serial.println("STC42A not found!");
    while (true) delay(1000);
  }

  sensor.useSHTCompensation();        // pull RH/T from the on-board SHT41A-AD1B
  sensor.startContinuousMeasurement(1000);  // 1 sample/second
}

void loop() {
  STC42A_Measurement m;
  if (sensor.readMeasurement(m) == STC42A_OK) {
    Serial.print("H2: ");  Serial.print(m.h2, 2);
    Serial.print(" vol%  T: "); Serial.print(m.temperature, 1);
    Serial.println(" C");
  }
  delay(1000);
}
```

**Expected Serial Monitor output:**

```
H2: 0.02 vol%  T: 24.9 C
H2: 0.01 vol%  T: 24.9 C
...
```

---

## Data Types

### `STC42A_Measurement`

Filled in by [`readMeasurement()`](#readmeasurement) and
[`measureSingleShot()`](#measuresingleshot).

| Field | Type | Description |
|-------|------|-------------|
| `h2` | `float` | H₂ concentration in **vol%** |
| `temperature` | `float` | T used for absolute-humidity compensation in **°C**: the SHT41A-AD1B value, the last `setTemperature()` value, or the internal sensor by default |
| `humidity` | `float` | RH used for compensation in **%RH** |
| `pressure` | `float` | Pressure used for compensation in **hPa** |
| `status` | `uint16_t` | Raw status word (see [Status Word Reference](#status-word-reference)) |
| `scaleFactor` | `uint16_t` | Raw scale factor (SF), bits 0–11. If 0, `h2` was computed with the last known SF |

### `STC42A_Status`

Return type of every command method. `STC42A_OK` (= 0) means success; see
[Error Codes](#error-codes).

---

## API Reference

> Unless noted otherwise, every method returns an `STC42A_Status` code.
> Always check it against `STC42A_OK`.

### Construction & Setup

#### `STC42A(uint8_t address = STC42A_I2C_ADDR_DEFAULT)`

Construct a driver instance for a sensor at the given 7-bit I²C address.

```cpp
STC42A sensor;                          // 0x29 (default)
STC42A sensor2(STC42A_I2C_ADDR_39K);    // 0x2A
```

#### `begin()`

```cpp
bool begin(TwoWire &wire = Wire);
```

Binds the driver to an I²C bus and probes the sensor by reading its product
number. **Call `Wire.begin(SDA, SCL)` first** (the XIAO I²C pads; or your board's own pins).

It first wakes the sensor, leaves low-power mode and **stops any running
measurement**, because the sensor does not answer the probe while measuring. This
lets it find a sensor that kept running through an MCU-only reset.

- **Returns:** `true` if an STC42A responded with the expected product ID
  (`0x080301xx`), `false` otherwise.

```cpp
Wire.begin(SDA, SCL);   // XIAO: D4=SDA, D5=SCL
if (!sensor.begin(Wire)) {
  Serial.println("Sensor not detected");
}
```

---

### Measurement Control

#### `startContinuousMeasurement()`

```cpp
STC42A_Status startContinuousMeasurement(uint32_t intervalMs = 1000);
```

Starts autonomous periodic measurement. `intervalMs` is the sampling period in
milliseconds, **1000–65535** (the datasheet limits); values outside that range are
clamped. Configure compensation **before** calling this. The call blocks for ~80 ms,
because the sensor accepts no commands while a measurement is starting.

> Sampling intervals other than the default 1000 ms may affect accuracy and/or
> sensor lifetime (datasheet §2.8).

```cpp
sensor.startContinuousMeasurement(1000);  // 1 Hz (recommended)
```

#### `startSingleMeasurement()`

```cpp
STC42A_Status startSingleMeasurement();
```

Triggers exactly one measurement (command argument 0). The result is ready
after the measurement duration (~78 ms); read it with `readMeasurement()`.
For convenience, prefer [`measureSingleShot()`](#measuresingleshot).

#### `measureSingleShot()`

```cpp
STC42A_Status measureSingleShot(STC42A_Measurement &m);
```

Convenience wrapper: triggers a single measurement, waits ~80 ms, then reads and
decodes the result into `m`.

```cpp
STC42A_Measurement m;
if (sensor.measureSingleShot(m) == STC42A_OK) {
  Serial.println(m.h2, 2);   // e.g. "0.03"
}
```

#### `readMeasurement()`

```cpp
STC42A_Status readMeasurement(STC42A_Measurement &m);
```

Reads one 6-word (18-byte) measurement frame, verifies each CRC, and decodes the
values into `m`. Also caches the live scale factor for later threshold/FRC
conversions. The data buffer is emptied on read-out.

- **Returns:** `STC42A_OK` on success; `STC42A_ERR_NO_DATA` if no fresh sample is
  available yet (the sensor NACKs the read); `STC42A_ERR_CRC` on a checksum
  mismatch.

```cpp
STC42A_Measurement m;
STC42A_Status s = sensor.readMeasurement(m);
if (s == STC42A_OK) {
  // m.h2, m.temperature, m.humidity, m.pressure, m.status, m.scaleFactor
} else if (s == STC42A_ERR_NO_DATA) {
  // not ready yet — try again shortly
}
```

#### `stopMeasurement()`

```cpp
STC42A_Status stopMeasurement();
```

Stops continuous measurement and puts the sensor into snooze mode.

```cpp
sensor.stopMeasurement();
```

---

### Automatic Compensation (SHT41A-AD1B)

These commands tell the STC42A to read humidity/temperature **itself** from the
on-board SHT41A-AD1B via its I²C controller interface — the recommended approach
on the SEK-STC42A. Configure compensation **before** starting a measurement.

#### `compensateHumidityWithSHT()`

```cpp
STC42A_Status compensateHumidityWithSHT();   // command 0x2657
```

Enables automatic **RH** compensation sourced from the SHT41A-AD1B.

#### `compensateTemperatureWithSHT()`

```cpp
STC42A_Status compensateTemperatureWithSHT();  // command 0x2628
```

Enables automatic **T** compensation (used for absolute-humidity calculation)
sourced from the SHT41A-AD1B.

#### `useSHTCompensation()`

```cpp
STC42A_Status useSHTCompensation();
```

Convenience: calls both of the above. RH and T must come from the **same**
source, so use this rather than mixing auto/manual.

```cpp
sensor.useSHTCompensation();
sensor.startContinuousMeasurement(1000);
```

---

### Manual Compensation

Use these if you supply RH/T/P from your own sources instead of the SHT41A-AD1B.
RH and T **must both** be manual (don't mix with the auto commands). Update the
values whenever conditions change.

#### `enableManualHumidityCompensation()`

```cpp
STC42A_Status enableManualHumidityCompensation();  // command 0x264A
```

Switches to manual RH compensation (default 0 %RH until set).

#### `setHumidity()`

```cpp
STC42A_Status setHumidity(float relativeHumidity);  // %RH, command 0xE00B
```

Writes the relative humidity used for compensation. NaN or values outside
−6…119 %RH return `STC42A_ERR_BAD_ARG`; the sensor clips the rest to 0–100 %RH.

```cpp
sensor.enableManualHumidityCompensation();
sensor.setHumidity(50.0f);   // 50 %RH
```

#### `enableManualTemperatureCompensation()`

```cpp
STC42A_Status enableManualTemperatureCompensation();  // command 0x2623
```

Switches to manual T compensation (default: internal T sensor). This T value is
used **only** for the absolute-humidity calculation; actual temperature
compensation always uses the internal sensor.

#### `setTemperature()`

```cpp
STC42A_Status setTemperature(float temperatureC);  // °C, command 0xE000
```

NaN or values outside −45…130 °C return `STC42A_ERR_BAD_ARG`; the sensor clips the
rest to −42.5…+107.5 °C.

```cpp
sensor.enableManualTemperatureCompensation();
sensor.setTemperature(25.0f);   // 25 °C
```

#### `enablePressureCompensation()`

```cpp
STC42A_Status enablePressureCompensation();  // command 0x2698
```

Enables manual pressure compensation (default 0 hPa; the sensor assumes
1013 hPa after power-up).

#### `setPressure()`

```cpp
STC42A_Status setPressure(float pressureHpa);  // hPa, command 0xE016
```

Writes the ambient pressure used for density compensation. NaN or values outside
the valid **500–1200 hPa** range return `STC42A_ERR_BAD_ARG` and are not sent. Note
the unit: hPa, not Pa.

```cpp
sensor.enablePressureCompensation();
sensor.setPressure(1013.0f);
```

> RH, T and P can be updated at any time during a running measurement; the H₂
> output continues uninterrupted.

---

### Low-Power Mode & Alerts

In low-power mode the sensor samples autonomously at low current and pulls
the **INTR pin LOW** when the concentration crosses a threshold. There is **no
data output** in this mode — the INTR pin is the only signal.

> **Current depends on the sampling interval.** The datasheet gives 7 µA at 0.03 Hz
> (about every 33 s) and 21 µA at 0.1 Hz (every 10 s). The examples sample every
> second, which detects H₂ sooner but uses much more; the datasheet gives no
> low-power figure for 1 Hz.

#### `enableLowPowerMode()`

```cpp
STC42A_Status enableLowPowerMode();  // command 0x3F90
```

Enables low-power mode and activates the INTR pin. Start measuring afterward
with `startContinuousMeasurement()`.

#### `exitLowPowerMode()`

```cpp
STC42A_Status exitLowPowerMode();  // command 0x3F11
```

Leaves low-power mode (e.g. to take a normal data-producing measurement). The
datasheet does not say that this stops the measurement, so call
`stopMeasurement()` next: starting, re-arming and compensation commands are not
executed while measuring.

#### `setAlertUpperThreshold()`

```cpp
STC42A_Status setAlertUpperThreshold(float h2VolPercent);  // command 0x2787
```

Sets the upper H₂ alert threshold in **vol%**. A value of 0 disables the upper
test (the default). The vol%→ticks conversion uses the current scale factor. Values
that cannot be encoded (outside about −20…60 vol% at SF 40) return
`STC42A_ERR_BAD_ARG`.

```cpp
sensor.setAlertUpperThreshold(2.0f);   // alarm above +2 vol% H2
```

#### `setAlertLowerThreshold()`

```cpp
STC42A_Status setAlertLowerThreshold(float h2VolPercent);  // command 0x278C
```

Sets the lower H₂ alert threshold in **vol%** (may be negative). 0 disables it.

```cpp
sensor.setAlertLowerThreshold(-1.0f);  // alarm below -1 vol% H2
```

#### `disableAlerts()`

```cpp
STC42A_Status disableAlerts();
```

Clears both thresholds to `0x0000`, disabling the alarm function.

> The alarm is cleared by issuing a new `startContinuousMeasurement()` /
> `startSingleMeasurement()` command. All status error flags (except the
> baseline *warning*) also trigger the alarm pin, so check `m.status` before
> treating an interrupt as a hydrogen alert.

**INTR pin handling** (see `examples/STC42A_LowPowerAlert`):

```cpp
attachInterrupt(digitalPinToInterrupt(D2), onAlert, FALLING);
```

---

### Calibration (FRC & ASC)

#### `performForcedRecalibration()`

```cpp
STC42A_Status performForcedRecalibration(float referenceVolPercent = 0.0f);  // 0xE01D
```

Corrects the sensor offset to a known reference concentration (typically clean
air, **0 vol% H₂**) after soldering/handling. Write correct RH/T/P and start a
measurement first, with stable ambient conditions. The correction is stored in
EEPROM and survives power cycles; it takes effect on the next measurement. A
reference outside 0–40 vol% returns `STC42A_ERR_BAD_ARG`.

> **⚠ Warning:** Only run this in known hydrogen-free air (or at the stated
> reference). With H₂ present it stores a wrong zero point, and later readings stay
> too low until you recalibrate.

```cpp
sensor.useSHTCompensation();
sensor.enablePressureCompensation();
sensor.setPressure(1013.0f);              // your actual ambient pressure in hPa
sensor.startContinuousMeasurement(1000);
delay(1200);                              // let a measurement complete
if (sensor.performForcedRecalibration(0.0f) != STC42A_OK) {  // "this is 0 vol% H2"
  Serial.println("FRC failed");
}
```

#### `enableAutomaticSelfCalibration()`

```cpp
STC42A_Status enableAutomaticSelfCalibration();  // command 0x3F86
```

Enables ASC (the **default**). Recommended when the target gas is absent most of
the time; the sensor gradually self-corrects its zero point.

#### `disableAutomaticSelfCalibration()`

```cpp
STC42A_Status disableAutomaticSelfCalibration();  // command 0x3F07
```

Disables ASC. Recommended for applications with a continuous H₂ background.

> The ASC correction is stored in EEPROM and reloaded after reset/power cycle.
> No baselines are written above 85 °C or when any status flag is set.

---

### Power & Reset

#### `enterSleepMode()`

```cpp
STC42A_Status enterSleepMode();  // command 0x36E0
```

Powers the sensor down and clears all register values. Reprogram configuration
after waking.

#### `exitSleepMode()`

```cpp
STC42A_Status exitSleepMode();  // command 0x36F6
```

Wakes the sensor and waits ~20 ms until it is ready. The first I²C byte wakes
the device, so a NACK on this command is expected and ignored (this method
always returns `STC42A_OK`). Re-apply compensation/configuration afterward.

```cpp
sensor.enterSleepMode();
// ... later ...
sensor.exitSleepMode();
sensor.useSHTCompensation();      // reconfigure after waking
sensor.startContinuousMeasurement(1000);
```

#### `softReset()`

```cpp
STC42A_Status softReset();  // I2C general-call reset (address 0x00, command 0x06)
```

Resets the sensor to its power-up state via an I²C general call.

> **⚠ Warning:** This is a **general-call** reset — *every* device on the I²C bus
> that supports it will also reset. FRC/ASC EEPROM values are restored on reset;
> RH/T/P return to defaults (0 %RH, internal T, 1013 hPa).

---

### Sensor Information

#### `readProductNumber()`

```cpp
STC42A_Status readProductNumber(uint32_t &productNumber);
```

Reads the 32-bit product number. For the STC42A this is `0x08030103` (the low
byte is a revision and may change).

```cpp
uint32_t pn;
sensor.readProductNumber(pn);
Serial.println(pn, HEX);   // "8030103"
```

#### `readProductInfo()`

```cpp
STC42A_Status readProductInfo(uint32_t &productNumber, uint64_t &serialNumber);
```

Reads both the 32-bit product number and the 64-bit unique serial number. The serial
number holds **8 ASCII characters**, the first in the top byte; print it as text, not
as a hex number (see `printSerialNumber()` in the examples).

```cpp
uint32_t pn; uint64_t sn;
if (sensor.readProductInfo(pn, sn) == STC42A_OK) {
  for (int s = 56; s >= 0; s -= 8) Serial.print((char)(sn >> s));  // e.g. "12345678"
}
```

#### `readSHTSerialNumber()`

```cpp
STC42A_Status readSHTSerialNumber(uint32_t &serialNumber);
```

Reads the 32-bit serial number of the on-board SHT41A-AD1B (via the STC42A's
controller interface).

```cpp
uint32_t shtSerial;
sensor.readSHTSerialNumber(shtSerial);
```

---

### Scale Factor

The **scale factor (SF)** relates raw H₂ ticks to vol%. The sensor reports the
live SF in every measurement frame (`m.scaleFactor`), and the driver caches it
automatically. The nominal value is **40** (matches the datasheet examples) and
is used for threshold/FRC conversions until the first measurement is read.

#### `setScaleFactor()` / `scaleFactor()`

```cpp
void  setScaleFactor(float sf);
float scaleFactor() const;
```

```cpp
float sf = sensor.scaleFactor();    // last known SF (default 40.0)
sensor.setScaleFactor(40.0f);       // override if needed
```

> Because thresholds/FRC depend on SF, for the most accurate thresholds, read one
> measurement (which caches the live SF) before setting thresholds. FRC to
> 0 vol% is SF-independent.

---

### Static Helpers (Conversions & CRC)

All conversion helpers are `static` and can be called without an instance. See
[Conversion Formulas](#conversion-formulas) for the underlying math.

```cpp
static float    STC42A::h2TicksToVolPercent(uint16_t ticks, float sf);
static uint16_t STC42A::h2VolPercentToTicks(float volPercent, float sf);
static float    STC42A::ticksToHumidity(uint16_t ticks);
static uint16_t STC42A::humidityToTicks(float relativeHumidity);
static float    STC42A::ticksToTemperature(uint16_t ticks);
static uint16_t STC42A::temperatureToTicks(float temperatureC);
static uint8_t  STC42A::crc8(const uint8_t *data, uint8_t len);
static const char *STC42A::errorToString(STC42A_Status status);
```

**Examples (verified against the datasheet):**

```cpp
STC42A::h2TicksToVolPercent(32768, 40.0f);  // -> 20.0  (vol%)
STC42A::humidityToTicks(50.0f);             // -> 29360
STC42A::ticksToTemperature(26214);          // -> 25.0  (°C)
uint8_t buf[2] = {0xBE, 0xEF};
STC42A::crc8(buf, 2);                        // -> 0x92
Serial.println(STC42A::errorToString(STC42A_ERR_CRC));  // "CRC mismatch"
```

---

## Status Word Reference

`m.status` is a 16-bit word; bits 8–15 carry health/quality flags (datasheet
§3.4.2). Test them with the provided masks:

| Mask | Bit | Meaning |
|------|-----|---------|
| `STC42A_STATUS_SHT_COMM_ERROR` | 8 | I²C communication error with SHT41A-AD1B |
| `STC42A_STATUS_RANGE_ERROR` | 9 | T, dew point, or P outside specified range |
| `STC42A_STATUS_MEAS_ERROR` | 10 | Measurement error limit (< −10 %) |
| `STC42A_STATUS_VDD_ERROR` | 11 | VDD outside limits (<2.9 V / >5.5 V) |
| `STC42A_STATUS_NO_BASELINE` | 12 | No baseline found; ASC disabled — try FRC |
| `STC42A_STATUS_MEMORY_ERROR` | 13 | EEPROM error; ASC & FRC disabled |
| `STC42A_STATUS_BASELINE_ERROR` | 14 | Baseline outside error limits — replace sensor |
| `STC42A_STATUS_BASELINE_WARN` | 15 | Baseline outside warning limits — replace soon |

`STC42A_STATUS_ERROR_MASK` combines all of the above **except** the baseline
*warning* (bit 15), which does not affect measurement performance.

```cpp
if (m.status & STC42A_STATUS_ERROR_MASK) {
  Serial.println("Reading may be unreliable");
}
if (m.status & STC42A_STATUS_VDD_ERROR) {
  Serial.println("Check supply voltage");
}
```

---

## Error Codes

| Code | Meaning |
|------|---------|
| `STC42A_OK` | Success |
| `STC42A_ERR_I2C_WRITE` | Write not acknowledged (NACK) or bus error |
| `STC42A_ERR_I2C_READ` | Fewer bytes received than expected |
| `STC42A_ERR_CRC` | CRC mismatch on a received word |
| `STC42A_ERR_NO_DATA` | No measurement data available yet (read NACKed) |
| `STC42A_ERR_BAD_ARG` | Argument out of range or NaN; nothing was sent |

Use `STC42A::errorToString(status)` for a human-readable description.

---

## Conversion Formulas

(Datasheet §3.5. `SF` = scale factor, nominally 40.)

| Signal | Output (ticks → value) | Input (value → ticks) |
|--------|------------------------|------------------------|
| H₂ [vol%] | `(ticks − 2¹⁴) / 2¹⁵ · SF` | `value · 2¹⁵ / SF + 2¹⁴` |
| RH [%RH] | `125 · ticks / (2¹⁶−1) − 6` | `(value + 6)(2¹⁶−1) / 125` |
| T [°C] | `175 · ticks / (2¹⁶−1) − 45` | `(value + 45)(2¹⁶−1) / 175` |
| P [hPa] | `ticks` | `value` (tick == hPa) |

**Data framing:** all words are 16-bit, MSB first, each followed by a CRC-8 byte
(poly `0x31`, init `0xFF`, no reflection, final XOR `0x00`). Command arguments
written to the sensor must include a valid CRC; the library adds it for you.

The `read_measurement` frame is 6 words in this order: **gas concentration,
temperature, relative humidity, pressure, status, scale factor.**

---

## Notes & Gotchas

- **Configure compensation before starting a measurement.** RH/T/P set the
  baseline for the H₂ calculation.
- **`readMeasurement()` returns `STC42A_ERR_NO_DATA` until a sample is ready.**
  In continuous mode at 1 Hz, poll and retry on `NO_DATA`, or pace your loop to the
  interval. This is normal for up to a few intervals. If it lasts longer, treat it
  as a fault: the sensor has probably reset, so configure compensation and start
  again (see `examples/STC42A_Continuous`).
- **First reading after power-up:** RH defaults to 0 %RH and P to 1013 hPa. For
  spec accuracy, configure compensation (and run an FRC in clean air after
  soldering) before trusting the H₂ value.
- **`softReset()` resets every general-call device on the bus** — use with care
  on shared buses; prefer power-cycling or sleep/wake for a single device.
- **5 V boards (Arduino Uno):** the STC42A bus runs at VDD (≤3.3 V typical) — use
  a level shifter and supply the sensor at 3.3 V.
- **This product is not a safety or emergency-stop device** (datasheet "Important
  Notices"). Do not use it where failure could cause injury.

---

## License

MIT. The STC42A and SHT41A-AD1B are products of Sensirion AG; this is an
independent, unofficial library.
