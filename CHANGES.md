# Changelog

All notable changes to this project are documented here.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project uses [Semantic Versioning](https://semver.org/) (`vMAJOR.MINOR.PATCH`).
While the version is `0.x`, minor releases may include breaking changes; they are listed under **Changed** with upgrade notes.

## [v0.2.0] — 2026-12-04

Reliability release: safer control, no more hangs on a bad bus, verified sensor data, and one common API for every sensor.

### Fixed
- **CO2 valve could stay open indefinitely.**
  - If the CO2 sensor failed, its reading became `NAN`. `bangbangController::update()` kept its previous state, so an open valve stayed open.
  - At startup, the CO2 value read as 0 before the first measurement, which turned the valve on.
  - `update()` now forces the output **off** for `NAN` or out-of-range readings. `min_val` / `max_val` now define the valid range.
  - The example also treats a CO2 reading older than 5 s as a fault.
- **Memory corruption when saving calibration.** pH/EC saves put a 4 KB buffer on the stack, which only has 4 KB in total, overflowing into core 1's stack. Saves now use a single 256-byte static page.
- **Multiple pH or EC probes overwrote each other's calibration.** Every instance used the same flash sector. Each probe now has its own `slot` (0–3).
- **Flash erased before `main()`.** `clear_cal = true` erased flash in the constructor, which runs before `main()` for global objects, and on every boot. Erasing now happens in `begin()`. `clearCalibration()` is also available.
- **I2C sensors read garbage on start-up.** `I2CSensor` left `read_ready_` and its timestamps uninitialised, so the first `read()` could skip the measurement request and read a response that was never asked for.
- **A stuck or disconnected I2C sensor froze the program.** Blocking I2C calls had no timeout. All transfers now time out (50 ms by default), and a write the sensor doesn't acknowledge counts as a failed measurement instead of being ignored.
- **DS18B20 corrupted readings:**
  - 1-Wire time slots now run with interrupts disabled (≤ 70 µs at a time) and use `busy_wait_us_32`, so Wi-Fi or other interrupts can't stretch the timing.
  - All 9 scratchpad bytes are read and the CRC is checked.
  - The 85 °C power-on value is rejected.
  - `init()` now sets up the GPIO itself and enables the internal pull-up as a fallback.
- **pH temperature compensation went the wrong way.** The slope was scaled by `(T+273.15)/298.15` instead of `298.15/(T+273.15)`. That error is about 0.1 pH at pH 4 and 35 °C.
- **Data integrity checks added:**
  - SHT35 CRC is now checked for both values.
  - EZO-O2 checks the status before using the payload and handles read errors.
- **K30 now follows SenseAir's I2C communication guide and app note AN102:**
  - The status byte must be `0x21` (ReadRAM complete). An incomplete reply (`0x20`) is retried.
  - The checksum is verified.
  - The CO2 value is decoded as **signed** 16-bit, as the guide specifies. It was unsigned.
  - A NACK while the sensor is busy is retried instead of being reported as a failure.
  - The transfer timeout is 150 ms, to allow the sensor's clock stretching (up to 120 ms).
- **The ultrasonic sensor blocked the main loop for up to 200 ms per reading.** `read()` now parses whatever bytes have arrived and returns immediately.
- **Shared serial buffer.** `bangbangController::pollSerial()` used a `static` buffer shared by every instance. Each instance now has its own.
- **Invalid JSON.** `make_json_payload()` printed `nan` for failed sensors. It now prints `null`.
- **Flash writes and core 1.** Flash writes now use `flash_safe_execute()`, which pauses core 1 safely when it's in use.
- **Constructor warnings.** Fixed the order of constructor initializers (`-Wreorder` warnings).

### Added
- **`Sensor` base class** shared by every sensor, so code can keep a list of sensors and read them in a loop:
  - `init()`, `read()`, `getData()` (returned by `const&`)
  - `ok()`, `isStale(ms)`, `lastUpdateUs()`, `consecutiveFailures()`
- **`PollingSensor`**: the shared request → wait → collect state machine behind the I2C and 1-Wire sensors.
  - Sensors can call `retryLater()` when they're only temporarily busy. The step is retried without blocking (`setRetryPolicy()`, default 3 retries 50 ms apart).
  - Used by K30 (busy NACK, incomplete status), SHT35 (result not ready) and EZO-O2 (status 254, "still processing").
- **Consistent error handling**: on any failure, `read()` returns `true`, `ok()` is `false`, and every value becomes `NAN`.
- `pico_common_sensors.h`: one header that includes everything, plus version macros.
- `SensorUtils.h`:
  - `make_json_payload()`
  - `mergeData()`
  - `SerialCommandReader`, a non-blocking line reader that replaces the copies in each example
- `AnalogSensor`:
  - averages several ADC samples per reading (16 by default)
  - derives the ADC channel from the pin, so it works on RP2350B boards too
  - calls `adc_init()` itself
  - new accessors `raw()` and `voltage()`
- `DFR_CalibrationManager`:
  - `cancel()`, `state()`, `lastResult()`, `stableCount()`
  - `handleCommand()` returns whether it recognised the command and accepts a custom command word
  - NaN readings are ignored
- `bangbangController`: `inFault()`, `handleCommand()` (returns `bool`), `getMinVal()` / `getMaxVal()`.
- pH/EC: `phValue()` / `ecValue()`, `slot()`, `flashOffset()`.
- Data-key constants on each sensor (e.g. `SHT35::KEY_TEMPERATURE`).
- Static decode helpers for testing (`K30::decode` returning `K30::Decode`, `O2EZO::decode`, `DS18B20_onewire::decode`, the CRC functions, and the ultrasonic `processByte`).
- Host-side unit tests in `tests/host`, with a fake Pico hardware layer.
- New example `pcs_example_nutrient_tank`: pH + EC with DS18B20 temperature compensation, a 25 °C fallback when the temperature probe fails, and `calph` / `calec` / `cancel` serial commands.
- README section on temperature compensation.
- All six examples build as separate programs (`pcs_example_*.uf2`).

### Changed
- **Upgrade note — data keys** now use one style (`snake_case` plus unit, no symbols). Dashboards or MQTT consumers need updating:

  | Sensor | v0.1 key | v0.2 key |
  |---|---|---|
  | SHT35 | `temperature_C` | `temperature_c` |
  | SHT35 | `humidity_%` | `humidity_pct` |
  | DS18B20 | `temp_c` | `temperature_c` |
  | EZO-O2 | `o2_%` | `o2_pct` |
  | K30 | `co2_ppm` | unchanged |
  | A02YYUW | `distance_mm` | unchanged |
  | EC example | `ec_ms/cm` | `ec_ms_cm` |

- **Upgrade note — protected API:**
  - The I2C and 1-Wire sensors no longer expose `query_read_cmd()` / `load_read_resp()`. Use `read()`. Subclasses now implement `startMeasurement()` / `collectMeasurement()`.
  - `I2CSensor::writeBytes()` / `readBytes()` are now protected and return `bool`.
- **Upgrade note — `AnalogSensor` constructor:** `AnalogSensor(pin, mapFn, vref, sample_rate_ms, samples)` replaces `AnalogSensor(adc_channel, pin, mapFn, ...)`. The old form still compiles with a deprecation warning, and reports if the channel didn't match the pin.
- **Upgrade note — calibration storage:** pH/EC slot 0 uses the same flash sectors and record format as v0.1, so existing calibrations still load. The global names `CalibrationData`, `ECCalibrationData` and `CalState`, and the macros `PH_FLASH_OFFSET`, `EC_FLASH_OFFSET`, `PH_MAGIC`, `EC_MAGIC`, `EC_RES2` and `EC_REF`, were removed. Use `DFR_EC_Analog::RES2` / `ECREF` if you need the constants.
- **Upgrade note — ultrasonic timing:** the `timeout_ms` parameter now means "report a failure if no valid frame arrives for this long". The default changed from 200 to 1000 ms.
- K30 default read delay raised from 10 ms to 20 ms, the processing time given in SenseAir's guide.
- `getData()` returns `const SensorData&` (an alias for `std::map<std::string, float>`) for every sensor. It was previously a copy for some sensors.
- CMake:
  - The library is now an `INTERFACE` library (it's header-only).
  - `PICO_BOARD` is only a default, so `-DPICO_BOARD=pico_w` works.
  - The SDK is only fetched and initialised when building this repo on its own, not when it's added with `add_subdirectory()`.
  - The library now links `pico_flash`.
- The examples use the new API and helpers. The unused `check_ezo_o2_output_mode()` helper was removed from `main.cpp`.

## [v0.1.0]

Initial version: AnalogSensor with mapping functions; DFRobot pH and EC with flash calibration and a calibration manager; SHT35, K30 and EZO-O2 over I2C; DS18B20 over 1-Wire; A02YYUW ultrasonic over UART; bang-bang controller.

[v0.2.0]: https://github.com/mohas95/pico_common_sensors_lib/compare/v0.1.0...v0.2.0
[v0.1.0]: https://github.com/mohas95/pico_common_sensors_lib/releases/tag/v0.1.0
