# Pico Common Sensors Lib
#### Author: Mohamed Debbagh
#### Version: v0.2.0 — see [CHANGES.md](CHANGES.md)

Header-only C++ drivers for common off-the-shelf sensors (the kind usually sold for Arduino) on the
**Raspberry Pi Pico / Pico W / Pico 2 / Pico 2 W**, with one consistent, non-blocking API.

Every sensor works the same way: call `read()` from your main loop and it never stops your program
to wait for a conversion. Failed readings are reported as `NAN`, never as silently stale values.

---

## Supported sensors

| Sensor | Measures | Interface | Class | Header | Data keys |
|---|---|---|---|---|---|
| Sensirion SHT35 | Temperature, humidity | I2C (0x44) | `SHT35` | `SHT35_i2c.h` | `temperature_c`, `humidity_pct` |
| SenseAir K30 | CO2 | I2C (0x68) | `K30` | `k30_i2c.h` | `co2_ppm` |
| Atlas Scientific EZO-O2 | Oxygen | I2C (0x6C) | `O2EZO` | `o2ezo_i2c.h` | `o2_pct` |
| Maxim DS18B20 | Temperature | 1-Wire | `DS18B20_onewire` | `DS18B20_onewire.h` | `temperature_c` |
| DFRobot A02YYUW | Distance | UART (9600) | `DFR_A02YYUW_Ultrasonic` | `DFRobot_A02YYUW_Uart.h` | `distance_mm` |
| Any analog sensor | Anything you map | ADC | `AnalogSensor` | `AnalogSensor.h` | Defined by your mapping function |
| DFRobot Gravity pH (v2) | pH | ADC (via `AnalogSensor`) | `DFR_PH_Analog` | `DFRobot_PH_Analog.h` | Your choice, e.g. `ph` |
| DFRobot Gravity EC | Conductivity (mS/cm) | ADC (via `AnalogSensor`) | `DFR_EC_Analog` | `DFRobot_EC_Analog.h` | Your choice, e.g. `ec_ms_cm` |

Plus `bangbangController` (on/off control with hysteresis and a fail-safe), `DFR_CalibrationManager`
(guided pH/EC calibration) and helpers for JSON and serial commands.

---

## Installation

```bash
git clone git@github.com:mohas95/pico_common_sensors_lib.git
```

In your project's `CMakeLists.txt`:

```cmake
add_subdirectory(<path to library>/pico_common_sensors_lib)
target_link_libraries(my_project pico_common_sensors_lib)
```

Then include everything with one header:

```cpp
#include "pico_common_sensors.h"
```

Requires Pico SDK 2.0 or newer and C++17.

---

## Quick start

```cpp
#include <cstdio>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "pico_common_sensors.h"

int main() {
    stdio_init_all();

    // You set up the bus; the library drives the sensors.
    i2c_init(i2c0, 100 * 1000);
    gpio_set_function(0, GPIO_FUNC_I2C);   // SDA
    gpio_set_function(1, GPIO_FUNC_I2C);   // SCL

    SHT35 sht(i2c0);
    DS18B20_onewire water(15);
    AnalogSensor light(26, [](float v) -> SensorData { return {{"light_mv", v * 1000.0f}}; });

    Sensor *sensors[] = {&sht, &water, &light};
    for (Sensor *s : sensors) s->init();

    SensorData all;
    while (true) {
        for (Sensor *s : sensors) {
            if (s->read()) mergeData(all, s->getData());   // true when a measurement finished
        }
        // ... publish make_json_payload(all) every few seconds ...
        sleep_ms(1);
    }
}
```

Example output from `make_json_payload(all)`:

```json
{"humidity_pct": 48.21, "light_mv": 812.40, "temperature_c": 21.37}
```

---

## Core concepts

### The read cycle

All sensors share the same contract (defined in `Sensor.h`):

1. **`init()`**: call once, after the bus or pins are set up.
2. **`read()`**: call as often as you like from your main loop. It returns immediately.
   - It returns **`true`** when a measurement has just **finished**, whether it succeeded or failed.
   - It returns **`false`** the rest of the time: nothing new, or a conversion still running.
3. After `read()` returns `true`, check **`ok()`**:
   - `ok() == true`: `getData()` holds fresh values.
   - `ok() == false`: every value in `getData()` is `NAN`.

I2C and 1-Wire sensors send their command, return straight away, and collect the result on a later
`read()` once the conversion time has passed. Your loop never waits.

### Failures and stale data

Use these to decide whether a value can be trusted:

```cpp
if (!k30.ok())             { /* last measurement failed */ }
if (k30.isStale(5000))     { /* no successful reading in the last 5 s */ }
k30.consecutiveFailures(); // failed measurements in a row (0 after any success)
```

**Never drive an actuator from a value without checking it.** For example, pass `NAN` to
`bangbangController::update()` when the sensor is stale, and the output switches off.

### Timing parameters

Most constructors take:

- `sample_rate_ms`: how often a new measurement starts (default 1000 ms; 500 ms for `AnalogSensor`).
- `read_delay_ms`: how long the sensor needs between the request and the result. The defaults
  follow each datasheet, so you rarely need to change them.

`sample_rate_ms` must be longer than `read_delay_ms`.

---

## API reference

### `Sensor` (base class, `Sensor.h`)

```cpp
using SensorData = std::map<std::string, float>;
```

| Member | Description |
|---|---|
| `virtual void init()` | Prepare the sensor. Call once. |
| `virtual bool read()` | Non-blocking step. `true` when a measurement finished (check `ok()`). |
| `const SensorData& getData() const` | Latest values by key. Keys exist from construction (as `NAN`). |
| `bool ok() const` | Whether the last finished measurement succeeded. |
| `uint64_t lastUpdateUs() const` | `time_us_64()` of the last successful measurement (0 = never). |
| `bool isStale(uint32_t max_age_ms) const` | `true` if there's been no success within `max_age_ms`. |
| `uint32_t consecutiveFailures() const` | Failures since the last success. |

I2C and 1-Wire sensors also inherit from **`PollingSensor`**:

| Member | Description |
|---|---|
| `void setSampleRateMs(uint32_t ms)` | Change how often a measurement starts. |
| `void setRetryPolicy(uint8_t max_retries, uint32_t retry_delay_ms)` | How many times a "busy" sensor is retried per measurement (default 3, 50 ms apart). |

To write your own sensor, derive from `Sensor` (or from `PollingSensor` for request → wait → collect
devices, implementing `startMeasurement()` and `collectMeasurement()`). Use `declareKey()`,
`setValue()`, `markSuccess()` and `markFailure()` to report results. Call `retryLater()` before returning
`false` when the sensor is only temporarily busy.

---

### `SHT35` — temperature and humidity (I2C)

```cpp
SHT35(i2c_inst_t* bus, uint8_t addr = 0x44, uint32_t read_delay_ms = 20, uint32_t sample_rate_ms = 1000);
```

| Member | Description |
|---|---|
| `float temperature() const` | °C, or `NAN` after a failure. |
| `float humidity() const` | %RH, or `NAN` after a failure. |
| `static uint8_t crc8(const uint8_t*, size_t)` | Sensirion CRC-8. |
| Keys | `SHT35::KEY_TEMPERATURE` = `"temperature_c"`, `SHT35::KEY_HUMIDITY` = `"humidity_pct"` |

Single-shot, high-repeatability mode. Both values are CRC-checked. If the result isn't ready yet
(the sensor NACKs the read), it's retried.
Use address `0x45` if the sensor's ADDR pin is tied high.

### `K30` — CO2 (I2C)

```cpp
K30(i2c_inst_t* bus, uint8_t addr = 0x68, uint32_t read_delay_ms = 20, uint32_t sample_rate_ms = 1000);
```

| Member | Description |
|---|---|
| `float co2() const` | ppm, or `NAN` after a failure. |
| `static Decode decode(const uint8_t d[4], float& co2)` | Decode a raw response: `Ok`, `Incomplete`, `BadChecksum` or `BadStatus`. |
| Key | `K30::KEY_CO2` = `"co2_ppm"` |

Follows SenseAir's *I2C communication guide (K20/K21/K22/K30)* and CO2Meter's app note AN102:

- **Request:** `0x22 0x00 0x08 0x2A` (ReadRAM, 2 bytes from address 0x08).
- **Response:** `[status, MSB, LSB, checksum]`.
  - Status `0x21` means complete; `0x20` means not finished yet (retried).
  - The value is a **signed** 16-bit ppm.
  - The checksum is the low byte of the sum of the first three bytes.
- **Busy sensor:** the K30 may NACK while it's measuring. That's normal, so the request or read is retried
  up to 3 times, 50 ms apart, without blocking. Only then is a failure reported.
- **Clock stretching:** the sensor can hold the clock for up to 120 ms, so K30 transfers use a 150 ms timeout.
- **Bus speed:** run the bus at **100 kHz or less** (`i2c_init(bus, 100 * 1000)`).
- **Power:** the K30 draws **300+ mA peaks** while sampling, so give it a supply that can deliver that.
  An underpowered sensor gives erratic readings.
- **Warm-up:** readings need time to settle after power-on.

### `O2EZO` — oxygen (Atlas Scientific EZO-O2, I2C mode)

```cpp
O2EZO(i2c_inst_t* bus, uint8_t addr = 0x6C, uint32_t read_delay_ms = 900, uint32_t sample_rate_ms = 1000);
```

| Member | Description |
|---|---|
| `float o2() const` | % O2, or `NAN` after a failure. |
| `static bool decode(const uint8_t* resp, int n, float& o2, uint8_t* status = nullptr)` | Decode a raw response. |
| Key | `O2EZO::KEY_O2` = `"o2_pct"` |

The circuit must be in I2C mode. Status 254 (still processing) is retried. Status 2 (syntax error) and
255 (no data) are reported as failures.

### `DS18B20_onewire` — temperature (1-Wire)

```cpp
DS18B20_onewire(uint8_t pin, uint32_t read_delay_ms = 750, uint32_t sample_rate_ms = 1000);
```

| Member | Description |
|---|---|
| `float temp_c() const` | °C, or `NAN` after a failure. |
| `static bool decode(const uint8_t scratchpad[9], float& t)` | Verify CRC and decode. |
| `static uint8_t crc8(const uint8_t*, size_t)` | Dallas/Maxim CRC-8 (from `OneWireSensor`). |
| Key | `DS18B20_onewire::KEY_TEMPERATURE` = `"temperature_c"` |

- **One sensor per pin** (uses Skip ROM).
- Add a **4.7 kΩ pull-up** from the data line to 3.3 V. The Pico's internal pull-up is enabled as a
  fallback but is too weak for long cables.
- `init()` configures the pin itself.
- Each bit is sent with interrupts briefly disabled (≤ 70 µs), so it's reliable next to Wi-Fi.
- The 85 °C power-on value and CRC errors are reported as failures.

### `DFR_A02YYUW_Ultrasonic` — distance (UART)

```cpp
DFR_A02YYUW_Ultrasonic(uart_inst_t* uart, uint32_t timeout_ms = 1000, uint32_t sample_rate_ms = 1000);
```

| Member | Description |
|---|---|
| `float distance_mm() const` | mm, or `NAN` after a failure. |
| `bool processByte(uint8_t b, uint64_t now_us)` | Feed one byte to the frame parser (for custom transports or tests). |
| Key | `DFR_A02YYUW_Ultrasonic::KEY_DISTANCE` = `"distance_mm"` |

Set up the UART before `init()`:

```cpp
uart_init(uart1, 9600);
gpio_set_function(4, GPIO_FUNC_UART);   // TX
gpio_set_function(5, GPIO_FUNC_UART);   // RX
```

The sensor streams frames continuously. `read()` parses whatever has arrived without waiting and reports
the latest valid distance once per `sample_rate_ms`. If no valid frame arrives for `timeout_ms`, it
reports a failure.

### `AnalogSensor` — any analog sensor (ADC)

```cpp
using MapFn = std::function<SensorData(float voltage_v)>;
AnalogSensor(uint8_t pin, MapFn mapFn, float vref = 3.3f, uint32_t sample_rate_ms = 500, uint8_t samples = 16);
```

| Member | Description |
|---|---|
| `float voltage() const` | Averaged voltage from the last read (V). |
| `float raw() const` | Averaged raw ADC value (0–4095). |
| `uint8_t pin() const`, `uint8_t channel() const` | The pin and its ADC channel. |

- `pin`: an ADC GPIO (26–29 on Pico / Pico 2, 40–47 on RP2350B boards). The channel is worked out for you.
- `mapFn` converts the averaged voltage into the values to publish. It runs on every reading.
- `samples`: ADC conversions averaged per reading. The Pico's ADC is noisy, so 16 gives much steadier pH/EC.
- `init()` calls `adc_init()` once for all sensors.

The v0.1 constructor `AnalogSensor(adc_channel, pin, mapFn, ...)` still compiles, but is deprecated.

### `DFR_PH_Analog` — pH conversion and calibration

```cpp
DFR_PH_Analog(bool clear_cal = false,
              float acid_low_thresh = 1720, float acid_high_thresh = 2210,
              float neutral_low_thresh = 1200, float neutral_high_thresh = 1678,
              const char* label = "PH", uint8_t slot = 0);
```

| Member | Description |
|---|---|
| `void begin()` | Load the stored calibration (or defaults). Call after `stdio_init_all()`. |
| `float readPH(float voltage_mv, float temperature_c = 25)` | Convert a probe voltage to pH, temperature-compensated. |
| `bool calibrate(float voltage_mv, float temperature_c = 25)` | Store a pH 7 or pH 4 point, recognised by voltage. |
| `bool clearCalibration()` | Erase the stored calibration and return to defaults. |
| `float neutralVoltage()`, `acidVoltage()`, `phValue()` | Calibration points (mV) and last result. |
| `uint8_t slot()`, `uint32_t flashOffset()` | Where the calibration is stored. |

- The `*_thresh` values are the voltage windows (mV) used to recognise each buffer.
- `clear_cal = true` erases the stored calibration in `begin()`.
- Give each pH probe its own `slot` (0–3).

### `DFR_EC_Analog` — conductivity conversion and calibration

```cpp
DFR_EC_Analog(bool clear_cal = false, const char* label = "EC", uint8_t slot = 0);
```

| Member | Description |
|---|---|
| `void begin()` | Load the stored calibration (or defaults). |
| `float readEC(float voltage_mv, float temperature_c = 25)` | EC in **mS/cm**, compensated to 25 °C. |
| `bool calibrate(float voltage_mv, float temperature_c = 25)` | Store K for a 1.413 or 12.88 mS/cm buffer, recognised by voltage. |
| `bool clearCalibration()` | Erase the stored calibration. |
| `float kLow()`, `kHigh()`, `ecValue()` | Calibration constants and last result. |
| `static constexpr float RES2 = 820, ECREF = 200` | Board constants. |

Give each EC probe its own `slot` (0–3).

### `DFR_CalibrationManager` — guided calibration

```cpp
DFR_CalibrationManager(DFR_AnalogSensor& sensor, float stable_thresh_mv = 10,
                       uint16_t stable_samples_req = 20, uint32_t timeout_ms = 30000);
```

| Member | Description |
|---|---|
| `bool handleCommand(const char* cmd, const char* word = "calibration")` | Starts calibration if `cmd == word`. Returns whether it matched. |
| `void start()`, `void cancel()` | Start or abort manually. |
| `void task(float voltage_mv, float temperature_c = 25)` | Feed each new reading. Calls `calibrate()` once the voltage is stable. |
| `bool isCalibrating()`, `State state()`, `Result lastResult()`, `uint16_t stableCount()` | Progress and outcome (`Success`, `Rejected`, `Timeout`, `Cancelled`). |

Calibration succeeds once the voltage changes by less than `stable_thresh_mv` for `stable_samples_req`
readings in a row. With `AnalogSensor`'s default 500 ms rate, that's 10 s. It gives up after `timeout_ms`.

### `bangbangController` — on/off control with fail-safe

```cpp
bangbangController(float setpoint, float hysteresis, float min_val, float max_val);
```

| Member | Description |
|---|---|
| `bool update(float value)` | Returns the new output (`true` = on). |
| `bool inFault() const` | `true` if the last `update()` got an invalid reading and forced the output off. |
| `bool handleCommand(const char* line)` | Apply `"setpoint 1000"`, `"hysteresis 50"`, `"min 0"` or `"max 5000"`. |
| `void pollSerial()` | Read one line from stdio and apply it (non-blocking). |
| getters / setters | `get/setSetpoint`, `get/setHysteresis`, `getMinVal`/`setMinVal`, `getMaxVal`/`setMaxVal`, `getState()`. |

How `update()` decides:

- The output turns **on** below `setpoint − hysteresis` and **off** above `setpoint + hysteresis`. In between, it keeps its state.
- **Fail-safe:** a `NAN` value, or one outside `[min_val, max_val]`, forces the output **off**.

### Helpers (`SensorUtils.h`)

| Function / class | Description |
|---|---|
| `void mergeData(SensorData& dst, const SensorData& src)` | Copy every value from `src` into `dst`. |
| `std::string make_json_payload(const SensorData&, int decimals = 2)` | JSON object. `NAN` becomes `null`. |
| `SerialCommandReader::poll()` | Non-blocking stdio line reader. Returns the line once Enter is pressed, otherwise `nullptr`. |

---

## Calibration procedure (pH and EC)

1. Upload `pcs_example_ph`, `pcs_example_ec` or `pcs_example_nutrient_tank` and open the USB serial console.
2. Rinse the probe and place it in a buffer:
   - pH: **pH 7** or **pH 4**.
   - EC: **1.413 mS/cm** or **12.88 mS/cm**.
3. Type `calibration` (or `calph` / `calec` in the nutrient-tank example) and press Enter.
4. Wait for "stable at … mV" and "calibration saved" (about 10–30 s).
5. Repeat with the second buffer. Calibrations survive reboots and firmware updates.

### Flash usage

Calibrations are stored in 4 KB sectors counted from the **end** of flash:

| Sectors from end | Used by |
|---|---|
| 1–16 (last 64 KB) | Reserved for `pico_captive_connect` |
| 17, 19, 21, 23 | `DFR_PH_Analog` slots 0–3 |
| 18, 20, 22, 24 | `DFR_EC_Analog` slots 0–3 |

Keep your program and any other storage below the last 96 KB of flash. If core 1 is running, call
`flash_safe_execute_core_init()` on it, or calibration saves will fail.

---

## Temperature compensation (pH and EC)

pH and EC readings depend on the water temperature. `readPH()`, `readEC()`, `ec.calibrate()` and
`DFR_CalibrationManager::task()` all take a `temperature_c` argument. It **defaults to 25 °C, which
means no compensation**, so pass in a real measurement, usually from a DS18B20 in the same water.

| | Effect of temperature | What the library does |
|---|---|---|
| EC | About 1.85 % per °C, so a 5 °C difference is about 9 % | Reports the 25 °C-equivalent EC, and corrects the buffer value during calibration |
| pH | Small near pH 7, growing towards pH 4 and 10 | Scales the slope by 298.15 / (T + 273.15), pivoting around pH 7 |

```cpp
DS18B20_onewire water_temp(15);
DFR_PH_Analog ph;
DFR_EC_Analog ec;
DFR_CalibrationManager ec_cal(ec);

// Never pass NAN: if the temperature probe fails, fall back to 25 C so pH/EC keep working.
static float water_c() {
    return (water_temp.ok() && !water_temp.isStale(5000)) ? water_temp.temp_c() : 25.0f;
}

AnalogSensor ph_in(27, [](float v) -> SensorData {
    const float mv = v * 1000.0f;
    return {{"ph", ph.readPH(mv, water_c())}, {"ph_voltage_mv", mv}};
});
AnalogSensor ec_in(28, [](float v) -> SensorData {
    const float mv = v * 1000.0f;
    return {{"ec_ms_cm", ec.readEC(mv, water_c())}, {"ec_voltage_mv", mv}};
});

// main loop: read the temperature first, then the probes
if (water_temp.read()) { /* ... */ }
if (ec_in.read()) ec_cal.task(ec_in.voltage() * 1000.0f, water_c());
```

Why the fallback matters: passing `NAN` as the temperature makes the pH and EC results `NAN` too, so one
failed probe would take out all three readings. The full version is in `src/NUTRIENT_TANK_TEST.cpp`. It
also reports `compensation_temp_c` and a `temp_fallback` flag, so you can see when 25 °C was used.

---

## Using with pico_captive_connect (MQTT)

```cpp
#include "pico_captive_connect.h"
#include "pico_common_sensors.h"

SensorData all;
// in the main loop, after net_task() and the sensor reads:
if (mqtt_is_connected() && time_to_publish) {
    std::string json = make_json_payload(all);
    publish_mqtt("greenhouse/sensors", json.c_str(), json.size());
}
```

The 1-Wire timing is protected against the Wi-Fi interrupts, and both libraries' flash areas are
separate.

---

## Examples

Building this repo on its own builds each example as a separate `.uf2` in `build/`:

| Program | Source | What it shows |
|---|---|---|
| `pcs_example_greenhouse` | `src/main.cpp` | SHT35 + K30 + EZO-O2 + analog PAR, CO2 valve with fail-safe control |
| `pcs_example_ds18b20` | `src/onewire.cpp` | DS18B20 on GPIO 1 |
| `pcs_example_ph` | `src/DFROBOT_PH_TEST.cpp` | pH probe on GPIO 27 with serial calibration |
| `pcs_example_ec` | `src/DFROBOT_EC_TEST.cpp` | EC probe on GPIO 28 with serial calibration |
| `pcs_example_ultrasonic` | `src/DFROBOT_ULTRASONIC_TEST.cpp` | A02YYUW on UART1 (GPIO 4/5) |
| `pcs_example_nutrient_tank` | `src/NUTRIENT_TANK_TEST.cpp` | pH + EC with DS18B20 temperature compensation; `calph` / `calec` / `cancel` commands |

```bash
mkdir build && cd build
cmake ..                       # or: cmake -DPICO_BOARD=pico_w ..
make -j$(nproc)
```

---

## Tests

Host-side unit tests run on a PC against a fake Pico hardware layer, with no board needed. They cover:

- the read cycle, timing and busy-sensor retries
- CRCs and response decoding (including K30 status, checksum and signed values)
- the ultrasonic parser
- pH/EC maths, calibration storage and slots
- the calibration manager
- the controller's fail-safe
- JSON output

```bash
cd tests/host
g++ -std=c++17 -Wall -Wextra -Wno-deprecated-declarations -fsanitize=address,undefined -Ifake -I../../include test_sensors.cpp -o test_sensors && ./test_sensors
```

---

## Project structure

```
pico_common_sensors_lib/
├── include/
│   ├── pico_common_sensors.h        # Include-everything header + version
│   ├── Sensor.h                     # Sensor and PollingSensor base classes
│   ├── SensorUtils.h                # JSON, mergeData, SerialCommandReader
│   ├── i2cSensor.h                  # I2C base (timeouts)
│   ├── onewireSensor.h              # 1-Wire base (protected timing, CRC)
│   ├── SHT35_i2c.h, k30_i2c.h, o2ezo_i2c.h
│   ├── DS18B20_onewire.h
│   ├── DFRobot_A02YYUW_Uart.h
│   ├── AnalogSensor.h
│   ├── DFRobot_AnalogSensor.h       # Interface for calibratable probes
│   ├── DFRobot_PH_Analog.h, DFRobot_EC_Analog.h
│   ├── DFRobot_CalibrationManager.h
│   ├── CalibrationStore.h           # Flash storage helper
│   └── bangbangController.h
├── src/                             # Example programs
├── tests/host/                      # PC unit tests
├── CMakeLists.txt
├── CHANGES.md
└── README.md
```
