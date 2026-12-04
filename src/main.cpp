// Example: greenhouse environment — SHT35, K30 (CO2), EZO-O2 and an analog PAR
// sensor, with a CO2 injection valve driven by a fail-safe bang-bang controller.
//
// Serial commands (USB): "setpoint 1000", "hysteresis 100", "min 0", "max 10000"

#include <cstdio>

#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "pico_common_sensors.h"

constexpr uint VALVE_PIN = 2;
constexpr uint I2C0_SDA_PIN = 0;
constexpr uint I2C0_SCL_PIN = 1;
constexpr uint I2C1_SDA_PIN = 6;
constexpr uint I2C1_SCL_PIN = 7;
constexpr uint8_t PAR_PIN = 26;

constexpr uint32_t CO2_MAX_AGE_MS = 5000;   // older CO2 data counts as a sensor fault

static void valve_set(bool on) { gpio_put(VALVE_PIN, on); }

int main() {
    stdio_init_all();

    i2c_init(i2c0, 100 * 1000);
    i2c_init(i2c1, 100 * 1000);
    gpio_set_function(I2C0_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C0_SCL_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C1_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C1_SCL_PIN, GPIO_FUNC_I2C);

    gpio_init(VALVE_PIN);
    gpio_set_dir(VALVE_PIN, GPIO_OUT);
    valve_set(false);

    AnalogSensor par(PAR_PIN, [](float v) -> SensorData { return {{"par", v * 1000.0f}}; });
    SHT35 sht(i2c0, 0x44);
    K30 k30(i2c1, 0x68);
    O2EZO o2(i2c1, 0x6C);

    // setpoint 0 ppm (valve stays off until you set one), hysteresis 100 ppm,
    // valid CO2 range 0..10000 ppm.
    bangbangController co2_control(0.0f, 100.0f, 0.0f, 10000.0f);
    SerialCommandReader console;

    Sensor *sensors[] = {&par, &sht, &k30, &o2};
    for (Sensor *s : sensors) s->init();

    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (const char *line = console.poll()) co2_control.handleSerialCommand(line);

        for (Sensor *s : sensors) {
            if (s->read()) mergeData(all, s->getData());
        }

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();

            // Fail-safe: a failed or stale CO2 reading is passed as NAN,
            // which forces the valve OFF.
            const float co2 = k30.isStale(CO2_MAX_AGE_MS) ? NAN : k30.co2();
            valve_set(co2_control.update(co2));

            all["setpoint_ppm"] = co2_control.getSetpoint();
            all["hysteresis_ppm"] = co2_control.getHysteresis();
            all["valve_state"] = co2_control.getState() ? 1.0f : 0.0f;
            all["co2_fault"] = co2_control.inFault() ? 1.0f : 0.0f;

            printf("%s\n", make_json_payload(all).c_str());
        }

        sleep_ms(1);
    }
}
