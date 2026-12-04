// Example: nutrient tank — DFRobot pH (GPIO 27) and EC (GPIO 28) probes with
// temperature compensation from a DS18B20 in the same water (GPIO 15).
//
// Serial commands (USB):
//   calph   start pH calibration  (probe in pH 7 or pH 4 buffer)
//   calec   start EC calibration  (probe in 1.413 or 12.88 mS/cm buffer)
//   cancel  stop any calibration in progress

#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "pico_common_sensors.h"

constexpr uint8_t PH_PIN = 27;
constexpr uint8_t EC_PIN = 28;
constexpr uint8_t WATER_TEMP_PIN = 15;

constexpr float FALLBACK_TEMP_C = 25.0f;     // used when the DS18B20 has failed
constexpr uint32_t TEMP_MAX_AGE_MS = 5000;   // older temperature data counts as failed

DS18B20_onewire water_temp(WATER_TEMP_PIN);
DFR_PH_Analog ph;
DFR_EC_Analog ec;
DFR_CalibrationManager ph_cal(ph);
DFR_CalibrationManager ec_cal(ec);

// Temperature used for compensation. Never NAN: falls back to 25 C so a failed
// temperature probe doesn't also wipe out the pH and EC readings.
static float water_c() {
    if (water_temp.ok() && !water_temp.isStale(TEMP_MAX_AGE_MS)) return water_temp.temp_c();
    return FALLBACK_TEMP_C;
}

int main() {
    stdio_init_all();
    sleep_ms(1000);                     // give the USB console time to connect

    ph.begin();
    ec.begin();

    AnalogSensor ph_in(PH_PIN, [](float v) -> SensorData {
        const float mv = v * 1000.0f;
        return {{"ph", ph.readPH(mv, water_c())}, {"ph_voltage_mv", mv}};
    });
    AnalogSensor ec_in(EC_PIN, [](float v) -> SensorData {
        const float mv = v * 1000.0f;
        return {{"ec_ms_cm", ec.readEC(mv, water_c())}, {"ec_voltage_mv", mv}};
    });

    water_temp.init();
    ph_in.init();
    ec_in.init();

    SerialCommandReader console;
    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (const char *cmd = console.poll()) {
            if (strcmp(cmd, "cancel") == 0) {
                ph_cal.cancel();
                ec_cal.cancel();
            } else if (!ph_cal.handleCommand(cmd, "calph") && !ec_cal.handleCommand(cmd, "calec")) {
                printf("Unknown command: %s (use calph, calec or cancel)\n", cmd);
            }
        }

        // Read the temperature first so pH/EC use the newest value.
        if (water_temp.read()) mergeData(all, water_temp.getData());

        if (ph_in.read()) {
            mergeData(all, ph_in.getData());
            ph_cal.task(ph_in.voltage() * 1000.0f, water_c());
        }
        if (ec_in.read()) {
            mergeData(all, ec_in.getData());
            ec_cal.task(ec_in.voltage() * 1000.0f, water_c());
        }

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();
            all["compensation_temp_c"] = water_c();
            all["temp_fallback"] = (water_temp.ok() && !water_temp.isStale(TEMP_MAX_AGE_MS)) ? 0.0f : 1.0f;
            printf("%s\n", make_json_payload(all).c_str());

            if (ph_cal.isCalibrating()) printf("Calibrating pH (%u/20 stable readings)\n", ph_cal.stableCount());
            if (ec_cal.isCalibrating()) printf("Calibrating EC (%u/20 stable readings)\n", ec_cal.stableCount());
        }
        sleep_ms(1);
    }
}
