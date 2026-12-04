// Example: DFRobot pH probe on GPIO 27, with calibration over USB serial.
// Put the probe in pH 7 or pH 4 buffer and type "calibration".

#include <cstdio>

#include "pico/stdlib.h"
#include "pico_common_sensors.h"

constexpr uint8_t PH_PIN = 27;

DFR_PH_Analog ph_converter;
DFR_CalibrationManager ph_cal(ph_converter);

int main() {
    stdio_init_all();
    sleep_ms(1000);                     // give the USB console time to connect

    ph_converter.begin();

    AnalogSensor ph_sensor(PH_PIN, [](float v) -> SensorData {
        const float mv = v * 1000.0f;
        return {{"ph", ph_converter.readPH(mv)}, {"ph_voltage_mv", mv}};
    });
    ph_sensor.init();

    SerialCommandReader console;
    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (const char *cmd = console.poll()) {
            printf("Command received: %s\n", cmd);
            ph_cal.handleCommand(cmd);
        }

        if (ph_sensor.read()) {
            mergeData(all, ph_sensor.getData());
            ph_cal.task(ph_sensor.voltage() * 1000.0f);
        }

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();
            printf("%s\n", make_json_payload(all).c_str());
            if (ph_cal.isCalibrating()) {
                printf("Calibrating pH (%u/20 stable readings)\n", ph_cal.stableCount());
            }
        }
        sleep_ms(1);
    }
}
