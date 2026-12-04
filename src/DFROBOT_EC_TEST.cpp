// Example: DFRobot EC probe on GPIO 28, with calibration over USB serial.
// Put the probe in 1.413 or 12.88 mS/cm buffer and type "calibration".

#include <cstdio>

#include "pico/stdlib.h"
#include "pico_common_sensors.h"

constexpr uint8_t EC_PIN = 28;

DFR_EC_Analog ec_converter;
DFR_CalibrationManager ec_cal(ec_converter);

int main() {
    stdio_init_all();
    sleep_ms(1000);                     // give the USB console time to connect

    ec_converter.begin();

    AnalogSensor ec_sensor(EC_PIN, [](float v) -> SensorData {
        const float mv = v * 1000.0f;
        return {{"ec_ms_cm", ec_converter.readEC(mv)}, {"ec_voltage_mv", mv}};
    });
    ec_sensor.init();

    SerialCommandReader console;
    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (const char *cmd = console.poll()) {
            printf("Command received: %s\n", cmd);
            ec_cal.handleCommand(cmd);
        }

        if (ec_sensor.read()) {
            mergeData(all, ec_sensor.getData());
            ec_cal.task(ec_sensor.voltage() * 1000.0f);
        }

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();
            printf("%s\n", make_json_payload(all).c_str());
            if (ec_cal.isCalibrating()) {
                printf("Calibrating EC (%u/20 stable readings)\n", ec_cal.stableCount());
            }
        }
        sleep_ms(1);
    }
}
