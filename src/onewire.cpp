// Example: DS18B20 temperature probe on GPIO 1 (4.7 kOhm pull-up to 3.3 V).

#include <cstdio>

#include "pico/stdlib.h"
#include "pico_common_sensors.h"

constexpr uint8_t ONEWIRE_PIN = 1;

int main() {
    stdio_init_all();

    DS18B20_onewire probe(ONEWIRE_PIN);
    probe.init();

    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (probe.read()) mergeData(all, probe.getData());

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();
            printf("%s\n", make_json_payload(all).c_str());
        }
        sleep_ms(1);
    }
}
