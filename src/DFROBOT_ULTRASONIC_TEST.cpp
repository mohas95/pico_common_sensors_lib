// Example: DFRobot A02YYUW ultrasonic sensor on UART1 (TX GPIO 4, RX GPIO 5).

#include <cstdio>

#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "pico_common_sensors.h"

#define UART_ID uart1
constexpr uint UART_TX_PIN = 4;
constexpr uint UART_RX_PIN = 5;

int main() {
    stdio_init_all();

    uart_init(UART_ID, 9600);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);

    DFR_A02YYUW_Ultrasonic ultrasonic(UART_ID);
    ultrasonic.init();

    SensorData all;
    uint64_t last_log = time_us_64();

    while (true) {
        if (ultrasonic.read()) mergeData(all, ultrasonic.getData());

        if (time_us_64() - last_log > 1000000) {
            last_log = time_us_64();
            printf("%s\n", make_json_payload(all).c_str());
        }
        sleep_ms(1);
    }
}
