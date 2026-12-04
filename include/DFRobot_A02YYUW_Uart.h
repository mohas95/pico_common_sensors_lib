#pragma once
// DFRobot A02YYUW waterproof ultrasonic distance sensor (UART, 9600 8N1).
//
// The sensor streams 4-byte frames on its own: [0xFF, MSB, LSB, checksum],
// checksum = low byte of the sum of the first three. read() never waits: it
// parses whatever bytes have arrived and keeps the latest valid distance.
//
// Setup before init():
//   uart_init(uart1, 9600);
//   gpio_set_function(TX_PIN, GPIO_FUNC_UART);
//   gpio_set_function(RX_PIN, GPIO_FUNC_UART);

#include <cstdint>
#include <cstdio>

#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "Sensor.h"

class DFR_A02YYUW_Ultrasonic : public Sensor {
public:
    static constexpr const char *KEY_DISTANCE = "distance_mm";

    // timeout_ms: report a failure if no valid frame arrives for this long.
    // sample_rate_ms: how often read() reports a new value.
    DFR_A02YYUW_Ultrasonic(uart_inst_t *uart_id, uint32_t timeout_ms = 1000, uint32_t sample_rate_ms = 1000)
        : uart_id_(uart_id),
          timeout_us_((uint64_t)timeout_ms * 1000ULL),
          sample_rate_us_((uint64_t)sample_rate_ms * 1000ULL) {
        declareKey(KEY_DISTANCE);
    }

    void init() override {
        uart_set_format(uart_id_, 8, 1, UART_PARITY_NONE);
        uart_set_fifo_enabled(uart_id_, true);
        const uint64_t now = time_us_64();
        last_report_us_ = now;
        last_frame_us_ = now;           // timeout counts from init
        idx_ = 0;
        have_new_ = false;
    }

    bool read() override {
        const uint64_t now = time_us_64();

        // Drain what's in the FIFO (bounded so a noisy line can't stall the loop).
        for (int i = 0; i < 64 && uart_is_readable(uart_id_); i++) {
            processByte((uint8_t)uart_getc(uart_id_), now);
        }

        if (now - last_report_us_ < sample_rate_us_) return false;

        if (have_new_) {
            have_new_ = false;
            last_report_us_ = now;
            distance_mm_ = latest_mm_;
            setValue(KEY_DISTANCE, distance_mm_);
            markSuccess();
            return true;
        }
        if (now - last_frame_us_ > timeout_us_) {
            last_report_us_ = now;
            last_frame_us_ = now;       // report the failure once per timeout period
            distance_mm_ = NAN;
            markFailure();
            return true;
        }
        return false;
    }

    // Feed one received byte to the frame parser. Public so other transports
    // (or tests) can drive it. Returns true when a valid frame completed.
    bool processByte(uint8_t b, uint64_t now_us) {
        if (idx_ == 0 && b != HEADER_BYTE) return false;    // wait for a header
        frame_[idx_++] = b;
        if (idx_ < 4) return false;
        idx_ = 0;
        if ((uint8_t)(frame_[0] + frame_[1] + frame_[2]) != frame_[3]) return false;
        latest_mm_ = (float)(uint16_t)((frame_[1] << 8) | frame_[2]);
        last_frame_us_ = now_us;
        have_new_ = true;
        return true;
    }

    float distance_mm() const { return distance_mm_; }

    [[deprecated("use read()")]] bool query_uart() { return read(); }

private:
    static constexpr uint8_t HEADER_BYTE = 0xFF;

    uart_inst_t *uart_id_;
    uint64_t timeout_us_;
    uint64_t sample_rate_us_;

    uint8_t frame_[4] = {0};
    uint8_t idx_ = 0;
    bool have_new_ = false;
    float latest_mm_ = NAN;
    float distance_mm_ = NAN;
    uint64_t last_report_us_ = 0;
    uint64_t last_frame_us_ = 0;
};
