#pragma once
// Base class for bit-banged 1-Wire sensors.
//
// 1-Wire needs microsecond-accurate timing. Each time slot runs with
// interrupts disabled (at most ~70 us at a time) so that background work —
// for example the Wi-Fi driver's interrupts — can't stretch a slot and corrupt
// the data. Waits use busy_wait (safe with interrupts off), not sleep_us.
//
// Wiring: data line needs a pull-up resistor (4.7 kOhm to 3.3 V recommended).
// The Pico's internal pull-up is enabled as a fallback but is too weak for long cables.

#include <cstdint>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "Sensor.h"

class OneWireSensor : public PollingSensor {
public:
    OneWireSensor(uint8_t ow_pin, uint32_t read_delay_ms, uint32_t sample_rate_ms)
        : PollingSensor(read_delay_ms, sample_rate_ms), ow_pin_(ow_pin) {}

    uint8_t pin() const { return ow_pin_; }

    // Dallas/Maxim CRC-8 (polynomial x^8 + x^5 + x^4 + 1, reflected 0x8C).
    static uint8_t crc8(const uint8_t *data, size_t len) {
        uint8_t crc = 0;
        for (size_t i = 0; i < len; i++) {
            uint8_t b = data[i];
            for (int j = 0; j < 8; j++) {
                const uint8_t mix = (crc ^ b) & 0x01;
                crc >>= 1;
                if (mix) crc ^= 0x8C;
                b >>= 1;
            }
        }
        return crc;
    }

protected:
    const uint8_t ow_pin_;

    // Set up the pin: SIO function, input (released), output latch low, pull-up on.
    void ow_begin_() {
        gpio_init(ow_pin_);
        gpio_pull_up(ow_pin_);
        gpio_put(ow_pin_, 0);           // when switched to output it drives low
        gpio_set_dir(ow_pin_, GPIO_IN);
    }

    void ow_drive_low_() { gpio_set_dir(ow_pin_, GPIO_OUT); }
    void ow_release_() { gpio_set_dir(ow_pin_, GPIO_IN); }
    bool ow_read_pin_() { return gpio_get(ow_pin_); }

    // Reset pulse + presence detect. Returns true if a device answered.
    bool ow_reset_() {
        ow_drive_low_();
        busy_wait_us_32(480);           // may be stretched by interrupts: harmless

        const uint32_t irq = save_and_disable_interrupts();
        ow_release_();
        busy_wait_us_32(70);
        const bool presence = !ow_read_pin_();
        restore_interrupts(irq);

        busy_wait_us_32(410);
        return presence;
    }

    void ow_write_bit_(bool bit) {
        const uint32_t irq = save_and_disable_interrupts();
        ow_drive_low_();
        if (bit) {
            busy_wait_us_32(6);
            ow_release_();
            busy_wait_us_32(64);
        } else {
            busy_wait_us_32(60);
            ow_release_();
            busy_wait_us_32(10);
        }
        restore_interrupts(irq);
    }

    bool ow_read_bit_() {
        const uint32_t irq = save_and_disable_interrupts();
        ow_drive_low_();
        busy_wait_us_32(6);
        ow_release_();
        busy_wait_us_32(9);
        const bool bit = ow_read_pin_();
        restore_interrupts(irq);
        busy_wait_us_32(55);
        return bit;
    }

    void ow_write_byte_(uint8_t byte) {
        for (int i = 0; i < 8; i++) {
            ow_write_bit_(byte & 0x01);
            byte >>= 1;
        }
    }

    uint8_t ow_read_byte_() {
        uint8_t byte = 0;
        for (int i = 0; i < 8; i++) {
            if (ow_read_bit_()) byte |= (uint8_t)(1u << i);
        }
        return byte;
    }
};
