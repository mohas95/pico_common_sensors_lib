#pragma once
// Maxim DS18B20 temperature probe (1-Wire, one sensor per pin).
// Starts a conversion, waits read_delay_ms (750 ms at the default 12-bit
// resolution), then reads the full 9-byte scratchpad and checks its CRC.

#include <cstdio>
#include "onewireSensor.h"

class DS18B20_onewire : public OneWireSensor {
public:
    static constexpr const char *KEY_TEMPERATURE = "temperature_c";

    DS18B20_onewire(uint8_t ow_pin, uint32_t read_delay_ms = 750, uint32_t sample_rate_ms = 1000)
        : OneWireSensor(ow_pin, read_delay_ms, sample_rate_ms) {
        declareKey(KEY_TEMPERATURE);
    }

    void init() override {
        ow_begin_();
        resetSchedule();
    }

    float temp_c() const { return temp_c_; }

    // Decode a 9-byte scratchpad. Returns false if the CRC fails, the bus read
    // all ones (no device), or the value is the 85 C power-on reset value.
    static bool decode(const uint8_t sp[9], float &temp_out) {
        bool all_ff = true;
        for (int i = 0; i < 9; i++) all_ff = all_ff && sp[i] == 0xFF;
        if (all_ff) return false;
        if (crc8(sp, 8) != sp[8]) return false;

        const int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
        if (raw == 0x0550) return false;                // 85.0 C: conversion never ran
        temp_out = raw / 16.0f;
        return true;
    }

protected:
    bool startMeasurement() override {
        if (!ow_reset_()) {
            printf("[DS18B20] not found on GPIO %u\n", ow_pin_);
            return false;
        }
        ow_write_byte_(0xCC);   // Skip ROM (single sensor on the bus)
        ow_write_byte_(0x44);   // Convert T
        return true;
    }

    bool collectMeasurement() override {
        if (!ow_reset_()) {
            printf("[DS18B20] lost on GPIO %u\n", ow_pin_);
            temp_c_ = NAN;
            return false;
        }
        ow_write_byte_(0xCC);   // Skip ROM
        ow_write_byte_(0xBE);   // Read scratchpad

        uint8_t sp[9];
        for (int i = 0; i < 9; i++) sp[i] = ow_read_byte_();

        float t;
        if (!decode(sp, t)) {
            printf("[DS18B20] bad scratchpad (CRC or power-on value)\n");
            temp_c_ = NAN;
            return false;
        }
        temp_c_ = t;
        setValue(KEY_TEMPERATURE, temp_c_);
        return true;
    }

private:
    float temp_c_ = NAN;
};
