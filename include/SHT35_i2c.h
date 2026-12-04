#pragma once
// Sensirion SHT35 temperature / humidity sensor (I2C).
// Uses single-shot, high-repeatability measurements without clock stretching
// (command 0x2400, max 15.5 ms conversion) and verifies the CRC of both values.

#include <cstdio>
#include "i2cSensor.h"

class SHT35 : public I2CSensor {
public:
    static constexpr const char *KEY_TEMPERATURE = "temperature_c";
    static constexpr const char *KEY_HUMIDITY = "humidity_pct";

    SHT35(i2c_inst_t *bus, uint8_t addr = 0x44, uint32_t read_delay_ms = 20, uint32_t sample_rate_ms = 1000)
        : I2CSensor(bus, addr, read_delay_ms, sample_rate_ms) {
        declareKey(KEY_TEMPERATURE);
        declareKey(KEY_HUMIDITY);
    }

    void init() override { resetSchedule(); }

    float temperature() const { return temperature_; }
    float humidity() const { return humidity_; }

    // Sensirion CRC-8: polynomial 0x31, init 0xFF.
    static uint8_t crc8(const uint8_t *data, size_t len) {
        uint8_t crc = 0xFF;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
        }
        return crc;
    }

protected:
    bool startMeasurement() override {
        static const uint8_t cmd[2] = {0x24, 0x00};
        if (!writeBytes(cmd, 2)) {
            printf("[SHT35] no response at 0x%02x\n", addr_);
            return false;
        }
        return true;
    }

    bool collectMeasurement() override {
        uint8_t d[6];
        if (!readBytes(d, 6)) {
            retryLater();               // NACK = measurement not finished yet
            printf("[SHT35] not ready, retrying\n");
            return fail_();
        }
        if (crc8(&d[0], 2) != d[2] || crc8(&d[3], 2) != d[5]) {
            printf("[SHT35] CRC mismatch\n");
            return fail_();
        }
        const uint16_t raw_t = (uint16_t)((d[0] << 8) | d[1]);
        const uint16_t raw_h = (uint16_t)((d[3] << 8) | d[4]);
        temperature_ = -45.0f + 175.0f * ((float)raw_t / 65535.0f);
        humidity_ = 100.0f * ((float)raw_h / 65535.0f);
        setValue(KEY_TEMPERATURE, temperature_);
        setValue(KEY_HUMIDITY, humidity_);
        return true;
    }

private:
    bool fail_() {
        temperature_ = NAN;
        humidity_ = NAN;
        return false;
    }

    float temperature_ = NAN;
    float humidity_ = NAN;
};
