#pragma once
// Base class for I2C sensors that use the request -> wait -> collect pattern.
// All bus transfers have a timeout, so a disconnected sensor or a stuck bus
// produces a failed reading instead of freezing the program.

#include <cstddef>
#include <cstdint>

#include "hardware/i2c.h"
#include "Sensor.h"

class I2CSensor : public PollingSensor {
public:
    I2CSensor(i2c_inst_t *bus, uint8_t addr, uint32_t read_delay_ms, uint32_t sample_rate_ms,
              uint32_t transfer_timeout_us = 50000)
        : PollingSensor(read_delay_ms, sample_rate_ms),
          bus_(bus), addr_(addr), transfer_timeout_us_(transfer_timeout_us) {}

    i2c_inst_t *bus() const { return bus_; }
    uint8_t address() const { return addr_; }

protected:
    // true only if every byte was transferred.
    bool writeBytes(const uint8_t *data, size_t len, bool nostop = false) {
        int n = i2c_write_timeout_us(bus_, addr_, data, len, nostop, transfer_timeout_us_);
        return n == (int)len;
    }

    // Returns the number of bytes read, or a negative PICO_ERROR_* code.
    int readBytesRaw(uint8_t *data, size_t len) {
        return i2c_read_timeout_us(bus_, addr_, data, len, false, transfer_timeout_us_);
    }

    bool readBytes(uint8_t *data, size_t len) { return readBytesRaw(data, len) == (int)len; }

    i2c_inst_t *bus_;
    uint8_t addr_;
    uint32_t transfer_timeout_us_;
};
