#pragma once
// SenseAir K30 CO2 sensor (I2C), per SenseAir's "I2C communication guide
// K20/K21/K22/K30" and CO2Meter application note AN102.
//
// Request : 0x22 0x00 0x08 0x2A
//           0x22 = ReadRAM (high nibble 2) of 2 bytes (low nibble 2),
//           0x0008 = RAM address of the CO2 value, 0x2A = checksum (sum of the 3 bytes).
// Response: [status, value MSB, value LSB, checksum]
//           status 0x21 = ReadRAM complete (0x20 = incomplete),
//           value is a SIGNED 16-bit integer (ppm),
//           checksum = low byte of status + MSB + LSB.
//
// Bus rules from the guide:
//   * max 100 kHz I2C clock (call i2c_init(bus, 100 * 1000))
//   * wait 1-20 ms between request and response
//   * the sensor may NACK while busy measuring: not an error, retry
//   * the sensor may hold SCL (clock stretching) for up to 120 ms
//
// Power: the K30 draws 300+ mA peaks while sampling; give it a supply that can
// deliver that (an underpowered sensor gives erratic readings).

#include <cstdio>
#include "i2cSensor.h"

class K30 : public I2CSensor {
public:
    static constexpr const char *KEY_CO2 = "co2_ppm";

    K30(i2c_inst_t *bus, uint8_t addr = 0x68, uint32_t read_delay_ms = 20, uint32_t sample_rate_ms = 1000)
        : I2CSensor(bus, addr, read_delay_ms, sample_rate_ms, /*transfer_timeout_us=*/150000) {
        declareKey(KEY_CO2);
        setRetryPolicy(3, 50);
    }

    void init() override { resetSchedule(); }

    float co2() const { return co2_; }

    enum class Decode { Ok, Incomplete, BadChecksum, BadStatus };

    // Decode a 4-byte ReadRAM response.
    static Decode decode(const uint8_t d[4], float &co2_out) {
        if ((d[0] & 0xF0) != 0x20) return Decode::BadStatus;           // not a ReadRAM reply
        if ((d[0] & 0x01) == 0) return Decode::Incomplete;             // 0x20: not finished
        if ((uint8_t)(d[0] + d[1] + d[2]) != d[3]) return Decode::BadChecksum;
        co2_out = (float)(int16_t)((d[1] << 8) | d[2]);                // signed per the guide
        return Decode::Ok;
    }

protected:
    bool startMeasurement() override {
        static const uint8_t cmd[4] = {0x22, 0x00, 0x08, 0x2A};
        if (!writeBytes(cmd, 4)) {
            retryLater();                       // NACK while busy is normal for the K30
            return false;
        }
        return true;
    }

    bool collectMeasurement() override {
        uint8_t d[4];
        if (!readBytes(d, 4)) {
            retryLater();                       // busy (NACK) or clock-stretch timeout
            printf("[K30] no response, retrying\n");
            co2_ = NAN;
            return false;
        }
        float v;
        switch (decode(d, v)) {
            case Decode::Ok:
                co2_ = v;
                setValue(KEY_CO2, co2_);
                return true;
            case Decode::Incomplete:
                retryLater();
                break;
            case Decode::BadChecksum:
                retryLater();                   // AN102: can be caused by a busy sensor
                printf("[K30] checksum error %02x %02x %02x %02x\n", d[0], d[1], d[2], d[3]);
                break;
            case Decode::BadStatus:
                printf("[K30] unexpected status 0x%02x\n", d[0]);
                break;
        }
        co2_ = NAN;
        return false;
    }

private:
    float co2_ = NAN;
};
