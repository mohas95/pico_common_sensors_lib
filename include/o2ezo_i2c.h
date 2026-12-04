#pragma once
// Atlas Scientific EZO-O2 oxygen sensor (I2C mode).
// Sends "R", waits ~900 ms, then reads [status, ASCII value..., NUL].
// Status 1 = success, 2 = syntax error, 254 = still processing, 255 = no data.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "i2cSensor.h"

class O2EZO : public I2CSensor {
public:
    static constexpr const char *KEY_O2 = "o2_pct";

    O2EZO(i2c_inst_t *bus, uint8_t addr = 0x6C, uint32_t read_delay_ms = 900, uint32_t sample_rate_ms = 1000)
        : I2CSensor(bus, addr, read_delay_ms, sample_rate_ms) {
        declareKey(KEY_O2);
    }

    void init() override { resetSchedule(); }

    float o2() const { return o2_; }

    // Decode a response buffer of n bytes. Returns false on any error status
    // or a non-numeric payload.
    static bool decode(const uint8_t *resp, int n, float &o2_out, uint8_t *status_out = nullptr) {
        if (n < 1) return false;
        if (status_out) *status_out = resp[0];
        if (resp[0] != 1 || n < 2) return false;

        char payload[32];
        int len = n - 1;
        if (len > (int)sizeof(payload) - 1) len = (int)sizeof(payload) - 1;
        memcpy(payload, &resp[1], (size_t)len);
        payload[len] = '\0';

        char *end = nullptr;
        float v = strtof(payload, &end);
        if (end == payload) return false;               // not a number
        o2_out = v;
        return true;
    }

protected:
    bool startMeasurement() override {
        static const uint8_t cmd[1] = {'R'};
        if (!writeBytes(cmd, 1)) {
            printf("[EZO-O2] no response at 0x%02x\n", addr_);
            return false;
        }
        return true;
    }

    bool collectMeasurement() override {
        uint8_t resp[32] = {0};
        const int n = readBytesRaw(resp, sizeof(resp));
        float v;
        uint8_t status = 0;
        if (!decode(resp, n, v, &status)) {
            if (n < 1) {
                printf("[EZO-O2] read failed (%d)\n", n);
            } else {
                switch (status) {
                    case 2:   printf("[EZO-O2] syntax error\n"); break;
                    case 254: retryLater(); break;     // still processing: try again shortly
                    case 255: printf("[EZO-O2] no data\n"); break;
                    case 1:   printf("[EZO-O2] non-numeric response\n"); break;
                    default:  printf("[EZO-O2] unknown status %u\n", status); break;
                }
            }
            o2_ = NAN;
            return false;
        }
        o2_ = v;
        setValue(KEY_O2, o2_);
        return true;
    }

private:
    float o2_ = NAN;
};
