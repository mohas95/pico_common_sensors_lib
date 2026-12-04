#pragma once
// Helpers shared by the examples and most applications.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "pico/stdlib.h"
#include "Sensor.h"

// Copy every value from `src` into `dst` (overwriting keys that already exist).
inline void mergeData(SensorData &dst, const SensorData &src) {
    for (const auto &kv : src) dst[kv.first] = kv.second;
}

// Build a JSON object from sensor data, e.g. {"co2_ppm": 812, "temperature_c": 21.4}.
// NaN / infinite values (failed sensors) become null, so the output is always valid JSON.
inline std::string make_json_payload(const SensorData &data, int decimals = 2) {
    std::string out = "{";
    bool first = true;
    char num[32];
    for (const auto &kv : data) {
        if (!first) out += ", ";
        first = false;
        out += '"';
        for (char c : kv.first) {            // escape quotes and backslashes in keys
            if (c == '"' || c == '\\') out += '\\';
            out += c;
        }
        out += "\": ";
        if (std::isfinite(kv.second)) {
            snprintf(num, sizeof(num), "%.*f", decimals, (double)kv.second);
            out += num;
        } else {
            out += "null";
        }
    }
    out += "}";
    return out;
}

// Non-blocking line reader for USB/UART stdio. Call poll() every loop; it
// returns the completed line (without the newline) once Enter is pressed,
// otherwise nullptr.
class SerialCommandReader {
public:
    const char *poll() {
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) return nullptr;
        if (c == '\n' || c == '\r') {
            if (idx_ == 0) return nullptr;
            buf_[idx_] = '\0';
            idx_ = 0;
            return buf_;
        }
        if (idx_ < sizeof(buf_) - 1) buf_[idx_++] = (char)c;
        return nullptr;
    }

private:
    char buf_[64] = {0};
    size_t idx_ = 0;
};
