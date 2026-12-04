#pragma once
// Common base for every sensor in pico_common_sensors_lib.
//
// Contract (same for all sensors):
//   * init()  — call once after the bus / pins are set up.
//   * read()  — call often from the main loop. Never blocks for long.
//               Returns true when a measurement cycle has just FINISHED,
//               successfully or not. Check ok() to see which.
//   * On success: getData() holds the new values, ok() == true.
//   * On failure: every value in getData() is NAN, ok() == false.
//   * lastUpdateUs() / isStale() tell you how old the last good reading is.

#include <cmath>
#include <cstdint>
#include <map>
#include <string>

#include "pico/stdlib.h"

using SensorData = std::map<std::string, float>;

class Sensor {
public:
    virtual ~Sensor() = default;

    virtual void init() = 0;
    virtual bool read() = 0;

    // Latest values, keyed by name (e.g. "temperature_c"). Valid until the next read().
    const SensorData &getData() const { return data_; }

    // True if the most recent measurement succeeded.
    bool ok() const { return ok_; }

    // time_us_64() of the last SUCCESSFUL measurement (0 = never).
    uint64_t lastUpdateUs() const { return last_ok_us_; }

    // True if there has been no successful measurement within max_age_ms.
    bool isStale(uint32_t max_age_ms) const {
        return last_ok_us_ == 0 || (time_us_64() - last_ok_us_) > (uint64_t)max_age_ms * 1000ULL;
    }

    // Number of failed measurements in a row (0 after any success).
    uint32_t consecutiveFailures() const { return consecutive_failures_; }

protected:
    // Record a successful measurement. Call after setting values with setValue().
    void markSuccess() {
        ok_ = true;
        consecutive_failures_ = 0;
        last_ok_us_ = time_us_64();
    }

    // Record a failed measurement: every known value becomes NAN.
    void markFailure() {
        ok_ = false;
        consecutive_failures_++;
        for (auto &kv : data_) kv.second = NAN;
    }

    void setValue(const char *key, float value) { data_[key] = value; }

    // Pre-create keys so they appear (as NAN) even before the first reading.
    void declareKey(const char *key) { data_.emplace(key, NAN); }

private:
    SensorData data_;
    bool ok_ = false;
    uint64_t last_ok_us_ = 0;
    uint32_t consecutive_failures_ = 0;
};

// ---------------------------------------------------------------------------
// PollingSensor: shared "request -> wait -> collect" state machine used by the
// I2C and 1-Wire sensors, so the main loop never waits for a conversion.
//
//   every sample_rate_ms:  startMeasurement()          (send the command)
//   read_delay_ms later:   collectMeasurement()        (read the result)
// ---------------------------------------------------------------------------
//
// Retries: if the sensor is only temporarily busy, a subclass can call
// retryLater() before returning false. The step is then tried again after
// retry_delay_ms, up to max_retries times per measurement, without blocking
// and without reporting a failure.
// ---------------------------------------------------------------------------
class PollingSensor : public Sensor {
public:
    PollingSensor(uint32_t read_delay_ms, uint32_t sample_rate_ms)
        : read_delay_us_((uint64_t)read_delay_ms * 1000ULL),
          sample_rate_us_((uint64_t)sample_rate_ms * 1000ULL) {}

    bool read() override {
        const uint64_t now = time_us_64();

        switch (phase_) {
            case Phase::Idle:
                if (now - cycle_start_us_ < sample_rate_us_) return false;
                cycle_start_us_ = now;
                retries_ = 0;
                return tryStart_(now);

            case Phase::StartRetry:
                if (now < next_action_us_) return false;
                return tryStart_(now);

            case Phase::Waiting:
                if (now < next_action_us_) return false;
                retry_requested_ = false;
                if (collectMeasurement()) {
                    phase_ = Phase::Idle;
                    markSuccess();
                    return true;
                }
                if (canRetry_()) {
                    next_action_us_ = now + retry_delay_us_;
                    return false;
                }
                phase_ = Phase::Idle;
                markFailure();
                return true;
        }
        return false;
    }

    void setSampleRateMs(uint32_t ms) { sample_rate_us_ = (uint64_t)ms * 1000ULL; }
    uint32_t sampleRateMs() const { return (uint32_t)(sample_rate_us_ / 1000ULL); }

    // Retries allowed per measurement when the sensor reports it is busy (default 3, 50 ms apart).
    void setRetryPolicy(uint8_t max_retries, uint32_t retry_delay_ms) {
        max_retries_ = max_retries;
        retry_delay_us_ = (uint64_t)retry_delay_ms * 1000ULL;
    }

protected:
    // Send the measurement command. Return false if the sensor didn't respond.
    virtual bool startMeasurement() = 0;
    // Read and decode the result, calling setValue() for each value. Return false on any error.
    virtual bool collectMeasurement() = 0;

    // Call before returning false from either step when the error is transient
    // (sensor busy / not ready). The step is retried instead of failing.
    void retryLater() { retry_requested_ = true; }

    // First measurement is requested one sample period after init().
    void resetSchedule() {
        phase_ = Phase::Idle;
        cycle_start_us_ = time_us_64();
    }

private:
    enum class Phase : uint8_t { Idle, StartRetry, Waiting };

    bool tryStart_(uint64_t now) {
        retry_requested_ = false;
        if (startMeasurement()) {
            phase_ = Phase::Waiting;
            next_action_us_ = now + read_delay_us_;
            return false;
        }
        if (canRetry_()) {
            phase_ = Phase::StartRetry;
            next_action_us_ = now + retry_delay_us_;
            return false;
        }
        phase_ = Phase::Idle;              // sensor didn't accept the command
        markFailure();
        return true;
    }

    bool canRetry_() {
        if (!retry_requested_ || retries_ >= max_retries_) return false;
        retries_++;
        return true;
    }

    uint64_t read_delay_us_;
    uint64_t sample_rate_us_;
    uint64_t retry_delay_us_ = 50000;
    uint8_t max_retries_ = 3;

    Phase phase_ = Phase::Idle;
    uint64_t cycle_start_us_ = 0;
    uint64_t next_action_us_ = 0;
    uint8_t retries_ = 0;
    bool retry_requested_ = false;
};
