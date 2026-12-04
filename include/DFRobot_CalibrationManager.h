#pragma once
// Non-blocking calibration routine for DFRobot pH / EC probes.
//
//   1. start() (or handleCommand("calibration")) when the probe is in a buffer.
//   2. Feed every new voltage reading to task().
//   3. Once the voltage has changed by less than stable_thresh_mv for
//      stable_samples_req readings in a row, the sensor's calibrate() is called.
//   4. Gives up after timeout_ms.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"
#include "DFRobot_AnalogSensor.h"

class DFR_CalibrationManager {
public:
    enum class State { Idle, Stabilizing };
    enum class Result { None, Success, Rejected, Timeout, Cancelled };

    DFR_CalibrationManager(DFR_AnalogSensor &sensor, float stable_thresh_mv = 10.0f,
                           uint16_t stable_samples_req = 20, uint32_t timeout_ms = 30000)
        : sensor_(sensor), stable_thresh_mv_(stable_thresh_mv),
          stable_samples_req_(stable_samples_req), timeout_us_((uint64_t)timeout_ms * 1000ULL) {}

    // Starts calibration if cmd equals command_word ("calibration" by default).
    // Returns true if the command was recognised.
    bool handleCommand(const char *cmd, const char *command_word = "calibration") {
        if (cmd && strcmp(cmd, command_word) == 0) {
            start();
            return true;
        }
        return false;
    }

    void start() {
        state_ = State::Stabilizing;
        start_time_us_ = time_us_64();
        last_voltage_mv_ = NAN;
        stable_count_ = 0;
        printf("%s: calibration started, place the probe in the buffer solution\n", sensor_.label());
        printf("%s: waiting for the voltage to stabilise...\n", sensor_.label());
    }

    void cancel() {
        if (state_ == State::Stabilizing) {
            state_ = State::Idle;
            last_result_ = Result::Cancelled;
            printf("%s: calibration cancelled\n", sensor_.label());
        }
    }

    // Feed each new reading. Does nothing unless calibrating. NaN readings are ignored.
    void task(float voltage_mv, float temperature_c = 25.0f) {
        if (state_ != State::Stabilizing) return;

        if (!std::isnan(voltage_mv)) {
            if (!std::isnan(last_voltage_mv_)) {
                if (fabsf(voltage_mv - last_voltage_mv_) < stable_thresh_mv_) {
                    stable_count_++;
                } else {
                    stable_count_ = 0;
                }
            }
            last_voltage_mv_ = voltage_mv;

            if (stable_count_ >= stable_samples_req_) {
                finish_(voltage_mv, temperature_c);
                return;
            }
        }

        if (time_us_64() - start_time_us_ > timeout_us_) {
            printf("%s: calibration timed out (voltage never stabilised)\n", sensor_.label());
            state_ = State::Idle;
            last_result_ = Result::Timeout;
        }
    }

    bool isCalibrating() const { return state_ == State::Stabilizing; }
    State state() const { return state_; }
    Result lastResult() const { return last_result_; }
    // Progress towards a stable reading, 0..stable_samples_req.
    uint16_t stableCount() const { return stable_count_; }

private:
    void finish_(float voltage_mv, float temperature_c) {
        printf("%s: stable at %.2f mV\n", sensor_.label(), voltage_mv);
        const bool ok = sensor_.calibrate(voltage_mv, temperature_c);
        printf("%s: calibration %s\n", sensor_.label(), ok ? "saved" : "failed");
        last_result_ = ok ? Result::Success : Result::Rejected;
        state_ = State::Idle;
    }

    DFR_AnalogSensor &sensor_;
    State state_ = State::Idle;
    Result last_result_ = Result::None;

    float stable_thresh_mv_;
    uint16_t stable_samples_req_;
    uint64_t timeout_us_;

    uint64_t start_time_us_ = 0;
    float last_voltage_mv_ = NAN;
    uint16_t stable_count_ = 0;
};
