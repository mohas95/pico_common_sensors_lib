#pragma once
// On/off (bang-bang) controller with hysteresis and a fail-safe.
//
//   output turns ON  when value < setpoint - hysteresis
//   output turns OFF when value > setpoint + hysteresis
//   in between it keeps its current state.
//
// Fail-safe: if the reading is NaN or outside [min_val, max_val] (a sensor
// fault), the output is forced OFF. Pass NAN when your sensor reading is stale
// (see Sensor::isStale()).

#include <cmath>
#include <cstdio>
#include <cstring>

#include "pico/stdlib.h"

class bangbangController {
public:
    // min_val / max_val: plausible range of the measured value; anything outside
    // is treated as a sensor fault.
    bangbangController(float setpoint, float hysteresis, float min_val, float max_val)
        : setpoint_(setpoint), hysteresis_(hysteresis), min_val_(min_val), max_val_(max_val) {}

    // Returns the new output state (true = ON).
    bool update(float current_value) {
        if (std::isnan(current_value) || current_value < min_val_ || current_value > max_val_) {
            state_ = false;
            fault_ = true;
            return state_;
        }
        fault_ = false;
        if (current_value < setpoint_ - hysteresis_) {
            state_ = true;
        } else if (current_value > setpoint_ + hysteresis_) {
            state_ = false;
        }
        return state_;
    }

    void setSetpoint(float sp) { setpoint_ = sp; }
    void setHysteresis(float h) { hysteresis_ = h; }
    void setMinVal(float minv) { min_val_ = minv; }
    void setMaxVal(float maxv) { max_val_ = maxv; }
    float getSetpoint() const { return setpoint_; }
    float getHysteresis() const { return hysteresis_; }
    float getMinVal() const { return min_val_; }
    float getMaxVal() const { return max_val_; }
    bool getState() const { return state_; }
    // True if the last update() saw an invalid reading and forced the output off.
    bool inFault() const { return fault_; }

    // Apply a text command "<param> <value>": setpoint, hysteresis, min or max.
    // Returns true if it was a valid controller command.
    bool handleCommand(const char *line) {
        char cmd[32];
        float value;
        if (!line || sscanf(line, "%31s %f", cmd, &value) != 2) return false;
        if (strcmp(cmd, "setpoint") == 0) {
            setpoint_ = value;
        } else if (strcmp(cmd, "hysteresis") == 0) {
            hysteresis_ = value;
        } else if (strcmp(cmd, "min") == 0) {
            min_val_ = value;
        } else if (strcmp(cmd, "max") == 0) {
            max_val_ = value;
        } else {
            return false;
        }
        printf("%s updated to %.2f\n", cmd, value);
        return true;
    }

    // v0.1 name; prints a hint when the command isn't recognised.
    void handleSerialCommand(const char *line) {
        if (!handleCommand(line)) printf("Unknown command. Use: setpoint|hysteresis|min|max <value>\n");
    }

    // Read one line from USB/UART stdio without blocking and apply it.
    // Prefer SerialCommandReader + handleCommand() when several things share the console.
    void pollSerial() {
        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) return;
        if (c == '\n' || c == '\r') {
            if (idx_ > 0) {
                buf_[idx_] = '\0';
                handleSerialCommand(buf_);
                idx_ = 0;
            }
        } else if (idx_ < sizeof(buf_) - 1) {
            buf_[idx_++] = (char)c;
        }
    }

private:
    float setpoint_;
    float hysteresis_;
    float min_val_;
    float max_val_;
    bool state_ = false;
    bool fault_ = false;

    char buf_[64] = {0};   // per instance (was a shared static in v0.1)
    size_t idx_ = 0;
};
