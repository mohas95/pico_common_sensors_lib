#pragma once
// DFRobot Gravity analog EC (conductivity) sensor — voltage-to-EC conversion
// and calibration with 1.413 mS/cm and 12.88 mS/cm buffers, stored in flash.
// Output is in mS/cm, compensated to 25 C.
//
// This class does the maths only; read the voltage with AnalogSensor and pass
// it in millivolts (see the README example).

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "DFRobot_AnalogSensor.h"
#include "CalibrationStore.h"

class DFR_EC_Analog : public DFR_AnalogSensor {
public:
    static constexpr float RES2 = 820.0f;
    static constexpr float ECREF = 200.0f;

    // clear_cal: erase the stored calibration when begin() runs.
    // slot: 0-3, lets several EC probes keep separate calibrations.
    DFR_EC_Analog(bool clear_cal = false, const char *label = "EC", uint8_t slot = 0)
        : label_(label), slot_(slot < pcs_flash::MAX_SLOTS ? slot : 0), clear_on_begin_(clear_cal) {}

    // Load the stored calibration (or defaults). Call once, after stdio_init_all().
    void begin() {
        if (clear_on_begin_) clearCalibration();
        if (!loadCalibration_()) {
            k_value_low_ = 1.0f;
            k_value_high_ = 1.0f;
            printf("%s: no stored calibration, using defaults K_low %.4f, K_high %.4f\n",
                   label_, k_value_low_, k_value_high_);
        }
        k_value_ = k_value_low_;
    }

    // Convert a probe voltage to EC in mS/cm at 25 C.
    float readEC(float voltage_mv, float temperature_c = 25.0f) {
        raw_ec_ = 1000.0f * voltage_mv / RES2 / ECREF;

        // Pick the low- or high-range K value, with hysteresis between 2.0 and 2.5 mS/cm.
        const float value_temp = raw_ec_ * k_value_;
        if (value_temp > 2.5f) {
            k_value_ = k_value_high_;
        } else if (value_temp < 2.0f) {
            k_value_ = k_value_low_;
        }

        ec_value_ = raw_ec_ * k_value_ / (1.0f + 0.0185f * (temperature_c - 25.0f));
        return ec_value_;
    }

    // Recognise a 1.413 or 12.88 mS/cm buffer and store the matching K value.
    bool calibrate(float voltage_mv, float temperature_c = 25.0f) override {
        raw_ec_ = 1000.0f * voltage_mv / RES2 / ECREF;

        const bool low = raw_ec_ > 0.9f && raw_ec_ < 1.9f;
        const bool high = raw_ec_ > 9.0f && raw_ec_ < 16.8f;
        if (!low && !high) {
            printf("%s: calibration failed, raw EC %.3f is not a 1.413 or 12.88 buffer\n", label_, raw_ec_);
            return false;
        }

        const float solution = low ? 1.413f : 12.88f;
        const float comp_solution = solution * (1.0f + 0.0185f * (temperature_c - 25.0f));
        const float k = RES2 * ECREF * comp_solution / 1000.0f / voltage_mv;

        if (k < 0.5f || k > 1.5f) {
            printf("%s: calibration failed, K %.4f out of range (0.5-1.5)\n", label_, k);
            return false;
        }

        if (low) {
            k_value_low_ = k;
        } else {
            k_value_high_ = k;
        }
        const bool ok = saveCalibration_();
        printf("%s: %s calibration %s, K %.4f\n", label_, low ? "low" : "high", ok ? "saved" : "NOT saved", k);
        return ok;
    }

    // Erase the stored calibration and go back to defaults.
    bool clearCalibration() {
        k_value_low_ = k_value_high_ = k_value_ = 1.0f;
        const bool ok = pcs_flash::erase(flashOffset());
        printf("%s: calibration %s\n", label_, ok ? "cleared" : "clear FAILED");
        return ok;
    }

    float kLow() const { return k_value_low_; }
    float kHigh() const { return k_value_high_; }
    float ecValue() const { return ec_value_; }
    const char *label() const override { return label_; }
    uint8_t slot() const { return slot_; }
    uint32_t flashOffset() const {
        return pcs_flash::sectorFromEnd(pcs_flash::FIRST_SECTOR_FROM_END + 1u + 2u * slot_);
    }

private:
    // Stored record; layout unchanged from v0.1.
    struct Record {
        uint32_t magic;
        float k_value_low;
        float k_value_high;
        uint32_t checksum;
    };
    static constexpr uint32_t MAGIC = 0x45434341;  // "ECCA"

    bool loadCalibration_() {
        Record r;
        pcs_flash::read(flashOffset(), &r, sizeof(r));
        if (r.magic != MAGIC || r.checksum != pcs_flash::checksum(r)) return false;
        k_value_low_ = r.k_value_low;
        k_value_high_ = r.k_value_high;
        printf("%s: calibration loaded, K_low %.4f, K_high %.4f\n", label_, k_value_low_, k_value_high_);
        return true;
    }

    bool saveCalibration_() {
        Record r{MAGIC, k_value_low_, k_value_high_, 0};
        r.checksum = pcs_flash::checksum(r);
        return pcs_flash::write(flashOffset(), &r, sizeof(r));
    }

    const char *label_;
    uint8_t slot_;
    bool clear_on_begin_;

    float raw_ec_ = 0.0f;
    float k_value_ = 1.0f;
    float k_value_low_ = 1.0f;
    float k_value_high_ = 1.0f;
    float ec_value_ = NAN;
};
