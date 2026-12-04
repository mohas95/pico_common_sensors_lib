#pragma once
// DFRobot Gravity analog pH sensor (v2) — voltage-to-pH conversion and
// two-point calibration (pH 7 and pH 4 buffers), stored in flash.
//
// This class does the maths only; read the voltage with AnalogSensor and pass
// it in millivolts (see the README example).

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "DFRobot_AnalogSensor.h"
#include "CalibrationStore.h"

class DFR_PH_Analog : public DFR_AnalogSensor {
public:
    static constexpr float DEFAULT_NEUTRAL_MV = 1500.0f;
    static constexpr float DEFAULT_ACID_MV = 2032.44f;

    // clear_cal: erase the stored calibration when begin() runs.
    // slot: 0-3, lets several pH probes keep separate calibrations.
    DFR_PH_Analog(bool clear_cal = false,
                  float acid_low_thresh = 1720.0f, float acid_high_thresh = 2210.0f,
                  float neutral_low_thresh = 1200.0f, float neutral_high_thresh = 1678.0f,
                  const char *label = "PH", uint8_t slot = 0)
        : acid_low_thresh_(acid_low_thresh), acid_high_thresh_(acid_high_thresh),
          neutral_low_thresh_(neutral_low_thresh), neutral_high_thresh_(neutral_high_thresh),
          label_(label), slot_(slot < pcs_flash::MAX_SLOTS ? slot : 0), clear_on_begin_(clear_cal) {}

    // Load the stored calibration (or defaults). Call once, after stdio_init_all().
    void begin() {
        if (clear_on_begin_) clearCalibration();
        if (!loadCalibration_()) {
            neutral_voltage_ = DEFAULT_NEUTRAL_MV;
            acid_voltage_ = DEFAULT_ACID_MV;
            printf("%s: no stored calibration, using defaults neutral %.2f mV, acid %.2f mV\n",
                   label_, neutral_voltage_, acid_voltage_);
        }
    }

    // Convert a probe voltage to pH, with temperature compensation (Nernst):
    // the probe gives more mV per pH unit when warmer, so the pH-per-mV slope
    // is scaled by 298.15 / (T + 273.15), pivoting around the pH 7 point.
    float readPH(float voltage_mv, float temperature_c = 25.0f) {
        temperature_ = temperature_c;
        float slope = (7.0f - 4.0f) /
                      ((neutral_voltage_ - 1500.0f) / 3.0f - (acid_voltage_ - 1500.0f) / 3.0f);
        slope *= 298.15f / (temperature_c + 273.15f);
        const float intercept = 7.0f - slope * (neutral_voltage_ - 1500.0f) / 3.0f;
        ph_value_ = slope * (voltage_mv - 1500.0f) / 3.0f + intercept;
        return ph_value_;
    }

    // Recognise a pH 7 or pH 4 buffer by its voltage and store the calibration point.
    bool calibrate(float voltage_mv, float temperature_c = 25.0f) override {
        (void)temperature_c;   // DFRobot buffers are specified at 25 C
        if (voltage_mv > neutral_low_thresh_ && voltage_mv < neutral_high_thresh_) {
            neutral_voltage_ = voltage_mv;
            const bool ok = saveCalibration_();
            printf("%s: pH 7 point %s: %.2f mV\n", label_, ok ? "saved" : "NOT saved", neutral_voltage_);
            return ok;
        }
        if (voltage_mv > acid_low_thresh_ && voltage_mv < acid_high_thresh_) {
            acid_voltage_ = voltage_mv;
            const bool ok = saveCalibration_();
            printf("%s: pH 4 point %s: %.2f mV\n", label_, ok ? "saved" : "NOT saved", acid_voltage_);
            return ok;
        }
        printf("%s: %.2f mV is not a pH 7 or pH 4 buffer\n", label_, voltage_mv);
        return false;
    }

    // Erase the stored calibration and go back to defaults.
    bool clearCalibration() {
        neutral_voltage_ = DEFAULT_NEUTRAL_MV;
        acid_voltage_ = DEFAULT_ACID_MV;
        const bool ok = pcs_flash::erase(flashOffset());
        printf("%s: calibration %s\n", label_, ok ? "cleared" : "clear FAILED");
        return ok;
    }

    float neutralVoltage() const { return neutral_voltage_; }
    float acidVoltage() const { return acid_voltage_; }
    float phValue() const { return ph_value_; }
    const char *label() const override { return label_; }
    uint8_t slot() const { return slot_; }
    uint32_t flashOffset() const {
        return pcs_flash::sectorFromEnd(pcs_flash::FIRST_SECTOR_FROM_END + 2u * slot_);
    }

private:
    // Stored record; layout unchanged from v0.1.
    struct Record {
        uint32_t magic;
        float neutral_voltage;
        float acid_voltage;
        uint32_t checksum;
    };
    static constexpr uint32_t MAGIC = 0x50484341;  // "PHCA"

    bool loadCalibration_() {
        Record r;
        pcs_flash::read(flashOffset(), &r, sizeof(r));
        if (r.magic != MAGIC || r.checksum != pcs_flash::checksum(r)) return false;
        neutral_voltage_ = r.neutral_voltage;
        acid_voltage_ = r.acid_voltage;
        printf("%s: calibration loaded, neutral %.2f mV, acid %.2f mV\n", label_, neutral_voltage_, acid_voltage_);
        return true;
    }

    bool saveCalibration_() {
        Record r{MAGIC, neutral_voltage_, acid_voltage_, 0};
        r.checksum = pcs_flash::checksum(r);
        return pcs_flash::write(flashOffset(), &r, sizeof(r));
    }

    float acid_low_thresh_;
    float acid_high_thresh_;
    float neutral_low_thresh_;
    float neutral_high_thresh_;
    const char *label_;
    uint8_t slot_;
    bool clear_on_begin_;

    float neutral_voltage_ = DEFAULT_NEUTRAL_MV;
    float acid_voltage_ = DEFAULT_ACID_MV;
    float ph_value_ = NAN;
    float temperature_ = 25.0f;
};
