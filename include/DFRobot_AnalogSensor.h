#pragma once
// Interface for DFRobot analog probes that can be calibrated with
// DFR_CalibrationManager (pH, EC).

#include <cstdint>
#include <cstdio>

class DFR_AnalogSensor {
public:
    virtual ~DFR_AnalogSensor() = default;

    // Try to calibrate against a buffer solution. Returns true if the voltage
    // was recognised and the calibration was saved.
    virtual bool calibrate(float voltage_mv, float temperature_c = 25.0f) = 0;

    virtual const char *label() const = 0;
};
