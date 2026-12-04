#pragma once
// Generic analog sensor on one of the Pico's ADC pins.
//
// Every sample_rate_ms it averages `samples` ADC conversions (the RP2040/RP2350
// ADC is noisy; averaging steadies pH/EC readings a lot), converts to volts,
// and passes the voltage to your mapping function, which returns the values
// to publish, e.g. {{"ph", 6.8f}, {"ph_voltage_mv", 1520.f}}.

#include <cstdio>
#include <functional>

#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "Sensor.h"

class AnalogSensor : public Sensor {
public:
    using MapFn = std::function<SensorData(float voltage_v)>;

    // pin: an ADC-capable GPIO (26-29 on Pico / Pico 2; 40-47 on RP2350B boards).
    AnalogSensor(uint8_t pin, MapFn mapFn, float vref = 3.3f, uint32_t sample_rate_ms = 500, uint8_t samples = 16)
        : pin_(pin), vref_(vref), sample_rate_us_((uint64_t)sample_rate_ms * 1000ULL),
          samples_(samples ? samples : 1), mapping_func_(std::move(mapFn)) {}

    // v0.1 signature (adc_channel, pin, ...). The channel is now derived from the
    // pin; a mismatching channel is reported at init().
    [[deprecated("use AnalogSensor(pin, mapFn, vref, sample_rate_ms, samples)")]]
    AnalogSensor(uint8_t adc_channel, uint8_t pin, MapFn mapFn, float vref = 3.3f, uint32_t sample_rate_ms = 500)
        : AnalogSensor(pin, std::move(mapFn), vref, sample_rate_ms) {
        legacy_channel_ = adc_channel;
    }

    void init() override {
        static bool adc_ready = false;          // adc_init() once for all sensors
        if (!adc_ready) {
            adc_init();
            adc_ready = true;
        }
        if (pin_ < ADC_BASE_PIN || pin_ >= ADC_BASE_PIN + NUM_ADC_CHANNELS - 1) {
            printf("[Analog] GPIO %u is not an ADC pin\n", pin_);
            valid_pin_ = false;
            return;
        }
        valid_pin_ = true;
        if (legacy_channel_ >= 0 && legacy_channel_ != (int)channel()) {
            printf("[Analog] GPIO %u is ADC channel %u, not %d; using %u\n",
                   pin_, channel(), legacy_channel_, channel());
        }
        adc_gpio_init(pin_);
        last_read_us_ = time_us_64();
    }

    bool read() override {
        const uint64_t now = time_us_64();
        if (now - last_read_us_ < sample_rate_us_) return false;
        last_read_us_ = now;

        if (!valid_pin_) {
            markFailure();
            return true;
        }

        adc_select_input(channel());
        uint32_t sum = 0;
        for (uint8_t i = 0; i < samples_; i++) sum += adc_read();
        raw_ = (float)sum / samples_;
        voltage_ = raw_ * vref_ / 4096.0f;

        for (const auto &kv : mapping_func_(voltage_)) setValue(kv.first.c_str(), kv.second);
        markSuccess();
        return true;
    }

    // Averaged raw ADC value (0..4095) and voltage from the last read.
    float raw() const { return raw_; }
    float voltage() const { return voltage_; }
    uint8_t pin() const { return pin_; }
    uint8_t channel() const { return (uint8_t)(pin_ - ADC_BASE_PIN); }

private:
    const uint8_t pin_;
    const float vref_;
    const uint64_t sample_rate_us_;
    const uint8_t samples_;
    MapFn mapping_func_;

    int legacy_channel_ = -1;
    bool valid_pin_ = false;
    float raw_ = NAN;
    float voltage_ = NAN;
    uint64_t last_read_us_ = 0;
};
