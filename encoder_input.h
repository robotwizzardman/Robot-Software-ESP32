#pragma once

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/pcnt.h"

class EncoderInput {
public:
    EncoderInput(pcnt_unit_t unit,
                 gpio_num_t pin_a,
                 gpio_num_t pin_b,
                 uint16_t filter_us = 0);

    bool begin();
    bool update();

    void zero();
    void setDirectionInverted(bool inverted);
    void setMmPerPulse(float mm_per_pulse);
    void setPositionMm(float mm);

    int32_t getPositionPulses() const;
    float getPositionMm() const;

private:
    pcnt_unit_t unit_;
    gpio_num_t pin_a_;
    gpio_num_t pin_b_;
    uint16_t filter_us_;

    bool inverted_;
    float mm_per_pulse_;
    int32_t position_pulses_;

    void configureFilter();
};