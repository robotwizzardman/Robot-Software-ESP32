// analog_angle_input.h
#pragma once
#include "driver/adc.h"

class AnalogAngleInput
{
public:
    explicit AnalogAngleInput(adc2_channel_t channel);

    bool  begin();

    int   readRaw()      const;
    float readVoltage()  const;
    float readAngleDeg() const;

    void setVoltageScale(float scale);
    void setVoltageOffset(float offset);
    void setAngleScale(float scale);
    void setAngleOffset(float offset);

private:
    adc2_channel_t channel_;
    float          voltage_scale_;
    float          voltage_offset_;
    float          angle_scale_;
    float          angle_offset_;
};