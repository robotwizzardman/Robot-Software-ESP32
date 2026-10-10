#include "analog_angle_input.h"

AnalogAngleInput::AnalogAngleInput(adc2_channel_t channel)
    : channel_(channel),
      voltage_scale_(3.3f / 4095.0f),
      voltage_offset_(0.0f),
      angle_scale_(1.0f),
      angle_offset_(0.0f)
{
}

bool AnalogAngleInput::begin()
{
    adc2_config_channel_atten(channel_, ADC_ATTEN_DB_11);
    return true;
}

int AnalogAngleInput::readRaw() const
{
    int raw = 0;
    adc2_get_raw(channel_, ADC_WIDTH_BIT_12, &raw);
    return raw;
}

float AnalogAngleInput::readVoltage() const
{
    const int raw = readRaw();
    return static_cast<float>(raw) * voltage_scale_ + voltage_offset_;
}

float AnalogAngleInput::readAngleDeg() const
{
    const float voltage = readVoltage();
    return voltage * angle_scale_ + angle_offset_;
}

void AnalogAngleInput::setVoltageScale(float scale)  { voltage_scale_  = scale; }
void AnalogAngleInput::setVoltageOffset(float offset) { voltage_offset_ = offset; }
void AnalogAngleInput::setAngleScale(float scale)     { angle_scale_    = scale; }
void AnalogAngleInput::setAngleOffset(float offset)   { angle_offset_   = offset; }