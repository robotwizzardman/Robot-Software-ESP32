#include "encoder_input.h"


EncoderInput::EncoderInput(pcnt_unit_t unit,
                           gpio_num_t pin_a,
                           gpio_num_t pin_b,
                           uint16_t filter_us)
    : unit_(unit),
      pin_a_(pin_a),
      pin_b_(pin_b),
      filter_us_(filter_us),
      inverted_(false),
      mm_per_pulse_(1.0f),
      position_pulses_(0)
{
}

bool EncoderInput::begin()
{
    // Kanał 0: impulsy z A, kierunek z B
    pcnt_config_t cfg_a = {};
    cfg_a.pulse_gpio_num = pin_a_;
    cfg_a.ctrl_gpio_num = pin_b_;
    cfg_a.channel = PCNT_CHANNEL_0;
    cfg_a.unit = unit_;
    cfg_a.pos_mode = PCNT_COUNT_INC;
    cfg_a.neg_mode = PCNT_COUNT_DEC;
    cfg_a.lctrl_mode = PCNT_MODE_REVERSE;
    cfg_a.hctrl_mode = PCNT_MODE_KEEP;
    cfg_a.counter_h_lim = 30000;
    cfg_a.counter_l_lim = -30000;

    if (pcnt_unit_config(&cfg_a) != ESP_OK) {
        return false;
    }

    // Kanał 1: impulsy z B, kierunek z A
    pcnt_config_t cfg_b = {};
    cfg_b.pulse_gpio_num = pin_b_;
    cfg_b.ctrl_gpio_num = pin_a_;
    cfg_b.channel = PCNT_CHANNEL_1;
    cfg_b.unit = unit_;
    cfg_b.pos_mode = PCNT_COUNT_DEC;
    cfg_b.neg_mode = PCNT_COUNT_INC;
    cfg_b.lctrl_mode = PCNT_MODE_REVERSE;
    cfg_b.hctrl_mode = PCNT_MODE_KEEP;
    cfg_b.counter_h_lim = 30000;
    cfg_b.counter_l_lim = -30000;

    if (pcnt_unit_config(&cfg_b) != ESP_OK) {
        return false;
    }

    configureFilter();

    if (pcnt_counter_pause(unit_) != ESP_OK) {
        return false;
    }
    if (pcnt_counter_clear(unit_) != ESP_OK) {
        return false;
    }
    if (pcnt_counter_resume(unit_) != ESP_OK) {
        return false;
    }

    position_pulses_ = 0;
    return true;
}

void EncoderInput::configureFilter()
{
    if (filter_us_ == 0) {
        pcnt_filter_disable(unit_);
        return;
    }

    constexpr uint16_t TICKS_PER_US = 80; // ESP32 APB 80 MHz
    uint16_t filter_val = static_cast<uint16_t>(filter_us_ * TICKS_PER_US);
    
    if (filter_val > 1023) {
        filter_val = 1023;
    }

    pcnt_set_filter_value(unit_, filter_val);
    pcnt_filter_enable(unit_);
}

bool EncoderInput::update()
{
    int16_t delta = 0;

    if (pcnt_get_counter_value(unit_, &delta) != ESP_OK) {
        return false;
    }
    if (pcnt_counter_clear(unit_) != ESP_OK) {
        return false;
    }

    if (inverted_) {
        delta = -delta;
    }

    position_pulses_ += delta;
    return true;
}

void EncoderInput::zero()
{
    position_pulses_ = 0;
    pcnt_counter_clear(unit_);
}

void EncoderInput::setDirectionInverted(bool inverted)
{
    inverted_ = inverted;
}

void EncoderInput::setMmPerPulse(float mm_per_pulse)
{
    mm_per_pulse_ = mm_per_pulse;
}

int32_t EncoderInput::getPositionPulses() const
{
    return position_pulses_;
}

float EncoderInput::getPositionMm() const
{
    return static_cast<float>(position_pulses_) * mm_per_pulse_;
}

void EncoderInput::setPositionMm(float mm)
{
    position_pulses_ = static_cast<int32_t>(mm / mm_per_pulse_);
    pcnt_counter_clear(unit_);
}




