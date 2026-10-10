#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"

// ---------------------------------------------------------------------------
// TLC5947 — 24-channel 12-bit PWM LED driver
//
// Hardware SPI (VSPI) version for ESP32.
// Outputs are open-drain with pull-ups, so:
//   PWM value 0    -> register 0xFFF -> output OFF  (pulled high, no sink)
//   PWM value 4095 -> register 0x000 -> output ON   (full sink current)
//
// All public API uses logical PWM values (0 = off, 4095 = full on).
// The inversion is handled internally.
// ---------------------------------------------------------------------------

class TLC5947
{
public:
    static constexpr uint16_t CHANNELS       = 24;
    static constexpr uint16_t PWM_MAX        = 4095;
    static constexpr uint32_t FRAME_BITS     = CHANNELS * 12;   // 288 bits
    static constexpr uint32_t FRAME_BYTES    = FRAME_BITS / 8;  // 36 bytes

    // pins: SCLK, SIN (MOSI), XLAT, OE
    TLC5947(gpio_num_t sclk,
            gpio_num_t sin,
            gpio_num_t xlat);

    ~TLC5947();

    // Initialise SPI bus + GPIO, write safe all-off frame, deassert OE.
    // Must be called before any other method.
    bool begin();

    // Set logical PWM for one channel (0 = off, 4095 = full on).
    void setPWM(uint16_t channel, uint16_t value);

    // Get current logical PWM for one channel.
    uint16_t getPWM(uint16_t channel) const;

    // Set all channels to the same logical value.
    void setAll(uint16_t value);

    // Transfer the current PWM buffer to the TLC5947 and latch it.
    // Returns false on SPI error.
    bool write();

    // Enable / disable all outputs via OE pin.
    // enable=true  -> OE low  -> outputs active
    // enable=false -> OE high -> all outputs forced off
    void setOutputEnable(bool enable);

    static uint16_t clamp(uint16_t v) { return v > PWM_MAX ? PWM_MAX : v; }

private:
    // Pack pwmbuffer_ into the 36-byte SPI frame (MSB-first, OUT23 first)
    void packFrame();

    // Pulse XLAT high for one cycle to latch the shift register into GS latch
    void latchXlat();

    gpio_num_t          _sclk;
    gpio_num_t          _sin;
    gpio_num_t          _xlat;

    spi_device_handle_t _spi    = nullptr;
    bool                _ready  = false;

    // Logical PWM values (0=off … 4095=full on), stored uninverted
    uint16_t _pwm[CHANNELS]         = {};

    // Packed SPI frame buffer (36 bytes, inversion applied, OUT23 first)
    uint8_t  _frame[FRAME_BYTES]    = {};
};
