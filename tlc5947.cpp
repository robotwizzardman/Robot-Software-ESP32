#include "tlc5947.h"

#include "board_config.h"
#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
//#include "esp_log.h"

static const char* TAG = "TLC5947";


// SPI clock — TLC5947 supports up to 30 MHz standalone, 15 MHz cascaded.
// 10 MHz is safe and well within ESP32 VSPI limits.
//static constexpr int SPI_CLOCK_HZ = 1000000;
static constexpr int SPI_CLOCK_HZ = 500000;

// ---------------------------------------------------------------------------
// Constructor / Destructor
// ---------------------------------------------------------------------------

TLC5947::TLC5947(gpio_num_t sclk,
                 gpio_num_t sin,
                 gpio_num_t xlat)
    : _sclk(sclk), _sin(sin), _xlat(xlat)
{
    // Start with all channels logically OFF
    setAll(0);
}

TLC5947::~TLC5947()
{
    if (_spi)
    {
        spi_bus_remove_device(_spi);
        spi_bus_free(VSPI_HOST);
    }
}

// ---------------------------------------------------------------------------
// begin()
// ---------------------------------------------------------------------------

bool TLC5947::begin()
{
    // --- XLAT and OE as plain GPIO outputs ---
    gpio_config_t io = {};
    io.mode         = GPIO_MODE_OUTPUT;
    io.pin_bit_mask = (1ULL << _xlat);
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;

    if (gpio_config(&io) != ESP_OK)
    {
        
        return false;
    }

    // XLAT low = idle
    gpio_set_level(_xlat, 0);

    // --- SPI bus ---
    // No MISO needed — TLC5947 SOUT is not connected
    spi_bus_config_t bus = {};
    bus.mosi_io_num   = _sin;
    bus.miso_io_num   = -1;       // not used
    bus.sclk_io_num   = _sclk;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = FRAME_BYTES;
    
    esp_err_t err = spi_bus_initialize(VSPI_HOST, &bus, 2);
    if (err != ESP_OK)
    {
        return false;
    }

    // --- SPI device ---
    // TLC5947: data shifted on rising SCLK edge (SPI Mode 0)
    // No CS — we use XLAT instead
    spi_device_interface_config_t dev = {};
    dev.mode           = 0;             // CPOL=0, CPHA=0
    dev.clock_speed_hz = SPI_CLOCK_HZ;
    dev.spics_io_num   = -1;            // CS not used, we drive XLAT manually
    dev.queue_size     = 1;
    dev.flags          = 0;

    err = spi_bus_add_device(VSPI_HOST, &dev, &_spi);
    if (err != ESP_OK)
    {
        spi_bus_free(VSPI_HOST);  
        return false;
    }

    _ready = true;

    setAll(0);
    if (!write())
    {
        return false;
    }

    return true;
}

// ---------------------------------------------------------------------------
// PWM get / set
// ---------------------------------------------------------------------------

void TLC5947::setPWM(uint16_t channel, uint16_t value)
{
    if (channel >= CHANNELS) return;
    _pwm[channel] = clamp(value);
}

uint16_t TLC5947::getPWM(uint16_t channel) const
{
    if (channel >= CHANNELS) return 0;
    return _pwm[channel];
}

void TLC5947::setAll(uint16_t value)
{
    value = clamp(value);
    for (uint16_t i = 0; i < CHANNELS; ++i)
        _pwm[i] = value;
}

// ---------------------------------------------------------------------------
// write() — pack frame, SPI transfer, latch
// ---------------------------------------------------------------------------

bool TLC5947::write()
{
    if (!_ready) return false;

    packFrame();

    spi_transaction_t t = {};
    t.length    = FRAME_BITS;       // length in bits
    t.tx_buffer = _frame;
    t.rx_buffer = nullptr;

    esp_err_t err = spi_device_transmit(_spi,&t);
    if (err != ESP_OK)
    {
        return false;
    }

    latchXlat();
    return true;
}



// ---------------------------------------------------------------------------
// Private: packFrame()
//
// From datasheet Figure 21:
//   The shift register is 288 bits.
//   GS data for OUT23 occupies bits [287:276] (MSB first in the frame).
//   GS data for OUT0  occupies bits [11:0]    (LSB end of the frame).
//   Data is shifted in MSB-first via SIN.
//
// So we send OUT23 first, OUT0 last.
// Each channel is 12 bits, sent MSB-first.
//
// Outputs are inverted because they are open-drain with pull-ups:
//   logical 0   (off)  -> register value 0xFFF
//   logical 4095 (full) -> register value 0x000
// ---------------------------------------------------------------------------

void TLC5947::packFrame()
{
    memset(_frame, 0, FRAME_BYTES);

    // Walk channels from OUT23 down to OUT0, packing 12 bits each
    // into the frame buffer MSB-first.
    uint32_t bit_pos = 0;   // bit position from MSB of _frame[0]

    for (int ch = CHANNELS - 1; ch >= 0; --ch)
    {
        // Invert: logical 0 -> 0xFFF, logical 4095 -> 0x000
        uint16_t reg = PWM_MAX - _pwm[ch];

        // Pack 12 bits MSB-first into _frame at bit_pos
        for (int b = 11; b >= 0; --b)
        {
            if (reg & (1u << b))
            {
                uint32_t byte_idx = bit_pos / 8;
                uint32_t bit_idx  = 7 - (bit_pos % 8);
                _frame[byte_idx] |= (1u << bit_idx);
            }
            ++bit_pos;
        }
    }
}

// ---------------------------------------------------------------------------
// Private: latchXlat()
//
// From datasheet: XLAT rising edge transfers shift register -> GS latch.
// Minimum XLAT high pulse width: 30 ns.
// A single GPIO toggle on ESP32 is ~50 ns — more than sufficient.
// ---------------------------------------------------------------------------

void TLC5947::latchXlat()
{
    gpio_set_level(_xlat, 1);
    ets_delay_us(1);
    gpio_set_level(_xlat, 0);
    ets_delay_us(1);
}
