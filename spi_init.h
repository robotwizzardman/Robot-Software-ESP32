#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "board_config.h"
#include <cstring>
#include <stddef.h>


#pragma pack(push, 1)



struct SpiRxFrame
{
    uint8_t dma_dummy;   // byte 0 — eaten by DMA
    uint8_t cmd_zero;    // byte 1 — bitmask: set encoder[i] = motor_cmd[i]
    uint8_t cmd_jog;     // byte 2 — bitmask: bypass PI, apply motor_cmd[i] directly
    uint8_t crc[2];      // bytes 3-4 — CRC-16 of the fields the PC sets, low byte first
    uint8_t requests;       // byte 5 — not used yet
    uint8_t requests_check; // byte 6 — not used yet
    uint8_t sequence;       // byte 7 — index: FF..00, then 7F..00 repeating
    float   servo_cmd[SERVO_COUNT];
    float   motor_cmd[MOTOR_COUNT];
    float   led_cmd[LED_COUNT];
};


struct SpiTxFrame
{
    uint8_t flags_out[FLAGS_COUNT];
    float encoder_pos[ENCODER_COUNT];
    float analog_angle[ANALOG_COUNT];
    uint8_t reset_reason;            // byte 40: esp_reset_reason() of this start
    uint8_t unexpected_reset_reason; // byte 41: last start not caused by RESET from the PC
    uint8_t padding[46];
};

#pragma pack(pop)

static_assert(sizeof(SpiRxFrame) == 88, "SpiRxFrame must be 88 bytes");
static_assert(sizeof(SpiTxFrame) == 88, "SpiTxFrame must be 88 bytes");
static_assert(offsetof(SpiTxFrame, reset_reason) == 40 && offsetof(SpiTxFrame, padding) == 42,
              "reset reason bytes must be 40-41");

struct SharedState
{
    SpiRxFrame rx;
    SpiTxFrame tx;

    // ZERO: set encoder[i] to the commanded value. Latched from an accepted frame
    // until input_task applies it exactly once; acknowledged in flags_out[5].
    uint8_t zero_request;
    float   zero_value[ENCODER_COUNT];
    uint8_t zero_done;   // applied and not requested again since

    // Commands came from an accepted PC frame. False after start: servo channels and relay stay off.
    bool commands_valid;

    SharedState()
    {
        commands_valid = false;
        std::memset(&rx, 0, sizeof(rx));
        std::memset(&tx, 0, sizeof(tx));
        zero_request = 0;
        std::memset(zero_value, 0, sizeof(zero_value));
        zero_done = 0;
    }
};



// System requests in SpiRxFrame::requests, honoured only with a valid requests_check.
constexpr uint8_t REQUEST_PROBE     = 0x01;
constexpr uint8_t REQUEST_RESET     = 0x02;
constexpr uint8_t REQUEST_RELAY_OFF = 0x04;
constexpr uint8_t REQUEST_TLC_OFF   = 0x08;
constexpr uint8_t REQUEST_SYNC      = 0x10;

// Set once a valid RESET request was received; never cleared until restart.
bool spi_reset_requested();
// Reset reason reporting: init once at start; mark right before esp_restart() on RESET from the PC,
// so that restart is not reported as unexpected.
void reset_reason_init();
void reset_reason_mark_requested();

// Latched errors, sent in flags_out[0] (bit 7 always 0). Cleared only by a restart.
// Any latched error: controller outputs zero, then the PCA is reset (relay off).
constexpr uint8_t ERROR_STOP_REQUEST = 0x01; // stopped on PC request (RELAY_OFF / TLC_OFF)
constexpr uint8_t ERROR_COMM         = 0x02; // synchronization / index / timeout
constexpr uint8_t ERROR_NAN          = 0x04; // NaN / Inf in a command
constexpr uint8_t ERROR_COMMAND      = 0x08; // command out of range / excessive jump
constexpr uint8_t ERROR_POSITION     = 0x10; // invalid position reading
constexpr uint8_t ERROR_HARDWARE     = 0x20; // PCA / I2C failure: relay switch-off NOT confirmed
                                             // (the PC then switches the other board's relay off)
constexpr uint8_t ERROR_PCA_ANOMALY  = 0x40; // PCA anomaly found and cleared, relay confirmed off:
                                             // relay on at start, latch-up, persistent I2C errors

void     error_latch(uint8_t bits);   // safe from any task
uint8_t  error_get();
uint32_t error_age_ms();              // time since the first latched error

// Transient warnings, sent in flags_out[6] (complement in [7], bit 7 always 0).
// A rejected frame does no harm; each bit stays set WARNING_HOLD_MS after its last
// occurrence. Persistent problems end in the communication timeout (ERROR_COMM).
constexpr uint8_t WARNING_BAD_CRC  = 0x01; // frame with wrong CRC rejected
constexpr uint8_t WARNING_BAD_PAIR = 0x02; // frame with invalid request pair rejected

void    warning_raise(uint8_t bits);  // safe from any task
uint8_t warning_get();

bool shared_state_init();
SharedState* shared_state_get_ptr();
SemaphoreHandle_t shared_state_get_mutex();

bool spi_init();
bool spi_prepare_initial_transaction(SharedState* state, SemaphoreHandle_t mutex);
bool spi_service(SharedState* state, SemaphoreHandle_t mutex);
//static void IRAM_ATTR cs_isr_handler(void* arg);
//static void spi_miso_tristate_init();

