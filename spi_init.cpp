#include "spi_init.h"
#include "board_config.h"

#include <string.h>
#include <stddef.h>
#include <cmath>
#include "driver/spi_slave.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_attr.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define SPI_DEBUG_PATTERN 0

//static spi_slave_transaction_t g_transaction = {};
static SpiRxFrame* g_rx_buffer = nullptr;
static SpiTxFrame* g_tx_buffer = nullptr;
static bool g_transaction_queued = false;

// ESP frame index: FF..00 once after boot, then 7F..00 repeating.
// A value >= 0x80 after the first pass means the ESP has restarted.
static uint8_t g_tx_sequence = 0xFF;

static volatile bool g_reset_requested = false;

bool spi_reset_requested()
{
    return g_reset_requested;
}

// Reset reason. RTC_NOINIT memory survives a software restart (not a power loss), so the
// reason of the last restart that was not a RESET from the PC is kept across our RESETs.
static constexpr uint32_t RESET_RECORD_VALID     = 0x52535231; // record holds a reason
static constexpr uint32_t RESET_RECORD_REQUESTED = 0x52535251; // valid + next restart is ours
RTC_NOINIT_ATTR static uint32_t g_reset_record;
RTC_NOINIT_ATTR static uint32_t g_unexpected_reason_store;
static uint8_t g_reset_reason = 0;
static uint8_t g_unexpected_reason = 0;

void reset_reason_init()
{
    const esp_reset_reason_t reason = esp_reset_reason();
    const bool valid     = g_reset_record == RESET_RECORD_VALID || g_reset_record == RESET_RECORD_REQUESTED;
    const bool requested = g_reset_record == RESET_RECORD_REQUESTED && reason == ESP_RST_SW;
    if (!requested)  g_unexpected_reason_store = static_cast<uint32_t>(reason);
    else if (!valid) g_unexpected_reason_store = 0;
    g_reset_record      = RESET_RECORD_VALID;
    g_reset_reason      = static_cast<uint8_t>(reason);
    g_unexpected_reason = static_cast<uint8_t>(g_unexpected_reason_store);
}

void reset_reason_mark_requested()
{
    g_reset_record = RESET_RECORD_REQUESTED;
}

static portMUX_TYPE g_error_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t g_errors = 0;
static int64_t g_error_time_us = 0;

void error_latch(uint8_t bits)
{
    portENTER_CRITICAL(&g_error_mux);
    if (g_errors == 0 && (bits & 0x7F)) g_error_time_us = esp_timer_get_time();
    g_errors |= bits & 0x7F;
    portEXIT_CRITICAL(&g_error_mux);
}

uint8_t error_get()
{
    return g_errors;
}

uint32_t error_age_ms()
{
    if (g_errors == 0) return 0;
    return static_cast<uint32_t>((esp_timer_get_time() - g_error_time_us) / 1000);
}

static int64_t g_warning_time_us[7] = {};   // last occurrence of each warning bit, 0 = never

void warning_raise(uint8_t bits)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&g_error_mux);
    for (int b = 0; b < 7; ++b)
        if (bits & (1u << b)) g_warning_time_us[b] = now;
    portEXIT_CRITICAL(&g_error_mux);
}

uint8_t warning_get()
{
    const int64_t now = esp_timer_get_time();
    uint8_t bits = 0;
    portENTER_CRITICAL(&g_error_mux);
    for (int b = 0; b < 7; ++b)
        if (g_warning_time_us[b] != 0 && now - g_warning_time_us[b] < int64_t(WARNING_HOLD_MS) * 1000)
            bits |= 1u << b;
    portEXIT_CRITICAL(&g_error_mux);
    return bits;
}

// Communication timeout: armed by the first valid frame after boot.
static int64_t g_last_valid_frame_us = 0;

// Index check: the PC sends the index it expects from the ESP in the same exchange.
// FF means the PC is not synchronized (reset / synchronization): no check.
static bool g_index_synced = false;

// Command jump check: previous position command per axis.
static float   g_prev_command[MOTOR_COUNT] = {};
static bool    g_prev_command_valid[MOTOR_COUNT] = {};
static int64_t g_prev_frame_us = 0;



//Ave Maria, gratia plena,
///Dominus tecum, benedicta tu in mulieribus,
//et benedictus fructus ventris tui, Iesus.
//Sancta Maria, Mater Dei,
//ora pro nobis peccatoribus,
//nunc, et in hora mortis nostrae.
//Amen.

static void IRAM_ATTR cs_isr_handler(void* arg)
{
    if (gpio_get_level(GPIO_NUM_5) == 0)
    {
        gpio_set_direction(GPIO_NUM_19, GPIO_MODE_OUTPUT);
        gpio_matrix_out(GPIO_NUM_19, HSPIQ_OUT_IDX, false, false);
    }
    else
    {
        gpio_matrix_out(GPIO_NUM_19, SIG_GPIO_OUT_IDX, false, false);
        gpio_set_direction(GPIO_NUM_19, GPIO_MODE_INPUT);
    }
}


// static void spi_miso_tristate_init()
// {
//     gpio_config_t io = {};
//     io.pin_bit_mask = (1ULL << GPIO_NUM_5);
//     io.mode         = GPIO_MODE_INPUT;
//     io.intr_type    = GPIO_INTR_ANYEDGE;
//     gpio_config(&io);

//     gpio_install_isr_service(0);
//     gpio_isr_handler_add(GPIO_NUM_5, cs_isr_handler, nullptr);
// }

static void spi_miso_tristate_init()
{
    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << GPIO_NUM_5);
    io.mode         = GPIO_MODE_INPUT;
    io.intr_type    = GPIO_INTR_ANYEDGE;
    gpio_config(&io);

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return;  // real failure

    gpio_isr_handler_add(GPIO_NUM_5, cs_isr_handler, nullptr);
}










// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Identical copy in the PC application.
static uint16_t crc16_update(uint16_t crc, const uint8_t* data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

// PC -> ESP: only the fields the PC sets: cmd_zero, cmd_jog (bytes 1-2) and
// requests .. motor_cmd (bytes 5-71). Excluded: DMA dummy, the CRC itself, led_cmd.
static uint16_t spi_rx_crc(const SpiRxFrame& f)
{
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&f);
    uint16_t crc = 0xFFFF;
    crc = crc16_update(crc, p + offsetof(SpiRxFrame, cmd_zero), 2);
    crc = crc16_update(crc, p + offsetof(SpiRxFrame, requests),
                       offsetof(SpiRxFrame, led_cmd) - offsetof(SpiRxFrame, requests));
    return crc;
}

// ESP -> PC: status pair and index (bytes 0-2), ZERO acknowledgment and warning pair
// (bytes 5-7), encoders, analog angles and reset reasons (bytes 8-41).
// Excluded: the CRC itself (flags_out[3..4]), padding.
static uint16_t spi_tx_crc(const SpiTxFrame& f)
{
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&f);
    uint16_t crc = 0xFFFF;
    crc = crc16_update(crc, p, 3);
    crc = crc16_update(crc, p + 5, 3);
    crc = crc16_update(crc, p + offsetof(SpiTxFrame, encoder_pos),
                       offsetof(SpiTxFrame, padding) - offsetof(SpiTxFrame, encoder_pos));
    return crc;
}

static void spi_fill_tx_from_shared(SharedState* state, SemaphoreHandle_t mutex)
{
    SpiTxFrame local_tx = {};

    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE) {
        for (int i = 0; i < ENCODER_COUNT; ++i) {
            local_tx.encoder_pos[i] = state->tx.encoder_pos[i];
        }

        for (int i = 0; i < ANALOG_COUNT; ++i) {
            local_tx.analog_angle[i] = state->tx.analog_angle[i];
        }

        for (int i = 0; i < FLAGS_COUNT; ++i) {
            local_tx.flags_out[i] = state->tx.flags_out[i];
        }

        local_tx.flags_out[5] = state->zero_done;   // ZERO acknowledgment

        xSemaphoreGive(mutex);
    }

    // Status pair: latched errors and their complement (bit 7 always 0).
    local_tx.flags_out[0] = error_get();
    local_tx.flags_out[1] = local_tx.flags_out[0] ^ 0x7F;
    local_tx.flags_out[2] = g_tx_sequence;
    // Warning pair: transient warnings and their complement (bit 7 always 0).
    local_tx.flags_out[6] = warning_get();
    local_tx.flags_out[7] = local_tx.flags_out[6] ^ 0x7F;
    local_tx.reset_reason = g_reset_reason;
    local_tx.unexpected_reset_reason = g_unexpected_reason;

    const uint16_t crc = spi_tx_crc(local_tx);
    local_tx.flags_out[3] = static_cast<uint8_t>(crc);
    local_tx.flags_out[4] = static_cast<uint8_t>(crc >> 8);

    memcpy(g_tx_buffer, &local_tx, sizeof(SpiTxFrame));
}


// Checks of an accepted frame: index, NaN / Inf, command range and jump.
// Violations are latched errors (frame integrity was already verified by CRC).
static void spi_check_frame(const SpiRxFrame& f, uint8_t sent_index)
{
    // Index: the PC sends the index this ESP sent in the same exchange.
    // A mismatch after synchronization, or a running PC index received by an ESP
    // that has not synchronized since boot (unexpected restart), is an error.
    if (f.sequence == 0xFF) {
        g_index_synced = false;
    } else if (!g_index_synced && f.sequence == sent_index) {
        g_index_synced = true;
    } else if (f.sequence != sent_index) {
        error_latch(ERROR_COMM);
    }

    for (int i = 0; i < SERVO_COUNT; ++i)
        if (!std::isfinite(f.servo_cmd[i])) error_latch(ERROR_NAN);

    const int64_t now = esp_timer_get_time();
    double dt = static_cast<double>(now - g_prev_frame_us) / 1e6;
    if (dt < JUMP_MIN_DT_S) dt = JUMP_MIN_DT_S;
    g_prev_frame_us = now;

    for (int i = 0; i < BOARD_ACTIVE_MOTOR_COUNT; ++i) {
        const float v    = f.motor_cmd[i];
        const bool  jog  = f.cmd_jog & (1u << i);
        const bool  zero = i < APP_ENCODER_COUNT && (f.cmd_zero & (1u << i));
        if (!std::isfinite(v)) {
            error_latch(ERROR_NAN);
        } else if (jog) {
            // PWM; the jaw pitch controller adds its angle offset also in JOG.
            const float offset = i >= APP_ENCODER_COUNT ? ANALOG_ANGLE_OFFSET[i - APP_ENCODER_COUNT] : 0.0f;
            if (std::fabs(v + offset) > 4095.0f) error_latch(ERROR_COMMAND);
        } else if (std::fabs(v) > AXIS_COMMAND_LIMIT[i]) {
            error_latch(ERROR_COMMAND);
        } else if (!zero && g_prev_command_valid[i] &&
                   std::fabs(v - g_prev_command[i]) > AXIS_JUMP_FACTOR[i] * AXIS_MAX_SPEED[i] * dt) {
            error_latch(ERROR_COMMAND);
        }
        g_prev_command[i]       = v;
        g_prev_command_valid[i] = std::isfinite(v) && !jog && !zero;
    }
}

static void spi_copy_rx_to_shared(SharedState* state, SemaphoreHandle_t mutex, uint8_t sent_index)
{
    const SpiRxFrame* offset_buffer = reinterpret_cast<const SpiRxFrame*>(
        reinterpret_cast<const uint8_t*>(g_rx_buffer) + 1);

    // Frame integrity: wrong CRC or an invalid request pair rejects the whole frame
    // (commands and requests); previous values stay. Only a transient warning.
    const uint16_t crc = spi_rx_crc(*offset_buffer);
    if (offset_buffer->crc[0] != static_cast<uint8_t>(crc) ||
        offset_buffer->crc[1] != static_cast<uint8_t>(crc >> 8)) {
        warning_raise(WARNING_BAD_CRC);
        return;
    }
    // Request pair: bit 7 zero in both, check = requests ^ 0x7F.
    const uint8_t requests = offset_buffer->requests;
    const uint8_t check    = offset_buffer->requests_check;
    if ((requests & 0x80) || (check & 0x80) || (requests ^ check) != 0x7F) {
        warning_raise(WARNING_BAD_PAIR);
        return;
    }

    g_last_valid_frame_us = esp_timer_get_time();
    spi_check_frame(*offset_buffer, sent_index);

    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE) {
        for (int i = 0; i < SERVO_COUNT; ++i) {
            state->rx.servo_cmd[i] = offset_buffer->servo_cmd[i];
        }

        for (int i = 0; i < MOTOR_COUNT; ++i) {
            state->rx.motor_cmd[i] = offset_buffer->motor_cmd[i];
        }

        for (int i = 0; i < LED_COUNT; ++i) {
            state->rx.led_cmd[i] = offset_buffer->led_cmd[i];
        }

        // for (int i = 0; i < FLAGS_COUNT; ++i) {
        //     state->rx.flags_in[i] = offset_buffer->flags_in[i];
        // }
        memcpy(&state->rx, offset_buffer, sizeof(SpiRxFrame));
        state->commands_valid = true;   // servos and relay may be driven from now on

        if (requests & REQUEST_RESET) {
            g_reset_requested = true;   // executed by the PCA task, between I2C transactions
        }
        if (requests & (REQUEST_RELAY_OFF | REQUEST_TLC_OFF)) {
            error_latch(ERROR_STOP_REQUEST);   // outputs zero, relay off, until RESET
        }

        // ZERO: latched until input_task applies it (a later frame cannot cancel it).
        const uint8_t zero = state->rx.cmd_zero & ((1u << ENCODER_COUNT) - 1);
        if (zero) {
            for (int i = 0; i < ENCODER_COUNT; ++i)
                if (zero & (1u << i)) state->zero_value[i] = state->rx.motor_cmd[i];
            state->zero_request |= zero;
            state->zero_done    &= ~zero;
        }

        xSemaphoreGive(mutex);
    }
}

static bool spi_queue_next_transaction()
{
    static spi_slave_transaction_t t = {};
    memset(&t, 0, sizeof(t));

    t.length    = sizeof(SpiTxFrame) * 8;
    t.tx_buffer = g_tx_buffer;
    t.rx_buffer = g_rx_buffer;

    esp_err_t err = spi_slave_queue_trans(HSPI_HOST, &t, 0);
    if (err != ESP_OK) {
        return false;
    }

    g_transaction_queued = true;
    return true;
}

bool spi_init()
{
    // Allocate DMA-capable buffers — plain static variables are NOT safe for DMA
    g_rx_buffer = static_cast<SpiRxFrame*>(
        heap_caps_malloc(sizeof(SpiRxFrame), MALLOC_CAP_DMA));

    g_tx_buffer = static_cast<SpiTxFrame*>(
    heap_caps_malloc(sizeof(SpiTxFrame), MALLOC_CAP_DMA));
    //g_tx_buffer = static_cast<SpiTxFrame*>(
    //heap_caps_malloc(sizeof(SpiTxFrame) + 4, MALLOC_CAP_DMA)); // extra byte as a treat, so it doesn't get upset
                                                               // esp gubi pierwszy bajt od esp
    if (!g_rx_buffer || !g_tx_buffer) {
        return false;
    }

    memset(g_rx_buffer, 0, sizeof(SpiRxFrame));

#if SPI_DEBUG_PATTERN
    for (size_t i = 0; i < sizeof(SpiTxFrame); ++i) {
        reinterpret_cast<uint8_t*>(g_tx_buffer)[i] = (i % 2) ? 0xAA : 0x55;
    }
#else
    memset(g_tx_buffer, 0, sizeof(SpiTxFrame));
#endif

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num     = PIN_SPI_MOSI;
    buscfg.miso_io_num     = PIN_SPI_MISO;
    buscfg.sclk_io_num     = PIN_SPI_SCLK;
    buscfg.quadwp_io_num   = -1;
    buscfg.quadhd_io_num   = -1;
    //buscfg.max_transfer_sz = sizeof(SpiRxFrame);

    spi_slave_interface_config_t slvcfg = {};
    slvcfg.mode          = 0;
    slvcfg.spics_io_num  = PIN_SPI_CS;
    slvcfg.queue_size    = 1;


    esp_err_t err = spi_slave_initialize(HSPI_HOST, &buscfg, &slvcfg, 1);
    if (err != ESP_OK) {
        return false;
    }

    g_transaction_queued = false;

    spi_miso_tristate_init(); // ave maria, zapobiega wzajemnemu brużdzeniu przez esp32 
    return true;
}

bool spi_prepare_initial_transaction(SharedState* state, SemaphoreHandle_t mutex)
{
    if (!state || !mutex) {
        return false;
    }

    #if SPI_DEBUG_PATTERN
    for (size_t i = 0; i < sizeof(SpiTxFrame); ++i)
        reinterpret_cast<uint8_t*>(g_tx_buffer)[i] = (i % 2) ? 0xAA : 0x55;
#else
    spi_fill_tx_from_shared(state, mutex);
#endif  
    return spi_queue_next_transaction();
}


bool spi_service(SharedState* state, SemaphoreHandle_t mutex)
{
    if (!state || !mutex) {
        return false;
    }

    // Communication timeout: no valid frame for COMM_TIMEOUT_MS (no frames or only
    // rejected ones). Armed by the first valid frame after boot.
    if (g_last_valid_frame_us != 0 &&
        esp_timer_get_time() - g_last_valid_frame_us > int64_t(COMM_TIMEOUT_MS) * 1000) {
        error_latch(ERROR_COMM);
    }

    if (!g_transaction_queued) {
        spi_fill_tx_from_shared(state, mutex);
        return spi_queue_next_transaction();
    }

    spi_slave_transaction_t* finished_trans = nullptr;
    esp_err_t err = spi_slave_get_trans_result(HSPI_HOST, &finished_trans, 10);

    if (err == ESP_ERR_TIMEOUT) {
        vTaskDelay(pdMS_TO_TICKS(10));
        return false;
    }

    if (err != ESP_OK) {
        g_transaction_queued = false;
        return false;
    }

    g_transaction_queued = false;

    // A zero-length transaction (CS pulse without clock) is not a frame:
    // no index step, RX data not used.
    if (finished_trans->trans_len == 0) {
        spi_fill_tx_from_shared(state, mutex);
        return spi_queue_next_transaction();
    }

    // Frame with the current index was sent; the next one gets the following index.
    const uint8_t sent_index = g_tx_sequence;
    g_tx_sequence = g_tx_sequence ? static_cast<uint8_t>(g_tx_sequence - 1) : 0x7F;

    spi_copy_rx_to_shared(state, mutex, sent_index);
    spi_fill_tx_from_shared(state, mutex);

    return spi_queue_next_transaction();
}



// ---------------------------------------------------------------------------
// Shared state
// ---------------------------------------------------------------------------

static SharedState g_shared_state = {};
static SemaphoreHandle_t g_shared_mutex = nullptr;

bool shared_state_init()
{
    memset(&g_shared_state, 0, sizeof(g_shared_state));
    g_shared_mutex = xSemaphoreCreateMutex();
    return (g_shared_mutex != nullptr);
}

SharedState* shared_state_get_ptr()
{
    return &g_shared_state;
}

SemaphoreHandle_t shared_state_get_mutex()
{
    return g_shared_mutex;
}



