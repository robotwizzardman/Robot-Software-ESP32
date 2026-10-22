#include "pca9685_servo.h"
#include "board_config.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

static Adafruit_PWMServoDriver g_pwm(PCA9685_I2C_ADDR);
static bool g_pca_initialized = false;
int ALL_GOOD_BRO = 0;


static uint16_t servo_us_to_ticks(float us)
{
    if (us < PCA9685_SERVO_MIN_US) 
    {
        us = PCA9685_SERVO_MIN_US;
    }

    if (us > PCA9685_SERVO_MAX_US) 
    {
        us = PCA9685_SERVO_MAX_US;
    }

    return static_cast<uint16_t>((us * 4096.0f) / 20000.0f);
}

static float servo_cmd_to_us(float cmd)
{
    if (cmd < 0.0f) cmd = 0.0f;
    if (cmd > 180.0f) cmd = 180.0f;

    return PCA9685_SERVO_MIN_US +
           (cmd / 180.0f) * (PCA9685_SERVO_MAX_US - PCA9685_SERVO_MIN_US);
}

static bool pca9685_read8(uint8_t reg, uint8_t& value)
{
    Wire.beginTransmission(PCA9685_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission() != 0) return false;
    if (Wire.requestFrom((uint8_t)PCA9685_I2C_ADDR, (uint8_t)1) != 1) return false;
    value = Wire.read();
    return true;
}

// Register addresses (datasheet tables 4, 7).
static constexpr uint8_t REG_MODE1     = 0x00;
static constexpr uint8_t REG_MODE2     = 0x01;
static constexpr uint8_t REG_PRE_SCALE = 0xFE;
static constexpr uint8_t channel_base(int ch) { return static_cast<uint8_t>(0x06 + 4 * ch); }

// Expected pattern after configuration, compared by the periodic check.
static uint8_t g_expected_mode1    = 0;   // without RESTART (bit 7)
static uint8_t g_expected_mode2    = 0;
static uint8_t g_expected_prescale = 0;

static bool pca9685_reset_verified();

uint8_t pca9685_servo_init()
{
    if (g_pca_initialized) return 0;  // already done

    // Bus check: core 1.0.6 begin() checks SDA/SCL, clocks SCL up to 9 times
    // to free a hung slave and fails if the bus stays busy.
    if (!Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL)) return ERROR_HARDWARE;

    // Relay state before the reset. On (full ON, oscillator running) means the ESP
    // restarted without switching it off, e.g. after a crash.
    const uint8_t relay = channel_base(PCA9685_RELAY_CHANNEL);
    uint8_t mode1 = 0, relay_on_h = 0, relay_off_h = 0;
    if (!pca9685_read8(REG_MODE1, mode1) || !pca9685_read8(relay + 1, relay_on_h) ||
        !pca9685_read8(relay + 3, relay_off_h)) return ERROR_HARDWARE;
    const bool relay_was_on = !(mode1 & 0x10) && (relay_on_h & 0x10) && !(relay_off_h & 0x10);

    // Clean start: orderly off and SWRST (also clears a sticky EXTCLK or a corrupted MODE2).
    if (!pca9685_reset_verified()) return ERROR_HARDWARE;

    g_pwm.begin();
    g_pwm.setPWMFreq(PCA9685_SERVO_FREQ_HZ);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Expected pattern: oscillator on, internal clock, MODE2 at its reset value
    // (the library does not write it), valid prescaler.
    if (!pca9685_read8(REG_MODE1, g_expected_mode1) || !pca9685_read8(REG_MODE2, g_expected_mode2) ||
        !pca9685_read8(REG_PRE_SCALE, g_expected_prescale)) {
        return pca9685_shutdown() ? ERROR_PCA_ANOMALY : ERROR_HARDWARE;
    }
    g_expected_mode1 &= 0x7F;
    if ((g_expected_mode1 & 0x50) || g_expected_mode2 != 0x04 || g_expected_prescale < 3) {
        return pca9685_shutdown() ? ERROR_PCA_ANOMALY : ERROR_HARDWARE;
    }

    g_pca_initialized = true;
    return relay_was_on ? ERROR_PCA_ANOMALY : 0;
}

PcaCheck pca9685_check()
{
    const uint8_t sentinel = channel_base(PCA9685_SENTINEL_CHANNEL);
    uint8_t mode1 = 0, mode2 = 0, prescale = 0, on_h = 0, off_h = 0;
    if (!pca9685_read8(REG_MODE1, mode1) || !pca9685_read8(REG_MODE2, mode2) ||
        !pca9685_read8(REG_PRE_SCALE, prescale) ||
        !pca9685_read8(sentinel + 1, on_h) || !pca9685_read8(sentinel + 3, off_h)) {
        return PcaCheck::BusError;
    }
    if ((mode1 & 0x7F) != g_expected_mode1 || mode2 != g_expected_mode2 || prescale != g_expected_prescale)
        return PcaCheck::Corrupted;
    // A corrupted write (e.g. ALL_LED or a wrong channel) shows up on the unused channel.
    if ((on_h & 0x10) || !(off_h & 0x10))
        return PcaCheck::Corrupted;
    return PcaCheck::Ok;
}

bool pca9685_shutdown()
{
    // Bus check: core 1.0.6 begin() checks SDA/SCL, clocks SCL up to 9 times
    // to free a hung slave and fails if the bus stays busy.
    if (!Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL)) return false;
    if (!pca9685_reset_verified()) return false;

    // Release the line (the ESP restarts or the PCA stays off until RESET).
    pinMode(PIN_I2C_SDA, INPUT);
    pinMode(PIN_I2C_SCL, INPUT);
    return true;
}

// Orderly off, SWRST and readback of the power-up values (relay channel full OFF).
static bool pca9685_reset_verified()
{
    // Orderly shutdown first (datasheet p.15, footnote 1): ALL_LED_OFF_H full OFF.
    // LEDn changes are applied at the end of the cycle, so no servo pulse is cut short.
    // SWRST acts immediately and could truncate a running pulse (servo jerk).
    Wire.beginTransmission(PCA9685_I2C_ADDR);
    Wire.write((uint8_t)0xFD);  // ALL_LED_OFF_H
    Wire.write((uint8_t)0x10);  // full OFF
    if (Wire.endTransmission() != 0) return false;
    vTaskDelay(pdMS_TO_TICKS(25));  // more than one 20 ms PWM period

    // SWRST Call (datasheet 7.6): General Call address 00h, data byte 06h.
    // A missing acknowledge aborts the reset.
    Wire.beginTransmission((uint8_t)0x00);
    Wire.write((uint8_t)0x06);
    if (Wire.endTransmission() != 0) return false;
    vTaskDelay(pdMS_TO_TICKS(2));

    // Power-up values: MODE1 = SLEEP | ALLCALL, relay channel full OFF.
    // Auto-increment is off after reset, so registers are read one by one.
    const uint8_t relay = 0x06 + 4 * PCA9685_RELAY_CHANNEL;
    const uint8_t expected[][2] = {
        { 0x00,      0x11 },  // MODE1
        { relay + 0, 0x00 },  // ON_L
        { relay + 1, 0x00 },  // ON_H: full ON cleared
        { relay + 2, 0x00 },  // OFF_L
        { relay + 3, 0x10 },  // OFF_H: full OFF set
    };
    for (const auto& reg : expected) {
        uint8_t value = 0;
        if (!pca9685_read8(reg[0], value) || value != reg[1]) return false;
    }
    return true;
}

void pca9685_servo_update(SharedState* state, SemaphoreHandle_t mutex)
{
    if (!g_pca_initialized) return;

    float servo_local[SERVO_COUNT] = {};
    bool commands_valid = false;

    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE) {
        for (int i = 0; i < SERVO_COUNT; ++i) {
            servo_local[i] = state->rx.servo_cmd[i];
        }
        commands_valid = state->commands_valid;
        xSemaphoreGive(mutex);
    }

    // Nothing is driven until the PC sent an accepted frame: after a start the servo
    // channels stay off (no jump to 90 deg) and the relay stays off (contactor open).
    if (!commands_valid) return;

    for (int i = 0; i < SERVO_COUNT; ++i)
    {
        const float us = servo_cmd_to_us(servo_local[i]+ SERVO_OFFSET[i]);
        const uint16_t ticks = servo_us_to_ticks(us);

    #if defined(BOARD_VARIANT_NECK)
        g_pwm.setPWM(i + 1, 0, ticks);  // channels 1-8
    #else
        g_pwm.setPWM(14 - i, 0, ticks);  // channels 14 down to 7
    #endif
    }

    g_pwm.setPin(PCA9685_RELAY_CHANNEL, ALL_GOOD_BRO);
}