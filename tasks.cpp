#include <cmath>
#include "spi_init.h"
#include "tasks.h"
#include "gpio_init.h"
#include "board_config.h"
#include "driver/uart.h"
#include "pca9685_servo.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"

static TaskHandle_t g_control_task_handle = nullptr;

static double g_pi_integral[APP_CONTROL_AXIS_COUNT] = {};
static double g_motor_control_out[APP_CONTROL_AXIS_COUNT] = {};

static TLC5947 g_tlc(
    (gpio_num_t)PIN_TLC_SCLK,
    (gpio_num_t)PIN_TLC_SIN,
    (gpio_num_t)PIN_TLC_XLAT
);

static EncoderInput g_encoders[APP_ENCODER_COUNT] = {
    EncoderInput(PCNT_UNIT_0, (gpio_num_t)PIN_ENC_1_A, (gpio_num_t)PIN_ENC_1_B, 10),
    EncoderInput(PCNT_UNIT_1, (gpio_num_t)PIN_ENC_2_A, (gpio_num_t)PIN_ENC_2_B, 10),
    EncoderInput(PCNT_UNIT_2, (gpio_num_t)PIN_ENC_3_A, (gpio_num_t)PIN_ENC_3_B, 10),
    EncoderInput(PCNT_UNIT_3, (gpio_num_t)PIN_ENC_4_A, (gpio_num_t)PIN_ENC_4_B, 10),
    EncoderInput(PCNT_UNIT_4, (gpio_num_t)PIN_ENC_5_A, (gpio_num_t)PIN_ENC_5_B, 10),
    EncoderInput(PCNT_UNIT_5, (gpio_num_t)PIN_ENC_6_A, (gpio_num_t)PIN_ENC_6_B, 10),
};

static AnalogAngleInput g_analog0(ADC2_CHANNEL_2);
static AnalogAngleInput g_analog1(ADC2_CHANNEL_3);
// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static double clamp_double(double v, double vmin, double vmax)
{
    if (v < vmin) return vmin;
    if (v > vmax) return vmax;
    return v;
}

static uint16_t motor_to_pwm12(double v)
{
    if (v < 0.0) v = -v;
    if (v > 4095.0) v = 4095.0;
    return static_cast<uint16_t>(v);
}

// ---------------------------------------------------------------------------
// Task implementations
// ---------------------------------------------------------------------------

bool input_init()
{
    // Allow encoder power rails to settle before starting PCNT
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int i = 0; i < APP_ENCODER_COUNT; ++i)
    {
        g_encoders[i].begin();
        g_encoders[i].setDirectionInverted(invert_encoder_array[i]);
        g_encoders[i].setMmPerPulse(encoder_units_per_pulse(i));
    }

    g_analog0.begin();
    g_analog1.begin();

    g_analog0.setAngleScale(ANALOG_ANGLE_SCALE[0]);
    g_analog1.setAngleScale(ANALOG_ANGLE_SCALE[1]);

    g_analog1.setAngleOffset(0.0);
    g_analog0.setAngleOffset(0.0);

    

    return true;
}

void input_task(void* arg)
{
    SharedState*      state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();

    TickType_t       last_wake = xTaskGetTickCount();
    const TickType_t period    = pdMS_TO_TICKS(20);

    // Encoder reading check: range and jump between samples (ZERO restarts the history).
    // Potentiometers (jaw pitch) are not checked here: their noise is too high.
    constexpr int checked = APP_ENCODER_COUNT < BOARD_ACTIVE_MOTOR_COUNT ? APP_ENCODER_COUNT : BOARD_ACTIVE_MOTOR_COUNT;
    float   previous_position[APP_ENCODER_COUNT] = {};
    bool    previous_valid[APP_ENCODER_COUNT]    = {};
    int64_t previous_us = esp_timer_get_time();

    while (true)
    {
        float encoder_local[APP_ENCODER_COUNT] = {};
        float analog_local[APP_ANALOG_COUNT]   = {};

        for (int i = 0; i < APP_ENCODER_COUNT; ++i)
        {
            g_encoders[i].update();
            encoder_local[i] = g_encoders[i].getPositionMm();
        }

        const int64_t now_us = esp_timer_get_time();
        double dt = static_cast<double>(now_us - previous_us) / 1e6;
        if (dt < JUMP_MIN_DT_S) dt = JUMP_MIN_DT_S;
        previous_us = now_us;
        for (int i = 0; i < checked; ++i)
        {
            const float v = encoder_local[i];
            if (!std::isfinite(v) || std::fabs(v) > AXIS_COMMAND_LIMIT[i])
                error_latch(ERROR_POSITION);
            else if (previous_valid[i] &&
                     std::fabs(v - previous_position[i]) > POSITION_JUMP_FACTOR * AXIS_MAX_SPEED[i] * dt)
                error_latch(ERROR_POSITION);
            previous_position[i] = v;
            previous_valid[i]    = true;
        }

        analog_local[0] = g_analog0.readAngleDeg();
        analog_local[1] = g_analog1.readAngleDeg();

        if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
        {
            for (int i = 0; i < APP_ENCODER_COUNT; ++i)
                state->tx.encoder_pos[i] = encoder_local[i];

            state->tx.analog_angle[0] = analog_local[0];
            state->tx.analog_angle[1] = analog_local[1];

            // ZERO latched by the SPI task: applied exactly once, then acknowledged.
            const uint8_t zero_mask = state->zero_request;
            for (int i = 0; i < APP_ENCODER_COUNT; ++i)
            {
                if (zero_mask & (1 << i))
                {
                    g_encoders[i].setPositionMm(state->zero_value[i]);
                    g_pi_integral[i] = 0.0;
                    state->tx.encoder_pos[i] = state->zero_value[i];
                    previous_position[i]     = state->zero_value[i];
                }
            }
            state->zero_done   |= zero_mask;
            state->zero_request = 0;

            xSemaphoreGive(mutex);
        }

        if (g_control_task_handle != nullptr)
            xTaskNotifyGive(g_control_task_handle);

        vTaskDelayUntil(&last_wake, period);
    }
}

void spi_slave_task(void* arg)
{
    SharedState*      state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();

    while (true)
    {
#ifndef ENABLE_PCA9685_SERVO
        // Without the PCA there is no relay to switch off first.
        if (spi_reset_requested()) {
            reset_reason_mark_requested();
            esp_restart();
        }
#endif
        //led_state = !led_state;
        //gpio_set_level(GPIO_NUM_2, led_state ? 1 : 0);
        spi_service(state, mutex);
    }
}

void control_task(void* arg)
{
    SharedState*      state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();

    while (true)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        double  target_local[APP_CONTROL_AXIS_COUNT]  = {};
        double  measured_local[APP_CONTROL_AXIS_COUNT] = {};
        double  control_local[APP_CONTROL_AXIS_COUNT]  = {};
        uint8_t jog_mask  = 0;
        uint8_t zero_mask = 0;

        if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
        {
            for (int i = 0; i < APP_CONTROL_AXIS_COUNT; ++i)
                target_local[i] = state->rx.motor_cmd[i];

            for (int i = 0; i < APP_ENCODER_COUNT; ++i)
                measured_local[i] = state->tx.encoder_pos[i];

            measured_local[6] = state->tx.analog_angle[0];
            measured_local[7] = state->tx.analog_angle[1];

            target_local[6] += ANALOG_ANGLE_OFFSET[0];
            target_local[7] += ANALOG_ANGLE_OFFSET[1];

            jog_mask  = state->rx.cmd_jog;
            zero_mask = state->rx.cmd_zero | state->zero_request;

            xSemaphoreGive(mutex);
        }

#ifdef CONTROL_BYPASS
        for (int i = 0; i < BOARD_ACTIVE_MOTOR_COUNT; ++i)
        {
            // 1. jog
            if (jog_mask & (1 << i))
                { control_local[i] = clamp_double(target_local[i], PI_OUTPUT_MIN_DUTYCYCLE[i], PI_OUTPUT_MAX_DUTYCYCLE[i]); continue; }

            // 2. direct command
            control_local[i] = clamp_double(target_local[i], PI_OUTPUT_MIN_DUTYCYCLE[i], PI_OUTPUT_MAX_DUTYCYCLE[i]);
        }

#else
        for (int i = 0; i < APP_CONTROL_AXIS_COUNT; ++i)
        {
            // 1. jog
            if (jog_mask & (1 << i))
                { control_local[i] = clamp_double(target_local[i], PI_OUTPUT_MIN_DUTYCYCLE[i], PI_OUTPUT_MAX_DUTYCYCLE[i]); continue; }

            double error = target_local[i] - measured_local[i];

            // 2. hysteresis
            if (std::abs(error) < HYSTERESIS[i])
                { control_local[i] = 0.0; continue; }

            // 3. increment integral; anti-windup: ki x integral limited to half the output range
            g_pi_integral[i] += error * APP_CONTROL_DT;
            if (g_pi_ki[i] > 0.0)
                g_pi_integral[i] = clamp_double(g_pi_integral[i],
                    PI_OUTPUT_MIN_DUTYCYCLE[i] / (2.0 * g_pi_ki[i]),
                    PI_OUTPUT_MAX_DUTYCYCLE[i] / (2.0 * g_pi_ki[i]));
            else
                g_pi_integral[i] = 0.0;   // no integral term: nothing to accumulate

            // 4. compute PI
            double output = g_pi_kp[i] * error + g_pi_ki[i] * g_pi_integral[i];

            // 5. deadzone compensation
            output += (error >= 0.0 ? DEAD_ZONE[i] : -DEAD_ZONE[i]);

            // 6. clamp
            control_local[i] = clamp_double(output, PI_OUTPUT_MIN_DUTYCYCLE[i], PI_OUTPUT_MAX_DUTYCYCLE[i]);

            // 7. cable mode override
            if (AXIS_MODE[i] == AxisMode::Cable && control_local[i] > 0.0)
            {
                control_local[i] = DEAD_ZONE[i];
                g_pi_integral[i] = 0.0;
            }
        }

#endif

        // ZERO frame / pending ZERO: motor_cmd is a position for the encoder, not a target or PWM.
        for (int i = 0; i < APP_ENCODER_COUNT; ++i)
            if (zero_mask & (1 << i)) { control_local[i] = 0.0; g_pi_integral[i] = 0.0; }

        // Latched error: zero outputs (the PCA task then switches the relay off).
        if (error_get() != 0)
        {
            for (int i = 0; i < APP_CONTROL_AXIS_COUNT; ++i)
            {
                control_local[i] = 0.0;
                g_pi_integral[i] = 0.0;
            }
        }

        if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
        {
            for (int i = 0; i < APP_CONTROL_AXIS_COUNT; ++i)
                g_motor_control_out[i] = control_local[i];
            xSemaphoreGive(mutex);
        }
    }
}


void tlc_task(void* arg)
{
    SharedState*      state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();

    TickType_t       last_wake = xTaskGetTickCount();
    const TickType_t period    = pdMS_TO_TICKS(TLC_UPDATE_PERIOD_MS);

    while (true)
    {
        double motor_local[APP_CONTROL_AXIS_COUNT] = {};
        float  led_local[APP_LED_COUNT]            = {};

        if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
        {
            for (int i = 0; i < APP_CONTROL_AXIS_COUNT; ++i)
                motor_local[i] = g_motor_control_out[i];

            for (int i = 0; i < APP_LED_COUNT; ++i)
                led_local[i] = state->rx.led_cmd[i];

            xSemaphoreGive(mutex);
        }

        for (int i = 0; i < 6; ++i)
        {
            const uint16_t pwm = motor_to_pwm12(motor_local[i]);
            if (motor_local[i] * motor_direction_array[i] >= 0.0) {
                g_tlc.setPWM(TLC_MOTOR_CH_A(i), pwm);
                g_tlc.setPWM(TLC_MOTOR_CH_B(i), 0);
            } else {
                g_tlc.setPWM(TLC_MOTOR_CH_A(i), 0);
                g_tlc.setPWM(TLC_MOTOR_CH_B(i), pwm);
            }
        }

#if BOARD_USES_LAST4_FOR_MOTORS
        for (int i = 6; i < 8; ++i)
        {
            const uint16_t pwm = motor_to_pwm12(motor_local[i]);
            if (motor_local[i] * motor_direction_array[i] >= 0.0) {
                g_tlc.setPWM(TLC_MOTOR_CH_A(i), pwm);
                g_tlc.setPWM(TLC_MOTOR_CH_B(i), 0);
            } else {
                g_tlc.setPWM(TLC_MOTOR_CH_A(i), 0);
                g_tlc.setPWM(TLC_MOTOR_CH_B(i), pwm);
            }
        }
#else
        for (int i = 0; i < APP_LED_COUNT; ++i)
        {
            uint16_t pwm = 0;
            if (led_local[i] > 0.0f)
            {
                if (led_local[i] <= 1.0f)
                    pwm = static_cast<uint16_t>(led_local[i] * 4095.0f);
                else
                    pwm = TLC5947::clamp(static_cast<uint16_t>(led_local[i]));
            }
            g_tlc.setPWM(TLC_LED_CH(i), pwm);
        }
#endif

        g_tlc.write();

        vTaskDelayUntil(&last_wake, period);
    }
}

#ifdef ENABLE_PCA9685_SERVO
void pca_servo_task(void* arg)
{
    SharedState*      state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();

    TickType_t       last_wake = xTaskGetTickCount();
    const TickType_t period    = pdMS_TO_TICKS(20);
    bool pca_off = false;   // PCA reset confirmed: no more I2C until restart
    int  check_cycle = 0;
    int  bus_errors  = 0;   // consecutive failed checks (one is tolerated and retried)

    while (true)
    {
        if (spi_reset_requested())
        {
            // RESET from PC: no further servo / relay writes. Restart only after
            // the PCA reset is confirmed (relay off); otherwise latch, stay alive, retry.
            if (pca9685_shutdown()) {
                reset_reason_mark_requested();
                esp_restart();
            }
            error_latch(ERROR_HARDWARE);
        }
        else if (error_get() != 0)
        {
            // Latched error: once the TLC has written zero outputs, reset the PCA
            // (servos and relay off). Failure is a hardware error; keep retrying.
            if (!pca_off && error_age_ms() >= ERROR_RELAY_OFF_DELAY_MS)
            {
                pca_off = pca9685_shutdown();
                if (!pca_off)
                    error_latch(ERROR_HARDWARE);
            }
        }
        else
        {
            pca9685_servo_update(state, mutex);

            // Periodic register check (latch-up). A changed pattern, or an I2C error twice
            // in a row, switches everything off at once: relay off confirmed -> anomaly,
            // not confirmed -> hardware error (the PC then switches the other relay off).
            if (++check_cycle >= PCA_CHECK_PERIOD_CYCLES)
            {
                check_cycle = 0;
                const PcaCheck check = pca9685_check();
                if (check == PcaCheck::Ok)
                {
                    bus_errors = 0;
                }
                else if (check == PcaCheck::Corrupted || ++bus_errors >= 2)
                {
                    pca_off = pca9685_shutdown();
                    error_latch(pca_off ? ERROR_PCA_ANOMALY : ERROR_HARDWARE);
                }
            }
        }
        vTaskDelayUntil(&last_wake, period);
    }
}
#endif

// ---------------------------------------------------------------------------
// Task creation
//
// Core 0:
//   spi_slave_task  priority 5  — never miss a master frame
//   tlc_task        priority 3  — periodic TLC update every 17ms
//
// Core 1:
//   control_task    priority 4  — woken by input_task every 5ms
//   input_task      priority 3  — reads encoders/ADC every 5ms
// ---------------------------------------------------------------------------

bool tasks_start()
{
    BaseType_t ok;

    ok = xTaskCreatePinnedToCore(
        spi_slave_task, "spi_slave",
        4096, nullptr, 5, nullptr, 0);
    if (ok != pdPASS) return false;

    ok = xTaskCreatePinnedToCore(
        tlc_task, "tlc",
        4096, nullptr, 3, nullptr, 0);
    if (ok != pdPASS) return false;

    ok = xTaskCreatePinnedToCore(
    control_task, "control",
    4096, nullptr, 4, &g_control_task_handle, 1);  // capture it at creation    
    if (ok != pdPASS) return false;

    ok = xTaskCreatePinnedToCore(
        input_task, "input",
        4096, nullptr, 3, nullptr, 1);
    if (ok != pdPASS) return false;

#ifdef ENABLE_PCA9685_SERVO
    ok = xTaskCreatePinnedToCore(
        pca_servo_task, "pca_servo",
        4096, nullptr, 3, nullptr, 1);
    if (ok != pdPASS) return false;
#endif

    return true;
}

TaskHandle_t tasks_get_control_task_handle()
{
    return g_control_task_handle;
}

void robot_app_setup()
{
    reset_reason_init();
    vTaskDelay(pdMS_TO_TICKS(1000));
    uart_driver_delete(UART_NUM_0);
    gpio_init_basic();

    if (!shared_state_init()) { while(true) vTaskDelay(pdMS_TO_TICKS(100)); }
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!g_tlc.begin())       { while(true) vTaskDelay(pdMS_TO_TICKS(100)); }
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!input_init())         { while(true) vTaskDelay(pdMS_TO_TICKS(100)); }
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!spi_init())           { while(true) vTaskDelay(pdMS_TO_TICKS(100)); }

#ifdef ENABLE_PCA9685_SERVO
    // A PCA problem does not stop the start: it is latched and reported to the PC,
    // the PCA task keeps the relay off.
    const uint8_t pca_error = pca9685_servo_init();
    if (pca_error) error_latch(pca_error);
#endif

    // No transaction is queued here: spi_service() queues the first frame (index FF)
    // itself, so it is not followed by a gap without a queued transaction.

    SharedState* state = shared_state_get_ptr();
    SemaphoreHandle_t mutex = shared_state_get_mutex();
    if (xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE)
    {
        memset(&state->rx, 0, sizeof(state->rx));
        xSemaphoreGive(mutex);
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    if (tasks_start())
    {
        ALL_GOOD_BRO = 4095;
    }
}