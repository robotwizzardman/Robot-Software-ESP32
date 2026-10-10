#include "board_config.h"
#include "driver/gpio.h"

void gpio_init_basic()
{
    gpio_config_t io_conf = {};

    // ===== Encoder inputs =====
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE; // ważne dla GPIO12
    io_conf.intr_type = GPIO_INTR_DISABLE;

    io_conf.pin_bit_mask =
        (1ULL << PIN_ENC_1_A) |
        (1ULL << PIN_ENC_1_B) |
        (1ULL << PIN_ENC_2_A) |
        (1ULL << PIN_ENC_2_B) |
        (1ULL << PIN_ENC_3_A) |
        (1ULL << PIN_ENC_3_B) |
        (1ULL << PIN_ENC_4_A) |
        (1ULL << PIN_ENC_4_B) |
        (1ULL << PIN_ENC_5_A) |
        (1ULL << PIN_ENC_5_B) |
        (1ULL << PIN_ENC_6_A) |
        (1ULL << PIN_ENC_6_B);

    gpio_config(&io_conf);
}

