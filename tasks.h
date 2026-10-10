#pragma once

#include "spi_init.h"
#include "gpio_init.h"
#include "tlc5947.h"
#include "encoder_input.h"
#include "analog_angle_input.h"
#include "board_config.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

bool         tasks_start();
TaskHandle_t tasks_get_control_task_handle();
void         robot_app_setup();
