#include <Arduino.h>

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
}

#include "spi_init.h"
#include "tasks.h"
#include "gpio_init.h"
#include "board_config.h"


#include <Arduino.h>

extern void robot_app_setup();

void setup()
{
    Serial.end();
    robot_app_setup();
}

void loop()
{
    vTaskDelay(portMAX_DELAY);
}



