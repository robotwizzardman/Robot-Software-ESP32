#pragma once

#include "spi_init.h"

// Bus check, relay state check, SWRST, configuration and expected register pattern.
// Returns error bits to latch: 0, ERROR_PCA_ANOMALY (e.g. relay was on at start; PCA
// reset, relay off) or ERROR_HARDWARE (relay switch-off not confirmed).
uint8_t pca9685_servo_init();
void pca9685_servo_update(SharedState* state, SemaphoreHandle_t mutex);

// Periodic check: MODE1 / MODE2 / PRE_SCALE as configured, unused channel full OFF.
enum class PcaCheck { Ok, BusError, Corrupted };
PcaCheck pca9685_check();

// Software reset of the PCA (all outputs off, relay off), verified by readback.
// On success the I2C pins are released and true is returned.
bool pca9685_shutdown();

extern int ALL_GOOD_BRO;