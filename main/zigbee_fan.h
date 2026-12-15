#pragma once

#include "esp_err.h"

/**
 * @brief Start the Zigbee end-device task and the RF command worker.
 *
 * Call once after initializing NVS and the fan driver. The Zigbee task
 * initializes the stack and starts commissioning asynchronously.
 *
 * @return ESP_OK if both tasks were created, ESP_ERR_NO_MEM if resource
 *         allocation or task creation failed, or an error loading the
 *         controller registry.
 */
esp_err_t zigbee_fan_start(void);
