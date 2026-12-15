#include <stdio.h>

#include "cc1101.h"
#include "esp_log.h"
#include "fan.h"

#define FAN1 0x5B2E
#define FAN2 0x8473

static const char *const TAG = "app_main";

/**
 * Main entry point
 */
void app_main(void)
{
    esp_err_t result;
    
    puts("Hello World from breesp!");

    ESP_ERROR_CHECK(fan_init());

    result = fan_send_command(FAN1, FAN_CMD_LIGHT_TOGGLE);
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "Sent fan command example");
    } else {
        ESP_LOGE(TAG, "Boot transmission failed: %s", esp_err_to_name(result));
    }
}
