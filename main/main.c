#include <stdio.h>

#include "fan.h"
#include "nvs_flash.h"
#include "zigbee_fan.h"

void app_main(void)
{
    puts("Hello World from breesp!");
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(fan_init());
    ESP_ERROR_CHECK(zigbee_fan_start());
}
