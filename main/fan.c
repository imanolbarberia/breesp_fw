#include "fan.h"

#include <stdint.h>

#include "cc1101.h"
#include "esp_log.h"

/**
 * Fan controller frames config values
 */
enum {
    FAN_FRAME_BITS = 24,
    FAN_FRAME_REPEATS = 5,
    FAN_SHORT_US = 300,         // 300 us
    FAN_LONG_US = 900,          // 900 us
    FAN_SYNC_LOW_US = 5700,     // 5700 us
    FAN_WAKE_HIGH_US = 1800,    // 1800 us
    FAN_WAKE_LOW_US = 30150,    // 30150 us
};


static const char *const TAG = "fan_ctrl";
spi_device_handle_t cc1101_spi;

/**
 * PRIVATE functions
 */


/**
 * @brief Build one high-then-low pulse for the 1 MHz RMT channel.
 *
 * @param[in] high_us High-level duration in microseconds (1 to 32767).
 * @param[in] low_us Low-level duration in microseconds (1 to 32767).
 *
 * @return RMT symbol encoding both durations.
 */
static rmt_symbol_word_t fan_pulse(uint16_t high_us, uint16_t low_us)
{
    return (rmt_symbol_word_t) {
        .level0 = 1,
        .duration0 = high_us,
        .level1 = 0,
        .duration1 = low_us,
    };
}


/**
 * PUBLIC functions
 */


esp_err_t fan_init(void)
{
    esp_err_t result;

    result = cc1101_spi_init(&cc1101_spi);
    if (result != ESP_OK ) {
        return result;
    }

    result = cc1101_check_communication(cc1101_spi);
    if (result != ESP_OK) {
        return result;
    }

    ESP_LOGI(TAG, "Fan control correctly initialized");
    
    return ESP_OK;
}


esp_err_t fan_send_command(uint32_t fan_id, fan_command_t command)
{
    int repeat;
    int bit;

    // The capture has a wake pulse, five sync-prefixed frames, and a final short pulse.
    rmt_symbol_word_t symbols[2 + FAN_FRAME_REPEATS * (1 + FAN_FRAME_BITS)];
    const uint32_t frame = (fan_id << 8) | command;
    size_t count = 0;
    symbols[count++] = fan_pulse(FAN_WAKE_HIGH_US, FAN_WAKE_LOW_US);
    for (repeat = 0; repeat < FAN_FRAME_REPEATS; ++repeat) {
        symbols[count++] = fan_pulse(FAN_SHORT_US, FAN_SYNC_LOW_US);
        for (bit = FAN_FRAME_BITS - 1; bit >= 0; --bit) {
            symbols[count++] = (frame & (UINT32_C(1) << bit))
                ? fan_pulse(FAN_LONG_US, FAN_SHORT_US)
                : fan_pulse(FAN_SHORT_US, FAN_LONG_US);
        }
    }
    symbols[count++] = fan_pulse(FAN_SHORT_US, FAN_SYNC_LOW_US);

    return cc1101_transmit_ook(cc1101_spi, symbols, count);
}
