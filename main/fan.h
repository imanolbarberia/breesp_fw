#pragma once

#include "driver/spi_master.h"
#include "esp_err.h"

/**
 * Fan controller commands
 */
typedef enum {
    FAN_CMD_LIGHT_TOGGLE = 0x0D,
    FAN_CMD_POWER_TOGGLE = 0x03,
    FAN_CMD_SPEED_1 = 0x05,
    FAN_CMD_SPEED_2 = 0x0A,
    FAN_CMD_SPEED_3 = 0x06,
    FAN_CMD_SPEED_4 = 0x09,
    FAN_CMD_SPEED_5 = 0x02,
    FAN_CMD_REVERSE = 0x0C,
    FAN_CMD_TIMER_1H = 0x01,
    FAN_CMD_TIMER_4H = 0x04,
    FAN_CMD_TIMER_8H = 0x08,
} fan_command_t;


/**
 * @brief Initialize the CC1101 SPI connection and verify communication.
 *
 *
 * @return ESP_OK if setup and the communication check succeed, or the error
 *         returned by the failing operation.
 */
esp_err_t fan_init(void);

/**
 * @brief Transmit one ceiling fan command burst over 433.92 MHz OOK.
 *
 * Use RMT on GDO0 to send a wake pulse, five sync-prefixed 24-bit frames,
 * and a trailing pulse.
 * 
 * @param[in] fan_id 
 * @param[in] command Button command byte to append to the controller ID.
 *
 * @return ESP_OK on success or an error from the transmitter.
 */
esp_err_t fan_send_command(uint32_t fan_id, fan_command_t command);
