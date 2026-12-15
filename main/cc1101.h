#pragma once

#include <stddef.h>

#include "driver/rmt_types.h"
#include "driver/spi_master.h"
#include "esp_err.h"

/**
 * @brief Initialize the dedicated SPI2 bus and attach the CC1101.
 *
 * Call with SPI2 and the CC1101 pins available for exclusive use.
 *
 * @param[out] spi Receives the device handle on success or NULL on failure.
 * @return ESP_OK on success or an ESP-IDF error code on failure.
 */
esp_err_t cc1101_spi_init(spi_device_handle_t *spi);

/**
 * @brief Check that the CC1101 returns a consistent, supported chip ID.
 *
 * Allow time for startup, then read PARTNUM and VERSION three times.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 * @return ESP_OK on success, ESP_ERR_INVALID_RESPONSE for an invalid or
 *         inconsistent ID, ESP_ERR_NOT_SUPPORTED for an unknown revision,
 *         or an SPI error.
 */
esp_err_t cc1101_check_communication(spi_device_handle_t spi);

/**
 * @brief Send a burst of RMT symbols through GDO0 as 433.92 MHz OOK.
 *
 * Configure the radio, transmit the waveform, then request idle and release
 * the RMT resources.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 * @param[in] symbols Waveform to transmit, with durations in microseconds.
 * @param[in] count Number of symbols in the waveform.
 * @return ESP_OK if transmission completes and the idle strobe is sent,
 *         or an error from the SPI or RMT driver.
 */
esp_err_t cc1101_transmit_ook(spi_device_handle_t spi, const rmt_symbol_word_t *symbols,
                             size_t count);
