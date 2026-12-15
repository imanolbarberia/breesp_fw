#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/**
 * Pin and register configurations for the CC1101
 */
enum {
    CC1101_CSN = GPIO_NUM_18,
    CC1101_SCK = GPIO_NUM_19,
    CC1101_MOSI = GPIO_NUM_20,
    CC1101_MISO = GPIO_NUM_21,
    CC1101_PARTNUM = 0x30,          // Part number register address
    CC1101_VERSION = 0x31,          // Chip version number address
    CC1101_STATUS_READ = 0xC0,      // SPI HEADER BYTE: 0x80 = Select read // 0x40 = Burst bit (used to read a register instead of sending a strobe command)
    CC1101_READY_TIMEOUT_US = 5000,
};


// Set tag for the monitor log
static const char *const TAG = "cc1101";


/**
 * @brief Initialize the dedicated SPI2 bus and attach the CC1101.
 *
 * Call with SPI2 and the CC1101 pins available for exclusive use.
 *
 * @param[out] spi Receives the device handle on success or NULL on failure.
 * @return ESP_OK on success or an ESP-IDF error code on failure.
 */
static esp_err_t cc1101_spi_init(spi_device_handle_t *spi)
{
    if (spi == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *spi = NULL;

    esp_err_t result = gpio_set_level(CC1101_CSN, 1);
    if (result != ESP_OK) {
        return result;
    }
    result = gpio_set_direction(CC1101_CSN, GPIO_MODE_OUTPUT);
    if (result != ESP_OK) {
        return result;
    }

    const spi_bus_config_t bus_config = {
        .mosi_io_num = CC1101_MOSI,
        .miso_io_num = CC1101_MISO,
        .sclk_io_num = CC1101_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    const spi_device_interface_config_t device_config = {
        .clock_speed_hz = 100000,
        .mode = 0,
        .spics_io_num = -1,  // Assert CSN before waiting on SO.
        .queue_size = 1,
    };

    result = spi_bus_initialize(SPI2_HOST, &bus_config, SPI_DMA_DISABLED);
    if (result == ESP_OK) {
        result = gpio_pullup_en(CC1101_MISO);
        if (result == ESP_OK) {
            spi_device_handle_t device;
            result = spi_bus_add_device(SPI2_HOST, &device_config, &device);
            if (result == ESP_OK) {
                *spi = device;
                return ESP_OK;
            }
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(spi_bus_free(SPI2_HOST));
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(gpio_reset_pin(CC1101_CSN));
    return result;
}

/**
 * @brief Read one CC1101 status register over SPI.
 *
 * Assert CSN and wait for MISO to go low before sending the read header.
 *
 * @param[in] spi Initialized SPI device handle for the CC1101 with manual CSN control.
 * @param[in] reg Six-bit status register address (0x30 through 0x3D).
 * @param[out] value Pointer to the byte that receives the register value on success.
 *
 * @return ESP_OK on success, ESP_ERR_TIMEOUT if the chip fails to signal
 *         readiness, or an error from the SPI driver.
 */
static esp_err_t cc1101_read_status(spi_device_handle_t spi, uint8_t reg,
                                   uint8_t *value)
{
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .length = 16,
        .tx_data = {CC1101_STATUS_READ | reg, 0},
    };

    gpio_set_level(CC1101_CSN, 0);
    // SO goes low when the chip is ready for the first clock edge.
    for (int elapsed = 0; gpio_get_level(CC1101_MISO); elapsed += 10) {
        if (elapsed >= CC1101_READY_TIMEOUT_US) {
            gpio_set_level(CC1101_CSN, 1);
            ESP_LOGE(TAG, "Timed out waiting for MISO low with CSN asserted");
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(10);
    }

    esp_err_t result = spi_device_polling_transmit(spi, &transaction);
    gpio_set_level(CC1101_CSN, 1);
    if (result == ESP_OK) {
        // The first byte received is the chip status, followed by the register.
        *value = transaction.rx_data[1];
    }
    return result;
}


/**
 * Main entry point
 */
void app_main(void)
{
    spi_device_handle_t spi;

    puts("Hello World from breesp!");

    ESP_ERROR_CHECK(cc1101_spi_init(&spi));

    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    uint8_t first_version = 0;
    for (int read = 0; read < 3; ++read) {
        uint8_t partnum;
        uint8_t version;
        esp_err_t result = cc1101_read_status(spi, CC1101_PARTNUM, &partnum);
        if (result == ESP_OK) {
            result = cc1101_read_status(spi, CC1101_VERSION, &version);
        }
        if (result != ESP_OK) {
            ESP_LOGE(TAG, "SPI register read failed: %s", esp_err_to_name(result));
            return;
        }

        ESP_LOGI(TAG, "PARTNUM=0x%02X VERSION=0x%02X", partnum, version);
        if (partnum != 0x00 || version == 0x00 || version == 0xFF ||
            (read > 0 && version != first_version)) {
            ESP_LOGE(TAG, "Unexpected or unstable chip ID");
            return;
        }
        first_version = version;
    }

    if (first_version != 0x14 && first_version != 0x04) {
        ESP_LOGW(TAG, "SPI reads are stable, but the CC1101 revision is unrecognized");
        return;
    }
    ESP_LOGI(TAG, "CC1101 SPI communication OK");
}
