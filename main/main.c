#include <stdint.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/rmt_tx.h"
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
    //CC1101_MISO = GPIO_NUM_21,      // For nanoESP32-C6
    //CC1101_GDO0 = GPIO_NUM_22,      // For nanoESP32-C6
    CC1101_MISO = GPIO_NUM_14,      // For Super Mini ESP32-C6
    CC1101_GDO0 = GPIO_NUM_3,       // For Super Mini ESP32-C6
    CC1101_IOCFG0 = 0x02,
    CC1101_PKTCTRL0 = 0x08,
    CC1101_CHANNR = 0x0A,
    CC1101_FREQ2 = 0x0D,
    CC1101_FREQ1 = 0x0E,
    CC1101_FREQ0 = 0x0F,
    CC1101_MDMCFG4 = 0x10,
    CC1101_MDMCFG3 = 0x11,
    CC1101_MDMCFG2 = 0x12,
    CC1101_MCSM0 = 0x18,
    CC1101_FREND0 = 0x22,
    CC1101_PARTNUM = 0x30,          // Part number register address
    CC1101_VERSION = 0x31,          // Chip version number address
    CC1101_MARCSTATE = 0x35,
    CC1101_STX = 0x35,
    CC1101_SIDLE = 0x36,
    CC1101_PATABLE = 0x3E,
    CC1101_BURST = 0x40,
    CC1101_STATUS_READ = 0xC0,      // SPI HEADER BYTE: 0x80 = Select read // 0x40 = Burst bit (used to read a register instead of sending a strobe command)
    CC1101_STATE_TX = 0x13,
    CC1101_READY_TIMEOUT_US = 5000,
};


/**
 * Fan controller frames config values
 */
enum {
    FAN_CONTROLLER_ID = 0x5B2E, // Controller ID, this will have to be configurable in the future
    FAN_FRAME_BITS = 24,
    FAN_FRAME_REPEATS = 5,
    FAN_SHORT_US = 300,         // 300 us
    FAN_LONG_US = 900,          // 900 us
    FAN_SYNC_LOW_US = 5700,     // 5700 us
    FAN_WAKE_HIGH_US = 1800,    // 1800 us
    FAN_WAKE_LOW_US = 30150,    // 30150 us
};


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
 * @brief Run one blocking CC1101 SPI transaction with manual chip select.
 *
 * Assert CSN and wait for MISO to go low before clocking the transaction.
 * Deassert CSN before returning, including on timeout or SPI driver errors.
 *
 * @param[in] spi Initialized SPI device handle with automatic chip select disabled.
 * @param[in,out] transaction Prepared SPI transaction descriptor and receive storage.
 *
 * @return ESP_OK on success, ESP_ERR_TIMEOUT if MISO stays high, or an error
 *         from the SPI driver.
 */
static esp_err_t cc1101_transfer(spi_device_handle_t spi, spi_transaction_t *transaction)
{
    int elapsed;

    gpio_set_level(CC1101_CSN, 0);
    // SO goes low when the chip is ready for the first clock edge.
    for (elapsed = 0; gpio_get_level(CC1101_MISO); elapsed += 10) {
        if (elapsed >= CC1101_READY_TIMEOUT_US) {
            gpio_set_level(CC1101_CSN, 1);
            ESP_LOGE(TAG, "Timed out waiting for MISO low with CSN asserted");
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(10);
    }

    esp_err_t result = spi_device_polling_transmit(spi, transaction);
    gpio_set_level(CC1101_CSN, 1);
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
    esp_err_t result = cc1101_transfer(spi, &transaction);
    if (result == ESP_OK) {
        // The first byte received is the chip status, followed by the register.
        *value = transaction.rx_data[1];
    }
    return result;
}

/**
 * @brief Send a single-byte command strobe to the CC1101.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 * @param[in] command Command strobe opcode, such as CC1101_STX or CC1101_SIDLE.
 *
 * @return ESP_OK if the strobe was sent, or an error from the SPI transfer.
 */
static esp_err_t cc1101_strobe(spi_device_handle_t spi, uint8_t command)
{
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 8,
        .tx_data = {command},
    };
    return cc1101_transfer(spi, &transaction);
}

/**
 * @brief Configure the CC1101 for asynchronous OOK transmission at 433.92 MHz.
 *
 * Issue SIDLE before programming the modem, GDO0, and PA table.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 *
 * @return ESP_OK on success or the first error from an SPI transfer.
 */
static esp_err_t cc1101_configure_ook(spi_device_handle_t spi)
{
    const uint8_t registers[][2] = {
        {CC1101_IOCFG0, 0x2E},  // High impedance outside async TX.
        {CC1101_PKTCTRL0, 0x32}, // Asynchronous serial mode.
        {CC1101_CHANNR, 0x00},
        // 433.92 MHz with the module's 26 MHz crystal.
        {CC1101_FREQ2, 0x10},
        {CC1101_FREQ1, 0xB0},
        {CC1101_FREQ0, 0x71},
        {CC1101_MDMCFG4, 0x17}, // 650 kHz RX filter and data rate exponent.
        {CC1101_MDMCFG3, 0x32}, // 3.794 kBaud modem rate, sampled 8x in async TX.
        {CC1101_MDMCFG2, 0x30}, // OOK with sync disabled.
        {CC1101_MCSM0, 0x18},   // Calibrate on entry to TX.
        {CC1101_FREND0, 0x11},  // OOK uses PATABLE entries 0 and 1.
    };

    esp_err_t result = cc1101_strobe(spi, CC1101_SIDLE);
    if (result != ESP_OK) {
        return result;
    }
    for (size_t i = 0; i < sizeof(registers) / sizeof(registers[0]); ++i) {
        spi_transaction_t transaction = {
            .flags = SPI_TRANS_USE_TXDATA,
            .length = 16,
            .tx_data = {registers[i][0], registers[i][1]},
        };
        result = cc1101_transfer(spi, &transaction);
        if (result != ESP_OK) {
            return result;
        }
    }

    spi_transaction_t power_table = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 24,
        .tx_data = {CC1101_BURST | CC1101_PATABLE, 0x00, 0x60}, // Off, nominal 0 dBm.
    };
    return cc1101_transfer(spi, &power_table);
}

/**
 * @brief Poll MARCSTATE until the CC1101 enters TX after an STX strobe.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 *
 * @return ESP_OK once TX is observed, ESP_ERR_TIMEOUT if the polling limit is
 *         reached, or an error from the status register read.
 */
static esp_err_t cc1101_wait_for_tx(spi_device_handle_t spi)
{
    int attempt;

    for (attempt = 0; attempt < 20; ++attempt) {
        uint8_t state;
        esp_err_t result = cc1101_read_status(spi, CC1101_MARCSTATE, &state);
        if (result != ESP_OK) {
            return result;
        }
        if ((state & 0x1F) == CC1101_STATE_TX) {
            return ESP_OK;
        }
        esp_rom_delay_us(100);
    }
    ESP_LOGE(TAG, "CC1101 did not enter TX");
    return ESP_ERR_TIMEOUT;
}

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
 * @brief Transmit one ceiling fan command burst over 433.92 MHz OOK.
 *
 * Use RMT on GDO0 to send a wake pulse, five sync-prefixed 24-bit frames,
 * and a trailing pulse. Request radio idle and release the RMT resources
 * after transmission.
 *
 * @param[in] spi Initialized CC1101 SPI device handle.
 * @param[in] command Button command byte to append to the controller ID.
 *
 * @return ESP_OK if transmission completes and the idle strobe is sent,
 *         or the first error encountered during setup or transmission.
 */
static esp_err_t fan_send_command(spi_device_handle_t spi, fan_command_t command)
{
    int repeat;
    int bit;

    esp_err_t result = cc1101_configure_ook(spi);
    if (result != ESP_OK) {
        return result;
    }

    // The capture has a wake pulse, five sync-prefixed frames, and a final short pulse.
    rmt_symbol_word_t symbols[2 + FAN_FRAME_REPEATS * (1 + FAN_FRAME_BITS)];
    const uint32_t frame = ((uint32_t)FAN_CONTROLLER_ID << 8) | command;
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

    const rmt_tx_channel_config_t channel_config = {
        .gpio_num = CC1101_GDO0,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,
        .mem_block_symbols = 48,
        .trans_queue_depth = 1,
    };
    const rmt_copy_encoder_config_t encoder_config = {};
    const rmt_transmit_config_t transmit_config = {0}; // One burst, idle level low.
    rmt_channel_handle_t channel;
    rmt_encoder_handle_t encoder;
    result = rmt_new_tx_channel(&channel_config, &channel);
    if (result != ESP_OK) {
        return result;
    }
    result = rmt_new_copy_encoder(&encoder_config, &encoder);
    if (result != ESP_OK) {
        goto delete_channel;
    }
    result = rmt_enable(channel);
    if (result != ESP_OK) {
        goto delete_encoder;
    }

    result = cc1101_strobe(spi, CC1101_STX);
    if (result == ESP_OK) {
        result = cc1101_wait_for_tx(spi);
    }
    if (result == ESP_OK) {
        result = rmt_transmit(channel, encoder, symbols, count * sizeof(symbols[0]),
                              &transmit_config);
    }
    if (result == ESP_OK) {
        result = rmt_tx_wait_all_done(channel, 500);
    }

    esp_err_t idle_result = cc1101_strobe(spi, CC1101_SIDLE);
    if (result == ESP_OK) {
        result = idle_result;
    } else {
        ESP_ERROR_CHECK_WITHOUT_ABORT(idle_result);
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_disable(channel));
delete_encoder:
    ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_encoder(encoder));
delete_channel:
    ESP_ERROR_CHECK_WITHOUT_ABORT(rmt_del_channel(channel));
    return result;
}


/**
 * Main entry point
 */
void app_main(void)
{
    int read;

    spi_device_handle_t spi;

    puts("Hello World from breesp!");

    ESP_ERROR_CHECK(cc1101_spi_init(&spi));

    vTaskDelay(pdMS_TO_TICKS(10) + 1);

    uint8_t first_version = 0;
    for (read = 0; read < 3; ++read) {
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

    esp_err_t result = fan_send_command(spi, FAN_CMD_LIGHT_TOGGLE);
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "Sent boot example: light toggle at 433.92 MHz");
    } else {
        ESP_LOGE(TAG, "Boot transmission failed: %s", esp_err_to_name(result));
    }
}
