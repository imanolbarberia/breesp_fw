#include "zigbee_fan.h"

#include <stdatomic.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_zigbee.h"
#include "ezbee/zha.h"
#include "fan.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/timers.h"

enum {
    FAN_ENDPOINT = 1,
    FAN_CLUSTER_ID = 0xFC00,
    PRESS_BUTTON_COMMAND_ID = 0x00,
    STATUS_LED = GPIO_NUM_15,
    STATUS_LED_TICK_MS = 50,
    STATUS_LED_PULSE_MS = 100,
    STATUS_LED_SEARCH_PERIOD_MS = 250,
    STATUS_LED_JOINED_PERIOD_MS = 5000,
};

typedef struct {
    uint16_t controller_id;
    fan_command_t action;
} fan_request_t;

static const char *const TAG = "zigbee_fan";
static QueueHandle_t requests;
static TimerHandle_t steering_retry;
static atomic_bool network_joined;


/**
 * PRIVATE functions
 */


static void rf_worker(void *arg);
static ezb_zcl_status_t queue_button_press(uint16_t controller_id, uint8_t action);
static ezb_zcl_status_t handle_fan_command(const ezb_zcl_cmd_hdr_t *header,
                                          const uint8_t *payload, uint16_t length);
static uint8_t discover_commands(bool receiving, uint8_t **commands);
static void init_fan_cluster(uint8_t endpoint);
static void register_endpoint(void);
static void start_steering(void *arg);
static void retry_steering(TimerHandle_t timer);
static bool handle_stack_signal(const ezb_app_signal_t *signal);
static void zigbee_task(void *arg);


/**
 * @brief Transmit queued fan commands one at a time over the CC1101.
 *
 * @param[in] arg Unused FreeRTOS task argument.
 */
static void rf_worker(void *arg)
{
    fan_request_t request;
    for (;;) {
        if (xQueueReceive(requests, &request, portMAX_DELAY) == pdTRUE) {
            esp_err_t result = fan_send_command(request.controller_id, request.action);
            if (result == ESP_OK) {
                ESP_LOGI(TAG, "Transmitted action 0x%02X to fan 0x%04X",
                         (unsigned)request.action, request.controller_id);
            } else {
                ESP_LOGE(TAG, "Fan 0x%04X transmission failed: %s",
                         request.controller_id, esp_err_to_name(result));
            }
        }
    }
}


/**
 * @brief Validate a fan action and queue it without blocking.
 *
 * @param[in] controller_id 16-bit RF controller ID of the target fan.
 * @param[in] action Fan remote command byte.
 * @return EZB_ZCL_STATUS_SUCCESS if queued, EZB_ZCL_STATUS_INVALID_VALUE if
 *         the action is unknown, or EZB_ZCL_STATUS_INSUFFICIENT_SPACE if the
 *         queue is full.
 */
static ezb_zcl_status_t queue_button_press(uint16_t controller_id, uint8_t action)
{
    switch (action) {
    case FAN_CMD_LIGHT_TOGGLE:
    case FAN_CMD_POWER_TOGGLE:
    case FAN_CMD_SPEED_1:
    case FAN_CMD_SPEED_2:
    case FAN_CMD_SPEED_3:
    case FAN_CMD_SPEED_4:
    case FAN_CMD_SPEED_5:
    case FAN_CMD_REVERSE:
    case FAN_CMD_TIMER_1H:
    case FAN_CMD_TIMER_4H:
    case FAN_CMD_TIMER_8H:
        break;
    default:
        return EZB_ZCL_STATUS_INVALID_VALUE;
    }

    fan_request_t request = {.controller_id = controller_id, .action = action};
    return xQueueSend(requests, &request, 0) == pdTRUE
        ? EZB_ZCL_STATUS_SUCCESS : EZB_ZCL_STATUS_INSUFFICIENT_SPACE;
}


/**
 * @brief Decode a Zigbee pressButton command and queue the RF request.
 *
 * The payload contains a little-endian 16-bit controller ID followed by an
 * action byte. Any ZCL default response reports command validation and
 * queue acceptance.
 *
 * @param[in] header Received ZCL command header.
 * @param[in] payload Received command payload.
 * @param[in] length Payload length in bytes.
 * @return EZB_ZCL_STATUS_SUCCESS because the callback handles the default
 *         response itself.
 */
static ezb_zcl_status_t handle_fan_command(const ezb_zcl_cmd_hdr_t *header,
                                          const uint8_t *payload, uint16_t length)
{
    ezb_zcl_status_t status;
    if (header->cmd_id != PRESS_BUTTON_COMMAND_ID ||
        EZB_ZCL_CMD_FC_IS_TO_CLI_DIRECTION(header->fc) ||
        EZB_ZCL_CMD_FC_IS_MANUF_SPEC(header->fc)) {
        status = EZB_ZCL_STATUS_UNSUP_CMD;
    } else if (length != 3 || payload == NULL) {
        status = EZB_ZCL_STATUS_MALFORMED_CMD;
    } else {
        // ZCL serializes the uint16 controller ID least-significant byte first.
        uint16_t controller_id = (uint16_t)(payload[0] | (payload[1] << 8));
        status = queue_button_press(controller_id, payload[2]);
    }

    if (!EZB_ZCL_CMD_FC_IS_DIS_DEFAULT_RSP(header->fc) || status != EZB_ZCL_STATUS_SUCCESS) {
        const ezb_zcl_default_rsp_cmd_t response = {
            .cmd_ctrl = {
                .dst_addr = header->src_addr,
                .dst_ep = header->src_ep,
                .src_ep = header->dst_ep,
                .cluster_id = header->cluster_id,
                .manuf_code = header->manuf_code,
                .fc = {
                    .manuf_specific = EZB_ZCL_CMD_FC_IS_MANUF_SPEC(header->fc),
                    .direction = !EZB_ZCL_CMD_FC_IS_TO_CLI_DIRECTION(header->fc),
                    .dis_default_rsp = true,
                },
            },
            .payload = {.rsp_to_cmd = header->cmd_id, .tsn = header->tsn, .status_code = status},
        };
        if (ezb_zcl_default_rsp_cmd_req(&response) != EZB_ERR_NONE) {
            ESP_LOGW(TAG, "Could not send ZCL default response");
        }
    }
    return EZB_ZCL_STATUS_SUCCESS; // The handler has already handled the default response.
}


/**
 * @brief List the cluster-specific commands supported by the fan server.
 *
 * @param[in] receiving True to list received commands, false to list sent commands.
 * @param[out] commands Receives a pointer to the static command list or NULL.
 * @return Number of command IDs in the list.
 */
static uint8_t discover_commands(bool receiving, uint8_t **commands)
{
    static uint8_t received[] = {PRESS_BUTTON_COMMAND_ID};
    *commands = receiving ? received : NULL;
    return receiving ? sizeof(received) : 0;
}


/**
 * @brief Register the fan cluster command and discovery callbacks.
 *
 * @param[in] endpoint Endpoint being initialized. The handler registration
 *                    applies to the cluster and does not use this value.
 */
static void init_fan_cluster(uint8_t endpoint)
{
    const ezb_zcl_custom_cluster_handlers_t handlers = {
        .cluster_id = FAN_CLUSTER_ID,
        .cluster_role = EZB_ZCL_CLUSTER_SERVER,
        .process_cmd_cb = handle_fan_command,
        .cmd_disc_cb = discover_commands,
    };
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_zcl_custom_cluster_handlers_register(&handlers)));
}


/**
 * @brief Register the bridge endpoint with the Basic and custom fan clusters.
 */
static void register_endpoint(void)
{
    static uint8_t manufacturer[] = "\x06" "breesp";
    static uint8_t model[] = "\x0B" "BreespFanV2";

    ezb_af_device_desc_t device = ezb_af_create_device_desc();
    ESP_ERROR_CHECK(device ? ESP_OK : ESP_ERR_NO_MEM);
    const ezb_af_ep_config_t endpoint_config = {
        .ep_id = FAN_ENDPOINT,
        .app_profile_id = EZB_AF_HA_PROFILE_ID,
        .app_device_id = EZB_ZHA_CUSTOM_GATEWAY_DEVICE_ID,
    };
    const ezb_zcl_basic_cluster_server_config_t basic_config = {
        .zcl_version = EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_SINGLE_PHASE_MAINS,
    };
    const ezb_zcl_custom_cluster_config_t fan_config = {
        .cluster_id = FAN_CLUSTER_ID,
        .init_func = init_fan_cluster,
    };

    ezb_af_ep_desc_t endpoint = ezb_af_create_endpoint_desc(&endpoint_config);
    ezb_zcl_cluster_desc_t basic = ezb_zcl_basic_create_cluster_desc(&basic_config, EZB_ZCL_CLUSTER_SERVER);
    ezb_zcl_cluster_desc_t fan = ezb_zcl_custom_create_cluster_desc(&fan_config, EZB_ZCL_CLUSTER_SERVER);
    ESP_ERROR_CHECK(endpoint && basic && fan ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_zcl_basic_cluster_desc_add_attr(
        basic, EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, manufacturer)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_zcl_basic_cluster_desc_add_attr(
        basic, EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, model)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(endpoint, basic)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_af_endpoint_add_cluster_desc(endpoint, fan)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_af_device_add_endpoint_desc(device, endpoint)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_af_device_desc_register(device)));
}


/**
 * @brief Start network steering for a factory-new device.
 *
 * Schedule a retry if the Zigbee stack rejects the start request.
 *
 * @param[in] arg Unused Zigbee task queue argument.
 */
static void start_steering(void *arg)
{
    if (ezb_bdb_is_factory_new()) {
        ezb_err_t result = ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);
        if (result != EZB_ERR_NONE) {
            ESP_LOGW(TAG, "Could not start network steering: %d", result);
            xTimerStart(steering_retry, 0);
        }
    }
}


/**
 * @brief Post a steering retry to the Zigbee task.
 *
 * Rearm the timer if the Zigbee task queue cannot accept the request.
 *
 * @param[in] timer FreeRTOS timer that triggered the callback.
 */
static void retry_steering(TimerHandle_t timer)
{
    if (esp_zigbee_task_queue_post(start_steering, NULL) != ESP_OK) {
        xTimerStart(timer, 0);
    }
}


/**
 * @brief Handle Zigbee startup, network restoration, and steering signals.
 *
 * @param[in] signal Application signal from the Zigbee stack.
 * @return True for every signal, including signals with no application action.
 */
static bool handle_stack_signal(const ezb_app_signal_t *signal)
{
    switch (ezb_app_signal_get_type(signal)) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_ERROR_CHECK(esp_zigbee_err_to_esp(
            ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION)));
        break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT: {
        const ezb_bdb_comm_status_t *status = ezb_app_signal_get_params(signal);
        if (*status == EZB_BDB_STATUS_SUCCESS && ezb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "Searching for a Zigbee network open for joining");
            start_steering(NULL);
        } else if (*status == EZB_BDB_STATUS_SUCCESS) {
            atomic_store(&network_joined, true);
            ESP_LOGI(TAG, "Restored Zigbee network");
        } else {
            atomic_store(&network_joined, false);
            ESP_LOGW(TAG, "Zigbee startup failed: 0x%02X", *status);
        }
        break;
    }
    case EZB_BDB_SIGNAL_STEERING: {
        const ezb_bdb_comm_status_t *status = ezb_app_signal_get_params(signal);
        if (*status == EZB_BDB_STATUS_SUCCESS) {
            atomic_store(&network_joined, true);
            ESP_LOGI(TAG, "Joined Zigbee network on channel %u", ezb_nwk_get_current_channel());
        } else {
            atomic_store(&network_joined, false);
            ESP_LOGW(TAG, "Network steering failed: 0x%02X, retrying", *status);
            xTimerStart(steering_retry, 0);
        }
        break;
    }
    case EZB_ZDO_SIGNAL_LEAVE:
    case EZB_ZDO_SIGNAL_PARENT_LOST:
        atomic_store(&network_joined, false);
        break;
    default:
        break;
    }
    return true;
}

/**
 * @brief Pulse the active-high Super Mini status LED at the network-state cadence.
 *
 * @param[in] timer Unused FreeRTOS timer handle.
 */
static void update_status_led(TimerHandle_t timer)
{
    static bool was_joined;
    static unsigned phase_ms;

    bool joined = atomic_load(&network_joined);
    if (joined != was_joined) {
        phase_ms = 0;
        was_joined = joined;
    }

    gpio_set_level(STATUS_LED, phase_ms < STATUS_LED_PULSE_MS);
    unsigned period_ms = joined ? STATUS_LED_JOINED_PERIOD_MS : STATUS_LED_SEARCH_PERIOD_MS;
    phase_ms = (phase_ms + STATUS_LED_TICK_MS) % period_ms;
}


/**
 * @brief Initialize and run the Zigbee end-device stack.
 *
 * @param[in] arg Unused FreeRTOS task argument.
 */
static void zigbee_task(void *arg)
{
    ESP_ERROR_CHECK(gpio_set_level(STATUS_LED, 0));
    ESP_ERROR_CHECK(gpio_set_direction(STATUS_LED, GPIO_MODE_OUTPUT));
    TimerHandle_t led_timer = xTimerCreate("zb_led", pdMS_TO_TICKS(STATUS_LED_TICK_MS),
                                          pdTRUE, NULL, update_status_led);
    ESP_ERROR_CHECK(led_timer ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTimerStart(led_timer, portMAX_DELAY) == pdPASS ? ESP_OK : ESP_FAIL);

    const esp_zigbee_config_t config = {
        .device_config = {
            .device_type = EZB_NWK_DEVICE_TYPE_END_DEVICE,
            .zed_config = {.ed_timeout = EZB_NWK_ED_TIMEOUT_64MIN, .keep_alive = 3000},
        },
        .platform_config = {
            .storage_partition_name = "nvs",
            .radio_config = {.radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE},
        },
    };
    ESP_ERROR_CHECK(esp_zigbee_init(&config));
    ezb_nwk_set_rx_on_when_idle(true);
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_bdb_set_primary_channel_set(0x07FFF800)));
    ESP_ERROR_CHECK(esp_zigbee_err_to_esp(ezb_app_signal_add_handler(handle_stack_signal)));
    register_endpoint();
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    esp_zigbee_launch_mainloop();
    atomic_store(&network_joined, false);
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_zigbee_deinit());
    vTaskDelete(NULL);
}


/**
 * PUBLIC functions
 */


esp_err_t zigbee_fan_start(void)
{
    // Create a queue for button press requests
    requests = xQueueCreate(8, sizeof(fan_request_t));
    if (requests == NULL) {
        return ESP_ERR_NO_MEM;
    }

    steering_retry = xTimerCreate("zb_join", pdMS_TO_TICKS(5000), pdFALSE, NULL, retry_steering);
    if (steering_retry == NULL) {
        vQueueDelete(requests);
        return ESP_ERR_NO_MEM;
    }

    TaskHandle_t worker;
    if (xTaskCreate(rf_worker, "fan_rf", 4096, NULL, 4, &worker) == pdPASS) {
        if (xTaskCreate(zigbee_task, "zigbee", 6144, NULL, 5, NULL) == pdPASS) {
            return ESP_OK;
        }
        vTaskDelete(worker);
    }
    xTimerDelete(steering_retry, portMAX_DELAY);
    vQueueDelete(requests);
    return ESP_ERR_NO_MEM;
}
