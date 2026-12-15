# Zigbee2MQTT converter

[`breesp.mjs`](breesp.mjs) is an external converter for the Breesp ceiling fan bridge. Zigbee2MQTT can discover the bridge's Zigbee endpoint during pairing. The converter matches manufacturer `breesp` and model `BreespFanV2` and adds the **Press fan button** control for its custom cluster.

The converter takes a controller ID and a button action in one request. It maps the action name to a byte and sends the ID and action to Zigbee endpoint 1 using cluster `0xFC00` and command `0x00`. The bridge then transmits the corresponding 433.92 MHz command to the fan.

## Install

1. Copy `breesp.mjs` to the Zigbee2MQTT server's `external_converters/` directory, beside its `configuration.yaml`.
2. On Zigbee2MQTT 2.11 or later, ensure `advanced.enable_external_js` is set to `true`.
3. Restart Zigbee2MQTT and open the paired bridge's **Exposes** tab. [Zigbee2MQTT external converter documentation](https://www.zigbee2mqtt.io/advanced/more/external_converters.html)

## Send a command

Use **Press fan button** in Zigbee2MQTT, or publish this JSON to `zigbee2mqtt/<friendly_name>/set`. Use the bridge's exact Zigbee2MQTT friendly name and your configured MQTT base topic.

```json
{"press_button":{"controller_id":"0x8473","action":"light_toggle"}}
```

The controller ID can be a hexadecimal string or a JSON integer from 0 to 65535. Actions include `light_toggle`, `power_toggle`, `speed_1` through `speed_5`, `reverse`, and `timer_1h`, `timer_4h`, or `timer_8h`.

The control sends a momentary command and provides no fan state. In Home Assistant, an MQTT button or script can publish the same payload.

## Save controller IDs

Flash firmware with registry support and install the matching converter. Use **Add controller**, **Remove controller**, and **Saved controllers** in Zigbee2MQTT, or send these MQTT requests. Replace `<friendly_name>` with your bridge's friendly name.

| Topic | Payload |
|---|---|
| `zigbee2mqtt/<friendly_name>/set` | `{"add_controller":"0x5B2E"}` |
| `zigbee2mqtt/<friendly_name>/set` | `{"remove_controller":"0x5B2E"}` |
| `zigbee2mqtt/<friendly_name>/get` | `{"controller_ids":""}` |

The bridge stores up to 16 IDs in its flash and starts with an empty list. Adding a saved ID or removing an absent ID leaves the list as it was. Zigbee2MQTT reads the list after each update and publishes it on the device's MQTT state topic as `controller_ids`, for example `["0x5B2E","0x8473"]`. You can still send `press_button` to any valid controller ID.
