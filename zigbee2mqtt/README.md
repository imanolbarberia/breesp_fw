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
