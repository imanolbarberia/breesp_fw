# breesp

An ESP32-C6 firmware project for controlling a ceiling fan over radio using a CC1101 transceiver.

## Build on Ubuntu with VS Code

1. Install ESP-IDF v6.0.2 with ESP32-C6 support. If you already have that
   version and its ESP32-C6 tools, reuse your existing installation.
   With the ESP-IDF Installation Manager (EIM), run:

   ```sh
   eim install -i v6.0.2 -t esp32c6 -p "$HOME/esp"
   ```

2. Open the `breesp` folder in VS Code and choose **ESP-IDF: Select Current
   ESP-IDF Version** from the Command Palette. Select `v6.0.2`.
3. Run **ESP-IDF: Open ESP-IDF Terminal** and build the firmware:

   ```sh
   idf.py --version
   idf.py build
   ```

## Flash and monitor

Connect the board by USB and run:

```sh
idf.py -p /dev/ttyACM0 flash monitor
```

Replace `/dev/ttyACM0` with your board's serial port if it differs.
Press `Ctrl+]` to exit the monitor.


## Zigbee fan control

Enable **Permit join** in Zigbee2MQTT and boot the bridge. The ESP32-C6
joins as an always-awake end device and stores its network settings in NVS.
Look for `Joined Zigbee network` on first pairing or `Restored Zigbee network`
after a reboot.

The device identifies itself as manufacturer `breesp` and model
`BreespFanV2`. Endpoint 1 implements custom server cluster `0xFC00`.
The cluster-specific, client-to-server `pressButton` command (ID `0x00`)
carries the controller ID as a little-endian `uint16` followed by the
`uint8` action from [fan.h](main/fan.h). Leave the manufacturer-specific
frame flag clear and enable default responses.

A successful ZCL response means the bridge queued the request. Watch the
serial log for the RF transmit result. The fan sends no acknowledgement
through the current RF implementation.

### Install the Zigbee2MQTT converter

Copy [breesp.mjs](zigbee2mqtt/breesp.mjs) into the Zigbee2MQTT data
directory under `external_converters/`, alongside the directory's
`configuration.yaml`. For Zigbee2MQTT 2.11 and later, ensure that
`advanced.enable_external_js` is enabled in that configuration. Restart
Zigbee2MQTT and open the paired device's **Exposes** tab.

When upgrading from `BreespFanV1`, re-interview the device so Zigbee2MQTT
refreshes its model and endpoints. Replace the V1 converter with this file
when flashing the V2 firmware.

The **Press fan button** control accepts a controller ID and one of the
11 actions. To toggle the light on controller `0x8473`, publish to
`zigbee2mqtt/<friendly_name>/set`:

```json
{"press_button":{"controller_id":"0x8473","action":"light_toggle"}}
```

MQTT also accepts the controller ID as a JSON integer from 0 to 65535.
The request represents a button press and has no reported fan state.
