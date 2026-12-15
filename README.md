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

