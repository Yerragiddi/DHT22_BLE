# ESP32 DHT22 BLE Sensor

An ESP-IDF prototype that reads DHT22 temperature and humidity on GPIO4 and exposes the latest reading over a Bluetooth Low Energy GATT server using the ESP-IDF Bluedroid APIs.

## Design

- Timing-based DHT22 driver with timeouts, checksum validation and a protected timing section.
- BLE device name: `DHT22_Sensor`.
- Custom service UUID `0xFF01`; readable/notifiable characteristic `0xFF02`; client configuration descriptor `0x2902`.
- Sensor task samples roughly every 2.5 seconds and sends updates when a connected client has enabled notifications.

## Hardware

ESP32 and DHT22/AM2302 sensor with data on GPIO4, common ground, suitable supply and a data-line pull-up where required.

## Build and run

With the ESP-IDF environment activated, from the repository root:

```sh
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with your serial port. Check the target and ESP-IDF component compatibility for your board. These are intended build steps; no fresh build or hardware validation is recorded here.

Enable Bluetooth LE and the Bluedroid host in ESP-IDF configuration if not already enabled. Use a BLE scanner to find the device, connect, read the characteristic and subscribe to notifications.

## Validation to complete

Check repeated reads, invalid sensor data, notification subscriptions, disconnect/reconnect and timing under BLE load. No fresh hardware validation is claimed.
