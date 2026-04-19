# JK BMS BLE Bridge

Pedagogical repository for a **JK BMS BLE to Wi-Fi / MQTT bridge** built with ESP32. It contains:

- an Arduino implementation that scans BLE, connects to a JK BMS, parses frames and republishes telemetry
- ESPHome examples for scanning and production use
- documentation showing how the bridge fits into a larger solar stack

## Repository layout

- `arduino/`: standalone ESP32 Arduino bridge
- `esphome/`: ESPHome scan + production examples
- `scripts/`: repository hygiene helpers

## Main features

- BLE discovery of nearby JK BMS devices
- persistent reconnect to the selected BMS
- local HTTP diagnostic API
- MQTT publication of pack values, cell voltages and status flags
- compatibility topics for integrations expecting `jk-bms/...`

## Why publish both Arduino and ESPHome

- **Arduino** gives a fully hackable bridge for protocol work
- **ESPHome** gives a fast production path with secrets separated from the published repository

## Publication hygiene

- live Wi-Fi, MQTT and OTA values were replaced by **sample values**
- `.gitignore` excludes local secrets
- `.githooks/pre-commit` runs a **PII guard**

Enable the hook locally:

```bash
git config core.hooksPath .githooks
chmod +x .githooks/pre-commit scripts/pii_guard.py
```

## Related repositories

- Freezer controller: <https://github.com/leglands/esp32-freezer-controller>
- Soyo controller: <https://github.com/leglands/soyo-zero-export-controller>

## License

MIT
