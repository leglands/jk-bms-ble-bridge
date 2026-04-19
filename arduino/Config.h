#pragma once

// ── WiFi ─────────────────────────────────────────────────────────────────────
#define WIFI_SSID        "YOUR_WIFI_SSID"
#define WIFI_PASS        "YOUR_WIFI_PASSWORD"

// ── MQTT ─────────────────────────────────────────────────────────────────────
#define MQTT_SERVER      "192.168.50.8"
#define MQTT_PORT        1883
#define MQTT_USER        "mqtt-user"
#define MQTT_PASS        "CHANGE_ME_MQTT_PASSWORD"
#define MQTT_CLIENT_ID   "jk-bms-reader"

// Topics solar/ (source of truth)
#define TOPIC_STATE      "solar/bms/state"    // JSON full state, retain=false
#define TOPIC_ONLINE     "solar/bms/online"   // "true"/"false", retain=true
#define TOPIC_CELLS      "solar/bms/cells"    // JSON array cell voltages

// Topics jk-bms/ (compat ESPHome → backend solar_duckdb.py unchanged)
#define TOPIC_JK_PREFIX  "jk-bms"
#define PUBLISH_JK_COMPAT true   // also publish jk-bms/sensor/jk-bms_*/state

// ── BLE JK BMS ───────────────────────────────────────────────────────────────
#define BMS_NAME_PREFIX  "JK"          // scan by name prefix (auto-discover)
#define BMS_CELL_COUNT   14            // 14S NMC pack
#define BMS_POLL_MS      5000          // request data every 5s (on-demand /poll only)
#define BMS_TIMEOUT_MS   60000         // BLE inactivity timeout before reconnect
#define BMS_SCAN_SEC     10            // scan duration per cycle

// ── OTA ──────────────────────────────────────────────────────────────────────
#define OTA_HOST         "jk-bms-reader"

// ── Debug ────────────────────────────────────────────────────────────────────
#define DEBUG_ENABLED    true
