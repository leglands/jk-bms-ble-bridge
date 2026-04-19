// JK BMS BLE → MQTT bridge + HTTP BLE diagnostic API
// API: GET /  GET /scan  GET /status  POST /connect  GET /disconnect  GET /poll
// Discovered MAC saved to NVS → auto-connect on next boot

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include "Config.h"

#define DBGF(...)  Serial.printf(__VA_ARGS__)
#define DBGLN(...) Serial.println(__VA_ARGS__)

// ── Globals ───────────────────────────────────────────────────────────────────
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);
WebServer    server(80);
Preferences  prefs;

NimBLEScan*  pScan        = nullptr;
NimBLEClient* pClient     = nullptr;
NimBLERemoteCharacteristic* pChr = nullptr;

String  savedMAC    = "";
String  bmsMAC      = "";
bool    bleConnected= false;
bool    secureMode  = false;

struct BLEEntry { String mac, name; int rssi; bool hasFFE0; uint8_t addrType; };
std::vector<BLEEntry> scanResults;
bool scanRunning = false;

uint8_t  rxBuf[320];
uint16_t rxLen = 0;
bool     rxStarted = false, rxComplete = false;
unsigned long lastNotify = 0, lastPoll = 0;
unsigned long lastConnectAttempt = 0, lastParse = 0;
uint32_t parseOkCount = 0, parseErrCount = 0;

struct BMSData {
  float cellV[24]={};
  int   cellCount=0;
  float minV=0,maxV=0,avgV=0,deltaV=0;
  float totalV=0,current=0,power=0,soc=0;
  float capRemain=0,capTotal=0;
  float temp1=0,temp2=0,tempMos=0;
  bool  charging=false,discharging=false,balancing=false;
  uint16_t errors=0;
  bool valid=false;
  unsigned long ts=0;
} bms;

// ── Helpers ───────────────────────────────────────────────────────────────────
inline uint16_t u16le(int o){return (uint16_t)rxBuf[o]|((uint16_t)rxBuf[o+1]<<8);}
inline uint32_t u32le(int o){return (uint32_t)rxBuf[o]|((uint32_t)rxBuf[o+1]<<8)|((uint32_t)rxBuf[o+2]<<16)|((uint32_t)rxBuf[o+3]<<24);}
inline int32_t  s32le(int o){return (int32_t)u32le(o);}

// ── WiFi ──────────────────────────────────────────────────────────────────────
void wifiSetup() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("[WiFi] connecting");
  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis()-t < 15000) {
    delay(300); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    DBGF("\n[WiFi] OK %s\n", WiFi.localIP().toString().c_str());
  } else {
    DBGLN("\n[WiFi] FAIL -- rebooting");
    delay(1000); ESP.restart();
  }
}

void otaSetup() {
  ArduinoOTA.setHostname(OTA_HOST);
  ArduinoOTA.onError([](ota_error_t e){ DBGF("[OTA] err %u\n",e); });
  ArduinoOTA.begin();
}

// ── MQTT ──────────────────────────────────────────────────────────────────────
// Forward declarations
void cmdScan();
void cmdConnect(const String& mac);

void mqttCallback(char* topic, byte* payload, unsigned int len) {
  String msg((char*)payload, len);
  DBGF("[MQTT] cmd: %s\n", msg.c_str());
  StaticJsonDocument<128> doc;
  if(deserializeJson(doc,msg)) return;
  String cmd = doc["cmd"].as<String>();
  if(cmd=="scan")                        { cmdScan(); }
  else if(cmd=="connect")                { cmdConnect(doc["mac"].as<String>()); }
  else if(cmd=="disconnect")             { if(pClient&&bleConnected) pClient->disconnect(); }
  else if(cmd=="poll" && bleConnected)   { rxComplete=false; rxLen=0; rxStarted=false; bleSendRequest(); }
}

bool mqttReconnect() {
  if (mqtt.connected()) return true;
  if (mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS,
                   TOPIC_ONLINE, 0, true, "false")) {
    mqtt.setCallback(mqttCallback);
    mqtt.subscribe("solar/bms/cmd");
    DBGLN("[MQTT] connected + subscribed solar/bms/cmd");
    return true;
  }
  return false;
}

// MQTT-triggered scan: publishes result to solar/bms/scan
void cmdScan() {
  if(bleConnected){ mqtt.publish("solar/bms/scan","{\"error\":\"already_connected\"}"); return; }
  scanResults.clear();
  DBGLN("[SCAN] MQTT-triggered scan...");
  pScan->clearResults();
  pScan->start(BMS_SCAN_SEC * 1000, false);
  unsigned long t=millis();
  while(pScan->isScanning() && millis()-t < (BMS_SCAN_SEC+2)*1000UL) {
    mqtt.loop(); delay(50);
  }
  pScan->stop();
  StaticJsonDocument<2048> doc;
  JsonArray arr=doc.to<JsonArray>();
  for(auto& e: scanResults){
    JsonObject o=arr.createNestedObject();
    o["mac"]=e.mac; o["name"]=e.name; o["rssi"]=e.rssi; o["ffe0"]=e.hasFFE0;
  }
  char buf[2048]; serializeJson(doc,buf);
  mqtt.publish("solar/bms/scan", buf);
  DBGF("[SCAN] done, %d devices\n", (int)scanResults.size());
}

// MQTT-triggered connect
void cmdConnect(const String& mac) {
  if(bleConnected && pClient) pClient->disconnect();
  delay(300);
  bool ok = bleConnectMAC(mac);
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"connected\":%s,\"mac\":\"%s\"}", ok?"true":"false", mac.c_str());
  mqtt.publish("solar/bms/scan", buf);
}

void mqttPublishOffline() {
  mqtt.publish(TOPIC_ONLINE, "false", true);
  mqtt.publish("jk-bms/status", "offline", false);
}

void mqttPublish(const BMSData& d) {
  if (!mqtt.connected()) return;
  StaticJsonDocument<1024> doc;
  doc["mac"]=bmsMAC; doc["soc"]=d.soc; doc["v"]=d.totalV;
  doc["a"]=d.current; doc["w"]=d.power;
  doc["min_v"]=d.minV; doc["max_v"]=d.maxV; doc["avg_v"]=d.avgV; doc["delta_v"]=d.deltaV;
  doc["t1"]=d.temp1; doc["t2"]=d.temp2; doc["t_mos"]=d.tempMos;
  doc["chg"]=d.charging; doc["dis"]=d.discharging; doc["bal"]=d.balancing;
  doc["err"]=d.errors; doc["cap_ah"]=d.capRemain; doc["cap_tot"]=d.capTotal;
  JsonArray cells=doc.createNestedArray("cells");
  for(int i=0;i<d.cellCount;i++) cells.add(d.cellV[i]);
  char buf[1024]; serializeJson(doc,buf);
  mqtt.publish(TOPIC_STATE, buf, false);
  mqtt.publish(TOPIC_ONLINE, "true", true);

  auto pub=[&](const char* sfx, float v, int dec=3){
    char t[80],val[24]; snprintf(t,sizeof(t),"%s/sensor/jk-bms_%s/state",TOPIC_JK_PREFIX,sfx);
    dtostrf(v,1,dec,val); mqtt.publish(t,val,false);
  };
  pub("total_voltage",d.totalV); pub("current",d.current); pub("power",d.power);
  pub("min_cell_voltage",d.minV); pub("max_cell_voltage",d.maxV);
  pub("average_cell_voltage",d.avgV); pub("delta_cell_voltage",d.deltaV);
  pub("capacity_remaining_derived",d.soc,1);
  pub("temperature_sensor_1",d.temp1,1); pub("temperature_sensor_2",d.temp2,1);
  pub("power_tube_temperature",d.tempMos,1);
  auto pubB=[&](const char* sfx, bool v){
    char t[80]; snprintf(t,sizeof(t),"%s/binary_sensor/jk-bms_%s/state",TOPIC_JK_PREFIX,sfx);
    mqtt.publish(t,v?"ON":"OFF",false);
  };
  pubB("charging",d.charging); pubB("discharging",d.discharging); pubB("balancing",d.balancing);
  mqtt.publish("jk-bms/status","online",false);
  for(int i=0;i<d.cellCount;i++){
    char t[80],v[16];
    snprintf(t,sizeof(t),"%s/sensor/jk-bms_cell_voltage_%d/state",TOPIC_JK_PREFIX,i+1);
    dtostrf(d.cellV[i],1,3,v); mqtt.publish(t,v,false);
  }
}

// ── BLE Parse ─────────────────────────────────────────────────────────────────
void parseFrame() {
  if (rxLen < 150) { parseErrCount++; DBGF("[BMS] frame too short %d\n",rxLen); return; }
  uint8_t frameType = rxBuf[4];
  DBGF("[BMS] frame type=0x%02X len=%d\n", frameType, rxLen);
  if (frameType != 0x02) {
    // 0x01=settings 0x03=device_info — BMS sends these automatically on connect
    // Only parse 0x02 (cell data); others are informational
    parseErrCount++;
    DBGF("[BMS] type 0x%02X received (not cell data, skipping parse)\n", frameType);
    return;
  }
  // Offsets verified from hex dump of JK BMS V11 firmware (55AAEB90 02 ...)
  // Cells start at byte 6 (uint16_le mV, 24 cell slots, cells 15-24 = 0 for 14S)
  for(int i=0;i<24&&(6+i*2+1)<rxLen;i++){
    uint16_t raw=u16le(6+i*2); bms.cellV[i]=raw/1000.0f;
    if(raw>100) bms.cellCount=i+1;
  }
  if(!bms.cellCount) bms.cellCount=BMS_CELL_COUNT;
  bms.minV=bms.cellV[0]; bms.maxV=bms.cellV[0]; float sum=0;
  for(int i=0;i<bms.cellCount;i++){
    if(bms.cellV[i]<bms.minV) bms.minV=bms.cellV[i];
    if(bms.cellV[i]>bms.maxV) bms.maxV=bms.cellV[i];
    sum+=bms.cellV[i];
  }
  // avgV / deltaV from frame (more accurate than calculated)
  if(rxLen>78){
    uint16_t fAvg = u16le(74); if(fAvg>500) bms.avgV=fAvg/1000.0f; else bms.avgV=sum/bms.cellCount;
    uint16_t fDelta = u16le(76); bms.deltaV = fDelta > 0 ? fDelta/1000.0f : (bms.maxV-bms.minV);
    bms.balancing = (u16le(70) > 0);  // balancing bitmask non-zero
  } else {
    bms.avgV=sum/bms.cellCount; bms.deltaV=bms.maxV-bms.minV;
  }
  // Offsets: ESPHome protocol + 32 bytes (V11 frame has 32 extra bytes in resistance block)
  // Cross-validated: batt_v(150), temp1(162), temp2(164), soc(173) all shift=+32 vs ESPHome
  // current: ESPHome byte 126 + 32 = 158 (int16, mA). Was wrongly at 170 = OCP timer field.
  // tempMos: ESPHome byte 134 + 32 = 166 (uint16, 0.1°C). Was at 144 = unknown field.
  if(rxLen>=175){
    bms.totalV  = u16le(150) / 1000.0f;           // mV → V  (ESPHome 118+32)
    bms.tempMos = u16le(166) / 10.0f;             // 0.1°C   (ESPHome 134+32, was 144)
    bms.temp1   = u16le(162) / 10.0f;             // 0.1°C   (ESPHome 130+32)
    bms.temp2   = u16le(164) / 10.0f;             // 0.1°C   (ESPHome 132+32)
    int16_t rawA = (int16_t)u16le(158);           // mA      (ESPHome 126+32, was 170=OCP timer)
    bms.current = rawA / 1000.0f;                 // mA → A  (positive = discharge, negative = charge)
    bms.soc     = rxBuf[173];                     // %       (ESPHome 141+32)
    bms.charging    = (bms.current < -0.05f);
    bms.discharging = (bms.current >  0.05f);
    bms.power   = bms.totalV * fabsf(bms.current);
  }
  bms.errors = 0;
  bms.valid=true; bms.ts=millis();
  lastParse = millis();
  parseOkCount++;
  DBGF("[BMS] %dS %.3fV %.2fA SoC=%d%% T1=%.1f T2=%.1f Tmos=%.1f min=%.3f max=%.3f delta=%.0fmV bal=%d\n",
       bms.cellCount,bms.totalV,bms.current,(int)bms.soc,bms.temp1,bms.temp2,bms.tempMos,
       bms.minV,bms.maxV,bms.deltaV*1000.0f,(int)bms.balancing);
}

// ── BLE Callbacks ─────────────────────────────────────────────────────────────
void notifyCB(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  lastNotify=millis();
  if(len>=4&&data[0]==0x55&&data[1]==0xAA&&data[2]==0xEB&&data[3]==0x90){
    rxLen=0; rxStarted=true; rxComplete=false;
  }
  if(!rxStarted) return;
  for(size_t i=0;i<len&&rxLen<sizeof(rxBuf);i++) rxBuf[rxLen++]=data[i];
  if(rxLen>=300){ rxComplete=true; rxStarted=false; }
}

class ClientCB : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient*) override { DBGLN("[BLE] connected"); bleConnected=true; }
  void onDisconnect(NimBLEClient*, int r) override {
    DBGF("[BLE] disconnected reason=%d\n",r);
    bleConnected=false; bms.valid=false;
    if(mqtt.connected()) mqttPublishOffline();
  }
};

class ScanCB : public NimBLEScanCallbacks {
  void onDiscovered(const NimBLEAdvertisedDevice* dev) override { handleDev(dev); }
  void onResult(const NimBLEAdvertisedDevice* dev) override { handleDev(dev); }
  void handleDev(const NimBLEAdvertisedDevice* dev) {
    String mac  = dev->getAddress().toString().c_str();
    String name = dev->getName().c_str();
    int    rssi = dev->getRSSI();
    bool   ffe0 = dev->isAdvertisingService(NimBLEUUID("FFE0"));
    DBGF("[SCAN] '%s' %s rssi=%d FFE0=%d\n", name.c_str(), mac.c_str(), rssi, ffe0);
    uint8_t atype=dev->getAddress().getType();
    for(auto& e: scanResults) if(e.mac==mac){ e.rssi=rssi; return; }
    scanResults.push_back({mac, name, rssi, ffe0, atype});
  }
} scanCB;

// ── BLE Connect ───────────────────────────────────────────────────────────────
bool bleConnectMAC(const String& mac) {
  DBGF("[BLE] connecting %s\n", mac.c_str());
  if(!pClient) {
    pClient = NimBLEDevice::createClient();
    pClient->setClientCallbacks(new ClientCB(), true);
  }
  if(secureMode) {
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  }
  pClient->setConnectionParams(12,12,0,150);
  pClient->setConnectTimeout(8000);
  // Find address type from scan cache; default to PUBLIC for JK BMS
  uint8_t addrType = BLE_ADDR_PUBLIC;
  for(auto& e: scanResults) if(e.mac==mac){ addrType=e.addrType; break; }
  NimBLEAddress addr(std::string(mac.c_str()), addrType);
  if(!pClient->connect(addr)){
    DBGLN("[BLE] connect failed");
    if(!secureMode){ secureMode=true; }
    return false;
  }
  secureMode=false;
  NimBLERemoteService* svc=pClient->getService("FFE0");
  if(!svc){ DBGLN("[BLE] FFE0 not found"); pClient->disconnect(); return false; }
  pChr=svc->getCharacteristic("FFE1");
  if(!pChr||!pChr->canNotify()){ DBGLN("[BLE] FFE1 not found"); pClient->disconnect(); return false; }
  if(!pChr->subscribe(true, notifyCB)){ DBGLN("[BLE] subscribe failed"); pClient->disconnect(); return false; }
  DBGF("[BLE] subscribed OK — waiting for BMS push (0x02 cell data)\n");
  bmsMAC=mac;
  prefs.begin("bms",false);
  prefs.putString("mac",mac);
  prefs.end();
  delay(1000);          // let BMS send auto-frames (0x01 settings, 0x03 device-info)
  bleSendRequest97();   // 0x97 = device info; BMS sends 0x03 response
  delay(2000);          // wait for 0x03 device-info response to complete
  bleSendRequest();     // 0x96 = start cell-data push cycle (0x02 at ~3Hz)
  lastPoll = millis();
  return true;
}

void bleSendRequest97() {
  // Device info request — must send FIRST to initialize BMS session
  if(!bleConnected||!pChr) return;
  uint8_t frame[20]={0xAA,0x55,0x90,0xEB,0x97,0x00};
  uint8_t crc=0; for(int i=0;i<19;i++) crc+=frame[i]; frame[19]=crc; // 0x11
  pChr->writeValue(frame,20,false);
  DBGLN("[BLE] sent 0x97 device-info init");
}

void bleSendRequest() {
  // Cell data request — send 0x97 first on connect, then this every BMS_POLL_MS
  if(!bleConnected||!pChr) return;
  uint8_t frame[20]={0xAA,0x55,0x90,0xEB,0x96,0x00};
  uint8_t crc=0; for(int i=0;i<19;i++) crc+=frame[i]; frame[19]=crc; // 0x10
  pChr->writeValue(frame,20,false);
}

// ── HTTP API ──────────────────────────────────────────────────────────────────
void sendJSON(const String& json, int code=200) {
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(code,"application/json",json);
}

void handleScan() {
  if(bleConnected){ sendJSON("{\"error\":\"BLE connected, disconnect first\"}",400); return; }
  scanResults.clear();
  scanRunning=true;
  pScan->clearResults();
  pScan->start(BMS_SCAN_SEC * 1000, false);
  scanRunning=false;
  StaticJsonDocument<2048> doc;
  JsonArray arr=doc.to<JsonArray>();
  for(auto& e: scanResults){
    JsonObject o=arr.createNestedObject();
    o["mac"]=e.mac; o["name"]=e.name; o["rssi"]=e.rssi; o["ffe0"]=e.hasFFE0;
  }
  String out; serializeJson(doc,out);
  sendJSON(out);
}

void handleConnect() {
  if(!server.hasArg("plain")){ sendJSON("{\"error\":\"no body\"}",400); return; }
  StaticJsonDocument<128> req;
  if(deserializeJson(req,server.arg("plain"))){ sendJSON("{\"error\":\"bad JSON\"}",400); return; }
  String mac=req["mac"].as<String>();
  if(mac.isEmpty()){ sendJSON("{\"error\":\"mac required\"}",400); return; }
  lastConnectAttempt = millis();
  if(bleConnected && pClient){ pClient->disconnect(); delay(500); }
  bool ok=bleConnectMAC(mac);
  if(ok) sendJSON("{\"ok\":true,\"mac\":\""+mac+"\"}");
  else   sendJSON("{\"ok\":false,\"error\":\"connect failed\"}",500);
}

void handleDisconnect() {
  if(pClient&&bleConnected) pClient->disconnect();
  bleConnected=false; bms.valid=false;
  sendJSON("{\"ok\":true}");
}

void handlePoll() {
  if(!bleConnected){ sendJSON("{\"error\":\"not connected\"}",400); return; }
  rxComplete=false; rxLen=0; rxStarted=false;
  bleSendRequest();
  unsigned long t=millis();
  while(!rxComplete&&millis()-t<3000) { delay(10); server.handleClient(); }
  if(!rxComplete){ sendJSON("{\"error\":\"timeout\"}",504); return; }
  parseFrame();
  if(!bms.valid){ sendJSON("{\"error\":\"parse failed\"}",500); return; }
  StaticJsonDocument<512> doc;
  doc["mac"]=bmsMAC; doc["soc"]=bms.soc; doc["v"]=bms.totalV;
  doc["a"]=bms.current; doc["w"]=bms.power;
  doc["min_v"]=bms.minV; doc["max_v"]=bms.maxV; doc["delta_mv"]=(int)(bms.deltaV*1000);
  doc["t1"]=bms.temp1; doc["t2"]=bms.temp2; doc["t_mos"]=bms.tempMos;
  doc["chg"]=bms.charging; doc["dis"]=bms.discharging; doc["bal"]=bms.balancing;
  doc["err"]=bms.errors; doc["cells"]=bms.cellCount;
  JsonArray cv=doc.createNestedArray("cell_v");
  for(int i=0;i<bms.cellCount;i++) cv.add(bms.cellV[i]);
  String out; serializeJson(doc,out); sendJSON(out);
}

void handleStatus() {
  StaticJsonDocument<512> doc;
  doc["ip"]=WiFi.localIP().toString();
  doc["ble_connected"]=bleConnected;
  doc["bms_mac"]=bmsMAC;
  doc["saved_mac"]=savedMAC;
  doc["mqtt"]=mqtt.connected();
  doc["uptime_s"]=(unsigned long)(millis()/1000);
  if(bms.valid){
    doc["soc"]=bms.soc; doc["v"]=bms.totalV; doc["a"]=bms.current;
    doc["min_v"]=bms.minV; doc["max_v"]=bms.maxV;
    doc["delta_mv"]=(int)(bms.deltaV*1000);
    doc["t1"]=bms.temp1; doc["t2"]=bms.temp2; doc["t_mos"]=bms.tempMos;
    doc["chg"]=bms.charging; doc["dis"]=bms.discharging; doc["bal"]=bms.balancing;
    doc["err"]=bms.errors; doc["alert_active"]=(bms.errors != 0);
    doc["age_s"]=(unsigned long)((millis()-bms.ts)/1000);
  }
  String out; serializeJson(doc,out); sendJSON(out);
}

void handleDebug() {
  StaticJsonDocument<768> doc;
  doc["ip"]=WiFi.localIP().toString();
  doc["ble_connected"]=bleConnected;
  doc["scan_running"]=scanRunning;
  doc["scan_count"]=scanResults.size();
  doc["rx_len"]=rxLen;
  doc["rx_started"]=rxStarted;
  doc["rx_complete"]=rxComplete;
  doc["last_notify_ms"]=lastNotify;
  doc["last_poll_ms"]=lastPoll;
  doc["last_connect_ms"]=lastConnectAttempt;
  doc["last_parse_ms"]=lastParse;
  doc["parse_ok"]=parseOkCount;
  doc["parse_err"]=parseErrCount;
  doc["mqtt"]=mqtt.connected();
  doc["uptime_s"]=(unsigned long)(millis()/1000);
  if(bms.valid){
    doc["soc"]=bms.soc; doc["v"]=bms.totalV; doc["a"]=bms.current;
    doc["min_v"]=bms.minV; doc["max_v"]=bms.maxV;
    doc["delta_mv"]=(int)(bms.deltaV*1000);
    doc["t1"]=bms.temp1; doc["t2"]=bms.temp2; doc["t_mos"]=bms.tempMos;
    doc["chg"]=bms.charging; doc["dis"]=bms.discharging; doc["bal"]=bms.balancing;
    doc["err"]=bms.errors; doc["alert_active"]=(bms.errors != 0);
    doc["age_s"]=(unsigned long)((millis()-bms.ts)/1000);
  }
  String out; serializeJson(doc,out); sendJSON(out);
}

static const char HTML_PAGE[] PROGMEM = R"HTMLEOF(<!DOCTYPE html><html><head><meta charset='utf-8'>
<title>JK BMS</title><style>
body{font:14px monospace;background:#111;color:#eee;padding:20px}
button{padding:8px 14px;margin:4px;background:#333;color:#eee;border:1px solid #555;cursor:pointer;border-radius:4px}
button:hover{background:#555}
input{padding:6px;background:#222;color:#eee;border:1px solid #555;border-radius:4px;width:220px}
pre{background:#1a1a1a;padding:12px;border-radius:6px;white-space:pre-wrap;word-break:break-all}
h2{color:#facc15}
</style></head><body>
<h2>JK BMS BLE API</h2>
<button onclick="req('/status')">Status</button>
<button onclick="scan()">Scan BLE (10s)</button>
<button onclick="req('/poll')">Poll BMS</button>
<button onclick="req('/disconnect')">Disconnect</button>
<br><br>
<input id='mac' placeholder='MAC ex: aa:bb:cc:dd:ee:ff'>
<button onclick="doConnect()">Connect to MAC</button>
<pre id='out'>...</pre>
<script>
async function req(url){
  document.getElementById('out').textContent='loading...';
  try{
    var r=await fetch(url);
    var t=await r.text();
    document.getElementById('out').textContent=JSON.stringify(JSON.parse(t),null,2);
  }catch(e){document.getElementById('out').textContent='Error: '+e;}
}
async function scan(){
  document.getElementById('out').textContent='scanning 10s...';
  try{
    var r=await fetch('/scan');
    var data=await r.json();
    var lines=data.map(function(d){
      return d.rssi+' dBm  '+d.mac+'  "'+d.name+'"'+(d.ffe0?' [FFE0]':'');
    }).sort(function(a,b){return parseInt(b)-parseInt(a);});
    document.getElementById('out').textContent=lines.join('\n');
  }catch(e){document.getElementById('out').textContent='Error: '+e;}
}
async function doConnect(){
  var mac=document.getElementById('mac').value.trim();
  if(!mac)return;
  document.getElementById('out').textContent='connecting...';
  try{
    var r=await fetch('/connect',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mac:mac})});
    var t=await r.text();
    document.getElementById('out').textContent=JSON.stringify(JSON.parse(t),null,2);
  }catch(e){document.getElementById('out').textContent='Error: '+e;}
}
</script></body></html>)HTMLEOF";

void handleApiLive() {
  StaticJsonDocument<384> doc;
  doc["protocol"] = "raw-live-v1";
  doc["id"]       = "jkbms";
  doc["role"]     = "bms";
  doc["ts_ms"]    = millis();
  JsonObject raw = doc.createNestedObject("raw");
  if (bms.valid) {
    raw["soc_pct"]      = bms.soc;
    raw["v"]            = bms.totalV;
    raw["a"]            = bms.current;
    raw["cell_min_v"]   = bms.minV;
    raw["cell_max_v"]   = bms.maxV;
    raw["cell_delta_mv"] = (int)(bms.deltaV * 1000);
    raw["temp1_c"]      = bms.temp1;
    raw["temp2_c"]      = bms.temp2;
    raw["temp_mos_c"]   = bms.tempMos;
    raw["charging"]     = bms.charging;
    raw["discharging"]  = bms.discharging;
    raw["balancing"]    = bms.balancing;
    raw["errors"]       = bms.errors;
    raw["alert_active"] = (bms.errors != 0);
    raw["age_s"]        = (unsigned long)((millis() - bms.ts) / 1000);
    // compat top-level keys
    doc["soc"]   = bms.soc;
    doc["v"]     = bms.totalV;
    doc["a"]     = bms.current;
  } else {
    raw["ble_connected"] = bleConnected;
    doc["soc"] = (int)-1;
  }
  String out; serializeJson(doc, out); sendJSON(out);
}

void handleApiCapabilities() {
  StaticJsonDocument<256> doc;
  doc["protocol"] = "raw-live-v1";
  doc["id"]       = "jkbms";
  JsonArray keys  = doc.createNestedArray("raw_keys");
  keys.add("soc_pct"); keys.add("v"); keys.add("a");
  keys.add("cell_min_v"); keys.add("cell_max_v"); keys.add("cell_delta_mv");
  keys.add("temp1_c"); keys.add("errors"); keys.add("age_s");
  String out; serializeJson(doc, out); sendJSON(out);
}

void handleRoot() {
  server.send_P(200, "text/html", HTML_PAGE);
}

void serverSetup() {
  server.on("/",                HTTP_GET,  handleRoot);
  server.on("/status",          HTTP_GET,  handleStatus);
  server.on("/debug",           HTTP_GET,  handleDebug);
  server.on("/scan",            HTTP_GET,  handleScan);
  server.on("/connect",         HTTP_POST, handleConnect);
  server.on("/disconnect",      HTTP_GET,  handleDisconnect);
  server.on("/poll",            HTTP_GET,  handlePoll);
  server.on("/api/live",        HTTP_GET,  handleApiLive);
  server.on("/api/capabilities",HTTP_GET,  handleApiCapabilities);
  server.begin();
}

// ── Setup / Loop ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  DBGLN("\n[BOOT] JK BMS reader v2");

  prefs.begin("bms",true);
  savedMAC=prefs.getString("mac","");
  prefs.end();
  DBGF("[NVS] savedMAC='%s'\n", savedMAC.c_str());

  NimBLEDevice::init("jk-bms-reader");
  NimBLEDevice::setPower(9);

  wifiSetup();
  otaSetup();
  serverSetup();

  mqtt.setServer(MQTT_SERVER, MQTT_PORT);
  mqtt.setBufferSize(2048);

  pScan = NimBLEDevice::getScan();
  pScan->setScanCallbacks(&scanCB, false);
  pScan->setActiveScan(true);
  pScan->setInterval(100);
  pScan->setWindow(99);

  DBGF("[HTTP] http://%s/\n", WiFi.localIP().toString().c_str());

  if (savedMAC.length() == 17) {
    DBGF("[BLE] auto-connect saved MAC %s\n", savedMAC.c_str());
    bleConnectMAC(savedMAC);
  } else {
    DBGLN("[BLE] no saved MAC -- open http://<ip>/ to scan & connect");
  }
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  if(!mqtt.connected()) mqttReconnect();
  mqtt.loop();

  // NO auto-poll: after 0x97 init on connect, BMS pushes 0x02 at ~3Hz automatically.
  // Sending 0x96 while BMS is in push cycle causes disconnect → reconnect → BMS beep.
  // /poll HTTP and MQTT {"cmd":"poll"} still available for on-demand reads.

  // Reconnect BLE if disconnected and we have a saved MAC
  if(!bleConnected && savedMAC.length()==17) {
    static unsigned long lastReconnect = 0;
    if(millis()-lastReconnect > 10000) {   // retry every 10s
      lastReconnect = millis();
      DBGLN("[BLE] reconnecting...");
      bleConnectMAC(savedMAC);
    }
  }

  // BLE inactivity timeout (no notification for BMS_TIMEOUT_MS)
  if(bleConnected && lastNotify>0 && millis()-lastNotify > BMS_TIMEOUT_MS){
    DBGLN("[BLE] notification timeout -- disconnecting");
    if(pClient) pClient->disconnect();
    lastNotify = 0;
  }

  // Parse-stale watchdog: connected + notifications arriving BUT no valid frame parsed
  // in 5min → BMS push cycle stopped (e.g. protection mode). Force reconnect to restart.
  if(bleConnected && lastParse>0 && millis()-lastParse > 300000UL){
    DBGLN("[BLE] parse stale 5min -- forcing reconnect to restart push cycle");
    if(pClient) pClient->disconnect();
    lastParse = 0;
    lastNotify = 0;
  }

  if(rxComplete && !scanRunning){
    rxComplete=false;
    parseFrame();
    if(bms.valid && mqtt.connected()) mqttPublish(bms);
  }
}
