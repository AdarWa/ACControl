#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ArduinoOTA.h>
#include <IRrecv.h>
#include <IRremoteESP8266.h>
#include <IRutils.h>
#include <IRsend.h>
#include <ir_Gree.h>
#include <ArduinoHA.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include "secrets.h"

// Defines
#define BROKER_ADDR IPAddress(192, 168, 1, 32)
#define STATE_STORE_FILE "/ac_state.json"
#define AUTO_SEND_DIRTY false

// Macros
#define c_min(a,b) ((a) < (b) ? (a) : (b))

// Pins and constants
const uint16_t kIrLed = 4;      // D2 for IR LED
const uint8_t BOOT_OTA_PIN = 5; // pin used to trigger OTA only mode at boot
const uint32_t WIFI_RETRY_BASE = 2000;     // ms
const uint32_t WIFI_RETRY_MAX = 300000;    // 5 minutes
const uint32_t MQTT_RETRY_BASE = 2000;
const uint32_t MQTT_RETRY_MAX = 120000;    // 2 minutes
const uint32_t STATE_SYNC_INTERVAL = 5000; // ms - how often to flush state if dirty
const uint32_t AUTO_SEND_DELAY = 750;      // ms - small delay after last change to send IR

// Globals: networking and HA
WiFiClient client;
HADevice device;
HAMqtt mqtt(client, device);
String deviceName; // cached so HADevice can reference stable storage

// Entities
HASwitch power("power");
HAButton sendBtn("send");
HASwitch eco("eco");
HASwitch ifeel("ifeel");
HASwitch light("light");
HASwitch sleep("sleep");
HASwitch turbo("turbo");
HASwitch xfan("xfan");
HANumber fan("fan");
HANumber temp("temperature");
HASelect mode("mode");
HASelect vertswing("vertical_swing");
HASelect horzswing("horizontal_swing");
HASensor rssiSensor("wifi_rssi");

// IR
IRGreeAC ac(kIrLed, gree_ac_remote_model_t::YAW1F, false, true);

// State structure
struct ACState {
  bool power = false;
  bool eco = false;
  bool ifeel = false;
  bool light = true;
  bool sleep = false;
  bool turbo = false;
  bool xfan = true;
  uint8_t fan = 0;
  uint8_t temp = 20;
  int8_t mode = 1;
  int8_t vertswing = 1;
  int8_t horzswing = 1;
  bool valid = false;
} currentState;

bool autoSendEnabled = true;    // send IR automatically after state change
volatile bool dirtyState = false;
unsigned long lastStateChangeMs = 0;
unsigned long lastStateSaveMs = 0;

// Connectivity tracking
unsigned long wifiRetryDelay = WIFI_RETRY_BASE;
unsigned long mqttRetryDelay = MQTT_RETRY_BASE;
unsigned long lastWifiConnectedMs = 0;
unsigned long lastMqttReconnectAttempt = 0;
unsigned long uptimeStartMs = 0;

bool otaOnlyMode = false;

// Forward declarations
void loadStateFromFS();
void saveStateToFS(bool force = false);
void applyStateToAC(const ACState &s, bool sendNow = false);
void publishStatesToHA(bool force = false);
void handleAutoSend();
void onSwitchCommand(bool state, HASwitch* sender);
void onNumberCommand(HANumeric number, HANumber* sender);
void onSelectCommand(int8_t index, HASelect* sender);
void onButtonCommand(HAButton* sender);
void ensureWiFi();
void ensureMQTT();
void publishAvailability(bool online);
void setupEntities();
String uniqueIdFromMac(const byte* macBytes);
String uniqueIdFromMac();

// --------------------------- Persistence ---------------------------
void loadStateFromFS() {
  if (!LittleFS.exists(STATE_STORE_FILE)) {
    Serial.println("State file not found, using defaults.");
    return;
  }
  File f = LittleFS.open(STATE_STORE_FILE, "r");
  if (!f) {
    Serial.println("Failed to open state file for reading.");
    return;
  }
  StaticJsonDocument<512> doc;
  DeserializationError err = deserializeJson(doc, f);
  f.close();
  if (err) {
    Serial.print("Failed to parse state JSON: ");
    Serial.println(err.c_str());
    return;
  }
  currentState.power = doc["power"] | currentState.power;
  currentState.eco = doc["eco"] | currentState.eco;
  currentState.ifeel = doc["ifeel"] | currentState.ifeel;
  currentState.light = doc["light"] | currentState.light;
  currentState.sleep = doc["sleep"] | currentState.sleep;
  currentState.turbo = doc["turbo"] | currentState.turbo;
  currentState.xfan = doc["xfan"] | currentState.xfan;
  currentState.fan = doc["fan"] | currentState.fan;
  currentState.temp = doc["temp"] | currentState.temp;
  currentState.mode = doc["mode"] | currentState.mode;
  currentState.vertswing = doc["vertswing"] | currentState.vertswing;
  currentState.horzswing = doc["horzswing"] | currentState.horzswing;
  currentState.valid = true;
  Serial.println("Loaded state from LittleFS.");
}

void saveStateToFS(bool force) {
  unsigned long now = millis();
  // Throttle saves to avoid flash wear
  if (!force && (now - lastStateSaveMs) < 3000) return;
  lastStateSaveMs = now;

  StaticJsonDocument<512> doc;
  doc["power"] = currentState.power;
  doc["eco"] = currentState.eco;
  doc["ifeel"] = currentState.ifeel;
  doc["light"] = currentState.light;
  doc["sleep"] = currentState.sleep;
  doc["turbo"] = currentState.turbo;
  doc["xfan"] = currentState.xfan;
  doc["fan"] = currentState.fan;
  doc["temp"] = currentState.temp;
  doc["mode"] = currentState.mode;
  doc["vertswing"] = currentState.vertswing;
  doc["horzswing"] = currentState.horzswing;

  File f = LittleFS.open(STATE_STORE_FILE, "w");
  if (!f) {
    Serial.println("Failed to open state file for write.");
    return;
  }
  if (serializeJson(doc, f) == 0) {
    Serial.println("Failed to write JSON to file.");
  } else {
    Serial.println("State saved to LittleFS.");
  }
  f.close();
}

// --------------------------- HA / Entity callbacks ---------------------------
void setCurrentStateFromEntities() {
  // set currentState from entity objects - used on boot after loading persisted state
  currentState.power = power.getCurrentState();
  currentState.eco = eco.getCurrentState();
  currentState.ifeel = ifeel.getCurrentState();
  currentState.light = light.getCurrentState();
  currentState.sleep = sleep.getCurrentState();
  currentState.turbo = turbo.getCurrentState();
  currentState.xfan = xfan.getCurrentState();
  currentState.fan = fan.getCurrentState().getBaseValue();
  currentState.temp = temp.getCurrentState().toUInt8();
  currentState.mode = mode.getCurrentState();
  currentState.vertswing = vertswing.getCurrentState();
  currentState.horzswing = horzswing.getCurrentState();
  currentState.valid = true;
}

void markDirtyAndMaybeSend() {
  dirtyState = true;
  lastStateChangeMs = millis();
}

void onSwitchCommand(bool state, HASwitch* sender) {
  if (sender == &power) {
    currentState.power = state;
    if (state) ac.on(); else ac.off();
  } else if (sender == &eco) {
    currentState.eco = state;
    ac.setEcono(state);
  } else if (sender == &ifeel) {
    currentState.ifeel = state;
    ac.setIFeel(state);
  } else if (sender == &light) {
    currentState.light = state;
    ac.setLight(state);
  } else if (sender == &sleep) {
    currentState.sleep = state;
    ac.setSleep(state);
  } else if (sender == &turbo) {
    currentState.turbo = state;
    ac.setTurbo(state);
  } else if (sender == &xfan) {
    currentState.xfan = state;
    ac.setXFan(state);
  } else {
    Serial.println("Unknown switch command");
    return;
  }
  sender->setState(state);
  markDirtyAndMaybeSend();
}

void onNumberCommand(HANumeric number, HANumber* sender) {
  if (!number.isSet()) {
    Serial.println("Number command not set. Ignoring.");
    return;
  }
  uint8_t val = number.toUInt8();
  if (sender == &fan) {
    val = constrain(val, 0, 3);
    currentState.fan = val;
    ac.setFan(val);
    sender->setState(val);
  } else if (sender == &temp) {
    val = constrain(val, 16, 30);
    currentState.temp = val;
    ac.setTemp(val);
    sender->setState(val);
  } else {
    Serial.println("Unknown number command");
    return;
  }
  markDirtyAndMaybeSend();
}

void onSelectCommand(int8_t index, HASelect* sender) {
  if (sender == &mode) {
    // options are: Circulation;Cool;Dry;Fan;Heat
    if (index < 0 || index > 4) index = 1;
    currentState.mode = index;
    ac.setMode(index);
    sender->setState(index);
  } else if (sender == &vertswing) {
    // map index to gree api
    if (index < 0) index = 0;
    if (index > 8) index = 8;
    currentState.vertswing = index;
    int arg = (index > 6) ? index + 2 : index + 1;
    ac.setSwingVertical(false, arg);
    sender->setState(index);
  } else if (sender == &horzswing) {
    if (index < 0) index = 0;
    if (index > 6) index = 6;
    currentState.horzswing = index;
    ac.setSwingHorizontal(index);
    sender->setState(index);
  } else {
    Serial.println("Unknown select command");
    return;
  }
  markDirtyAndMaybeSend();
}

void onButtonCommand(HAButton* sender) {
  if (sender == &sendBtn) {
    Serial.println("Manual send requested.");
    ac.send();
    dirtyState = false; // after manual send clear dirty
  }
}

// --------------------------- Connectivity helpers ---------------------------
void publishAvailability(bool online) {
  Serial.printf("Availability: %s\n", online ? "online" : "offline");
}

void ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    lastWifiConnectedMs = millis();
    wifiRetryDelay = WIFI_RETRY_BASE; // reset backoff on success
    return;
  }

  unsigned long now = millis();
  static unsigned long lastAttemptMs = 0;
  if (now - lastAttemptMs < wifiRetryDelay) return; // backoff waiting
  lastAttemptMs = now;

  Serial.printf("WiFi disconnected, trying to connect... delay %lu ms\n", wifiRetryDelay);
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long attemptStart = millis();
  // Try briefly here to connect synchronously
  while (WiFi.status() != WL_CONNECTED && millis() - attemptStart < 5000) {
    delay(200);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi reconnected.");
    wifiRetryDelay = WIFI_RETRY_BASE;
  } else {
    Serial.println("\nWiFi reconnect attempt failed.");
    wifiRetryDelay = c_min(wifiRetryDelay * 2, WIFI_RETRY_MAX);
  }

  // If we have been offline a long time, reboot to recover
  if (millis() - lastWifiConnectedMs > 15UL * 60UL * 1000UL) { // 15 minutes
    Serial.println("WiFi down too long, restarting device.");
    saveStateToFS(true);
    delay(200);
    ESP.restart();
  }
}

void ensureMQTT() {
  unsigned long now = millis();
  if (now - lastMqttReconnectAttempt < mqttRetryDelay) {
    return;
  }
  lastMqttReconnectAttempt = now;
  Serial.println("Ensuring MQTT - attempting to (re)start client.");
  mqtt.begin(BROKER_ADDR, BROKER_USER, BROKER_PASS);

  // After starting, give the client a moment to connect during next mqtt.loop() call.
  mqttRetryDelay = c_min(mqttRetryDelay * 2, MQTT_RETRY_MAX);
}

// --------------------------- Utility ---------------------------
String uniqueIdFromMac(const byte* macBytes) {
  char buf[40];
  sprintf(buf, "ac_%02X%02X%02X%02X%02X%02X", macBytes[0], macBytes[1], macBytes[2], macBytes[3], macBytes[4], macBytes[5]);
  return String(buf);
}

String uniqueIdFromMac() {
  byte mac[WL_MAC_ADDR_LENGTH];
  WiFi.macAddress(mac);
  return uniqueIdFromMac(mac);
}

void publishStatesToHA(bool force) {
  power.setState(currentState.power, force);
  eco.setState(currentState.eco, force);
  ifeel.setState(currentState.ifeel, force);
  light.setState(currentState.light, force);
  sleep.setState(currentState.sleep, force);
  turbo.setState(currentState.turbo, force);
  xfan.setState(currentState.xfan, force);
  fan.setState(currentState.fan, force);
  temp.setState(currentState.temp, force);
  mode.setState(currentState.mode, force);
  vertswing.setState(currentState.vertswing, force);
  horzswing.setState(currentState.horzswing, force);
  // publish RSSI sensor
  int rssi = WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
  char buf[10];
  sprintf(buf, "%d", rssi);
  rssiSensor.setValue(buf);
}

void applyStateToAC(const ACState &s, bool sendNow) {
  // apply values to state struct
  if (s.power) ac.on(); else ac.off();
  ac.setEcono(s.eco);
  ac.setIFeel(s.ifeel);
  ac.setLight(s.light);
  ac.setSleep(s.sleep);
  ac.setTurbo(s.turbo);
  ac.setXFan(s.xfan);
  ac.setFan(s.fan);
  ac.setTemp(s.temp);
  ac.setMode(s.mode);
  ac.setSwingVertical(false, s.vertswing > 6 ? s.vertswing + 2 : s.vertswing + 1);
  ac.setSwingHorizontal(s.horzswing);
  if (sendNow) {
    ac.send();
  }
}

// --------------------------- Setup / Loop ---------------------------
void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.println("Booting...");

  // LittleFS for persistent state
  if (!LittleFS.begin()) {
    Serial.println("Failed to mount LittleFS. Continuing without persistence.");
  }

  pinMode(BOOT_OTA_PIN, INPUT_PULLUP);
  if (digitalRead(BOOT_OTA_PIN) == LOW) {
    otaOnlyMode = true;
    Serial.println("OTA-only rescue: boot pin held low.");
  }

  // LED and other pins
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  WiFi.mode(WIFI_STA);

  byte mac[WL_MAC_ADDR_LENGTH];
  WiFi.macAddress(mac);
  if (!device.setUniqueId(mac, WL_MAC_ADDR_LENGTH)) {
    Serial.println("Failed to set device unique ID (already set?).");
  }

  deviceName = uniqueIdFromMac(mac);
  // Unique device name from MAC; keep backing storage alive for HADevice serializer
  device.setName(deviceName.c_str());
  device.setSoftwareVersion("1.1.0");
  device.setManufacturer("Wasserman Inc.");
  device.setModel("ESP8266");

  // WiFi connect
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    Serial.print(".");
    delay(250);
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected, IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Initial WiFi connect failed, continuing - background reconnect enabled.");
  }

  // OTA setup (non-blocking)
  ArduinoOTA.onStart([]() {
    Serial.println("OTA start");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("\nOTA end");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    Serial.printf("OTA progress: %u%%\n", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t err) {
    Serial.printf("OTA Error[%u]\n", err);
  });
  ArduinoOTA.begin();
  Serial.println("OTA ready");
  
  if(otaOnlyMode) return;

  // init IR
  ac.begin();

  // load persisted state and apply
  loadStateFromFS();

  // Setup HA entities and callbacks
  setupEntities();

  // If we loaded a persisted state, set entities and apply to IR without sending yet
  if (currentState.valid) {
    publishStatesToHA(true);
    applyStateToAC(currentState, false);
  } else {
    // no valid persisted state, ensure device defaults and publish
    currentState.valid = true;
    // The initial values are already set earlier by the entity defaults in setupEntities
    // Set current state from the entities to keep local structure consistent
    setCurrentStateFromEntities();
    publishStatesToHA(true);
    applyStateToAC(currentState, false);
  }

  // Start MQTT
  mqtt.begin(BROKER_ADDR, BROKER_USER, BROKER_PASS);
  mqtt.loop(); // first loop to trigger connection/discovery
  publishAvailability(true);

  // tracking times
  uptimeStartMs = millis();
  lastWifiConnectedMs = (WiFi.status() == WL_CONNECTED) ? millis() : 0;
  lastStateSaveMs = millis();

  // If in OTA-only mode, do not attempt to operate MQTT/AC - stay in loop handling OTA
  if (otaOnlyMode) {
    Serial.println("Device in OTA-only mode. Regular functions suspended until pin released or rebooted.");
    digitalWrite(LED_BUILTIN, LOW);
  }
}

void setupEntities() {
  // Switches
  power.setIcon("mdi:power");
  power.setName("Power");
  power.onCommand(onSwitchCommand);
  power.setState(false);

  eco.setIcon("mdi:leaf");
  eco.setName("Eco Mode");
  eco.onCommand(onSwitchCommand);
  eco.setState(false);

  ifeel.setIcon("mdi:home-thermometer");
  ifeel.setName("I Feel");
  ifeel.onCommand(onSwitchCommand);
  ifeel.setState(false);

  sleep.setIcon("mdi:sleep");
  sleep.setName("Sleep");
  sleep.onCommand(onSwitchCommand);
  sleep.setState(false);

  sendBtn.setIcon("mdi:send");
  sendBtn.setName("Send");
  sendBtn.onCommand(onButtonCommand);

  light.setIcon("mdi:lightbulb");
  light.setName("Light");
  light.onCommand(onSwitchCommand);
  light.setState(true);

  turbo.setIcon("mdi:fan-alert");
  turbo.setName("Turbo");
  turbo.onCommand(onSwitchCommand);
  turbo.setState(false);

  xfan.setIcon("mdi:fan-remove");
  xfan.setName("X Fan");
  xfan.onCommand(onSwitchCommand);
  xfan.setState(true);

  // Numbers
  fan.setIcon("mdi:fan");
  fan.setName("Fan Speed");
  fan.onCommand(onNumberCommand);
  fan.setMin(0);
  fan.setMax(3);
  fan.setMode(HANumber::ModeBox);
  fan.setState(0);

  temp.setIcon("mdi:temperature-celsius");
  temp.setName("Temperature");
  temp.onCommand(onNumberCommand);
  temp.setMin(16);
  temp.setMax(30);
  temp.setMode(HANumber::ModeBox);
  temp.setState(20);

  // Selects
  mode.setOptions("Circulation;Cool;Dry;Fan;Heat");
  mode.setIcon("mdi:snowflake");
  mode.setName("Mode");
  mode.onCommand(onSelectCommand);
  mode.setState(1);

  vertswing.setOptions("Auto;Up;Middle Up;Middle;Middle Down;Down;Down Auto;Middle Auto;Up Auto");
  vertswing.setIcon("mdi:pan-vertical");
  vertswing.setName("Vertical Swing");
  vertswing.onCommand(onSelectCommand);
  vertswing.setState(0);

  horzswing.setOptions("Off;Auto;Max Left;Left;Middle;Right;Max Right");
  horzswing.setIcon("mdi:pan-horizontal");
  horzswing.setName("Horizontal Swing");
  horzswing.onCommand(onSelectCommand);
  horzswing.setState(0);

  // Sensor for RSSI
  rssiSensor.setName("WiFi RSSI");
  rssiSensor.setIcon("mdi:wifi");
  rssiSensor.setUnitOfMeasurement("dBm");
}

// --------------------------- Periodic tasks ---------------------------
void handleAutoSend() {
  if (!dirtyState || AUTO_SEND_DIRTY) return;
  unsigned long now = millis();
  // If last change older than AUTO_SEND_DELAY, send IR
  if ((now - lastStateChangeMs) >= AUTO_SEND_DELAY) {
    if (autoSendEnabled) {
      Serial.println("Auto-sending IR due to state change.");
      applyStateToAC(currentState, true);
    } else {
      Serial.println("State dirty but auto-send disabled.");
    }
    dirtyState = false;
    saveStateToFS();
  }
}

static unsigned long ledToggleMs = 0;

// --------------------------- Main loop ---------------------------
void loop() {
  ArduinoOTA.handle();

  if (otaOnlyMode) {
    delay(50);
    return;
  }

  ensureWiFi();
  ensureMQTT();

  mqtt.loop();

  // Auto send IR if dirty
  handleAutoSend();

  // Periodically publish state and sensor info
  static unsigned long lastPublishMs = 0;
  if (millis() - lastPublishMs >= STATE_SYNC_INTERVAL) {
    lastPublishMs = millis();
    publishStatesToHA();
    saveStateToFS();
  }

  // Heartbeat
  if (millis() - ledToggleMs > 1000) {
    ledToggleMs = millis();
    digitalWrite(LED_BUILTIN, (digitalRead(LED_BUILTIN) == LOW) ? HIGH : LOW);
  }

  // if system cannot get comm. for long time, restart to attempt recovery
  if (WiFi.status() != WL_CONNECTED && millis() - uptimeStartMs > 30UL * 60UL * 1000UL) {
    Serial.println("Still no WiFi after long time, restarting");
    saveStateToFS(true);
    delay(200);
    ESP.restart();
  }
}
