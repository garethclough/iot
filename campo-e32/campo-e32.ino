#include <DHT.h>
#include <WiFi.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <WebServer.h>

const int relays[4] = {23, 22, 21, 19};
const int NUM_RELAYS = sizeof(relays) / sizeof(relays[0]);
#define RELAY_1    '1'
#define RELAY_2    '2'
#define RELAY_3    '3'
#define RELAY_4    '4'
const char relayLabels[NUM_RELAYS] = {RELAY_1, RELAY_2, RELAY_3, RELAY_4};
// group 0 = independent; same non-zero number = mutually exclusive
const int groups[NUM_RELAYS] = {1, 1, 2, 2};   // relays 1 & 2 exclusive (UP / DOWN), 3 & 4 exclusive (slow / fast)
const int DEAD_TIME_MS = 100;         // pause so contacts open before the other closes

const int DHT_PIN = 4; // temp sensor

const int HALL_PIN = 27;                    // HW-477 hall sensor output
const bool HALL_ACTIVE_LOW = true;          // A3144 pulls output LOW when a magnet is near
const unsigned long HALL_DEBOUNCE_MS = 50;  // reading must be stable this long to count

const unsigned long SENSOR_READ_MS = 2000;      // how often the DHT11 is read (its minimum interval)
const unsigned long SENSOR_PUBLISH_MS = 5000;   // how often temp/humidity go to MQTT
const float TEMP_LIMIT_DEFAULT = 40.0;          // deg C: all relays OFF at or above this
const float TEMP_HYSTERESIS = 2.0;              // must cool this far below the limit before relays can go on again
const int SENSOR_FAIL_LIMIT = 3;                // failed reads in a row before the sensor counts as faulty
const unsigned long MQTT_RETRY_MS = 5000;       // wait between MQTT connect attempts

unsigned long motorTimerStart;   // millis() when the current move started
// ---- MQTT topics ----
#define LAB_USER                 "gareth"
#define MQTT_DEFAULT_BASE        "lab/" LAB_USER "/campo"   // prefix for this board's topics, unless changed with mqtt:base
#define TOPIC_ALARM              "lab/" LAB_USER "/alarma"  // alarm text only; empty = no alarm (full topic)
#define TOPIC_STATE              "lab/" LAB_USER "/estado"  // parent of the state sub-topics below (full topic)
#define TOPIC_STATE_STATUS       TOPIC_STATE "/estado"      // STATE_TEXT_* below
#define TOPIC_STATE_FLOOR        TOPIC_STATE "/planta"      // floor number
#define TOPIC_STATE_TEMP         TOPIC_STATE "/temperatura" // deg C to 0.1, empty while unknown
#define TOPIC_COMMAND            "lab/" LAB_USER "/cmd"  // commands from the panel (full topic)

// Status values in TOPIC_STATE (max 16 chars to fit the panel LCD)
#define STATE_TEXT_STOPPED       "Parado"
#define STATE_TEXT_MOVING_UP      "Subiendo"
#define STATE_TEXT_MOVING_DOWN    "Bajando"
#define STATE_TEXT_ALARM         "Alarma"

// Text sent to TOPIC_ALARM (max 16 chars to fit the panel LCD)
#define ALARM_TEXT_SENSOR_TEMP_FAULT  "Fallo sensor T"
#define ALARM_TEXT_OVERTEMP      "Temp alta %.1f°C"   // printf format, filled with the temperature
#define ALARM_TEXT_SENSOR_HALL_FAULT  "Fallo sensor H"
#define ALARM_TEXT_MOTOR_TIMEOUT    "Motor timeout"

#define FLOOR_DEFAULT            0                    // until floor detection exists
#define TIME_SLOW_MOTOR_MS       3000              // how long the slow relay is on before switching to fast
#define MAX_MOTOR_TIME_MS        10000             // safety cut-off if the hall sensor doesn't trigger

bool relayState[NUM_RELAYS] = {false, false, false, false};
bool relayNeedsPublish[NUM_RELAYS] = {false, false, false, false};  // state changed, not yet published

bool magnetPresent = false;      // debounced hall sensor state
bool magnetNeedsPublish = true;         // changed, not yet published
bool hallLastRaw = false;
unsigned long hallChangedAt = 0;

float lastTemp = NAN;            // latest good DHT11 reading
float lastHumidity = NAN;
float tempLimit = TEMP_LIMIT_DEFAULT;
bool overTemp = false;           // true while the temperature cut-off is active
bool tempLimitNeedsPublish = true;
bool overTempNeedsPublish = true;
bool sensorFault = true;         // relays locked off until the first good reading
int sensorFailCount = 0;
bool sensorFaultNeedsPublish = true;

const char *stateText = STATE_TEXT_STOPPED;  // machine state, always one of STATE_TEXT_*
bool stateNeedsPublish = true;   // republish machine state (e.g. after reconnecting)
String alarmText = "";     // alarm text, always one of ALARM_TEXT_*
bool alarmNeedsPublish = true;   // republish alarm text (e.g. after reconnecting)
int currentFloor = FLOOR_DEFAULT;
bool alarmActive = false;
int magnetCount = 0;   // how many times the hall sensor has been triggered since the last move started


enum MotorState {
    STOPPED,
    SLOW,
    FAST,
};

enum MotorDirection {
    NONE,
    UP,
    DOWN,
};

MotorState currentMotorState = STOPPED;
MotorDirection currentMotorDirection = NONE;

DHT dht(DHT_PIN, DHT11);

Preferences prefs;
String wifiSsid;
String wifiPass;

WiFiClient netClient;
PubSubClient mqtt(netClient);
String deviceId;     // campo-xxxxxx from the MAC address
String mqttHost;
uint16_t mqttPort = 1883;
String mqttUser;
String mqttPass;
String mqttBase;     // topic prefix, default MQTT_DEFAULT_BASE

void help();
void handleCommand(String cmd);

// ---------- WiFi ----------

void loadWifiConfig() {
  prefs.begin("wifi", true);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  prefs.end();
}

void saveWifiConfig() {
  prefs.begin("wifi", false);
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  prefs.end();
}

void wifiConnect() {
  if (wifiSsid.isEmpty()) { Serial.println("No WiFi SSID set (wifi:ssid:<name>)"); return; }
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.disconnect();
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  Serial.printf("WiFi connecting to \"%s\"...\n", wifiSsid.c_str());
}

void wifiStatus() {
  Serial.printf("WiFi SSID: %s\n", wifiSsid.isEmpty() ? "(not set)" : wifiSsid.c_str());
  Serial.printf("WiFi password: %s\n", wifiPass.isEmpty() ? "(not set)" : "(set)");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("WiFi connected  IP: %s  RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("WiFi not connected");
  }
}

// Report connection changes (called from loop)
void wifiMonitor() {
  static wl_status_t last = WL_IDLE_STATUS;
  wl_status_t s = WiFi.status();
  if (s == last) return;
  if (s == WL_CONNECTED) {
    Serial.printf("WiFi connected  IP: %s\n", WiFi.localIP().toString().c_str());
    Serial.printf("Web page: http://%s/\n", WiFi.localIP().toString().c_str());
  } else if (last == WL_CONNECTED) {
    Serial.println("WiFi disconnected");
  } else if (s == WL_NO_SSID_AVAIL) {
    Serial.println("WiFi network not found");
  } else if (s == WL_CONNECT_FAILED) {
    Serial.println("WiFi connect failed (check password)");
  }
  last = s;
}

// raw = trimmed command with original case preserved (SSID/password are case-sensitive)
void handleWifiCommand(const String &raw) {
  String lower = raw;
  lower.toLowerCase();

  if (lower.startsWith("wifi:ssid:")) {
    wifiSsid = raw.substring(10);
    saveWifiConfig();
    Serial.printf("WiFi SSID saved: %s\n", wifiSsid.c_str());
  } else if (lower.startsWith("wifi:pass:")) {
    wifiPass = raw.substring(10);
    saveWifiConfig();
    Serial.println("WiFi password saved");
  } else if (lower == "wifi:connect") {
    wifiConnect();
  } else if (lower == "wifi:status") {
    wifiStatus();
  } else if (lower == "wifi:clear") {
    wifiSsid = "";
    wifiPass = "";
    saveWifiConfig();
    WiFi.disconnect(true);
    Serial.println("WiFi credentials cleared");
  } else {
    help();
  }
}

// ---------- MQTT ----------
// Topics (under mqttBase):
//   status                 online / offline (retained, offline is the last will)
//   relay/<1-4>/set        send on / off
//   relay/all/set          send off
//   relay/<1-4>/state      on / off (retained)
//   sensor/temperature     deg C (retained)
//   sensor/humidity        % (retained)
//   sensor/magnet          present / absent (retained, on change)
//   config/temp_limit/set  send a temperature in deg C
//   config/temp_limit      current limit (retained)
//   alarm/overtemp         on / off (retained): on = relays forced OFF by temperature
//   alarm/sensor_fault     on / off (retained): on = temp sensor not responding, relays forced OFF
//
// Not under mqttBase:
//   TOPIC_STATE_STATUS     STATE_TEXT_STOPPED / _MOVING_UP / _MOVING_DOWN / _ALARM (retained, on change)
//   TOPIC_STATE_FLOOR      floor number (retained, on change)
//   TOPIC_STATE_TEMP       deg C to 0.1, empty while unknown (retained, on change)
//   TOPIC_ALARM            ALARM_TEXT_SENSOR_FAULT / ALARM_TEXT_OVERTEMP while an alarm is active;
//                          empty when clear, which also deletes the retained message (on change)

String defaultMqttBase() { return MQTT_DEFAULT_BASE; }

void loadMqttConfig() {
  prefs.begin("mqtt", true);
  mqttHost = prefs.getString("host", "");
  mqttPort = prefs.getUShort("port", 1883);
  mqttUser = prefs.getString("user", "");
  mqttPass = prefs.getString("pass", "");
  mqttBase = prefs.getString("base", "");
  prefs.end();
  if (mqttBase.isEmpty()) mqttBase = defaultMqttBase();
}

void saveMqttConfig() {
  prefs.begin("mqtt", false);
  prefs.putString("host", mqttHost);
  prefs.putUShort("port", mqttPort);
  prefs.putString("user", mqttUser);
  prefs.putString("pass", mqttPass);
  prefs.putString("base", mqttBase == defaultMqttBase() ? "" : mqttBase);
  prefs.end();
}

String topic(const char *suffix) { return mqttBase + "/" + suffix; }

void mqttPublish(const String &t, const String &payload, bool retain = true) {
  if (mqtt.connected()) mqtt.publish(t.c_str(), payload.c_str(), retain);
}

// Forget the current connection so new settings are used on the next attempt
void mqttReset() {
  if (mqtt.connected()) {
    mqttPublish(topic("status"), "offline");
    mqtt.disconnect();
  }
  mqtt.setServer(mqttHost.c_str(), mqttPort);
}

void mqttCallback(char *rawTopic, byte *payload, unsigned int len) {
  String t(rawTopic);
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  msg.trim();
  msg.toLowerCase();

  if (t == topic("config/temp_limit/set")) {
    Serial.printf("MQTT %s: %s\n", t.c_str(), msg.c_str());
    handleCommand("sensor:temp:limit:" + msg);
    return;
  }

  if (t == TOPIC_COMMAND) {
    Serial.printf("MQTT %s: %s\n", t.c_str(), msg.c_str());
    handleCommand("command:" + msg);
    return;
  }

  // expect <base>/relay/<target>/set
  String prefix = mqttBase + "/relay/";
  if (!t.startsWith(prefix) || !t.endsWith("/set")) return;
  String target = t.substring(prefix.length(), t.length() - 4);
  Serial.printf("MQTT %s: %s\n", t.c_str(), msg.c_str());
  handleCommand("relay:" + target + ":" + msg);
}

void mqttConnect() {
  static unsigned long lastAttempt = 0;
  if (mqttHost.isEmpty() || WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  if (lastAttempt != 0 && millis() - lastAttempt < MQTT_RETRY_MS) return;
  lastAttempt = millis();

  Serial.printf("MQTT connecting to %s:%u...\n", mqttHost.c_str(), mqttPort);
  String willTopic = topic("status");
  bool ok = mqttUser.isEmpty()
    ? mqtt.connect(deviceId.c_str(), willTopic.c_str(), 0, true, "offline")
    : mqtt.connect(deviceId.c_str(), mqttUser.c_str(), mqttPass.c_str(),
                   willTopic.c_str(), 0, true, "offline");
  if (!ok) {
    Serial.printf("MQTT connect failed (state %d), retrying\n", mqtt.state());
    return;
  }

  Serial.printf("MQTT connected, topics under %s/\n", mqttBase.c_str());
  mqttPublish(willTopic, "online");
  mqtt.subscribe(topic("relay/+/set").c_str());
  mqtt.subscribe(topic("config/temp_limit/set").c_str());
  mqtt.subscribe(TOPIC_COMMAND);   // commands from the panel
  for (int i = 0; i < NUM_RELAYS; i++) relayNeedsPublish[i] = true;  // publish current states
  magnetNeedsPublish = true;
  tempLimitNeedsPublish = true;
  overTempNeedsPublish = true;
  sensorFaultNeedsPublish = true;
  stateNeedsPublish = true;
  alarmNeedsPublish = true;
}

void mqttPublishRelays() {
  if (!mqtt.connected()) return;
  for (int i = 0; i < NUM_RELAYS; i++) {
    if (!relayNeedsPublish[i]) continue;
    String t = mqttBase + "/relay/" + relayLabels[i] + "/state";
    mqttPublish(t, relayState[i] ? "on" : "off");
    relayNeedsPublish[i] = false;
  }
}

void mqttStatus() {
  Serial.printf("MQTT broker: %s:%u\n", mqttHost.isEmpty() ? "(not set)" : mqttHost.c_str(), mqttPort);
  Serial.printf("MQTT user: %s\n", mqttUser.isEmpty() ? "(none)" : mqttUser.c_str());
  Serial.printf("MQTT password: %s\n", mqttPass.isEmpty() ? "(not set)" : "(set)");
  Serial.printf("MQTT topic base: %s\n", mqttBase.c_str());
  Serial.printf("MQTT client id: %s\n", deviceId.c_str());
  Serial.printf("MQTT %s\n", mqtt.connected() ? "connected" : "not connected");
}

// raw = trimmed command with original case preserved
void handleMqttCommand(const String &raw) {
  String lower = raw;
  lower.toLowerCase();

  if (lower.startsWith("mqtt:host:")) {
    mqttHost = raw.substring(10);
    saveMqttConfig();
    mqttReset();
    Serial.printf("MQTT host saved: %s\n", mqttHost.c_str());
  } else if (lower.startsWith("mqtt:port:")) {
    long p = raw.substring(10).toInt();
    if (p < 1 || p > 65535) { Serial.println("Port must be 1-65535"); return; }
    mqttPort = p;
    saveMqttConfig();
    mqttReset();
    Serial.printf("MQTT port saved: %u\n", mqttPort);
  } else if (lower.startsWith("mqtt:user:")) {
    mqttUser = raw.substring(10);
    saveMqttConfig();
    mqttReset();
    Serial.println("MQTT user saved");
  } else if (lower.startsWith("mqtt:pass:")) {
    mqttPass = raw.substring(10);
    saveMqttConfig();
    mqttReset();
    Serial.println("MQTT password saved");
  } else if (lower.startsWith("mqtt:base:")) {
    String b = raw.substring(10);
    while (b.endsWith("/")) b.remove(b.length() - 1);
    mqttReset();   // publishes offline on the old base before switching
    mqttBase = b.isEmpty() ? defaultMqttBase() : b;
    saveMqttConfig();
    Serial.printf("MQTT topic base: %s\n", mqttBase.c_str());
  } else if (lower == "mqtt:status") {
    mqttStatus();
  } else if (lower == "mqtt:clear") {
    mqttHost = mqttUser = mqttPass = "";
    mqttPort = 1883;
    mqttReset();
    mqttBase = defaultMqttBase();
    saveMqttConfig();
    Serial.println("MQTT settings cleared");
  } else {
    help();
  }
}

// ---------- Sensor ----------

bool readDht(float &t, float &h) {
  t = dht.readTemperature();   // °C
  h = dht.readHumidity();      // %
  return !isnan(t) && !isnan(h);
}

void readTempSensor() {
  float t, h;
  if (!readDht(t, h)) { Serial.println("DHT11 read failed"); return; }
  Serial.printf("Temp: %.1f C  Humidity: %.0f %%\n", t, h);
  Serial.printf("Temp limit: %.1f C%s\n", tempLimit, overTemp ? "  (OVER TEMPERATURE, relays locked off)" : "");
}

void loadSafetyConfig() {
  prefs.begin("safety", true);
  tempLimit = prefs.getFloat("templimit", TEMP_LIMIT_DEFAULT);
  prefs.end();
}

void saveSafetyConfig() {
  prefs.begin("safety", false);
  prefs.putFloat("templimit", tempLimit);
  prefs.end();
}

void allOff();

// Turn everything off at the limit; allow relays again once cooled below limit - hysteresis
void checkTemperature(float t) {
  if (!overTemp && t >= tempLimit) {
    overTemp = true;
    overTempNeedsPublish = true;
    char text[32];
    snprintf(text, sizeof(text), ALARM_TEXT_OVERTEMP, t);
    setAlarm(text);
    Serial.printf("TEMPERATURE WARNING: %.1f C >= limit %.1f C, all relays OFF\n", t, tempLimit);
  } else if (overTemp && t < tempLimit - TEMP_HYSTERESIS) {
    overTemp = false;
    overTempNeedsPublish = true;
    Serial.printf("Temperature back to %.1f C, relays can be switched on again\n", t);
  }
}

// Read the DHT11 regardless of MQTT so the temperature cut-off always works (called from loop)
void temperatureMonitor() {
  static unsigned long lastRead = 0;
  static bool firstRead = true;
  if (!firstRead && millis() - lastRead < SENSOR_READ_MS) return;
  firstRead = false;
  lastRead = millis();

  float t, h;
  if (!readDht(t, h)) {
    // Without readings the temperature cut-off can't work, so fail safe
    if (sensorFailCount < SENSOR_FAIL_LIMIT) {
      sensorFailCount++;
      Serial.println("DHT11 read failed");
      if (sensorFailCount == SENSOR_FAIL_LIMIT) {
        sensorFault = true;
        sensorFaultNeedsPublish = true;
        lastTemp = lastHumidity = NAN;
        setAlarm(ALARM_TEXT_SENSOR_TEMP_FAULT);
        Serial.println("TEMPERATURE SENSOR FAULT: all relays OFF until it responds");
      }
    }
    return;
  }
  sensorFailCount = 0;
  if (sensorFault) {
    sensorFault = false;
    sensorFaultNeedsPublish = true;
    Serial.println("Temperature sensor OK");
  }
  lastTemp = t;
  lastHumidity = h;
  checkTemperature(t);
}

void publishSensor() {
  static unsigned long last = 0;
  static bool wasConnected = false;
  bool connected = mqtt.connected();
  bool justConnected = connected && !wasConnected;
  wasConnected = connected;
  if (!connected) return;

  if (tempLimitNeedsPublish) {
    mqttPublish(topic("config/temp_limit"), String(tempLimit, 1));
    tempLimitNeedsPublish = false;
  }
  if (overTempNeedsPublish) {
    mqttPublish(topic("alarm/overtemp"), overTemp ? "on" : "off");
    overTempNeedsPublish = false;
  }
  if (sensorFaultNeedsPublish) {
    mqttPublish(topic("alarm/sensor_fault"), sensorFault ? "on" : "off");
    sensorFaultNeedsPublish = false;
  }

  if (!justConnected && millis() - last < SENSOR_PUBLISH_MS) return;
  if (isnan(lastTemp)) return;
  last = millis();
  mqttPublish(topic("sensor/temperature"), String(lastTemp, 1));
  mqttPublish(topic("sensor/humidity"), String(lastHumidity, 0));
}

// value = text after "sensor:temp:limit:"
void setTempLimit(const String &value) {
  char *end;
  float v = strtof(value.c_str(), &end);
  if (value.isEmpty() || *end != '\0') { Serial.println("Temp limit must be a number"); return; }
  if (v < 0 || v > 100) { Serial.println("Temp limit must be 0-100 C"); return; }
  tempLimit = v;
  saveSafetyConfig();
  tempLimitNeedsPublish = true;
  Serial.printf("Temp limit set to %.1f C\n", tempLimit);
  if (!isnan(lastTemp)) checkTemperature(lastTemp);   // apply straight away
}

bool readHallRaw() {
  bool low = digitalRead(HALL_PIN) == LOW;
  return HALL_ACTIVE_LOW ? low : !low;
}

// Debounce the hall sensor and report changes (called from loop)
bool hallMonitor() {
  bool raw = readHallRaw();
  if (raw != hallLastRaw) {
    hallLastRaw = raw;
    hallChangedAt = millis();
  }
  if (raw != magnetPresent && millis() - hallChangedAt >= HALL_DEBOUNCE_MS) {
    magnetPresent = raw;
    magnetNeedsPublish = true;
    Serial.printf("Magnet %s\n", magnetPresent ? "present" : "absent");
  }
  return magnetPresent;
}

void mqttPublishMagnet() {
  if (!magnetNeedsPublish || !mqtt.connected()) return;
  mqttPublish(topic("sensor/magnet"), magnetPresent ? "present" : "absent");
  magnetNeedsPublish = false;
}

// ---------- Relays ----------

void rawRelayOn(int index)  {
  int pin = relays[index];
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  relayState[index] = true;
  relayNeedsPublish[index] = true;
}
void rawRelayOff(int index) {
  int pin = relays[index];
  pinMode(pin, INPUT);
  relayState[index] = false;
  relayNeedsPublish[index] = true;
}
void allOff() { for (int i = 0; i < NUM_RELAYS; i++) rawRelayOff(i); }

void setRelay(int i, bool on) {
  if (!on) { rawRelayOff(i); return; }
  if (groups[i] != 0) {
    bool switched = false;
    for (int j = 0; j < NUM_RELAYS; j++) {
      if (j != i && groups[j] == groups[i] && relayState[j]) {
        rawRelayOff(j);
        switched = true;
        Serial.printf("Relay %c OFF (interlock)\n", relayLabels[j]);
      }
    }
    if (switched) delay(DEAD_TIME_MS);
  }
  rawRelayOn(i);
}

void setRelayByLabel(char label, bool on) {
  for (int i = 0; i < NUM_RELAYS; i++) {
    if (relayLabels[i] == label) { setRelay(i, on); return; }
  }
  Serial.printf("No relay with label '%c'\n", label);
}

// ---------- Commands ----------

void help() {
  Serial.println("Commands:");
  Serial.println("  relay:<1-4>:on");
  Serial.println("  relay:<1-4>:off");
  Serial.println("  relay:all:off");
  Serial.println("  sensor:temp:read");
  Serial.println("  sensor:temp:limit         (show)");
  Serial.println("  sensor:temp:limit:<deg C> (default 40)");
  Serial.println("  sensor:hall:read");
  Serial.println("  wifi:ssid:<network name>");
  Serial.println("  wifi:pass:<password>");
  Serial.println("  wifi:connect");
  Serial.println("  wifi:status");
  Serial.println("  wifi:clear");
  Serial.println("  mqtt:host:<broker address>");
  Serial.println("  mqtt:port:<port>          (default 1883)");
  Serial.println("  mqtt:user:<username>");
  Serial.println("  mqtt:pass:<password>");
  Serial.println("  mqtt:base:<topic prefix>  (empty = default)");
  Serial.println("  mqtt:status");
  Serial.println("  mqtt:clear");
}

void handlePanelCommand(const String &cmd) {
  if (cmd.isEmpty()) return;          // our own clear (below) echoing back
  mqttPublish(TOPIC_COMMAND, "");     // empty retained payload deletes the command from the broker
  if (cmd == "alarm-acknowledged") {
    Serial.println("Alarm acknowledged");
    clearAlarm();
    return;
  }
  if (alarmActive) {
    Serial.println("Ignoring command while alarm active");
    return;
  }
  if (cmd == "floor-0") {
    Serial.println("Floor 0 pressed");
    if (currentFloor == 0) return;
    currentMotorDirection = DOWN;
    currentMotorState = SLOW;
    motorTimerStart = millis();
    setRelayByLabel(RELAY_3, true);  // Slow relay on
    delay(100);  // give the slow relay time to close before the fast relay is switched on
    setRelayByLabel(RELAY_2, true); // Down relay on
    stateText = STATE_TEXT_MOVING_DOWN;
    stateNeedsPublish = true;
    magnetCount = 0;
    return;
  }
  if (cmd == "floor-1") {
    Serial.println("Floor 1 pressed");
    if (currentFloor == 1) return;
    currentMotorDirection = UP;
    currentMotorState = SLOW;
    motorTimerStart = millis();
    setRelayByLabel(RELAY_3, true);  // Slow relay on
    delay(100);  // give the slow relay time to close before the fast relay is switched on
    setRelayByLabel(RELAY_1, true); // UP relay on
    stateText = STATE_TEXT_MOVING_UP;
    stateNeedsPublish = true;
    magnetCount = 0;
    return;
  }
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() >= 5 && cmd.substring(0, 5).equalsIgnoreCase("wifi:")) {
    handleWifiCommand(cmd);
    return;
  }
  if (cmd.length() >= 5 && cmd.substring(0, 5).equalsIgnoreCase("mqtt:")) {
    handleMqttCommand(cmd);
    return;
  }
  cmd.toLowerCase();

  if (cmd == "sensor:temp:read") { readTempSensor(); return; }
  if (cmd == "sensor:temp:limit") {
    Serial.printf("Temp limit: %.1f C%s\n", tempLimit, overTemp ? "  (OVER TEMPERATURE, relays locked off)" : "");
    return;
  }
  if (cmd.startsWith("sensor:temp:limit:")) { setTempLimit(cmd.substring(18)); return; }
  if (cmd == "sensor:hall:read") {
    Serial.printf("Magnet %s\n", magnetPresent ? "present" : "absent");
    return;
  }
  if (cmd.startsWith("command:")) { handlePanelCommand(cmd.substring(8)); return; }

  // expect relay:<target>:<action>
  int a = cmd.indexOf(':');
  int b = cmd.indexOf(':', a + 1);
  if (a < 0 || b < 0 || cmd.substring(0, a) != "relay") { help(); return; }

  String target = cmd.substring(a + 1, b);
  String action = cmd.substring(b + 1);
  bool on;
  if (action == "on") on = true;
  else if (action == "off") on = false;
  else { Serial.println("Action must be on or off"); return; }

  if (target == "all") {
     if (on) { Serial.println("relay:all:on not allowed"); return; }
    allOff();
    Serial.println("All OFF");
    stateNeedsPublish = true;
    return;
  }

  int n = target.toInt() - 1;
  if (n < 0 || n >= NUM_RELAYS) { Serial.println("Relay must be 1-4"); return; }
  if (on && overTemp) {
    Serial.printf("Relay %c refused: over temperature (limit %.1f C)\n", relayLabels[n], tempLimit);
    return;
  }
  if (on && sensorFault) {
    Serial.printf("Relay %c refused: temperature sensor not responding\n", relayLabels[n]);
    return;
  }
  setRelay(n, on);
  Serial.printf("Relay %c %s\n", relayLabels[n], on ? "ON" : "OFF");
}

void setup() {
  allOff();
  Serial.begin(115200);
  delay(500);
  dht.begin();

  // No internal pull-up: with the 15k series resistor it would form a divider and hold
  // the pin near 1 V when the sensor pulls LOW. The module has its own pull-up.
  pinMode(HALL_PIN, INPUT);
  magnetPresent = hallLastRaw = readHallRaw();

  uint64_t mac = ESP.getEfuseMac();   // factory MAC, valid before WiFi starts
  char id[16];
  snprintf(id, sizeof(id), "campo-%02x%02x%02x",
           (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  deviceId = id;

  help();
  loadWifiConfig();
  loadMqttConfig();
  loadSafetyConfig();
  mqtt.setServer(mqttHost.c_str(), mqttPort);
  mqtt.setCallback(mqttCallback);
  if (!wifiSsid.isEmpty()) wifiConnect();
  webSetup();
}

void serialEvent() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}

// Publish each state sub-topic
void mqttPublishState() {
  static String lastFloor, lastTempText;
  if (!mqtt.connected()) return;

  if (stateNeedsPublish) {
    mqttPublish(TOPIC_STATE_STATUS, stateText);
  }

  String floor = String(currentFloor);
  if (stateNeedsPublish || floor != lastFloor) {
    mqttPublish(TOPIC_STATE_FLOOR, floor);
    lastFloor = floor;
  }

  String temp = isnan(lastTemp) ? String("") : String(lastTemp, 1);
  if (stateNeedsPublish || temp != lastTempText) {
    mqttPublish(TOPIC_STATE_TEMP, temp);
    lastTempText = temp;
  }

  stateNeedsPublish = false;
}

// Publish the alarm text when it changes (called from loop)
void mqttPublishAlarm() {
  static String last;
  String now = alarmText;
  if (now == last && !alarmNeedsPublish) return;
  if (!mqtt.connected()) return;
  mqttPublish(TOPIC_ALARM, now);   // retained; empty payload removes the retained alarm
  last = now;
  alarmNeedsPublish = false;
}

void clearAlarm() {
  if (!alarmActive) return;
  Serial.println("Clearing alarm");
  alarmActive = false;
  alarmText = "";
  stateText = STATE_TEXT_STOPPED;
  stateNeedsPublish = true;
  alarmNeedsPublish = true;
}

void setAlarm(const String &text) {
  allOff();
  alarmActive = true;
  currentMotorState = STOPPED;
  currentMotorDirection = NONE;
  stateText = STATE_TEXT_ALARM;
  alarmText = text;
  stateNeedsPublish = true;
  Serial.printf("ALARM: %s\n", text.c_str());
  alarmNeedsPublish = true;
}

// ---------- Web page ----------
// GET  /        page with temperature, state and the panel's buttons
// GET  /status  JSON: {"temp":23.1,"status":"Parado","floor":0,"alarm":""}  (temp null while unknown)
// POST /cmd?c=<floor-0|floor-1|alarm-acknowledged>  same as the panel's buttons

WebServer web(80);

const char WEB_PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Campo</title>
<style>
body{font-family:system-ui,sans-serif;max-width:420px;margin:2em auto;padding:0 1em;color:#222}
h1{font-size:1.4em}
.row{display:flex;justify-content:space-between;padding:.6em 0;border-bottom:1px solid #ddd;font-size:1.2em}
.row b{font-weight:600}
#alarmRow{color:#b00020;display:none}
.buttons{display:grid;gap:.6em;margin-top:1.5em}
button{font-size:1.1em;padding:.8em;border:0;border-radius:6px;background:#1565c0;color:#fff;cursor:pointer}
button.ack{background:#b00020}
button:disabled{opacity:.5}
#msg{min-height:1.2em;margin-top:1em;color:#555}
</style></head><body>
<h1>Campo</h1>
<div class="row"><span>Temperatura</span><b id="temp">--</b></div>
<div class="row"><span>Estado</span><b id="status">--</b></div>
<div class="row"><span>Planta</span><b id="floor">--</b></div>
<div class="row" id="alarmRow"><span>Alarma</span><b id="alarm"></b></div>
<div class="buttons">
<button onclick="send('floor-0')">Planta 0</button>
<button onclick="send('floor-1')">Planta 1</button>
<button class="ack" onclick="send('alarm-acknowledged')">Reconocer alarma</button>
</div>
<div id="msg"></div>
<script>
async function refresh(){
  try{
    const s=await (await fetch('/status')).json();
    document.getElementById('temp').textContent=s.temp===null?'--':s.temp.toFixed(1)+' °C';
    document.getElementById('status').textContent=s.status;
    document.getElementById('floor').textContent=s.floor;
    document.getElementById('alarm').textContent=s.alarm;
    document.getElementById('alarmRow').style.display=s.alarm?'flex':'none';
    document.getElementById('msg').textContent='';
  }catch(e){document.getElementById('msg').textContent='Sin conexión';}
}
async function send(c){
  try{await fetch('/cmd?c='+encodeURIComponent(c),{method:'POST'});}catch(e){}
  refresh();
}
refresh();setInterval(refresh,1000);
</script></body></html>)HTML";

String jsonString(const String &s) {
  String out = "\"";
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

void webStatus() {
  String json = "{\"temp\":";
  json += isnan(lastTemp) ? String("null") : String(lastTemp, 1);
  json += ",\"status\":" + jsonString(stateText);
  json += ",\"floor\":" + String(currentFloor);
  json += ",\"alarm\":" + jsonString(alarmText);
  json += "}";
  web.send(200, "application/json", json);
}

void webCommand() {
  String c = web.arg("c");
  if (c != "floor-0" && c != "floor-1" && c != "alarm-acknowledged") {
    web.send(400, "text/plain", "unknown command");
    return;
  }
  Serial.printf("Web: %s\n", c.c_str());
  handlePanelCommand(c);
  web.send(200, "text/plain", "ok");
}

void webSetup() {
  web.on("/", HTTP_GET, []() { web.send_P(200, "text/html", WEB_PAGE); });
  web.on("/status", HTTP_GET, webStatus);
  web.on("/cmd", HTTP_POST, webCommand);
  web.onNotFound([]() { web.send(404, "text/plain", "not found"); });
  web.begin();
}

void loop() {
  static bool lastMagnetDetected = false;

  web.handleClient();

  temperatureMonitor();
  wifiMonitor();
  mqttConnect();
  mqtt.loop();
  mqttPublishRelays();

  bool newMagnetDetected = false;
  bool magnetDetected = hallMonitor();
  if (magnetDetected && !lastMagnetDetected) {
    newMagnetDetected = true;
    magnetCount++;
    Serial.println("Magnet detected: count = " + String(magnetCount));
  }
  lastMagnetDetected = magnetDetected;

  // Motor state machine
  if (currentMotorState != STOPPED) {
    unsigned long elapsed = millis() - motorTimerStart;
    if (elapsed >= MAX_MOTOR_TIME_MS) {
      Serial.println("Motor timeout: stopping");
      setAlarm(ALARM_TEXT_MOTOR_TIMEOUT);
    } else {
      if (newMagnetDetected && magnetCount == 1) {
        if (currentMotorState == FAST) {
          Serial.println("Magnet detected: stopping fast relay");
          setRelayByLabel(RELAY_4, false);
          delay(100);
          setRelayByLabel(RELAY_3, true);
          currentMotorState = SLOW;
        }
      } else if (newMagnetDetected && magnetCount == 2) {
        allOff();
        currentMotorState = STOPPED;
        if (currentMotorDirection == UP) currentFloor++;
        else if (currentMotorDirection == DOWN) currentFloor--;
        currentMotorDirection = NONE;
        stateText = STATE_TEXT_STOPPED;
        stateNeedsPublish = true;
        magnetCount = 0;
      } else if (currentMotorState == SLOW && elapsed >= TIME_SLOW_MOTOR_MS && magnetCount == 0) {
        Serial.println("Switching to fast relay");
        setRelayByLabel(RELAY_3, false);  // slow relay off
        delay(100);  // give the slow relay time to open before the fast relay is switched on
        setRelayByLabel(RELAY_4, true);   // fast relay on
        currentMotorState = FAST;
      }
    }
  }
  mqttPublishMagnet();
  publishSensor();
  mqttPublishState();
  mqttPublishAlarm();
}
