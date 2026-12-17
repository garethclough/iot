#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <Preferences.h>
#include <PubSubClient.h>

const int LCD_SDA = 21;
const int LCD_SCL = 22;
const int LCD_COLS = 16;
const int LCD_ROWS = 2;

const unsigned long MQTT_RETRY_MS = 5000;            // wait between MQTT connect attempts

// ---- MQTT topics ----
#define LAB_USER                 "gareth"
#define MQTT_DEFAULT_BASE        "lab/" LAB_USER "/panel"   // prefix for the topics below, unless changed with mqtt:base
#define TOPIC_CMD                "lab/" LAB_USER "/cmd"     // button presses (full topic, not under the prefix)
#define TOPIC_STATE              "lab/" LAB_USER "/estado"  // campo: parent of the state sub-topics below (full topic)
#define TOPIC_STATE_ALL          TOPIC_STATE "/#"           // subscribe to all of them at once
#define TOPIC_STATE_STATUS       TOPIC_STATE "/estado"      // status text, e.g. Parado
#define TOPIC_STATE_FLOOR        TOPIC_STATE "/planta"      // floor number
#define TOPIC_STATE_TEMP         TOPIC_STATE "/temperatura" // deg C, empty while unknown
#define TOPIC_ALARM              "lab/" LAB_USER "/alarma"  // campo: alarm text, empty = no alarm (full topic)
#define TOPIC_CAMPO_STATUS       "lab/" LAB_USER "/campo/status"  // online / offline (campo's last will)

// Shown while the campo board is offline (max 16 chars)
#define CAMPO_OFFLINE_LINE1      "Alarma"
#define CAMPO_OFFLINE_LINE2      "Campo sin conex."

// How the campo info is laid out on the LCD (max 16 chars per line)
#define CAMPO_STATUS_STOPPED     "Parado"             // status value that shows floor + temp on line 2
#define LINE2_STOPPED            "Planta %d  %.0f°C"  // printf format: floor, temperature in whole degrees
#define LINE2_STOPPED_NO_TEMP    "Planta %d"          // when the temperature is unknown
#define LINE2_NO_ALARM           "Sin alarma"         // moving, no alarm

// Under the prefix:
#define TOPIC_STATUS             "status"
#define TOPIC_LCD_ALL            "lcd/#"
#define TOPIC_LCD_SET            "lcd/set"
#define TOPIC_LCD_LINE1_SET      "lcd/1/set"
#define TOPIC_LCD_LINE2_SET      "lcd/2/set"
#define TOPIC_LCD_CLEAR_SET      "lcd/clear/set"
#define TOPIC_LCD_BACKLIGHT_SET  "lcd/backlight/set"

// Push buttons: one leg to the GPIO, the diagonal leg to GND (internal pull-up, pressed = LOW)
const int buttonPins[] = {25, 26, 27};   // buttons 1, 2, 3
const char *buttonCmds[] = {             // sent to TOPIC_CMD when each button is pressed
  "floor-0",
  "floor-1",
  "alarm-acknowledged",
};
const int NUM_BUTTONS = sizeof(buttonPins) / sizeof(buttonPins[0]);
static_assert(sizeof(buttonCmds) / sizeof(buttonCmds[0]) == NUM_BUTTONS, "need one command per button");
const unsigned long BUTTON_DEBOUNCE_MS = 30;   // reading must be stable this long to count

bool buttonPressed[NUM_BUTTONS];    // debounced state
bool buttonLastRaw[NUM_BUTTONS];
unsigned long buttonChangedAt[NUM_BUTTONS];

LiquidCrystal_I2C *lcd = nullptr;
bool lcdHasUserText = false;     // once serial or MQTT has written to the screen, stop showing status messages

// Latest campo info, rendered onto the LCD by lcdShowCampo()
bool campoOffline = false;       // campo board's last will fired
bool campoHasData = false;       // something received from campo yet
String campoStatus;              // e.g. "Parado"
int campoFloor = -1;             // -1 = unknown
float campoTemp = NAN;           // NAN = unknown
String campoAlarm;               // empty = no alarm

Preferences prefs;
String wifiSsid;
String wifiPass;

WiFiClient netClient;
PubSubClient mqtt(netClient);
String deviceId;     // panel-xxxxxx from the MAC address
String mqttHost;
uint16_t mqttPort = 1883;
String mqttUser;
String mqttPass;
String mqttBase;     // topic prefix, default MQTT_DEFAULT_BASE

void help();
void lcdShowStatus(const String &line2);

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
    lcdShowStatus(WiFi.localIP().toString());
  } else if (last == WL_CONNECTED) {
    Serial.println("WiFi disconnected");
    lcdShowStatus("WiFi lost");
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

// ---------- LCD ----------

// PCF8574 backpacks are usually at 0x27 (PCF8574T) or 0x3F (PCF8574AT)
uint8_t findLcdAddress() {
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("I2C device found at 0x%02X\n", addr);
      return addr;
    }
  }
  return 0;
}

// Convert UTF-8 to the LCD's character set: ° becomes the LCD degree sign, other non-ASCII becomes ?
String toLcdText(const String &utf8) {
  String out;
  for (unsigned int i = 0; i < utf8.length(); i++) {
    uint8_t c = utf8[i];
    if (c < 0x80) {
      if (c >= 0x20) out += (char)c;              // skip control characters
    } else if (c == 0xC2 && i + 1 < utf8.length() && (uint8_t)utf8[i + 1] == 0xB0) {
      out += (char)0xDF;                          // degree sign
      i++;
    } else if ((c & 0xC0) == 0xC0) {
      out += '?';                                 // start of another multi-byte character
    }                                             // continuation bytes are dropped
  }
  return out;
}

// Write one row, padded with spaces so old text is cleared
void lcdWriteLine(int row, const String &utf8) {
  if (!lcd || row < 0 || row >= LCD_ROWS) return;
  String text = toLcdText(utf8);
  if ((int)text.length() > LCD_COLS) text = text.substring(0, LCD_COLS);
  while ((int)text.length() < LCD_COLS) text += ' ';
  lcd->setCursor(0, row);
  lcd->print(text);
}

// Startup / connection messages, until serial or MQTT has put something on the screen
void lcdShowStatus(const String &line2) {
  if (lcdHasUserText) return;
  lcdWriteLine(0, "panel-e32");
  lcdWriteLine(1, line2);
}

// ---- Display actions, shared by serial and MQTT ----

// Both lines in one string, split at a newline or |
void lcdSetText(const String &text) {
  if (!lcd) { Serial.println("No LCD connected"); return; }
  int split = text.indexOf('\n');
  if (split < 0) split = text.indexOf('|');
  lcdWriteLine(0, split < 0 ? text : text.substring(0, split));
  lcdWriteLine(1, split < 0 ? "" : text.substring(split + 1));
  lcdHasUserText = true;
}

// line is 1 or 2
void lcdSetLine(int line, const String &text) {
  if (!lcd) { Serial.println("No LCD connected"); return; }
  if (line < 1 || line > LCD_ROWS) { Serial.println("Line must be 1 or 2"); return; }
  lcdWriteLine(line - 1, text);
  lcdHasUserText = true;
}

void lcdClear() {
  if (!lcd) { Serial.println("No LCD connected"); return; }
  lcd->clear();
  lcdHasUserText = true;
}

// value: on / off
void lcdSetBacklight(String value) {
  if (!lcd) { Serial.println("No LCD connected"); return; }
  value.trim();
  value.toLowerCase();
  if (value == "on") lcd->backlight();
  else if (value == "off") lcd->noBacklight();
  else Serial.println("Backlight must be on or off");
}

// Build both LCD lines from the latest campo info (see the layout table in the MQTT section)
void lcdShowCampo() {
  if (!lcd) return;
  if (!campoOffline && !campoHasData) return;   // nothing from campo yet: keep the startup messages

  String line1, line2;
  if (campoOffline) {
    line1 = CAMPO_OFFLINE_LINE1;
    line2 = CAMPO_OFFLINE_LINE2;
  } else {
    line1 = campoStatus;
    char buf[32];
    if (!campoAlarm.isEmpty()) {
      line2 = campoAlarm;
    } else {
      if (isnan(campoTemp)) snprintf(buf, sizeof(buf), LINE2_STOPPED_NO_TEMP, campoFloor);
      else                  snprintf(buf, sizeof(buf), LINE2_STOPPED, campoFloor, campoTemp);
      line2 = buf;
    }
  }
  lcdWriteLine(0, line1);
  lcdWriteLine(1, line2);
  lcdHasUserText = true;
}

// raw = trimmed command with original case preserved (the text is shown as typed)
void handleLcdCommand(const String &raw) {
  String lower = raw;
  lower.toLowerCase();

  if (lower.startsWith("lcd:1:"))              lcdSetLine(1, raw.substring(6));
  else if (lower.startsWith("lcd:2:"))         lcdSetLine(2, raw.substring(6));
  else if (lower.startsWith("lcd:text:"))      lcdSetText(raw.substring(9));
  else if (lower == "lcd:clear")               lcdClear();
  else if (lower.startsWith("lcd:backlight:")) lcdSetBacklight(raw.substring(14));
  else help();
}

void lcdSetup() {
  Wire.begin(LCD_SDA, LCD_SCL);
  uint8_t addr = findLcdAddress();
  if (addr == 0) {
    Serial.println("No I2C device found: check wiring (SDA=21, SCL=22, VCC, GND)");
    return;
  }

  lcd = new LiquidCrystal_I2C(addr, LCD_COLS, LCD_ROWS);
  lcd->init();
  lcd->backlight();
  lcdShowStatus("Starting...");
  Serial.println("LCD initialised");
}

// ---------- MQTT ----------
// Topics (names defined at the top of the file):
//   TOPIC_STATUS             online / offline (retained, offline is the last will)
//   TOPIC_LCD_LINE1/2_SET    text for that line (cut to 16 chars)
//   TOPIC_LCD_SET            both lines, separated by a newline or |
//   TOPIC_LCD_CLEAR_SET      any payload clears the screen
//   TOPIC_LCD_BACKLIGHT_SET  on / off
//   TOPIC_CMD                buttonCmds[n] on each button press (not retained)
//   TOPIC_STATE_STATUS/FLOOR/TEMP  campo status, floor and temperature (one value each)
//   TOPIC_ALARM              alarm text from campo, empty = no alarm
//   TOPIC_CAMPO_STATUS       offline = show CAMPO_OFFLINE_LINE1/2 until it is online again
// The LCD is built by lcdShowCampo():
//   offline       CAMPO_OFFLINE_LINE1 / CAMPO_OFFLINE_LINE2
//   alarm         <status> / <alarm text>
//   Parado        <status> / Planta <floor>  <temp>°C
//   otherwise     <status> / LINE2_NO_ALARM

void loadMqttConfig() {
  prefs.begin("mqtt", true);
  mqttHost = prefs.getString("host", "");
  mqttPort = prefs.getUShort("port", 1883);
  mqttUser = prefs.getString("user", "");
  mqttPass = prefs.getString("pass", "");
  mqttBase = prefs.getString("base", "");
  prefs.end();
  if (mqttBase.isEmpty()) mqttBase = MQTT_DEFAULT_BASE;
}

void saveMqttConfig() {
  prefs.begin("mqtt", false);
  prefs.putString("host", mqttHost);
  prefs.putUShort("port", mqttPort);
  prefs.putString("user", mqttUser);
  prefs.putString("pass", mqttPass);
  prefs.putString("base", mqttBase == MQTT_DEFAULT_BASE ? "" : mqttBase);
  prefs.end();
}

String topic(const char *suffix) { return mqttBase + "/" + suffix; }

void mqttPublish(const String &t, const String &payload, bool retain = true) {
  if (mqtt.connected()) mqtt.publish(t.c_str(), payload.c_str(), retain);
}

// Forget the current connection so new settings are used on the next attempt
void mqttReset() {
  if (mqtt.connected()) {
    mqttPublish(topic(TOPIC_STATUS), "offline");
    mqtt.disconnect();
  }
  mqtt.setServer(mqttHost.c_str(), mqttPort);
}

void mqttCallback(char *rawTopic, byte *payload, unsigned int len) {
  String t(rawTopic);
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  Serial.printf("MQTT %s: %s\n", t.c_str(), msg.c_str());

  if (t == TOPIC_STATE_STATUS) {
    msg.trim();
    campoStatus = msg;
    campoHasData = true;
    lcdShowCampo();
  } else if (t == TOPIC_STATE_FLOOR) {
    msg.trim();
    campoFloor = msg.isEmpty() ? -1 : msg.toInt();
    campoHasData = true;
    lcdShowCampo();
  } else if (t == TOPIC_STATE_TEMP) {
    msg.trim();
    campoTemp = msg.isEmpty() ? NAN : msg.toFloat();
    campoHasData = true;
    lcdShowCampo();
  } else if (t == TOPIC_ALARM) {
    msg.trim();
    campoAlarm = msg;
    campoHasData = true;
    lcdShowCampo();
  } else if (t == TOPIC_CAMPO_STATUS) {
    msg.trim();
    campoOffline = msg.equalsIgnoreCase("offline");
    lcdShowCampo();
  }
  else if (t == topic(TOPIC_LCD_SET))            lcdSetText(msg);
  else if (t == topic(TOPIC_LCD_LINE1_SET))      lcdSetLine(1, msg);
  else if (t == topic(TOPIC_LCD_LINE2_SET))      lcdSetLine(2, msg);
  else if (t == topic(TOPIC_LCD_CLEAR_SET))      lcdClear();
  else if (t == topic(TOPIC_LCD_BACKLIGHT_SET))  lcdSetBacklight(msg);
}

void mqttConnect() {
  static unsigned long lastAttempt = 0;
  if (mqttHost.isEmpty() || WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  if (lastAttempt != 0 && millis() - lastAttempt < MQTT_RETRY_MS) return;
  lastAttempt = millis();

  Serial.printf("MQTT connecting to %s:%u...\n", mqttHost.c_str(), mqttPort);
  String willTopic = topic(TOPIC_STATUS);
  bool ok = mqttUser.isEmpty()
    ? mqtt.connect(deviceId.c_str(), willTopic.c_str(), 0, true, "offline")
    : mqtt.connect(deviceId.c_str(), mqttUser.c_str(), mqttPass.c_str(),
                   willTopic.c_str(), 0, true, "offline");
  if (!ok) {
    Serial.printf("MQTT connect failed (state %d), retrying\n", mqtt.state());
    return;
  }

  Serial.printf("MQTT connected, topics under %s/\n", mqttBase.c_str());
  lcdShowStatus("MQTT connected");
  mqttPublish(willTopic, "online");
  mqttPublish(TOPIC_CMD, "");   // empty retained payload deletes any command left on the broker
  mqtt.subscribe(topic(TOPIC_LCD_ALL).c_str());
  mqtt.subscribe(TOPIC_STATE_ALL);
  mqtt.subscribe(TOPIC_ALARM);
  mqtt.subscribe(TOPIC_CAMPO_STATUS);   // after estado/alarma so a retained "offline" wins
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
    mqttBase = b.isEmpty() ? String(MQTT_DEFAULT_BASE) : b;
    saveMqttConfig();
    Serial.printf("MQTT topic base: %s\n", mqttBase.c_str());
  } else if (lower == "mqtt:status") {
    mqttStatus();
  } else if (lower == "mqtt:clear") {
    mqttHost = mqttUser = mqttPass = "";
    mqttPort = 1883;
    mqttReset();
    mqttBase = MQTT_DEFAULT_BASE;
    saveMqttConfig();
    Serial.println("MQTT settings cleared");
  } else {
    help();
  }
}

// ---------- Buttons ----------

void buttonsSetup() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(buttonPins[i], INPUT_PULLUP);
    buttonPressed[i] = buttonLastRaw[i] = digitalRead(buttonPins[i]) == LOW;
    buttonChangedAt[i] = millis();
  }
}

// Debounce each button and report presses and releases (called from loop)
void buttonsMonitor() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    bool raw = digitalRead(buttonPins[i]) == LOW;
    if (raw != buttonLastRaw[i]) {
      buttonLastRaw[i] = raw;
      buttonChangedAt[i] = millis();
    }
    if (raw != buttonPressed[i] && millis() - buttonChangedAt[i] >= BUTTON_DEBOUNCE_MS) {
      buttonPressed[i] = raw;
      Serial.printf("Button %d %s\n", i + 1, raw ? "pressed" : "released");
      if (raw) mqttPublish(TOPIC_CMD, buttonCmds[i], false);
    }
  }
}

// ---------- Commands ----------

void help() {
  Serial.println("Commands:");
  Serial.println("  lcd:1:<text>              (top line)");
  Serial.println("  lcd:2:<text>              (bottom line)");
  Serial.println("  lcd:text:<line 1>|<line 2>");
  Serial.println("  lcd:clear");
  Serial.println("  lcd:backlight:<on|off>");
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
  if (cmd.length() >= 4 && cmd.substring(0, 4).equalsIgnoreCase("lcd:")) {
    handleLcdCommand(cmd);
    return;
  }
  help();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  lcdSetup();
  buttonsSetup();

  uint64_t mac = ESP.getEfuseMac();   // factory MAC, valid before WiFi starts
  char id[16];
  snprintf(id, sizeof(id), "panel-%02x%02x%02x",
           (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  deviceId = id;

  help();
  loadWifiConfig();
  loadMqttConfig();
  mqtt.setServer(mqttHost.c_str(), mqttPort);
  mqtt.setCallback(mqttCallback);
  if (!wifiSsid.isEmpty()) wifiConnect();
}

void serialEvent() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}

void loop() {
  wifiMonitor();
  mqttConnect();
  mqtt.loop();
  buttonsMonitor();
}
