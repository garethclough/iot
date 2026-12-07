#include <DHT.h>
#include <WiFi.h>
#include <Preferences.h>

const int relays[4] = {23, 22, 21, 19};
const int NUM_RELAYS = sizeof(relays) / sizeof(relays[0]);
const char relayLabels[NUM_RELAYS] = {'1','2','3','4'};
// group 0 = independent; same non-zero number = mutually exclusive
const int groups[NUM_RELAYS] = {1, 1, 2, 2};   // relays 1 & 2 exclusive (UP / DOWN), 3 & 4 exclusive (slow / fast)
const int DEAD_TIME_MS = 100;         // pause so contacts open before the other closes

const int DHT_PIN = 4; // temp sensor

bool state[NUM_RELAYS] = {false, false, false, false};

DHT dht(DHT_PIN, DHT11);

Preferences prefs;
String wifiSsid;
String wifiPass;

void help();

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

void readTempSensor() {
  float t = dht.readTemperature();   // °C
  float h = dht.readHumidity();      // %
  if (isnan(t) || isnan(h)) {
    Serial.println("DHT11 read failed");
    return;
  }
  Serial.printf("Temp: %.1f C  Humidity: %.0f %%\n", t, h);
}

void rawRelayOn(int index)  { 
  int pin = relays[index];
  pinMode(pin, OUTPUT); 
  digitalWrite(pin, LOW); 
  state[index] = true;

}
void rawRelayOff(int index) { 
  int pin = relays[index];
  pinMode(pin, INPUT); 
  state[index] = false;

}
void allOff() { for (int i = 0; i < NUM_RELAYS; i++) rawRelayOff(i); }

void setRelay(int i, bool on) {
  if (!on) { rawRelayOff(i); return; }
  if (groups[i] != 0) {
    bool switched = false;
    for (int j = 0; j < NUM_RELAYS; j++) {
      if (j != i && groups[j] == groups[i] && state[j]) {
        rawRelayOff(j);
        switched = true;
        Serial.printf("Relay %c OFF (interlock)\n", relayLabels[j]);
      }
    }
    if (switched) delay(DEAD_TIME_MS);
  }
  rawRelayOn(i);
}

void help() {
  Serial.println("Commands:");
  Serial.println("  relay:<1-4>:on");
  Serial.println("  relay:<1-4>:off");
  Serial.println("  relay:all:off");
  Serial.println("  sensor:temp:read");
  Serial.println("  wifi:ssid:<network name>");
  Serial.println("  wifi:pass:<password>");
  Serial.println("  wifi:connect");
  Serial.println("  wifi:status");
  Serial.println("  wifi:clear");
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() >= 5 && cmd.substring(0, 5).equalsIgnoreCase("wifi:")) {
    handleWifiCommand(cmd);
    return;
  }
  cmd.toLowerCase();

  if (cmd == "sensor:temp:read") { readTempSensor(); return; }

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
    return;
  }

  int n = target.toInt() - 1;
  if (n < 0 || n >= NUM_RELAYS) { Serial.println("Relay must be 1-4"); return; }
  setRelay(n, on);
  Serial.printf("Relay %c %s\n", relayLabels[n], on ? "ON" : "OFF");
}

void setup() {
  allOff();
  Serial.begin(115200);
  delay(500);
  help();
  loadWifiConfig();
  if (!wifiSsid.isEmpty()) wifiConnect();
}

void serialEvent() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}

void loop() {
  wifiMonitor();
} 