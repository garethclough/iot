#include <DHT.h>

const int relays[4] = {23, 22, 21, 19};
const int NUM_RELAYS = sizeof(relays) / sizeof(relays[0]);
const char relayLabels[NUM_RELAYS] = {'1','2','3','4'};
// group 0 = independent; same non-zero number = mutually exclusive
const int groups[NUM_RELAYS] = {1, 1, 2, 2};   // relays 1 & 2 exclusive (UP / DOWN), 3 & 4 exclusive (slow / fast)
const int DEAD_TIME_MS = 100;         // pause so contacts open before the other closes

const int DHT_PIN = 4; // temp sensor

bool state[NUM_RELAYS] = {false, false, false, false};

DHT dht(DHT_PIN, DHT11);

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
        Serial.printf("Relay %c OFF (interlock)\n", relayLabels[j + 1]);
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
}

void handleCommand(String cmd) {
  cmd.trim();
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
}

void serialEvent() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }
}

void loop() {
} 