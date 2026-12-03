#include <WiFi.h>
#include <PubSubClient.h>   // Library Manager: "PubSubClient"
#include <sys/time.h>
#include <time.h>

// ====== EDIT THESE 2 LINES ON YOUR COMPUTER ONLY ======
#define WIFI_PASSWORD   "gottagetFablab"
#define UBIDOTS_TOKEN   "BBUS-EOV0sdWKiF1e0NfYekATtTfq8RfQj8"
// ======================================================

#define WIFI_SSID        "IUB-Wave-7"
#define MQTT_CLIENT_NAME "munimecg0001"
#define DEVICE_LABEL     "iot_ecg_machine"
#define VARIABLE_LABEL   "ecg_sensor_data"

// Wiring: AD8232 OUTPUT -> VP (GPIO36), LO+ -> D32, LO- -> D33
#define SENSOR_PIN 36
#define LO_PLUS    32
#define LO_MINUS   33

// ---- Speed ----
// 150 ms x 7 readings = about 7 readings/s, 1 message/s
// Denser ECG: 20 ms x 10 readings = 50 readings/s, 5 messages/s
#define SAMPLE_INTERVAL_MS 150
#define BATCH_SIZE         7

// Send a half-full batch if the oldest reading is this old
#define MAX_BATCH_AGE_MS   2000

// ---- Signal quality ----
#define SEND_ALL_READINGS  false   // true = send every reading (chart always moves)
                                  // false = skip bad readings (clean chart, gaps)
#define ADC_AVERAGE        8      // average 8 quick reads per sample
#define MIN_VALID_READING  200    // below this = no signal
#define RAIL_VALUE         4090   // at or above this = sensor at its maximum
#define RAIL_LIMIT         10     // this many in a row = stuck, not a heartbeat

const char mqttBroker[] = "industrial.api.ubidots.com";

float         samples[BATCH_SIZE];
uint64_t      stamps[BATCH_SIZE];
int           count = 0;
unsigned long firstSampleMs = 0;
unsigned long lastSample = 0;
unsigned long lastStatus = 0;
unsigned long j = 0;
int           lastRaw = 0;
int           railCount = 0;
unsigned long skippedLeads = 0;
unsigned long skippedLow = 0;
unsigned long skippedRail = 0;

char payload[1024];
char topic[100];

WiFiClient ubidots;
PubSubClient client(ubidots);

uint64_t epochMs() {
  struct timeval tv;
  gettimeofday(&tv, NULL);
  return (uint64_t)tv.tv_sec * 1000ULL + tv.tv_usec / 1000;
}

int readSensor() {
  long sum = 0;
  for (int i = 0; i < ADC_AVERAGE; i++) sum += analogRead(SENSOR_PIN);
  return (int)(sum / ADC_AVERAGE);
}

void connectWiFi() {
  Serial.print("Waiting for WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();
  Serial.println("WiFi Connected");
}

void syncTime() {
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  Serial.print("Getting real time");
  unsigned long start = millis();
  while (time(nullptr) < 1700000000 && millis() - start < 20000) {
    Serial.print(".");
    delay(300);
  }
  Serial.println();
  if (time(nullptr) < 1700000000) {
    Serial.println("Time sync failed. Restarting...");
    delay(1000);
    ESP.restart();
  }
}

void reconnect() {
  while (!client.connected()) {
    if (WiFi.status() != WL_CONNECTED) connectWiFi();
    Serial.println("Attempting MQTT connection...");
    if (client.connect(MQTT_CLIENT_NAME, UBIDOTS_TOKEN, "")) {
      Serial.println("Connected");
    } else {
      Serial.print("Failed, rc=");
      Serial.print(client.state());
      Serial.println(" (rc=5 token wrong, rc=-2 broker unreachable). Retry in 2 s");
      delay(2000);
    }
  }
  count = 0;
  railCount = 0;
  lastSample = millis();
}

void setup() {
  Serial.begin(115200);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(SENSOR_PIN, ADC_11db);
  Serial.println();
  connectWiFi();
  syncTime();
  client.setServer(mqttBroker, 1883);
  client.setBufferSize(1024);
  client.setKeepAlive(30);
  snprintf(topic, sizeof(topic), "/v1.6/devices/%s", DEVICE_LABEL);
  lastSample = millis();
}

void publishBatch() {
  if (count == 0) return;
  int n = snprintf(payload, sizeof(payload), "{\"%s\":[", VARIABLE_LABEL);
  for (int i = 0; i < count; i++) {
    n += snprintf(payload + n, sizeof(payload) - n,
                  "%s{\"value\":%.2f,\"timestamp\":%llu}",
                  i ? "," : "", samples[i], (unsigned long long)stamps[i]);
  }
  snprintf(payload + n, sizeof(payload) - n, "]}");

  j++;
  bool ok = client.publish(topic, payload);
  Serial.print("j=");
  Serial.print(j);
  Serial.print("  readings=");
  Serial.print(count);
  Serial.println(ok ? "  sent" : "  FAILED");
  count = 0;
}

void printStatus(unsigned long now) {
  if (now - lastStatus < 3000) return;
  lastStatus = now;
  Serial.print("Last reading: ");
  Serial.println(lastRaw);
  if (skippedLeads > 0 || skippedLow > 0 || skippedRail > 0) {
    Serial.print("Bad readings in last 3 s -> leads off: ");
    Serial.print(skippedLeads);
    Serial.print(", no signal (near 0): ");
    Serial.print(skippedLow);
    Serial.print(", stuck at maximum: ");
    Serial.println(skippedRail);
    Serial.println("Check the pads, the cable in the jack, and the OUTPUT wire to VP.");
    skippedLeads = 0;
    skippedLow = 0;
    skippedRail = 0;
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED || !client.connected()) reconnect();
  client.loop();

  unsigned long now = millis();
  printStatus(now);

  // Keep the graph moving even when a batch is not full
  if (count > 0 && now - firstSampleMs >= MAX_BATCH_AGE_MS) publishBatch();

  if (now - lastSample < SAMPLE_INTERVAL_MS) return;
  lastSample += SAMPLE_INTERVAL_MS;
  if (now - lastSample >= SAMPLE_INTERVAL_MS) lastSample = now;

  bool padOff = (digitalRead(LO_PLUS) == HIGH || digitalRead(LO_MINUS) == HIGH);
  int raw = readSensor();
  lastRaw = raw;

  // 1) Pad off or about 0 V
  if (padOff || raw < MIN_VALID_READING) {
    if (padOff) skippedLeads++; else skippedLow++;
    railCount = 0;
    if (!SEND_ALL_READINGS) return;   // skip only when the switch is false
  }

  // 2) Stuck at the maximum for many readings in a row
  if (raw >= RAIL_VALUE) {
    railCount++;
    if (railCount >= RAIL_LIMIT) {
      skippedRail++;
      if (!SEND_ALL_READINGS) return;
    }
  } else if (raw >= MIN_VALID_READING) {
    railCount = 0;
  }

  if (count == 0) firstSampleMs = now;
  samples[count] = (float)raw;
  stamps[count]  = epochMs();
  count++;

  if (count >= BATCH_SIZE) publishBatch();
}