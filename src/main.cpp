// ═══════════════════════════════════════════════════════════════════════════
// VanneControl ESP32-S3 Firmware - 4G Production Version
// Binary MQTT Protocol v1.0 + flow readings (0x05)
// Board: Waveshare ESP32-S3-SIM7670G-4G
// ═══════════════════════════════════════════════════════════════════════════

#include <Arduino.h>
#include <TinyGsmClient.h>
#include <PubSubClient.h>
#include <esp_timer.h>

#include "flow_sensor.h"
#include "vc_clock.h"
#include "vc_protocol.h"

// ═══════════════════════════════════════════════════════════════════════════
// HARDWARE
// Modem pins are named from the modem's side, as on the board diagram.
// ═══════════════════════════════════════════════════════════════════════════

#define MODEM_TXD_PIN   17      // modem transmits here -> ESP32 RX
#define MODEM_RXD_PIN   18      // modem receives here  <- ESP32 TX
#define MODEM_DTR_PIN   45
#define MODEM_BAUD      115200

#define SerialAT Serial1

const int VALVE_PINS[8] = {6, 7, 8, 9, 10, 11, 14, 15};

// ZJ-DN32 signal wire (yellow). Not in VALVE_PINS, no strapping role on the S3.
#define FLOW_SENSOR_PIN 12

// Valve number (1-8) whose flow the sensor measures. The backend compares the
// readings against this valve's state, so it must match the plumbing.
const uint8_t FLOW_SENSOR_VALVE = 1;

// ═══════════════════════════════════════════════════════════════════════════
// CONFIGURATION
// ═══════════════════════════════════════════════════════════════════════════

const char* APN      = "internet.ooredoo.tn";
const char* APN_USER = "";
const char* APN_PASS = "";

const char*    MQTT_SERVER = "vannecontrol.swedencentral.cloudapp.azure.com";
const uint16_t MQTT_PORT   = 1883;

const char* DEVICE_UUID_STRING = "09fe96be-54a6-48c3-8342-ea55dafe5f20";
const char* MQTT_CLIENT_ID     = "device-mj1nhnfe-fo04tmpr";

const char* NTP_SERVER = "pool.ntp.org";

const unsigned long HEARTBEAT_INTERVAL_MS    = 30000;
const unsigned long NET_CHECK_INTERVAL_MS    = 10000;
const unsigned long MQTT_RETRY_INTERVAL_MS   = 5000;
const unsigned long AT_BOOT_TIMEOUT_MS       = 30000;
const uint8_t       MAX_GPRS_FAILURES        = 5;
const unsigned long FLOW_PUBLISH_INTERVAL_MS = 2000;
const unsigned long TIME_RESYNC_INTERVAL_MS  = 6UL * 60UL * 60UL * 1000UL;
const unsigned long TIME_RETRY_INTERVAL_MS   = 60000;

// K = 27 means one pulse in a 2 s window is 1.11 L/min, coarser than the
// backend's 0.5 L/min fault threshold. Each reading is therefore averaged over
// the last 5 windows (10 s, 0.22 L/min per pulse) while still publishing every 2 s.
const uint8_t FLOW_AVERAGE_WINDOWS = 5;

// ═══════════════════════════════════════════════════════════════════════════
// GLOBAL OBJECTS
// ═══════════════════════════════════════════════════════════════════════════

TinyGsm       modem(SerialAT);
TinyGsmClient gsmClient(modem);
PubSubClient  mqttClient(gsmClient);

bool    valveStates[8] = {false};
uint8_t deviceUuidBytes[16];

bool          gprsUp          = false;
uint8_t       gprsFailures    = 0;
unsigned long lastHeartbeat   = 0;
unsigned long lastNetCheck    = 0;
unsigned long lastMqttAttempt = 0;

// Clock: UTC epoch ms = monotonic ms + utcOffsetMs, valid only once synced.
bool          clockSynced         = false;
int64_t       utcOffsetMs         = 0;
unsigned long lastTimeSyncAttempt = 0;

// Flow: ring buffer of the last FLOW_AVERAGE_WINDOWS sampling windows.
uint32_t flowWindowPulses[FLOW_AVERAGE_WINDOWS];
uint32_t flowWindowMs[FLOW_AVERAGE_WINDOWS];
uint8_t  flowWindowCount  = 0;
uint8_t  flowWindowNext   = 0;
int64_t  lastFlowSampleUs = 0;

// ═══════════════════════════════════════════════════════════════════════════
// CLOCK
// esp_timer_get_time() is a 64-bit microsecond counter that never wraps or
// jumps, unlike millis() (wraps after 49 days) or a wall clock (NTP corrections).
// ═══════════════════════════════════════════════════════════════════════════

int64_t monotonicMs() {
    return esp_timer_get_time() / 1000;
}

// 0 until the first successful sync: the backend treats 0 as "time unknown",
// whereas a guessed time could land in the future and suppress its fault checks.
uint64_t nowUtcMs() {
    return clockSynced ? (uint64_t)(monotonicMs() + utcOffsetMs) : 0;
}

bool syncClock() {
    Serial.printf("[TIME] NTP sync with %s...\n", NTP_SERVER);

    // Time zone 0: we only want UTC; CCLK's offset is subtracted anyway.
    modem.sendAT(GF("+CNTP=\""), NTP_SERVER, GF("\",0"));
    if (modem.waitResponse(5000L) != 1) {
        Serial.println("[TIME] CNTP config rejected");
        return false;
    }

    // Replies OK, then "+CNTP: <code>" once the exchange finishes (0 = success).
    modem.sendAT(GF("+CNTP"));
    if (modem.waitResponse(30000L, GF("+CNTP: ")) != 1) {
        Serial.println("[TIME] NTP timeout");
        return false;
    }
    const int result = modem.stream.parseInt();
    modem.waitResponse(500L);  // consumes the OK if it arrived after the result
    if (result != 0) {
        Serial.printf("[TIME] NTP failed, code %d\n", result);
        return false;
    }

    modem.sendAT(GF("+CCLK?"));
    if (modem.waitResponse(2000L, GF("+CCLK: \"")) != 1) {
        Serial.println("[TIME] CCLK read failed");
        return false;
    }
    const String clk = modem.stream.readStringUntil('"');
    modem.waitResponse();

    int64_t utcSeconds;
    if (!vc::cclkToUtcSeconds(clk.c_str(), utcSeconds)) {
        Serial.printf("[TIME] Unusable CCLK: %s\n", clk.c_str());
        return false;
    }

    // CCLK has 1 s resolution and truncates, so the stored time runs slightly
    // behind real time, never ahead of it.
    utcOffsetMs = utcSeconds * 1000 - monotonicMs();
    clockSynced = true;
    Serial.printf("[TIME] Synced: %s -> %llu ms UTC\n", clk.c_str(), (unsigned long long)nowUtcMs());
    return true;
}

void maintainClock() {
    if (!gprsUp) return;
    const unsigned long interval = clockSynced ? TIME_RESYNC_INTERVAL_MS : TIME_RETRY_INTERVAL_MS;
    if (millis() - lastTimeSyncAttempt < interval) return;
    lastTimeSyncAttempt = millis();
    syncClock();
}

// ═══════════════════════════════════════════════════════════════════════════
// PUBLISHING
// ═══════════════════════════════════════════════════════════════════════════

// publish(topic, payload, length) sends QoS 0 with retain off, as the flow
// contract requires: a retained reading would replay as new on every reconnect.
bool publishFrame(const uint8_t* frame, size_t length) {
    char topic[64];
    snprintf(topic, sizeof(topic), "devices/%s/binary", DEVICE_UUID_STRING);

    if (!mqttClient.publish(topic, frame, length)) {
        Serial.printf("[TX] FAILED (type 0x%02X, %u bytes)\n", frame[0], (unsigned)length);
        return false;
    }
    return true;
}

// For valve changes the firmware makes ON ITS OWN (button, failsafe, timer).
// Never call it for a command from the backend: the backend already recorded
// that change when it sent the command. Unused until such a feature exists.
void sendPistonState(int pistonNumber, bool isActive) {
    uint8_t frame[vc::STATE_FRAME_SIZE];
    if (vc::encodeStateFrame(frame, deviceUuidBytes, (uint8_t)pistonNumber, isActive, nowUtcMs()) == 0) {
        Serial.printf("[TX] Invalid piston %d\n", pistonNumber);
        return;
    }
    Serial.printf("[TX] Piston %d -> %s\n", pistonNumber, isActive ? "ACTIVE" : "INACTIVE");
    publishFrame(frame, sizeof(frame));
}

void sendStatusUpdate() {
    // CSQ is 0-31, and 99 means "not known"; treat anything out of range as no signal.
    const int16_t csq = modem.getSignalQuality();
    const uint8_t signal = (csq < 0 || csq > 31) ? 0 : (uint8_t)map(csq, 0, 31, 0, 100);

    uint8_t frame[vc::STATUS_FRAME_SIZE];
    vc::encodeStatusFrame(frame, deviceUuidBytes, 0x01, 100, signal);

    Serial.printf("[TX] Heartbeat (signal %u%%)\n", signal);
    publishFrame(frame, sizeof(frame));
}

void sendHeartbeat() {
    sendStatusUpdate();
}

void sendFlowReading(uint8_t valve, float flowLpm) {
    uint8_t frame[vc::FLOW_FRAME_SIZE];
    if (vc::encodeFlowFrame(frame, deviceUuidBytes, valve, flowLpm, nowUtcMs()) == 0) {
        Serial.printf("[TX] Flow value rejected: %f\n", flowLpm);
        return;
    }
    publishFrame(frame, sizeof(frame));
}

// ═══════════════════════════════════════════════════════════════════════════
// FLOW MEASUREMENT
// ═══════════════════════════════════════════════════════════════════════════

void resetFlowWindow() {
    FlowSensor::takePulses();
    lastFlowSampleUs = esp_timer_get_time();
    flowWindowCount = 0;
}

void flowCycle() {
    const int64_t nowUs = esp_timer_get_time();
    const uint32_t elapsedMs = (uint32_t)((nowUs - lastFlowSampleUs) / 1000);
    lastFlowSampleUs = nowUs;
    const uint32_t pulses = FlowSensor::takePulses();

    // A blocking reconnect (up to 120 s) stretches this window. Its average is
    // real but stale, so start the history over instead of blending it into
    // what gets reported as current flow.
    if (elapsedMs > 3 * FLOW_PUBLISH_INTERVAL_MS) {
        Serial.printf("[FLOW] Window stretched to %lu ms, history reset\n", (unsigned long)elapsedMs);
        flowWindowCount = 0;
        return;
    }

    flowWindowPulses[flowWindowNext] = pulses;
    flowWindowMs[flowWindowNext] = elapsedMs;
    flowWindowNext = (flowWindowNext + 1) % FLOW_AVERAGE_WINDOWS;
    if (flowWindowCount < FLOW_AVERAGE_WINDOWS) flowWindowCount++;

    // Sum the newest flowWindowCount entries, walking backwards from the last write.
    uint32_t totalPulses = 0;
    uint32_t totalMs = 0;
    for (uint8_t i = 0; i < flowWindowCount; i++) {
        const uint8_t idx = (flowWindowNext + FLOW_AVERAGE_WINDOWS - 1 - i) % FLOW_AVERAGE_WINDOWS;
        totalPulses += flowWindowPulses[idx];
        totalMs += flowWindowMs[idx];
    }

    // Real elapsed time, not the nominal 2 s: a slow loop iteration would
    // otherwise inflate the flow by the same ratio.
    const float flowLpm = totalMs == 0
        ? 0.0f
        : ((float)totalPulses / FlowSensor::PULSES_PER_LITRE) * 60000.0f / (float)totalMs;

    Serial.printf("[FLOW] %.2f L/min (%lu pulses in %lu ms, last window %lu)\n",
                  flowLpm, (unsigned long)totalPulses, (unsigned long)totalMs,
                  (unsigned long)pulses);

    // Readings taken while offline are dropped, not queued: the backend judges
    // each reading by its arrival time, so a replayed backlog would look current.
    if (mqttClient.connected()) {
        sendFlowReading(FLOW_SENSOR_VALVE, flowLpm);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// VALVE CONTROL
// ═══════════════════════════════════════════════════════════════════════════

void controlValve(int valveIndex, bool state) {
    if (valveIndex < 0 || valveIndex >= 8) {
        Serial.printf("[VALVE] Invalid: %d\n", valveIndex);
        return;
    }

    valveStates[valveIndex] = state;
    digitalWrite(VALVE_PINS[valveIndex], state ? HIGH : LOW);

    Serial.printf("[VALVE] %d: %s\n", valveIndex + 1, state ? "OPEN" : "CLOSED");
}

// ═══════════════════════════════════════════════════════════════════════════
// PARSE INCOMING COMMAND
// ═══════════════════════════════════════════════════════════════════════════

bool parseIncomingCommand(const uint8_t* data, size_t length) {
    Serial.printf("[RX] Command (%u bytes)\n", (unsigned)length);

    if (length < 21) {
        Serial.printf("[RX] Too short: %u\n", (unsigned)length);
        return false;
    }

    const uint8_t msgType = data[0];
    if (msgType != vc::MSG_PISTON_COMMAND && msgType != vc::MSG_PISTON_STATE) {
        Serial.printf("[RX] Unknown type: 0x%02X\n", msgType);
        return false;
    }

    for (int i = 0; i < 16; i++) {
        if (data[1 + i] != deviceUuidBytes[i]) {
            Serial.println("[RX] Device mismatch");
            return false;
        }
    }

    const uint16_t receivedCrc   = data[length - 2] | (data[length - 1] << 8);
    const uint16_t calculatedCrc = vc::crc16(data, length - 2);

    if (receivedCrc != calculatedCrc) {
        Serial.println("[RX] CRC error");
        return false;
    }

    const uint8_t pistonNum = data[17];
    const bool activate = data[18] == 0x01;

    Serial.printf("[RX] Piston %d -> %s\n", pistonNum, activate ? "ON" : "OFF");

    if (pistonNum >= 1 && pistonNum <= 8) {
        controlValve(pistonNum - 1, activate);
        return true;
    }
    return false;
}

// ═══════════════════════════════════════════════════════════════════════════
// MQTT CALLBACK
// ═══════════════════════════════════════════════════════════════════════════

void mqttCallback(char* topic, byte* payload, unsigned int length) {
    Serial.printf("\n[MQTT] RX: %s\n", topic);
    String topicStr = String(topic);
    if (topicStr.endsWith("/commands/binary") || topicStr.endsWith("/commands")) {
        parseIncomingCommand(payload, length);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// HELPERS
// ═══════════════════════════════════════════════════════════════════════════

// Sends a raw AT command and prints whatever comes back. Debug output only.
void dumpAT(const char* cmd, unsigned long waitMs) {
    SerialAT.println(cmd);
    unsigned long start = millis();
    while (millis() - start < waitMs) {
        while (SerialAT.available()) {
            Serial.write(SerialAT.read());
        }
        delay(10);
    }
    Serial.println();
}

// The modem has no reset GPIO on this board, so reset it over AT before rebooting
// the ESP32. Otherwise a wedged modem survives the ESP32 restart.
void fatalRestart(const char* reason, unsigned long waitMs) {
    Serial.printf("\n[FATAL] %s. Restarting in %lu s\n", reason, waitMs / 1000);
    SerialAT.println("AT+CRESET");
    delay(waitMs);
    ESP.restart();
}

// ═══════════════════════════════════════════════════════════════════════════
// MODEM INITIALIZATION
// ═══════════════════════════════════════════════════════════════════════════

bool initModem() {
    Serial.println("\n[MODEM] Initializing SIM7670G...");

    // With AT+CSCLK=1 the modem sleeps while DTR is high; hold it low to keep the UART awake.
    pinMode(MODEM_DTR_PIN, OUTPUT);
    digitalWrite(MODEM_DTR_PIN, LOW);

    // begin(baud, config, RX, TX) is from the ESP32's side: the ESP32 listens on modem TXD.
    SerialAT.begin(MODEM_BAUD, SERIAL_8N1, MODEM_TXD_PIN, MODEM_RXD_PIN);

    // Modem power comes from the board's "4G" DIP switch, not a GPIO. It needs
    // several seconds to boot after power-up, so poll instead of a fixed delay.
    Serial.print("[MODEM] Waiting for AT");
    unsigned long start = millis();
    while (!modem.testAT(1000)) {
        if (millis() - start > AT_BOOT_TIMEOUT_MS) {
            Serial.println("\n[MODEM] NOT RESPONDING (check the 4G DIP switch)");
            return false;
        }
        Serial.print(".");
    }
    Serial.println(" OK");

    // Turns echo off and enables verbose errors, which TinyGSM's parser expects.
    if (!modem.init()) {
        Serial.println("[MODEM] init() failed (SIM missing?)");
        return false;
    }

    Serial.printf("[MODEM] Info: %s\n", modem.getModemInfo().c_str());
    Serial.printf("[MODEM] IMEI: %s\n", modem.getIMEI().c_str());

    if (modem.getSimStatus() != SIM_READY) {
        Serial.println("[MODEM] SIM NOT READY");
        return false;
    }
    Serial.printf("[MODEM] CCID: %s\n", modem.getSimCCID().c_str());
    Serial.printf("[MODEM] Signal: %d (0-31, 99=unknown)\n", modem.getSignalQuality());

    // 2 = automatic radio access technology selection
    dumpAT("AT+CNMP=2", 500);

    Serial.println("[MODEM] Init done");
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
// GPRS CONNECTION
// ═══════════════════════════════════════════════════════════════════════════

bool connectGPRS() {
    Serial.println("\n[GPRS] Waiting for network (120 s)...");
    if (!modem.waitForNetwork(120000L)) {
        Serial.println("[GPRS] NO NETWORK");
        dumpAT("AT+CREG?", 500);
        dumpAT("AT+CEREG?", 500);   // LTE registration, the one that matters on a Cat-1 modem
        return false;
    }
    Serial.printf("[GPRS] Registered, operator: %s\n", modem.getOperator().c_str());

    Serial.printf("[GPRS] APN: %s\n", APN);
    if (!modem.gprsConnect(APN, APN_USER, APN_PASS)) {
        Serial.println("[GPRS] APN FAILED");
        return false;
    }

    Serial.printf("[GPRS] Connected, IP: %s\n", modem.localIP().toString().c_str());
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
// MQTT CONNECTION
// ═══════════════════════════════════════════════════════════════════════════

bool connectMQTT() {
    Serial.printf("\n[MQTT] Connecting to %s:%u\n", MQTT_SERVER, MQTT_PORT);

    if (!mqttClient.connect(MQTT_CLIENT_ID)) {
        Serial.printf("[MQTT] Failed rc=%d\n", mqttClient.state());
        return false;
    }
    Serial.println("[MQTT] Connected");

    char topic1[80];
    snprintf(topic1, sizeof(topic1), "devices/%s/commands/binary", DEVICE_UUID_STRING);
    mqttClient.subscribe(topic1);
    Serial.printf("[MQTT] Sub: %s\n", topic1);

    char topic2[80];
    snprintf(topic2, sizeof(topic2), "devices/%s/commands", DEVICE_UUID_STRING);
    mqttClient.subscribe(topic2);
    Serial.printf("[MQTT] Sub: %s\n", topic2);

    sendStatusUpdate();
    lastHeartbeat = millis();
    return true;
}

// ═══════════════════════════════════════════════════════════════════════════
// CONNECTION MAINTENANCE
// ═══════════════════════════════════════════════════════════════════════════

void maintainConnections() {
    unsigned long now = millis();

    // isGprsConnected() is an AT round-trip, so poll it on a timer instead of every loop.
    if (now - lastNetCheck >= NET_CHECK_INTERVAL_MS) {
        lastNetCheck = now;
        gprsUp = modem.isGprsConnected();

        if (!gprsUp) {
            Serial.println("[NET] GPRS lost, reconnecting...");
            gprsUp = connectGPRS();
            if (gprsUp) {
                gprsFailures = 0;
            } else if (++gprsFailures >= MAX_GPRS_FAILURES) {
                fatalRestart("GPRS unrecoverable", 15000);
            }
        }
    }

    // Without a data session, a TCP connect only blocks until it times out.
    if (gprsUp && !mqttClient.connected() && now - lastMqttAttempt >= MQTT_RETRY_INTERVAL_MS) {
        lastMqttAttempt = now;
        Serial.println("[NET] MQTT down, reconnecting...");
        connectMQTT();
    }
}

// ═══════════════════════════════════════════════════════════════════════════
// SETUP
// ═══════════════════════════════════════════════════════════════════════════

void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("\n\n========================================");
    Serial.println("  VanneControl ESP32-S3 SIM7670G 4G");
    Serial.println("========================================\n");

    if (!vc::parseUuid(DEVICE_UUID_STRING, deviceUuidBytes)) {
        // A malformed hardcoded UUID would put garbage in every frame; stop here.
        Serial.println("[UUID] Malformed DEVICE_UUID_STRING, halting");
        while (true) delay(1000);
    }
    Serial.print("[UUID] ");
    for (int i = 0; i < 16; i++) Serial.printf("%02X ", deviceUuidBytes[i]);
    Serial.println();

    // Drive valves low before anything slow runs, so outputs are never left floating.
    Serial.println("[INIT] Valves:");
    for (int i = 0; i < 8; i++) {
        pinMode(VALVE_PINS[i], OUTPUT);
        digitalWrite(VALVE_PINS[i], LOW);
        Serial.printf("  V%d: GPIO%d\n", i + 1, VALVE_PINS[i]);
    }

    FlowSensor::begin(FLOW_SENSOR_PIN);
    Serial.printf("[FLOW] Reported as valve %u\n", FLOW_SENSOR_VALVE);

    if (!initModem()) {
        fatalRestart("Modem init failed", 30000);
    }

    gprsUp = connectGPRS();
    if (!gprsUp) {
        fatalRestart("No network", 30000);
    }

    // Before MQTT, so the first frames already carry real time. On failure the
    // frames carry 0 and maintainClock() retries every minute.
    syncClock();
    lastTimeSyncAttempt = millis();

    mqttClient.setServer(MQTT_SERVER, MQTT_PORT);
    mqttClient.setCallback(mqttCallback);
    mqttClient.setBufferSize(512);

    connectMQTT();
    lastNetCheck = millis();

    // Water that flowed during the minutes of modem startup belongs to no window.
    resetFlowWindow();

    Serial.println("\n========================================");
    Serial.println("  Ready - Waiting for commands");
    Serial.println("========================================\n");
}

// ═══════════════════════════════════════════════════════════════════════════
// LOOP
// ═══════════════════════════════════════════════════════════════════════════

void loop() {
    maintainConnections();
    maintainClock();
    mqttClient.loop();

    if (esp_timer_get_time() - lastFlowSampleUs >= (int64_t)FLOW_PUBLISH_INTERVAL_MS * 1000) {
        flowCycle();
    }

    if (mqttClient.connected() && millis() - lastHeartbeat >= HEARTBEAT_INTERVAL_MS) {
        sendHeartbeat();
        lastHeartbeat = millis();
    }

    delay(10);
}
