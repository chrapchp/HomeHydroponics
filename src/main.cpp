// Dual-core: Core 0 owns all MQTT, Core 1 owns all DA hardware.
// Entities: 5 HOA selects (CP, SA LED, GC LED, HP, FAN),
//           4 on/off duration SP pairs, CP on/off PV sensors,
//           5 device status binary sensors, heartbeat, RTC datetime.
// All other entities (Atlas, sensors, valve) deferred.

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <Preferences.h>
#include <DS3232RTC.h>
#include <TimeLib.h>
#include <Timezone.h>
#include <ArduinoJson.h>
#include <DebugLog.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <DA_DiscreteInput.h>
#include <DA_DiscreteOutput.h>
#include <DA_DiscreteOutputTmr.h>
#include <DA_AtlasPH.h>
#include <DA_AtlasEC.h>
#include "hydroponics.h"
#include "mqtt_ha.h"

SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// ─── Timezone ─────────────────────────────────────────────────────────────────
// Alberta: UTC-6 year-round (no DST)
TimeChangeRule usMDT = {"MDT", Second, dowSunday, Mar, 12, -360};
TimeChangeRule usMST = {"MST", First,  dowSunday, Nov,  5, -360};
Timezone usMT(usMDT, usMST);

// ─── Hardware — Core 1 only ───────────────────────────────────────────────────

// Circulation pump 12VDC — cyclic on/off timer, HOA-controlled
DA_DiscreteOutputTmr PY_001(PY_001_PIN, HIGH,
                             DEFAULT_CIRCULATION_PUMP_ON_DURATION,
                             DEFAULT_CIRCULATION_PUMP_OFF_DURATION);

// Seeding area LED 120VAC — time-of-day scheduled, HOA-controlled
DA_DiscreteOutput XY_002(XY_002_PIN, HIGH);

// Growing chamber LED 120VAC — time-of-day scheduled, HOA-controlled
DA_DiscreteOutput XY_001(XY_001_PIN, HIGH);

// Heating pad 120VAC — time-of-day scheduled, HOA-controlled
DA_DiscreteOutput DY_002(DY_002_PIN, HIGH);

// Fan 120VAC — cyclic on/off timer, HOA-controlled
DA_DiscreteOutputTmr FY_001(FY_001_PIN, HIGH,
                             DEFAULT_FAN_ON_DURATION,
                             DEFAULT_FAN_OFF_DURATION);

// Heartbeat LED — continuous blink to confirm loop is alive
DA_DiscreteOutputTmr OY_001(OY_001_PIN, HIGH,
                             DEFAULT_HEARTBEAT_DURATION,
                             DEFAULT_HEARTBEAT_DURATION);

// Inlet water solenoid valve 12VDC — normally closed; activate() opens
DA_DiscreteOutput VY_001A(VY_001A_PIN, HIGH);

// Inlet water open/close level sensor — LOW when water level is low (needs fill)
DA_DiscreteInput  HS_001(HS_001_PIN,   DA_DiscreteInput::ToggleDetect, true);

// Nutrient bin hi-hi level switch — LOW when water is AT hi-hi (stop filling)
DA_DiscreteInput  LSHH_001(LSHH_001_PIN, DA_DiscreteInput::ToggleDetect, true);

// DS18B20 — nutrient solution temperature (non-blocking, 9-bit)
OneWire           oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);

// Atlas EZO-pH (I2C addr 100)
DA_AtlasPH AT_001(PH_DEFAULT_I2C_ADDRESS);

// Atlas EZO-EC (I2C addr 101)
DA_AtlasEC AT_002(EC_DEFAULT_I2C_ADDRESS);

static DS3232RTC RTC;

// ─── RTC helpers (Core 1) ─────────────────────────────────────────────────────
static bool isRTCConnected() {
    Wire.beginTransmission(RTC_DS32_ADDR);
    if (Wire.endTransmission() == 0) { LOG_DEBUG("RTC found"); return true; }
    LOG_ERROR("RTC not found — check wiring");
    return false;
}

static void setupRTC() {
    setSyncProvider([]() -> time_t { return RTC.get(); });
    if (timeStatus() != timeSet) {
        LOG_ERROR("Unable to sync with RTC — setting default");
        RTC.set(DEFAULT_TIME);
        setTime(DEFAULT_TIME);
    } else {
        LOG_DEBUG("TimeLib synced from RTC");
    }
}

static void formatTime(time_t t, char* buf, size_t len) {
    tmElements_t tm;
    breakTime(t, tm);
    snprintf(buf, len, "%04d-%02d-%02d %02d:%02d:%02d",
             tmYearToCalendar(tm.Year), tm.Month, tm.Day,
             tm.Hour, tm.Minute, tm.Second);
}

// ─── HOA helpers (pure functions — safe on any core) ──────────────────────────
static const char* hoaIndexToString(int8_t idx) {
    if (idx == HOA_HAND) return "Hand";
    if (idx == HOA_AUTO) return "Auto";
    return "Off";
}

static int8_t hoaStringToIndex(const char* s) {
    if (strcmp(s, "Hand") == 0) return HOA_HAND;
    if (strcmp(s, "Auto") == 0) return HOA_AUTO;
    return HOA_OFF;
}

// ─── Time-of-day schedule (SA LED, GC LED, HP) ───────────────────────────────

struct OnOffSchedule { uint16_t onMins; uint16_t offMins; };

static OnOffSchedule s_saSchedule{ DEFAULT_SA_LED_ON_MINS, DEFAULT_SA_LED_OFF_MINS };
static OnOffSchedule s_gcSchedule{ DEFAULT_GC_LED_ON_MINS, DEFAULT_GC_LED_OFF_MINS };
static OnOffSchedule s_hpSchedule{ DEFAULT_HP_ON_MINS,     DEFAULT_HP_OFF_MINS };

static void minsToTimeStr(uint16_t mins, char* buf) {
    snprintf(buf, 9, "%02d:%02d:00", mins / 60, mins % 60);
}

static void doLightControl(DA_DiscreteOutput& out, const OnOffSchedule& s) {
    time_t localNow = usMT.toLocal(now());
    uint16_t nowMins = (uint16_t)(hour(localNow) * 60 + minute(localNow));
    bool on = (s.onMins < s.offMins)
        ? (nowMins >= s.onMins && nowMins < s.offMins)
        : (nowMins >= s.onMins || nowMins < s.offMins);
    if (on) out.activate(); else out.reset();
}

// ─── HOA process functions (Core 1 only — touch DA objects) ───────────────────
static void on_Circulation_Pump_Process(int8_t state) {
    switch (state) {
    case HOA_HAND: PY_001.pauseTimer(); PY_001.disable(); PY_001.forceActive(); break;
    case HOA_OFF:  PY_001.pauseTimer(); PY_001.disable();                       break;
    case HOA_AUTO: PY_001.enable();     PY_001.resumeTimer();                   break;
    }
}

static void on_SA_LED_Process(int8_t state) {
    switch (state) {
    case HOA_HAND: XY_002.disable(); XY_002.forceActive();                      break;
    case HOA_OFF:  XY_002.disable();                                             break;
    case HOA_AUTO: XY_002.enable();  doLightControl(XY_002, s_saSchedule);      break;
    }
}

static void on_GC_LED_Process(int8_t state) {
    switch (state) {
    case HOA_HAND: XY_001.disable(); XY_001.forceActive();                      break;
    case HOA_OFF:  XY_001.disable();                                             break;
    case HOA_AUTO: XY_001.enable();  doLightControl(XY_001, s_gcSchedule);      break;
    }
}

static void on_HP_Process(int8_t state) {
    switch (state) {
    case HOA_HAND: DY_002.disable(); DY_002.forceActive();                      break;
    case HOA_OFF:  DY_002.disable();                                             break;
    case HOA_AUTO: DY_002.enable();  doLightControl(DY_002, s_hpSchedule);      break;
    }
}

static void on_FAN_Process(int8_t state) {
    switch (state) {
    case HOA_HAND: FY_001.pauseTimer(); FY_001.disable(); FY_001.forceActive(); break;
    case HOA_OFF:  FY_001.pauseTimer(); FY_001.disable();                       break;
    case HOA_AUTO: FY_001.enable();     FY_001.resumeTimer();                   break;
    }
}

// Called from HS_001 and LSHH_001 edge callbacks (Core 1 / loop context).
// Open valve iff low-level sensor says fill needed AND hi-hi interlock is clear.
// HS_001  LOW  = water level is low (needs fill)
// LSHH_001 HIGH = NOT at hi-hi      (safe to fill)
static void updateInletValve() {
    if (HS_001.getSample() == LOW && LSHH_001.getSample() == HIGH)
        VY_001A.activate();
    else
        VY_001A.reset();
}

// ─── Cross-core data structures ───────────────────────────────────────────────

// Sensor snapshot pushed by Core 1 → consumed by Core 0 for HA state publish
struct SensorData {
    // CP
    int8_t   cpHoa;
    bool     cpSt;
    uint16_t cpOnPV;    // seconds elapsed in current active cycle
    uint16_t cpOffPV;   // seconds elapsed in current inactive cycle
    uint16_t cpOnSP;
    uint16_t cpOffSP;
    // SA LED
    int8_t   saHoa;
    bool     saSt;
    char     saOnTime[9];   // "HH:MM:SS"
    char     saOffTime[9];
    // GC LED
    int8_t   gcHoa;
    bool     gcSt;
    char     gcOnTime[9];
    char     gcOffTime[9];
    // Heating pad
    int8_t   hpHoa;
    bool     hpSt;
    char     hpOnTime[9];
    char     hpOffTime[9];
    // Fan
    int8_t   fanHoa;
    bool     fanSt;
    uint16_t fanOnSP;
    uint16_t fanOffSP;
    // Inlet valve status
    bool     vySt;
    // Bin level
    bool     lshhSt;  // true = at or above hi-hi
    // Sensors
    float    phVal;
    float    ecVal;
    float    ttVal;   // nutrient temp °C
    // Heartbeat + RTC
    bool     hbSt;
    char     rtcTimeISO[26];  // UTC ISO 8601: "YYYY-MM-DDTHH:MM:SS+00:00"
    // Calibration timestamps (UTC epoch; 0 = never calibrated)
    uint32_t phCalHigh, phCalMid, phCalLow;
    uint32_t ecCalDry,  ecCalHigh, ecCalLow;
};

// Command sent from Core 0 (MQTT callback) → executed on Core 1
enum CmdType : uint8_t {
    CMD_CP_HOA,      CMD_CP_ON_DUR,   CMD_CP_OFF_DUR,
    CMD_SA_HOA,      CMD_SA_ON_TIME,  CMD_SA_OFF_TIME,
    CMD_GC_HOA,      CMD_GC_ON_TIME,  CMD_GC_OFF_TIME,
    CMD_HP_HOA,      CMD_HP_ON_TIME,  CMD_HP_OFF_TIME,
    CMD_FAN_HOA,     CMD_FAN_ON_DUR,  CMD_FAN_OFF_DUR,
    CMD_RTC_TIME,
    CMD_PH_CAL,   // value = CALIBRATE_HIGH/MID/LOW/CLEAR
    CMD_EC_CAL,   // value = CALIBRATE_HIGH/DRY/LOW/CLEAR
};
struct CommandData { CmdType type; int32_t value; };

// ─── FreeRTOS queues ──────────────────────────────────────────────────────────
static QueueHandle_t sensorQueue;    // depth 1  — only latest snapshot matters
static QueueHandle_t commandQueue;   // depth 8  — commands must not be dropped

// ─── Application state (written by Core 1 only) ───────────────────────────────
static Preferences appPreferences;
static int8_t s_cpHoa  = HOA_OFF;
static int8_t s_saHoa  = HOA_OFF;
static int8_t s_gcHoa  = HOA_OFF;
static int8_t s_hpHoa  = HOA_OFF;
static int8_t s_fanHoa = HOA_OFF;

// ─── Sensor state (Core 1 only) ───────────────────────────────────────────────
static bool  s_atlasPhConnected = false;
static bool  s_atlasEcConnected = false;
static bool  s_tempConnected    = false;
static float s_phVal            = 0.0f;
static float s_ecVal            = 0.0f;
static float s_ttVal            = 0.0f;  // nutrient solution temp °C
// Calibration timestamps (UTC epoch; 0 = never calibrated)
static uint32_t s_phCalHigh = 0, s_phCalMid = 0, s_phCalLow = 0;
static uint32_t s_ecCalDry  = 0, s_ecCalHigh = 0, s_ecCalLow = 0;
// Atlas polling state (file-scope so CMD_PH_CAL/CMD_EC_CAL can reset after calibration)
static bool     s_phPending  = false;
static uint32_t s_phActionMs = 0;
static bool     s_ecPending  = false;
static uint32_t s_ecActionMs = 500;

static void onAtlasPhSample(IO_TYPE /*type*/, float value) { s_phVal = value; }
static void onAtlasECSample(IO_TYPE /*type*/, float value) { s_ecVal = value; }

// ─── MqttHa (begin() and all publish/subscribe on Core 0 only) ────────────────
static MqttHa haClient(mqttBroker, mqttPort, deviceID);

// ─── Core 0: MQTT task ────────────────────────────────────────────────────────

static constexpr int kDiscSteps = 37;

// All discovery payloads built with snprintf — no ArduinoJson, no heap allocation.
// devBlock is a pre-built suffix: ,\"availability_topic\":\"...\",\"device\":{...}}
// It closes both the device object AND the outer entity object.
// Format UTC epoch as ISO 8601; outputs "unknown" for epoch 0
static void epochToISO(uint32_t epoch, char* buf, size_t len) {
    if (epoch == 0) { snprintf(buf, len, "unknown"); return; }
    time_t t = (time_t)epoch;
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(buf, len, "%Y-%m-%dT%H:%M:%S+00:00", &tm);
}

// Save epoch to NVS and update the caller's variable (called from Core 1 only)
static void updateCalEpoch(bool success, const char* key, uint32_t* out) {
    if (success) {
        *out = (uint32_t)now();
        appPreferences.putUInt(key, *out);
    }
}

static void doPHCalibration(int8_t mode) {
    switch (mode) {
    case CALIBRATE_HIGH:  updateCalEpoch(AT_001.calibrateHigh(), PH_HIGH_CAL_EPOCH_KEY, &s_phCalHigh); break;
    case CALIBRATE_MID:   updateCalEpoch(AT_001.calibrateMid(),  PH_MID_CAL_EPOCH_KEY,  &s_phCalMid);  break;
    case CALIBRATE_LOW:   updateCalEpoch(AT_001.calibrateLow(),  PH_LOW_CAL_EPOCH_KEY,  &s_phCalLow);  break;
    case CALIBRATE_CLEAR:
        AT_001.calibrateClear();
        s_phCalHigh = s_phCalMid = s_phCalLow = 0;
        appPreferences.putUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
        appPreferences.putUInt(PH_MID_CAL_EPOCH_KEY,  0);
        appPreferences.putUInt(PH_LOW_CAL_EPOCH_KEY,  0);
        break;
    }
}

static void doECCalibration(int8_t mode) {
    switch (mode) {
    case CALIBRATE_HIGH:  updateCalEpoch(AT_002.calibrateHigh(), EC_HIGH_CAL_EPOCH_KEY, &s_ecCalHigh); break;
    case CALIBRATE_DRY:   updateCalEpoch(AT_002.calibrateDry(),  EC_DRY_CAL_EPOCH_KEY,  &s_ecCalDry);  break;
    case CALIBRATE_LOW:   updateCalEpoch(AT_002.calibrateLow(),  EC_LOW_CAL_EPOCH_KEY,  &s_ecCalLow);  break;
    case CALIBRATE_CLEAR:
        AT_002.calibrateClear();
        s_ecCalHigh = s_ecCalDry = s_ecCalLow = 0;
        appPreferences.putUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
        appPreferences.putUInt(EC_DRY_CAL_EPOCH_KEY,  0);
        appPreferences.putUInt(EC_LOW_CAL_EPOCH_KEY,  0);
        break;
    }
}

static void publishDiscoveryStep(int step, const char* devBlock) {
    char buf[768];
    char topic[96];

    switch (step) {
    // ── CP ────────────────────────────────────────────────────────────────────
    case 0:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP HOA\",\"unique_id\":\"cpHOA\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpHOA }}\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"Hand\",\"Off\",\"Auto\"],\"icon\":\"mdi:water-pump\"%s",
            mqttStateTopic, mqttCpHoaCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "cpHOA");
        break;
    case 1:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP On SP\",\"unique_id\":\"cpOnSP\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpOnSP }}\""
            ",\"command_topic\":\"%s\""
            ",\"min\":10,\"max\":3600,\"unit_of_measurement\":\"s\""
            ",\"icon\":\"mdi:timer-edit-outline\"%s",
            mqttStateTopic, mqttCpOnDurCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "number", mqttNodeId, "cpOnSP");
        break;
    case 2:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP Off SP\",\"unique_id\":\"cpOffSP\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpOffSP }}\""
            ",\"command_topic\":\"%s\""
            ",\"min\":10,\"max\":3600,\"unit_of_measurement\":\"s\""
            ",\"icon\":\"mdi:timer-edit-outline\"%s",
            mqttStateTopic, mqttCpOffDurCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "number", mqttNodeId, "cpOffSP");
        break;
    case 3:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP On PV\",\"unique_id\":\"cpOnPV\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpOnPV }}\""
            ",\"unit_of_measurement\":\"s\",\"icon\":\"mdi:timer-refresh-outline\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "sensor", mqttNodeId, "cpOnPV");
        break;
    case 4:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP Off PV\",\"unique_id\":\"cpOffPV\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpOffPV }}\""
            ",\"unit_of_measurement\":\"s\",\"icon\":\"mdi:timer-refresh-outline\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "sensor", mqttNodeId, "cpOffPV");
        break;
    case 5:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"CP Status\",\"unique_id\":\"cpSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.cpSt }}\""
            ",\"icon\":\"mdi:sprinkler-fire\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "cpSt");
        break;
    // ── SA LED ────────────────────────────────────────────────────────────────
    case 6:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"SA LED HOA\",\"unique_id\":\"saHOA\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.saHOA }}\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"Hand\",\"Off\",\"Auto\"],\"icon\":\"mdi:led-strip-variant\"%s",
            mqttStateTopic, mqttSaLEDHoaCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "saHOA");
        break;
    case 7:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"SA On Time\",\"unique_id\":\"saOnTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.saOnTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-start\"%s",
            mqttStateTopic, mqttSaOnTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "saOnTime");
        break;
    case 8:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"SA Off Time\",\"unique_id\":\"saOffTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.saOffTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-end\"%s",
            mqttStateTopic, mqttSaOffTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "saOffTime");
        break;
    case 9:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"SA Status\",\"unique_id\":\"saSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.saSt }}\""
            ",\"icon\":\"mdi:sprout\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "saSt");
        break;
    // ── GC LED ────────────────────────────────────────────────────────────────
    case 10:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"GC LED HOA\",\"unique_id\":\"gcHOA\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.gcHOA }}\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"Hand\",\"Off\",\"Auto\"],\"icon\":\"mdi:ceiling-light\"%s",
            mqttStateTopic, mqttGcLEDHoaCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "gcHOA");
        break;
    case 11:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"GC On Time\",\"unique_id\":\"gcOnTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.gcOnTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-start\"%s",
            mqttStateTopic, mqttGcOnTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "gcOnTime");
        break;
    case 12:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"GC Off Time\",\"unique_id\":\"gcOffTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.gcOffTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-end\"%s",
            mqttStateTopic, mqttGcOffTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "gcOffTime");
        break;
    case 13:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"GC Status\",\"unique_id\":\"gcSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.gcSt }}\""
            ",\"icon\":\"mdi:greenhouse\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "gcSt");
        break;
    // ── Heating pad ───────────────────────────────────────────────────────────
    case 14:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"HP HOA\",\"unique_id\":\"hpHOA\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.hpHOA }}\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"Hand\",\"Off\",\"Auto\"],\"icon\":\"mdi:heat-pump\"%s",
            mqttStateTopic, mqttHpHoaCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "hpHOA");
        break;
    case 15:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"HP On Time\",\"unique_id\":\"hpOnTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.hpOnTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-start\"%s",
            mqttStateTopic, mqttHpOnTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "hpOnTime");
        break;
    case 16:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"HP Off Time\",\"unique_id\":\"hpOffTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.hpOffTime }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:clock-end\"%s",
            mqttStateTopic, mqttHpOffTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "time", mqttNodeId, "hpOffTime");
        break;
    case 17:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"HP Status\",\"unique_id\":\"hpSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.hpSt }}\""
            ",\"icon\":\"mdi:radiator\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "hpSt");
        break;
    // ── Fan ───────────────────────────────────────────────────────────────────
    case 18:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"FAN HOA\",\"unique_id\":\"fanHOA\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.fanHOA }}\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"Hand\",\"Off\",\"Auto\"],\"icon\":\"mdi:fan\"%s",
            mqttStateTopic, mqttFanHoaCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "fanHOA");
        break;
    case 19:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"FAN On SP\",\"unique_id\":\"fanOnSP\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.fanOnSP }}\""
            ",\"command_topic\":\"%s\""
            ",\"min\":10,\"max\":3600,\"unit_of_measurement\":\"s\""
            ",\"icon\":\"mdi:timer-edit-outline\"%s",
            mqttStateTopic, mqttFanOnDurCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "number", mqttNodeId, "fanOnSP");
        break;
    case 20:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"FAN Off SP\",\"unique_id\":\"fanOffSP\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.fanOffSP }}\""
            ",\"command_topic\":\"%s\""
            ",\"min\":10,\"max\":3600,\"unit_of_measurement\":\"s\""
            ",\"icon\":\"mdi:timer-edit-outline\"%s",
            mqttStateTopic, mqttFanOffDurCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "number", mqttNodeId, "fanOffSP");
        break;
    case 21:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"FAN Status\",\"unique_id\":\"fanSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.fanSt }}\""
            ",\"icon\":\"mdi:fan-auto\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "fanSt");
        break;
    // ── RTC + heartbeat ───────────────────────────────────────────────────────
    case 22:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"RTC Time\",\"unique_id\":\"rtcTime\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.rtcTime }}\""
            ",\"command_topic\":\"%s\",\"icon\":\"mdi:clock-outline\"%s",
            mqttStateTopic, mqttRtcTimeCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "rtcTime");
        break;
    case 23:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"Heart Beat\",\"unique_id\":\"hbSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.hbSt }}\""
            ",\"icon\":\"mdi:heart-pulse\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "hbSt");
        break;
    // ── Inlet valve ───────────────────────────────────────────────────────────
    case 24:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"Inlet Valve\",\"unique_id\":\"vySt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.vySt }}\""
            ",\"icon\":\"mdi:valve-open\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "vySt");
        break;
    // ── Sensors ───────────────────────────────────────────────────────────────
    case 25:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"pH\",\"unique_id\":\"phVal\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.phVal }}\""
            ",\"unit_of_measurement\":\"pH\",\"suggested_display_precision\":1"
            ",\"icon\":\"mdi:ph\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "sensor", mqttNodeId, "phVal");
        break;
    case 26:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"EC\",\"unique_id\":\"ecVal\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.ecVal }}\""
            ",\"unit_of_measurement\":\"\xc2\xb5S/cm\",\"suggested_display_precision\":2"
            ",\"icon\":\"mdi:water-opacity\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "sensor", mqttNodeId, "ecVal");
        break;
    case 27:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"Nutrient Temp\",\"unique_id\":\"ttVal\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.ttVal }}\""
            ",\"unit_of_measurement\":\"\xc2\xb0""C\",\"device_class\":\"temperature\""
            ",\"suggested_display_precision\":1"
            ",\"icon\":\"mdi:thermometer\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "sensor", mqttNodeId, "ttVal");
        break;
    case 28:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"Bin Hi-Hi Level\",\"unique_id\":\"lshhSt\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.lshhSt }}\""
            ",\"device_class\":\"moisture\""
            ",\"icon\":\"mdi:waves-arrow-up\"%s",
            mqttStateTopic, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "binary_sensor", mqttNodeId, "lshhSt");
        break;
    // ── Calibration selects (optimistic — no state_topic) ─────────────────────
    case 29:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"pH Calibration\",\"unique_id\":\"phCal\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"High\",\"Mid\",\"Low\",\"Clear\"]"
            ",\"icon\":\"mdi:flask\"%s",
            mqttPhCalCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "phCal");
        break;
    case 30:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"EC Calibration\",\"unique_id\":\"ecCal\""
            ",\"command_topic\":\"%s\""
            ",\"options\":[\"High\",\"Dry\",\"Low\",\"Clear\"]"
            ",\"icon\":\"mdi:flask\"%s",
            mqttEcCalCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "select", mqttNodeId, "ecCal");
        break;
    // ── Calibration timestamps (datetime entities — render as formatted datetime in HA)
    // command_topic required by HA datetime; ESP ignores commands (state comes from state_topic)
    case 31:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"pH Cal High\",\"unique_id\":\"phCalHigh\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.phCalHigh }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttPhCalHighDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "phCalHigh");
        break;
    case 32:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"pH Cal Mid\",\"unique_id\":\"phCalMid\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.phCalMid }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttPhCalMidDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "phCalMid");
        break;
    case 33:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"pH Cal Low\",\"unique_id\":\"phCalLow\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.phCalLow }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttPhCalLowDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "phCalLow");
        break;
    case 34:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"EC Cal Dry\",\"unique_id\":\"ecCalDry\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.ecCalDry }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttEcCalDryDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "ecCalDry");
        break;
    case 35:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"EC Cal High\",\"unique_id\":\"ecCalHigh\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.ecCalHigh }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttEcCalHighDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "ecCalHigh");
        break;
    case 36:
        snprintf(buf, sizeof(buf),
            "{\"name\":\"EC Cal Low\",\"unique_id\":\"ecCalLow\""
            ",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.ecCalLow }}\""
            ",\"command_topic\":\"%s\""
            ",\"icon\":\"mdi:calendar-check\"%s",
            mqttStateTopic, mqttEcCalLowDtCmd, devBlock);
        HaDiscovery::configTopic(topic, sizeof(topic), "datetime", mqttNodeId, "ecCalLow");
        LOG_INFO("discovery complete (37 entities)");
        break;
    default: return;
    }
    haClient.publish(topic, buf, true);
}

static void mqttTask(void*) {
    LOG_INFO("mqttTask core:", xPortGetCoreID());

    // Build device block suffix once; shared by all 24 snprintf discovery payloads.
    // Format: ,"availability_topic":"...","device":{"identifiers":["..."],...}}
    // The trailing }} closes both the device object and the outer entity object.
    char devBlock[220];
    snprintf(devBlock, sizeof(devBlock),
        ",\"availability_topic\":\"%s\""
        ",\"device\":{\"identifiers\":[\"%s\"]"
        ",\"name\":\"%s\""
        ",\"manufacturer\":\"%s\""
        ",\"model\":\"%s\""
        ",\"sw_version\":\"%s\"}}",
        mqttAvailTopic, mqttNodeId, APP_NAME, MANUFACTURER, MODEL, APPVERSION);

    haClient.begin();

    int16_t  discStep     = -1;
    uint32_t lastPublish  = 0;
    uint32_t discLastStep = 0;

    for (;;) {
        // ── Discovery: one entity per 50ms ────────────────────────────────────
        if (haClient.wasJustConnected()) {
            LOG_INFO("MQTT connected — starting discovery");
            // Tombstone old sensor-type retained messages for cal timestamp entities.
            // These were migrated to datetime type; without this the broker would
            // keep serving the old sensor discovery to HA on each reconnect.
            {
                char t[80];
                static const char* calIds[] = {
                    "phCalHigh","phCalMid","phCalLow",
                    "ecCalDry","ecCalHigh","ecCalLow"
                };
                for (auto* id : calIds) {
                    HaDiscovery::configTopic(t, sizeof(t), "sensor", mqttNodeId, id);
                    haClient.publish(t, "", true);
                }
            }
            discStep = 0;
            discLastStep = millis();
        }
        if (discStep >= 0 && haClient.isConnected() &&
                millis() - discLastStep >= 50) {
            discLastStep = millis();
            publishDiscoveryStep(discStep++, devBlock);
            if (discStep >= kDiscSteps) discStep = -1;
        }

        // ── State publish every PUBLISH_INTERVAL ──────────────────────────────
        if (haClient.isConnected() && millis() - lastPublish >= PUBLISH_INTERVAL) {
            lastPublish = millis();
            SensorData sd;
            if (xQueuePeek(sensorQueue, &sd, 0) == pdTRUE) {
                JsonDocument doc;
                // CP
                doc["cpHOA"]   = hoaIndexToString(sd.cpHoa);
                doc["cpOnSP"]  = sd.cpOnSP;
                doc["cpOffSP"] = sd.cpOffSP;
                doc["cpOnPV"]  = sd.cpOnPV;
                doc["cpOffPV"] = sd.cpOffPV;
                doc["cpSt"]    = sd.cpSt    ? "ON" : "OFF";
                // SA LED
                doc["saHOA"]     = hoaIndexToString(sd.saHoa);
                doc["saOnTime"]  = sd.saOnTime;
                doc["saOffTime"] = sd.saOffTime;
                doc["saSt"]      = sd.saSt    ? "ON" : "OFF";
                // GC LED
                doc["gcHOA"]     = hoaIndexToString(sd.gcHoa);
                doc["gcOnTime"]  = sd.gcOnTime;
                doc["gcOffTime"] = sd.gcOffTime;
                doc["gcSt"]      = sd.gcSt    ? "ON" : "OFF";
                // HP
                doc["hpHOA"]     = hoaIndexToString(sd.hpHoa);
                doc["hpOnTime"]  = sd.hpOnTime;
                doc["hpOffTime"] = sd.hpOffTime;
                doc["hpSt"]      = sd.hpSt    ? "ON" : "OFF";
                // FAN
                doc["fanHOA"]  = hoaIndexToString(sd.fanHoa);
                doc["fanOnSP"] = sd.fanOnSP;
                doc["fanOffSP"]= sd.fanOffSP;
                doc["fanSt"]   = sd.fanSt   ? "ON" : "OFF";
                // Inlet valve + bin level
                doc["vySt"]    = sd.vySt    ? "ON" : "OFF";
                doc["lshhSt"]  = sd.lshhSt  ? "ON" : "OFF";
                // Sensors
                doc["phVal"]   = sd.phVal;
                doc["ecVal"]   = sd.ecVal;
                doc["ttVal"]   = sd.ttVal;
                // RTC + heartbeat
                doc["rtcTime"] = sd.rtcTimeISO;
                doc["hbSt"]    = sd.hbSt    ? "ON" : "OFF";
                // Calibration timestamps
                {
                    char ts[26];
                    epochToISO(sd.phCalHigh,  ts, sizeof(ts)); doc["phCalHigh"] = ts;
                    epochToISO(sd.phCalMid,   ts, sizeof(ts)); doc["phCalMid"]  = ts;
                    epochToISO(sd.phCalLow,   ts, sizeof(ts)); doc["phCalLow"]  = ts;
                    epochToISO(sd.ecCalDry,   ts, sizeof(ts)); doc["ecCalDry"]  = ts;
                    epochToISO(sd.ecCalHigh,  ts, sizeof(ts)); doc["ecCalHigh"] = ts;
                    epochToISO(sd.ecCalLow,   ts, sizeof(ts)); doc["ecCalLow"]  = ts;
                }
                char json[1024];
                serializeJson(doc, json, sizeof(json));
                haClient.publish(mqttStateTopic, json);
                LOG_DEBUG("state:", json);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ─── Arduino setup (Core 1) ───────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    delay(500);
    LOG_INFO("=== Hydro Dual-Core ===");
    LOG_INFO("Reset reason:", (int)esp_reset_reason());
    LOG_INFO("setup core:", xPortGetCoreID());

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    if (isRTCConnected()) {
        setupRTC();
        char tbuf[20];
        formatTime(usMT.toLocal(now()), tbuf, sizeof(tbuf));
        LOG_INFO("RTC local time:", tbuf);
    }

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    LOG_INFO("WiFi connecting...");
    uint32_t wStart = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - wStart > 30000) { LOG_ERROR("WiFi timeout"); ESP.restart(); }
        delay(500);
    }
    LOG_INFO("WiFi IP:", WiFi.localIP());
    WiFi.setSleep(false);

    // ── DS18B20 ───────────────────────────────────────────────────────────────
    sensors.begin();
    sensors.setResolution(9);             // 9-bit: ~94ms conversion, 0.5°C res
    sensors.setWaitForConversion(false);
    s_tempConnected = sensors.getDeviceCount() > 0;

    // ── Atlas EZO sensors (I2C already up via Wire.begin) ────────────────────
    AT_001.setOnPollCallBack(onAtlasPhSample);
    AT_001.setPollingInterval(3000);
    AT_001.retrieveCompensatedTemperature();

    AT_002.setOnPollCallBack(onAtlasECSample);
    AT_002.setPollingInterval(2000);
    AT_002.retrieveCompensatedTemperature();

    s_atlasPhConnected = AT_001.isConnected();
    s_atlasEcConnected = AT_002.isConnected();
    LOG_INFO("Atlas pH:", s_atlasPhConnected,
             "Atlas EC:", s_atlasEcConnected,
             "DS18B20:", s_tempConnected);

    appPreferences.begin(APP_NAME, false);

    // ── Restore HOA states ────────────────────────────────────────────────────
    s_cpHoa  = (int8_t)appPreferences.getUShort(nutrientPumpHOAState,          HOA_OFF);
    s_saHoa  = (int8_t)appPreferences.getUShort(seedingAreaLEDHOAState,        HOA_OFF);
    s_gcHoa  = (int8_t)appPreferences.getUShort(growRoomLEDHOAState,           HOA_OFF);
    s_hpHoa  = (int8_t)appPreferences.getUShort(seedingAreaHeatingPadHOAState, HOA_OFF);
    s_fanHoa = (int8_t)appPreferences.getUShort(growRoomfanHOAState,           HOA_OFF);

    // ── Restore duration setpoints (CP, FAN) and schedule minutes (SA/GC/HP) ──
    PY_001.setActiveDuration(  appPreferences.getUShort(CIRCULATION_PUMP_ON_DURATION_KEY,  DEFAULT_CIRCULATION_PUMP_ON_DURATION));
    PY_001.setInactiveDuration(appPreferences.getUShort(CIRCULATION_PUMP_OFF_DURATION_KEY, DEFAULT_CIRCULATION_PUMP_OFF_DURATION));
    FY_001.setActiveDuration(  appPreferences.getUShort(FAN_ON_DURATION_KEY,  DEFAULT_FAN_ON_DURATION));
    FY_001.setInactiveDuration(appPreferences.getUShort(FAN_OFF_DURATION_KEY, DEFAULT_FAN_OFF_DURATION));
    s_saSchedule.onMins  = appPreferences.getUShort(SA_LED_ON_DURATION_KEY,  DEFAULT_SA_LED_ON_MINS);
    s_saSchedule.offMins = appPreferences.getUShort(SA_LED_OFF_DURATION_KEY, DEFAULT_SA_LED_OFF_MINS);
    s_gcSchedule.onMins  = appPreferences.getUShort(GC_LED_ON_DURATION_KEY,  DEFAULT_GC_LED_ON_MINS);
    s_gcSchedule.offMins = appPreferences.getUShort(GC_LED_OFF_DURATION_KEY, DEFAULT_GC_LED_OFF_MINS);
    s_hpSchedule.onMins  = appPreferences.getUShort(HP_ON_DURATION_KEY,      DEFAULT_HP_ON_MINS);
    s_hpSchedule.offMins = appPreferences.getUShort(HP_OFF_DURATION_KEY,     DEFAULT_HP_OFF_MINS);
    // ── Restore calibration timestamps ────────────────────────────────────────
    s_phCalHigh  = appPreferences.getUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
    s_phCalMid   = appPreferences.getUInt(PH_MID_CAL_EPOCH_KEY,  0);
    s_phCalLow   = appPreferences.getUInt(PH_LOW_CAL_EPOCH_KEY,  0);
    s_ecCalDry   = appPreferences.getUInt(EC_DRY_CAL_EPOCH_KEY,  0);
    s_ecCalHigh  = appPreferences.getUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
    s_ecCalLow   = appPreferences.getUInt(EC_LOW_CAL_EPOCH_KEY,  0);

    // ── Start timers (CP, FAN, heartbeat) and apply initial HOA ──────────────
    PY_001.start(DA_DiscreteOutputTmr::Continuous); on_Circulation_Pump_Process(s_cpHoa);
    on_SA_LED_Process(s_saHoa);
    on_GC_LED_Process(s_gcHoa);
    on_HP_Process(s_hpHoa);
    FY_001.start(DA_DiscreteOutputTmr::Continuous); on_FAN_Process(s_fanHoa);
    OY_001.start(DA_DiscreteOutputTmr::Continuous);

    // Inlet valve: purely sensor-driven — no HOA.
    // Edge callbacks fire in loop() context (Core 1) when HS_001 or LSHH_001 toggles.
    HS_001.setOnEdgeEvent([](bool, int) { updateInletValve(); });
    LSHH_001.setOnEdgeEvent([](bool, int) { updateInletValve(); });
    // Valve starts closed; first sensor edge in loop() sets the initial state.

    // ── Queues ────────────────────────────────────────────────────────────────
    sensorQueue  = xQueueCreate(1, sizeof(SensorData));
    commandQueue = xQueueCreate(8, sizeof(CommandData));

    // ── Command callbacks — push only to commandQueue; never touch DA objects ─
    haClient.setAvailability(mqttAvailTopic);

    // CP
    haClient.onCommand(mqttCpHoaCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_CP_HOA, (int32_t)hoaStringToIndex(p) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttCpOnDurCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_CP_ON_DUR, (int32_t)strtoul(p, nullptr, 10) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttCpOffDurCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_CP_OFF_DUR, (int32_t)strtoul(p, nullptr, 10) };
        xQueueSend(commandQueue, &c, 0);
    });
    // SA LED
    haClient.onCommand(mqttSaLEDHoaCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_SA_HOA, (int32_t)hoaStringToIndex(p) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttSaOnTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_SA_ON_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    haClient.onCommand(mqttSaOffTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_SA_OFF_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    // GC LED
    haClient.onCommand(mqttGcLEDHoaCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_GC_HOA, (int32_t)hoaStringToIndex(p) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttGcOnTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_GC_ON_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    haClient.onCommand(mqttGcOffTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_GC_OFF_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    // HP
    haClient.onCommand(mqttHpHoaCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_HP_HOA, (int32_t)hoaStringToIndex(p) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttHpOnTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_HP_ON_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    haClient.onCommand(mqttHpOffTimeCmd, [](const char* p, uint16_t) {
        int h = 0, m = 0, s = 0;
        if (sscanf(p, "%d:%d:%d", &h, &m, &s) >= 2) {
            CommandData c{ CMD_HP_OFF_TIME, (int32_t)(h * 60 + m) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    // FAN
    haClient.onCommand(mqttFanHoaCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_FAN_HOA, (int32_t)hoaStringToIndex(p) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttFanOnDurCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_FAN_ON_DUR, (int32_t)strtoul(p, nullptr, 10) };
        xQueueSend(commandQueue, &c, 0);
    });
    haClient.onCommand(mqttFanOffDurCmd, [](const char* p, uint16_t) {
        CommandData c{ CMD_FAN_OFF_DUR, (int32_t)strtoul(p, nullptr, 10) };
        xQueueSend(commandQueue, &c, 0);
    });
    // RTC
    haClient.onCommand(mqttRtcTimeCmd, [](const char* p, uint16_t) {
        // HA sends UTC ISO 8601: "YYYY-MM-DDTHH:MM:SS+00:00"
        int yr, mo, dy, hr, mi, se;
        if (sscanf(p, "%d-%d-%dT%d:%d:%d", &yr, &mo, &dy, &hr, &mi, &se) == 6) {
            tmElements_t tm;
            tm.Year   = CalendarYrToTm(yr);
            tm.Month  = (uint8_t)mo;
            tm.Day    = (uint8_t)dy;
            tm.Hour   = (uint8_t)hr;
            tm.Minute = (uint8_t)mi;
            tm.Second = (uint8_t)se;
            CommandData c{ CMD_RTC_TIME, (int32_t)makeTime(tm) };
            xQueueSend(commandQueue, &c, 0);
        }
    });
    // pH Calibration
    haClient.onCommand(mqttPhCalCmd, [](const char* p, uint16_t) {
        int8_t mode = 0;
        if      (strcmp(p, "High")  == 0) mode = CALIBRATE_HIGH;
        else if (strcmp(p, "Mid")   == 0) mode = CALIBRATE_MID;
        else if (strcmp(p, "Low")   == 0) mode = CALIBRATE_LOW;
        else if (strcmp(p, "Clear") == 0) mode = CALIBRATE_CLEAR;
        if (mode) { CommandData c{ CMD_PH_CAL, (int32_t)mode }; xQueueSend(commandQueue, &c, 0); }
    });
    // EC Calibration
    haClient.onCommand(mqttEcCalCmd, [](const char* p, uint16_t) {
        int8_t mode = 0;
        if      (strcmp(p, "High")  == 0) mode = CALIBRATE_HIGH;
        else if (strcmp(p, "Dry")   == 0) mode = CALIBRATE_DRY;
        else if (strcmp(p, "Low")   == 0) mode = CALIBRATE_LOW;
        else if (strcmp(p, "Clear") == 0) mode = CALIBRATE_CLEAR;
        if (mode) { CommandData c{ CMD_EC_CAL, (int32_t)mode }; xQueueSend(commandQueue, &c, 0); }
    });

    // Single wildcard replaces 16 individual subscriptions in _onConnected().
    // 16 rapid outbox_enqueue/calloc calls inside the MQTT event callback corrupt
    // the TLSF free list in ESP-IDF debug builds (heap poisoning enabled).
    haClient.setCommandWildcard("aha/hydroponics/+/cmd");

    // ── Spawn MQTT task on Core 0 (WiFi core — eliminates cross-core heap contention)
    xTaskCreatePinnedToCore(mqttTask, "mqttTask",
                            8192, nullptr,
                            5,    nullptr,
                            0);   // Core 0

    LOG_INFO("setup complete, loop on core:", xPortGetCoreID());
}

// ─── Arduino loop (Core 1) ────────────────────────────────────────────────────

void loop() {
    // ── Drain commands from Core 0 and apply to hardware ─────────────────────
    CommandData cmd;
    while (xQueueReceive(commandQueue, &cmd, 0) == pdTRUE) {
        switch (cmd.type) {
        case CMD_CP_HOA:
            s_cpHoa = (int8_t)cmd.value;
            on_Circulation_Pump_Process(s_cpHoa);
            appPreferences.putUShort(nutrientPumpHOAState, (uint16_t)s_cpHoa);
            LOG_INFO("CP HOA →", hoaIndexToString(s_cpHoa));
            break;
        case CMD_CP_ON_DUR:
            PY_001.setActiveDuration((uint16_t)cmd.value);
            appPreferences.putUShort(CIRCULATION_PUMP_ON_DURATION_KEY, (uint16_t)cmd.value);
            LOG_INFO("CP on dur →", (int)cmd.value, "s");
            break;
        case CMD_CP_OFF_DUR:
            PY_001.setInactiveDuration((uint16_t)cmd.value);
            appPreferences.putUShort(CIRCULATION_PUMP_OFF_DURATION_KEY, (uint16_t)cmd.value);
            LOG_INFO("CP off dur →", (int)cmd.value, "s");
            break;
        case CMD_SA_HOA:
            s_saHoa = (int8_t)cmd.value;
            on_SA_LED_Process(s_saHoa);
            appPreferences.putUShort(seedingAreaLEDHOAState, (uint16_t)s_saHoa);
            LOG_INFO("SA HOA →", hoaIndexToString(s_saHoa));
            break;
        case CMD_SA_ON_TIME:
            s_saSchedule.onMins = (uint16_t)cmd.value;
            appPreferences.putUShort(SA_LED_ON_DURATION_KEY, s_saSchedule.onMins);
            if (s_saHoa == HOA_AUTO) doLightControl(XY_002, s_saSchedule);
            LOG_INFO("SA on time →", (int)cmd.value, "mins");
            break;
        case CMD_SA_OFF_TIME:
            s_saSchedule.offMins = (uint16_t)cmd.value;
            appPreferences.putUShort(SA_LED_OFF_DURATION_KEY, s_saSchedule.offMins);
            if (s_saHoa == HOA_AUTO) doLightControl(XY_002, s_saSchedule);
            LOG_INFO("SA off time →", (int)cmd.value, "mins");
            break;
        case CMD_GC_HOA:
            s_gcHoa = (int8_t)cmd.value;
            on_GC_LED_Process(s_gcHoa);
            appPreferences.putUShort(growRoomLEDHOAState, (uint16_t)s_gcHoa);
            LOG_INFO("GC HOA →", hoaIndexToString(s_gcHoa));
            break;
        case CMD_GC_ON_TIME:
            s_gcSchedule.onMins = (uint16_t)cmd.value;
            appPreferences.putUShort(GC_LED_ON_DURATION_KEY, s_gcSchedule.onMins);
            if (s_gcHoa == HOA_AUTO) doLightControl(XY_001, s_gcSchedule);
            LOG_INFO("GC on time →", (int)cmd.value, "mins");
            break;
        case CMD_GC_OFF_TIME:
            s_gcSchedule.offMins = (uint16_t)cmd.value;
            appPreferences.putUShort(GC_LED_OFF_DURATION_KEY, s_gcSchedule.offMins);
            if (s_gcHoa == HOA_AUTO) doLightControl(XY_001, s_gcSchedule);
            LOG_INFO("GC off time →", (int)cmd.value, "mins");
            break;
        case CMD_HP_HOA:
            s_hpHoa = (int8_t)cmd.value;
            on_HP_Process(s_hpHoa);
            appPreferences.putUShort(seedingAreaHeatingPadHOAState, (uint16_t)s_hpHoa);
            LOG_INFO("HP HOA →", hoaIndexToString(s_hpHoa));
            break;
        case CMD_HP_ON_TIME:
            s_hpSchedule.onMins = (uint16_t)cmd.value;
            appPreferences.putUShort(HP_ON_DURATION_KEY, s_hpSchedule.onMins);
            if (s_hpHoa == HOA_AUTO) doLightControl(DY_002, s_hpSchedule);
            LOG_INFO("HP on time →", (int)cmd.value, "mins");
            break;
        case CMD_HP_OFF_TIME:
            s_hpSchedule.offMins = (uint16_t)cmd.value;
            appPreferences.putUShort(HP_OFF_DURATION_KEY, s_hpSchedule.offMins);
            if (s_hpHoa == HOA_AUTO) doLightControl(DY_002, s_hpSchedule);
            LOG_INFO("HP off time →", (int)cmd.value, "mins");
            break;
        case CMD_FAN_HOA:
            s_fanHoa = (int8_t)cmd.value;
            on_FAN_Process(s_fanHoa);
            appPreferences.putUShort(growRoomfanHOAState, (uint16_t)s_fanHoa);
            LOG_INFO("FAN HOA →", hoaIndexToString(s_fanHoa));
            break;
        case CMD_FAN_ON_DUR:
            FY_001.setActiveDuration((uint16_t)cmd.value);
            appPreferences.putUShort(FAN_ON_DURATION_KEY, (uint16_t)cmd.value);
            LOG_INFO("FAN on dur →", (int)cmd.value, "s");
            break;
        case CMD_FAN_OFF_DUR:
            FY_001.setInactiveDuration((uint16_t)cmd.value);
            appPreferences.putUShort(FAN_OFF_DURATION_KEY, (uint16_t)cmd.value);
            LOG_INFO("FAN off dur →", (int)cmd.value, "s");
            break;
        case CMD_RTC_TIME: {
            time_t t = (time_t)cmd.value;
            RTC.set(t);
            setTime(t);
            char tbuf[20];
            formatTime(usMT.toLocal(t), tbuf, sizeof(tbuf));
            LOG_INFO("RTC set, local:", tbuf);
            break;
        }
        case CMD_PH_CAL:
            if (s_atlasPhConnected) {
                doPHCalibration((int8_t)cmd.value);
                s_phPending  = false;
                s_phActionMs = millis() + 2000;
                LOG_INFO("pH cal mode:", (int)cmd.value);
            }
            break;
        case CMD_EC_CAL:
            if (s_atlasEcConnected) {
                doECCalibration((int8_t)cmd.value);
                s_ecPending  = false;
                s_ecActionMs = millis() + 2000;
                LOG_INFO("EC cal mode:", (int)cmd.value);
            }
            break;
        }
    }

    // ── Poll discrete inputs — edge callbacks fire updateInletValve() ─────────
    HS_001.refresh();
    LSHH_001.refresh();

    // ── Atlas EZO sensors — direct send/receive, no isConnected() ping ───────
    // DA_Atlas::onRefresh() calls isConnected() (0-byte I2C write) before every
    // read, which the Atlas EZO firmware treats as a new command and resets the
    // pending 'r' result → always returns 254 (still processing). Bypassing
    // refresh() and driving sendCommand/receiveResponse directly avoids this.
    // s_phPending, s_phActionMs, s_ecPending, s_ecActionMs are file-scope so
    // calibration handlers can reset them after a calibration command.
    {
        uint32_t now_ms = millis();

        if (s_atlasPhConnected) {
            if (!s_phPending && now_ms >= s_phActionMs) {
                AT_001.sendCommand('r');
                s_phPending  = true;
                s_phActionMs = now_ms + 1000;   // read after 1s
            } else if (s_phPending && now_ms >= s_phActionMs) {
                char buf[48] = {};
                if (AT_001.receiveResponse(true, buf) == 1)
                    s_phVal = atof(buf);
                s_phPending  = false;
                s_phActionMs = now_ms + 2000;   // next poll in 2s
            }
        }

        if (s_atlasEcConnected) {
            if (!s_ecPending && now_ms >= s_ecActionMs) {
                AT_002.sendCommand('r');
                s_ecPending  = true;
                s_ecActionMs = now_ms + 2000;   // EZO-EC: up to ~1200ms spec; 2000 avoids int8_t 254 on first post-boot read
            } else if (s_ecPending && now_ms >= s_ecActionMs) {
                char buf[48] = {};
                if (AT_002.receiveResponse(true, buf) == 1) {
                    char* p = buf;
                    char* tok = strtok(p, ",");
                    if (tok) s_ecVal = atof(tok);
                }
                s_ecPending  = false;
                s_ecActionMs = now_ms + 2000;
            }
        }
    }

    // ── DS18B20 temperature (non-blocking double-buffer, 9-bit ~100ms conv) ──
    {
        static bool     s_convPending   = false;
        static uint32_t s_convRequestMs = 0;
        if (s_tempConnected) {
            if (s_convPending) {
                if (millis() - s_convRequestMs >= 100) {
                    float tmp = sensors.getTempCByIndex(0);
                    if (tmp != DEVICE_DISCONNECTED_C) s_ttVal = tmp;
                    s_convPending = false;
                }
            } else {
                sensors.requestTemperatures();
                s_convRequestMs = millis();
                s_convPending = true;
            }
        }
    }

    // ── Periodic light/heat schedule check ───────────────────────────────────
    static uint32_t lastLightCheck = 0;
    if (millis() - lastLightCheck >= 10000) {
        lastLightCheck = millis();
        if (s_saHoa == HOA_AUTO) doLightControl(XY_002, s_saSchedule);
        if (s_gcHoa == HOA_AUTO) doLightControl(XY_001, s_gcSchedule);
        if (s_hpHoa == HOA_AUTO) doLightControl(DY_002, s_hpSchedule);
    }

    // ── Refresh DA hardware ────────────────────────────────────────────────────
    PY_001.refresh();
    FY_001.refresh();
    OY_001.refresh();

    // ── Build sensor snapshot and push to Core 0 ──────────────────────────────
    SensorData sd;
    sd.cpHoa   = s_cpHoa;
    sd.cpSt    = PY_001.isActive();
    sd.cpOnPV  = (uint16_t)(PY_001.getCurrentActiveDuration()   / 1000);
    sd.cpOffPV = (uint16_t)(PY_001.getCurrentInactiveDuration() / 1000);
    sd.cpOnSP  = (uint16_t)(PY_001.getActiveDuration()          / 1000);
    sd.cpOffSP = (uint16_t)(PY_001.getInActiveDuration()        / 1000);

    sd.saHoa   = s_saHoa;
    sd.saSt    = XY_002.isActive();
    minsToTimeStr(s_saSchedule.onMins,  sd.saOnTime);
    minsToTimeStr(s_saSchedule.offMins, sd.saOffTime);

    sd.gcHoa   = s_gcHoa;
    sd.gcSt    = XY_001.isActive();
    minsToTimeStr(s_gcSchedule.onMins,  sd.gcOnTime);
    minsToTimeStr(s_gcSchedule.offMins, sd.gcOffTime);

    sd.hpHoa   = s_hpHoa;
    sd.hpSt    = DY_002.isActive();
    minsToTimeStr(s_hpSchedule.onMins,  sd.hpOnTime);
    minsToTimeStr(s_hpSchedule.offMins, sd.hpOffTime);

    sd.fanHoa   = s_fanHoa;
    sd.fanSt    = FY_001.isActive();
    sd.fanOnSP  = (uint16_t)(FY_001.getActiveDuration()   / 1000);
    sd.fanOffSP = (uint16_t)(FY_001.getInActiveDuration() / 1000);

    sd.vySt   = VY_001A.isActive();
    sd.lshhSt = (LSHH_001.getSample() == LOW);  // LOW = bin at or above hi-hi
    sd.phVal  = s_phVal;
    sd.ecVal  = s_ecVal;
    sd.ttVal  = s_ttVal;

    sd.hbSt = OY_001.isActive();
    sd.phCalHigh = s_phCalHigh; sd.phCalMid = s_phCalMid; sd.phCalLow = s_phCalLow;
    sd.ecCalDry  = s_ecCalDry;  sd.ecCalHigh = s_ecCalHigh; sd.ecCalLow = s_ecCalLow;
    {
        tmElements_t tm;
        breakTime(now(), tm);
        snprintf(sd.rtcTimeISO, sizeof(sd.rtcTimeISO),
                 "%04d-%02d-%02dT%02d:%02d:%02d+00:00",
                 tmYearToCalendar(tm.Year), (int)tm.Month,  (int)tm.Day,
                 (int)tm.Hour,             (int)tm.Minute, (int)tm.Second);
    }
    xQueueOverwrite(sensorQueue, &sd);

    delay(10);
}
