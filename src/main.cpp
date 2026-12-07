#include <Arduino.h>
#include <esp_system.h>

/**
 *  @file   main.cpp
 *  @author  peter c
 *  @date    2018Mar6
 *  @version 1.0.0
 *
 *
 *  @section DESCRIPTION
 *   2025Sep15 = Converted to home assistant integration
 *   2026Jan25 = converted to ESP32-S3
 *
 */

#include <time.h>
#include <TimeLib.h>
#include <Timezone.h> // https://github.com/JChristensen/Timezone
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>      // for RTC
#include <DS3232RTC.h> // http://github.com/JChristensen/DS3232RTC
#include <WiFi.h>
#include <WiFiManager.h>

#include <Preferences.h> // for EEPROM emulation

#include <Streaming.h>
#include <Adafruit_Sensor.h>

#include <ArduinoJson.h>

#include <DebugLog.h>

#include <ArduinoHA.h>

#include <DA_DiscreteInput.h>
#include <DA_DiscreteOutput.h>
#include <DA_DiscreteOutputTmr.h>
#include <DA_AtlasPH.h>
#include <DA_AtlasEC.h>
#include <DA_NonBlockingDelay.h>

#include "hydroponics.h"
#include "DA_HASelect.h"
#include "secrets.h"

Preferences appPreferences;
Stream *debugOutputStream = NULL;

// Forward declarations
bool isRTCConnected();
void setupRTC();
bool isAppConfigured();
void loadConfig();
void initAppDefaults();
time_t alarmTimeToUTC(time_t localAlarmTime);
time_t eventTimeToLocal(time_t utcAlarmTime);
void onButtonCommand(HAButton *sender);
void on_InletValve_Process(bool state, HASwitch *sender);
void on_Circulation_Pump_Process(int8_t state);
void on_HeatingPad_Process(int8_t state);
void on_Fan_Process(int8_t state);
void on_GrowingChamberLED_Process(int8_t state);
void on_SeedingAreaLED_Process(int8_t state);
void onHOACommand(int8_t, HASelect *);
void onCirculationPumpDurationCommand(HANumeric value, HANumber *sender);
void onFanDurationCommand(HANumeric value, HANumber *sender);
void onGrowingChamberLEDTimeCommand(HANumeric value, HANumber *sender);
void onSeedingAreaLEDTimeCommand(HANumeric value, HANumber *sender);
void onSeedingAreaPadTimeCommand(HANumeric value, HANumber *sender);
void doGrowingChamberLightsOn();
void doGrowingChamberLightsOff();
void doSeedingAreaLightsOn();
void doSeedingAreaLightsOff();
void doHeatingPadOn();
void doHeatingPadOff();
void setCirculationPumpOnDuration(uint32_t aDuration);
void setCirculationPumpOffDuration(uint32_t aDuration);
void setFanOnDuration(uint32_t aDuration);
void setFanOffDuration(uint32_t aDuration);
void setGrowingChamberLightsOnTime(uint32_t anEpoch);
void setGrowingChamberLightsOffTime(uint32_t anEpoch);
void setSeedingAreaLightsOnTime(uint32_t anEpoch);
void setSeedingAreaLightsOffTime(uint32_t anEpoch);
void setHeatingPadOnTime(uint32_t anEpoch);
void setHeatingPadOffTime(uint32_t anEpoch);
void doPHCalibration(int8_t mode);
void doECCalibration(int8_t mode);
void setBoardTime(HANumeric number, HANumber *sender);

// State variables
IO_TYPE currentIOType = i2c_ph;
bool rtcConnected = false;
bool atlasPhConnected = false;
bool atlasEcConnected = false;
bool tempSensorConnected = false;
float TT_001T = 0.0f;

// --- Layer 1: DA global objects ---

const uint32_t POLL_CYCLE_MS = 2 * 1000;
const uint32_t TEMPERATURE_COMPENSATE_CYCLE = 60 * 60 * 1000L;

void do_ONP_SPoll();
void doOnTemperatureCompensate();
void onIdle();
void publishNextState();

DA_DiscreteOutput XY_002(XY_002_PIN, HIGH);
DA_DiscreteOutput DY_001(DY_002_PIN, HIGH);
DA_DiscreteOutput XY_001(XY_001_PIN, HIGH);
DA_DiscreteOutputTmr OY_001(OY_001_PIN, HIGH, DEFAULT_HEARTBEAT_DURATION, DEFAULT_HEARTBEAT_DURATION);
DA_DiscreteOutputTmr PY_001(PY_001_PIN, HIGH, DEFAULT_CIRCULATION_PUMP_ON_DURATION, DEFAULT_CIRCULATION_PUMP_OFF_DURATION);
DA_DiscreteOutputTmr FY_001(FY_001_PIN, HIGH, DEFAULT_FAN_ON_DURATION, DEFAULT_FAN_OFF_DURATION);
DA_DiscreteOutput VY_001A(VY_001A_PIN, HIGH);

DA_DiscreteInput LSHH_001(LSHH_001_PIN, DA_DiscreteInput::ToggleDetect, true);
DA_DiscreteInput HS_001B(HS_001B_PIN, DA_DiscreteInput::ToggleDetect, true);

struct _onOffControlEntry { time_t onEpoch; time_t offEpoch; void (*onEventOn)(); void (*onEventOff)(); };
typedef _onOffControlEntry OnOffControlEntry;
OnOffControlEntry growingChamberLights;
OnOffControlEntry seedingAreaLights;
OnOffControlEntry heatingPad;

DA_NonBlockingDelay KI_001(POLL_CYCLE_MS, do_ONP_SPoll);
DA_NonBlockingDelay KI_003(TEMPERATURE_COMPENSATE_CYCLE, doOnTemperatureCompensate);
DA_NonBlockingDelay idlTmr(PUBLISH_INTERVAL, onIdle);

// Armed to 0 by onIdle(); loop() advances one state publish per iteration.
static int8_t s_publishIdx = -1;

#ifdef ENABLE_I2C_SENSORS
DA_AtlasPH AT_001(PH_DEFAULT_I2C_ADDRESS);
DA_AtlasEC AT_002(EC_DEFAULT_I2C_ADDRESS);
#endif

#ifdef ENABLE_ONEWIRE
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);
#endif

// --- end Layer 1 ---

// Home Assistant integration

HADevice device(defaultMAC, sizeof(defaultMAC));
WiFiClient wifiClient;
HAMqtt mqttClient(wifiClient, device, 40);

HAButton deviceResetDefaults(RESET_TO_DEFAULTS_KEY);

#ifdef ENABLE_INLET_VALVE_HA
HASwitch inletValve(INLET_VALVE_KEY);
#endif

// --- Layer 2: HA entity declarations ---

HASensorNumber phSensor("ph", HASensorNumber::PrecisionP1);
HASensorNumber ecSensor("ec", HASensorNumber::PrecisionP1);
HASensorNumber nutrientTempSensor("nutrientTemp", HASensorNumber::PrecisionP1);

#ifdef ENABLE_STATUS_HA
HABinarySensor fanStatus("fanStatus");
HABinarySensor circulationPumpStatus("circulationPumpStatus");
HABinarySensor heatingPadStatus("heatingPadStatus");
HABinarySensor growingChamberLEDStatus("growingChamberLEDStatus");
HABinarySensor seedingAreaLEDStatus("seedingAreaLEDStatus");
HABinarySensor heartBeatStatus("heartBeatStatus");
#ifdef ENABLE_INLET_VALVE_HA
HABinarySensor inletValveStatus("inletValveStatus");
#endif
HABinarySensor binLevelHigh("binLevelHigh");
#endif // ENABLE_STATUS_HA

#ifdef ENABLE_HOA_HA
DA_HASelect circulationPumpHOA(nutrientPumpHOAState, &appPreferences);
DA_HASelect seedingAreaLEDHOA(seedingAreaLEDHOAState, &appPreferences);
DA_HASelect growingChamberLEDHOA(growRoomLEDHOAState, &appPreferences);
DA_HASelect heatingPadHOA(seedingAreaHeatingPadHOAState, &appPreferences);
DA_HASelect fanHOA(growRoomfanHOAState, &appPreferences);
#endif

#ifdef ENABLE_CAL_SEL
HASelect phCalSel("phCalSel");
HASelect ecCalSel("ecCalSel");
#endif

#ifdef ENABLE_NUMBER_HA
HANumber circulationPumpOnDuration("circulationPumpOnDuration", HASensorNumber::PrecisionP0);
HANumber circulationPumpOffDuration("circulationPumpOffDuration", HASensorNumber::PrecisionP0);
HANumber fanOnDuration("fanOnDuration", HASensorNumber::PrecisionP0);
HANumber fanOffDuration("fanOffDuration", HASensorNumber::PrecisionP0);
HASensorNumber circulationPumpOnDurationPV("circulationPumpOnDurationPV", HASensorNumber::PrecisionP0);
HASensorNumber circulationPumpOffDurationPV("circulationPumpOffDurationPV", HASensorNumber::PrecisionP0);
HASensorNumber fanOnDurationPV("fanOnDurationPV", HASensorNumber::PrecisionP0);
HASensorNumber fanOffDurationPV("fanOffDurationPV", HASensorNumber::PrecisionP0);
HANumber growingChamberLEDOnTime("growingChamberLEDOnTime", HASensorNumber::PrecisionP0);
HANumber growingChamberLEDOffTime("growingChamberLEDOffTime", HASensorNumber::PrecisionP0);
HANumber seedingAreaLEDOnTime("seedingAreaLEDOnTime", HASensorNumber::PrecisionP0);
HANumber seedingAreaLEDOffTime("seedingAreaLEDOffTime", HASensorNumber::PrecisionP0);
HANumber seedingAreaPadOnTime("seedingAreaPadOnTime", HASensorNumber::PrecisionP0);
HANumber seedingAreaPadOffTime("seedingAreaPadOffTime", HASensorNumber::PrecisionP0);
HANumber rtcTime("rtcTime", HASensorNumber::PrecisionP0);
#endif

// --- end Layer 2 ---

DS3232RTC RTC;

TimeChangeRule usMDT = {"MDT", Second, dowSunday, Mar, 12, -360};
TimeChangeRule usMST = {"MST", First, dowSunday, Nov, 5, -420};
Timezone usMT(usMDT, usMST);

// --- helper functions ---

bool isAppConfigured()
{
  return appPreferences.getBool(appConfigured, false);
}

time_t alarmTimeToUTC(time_t localAlarmTime)
{
  return localAlarmTime;
}

time_t eventTimeToLocal(time_t utcAlarmTime)
{
  TimeChangeRule *tcr;
  return usMT.toLocal(utcAlarmTime, &tcr);
}

void loadConfig()
{
  LOG_DEBUG("loadConfig");
  growingChamberLights.offEpoch = (time_t)appPreferences.getUInt(GROWING_CHAMBER_OFF_TIME_KEY, DEFAULT_LIGHTS_OFF_ALARM_TIME);
  growingChamberLights.onEventOff = doGrowingChamberLightsOff;
  growingChamberLights.onEpoch = (time_t)appPreferences.getUInt(GROWING_CHAMBER_ON_TIME_KEY, DEFAULT_LIGHTS_ON_ALARM_TIME);
  growingChamberLights.onEventOn = doGrowingChamberLightsOn;

  seedingAreaLights.offEpoch = (time_t)appPreferences.getUInt(SEEDING_AREA_OFF_TIME_KEY, DEFAULT_LIGHTS_OFF_ALARM_TIME);
  seedingAreaLights.onEventOff = doSeedingAreaLightsOff;
  seedingAreaLights.onEpoch = (time_t)appPreferences.getUInt(SEEDING_AREA_ON_TIME_KEY, DEFAULT_LIGHTS_ON_ALARM_TIME);
  seedingAreaLights.onEventOn = doSeedingAreaLightsOn;

  heatingPad.offEpoch = (time_t)appPreferences.getUInt(HEATING_PAD_OFF_TIME_KEY, DEFAULT_HEATING_PAD_OFF_TIME);
  heatingPad.onEventOff = doHeatingPadOff;
  heatingPad.onEpoch = (time_t)appPreferences.getUInt(HEATING_PAD_ON_TIME_KEY, DEFAULT_HEATING_PAD_ON_TIME);
  heatingPad.onEventOn = doHeatingPadOn;

  PY_001.setActiveDuration(appPreferences.getUShort(CIRCULATION_PUMP_ON_DURATION_KEY, DEFAULT_CIRCULATION_PUMP_ON_DURATION));
  PY_001.setInactiveDuration(appPreferences.getUShort(CIRCULATION_PUMP_OFF_DURATION_KEY, DEFAULT_CIRCULATION_PUMP_OFF_DURATION));

  FY_001.setActiveDuration(appPreferences.getUShort(FAN_ON_DURATION_KEY, DEFAULT_FAN_ON_DURATION));
  FY_001.setInactiveDuration(appPreferences.getUShort(FAN_OFF_DURATION_KEY, DEFAULT_FAN_OFF_DURATION));
}

void doGrowingChamberLightsOn()  { XY_001.activate(); }
void doGrowingChamberLightsOff() { XY_001.reset(); }
void doSeedingAreaLightsOn()     { XY_002.activate(); }
void doSeedingAreaLightsOff()    { XY_002.reset(); }
void doHeatingPadOn()            { DY_001.activate(); }
void doHeatingPadOff()           { DY_001.reset(); }

void initAppDefaults()
{
  time_t epoch = alarmTimeToUTC(DEFAULT_LIGHTS_ON_ALARM_TIME);
  appPreferences.putUInt(GROWING_CHAMBER_ON_TIME_KEY, (uint32_t)epoch);
  appPreferences.putUInt(SEEDING_AREA_ON_TIME_KEY, (uint32_t)epoch);

  epoch = alarmTimeToUTC(DEFAULT_LIGHTS_OFF_ALARM_TIME);
  appPreferences.putUInt(GROWING_CHAMBER_OFF_TIME_KEY, (uint32_t)epoch);
  appPreferences.putUInt(SEEDING_AREA_OFF_TIME_KEY, (uint32_t)epoch);

  epoch = alarmTimeToUTC(DEFAULT_HEATING_PAD_ON_TIME);
  appPreferences.putUInt(HEATING_PAD_ON_TIME_KEY, (uint32_t)epoch);

  epoch = alarmTimeToUTC(DEFAULT_HEATING_PAD_OFF_TIME);
  appPreferences.putUInt(HEATING_PAD_OFF_TIME_KEY, (uint32_t)epoch);

  appPreferences.putUShort(CIRCULATION_PUMP_ON_DURATION_KEY, DEFAULT_CIRCULATION_PUMP_ON_DURATION);
  appPreferences.putUShort(CIRCULATION_PUMP_OFF_DURATION_KEY, DEFAULT_CIRCULATION_PUMP_OFF_DURATION);
  appPreferences.putUShort(FAN_ON_DURATION_KEY, DEFAULT_FAN_ON_DURATION);
  appPreferences.putUShort(FAN_OFF_DURATION_KEY, DEFAULT_FAN_OFF_DURATION);

  appPreferences.putUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(PH_MID_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(PH_LOW_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(EC_DRY_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(EC_LOW_CAL_EPOCH_KEY, 0);

  appPreferences.putBool(appConfigured, true);

#ifdef ENABLE_HOA_HA
  circulationPumpHOA.persist(HOA_OFF);
  circulationPumpHOA.load();
#endif
  on_Circulation_Pump_Process(HOA_OFF);

#ifdef ENABLE_HOA_HA
  seedingAreaLEDHOA.persist(HOA_OFF);
  seedingAreaLEDHOA.load();
#endif
  on_SeedingAreaLED_Process(HOA_OFF);

#ifdef ENABLE_HOA_HA
  growingChamberLEDHOA.persist(HOA_OFF);
  growingChamberLEDHOA.load();
#endif
  on_GrowingChamberLED_Process(HOA_OFF);

#ifdef ENABLE_HOA_HA
  heatingPadHOA.persist(HOA_OFF);
  heatingPadHOA.load();
#endif
  on_HeatingPad_Process(HOA_OFF);

#ifdef ENABLE_HOA_HA
  fanHOA.persist(HOA_OFF);
  fanHOA.load();
#endif
  on_Fan_Process(HOA_OFF);
}

void sendCustomMQTTMessage(const char *aTopic, const char *aMessage)
{
  if (mqttClient.getState() != MQTT_CONNECTED)
    return;

  JsonDocument doc;
  doc["phCalHigh"] = appPreferences.getUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
  doc["phCalMid"]  = appPreferences.getUInt(PH_MID_CAL_EPOCH_KEY, 0);
  doc["phCalLow"]  = appPreferences.getUInt(PH_LOW_CAL_EPOCH_KEY, 0);
  doc["ecCalDry"]  = appPreferences.getUInt(EC_DRY_CAL_EPOCH_KEY, 0);
  doc["ecCalHigh"] = appPreferences.getUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
  doc["ecCalLow"]  = appPreferences.getUInt(EC_LOW_CAL_EPOCH_KEY, 0);
  doc["RTCNow"]    = now();
  doc["RCTStatus"] = timeStatus();

  char payload[256];
  serializeJson(doc, payload, sizeof(payload));
  mqttClient.publish(aTopic, payload, true);
}

void onMQTTMessage(const char *topic, const uint8_t *payload, uint16_t length)
{
  if (strcmp(topic, customCmdTopic) == 0)
  {
    LOG_DEBUG("TOPIC", topic);
    char payloadStr[4];
    if (length >= sizeof(payloadStr))
    {
      LOG_DEBUG("Payload too long");
      return;
    }
    memcpy(payloadStr, payload, length);
    payloadStr[length] = '\0';
    int value = atoi(payloadStr);
    if (value == 0)
      LOG_DEBUG("onMQTTMessage: ph_high command received");
  }
}

void onMQTTConnected()
{
  LOG_INFO("MQTT connected");
  mqttClient.subscribe(customCmdTopic);
}

void on_InletValve_Process(bool state, HASwitch *sender)
{
  (void)sender;
  if (state == HIGH && LSHH_001.getSample() == HIGH)
    VY_001A.activate();
  else
    VY_001A.reset();
}

void on_HS001B_Process(bool state, int aPin)
{
  LOG_DEBUG("on_HS001B_Process", state, aPin);
}

void on_Circulation_Pump_Process(int8_t state)
{
  switch (state)
  {
  case HOA_HAND:
    PY_001.pauseTimer();
    PY_001.disable();
    PY_001.forceActive();
    break;
  case HOA_OFF:
    PY_001.pauseTimer();
    PY_001.disable();
    break;
  case HOA_AUTO:
    PY_001.enable();
    PY_001.resumeTimer();
    break;
  default:
    break;
  }
}

void on_HeatingPad_Process(int8_t state)
{
  switch (state)
  {
  case HOA_HAND:
    DY_001.disable();
    DY_001.forceActive();
    break;
  case HOA_OFF:
    DY_001.disable();
    break;
  case HOA_AUTO:
    DY_001.enable();
    break;
  default:
    break;
  }
}

void on_Fan_Process(int8_t state)
{
  switch (state)
  {
  case HOA_HAND:
    FY_001.pauseTimer();
    FY_001.disable();
    FY_001.forceActive();
    break;
  case HOA_OFF:
    FY_001.pauseTimer();
    FY_001.disable();
    break;
  case HOA_AUTO:
    FY_001.enable();
    FY_001.resumeTimer();
    break;
  default:
    break;
  }
}

void on_GrowingChamberLED_Process(int8_t state)
{
  switch (state)
  {
  case HOA_HAND:
    XY_001.disable();
    XY_001.forceActive();
    break;
  case HOA_OFF:
    XY_001.disable();
    break;
  case HOA_AUTO:
    XY_001.enable();
    break;
  default:
    break;
  }
}

void on_SeedingAreaLED_Process(int8_t state)
{
  switch (state)
  {
  case HOA_HAND:
    XY_002.disable();
    XY_002.forceActive();
    break;
  case HOA_OFF:
    XY_002.disable();
    break;
  case HOA_AUTO:
    XY_002.enable();
    break;
  default:
    break;
  }
}

void refreshDiscreteInputs()
{
  LSHH_001.refresh();
  HS_001B.refresh();
}

void refreshDiscreteOutputs()
{
  OY_001.refresh();
  PY_001.refresh();
  FY_001.refresh();
}

void setup()
{
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 3000)) { ; }
  delay(200);
  Serial.println(F("\n\nHome Hydroponics System Starting..."));
  Serial.flush();
#ifdef DBG_LOG
  debugOutputStream = &Serial;
#endif

  LOG_INFO("Reset reason:", (int)esp_reset_reason());

  Serial.print(F("[heap] after global ctors: "));
  Serial.println(heap_caps_check_integrity_all(true) ? F("OK") : F("CORRUPT"));
  Serial.flush();

  Serial.println(F("[diag] B: before WiFi.begin")); Serial.flush();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println(F("[diag] C: entering WiFi wait loop")); Serial.flush();
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(F(".")); Serial.flush();
  }
  LOG_INFO("WiFi connected");
  LOG_INFO("IP address:", WiFi.localIP());
  WiFi.setSleep(false);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  rtcConnected = isRTCConnected();
  if (rtcConnected)
    setupRTC();
  else
    Serial.println(F("[diag] RTC not found"));

  appPreferences.begin(APP_NAME, false);

  device.setName(APP_NAME);
  device.setSoftwareVersion(APPVERSION);
  device.setManufacturer(MANUFACTURER);
  device.setModel(MODEL);

  deviceResetDefaults.onCommand(onButtonCommand);
  deviceResetDefaults.setIcon("mdi:restore");
  deviceResetDefaults.setName("Reset to Defaults");

#ifdef ENABLE_INLET_VALVE_HA
  inletValve.onCommand(on_InletValve_Process);
  inletValve.setOptimistic(true);
  inletValve.setIcon("mdi:valve");
  inletValve.setName("Inlet Valve");
#endif

  phSensor.setIcon("mdi:ph");
  phSensor.setName("pH");
  phSensor.setUnitOfMeasurement("_");

  ecSensor.setIcon("mdi:inductor");
  ecSensor.setName("EC");
  ecSensor.setUnitOfMeasurement("uS/cm");

  nutrientTempSensor.setIcon("mdi:temperature-celsius");
  nutrientTempSensor.setName("Nutrient Temp");
  nutrientTempSensor.setUnitOfMeasurement("°C");

#ifdef ENABLE_STATUS_HA
  fanStatus.setIcon("mdi:fan");
  fanStatus.setName("Fan Status");

  circulationPumpStatus.setIcon("mdi:sprinkler-fire");
  circulationPumpStatus.setName("CP Status");

  heatingPadStatus.setIcon("mdi:radiator");
  heatingPadStatus.setName("Heating Pad Status");

  growingChamberLEDStatus.setIcon("mdi:led-variant-on");
  growingChamberLEDStatus.setName("GC LED Status");

  seedingAreaLEDStatus.setIcon("mdi:led-variant-on");
  seedingAreaLEDStatus.setName("SA LED Status");

  heartBeatStatus.setIcon("mdi:heart-pulse");
  heartBeatStatus.setName("Heart Beat");

  binLevelHigh.setIcon("mdi:waves-arrow-up");
  binLevelHigh.setName("Nutrient Bin Level High");

#ifdef ENABLE_INLET_VALVE_HA
  inletValveStatus.setIcon("mdi:valve-open");
  inletValveStatus.setName("Inlet Valve Status");
#endif
#endif // ENABLE_STATUS_HA

#ifdef ENABLE_HOA_HA
  circulationPumpHOA.setName("CP HOA");
  circulationPumpHOA.setIcon("mdi:chandelier");
  circulationPumpHOA.setOptions(hoaOptions);
  circulationPumpHOA.setOptimistic(true);
  circulationPumpHOA.onCommand(&onHOACommand);

  seedingAreaLEDHOA.setName("SA LED HOA");
  seedingAreaLEDHOA.setIcon("mdi:chandelier");
  seedingAreaLEDHOA.setOptions(hoaOptions);
  seedingAreaLEDHOA.setOptimistic(true);
  seedingAreaLEDHOA.onCommand(&onHOACommand);

  growingChamberLEDHOA.setName("GC LED HOA");
  growingChamberLEDHOA.setIcon("mdi:chandelier");
  growingChamberLEDHOA.setOptions(hoaOptions);
  growingChamberLEDHOA.setOptimistic(true);
  growingChamberLEDHOA.onCommand(&onHOACommand);

  heatingPadHOA.setName("HP HOA");
  heatingPadHOA.setIcon("mdi:chandelier");
  heatingPadHOA.setOptions(hoaOptions);
  heatingPadHOA.setOptimistic(true);
  heatingPadHOA.onCommand(&onHOACommand);

  fanHOA.setName("Fan HOA");
  fanHOA.setIcon("mdi:chandelier");
  fanHOA.setOptions(hoaOptions);
  fanHOA.setOptimistic(true);
  fanHOA.onCommand(&onHOACommand);
#endif

#ifdef ENABLE_CAL_SEL
  phCalSel.setName("pH Cal");
  phCalSel.setIcon("mdi:flask");
  phCalSel.setOptions(calOptions);
  phCalSel.onCommand(&onHOACommand);

  ecCalSel.setName("EC Calibration");
  ecCalSel.setIcon("mdi:flask");
  ecCalSel.setOptions(calOptions);
  ecCalSel.onCommand(&onHOACommand);
#endif

#ifdef ENABLE_NUMBER_HA
  circulationPumpOnDuration.setName("CP On SP");
  circulationPumpOnDuration.setIcon("mdi:timer-edit-outline");
  circulationPumpOnDuration.setUnitOfMeasurement("s");
  circulationPumpOnDuration.onCommand(&onCirculationPumpDurationCommand);
  circulationPumpOnDuration.setMax(60 * 60);
  circulationPumpOnDuration.setMin(10);

  circulationPumpOnDurationPV.setName("CP On PV");
  circulationPumpOnDurationPV.setIcon("mdi:timer-refresh-outline");
  circulationPumpOnDurationPV.setUnitOfMeasurement("s");

  circulationPumpOffDuration.setName("CP Off SP");
  circulationPumpOffDuration.setIcon("mdi:timer-edit-outline");
  circulationPumpOffDuration.setUnitOfMeasurement("s");
  circulationPumpOffDuration.onCommand(&onCirculationPumpDurationCommand);
  circulationPumpOffDuration.setMax(60 * 60);
  circulationPumpOffDuration.setMin(10);

  circulationPumpOffDurationPV.setName("CP Off PV");
  circulationPumpOffDurationPV.setIcon("mdi:timer-refresh-outline");
  circulationPumpOffDurationPV.setUnitOfMeasurement("s");

  fanOnDuration.setName("Fan On SP");
  fanOnDuration.setIcon("mdi:timer-edit-outline");
  fanOnDuration.setUnitOfMeasurement("s");
  fanOnDuration.onCommand(&onFanDurationCommand);
  fanOnDuration.setMax(60 * 60);
  fanOnDuration.setMin(10);

  fanOnDurationPV.setName("Fan On PV");
  fanOnDurationPV.setIcon("mdi:timer-refresh-outline");
  fanOnDurationPV.setUnitOfMeasurement("s");

  fanOffDuration.setName("Fan Off SP");
  fanOffDuration.setIcon("mdi:timer-edit-outline");
  fanOffDuration.setUnitOfMeasurement("s");
  fanOffDuration.onCommand(&onFanDurationCommand);
  fanOffDuration.setMax(60 * 60);
  fanOffDuration.setMin(10);

  fanOffDurationPV.setName("Fan Off PV");
  fanOffDurationPV.setIcon("mdi:timer-refresh-outline");
  fanOffDurationPV.setUnitOfMeasurement("s");

  growingChamberLEDOnTime.setName("GC LED On SP");
  growingChamberLEDOnTime.setIcon("mdi:clock-digital");
  growingChamberLEDOnTime.setUnitOfMeasurement("s");
  growingChamberLEDOnTime.onCommand(&onGrowingChamberLEDTimeCommand);
  growingChamberLEDOnTime.setMax(2147483647);
  growingChamberLEDOnTime.setMin(0);

  growingChamberLEDOffTime.setName("GC LED Off SP");
  growingChamberLEDOffTime.setIcon("mdi:clock-digital");
  growingChamberLEDOffTime.setUnitOfMeasurement("s");
  growingChamberLEDOffTime.onCommand(&onGrowingChamberLEDTimeCommand);
  growingChamberLEDOffTime.setMax(2147483647);
  growingChamberLEDOffTime.setMin(0);

  seedingAreaPadOnTime.setName("SA Pad On SP");
  seedingAreaPadOnTime.setIcon("mdi:clock-digital");
  seedingAreaPadOnTime.setUnitOfMeasurement("s");
  seedingAreaPadOnTime.onCommand(&onSeedingAreaPadTimeCommand);
  seedingAreaPadOnTime.setMax(2147483647);
  seedingAreaPadOnTime.setMin(0);

  seedingAreaPadOffTime.setName("SA Pad Off SP");
  seedingAreaPadOffTime.setIcon("mdi:clock-digital");
  seedingAreaPadOffTime.setUnitOfMeasurement("s");
  seedingAreaPadOffTime.onCommand(&onSeedingAreaPadTimeCommand);
  seedingAreaPadOffTime.setMax(2147483647);
  seedingAreaPadOffTime.setMin(0);

  seedingAreaLEDOnTime.setName("SA LED On SP");
  seedingAreaLEDOnTime.setIcon("mdi:clock-digital");
  seedingAreaLEDOnTime.setUnitOfMeasurement("s");
  seedingAreaLEDOnTime.onCommand(&onSeedingAreaLEDTimeCommand);
  seedingAreaLEDOnTime.setMax(2147483647);
  seedingAreaLEDOnTime.setMin(0);

  seedingAreaLEDOffTime.setName("SA LED Off SP");
  seedingAreaLEDOffTime.setIcon("mdi:clock-digital");
  seedingAreaLEDOffTime.setUnitOfMeasurement("s");
  seedingAreaLEDOffTime.onCommand(&onSeedingAreaLEDTimeCommand);
  seedingAreaLEDOffTime.setMax(2147483647);
  seedingAreaLEDOffTime.setMin(0);

  rtcTime.setName("RTC Time");
  rtcTime.setIcon("mdi:clock-outline");
  rtcTime.setUnitOfMeasurement("s");
  rtcTime.setMin(0);
  rtcTime.setMax(2147483647);
  rtcTime.onCommand(&setBoardTime);
#endif

  randomSeed(esp_random());
  delay(10); // yield to idle task mid-setup to feed TWDT

  HS_001B.setPollingInterval(500);
  LSHH_001.setDebounceTime(1000);
  LSHH_001.setPollingInterval(500);

#ifdef ENABLE_ONEWIRE
  sensors.begin();
  sensors.setWaitForConversion(false);
  tempSensorConnected = sensors.getDeviceCount() > 0;
#else
  LOG_INFO("BYPASS: OneWire/DallasTemperature init skipped");
  tempSensorConnected = false;
#endif

#ifdef ENABLE_I2C_SENSORS
  AT_001.setOnPollCallBack(onAtlasPhSample);
  AT_001.setPollingInterval(3000);
  AT_001.retrieveCompensatedTemperature();

  AT_002.setOnPollCallBack(onAtlasECSample);
  AT_002.setPollingInterval(2000);
  AT_002.retrieveCompensatedTemperature();

  atlasPhConnected = AT_001.isConnected();
  atlasEcConnected = AT_002.isConnected();
#else
  LOG_INFO("BYPASS: I2C sensor init (Atlas pH/EC) skipped");
  atlasPhConnected = false;
  atlasEcConnected = false;
#endif
  LOG_INFO("Atlas pH:", atlasPhConnected, "Atlas EC:", atlasEcConnected, "Temp sensor:", tempSensorConnected);

  mqttClient.onConnected(&onMQTTConnected);
  mqttClient.onMessage(onMQTTMessage);
  mqttClient.setBufferSize(1024);
  wifiClient.setTimeout(1000);

  if (isAppConfigured())
    loadConfig();
  else
  {
    initAppDefaults();
    loadConfig();
  }

#ifdef ENABLE_HOA_HA
  fanHOA.load();
  heatingPadHOA.load();
  growingChamberLEDHOA.load();
  seedingAreaLEDHOA.load();
  circulationPumpHOA.load();
#endif

  delay(10); // yield to idle task before process calls to feed TWDT

#ifdef ENABLE_HOA_HA
  on_GrowingChamberLED_Process(growingChamberLEDHOA.getCurrentState());
  on_SeedingAreaLED_Process(seedingAreaLEDHOA.getCurrentState());
  on_HeatingPad_Process(heatingPadHOA.getCurrentState());
#else
  on_GrowingChamberLED_Process(HOA_OFF);
  on_SeedingAreaLED_Process(HOA_OFF);
  on_HeatingPad_Process(HOA_OFF);
#endif

  FY_001.start(DA_DiscreteOutputTmr::Continuous);
#ifdef ENABLE_HOA_HA
  on_Fan_Process(fanHOA.getCurrentState());
#else
  on_Fan_Process(HOA_OFF);
#endif

  PY_001.start(DA_DiscreteOutputTmr::Continuous);
#ifdef ENABLE_HOA_HA
  on_Circulation_Pump_Process(circulationPumpHOA.getCurrentState());
#else
  on_Circulation_Pump_Process(HOA_OFF);
#endif

  OY_001.start(DA_DiscreteOutputTmr::Continuous);

  // Pre-seed entity states before MQTT connect. With force=false (default), setState/setValue
  // only publishes if the value changed. Seeding here means the first onIdle() sweep finds all
  // values already current and skips every publish — eliminating the first-cycle burst.
  nutrientTempSensor.setValue(TT_001T);
#ifdef ENABLE_I2C_SENSORS
  if (atlasPhConnected) phSensor.setValue(AT_001.getSample());
  if (atlasEcConnected) ecSensor.setValue(AT_002.getSample());
#endif
#ifdef ENABLE_STATUS_HA
  circulationPumpStatus.setState(PY_001.isActive());
  fanStatus.setState(FY_001.isActive());
  heatingPadStatus.setState(DY_001.isActive());
  growingChamberLEDStatus.setState(XY_001.isActive());
  seedingAreaLEDStatus.setState(XY_002.isActive());
  heartBeatStatus.setState(OY_001.isActive());
  binLevelHigh.setState(LSHH_001.getSample() == LOW);
#ifdef ENABLE_INLET_VALVE_HA
  inletValveStatus.setState(VY_001A.isActive());
#endif
#endif // ENABLE_STATUS_HA

  LOG_INFO("setup: mqttClient.begin millis:", millis());
  mqttClient.begin(defaultMQTT);
  delay(1000);
  LOG_INFO("setup done millis:", millis());
}


void loop()
{
  if (WiFi.status() != WL_CONNECTED)
  {
    LOG_WARN("WiFi lost, reconnecting...");
    WiFi.reconnect();
    delay(500);
    return;
  }

  // One-time TCP warmup: primes WiFi ROM socket init before first mqttClient.loop()
  static bool wifiTcpWarmedUp = false;
  static WiFiClient warmupClient;
  if (!wifiTcpWarmedUp) {
    wifiTcpWarmedUp = true;
    warmupClient.setTimeout(1000);
    warmupClient.connect(defaultMQTT, 1883);
    warmupClient.available();
    wifiClient.connect(defaultMQTT, 1883);
    wifiClient.available();
    LOG_INFO("TCP warmup done millis:", millis());
  }

  // 10 Hz MQTT: gives Core 0 (WiFi/lwIP) 90ms windows free of Core 1 heap contention
  static uint32_t lastMqttMs = 0;
  if (millis() - lastMqttMs >= 100) {
    lastMqttMs = millis();
    mqttClient.loop();
    if (s_publishIdx >= 0) publishNextState();
  }
  yield();

  refreshDiscreteInputs();
  refreshDiscreteOutputs();

  idlTmr.refresh();
  KI_001.refresh();
  KI_003.refresh();

  // diagnostic: live timestamp + heap, printed once per second
  static uint32_t lastPrintMs = 0;
  uint32_t now_ms = millis();
  if (now_ms - lastPrintMs >= 1000) {
    lastPrintMs = now_ms;
    time_t t = now(); // Time lib counter; RTC.get() (I2C) only called at 5-min sync intervals
    char buf[64];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d  heap=%lu min=%lu",
             year(t), month(t), day(t), hour(t), minute(t), second(t),
             (unsigned long)ESP.getFreeHeap(),
             (unsigned long)ESP.getMinFreeHeap());
    Serial.println(buf); Serial.flush();
  }

  delay(1); // reset Task Watchdog Timer (TWDT)
}


bool isRTCConnected()
{
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0)
  {
    LOG_DEBUG("RTC found");
    return true;
  }
  else
  {
    LOG_ERROR("RTC not found. Check wiring.");
    return false;
  }
}

SET_LOOP_TASK_STACK_SIZE(16 * 1024);

void setupRTC()
{
  RTC.begin();
  setSyncProvider([]() { return RTC.get(); });
  if (timeStatus() != timeSet)
  {
    LOG_ERROR("Unable to sync with the RTC");
    RTC.set(DEFAULT_TIME);
    setTime(DEFAULT_TIME);
  }
  else
  {
    LOG_DEBUG("RTC has set the system time");
  }
}

void onAtlasPhSample(IO_TYPE type, float value)
{
  currentIOType = i2c_ec;
}

void onAtlasECSample(IO_TYPE type, float value)
{
  currentIOType = i2c_ph;
}

bool isTimeForLightsOn(time_t currentEpoch, time_t offEpoch, time_t onEpoch)
{
  int curTimeInMins = hour(currentEpoch) * 60 + minute(currentEpoch);
  int offTimeInMins = hour(offEpoch) * 60 + minute(offEpoch);
  int onTimeInMins  = hour(onEpoch)  * 60 + minute(onEpoch);
  bool isOnEvent = false;

  if (offTimeInMins < onTimeInMins)
  {
    if (((curTimeInMins >= onTimeInMins) && (curTimeInMins >= offTimeInMins)) ||
        ((curTimeInMins <= onTimeInMins) && (curTimeInMins <= offTimeInMins)))
      isOnEvent = true;
  }
  else
  {
    if ((curTimeInMins >= onTimeInMins) && (curTimeInMins <= offTimeInMins))
      isOnEvent = true;
  }
  return isOnEvent;
}

void doLightControl(struct _onOffControlEntry *aEventControlEntry)
{
  if (isTimeForLightsOn(eventTimeToLocal(now()),
                        eventTimeToLocal(aEventControlEntry->offEpoch),
                        eventTimeToLocal(aEventControlEntry->onEpoch)))
    aEventControlEntry->onEventOn();
  else
    aEventControlEntry->onEventOff();
}

bool altenateProbe = false;

void doOnTemperatureCompensate() {}

void do_ONP_SPoll()
{
#ifdef ENABLE_HOA_HA
  if (growingChamberLEDHOA.getCurrentState() == HOA_AUTO)
    doLightControl(&growingChamberLights);

  if (seedingAreaLEDHOA.getCurrentState() == HOA_AUTO)
    doLightControl(&seedingAreaLights);

  if (heatingPadHOA.getCurrentState() == HOA_AUTO)
    doLightControl(&heatingPad);
#endif

#ifdef ENABLE_ONEWIRE
  if (tempSensorConnected)
  {
    static bool conversionPending = false;
    if (conversionPending)
    {
      float tmp = sensors.getTempCByIndex(0);
      if (tmp == DEVICE_DISCONNECTED_C)
        LOG_ERROR("Error: Could not read temperature data");
      else
      {
        TT_001T = tmp;
        LOG_DEBUG("Mixture Temp C:", TT_001T, "millis:", millis());
      }
      conversionPending = false;
    }
    sensors.requestTemperatures();
    conversionPending = true;
  }
#endif

#ifdef ENABLE_I2C_SENSORS
  if (currentIOType == i2c_ph)
  {
    if (atlasPhConnected)
      AT_001.refresh();
    else
      LOG_ERROR("Atlas pH sensor not found, skipping refresh");
  }
  else
  {
    if (atlasEcConnected)
      AT_002.refresh();
    else
      LOG_ERROR("Atlas EC sensor not found, skipping refresh");
  }
#endif
}

void onIdle()
{
  LOG_DEBUG("EC:", ecSensor.getCurrentValue().toFloat());
  LOG_DEBUG("pH:", phSensor.getCurrentValue().toFloat());
  LOG_DEBUG("nut temp:", TT_001T);
  LOG_INFO("Free heap:", ESP.getFreeHeap(), "Min:", ESP.getMinFreeHeap(), "Stack HWM:", uxTaskGetStackHighWaterMark(NULL));
  s_publishIdx = 0; // start sequential publish; loop() fires one per iteration
}

void publishNextState()
{
  if (!mqttClient.isConnected()) { s_publishIdx = -1; return; }
  switch (s_publishIdx)
  {
  case 0:
#if defined(SIM_SENSOR_DATA)
    ecSensor.setValue(random(1000) / 10.0f);
    nutrientTempSensor.setValue(random(200) / 10.0f);
    phSensor.setValue(random(100) / 10.0f);
#else
#ifdef ENABLE_I2C_SENSORS
    if (atlasPhConnected) phSensor.setValue(AT_001.getSample());
    if (atlasEcConnected) ecSensor.setValue(AT_002.getSample());
#endif
    nutrientTempSensor.setValue(TT_001T);
#endif
    break;
#ifdef ENABLE_STATUS_HA
  case 1: circulationPumpStatus.setState(PY_001.isActive());     break;
  case 2: fanStatus.setState(FY_001.isActive());                 break;
  case 3:
#ifdef ENABLE_INLET_VALVE_HA
    inletValveStatus.setState(VY_001A.isActive());
#endif
    break;
  case 4: heatingPadStatus.setState(DY_001.isActive());          break;
  case 5: growingChamberLEDStatus.setState(XY_001.isActive());   break;
  case 6: seedingAreaLEDStatus.setState(XY_002.isActive());      break;
  case 7: heartBeatStatus.setState(OY_001.isActive());           break;
  case 8: binLevelHigh.setState(LSHH_001.getSample() == LOW);    break;
#else
  case 1: case 2: case 3: case 4: case 5: case 6: case 7: case 8: break;
#endif // ENABLE_STATUS_HA
#ifdef ENABLE_NUMBER_HA
  case 9:  circulationPumpOnDuration.setState(HANumeric((uint16_t)(PY_001.getActiveDuration() / 1000), HASensorNumber::PrecisionP0));  break;
  case 10: circulationPumpOnDurationPV.setValue((uint16_t)(PY_001.getCurrentActiveDuration() / 1000));                                break;
  case 11: circulationPumpOffDuration.setState(HANumeric((uint16_t)(PY_001.getInActiveDuration() / 1000), HASensorNumber::PrecisionP0)); break;
  case 12: circulationPumpOffDurationPV.setValue((uint16_t)(PY_001.getCurrentInactiveDuration() / 1000));                             break;
  case 13: fanOnDuration.setState(HANumeric((uint16_t)(FY_001.getActiveDuration() / 1000), HASensorNumber::PrecisionP0));             break;
  case 14: fanOnDurationPV.setValue((uint16_t)(FY_001.getCurrentActiveDuration() / 1000));                                           break;
  case 15: fanOffDuration.setState(HANumeric((uint16_t)(FY_001.getInActiveDuration() / 1000), HASensorNumber::PrecisionP0));          break;
  case 16: fanOffDurationPV.setValue((uint16_t)(FY_001.getCurrentInactiveDuration() / 1000));                                        break;
  case 17: growingChamberLEDOnTime.setState(HANumeric((uint32_t)(growingChamberLights.onEpoch), HASensorNumber::PrecisionP0));        break;
  case 18: growingChamberLEDOffTime.setState(HANumeric((uint32_t)(growingChamberLights.offEpoch), HASensorNumber::PrecisionP0));      break;
  case 19: seedingAreaLEDOnTime.setState(HANumeric((uint32_t)(seedingAreaLights.onEpoch), HASensorNumber::PrecisionP0));              break;
  case 20: seedingAreaLEDOffTime.setState(HANumeric((uint32_t)(seedingAreaLights.offEpoch), HASensorNumber::PrecisionP0));            break;
  case 21: seedingAreaPadOnTime.setState(HANumeric((uint32_t)(heatingPad.onEpoch), HASensorNumber::PrecisionP0));                    break;
  case 22: seedingAreaPadOffTime.setState(HANumeric((uint32_t)(heatingPad.offEpoch), HASensorNumber::PrecisionP0));                  break;
  case 23: if (rtcConnected) rtcTime.setState(HANumeric((uint32_t)now(), HASensorNumber::PrecisionP0));                             break;
  case 24: sendCustomMQTTMessage(customStateTopic, NULL); break;
  default: s_publishIdx = -1; return;
#else
  case 9:  sendCustomMQTTMessage(customStateTopic, NULL); break;
  default: s_publishIdx = -1; return;
#endif
  }
  s_publishIdx++;
}

void onButtonCommand(HAButton *sender)
{
  if (sender == &deviceResetDefaults)
  {
    initAppDefaults();
    loadConfig();
  }
}

#if defined(ENABLE_HOA_HA) || defined(ENABLE_CAL_SEL)
void onHOACommand(int8_t index, HASelect *sender)
{
#ifdef ENABLE_HOA_HA
  if (sender == &circulationPumpHOA)
  {
    on_Circulation_Pump_Process(index);
    circulationPumpHOA.persist(index);
  }
  else if (sender == &seedingAreaLEDHOA)
  {
    on_SeedingAreaLED_Process(index);
    seedingAreaLEDHOA.persist(index);
  }
  else if (sender == &growingChamberLEDHOA)
  {
    on_GrowingChamberLED_Process(index);
    growingChamberLEDHOA.persist(index);
  }
  else if (sender == &heatingPadHOA)
  {
    on_HeatingPad_Process(index);
    heatingPadHOA.persist(index);
  }
  else if (sender == &fanHOA)
  {
    on_Fan_Process(index);
    fanHOA.persist(index);
  }
#ifdef ENABLE_CAL_SEL
  else if (sender == &phCalSel)
    doPHCalibration(index + 1);
  else if (sender == &ecCalSel)
    doECCalibration(index + 1);
#endif
#else
  if (sender == &phCalSel)
    doPHCalibration(index + 1);
  else if (sender == &ecCalSel)
    doECCalibration(index + 1);
#endif
}
#else
void onHOACommand(int8_t, HASelect *) {}
#endif

#ifdef ENABLE_NUMBER_HA
void onCirculationPumpDurationCommand(HANumeric number, HANumber *sender)
{
  if (sender == &circulationPumpOnDuration)
    setCirculationPumpOnDuration(number.toUInt32());
  else
    setCirculationPumpOffDuration(number.toUInt32());
}

void onFanDurationCommand(HANumeric number, HANumber *sender)
{
  if (sender == &fanOnDuration)
    setFanOnDuration(number.toUInt32());
  else
    setFanOffDuration(number.toUInt32());
}

void onGrowingChamberLEDTimeCommand(HANumeric number, HANumber *sender)
{
  if (sender == &growingChamberLEDOnTime)
    setGrowingChamberLightsOnTime(number.toUInt32());
  else
    setGrowingChamberLightsOffTime(number.toUInt32());
}

void onSeedingAreaLEDTimeCommand(HANumeric number, HANumber *sender)
{
  if (sender == &seedingAreaLEDOnTime)
    setSeedingAreaLightsOnTime(number.toUInt32());
  else
    setSeedingAreaLightsOffTime(number.toUInt32());
}

void onSeedingAreaPadTimeCommand(HANumeric number, HANumber *sender)
{
  if (sender == &seedingAreaPadOnTime)
    setHeatingPadOnTime(number.toUInt32());
  else
    setHeatingPadOffTime(number.toUInt32());
}
#else
void onCirculationPumpDurationCommand(HANumeric, HANumber *) {}
void onFanDurationCommand(HANumeric, HANumber *) {}
void onGrowingChamberLEDTimeCommand(HANumeric, HANumber *) {}
void onSeedingAreaLEDTimeCommand(HANumeric, HANumber *) {}
void onSeedingAreaPadTimeCommand(HANumeric, HANumber *) {}
#endif

void setCirculationPumpOnDuration(uint32_t aDuration)
{
  LOG_DEBUG("setCirculationPumpOnDuration:", aDuration);
  PY_001.setActiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(CIRCULATION_PUMP_ON_DURATION_KEY, (uint16_t)aDuration);
}

void setCirculationPumpOffDuration(uint32_t aDuration)
{
  LOG_DEBUG("setCirculationPumpOffDuration:", aDuration);
  PY_001.setInactiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(CIRCULATION_PUMP_OFF_DURATION_KEY, (uint16_t)aDuration);
}

void setFanOnDuration(uint32_t aDuration)
{
  LOG_DEBUG("setFanOnDuration:", aDuration);
  FY_001.setActiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(FAN_ON_DURATION_KEY, (uint16_t)aDuration);
}

void setFanOffDuration(uint32_t aDuration)
{
  LOG_DEBUG("setFanOffDuration:", aDuration);
  FY_001.setInactiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(FAN_OFF_DURATION_KEY, (uint16_t)aDuration);
}

void setHeatingPadOnTime(uint32_t anEpoch)
{
  heatingPad.onEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(HEATING_PAD_ON_TIME_KEY, (uint32_t)heatingPad.onEpoch);
}

void setHeatingPadOffTime(uint32_t anEpoch)
{
  heatingPad.offEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(HEATING_PAD_OFF_TIME_KEY, (uint32_t)heatingPad.offEpoch);
}

void setGrowingChamberLightsOnTime(uint32_t anEpoch)
{
  growingChamberLights.onEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(GROWING_CHAMBER_ON_TIME_KEY, (uint32_t)growingChamberLights.onEpoch);
}

void setGrowingChamberLightsOffTime(uint32_t anEpoch)
{
  growingChamberLights.offEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(GROWING_CHAMBER_OFF_TIME_KEY, (uint32_t)growingChamberLights.offEpoch);
}

void setSeedingAreaLightsOnTime(uint32_t anEpoch)
{
  seedingAreaLights.onEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(SEEDING_AREA_ON_TIME_KEY, (uint32_t)seedingAreaLights.onEpoch);
}

void setSeedingAreaLightsOffTime(uint32_t anEpoch)
{
  seedingAreaLights.offEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(SEEDING_AREA_OFF_TIME_KEY, (uint32_t)seedingAreaLights.offEpoch);
}

void setBoardTime(HANumeric number, HANumber *sender)
{
  time_t anEpoch = (time_t)number.toUInt32();
  RTC.set(anEpoch);
  setTime(anEpoch);
}

void updateCalibration(int status, const char *key)
{
  if (status)
    appPreferences.putUInt(key, (uint32_t)now());
}

void doPHCalibration(int8_t mode)
{
#ifdef ENABLE_I2C_SENSORS
  switch (mode)
  {
  case CALIBRATE_HIGH:
    updateCalibration(AT_001.calibrateHigh(), PH_HIGH_CAL_EPOCH_KEY);
    break;
  case CALIBRATE_MID:
    updateCalibration(AT_001.calibrateMid(), PH_MID_CAL_EPOCH_KEY);
    break;
  case CALIBRATE_LOW:
    updateCalibration(AT_001.calibrateLow(), PH_LOW_CAL_EPOCH_KEY);
    break;
  case CALIBRATE_CLEAR:
    AT_001.calibrateClear();
    appPreferences.putUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(PH_MID_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(PH_LOW_CAL_EPOCH_KEY, 0);
    break;
  default:
    break;
  }
#endif
}

void doECCalibration(int8_t mode)
{
#ifdef ENABLE_I2C_SENSORS
  switch (mode)
  {
  case CALIBRATE_HIGH:
    updateCalibration(AT_002.calibrateHigh(), EC_HIGH_CAL_EPOCH_KEY);
    break;
  case CALIBRATE_LOW:
    updateCalibration(AT_002.calibrateLow(), EC_LOW_CAL_EPOCH_KEY);
    break;
  case CALIBRATE_CLEAR:
    AT_002.calibrateClear();
    appPreferences.putUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(EC_DRY_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(EC_LOW_CAL_EPOCH_KEY, 0);
    break;
  case CALIBRATE_DRY:
    updateCalibration(AT_002.calibrateDry(), EC_DRY_CAL_EPOCH_KEY);
    break;
  default:
    break;
  }
#endif
}
