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
// #include <DHT.h> // DHT-22 humidity sensor

#include <ArduinoJson.h>

#include <DebugLog.h>
// #include <MemoryFree.h>

#include <ArduinoHA.h>

#include <DA_DiscreteInput.h>
#include <DA_DiscreteOutput.h>
#include <DA_DiscreteOutputTmr.h>
// #include <DA_HOASwitch.h>
#include <DA_AtlasPH.h>
#include <DA_AtlasEC.h>
// #include <DA_PeristalticPump.h>
#include <DA_NonBlockingDelay.h>

#include "hydroponics.h"
#include "DA_HASelect.h"
#include "secrets.h"

Preferences appPreferences;

Stream *debugOutputStream = NULL;

// #define PROCESS_MODBUS

// Home Assistant integration

HADevice device(defaultMAC, sizeof(defaultMAC));
// HADevice device(deviceID);
WiFiClient wifiClient;

// NetworkClient wifiClient;
HAMqtt mqttClient(wifiClient, device, 40);

HAButton deviceResetDefaults(RESET_TO_DEFAULTS_KEY);

HASwitch inletValve(INLET_VALVE_KEY);


HASensorNumber phSensor("ph", HASensorNumber::PrecisionP1);
HASensorNumber ecSensor("ec", HASensorNumber::PrecisionP1);


HASensorNumber nutrientTempSensor("nutrientTemp", HASensorNumber::PrecisionP1);

HABinarySensor fanStatus("fanStatus");
HABinarySensor circulationPumpStatus("circulationPumpStatus");
// // HABinarySensor drainPumpStatus("drainPumpStatus");
HABinarySensor heatingPadStatus("heatingPadStatus");
HABinarySensor growingChamberLEDStatus("growingChamberLEDStatus");
HABinarySensor seedingAreaLEDStatus("seedingAreaLEDStatus");
HABinarySensor heartBeatStatus("heartBeatStatus");
HABinarySensor inletValveStatus("inletValveStatus");
HABinarySensor binLevelHigh("binLevelHigh");

DA_HASelect circulationPumpHOA(nutrientPumpHOAState, &appPreferences);
DA_HASelect seedingAreaLEDHOA(seedingAreaLEDHOAState, &appPreferences);
DA_HASelect growingChamberLEDHOA(growRoomLEDHOAState, &appPreferences);
DA_HASelect heatingPadHOA(seedingAreaHeatingPadHOAState, &appPreferences);
DA_HASelect fanHOA(growRoomfanHOAState, &appPreferences);

HASelect phCalSel("phCalSel");
HASelect ecCalSel("ecCalSel");

HANumber circulationPumpOnDuration("circulationPumpOnDuration",
                                   HASensorNumber::PrecisionP0); // seconds;

HANumber circulationPumpOffDuration("circulationPumpOffDuration",
                                    HASensorNumber::PrecisionP0); // seconds;

HANumber fanOnDuration("fanOnDuration",
                       HASensorNumber::PrecisionP0); // seconds;

HANumber fanOffDuration("fanOffDuration",
                        HASensorNumber::PrecisionP0); // seconds;

HASensorNumber circulationPumpOnDurationPV("circulationPumpOnDurationPV",
                                           HASensorNumber::PrecisionP0); // seconds;
HASensorNumber circulationPumpOffDurationPV("circulationPumpOffDurationPV",
                                            HASensorNumber::PrecisionP0); // seconds;
HASensorNumber fanOnDurationPV("fanOnDurationPV",
                               HASensorNumber::PrecisionP0); // seconds;
HASensorNumber fanOffDurationPV("fanOffDurationPV",
                                HASensorNumber::PrecisionP0); // seconds;

HANumber growingChamberLEDOnTime("growingChamberLEDOnTime",
                                 HASensorNumber::PrecisionP0); // seconds;
HANumber growingChamberLEDOffTime("growingChamberLEDOffTime",
                                  HASensorNumber::PrecisionP0); // seconds;

HANumber seedingAreaLEDOnTime("seedingAreaLEDOnTime",
                              HASensorNumber::PrecisionP0); // seconds;
HANumber seedingAreaLEDOffTime("seedingAreaLEDOffTime",
                               HASensorNumber::PrecisionP0); // seconds;

HANumber seedingAreaPadOnTime("seedingAreaPadOnTime",
                              HASensorNumber::PrecisionP0); // seconds;
HANumber seedingAreaPadOffTime("seedingAreaPadOffTime",
                               HASensorNumber::PrecisionP0); // seconds;
HANumber rtcTime("rtcTime", HASensorNumber::PrecisionP0);    // epoch time

void onHOACommand(int8_t, HASelect *);

void onCirculationPumpDurationCommand(const HANumeric value,
                                      HANumber *sender);

void onFanDurationCommand(const HANumeric value,
                          HANumber *sender);

void onGrowingChamberLEDTimeCommand(const HANumeric value,
                                    HANumber *sender);

void onSeedingAreaLEDTimeCommand(const HANumeric value,
                                 HANumber *sender);

void onSeedingAreaPadTimeCommand(const HANumeric value,
                                 HANumber *sender);

void setBoardTime(const HANumeric number, HANumber *sender);

void onButtonCommand(HAButton *sender);

bool isRTCConnected();
// refresh intervals
const uint32_t POLL_CYCLE_MS = 2 * 1000;                       // every 2 s
const uint32_t TEMPERATURE_COMPENSATE_CYCLE = 60 * 60 * 1000L; // every hour

// Ph and EC probes
//
#define PH_I2C_ADDRESS 100
#define EC_I2C_ADDRESS 101
DA_AtlasPH AT_001 = DA_AtlasPH(PH_DEFAULT_I2C_ADDRESS);
DA_AtlasEC AT_002 = DA_AtlasEC(EC_DEFAULT_I2C_ADDRESS);

/**
 *  forward declarations
 * .ino file converted to plantformIO main.c
 */
time_t alarmTimeToUTC(time_t localAlarmTime);
time_t eventTimeToLocal(time_t utcAlarmTime);
void do_ONP_SPoll();

void doOnTemperatureCompensate();
void onIdle();
void loadConfig();

void initAppDefaults();

bool isAppConfigured();

void on_Circulation_Pump_Process(int8_t state);
// void on_DrainPump_Process(bool state,
//                           int aPin);
void on_GrowingChamberLED_Process(int8_t state);
void on_HeatingPad_Process(int8_t state);
void on_Fan_Process(int8_t state);
// void on_InletValve_Process(bool state,
//                           //  int aPin);

void on_InletValve_Process(bool state, HASwitch* sender) ;
void on_HS001B_Process(bool state,
                       int aPin);

void on_SeedingAreaLED_Process(int8_t state);

void onAtlasECSample(IO_TYPE type,
                     float value);
void onAtlasPhSample(IO_TYPE type,
                     float value);

void refreshDiscreteInputs();
void refreshDiscreteOutputs();

void setupRTC();

// atlas sensor
IO_TYPE currentIOType = i2c_ph;

bool rtcConnected = false;
bool atlasPhConnected = false;
bool atlasEcConnected = false;
bool tempSensorConnected = false;

// One Wire
//
//
// DeviceAddress ambientTemperatureAddress =
//     {
//         0x28, 0x6F, 0xE3, 0xA0, 0x04, 0x00, 0x00, 0x5A};

float TT_001T = 0.0f;
// DeviceAddress mixtureTemperatureAddress =
//     {
//         0x28, 0xFF, 0xF4, 0xF6, 0x84, 0x16, 0x05, 0x0C};

#define ONE_TEMPERATURE_PRECISION 9
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature sensors(&oneWire);

// Analog Inputs
//

// Discete Outputs

// //
// // Seeding LED 120 VAC
DA_DiscreteOutput XY_002 = DA_DiscreteOutput(XY_002_PIN, HIGH);

// // Heating Pad
DA_DiscreteOutput DY_001 = DA_DiscreteOutput(DY_002_PIN, HIGH);

// // Growing Chamber LED 120V AC
DA_DiscreteOutput XY_001 = DA_DiscreteOutput(XY_001_PIN, HIGH);

// // Heartbeat LED
DA_DiscreteOutputTmr OY_001 = DA_DiscreteOutputTmr(OY_001_PIN,
                                                   HIGH,
                                                   DEFAULT_HEARTBEAT_DURATION,
                                                   DEFAULT_HEARTBEAT_DURATION);

// // Circulation/Drain Pump 12 VDC

DA_DiscreteOutputTmr PY_001 = DA_DiscreteOutputTmr(PY_001_PIN,
                                                   HIGH,
                                                   DEFAULT_CIRCULATION_PUMP_ON_DURATION,
                                                   DEFAULT_CIRCULATION_PUMP_OFF_DURATION);

// // // Fan -> 120V AC
DA_DiscreteOutputTmr FY_001 = DA_DiscreteOutputTmr(FY_001_PIN,
                                                   HIGH,
                                                   DEFAULT_FAN_ON_DURATION,
                                                   DEFAULT_FAN_OFF_DURATION);

// // Inlet H20 Valve 12 VDC
DA_DiscreteOutput VY_001A = DA_DiscreteOutput(VY_001A_PIN, HIGH);

// // Discrete Inputs
// //
// // Nutrient Mixture Tag Hi-Hi Level switch 0=Hi-Hi
DA_DiscreteInput LSHH_001 = DA_DiscreteInput(LSHH_001_PIN,
                                             DA_DiscreteInput::ToggleDetect,
                                             true);

// // Smoke Detector
// // DA_DiscreteInput SSH_101 = DA_DiscreteInput(9);

// // Inlet H20 Open/Close
// DA_DiscreteInput HS_001 = DA_DiscreteInput(HS_001_PIN,
//                                            DA_DiscreteInput::ToggleDetect,
//                                            true);

DA_DiscreteInput HS_001B = DA_DiscreteInput(HS_001B_PIN,
                                            DA_DiscreteInput::ToggleDetect,
                                            true);

TimeChangeRule usMDT =
    {
        "MDT", Second, dowSunday, Mar, 12, -360};

TimeChangeRule usMST =
    {
        "MST", First, dowSunday, Nov, 5, -420};

// Mountain time zone
Timezone usMT(usMDT, usMST);

struct _onOffControlEntry
{
  time_t onEpoch;  // utc epoch
  time_t offEpoch; // utc epoch

  void (*onEventOn)();
  void (*onEventOff)();
};

typedef _onOffControlEntry OnOffControlEntry;

OnOffControlEntry growingChamberLights;
OnOffControlEntry seedingAreaLights;
OnOffControlEntry heatingPad;

DA_NonBlockingDelay KI_001 =
    DA_NonBlockingDelay(POLL_CYCLE_MS, do_ONP_SPoll);

DA_NonBlockingDelay KI_003 = DA_NonBlockingDelay(TEMPERATURE_COMPENSATE_CYCLE,
                                                 doOnTemperatureCompensate);

DA_NonBlockingDelay idlTmr = DA_NonBlockingDelay(PUBLISH_INTERVAL,
                                                 onIdle);

DS3232RTC RTC;
void onMQTTMessage(const char *topic, const uint8_t *payload, uint16_t length)
{

  // LOG_DEBUG("Received MQTT message on topic", topic, "with payload length", length);
  if (strcmp(topic, customCmdTopic) == 0)
  {
    LOG_DEBUG("TOPIC", topic);

    char payloadStr[4]; // Small buffer for single-digit payload (e.g., "1")
    if (length >= sizeof(payloadStr))
    {
      LOG_DEBUG("Payload too long");
      return;
    }
    memcpy(payloadStr, payload, length);
    payloadStr[length] = '\0';
    int value = atoi(payloadStr);

    if (value == 0)
    {
      LOG_DEBUG("onMQTTMessage: ph_high command received");
    }
  }
}

void onMQTTConnected()
{
  mqttClient.subscribe(customCmdTopic);

  // mqttClient.subscribe("aha/deadbe0001fc/seedingAreaPadOffTime/cmd_t");
}

void setup()
{

#ifdef DBG_LOG
  Serial.begin(115200);
  delay(500);
  LOG_INFO("\n\nHome Hydroponics System Starting...");
  debugOutputStream = &Serial;
#endif

  LOG_INFO("Reset reason:", (int)esp_reset_reason());
  // 3=SW_RESET 7=TASK_WDT 8=INT_WDT 9=PANIC 12=BROWNOUT

  // Must call before any I2C (RTC, Atlas probes) — GPIO 9/10, not ESP32 defaults 21/22
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    LOG_DEBUG("Connecting to WiFi...");

  }
  LOG_INFO("WiFi connected");
  LOG_INFO("IP address: ", WiFi.localIP());

  appPreferences.begin(APP_NAME, false);

  device.setName(APP_NAME);
  device.setSoftwareVersion(APPVERSION);
  device.setManufacturer(MANUFACTURER);
  device.setModel(MODEL);

  deviceResetDefaults.onCommand(onButtonCommand);
  deviceResetDefaults.setIcon("mdi:restore");
  deviceResetDefaults.setName("Reset to Defaults");

  inletValve.onCommand(on_InletValve_Process);
  inletValve.setIcon("mdi:valve");
  inletValve.setName("Inlet Valve");


  phSensor.setIcon("mdi:ph");
  phSensor.setName("pH");
  phSensor.setUnitOfMeasurement("_");


  ecSensor.setIcon("mdi:inductor");
  ecSensor.setName("EC");
  ecSensor.setUnitOfMeasurement("uS/cm");

  

  nutrientTempSensor.setIcon("mdi:temperature-celsius");
  nutrientTempSensor.setName("Nutrient Temp");
  nutrientTempSensor.setUnitOfMeasurement("°C");

  fanStatus.setIcon("mdi:fan");
  fanStatus.setName("Fan Status");

  inletValveStatus.setIcon("mdi:valve-open");
  inletValveStatus.setName("Inlet Valve Status");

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

  circulationPumpHOA.setName("CP HOA");
  circulationPumpHOA.setIcon("mdi:chandelier");
  circulationPumpHOA.setOptions(hoaOptions);
  circulationPumpHOA.onCommand(&onHOACommand);

  seedingAreaLEDHOA.setName("SA LED HOA");
  seedingAreaLEDHOA.setIcon("mdi:chandelier");
  seedingAreaLEDHOA.setOptions(hoaOptions);
  seedingAreaLEDHOA.onCommand(&onHOACommand);

  growingChamberLEDHOA.setName("GC LED HOA");
  growingChamberLEDHOA.setIcon("mdi:chandelier");
  growingChamberLEDHOA.setOptions(hoaOptions);
  growingChamberLEDHOA.onCommand(&onHOACommand);

  heatingPadHOA.setName("HP HOA");
  heatingPadHOA.setIcon("mdi:chandelier");
  heatingPadHOA.setOptions(hoaOptions);
  heatingPadHOA.onCommand(&onHOACommand);

  fanHOA.setName("Fan HOA");
  fanHOA.setIcon("mdi:chandelier");
  fanHOA.setOptions(hoaOptions);
  fanHOA.onCommand(&onHOACommand);

  phCalSel.setName("pH Cal");
  phCalSel.setIcon("mdi:flask");
  phCalSel.setOptions(calOptions);
  phCalSel.onCommand(&onHOACommand);

  ecCalSel.setName("EC Calibration");
  ecCalSel.setIcon("mdi:flask");
  ecCalSel.setOptions(calOptions);
  ecCalSel.onCommand(&onHOACommand);

  circulationPumpOnDuration.setName("CP On SP");
  circulationPumpOnDuration.setIcon("mdi:timer-edit-outline");
  circulationPumpOnDuration.setUnitOfMeasurement("s");
  circulationPumpOnDuration.onCommand(&onCirculationPumpDurationCommand);
  circulationPumpOnDuration.setMax(60 * 60); // 10 minutes
  circulationPumpOnDuration.setMin(10);      // seconds

  circulationPumpOnDurationPV.setName("CP On PV");
  circulationPumpOnDurationPV.setIcon("mdi:timer-refresh-outline");
  circulationPumpOnDurationPV.setUnitOfMeasurement("s");

  circulationPumpOffDuration.setName("CP Off SP");
  circulationPumpOffDuration.setIcon("mdi:timer-edit-outline");
  circulationPumpOffDuration.setUnitOfMeasurement("s");
  circulationPumpOffDuration.onCommand(&onCirculationPumpDurationCommand);
  circulationPumpOffDuration.setMax(60 * 60); // 60 minutes
  circulationPumpOffDuration.setMin(10);      // seconds

  circulationPumpOffDurationPV.setName("CP Off PV");
  circulationPumpOffDurationPV.setIcon("mdi:timer-refresh-outline");
  circulationPumpOffDurationPV.setUnitOfMeasurement("s");

  fanOnDuration.setName("Fan On SP");
  fanOnDuration.setIcon("mdi:timer-edit-outline");
  fanOnDuration.setUnitOfMeasurement("s");
  fanOnDuration.onCommand(&onFanDurationCommand);
  fanOnDuration.setMax(60 * 60); // 1 hour
  fanOnDuration.setMin(10);      // seconds

  fanOnDurationPV.setName("Fan On PV");
  fanOnDurationPV.setIcon("mdi:timer-refresh-outline");
  fanOnDurationPV.setUnitOfMeasurement("s");

  fanOffDuration.setName("Fan Off SP");
  fanOffDuration.setIcon("mdi:timer-edit-outline");
  fanOffDuration.setUnitOfMeasurement("s");
  fanOffDuration.onCommand(&onFanDurationCommand);
  fanOffDuration.setMax(60 * 60); // 1 hour
  fanOffDuration.setMin(10);      // seconds

  fanOffDurationPV.setName("Fan Off PV");
  fanOffDurationPV.setIcon("mdi:timer-refresh-outline");
  fanOffDurationPV.setUnitOfMeasurement("s");

  growingChamberLEDOnTime.setName("GC LED On SP");
  growingChamberLEDOnTime.setIcon("mdi:clock-digital");
  growingChamberLEDOnTime.setUnitOfMeasurement("s");
  growingChamberLEDOnTime.onCommand(&onGrowingChamberLEDTimeCommand);
  growingChamberLEDOnTime.setMax(2147483647); // 2038
  growingChamberLEDOnTime.setMin(0);          // seconds

  growingChamberLEDOffTime.setName("GC LED Off SP");
  growingChamberLEDOffTime.setIcon("mdi:clock-digital");
  growingChamberLEDOffTime.setUnitOfMeasurement("s");
  growingChamberLEDOffTime.onCommand(&onGrowingChamberLEDTimeCommand);
  growingChamberLEDOffTime.setMax(2147483647); // 2038
  growingChamberLEDOffTime.setMin(0);          // seconds

  seedingAreaPadOnTime.setName("SA Pad On SP");
  seedingAreaPadOnTime.setIcon("mdi:clock-digital");
  seedingAreaPadOnTime.setUnitOfMeasurement("s");
  seedingAreaPadOnTime.onCommand(&onSeedingAreaPadTimeCommand);
  seedingAreaPadOnTime.setMax(2147483647); // 2038
  seedingAreaPadOnTime.setMin(0);          // seconds

  seedingAreaPadOffTime.setName("SA Pad Off SP");
  seedingAreaPadOffTime.setIcon("mdi:clock-digital");
  seedingAreaPadOffTime.setUnitOfMeasurement("s");
  seedingAreaPadOffTime.onCommand(&onSeedingAreaPadTimeCommand);
  seedingAreaPadOffTime.setMax(2147483647); // 2038
  seedingAreaPadOffTime.setMin(0);          // seconds

  seedingAreaLEDOnTime.setName("SA LED On SP");
  seedingAreaLEDOnTime.setIcon("mdi:clock-digital");
  seedingAreaLEDOnTime.setUnitOfMeasurement("s");
  seedingAreaLEDOnTime.onCommand(&onSeedingAreaLEDTimeCommand);
  seedingAreaLEDOnTime.setMax(2147483647); // 2038
  seedingAreaLEDOnTime.setMin(0);          // seconds

  seedingAreaLEDOffTime.setName("SA LED Off SP");
  seedingAreaLEDOffTime.setIcon("mdi:clock-digital");
  seedingAreaLEDOffTime.setUnitOfMeasurement("s");
  seedingAreaLEDOffTime.onCommand(&onSeedingAreaLEDTimeCommand);
  seedingAreaLEDOffTime.setMax(2147483647); // 2038
  seedingAreaLEDOffTime.setMin(0);          // seconds



  rtcTime.setName("RTC Time");
  rtcTime.setIcon("mdi:clock-outline");
  rtcTime.setUnitOfMeasurement("s");
  rtcTime.setMin(0);          // seconds
  rtcTime.setMax(2147483647); // 2038
  rtcTime.onCommand(&setBoardTime);

  randomSeed(esp_random());
  LOG_INFO("setup mid-point millis:", millis());
  delay(10); // yield to idle task mid-setup to feed TWDT

  // //   randomSeed(analogRead(0));

  // HS_001.setPollingInterval(500);   // ms
  HS_001B.setPollingInterval(500);  // ms
  LSHH_001.setDebounceTime(1000);   // float switch bouncing around
  LSHH_001.setPollingInterval(500); // ms
  // HS_001.setOnEdgeEvent(&on_InletValve_Process);
  // LSHH_001.setOnEdgeEvent(&on_InletValve_Process);
  // HS_001B.setOnEdgeEvent(&on_HS001B_Process);
  // HS_001B.setOnEdgeEvent(&on_InletValve_Process);

    // 1-wire
  sensors.begin();
  sensors.setWaitForConversion(false);
  rtcConnected = isRTCConnected();
  if (rtcConnected)
    setupRTC();

  AT_001.setOnPollCallBack(onAtlasPhSample);
  AT_001.setPollingInterval(3000);
  AT_001.retrieveCompensatedTemperature();

  AT_002.setOnPollCallBack(onAtlasECSample);
  AT_002.setPollingInterval(2000);
  AT_002.retrieveCompensatedTemperature();

  atlasPhConnected = AT_001.isConnected();
  atlasEcConnected = AT_002.isConnected();
  tempSensorConnected = sensors.getDeviceCount() > 0;
  LOG_INFO("Atlas pH:", atlasPhConnected, "Atlas EC:", atlasEcConnected, "Temp sensor:", tempSensorConnected);

  mqttClient.onConnected(&onMQTTConnected);
  mqttClient.onMessage(onMQTTMessage);
  
  mqttClient.setBufferSize(1024);
  wifiClient.setTimeout(1000); // 1s TCP connect timeout: 1s+3s CONNACK < 5s TWDT

  if (isAppConfigured())
  {

    loadConfig();
  }
  else
  {
    initAppDefaults();
    loadConfig();
  }

  fanHOA.load();
  heatingPadHOA.load();
  growingChamberLEDHOA.load();
  seedingAreaLEDHOA.load();
  circulationPumpHOA.load();
  LOG_INFO("setup pre-process millis:", millis());
  delay(10); // yield to idle task before on_XXX_Process calls to feed TWDT

  on_GrowingChamberLED_Process(growingChamberLEDHOA.getCurrentState());
  on_SeedingAreaLED_Process(seedingAreaLEDHOA.getCurrentState());
  on_HeatingPad_Process(heatingPadHOA.getCurrentState());

  FY_001.start(DA_DiscreteOutputTmr::Continuous);
  on_Fan_Process(fanHOA.getCurrentState());

  PY_001.start(DA_DiscreteOutputTmr::Continuous);
  on_Circulation_Pump_Process(circulationPumpHOA.getCurrentState());


  OY_001.start(DA_DiscreteOutputTmr::Continuous);

  mqttClient.begin(defaultMQTT);
  delay(1000);
}

void sendCustomMQTTMessage(const char *aTopic,
                           const char *aMessage)
{

  if (mqttClient.getState() == MQTT_CONNECTED)
  {

    JsonDocument doc;
    doc["phCalHigh"] = appPreferences.getUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
    doc["phCalMid"] = appPreferences.getUInt(PH_MID_CAL_EPOCH_KEY, 0);
    doc["phCalLow"] = appPreferences.getUInt(PH_LOW_CAL_EPOCH_KEY, 0);
    doc["ecCalDry"] = appPreferences.getUInt(EC_DRY_CAL_EPOCH_KEY, 0);
    doc["ecCalHigh"] = appPreferences.getUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
    doc["ecCalLow"] = appPreferences.getUInt(EC_LOW_CAL_EPOCH_KEY, 0);

    doc["RTCNow"] = now();
    doc["RCTStatus"] = timeStatus();

    // String payload;
    char payload[256];
    serializeJson(doc, payload, sizeof(payload));

    // LOG_DEBUG("custom mqtt message", payload);
    mqttClient.publish(aTopic, payload, true);
  }
}

void onIdle()
{

#if defined(SIM_SENSOR_DATA)
  ecSensor.setValue(random(1000) / 10.0f);
  nutrientTempSensor.setValue(random(200) / 10.0f);
  phSensor.setValue(random(100) / 10.0f);
#else
  if (atlasPhConnected)
    phSensor.setValue(AT_001.getSample());
  else
    LOG_ERROR("Atlas pH not found, skipping");
  if (atlasEcConnected)
    ecSensor.setValue(AT_002.getSample());
  else
    LOG_ERROR("Atlas EC not found, skipping");

  nutrientTempSensor.setValue(TT_001T);
#endif
  LOG_DEBUG("ECL", ecSensor.getCurrentValue().toFloat());
  LOG_DEBUG("pH:", phSensor.getCurrentValue().toFloat());
  LOG_DEBUG("nut temp to ha:", nutrientTempSensor.getCurrentValue().toFloat());

  circulationPumpStatus.setState(PY_001.isActive());

  fanStatus.setState(FY_001.isActive());
  inletValveStatus.setState(VY_001A.isActive());
  heatingPadStatus.setState(DY_001.isActive());

  growingChamberLEDStatus.setState(XY_001.isActive());

  seedingAreaLEDStatus.setState(XY_002.isActive());

  heartBeatStatus.setState(OY_001.isActive());

  binLevelHigh.setState(LSHH_001.getSample() == LOW);

  circulationPumpOnDuration.setState(HANumeric((uint16_t)(PY_001.getActiveDuration() / 1000), HASensorNumber::PrecisionP0));
  circulationPumpOnDurationPV.setValue((uint16_t)(PY_001.getCurrentActiveDuration() / 1000));

  circulationPumpOffDuration.setState(HANumeric((uint16_t)(PY_001.getInActiveDuration() / 1000), HASensorNumber::PrecisionP0));
  circulationPumpOffDurationPV.setValue((uint16_t)(PY_001.getCurrentInactiveDuration() / 1000));

  fanOnDuration.setState(HANumeric((uint16_t)(FY_001.getActiveDuration() / 1000), HASensorNumber::PrecisionP0));
  fanOnDurationPV.setValue((uint16_t)(FY_001.getCurrentActiveDuration() / 1000));

  fanOffDuration.setState(HANumeric((uint16_t)(FY_001.getInActiveDuration() / 1000), HASensorNumber::PrecisionP0));
  fanOffDurationPV.setValue((uint16_t)(FY_001.getCurrentInactiveDuration() / 1000));

  growingChamberLEDOnTime.setState(HANumeric((uint32_t)(growingChamberLights.onEpoch), HASensorNumber::PrecisionP0));
  growingChamberLEDOffTime.setState(HANumeric((uint32_t)(growingChamberLights.offEpoch), HASensorNumber::PrecisionP0));

  seedingAreaLEDOnTime.setState(HANumeric((uint32_t)(seedingAreaLights.onEpoch), HASensorNumber::PrecisionP0));
  seedingAreaLEDOffTime.setState(HANumeric((uint32_t)(seedingAreaLights.offEpoch), HASensorNumber::PrecisionP0));

  seedingAreaPadOnTime.setState(HANumeric((uint32_t)(heatingPad.onEpoch), HASensorNumber::PrecisionP0));
  seedingAreaPadOffTime.setState(HANumeric((uint32_t)(heatingPad.offEpoch), HASensorNumber::PrecisionP0));

  if(rtcConnected)
    rtcTime.setState(HANumeric((uint32_t)RTC.get(), HASensorNumber::PrecisionP0));

  sendCustomMQTTMessage(customStateTopic, NULL);

  LOG_INFO("Free heap:", ESP.getFreeHeap(), "Min:", ESP.getMinFreeHeap(), "Stack HWM:", uxTaskGetStackHighWaterMark(NULL));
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

  mqttClient.loop();
  refreshDiscreteInputs();
  refreshDiscreteOutputs();

  idlTmr.refresh();
  KI_001.refresh();
  KI_003.refresh();
  delay(1); // reset Task Watchdog Timer (TWDT enabled by default in Arduino-ESP32 3.x)
}

/*
   Only open inlet H20 Valve iff no Hi-Hi water level
   note LSHH is low on high level
 */

// void on_InletValve_Process(bool state, int aPin)
// {

//   LOG_DEBUG("on_InletValve_Process", state, aPin);
//   LOG_TRACE("HS_001", HS_001.getSample());
//   LOG_TRACE("LSHH_001", LSHH_001.getSample());
//   if ((HS_001B.getSample() == LOW) &&
//       (LSHH_001.getSample() == HIGH))
//     VY_001A.activate();
//   else
//     VY_001A.reset();
// }


// void on_LevelChange(bool state, int aPin)
// {



//       on_InletValve_Process(state, &inletValve);

//   // LOG_DEBUG("on_InletValve_Process", state, aPin);
//   // // LOG_DEBUG("HS_001", HS_001.getSample());
//   // // LOG_DEBUG("LSHH_001", LSHH_001.getSample());
//   // if ((HS_001.getSample() == LOW) &&
//   //     (LSHH_001.getSample() == LOW))
//   //   VY_001A.activate();
//   // else
//   //   VY_001A.reset();
// }

void on_InletValve_Process(bool state, HASwitch* sender)
{

  LOG_DEBUG("on_InletValve_Process", state, sender->getName());
  // LOG_DEBUG("HS_001", HS_001.getSample());

  if ( (state == HIGH) && (LSHH_001.getSample() == HIGH) )
  {
    VY_001A.activate();
    LOG_DEBUG("Inlet Valve Activated");
  }
  else{
    VY_001A.reset();
    LOG_DEBUG("Inlet Valve Deactivated");
  }
  if (mqttClient.getState() == MQTT_CONNECTED)
    sender->setState(state);
}


void on_HS001B_Process(bool state, int aPin)
{

  LOG_DEBUG("on_HS001B_Process", state, aPin);
}

void on_watchdogTimerEvent(bool state)
{
  // wdt_reset();
}

void on_Circulation_Pump_Process(int8_t state)
{
  LOG_DEBUG("on_Circulation_Pump_Process", state);

  switch (state)
  {
  case HOA_HAND:
    // LOG_DEBUG("CircPmpHOA:Hand");
    circulationPumpHOA.setState(HOA_HAND, mqttClient.getState() == MQTT_CONNECTED);
    PY_001.pauseTimer();
    PY_001.disable();
    PY_001.forceActive(); // force the pump on

    break;

  case HOA_OFF:
    LOG_DEBUG("CircPmpHOA:Off");
    circulationPumpHOA.setState(HOA_OFF, mqttClient.getState() == MQTT_CONNECTED);
    PY_001.pauseTimer();
    PY_001.disable();

    break;

  case HOA_AUTO:
    LOG_DEBUG("CircPmpHOA:Auto");
    circulationPumpHOA.setState(HOA_AUTO, mqttClient.getState() == MQTT_CONNECTED);
    PY_001.enable();
    PY_001.resumeTimer();

    // PY_001.restart();
    // PY_001.resume();
    break;

  default:
    LOG_DEBUG("CircPmpHOA:Unknown");
    break;
  }
}

void on_HeatingPad_Process(int8_t state)
{

  LOG_DEBUG("on_HeatingPad_Process", state);
  switch (state)
  {
  case HOA_HAND:
    DY_001.disable();
    DY_001.forceActive(); // force the Flowing on
    heatingPadHOA.setState(HOA_HAND, mqttClient.getState() == MQTT_CONNECTED);
    break;

  case HOA_OFF:
    DY_001.disable();
    heatingPadHOA.setState(HOA_OFF, mqttClient.getState() == MQTT_CONNECTED);

    break;

  case HOA_AUTO:
    DY_001.enable();
    heatingPadHOA.setState(HOA_AUTO, mqttClient.getState() == MQTT_CONNECTED);
    break;

  default:
    break;
  }
}

void on_Fan_Process(int8_t state)
{

  LOG_DEBUG("on_Fan_Process", state);
  switch (state)
  {
  case HOA_HAND:

    fanHOA.setState(HOA_HAND, mqttClient.getState() == MQTT_CONNECTED);
    FY_001.pauseTimer();
    FY_001.disable();
    FY_001.forceActive(); // force the fan on

    break;

  case HOA_OFF:

    fanHOA.setState(HOA_OFF, mqttClient.getState() == MQTT_CONNECTED);
    FY_001.pauseTimer();
    FY_001.disable();
    break;

  case HOA_AUTO:

    fanHOA.setState(HOA_AUTO, mqttClient.getState() == MQTT_CONNECTED);
    FY_001.enable();
    FY_001.resumeTimer();

    // PY_001.restart();
    // PY_001.resume();
    break;

  default:
    LOG_DEBUG("FanHOA:Unknown");
    break;
  }
}

void on_GrowingChamberLED_Process(int8_t state)
{
  LOG_DEBUG("on_GrowingChamberLED_Process", state);

  switch (state)
  {
  case HOA_HAND:
    growingChamberLEDHOA.setState(HOA_HAND, mqttClient.getState() == MQTT_CONNECTED);
    XY_001.disable();
    XY_001.forceActive(); // force the Flowing on
    break;

  case HOA_OFF:
    growingChamberLEDHOA.setState(HOA_OFF, mqttClient.getState() == MQTT_CONNECTED);
    XY_001.disable();
    break;

  case HOA_AUTO:
    growingChamberLEDHOA.setState(HOA_AUTO, mqttClient.getState() == MQTT_CONNECTED);
    XY_001.enable();
    break;

  default:
    break;
  }
}

void on_SeedingAreaLED_Process(int8_t state)
{

  LOG_DEBUG("on_SeedingAreaLED_Process", state);

  switch (state)
  {
  case HOA_HAND:
    seedingAreaLEDHOA.setState(HOA_HAND, mqttClient.getState() == MQTT_CONNECTED);
    XY_002.disable();
    XY_002.forceActive(); // force the Flowing on
    break;

  case HOA_OFF:
    seedingAreaLEDHOA.setState(HOA_OFF, mqttClient.getState() == MQTT_CONNECTED);
    XY_002.disable();
    break;

  case HOA_AUTO:
    seedingAreaLEDHOA.setState(HOA_AUTO, mqttClient.getState() == MQTT_CONNECTED);
    XY_002.enable();
    break;

  default:
    break;
  }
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
  setSyncProvider([]()
                  { return RTC.get(); });

  // setSyncInterval(30);
  if (timeStatus() != timeSet)
  {
    LOG_ERROR("Unable to sync with the RTC");

    RTC.set(DEFAULT_TIME); // set the RTC and the system time to the received
                           // value
    setTime(DEFAULT_TIME); // Sync Arduino clock to the time received on the
                           // Serial2 port
  }
  else
  {
    LOG_DEBUG("RTC has set the system time");
  }




}

void onAtlasPhSample(IO_TYPE type, float value)
{
  // AT_001.serialize( debugOutputStream, true);
  currentIOType = i2c_ec;
}

void onAtlasECSample(IO_TYPE type, float value)
{
  // AT_002.serialize( debugOutputStream, true);
  currentIOType = i2c_ph;
}

void refreshDiscreteInputs()
{
  LSHH_001.refresh();
  // HS_001.refresh();
  HS_001B.refresh();
}

void refreshDiscreteOutputs()
{
  //
  OY_001.refresh(); // on/off timer
  PY_001.refresh(); // on/off timer
  FY_001.refresh(); // on/off timer
}

bool isTimeForLightsOn(time_t currentEpoch, time_t offEpoch, time_t onEpoch)
{
  int curTimeInMins = hour(currentEpoch) * 60 + minute(currentEpoch);
  int offTimeInMins = hour(offEpoch) * 60 + minute(offEpoch);
  int onTimeInMins = hour(onEpoch) * 60 + minute(onEpoch);
  bool isOnEvent = false;

  if (offTimeInMins < onTimeInMins)
  {
    if (((curTimeInMins >= onTimeInMins) && (curTimeInMins >= offTimeInMins)) ||
        ((curTimeInMins <= onTimeInMins) &&
         (curTimeInMins <= offTimeInMins)))
      isOnEvent = true;
  }
  else
  {
    if ((curTimeInMins >= onTimeInMins) &&
        (curTimeInMins <= offTimeInMins))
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

// alternate which sensor to compensate
//
bool altenateProbe = false;
void doOnTemperatureCompensate()
{
  // if (altenateProbe)
  // {
  //   currentIOType = i2c_ec;
  //   AT_002.setCompensatedTemperature(TT_001T);
  // }
  // else
  // {
  //   currentIOType = i2c_ph;
  //   AT_001.setCompensatedTemperature(TT_001T);
  // }
  // altenateProbe = !altenateProbe;
}

void do_ONP_SPoll()
{

  if (growingChamberLEDHOA.getCurrentState() == HOA_AUTO)
    doLightControl(
        &growingChamberLights);

  if (seedingAreaLEDHOA.getCurrentState() == HOA_AUTO)
    doLightControl(
        &seedingAreaLights);

  if (heatingPadHOA.getCurrentState() == HOA_AUTO)
    doLightControl(&heatingPad);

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
}

void doReadInputs()
{
  // TE_001.refresh();
  // QE_001.refresh();
}

void doUpdateOutputs()
{
}

void doGrowingChamberLightsOn()
{
  XY_001.activate(); // if disabled, it won't activate
}

void doGrowingChamberLightsOff()
{
  XY_001.reset();
}

void doSeedingAreaLightsOn()
{
  XY_002.activate(); // if disabled, it won't activate
}

void doSeedingAreaLightsOff()
{
  XY_002.reset();
}

void doHeatingPadOn()
{
  DY_001.activate(); // if disabled, it won't activate
}

void doHeatingPadOff()
{
  DY_001.reset();
}

// No-op
time_t alarmTimeToUTC(time_t localAlarmTime)
{
  // time_t utcAlarmTime = usMT.toUTC(localAlarmTime);

  /*
     if (usMT.utcIsDST(now()))
     {
     utcAlarmTime -= 60 * 60;
     }
     if (utcAlarmTime > SECS_PER_DAY)
     utcAlarmTime -= SECS_PER_DAY;
   */

  // *debugOutputStream << "alarmTimeToUTC:localAlarmTime="  <<  localAlarmTime
  // << "
  // UTC=" << utcAlarmTime << endl;
  return localAlarmTime;
}

time_t eventTimeToLocal(time_t utcAlarmTime)
{
  TimeChangeRule *tcr; // pointer to the time change rule, use to get the TZ
                       // abbrev
  time_t localAlarmTime = usMT.toLocal(utcAlarmTime, &tcr);

  /*
     int offset = tcr -> offset; // in minutes
     //if (usMT.utcIsDST(now()))
     // {
     offset += 60;
     localAlarmTime += 60 * 60;
     //}


     if ((hour(utcAlarmTime) + (int) offset / 60) < 0)
     {
     int hr = 12 + (hour(utcAlarmTime) - (int) offset / 60);

     localAlarmTime = AlarmHMS(hr, minute(utcAlarmTime), second(utcAlarmTime));
     }
   */
  return localAlarmTime;
}

void setCirculationPumpOnDuration(uint32_t aDuration)
{

  LOG_DEBUG("setCirculationPumpOnDuration:", aDuration);

  PY_001.setActiveDuration((uint16_t)aDuration);

  appPreferences.putUShort(CIRCULATION_PUMP_ON_DURATION_KEY,
                           (uint16_t)aDuration);
}

void setCirculationPumpOffDuration(uint32_t aDuration)
{
  LOG_DEBUG("setCirculationPumpOffDuration:", aDuration);

  PY_001.setInactiveDuration((uint16_t)aDuration);

  appPreferences.putUShort(CIRCULATION_PUMP_OFF_DURATION_KEY,
                           (uint16_t)aDuration);
}

void setFanOnDuration(uint32_t aDuration)
{
  LOG_DEBUG("setFanOnDuration:", aDuration);

  FY_001.setActiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(FAN_ON_DURATION_KEY,
                           (uint16_t)aDuration);
}

void setFanOffDuration(uint32_t aDuration)
{
  LOG_DEBUG("setFanOffDuration:", aDuration);

  FY_001.setInactiveDuration((uint16_t)aDuration);
  appPreferences.putUShort(FAN_OFF_DURATION_KEY,
                           (uint16_t)aDuration);
}

void setHeatingPadOnTime(uint32_t anEpoch)
{
  LOG_DEBUG("setHeatingPadOnTime:", anEpoch);
  heatingPad.onEpoch = alarmTimeToUTC(anEpoch);

  appPreferences.putUInt(HEATING_PAD_ON_TIME_KEY,
                         (uint32_t)heatingPad.onEpoch);
}

void setHeatingPadOffTime(uint32_t anEpoch)
{
  LOG_DEBUG("setHeatingPadOffTime:", anEpoch);
  heatingPad.offEpoch = alarmTimeToUTC(anEpoch);

  appPreferences.putUInt(HEATING_PAD_OFF_TIME_KEY,
                         (uint32_t)heatingPad.offEpoch);
}

void setGrowingChamberLightsOnTime(uint32_t anEpoch)
{
  LOG_DEBUG("setGrowingChamberLightsOnTime:", anEpoch);

  growingChamberLights.onEpoch = alarmTimeToUTC(anEpoch);

  appPreferences.putUInt(GROWING_CHAMBER_ON_TIME_KEY,
                         (uint32_t)growingChamberLights.onEpoch);
}

void setGrowingChamberLightsOffTime(uint32_t anEpoch)
{
  LOG_DEBUG("setGrowingChamberLightsOffTime:", anEpoch);

  growingChamberLights.offEpoch = alarmTimeToUTC(anEpoch);

  appPreferences.putUInt(GROWING_CHAMBER_OFF_TIME_KEY,
                         (uint32_t)growingChamberLights.offEpoch);
}

void setSeedingAreaLightsOnTime(uint32_t anEpoch)
{
  LOG_DEBUG("setSeedingAreaLightsOnTime:", anEpoch);

  seedingAreaLights.onEpoch = alarmTimeToUTC(anEpoch);

  appPreferences.putUInt(SEEDING_AREA_ON_TIME_KEY,
                         (uint32_t)seedingAreaLights.onEpoch);
}

void setSeedingAreaLightsOffTime(uint32_t anEpoch)
{
  LOG_DEBUG("setSeedingAreaLightsOffTime:", anEpoch);

  seedingAreaLights.offEpoch = alarmTimeToUTC(anEpoch);
  appPreferences.putUInt(SEEDING_AREA_OFF_TIME_KEY,
                         (uint32_t)seedingAreaLights.offEpoch);
}

void setBoardTime(HANumeric number, HANumber *sender)
{
  LOG_DEBUG("setBoardTime:", number.toUInt32());
  time_t anEpoch = (time_t)number.toUInt32();

  RTC.set(anEpoch); // set the RTC and the system time to the received value
  setTime(anEpoch); // Sync Arduino clock to the time received on the Serial2
}

void updateCalibration(int status, const char *key)
{
  time_t timestamp = 0;
  if (status)
  {
    timestamp = now();
    appPreferences.putUInt(key, (uint32_t)timestamp);
  }
}

void doPHCalibration(int8_t mode)
{
  LOG_DEBUG("doPHCalibration mode", mode);
  switch (mode)
  {
  case CALIBRATE_HIGH:
    updateCalibration(AT_001.calibrateHigh(), PH_HIGH_CAL_EPOCH_KEY);
    phCalSel.setState(0, true);
    break;
  case CALIBRATE_MID:
    updateCalibration(AT_001.calibrateMid(), PH_MID_CAL_EPOCH_KEY);
    phCalSel.setState(1, true);
    break;
  case CALIBRATE_LOW:
    updateCalibration(AT_001.calibrateLow(), PH_LOW_CAL_EPOCH_KEY);
    phCalSel.setState(2, true);
    break;
  case CALIBRATE_CLEAR:
    AT_001.calibrateClear();
    appPreferences.putUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(PH_MID_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(PH_LOW_CAL_EPOCH_KEY, 0);

    // phCalSel.setState(3, true);

    break;
  case CALIBRATE_STATUS:

    // mqttSendCalibration(mqttStatusSendTopic);

    break;
  default:
    break;
  }
}

void doECCalibration(int8_t mode)
{
  LOG_DEBUG("doECCalibration mode", mode);
  switch (mode)
  {
  case CALIBRATE_HIGH:
    updateCalibration(AT_002.calibrateHigh(), EC_HIGH_CAL_EPOCH_KEY);
    ecCalSel.setState(0, true);
    break;

  case CALIBRATE_LOW:
    updateCalibration(AT_002.calibrateLow(), EC_LOW_CAL_EPOCH_KEY);
    ecCalSel.setState(1, true);
    break;
  case CALIBRATE_CLEAR:
    AT_002.calibrateClear();
    appPreferences.putUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(EC_DRY_CAL_EPOCH_KEY, 0);
    appPreferences.putUInt(EC_LOW_CAL_EPOCH_KEY, 0);
    // ecCalSel.setState(3, true);
    break;
  case CALIBRATE_DRY:

    updateCalibration(AT_002.calibrateDry(), EC_DRY_CAL_EPOCH_KEY);
    ecCalSel.setState(2, true);
    break;
  case CALIBRATE_STATUS:

    // mqttSendCalibration(mqttStatusSendTopic);

    break;
  default:
    break;
  }
}

// void mqttSendCalibration(const char *topic)
// {

//   char txBuff[MQTT_TX_SZ + 60];

//   sprintf(txBuff,
//           "{\"AT-001HTSF\": %ld, \"AT-001MTSF\":%ld, \"AT-001LTSF\":%ld, \"AT-002HTSF\":%ld,\"AT-002LTSF\": %ld, \"AT-002DTSF\":%ld, \"AT-001STF\":%d, \"AT-002STF\":%d}",
//           EEPROMReadTimeEntry(EEPROM_PH_HIGH_CAL_EPOCH_ADDR), EEPROMReadTimeEntry(EEPROM_PH_MID_CAL_EPOCH_ADDR), EEPROMReadTimeEntry(EEPROM_PH_LOW_CAL_EPOCH_ADDR),
//           EEPROMReadTimeEntry(EEPROM_EC_HIGH_CAL_EPOCH_ADDR), EEPROMReadTimeEntry(EEPROM_EC_LOW_CAL_EPOCH_ADDR), EEPROMReadTimeEntry(EEPROM_EC_DRY_CAL_EPOCH_ADDR),
//           AT_001.getProbeCommandStatus(), AT_002.getProbeCommandStatus());

// #ifdef PROCESS_TERMINAL
//   *debugOutputStream << "mqttSendCalibration buffer:" << txBuff << endl;
// #endif
//   mqttClient.publish(topic, txBuff);
// }

/*
** EEPROM functions
*/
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

  appPreferences.putUShort(CIRCULATION_PUMP_ON_DURATION_KEY,
                           DEFAULT_CIRCULATION_PUMP_ON_DURATION);
  appPreferences.putUShort(CIRCULATION_PUMP_OFF_DURATION_KEY,
                           DEFAULT_CIRCULATION_PUMP_OFF_DURATION);

  appPreferences.putUShort(FAN_ON_DURATION_KEY,
                           DEFAULT_FAN_ON_DURATION);
  appPreferences.putUShort(FAN_OFF_DURATION_KEY,
                           DEFAULT_FAN_OFF_DURATION);

  appPreferences.putUInt(PH_HIGH_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(PH_MID_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(PH_LOW_CAL_EPOCH_KEY, 0);

  appPreferences.putUInt(EC_DRY_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(EC_HIGH_CAL_EPOCH_KEY, 0);
  appPreferences.putUInt(EC_LOW_CAL_EPOCH_KEY, 0);

  appPreferences.putBool(appConfigured, true);

  // appPreferences.putUShort(nutrientPumpHOAState, HOA_OFF);
  // appPreferences.putUShort(seedingAreaHeatingPadHOAState, HOA_OFF);
  // appPreferences.putUShort(growRoomLEDHOAState, HOA_OFF);
  // appPreferences.putUShort(seedingAreaLEDHOAState, HOA_OFF);
  // appPreferences.putUShort(growRoomfanHOAState, HOA_OFF);

  circulationPumpHOA.persist(HOA_OFF);
  circulationPumpHOA.load();
  on_Circulation_Pump_Process(HOA_OFF);

  seedingAreaLEDHOA.persist(HOA_OFF);
  seedingAreaLEDHOA.load();
  on_SeedingAreaLED_Process(HOA_OFF);

  growingChamberLEDHOA.persist(HOA_OFF);
  growingChamberLEDHOA.load();
  on_GrowingChamberLED_Process(HOA_OFF);

  heatingPadHOA.persist(HOA_OFF);
  heatingPadHOA.load();
  on_HeatingPad_Process(HOA_OFF);

  fanHOA.persist(HOA_OFF);
  fanHOA.load();
  on_Fan_Process(HOA_OFF);

  // appPreferences.end();
}

bool isAppConfigured()
{

  appPreferences.getBool(appConfigured, false);

  return appPreferences.getBool(appConfigured, false);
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

  PY_001.setActiveDuration(appPreferences.getUShort(CIRCULATION_PUMP_ON_DURATION_KEY,
                                                    DEFAULT_CIRCULATION_PUMP_ON_DURATION));
  PY_001.setInactiveDuration(appPreferences.getUShort(CIRCULATION_PUMP_OFF_DURATION_KEY,
                                                      DEFAULT_CIRCULATION_PUMP_OFF_DURATION));

  FY_001.setActiveDuration(appPreferences.getUShort(FAN_ON_DURATION_KEY,
                                                    DEFAULT_FAN_ON_DURATION));
  FY_001.setInactiveDuration(appPreferences.getUShort(FAN_OFF_DURATION_KEY,
                                                      DEFAULT_FAN_OFF_DURATION));
}

void onHOACommand(int8_t index, HASelect *sender)
{
  LOG_DEBUG("onHOACommand: sender:", sender->getName());
  LOG_DEBUG("onHOACommand: index:", index);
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
    // setGrowingChamberFanHOA(index + 1);

    on_Fan_Process(index);
    fanHOA.persist(index);
  }
  // else if (sender == &drainPumpHOA)
  else if (sender == &phCalSel)
    doPHCalibration(index + 1);
  else if (sender == &ecCalSel)
    doECCalibration(index + 1);
}

void onCirculationPumpDurationCommand(HANumeric number, HANumber *sender)
{

  if (sender == &circulationPumpOnDuration)
  {
    setCirculationPumpOnDuration(number.toUInt32());
    circulationPumpOnDuration.setState(number);
  }
  else
  {
    setCirculationPumpOffDuration(number.toUInt32());
    circulationPumpOffDuration.setState(number);
  }
}

void onFanDurationCommand(HANumeric number, HANumber *sender)
{
  if (sender == &fanOnDuration)
  {
    setFanOnDuration(number.toUInt32());
    fanOnDuration.setState(number);
  }
  else
  {
    setFanOffDuration(number.toUInt32());
    fanOffDuration.setState(number);
  }
}

void onGrowingChamberLEDTimeCommand(HANumeric number, HANumber *sender)
{
  LOG_DEBUG("onGrowingChamberLEDTimeCommand:");
  if (sender == &growingChamberLEDOnTime)
  {
    LOG_DEBUG("onGrowingChamberLEDTimeCommand - On:", number.toUInt32());
    setGrowingChamberLightsOnTime(number.toUInt32());
    growingChamberLEDOnTime.setState(number);
  }
  else
  {
    LOG_DEBUG("onGrowingChamberLEDTimeCommand - Off:", number.toUInt32());
    setGrowingChamberLightsOffTime(number.toUInt32());
    growingChamberLEDOffTime.setState(number);
  }
}

void onSeedingAreaLEDTimeCommand(HANumeric number, HANumber *sender)
{

  LOG_DEBUG("onSeedingAreaLEDTimeCommand:");
  if (sender == &seedingAreaLEDOnTime)
  {

    setSeedingAreaLightsOnTime(number.toUInt32());
    seedingAreaLEDOnTime.setState(number);
  }
  else
  {

    setSeedingAreaLightsOffTime(number.toUInt32());
    seedingAreaLEDOffTime.setState(number);
  }
}

void onSeedingAreaPadTimeCommand(HANumeric number, HANumber *sender)
{
  LOG_DEBUG("onSeedingAreaPadTimeCommand():", number.toUInt32());

  if (sender == &seedingAreaPadOnTime)
  {

    setHeatingPadOnTime(number.toUInt32());
    seedingAreaPadOnTime.setState(number);
  }
  else
  {
    setHeatingPadOffTime(number.toUInt32());
    seedingAreaPadOffTime.setState(number);
  }
}

void onButtonCommand(HAButton *sender)
{
  LOG_DEBUG("onButtonCommand: sender:", sender->getName());
  if (sender == &deviceResetDefaults)
  {
    LOG_DEBUG("onButtonCommand: Reset to defaults");
    initAppDefaults();
    loadConfig();
  }
}
