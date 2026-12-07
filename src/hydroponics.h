/**
 * @file        hydroponics.h
 * @version     0.1
 * @date        2022Mar18
 * @author      pjc

 *
 * @description

 */

// #define DEFAULT_MAC_KEY = ESS {0x68, 0x79, 0x64, 0x72, 0x6F, 0x70}
// #define DEFAULT_MAC_KEY {0x0A, 0xE2, 0x5E, 0xE1, 0x00, 0xA6}

static IPAddress defaultIP(192, 168, 1, 177);
static IPAddress defaultGateway(192, 168, 1, 254);
static IPAddress defaultSubnet(255, 255, 255, 0);
static IPAddress defaultMQTT(192, 168, 1, 81);

uint8_t defaultMAC[] = {0xDE, 0xAD, 0xBE, 0x00, 0x01, 0xFC};

// byte defaultMAC[] = DEFAULT_MAC_KEY = ESS;

#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ArduinoHA.h>

#define PUBLISH_INTERVAL 5000 // 5 seconds
#define MQTT_MSG_IN_SZ 300
#define MQTT_STORE_SZ 550
#define MQTT_TX_SZ 500

#define RTC_DS32_ADDR 0x68 // I2C address for DS3232RTC
// char mqttMsgOut[200];

// static const constexpr char *mqttEUSendTopic = "Home/Hydroponic/Controller/EU";
// static const constexpr char *mqttStatusSendTopic = "Home/Hydroponic/Controller/Status";
// static const constexpr char *hostCommandTopic = "Home/Hydroponic/Controller/HostCommand";
static const constexpr char *deviceID = "HydroController001";
static const constexpr char *connectedMsg = "Connected";

static const char *hoaOptions = "Hand;Off;Auto";
static const char *calOptions = "High;Mid-Dry;Low;Clear";
static const char *customStateTopic = "aha/deadbe0001fc/batch/state";
static const char *customCmdTopic = "aha/deadbe0001fc/calibrate/cmd_t";

// Persistence keys
static const constexpr char *appConfigured = "appConfigured";
static const constexpr char *phCalibrationState = "phCalSt";
static const constexpr char *ecCalibrationState = "ecCalSt";
static const constexpr char *nutrientPumpHOAState = "nutrientPumpHOA";
static const constexpr char *seedingAreaLEDHOAState = "saLEDHOA";
static const constexpr char *growRoomLEDHOAState = "grLEDHOA";
static const constexpr char *seedingAreaHeatingPadHOAState = "saHeatPadHOA";
static const constexpr char *growRoomfanHOAState = "grfanHOA";

static const constexpr char *GROWING_CHAMBER_ON_TIME_KEY = "gcOnTime";
static const constexpr char *SEEDING_AREA_ON_TIME_KEY = "saOnTime";
static const constexpr char *GROWING_CHAMBER_OFF_TIME_KEY = "gcOffTime";
static const constexpr char *SEEDING_AREA_OFF_TIME_KEY = "saOffTime";
static const constexpr char *HEATING_PAD_ON_TIME_KEY = "hpOnTime";
static const constexpr char *HEATING_PAD_OFF_TIME_KEY = "hpOffTime";
static const constexpr char *FAN_ON_DURATION_KEY = "fanOnDur";
static const constexpr char *FAN_OFF_DURATION_KEY = "fanOffDur";
static const constexpr char *CIRCULATION_PUMP_ON_DURATION_KEY = "cpOnDur";
static const constexpr char *CIRCULATION_PUMP_OFF_DURATION_KEY = "cpOffDur";
static const constexpr char *RESET_TO_DEFAULTS_KEY = "resetDefaults";
static const constexpr char *INLET_VALVE_KEY = "inletValve";

static const constexpr char *PH_HIGH_CAL_EPOCH_KEY = "phHighCalTime";
static const constexpr char *PH_MID_CAL_EPOCH_KEY = "phMidCalTime";
static const constexpr char *PH_LOW_CAL_EPOCH_KEY = "phLowCalTime";
static const constexpr char *EC_DRY_CAL_EPOCH_KEY = "ecDryCalTime";
static const constexpr char *EC_HIGH_CAL_EPOCH_KEY = "ecHighCalTime";
static const constexpr char *EC_LOW_CAL_EPOCH_KEY = "ecLowCalTime";

static const constexpr char *ORGNAME = "Cogito Methods";
static const constexpr char *APPVERSION = "2.0.0";
static const constexpr char *MODEL = "ESP32-S3-N8R8";
static const constexpr char *APP_NAME = "Hydro";
static const constexpr char *MANUFACTURER = "Cogito";

boolean mqttReconnect();

inline constexpr int CALIBRATE_HIGH = 1;
inline constexpr int CALIBRATE_MID = 2;
inline constexpr int CALIBRATE_LOW = 3;
inline constexpr int CALIBRATE_CLEAR = 4;
inline constexpr int CALIBRATE_STATUS = 5;
inline constexpr int CALIBRATE_DRY = 2;

inline constexpr int HOA_HAND = 0;
inline constexpr int HOA_OFF = 1;
inline constexpr int HOA_AUTO = 2;

inline constexpr int I2C_SDA_PIN = 4 ;// 9;  // GPIO pin for I2C SDA
inline constexpr int I2C_SCL_PIN = 5 ;// 10; // GPIO pin for I2C SCL

inline constexpr int HS_001_PIN = 47;   // GPIO pin for Inlet H20 Open/Close sensor
inline constexpr int HS_001B_PIN = 35;   // GPIO pin SPARE
inline constexpr int LSHH_001_PIN = 45; // GPIO pin for Nutrient Mixture Tag Hi-Hi Level switch
inline constexpr int VY_001A_PIN = 11;  // GPIO pin for Inlet H20 Valve 12 VDC
inline constexpr int FY_001_PIN = 12;   // GPIO pin for Fan -> 120V AC
inline constexpr int PY_001_PIN = 13;   // GPIO pin for Circulation Pump -> 12V DC
inline constexpr int DY_002_PIN = 14;   // GPIO pin for Heating Pad
inline constexpr int XY_002_PIN = 15;   // GPIO pin for Seeding LED 120 VAC
inline constexpr int XY_001_PIN = 16;   // GPIO pin for Growing Chamber LED 120V AC
inline constexpr int OY_001_PIN = 17;   // GPIO pin for Heartbeat LED
inline constexpr int ONE_WIRE_PIN = 18; // 1-Wire GPIO pin for Nutrient Temp Sensor
inline constexpr int MOISTURE_PIN = 19; // Moisture Sensor Analog Input pin

inline constexpr uint32_t DEFAULT_LIGHTS_ON_ALARM_TIME = 1519992000;  // AlarmHMS (5, 0, 0)
inline constexpr uint32_t DEFAULT_LIGHTS_OFF_ALARM_TIME = 1520056800; // AlarmHMS (23, 0, 0)
inline constexpr uint32_t DEFAULT_HEATING_PAD_ON_TIME = 1542034800;   // AlarmHMS (8, 0, 0)
inline constexpr uint32_t DEFAULT_HEATING_PAD_OFF_TIME = 1542067200;  // AlarmHMS (17, 0, 0)
inline constexpr uint32_t DEFAULT_RESET_TIME = 1519974000;            // AlarmHMS(0, 0, 0)
inline constexpr uint32_t DEFAULT_TIME = 1000188000;

// midnight
inline constexpr uint16_t DEFAULT_CIRCULATION_PUMP_ON_DURATION = 15 * 60;  // 15 min * 60 s
inline constexpr uint16_t DEFAULT_CIRCULATION_PUMP_OFF_DURATION = 45 * 60; // 45 min * 60 s
inline constexpr uint16_t DEFAULT_FAN_ON_DURATION = 30 * 60;               // 30 min * 60 s
inline constexpr uint16_t DEFAULT_FAN_OFF_DURATION = 30 * 60;              // 30 min * 60 s
inline constexpr uint16_t DEFAULT_DRAIN_PUMP_ON_DURATION = 5 * 60;
inline constexpr uint16_t DEFAULT_DRAIN_PUMP_OFF_DURATION = 10 * 60;
inline constexpr uint16_t DEFAULT_HEARTBEAT_DURATION = 2; // seconds

// inline constexpr uint16_t  DEFAULT_PH_AUTO_VOLUME = 5;    // ml
// inline constexpr uint16_t  DEFAULT_PH_AUTO_INTERVAL = 60; // s
// inline constexpr uint16_t  DEFAULT_PH_MANUAL_VOLUME = 5;  // ml

// #define DEFAULT_N1N2_AUTO_VOLUME 10   // ml
// #define DEFAULT_N1N2_AUTO_INTERVAL 60 // s
// #define DEFAULT_N1N2_MANUAL_VOLUME 25 // ml
// #define DEFAULT_PH_SETPOINT 60        // * 10
// #define DEFAULT_EC_SETPOINT 1100      // uS/cm
// #define DEFAULT_XIC_MODE 2            // off

// #define STRLEN(s) (sizeof(s) / sizeof(s[0]))

// #define EventHMS(_hr_, _min_, \
//                  _sec_) (_hr_ * 60 * 60 * 60 + _min_ * 60 * 60 + _sec_)

// #define HOST_COMMAND_CHECK_INTERVAL  1000
// #define ALARM_REFRESH_INTERVAL 10
