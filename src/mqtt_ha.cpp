#include "mqtt_ha.h"
#include <ArduinoJson.h>
#include <cstring>
#include <cstdio>

// ─── HaDiscovery internal helper ─────────────────────────────────────────────

static void appendDevice(JsonObject root, const HaDiscovery::Device& d) {
    JsonObject dev = root["device"].to<JsonObject>();
    JsonArray  ids = dev["identifiers"].to<JsonArray>();
    ids.add(d.identifier);
    dev["name"] = d.name;
    if (d.manufacturer) dev["manufacturer"] = d.manufacturer;
    if (d.model)        dev["model"]        = d.model;
    if (d.swVersion)    dev["sw_version"]   = d.swVersion;
}

// ─── MqttHa ──────────────────────────────────────────────────────────────────

MqttHa::MqttHa(const char* broker, uint16_t port, const char* clientId)
    : _broker(broker), _port(port), _clientId(clientId) {}

MqttHa::~MqttHa() {
    if (_client) {
        esp_mqtt_client_destroy(_client);
        _client = nullptr;
    }
}

void MqttHa::setAuth(const char* user, const char* pass) {
    _user = user;
    _pass = pass;
}

void MqttHa::setAvailability(const char* topic,
                              const char* onlineMsg,
                              const char* offlineMsg) {
    _availTopic   = topic;
    _availOnline  = onlineMsg;
    _availOffline = offlineMsg;
}

void MqttHa::onConnected(ConnectedCb cb) {
    _connectedCb = std::move(cb);
}

bool MqttHa::onCommand(const char* topic, CommandCb cb) {
    if (_cmdCount >= kMaxCmdTopics) return false;
    _cmds[_cmdCount++] = { topic, std::move(cb) };
    return true;
}

bool MqttHa::begin() {
    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.hostname  = _broker;
    cfg.broker.address.port      = _port;
    cfg.broker.address.transport = MQTT_TRANSPORT_OVER_TCP;
    cfg.credentials.client_id    = _clientId;
    if (_user) cfg.credentials.username                = _user;
    if (_pass) cfg.credentials.authentication.password = _pass;
    cfg.buffer.size = 2048;

    if (_availTopic) {
        cfg.session.last_will.topic   = _availTopic;
        cfg.session.last_will.msg     = _availOffline;
        cfg.session.last_will.msg_len = (int)strlen(_availOffline);
        cfg.session.last_will.retain  = 1;
        cfg.session.last_will.qos     = 0;
    }

    _client = esp_mqtt_client_init(&cfg);
    if (!_client) return false;

    esp_mqtt_client_register_event(_client, MQTT_EVENT_ANY, _eventHandler, this);
    return esp_mqtt_client_start(_client) == ESP_OK;
}

bool MqttHa::isConnected() const {
    return _connected.load();
}

bool MqttHa::wasJustConnected() {
    return _justConnected.exchange(false);
}

int MqttHa::publish(const char* topic, const char* payload,
                    bool retain, int qos) {
    if (!_client) return -1;
    if (retain) {
        // Synchronous direct-send for retained messages (discovery payloads).
        // enqueue() with store=true allocates a heap copy per message; publishing 24
        // retained entities in rapid succession creates enough fragmentation to corrupt
        // the TLSF free list on ESP32-S3 debug builds.
        // esp_mqtt_client_publish() uses MQTT_API_LOCK internally — safe from any task
        // that is NOT the IDF MQTT task itself (no re-entrancy here).
        return esp_mqtt_client_publish(_client, topic, payload,
                                       payload ? (int)strlen(payload) : 0,
                                       qos, /*retain=*/1);
    }
    // Non-retained state updates stay on the async outbox path (non-blocking).
    return esp_mqtt_client_enqueue(_client, topic, payload,
                                   payload ? (int)strlen(payload) : 0,
                                   qos, /*retain=*/0, /*store=*/true);
}

void MqttHa::_eventHandler(void* arg, esp_event_base_t /*base*/,
                             int32_t eventId, void* eventData) {
    auto* self = static_cast<MqttHa*>(arg);
    self->_onEvent(static_cast<esp_mqtt_event_handle_t>(eventData));
}

void MqttHa::_onEvent(esp_mqtt_event_handle_t event) {
    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        _onConnected();
        break;
    case MQTT_EVENT_DISCONNECTED:
        _connected.store(false);
        break;
    case MQTT_EVENT_DATA:
        _onData(event->topic, event->topic_len,
                event->data,  event->data_len);
        break;
    default:
        break;
    }
}

void MqttHa::_onConnected() {
    // One wildcard subscription instead of N individual ones.
    // N rapid outbox_enqueue/calloc calls in the MQTT event callback can corrupt
    // the TLSF free list in ESP-IDF debug builds (heap poisoning pattern).
    if (_cmdWildcard) {
        esp_mqtt_client_subscribe_single(_client, _cmdWildcard, 0);
    } else {
        for (size_t i = 0; i < _cmdCount; i++) {
            esp_mqtt_client_subscribe_single(_client, _cmds[i].topic, 0);
        }
    }
    // Enqueue online availability — do NOT use esp_mqtt_client_publish() here.
    // publish() is synchronous and re-enters the MQTT transport from within the
    // event callback, which can deadlock or corrupt the TLSF heap on ESP32-S3.
    if (_availTopic) {
        esp_mqtt_client_enqueue(_client, _availTopic, _availOnline,
                                (int)strlen(_availOnline), 0, /*retain=*/1,
                                /*store=*/true);
    }
    _connected.store(true);
    _justConnected.store(true);
    if (_connectedCb) _connectedCb();
}

void MqttHa::_onData(const char* topic, int topicLen,
                      const char* data,  int dataLen) {
    for (size_t i = 0; i < _cmdCount; i++) {
        const size_t tlen = strlen(_cmds[i].topic);
        if (tlen != (size_t)topicLen) continue;
        if (strncmp(_cmds[i].topic, topic, topicLen) != 0) continue;

        if (_cmds[i].cb) {
            // IDF data buffer is NOT null-terminated; copy to stack buffer
            char buf[256] = {};
            int  n = dataLen < (int)(sizeof(buf) - 1) ? dataLen : (int)(sizeof(buf) - 1);
            memcpy(buf, data, n);
            _cmds[i].cb(buf, (uint16_t)n);
        }
        return;
    }
}

// ─── HaDiscovery ─────────────────────────────────────────────────────────────

HaDiscovery::HaDiscovery(Device device,
                          const char* stateTopic,
                          const char* availTopic)
    : _device(device), _stateTopic(stateTopic), _availTopic(availTopic) {}

bool HaDiscovery::configTopic(char* buf, size_t len,
                               const char* type, const char* nodeId,
                               const char* uniqueId) {
    int n = snprintf(buf, len, "homeassistant/%s/%s/%s/config",
                     type, nodeId, uniqueId);
    return n > 0 && (size_t)n < len;
}

bool HaDiscovery::sensor(char* buf, size_t len,
                          const char* uniqueId, const char* name,
                          const char* valueTemplate,
                          const char* unit, const char* deviceClass,
                          const char* icon, int displayPrecision) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    if (unit)                 doc["unit_of_measurement"]       = unit;
    if (deviceClass)          doc["device_class"]              = deviceClass;
    if (icon)                 doc["icon"]                      = icon;
    if (displayPrecision >= 0) doc["suggested_display_precision"] = displayPrecision;
    if (_availTopic)          doc["availability_topic"]        = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::binarySensor(char* buf, size_t len,
                                const char* uniqueId, const char* name,
                                const char* valueTemplate,
                                const char* deviceClass,
                                const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    if (deviceClass) doc["device_class"]       = deviceClass;
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::select(char* buf, size_t len,
                          const char* uniqueId, const char* name,
                          const char* cmdTopic,
                          const char* valueTemplate,
                          const char* const* options, size_t optionCount,
                          const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    if (valueTemplate) {
        doc["state_topic"]    = _stateTopic;
        doc["value_template"] = valueTemplate;
    }
    doc["command_topic"]  = cmdTopic;
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    JsonArray opts = doc["options"].to<JsonArray>();
    for (size_t i = 0; i < optionCount; i++) opts.add(options[i]);
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::number(char* buf, size_t len,
                          const char* uniqueId, const char* name,
                          const char* cmdTopic,
                          const char* valueTemplate,
                          float min, float max, float step,
                          const char* unit, const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    doc["command_topic"]  = cmdTopic;
    doc["min"]            = min;
    doc["max"]            = max;
    if (step != 1.0f) doc["step"] = step;
    if (unit)        doc["unit_of_measurement"] = unit;
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::button(char* buf, size_t len,
                          const char* uniqueId, const char* name,
                          const char* cmdTopic, const char* icon) const {
    JsonDocument doc;
    doc["name"]          = name;
    doc["unique_id"]     = uniqueId;
    doc["command_topic"] = cmdTopic;
    doc["payload_press"] = "PRESS";
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::datetime(char* buf, size_t len,
                            const char* uniqueId, const char* name,
                            const char* cmdTopic,
                            const char* valueTemplate,
                            const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    doc["command_topic"]  = cmdTopic;
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::time(char* buf, size_t len,
                        const char* uniqueId, const char* name,
                        const char* cmdTopic,
                        const char* valueTemplate,
                        const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    doc["command_topic"]  = cmdTopic;
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}

bool HaDiscovery::binarySwitch(char* buf, size_t len,
                                const char* uniqueId, const char* name,
                                const char* cmdTopic,
                                const char* valueTemplate,
                                const char* icon) const {
    JsonDocument doc;
    doc["name"]           = name;
    doc["unique_id"]      = uniqueId;
    doc["state_topic"]    = _stateTopic;
    doc["value_template"] = valueTemplate;
    doc["command_topic"]  = cmdTopic;
    doc["payload_on"]     = "ON";
    doc["payload_off"]    = "OFF";
    if (icon)        doc["icon"]               = icon;
    if (_availTopic) doc["availability_topic"] = _availTopic;
    appendDevice(doc.as<JsonObject>(), _device);
    return serializeJson(doc, buf, len) < len;
}
