#pragma once

#include <functional>
#include <atomic>
#include <cstdint>
#include <cstddef>
#include <cstring>

extern "C" {
#include "mqtt_client.h"
}

// MQTT client wrapper using ESP-IDF esp_mqtt_client.
//
// The IDF client runs MQTT in its own internal FreeRTOS task. All TCP/lwIP
// operations happen there, not in the calling task (Core 1 / Arduino loop).
// This eliminates the cross-core heap spinlock contention that crashes
// PubSubClient on ESP32-S3 with many entities.
//
// Key design decisions:
//   - publish() calls esp_mqtt_client_enqueue(store=true): enqueues to outbox;
//     the MQTT task sends asynchronously. Safe to call from any task.
//   - Command callbacks run in the MQTT task context. Keep them short —
//     write a flag/variable and act on it in loop() if needed.
//   - wasJustConnected() is the hook for publishing discovery from loop().
class MqttHa {
public:
    // payload: null-terminated C string; len: used only for non-null-terminated data
    using CommandCb   = std::function<void(const char* payload, uint16_t len)>;
    using ConnectedCb = std::function<void()>;

    // broker: IP or hostname as null-terminated string (must outlive this object)
    MqttHa(const char* broker, uint16_t port, const char* clientId);
    ~MqttHa();

    // Set broker credentials (optional; call before begin())
    void setAuth(const char* user, const char* pass);

    // Configure LWT + publish 'onlineMsg' on each connect
    void setAvailability(const char* topic,
                         const char* onlineMsg  = "online",
                         const char* offlineMsg = "offline");

    // Callback fired immediately after MQTT connect (runs in MQTT task context)
    void onConnected(ConnectedCb cb);

    // Register a command topic and its handler (up to kMaxCmdTopics)
    bool onCommand(const char* topic, CommandCb cb);

    // Subscribe with a single MQTT wildcard instead of one topic per command.
    // Wildcard must cover all registered command topics (e.g. "aha/hydro/+/cmd").
    // Reduces _onConnected() from N calloc calls to 1; prevents TLSF corruption
    // in debug builds when N is large.
    void setCommandWildcard(const char* wildcard) { _cmdWildcard = wildcard; }

    // Start the MQTT client; call after WiFi is up
    bool begin();

    bool isConnected() const;

    // Returns true once per reconnect event; safe to poll from loop()
    bool wasJustConnected();

    // Enqueue a publish to the MQTT task outbox (non-blocking, any task safe)
    // Returns message ID >= 0 on success, -1 on error, -2 if outbox full
    int publish(const char* topic, const char* payload,
                bool retain = false, int qos = 0);

private:
    static void _eventHandler(void* arg, esp_event_base_t base,
                               int32_t eventId, void* eventData);
    void _onEvent(esp_mqtt_event_handle_t event);
    void _onConnected();
    void _onData(const char* topic, int topicLen,
                 const char* data,  int dataLen);

    const char* _broker;
    uint16_t    _port;
    const char* _clientId;
    const char* _user           = nullptr;
    const char* _pass           = nullptr;
    const char* _availTopic     = nullptr;
    const char* _availOnline    = "online";
    const char* _availOffline   = "offline";
    const char* _cmdWildcard    = nullptr;

    esp_mqtt_client_handle_t  _client = nullptr;
    std::atomic<bool>         _connected{false};
    std::atomic<bool>         _justConnected{false};
    ConnectedCb               _connectedCb;

    static constexpr size_t kMaxCmdTopics = 32;
    struct CmdEntry { const char* topic; CommandCb cb; };
    CmdEntry _cmds[kMaxCmdTopics];
    size_t   _cmdCount = 0;
};


// Builds Home Assistant MQTT Discovery JSON payloads.
// Discovery format: https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery
//
// All entity states are sourced from a single shared stateTopic (JSON payload).
// Command topics are per-entity.
//
// Typical flow per entity:
//   char buf[512], topic[96];
//   disco.sensor(buf, sizeof(buf), "my_id", "My Sensor",
//                "{{ value_json.myKey }}", "°C");
//   HaDiscovery::configTopic(topic, sizeof(topic), "sensor", nodeId, "my_id");
//   haClient.publish(topic, buf, /*retain=*/true);
class HaDiscovery {
public:
    struct Device {
        const char* identifier;
        const char* name;
        const char* manufacturer = nullptr;
        const char* model        = nullptr;
        const char* swVersion    = nullptr;
    };

    HaDiscovery(Device device,
                const char* stateTopic,
                const char* availTopic = nullptr);

    // Build "homeassistant/<type>/<nodeId>/<uniqueId>/config" topic string
    // Returns true on success, false if buf is too small
    static bool configTopic(char* buf, size_t len,
                            const char* type, const char* nodeId,
                            const char* uniqueId);

    // Numeric sensor: value sourced from stateTopic JSON via valueTemplate
    // displayPrecision >= 0 adds suggested_display_precision to the payload
    bool sensor(char* buf, size_t len,
                const char* uniqueId, const char* name,
                const char* valueTemplate,
                const char* unit             = nullptr,
                const char* deviceClass      = nullptr,
                const char* icon             = nullptr,
                int         displayPrecision = -1) const;

    // Binary sensor: valueTemplate must yield "ON" or "OFF"
    bool binarySensor(char* buf, size_t len,
                      const char* uniqueId, const char* name,
                      const char* valueTemplate,
                      const char* deviceClass = nullptr,
                      const char* icon        = nullptr) const;

    // Select entity with a fixed options list.
    // Pass nullptr for valueTemplate to omit state_topic (optimistic mode).
    bool select(char* buf, size_t len,
                const char* uniqueId, const char* name,
                const char* cmdTopic,
                const char* valueTemplate,
                const char* const* options, size_t optionCount,
                const char* icon = nullptr) const;

    // Numeric input (HA number entity)
    bool number(char* buf, size_t len,
                const char* uniqueId, const char* name,
                const char* cmdTopic,
                const char* valueTemplate,
                float min, float max, float step = 1.0f,
                const char* unit = nullptr,
                const char* icon = nullptr) const;

    // Momentary button (command only, no state feedback)
    bool button(char* buf, size_t len,
                const char* uniqueId, const char* name,
                const char* cmdTopic,
                const char* icon = nullptr) const;

    // On/off switch (state + command)
    bool binarySwitch(char* buf, size_t len,
                      const char* uniqueId, const char* name,
                      const char* cmdTopic,
                      const char* valueTemplate,
                      const char* icon = nullptr) const;

    // HA datetime entity (read + write)
    // State valueTemplate must yield UTC ISO 8601: "YYYY-MM-DDTHH:MM:SS+00:00"
    // HA converts to its configured timezone for display; commands arrive as UTC ISO 8601
    bool datetime(char* buf, size_t len,
                  const char* uniqueId, const char* name,
                  const char* cmdTopic,
                  const char* valueTemplate,
                  const char* icon = nullptr) const;

    // HA time-of-day entity (HH:MM:SS state + command)
    bool time(char* buf, size_t len,
              const char* uniqueId, const char* name,
              const char* cmdTopic,
              const char* valueTemplate,
              const char* icon = nullptr) const;

private:
    Device      _device;
    const char* _stateTopic;
    const char* _availTopic;
};
