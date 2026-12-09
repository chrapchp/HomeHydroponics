# HomeHydroponics

ESP32-S3 hydroponic controller with dual-core architecture and Home Assistant MQTT integration.

## Features

- Lighting control (SA LED, GC LED) with time-of-day on/off scheduling stored in NVS
- Circulation pump and fan control via on/off duration timers stored in NVS
- Hand-Off-Auto (HOA) for grow lights, seeding lights, heating pad, fan, and circulation pump
- Atlas EZO pH and EC probes (I²C) with calibration and timestamped calibration history
- DS18B20 nutrient solution temperature (OneWire)
- DS3232 RTC with NTP sync via WiFi
- H₂O inlet valve and high-level switch
- Full Home Assistant MQTT discovery (37 entities)

---

## Architecture

```mermaid
%%{init: {'look': 'handDrawn', 'theme': 'neutral', 'flowchart': {'defaultRenderer': 'elk'}}}%%
flowchart LR

    subgraph HW["Hardware · Core 1 (Arduino loop())"]
        direction TB
        PH["Atlas EZO-pH\nAT_001 · I²C 0x63\n'r' cmd · 1000 ms"]
        EC["Atlas EZO-EC\nAT_002 · I²C 0x64\n'r' cmd · 2000 ms"]
        TEMP["DS18B20\nOneWire · 100 ms conv"]
        RTC["DS3232 RTC\nI²C 0x68 · NTP sync"]
        OUT["Outputs\nCirc Pump · Fan\nSA LED · GC LED\nHeating Pad · Valve"]
        NVS["NVS (Preferences)\nHOA states · schedules\ncal timestamps · durations"]
    end

    subgraph IPC["Inter-core (FreeRTOS)"]
        SQ[/"sensorQueue\ndepth 1 · overwrite\nSensorData"/]
        CQ[/"commandQueue\ndepth 8\nCommandData"/]
    end

    subgraph MQTT["MQTT · Core 0 (mqttTask, IDF)"]
        direction TB
        DISC["Discovery\n37 entities · 50 ms/step\nretained publish"]
        STATE["State Publisher\nevery 5 s · JSON blob\naha/hydroponics/state"]
        CMDD["Command Dispatcher\naha/hydroponics/+/cmd\nwildcard subscription"]
    end

    subgraph EXT["External"]
        BROKER[("Mosquitto\n<IP>:1883")]
        HA["Home\nAssistant"]
    end

    %% Core 1 → sensorQueue → Core 0
    PH & EC & TEMP & RTC & OUT & NVS -->|xQueueOverwrite| SQ
    SQ -->|xQueuePeek| STATE

    %% Core 0 → commandQueue → Core 1
    CMDD -->|xQueueSend| CQ
    CQ -->|xQueueReceive| OUT

    %% MQTT broker flows
    DISC -->|retained config| BROKER
    STATE -->|JSON state| BROKER
    BROKER -->|commands| CMDD

    %% LWT
    MQTT -. "aha/hydroponics/avail (LWT)" .-> BROKER

    %% HA ↔ Broker
    BROKER <-->|discovery + state + cmds| HA
```

### Core responsibilities

| | Core 1 — `loop()` | Core 0 — `mqttTask` |
|---|---|---|
| **Pinned to** | Core 1 (Arduino default) | Core 0 (xTaskCreatePinnedToCore) |
| **Owns** | All hardware I/O, sensor polling, HOA state machine, scheduling | All MQTT I/O, HA discovery, JSON state publish, command dispatch |
| **Writes** | `sensorQueue` (xQueueOverwrite) | `commandQueue` (xQueueSend) |
| **Reads** | `commandQueue` (xQueueReceive) | `sensorQueue` (xQueuePeek) |
| **Blocking I/O** | I²C (Atlas, RTC), OneWire, GPIO | TCP/MQTT via IDF esp_mqtt_client (async outbox) |

### MQTT topics

Discovery payload format follows the [Home Assistant MQTT Discovery specification](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery).

| Direction | Topic | Purpose |
|---|---|---|
| Publish (retained) | `homeassistant/<type>/hydroponics/<id>/config` | HA entity discovery (39 entities) |
| Publish | `aha/hydroponics/state` | Full JSON state blob every 5 s |
| Publish (retained) | `aha/hydroponics/avail` | LWT availability (online / offline) |
| Subscribe | `aha/hydroponics/+/cmd` | All command topics (wildcard) |

### Why dual-core?

ArduinoHA's PubSubClient caused TG1WDT crashes on ESP32-S3 from heap spinlock contention between cores during MQTT CONNACK polling. The fix was to move all MQTT work to Core 0 (IDF `esp_mqtt_client`, async outbox) and isolate all hardware I/O on Core 1. The cores share state only through FreeRTOS queues.
