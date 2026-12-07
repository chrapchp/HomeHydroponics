# Pre-build patch: guards HAMqtt::onConnectedLogic() against TG1WDT crashes.
#
# Root cause: during MQTT connect (and on homeassistant/status=online re-announce), each entity
# publishes discovery+availability+state in onMqttConnected(). With many entities, the rapid
# malloc/free from Arduino task (Core 1) holds the heap spinlock almost continuously.
# ppTask (Core 0) calls heap_caps_malloc for a WiFi pbuf, disables Core 0 interrupts, and spins
# waiting for the spinlock. If it spins >300ms, TG1WDT fires.
#
# Two independent patches:
#
# 1. BURST GUARD (wifi-burst-guard-v5): delay(30) between each entity's onMqttConnected() call.
#    Gives Core 0 a 30ms guaranteed window per entity to acquire the heap spinlock.
#    11 entities x 30ms = 330ms total latency per burst — acceptable.
#    v1 (yield x1): barely helped — vTaskDelay(0) is a context-switch hint, not a timed sleep.
#    v2 (yield x5): same problem; Core 0 still can't guarantee spinlock acquisition.
#    v4 (delay 10): not enough once entity metadata (name/icon/unit) is set — larger JSON payloads
#                   fill the TCP send buffer mid-burst, causing lwIP blocking-write which holds the
#                   heap spinlock through many rapid internal malloc/free cycles. 10ms window is
#                   insufficient under first-boot WiFi overhead + lwIP TCP backpressure.
#    v3 (delay 2): 2ms per entity. First burst survives; second burst (HA status=online at ~8s)
#                  still crashes on first boot under heavier WiFi stack init overhead.
#    v4 (delay 10): 10ms per entity. First burst stable; second burst still crashes first boot.
#
# 2. COOLDOWN (wifi-burst-cooldown-v4): suppress re-triggers of onConnectedLogic() within 30s
#    of the last burst. homeassistant/status=online is a retained message delivered by the broker
#    immediately after subscribe, AND HA re-publishes it ~7-8s after processing discoveries.
#    Either path triggers a second full burst while first-boot WiFi ROM init is still active,
#    raising heap contention past the point where delay(10) alone is sufficient.
#    30s cooldown blocks this window without meaningfully delaying HA restart recovery.

import os

Import('env')

COOLDOWN_MARKER = 'wifi-burst-cooldown-v4'
BURST_MARKER    = 'wifi-burst-guard-v5'

COOLDOWN_TARGET  = 'void HAMqtt::onConnectedLogic()\n{\n    if (_connectedCallback) {'
COOLDOWN_REPLACE = (
    'void HAMqtt::onConnectedLogic()\n'
    '{\n'
    '    static uint32_t _lastBurstAt = 0; // wifi-burst-cooldown-v4\n'
    '    if (_lastBurstAt != 0 && (millis() - _lastBurstAt) < 30000UL) return; // wifi-burst-cooldown-v4\n'
    '    _lastBurstAt = millis(); // wifi-burst-cooldown-v4\n'
    '    if (_connectedCallback) {'
)

BURST_TARGET     = '        _devicesTypes[i]->onMqttConnected();'
BURST_INSERT_NEW = '        delay(30); // wifi-burst-guard-v5'
BURST_OLD_INSERTS = [
    '        delay(10); // wifi-burst-guard-v4',
    '        delay(2); // wifi-burst-guard-v3-old',
    '        delay(2); // wifi-burst-guard-v3',
    '        for (uint8_t j = 0; j < 5; j++) yield(); // wifi-burst-guard-v2',
    '        yield(); // wifi-burst-guard',
]

libdeps = env.subst('$PROJECT_LIBDEPS_DIR')
if os.path.isdir(libdeps):
    for root, _dirs, files in os.walk(libdeps):
        if 'home-assistant-integration' not in root:
            continue
        for fname in files:
            if fname != 'HAMqtt.cpp':
                continue
            fpath = os.path.join(root, fname)
            with open(fpath, 'r') as f:
                content = f.read()

            already_cooldown = COOLDOWN_MARKER in content
            already_burst    = BURST_MARKER    in content
            if already_cooldown and already_burst:
                break  # fully patched

            modified = content

            # Patch 1: upgrade or insert burst guard
            if not already_burst:
                replaced = False
                for old in BURST_OLD_INSERTS:
                    if old in modified:
                        modified = modified.replace(old, BURST_INSERT_NEW, 1)
                        replaced = True
                        break
                if not replaced:
                    if BURST_TARGET in modified:
                        modified = modified.replace(
                            BURST_TARGET,
                            BURST_TARGET + '\n' + BURST_INSERT_NEW,
                            1
                        )
                    else:
                        print('\n[patch_hamqtt] WARNING: burst guard target not found in ' + fpath + '\n')

            # Patch 2: insert cooldown at function entry
            if not already_cooldown:
                if COOLDOWN_TARGET in modified:
                    modified = modified.replace(COOLDOWN_TARGET, COOLDOWN_REPLACE, 1)
                else:
                    print('\n[patch_hamqtt] WARNING: cooldown target not found in ' + fpath + '\n')

            if modified != content:
                with open(fpath, 'w') as f:
                    f.write(modified)
                patches = []
                if not already_burst:    patches.append('burst-guard-v4')
                if not already_cooldown: patches.append('cooldown-v4')
                print('\n[patch_hamqtt] Applied ' + ', '.join(patches) + ' to ' + fpath + '\n')
            break
