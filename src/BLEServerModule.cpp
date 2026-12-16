#include "BLEServerModule.h"
#include "RiderInputModule.h" // RIDER_PTT_GPIO (pairing window bypass default)
#include <cstring>

// G4.2 -- Real GATT-level security API (Bluedroid, esp32-arduino framework), not NimBLE.
// Verified against the framework headers actually installed for this project:
//   ~/.platformio/packages/framework-arduinoespressif32/libraries/BLE/src/BLESecurity.h
//   .../esp_gap_ble_api.h  (ESP_LE_AUTH_REQ_SC_BOND, ESP_IO_CAP_NONE)
//   .../esp_gatt_defs.h    (ESP_GATT_PERM_WRITE_ENCRYPTED)
// This BLECharacteristic implementation has NO PROPERTY_WRITE_ENC flag -- encryption is
// enforced purely via BLECharacteristic::setAccessPermissions(esp_gatt_perm_t), which is
// GATT-server-side and independent of the ATT PROPERTY_* bits.
#include <BLESecurity.h>

// GATT UUIDs and the MTU the central requests come from vehicle-defs (ble_schema.h,
// D-061); the Device Information Service below is a Bluetooth SIG assigned number.
#define SERVICE_UUID            BLE_GATT_SERVICE_UUID
#define CHARACTERISTIC_UUID_TX  BLE_GATT_TELEMETRY_CHAR_UUID
#define CHARACTERISTIC_UUID_RX  BLE_GATT_TELEMATICS_RX_CHAR_UUID
#define CHARACTERISTIC_UUID_IMU BLE_GATT_IMU_CHAR_UUID
#define CHARACTERISTIC_UUID_GPS BLE_GATT_GPS_CHAR_UUID
#define CHARACTERISTIC_UUID_VSIG BLE_GATT_VEHICLE_SIGNALS_CHAR_UUID
#define CHARACTERISTIC_UUID_RIDER_INPUT BLE_GATT_RIDER_INPUT_CHAR_UUID

// Largest ATT MTU this node accepts; the central asks for BLE_GATT_REQUESTED_MTU (185) and the
// negotiated value is the smaller of the two. It must not be below what the schema promises.
constexpr uint16_t kLocalMaxMtu = 512;
static_assert(kLocalMaxMtu >= BLE_GATT_REQUESTED_MTU, "the node must accept the MTU the central requests");

// Standard Device Information Service UUID (0x180A)
#define DEVICE_INFO_SERVICE_UUID "0000180a-0000-1000-8000-00805f9b34fb"

std::atomic<uint16_t> BLEServerModule::s_peerMtu{BLE_DEFAULT_MTU};
std::atomic<bool> BLEServerModule::s_pairingWindowOpen{false};

// D-157 item 1 / item 2: the node's IO capability is THE one config point. Just Works needs
// NoInputNoOutput; once a bike display exists, change this to ESP_IO_CAP_IO (numeric
// comparison), add ESP_LE_AUTH_REQ_MITM to kPairingAuthMode and answer onConfirmPIN().
constexpr esp_ble_io_cap_t kPairingIoCap = ESP_IO_CAP_NONE;
constexpr esp_ble_auth_req_t kPairingAuthMode = ESP_LE_AUTH_REQ_SC_BOND; // LE Secure Connections + bonding

// Precondition of the pairing window: key on. This node has no key/KL15 input yet, so it is
// "node powered" (see PairingPolicy.h; TODO(T28) source signal: ignition sense / rt-core key state).
constexpr bool kPairingKeyOnPlaceholder = true;

// Bring-up escape hatch: without the handlebar button (RIDER_PTT_GPIO = -1, pin not chosen,
// Q-034) the window can never open, so no new phone could pair. Defaults to open in exactly that
// case, with a warning at boot; once the pin is set the policy is enforced. -D CONN_PAIRING_ALWAYS_OPEN=0/1 overrides.
#ifndef CONN_PAIRING_ALWAYS_OPEN
#define CONN_PAIRING_ALWAYS_OPEN (RIDER_PTT_GPIO < 0)
#endif

namespace {
// The GPS block's error base: the counters only grow, see GpsErrorCounters.
GpsErrorCounters gpsErrorCounters(const GpsStatus& gps) {
    GpsErrorCounters counters = {gps.checksumErrors + gps.lengthErrors, gps.uartOverflows};
    return counters;
}
} // namespace

BLEServerModule::BLEServerModule(ImuRing* imuRing, RiderInputCore* riderInput)
    : _imuRing(imuRing), _riderInput(riderInput) {}

// BLE stack task context. The central starts the MTU exchange (vehicle-mobile requests
// 185); until then, and for every new connection, the ATT default of 23 applies.
void BLEServerModule::gattsEventHandler(esp_gatts_cb_event_t event, esp_gatt_if_t gattsIf,
                                        esp_ble_gatts_cb_param_t* param) {
    (void)gattsIf;
    switch (event) {
        case ESP_GATTS_CONNECT_EVT:
        case ESP_GATTS_DISCONNECT_EVT:
            s_peerMtu.store(BLE_DEFAULT_MTU, std::memory_order_relaxed);
            break;
        case ESP_GATTS_MTU_EVT:
            s_peerMtu.store(param->mtu.mtu, std::memory_order_relaxed);
            break;
        default:
            break;
    }
}

bool BLEServerModule::begin() {
    // Initialize BLE Device with the largest MTU this node accepts (kLocalMaxMtu)
    BLEDevice::init("Honda-CL250-Telemetry");
    BLEDevice::setMTU(kLocalMaxMtu);
    BLEDevice::setCustomGattsHandler(&BLEServerModule::gattsEventHandler);

    // G4.2 -- BLE access control: the RX (write) characteristic accepts phone-controlled
    // strings (song title/artist, nav data) that end up on the rider's Nextion dashboard.
    // Without this, ANY BLE device in range can write to it without ever pairing. This
    // forces bonding + link encryption before a write is accepted; onWrite() will simply
    // never fire for an unbonded/unencrypted peer (the stack rejects the ATT write itself).
    //
    // IO capability is ESP_IO_CAP_NONE ("Just Works" pairing) because this board has no
    // display or keypad to show/enter a 6-digit passkey -- it's the only realistic option
    // for this hardware. Just Works still requires the OS-level pairing/bonding dialog and
    // encrypts the link, but it does NOT protect against a man-in-the-middle during the
    // initial pairing (no ESP_LE_AUTH_REQ_MITM). That tradeoff is acceptable here: the goal
    // is to stop opportunistic/unpaired writes from strangers in BLE range, not to defend
    // against an active attacker during the one-time pairing handshake.
    //
    // UX note: because bonding is now mandatory, the phone app (vehicle-mobile) will see an
    // OS-level "Pair with Honda-CL250-Telemetry?" prompt on first connection. No mobile
    // code change is required -- the OS Bluetooth stack triggers this pairing dialog
    // automatically in response to the peripheral's security requirements.
    // Heap use (PLATFORM-RULES 5 "avoided elsewhere"): the Arduino-ESP32 BLE API only
    // accepts heap-allocated BLESecurity/BLE2902 objects. They are created once in
    // begin(), never freed or re-allocated, and this is not a safety path.
    BLESecurity* pSecurity = new BLESecurity();
    // D-157 / T28: pairing is accepted only inside the pairing window (onSecurityRequest);
    // bonded phones re-encrypt with their stored key, and the bond list is capped at 4.
    pSecurity->setAuthenticationMode(kPairingAuthMode);
    pSecurity->setCapability(kPairingIoCap);
    pSecurity->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    pSecurity->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    pSecurity->setKeySize(16);

    BLEDevice::setSecurityCallbacks(this);
    adoptStoredBonds();
#if CONN_PAIRING_ALWAYS_OPEN
    s_pairingWindowOpen.store(true, std::memory_order_relaxed);
    Serial.println("[BLE WARNING] Pairing window bypass: no handlebar button (RIDER_PTT_GPIO unset), any phone may pair.");
#endif

    // Create BLE Server instance
    _pServer = BLEDevice::createServer();
    _pServer->setCallbacks(this);

    // 1. Create Standard Device Information Service (0x180A)
    BLEService* pInfoService = _pServer->createService(BLEUUID(DEVICE_INFO_SERVICE_UUID));
    
    // Manufacturer Name String (0x2A29)
    BLECharacteristic* pMfgChar = pInfoService->createCharacteristic(
        BLEUUID((uint16_t)0x2A29),
        BLECharacteristic::PROPERTY_READ
    );
    pMfgChar->setValue("Honda Telemetry Labs");

    // Model Number String (0x2A24)
    BLECharacteristic* pModelChar = pInfoService->createCharacteristic(
        BLEUUID((uint16_t)0x2A24),
        BLECharacteristic::PROPERTY_READ
    );
    pModelChar->setValue("CL250-v1.0");

    pInfoService->start();

    // 2. Create Custom Telemetry Service
    BLEService* pService = _pServer->createService(SERVICE_UUID);

    // Create Telemetry TX (Notify) Characteristic
    _pTxCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_TX,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    _pTxCharacteristic->addDescriptor(new BLE2902()); // one-time, see begin() note on heap use

    // IMU block (Notify) Characteristic, D-032. Present even without a sensor so the phone
    // sees a stable GATT table; it just never notifies then.
    _pImuCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_IMU,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    _pImuCharacteristic->addDescriptor(new BLE2902()); // one-time, see begin() note on heap use

    // GPS block (Notify) Characteristic, D-060. Present in every build, like the IMU one; it
    // only notifies once state.gps has a NAV-PVT (CONN_GPS=1 with confirmed pins).
    // Speed + heading rebuild the route's shape by dead reckoning (D-060 item 5), so unlike
    // telemetry and IMU, subscribing needs a bonded, encrypted link (as the G4.2 RX write):
    // the CCCD only accepts encrypted writes and the value only encrypted reads. onConnect()
    // clears the CCCD, so a subscription never carries over to the next peer.
    _pGpsCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_GPS,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    _pGpsCharacteristic->setAccessPermissions(ESP_GATT_PERM_READ_ENCRYPTED);
    _pGpsCccd = new BLE2902(); // one-time, see begin() note on heap use
    _pGpsCccd->setAccessPermissions(ESP_GATT_PERM_READ_ENCRYPTED | ESP_GATT_PERM_WRITE_ENCRYPTED);
    _pGpsCharacteristic->addDescriptor(_pGpsCccd);

    // Vehicle-signal block (Notify) Characteristic, D-066 item 4: every DID of the tester's
    // table, keyed by DID. Engine data like telemetry, so no encryption requirement.
    _pVsigCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_VSIG,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    _pVsigCharacteristic->addDescriptor(new BLE2902()); // one-time, see begin() note on heap use

    // Rider input block (Notify) Characteristic, D-047 item 1 / D-121 item 5: the handlebar
    // push-to-talk button events for the phone's voice session. Present in every build; it only
    // notifies when RIDER_PTT_GPIO is set. Informational only (nothing safety-related reads
    // it), so like telemetry it needs no encryption.
    _pRiderInputCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_RIDER_INPUT,
        BLECharacteristic::PROPERTY_NOTIFY
    );
    _pRiderInputCharacteristic->addDescriptor(new BLE2902()); // one-time, see begin() note on heap use

    // Create Telematics RX (Write) Characteristic
    _pRxCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID_RX,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR
    );
    // G4.2 -- require an encrypted (bonded) link to write here. This framework's
    // BLECharacteristic has no PROPERTY_WRITE_ENC bit; encryption is enforced solely via
    // the GATT access permission below. Deliberately NOT OR'd with ESP_GATT_PERM_WRITE --
    // that would still permit plaintext writes and defeat the purpose.
    _pRxCharacteristic->setAccessPermissions(ESP_GATT_PERM_WRITE_ENCRYPTED);
    _pRxCharacteristic->setCallbacks(this);

    pService->start();

    // 3. Configure Fast Auto-Advertising for iOS & Android
    BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setScanResponse(true);
    pAdvertising->setMinPreferred(0x06); // Preferred connection interval for fast iPhone pairing
    pAdvertising->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    // G1.2: depth 8 is comfortably more than one event per BLE stack callback burst
    // (connect/disconnect + a handful of telematics writes) between two main-loop passes.
    _telematicsQueue = xQueueCreate(8, sizeof(TelematicsEvent));
    if (_telematicsQueue == nullptr) {
        Serial.println("[BLE ERROR] Failed to create telematics event queue!");
    }

    _initialized = true;
    return true;
}

// BLE stack task. A pairing request reaches here only from a device the node holds no bond
// for (a bonded one re-encrypts with its stored key and sends none), so the window decides.
bool BLEServerModule::onSecurityRequest() {
    bool allowed = pairingRequestAllowed(s_pairingWindowOpen.load(std::memory_order_relaxed));
    Serial.println(allowed ? "[BLE] Pairing request accepted (window open)."
                           : "[BLE] Pairing request refused (window closed).");
    return allowed;
}

// BLE stack task. A new bond beyond the cap of 4 drops the oldest one from the stack's store.
void BLEServerModule::onAuthenticationComplete(esp_ble_auth_cmpl_t cmpl) {
    if (!cmpl.success) {
        return;
    }
    uint8_t evicted[BondLedger::ADDR_BYTES];
    if (_bondLedger.onBonded(cmpl.bd_addr, evicted)) {
        esp_ble_remove_bond_device(evicted);
        Serial.println("[BLE] Bond list full (4): the oldest bond was dropped.");
    }
}

// begin(): the stack's stored bonds become the ledger (its list order is the only age left).
// A store above the cap (written by an older build) is cut down to 4 at once.
void BLEServerModule::adoptStoredBonds() {
    int total = esp_ble_get_bond_device_num();
    if (total <= 0) {
        return;
    }
    esp_ble_bond_dev_t list[PAIRING_BOND_CAP + 8u]; // stack, bounded; surplus beyond it is ignored
    int count = (total > (int)(sizeof(list) / sizeof(list[0]))) ? (int)(sizeof(list) / sizeof(list[0])) : total;
    if (esp_ble_get_bond_device_list(&count, list) != ESP_OK) {
        return;
    }
    // Newest last: keep the last PAIRING_BOND_CAP entries, remove the older surplus.
    for (int i = 0; i < count; i++) {
        if (!_bondLedger.adopt(list[i].bd_addr)) {
            uint8_t oldest[BondLedger::ADDR_BYTES];
            if (_bondLedger.onBonded(list[i].bd_addr, oldest)) {
                esp_ble_remove_bond_device(oldest);
            }
        }
    }
}

void BLEServerModule::onConnect(BLEServer* pServer) {
    // Runs on the BLE stack task -- do not touch SystemState here, just enqueue.
    // The BLE2902 value outlives the connection: clear the GPS subscription before the new
    // peer can use it (this task also handles CCCD writes, so they cannot interleave).
    if (_pGpsCccd) {
        _pGpsCccd->setNotifications(false);
    }
    TelematicsEvent evt;
    evt.type = TelematicsEventType::CONNECTION;
    evt.connected = true;
    if (_telematicsQueue) {
        xQueueSend(_telematicsQueue, &evt, 0);
    }
}

void BLEServerModule::onDisconnect(BLEServer* pServer) {
    TelematicsEvent evt;
    evt.type = TelematicsEventType::CONNECTION;
    evt.connected = false;
    if (_telematicsQueue) {
        xQueueSend(_telematicsQueue, &evt, 0);
    }
}

void BLEServerModule::onWrite(BLECharacteristic* pCharacteristic) {
    // Runs on the BLE stack task -- parse into a local, stack-only event and enqueue it.
    // SystemState itself is only ever written from update() on the main loop task.
    // E-25 (3): the ATT value is parsed in place (fixed-size, no heap, no std::string,
    // no sscanf); getLength() bounds every read, the value has no NUL terminator.
    if (!_telematicsQueue || pCharacteristic == nullptr) {
        return;
    }

    TelematicsEvent evt;
    if (!parseTelematicsWrite(pCharacteristic->getData(), pCharacteristic->getLength(), evt)) {
        return; // empty, malformed, all fields out of range or the write was too long
    }
    xQueueSend(_telematicsQueue, &evt, 0);
}

void BLEServerModule::update(SystemState& state) {
    unsigned long now = millis();

    // Drain every queued BLE-stack-task event here, on the main loop task -- the only
    // place SystemState.telematics and _deviceConnected are written (G1.2).
    if (_telematicsQueue) {
        TelematicsEvent evt;
        while (xQueueReceive(_telematicsQueue, &evt, 0) == pdTRUE) {
            if (evt.type == TelematicsEventType::CONNECTION) {
                _deviceConnected = evt.connected;
                state.telematics.phoneConnected = evt.connected;
                if (evt.connected) {
                    _vsigNext = 0; // a new peer gets the table from its start
                    _gpsTracker.arm(state.gps.navPvtCount, gpsErrorCounters(state.gps));
                } else {
                    _gpsTracker.disarm();
                }
            } else {
                if (evt.hasSong)     strncpy(state.telematics.songTitle, evt.songTitle, sizeof(state.telematics.songTitle) - 1);
                if (evt.hasArtist)   strncpy(state.telematics.artistName, evt.artistName, sizeof(state.telematics.artistName) - 1);
                if (evt.hasDistance) state.telematics.navDistance = evt.navDistance;
                if (evt.hasIcon)     state.telematics.navIconID = evt.navIconID;
            }
        }
    }

    // Stream telemetry and IMU blocks at 10 Hz. Notifications are queued to the BLE stack
    // task and never wait for the phone, so this cannot hold up the CAN poller.
    if (_deviceConnected && (now - _lastNotify >= 100)) {
        _lastNotify = now;
        uint16_t mtu = s_peerMtu.load(std::memory_order_relaxed);
        if (mtu != _loggedMtu) {
            _loggedMtu = mtu;
            Serial.printf("[BLE] Peer MTU %u: telemetry v%u, %u IMU samples per block, GPS blocks %s, "
                "%u vehicle-signal records per block.\n",
                mtu, telemetryVersionForMtu(mtu), imuSamplesPerBlock(mtu),
                blePayloadLimit(mtu) >= GPS_BLOCK_BYTES ? "on" : "suspended",
                vsigRecordsPerBlock(blePayloadLimit(mtu)));
        }
        sendTelemetry(state, now, mtu);
        _imuDue = true;
    } else if (_deviceConnected && _imuDue) {
        // IMU blocks go out on the pass after the telemetry notify, so one loop pass never
        // carries more than IMU_MAX_BLOCKS_PER_NOTIFY notifications (CAN poller timing).
        _imuDue = false;
        sendImuBlocks(s_peerMtu.load(std::memory_order_relaxed));
    } else if (_deviceConnected && (now - _lastVsigNotify >= BLE_VSIG_NOTIFY_PERIOD_MS)) {
        // D-066 item 4: vehicle-signal blocks on a pass of their own, at most
        // BLE_VSIG_MAX_BLOCKS_PER_PERIOD (3) notifications, like the IMU pass (D-053).
        _lastVsigNotify = now;
        sendVehicleSignalBlocks(state, now, s_peerMtu.load(std::memory_order_relaxed));
    } else if (_deviceConnected && _riderInput && _riderInput->pending()) {
        // A button event is rare: one block on a pass of its own, so a pass still carries at
        // most IMU_MAX_BLOCKS_PER_NOTIFY notifications (D-053). GPS follows on the next pass.
        sendRiderInputBlock();
    } else if (_deviceConnected) {
        // GPS comes after telemetry and IMU in this chain, so a pass still carries at most
        // IMU_MAX_BLOCKS_PER_NOTIFY notifications (D-053). One block per NAV-PVT, at most one
        // per pass; GpsNotifyTracker spaces them and keeps a held PVT for a later pass.
        sendGpsBlock(state, now, s_peerMtu.load(std::memory_order_relaxed));
    } else if (!_deviceConnected && _imuRing) {
        // Nobody to send to: a new connection starts with fresh samples and no old events.
        _imuRing->clear();
        _imuRing->takeEvents();
    }

    // D-157: feed the pairing window from the debounced handlebar button.
#if !CONN_PAIRING_ALWAYS_OPEN
    if (_riderInput) {
        _pairingWindow.update(kPairingKeyOnPlaceholder, _riderInput->buttonDown(), (uint32_t)now);
        bool open = _pairingWindow.isOpen();
        s_pairingWindowOpen.store(open, std::memory_order_relaxed);
        if (open != _windowLogged) {
            _windowLogged = open;
            Serial.println(open ? "[BLE] Pairing window open (60 s)." : "[BLE] Pairing window closed.");
        }
    }
#endif

    if (!_deviceConnected && _riderInput) {
        _riderInput->clear(); // button events are for the current peer only, never replayed
    }

    // Auto-restart BLE advertising upon disconnection so phone can reconnect. Waits 500 ms
    // without blocking the loop (the legacy delay(500) stalled the CAN poller).
    if (!_deviceConnected && _oldDeviceConnected) {
        if (_disconnectedAtMs == 0) {
            _disconnectedAtMs = now == 0 ? 1 : now;
        } else if (now - _disconnectedAtMs >= 500) {
            _pServer->startAdvertising();
            _oldDeviceConnected = _deviceConnected;
            _disconnectedAtMs = 0;
        }
    }

    if (_deviceConnected && !_oldDeviceConnected) {
        _oldDeviceConnected = _deviceConnected;
        _disconnectedAtMs = 0;
    }
}

void BLEServerModule::sendTelemetry(const SystemState& state, unsigned long now, uint16_t mtu) {
    // Never larger than MTU - 3 (the stack would silently truncate it): below the v4 size
    // the v2 fallback goes out instead. Both share the sequence counter. The round-trip
    // record (D-058) rotates through the DID table, one DID per packet.
    const uint32_t rttIndex = _rttIndex;
    _rttIndex = (uint8_t)((_rttIndex + 1u) % VEHICLE_CL250_DID_COUNT);
    if (telemetryVersionForMtu(mtu) == BLE_PACKET_VERSION) {
        BLETelemetryPacketV4 packet = buildTelemetryPacketV4(state, _txSeq++, (uint32_t)now, rttIndex);
        _pTxCharacteristic->setValue(reinterpret_cast<uint8_t*>(&packet), sizeof(packet));
    } else {
        BLETelemetryPacketV2 packet = buildTelemetryPacketV2(state, _txSeq++);
        _pTxCharacteristic->setValue(reinterpret_cast<uint8_t*>(&packet), sizeof(packet));
    }
    _pTxCharacteristic->notify();
}

void BLEServerModule::sendImuBlocks(uint16_t mtu) {
    if (_imuRing == nullptr) {
        return;
    }
    uint8_t samplesPerBlock = imuSamplesPerBlock(mtu);
    if (samplesPerBlock == 0) {
        // MTU too small: suspended; the receiver sees the lost samples as an index gap.
        _imuRing->clear();
        _imuRing->takeEvents();
        return;
    }
    // Events are taken only when a block will carry them, so none is lost on an empty pass.
    uint8_t events = _imuRing->size() > 0 ? _imuRing->takeEvents() : 0;
    for (uint8_t i = 0; i < IMU_MAX_BLOCKS_PER_NOTIFY; i++) {
        size_t len = packImuBlock(*_imuRing, samplesPerBlock, _imuSeq, events,
                                  _imuBlock, sizeof(_imuBlock));
        if (len == 0) {
            break;
        }
        _imuSeq++;
        events = 0; // reported once, with the first block after the event
        _pImuCharacteristic->setValue(_imuBlock, len);
        _pImuCharacteristic->notify();
    }
}

void BLEServerModule::sendVehicleSignalBlocks(const SystemState& state, unsigned long now, uint16_t mtu) {
    // Reads state.vehicleSignals only (the tester's bookkeeping); one record still fits the
    // default MTU, so the block is never suspended, a small MTU only pages more slowly.
    VsigPeriodPlan plan = planVehicleSignalPeriod(_vsigNext, vsigRecordsPerBlock(blePayloadLimit(mtu)));
    for (uint8_t b = 0; b < plan.blocks; b++) {
        size_t len = packVehicleSignalBlock(state.vehicleSignals, plan.first[b], plan.count[b], _vsigSeq,
                                            (uint32_t)now, _vsigBlock, sizeof(_vsigBlock));
        if (len == 0) {
            return;
        }
        _vsigSeq++;
        _vsigNext = (uint8_t)((plan.first[b] + plan.count[b]) % VEHICLE_CL250_DID_COUNT);
        _pVsigCharacteristic->setValue(_vsigBlock, len);
        _pVsigCharacteristic->notify();
    }
}

void BLEServerModule::sendGpsBlock(const SystemState& state, unsigned long now, uint16_t mtu) {
    // state.gps is the copy GpsModule::update() takes from the GPS task's seqlock (D-060
    // item 2: the seqlock copy happens there, every 50 ms); this only reads that copy, so
    // nothing here touches the UART or parses UBX. No latitude/longitude exists to send.
    const GpsStatus& gps = state.gps;
    GpsNotifyDecision d = _gpsTracker.step(gps.hasFix, gps.fix, gps.navPvtCount, gpsErrorCounters(gps),
                                           (uint32_t)now, blePayloadLimit(mtu));
    if (d.action != GpsNotifyAction::SEND) {
        return; // SKIP_MTU: seq already advanced, the receiver sees the gap
    }
    size_t len = packGpsBlock(gps.fix, d.seq, d.flags, _gpsBlock, sizeof(_gpsBlock));
    if (len == 0) {
        return;
    }
    _pGpsCharacteristic->setValue(_gpsBlock, len);
    _pGpsCharacteristic->notify();
}

void BLEServerModule::sendRiderInputBlock() {
    // The block is 8 bytes: it fits the default MTU, so there is no MTU check.
    size_t len = _riderInput->popBlock(_riderInputBlock, sizeof(_riderInputBlock));
    if (len == 0) {
        return;
    }
    _pRiderInputCharacteristic->setValue(_riderInputBlock, len);
    _pRiderInputCharacteristic->notify();
}
