#ifndef BLE_SERVER_MODULE_H
#define BLE_SERVER_MODULE_H

#include "IModule.h"
#include "BLETelemetryPacket.h"
#include "BleLink.h"
#include "GpsNotifyTracker.h"
#include "ImuBlockPacket.h"
#include "PairingPolicy.h"
#include "RiderInputCore.h"
#include "TelematicsParser.h"
#include "VehicleSignalBlock.h"

#include <atomic>

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

// G1.2 -- Producer/consumer handoff for BLE telematics writes.
// onConnect/onDisconnect/onWrite run in the NimBLE/Bluedroid stack's own FreeRTOS
// task, not the Arduino main loop task. They used to write straight into the shared
// SystemState while the main loop (Nextion/Logger/WiFi) read it concurrently with no
// synchronization -- a real data race on state.telematics. Instead, onWrite() only
// builds a local TelematicsEvent (TelematicsParser.h) and pushes it onto _telematicsQueue, and
// onConnect/onDisconnect only publish the link state (BleLink.h: a queue entry could be lost);
// only update() (running on the main loop task) ever reads them and writes SystemState.

/**
 * @brief Bluetooth Low Energy (BLE) Server module.
 * Streams real-time telemetry packets to connected mobile devices (iOS / Android)
 * and receives smartphone telematics (music track info, turn-by-turn navigation data).
 */
class BLEServerModule : public IProducerModule, public BLEServerCallbacks, public BLECharacteristicCallbacks,
                        public BLESecurityCallbacks {
private:
    BLEServer* _pServer = nullptr;
    BLECharacteristic* _pTxCharacteristic = nullptr;
    BLECharacteristic* _pRxCharacteristic = nullptr;

    BLECharacteristic* _pImuCharacteristic = nullptr;
    BLECharacteristic* _pGpsCharacteristic = nullptr;
    BLE2902* _pGpsCccd = nullptr;

    bool _initialized = false;
    BleLink _link; // written by the BLE stack task, polled by update()
    unsigned long _lastNotify = 0;
    uint8_t _txSeq = 0;  // G3.3 -- rolling telemetry sequence counter (v2 and v4 share it)
    uint8_t _rttIndex = 0; // D-058 -- DID table index of the next telemetry packet's round-trip record
    uint8_t _imuSeq = 0; // rolling IMU block counter
    bool _imuDue = false;
    uint16_t _loggedMtu = 0;

    // IMU samples to stream (D-032), nullptr when the build has no IMU sampler.
    ImuRing* _imuRing = nullptr;
    uint8_t _imuBlock[IMU_BLOCK_MAX_BYTES] = {};

    // GPS blocks (D-060) from state.gps; state.gps.hasFix is never true without a GPS build.
    GpsNotifyTracker _gpsTracker;
    uint8_t _gpsBlock[GPS_BLOCK_BYTES] = {};

    // Rider input blocks (D-047 item 1, D-121 item 5): handlebar push-to-talk events queued by
    // RiderInputModule, notified on a characteristic that exists in every build.
    RiderInputCore* _riderInput = nullptr;
    BLECharacteristic* _pRiderInputCharacteristic = nullptr;
    uint8_t _riderInputBlock[RIDER_INPUT_BLOCK_BYTES] = {};

    // Vehicle-signal blocks (D-066 item 4) from state.vehicleSignals, paged through the DID
    // table (VehicleSignalBlock.h).
    BLECharacteristic* _pVsigCharacteristic = nullptr;
    unsigned long _lastVsigNotify = 0;
    uint8_t _vsigSeq = 0;  // rolling vehicle-signal block counter
    uint8_t _vsigNext = 0; // table index the next period starts at
    uint8_t _vsigBlock[VSIG_BLOCK_MAX_BYTES] = {};

    // Pairing policy (D-157, T28): the window is fed on the main loop task (update()); the
    // security callbacks run on the BLE stack task, so the window state crosses as an atomic.
    // The bond ledger is touched by the stack task only (begin() fills it before advertising).
    PairingWindow _pairingWindow;
    bool _windowLogged = false;
    static std::atomic<bool> s_pairingWindowOpen;
    BondLedger _bondLedger;
    void adoptStoredBonds();

    // Negotiated ATT MTU of the current peer, written by the GATT event handler on the BLE
    // stack task and read by update() on the main loop task.
    static std::atomic<uint16_t> s_peerMtu;
    static void gattsEventHandler(esp_gatts_cb_event_t event, esp_gatt_if_t gattsIf,
                                  esp_ble_gatts_cb_param_t* param);

    void sendTelemetry(const SystemState& state, unsigned long now, uint16_t mtu);
    void sendImuBlocks(uint16_t mtu);
    void sendGpsBlock(const SystemState& state, unsigned long now, uint16_t mtu);
    void sendRiderInputBlock();
    void sendVehicleSignalBlocks(const SystemState& state, unsigned long now, uint16_t mtu);

    QueueHandle_t _telematicsQueue = nullptr;

public:
    explicit BLEServerModule(ImuRing* imuRing = nullptr, RiderInputCore* riderInput = nullptr);
    virtual ~BLEServerModule() {}

    bool begin() override;
    void update(SystemState& state) override;
    bool isHealthy() const override { return _initialized; }

    // BLEServerCallbacks
    void onConnect(BLEServer* pServer) override;
    void onDisconnect(BLEServer* pServer) override;

    // BLECharacteristicCallbacks
    void onWrite(BLECharacteristic* pCharacteristic) override;

    // BLESecurityCallbacks (D-157). Just Works: no passkey exists, the first two never fire.
    uint32_t onPassKeyRequest() override { return 0; }
    void onPassKeyNotify(uint32_t) override {}
    bool onSecurityRequest() override;
    void onAuthenticationComplete(esp_ble_auth_cmpl_t cmpl) override;
    bool onConfirmPIN(uint32_t) override { return false; } // numeric comparison: later, with a display
};

#endif // BLE_SERVER_MODULE_H
