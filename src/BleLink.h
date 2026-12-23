#ifndef BLE_LINK_H
#define BLE_LINK_H

#include <stdint.h>
#include <atomic>

// Time between a lost connection and the restart of advertising. The loop never waits for it.
constexpr uint32_t BLE_ADV_RESTART_DELAY_MS = 500u;

/**
 * @brief Connection state between the BLE stack task and the main loop, and the decision when
 * advertising must start again. Pure: no BLE include, no heap; BLEServerModule is the glue.
 *
 * The stack stops advertising on every connection and never restarts it, so a disconnect the
 * loop does not notice leaves the node invisible until the next reset. The stack task therefore
 * publishes one atomic word (a change counter plus the current state) instead of a queue entry:
 * it cannot be lost to a full queue, and a connection that came and went between two loop passes
 * still shows up as a change.
 */
class BleLink {
public:
    enum class Change : uint8_t {
        NONE,
        CONNECTED,    // a peer is connected, and it is not the one of the previous poll()
        DISCONNECTED, // nobody is connected any more (or a short connection was missed)
    };

    // BLE stack task (the only writer).
    void onConnect() { publish(1u); }
    void onDisconnect() { publish(0u); }

    // Main loop, once per pass.
    Change poll(uint32_t nowMs) {
        const uint32_t word = _word.load(std::memory_order_acquire);
        if (word == _seen) {
            return Change::NONE;
        }
        _seen = word;
        _restartPending = !connected();
        _lostAtMs = nowMs;
        return connected() ? Change::CONNECTED : Change::DISCONNECTED;
    }

    // Main loop: the state as of the last poll().
    bool connected() const { return (_seen & 1u) != 0u; }

    // Main loop: true once per lost connection, BLE_ADV_RESTART_DELAY_MS after it was seen.
    bool advertisingDue(uint32_t nowMs) {
        if (!_restartPending || (uint32_t)(nowMs - _lostAtMs) < BLE_ADV_RESTART_DELAY_MS) {
            return false;
        }
        _restartPending = false;
        return true;
    }

private:
    void publish(uint32_t state) {
        const uint32_t changes = (_word.load(std::memory_order_relaxed) >> 1u) + 1u;
        _word.store((changes << 1u) | state, std::memory_order_release);
    }

    std::atomic<uint32_t> _word{0u}; // bits 31..1: change counter, bit 0: connected
    uint32_t _seen = 0u;             // main loop only, like everything below
    bool _restartPending = false;
    uint32_t _lostAtMs = 0u;
};

#endif // BLE_LINK_H
