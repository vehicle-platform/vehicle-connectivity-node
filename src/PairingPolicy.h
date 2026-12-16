#ifndef PAIRING_POLICY_H
#define PAIRING_POLICY_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// BLE pairing policy (D-157, T28, QUALITY CONN-2): the pure part. A pairing window state
// machine, the accept/reject decision for a pairing request and the bond-list bookkeeping
// (cap 4, oldest dropped). No ESP-IDF or Arduino include, no dynamic memory (invariant 5);
// BLEServerModule is the glue that feeds it and applies its decisions to the stack.
//
// Rule (D-157 item 1): LE Secure Connections, Just Works, bonding on. A pairing request from
// an unknown device is accepted only while the window is open: the precondition holds and the
// handlebar button is held for PAIRING_HOLD_MS, which opens the window for PAIRING_WINDOW_MS.
// Outside it an unknown device is refused; bonded devices re-encrypt with their stored key and
// never send a new pairing request, so they connect as before.
//
// Precondition ("key on"): this node has no key-on / KL15 information. The conn board is
// wired to the CAN bus and the DLC only, and its SystemState carries no ignition input (engine
// RPM from the tester is not a key signal). So the precondition is "node powered"; the caller
// passes true whenever the firmware runs.
// TODO(T28, hardware Q-034 pin plan): source signal = a switched-ignition sense input on the
// conn board (or rt-core's key-state frame once the platform-bus bridge exists). Until then a
// rider with the node powered and physical access to the handlebar button is the trust anchor.

constexpr uint32_t PAIRING_HOLD_MS = 3000u;    // button held this long (continuously) opens the window
constexpr uint32_t PAIRING_WINDOW_MS = 60000u; // the window stays open this long
constexpr size_t PAIRING_BOND_CAP = 4u;        // bonded phones kept, the oldest is dropped

/**
 * @brief Pairing window state machine. Feed it every main-loop pass.
 * One window per hold: keeping the button down after the window opened does not extend it, and
 * a new hold after a release opens (restarts) it. The precondition going false closes it.
 * Unsigned time differences, so the 32-bit clock may wrap.
 */
class PairingWindow {
public:
    /**
     * @param preconditionOk key on (see the note above)
     * @param buttonDown debounced handlebar button state (RiderInputCore::buttonDown())
     * @param nowMs node clock
     */
    void update(bool preconditionOk, bool buttonDown, uint32_t nowMs) {
        if (!preconditionOk) {
            _open = false;
            _holding = false;
            return;
        }
        if (_open && (uint32_t)(nowMs - _openedAtMs) >= PAIRING_WINDOW_MS) {
            _open = false;
        }
        if (!buttonDown) {
            _holding = false;
            return;
        }
        if (!_holding) {
            _holding = true; // a new hold starts: the first sample of it
            _holdSinceMs = nowMs;
            _holdUsed = false;
            return;
        }
        if (!_holdUsed && (uint32_t)(nowMs - _holdSinceMs) >= PAIRING_HOLD_MS) {
            _holdUsed = true; // exactly one window per hold
            _open = true;
            _openedAtMs = nowMs;
        }
    }

    bool isOpen() const { return _open; }

    // Closes the window now (e.g. after the one pairing it was opened for completed).
    void close() { _open = false; }

private:
    bool _open = false;
    bool _holding = false;
    bool _holdUsed = false;
    uint32_t _holdSinceMs = 0;
    uint32_t _openedAtMs = 0;
};

/**
 * @brief Accept/reject decision for a pairing request (the stack's security request).
 * Only a request from an unknown device reaches this (a bonded one re-encrypts instead), so the
 * window alone decides.
 */
inline bool pairingRequestAllowed(bool windowOpen) {
    return windowOpen;
}

/**
 * @brief Bond ledger: device addresses in bonding order, oldest first, at most PAIRING_BOND_CAP.
 * The stack's bond store has no age, so the order is kept here. After a reset the ledger is
 * rebuilt from the stack's list (adopt()), whose order is the best age information left.
 */
class BondLedger {
public:
    static constexpr size_t ADDR_BYTES = 6u;

    size_t size() const { return _count; }

    // The i-th oldest address (0 = oldest), nullptr when out of range.
    const uint8_t* at(size_t i) const { return (i < _count) ? _addr[i] : nullptr; }

    /**
     * @brief Records one address from the stack's list at boot (no eviction), oldest first.
     * Returns false when the ledger is full: the caller removes that surplus bond from the stack.
     */
    bool adopt(const uint8_t addr[ADDR_BYTES]) {
        return insert(addr);
    }

    /**
     * @brief A pairing completed with addr. A re-pair of a known device moves it to the newest
     * place. If a new device does not fit, the oldest is removed from the ledger and copied to
     * evicted.
     * @return true when evicted was filled (the caller removes that bond from the stack)
     */
    bool onBonded(const uint8_t addr[ADDR_BYTES], uint8_t evicted[ADDR_BYTES]) {
        int idx = find(addr);
        if (idx >= 0) {
            removeAt((size_t)idx); // moved to the end below, nothing evicted
        }
        bool didEvict = false;
        if (_count >= PAIRING_BOND_CAP) {
            memcpy(evicted, _addr[0], ADDR_BYTES);
            removeAt(0u);
            didEvict = true;
        }
        insert(addr);
        return didEvict;
    }

    // The stack forgot this bond (removed): drop it from the ledger too.
    void onRemoved(const uint8_t addr[ADDR_BYTES]) {
        int idx = find(addr);
        if (idx >= 0) {
            removeAt((size_t)idx);
        }
    }

    bool contains(const uint8_t addr[ADDR_BYTES]) const { return find(addr) >= 0; }

private:
    int find(const uint8_t addr[ADDR_BYTES]) const {
        for (size_t i = 0; i < _count; i++) {
            if (memcmp(_addr[i], addr, ADDR_BYTES) == 0) {
                return (int)i;
            }
        }
        return -1;
    }
    bool insert(const uint8_t addr[ADDR_BYTES]) {
        if (_count >= PAIRING_BOND_CAP) {
            return false;
        }
        memcpy(_addr[_count], addr, ADDR_BYTES);
        _count++;
        return true;
    }
    void removeAt(size_t i) {
        for (size_t k = i + 1u; k < _count; k++) {
            memcpy(_addr[k - 1u], _addr[k], ADDR_BYTES);
        }
        _count--;
    }

    uint8_t _addr[PAIRING_BOND_CAP][ADDR_BYTES] = {};
    size_t _count = 0u;
};

#endif // PAIRING_POLICY_H
