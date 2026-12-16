#include <unity.h>
#include <string.h>

// D-157 / T28 -- native tests of the BLE pairing policy: the pairing window (3 s hold opens it
// for 60 s, precondition, one window per hold), the accept/reject decision and the bond ledger
// (cap 4, oldest dropped).
#include "PairingPolicy.h"

namespace {

constexpr uint32_t kStep = 100u; // main-loop pass spacing used by the tests

// Calls update() every kStep ms from *t for durationMs; advances *t.
void run(PairingWindow& w, bool pre, bool down, uint32_t durationMs, uint32_t* t) {
    for (uint32_t e = 0; e < durationMs; e += kStep) {
        *t += kStep;
        w.update(pre, down, *t);
    }
}

void makeAddr(uint8_t a[6], uint8_t n) {
    for (int i = 0; i < 6; i++) {
        a[i] = (uint8_t)(n + i);
    }
}

} // namespace

void setUp() {}
void tearDown() {}

void test_constants_match_d157() {
    TEST_ASSERT_EQUAL_UINT32(3000u, PAIRING_HOLD_MS);
    TEST_ASSERT_EQUAL_UINT32(60000u, PAIRING_WINDOW_MS);
    TEST_ASSERT_EQUAL_UINT32(4u, (uint32_t)PAIRING_BOND_CAP);
}

void test_window_is_closed_at_boot_and_refuses_pairing() {
    PairingWindow w;
    TEST_ASSERT_FALSE(w.isOpen());
    TEST_ASSERT_FALSE(pairingRequestAllowed(w.isOpen()));
}

void test_hold_of_3s_opens_the_window() {
    PairingWindow w;
    uint32_t t = 1000u;
    w.update(true, true, t); // the hold starts at this sample
    run(w, true, true, PAIRING_HOLD_MS - kStep, &t);
    TEST_ASSERT_FALSE(w.isOpen()); // 2.9 s: not yet
    run(w, true, true, kStep, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    TEST_ASSERT_TRUE(pairingRequestAllowed(w.isOpen()));
}

void test_short_hold_does_not_open_and_restarts_the_timer() {
    PairingWindow w;
    uint32_t t = 0u;
    run(w, true, true, 2900u, &t);
    run(w, true, false, kStep, &t); // released early
    run(w, true, true, 2900u, &t);  // a second short hold: the time does not add up
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_window_closes_after_60s() {
    PairingWindow w;
    uint32_t t = 0u;
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    uint32_t openedAt = t;
    run(w, true, false, PAIRING_WINDOW_MS - kStep, &t);
    TEST_ASSERT_TRUE(w.isOpen()); // 59.9 s
    run(w, true, false, kStep, &t);
    TEST_ASSERT_EQUAL_UINT32(PAIRING_WINDOW_MS, t - openedAt);
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_keeping_the_button_down_does_not_extend_the_window() {
    PairingWindow w;
    uint32_t t = 0u;
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    run(w, true, true, PAIRING_WINDOW_MS + 5000u, &t); // still held the whole time
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_new_hold_after_release_reopens_the_window() {
    PairingWindow w;
    uint32_t t = 0u;
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    run(w, true, false, 20000u, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    w.update(true, true, t += kStep);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    run(w, true, false, 50000u, &t); // 50 s after the second opening: the first would be over
    TEST_ASSERT_TRUE(w.isOpen());
}

void test_precondition_false_never_opens() {
    PairingWindow w;
    uint32_t t = 0u;
    run(w, false, true, 10000u, &t);
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_precondition_lost_closes_the_window_and_needs_a_new_hold() {
    PairingWindow w;
    uint32_t t = 0u;
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    run(w, false, true, kStep, &t);
    TEST_ASSERT_FALSE(w.isOpen());
    // The precondition comes back with the button still down: a fresh 3 s hold is needed.
    run(w, true, true, PAIRING_HOLD_MS - kStep, &t);
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_close_ends_the_window() {
    PairingWindow w;
    uint32_t t = 0u;
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    w.close();
    TEST_ASSERT_FALSE(w.isOpen());
    run(w, true, true, 10000u, &t); // same hold: it does not reopen
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_clock_wrap() {
    PairingWindow w;
    uint32_t t = 0xFFFFFFFFu - 1500u; // the hold straddles the 32-bit wrap
    w.update(true, true, t);
    run(w, true, true, PAIRING_HOLD_MS, &t);
    TEST_ASSERT_TRUE(w.isOpen());
    run(w, true, false, PAIRING_WINDOW_MS, &t);
    TEST_ASSERT_FALSE(w.isOpen());
}

void test_ledger_fills_to_the_cap_without_eviction() {
    BondLedger l;
    uint8_t a[6];
    uint8_t ev[6];
    for (uint8_t n = 0; n < PAIRING_BOND_CAP; n++) {
        makeAddr(a, (uint8_t)(n * 16u));
        TEST_ASSERT_FALSE(l.onBonded(a, ev));
    }
    TEST_ASSERT_EQUAL_UINT32(PAIRING_BOND_CAP, (uint32_t)l.size());
}

void test_fifth_bond_drops_the_oldest() {
    BondLedger l;
    uint8_t a[6];
    uint8_t ev[6];
    for (uint8_t n = 0; n < PAIRING_BOND_CAP; n++) {
        makeAddr(a, (uint8_t)(n * 16u));
        l.onBonded(a, ev);
    }
    makeAddr(a, 0xA0u);
    TEST_ASSERT_TRUE(l.onBonded(a, ev));
    uint8_t oldest[6];
    makeAddr(oldest, 0u);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(oldest, ev, 6);
    TEST_ASSERT_EQUAL_UINT32(PAIRING_BOND_CAP, (uint32_t)l.size());
    TEST_ASSERT_FALSE(l.contains(oldest));
    TEST_ASSERT_TRUE(l.contains(a));
    makeAddr(a, 16u);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(a, l.at(0), 6); // the second oldest is now the oldest
}

void test_repair_of_a_known_device_moves_it_to_newest_and_evicts_nothing() {
    BondLedger l;
    uint8_t a[6];
    uint8_t ev[6];
    for (uint8_t n = 0; n < PAIRING_BOND_CAP; n++) {
        makeAddr(a, (uint8_t)(n * 16u));
        l.onBonded(a, ev);
    }
    makeAddr(a, 0u); // the oldest pairs again
    TEST_ASSERT_FALSE(l.onBonded(a, ev));
    TEST_ASSERT_EQUAL_UINT32(PAIRING_BOND_CAP, (uint32_t)l.size());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(a, l.at(PAIRING_BOND_CAP - 1u), 6);
    uint8_t next[6];
    makeAddr(next, 0xB0u); // now the second device is the oldest
    TEST_ASSERT_TRUE(l.onBonded(next, ev));
    makeAddr(a, 16u);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(a, ev, 6);
}

void test_adopt_rebuilds_in_stack_order_and_reports_surplus() {
    BondLedger l;
    uint8_t a[6];
    for (uint8_t n = 0; n < PAIRING_BOND_CAP; n++) {
        makeAddr(a, n);
        TEST_ASSERT_TRUE(l.adopt(a));
    }
    makeAddr(a, 0x70u);
    TEST_ASSERT_FALSE(l.adopt(a)); // a fifth in the stack's store: the caller removes it
    TEST_ASSERT_EQUAL_UINT32(PAIRING_BOND_CAP, (uint32_t)l.size());
    makeAddr(a, 0u);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(a, l.at(0), 6);
    TEST_ASSERT_NULL(l.at(PAIRING_BOND_CAP));
}

void test_removed_bond_leaves_the_ledger_and_frees_a_slot() {
    BondLedger l;
    uint8_t a[6];
    uint8_t ev[6];
    for (uint8_t n = 0; n < PAIRING_BOND_CAP; n++) {
        makeAddr(a, (uint8_t)(n * 16u));
        l.onBonded(a, ev);
    }
    makeAddr(a, 32u);
    l.onRemoved(a);
    TEST_ASSERT_EQUAL_UINT32(PAIRING_BOND_CAP - 1u, (uint32_t)l.size());
    TEST_ASSERT_FALSE(l.contains(a));
    makeAddr(a, 0xC0u);
    TEST_ASSERT_FALSE(l.onBonded(a, ev)); // room again, nothing dropped
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_constants_match_d157);
    RUN_TEST(test_window_is_closed_at_boot_and_refuses_pairing);
    RUN_TEST(test_hold_of_3s_opens_the_window);
    RUN_TEST(test_short_hold_does_not_open_and_restarts_the_timer);
    RUN_TEST(test_window_closes_after_60s);
    RUN_TEST(test_keeping_the_button_down_does_not_extend_the_window);
    RUN_TEST(test_new_hold_after_release_reopens_the_window);
    RUN_TEST(test_precondition_false_never_opens);
    RUN_TEST(test_precondition_lost_closes_the_window_and_needs_a_new_hold);
    RUN_TEST(test_close_ends_the_window);
    RUN_TEST(test_clock_wrap);
    RUN_TEST(test_ledger_fills_to_the_cap_without_eviction);
    RUN_TEST(test_fifth_bond_drops_the_oldest);
    RUN_TEST(test_repair_of_a_known_device_moves_it_to_newest_and_evicts_nothing);
    RUN_TEST(test_adopt_rebuilds_in_stack_order_and_reports_surplus);
    RUN_TEST(test_removed_bond_leaves_the_ledger_and_frees_a_slot);
    return UNITY_END();
}
