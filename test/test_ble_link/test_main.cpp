#include <unity.h>

// Native tests of the connection state handed from the BLE stack task to the main loop, and of
// the advertising restart that depends on it.
#include "BleLink.h"

using Change = BleLink::Change;

void setUp() {}
void tearDown() {}

void test_nothing_happens_at_boot() {
    BleLink link; // begin() starts the first advertising itself
    TEST_ASSERT_TRUE(link.poll(0u) == Change::NONE);
    TEST_ASSERT_FALSE(link.connected());
    TEST_ASSERT_FALSE(link.advertisingDue(10000u));
}

void test_advertising_restarts_once_after_a_disconnect() {
    BleLink link;
    link.onConnect();
    TEST_ASSERT_TRUE(link.poll(100u) == Change::CONNECTED);
    TEST_ASSERT_TRUE(link.connected());
    TEST_ASSERT_TRUE(link.poll(110u) == Change::NONE);
    TEST_ASSERT_FALSE(link.advertisingDue(5000u));

    link.onDisconnect();
    TEST_ASSERT_TRUE(link.poll(6000u) == Change::DISCONNECTED);
    TEST_ASSERT_FALSE(link.connected());
    TEST_ASSERT_FALSE(link.advertisingDue(6499u));
    TEST_ASSERT_TRUE(link.advertisingDue(6500u));
    TEST_ASSERT_FALSE(link.advertisingDue(6501u));
}

// The loop can stall for seconds (WebServer waits for a slow HTTP client).
void test_a_connection_shorter_than_one_pass_still_restarts_advertising() {
    BleLink link;
    TEST_ASSERT_TRUE(link.poll(0u) == Change::NONE);
    link.onConnect();
    link.onDisconnect();
    TEST_ASSERT_TRUE(link.poll(3000u) == Change::DISCONNECTED);
    TEST_ASSERT_TRUE(link.advertisingDue(3500u));
}

void test_a_reconnect_within_one_pass_is_a_new_peer() {
    BleLink link;
    link.onConnect();
    link.poll(0u);
    link.onDisconnect();
    link.onConnect();
    TEST_ASSERT_TRUE(link.poll(10u) == Change::CONNECTED);
    TEST_ASSERT_TRUE(link.connected());
    TEST_ASSERT_FALSE(link.advertisingDue(10000u));
}

void test_a_reconnect_cancels_the_pending_restart() {
    BleLink link;
    link.onConnect();
    link.poll(0u);
    link.onDisconnect();
    link.poll(100u);
    link.onConnect();
    TEST_ASSERT_TRUE(link.poll(200u) == Change::CONNECTED);
    TEST_ASSERT_FALSE(link.advertisingDue(10000u));
}

void test_many_changes_in_one_pass_leave_the_last_state() {
    BleLink link;
    for (int i = 0; i < 20; i++) { // more than the telematics queue holds
        link.onConnect();
        link.onDisconnect();
    }
    TEST_ASSERT_TRUE(link.poll(0u) == Change::DISCONNECTED);
    TEST_ASSERT_TRUE(link.advertisingDue(500u));
}

void test_the_delay_survives_a_clock_wrap() {
    BleLink link;
    link.onConnect();
    link.poll(0xFFFFFF00u);
    link.onDisconnect();
    link.poll(0xFFFFFF80u);
    TEST_ASSERT_FALSE(link.advertisingDue(0x00000010u));
    TEST_ASSERT_TRUE(link.advertisingDue(0x00000174u));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_nothing_happens_at_boot);
    RUN_TEST(test_advertising_restarts_once_after_a_disconnect);
    RUN_TEST(test_a_connection_shorter_than_one_pass_still_restarts_advertising);
    RUN_TEST(test_a_reconnect_within_one_pass_is_a_new_peer);
    RUN_TEST(test_a_reconnect_cancels_the_pending_restart);
    RUN_TEST(test_many_changes_in_one_pass_leave_the_last_state);
    RUN_TEST(test_the_delay_survives_a_clock_wrap);
    return UNITY_END();
}
