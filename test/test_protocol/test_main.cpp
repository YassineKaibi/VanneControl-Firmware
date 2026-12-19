// Frame vectors from the backend team's flow handover (section 5), accepted by
// BinaryProtocolParserTest on the server. Run on the PC: pio test -e native
#include <unity.h>

#include <math.h>

#include "vc_clock.h"
#include "vc_protocol.h"

static const char* DEVICE = "3f2b8c1e-9d4a-4b7e-a1c5-6e8f0d2b4a71";
static uint8_t uuid[16];

void setUp() { TEST_ASSERT_TRUE(vc::parseUuid(DEVICE, uuid)); }
void tearDown() {}

static void test_flow_frame_12_5_lpm() {
    const uint8_t expected[] = {
        0x05, 0x3f, 0x2b, 0x8c, 0x1e, 0x9d, 0x4a, 0x4b, 0x7e, 0xa1, 0xc5, 0x6e, 0x8f, 0x0d, 0x2b,
        0x4a, 0x71, 0x03, 0x00, 0x00, 0x48, 0x41, 0x00, 0xbf, 0x9e, 0xf7, 0x99, 0x01, 0x00, 0x00,
        0x5f, 0x06};
    uint8_t out[vc::FLOW_FRAME_SIZE];
    TEST_ASSERT_EQUAL_UINT32(32, vc::encodeFlowFrame(out, uuid, 3, 12.5f, 1760796000000ULL));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, out, 32);
}

static void test_flow_frame_zero_lpm() {
    const uint8_t expected[] = {
        0x05, 0x3f, 0x2b, 0x8c, 0x1e, 0x9d, 0x4a, 0x4b, 0x7e, 0xa1, 0xc5, 0x6e, 0x8f, 0x0d, 0x2b,
        0x4a, 0x71, 0x03, 0x00, 0x00, 0x00, 0x00, 0xd0, 0xc6, 0x9e, 0xf7, 0x99, 0x01, 0x00, 0x00,
        0x4e, 0xc5};
    uint8_t out[vc::FLOW_FRAME_SIZE];
    TEST_ASSERT_EQUAL_UINT32(32, vc::encodeFlowFrame(out, uuid, 3, 0.0f, 1760796002000ULL));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, out, 32);
}

static void test_state_frame_open() {
    const uint8_t expected[] = {
        0x01, 0x3f, 0x2b, 0x8c, 0x1e, 0x9d, 0x4a, 0x4b, 0x7e, 0xa1, 0xc5, 0x6e, 0x8f, 0x0d, 0x2b,
        0x4a, 0x71, 0x03, 0x01, 0x00, 0xbf, 0x9e, 0xf7, 0x99, 0x01, 0x00, 0x00, 0xf8, 0x46};
    uint8_t out[vc::STATE_FRAME_SIZE];
    TEST_ASSERT_EQUAL_UINT32(29, vc::encodeStateFrame(out, uuid, 3, true, 1760796000000ULL));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, out, 29);
}

static void test_flow_frame_rejects_invalid_values() {
    uint8_t out[vc::FLOW_FRAME_SIZE];
    TEST_ASSERT_EQUAL_UINT32(0, vc::encodeFlowFrame(out, uuid, 3, -1.0f, 0));
    TEST_ASSERT_EQUAL_UINT32(0, vc::encodeFlowFrame(out, uuid, 3, NAN, 0));
    TEST_ASSERT_EQUAL_UINT32(0, vc::encodeFlowFrame(out, uuid, 3, INFINITY, 0));
    TEST_ASSERT_EQUAL_UINT32(0, vc::encodeFlowFrame(out, uuid, 0, 1.0f, 0));
    TEST_ASSERT_EQUAL_UINT32(0, vc::encodeFlowFrame(out, uuid, 9, 1.0f, 0));
}

static void test_parse_uuid_rejects_malformed() {
    uint8_t out[16];
    TEST_ASSERT_FALSE(vc::parseUuid("3f2b8c1e-9d4a-4b7e-a1c5-6e8f0d2b4a7", out));     // 31 digits
    TEST_ASSERT_FALSE(vc::parseUuid("3f2b8c1e-9d4a-4b7e-a1c5-6e8f0d2b4a71ff", out));  // 34 digits
    TEST_ASSERT_FALSE(vc::parseUuid("zf2b8c1e-9d4a-4b7e-a1c5-6e8f0d2b4a71", out));    // not hex
}

static void test_cclk_converts_local_time_to_utc() {
    int64_t utc = 0;
    // Tunisia, UTC+1 = +04 quarters: 14:05:33 local is 13:05:33 UTC.
    TEST_ASSERT_TRUE(vc::cclkToUtcSeconds("26/10/18,14:05:33+04", utc));
    TEST_ASSERT_TRUE(utc == 1792328733LL);
    // Negative zone: 02:00 at UTC-5 is 07:00 UTC.
    TEST_ASSERT_TRUE(vc::cclkToUtcSeconds("26/10/18,02:00:00-20", utc));
    TEST_ASSERT_TRUE(utc == 1792306800LL);
    // Year boundary: 00:30 on Jan 1 at UTC+1 is 23:30 on Dec 31 UTC.
    TEST_ASSERT_TRUE(vc::cclkToUtcSeconds("26/01/01,00:30:00+04", utc));
    TEST_ASSERT_TRUE(utc == 1767223800LL);
}

static void test_cclk_rejects_unset_clock_and_garbage() {
    int64_t utc = 0;
    TEST_ASSERT_FALSE(vc::cclkToUtcSeconds("70/01/01,00:00:12+00", utc));
    TEST_ASSERT_FALSE(vc::cclkToUtcSeconds("ERROR", utc));
    TEST_ASSERT_FALSE(vc::cclkToUtcSeconds("26/13/01,00:00:00+00", utc));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_flow_frame_12_5_lpm);
    RUN_TEST(test_flow_frame_zero_lpm);
    RUN_TEST(test_state_frame_open);
    RUN_TEST(test_flow_frame_rejects_invalid_values);
    RUN_TEST(test_parse_uuid_rejects_malformed);
    RUN_TEST(test_cclk_converts_local_time_to_utc);
    RUN_TEST(test_cclk_rejects_unset_clock_and_garbage);
    return UNITY_END();
}
