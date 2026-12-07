#include <unity.h>

#include <LidarC1Protocol.h>

void setUp() {}
void tearDown() {}

// Encodes one RPLIDAR C1 standard-scan sample (5 bytes).
static void encodeSample(uint8_t out[5], float angleDeg, float distanceMm, uint8_t quality, bool newRotation)
{
    const unsigned angleQ6 = static_cast<unsigned>(angleDeg * 64.0f);
    const unsigned distQ2 = static_cast<unsigned>(distanceMm * 4.0f);
    out[0] = static_cast<uint8_t>((quality << 2) | (newRotation ? 0x01 : 0x02));
    out[1] = static_cast<uint8_t>(((angleQ6 << 1) & 0xFF) | 0x01); // check bit
    out[2] = static_cast<uint8_t>((angleQ6 << 1) >> 8);
    out[3] = static_cast<uint8_t>(distQ2 & 0xFF);
    out[4] = static_cast<uint8_t>(distQ2 >> 8);
}

static void test_health_reply_parses_status_and_error()
{
    const uint8_t bytes[10] = {0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06, 0x01, 0x34, 0x12};
    HealthReply reply{};
    TEST_ASSERT_TRUE(parseHealthReply(bytes, sizeof(bytes), reply));
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(HealthStatus::Warning), static_cast<uint8_t>(reply.status));
    TEST_ASSERT_EQUAL_UINT16(0x1234, reply.errorCode);
}

static void test_health_reply_rejects_bad_descriptor_status_and_size()
{
    HealthReply reply{};
    const uint8_t badDesc[10] = {0xA5, 0x5A, 0x04, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00};
    const uint8_t badStatus[10] = {0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06, 0x03, 0x00, 0x00};
    TEST_ASSERT_FALSE(parseHealthReply(badDesc, 10, reply));
    TEST_ASSERT_FALSE(parseHealthReply(badStatus, 10, reply));
    TEST_ASSERT_FALSE(parseHealthReply(badDesc, 9, reply));
    TEST_ASSERT_FALSE(parseHealthReply(nullptr, 10, reply));
}

static void test_health_receiver_skips_leading_garbage()
{
    const uint8_t stream[] = {0x00, 0xA5, 0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00};
    HealthReplyReceiver rx;
    HealthReply reply{};
    int completed = 0;
    for (uint8_t b : stream) completed += rx.push(b, reply) ? 1 : 0;
    TEST_ASSERT_EQUAL_INT(1, completed);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(HealthStatus::Good), static_cast<uint8_t>(reply.status));
}

static void test_scan_point_decodes_angle_distance_quality()
{
    uint8_t s[5];
    encodeSample(s, 90.5f, 1234.25f, 15, true);
    ScanPoint p{};
    TEST_ASSERT_TRUE(parseScanPoint(s, 5, p));
    TEST_ASSERT_EQUAL_FLOAT(90.5f, p.angleDeg);
    TEST_ASSERT_EQUAL_FLOAT(1234.25f, p.distanceMm);
    TEST_ASSERT_EQUAL_UINT8(15, p.quality);
    TEST_ASSERT_TRUE(p.newRotation);
}

static void test_scan_point_rejects_bad_flags_and_angle()
{
    uint8_t s[5];
    ScanPoint p{};
    encodeSample(s, 10.0f, 100.0f, 10, false);
    s[1] &= 0xFE; // clear check bit
    TEST_ASSERT_FALSE(parseScanPoint(s, 5, p));

    encodeSample(s, 10.0f, 100.0f, 10, false);
    s[0] |= 0x03; // newRotation == invertStart
    TEST_ASSERT_FALSE(parseScanPoint(s, 5, p));

    const unsigned angleQ6 = 360u * 64u; // out of range
    encodeSample(s, 0.0f, 100.0f, 10, false);
    s[1] = static_cast<uint8_t>(((angleQ6 << 1) & 0xFF) | 0x01);
    s[2] = static_cast<uint8_t>((angleQ6 << 1) >> 8);
    TEST_ASSERT_FALSE(parseScanPoint(s, 5, p));
}

static void test_scan_receiver_waits_for_descriptor_then_streams()
{
    ScanReceiver rx;
    ScanPoint p{};
    uint8_t s[5];
    encodeSample(s, 45.0f, 500.0f, 20, false);
    for (uint8_t b : s) TEST_ASSERT_FALSE(rx.push(b, p)); // ignored before the descriptor

    const uint8_t desc[] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};
    for (uint8_t b : desc) TEST_ASSERT_FALSE(rx.push(b, p));

    int got = 0;
    for (int k = 0; k < 2; ++k)
        for (uint8_t b : s) got += rx.push(b, p) ? 1 : 0;
    TEST_ASSERT_EQUAL_INT(2, got);
    TEST_ASSERT_EQUAL_FLOAT(45.0f, p.angleDeg);
    TEST_ASSERT_EQUAL_FLOAT(500.0f, p.distanceMm);
}

static void test_scan_receiver_resyncs_after_an_inserted_noise_byte()
{
    ScanReceiver rx;
    ScanPoint p{};
    const uint8_t desc[] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};
    for (uint8_t b : desc) rx.push(b, p);

    uint8_t s[5];
    encodeSample(s, 30.0f, 800.0f, 20, false);
    // A 0x00 noise byte makes the first window invalid (newRotation == invertStart),
    // so the receiver shifts by one byte and lines up with the real samples.
    rx.push(0x00, p);
    int got = 0;
    for (int k = 0; k < 3; ++k)
        for (uint8_t b : s) got += rx.push(b, p) ? 1 : 0;
    TEST_ASSERT_EQUAL_INT(3, got);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, p.angleDeg);
    TEST_ASSERT_EQUAL_FLOAT(800.0f, p.distanceMm);
}

// Known limitation (not fixed here): after a *dropped* byte the shifted window can pass
// the flag/check-bit test by chance, and the receiver then stays misaligned because it
// only shifts on invalid samples. See REVIEW_TASKS.md, T3.5 note.

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_health_reply_parses_status_and_error);
    RUN_TEST(test_health_reply_rejects_bad_descriptor_status_and_size);
    RUN_TEST(test_health_receiver_skips_leading_garbage);
    RUN_TEST(test_scan_point_decodes_angle_distance_quality);
    RUN_TEST(test_scan_point_rejects_bad_flags_and_angle);
    RUN_TEST(test_scan_receiver_waits_for_descriptor_then_streams);
    RUN_TEST(test_scan_receiver_resyncs_after_an_inserted_noise_byte);
    return UNITY_END();
}
