#include <unity.h>

#include <LidarC1Protocol.h>

#include <vector>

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

static const uint8_t kScanDescriptor[] = {0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81};

// A plausible stream: angles rise by 0.75 deg, distances vary, and one rotation start
// (angle wraps to a small value) falls in the middle.
static std::vector<ScanPoint> makeScan(int count)
{
    std::vector<ScanPoint> pts;
    float angle = 300.0f;
    for (int i = 0; i < count; ++i)
    {
        ScanPoint p{};
        p.newRotation = angle >= 360.0f;
        if (p.newRotation) angle -= 360.0f;
        p.angleDeg = angle;
        p.distanceMm = 400.0f + 37.25f * static_cast<float>(i % 23);
        p.quality = static_cast<uint8_t>(10 + i % 40);
        pts.push_back(p);
        angle += 0.75f;
    }
    return pts;
}

static std::vector<uint8_t> encodeScan(const std::vector<ScanPoint>& pts)
{
    std::vector<uint8_t> bytes;
    for (const ScanPoint& p : pts)
    {
        uint8_t s[5];
        encodeSample(s, p.angleDeg, p.distanceMm, p.quality, p.newRotation);
        bytes.insert(bytes.end(), s, s + 5);
    }
    return bytes;
}

static std::vector<ScanPoint> receive(ScanReceiver& rx, const std::vector<uint8_t>& bytes)
{
    std::vector<ScanPoint> out;
    for (uint8_t b : bytes)
    {
        ScanPoint p{};
        if (rx.push(b, p)) out.push_back(p);
    }
    return out;
}

static bool samePoint(const ScanPoint& a, const ScanPoint& b)
{
    return a.angleDeg == b.angleDeg && a.distanceMm == b.distanceMm && a.quality == b.quality &&
           a.newRotation == b.newRotation;
}

static void test_scan_receiver_waits_for_descriptor_then_streams()
{
    ScanReceiver rx;
    ScanPoint p{};
    uint8_t s[5];
    encodeSample(s, 45.0f, 500.0f, 20, false);
    for (uint8_t b : s) TEST_ASSERT_FALSE(rx.push(b, p)); // ignored before the descriptor

    for (uint8_t b : kScanDescriptor) TEST_ASSERT_FALSE(rx.push(b, p));

    int got = 0;
    for (uint8_t b : s) got += rx.push(b, p) ? 1 : 0;
    encodeSample(s, 46.0f, 510.0f, 20, false);
    for (uint8_t b : s) got += rx.push(b, p) ? 1 : 0;
    TEST_ASSERT_EQUAL_INT(2, got);
    TEST_ASSERT_EQUAL_FLOAT(46.0f, p.angleDeg);
    TEST_ASSERT_EQUAL_FLOAT(510.0f, p.distanceMm);
}

// Behaviour on a clean stream: every sample, including the rotation start, comes out
// in order from the first one after the descriptor.
static void test_scan_receiver_passes_a_clean_stream_unchanged()
{
    const std::vector<ScanPoint> sent = makeScan(200);
    std::vector<uint8_t> bytes(kScanDescriptor, kScanDescriptor + sizeof(kScanDescriptor));
    const std::vector<uint8_t> body = encodeScan(sent);
    bytes.insert(bytes.end(), body.begin(), body.end());

    ScanReceiver rx;
    const std::vector<ScanPoint> got = receive(rx, bytes);
    TEST_ASSERT_EQUAL_size_t(sent.size(), got.size());
    for (size_t i = 0; i < sent.size(); ++i) TEST_ASSERT_TRUE(samePoint(sent[i], got[i]));
}

// Two identical samples in a row cannot both be real (the angle must rise), so the
// second one is treated as an alignment loss.
static void test_scan_receiver_rejects_a_repeated_angle()
{
    ScanReceiver rx;
    ScanPoint p{};
    for (uint8_t b : kScanDescriptor) rx.push(b, p);
    uint8_t s[5];
    encodeSample(s, 45.0f, 500.0f, 20, false);
    int got = 0;
    for (int k = 0; k < 2; ++k)
        for (uint8_t b : s) got += rx.push(b, p) ? 1 : 0;
    TEST_ASSERT_EQUAL_INT(1, got);
}

static void test_scan_receiver_resyncs_after_an_inserted_noise_byte()
{
    const std::vector<ScanPoint> sent = makeScan(6);
    std::vector<uint8_t> bytes(kScanDescriptor, kScanDescriptor + sizeof(kScanDescriptor));
    // A 0x00 noise byte makes the first window invalid (newRotation == invertStart).
    bytes.push_back(0x00);
    const std::vector<uint8_t> body = encodeScan(sent);
    bytes.insert(bytes.end(), body.begin(), body.end());

    ScanReceiver rx;
    const std::vector<ScanPoint> got = receive(rx, bytes);
    // The first samplesToRelock - 1 = 2 samples rebuild trust and are not emitted.
    TEST_ASSERT_EQUAL_size_t(4, got.size());
    for (size_t i = 0; i < got.size(); ++i) TEST_ASSERT_TRUE(samePoint(sent[i + 2], got[i]));
}

// Drop one byte at every position of a sample, at several places in the stream. The
// receiver must return to the right alignment within a few samples and then deliver
// every remaining sample unchanged, i.e. it must not stay locked to a shifted window.
//
// The window that contains the drop mixes four bytes of the damaged sample with the
// first byte of the next one. Nothing about that window alone shows it is wrong, so
// it may be emitted once; the following window exposes the shift. Holding every
// sample back by one to catch it would delay the clean stream, so that one damaged
// sample is allowed here.
static void test_scan_receiver_recovers_after_a_dropped_byte()
{
    constexpr int kSamples = 400;
    constexpr int kMaxLostSamples = 12;
    const std::vector<ScanPoint> sent = makeScan(kSamples);
    const std::vector<uint8_t> body = encodeScan(sent);

    for (int dropSample : {5, 60, 79, 150})
    {
        for (int dropOffset = 0; dropOffset < 5; ++dropOffset)
        {
            std::vector<uint8_t> bytes(kScanDescriptor, kScanDescriptor + sizeof(kScanDescriptor));
            for (size_t i = 0; i < body.size(); ++i)
                if (i != static_cast<size_t>(dropSample * 5 + dropOffset)) bytes.push_back(body[i]);

            ScanReceiver rx;
            const std::vector<ScanPoint> got = receive(rx, bytes);

            // Everything before the damaged sample arrives unchanged.
            TEST_ASSERT_TRUE(got.size() >= static_cast<size_t>(dropSample));
            for (int k = 0; k < dropSample; ++k) TEST_ASSERT_TRUE(samePoint(sent[k], got[k]));

            // At most the damaged sample itself comes next, then a tail of real samples
            // that runs in order to the end of the stream.
            size_t g = dropSample;
            TEST_ASSERT_TRUE_MESSAGE(got.size() > g, "nothing was delivered after the drop");
            const size_t remaining = got.size() - g;
            const size_t tail = (remaining > 0 && samePoint(got[g], sent[kSamples - remaining]))
                                    ? remaining
                                    : remaining - 1;
            g = got.size() - tail;
            TEST_ASSERT_TRUE_MESSAGE(g - dropSample <= 1, "more than one damaged sample was emitted");

            const int firstAfter = static_cast<int>(kSamples - tail);
            TEST_ASSERT_TRUE_MESSAGE(firstAfter > dropSample, "the damaged sample was emitted as real");
            TEST_ASSERT_TRUE_MESSAGE(firstAfter - dropSample <= kMaxLostSamples, "resync took too many samples");
            for (int k = firstAfter; k < kSamples; ++k, ++g)
                TEST_ASSERT_TRUE_MESSAGE(samePoint(sent[k], got[g]), "sample after resync differs");
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_health_reply_parses_status_and_error);
    RUN_TEST(test_health_reply_rejects_bad_descriptor_status_and_size);
    RUN_TEST(test_health_receiver_skips_leading_garbage);
    RUN_TEST(test_scan_point_decodes_angle_distance_quality);
    RUN_TEST(test_scan_point_rejects_bad_flags_and_angle);
    RUN_TEST(test_scan_receiver_waits_for_descriptor_then_streams);
    RUN_TEST(test_scan_receiver_passes_a_clean_stream_unchanged);
    RUN_TEST(test_scan_receiver_rejects_a_repeated_angle);
    RUN_TEST(test_scan_receiver_resyncs_after_an_inserted_noise_byte);
    RUN_TEST(test_scan_receiver_recovers_after_a_dropped_byte);
    return UNITY_END();
}
