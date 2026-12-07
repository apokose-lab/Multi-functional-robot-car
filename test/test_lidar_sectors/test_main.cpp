#include <unity.h>

#include <LidarSectors.h>

void setUp() {}
void tearDown() {}

// Same geometry as the Brain (250 x 200 mm chassis, 30 mm margin, LiDAR at the centre).
static const LidarChassisGeometry GEOMETRY{250.0f, 200.0f, 30.0f, 0.0f, 0.0f, 0.0f};

static ScanPoint pt(float angleDeg, float distanceMm, bool newRotation = false, uint8_t quality = 20)
{
    return ScanPoint{angleDeg, distanceMm, quality, newRotation};
}

// Feeds one rotation (first point starts it) and closes it with the next rotation start.
static LidarSectors runRotation(LidarSectorAccumulator& acc, const ScanPoint* points, int count)
{
    LidarSectors done{};
    for (int i = 0; i < count; ++i) acc.push(points[i], done);
    TEST_ASSERT_TRUE(acc.push(pt(0.0f, 0.0f, true), done));
    return done;
}

static void test_front_back_left_right_clearances_from_chassis_edge()
{
    LidarSectorAccumulator acc(GEOMETRY);
    // C1 angles grow clockwise: 0 = front, 90 = right, 180 = back, 270 = left.
    const ScanPoint points[] = {pt(0.0f, 500.0f, true), pt(180.0f, 400.0f), pt(270.0f, 350.0f), pt(90.0f, 300.0f)};
    const LidarSectors s = runRotation(acc, points, 4);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 375.0f, s.frontMm); // 500 - 125
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 275.0f, s.backMm);  // 400 - 125
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 250.0f, s.leftMm);  // 350 - 100
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 200.0f, s.rightMm); // 300 - 100
    TEST_ASSERT_EQUAL_UINT(4, s.validPoints);
}

static void test_empty_sector_stays_open()
{
    LidarSectorAccumulator acc(GEOMETRY);
    const ScanPoint points[] = {pt(0.0f, 500.0f, true)};
    const LidarSectors s = runRotation(acc, points, 1);
    TEST_ASSERT_EQUAL_FLOAT(LidarSectors::OPEN_MM, s.backMm);
    TEST_ASSERT_EQUAL_FLOAT(LidarSectors::OPEN_MM, s.leftMm);
}

static void test_low_quality_zero_distance_and_self_hits_are_ignored()
{
    LidarSectorAccumulator acc(GEOMETRY);
    const ScanPoint points[] = {pt(0.0f, 500.0f, true), pt(0.0f, 200.0f, false, 5), pt(0.0f, 0.0f),
                                pt(0.0f, 130.0f) /* inside chassis + 10 mm */};
    const LidarSectors s = runRotation(acc, points, 4);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 375.0f, s.frontMm);
    TEST_ASSERT_EQUAL_UINT(1, s.validPoints);
}

static void test_no_result_before_first_full_rotation()
{
    LidarSectorAccumulator acc(GEOMETRY);
    LidarSectors done{};
    TEST_ASSERT_FALSE(acc.push(pt(10.0f, 500.0f), done)); // not collecting yet
    TEST_ASSERT_FALSE(acc.push(pt(0.0f, 500.0f, true), done)); // starts the first rotation
}

static void test_forward_angle_offset_rotates_sectors()
{
    LidarSectorAccumulator acc(GEOMETRY);
    acc.setForwardAngleDeg(90.0f); // raw 90 deg now points to the robot front
    const ScanPoint points[] = {pt(90.0f, 600.0f, true)};
    const LidarSectors s = runRotation(acc, points, 1);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 475.0f, s.frontMm);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_front_back_left_right_clearances_from_chassis_edge);
    RUN_TEST(test_empty_sector_stays_open);
    RUN_TEST(test_low_quality_zero_distance_and_self_hits_are_ignored);
    RUN_TEST(test_no_result_before_first_full_rotation);
    RUN_TEST(test_forward_angle_offset_rotates_sectors);
    return UNITY_END();
}
