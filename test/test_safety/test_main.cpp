#include <unity.h>

#include <ObstacleAvoidance.h>

void setUp() {}
void tearDown() {}

static DirectionalClearances open()
{
    return DirectionalClearances{};
}

static void test_open_space_is_clear_in_every_direction()
{
    const DirectionalClearances c = open();
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(100, 0, 0, c));
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(-100, -100, 0, c));
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(0, 0, 80, c));
}

static void test_front_stop_distance_is_inclusive()
{
    DirectionalClearances c = open();
    c.frontMm = 220.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_BLOCK_FRONT, evaluateDirectionalSafety(80, 0, 0, c));
    c.frontMm = 220.5f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(80, 0, 0, c));
    // Obstacle ahead does not block reversing.
    c.frontMm = 50.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(-80, 0, 0, c));
}

static void test_close_approach_uses_shorter_front_and_side_distances()
{
    DirectionalClearances c = open();
    c.frontMm = 150.0f;
    c.leftMm = 150.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_BLOCK_FRONT | SAFETY_BLOCK_LEFT, evaluateDirectionalSafety(60, 60, 0, c, false));
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(60, 60, 0, c, true));
    c.frontMm = 105.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_BLOCK_FRONT, evaluateDirectionalSafety(60, 0, 0, c, true));
}

static void test_back_and_right()
{
    DirectionalClearances c = open();
    c.backMm = 180.0f;
    c.rightMm = 190.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_BLOCK_BACK | SAFETY_BLOCK_RIGHT, evaluateDirectionalSafety(-50, -50, 0, c));
}

static void test_spin_checked_only_for_pure_rotation()
{
    DirectionalClearances c = open();
    c.spinMm = 10.0f;
    TEST_ASSERT_EQUAL_UINT8(SAFETY_BLOCK_SPIN, evaluateDirectionalSafety(0, 0, 80, c));
    TEST_ASSERT_EQUAL_UINT8(SAFETY_CLEAR, evaluateDirectionalSafety(60, 0, 80, c));
}

static void test_lidar_stale_bit_is_never_returned_by_the_evaluator()
{
    DirectionalClearances c = open();
    c.frontMm = c.backMm = c.leftMm = c.rightMm = c.spinMm = 0.0f;
    const uint8_t bits = evaluateDirectionalSafety(-50, 50, 0, c);
    TEST_ASSERT_EQUAL_UINT8(0, bits & SAFETY_LIDAR_STALE);
}

static void test_proximity_slowdown_caps_forward_speed_linearly()
{
    DirectionalClearances c = open();
    c.frontMm = 400.0f; // halfway between 220 and 580
    int16_t vx = 200, vy = 0;
    applyProximitySlowdown(vx, vy, c);
    TEST_ASSERT_EQUAL_INT16(112, vx); // 50 + 0.5 * 125
    vx = 200;
    applyProximitySlowdown(vx, vy, c, true); // close approach: no slowdown
    TEST_ASSERT_EQUAL_INT16(200, vx);
}

static void test_sonar_spin_gap()
{
    // Nearest face is the front: 125 + 50 = 175 mm from centre; corner radius ~160.08 mm.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 14.92f, sonarSpinGap(50.0f, 300.0f, 300.0f, 250.0f, 200.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, sonarSpinGap(0.0f, 0.0f, 0.0f, 250.0f, 200.0f));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_open_space_is_clear_in_every_direction);
    RUN_TEST(test_front_stop_distance_is_inclusive);
    RUN_TEST(test_close_approach_uses_shorter_front_and_side_distances);
    RUN_TEST(test_back_and_right);
    RUN_TEST(test_spin_checked_only_for_pure_rotation);
    RUN_TEST(test_lidar_stale_bit_is_never_returned_by_the_evaluator);
    RUN_TEST(test_proximity_slowdown_caps_forward_speed_linearly);
    RUN_TEST(test_sonar_spin_gap);
    return UNITY_END();
}
