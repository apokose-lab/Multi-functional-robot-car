#include <unity.h>

#include "../../lib/AsyncUltrasonic/Median3.h"

void setUp() {}
void tearDown() {}

// The old implementation returned the minimum for some orders, e.g. (3, 1, 0) -> 0.
static void test_all_permutations_return_middle()
{
    const float v[6][3] = {
        {0, 1, 3}, {0, 3, 1}, {1, 0, 3}, {1, 3, 0}, {3, 0, 1}, {3, 1, 0}};
    for (const auto& p : v)
    {
        TEST_ASSERT_EQUAL_FLOAT(1.0f, median3(p[0], p[1], p[2]));
    }
}

static void test_equal_values()
{
    TEST_ASSERT_EQUAL_FLOAT(5.0f, median3(5, 5, 5));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, median3(2, 2, 9));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, median3(9, 2, 2));
    TEST_ASSERT_EQUAL_FLOAT(9.0f, median3(9, 2, 9));
}

static void test_open_space_sentinel()
{
    // One echo timeout (2000 mm open-space value) must not hide two real readings.
    TEST_ASSERT_EQUAL_FLOAT(350.0f, median3(2000.0f, 340.0f, 350.0f));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_all_permutations_return_middle);
    RUN_TEST(test_equal_values);
    RUN_TEST(test_open_space_sentinel);
    return UNITY_END();
}
