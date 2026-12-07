#include <unity.h>

#include <RobotConstants.h>

#include "../../lib/ServoArm/ArmKinematics.h"

void setUp() {}
void tearDown() {}

namespace
{
const ArmGeometryConfig kConfig{};
const ArmJointLimits    kLimits{};
constexpr float         kAngleTolDeg = 0.5f;
constexpr float         kTableHeightCm = 3.0f;

struct TableRow
{
    float distanceCm;
    float pitchDeg;
    float j1Deg;
    float j2Deg;
    float j3Deg;
};

// Reference table in REVIEW_TASKS.md, Phase P (z = 3 cm, today's geometry).
const TableRow kTable[] = {
    {10.0f, -60.0f, 106.5f, 100.8f, 122.7f},
    {14.0f, -60.0f, 128.9f, 63.0f, 138.1f},
    {18.5f, -50.0f, 154.2f, 19.8f, 146.0f},
    {21.0f, -35.0f, 159.9f, 25.7f, 119.4f},
};
} // namespace

static void test_reference_table_is_reproduced()
{
    for (const TableRow& row : kTable)
    {
        const ArmIKSolution sol = ArmKinematics::solve(kConfig, kLimits, row.distanceCm, kTableHeightCm);
        TEST_ASSERT_TRUE(sol.reachable);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, row.pitchDeg, sol.usedPhiDeg);
        TEST_ASSERT_FLOAT_WITHIN(kAngleTolDeg, row.j1Deg, sol.j1Deg);
        TEST_ASSERT_FLOAT_WITHIN(kAngleTolDeg, row.j2Deg, sol.j2Deg);
        TEST_ASSERT_FLOAT_WITHIN(kAngleTolDeg, row.j3Deg, sol.j3Deg);
    }
}

static void test_beyond_21_5_cm_is_unreachable()
{
    for (float d = 21.5f; d <= 30.0f; d += 0.5f)
    {
        TEST_ASSERT_FALSE(ArmKinematics::solve(kConfig, kLimits, d, kTableHeightCm).reachable);
    }
}

// "Reachable range at z = 2-4 cm: 5-21 cm from the sensor." The far edge is 21 cm. The
// solver itself reaches closer than 5 cm (down to about -4 cm, behind the sensor face)
// because it has no model of the chassis or bumper; 5 cm is a practical limit, not a
// kinematic one, so only "at least 5..21 cm" is checked here.
static void test_reachable_range_at_pick_heights()
{
    for (float z = 2.0f; z <= 4.0f; z += 0.5f)
    {
        const ArmReachRange r = ArmKinematics::reachableRange(kConfig, kLimits, z, -20.0f, 40.0f);
        TEST_ASSERT_TRUE(r.any);
        TEST_ASSERT_TRUE(r.contiguous);
        TEST_ASSERT_TRUE(r.minCm <= 5.0f);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 21.0f, r.maxCm);
    }
}

// PICK_MIN_CM / PICK_MAX_CM must sit at least 1.5 cm inside the reach at every
// pick height, and the target must solve with the preferred pitch.
static void test_pick_range_has_margin_inside_the_reach()
{
    constexpr float kMarginCm = 1.5f;
    TEST_ASSERT_TRUE(RobotConstants::PICK_MIN_CM <= RobotConstants::PICK_TARGET_CM);
    TEST_ASSERT_TRUE(RobotConstants::PICK_TARGET_CM <= RobotConstants::PICK_MAX_CM);
    for (float z = 2.0f; z <= 4.0f; z += 0.5f)
    {
        const ArmReachRange r = ArmKinematics::reachableRange(kConfig, kLimits, z, -20.0f, 40.0f);
        TEST_ASSERT_TRUE(r.contiguous);
        TEST_ASSERT_TRUE(RobotConstants::PICK_MIN_CM - kMarginCm >= r.minCm);
        TEST_ASSERT_TRUE(RobotConstants::PICK_MAX_CM + kMarginCm <= r.maxCm);
    }
    const ArmIKSolution target =
        ArmKinematics::solve(kConfig, kLimits, RobotConstants::PICK_TARGET_CM, RobotConstants::PICK_HEIGHT_CM);
    TEST_ASSERT_TRUE(target.reachable);
    TEST_ASSERT_EQUAL_FLOAT(-90.0f + kConfig.approachFromVertDeg, target.usedPhiDeg);
}

static void test_stand_off_is_derived_from_the_pick_target()
{
    TEST_ASSERT_EQUAL_FLOAT((RobotConstants::PICK_TARGET_CM + RobotConstants::US_OFFSET_FROM_CENTER_CM) * 10.0f,
                            RobotConstants::PICK_STAND_OFF_MM);
}

static void test_pick_range_check_is_inclusive_and_rejects_outside()
{
    TEST_ASSERT_TRUE(RobotConstants::isPickDistanceInRange(RobotConstants::PICK_MIN_CM));
    TEST_ASSERT_TRUE(RobotConstants::isPickDistanceInRange(RobotConstants::PICK_MAX_CM));
    TEST_ASSERT_TRUE(RobotConstants::isPickDistanceInRange(RobotConstants::PICK_TARGET_CM));
    TEST_ASSERT_FALSE(RobotConstants::isPickDistanceInRange(RobotConstants::PICK_MIN_CM - 0.01f));
    TEST_ASSERT_FALSE(RobotConstants::isPickDistanceInRange(RobotConstants::PICK_MAX_CM + 0.01f));
    TEST_ASSERT_FALSE(RobotConstants::isPickDistanceInRange(25.0f)); // old arm_direct clamp limit
}

static void test_default_height_is_used_when_height_is_not_positive()
{
    const ArmIKSolution a = ArmKinematics::solve(kConfig, kLimits, 14.0f, -1.0f);
    const ArmIKSolution b = ArmKinematics::solve(kConfig, kLimits, 14.0f, RobotConstants::PICK_HEIGHT_CM);
    TEST_ASSERT_TRUE(a.reachable);
    TEST_ASSERT_EQUAL_FLOAT(b.j1Deg, a.j1Deg);
    TEST_ASSERT_EQUAL_FLOAT(b.j2Deg, a.j2Deg);
    TEST_ASSERT_EQUAL_FLOAT(b.j3Deg, a.j3Deg);
}

// forwardTip() must invert solve(): the tip lands on the requested target.
static void test_forward_kinematics_inverts_the_solver()
{
    for (float d = 8.0f; d <= 19.0f; d += 1.0f)
    {
        const ArmIKSolution sol = ArmKinematics::solve(kConfig, kLimits, d, kTableHeightCm);
        TEST_ASSERT_TRUE(sol.reachable);
        const ArmTipPosition tip = ArmKinematics::forwardTip(kConfig, sol.j1Deg, sol.j2Deg, sol.j3Deg,
                                                             kConfig.xOffsetCm, 0.0f, 0.0f, 0.0f);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, d, tip.distanceFromSensorCm);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, kTableHeightCm, tip.heightGroundCm);
    }
}

// Bench procedure in simulation: ikgo 10/12/14/16/18 with today's (uncalibrated) config on an
// arm whose true offsets are known; armcal must recover them from the measured tip positions.
static void test_calibration_fit_recovers_known_offsets()
{
    const float trueX  = kConfig.xOffsetCm + 1.2f;
    const float trueJ1 = 3.0f;
    const float trueJ2 = -4.0f;
    const float trueJ3 = 2.5f;

    ArmCalibSample samples[5];
    int            n = 0;
    for (float d = 10.0f; d <= 18.0f; d += 2.0f)
    {
        const ArmIKSolution  sol = ArmKinematics::solve(kConfig, kLimits, d, -1.0f);
        const ArmTipPosition tip =
            ArmKinematics::forwardTip(kConfig, sol.j1Deg, sol.j2Deg, sol.j3Deg, trueX, trueJ1, trueJ2, trueJ3);
        samples[n++] = {sol.j1Deg, sol.j2Deg, sol.j3Deg, tip.distanceFromSensorCm, tip.heightGroundCm};
    }
    const ArmCalibFit fit = ArmKinematics::fitCalibration(kConfig, samples, n);
    TEST_ASSERT_TRUE(fit.ok);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, trueX, fit.xOffsetCm);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, trueJ1, fit.j1OffsetDeg);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, trueJ2, fit.j2OffsetDeg);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, trueJ3, fit.j3OffsetDeg);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, fit.rmsErrorCm);

    // With the fitted values in the config, ikgo puts the real tip on the target.
    ArmGeometryConfig calibrated = kConfig;
    calibrated.xOffsetCm         = fit.xOffsetCm;
    calibrated.j1OffsetDeg       = fit.j1OffsetDeg;
    calibrated.j2OffsetDeg       = fit.j2OffsetDeg;
    calibrated.j3OffsetDeg       = fit.j3OffsetDeg;
    const ArmIKSolution  sol     = ArmKinematics::solve(calibrated, kLimits, 14.0f, -1.0f);
    const ArmTipPosition tip =
        ArmKinematics::forwardTip(kConfig, sol.j1Deg, sol.j2Deg, sol.j3Deg, trueX, trueJ1, trueJ2, trueJ3);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 14.0f, tip.distanceFromSensorCm);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, kConfig.defaultPickHeightCm, tip.heightGroundCm);
}

static void test_calibration_fit_needs_three_samples()
{
    const ArmCalibSample samples[2] = {{100, 90, 120, 10, 3}, {120, 60, 130, 14, 3}};
    TEST_ASSERT_FALSE(ArmKinematics::fitCalibration(kConfig, samples, 2).ok);
}

// The default grasp height is the ball centre; with a 6 cm ball that is today's 3 cm.
static void test_pick_height_is_half_the_ball_diameter()
{
    TEST_ASSERT_EQUAL_FLOAT(RobotConstants::PAPER_BALL_DIAMETER_CM / 2.0f, RobotConstants::PICK_HEIGHT_CM);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, RobotConstants::PICK_HEIGHT_CM);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, ArmGeometryConfig{}.defaultPickHeightCm);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_reference_table_is_reproduced);
    RUN_TEST(test_beyond_21_5_cm_is_unreachable);
    RUN_TEST(test_reachable_range_at_pick_heights);
    RUN_TEST(test_pick_range_has_margin_inside_the_reach);
    RUN_TEST(test_stand_off_is_derived_from_the_pick_target);
    RUN_TEST(test_pick_range_check_is_inclusive_and_rejects_outside);
    RUN_TEST(test_default_height_is_used_when_height_is_not_positive);
    RUN_TEST(test_forward_kinematics_inverts_the_solver);
    RUN_TEST(test_calibration_fit_recovers_known_offsets);
    RUN_TEST(test_calibration_fit_needs_three_samples);
    RUN_TEST(test_pick_height_is_half_the_ball_diameter);
    return UNITY_END();
}
