#pragma once

/**
 * @file ArmKinematics.h
 * @brief Pure 2D 3-DOF inverse kinematics for the arm, plus the reachable-range search.
 *
 * Host-compilable (no Arduino headers): ServoArm (Motion 2350) and the native tests
 * use the same code. Lengths in cm, angles in degrees.
 */

#include <math.h>

#include <RobotConstants.h>

/**
 * @brief Tunable physical geometry and Inverse Kinematics parameters for the robotic arm.
 *        All lengths are in centimeters (cm) and angles are in degrees.
 *        Edit default values in RobotConstants.h or modify at runtime via ServoArm::config().
 */
struct ArmGeometryConfig
{
    // Physical link lengths (pivot-to-pivot straight-line distances, in cm)
    float l1Cm = RobotConstants::ARM_L1_CM; // J1 pivot to J2 pivot
    float l2Cm = RobotConstants::ARM_L2_CM; // J2 pivot to J3 pivot
    float l3Cm = RobotConstants::ARM_L3_CM; // J3 pivot to gripper grasping center

    // Mounting offsets relative to ground and front ultrasonic sensor (in cm)
    float zBaseCm   = RobotConstants::ARM_BASE_HEIGHT_CM;      // Height from floor up to J1 pivot axis
    float xOffsetCm = RobotConstants::ARM_X_OFFSET_FROM_US_CM; // Horizontal offset from J1 pivot to front US face
                                                               // Formula: x_from_J1 = sensorDistanceCm + xOffsetCm
                                                               // (+value if front US is ahead of J1, -value if behind)

    // Default grasping target parameters
    float defaultPickHeightCm  = RobotConstants::PICK_HEIGHT_CM; // Grasp height above floor when height <= 0
    float approachFromVertDeg  = 30.0f; // Gripper pitch angle away from vertical downward (0 = straight down)
                                        // Physical angle from +X horizontal: phi = -90 + approachFromVertDeg (-60 deg)
    float pitchSearchWindowDeg = 25.0f; // Fallback +/- pitch search window if exact angle exceeds a joint limit
    float hoverLiftJ1Deg       = 18.0f; // J1 upward lift (deg) above target before descending / after grasping
    float minJointClearanceCm  = 1.5f;  // Minimum allowed height of J2/J3 joints above ground during IK

    // Mechanical fine-tuning angle offsets (degrees added to IK-solved servo angles)
    float j1OffsetDeg = RobotConstants::ARM_J1_OFFSET_DEG;
    float j2OffsetDeg = RobotConstants::ARM_J2_OFFSET_DEG;
    float j3OffsetDeg = RobotConstants::ARM_J3_OFFSET_DEG;

    // Carry (rest-while-holding) pose after PICK completes (matches PARK so J1..J3 auto-release)
    float carryJ1Deg = 40.0f;
    float carryJ2Deg = 170.0f;
    float carryJ3Deg = 0.0f;
};

/**
 * @brief Servo angle limits used by the IK check (degrees). ServoArm's joint table is
 *        initialised from these defaults.
 */
struct ArmJointLimits
{
    float j1MinDeg = 15.0f;
    float j1MaxDeg = 165.0f;
    float j2MinDeg = 5.0f;
    float j2MaxDeg = 175.0f;
    float j3MinDeg = 0.0f;
    float j3MaxDeg = 180.0f;
};

/**
 * @brief Output of the 2D Inverse Kinematics solver.
 */
struct ArmIKSolution
{
    bool  reachable  = false;
    float j1Deg      = 90.0f;  // Solved servo angle for J1 (Base)
    float j2Deg      = 90.0f;  // Solved servo angle for J2 (Elbow)
    float j3Deg      = 90.0f;  // Solved servo angle for J3 (Wrist)
    float usedPhiDeg = -60.0f; // Actual gripper pitch angle (CCW from +X horizontal)
    float targetXCm  = 0.0f;   // Resolved horizontal distance from J1 pivot (cm)
    float targetZCm  = 0.0f;   // Resolved height above floor (cm)
};

/**
 * @brief Gripper tip position predicted by forwardTip() (cm, from the front US face and the floor).
 */
struct ArmTipPosition
{
    float distanceFromSensorCm = 0.0f;
    float heightGroundCm       = 0.0f;
};

/**
 * @brief One bench measurement for the arm calibration fit: the servo angles that were
 *        commanded and where the gripper tip actually was.
 */
struct ArmCalibSample
{
    float j1CmdDeg;
    float j2CmdDeg;
    float j3CmdDeg;
    float measuredDistanceCm; // from the front US face, forward
    float measuredHeightCm;   // above the floor
};

/**
 * @brief Result of fitCalibration(): values to copy into ArmGeometryConfig.
 */
struct ArmCalibFit
{
    bool  ok          = false;
    float xOffsetCm   = 0.0f;
    float j1OffsetDeg = 0.0f;
    float j2OffsetDeg = 0.0f;
    float j3OffsetDeg = 0.0f;
    float rmsErrorCm  = 0.0f; // RMS tip error over all samples after the fit
};

/**
 * @brief Pick distances (from the front US sensor) the IK can reach at one height.
 */
struct ArmReachRange
{
    bool  any        = false; // at least one sampled distance is reachable
    bool  contiguous = false; // no unreachable sample between minCm and maxCm
    float minCm      = 0.0f;
    float maxCm      = 0.0f;
};

namespace ArmKinematics
{
constexpr float kDegToRad = 0.017453292519943295f;
constexpr float kRadToDeg = 57.29577951308232f;

/**
 * @brief Solves the arm for one gripper pitch.
 * @param xTipCm       Horizontal distance from the J1 pivot (cm).
 * @param zTipGroundCm Height above the floor (cm).
 * @param phiDeg       Gripper pitch, CCW from +X horizontal (deg).
 * @return true and fills out when every joint is inside its limits and above the floor.
 */
inline bool solveForPitch(const ArmGeometryConfig& config, const ArmJointLimits& limits, float xTipCm,
                          float zTipGroundCm, float phiDeg, ArmIKSolution& out)
{
    const float l1 = config.l1Cm;
    const float l2 = config.l2Cm;
    const float l3 = config.l3Cm;

    // 1. Shift target height into J1 pivot frame (+X forward, +Z up)
    const float zRel   = zTipGroundCm - config.zBaseCm;
    const float phiRad = phiDeg * kDegToRad;

    // 2. Back-calculate Wrist (J3) position from Gripper tip & desired approach pitch phi
    const float xw = xTipCm - l3 * cosf(phiRad);
    const float zw = zRel - l3 * sinf(phiRad);

    // 3. Solve 2-link triangle (L1, L2) to Wrist (xw, zw) via Law of Cosines
    const float rSq = xw * xw + zw * zw;
    const float r   = sqrtf(rSq);
    if (r < 0.01f) return false;

    const float denom = 2.0f * l1 * l2;
    if (denom < 0.0001f) return false;

    float cosS2 = (rSq - l1 * l1 - l2 * l2) / denom;
    if (cosS2 < -1.0001f || cosS2 > 1.0001f)
    {
        return false; // Target is beyond reach (r > L1 + L2) or too close (r < |L1 - L2|)
    }
    cosS2 = (cosS2 < -1.0f) ? -1.0f : ((cosS2 > 1.0f) ? 1.0f : cosS2);

    // Elbow-UP configuration:
    // Servo J2 directly equals the exterior bend angle s2 in [0..180 deg]
    //   s2 =   0 deg -> L2 straight in line with L1 (max reach)
    //   s2 =  90 deg -> L2 perpendicular to L1 pointing forward
    //   s2 = 180 deg -> L2 folded back parallel to L1
    const float s2Rad = acosf(cosS2);
    const float s2Deg = s2Rad * kRadToDeg;

    // Base link physical angle theta1 (CCW from +X forward):
    //   theta1 = atan2(zw, xw) + atan2(L2 * sin(s2), L1 + L2 * cos(s2))
    const float gammaRad  = atan2f(zw, xw);
    const float psiRad    = atan2f(l2 * sinf(s2Rad), l1 + l2 * cosf(s2Rad));
    const float theta1Rad = gammaRad + psiRad;
    const float theta1Deg = theta1Rad * kRadToDeg;

    // Map physical link angles to hardware servo angles:
    //   J1: 90 deg = vertical (+90), 40 deg = tilted back (+140) => s1 = 180 - theta1
    //   J2: s2 = exterior bend angle directly
    //   J3: 90 deg = straight with L2, increasing J3 pitches gripper downward => s3 = theta12 + 90 - phi
    const float theta12Deg = theta1Deg - s2Deg;
    const float s1Deg      = 180.0f - theta1Deg;
    const float s3Deg      = theta12Deg + 90.0f - phiDeg;

    // Floor collision guard for elbow (J2) and wrist (J3) joints
    const float zJ2Ground = config.zBaseCm + l1 * sinf(theta1Rad);
    const float zJ3Ground = config.zBaseCm + zw;
    if (zJ2Ground < config.minJointClearanceCm || zJ3Ground < config.minJointClearanceCm)
    {
        return false;
    }

    // Apply optional fine-tuning mechanical offsets
    const float j1Cmd = s1Deg + config.j1OffsetDeg;
    const float j2Cmd = s2Deg + config.j2OffsetDeg;
    const float j3Cmd = s3Deg + config.j3OffsetDeg;

    // Verify all 3 servo angles lie within safe mechanical limits
    if (j1Cmd < limits.j1MinDeg || j1Cmd > limits.j1MaxDeg) return false;
    if (j2Cmd < limits.j2MinDeg || j2Cmd > limits.j2MaxDeg) return false;
    if (j3Cmd < limits.j3MinDeg || j3Cmd > limits.j3MaxDeg) return false;

    out.reachable  = true;
    out.j1Deg      = j1Cmd;
    out.j2Deg      = j2Cmd;
    out.j3Deg      = j3Cmd;
    out.usedPhiDeg = phiDeg;
    out.targetXCm  = xTipCm;
    out.targetZCm  = zTipGroundCm;
    return true;
}

/**
 * @brief Solves for a target given as distance from the front US sensor. Tries the
 *        preferred pitch first, then +/- 5 deg steps within pitchSearchWindowDeg.
 * @param heightGroundCm Grasp height above the floor; <= 0 uses defaultPickHeightCm.
 */
inline ArmIKSolution solve(const ArmGeometryConfig& config, const ArmJointLimits& limits,
                           float distanceFromSensorCm, float heightGroundCm)
{
    ArmIKSolution sol;
    const float   xTipCm = distanceFromSensorCm + config.xOffsetCm;
    const float   zTipCm = (heightGroundCm > 0.0f) ? heightGroundCm : config.defaultPickHeightCm;

    // Preferred gripper pitch: approachFromVertDeg away from vertical downward (-90 deg)
    // Example: approachFromVertDeg = 30 => phi = -60 deg from +X horizontal
    const float preferredPhi = -90.0f + config.approachFromVertDeg;

    // Try exact preferred approach angle first
    if (solveForPitch(config, limits, xTipCm, zTipCm, preferredPhi, sol))
    {
        return sol;
    }

    // Fallback: search symmetrically in 5-degree steps within +/- pitchSearchWindowDeg
    const float maxWindow = fabsf(config.pitchSearchWindowDeg);
    for (float delta = 5.0f; delta <= maxWindow + 0.01f; delta += 5.0f)
    {
        if (solveForPitch(config, limits, xTipCm, zTipCm, preferredPhi + delta, sol))
        {
            return sol;
        }
        if (solveForPitch(config, limits, xTipCm, zTipCm, preferredPhi - delta, sol))
        {
            return sol;
        }
    }

    sol.reachable = false;
    sol.targetXCm = xTipCm;
    sol.targetZCm = zTipCm;
    return sol;
}

/**
 * @brief Samples solve() over distances from the front US sensor and reports the
 *        reachable range at one height.
 * @param stepCm Sampling step; the range edges are accurate to this step.
 */
inline ArmReachRange reachableRange(const ArmGeometryConfig& config, const ArmJointLimits& limits,
                                    float heightGroundCm, float searchMinCm = 0.0f, float searchMaxCm = 40.0f,
                                    float stepCm = 0.05f)
{
    ArmReachRange range;
    range.contiguous    = true;
    bool      inGap     = false; // unreachable samples seen since the last reachable one
    const int steps     = static_cast<int>((searchMaxCm - searchMinCm) / stepCm + 0.5f);
    for (int i = 0; i <= steps; ++i)
    {
        const float d = searchMinCm + static_cast<float>(i) * stepCm;
        if (!solve(config, limits, d, heightGroundCm).reachable)
        {
            inGap = range.any;
            continue;
        }
        if (!range.any)
        {
            range.any   = true;
            range.minCm = d;
        }
        else if (inGap)
        {
            range.contiguous = false;
        }
        inGap       = false;
        range.maxCm = d;
    }
    range.contiguous = range.contiguous && range.any;
    return range;
}

/**
 * @brief Forward kinematics, the inverse of solveForPitch(): where the gripper tip is for
 *        given servo angles, when the servos really sit at (command - offset). Link lengths
 *        and zBaseCm come from config; the offsets are passed in so the fit can vary them.
 */
inline ArmTipPosition forwardTip(const ArmGeometryConfig& config, float j1CmdDeg, float j2CmdDeg, float j3CmdDeg,
                                 float xOffsetCm, float j1OffsetDeg, float j2OffsetDeg, float j3OffsetDeg)
{
    const double s1      = static_cast<double>(j1CmdDeg) - j1OffsetDeg;
    const double s2      = static_cast<double>(j2CmdDeg) - j2OffsetDeg;
    const double s3      = static_cast<double>(j3CmdDeg) - j3OffsetDeg;
    const double theta1  = (180.0 - s1) * kDegToRad;
    const double theta12 = theta1 - s2 * kDegToRad;
    const double phi     = theta12 + (90.0 - s3) * kDegToRad;

    const double xTip = config.l1Cm * cos(theta1) + config.l2Cm * cos(theta12) + config.l3Cm * cos(phi);
    const double zRel = config.l1Cm * sin(theta1) + config.l2Cm * sin(theta12) + config.l3Cm * sin(phi);

    ArmTipPosition tip;
    tip.distanceFromSensorCm = static_cast<float>(xTip - xOffsetCm);
    tip.heightGroundCm       = static_cast<float>(zRel + config.zBaseCm);
    return tip;
}

/**
 * @brief Least-squares fit of xOffsetCm and the three joint offsets to bench measurements
 *        (Gauss-Newton with a numerical Jacobian, started from config's current values).
 *        Link lengths and zBaseCm are taken as correct. Needs at least 3 samples (6
 *        equations for 4 unknowns); spread the samples over the pick range so x offset
 *        and J1 offset can be told apart.
 */
inline ArmCalibFit fitCalibration(const ArmGeometryConfig& config, const ArmCalibSample* samples, int count)
{
    constexpr int    kParams     = 4;
    constexpr int    kIterations = 30;
    constexpr double kStep       = 1e-3;
    constexpr double kDamping    = 1e-6; // keeps the normal equations solvable when nearly singular

    ArmCalibFit fit;
    if (samples == nullptr || count < 3) return fit;

    double p[kParams] = {config.xOffsetCm, config.j1OffsetDeg, config.j2OffsetDeg, config.j3OffsetDeg};

    auto residual = [&](const double* q, int i, double& rx, double& rz) {
        const ArmCalibSample& m   = samples[i];
        const ArmTipPosition  tip = forwardTip(config, m.j1CmdDeg, m.j2CmdDeg, m.j3CmdDeg, static_cast<float>(q[0]),
                                               static_cast<float>(q[1]), static_cast<float>(q[2]),
                                               static_cast<float>(q[3]));
        rx = static_cast<double>(tip.distanceFromSensorCm) - m.measuredDistanceCm;
        rz = static_cast<double>(tip.heightGroundCm) - m.measuredHeightCm;
    };

    for (int iter = 0; iter < kIterations; ++iter)
    {
        double jtj[kParams][kParams] = {};
        double jtr[kParams]          = {};
        for (int i = 0; i < count; ++i)
        {
            double rx0 = 0.0;
            double rz0 = 0.0;
            residual(p, i, rx0, rz0);
            double jx[kParams];
            double jz[kParams];
            for (int k = 0; k < kParams; ++k)
            {
                double q[kParams] = {p[0], p[1], p[2], p[3]};
                q[k] += kStep;
                double rx1 = 0.0;
                double rz1 = 0.0;
                residual(q, i, rx1, rz1);
                jx[k] = (rx1 - rx0) / kStep;
                jz[k] = (rz1 - rz0) / kStep;
            }
            for (int a = 0; a < kParams; ++a)
            {
                for (int b = 0; b < kParams; ++b) jtj[a][b] += jx[a] * jx[b] + jz[a] * jz[b];
                jtr[a] += jx[a] * rx0 + jz[a] * rz0;
            }
        }

        // Solve (JtJ + damping) * delta = -Jtr by Gaussian elimination with partial pivoting.
        double aug[kParams][kParams + 1];
        for (int a = 0; a < kParams; ++a)
        {
            for (int b = 0; b < kParams; ++b) aug[a][b] = jtj[a][b] + ((a == b) ? kDamping : 0.0);
            aug[a][kParams] = -jtr[a];
        }
        for (int col = 0; col < kParams; ++col)
        {
            int pivot = col;
            for (int r = col + 1; r < kParams; ++r)
            {
                if (fabs(aug[r][col]) > fabs(aug[pivot][col])) pivot = r;
            }
            if (fabs(aug[pivot][col]) < 1e-12) return fit;
            for (int c = 0; c <= kParams; ++c)
            {
                const double t   = aug[col][c];
                aug[col][c]      = aug[pivot][c];
                aug[pivot][c]    = t;
            }
            for (int r = 0; r < kParams; ++r)
            {
                if (r == col) continue;
                const double f = aug[r][col] / aug[col][col];
                for (int c = col; c <= kParams; ++c) aug[r][c] -= f * aug[col][c];
            }
        }
        double stepNorm = 0.0;
        for (int a = 0; a < kParams; ++a)
        {
            const double delta = aug[a][kParams] / aug[a][a];
            p[a] += delta;
            stepNorm += delta * delta;
        }
        if (stepNorm < 1e-10) break;
    }

    double sumSq = 0.0;
    for (int i = 0; i < count; ++i)
    {
        double rx = 0.0;
        double rz = 0.0;
        residual(p, i, rx, rz);
        sumSq += rx * rx + rz * rz;
    }
    fit.ok          = true;
    fit.xOffsetCm   = static_cast<float>(p[0]);
    fit.j1OffsetDeg = static_cast<float>(p[1]);
    fit.j2OffsetDeg = static_cast<float>(p[2]);
    fit.j3OffsetDeg = static_cast<float>(p[3]);
    fit.rmsErrorCm  = static_cast<float>(sqrt(sumSq / count));
    return fit;
}
} // namespace ArmKinematics
