#include "jog.h"
#include "joint_encoder.h"
#include "general_6s.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {

constexpr int reference_step_cycles = 580; // One checked target per 1 ms servo cycle.
constexpr int min_step_cycles = 200;  // Keep a smooth ramp even for submillimetre strokes.
constexpr int duration_search_tolerance_cycles = 20;
constexpr double reference_step_m = 0.015;
constexpr double min_step_m = 0.001 / 32.0;
constexpr double distance_search_tolerance_m = 0.00025;
constexpr double joint_limit_deg_per_sample = 0.050; // At most 72 whole encoder counts per cycle.
constexpr double encoder_position_tolerance_m = 0.000020;
constexpr double encoder_rotation_tolerance = 0.000100;

double quintic_fraction(double t)
{
    return t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
}

class StepExceedsDistanceLimit : public std::runtime_error {
public:
    StepExceedsDistanceLimit() : std::runtime_error("Encoder rounding exceeds the Cartesian travel limit.") {}
};

General_6S calibrated_robot()
{
    // Encoder calibration from the successful lab 2 main.cpp. Its FK and IK
    // use the matching modified DH parameters within general_6s.cpp.
    Motor_Param motor;
    for (int joint = 0; joint < 6; ++joint) {
        motor.encoder.singleTurnEncoder[joint] = joint_encoder::zero_deg[joint];
        motor.encoder.direction[joint] = joint_encoder::direction[joint];
        motor.encoder.encoderResolution[joint] = joint_encoder::resolution_bits;
        motor.encoder.reducRatio[joint] = 1.0;
        motor.encoder.deviation[joint] = 0.0;
    }
    General_6S robot;
    robot.set_param(motor.encoder, motor, DH_param{}, Decare_Para{});
    return robot;
}

VectorXd to_angles(const General_6S& robot, const Frame& counts)
{
    VectorXd angles(6);
    for (int joint = 0; joint < 6; ++joint) {
        robot.incToAngle(counts[joint], angles(joint), joint);
    }
    return angles;
}

Frame to_counts(const General_6S& robot, const VectorXd& angles)
{
    Frame counts{};
    for (int joint = 0; joint < 6; ++joint) {
        robot.angleToInc(angles(joint), counts[joint], joint);
    }
    return counts;
}

MatrixXd flange_pose(General_6S& robot, const VectorXd& angles)
{
    MatrixXd pose;
    robot.calc_forward_kin(angles, pose);
    if (!pose.allFinite()) {
        throw std::runtime_error("Non-finite flange pose.");
    }
    return pose;
}

void check_pose(const MatrixXd& pose, const MatrixXd& target,
                double position_tolerance_m, double rotation_tolerance)
{
    if ((pose.block<3, 1>(0, 3) - target.block<3, 1>(0, 3)).norm() > position_tolerance_m ||
        (pose.block<3, 3>(0, 0) - target.block<3, 3>(0, 0)).norm() > rotation_tolerance) {
        throw std::runtime_error("Cartesian target failed forward-kinematics verification.");
    }
}

void check_joint_motion(const VectorXd& angles, const VectorXd& previous)
{
    if ((angles - previous).cwiseAbs().maxCoeff() > joint_limit_deg_per_sample) {
        throw std::runtime_error("Cartesian step exceeds the joint rate limit.");
    }
}

void check_singularity(General_6S& robot, const VectorXd& angles, const MatrixXd& pose)
{
    // Approximate the geometric Jacobian from the same FK used for verification.
    // Scale the angular rows by the 0.425 m upper-arm link length, so all rows
    // are in m/rad before testing the minimum singular value.
    constexpr double difference_deg = 0.01;
    constexpr double rotation_scale_m = 0.425;
    constexpr double min_singular_value = 0.001;
    Matrix<double, 6, 6> jacobian;
    for (int joint = 0; joint < 6; ++joint) {
        VectorXd plus = angles;
        VectorXd minus = angles;
        plus(joint) += difference_deg;
        minus(joint) -= difference_deg;
        const MatrixXd derivative = (flange_pose(robot, plus) - flange_pose(robot, minus)) /
                                    (2.0 * deg2rad(difference_deg));
        jacobian.block<3, 1>(0, joint) = derivative.block<3, 1>(0, 3);
        const Matrix3d omega = derivative.block<3, 3>(0, 0) * pose.block<3, 3>(0, 0).transpose();
        jacobian.block<3, 1>(3, joint) = (0.5 * rotation_scale_m) *
            Vector3d(omega(2, 1) - omega(1, 2), omega(0, 2) - omega(2, 0), omega(1, 0) - omega(0, 1));
    }
    const JacobiSVD<Matrix<double, 6, 6>> svd(jacobian);
    if (svd.singularValues().minCoeff() < min_singular_value) {
        throw std::runtime_error("Cartesian step is too close to a kinematic singularity.");
    }
}

std::vector<Frame> plan_distance(General_6S& robot, const VectorXd& start_angles,
                                 const MatrixXd& start_pose, int axis,
                                 double displacement_m, double distance_limit_m,
                                 int samples_per_step)
{
    MatrixXd target = start_pose;

    std::vector<Frame> frames;
    frames.reserve(samples_per_step);
    VectorXd previous_command = start_angles;
    VectorXd previous_solution = start_angles;
    VectorXd solution(6);
    Vector3d actual_displacement = Vector3d::Zero();
    for (int sample = 1; sample <= samples_per_step; ++sample) {
        const double t = static_cast<double>(sample) / samples_per_step;
        const double fraction = quintic_fraction(t);
        target(axis, 3) = start_pose(axis, 3) + displacement_m * fraction;
        robot.calc_inverse_kin(target, previous_solution, solution);
        // The lab 2 solver returns its seed unchanged when it cannot solve.
        if (!solution.allFinite() || (solution - previous_solution).isZero(0.0)) {
            throw std::runtime_error("No inverse-kinematics solution for the Cartesian target.");
        }
        check_joint_motion(solution, previous_solution);
        check_pose(flange_pose(robot, solution), target, 1e-7, 1e-6);

        const Frame counts = to_counts(robot, solution);
        const VectorXd command = to_angles(robot, counts);
        const MatrixXd command_pose = flange_pose(robot, command);
        check_joint_motion(command, previous_command);
        check_pose(command_pose, target, encoder_position_tolerance_m, encoder_rotation_tolerance);
        if (!(command - previous_command).isZero(0.0)) {
            check_singularity(robot, command, command_pose);
        }
        actual_displacement = command_pose.block<3, 1>(0, 3) - start_pose.block<3, 1>(0, 3);
        if (actual_displacement.norm() > distance_limit_m) {
            throw StepExceedsDistanceLimit();
        }

        frames.push_back(counts);
        previous_solution = solution;
        previous_command = command;
    }

    // Bound the terminal error relative to the requested distance so the
    // shortest steps still move measurably along the commanded axis.
    const double endpoint_tolerance_m = std::min(encoder_position_tolerance_m,
                                                 std::abs(displacement_m) / 4.0);
    actual_displacement(axis) -= displacement_m;
    if (actual_displacement.norm() > endpoint_tolerance_m) {
        throw std::runtime_error("Encoder rounding obscures the requested Cartesian endpoint.");
    }
    return frames;
}

std::vector<Frame> plan_stroke(const Frame& start, int axis, int sign, int speed_percent,
                               double distance_limit_m, double distance_tolerance_m)
{
    if (axis < 0 || axis > 2 || (sign != -1 && sign != 1)) {
        throw std::invalid_argument("Cartesian jogging requires X/Y/Z and a direction of -1 or +1.");
    }
    if (!valid_motion_speed_percent(speed_percent)) {
        throw std::invalid_argument("Motion speed must be 25, 50, 75 or 100 percent.");
    }

    General_6S robot = calibrated_robot();
    const VectorXd start_angles = to_angles(robot, start);
    const MatrixXd start_pose = flange_pose(robot, start_angles);
    check_singularity(robot, start_angles, start_pose);

    const double duration_scale = static_cast<double>(default_motion_speed_percent) / speed_percent;
    const double reference_cycles = reference_step_cycles * duration_scale;
    const int max_cycles = static_cast<int>(std::ceil(
        reference_cycles * std::max(1.0, distance_limit_m / reference_step_m)));
    const int min_cycles = static_cast<int>(std::ceil(min_step_cycles * duration_scale));
    const int duration_tolerance = static_cast<int>(std::ceil(duration_search_tolerance_cycles * duration_scale));
    double accepted_m = 0.0;
    double upper_m = distance_limit_m;
    double distance_m = distance_limit_m;
    std::vector<Frame> best;
    auto plan = [&](double distance, int cycles) {
        return plan_distance(robot, start_angles, start_pose, axis,
                             sign * distance, distance_limit_m, cycles);
    };
    for (;;) {
        try {
            best = plan(distance_m, max_cycles);
            accepted_m = distance_m;
        } catch (const StepExceedsDistanceLimit&) {
            upper_m = distance_m;
            if (distance_m == distance_limit_m) {
                distance_m -= encoder_position_tolerance_m;
                continue;
            }
            if (distance_m <= min_step_m) throw;
        } catch (const std::runtime_error&) {
            if (distance_m <= min_step_m) throw;
            upper_m = distance_m;
        } catch (const std::out_of_range&) {
            if (distance_m <= min_step_m) throw;
            upper_m = distance_m;
        }
        if (!best.empty() && upper_m - accepted_m <= distance_tolerance_m) break;
        distance_m = std::max(min_step_m, (accepted_m + upper_m) * 0.5);
    }

    // Keep the accepted distance and try the requested speed for that stroke.
    // If it would exceed a check, keep looking up to the proven duration.
    const int nominal = static_cast<int>(std::ceil(reference_cycles * (accepted_m / reference_step_m)));
    int cycles = std::max(min_cycles, nominal);
    int fast = cycles, slow = max_cycles;
    while (cycles < slow) {
        try {
            best = plan(accepted_m, cycles);
            slow = cycles;
        } catch (const std::runtime_error&) {
            fast = cycles;
        } catch (const std::out_of_range&) {
            fast = cycles;
        }
        if (slow - fast <= duration_tolerance) break;
        cycles = (fast + slow) / 2;
    }
    return best;
}

} // namespace

Frame simulation_start()
{
    const General_6S robot = calibrated_robot();
    VectorXd angles(6);
    angles << -20.0, 5.0, 85.0, 5.0, -90.0, 0.0;
    return to_counts(robot, angles);
}

XYZ flange_mm(const Frame& frame)
{
    General_6S robot = calibrated_robot();
    const MatrixXd pose = flange_pose(robot, to_angles(robot, frame));
    return {{1000.0 * pose(0, 3), 1000.0 * pose(1, 3), 1000.0 * pose(2, 3)}};
}

std::vector<Frame> plan_step(const Frame& start, int axis, int sign, int speed_percent)
{
    return plan_stroke(start, axis, sign, speed_percent, reference_step_m, distance_search_tolerance_m);
}

std::vector<Frame> plan_step_mm(const Frame& start, int axis, int sign, double distance_mm)
{
    if (!valid_cartesian_jog_mm(distance_mm)) {
        throw std::invalid_argument("Cartesian travel must be between 0.1 and 20 mm.");
    }
    const double distance_m = distance_mm / 1000.0;
    const double distance_tolerance_m = std::min(encoder_position_tolerance_m / 8.0, distance_m / 50.0);
    return plan_stroke(start, axis, sign, default_motion_speed_percent, distance_m, distance_tolerance_m);
}
