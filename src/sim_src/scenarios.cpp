#include "scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace aubo_sim {
namespace {

using aubo_local::JointArray;
using aubo_local::Pose;
using aubo_local::Quat;
using aubo_local::degToRad;

constexpr std::size_t kWristPitch = 4;

Quat composeRotation(const Quat& base, const Quat& local) {
    return aubo_local::quatNormalize({
        base.w * local.w - base.x * local.x - base.y * local.y - base.z * local.z,
        base.w * local.x + base.x * local.w + base.y * local.z - base.z * local.y,
        base.w * local.y - base.x * local.z + base.y * local.w + base.z * local.x,
        base.w * local.z + base.x * local.y - base.y * local.x + base.z * local.w,
    });
}

Pose cartesianPose(Scenario scenario, const Pose& start, double progress) {
    const double angle = 4.0 * aubo_local::kPi * progress;
    const bool helix = scenario == Scenario::helical_rot;
    const double initial_radius = helix ? 0.045 : 0.015;
    const double radius = helix ? initial_radius : initial_radius + 0.045 * progress;
    Pose target = start;
    target.pos.x += radius * std::cos(angle) - initial_radius;
    target.pos.y += radius * std::sin(angle);
    if (helix) {
        target.pos.z += 0.10 * progress;
        // Apply roll, pitch and yaw in the tool's initial orientation frame.
        const Quat rotation = aubo_local::rpyToQuat(
            degToRad(8.0) * std::sin(angle),
            degToRad(10.0) * std::sin(angle / 2.0),
            degToRad(12.0) * std::sin(1.5 * angle));
        target.ori = composeRotation(start.ori, rotation);
    }
    return target;
}

bool withinMotionLimits(const std::vector<JointArray>& path, const aubo_traj::MotionLimits& limits) {
    JointArray prev_velocity{}, prev_acceleration{};
    // Include the transition to rest at both ends when checking acceleration and jerk.
    for (std::size_t step = 1; step <= path.size() + 1; ++step) {
        const auto& previous = path[std::min(step - 1, path.size() - 1)];
        const auto& current = path[std::min(step, path.size() - 1)];
        for (std::size_t joint = 0; joint < current.size(); ++joint) {
            const double velocity = (current[joint] - previous[joint]) / limits.dt;
            const double acceleration = (velocity - prev_velocity[joint]) / limits.dt;
            const double jerk = (acceleration - prev_acceleration[joint]) / limits.dt;
            if (std::abs(velocity) > limits.max_vel[joint] + 1e-7 ||
                std::abs(acceleration) > limits.max_acc[joint] + 1e-7 ||
                std::abs(jerk) > limits.max_jerk[joint] + 1e-7) {
                return false;
            }
            prev_velocity[joint] = velocity;
            prev_acceleration[joint] = acceleration;
        }
    }
    return true;
}

void planCartesian(Scenario scenario, const JointArray& anchor, const aubo_local::RobotSpec& spec,
                   const aubo_traj::MotionLimits& limits, Plan& plan) {
    const Pose start = aubo_local::forwardKinematics(anchor, spec.dh);
    constexpr double max_duration = 35.0;
    for (double duration = 6.0;; duration = std::min(max_duration, duration * 1.5)) {
        const auto steps = static_cast<std::size_t>(std::ceil(duration / limits.dt));
        plan.path.clear();
        plan.path_poses.clear();
        plan.path.reserve(steps + 1);
        plan.path_poses.reserve(steps + 1);
        plan.path.push_back(anchor);
        plan.path_poses.push_back(start);
        for (std::size_t step = 1; step <= steps; ++step) {
            const double u = static_cast<double>(step) / static_cast<double>(steps);
            const double progress = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
            const Pose target = cartesianPose(scenario, start, progress);
            const auto ik = aubo_local::solveBestIK(target, plan.path.back(), spec);
            if (!ik.ok) {
                throw std::runtime_error("Cartesian IK failed at waypoint " + std::to_string(step));
            }
            plan.path.push_back(ik.joints);
            plan.path_poses.push_back(target);
        }
        if (withinMotionLimits(plan.path, limits)) {
            return;
        }
        if (duration == max_duration) {
            break;
        }
    }
    throw std::runtime_error("Cartesian path exceeds joint velocity, acceleration or jerk limits");
}

void planSingular(const JointArray& anchor, const aubo_local::RobotSpec& spec,
                  const aubo_traj::MotionLimits& limits, Plan& plan) {
    JointArray singular = anchor;
    singular[kWristPitch] = 0.0;
    const auto approach = aubo_traj::generateSCurveTrajectory(anchor, singular, limits);
    JointArray seed = anchor;
    double max_branch_difference = 0.0;
    for (const auto& joints : approach) {
        const Pose target = aubo_local::forwardKinematics(joints, spec.dh);
        const auto ik = aubo_local::solveBestIK(target, seed, spec);
        if (!ik.ok) {
            throw std::runtime_error("IK failed while approaching the wrist singularity");
        }
        for (std::size_t joint = 0; joint < joints.size(); ++joint) {
            max_branch_difference = std::max(max_branch_difference,
                                              std::abs(ik.joints[joint] - joints[joint]));
        }
        plan.path.push_back(ik.joints);
        plan.path_poses.push_back(target);
        seed = ik.joints;
    }
    if (max_branch_difference > 1e-5 || std::abs(seed[kWristPitch]) > 1e-7) {
        throw std::runtime_error("IK changed branch or missed J5 = 0 at the wrist singularity");
    }

    // Hold at the singular pose so it is visible in AuboPE and available for readback.
    const auto dwell_points = static_cast<std::size_t>(std::ceil(0.5 / limits.dt));
    const Pose target = plan.path_poses.back();
    plan.path.insert(plan.path.end(), dwell_points, seed);
    plan.path_poses.insert(plan.path_poses.end(), dwell_points, target);
}

}  // namespace

bool parseScenario(std::string_view name, Scenario& scenario) {
    if (name == "spiral") {
        scenario = Scenario::spiral;
    } else if (name == "helical_rot") {
        scenario = Scenario::helical_rot;
    } else if (name == "singular") {
        scenario = Scenario::singular;
    } else {
        return false;
    }
    return true;
}

double orientationErrorRad(const Quat& actual, const Quat& desired) {
    const auto a = aubo_local::quatNormalize(actual);
    const auto b = aubo_local::quatNormalize(desired);
    const double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
}

Plan planScenario(Scenario scenario, const JointArray& initial,
                  const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits) {
    const double elbow = initial[2] < 0.0 ? -1.0 : 1.0;
    const double wrist = initial[kWristPitch] < 0.0 ? -1.0 : 1.0;
    const double wrist_angle = scenario == Scenario::singular ? 25.0 : 75.0;
    const double base_angle = std::clamp(initial[0], degToRad(-160.0), degToRad(160.0));
    const JointArray anchor = {base_angle, degToRad(-15.0 * elbow), degToRad(90.0 * elbow),
                               degToRad(15.0 * elbow), degToRad(wrist_angle * wrist), 0.0};
    Plan plan;
    plan.approach = aubo_traj::generateSCurveTrajectory(initial, anchor, limits);
    if (scenario == Scenario::singular) {
        planSingular(anchor, spec, limits, plan);
    } else {
        planCartesian(scenario, anchor, spec, limits, plan);
    }
    plan.return_path = aubo_traj::generateSCurveTrajectory(plan.path.back(), initial, limits);
    return plan;
}

}  // namespace aubo_sim
