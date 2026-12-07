#include "scenarios.hpp"

#include <algorithm>
#include <cmath>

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
    Pose target = start;
    if (scenario == Scenario::figure8) {
        const double angle = 2.0 * aubo_local::kPi * progress;
        target.pos.x += 0.040 * std::sin(angle);
        target.pos.y += 0.025 * std::sin(2.0 * angle);
        return target;
    }
    if (scenario == Scenario::linear_rpy) {
        target.pos.x += 0.070 * progress;
        target.pos.y -= 0.030 * progress;
        target.pos.z += 0.050 * progress;
        const Quat rotation = aubo_local::rpyToQuat(degToRad(12.0) * progress,
                                                   degToRad(-8.0) * progress,
                                                   degToRad(15.0) * progress);
        target.ori = composeRotation(start.ori, rotation);
        return target;
    }

    const double angle = 4.0 * aubo_local::kPi * progress;
    const bool helix = scenario == Scenario::helical_rot;
    const double initial_radius = helix ? 0.045 : 0.015;
    const double radius = helix ? initial_radius : initial_radius + 0.045 * progress;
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

}  // namespace

bool parseScenario(std::string_view name, Scenario& scenario) {
    if (name == "spiral") {
        scenario = Scenario::spiral;
    } else if (name == "helical_rot") {
        scenario = Scenario::helical_rot;
    } else if (name == "singular") {
        scenario = Scenario::singular;
    } else if (name == "figure8") {
        scenario = Scenario::figure8;
    } else if (name == "linear_rpy") {
        scenario = Scenario::linear_rpy;
    } else {
        return false;
    }
    return true;
}

aubo_motion::MotionPlan planScenario(Scenario scenario, const JointArray& initial,
                  const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits) {
    const double elbow = initial[2] < 0.0 ? -1.0 : 1.0;
    const double wrist = initial[kWristPitch] < 0.0 ? -1.0 : 1.0;
    const double wrist_angle = scenario == Scenario::singular ? 25.0 : 75.0;
    const double base_angle = std::clamp(initial[0], degToRad(-160.0), degToRad(160.0));
    const JointArray anchor = {base_angle, degToRad(-15.0 * elbow), degToRad(90.0 * elbow),
                               degToRad(15.0 * elbow), degToRad(wrist_angle * wrist), 0.0};
    aubo_motion::MotionPlan plan;
    plan.approach = aubo_traj::generateSCurveTrajectory(initial, anchor, limits);
    if (scenario == Scenario::singular) {
        JointArray wrist_flat = anchor;
        wrist_flat[kWristPitch] = 0.0;
        auto reference = aubo_traj::generateSCurveTrajectory(anchor, wrist_flat, limits);
        // Hold at the wrist singularity so it is visible in AuboPE.
        const auto dwell_points = static_cast<std::size_t>(std::ceil(0.5 / limits.dt));
        reference.insert(reference.end(), dwell_points, wrist_flat);
        plan.path = aubo_traj::verifyJointTrajectoryIK(reference, spec, 1e-7);
        plan.reported_joint = kWristPitch;
    } else {
        const Pose start = aubo_local::forwardKinematics(anchor, spec.dh);
        plan.path = aubo_traj::generateCartesianTrajectory(anchor, spec, limits,
            [scenario, &start](double progress) { return cartesianPose(scenario, start, progress); });
    }
    plan.return_path = aubo_traj::generateSCurveTrajectory(plan.path.joints.back(), initial, limits);
    return plan;
}

}  // namespace aubo_sim
