#include "scenarios.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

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

Pose cartesianPose(Scenario scenario, const Pose& start, double progress, double diameter_mm) {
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
    const double eff_diameter_mm =
        (diameter_mm > 0.0) ? diameter_mm : defaultScenarioDiameterMm(scenario);
    if (!std::isfinite(eff_diameter_mm) || eff_diameter_mm <= 0.0) {
        throw std::invalid_argument("Scenario diameter_mm must be finite and positive");
    }
    const double max_radius = 0.5 * (eff_diameter_mm * 0.001);
    const double initial_radius = helix ? max_radius : 0.25 * max_radius;
    const double radius = helix ? max_radius : initial_radius + 0.75 * max_radius * progress;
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

double defaultScenarioDiameterMm(Scenario scenario) {
    switch (scenario) {
        case Scenario::spiral:
            return 120.0;
        case Scenario::helical_rot:
            return 90.0;
        default:
            return 0.0;
    }
}

aubo_local::Pose defaultTestInitPose() {
    return {
        {-0.172358, 0.470342, 0.314201},
        aubo_local::rpyToQuat(
            degToRad(-179.959503),
            degToRad(0.864750),
            degToRad(-0.980523)),
    };
}

bool selectSafePoseAnchor(
    const Pose& target_pose,
    const JointArray& reference_joints,
    const aubo_local::RobotSpec& spec,
    const aubo_safety::PcSafetyGuard& guard,
    JointArray& anchor_out) {
    const std::vector<JointArray> raw_sols =
        aubo_local::inverseKinematicsAll(target_pose, spec.dh, reference_joints[5]);
    const aubo_local::Mat4 T_target = aubo_local::poseToMat4(target_pose);
    constexpr std::array<double, 6> kWeights = {1.5, 1.5, 1.2, 1.0, 0.8, 0.5};

    bool found = false;
    double best_cost = std::numeric_limits<double>::infinity();

    for (const JointArray& raw : raw_sols) {
        JointArray cand{};
        bool limits_ok = true;
        for (int i = 0; i < 6; ++i) {
            if (!aubo_local::adjustAngleToLimits(
                    raw[i],
                    spec.joint_limits.min_rad[i],
                    spec.joint_limits.max_rad[i],
                    reference_joints[i],
                    cand[i])) {
                limits_ok = false;
                break;
            }
        }
        if (!limits_ok) {
            continue;
        }

        const aubo_local::Mat4 T_fk = aubo_local::forwardKinematicsMat(cand, spec.dh);
        const double pos_err = aubo_local::positionError(
            {T_fk[0][3], T_fk[1][3], T_fk[2][3]}, target_pose.pos);
        const double rot_err = aubo_local::rotationMatrixError(T_fk, T_target);
        if (pos_err >= 1e-6 || rot_err >= 1e-6) {
            continue;
        }
        if (!guard.checkJoints(cand).ok) {
            continue;
        }

        double cost = 0.0;
        for (int i = 0; i < 6; ++i) {
            const double d = cand[i] - reference_joints[i];
            cost += kWeights[i] * d * d;
        }
        if (!found || cost < best_cost) {
            found = true;
            best_cost = cost;
            anchor_out = cand;
        }
    }
    return found;
}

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
                  const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits,
                  const ScenarioParams& params) {
    aubo_motion::MotionPlan plan;
    JointArray anchor = initial;
    const bool near_straight_elbow = std::fabs(initial[2]) < degToRad(15.0);
    if (near_straight_elbow) {
        const Pose init_pose = defaultTestInitPose();
        const aubo_safety::PcSafetyGuard guard(spec);
        if (!selectSafePoseAnchor(init_pose, initial, spec, guard, anchor)) {
            throw std::runtime_error("Could not find a safe IK branch for the test init pose");
        }
        plan.approach = aubo_traj::generateSCurveTrajectory(initial, anchor, limits);
    } else {
        plan.approach = {initial};
    }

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
        const double diameter_mm = params.diameter_mm;
        plan.path = aubo_traj::generateCartesianTrajectory(anchor, spec, limits,
            [scenario, &start, diameter_mm](double progress) {
                return cartesianPose(scenario, start, progress, diameter_mm);
            });
    }
    plan.return_path = aubo_traj::generateSCurveTrajectory(plan.path.joints.back(), initial, limits);
    return plan;
}

int runFaultChecks(
    const aubo_local::RobotSpec& spec,
    double velocity,
    double acceleration,
    double jerk) {
    using aubo_local::degToRad;
    const auto limits = aubo_traj::makeMotionLimits(spec, velocity, acceleration, jerk);
    const aubo_safety::PcSafetyGuard guard(spec);
    JointArray start{};
    if (!selectSafePoseAnchor(defaultTestInitPose(), JointArray{}, spec, guard, start)) {
        std::cerr << "FAIL fault_checks: could not solve safe anchor for test init pose\n";
        return 1;
    }
    auto target = aubo_local::forwardKinematics(start, spec.dh);
    if (!aubo_local::solveBestIK(target, start, spec).ok || !guard.checkJoints(start).ok) {
        std::cerr << "FAIL fault_checks: the reference pose must pass IK and safety checks\n";
        return 1;
    }

    target.pos.x = spec.reach_m * 3.0;
    const bool ik_rejected = !aubo_local::solveBestIK(target, start, spec).ok;
    std::cout << (ik_rejected ? "PASS" : "FAIL") << " unreachable IK target at X=" << target.pos.x << " m\n";
    target = aubo_local::forwardKinematics(start, spec.dh);
    target.ori = {0.0, 0.0, 0.0, 0.0};
    const bool bad_pose_rejected = !aubo_local::solveBestIK(target, start, spec).ok;
    std::cout << (bad_pose_rejected ? "PASS" : "FAIL") << " invalid IK orientation\n";

    AuboJointController ctrl;
    aubo_stream::Tcp2CanStreamer streamer;
    aubo_stream::StreamConfig config;
    config.dt = limits.dt;
    config.dry_run = true;
    const auto expect_rejection = [&](const char* label, const std::vector<JointArray>& path,
                                      bool by_safety, std::string_view expected_reason) {
        aubo_stream::StreamReport report{};
        const bool accepted = streamer.streamTrajectory(ctrl, path, guard, limits, config, report);
        const bool rejected = !accepted && report.points_sent == 0 && report.halted_by_safety == by_safety &&
                              report.halt_reason.find(expected_reason) != std::string::npos;
        std::cout << (rejected ? "PASS " : "FAIL ") << label << ": " << report.halt_reason
                  << " (sent=" << report.points_sent << ")\n";
        return rejected;
    };

    JointArray out_of_range = start;
    out_of_range[1] = spec.joint_limits.max_rad[1] + degToRad(1.0);
    const bool limit_rejected = expect_rejection("joint limit", {out_of_range}, true, "exceeds limit");

    JointArray too_fast = start;
    too_fast[0] += 4.0 * limits.max_vel[0] * limits.dt;
    const bool speed_rejected = expect_rejection("velocity limit", {start, too_fast}, true, "velocity step exceeded");

    config.dt = std::numeric_limits<double>::quiet_NaN();
    const bool timestep_rejected = expect_rejection("invalid timestep", {start}, true, "Invalid TCP2CAN control timestep");
    config.dt = limits.dt;
    config.dry_run = false;
    const bool offline_rejected = expect_rejection("disconnected controller", {start}, false, "Controller not connected");
    if (ik_rejected && bad_pose_rejected && limit_rejected && speed_rejected && timestep_rejected && offline_rejected) {
        std::cout << "PASS fault_checks\n";
        return 0;
    }
    return 1;
}

}  // namespace aubo_sim
