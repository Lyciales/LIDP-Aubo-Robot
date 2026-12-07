#ifndef TRAJECTORY_GEN_HPP
#define TRAJECTORY_GEN_HPP

#include <cstddef>
#include <functional>
#include <vector>

#include "aubo_ik.hpp"

namespace aubo_traj {

struct MotionLimits {
    double dt = 0.005;  // 200 Hz default
    aubo_local::JointArray max_vel = {0.5, 0.5, 0.5, 0.5, 0.5, 0.5};
    aubo_local::JointArray max_acc = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    aubo_local::JointArray max_jerk = {4.0, 4.0, 4.0, 4.0, 4.0, 4.0};
};

struct TrajectoryMetrics {
    size_t num_points = 0;
    double duration_s = 0.0;
    double peak_vel = 0.0;
    double peak_acc = 0.0;
    double peak_jerk = 0.0;
    double max_step_ratio = 0.0;
};

struct CartesianTrajectory {
    std::vector<aubo_local::JointArray> joints;
    std::vector<aubo_local::Pose> poses;
};

CartesianTrajectory generateCartesianTrajectory(
    const aubo_local::JointArray& start, const aubo_local::RobotSpec& spec,
    const MotionLimits& limits, const std::function<aubo_local::Pose(double)>& pose_at_progress);

CartesianTrajectory verifyJointTrajectoryIK(
    const std::vector<aubo_local::JointArray>& reference,
    const aubo_local::RobotSpec& spec, double joint_tolerance);

MotionLimits makeMotionLimits(
    const aubo_local::RobotSpec& spec,
    double vel_rad_s,
    double acc_rad_s2,
    double jerk_rad_s3,
    double dt = 0.005);

aubo_local::JointArray clampJointStep(
    const aubo_local::JointArray& q_prev,
    const aubo_local::JointArray& q_desired,
    double dt,
    const aubo_local::JointArray& max_vel);

std::vector<aubo_local::JointArray> generateSCurveTrajectory(
    const aubo_local::JointArray& q_start,
    const aubo_local::JointArray& q_goal,
    const MotionLimits& limits,
    TrajectoryMetrics* metrics_out = nullptr);

}  // namespace aubo_traj

#endif  // TRAJECTORY_GEN_HPP
