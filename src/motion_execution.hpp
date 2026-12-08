#ifndef AUBO_MOTION_EXECUTION_HPP
#define AUBO_MOTION_EXECUTION_HPP

#include <functional>
#include <string>
#include <string_view>
#include <vector>

#include "tcp2can_streamer.hpp"

namespace aubo_motion {

struct RunOptions {
    std::string ip;
    int port = 8899;
    std::string username = "aubo";
    std::string password = "123456";
    bool simulator_only = false;
    bool real_robot = false;
    bool shutdown_on_exit = false;
    double velocity = 0.5;
    double acceleration = 0.5;
    double jerk = 2.0;
    double floor_z = 0.05;
    double payload_kg = 0.0;
    std::string log_path;
    std::string log_name;
    aubo_stream::StreamConfig stream;
};

struct PathLogSample {
    double time_s = 0.0;
    aubo_local::Pose pose{};
    aubo_local::JointArray joints{};
};

bool writePathLogs(
    const std::string& log_path,
    std::string_view run_name,
    const std::vector<PathLogSample>& sent_samples,
    const std::vector<PathLogSample>& received_samples,
    bool feedback_expected = true);

struct ControllerPosition {
    aubo_local::JointArray joints{};
    aubo_local::Pose measured;
    aubo_local::Pose local;
};

struct MotionPhase {
    std::string_view label;
    const std::vector<aubo_local::JointArray>& joints;
    const std::vector<aubo_local::Pose>* tracking_reference = nullptr;
    int reported_joint = -1;
};

struct MotionPlan {
    std::vector<aubo_local::JointArray> approach;
    aubo_traj::CartesianTrajectory path;
    std::vector<aubo_local::JointArray> return_path;
    int reported_joint = -1;
};

using MotionPlanner = std::function<MotionPlan(const aubo_local::JointArray&,
                                               const aubo_local::RobotSpec&,
                                               const aubo_traj::MotionLimits&)>;

bool readVerifiedControllerPosition(AuboJointController& ctrl, const RunOptions& options,
                                    ControllerPosition& position);

bool verifyControllerPosition(AuboJointController& ctrl, std::string_view phase,
                              const aubo_local::JointArray& expected, int reported_joint = -1);

bool executeTcp2CanMotion(AuboJointController& ctrl, const std::vector<MotionPhase>& phases,
                          const aubo_safety::PcSafetyGuard& guard, const aubo_traj::MotionLimits& limits,
                          const RunOptions& options, AuboJointController* telemetry = nullptr,
                          AuboJointController* safety_monitor = nullptr);

int runPlannedMotion(std::string_view name, const aubo_local::RobotSpec& spec,
                     const RunOptions& options, const MotionPlanner& plan_motion);

int finishControllerProcess(int result, bool controller_session);

// Call first in main() so UTF-8 text displays correctly on Windows. No-op elsewhere.
void enableUtf8Console();

}  // namespace aubo_motion

#endif  // AUBO_MOTION_EXECUTION_HPP
