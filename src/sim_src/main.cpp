#include "scenarios.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <string_view>
#include <utility>

#include "tcp2can_streamer.hpp"

namespace {

using aubo_local::JointArray;
using aubo_local::Pose;
using aubo_sim::Scenario;

constexpr double kVelocity = 0.35;      // rad/s
constexpr double kAcceleration = 0.6;  // rad/s^2
constexpr double kJerk = 3.0;          // rad/s^3
constexpr double kEndpointMm = 1.0;
constexpr double kEndpointDeg = 0.1;
constexpr std::size_t kWristPitch = 4;

class WaypointRecorder {
public:
    WaypointRecorder(ServiceInterface& service, std::size_t max_samples) : service_(service) {
        samples_.reserve(max_samples);
    }

    bool enable() {
        constexpr int success = aubo_robot_namespace::InterfaceCallSuccCode;
        registered_ = service_.robotServiceRegisterRealTimeRoadPointCallback(onWaypoint, this) == success;
        return registered_ && service_.robotServiceSetRealTimeRoadPointPush(true) == success;
    }

    ~WaypointRecorder() {
        if (registered_) {
            service_.robotServiceSetRealTimeRoadPointPush(false);
            service_.robotServiceRegisterRealTimeRoadPointCallback(nullptr, nullptr);
        }
    }

    void startCapture() {
        std::lock_guard<std::mutex> lock(mutex_);
        capturing_ = true;
    }

    std::vector<Pose> stopCapture() {
        std::lock_guard<std::mutex> lock(mutex_);
        capturing_ = false;
        return std::move(samples_);
    }

private:
    static void onWaypoint(const aubo_robot_namespace::wayPoint_S* waypoint, void* arg) {
        auto& recorder = *static_cast<WaypointRecorder*>(arg);
        std::lock_guard<std::mutex> lock(recorder.mutex_);
        if (!waypoint || !recorder.capturing_ || recorder.samples_.size() == recorder.samples_.capacity()) {
            return;
        }
        const auto& p = waypoint->cartPos.position;
        const auto& q = waypoint->orientation;
        recorder.samples_.push_back({{p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}});
    }

    ServiceInterface& service_;
    std::mutex mutex_;
    std::vector<Pose> samples_;
    bool registered_ = false;
    bool capturing_ = false;
};

bool reportTracking(const std::vector<Pose>& actual, const std::vector<Pose>& planned, double duration) {
    if (static_cast<double>(actual.size()) < duration * 5.0) {
        std::cerr << "Too few AuboPE waypoints for path tracking: " << actual.size() << '\n';
        return false;
    }

    std::vector<double> distance_along_path(planned.size());
    for (std::size_t i = 1; i < planned.size(); ++i) {
        distance_along_path[i] = distance_along_path[i - 1] +
                                 aubo_local::positionError(planned[i].pos, planned[i - 1].pos);
    }
    const double length = distance_along_path.back();
    if (!(length > 0.0)) {
        std::cerr << "Planned path has no measurable length\n";
        return false;
    }
    std::array<bool, 10> covered{};
    double max_position_mm = 0.0;
    double max_orientation_deg = 0.0;
    for (const auto& measured : actual) {
        double nearest_distance = std::numeric_limits<double>::infinity();
        std::size_t nearest = 0;
        for (std::size_t i = 0; i < planned.size(); ++i) {
            const double distance = aubo_local::positionError(measured.pos, planned[i].pos);
            if (distance < nearest_distance) {
                nearest_distance = distance;
                nearest = i;
            }
        }
        if (!std::isfinite(nearest_distance)) {
            std::cerr << "Invalid AuboPE waypoint position\n";
            return false;
        }
        const double angle = aubo_sim::orientationErrorRad(measured.ori, planned[nearest].ori);
        if (!std::isfinite(angle)) {
            std::cerr << "Invalid AuboPE waypoint orientation\n";
            return false;
        }
        max_position_mm = std::max(max_position_mm, nearest_distance * 1000.0);
        max_orientation_deg = std::max(max_orientation_deg, aubo_local::radToDeg(angle));
        const double progress = distance_along_path[nearest] / length;
        const auto section = static_cast<std::size_t>(progress * covered.size());
        covered[std::min(section, covered.size() - 1)] = true;
    }
    const auto sections_seen = static_cast<std::size_t>(std::count(covered.begin(), covered.end(), true));
    std::cout << "Path tracking: samples=" << actual.size()
              << ", sections=" << sections_seen << '/' << covered.size()
              << ", max position=" << max_position_mm << " mm"
              << ", max orientation=" << max_orientation_deg << " deg\n";
    return sections_seen == covered.size() && max_position_mm <= 5.0 && max_orientation_deg <= 2.0;
}

bool verifyEndpoint(AuboJointController& ctrl, const char* phase, const JointArray& expected,
                    bool singular = false) {
    JointArray joints{};
    Pose measured{};
    if (!ctrl.getCurrentJoints(joints, &measured)) {
        return false;
    }
    const Pose target = aubo_local::forwardKinematics(expected, ctrl.spec().dh);
    const double position_mm = 1000.0 * aubo_local::positionError(measured.pos, target.pos);
    const double orientation_deg = aubo_local::radToDeg(aubo_sim::orientationErrorRad(measured.ori, target.ori));
    double joint_error_deg = 0.0;
    for (std::size_t i = 0; i < joints.size(); ++i) {
        joint_error_deg = std::max(joint_error_deg, aubo_local::radToDeg(std::abs(joints[i] - expected[i])));
    }
    std::cout << phase << " endpoint: position=" << position_mm << " mm, orientation=" << orientation_deg
              << " deg, max joint error=" << joint_error_deg << " deg\n";
    if (singular) {
        const double j5_deg = aubo_local::radToDeg(joints[kWristPitch]);
        std::cout << "Wrist singularity: measured J5=" << j5_deg << " deg\n";
        if (!(std::abs(j5_deg) <= kEndpointDeg)) {
            return false;
        }
    }
    return position_mm <= kEndpointMm && orientation_deg <= kEndpointDeg && joint_error_deg <= kEndpointDeg;
}

int runScenario(AuboJointController& ctrl, AuboJointController& telemetry, Scenario scenario, std::string_view name,
                const char* controller_ip, bool dry_run) {
    JointArray initial{};
    if (controller_ip != nullptr) {
        if (!ctrl.initialize() || !ctrl.connect(controller_ip) || !ctrl.isSimulationMode()) {
            std::cerr << "AuboPE did not confirm Simulation Robot mode\n";
            return 1;
        }
        std::cout << "Controller work mode: Simulation Robot\n";
        Pose measured{};
        if (!ctrl.getCurrentJoints(initial, &measured)) {
            return 1;
        }
        const Pose expected = aubo_local::forwardKinematics(initial, ctrl.spec().dh);
        if (!(aubo_local::positionError(measured.pos, expected.pos) <= 0.001) ||
            !(aubo_sim::orientationErrorRad(measured.ori, expected.ori) <= aubo_local::degToRad(kEndpointDeg))) {
            std::cerr << "AuboPE waypoint and local FK disagree at the starting pose\n";
            return 1;
        }
    }

    const auto limits = aubo_traj::makeMotionLimits(ctrl.spec(), kVelocity, kAcceleration, kJerk);
    const aubo_safety::PcSafetyGuard guard(ctrl.spec());
    const auto plan = aubo_sim::planScenario(scenario, initial, ctrl.spec(), limits);
    const double path_duration = static_cast<double>(plan.path.size() - 1) * limits.dt;
    std::cout << std::fixed << std::setprecision(3) << "Scenario: " << name
              << ", TCP2CANBUS 200 Hz, path=" << plan.path.size() << " points (" << path_duration << " s)\n";
    if (scenario == Scenario::singular) {
        std::cout << "IK verified from J5=" << aubo_local::radToDeg(plan.path.front()[kWristPitch])
                  << " deg to J5=0 deg on the same branch\n";
    }

    aubo_stream::Tcp2CanStreamer streamer;
    aubo_stream::StreamConfig config;
    config.dt = limits.dt;
    config.poll_diagnosis = false;  // AuboPE does not answer the hardware-only diagnosis RPC.
    const auto stream = [&](const char* phase, const std::vector<JointArray>& path) {
        aubo_stream::StreamReport report{};
        if (!streamer.streamTrajectory(ctrl, path, guard, limits, config, report)) {
            std::cerr << phase << " halted at " << report.points_sent << '/' << path.size()
                      << ": " << report.halt_reason << '\n';
            return false;
        }
        if (!config.dry_run) {
            std::cout << phase << " sent=" << report.points_sent << '/' << report.total_points
                      << ", avg tick=" << report.avg_tick_ms << " ms, max tick=" << report.max_tick_ms << " ms\n";
        }
        return true;
    };

    if (!stream("Approach preflight", plan.approach) || !stream("Path preflight", plan.path) ||
        !stream("Return preflight", plan.return_path)) {
        return 1;
    }
    std::cout << "Preflight passed for approach, path and return\n";
    if (dry_run) {
        return 0;
    }

    if (!ctrl.startup(false, kVelocity, kAcceleration, 0.0)) {
        return 1;
    }
    // AuboPE waypoint push delays commands when they share the same SDK connection.
    if (!telemetry.initialize() || !telemetry.connect(controller_ip)) {
        std::cerr << "Could not open a separate AuboPE telemetry connection\n";
        return 1;
    }
    WaypointRecorder recorder(*telemetry.service(), plan.path.size() + 512);
    if (!recorder.enable()) {
        std::cerr << "Could not enable AuboPE waypoint telemetry\n";
        return 1;
    }

    config.dry_run = false;
    if (!stream("Approach", plan.approach) || !verifyEndpoint(ctrl, "Approach", plan.approach.back())) {
        return 1;
    }

    recorder.startCapture();
    const bool sent = stream("Path", plan.path);
    const auto actual = recorder.stopCapture();
    if (!sent || !verifyEndpoint(ctrl, "Path", plan.path.back(), scenario == Scenario::singular)) {
        return 1;
    }
    const bool tracking_ok = reportTracking(actual, plan.path_poses, path_duration);
    const bool returned = stream("Return", plan.return_path) && verifyEndpoint(ctrl, "Return", initial);
    if (tracking_ok && returned) {
        std::cout << "PASS " << name << '\n';
        return 0;
    }
    return 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    Scenario scenario{};
    if (argc < 3 || argc > 4 || !aubo_sim::parseScenario(argv[1], scenario) ||
        (argc == 4 && std::string_view(argv[3]) != "--dry-run")) {
        std::cerr << "Usage: aubo_sim {spiral|helical_rot|singular} {--offline|controller-ip [--dry-run]}\n";
        return 2;
    }

    const bool offline = std::string_view(argv[2]) == "--offline";
    if (offline && argc == 4) {
        std::cerr << "--offline already implies dry-run\n";
        return 2;
    }
    AuboJointController ctrl;
    AuboJointController telemetry;
    ctrl.setRobotSpec(aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10));
    int result = 1;
    try {
        result = runScenario(ctrl, telemetry, scenario, argv[1], offline ? nullptr : argv[2], offline || argc == 4);
    } catch (const std::exception& e) {
        std::cerr << "Simulation failed: " << e.what() << '\n';
    }
    if (!offline) {
        // The SDK receive thread can access a closed descriptor during logout on Linux.
        std::cout.flush();
        std::cerr.flush();
        std::_Exit(result);
    }
    return result;
}
