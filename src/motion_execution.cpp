#include "motion_execution.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <utility>

namespace aubo_motion {
namespace {

using aubo_local::JointArray;
using aubo_local::Pose;

constexpr double kEndpointMm = 1.0;
constexpr double kEndpointDeg = 0.1;
constexpr double kTrackingMm = 5.0;
constexpr double kTrackingDeg = 2.0;

bool connectController(AuboJointController& ctrl, const RunOptions& options) {
    return ctrl.initialize() && ctrl.connect(options.ip, options.port, options.username, options.password);
}

class WaypointRecorder {
public:
    WaypointRecorder(AuboJointController& ctrl, std::size_t max_samples)
        : ctrl_(ctrl), max_samples_(max_samples) {}

    bool enable() {
        registered_ = ctrl_.setWaypointCallback(onWaypoint, this);
        return registered_ && ctrl_.setWaypointPush(true);
    }

    ~WaypointRecorder() {
        if (registered_) {
            const bool stopped = ctrl_.setWaypointPush(false);
            const bool unregistered = ctrl_.setWaypointCallback(nullptr, nullptr);
            if (!stopped || !unregistered) {
                std::cerr << "Could not disable waypoint telemetry cleanly\n";
            }
        }
    }

    void startCapture() {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.reserve(max_samples_);
        capturing_ = true;
    }

    std::vector<Pose> stopCapture() {
        std::lock_guard<std::mutex> lock(mutex_);
        capturing_ = false;
        return std::exchange(samples_, {});
    }

private:
    static void onWaypoint(const aubo_robot_namespace::wayPoint_S* waypoint, void* arg) {
        if (!waypoint || !arg) {
            return;
        }
        auto& recorder = *static_cast<WaypointRecorder*>(arg);
        std::lock_guard<std::mutex> lock(recorder.mutex_);
        if (!recorder.capturing_ || recorder.samples_.size() == recorder.samples_.capacity()) {
            return;
        }
        const auto& p = waypoint->cartPos.position;
        const auto& q = waypoint->orientation;
        recorder.samples_.push_back({{p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}});
    }

    AuboJointController& ctrl_;
    std::size_t max_samples_;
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

    if (planned.empty() || !std::all_of(planned.begin(), planned.end(), aubo_local::isValidPose)) {
        std::cerr << "Invalid reference poses for path tracking\n";
        return false;
    }
    std::vector<double> distance_along_path(planned.size());
    for (std::size_t i = 1; i < planned.size(); ++i) {
        distance_along_path[i] = distance_along_path[i - 1] +
                                 aubo_local::positionError(planned[i].pos, planned[i - 1].pos);
    }
    const double length = distance_along_path.back();
    if (!std::isfinite(length) || length <= 0.0) {
        std::cerr << "Planned path has no measurable length\n";
        return false;
    }
    std::array<bool, 10> covered{};
    double max_position_mm = 0.0;
    double max_orientation_deg = 0.0;
    for (const auto& measured : actual) {
        if (!aubo_local::isValidPose(measured)) {
            std::cerr << "Invalid controller waypoint pose during path tracking\n";
            return false;
        }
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
        const double angle = aubo_local::orientationErrorRad(measured.ori, planned[nearest].ori);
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
    if (sections_seen != covered.size() || max_position_mm > kTrackingMm || max_orientation_deg > kTrackingDeg) {
        std::cerr << "Path tracking failed: need samples in all " << covered.size()
                  << " sections and errors at most " << kTrackingMm << " mm and " << kTrackingDeg << " deg\n";
        return false;
    }
    return true;
}

}  // namespace

bool readVerifiedControllerPosition(AuboJointController& ctrl, const RunOptions& options,
                                    ControllerPosition& position) {
    if (!connectController(ctrl, options) || !ctrl.isConnected()) {
        std::cerr << "Controller connection could not be confirmed\n";
        return false;
    }
    std::cout << "Connected: true\n";
    if (options.simulator_only) {
        if (!ctrl.isSimulationMode()) {
            std::cerr << "The controller did not confirm Simulation Robot mode\n";
            return false;
        }
        std::cout << "Controller work mode: Simulation Robot\n";
    }
    if (!ctrl.getCurrentJoints(position.joints, &position.measured)) {
        return false;
    }

    position.local = aubo_local::forwardKinematics(position.joints, ctrl.spec().dh);
    const double error_mm = 1000.0 * aubo_local::positionError(position.measured.pos, position.local.pos);
    const double error_deg = aubo_local::radToDeg(
        aubo_local::orientationErrorRad(position.measured.ori, position.local.ori));
    if (!(error_mm <= kEndpointMm) || (options.simulator_only && !(error_deg <= kEndpointDeg))) {
        std::cerr << "Controller waypoint disagrees with PC FK: position=" << error_mm
                  << " mm, orientation=" << error_deg << " deg. Check the robot model or calibration.\n";
        return false;
    }

    const auto& limits = ctrl.spec().joint_limits;
    std::ostringstream violations;
    violations << std::fixed << std::setprecision(2);
    int violation_count = 0;
    for (std::size_t i = 0; i < position.joints.size(); ++i) {
        if ((std::isfinite(limits.min_rad[i]) &&
             position.joints[i] < limits.min_rad[i] - 1e-9) ||
            (std::isfinite(limits.max_rad[i]) &&
             position.joints[i] > limits.max_rad[i] + 1e-9)) {
            if (violation_count > 0) {
                violations << ", ";
            }
            violations << "J" << (i + 1) << "=" << aubo_local::radToDeg(position.joints[i])
                       << " deg (allowed [" << aubo_local::radToDeg(limits.min_rad[i])
                       << ", " << aubo_local::radToDeg(limits.max_rad[i]) << "] deg)";
            ++violation_count;
        }
    }
    if (violation_count > 0) {
        std::cerr << "[SAFETY] Current robot joints exceed " << ctrl.spec().name
                  << " SDK safe limits: " << violations.str()
                  << ". Jog the robot inside limits on the Teach Pendant first to avoid IK branch flips.\n";
        return false;
    }
    return true;
}

bool verifyControllerPosition(AuboJointController& ctrl, std::string_view phase,
                              const JointArray& expected, int reported_joint) {
    JointArray joints{};
    Pose measured{};
    if (!ctrl.getCurrentJoints(joints, &measured)) {
        std::cerr << phase << " endpoint could not be read\n";
        return false;
    }
    const Pose target = aubo_local::forwardKinematics(expected, ctrl.spec().dh);
    const double position_mm = 1000.0 * aubo_local::positionError(measured.pos, target.pos);
    const double orientation_deg = aubo_local::radToDeg(aubo_local::orientationErrorRad(measured.ori, target.ori));
    double joint_error_deg = 0.0;
    for (std::size_t i = 0; i < joints.size(); ++i) {
        joint_error_deg = std::max(joint_error_deg, aubo_local::radToDeg(std::abs(joints[i] - expected[i])));
    }
    std::cout << phase << " endpoint: position=" << position_mm << " mm, orientation=" << orientation_deg
              << " deg, max joint error=" << joint_error_deg << " deg\n";
    if (reported_joint >= 0 && static_cast<std::size_t>(reported_joint) < joints.size()) {
        std::cout << phase << ": measured J" << reported_joint + 1 << '='
                  << aubo_local::radToDeg(joints[reported_joint]) << " deg\n";
    }
    if (!(position_mm <= kEndpointMm && orientation_deg <= kEndpointDeg && joint_error_deg <= kEndpointDeg)) {
        std::cerr << phase << " endpoint failed: limits are " << kEndpointMm
                  << " mm for position and " << kEndpointDeg << " deg for orientation and each joint\n";
        return false;
    }
    return true;
}

bool executeTcp2CanMotion(AuboJointController& ctrl, const std::vector<MotionPhase>& phases,
                          const aubo_safety::PcSafetyGuard& guard, const aubo_traj::MotionLimits& limits,
                          const RunOptions& options, AuboJointController* telemetry,
                          AuboJointController* safety_monitor) {
    if (phases.empty()) {
        std::cerr << "TCP2CAN motion has no phases\n";
        return false;
    }
    aubo_stream::Tcp2CanStreamer streamer;
    auto config = options.stream;
    config.dt = limits.dt;
    // AuboPE does not implement the hardware diagnosis RPC.
    config.poll_diagnosis = config.poll_diagnosis && !options.simulator_only;
    config.dry_run = true;

    AuboJointController* active_monitor = nullptr;
    const auto stream = [&](const MotionPhase& phase) {
        aubo_stream::StreamReport report;
        const bool ok = streamer.streamTrajectory(
            ctrl, phase.joints, guard, limits, config, report, config.dry_run ? nullptr : active_monitor);
        if (!ok) {
            std::cerr << phase.label << (config.dry_run ? " preflight" : "") << " halted at "
                      << report.points_sent << '/' << phase.joints.size() << ": " << report.halt_reason << '\n';
        }
        if (!config.dry_run || options.stream.dry_run) {
            std::cout << std::fixed << std::setprecision(3) << phase.label << ": ok=" << (ok ? "true" : "false")
                      << ", sent=" << report.points_sent << '/' << report.total_points
                      << ", avg_tick=" << report.avg_tick_ms << " ms, max_tick=" << report.max_tick_ms << " ms";
            if (config.poll_diagnosis && !config.dry_run) {
                std::cout << ", mac_buf=[" << report.min_mac_buf << ',' << report.max_mac_buf << ']';
            }
            std::cout << '\n';
        }
        return ok;
    };

    std::size_t max_tracking_waypoints = 0;
    const JointArray* previous_endpoint = nullptr;
    for (const auto& phase : phases) {
        if (!stream(phase)) {
            return false;
        }
        if (previous_endpoint) {
            const auto transition = guard.checkStep(*previous_endpoint, phase.joints.front(), limits.dt, limits.max_vel);
            if (!transition.ok) {
                std::cerr << phase.label << " cannot follow the previous phase: " << transition.reason << '\n';
                return false;
            }
        }
        previous_endpoint = &phase.joints.back();
        if (phase.tracking_reference) {
            const auto& reference = *phase.tracking_reference;
            if (reference.size() != phase.joints.size() ||
                !std::all_of(reference.begin(), reference.end(), aubo_local::isValidPose)) {
                std::cerr << phase.label << " has an invalid waypoint tracking reference\n";
                return false;
            }
            max_tracking_waypoints = std::max(max_tracking_waypoints, reference.size());
        }
    }
    std::cout << "Preflight passed for all motion phases\n";
    if (options.stream.dry_run) {
        return true;
    }

    std::optional<WaypointRecorder> recorder;
    if (max_tracking_waypoints != 0) {
        // Waypoint push delays commands when both share an SDK connection.
        if (!telemetry || !connectController(*telemetry, options)) {
            std::cerr << "Could not open a separate waypoint telemetry connection\n";
            return false;
        }
        recorder.emplace(*telemetry, max_tracking_waypoints + 512);
        if (!recorder->enable()) {
            std::cerr << "Could not enable waypoint telemetry\n";
            return false;
        }
    }
    if (safety_monitor != nullptr) {
        if (safety_monitor->isConnected() || connectController(*safety_monitor, options)) {
            active_monitor = safety_monitor;
        } else {
            std::cerr << "[Tcp2Can] Warning: could not open separate safety monitor connection; using in-loop polling.\n";
        }
    }
    if (!ctrl.startup(options.real_robot, options.velocity, options.acceleration, options.payload_kg)) {
        if (options.shutdown_on_exit) {
            ctrl.shutdown();
        }
        return false;
    }

    config.dry_run = false;
    bool tracking_ok = true;
    for (const auto& phase : phases) {
        const bool capture = phase.tracking_reference != nullptr;
        if (capture) {
            recorder->startCapture();
        }
        const bool sent = stream(phase);
        const auto actual = capture ? recorder->stopCapture() : std::vector<Pose>{};
        if (!sent || (options.simulator_only &&
                      !verifyControllerPosition(ctrl, phase.label, phase.joints.back(), phase.reported_joint))) {
            if (options.shutdown_on_exit) {
                ctrl.shutdown();
            }
            return false;
        }
        if (capture) {
            const double duration = static_cast<double>(phase.joints.size() - 1) * limits.dt;
            tracking_ok = reportTracking(actual, *phase.tracking_reference, duration) && tracking_ok;
        }
    }
    const bool shutdown_ok = !options.shutdown_on_exit || ctrl.shutdown();
    return shutdown_ok && tracking_ok;
}

int runPlannedMotion(std::string_view name, const aubo_local::RobotSpec& spec,
                     const RunOptions& options, const MotionPlanner& plan_motion) {
    AuboJointController ctrl;
    AuboJointController telemetry;
    AuboJointController safety_monitor;
    ctrl.setRobotSpec(spec);

    const auto run = [&]() {
        ControllerPosition position;
        if (!options.ip.empty()) {
            if (!readVerifiedControllerPosition(ctrl, options, position)) {
                return 1;
            }
            std::cout << std::fixed << std::setprecision(2) << "Start joints (deg): [";
            for (std::size_t i = 0; i < position.joints.size(); ++i) {
                std::cout << aubo_local::radToDeg(position.joints[i])
                          << (i + 1 < position.joints.size() ? ", " : "");
            }
            std::cout << "]\n"
                      << std::setprecision(5)
                      << "Start pose: pos=(" << position.local.pos.x << ", "
                      << position.local.pos.y << ", " << position.local.pos.z << ") ori=("
                      << position.local.ori.w << ", " << position.local.ori.x << ", "
                      << position.local.ori.y << ", " << position.local.ori.z << ")\n";
        }
        const auto limits = aubo_traj::makeMotionLimits(spec, options.velocity, options.acceleration,
                                                       options.jerk, options.stream.dt);
        const auto plan = plan_motion(position.joints, spec, limits);
        aubo_safety::PcSafetyGuard guard(spec);
        aubo_safety::WorkspaceBounds wb = guard.workspace();
        wb.min_z = options.floor_z;
        guard.setWorkspace(wb);
        const double duration = plan.path.joints.empty() ? 0.0 : (plan.path.joints.size() - 1) * limits.dt;
        const std::size_t approach_pts = plan.approach.size() > 1 ? plan.approach.size() : 0;
        const std::size_t return_pts = plan.return_path.size() > 1 ? plan.return_path.size() : 0;
        std::cout << std::fixed << std::setprecision(3) << "Scenario: " << name
                  << ", TCP2CANBUS " << 1.0 / limits.dt << " Hz"
                  << ", approach=" << approach_pts
                  << ", path=" << plan.path.joints.size() << " points (" << duration << " s)"
                  << ", return=" << return_pts
                  << " [vel=" << options.velocity
                  << ", acc=" << options.acceleration
                  << ", jerk=" << options.jerk
                  << ", floor_z=" << options.floor_z << "]\n";
        std::vector<MotionPhase> phases;
        if (plan.approach.size() > 1) {
            phases.push_back({"Approach", plan.approach});
        }
        phases.push_back({"Path", plan.path.joints, &plan.path.poses, plan.reported_joint});
        if (plan.return_path.size() > 1) {
            phases.push_back({"Return", plan.return_path});
        }
        if (!executeTcp2CanMotion(ctrl, phases, guard, limits, options, &telemetry, &safety_monitor)) {
            return 1;
        }
        if (options.stream.dry_run) {
            std::cout << "Dry-run complete (no tcp2canbus stream sent; pass --move to execute).\n";
        } else {
            std::cout << "PASS " << name << '\n';
        }
        return 0;
    };

    int result = 1;
    try {
        result = run();
    } catch (const std::exception& e) {
        std::cerr << "Trajectory execution failed: " << e.what() << '\n';
    }
    if (!options.ip.empty() && options.shutdown_on_exit) {
        ctrl.shutdown();
    }
    return finishControllerProcess(result, !options.ip.empty());
}

int finishControllerProcess(int result, bool controller_session) {
#ifndef _WIN32
    if (controller_session) {
        // Linux SDK receive threads can hit FD_SET(-1) / closed descriptors during logout.
        // End this one-shot session after explicitly stopping motion and shutting down.
        std::cout.flush();
        std::cerr.flush();
        std::_Exit(result);
    }
#else
    (void)controller_session;
#endif
    return result;
}

}  // namespace aubo_motion
