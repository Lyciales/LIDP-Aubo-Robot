#include "motion_execution.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <system_error>
#include <utility>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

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

    void startLogging(std::chrono::steady_clock::time_point t0, std::size_t max_log_samples) {
        std::lock_guard<std::mutex> lock(mutex_);
        logged_samples_.clear();
        logged_samples_.reserve(max_log_samples);
        log_t0_ = t0;
        logging_ = true;
    }

    std::vector<PathLogSample> stopLogging() {
        std::lock_guard<std::mutex> lock(mutex_);
        logging_ = false;
        return std::exchange(logged_samples_, {});
    }

private:
    static void onWaypoint(const aubo_robot_namespace::wayPoint_S* waypoint, void* arg) {
        if (!waypoint || !arg) {
            return;
        }
        auto& recorder = *static_cast<WaypointRecorder*>(arg);
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(recorder.mutex_);
        const auto& p = waypoint->cartPos.position;
        const auto& q = waypoint->orientation;
        const Pose pose{{p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}};
        if (recorder.capturing_ && recorder.samples_.size() < recorder.samples_.capacity()) {
            recorder.samples_.push_back(pose);
        }
        if (recorder.logging_ &&
            recorder.logged_samples_.size() < recorder.logged_samples_.capacity()) {
            JointArray joints{};
            for (std::size_t i = 0; i < joints.size(); ++i) {
                joints[i] = waypoint->jointpos[i];
            }
            const double t_s = std::chrono::duration<double>(now - recorder.log_t0_).count();
            recorder.logged_samples_.push_back({t_s, pose, joints});
        }
    }

    AuboJointController& ctrl_;
    std::size_t max_samples_;
    std::mutex mutex_;
    std::vector<Pose> samples_;
    std::vector<PathLogSample> logged_samples_;
    std::chrono::steady_clock::time_point log_t0_{};
    bool registered_ = false;
    bool capturing_ = false;
    bool logging_ = false;
};

std::string sanitizeLogName(std::string_view name) {
    std::string safe;
    safe.reserve(name.size());
    for (char ch : name) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch) || ch == '_' || ch == '-') {
            safe.push_back(ch);
        } else {
            safe.push_back('_');
        }
    }
    return safe.empty() ? std::string("path") : safe;
}

std::string currentTimestampTag() {
    const std::time_t now_t = std::time(nullptr);
    std::tm tm_now{};
#ifdef _WIN32
    localtime_s(&tm_now, &now_t);
#else
    localtime_r(&now_t, &tm_now);
#endif
    char buf[32];
    if (std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm_now) == 0) {
        return "run";
    }
    return std::string(buf);
}

bool writeSingleCsvLog(
    const std::filesystem::path& file_path,
    const std::vector<PathLogSample>& samples) {
    std::ofstream out(file_path, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        std::cerr << "[PathLog] Failed to open CSV file for writing: " << file_path << '\n';
        return false;
    }
    out << "execution_time_s,setpoint\n";
    for (const auto& s : samples) {
        out << std::fixed << std::setprecision(6) << s.time_s << ','
            << "pos_m=(" << s.pose.pos.x << "; " << s.pose.pos.y << "; " << s.pose.pos.z << ") "
            << "ori=(" << s.pose.ori.w << "; " << s.pose.ori.x << "; " << s.pose.ori.y << "; "
            << s.pose.ori.z << ") "
            << "joints_deg=(" << std::setprecision(4)
            << aubo_local::radToDeg(s.joints[0]) << "; "
            << aubo_local::radToDeg(s.joints[1]) << "; "
            << aubo_local::radToDeg(s.joints[2]) << "; "
            << aubo_local::radToDeg(s.joints[3]) << "; "
            << aubo_local::radToDeg(s.joints[4]) << "; "
            << aubo_local::radToDeg(s.joints[5]) << ")\n";
    }
    if (!out.good()) {
        std::cerr << "[PathLog] Write failed for CSV file: " << file_path << '\n';
        return false;
    }
    return true;
}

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

bool writePathLogs(
    const std::string& log_path,
    std::string_view run_name,
    const std::vector<PathLogSample>& sent_samples,
    const std::vector<PathLogSample>& received_samples,
    bool feedback_expected) {
    if (log_path.empty()) {
        return true;
    }

    std::error_code ec;
    const std::filesystem::path raw_path(log_path);
    const bool ends_with_sep = !log_path.empty() && (log_path.back() == '/' || log_path.back() == '\\');
    const bool is_dir = ends_with_sep || std::filesystem::is_directory(raw_path, ec);

    std::string base_prefix;
    if (is_dir) {
        std::filesystem::create_directories(raw_path, ec);
        if (ec) {
            std::cerr << "[PathLog] Failed to create log directory '" << log_path
                      << "': " << ec.message() << '\n';
            return false;
        }
        const std::string file_stem =
            sanitizeLogName(run_name) + "_" + currentTimestampTag();
        base_prefix = (raw_path / file_stem).string();
    } else {
        const std::filesystem::path parent = raw_path.parent_path();
        if (!parent.empty()) {
            std::filesystem::create_directories(parent, ec);
            if (ec) {
                std::cerr << "[PathLog] Failed to create parent directory '" << parent.string()
                          << "': " << ec.message() << '\n';
                return false;
            }
        }
        base_prefix = raw_path.string();
        if (base_prefix.size() >= 4) {
            std::string tail = base_prefix.substr(base_prefix.size() - 4);
            for (char& ch : tail) {
                ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            }
            if (tail == ".csv") {
                base_prefix.resize(base_prefix.size() - 4);
            }
        }
    }

    const std::filesystem::path sent_file(base_prefix + "_sent.csv");
    const std::filesystem::path recv_file(base_prefix + "_received.csv");

    const bool ok_sent = writeSingleCsvLog(sent_file, sent_samples);
    const bool ok_recv = writeSingleCsvLog(recv_file, received_samples);
    if (ok_sent && ok_recv) {
        std::cout << "[PathLog] Wrote sent CSV (" << sent_samples.size() << " rows): "
                  << sent_file.string() << '\n'
                  << "[PathLog] Wrote received CSV (" << received_samples.size() << " rows): "
                  << recv_file.string() << '\n';
        if (!feedback_expected && received_samples.empty()) {
            std::cout << "[PathLog] Note: dry-run/offline mode has no controller feedback; received CSV contains header only.\n";
        }
    }
    return ok_sent && ok_recv;
}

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

    const bool log_enabled = !options.log_path.empty();
    std::size_t total_phase_points = 0;
    for (const auto& phase : phases) {
        total_phase_points += phase.joints.size();
    }
    std::vector<aubo_stream::SentWaypointSample> sent_joint_samples;
    if (log_enabled) {
        sent_joint_samples.reserve(total_phase_points);
    }

    AuboJointController* active_monitor = nullptr;
    const std::chrono::steady_clock::time_point* active_log_t0 = nullptr;
    std::vector<aubo_stream::SentWaypointSample>* active_sent_log = nullptr;
    const auto stream = [&](const MotionPhase& phase) {
        aubo_stream::StreamReport report;
        const bool ok = streamer.streamTrajectory(
            ctrl,
            phase.joints,
            guard,
            limits,
            config,
            report,
            config.dry_run ? nullptr : active_monitor,
            active_sent_log,
            active_log_t0);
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

    if (log_enabled && options.stream.dry_run) {
        active_sent_log = &sent_joint_samples;
    }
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
        if (log_enabled) {
            std::vector<PathLogSample> sent_log;
            sent_log.reserve(sent_joint_samples.size());
            for (const auto& sample : sent_joint_samples) {
                sent_log.push_back(
                    {sample.time_s,
                     aubo_local::forwardKinematics(sample.joints, ctrl.spec().dh),
                     sample.joints});
            }
            if (!writePathLogs(options.log_path, options.log_name, sent_log, {}, false)) {
                return false;
            }
        }
        return true;
    }

    std::optional<WaypointRecorder> recorder;
    if (max_tracking_waypoints != 0 || log_enabled) {
        // Waypoint push delays commands when both share an SDK connection.
        if (!telemetry || !connectController(*telemetry, options)) {
            if (max_tracking_waypoints != 0) {
                std::cerr << "Could not open a separate waypoint telemetry connection\n";
                return false;
            }
            std::cerr << "[PathLog] Warning: could not open telemetry connection; received CSV will be empty.\n";
        } else {
            const std::size_t rec_cap =
                std::max(max_tracking_waypoints + 512, total_phase_points + 4096);
            recorder.emplace(*telemetry, rec_cap);
            if (!recorder->enable()) {
                if (max_tracking_waypoints != 0) {
                    std::cerr << "Could not enable waypoint telemetry\n";
                    return false;
                }
                std::cerr << "[PathLog] Warning: could not enable waypoint telemetry; received CSV will be empty.\n";
                recorder.reset();
            }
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
    sent_joint_samples.clear();
    const auto motion_t0 = std::chrono::steady_clock::now();
    if (log_enabled) {
        active_sent_log = &sent_joint_samples;
        active_log_t0 = &motion_t0;
        if (recorder) {
            recorder->startLogging(motion_t0, total_phase_points + 4096);
        }
    } else {
        active_sent_log = nullptr;
        active_log_t0 = nullptr;
    }

    const auto flush_logs = [&]() {
        if (!log_enabled) {
            return true;
        }
        std::vector<PathLogSample> sent_log;
        sent_log.reserve(sent_joint_samples.size());
        for (const auto& sample : sent_joint_samples) {
            sent_log.push_back(
                {sample.time_s,
                 aubo_local::forwardKinematics(sample.joints, ctrl.spec().dh),
                 sample.joints});
        }
        const std::vector<PathLogSample> recv_log =
            recorder ? recorder->stopLogging() : std::vector<PathLogSample>{};
        return writePathLogs(options.log_path, options.log_name, sent_log, recv_log, true);
    };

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
            flush_logs();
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
    const bool log_ok = flush_logs();
    const bool shutdown_ok = !options.shutdown_on_exit || ctrl.shutdown();
    return log_ok && shutdown_ok && tracking_ok;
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
        RunOptions exec_options = options;
        if (exec_options.log_name.empty()) {
            exec_options.log_name = std::string(name);
        }
        if (!executeTcp2CanMotion(ctrl, phases, guard, limits, exec_options, &telemetry, &safety_monitor)) {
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

void enableUtf8Console() {
#ifdef _WIN32
    // Our strings are UTF-8, but the Windows console defaults to a legacy code page.
    static const UINT previous_code_page = GetConsoleOutputCP();
    if (previous_code_page != 0 && SetConsoleOutputCP(CP_UTF8)) {
        // The code page belongs to the console window, so restore it on exit.
        std::atexit([] {
            std::cout.flush();
            SetConsoleOutputCP(previous_code_page);
        });
    }
#endif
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
