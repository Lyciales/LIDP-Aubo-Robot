#include "tcp2can_streamer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

namespace aubo_stream {

namespace {

class TimerResolutionGuard {
public:
    explicit TimerResolutionGuard(unsigned int period_ms) : period_ms_(period_ms) {
#ifdef _WIN32
        active_ = (timeBeginPeriod(period_ms_) == TIMERR_NOERROR);
#else
        (void)period_ms_;
#endif
    }
    ~TimerResolutionGuard() {
#ifdef _WIN32
        if (active_) {
            timeEndPeriod(period_ms_);
        }
#endif
    }

private:
    unsigned int period_ms_;
    bool active_ = false;
};

class EventCallbackGuard {
public:
    EventCallbackGuard(AuboJointController& ctrl, RobotEventCallback cb, void* arg, bool enable)
        : ctrl_(ctrl), registered_(enable && ctrl_.setRobotEventCallback(cb, arg)) {}
    ~EventCallbackGuard() {
        if (registered_ && !ctrl_.setRobotEventCallback(nullptr, nullptr)) {
            std::cerr << "[Tcp2Can] Could not unregister robot event callback\n";
        }
    }
    bool registered() const { return registered_; }

private:
    AuboJointController& ctrl_;
    bool registered_;
};

class ReducedModeGuard {
public:
    ReducedModeGuard(AuboJointController& ctrl, bool enable) : ctrl_(ctrl), entered_(false) {
        if (enable) {
            aubo_robot_namespace::RobotSafetyConfig cfg;
            if (ctrl_.getRobotSafetyConfig(cfg)) {
                std::cout << "[Safety] ReducedConfig TCP max=" << cfg.robotReducedConfigTcpSpeed
                          << ", Force=" << cfg.robotReducedConfigTcpForce
                          << ", OpMode=" << static_cast<int>(cfg.robotOperationalModeConfig)
                          << "\n";
            }
            entered_ = ctrl_.enterReduceMode();
            std::cout << "[Safety] enterReduceMode() -> "
                      << (entered_ ? "true" : "false") << "\n";
        }
    }
    ~ReducedModeGuard() {
        if (entered_) {
            ctrl_.exitReduceMode();
        }
    }
    bool entered() const { return entered_; }

private:
    AuboJointController& ctrl_;
    bool entered_;
};

class Tcp2CanModeGuard {
public:
    explicit Tcp2CanModeGuard(AuboJointController& ctrl) : ctrl_(ctrl) {
        int ret = 0;
        if (ctrl_.enterTcp2CanbusMode(&ret)) {
            active_ = true;
        } else {
            std::cerr << "[Tcp2Can] enterTcp2CanbusMode failed: " << ret << "\n";
        }
    }
    ~Tcp2CanModeGuard() {
        if (!close()) {
            std::cerr << "[Tcp2Can] Failed to leave tcp2canbus mode during cleanup\n";
        }
    }
    bool active() const { return active_; }
    bool close() {
        if (!active_) {
            return true;
        }
        active_ = false;
        return ctrl_.leaveTcp2CanbusMode();
    }

private:
    AuboJointController& ctrl_;
    bool active_ = false;
};

}  // namespace

void Tcp2CanStreamer::resetHalt() {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    halt_reason_.clear();
    halt_event_type_.store(-1);
    halt_requested_.store(false);
}

void Tcp2CanStreamer::latchHalt(const std::string& reason, int event_type) {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    if (!halt_requested_.load()) {
        halt_reason_ = reason;
        halt_event_type_.store(event_type);
        halt_requested_.store(true);
    }
}

std::string Tcp2CanStreamer::haltReason() const {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    return halt_reason_;
}

void Tcp2CanStreamer::injectTestEvent(
    aubo_robot_namespace::RobotEventType event_type,
    int event_code) {
    std::string label;
    if (aubo_safety::isFatalRobotEvent(event_type, label)) {
        latchHalt(
            "Event callback: " + label + " (code=" + std::to_string(event_code) + ")",
            static_cast<int>(event_type));
    }
}

void Tcp2CanStreamer::onRobotEvent(
    const aubo_robot_namespace::RobotEventInfo* event_info,
    void* arg) {
    if (event_info == nullptr || arg == nullptr) {
        return;
    }
    // IMPORTANT: Read ONLY POD fields (eventType, eventCode). Never touch eventContent (std::string)
    // across the MinGW DLL ABI boundary.
    auto* self = static_cast<Tcp2CanStreamer*>(arg);
    const auto ev_type = event_info->eventType;
    const int ev_code = event_info->eventCode;
    self->injectTestEvent(ev_type, ev_code);
}

bool Tcp2CanStreamer::streamTrajectory(
    AuboJointController& ctrl,
    const std::vector<aubo_local::JointArray>& traj,
    const aubo_safety::PcSafetyGuard& guard,
    const aubo_traj::MotionLimits& limits,
    const StreamConfig& cfg,
    StreamReport& report) {
    report = StreamReport{};
    report.total_points = traj.size();
    resetHalt();

    if (traj.empty()) {
        report.halt_reason = "Empty trajectory";
        return false;
    }

    const double dt = cfg.dt;
    if (!std::isfinite(dt) || dt <= 0.0) {
        report.halted_by_safety = true;
        report.halt_reason = "Invalid TCP2CAN control timestep";
        return false;
    }

    // 1. Pre-validate every point & step on the PC before touching the robot
    aubo_safety::SafetyCheckResult chk = guard.checkJoints(traj[0]);
    if (!chk.ok) {
        report.halted_by_safety = true;
        report.halt_reason = "Pre-check point[0]: " + chk.reason;
        return false;
    }
    for (size_t k = 1; k < traj.size(); ++k) {
        chk = guard.checkStep(traj[k - 1], traj[k], dt, limits.max_vel);
        if (!chk.ok) {
            report.halted_by_safety = true;
            report.halt_reason = "Pre-check point[" + std::to_string(k) + "]: " + chk.reason;
            return false;
        }
    }

    if (cfg.dry_run) {
        report.ok = true;
        report.points_sent = traj.size();
        report.avg_tick_ms = dt * 1000.0;
        report.max_tick_ms = dt * 1000.0;
        return true;
    }

    if (!ctrl.isConnected()) {
        report.halt_reason = "Controller not connected";
        return false;
    }

    TimerResolutionGuard timer_guard(1);
    EventCallbackGuard cb_guard(
        ctrl, &Tcp2CanStreamer::onRobotEvent, this, cfg.register_event_callback);
    if (cfg.register_event_callback && !cb_guard.registered()) {
        report.halted_by_safety = true;
        report.halt_reason = "Could not register robot event callback";
        return false;
    }
    ReducedModeGuard reduced_guard(ctrl, cfg.enter_reduced_mode);
    if (cfg.enter_reduced_mode && !reduced_guard.entered()) {
        report.halted_by_safety = true;
        report.halt_reason = "enterReduceMode failed";
        return false;
    }

    Tcp2CanModeGuard can_guard(ctrl);
    if (!can_guard.active()) {
        report.halt_reason = "Failed to enter tcp2canbus mode";
        return false;
    }

    const auto tick_dur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(dt));
    auto next_tick = std::chrono::steady_clock::now();
    auto prev_tick = next_tick;
    double sum_tick_ms = 0.0;
    uint16_t min_buf = std::numeric_limits<uint16_t>::max();
    uint16_t max_buf = 0;
    bool have_buf_sample = false;

    const int poll_div = std::max(1, cfg.status_poll_divider);

    for (size_t k = 0; k < traj.size(); ++k) {
        if (halt_requested_.load()) {
            report.halted_by_safety = true;
            report.halt_reason = haltReason();
            return false;
        }

        // Runtime PC safety re-check right before rs_set_waypoint_to_canbus
        const aubo_safety::SafetyCheckResult step_chk =
            (k == 0) ? guard.checkJoints(traj[0])
                     : guard.checkStep(traj[k - 1], traj[k], dt, limits.max_vel);
        if (!step_chk.ok) {
            report.halted_by_safety = true;
            report.halt_reason = "Runtime PC safety guard: " + step_chk.reason;
            return false;
        }

        // Periodic controller safety & diagnosis poll
        if ((static_cast<int>(k) % poll_div) == 0) {
            aubo_robot_namespace::OrpeSafetyStatus safety_status{};
            if (!ctrl.getRobotSafetyStatus(safety_status)) {
                report.halted_by_safety = true;
                report.halt_reason = "Could not read controller safety status";
                return false;
            }
            const auto safety_check = aubo_safety::checkOrpeSafetyStatus(safety_status);
            if (!safety_check.ok) {
                report.halted_by_safety = true;
                report.halt_reason = safety_check.reason;
                return false;
            }
            if (cfg.poll_diagnosis) {
                aubo_robot_namespace::RobotDiagnosis diag{};
                if (!ctrl.getDiagnosisInfo(diag)) {
                    report.halted_by_safety = true;
                    report.halt_reason = "Could not read controller diagnosis";
                    return false;
                }
                have_buf_sample = true;
                min_buf = std::min(min_buf, diag.macTargetPosDataSize);
                max_buf = std::max(max_buf, diag.macTargetPosDataSize);
                const aubo_safety::SafetyCheckResult d_chk = aubo_safety::checkDiagnosis(diag);
                if (!d_chk.ok) {
                    report.halted_by_safety = true;
                    report.halt_reason = d_chk.reason;
                    return false;
                }
            }
        }

        int ret = 0;
        if (!ctrl.setWaypointToCanbus(traj[k], &ret)) {
            report.halted_by_safety = true;
            report.halt_reason = "setWaypointToCanbus failed: ret=" + std::to_string(ret);
            return false;
        }
        report.points_sent = k + 1;

        if (k + 1 < traj.size()) {
            next_tick += tick_dur;
            std::this_thread::sleep_until(next_tick);
            const auto now = std::chrono::steady_clock::now();
            const double elapsed_ms =
                std::chrono::duration<double, std::milli>(now - prev_tick).count();
            prev_tick = now;
            sum_tick_ms += elapsed_ms;
            report.max_tick_ms = std::max(report.max_tick_ms, elapsed_ms);
        }
    }

    if (traj.size() > 1) {
        report.avg_tick_ms = sum_tick_ms / static_cast<double>(traj.size() - 1);
    }
    if (have_buf_sample) {
        report.min_mac_buf = min_buf;
        report.max_mac_buf = max_buf;
    }

    if (halt_requested_.load()) {
        report.halted_by_safety = true;
        report.halt_reason = haltReason();
        return false;
    }

    if (!can_guard.close()) {
        report.halted_by_safety = true;
        report.halt_reason = "Failed to leave tcp2canbus mode";
        return false;
    }

    report.ok = true;
    return true;
}

}  // namespace aubo_stream
