#include "tcp2can_streamer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <functional>
#include <iostream>
#include <limits>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#else
#include <cerrno>
#include <sys/prctl.h>
#include <time.h>
#endif

namespace aubo_stream {

namespace {

volatile std::sig_atomic_t g_signal_halt = 0;

void onStreamSignal(int) {
    g_signal_halt = 1;
}

class SignalHaltGuard {
public:
    SignalHaltGuard() {
        g_signal_halt = 0;
        prev_int_ = std::signal(SIGINT, onStreamSignal);
        prev_term_ = std::signal(SIGTERM, onStreamSignal);
    }
    ~SignalHaltGuard() {
        std::signal(SIGINT, prev_int_ != SIG_ERR ? prev_int_ : SIG_DFL);
        std::signal(SIGTERM, prev_term_ != SIG_ERR ? prev_term_ : SIG_DFL);
    }

private:
    using SignalHandler = void (*)(int);
    SignalHandler prev_int_ = SIG_DFL;
    SignalHandler prev_term_ = SIG_DFL;
};

void sleepUntilMonotonic(const std::chrono::steady_clock::time_point& target) {
#ifdef _WIN32
    // sleep_until alone can oversleep by a ~15.6 ms system tick; a high-resolution
    // waitable timer (Windows 10 1803+) keeps the 5 ms loop on schedule.
    const auto remaining = target - std::chrono::steady_clock::now();
    if (remaining <= std::chrono::steady_clock::duration::zero()) {
        return;
    }
    constexpr DWORD kHighResolution = 0x00000002;  // CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
    const HANDLE timer = CreateWaitableTimerExW(nullptr, nullptr, kHighResolution, TIMER_ALL_ACCESS);
    if (timer != nullptr) {
        LARGE_INTEGER due{};  // negative = relative, in 100 ns units
        due.QuadPart = -std::chrono::duration_cast<std::chrono::nanoseconds>(remaining).count() / 100;
        const bool waited = SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE) &&
                            WaitForSingleObject(timer, INFINITE) == WAIT_OBJECT_0;
        CloseHandle(timer);
        if (waited) {
            return;
        }
    }
    std::this_thread::sleep_until(target);
#else
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        target.time_since_epoch()).count();
    if (ns <= 0) {
        return;
    }
    struct timespec ts;
    ts.tv_sec = static_cast<time_t>(ns / 1000000000LL);
    ts.tv_nsec = static_cast<long>(ns % 1000000000LL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
    }
#endif
}

class TimerResolutionGuard {
public:
    explicit TimerResolutionGuard(unsigned int period_ms) : period_ms_(period_ms) {
#ifdef _WIN32
        active_ = (timeBeginPeriod(period_ms_) == TIMERR_NOERROR);
#else
        (void)period_ms_;
        const int prev = prctl(PR_GET_TIMERSLACK, 0, 0, 0, 0);
        if (prev > 0) {
            prev_slack_ = static_cast<unsigned long>(prev);
        }
        active_ = (prctl(PR_SET_TIMERSLACK, 1UL, 0, 0, 0) == 0);
#endif
    }
    ~TimerResolutionGuard() {
#ifdef _WIN32
        if (active_) {
            timeEndPeriod(period_ms_);
        }
#else
        if (active_ && prev_slack_ > 0) {
            prctl(PR_SET_TIMERSLACK, prev_slack_, 0, 0, 0);
        }
#endif
    }

private:
    unsigned int period_ms_;
#ifndef _WIN32
    unsigned long prev_slack_ = 0;
#endif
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
            return;
        }
        if (ret == aubo_robot_namespace::ErrCode_ResponseReturnError) {
            std::cerr << "[Tcp2Can] enterTcp2CanbusMode failed (" << ret
                      << "); attempting leaveTcp2CanbusMode() to clear stale session...\n";
            ctrl_.leaveTcp2CanbusMode();
            sleepUntilMonotonic(std::chrono::steady_clock::now() + std::chrono::milliseconds(100));
            if (ctrl_.enterTcp2CanbusMode(&ret)) {
                active_ = true;
                return;
            }
        }
        std::cerr << "[Tcp2Can] enterTcp2CanbusMode failed: " << ret << "\n";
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

class SafetyMonitorGuard {
public:
    SafetyMonitorGuard(
        AuboJointController* monitor_ctrl,
        bool poll_diagnosis,
        bool ignore_baseline_orpe_pause,
        bool remote_halt_active_low,
        int poll_ms,
        std::function<void(const std::string&)> on_fault)
        : monitor_ctrl_(monitor_ctrl),
          poll_diagnosis_(poll_diagnosis),
          ignore_baseline_orpe_pause_(ignore_baseline_orpe_pause),
          remote_halt_active_low_(remote_halt_active_low),
          poll_interval_(std::chrono::milliseconds(std::max(20, poll_ms))),
          on_fault_(std::move(on_fault)) {
        if (monitor_ctrl_ != nullptr && monitor_ctrl_->isConnected()) {
            running_ = true;
            worker_ = std::thread(&SafetyMonitorGuard::run, this);
        }
    }

    ~SafetyMonitorGuard() {
        stop();
    }

    bool active() const { return running_; }

    void stop() {
        {
            std::lock_guard<std::mutex> lock(cv_mutex_);
            if (!running_ && !worker_.joinable()) {
                return;
            }
            stop_requested_ = true;
        }
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
        running_ = false;
    }

    bool haveBufSample() const { return have_buf_sample_; }
    uint16_t minMacBuf() const { return min_buf_; }
    uint16_t maxMacBuf() const { return max_buf_; }

private:
    void run() {
        std::unique_lock<std::mutex> lock(cv_mutex_);
        while (!stop_requested_) {
            if (cv_.wait_for(lock, poll_interval_, [this]() { return stop_requested_; })) {
                break;
            }
            lock.unlock();

            aubo_robot_namespace::OrpeSafetyStatus safety_status{};
            if (!monitor_ctrl_->getRobotSafetyStatus(safety_status)) {
                on_fault_("Could not read controller safety status");
                return;
            }
            const auto safety_check =
                aubo_safety::checkOrpeSafetyStatus(safety_status, ignore_baseline_orpe_pause_);
            if (!safety_check.ok) {
                on_fault_(safety_check.reason);
                return;
            }

            if (poll_diagnosis_) {
                aubo_robot_namespace::RobotDiagnosis diag{};
                if (!monitor_ctrl_->getDiagnosisInfo(diag)) {
                    on_fault_("Could not read controller diagnosis");
                    return;
                }
                have_buf_sample_ = true;
                min_buf_ = std::min(min_buf_, diag.macTargetPosDataSize);
                max_buf_ = std::max(max_buf_, diag.macTargetPosDataSize);
                const aubo_safety::SafetyCheckResult d_chk =
                    aubo_safety::checkDiagnosis(diag, remote_halt_active_low_);
                if (!d_chk.ok) {
                    on_fault_(d_chk.reason);
                    return;
                }
            }

            lock.lock();
        }
    }

    AuboJointController* monitor_ctrl_;
    bool poll_diagnosis_;
    bool ignore_baseline_orpe_pause_;
    bool remote_halt_active_low_;
    std::chrono::milliseconds poll_interval_;
    std::function<void(const std::string&)> on_fault_;
    std::mutex cv_mutex_;
    std::condition_variable cv_;
    std::thread worker_;
    bool stop_requested_ = false;
    bool running_ = false;
    bool have_buf_sample_ = false;
    uint16_t min_buf_ = std::numeric_limits<uint16_t>::max();
    uint16_t max_buf_ = 0;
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
    StreamReport& report,
    AuboJointController* monitor_ctrl,
    std::vector<SentWaypointSample>* sent_log,
    const std::chrono::steady_clock::time_point* log_t0) {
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
        if (sent_log != nullptr) {
            const double t_base = sent_log->empty() ? 0.0 : (sent_log->back().time_s + dt);
            for (size_t k = 0; k < traj.size(); ++k) {
                sent_log->push_back({t_base + static_cast<double>(k) * dt, traj[k]});
            }
        }
        report.ok = true;
        report.points_sent = traj.size();
        report.avg_tick_ms = dt * 1000.0;
        report.max_tick_ms = dt * 1000.0;
        return true;
    }

    StreamConfig live_cfg = cfg;
    live_cfg.prebuffer_points = (traj.size() > 1) ? std::min(cfg.prebuffer_points, traj.size() - 1) : 0;
    size_t next_index = 0;
    const bool ok = streamLive(
        ctrl,
        [&traj, &next_index](aubo_local::JointArray& q) {
            if (next_index >= traj.size()) {
                return false;
            }
            q = traj[next_index++];
            return true;
        },
        guard, limits, live_cfg, report, monitor_ctrl, sent_log, log_t0);
    report.total_points = traj.size();
    return ok;
}

bool Tcp2CanStreamer::streamLive(
    AuboJointController& ctrl,
    const SetpointSource& next_setpoint,
    const aubo_safety::PcSafetyGuard& guard,
    const aubo_traj::MotionLimits& limits,
    const StreamConfig& cfg,
    StreamReport& report,
    AuboJointController* monitor_ctrl,
    std::vector<SentWaypointSample>* sent_log,
    const std::chrono::steady_clock::time_point* log_t0) {
    report = StreamReport{};
    resetHalt();

    const double dt = cfg.dt;
    if (!std::isfinite(dt) || dt <= 0.0) {
        report.halted_by_safety = true;
        report.halt_reason = "Invalid TCP2CAN control timestep";
        return false;
    }

    if (!ctrl.isConnected()) {
        report.halt_reason = "Controller not connected";
        return false;
    }

    TimerResolutionGuard timer_guard(1);
    SignalHaltGuard sig_guard;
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

    AuboJointController& status_ctrl =
        (monitor_ctrl != nullptr && monitor_ctrl->isConnected()) ? *monitor_ctrl : ctrl;

    aubo_robot_namespace::OrpeSafetyStatus init_safety{};
    if (!status_ctrl.getRobotSafetyStatus(init_safety)) {
        report.halted_by_safety = true;
        report.halt_reason = "Could not read initial controller safety status";
        return false;
    }
    std::cout << "[Safety] Initial OrpeSafetyStatus: pause="
              << static_cast<int>(init_safety.orpePause)
              << ", stop=" << static_cast<int>(init_safety.orpeStop)
              << ", estop=" << static_cast<int>(init_safety.systemEmergencyStop)
              << ", reduced_err=" << static_cast<int>(init_safety.reducedModeError)
              << ", reset_succ=" << static_cast<int>(init_safety.safetyguardResetSucc)
              << "\n";
    const bool ignore_baseline_orpe_pause = (init_safety.orpePause != 0);
    if (ignore_baseline_orpe_pause) {
        std::cout << "[Safety] Note: controller reports baseline orpePause="
                  << static_cast<int>(init_safety.orpePause)
                  << " (idle/paused AUBOPE project); ignoring baseline orpePause while keeping"
                  << " E-stop, orpeStop, reducedModeError, orpeError, RobotDiagnosis, and"
                  << " RobotEventCallback active.\n";
    }
    const auto init_safety_chk =
        aubo_safety::checkOrpeSafetyStatus(init_safety, ignore_baseline_orpe_pause);
    if (!init_safety_chk.ok) {
        report.halted_by_safety = true;
        report.halt_reason = init_safety_chk.reason;
        return false;
    }

    uint16_t min_buf = std::numeric_limits<uint16_t>::max();
    uint16_t max_buf = 0;
    bool have_buf_sample = false;
    bool remote_halt_active_low = false;
    if (cfg.poll_diagnosis) {
        aubo_robot_namespace::RobotDiagnosis init_diag{};
        if (!status_ctrl.getDiagnosisInfo(init_diag)) {
            report.halted_by_safety = true;
            report.halt_reason = "Could not read initial controller diagnosis";
            return false;
        }
        std::cout << "[Safety] Initial RobotDiagnosis: power="
                  << (init_diag.armPowerStatus ? 1 : 0)
                  << ", brake=" << (init_diag.brakeStuats ? 1 : 0)
                  << ", softEmg=" << (init_diag.softEmergency ? 1 : 0)
                  << ", remEmg=" << (init_diag.remoteEmergency ? 1 : 0)
                  << ", remHalt=" << (init_diag.remoteHalt ? 1 : 0)
                  << ", col=" << (init_diag.robotCollision ? 1 : 0)
                  << ", jCol=" << static_cast<int>(init_diag.jointCollisionDetect)
                  << ", can=" << static_cast<int>(init_diag.armCanbusStatus)
                  << ", encErr=" << (init_diag.encoderErrorStatus ? 1 : 0)
                  << ", encLineErr=" << (init_diag.encoderLinesError ? 1 : 0)
                  << ", jErr=" << (init_diag.jointErrorStatus ? 1 : 0)
                  << ", singAlarm=" << (init_diag.singularityOverSpeedAlarm ? 1 : 0)
                  << ", curAlarm=" << (init_diag.robotCurrentAlarm ? 1 : 0)
                  << ", toolIoErr=" << static_cast<int>(init_diag.toolIoError)
                  << ", macBuf=" << init_diag.macTargetPosDataSize
                  << "/" << init_diag.macTargetPosBufferSize
                  << ", macInt=" << static_cast<int>(init_diag.macDataInterruptWarning)
                  << "\n";
        remote_halt_active_low = init_diag.remoteHalt;
        if (remote_halt_active_low) {
            std::cout << "[Safety] Note: controller reports baseline remoteHalt=1"
                      << " (normally-closed idle input); halting immediately if remoteHalt drops to 0.\n";
        }
        const auto init_diag_chk = aubo_safety::checkDiagnosis(init_diag, remote_halt_active_low);
        if (!init_diag_chk.ok) {
            report.halted_by_safety = true;
            report.halt_reason = init_diag_chk.reason;
            return false;
        }
        have_buf_sample = true;
        min_buf = init_diag.macTargetPosDataSize;
        max_buf = init_diag.macTargetPosDataSize;
    }

    SafetyMonitorGuard async_monitor(
        monitor_ctrl,
        cfg.poll_diagnosis,
        ignore_baseline_orpe_pause,
        remote_halt_active_low,
        cfg.monitor_poll_ms,
        [this](const std::string& reason) { latchHalt(reason, -1); });
    const bool use_async_monitor = async_monitor.active();

    const auto tick_dur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(dt));
    auto next_tick = std::chrono::steady_clock::now();
    auto prev_tick = next_tick;
    double sum_tick_ms = 0.0;
    size_t paced_ticks = 0;

    const int poll_div = std::max(1, cfg.status_poll_divider);
    const size_t prefill = cfg.prebuffer_points;

    aubo_local::JointArray q{};
    aubo_local::JointArray q_prev{};
    for (size_t k = 0; next_setpoint(q); ++k) {
        if (g_signal_halt != 0) {
            latchHalt("Interrupted by signal (Ctrl+C)", -1);
        }
        if (halt_requested_.load()) {
            report.halted_by_safety = true;
            report.halt_reason = haltReason();
            return false;
        }

        // Runtime PC safety re-check right before setWaypointToCanbus
        const aubo_safety::SafetyCheckResult step_chk =
            (k == 0) ? guard.checkJoints(q)
                     : guard.checkStep(q_prev, q, dt, limits.max_vel);
        if (!step_chk.ok) {
            report.halted_by_safety = true;
            report.halt_reason = "Runtime PC safety guard: " + step_chk.reason;
            return false;
        }

        // Fallback synchronous safety & diagnosis poll only when no background monitor connection exists
        if (!use_async_monitor && (static_cast<int>(k) % poll_div) == 0) {
            aubo_robot_namespace::OrpeSafetyStatus safety_status{};
            if (!ctrl.getRobotSafetyStatus(safety_status)) {
                report.halted_by_safety = true;
                report.halt_reason = "Could not read controller safety status";
                return false;
            }
            const auto safety_check =
                aubo_safety::checkOrpeSafetyStatus(safety_status, ignore_baseline_orpe_pause);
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
                const aubo_safety::SafetyCheckResult d_chk =
                    aubo_safety::checkDiagnosis(diag, remote_halt_active_low);
                if (!d_chk.ok) {
                    report.halted_by_safety = true;
                    report.halt_reason = d_chk.reason;
                    return false;
                }
            }
        }

        int ret = 0;
        if (!ctrl.setWaypointToCanbus(q, &ret)) {
            report.halted_by_safety = true;
            report.halt_reason = "setWaypointToCanbus failed: ret=" + std::to_string(ret);
            return false;
        }
        if (sent_log != nullptr) {
            const double t_s = (log_t0 != nullptr)
                                   ? std::chrono::duration<double>(
                                         std::chrono::steady_clock::now() - *log_t0)
                                         .count()
                                   : (static_cast<double>(k) * dt);
            sent_log->push_back({t_s, q});
        }
        q_prev = q;
        report.points_sent = k + 1;
        report.total_points = report.points_sent;

        if (k < prefill) {
            sleepUntilMonotonic(std::chrono::steady_clock::now() + std::chrono::milliseconds(1));
            if (k + 1 == prefill) {
                next_tick = std::chrono::steady_clock::now();
                prev_tick = next_tick;
            }
        } else {
            next_tick += tick_dur;
            const auto before_sleep = std::chrono::steady_clock::now();
            if (before_sleep > next_tick + tick_dur * 2) {
                next_tick = before_sleep + tick_dur;
            }
            sleepUntilMonotonic(next_tick);
            const auto now = std::chrono::steady_clock::now();
            const double elapsed_ms =
                std::chrono::duration<double, std::milli>(now - prev_tick).count();
            prev_tick = now;
            sum_tick_ms += elapsed_ms;
            ++paced_ticks;
            report.max_tick_ms = std::max(report.max_tick_ms, elapsed_ms);
        }
    }

    // Drain pre-buffered waypoints smoothly while still monitoring halt_requested_
    if (prefill > 0) {
        auto drain_tick = std::chrono::steady_clock::now();
        for (size_t d = 0; d < prefill + 6; ++d) {
            if (g_signal_halt != 0) {
                latchHalt("Interrupted by signal (Ctrl+C)", -1);
            }
            if (halt_requested_.load()) {
                report.halted_by_safety = true;
                report.halt_reason = haltReason();
                return false;
            }
            drain_tick += tick_dur;
            sleepUntilMonotonic(drain_tick);
        }
    }

    async_monitor.stop();
    if (use_async_monitor && async_monitor.haveBufSample()) {
        have_buf_sample = true;
        min_buf = std::min(min_buf, async_monitor.minMacBuf());
        max_buf = std::max(max_buf, async_monitor.maxMacBuf());
    }

    if (paced_ticks > 0) {
        report.avg_tick_ms = sum_tick_ms / static_cast<double>(paced_ticks);
    } else if (report.points_sent > 1) {
        report.avg_tick_ms = dt * 1000.0;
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
