#ifndef TCP2CAN_STREAMER_HPP
#define TCP2CAN_STREAMER_HPP

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "AuboRobotMetaType.h"
#include "joint_controller.hpp"
#include "safety_guard.hpp"
#include "trajectory_gen.hpp"

namespace aubo_stream {

struct StreamConfig {
    double dt = 0.005;  // 200 Hz
    int status_poll_divider = 10;  // poll safety/diagnosis every 10 ticks (50 ms)
    bool dry_run = true;
    bool enter_reduced_mode = false;
    bool register_event_callback = true;
    bool poll_diagnosis = true;
    size_t prebuffer_points = 8;   // 40 ms MAC buffer cushion at 200 Hz
    int monitor_poll_ms = 100;     // background safety/diagnosis poll period (10 Hz)
};

struct StreamReport {
    bool ok = false;
    bool halted_by_safety = false;
    size_t points_sent = 0;
    size_t total_points = 0;
    double avg_tick_ms = 0.0;
    double max_tick_ms = 0.0;
    uint16_t min_mac_buf = 0;
    uint16_t max_mac_buf = 0;
    std::string halt_reason;
};

struct SentWaypointSample {
    double time_s = 0.0;
    aubo_local::JointArray joints{};
};

class Tcp2CanStreamer {
public:
    Tcp2CanStreamer() = default;
    ~Tcp2CanStreamer() = default;

    Tcp2CanStreamer(const Tcp2CanStreamer&) = delete;
    Tcp2CanStreamer& operator=(const Tcp2CanStreamer&) = delete;

    void resetHalt();
    void injectTestEvent(aubo_robot_namespace::RobotEventType event_type, int event_code = 0);
    bool isHaltRequested() const { return halt_requested_.load(); }
    int haltEventType() const { return halt_event_type_.load(); }
    std::string haltReason() const;

    bool streamTrajectory(
        AuboJointController& ctrl,
        const std::vector<aubo_local::JointArray>& traj,
        const aubo_safety::PcSafetyGuard& guard,
        const aubo_traj::MotionLimits& limits,
        const StreamConfig& cfg,
        StreamReport& report,
        AuboJointController* monitor_ctrl = nullptr,
        std::vector<SentWaypointSample>* sent_log = nullptr,
        const std::chrono::steady_clock::time_point* log_t0 = nullptr);

    static void onRobotEvent(const aubo_robot_namespace::RobotEventInfo* event_info, void* arg);

private:
    void latchHalt(const std::string& reason, int event_type);

    std::atomic<bool> halt_requested_{false};
    std::atomic<int> halt_event_type_{-1};
    mutable std::mutex reason_mutex_;
    std::string halt_reason_;
};

}  // namespace aubo_stream

#endif  // TCP2CAN_STREAMER_HPP
