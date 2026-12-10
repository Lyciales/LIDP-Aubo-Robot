#ifndef AUBO_SERVER_MOTION_HPP
#define AUBO_SERVER_MOTION_HPP

// Motion generation for aubo_server: no sockets and no SDK calls.

#include <array>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

#include "../aubo_ik.hpp"
#include "../safety_guard.hpp"
#include "../trajectory_gen.hpp"

namespace aubo_server {

// x y z in mm, rx ry rz in degrees (R = Rz*Ry*Rx). Pose of the flange in the robot base frame;
// no tool offset is applied.
using PoseMmDeg = std::array<double, 6>;

aubo_local::Pose toPose(const PoseMmDeg& v);
PoseMmDeg toMmDeg(const aubo_local::Pose& pose);

struct CartSpeed {
    double linear_m_s = 0.05;
    double angular_rad_s = aubo_local::kPi * 10.0 / 180.0;
};

constexpr double kMaxLinearSpeed = 0.25;                           // m/s
constexpr double kMaxAngularSpeed = aubo_local::kPi * 45.0 / 180.0;  // rad/s
constexpr double kMaxTargetJump = 0.20;                            // m, live mode
constexpr double kMaxTargetTurn = aubo_local::kPi * 45.0 / 180.0;    // rad, live mode
constexpr double kMaxJointTargetJump = aubo_local::kPi * 30.0 / 180.0;  // rad per joint, live joint mode

struct PathPlan {
    std::vector<aubo_local::JointArray> joints;  // one sample per limits.dt, starts at `start`
    double speed_scale = 1.0;                    // < 1 if slowed to respect joint limits
};

// Straight segments from the current pose through every point. smooth=false stops at each point;
// smooth=true keeps moving and rounds the corners. Throws std::runtime_error with the reason.
PathPlan planPath(const aubo_local::JointArray& start, const std::vector<aubo_local::Pose>& points,
                  bool smooth, const CartSpeed& speed, const aubo_safety::PcSafetyGuard& guard,
                  const aubo_traj::MotionLimits& limits);

// Replays a planned path. requestStop() slows down along the same path instead of cutting off.
class PathPlayer {
public:
    PathPlayer(std::vector<aubo_local::JointArray> joints, double dt);
    bool next(aubo_local::JointArray& q);
    void requestStop() { stopping_ = true; }
    double progress() const;

private:
    std::vector<aubo_local::JointArray> joints_;
    double cursor_ = 0.0;
    std::size_t stop_ticks_;
    std::size_t stop_tick_ = 0;
    bool first_ = true;
    bool stopping_ = false;
};

// Position + quaternion, used internally for filtering.
using PoseSample = std::array<double, 7>;

// Follows a target that may change at any time (jogging, tracking): either a pose (Cartesian) or
// a set of joint angles. Switching between the two keeps the current velocity, so nothing jumps.
class LiveTracker {
public:
    LiveTracker(const aubo_local::JointArray& start, const aubo_safety::PcSafetyGuard& guard,
                const aubo_traj::MotionLimits& limits, const CartSpeed& speed);

    // Checks the straight move from (from_q) to target before accepting it.
    static bool checkTarget(const aubo_local::JointArray& from_q, const aubo_local::Pose& target,
                            const aubo_safety::PcSafetyGuard& guard, std::string& reason);

    // Checks the straight move in joint space from (from_q) to target_q (limits, walls, collisions).
    static bool checkJointTarget(const aubo_local::JointArray& from_q, const aubo_local::JointArray& target_q,
                                 const aubo_safety::PcSafetyGuard& guard, std::string& reason);

    void setTarget(const aubo_local::Pose& target) {
        target_ = target;
        joint_mode_ = false;
    }
    void setJointTarget(const aubo_local::JointArray& target_q) {
        joint_target_ = target_q;
        joint_mode_ = true;
    }
    void requestStop() { stopping_ = true; }
    bool next(aubo_local::JointArray& q);  // false once stopped or faulted
    const std::string& fault() const { return fault_; }

private:
    aubo_safety::PcSafetyGuard guard_;
    aubo_traj::MotionLimits limits_;
    CartSpeed speed_;
    aubo_local::Pose raw_;
    aubo_local::Pose target_;
    aubo_local::Vec3 velocity_;
    aubo_local::Vec3 angular_velocity_;
    std::deque<PoseSample> window_;
    aubo_local::JointArray raw_q_;  // IK of raw_, used to keep joint speeds in range
    aubo_local::JointArray joint_target_{};
    aubo_local::JointArray raw_q_velocity_{};  // rad/s, of raw_q_
    bool joint_mode_ = false;
    aubo_local::JointArray q_;
    aubo_local::JointArray q_velocity_{};
    std::size_t settled_ticks_ = 0;
    std::string fault_;
    bool first_ = true;
    bool stopping_ = false;
    bool done_ = false;
};

}  // namespace aubo_server

#endif  // AUBO_SERVER_MOTION_HPP
