#include "server_motion.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace aubo_server {

namespace {

using aubo_local::JointArray;
using aubo_local::kPi;
using aubo_local::Pose;
using aubo_local::Quat;
using aubo_local::Vec3;

constexpr double kLinearAcc = 0.25;               // m/s^2
constexpr double kAngularAcc = kPi * 25.0 / 180.0;  // rad/s^2, below the joint limits
constexpr double kJointSpeedMargin = 0.9;           // live mode slows down above this share of max_vel
constexpr double kBranchJump = kPi * 10.0 / 180.0;  // joint change per 5 mm / 2 deg meaning "singular"
constexpr double kMinAccelTime = 0.2;             // s
constexpr double kPathJerkTime = 0.1;             // s
constexpr double kLiveJerkTime = 0.15;            // s
constexpr double kStopTime = 0.6;                 // s
constexpr double kApproachGain = 5.0;             // 1/s, live mode near the target
constexpr double kMaxPathSeconds = 600.0;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 scale(const Vec3& a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double norm(const Vec3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

Quat mul(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// Rotation vector (axis * angle, shortest way) that takes `from` to `to` in the base frame.
Vec3 rotationBetween(const Quat& from, const Quat& to) {
    Quat d = mul(to, {from.w, -from.x, -from.y, -from.z});
    if (d.w < 0.0) {
        d = {-d.w, -d.x, -d.y, -d.z};
    }
    const double s = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    if (s < 1e-12) {
        return {};
    }
    const double angle = 2.0 * std::atan2(s, d.w);
    return {d.x / s * angle, d.y / s * angle, d.z / s * angle};
}

Quat rotate(const Quat& q, const Vec3& rotvec) {
    const double angle = norm(rotvec);
    if (angle < 1e-15) {
        return q;
    }
    const double s = std::sin(angle * 0.5) / angle;
    return aubo_local::quatNormalize(
        mul({std::cos(angle * 0.5), rotvec.x * s, rotvec.y * s, rotvec.z * s}, q));
}

Pose interpolate(const Pose& a, const Pose& b, double u) {
    Pose p;
    p.pos = add(a.pos, scale(sub(b.pos, a.pos), u));
    p.ori = rotate(a.ori, scale(rotationBetween(a.ori, b.ori), u));
    return p;
}

// Keeps the quaternion sign continuous with `previous`, so that averaging is meaningful.
PoseSample toSample(const Pose& p, const PoseSample* previous) {
    PoseSample s{p.pos.x, p.pos.y, p.pos.z, p.ori.w, p.ori.x, p.ori.y, p.ori.z};
    if (previous != nullptr) {
        double dot = 0.0;
        for (int i = 3; i < 7; ++i) {
            dot += s[i] * (*previous)[i];
        }
        if (dot < 0.0) {
            for (int i = 3; i < 7; ++i) {
                s[i] = -s[i];
            }
        }
    }
    return s;
}

Pose fromSample(const PoseSample& s) {
    return {{s[0], s[1], s[2]}, aubo_local::quatNormalize({s[3], s[4], s[5], s[6]})};
}

std::vector<PoseSample> movingAverage(const std::vector<PoseSample>& in, std::size_t window) {
    std::vector<PoseSample> out;
    out.reserve(in.size() - window + 1);
    PoseSample sum{};
    for (std::size_t i = 0; i < in.size(); ++i) {
        for (int k = 0; k < 7; ++k) {
            sum[k] += in[i][k];
            if (i >= window) {
                sum[k] -= in[i - window][k];
            }
        }
        if (i + 1 >= window) {
            PoseSample mean{};
            for (int k = 0; k < 7; ++k) {
                mean[k] = sum[k] / static_cast<double>(window);
            }
            out.push_back(mean);
        }
    }
    return out;
}

std::size_t ticks(double seconds, double dt) {
    return std::max<std::size_t>(1, static_cast<std::size_t>(std::llround(seconds / dt)));
}

}  // namespace

Pose toPose(const PoseMmDeg& v) {
    return {{v[0] / 1000.0, v[1] / 1000.0, v[2] / 1000.0},
            aubo_local::rpyToQuat(aubo_local::degToRad(v[3]), aubo_local::degToRad(v[4]),
                                  aubo_local::degToRad(v[5]))};
}

PoseMmDeg toMmDeg(const Pose& pose) {
    const auto m = aubo_local::poseToMat4(pose);
    const double sin_ry = std::clamp(-m[2][0], -1.0, 1.0);
    double rx = 0.0;
    double ry = std::asin(sin_ry);
    double rz = 0.0;
    if (std::fabs(sin_ry) < 1.0 - 1e-9) {
        rx = std::atan2(m[2][1], m[2][2]);
        rz = std::atan2(m[1][0], m[0][0]);
    } else {
        rx = std::atan2(-m[1][2], m[1][1]);  // gimbal lock: report everything in rx
    }
    return {pose.pos.x * 1000.0, pose.pos.y * 1000.0, pose.pos.z * 1000.0,
            aubo_local::radToDeg(rx), aubo_local::radToDeg(ry), aubo_local::radToDeg(rz)};
}

PathPlan planPath(const JointArray& start, const std::vector<Pose>& points, bool smooth,
                  const CartSpeed& speed, const aubo_safety::PcSafetyGuard& guard,
                  const aubo_traj::MotionLimits& limits) {
    if (points.empty()) {
        throw std::runtime_error("path has no points");
    }
    const auto& spec = guard.spec();
    const double dt = limits.dt;
    const Pose start_pose = aubo_local::forwardKinematics(start, spec.dh);

    // The acceleration window comes from the requested speed, so slowing down also lowers acceleration.
    const std::size_t n_accel = ticks(
        std::max({kMinAccelTime, speed.linear_m_s / kLinearAcc, speed.angular_rad_s / kAngularAcc}), dt);
    const std::size_t n_jerk = ticks(kPathJerkTime, dt);
    const std::size_t settle = n_accel + n_jerk;

    for (std::size_t i = 0; i < points.size(); ++i) {
        if (!aubo_local::solveBestIK(points[i], start, spec).ok) {
            throw std::runtime_error("point " + std::to_string(i + 1) + ": out of reach (no IK solution)");
        }
    }

    std::string too_fast;
    for (const double factor : {1.0, 0.7, 0.5, 0.35, 0.25, 0.15, 0.1}) {
        const double v = speed.linear_m_s * factor;
        const double w = speed.angular_rad_s * factor;

        std::vector<PoseSample> raw;
        std::vector<std::size_t> segment;
        const auto append = [&](const Pose& pose, std::size_t index, std::size_t count) {
            for (std::size_t i = 0; i < count; ++i) {
                raw.push_back(toSample(pose, raw.empty() ? nullptr : &raw.back()));
                segment.push_back(index);
            }
        };

        append(start_pose, 1, settle);
        Pose from = start_pose;
        double total_seconds = 0.0;
        double since_sample = 0.0;  // smooth mode: time between the last sample and the segment start
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Pose& to = points[i];
            const double distance = norm(sub(to.pos, from.pos));
            const double angle = norm(rotationBetween(from.ori, to.ori));
            if (angle > kPi * 170.0 / 180.0) {
                throw std::runtime_error("point " + std::to_string(i + 1) +
                                         ": rotation from the previous pose is over 170 deg");
            }
            const double seconds = std::max(distance / v, angle / w);
            total_seconds += seconds;
            if (!(total_seconds <= kMaxPathSeconds)) {
                throw std::runtime_error("path takes longer than 600 s at this speed");
            }
            if (distance > 1e-6 || angle > 1e-6) {
                if (smooth) {
                    // Sample every dt along the whole path, so closely spaced points keep the speed even.
                    for (double t = dt - since_sample; t <= seconds; t += dt) {
                        append(interpolate(from, to, t / seconds), i + 1, 1);
                    }
                    since_sample = std::fmod(since_sample + seconds, dt);
                } else {
                    const std::size_t steps = static_cast<std::size_t>(std::ceil(seconds / dt));
                    for (std::size_t k = 1; k <= steps; ++k) {
                        append(interpolate(from, to, static_cast<double>(k) / static_cast<double>(steps)), i + 1, 1);
                    }
                    append(to, i + 1, settle);
                }
            }
            from = to;
        }
        append(from, points.size(), settle);

        const auto filtered = movingAverage(movingAverage(raw, n_accel), n_jerk);

        PathPlan plan;
        plan.speed_scale = factor;
        plan.joints.reserve(filtered.size());
        plan.joints.push_back(start);
        JointArray previous_velocity{};
        bool ok = true;
        for (std::size_t i = 1; i < filtered.size() && ok; ++i) {
            const std::size_t seg = segment[std::min(i + settle / 2, segment.size() - 1)];
            const std::string where = "point " + std::to_string(seg) + ": ";
            const auto ik = aubo_local::solveBestIK(fromSample(filtered[i]), plan.joints.back(), spec);
            if (!ik.ok) {
                throw std::runtime_error(where + "unreachable (no IK solution on the way there)");
            }
            const auto check = guard.checkJoints(ik.joints);
            if (!check.ok) {
                throw std::runtime_error(where + check.reason);
            }
            for (std::size_t j = 0; j < ik.joints.size(); ++j) {
                const double velocity = (ik.joints[j] - plan.joints.back()[j]) / dt;
                const double acceleration = (velocity - previous_velocity[j]) / dt;
                previous_velocity[j] = velocity;
                if (std::fabs(velocity) > limits.max_vel[j] || std::fabs(acceleration) > limits.max_acc[j]) {
                    too_fast = where + "J" + std::to_string(j + 1) +
                               " would exceed its speed/acceleration limit (near a singularity?)";
                    ok = false;
                    break;
                }
            }
            plan.joints.push_back(ik.joints);
        }
        if (ok) {
            return plan;
        }
    }
    throw std::runtime_error(too_fast);
}

PathPlayer::PathPlayer(std::vector<JointArray> joints, double dt)
    : joints_(std::move(joints)), stop_ticks_(ticks(kStopTime, dt)) {}

bool PathPlayer::next(JointArray& q) {
    if (joints_.empty()) {
        return false;
    }
    if (first_) {
        first_ = false;
        q = joints_.front();
        return true;
    }
    const double last = static_cast<double>(joints_.size() - 1);
    double rate = 1.0;
    if (stopping_) {
        if (stop_tick_ >= stop_ticks_) {
            return false;
        }
        const double s = static_cast<double>(++stop_tick_) / static_cast<double>(stop_ticks_);
        rate = 1.0 - s * s * (3.0 - 2.0 * s);
    }
    if (cursor_ >= last) {
        return false;
    }
    cursor_ = std::min(last, cursor_ + rate);
    const std::size_t i = static_cast<std::size_t>(cursor_);
    const std::size_t j = std::min(i + 1, joints_.size() - 1);
    const double u = cursor_ - static_cast<double>(i);
    for (std::size_t k = 0; k < q.size(); ++k) {
        q[k] = joints_[i][k] + u * (joints_[j][k] - joints_[i][k]);
    }
    return true;
}

double PathPlayer::progress() const {
    return joints_.size() > 1 ? cursor_ / static_cast<double>(joints_.size() - 1) : 1.0;
}

LiveTracker::LiveTracker(const JointArray& start, const aubo_safety::PcSafetyGuard& guard,
                         const aubo_traj::MotionLimits& limits, const CartSpeed& speed)
    : guard_(guard), limits_(limits), speed_(speed), raw_q_(start), q_(start) {
    raw_ = aubo_local::forwardKinematics(start, guard_.spec().dh);
    target_ = raw_;
    window_.assign(ticks(kLiveJerkTime, limits_.dt), toSample(raw_, nullptr));
}

bool LiveTracker::checkTarget(const JointArray& from_q, const Pose& target,
                              const aubo_safety::PcSafetyGuard& guard, std::string& reason) {
    const auto& spec = guard.spec();
    const Pose from = aubo_local::forwardKinematics(from_q, spec.dh);
    const double distance = norm(sub(target.pos, from.pos));
    const double angle = norm(rotationBetween(from.ori, target.ori));
    if (!(distance <= kMaxTargetJump) || !(angle <= kMaxTargetTurn)) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1) << "target too far from the robot (" << distance * 1000.0
            << " mm, " << aubo_local::radToDeg(angle) << " deg; max 200 mm, 45 deg)";
        reason = oss.str();
        return false;
    }
    const std::size_t steps = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(std::max(distance / 0.005, angle / (kPi / 90.0)))));
    JointArray seed = from_q;
    for (std::size_t k = 1; k <= steps; ++k) {
        const auto ik = aubo_local::solveBestIK(
            interpolate(from, target, static_cast<double>(k) / static_cast<double>(steps)), seed, spec);
        if (!ik.ok) {
            reason = "target unreachable (no IK solution on the way there)";
            return false;
        }
        const auto check = guard.checkJoints(ik.joints);
        if (!check.ok) {
            reason = check.reason;
            return false;
        }
        for (std::size_t j = 0; j < seed.size(); ++j) {
            if (std::fabs(ik.joints[j] - seed[j]) > kBranchJump) {
                reason = "J" + std::to_string(j + 1) + " would jump on the way to this target (singularity)";
                return false;
            }
        }
        seed = ik.joints;
    }
    return true;
}

bool LiveTracker::checkJointTarget(const JointArray& from_q, const JointArray& target_q,
                                   const aubo_safety::PcSafetyGuard& guard, std::string& reason) {
    double biggest = 0.0;
    std::size_t worst = 0;
    for (std::size_t j = 0; j < from_q.size(); ++j) {
        if (!std::isfinite(target_q[j])) {
            reason = "joint target is not a number";
            return false;
        }
        const double change = std::fabs(target_q[j] - from_q[j]);
        if (change > biggest) {
            biggest = change;
            worst = j;
        }
    }
    if (!(biggest <= kMaxJointTargetJump)) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1) << "J" << worst + 1 << " target too far from the robot ("
            << aubo_local::radToDeg(biggest) << " deg; max 30 deg)";
        reason = oss.str();
        return false;
    }
    const std::size_t steps =
        std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(biggest / (kPi / 180.0))));
    for (std::size_t k = 1; k <= steps; ++k) {
        const double fraction = static_cast<double>(k) / static_cast<double>(steps);
        JointArray q = from_q;
        for (std::size_t j = 0; j < q.size(); ++j) {
            q[j] += (target_q[j] - from_q[j]) * fraction;
        }
        const auto check = guard.checkJoints(q);
        if (!check.ok) {
            reason = check.reason;
            return false;
        }
    }
    return true;
}

bool LiveTracker::next(JointArray& q) {
    if (done_) {
        return false;
    }
    if (first_) {
        first_ = false;
        q = q_;
        return true;
    }
    const double dt = limits_.dt;
    const Pose previous_raw = raw_;
    const JointArray previous_raw_q = raw_q_;

    // Velocity- and acceleration-limited approach to the target, braking early enough to not overshoot.
    const auto step_velocity = [&](const Vec3& error, Vec3& velocity, double v_max, double a_max) {
        const double distance = norm(error);
        Vec3 desired{};
        if (!stopping_ && distance > 1e-9) {
            const double magnitude = std::min({v_max, std::sqrt(a_max * distance), kApproachGain * distance});
            desired = scale(error, magnitude / distance);
        }
        Vec3 change = sub(desired, velocity);
        const double size = norm(change);
        if (size > a_max * dt) {
            change = scale(change, a_max * dt / size);
        }
        velocity = add(velocity, change);
    };
    const auto fail = [&](const std::string& why) {
        fault_ = why;
        done_ = true;
        return false;
    };

    if (joint_mode_) {
        // Each joint approaches its own target; the Cartesian velocity is derived so a switch back to
        // pose targets continues from the same motion.
        for (std::size_t j = 0; j < raw_q_.size(); ++j) {
            const double error = joint_target_[j] - raw_q_[j];
            const double distance = std::fabs(error);
            const double v_max = std::min(speed_.angular_rad_s, kJointSpeedMargin * limits_.max_vel[j]);
            double desired = 0.0;
            if (!stopping_ && distance > 1e-9) {
                desired = std::copysign(
                    std::min({v_max, std::sqrt(kAngularAcc * distance), kApproachGain * distance}), error);
            }
            const double change = std::clamp(desired - raw_q_velocity_[j], -kAngularAcc * dt, kAngularAcc * dt);
            raw_q_velocity_[j] += change;
            raw_q_[j] += raw_q_velocity_[j] * dt;
        }
        raw_ = aubo_local::forwardKinematics(raw_q_, guard_.spec().dh);
        velocity_ = scale(sub(raw_.pos, previous_raw.pos), 1.0 / dt);
        angular_velocity_ = scale(rotationBetween(previous_raw.ori, raw_.ori), 1.0 / dt);
    } else {
        step_velocity(sub(target_.pos, raw_.pos), velocity_, speed_.linear_m_s, kLinearAcc);
        step_velocity(rotationBetween(raw_.ori, target_.ori), angular_velocity_, speed_.angular_rad_s,
                      kAngularAcc);
    }

    // If a joint would move too fast (e.g. near a singularity), take a shorter Cartesian step.
    for (int attempt = 0; !joint_mode_; ++attempt) {
        Pose moved;
        moved.pos = add(raw_.pos, scale(velocity_, dt));
        moved.ori = rotate(raw_.ori, scale(angular_velocity_, dt));
        const auto ik = aubo_local::solveBestIK(moved, raw_q_, guard_.spec());
        if (!ik.ok) {
            return fail("no IK solution");
        }
        double ratio = 0.0;
        for (std::size_t j = 0; j < raw_q_.size(); ++j) {
            ratio = std::max(ratio, std::fabs(ik.joints[j] - raw_q_[j]) /
                                        (kJointSpeedMargin * limits_.max_vel[j] * dt));
        }
        if (ratio <= 1.0) {
            raw_ = moved;
            raw_q_ = ik.joints;
            break;
        }
        if (attempt >= 4) {
            return fail("cannot pass this pose without exceeding a joint speed limit (singularity)");
        }
        velocity_ = scale(velocity_, 0.98 / ratio);
        angular_velocity_ = scale(angular_velocity_, 0.98 / ratio);
    }
    if (!joint_mode_) {
        for (std::size_t j = 0; j < raw_q_.size(); ++j) {
            raw_q_velocity_[j] = (raw_q_[j] - previous_raw_q[j]) / dt;  // lets a joint target take over smoothly
        }
    }

    // Averaging over a short window limits jerk.
    const PoseSample newest = toSample(raw_, &window_.back());
    window_.pop_front();
    window_.push_back(newest);
    PoseSample mean{};
    for (const auto& sample : window_) {
        for (int k = 0; k < 7; ++k) {
            mean[k] += sample[k] / static_cast<double>(window_.size());
        }
    }

    const auto ik = aubo_local::solveBestIK(fromSample(mean), q_, guard_.spec());
    if (!ik.ok) {
        return fail("no IK solution");
    }
    const auto check = guard_.checkStep(q_, ik.joints, dt, limits_.max_vel);
    if (!check.ok) {
        return fail(check.reason);
    }
    for (std::size_t j = 0; j < q_.size(); ++j) {
        const double velocity = (ik.joints[j] - q_[j]) / dt;
        if (std::fabs(velocity - q_velocity_[j]) / dt > guard_.spec().max_joint_acc_rad_s2[j]) {
            return fail("J" + std::to_string(j + 1) + " acceleration limit exceeded");
        }
        q_velocity_[j] = velocity;
    }
    q_ = ik.joints;
    q = q_;

    if (stopping_ && norm(velocity_) < 1e-9 && norm(angular_velocity_) < 1e-9 &&
        ++settled_ticks_ >= window_.size()) {
        done_ = true;  // this sample is still sent; the next call returns false
    }
    return true;
}

}  // namespace aubo_server
