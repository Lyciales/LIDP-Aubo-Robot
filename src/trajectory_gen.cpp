#include "trajectory_gen.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace aubo_traj {

namespace {

bool positiveLimits(const aubo_local::JointArray& values) {
    return std::all_of(values.begin(), values.end(), [](double value) {
        return std::isfinite(value) && value > 0.0;
    });
}

void requireMotionLimits(const MotionLimits& limits) {
    if (!std::isfinite(limits.dt) || limits.dt <= 0.0 || !positiveLimits(limits.max_vel) ||
        !positiveLimits(limits.max_acc) || !positiveLimits(limits.max_jerk)) {
        throw std::invalid_argument("Motion limits and timestep must be finite and positive");
    }
}

std::size_t sampleIntervals(double duration, double dt) {
    const double count = std::ceil(duration / dt);
    if (!std::isfinite(count) || count >= static_cast<double>(std::vector<aubo_local::JointArray>{}.max_size())) {
        throw std::length_error("Trajectory has too many time samples");
    }
    return static_cast<std::size_t>(count);
}

bool withinMotionLimits(const std::vector<aubo_local::JointArray>& path, const MotionLimits& limits) {
    aubo_local::JointArray prev_velocity{}, prev_acceleration{};
    // Include the transition to rest at both ends when checking acceleration and jerk.
    for (std::size_t step = 1; step <= path.size() + 1; ++step) {
        const auto& previous = path[std::min(step - 1, path.size() - 1)];
        const auto& current = path[std::min(step, path.size() - 1)];
        for (std::size_t joint = 0; joint < current.size(); ++joint) {
            const double velocity = (current[joint] - previous[joint]) / limits.dt;
            const double acceleration = (velocity - prev_velocity[joint]) / limits.dt;
            const double jerk = (acceleration - prev_acceleration[joint]) / limits.dt;
            if (std::abs(velocity) > limits.max_vel[joint] + 1e-7 ||
                std::abs(acceleration) > limits.max_acc[joint] + 1e-7 ||
                std::abs(jerk) > limits.max_jerk[joint] + 1e-7) {
                return false;
            }
            prev_velocity[joint] = velocity;
            prev_acceleration[joint] = acceleration;
        }
    }
    return true;
}

struct ScalarSCurve {
    double tj = 0.0;
    double tc = 0.0;
    double tv = 0.0;
    double ta = 0.0;
    double total_time = 0.0;
    double j_eff = 0.0;
    double a_eff = 0.0;
    double v_eff = 0.0;
    double s_accel = 0.0;

    static ScalarSCurve planUnit(double v_max, double a_max, double j_max) {
        ScalarSCurve p;
        p.j_eff = j_max;

        const double tj_full = a_max / j_max;
        const double v_tri = a_max * tj_full;  // velocity reached with triangular accel reaching a_max

        if (v_max >= v_tri) {
            // Acceleration can reach a_max
            const double tc_cruise = v_max / a_max - tj_full;
            const double ta_cruise = 2.0 * tj_full + tc_cruise;
            const double s_ad = v_max * ta_cruise;

            if (s_ad <= 1.0) {
                // Regime 1: Trapezoidal accel + Cruise
                p.tj = tj_full;
                p.tc = tc_cruise;
                p.ta = ta_cruise;
                p.tv = (1.0 - s_ad) / v_max;
            } else if (2.0 * a_max * tj_full * tj_full <= 1.0) {
                // Regime 2: Trapezoidal accel, no cruise
                p.tj = tj_full;
                p.tc = 0.5 * (-3.0 * p.tj + std::sqrt(p.tj * p.tj + 4.0 / a_max));
                p.ta = 2.0 * p.tj + p.tc;
                p.tv = 0.0;
            } else {
                // Regime 4: Pure double-S triangular accel, no cruise
                p.tj = std::cbrt(1.0 / (2.0 * j_max));
                p.tc = 0.0;
                p.ta = 2.0 * p.tj;
                p.tv = 0.0;
            }
        } else {
            // Acceleration is triangular (peaks below a_max)
            const double tj_v = std::sqrt(v_max / j_max);
            const double ta_v = 2.0 * tj_v;
            const double s_ad = v_max * ta_v;

            if (s_ad <= 1.0) {
                // Regime 3: Triangular accel + Cruise
                p.tj = tj_v;
                p.tc = 0.0;
                p.ta = ta_v;
                p.tv = (1.0 - s_ad) / v_max;
            } else {
                // Regime 4: Pure double-S triangular accel, no cruise
                p.tj = std::cbrt(1.0 / (2.0 * j_max));
                p.tc = 0.0;
                p.ta = 2.0 * p.tj;
                p.tv = 0.0;
            }
        }

        p.a_eff = p.j_eff * p.tj;
        p.v_eff = p.a_eff * (p.tj + p.tc);
        p.s_accel = 0.5 * p.v_eff * p.ta;
        p.total_time = 2.0 * p.ta + p.tv;
        return p;
    }

    double evalAccel(double tau) const {
        if (tau <= 0.0) {
            return 0.0;
        }
        if (tau >= ta) {
            return s_accel;
        }
        const double t1 = tj;
        const double t2 = tj + tc;
        const double s1 = (1.0 / 6.0) * j_eff * t1 * t1 * t1;
        const double v1 = 0.5 * j_eff * t1 * t1;
        if (tau <= t1) {
            return (1.0 / 6.0) * j_eff * tau * tau * tau;
        }
        const double s2 = s1 + v1 * tc + 0.5 * a_eff * tc * tc;
        const double v2 = v1 + a_eff * tc;
        if (tau <= t2) {
            const double u = tau - t1;
            return s1 + v1 * u + 0.5 * a_eff * u * u;
        }
        const double u = tau - t2;
        return s2 + v2 * u + 0.5 * a_eff * u * u - (1.0 / 6.0) * j_eff * u * u * u;
    }

    double eval(double t) const {
        if (t <= 0.0) {
            return 0.0;
        }
        if (t >= total_time) {
            return 1.0;
        }
        if (t <= ta) {
            return evalAccel(t);
        }
        if (t <= ta + tv) {
            return s_accel + v_eff * (t - ta);
        }
        return 1.0 - evalAccel(total_time - t);
    }
};

}  // namespace

MotionLimits makeMotionLimits(
    const aubo_local::RobotSpec& spec,
    double vel_rad_s,
    double acc_rad_s2,
    double jerk_rad_s3,
    double dt) {
    if (!std::isfinite(vel_rad_s) || !std::isfinite(acc_rad_s2) || !std::isfinite(jerk_rad_s3) ||
        !std::isfinite(dt)) {
        throw std::invalid_argument("Motion limits and timestep must be finite");
    }
    MotionLimits lim;
    lim.dt = dt;
    for (int i = 0; i < 6; ++i) {
        lim.max_vel[i] = std::clamp(vel_rad_s, 1e-4, spec.max_joint_vel_rad_s[i]);
        lim.max_acc[i] = std::clamp(acc_rad_s2, 1e-4, spec.max_joint_acc_rad_s2[i]);
        lim.max_jerk[i] = std::max(jerk_rad_s3, 1e-3);
    }
    return lim;
}

aubo_local::JointArray clampJointStep(
    const aubo_local::JointArray& q_prev,
    const aubo_local::JointArray& q_desired,
    double dt,
    const aubo_local::JointArray& max_vel) {
    aubo_local::JointArray out{};
    for (int i = 0; i < 6; ++i) {
        const double max_step = std::max(0.0, max_vel[i] * dt);
        const double diff = q_desired[i] - q_prev[i];
        out[i] = q_prev[i] + std::clamp(diff, -max_step, max_step);
    }
    return out;
}

std::vector<aubo_local::JointArray> generateSCurveTrajectory(
    const aubo_local::JointArray& q_start,
    const aubo_local::JointArray& q_goal,
    const MotionLimits& limits,
    TrajectoryMetrics* metrics_out) {
    std::vector<aubo_local::JointArray> traj;
    requireMotionLimits(limits);
    const double dt = limits.dt;

    aubo_local::JointArray dq{};
    double max_abs_dq = 0.0;
    double v_s = std::numeric_limits<double>::infinity();
    double a_s = std::numeric_limits<double>::infinity();
    double j_s = std::numeric_limits<double>::infinity();

    for (int i = 0; i < 6; ++i) {
        dq[i] = q_goal[i] - q_start[i];
        if (!std::isfinite(dq[i])) {
            throw std::invalid_argument("S-curve joint endpoints must be finite");
        }
        const double ad = std::fabs(dq[i]);
        max_abs_dq = std::max(max_abs_dq, ad);
        if (ad > 1e-12) {
            v_s = std::min(v_s, limits.max_vel[i] / ad);
            a_s = std::min(a_s, limits.max_acc[i] / ad);
            j_s = std::min(j_s, limits.max_jerk[i] / ad);
        }
    }

    if (max_abs_dq <= 1e-12) {
        traj.push_back(q_start);
        if (metrics_out != nullptr) {
            *metrics_out = {1, 0.0, 0.0, 0.0, 0.0, 0.0};
        }
        return traj;
    }

    const ScalarSCurve curve = ScalarSCurve::planUnit(v_s, a_s, j_s);
    const std::size_t steps = sampleIntervals(curve.total_time, dt);
    traj.reserve(steps + 1);
    traj.push_back(q_start);

    for (size_t k = 1; k <= steps; ++k) {
        const double t = std::min(static_cast<double>(k) * dt, curve.total_time);
        const double s = (k == steps) ? 1.0 : curve.eval(t);
        aubo_local::JointArray desired{};
        for (int i = 0; i < 6; ++i) {
            desired[i] = q_start[i] + s * dq[i];
        }
        // Hard per-tick step clamp |dq_i| <= max_vel_i * dt
        traj.push_back(clampJointStep(traj.back(), desired, dt, limits.max_vel));
    }

    if (metrics_out != nullptr) {
        TrajectoryMetrics m;
        m.num_points = traj.size();
        m.duration_s = static_cast<double>(traj.size() > 0 ? traj.size() - 1 : 0) * dt;

        std::vector<aubo_local::JointArray> vels;
        std::vector<aubo_local::JointArray> accs;
        for (size_t k = 1; k < traj.size(); ++k) {
            aubo_local::JointArray v{};
            for (int i = 0; i < 6; ++i) {
                const double step = std::fabs(traj[k][i] - traj[k - 1][i]);
                m.max_step_ratio = std::max(m.max_step_ratio, step / (limits.max_vel[i] * dt));
                v[i] = (traj[k][i] - traj[k - 1][i]) / dt;
                m.peak_vel = std::max(m.peak_vel, std::fabs(v[i]));
            }
            vels.push_back(v);
        }
        for (size_t k = 1; k < vels.size(); ++k) {
            aubo_local::JointArray a{};
            for (int i = 0; i < 6; ++i) {
                a[i] = (vels[k][i] - vels[k - 1][i]) / dt;
                m.peak_acc = std::max(m.peak_acc, std::fabs(a[i]));
            }
            accs.push_back(a);
        }
        for (size_t k = 1; k < accs.size(); ++k) {
            for (int i = 0; i < 6; ++i) {
                const double j = (accs[k][i] - accs[k - 1][i]) / dt;
                m.peak_jerk = std::max(m.peak_jerk, std::fabs(j));
            }
        }
        *metrics_out = m;
    }

    return traj;
}

CartesianTrajectory generateCartesianTrajectory(
    const aubo_local::JointArray& start, const aubo_local::RobotSpec& spec,
    const MotionLimits& limits, const std::function<aubo_local::Pose(double)>& pose_at_progress) {
    requireMotionLimits(limits);
    const auto initial_pose = aubo_local::forwardKinematics(start, spec.dh);
    if (!aubo_local::isValidPose(initial_pose)) {
        throw std::invalid_argument("Cartesian path starts at an invalid pose");
    }
    constexpr double max_duration = 35.0;
    for (double duration = 6.0;; duration = std::min(max_duration, duration * 1.5)) {
        const auto steps = sampleIntervals(duration, limits.dt);
        CartesianTrajectory path;
        path.joints.reserve(steps + 1);
        path.poses.reserve(steps + 1);
        path.joints.push_back(start);
        path.poses.push_back(initial_pose);
        for (std::size_t step = 1; step <= steps; ++step) {
            const double u = static_cast<double>(step) / static_cast<double>(steps);
            const double progress = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
            const auto target = pose_at_progress(progress);
            const auto ik = aubo_local::solveBestIK(target, path.joints.back(), spec);
            if (!ik.ok) {
                throw std::runtime_error("Cartesian IK failed at waypoint " + std::to_string(step));
            }
            path.joints.push_back(ik.joints);
            path.poses.push_back(target);
        }
        if (withinMotionLimits(path.joints, limits)) {
            return path;
        }
        if (duration == max_duration) {
            break;
        }
    }
    throw std::runtime_error("Cartesian path exceeds joint velocity, acceleration or jerk limits");
}

CartesianTrajectory verifyJointTrajectoryIK(
    const std::vector<aubo_local::JointArray>& reference,
    const aubo_local::RobotSpec& spec, double joint_tolerance) {
    if (reference.empty() || !std::isfinite(joint_tolerance) || joint_tolerance < 0.0) {
        throw std::invalid_argument("IK reference needs waypoints and a valid joint tolerance");
    }
    CartesianTrajectory path;
    path.joints.reserve(reference.size());
    path.poses.reserve(reference.size());
    auto seed = reference.front();
    for (std::size_t step = 0; step < reference.size(); ++step) {
        const auto& joints = reference[step];
        const auto target = aubo_local::forwardKinematics(joints, spec.dh);
        const auto ik = aubo_local::solveBestIK(target, seed, spec);
        if (!ik.ok) {
            throw std::runtime_error("Reference IK failed at waypoint " + std::to_string(step));
        }
        for (std::size_t joint = 0; joint < joints.size(); ++joint) {
            if (!(std::abs(ik.joints[joint] - joints[joint]) <= joint_tolerance)) {
                throw std::runtime_error("IK branch departed from reference at waypoint " + std::to_string(step));
            }
        }
        path.joints.push_back(ik.joints);
        path.poses.push_back(target);
        seed = ik.joints;
    }
    return path;
}

}  // namespace aubo_traj
