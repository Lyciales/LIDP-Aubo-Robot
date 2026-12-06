#include "trajectory_gen.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace aubo_traj {

namespace {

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
    const double dt = (limits.dt > 0.0) ? limits.dt : 0.005;

    aubo_local::JointArray dq{};
    double max_abs_dq = 0.0;
    double v_s = std::numeric_limits<double>::infinity();
    double a_s = std::numeric_limits<double>::infinity();
    double j_s = std::numeric_limits<double>::infinity();

    for (int i = 0; i < 6; ++i) {
        dq[i] = q_goal[i] - q_start[i];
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
    const size_t steps = static_cast<size_t>(std::ceil(curve.total_time / dt));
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

}  // namespace aubo_traj
