#include "aubo_ik.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aubo_local {

namespace {

double quaternionNorm(const Quat& q) {
    return std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
}

bool isValidOrientation(const Quat& q) {
    const double norm = quaternionNorm(q);
    return std::isfinite(norm) && norm > 1e-12;
}

Mat4 matMul(const Mat4& A, const Mat4& B) {
    Mat4 C{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += A[i][k] * B[k][j];
            }
            C[i][j] = s;
        }
    }
    return C;
}

Mat4 matInvRigid(const Mat4& T) {
    Mat4 inv{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            inv[i][j] = T[j][i];
        }
    }
    for (int i = 0; i < 3; ++i) {
        inv[i][3] = -(inv[i][0] * T[0][3] + inv[i][1] * T[1][3] + inv[i][2] * T[2][3]);
    }
    inv[3][0] = 0.0;
    inv[3][1] = 0.0;
    inv[3][2] = 0.0;
    inv[3][3] = 1.0;
    return inv;
}

// Standard DH transform: Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
Mat4 dhTransform(double theta, double d, double a, double alpha) {
    const double ct = std::cos(theta);
    const double st = std::sin(theta);
    const double ca = std::cos(alpha);
    const double sa = std::sin(alpha);
    return {{
        {ct, -st * ca, st * sa, a * ct},
        {st, ct * ca, -ct * sa, a * st},
        {0.0, sa, ca, d},
        {0.0, 0.0, 0.0, 1.0},
    }};
}

}  // namespace

bool adjustAngleToLimits(double angle, double min_v, double max_v, double q_ref, double& out) {
    if (!std::isfinite(angle) || !std::isfinite(q_ref)) {
        return false;
    }
    const double two_pi = 2.0 * kPi;
    const double k_center = std::round((q_ref - angle) / two_pi);
    if (!std::isfinite(min_v) && !std::isfinite(max_v)) {
        out = angle + k_center * two_pi;
        return std::isfinite(out);
    }

    const std::array<double, 4> ks = {k_center - 1.0, k_center, k_center + 1.0, 0.0};
    bool found = false;
    double best_dist = std::numeric_limits<double>::infinity();
    for (double k : ks) {
        const double c = angle + k * two_pi;
        if ((!std::isfinite(min_v) || c >= min_v - 1e-9) &&
            (!std::isfinite(max_v) || c <= max_v + 1e-9)) {
            double clamped = c;
            if (std::isfinite(min_v)) {
                clamped = std::max(clamped, min_v);
            }
            if (std::isfinite(max_v)) {
                clamped = std::min(clamped, max_v);
            }
            const double dist = std::fabs(clamped - q_ref);
            if (!found || dist < best_dist) {
                found = true;
                best_dist = dist;
                out = clamped;
            }
        }
    }
    return found;
}

JointLimits defaultJointLimits() {
    // J1 and J6 are unbounded in PC IK so continuous base/wrist angles work without
    // artificial ±174.8° cutoffs; J2..J5 stay within SDK's ±174.8° safe range.
    const double lim = degToRad(174.8);
    const double inf = std::numeric_limits<double>::infinity();
    JointLimits jl;
    jl.min_rad = {-inf, -lim, -lim, -lim, -lim, -inf};
    jl.max_rad = {+inf, +lim, +lim, +lim, +lim, +inf};
    return jl;
}

RobotSpec robotSpec(RobotModel model) {
    const JointLimits limits = defaultJointLimits();
    const JointArray sdk_acc_cap = {
        degToRad(180.0), degToRad(180.0), degToRad(180.0),
        degToRad(180.0), degToRad(180.0), degToRad(180.0),
    };

    switch (model) {
        case RobotModel::AUBO_I5: {
            const JointArray i5_vel = {
                degToRad(180.0), degToRad(180.0), degToRad(180.0),
                degToRad(180.0), degToRad(180.0), degToRad(180.0),
            };
            return {
                "AUBO-i5",
                RobotModel::AUBO_I5,
                {0.0985, 0.4080, 0.3760, 0.1215, 0.1025, 0.0940},
                0.8865,
                5.0,
                limits,
                i5_vel,
                sdk_acc_cap,
                3.0,
                5.0,
            };
        }
        case RobotModel::AUBO_I10S: {
            const JointArray i10s_vel = {
                degToRad(178.0), degToRad(178.0), degToRad(180.0),
                degToRad(178.0), degToRad(180.0), degToRad(180.0),
            };
            return {
                "AUBO-i10S",
                RobotModel::AUBO_I10S,
                {0.1632, 0.6320, 0.6005, 0.2013, 0.1025, 0.0940},
                1.335,
                10.0,
                limits,
                i10s_vel,
                sdk_acc_cap,
                4.0,
                5.0,
            };
        }
        case RobotModel::AUBO_I10:
        default: {
            // Hardware max joint speeds are [178, 178, 223, 178, 237, 237] deg/s;
            // clamped to SDK rs_set_global_joint_maxvelc cap of 180 deg/s (pi rad/s).
            const JointArray i10_vel = {
                degToRad(178.0), degToRad(178.0), degToRad(180.0),
                degToRad(178.0), degToRad(180.0), degToRad(180.0),
            };
            return {
                "AUBO-i10",
                RobotModel::AUBO_I10,
                {0.1632, 0.6470, 0.6005, 0.2013, 0.1025, 0.0940},
                1.350,
                10.0,
                limits,
                i10_vel,
                sdk_acc_cap,
                4.0,
                5.0,
            };
        }
    }
}

double wrapAngle(double rad) {
    const double two_pi = 2.0 * kPi;
    while (rad > kPi) {
        rad -= two_pi;
    }
    while (rad <= -kPi) {
        rad += two_pi;
    }
    return rad;
}

double degToRad(double deg) {
    return deg * kPi / 180.0;
}

double radToDeg(double rad) {
    return rad * 180.0 / kPi;
}

Quat quatNormalize(const Quat& q) {
    const double n = quaternionNorm(q);
    if (n < 1e-15) {
        return {1.0, 0.0, 0.0, 0.0};
    }
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

bool isValidPose(const Pose& pose) {
    return std::isfinite(pose.pos.x) && std::isfinite(pose.pos.y) && std::isfinite(pose.pos.z) &&
           isValidOrientation(pose.ori);
}

double orientationErrorRad(const Quat& actual, const Quat& desired) {
    if (!isValidOrientation(actual) || !isValidOrientation(desired)) {
        return std::numeric_limits<double>::infinity();
    }
    const auto a = quatNormalize(actual);
    const auto b = quatNormalize(desired);
    const double dot = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
}

Quat rpyToQuat(double rx, double ry, double rz) {
    const double cx = std::cos(rx * 0.5);
    const double sx = std::sin(rx * 0.5);
    const double cy = std::cos(ry * 0.5);
    const double sy = std::sin(ry * 0.5);
    const double cz = std::cos(rz * 0.5);
    const double sz = std::sin(rz * 0.5);

    // Intrinsic XYZ / Extrinsic ZYX: Rz(rz) * Ry(ry) * Rx(rx)
    Quat q;
    q.w = cz * cy * cx + sz * sy * sx;
    q.x = cz * cy * sx - sz * sy * cx;
    q.y = cz * sy * cx + sz * cy * sx;
    q.z = sz * cy * cx - cz * sy * sx;
    return quatNormalize(q);
}

Mat4 poseToMat4(const Pose& pose) {
    const Quat q = quatNormalize(pose.ori);
    const double w = q.w, x = q.x, y = q.y, z = q.z;
    return {{
        {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y), pose.pos.x},
        {2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x), pose.pos.y},
        {2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y), pose.pos.z},
        {0.0, 0.0, 0.0, 1.0},
    }};
}

Pose mat4ToPose(const Mat4& T) {
    Pose p;
    p.pos = {T[0][3], T[1][3], T[2][3]};

    // Shepperd's method for rotation matrix -> quaternion
    const double r00 = T[0][0], r11 = T[1][1], r22 = T[2][2];
    const double trace = r00 + r11 + r22;
    Quat q;
    if (trace > 0.0) {
        const double s = 2.0 * std::sqrt(trace + 1.0);
        q.w = 0.25 * s;
        q.x = (T[2][1] - T[1][2]) / s;
        q.y = (T[0][2] - T[2][0]) / s;
        q.z = (T[1][0] - T[0][1]) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r00 - r11 - r22);
        q.w = (T[2][1] - T[1][2]) / s;
        q.x = 0.25 * s;
        q.y = (T[0][1] + T[1][0]) / s;
        q.z = (T[0][2] + T[2][0]) / s;
    } else if (r11 > r22) {
        const double s = 2.0 * std::sqrt(1.0 + r11 - r00 - r22);
        q.w = (T[0][2] - T[2][0]) / s;
        q.x = (T[0][1] + T[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (T[1][2] + T[2][1]) / s;
    } else {
        const double s = 2.0 * std::sqrt(1.0 + r22 - r00 - r11);
        q.w = (T[1][0] - T[0][1]) / s;
        q.x = (T[0][2] + T[2][0]) / s;
        q.y = (T[1][2] + T[2][1]) / s;
        q.z = 0.25 * s;
    }
    q = quatNormalize(q);
    if (q.w < 0.0) {
        q.w = -q.w;
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
    }
    p.ori = q;
    return p;
}

Mat4 forwardKinematicsMat(const JointArray& q, const DhParams& dh) {
    const Mat4 T1 = dhTransform(q[0], dh.d1, 0.0, kPi * 0.5);
    const Mat4 T2 = dhTransform(q[1] + kPi * 0.5, 0.0, dh.a2, kPi);
    const Mat4 T3 = dhTransform(q[2], 0.0, dh.a3, kPi);
    const Mat4 T4 = dhTransform(q[3] - kPi * 0.5, dh.d4, 0.0, -kPi * 0.5);
    const Mat4 T5 = dhTransform(q[4], dh.d5, 0.0, kPi * 0.5);
    const Mat4 T6 = dhTransform(q[5], dh.d6, 0.0, 0.0);

    Mat4 T = matMul(T1, T2);
    T = matMul(T, T3);
    T = matMul(T, T4);
    T = matMul(T, T5);
    T = matMul(T, T6);
    return T;
}

Pose forwardKinematics(const JointArray& q, const DhParams& dh) {
    return mat4ToPose(forwardKinematicsMat(q, dh));
}

std::array<Vec3, 7> forwardKinematicsJointPositions(const JointArray& q, const DhParams& dh) {
    std::array<Vec3, 7> pts{};
    pts[0] = {0.0, 0.0, 0.0};

    const std::array<Mat4, 6> transforms = {{
        dhTransform(q[0], dh.d1, 0.0, kPi * 0.5),
        dhTransform(q[1] + kPi * 0.5, 0.0, dh.a2, kPi),
        dhTransform(q[2], 0.0, dh.a3, kPi),
        dhTransform(q[3] - kPi * 0.5, dh.d4, 0.0, -kPi * 0.5),
        dhTransform(q[4], dh.d5, 0.0, kPi * 0.5),
        dhTransform(q[5], dh.d6, 0.0, 0.0),
    }};

    Mat4 T = {{
        {1.0, 0.0, 0.0, 0.0},
        {0.0, 1.0, 0.0, 0.0},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0},
    }};
    for (size_t i = 0; i < transforms.size(); ++i) {
        T = matMul(T, transforms[i]);
        pts[i + 1] = {T[0][3], T[1][3], T[2][3]};
    }
    return pts;
}

double rotationMatrixError(const Mat4& A, const Mat4& B) {
    double max_err = 0.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            max_err = std::max(max_err, std::fabs(A[i][j] - B[i][j]));
        }
    }
    return max_err;
}

double positionError(const Vec3& a, const Vec3& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::vector<JointArray> inverseKinematicsAll(
    const Pose& target,
    const DhParams& dh,
    double q6_fallback) {
    std::vector<JointArray> solutions;
    solutions.reserve(8);

    const Mat4 T06 = poseToMat4(target);
    const double p05x = T06[0][3] - dh.d6 * T06[0][2];
    const double p05y = T06[1][3] - dh.d6 * T06[1][2];
    const double r = std::hypot(p05x, p05y);
    if (r < std::fabs(dh.d4) - 1e-9) {
        return solutions;
    }

    const double ratio1 = std::clamp(dh.d4 / r, -1.0, 1.0);
    const double phi = std::atan2(p05y, p05x);
    const double alpha = std::asin(ratio1);
    const std::array<double, 2> q1_cands = {wrapAngle(phi + alpha), wrapAngle(phi + kPi - alpha)};

    for (double q1 : q1_cands) {
        const Mat4 T1 = dhTransform(q1, dh.d1, 0.0, kPi * 0.5);
        const Mat4 T16 = matMul(matInvRigid(T1), T06);

        const double c5 = std::clamp(T16[2][2], -1.0, 1.0);
        const double q5_abs = std::acos(c5);
        std::vector<double> q5_cands;
        if (q5_abs > 1e-7) {
            q5_cands = {q5_abs, -q5_abs};
        } else {
            q5_cands = {0.0};
        }

        for (double q5 : q5_cands) {
            const double s5 = std::sin(q5);
            const double q6 = (std::fabs(s5) > 1e-7)
                                  ? wrapAngle(std::atan2(T16[2][1] / s5, -T16[2][0] / s5))
                                  : wrapAngle(q6_fallback);

            const Mat4 T5 = dhTransform(q5, dh.d5, 0.0, kPi * 0.5);
            const Mat4 T6 = dhTransform(q6, dh.d6, 0.0, 0.0);
            const Mat4 T14 = matMul(T16, matInvRigid(matMul(T5, T6)));

            const double px = T14[0][3];
            const double py = T14[1][3];
            const double d2 = px * px + py * py;
            const double c3_raw = (d2 - dh.a2 * dh.a2 - dh.a3 * dh.a3) / (2.0 * dh.a2 * dh.a3);
            if (std::fabs(c3_raw) > 1.0 + 1e-7) {
                continue;
            }

            const double c3 = std::clamp(c3_raw, -1.0, 1.0);
            const double q3_abs = std::acos(c3);
            std::vector<double> q3_cands;
            if (q3_abs > 1e-7) {
                q3_cands = {q3_abs, -q3_abs};
            } else {
                q3_cands = {0.0};
            }

            for (double q3 : q3_cands) {
                const double k1 = dh.a2 + dh.a3 * std::cos(q3);
                const double k2 = dh.a3 * std::sin(q3);
                const double q2 = wrapAngle(std::atan2(-px * k1 + py * k2, px * k2 + py * k1));

                const Mat4 T2 = dhTransform(q2 + kPi * 0.5, 0.0, dh.a2, kPi);
                const Mat4 T3 = dhTransform(q3, 0.0, dh.a3, kPi);
                const Mat4 T34 = matMul(matInvRigid(matMul(T2, T3)), T14);
                const double q4 = wrapAngle(std::atan2(T34[0][0], -T34[1][0]));

                solutions.push_back({q1, q2, q3, q4, q5, q6});
            }
        }
    }

    return solutions;
}

IkResult solveBestIK(
    const Pose& target,
    const JointArray& q_current,
    const RobotSpec& spec,
    const std::array<double, 6>& weights) {
    if (!isValidPose(target) || !std::all_of(q_current.begin(), q_current.end(),
                                           [](double joint) { return std::isfinite(joint); })) {
        return {};
    }
    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<JointArray> raw_sols = inverseKinematicsAll(target, spec.dh, q_current[5]);
    const Mat4 T_target = poseToMat4(target);

    IkResult best;
    double best_cost = std::numeric_limits<double>::infinity();

    for (const JointArray& raw : raw_sols) {
        JointArray cand{};
        bool within_limits = true;
        for (int i = 0; i < 6; ++i) {
            if (!adjustAngleToLimits(
                    raw[i],
                    spec.joint_limits.min_rad[i],
                    spec.joint_limits.max_rad[i],
                    q_current[i],
                    cand[i])) {
                within_limits = false;
                break;
            }
        }
        if (!within_limits) {
            continue;
        }

        const Mat4 T_fk = forwardKinematicsMat(cand, spec.dh);
        const Vec3 fk_pos = {T_fk[0][3], T_fk[1][3], T_fk[2][3]};
        const double pe = positionError(fk_pos, target.pos);
        const double re = rotationMatrixError(T_fk, T_target);
        if (pe >= 1e-6 || re >= 1e-6) {
            continue;
        }

        ++best.valid_branch_count;
        double cost = 0.0;
        for (int i = 0; i < 6; ++i) {
            const double dq = cand[i] - q_current[i];
            cost += weights[i] * dq * dq;
        }

        if (!best.ok || cost < best_cost) {
            best.ok = true;
            best.joints = cand;
            best.pos_err = pe;
            best.rot_err = re;
            best_cost = cost;
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    best.solve_time_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
    return best;
}

}  // namespace aubo_local
