#include "safety_guard.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <type_traits>

namespace aubo_safety {

namespace {

struct VecOps {
    static aubo_local::Vec3 sub(const aubo_local::Vec3& a, const aubo_local::Vec3& b) {
        return {a.x - b.x, a.y - b.y, a.z - b.z};
    }
    static double dot(const aubo_local::Vec3& a, const aubo_local::Vec3& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }
};

template <typename T, typename = void>
struct HasControlBoardAbnormalFlag : std::false_type {};

template <typename T>
struct HasControlBoardAbnormalFlag<
    T,
    std::void_t<decltype(std::declval<const T&>().controlBoardAbnormalStateFlag)>> : std::true_type {};

template <typename T>
SafetyCheckResult checkControlBoardAbnormalFlag(const T& diag) {
    if constexpr (HasControlBoardAbnormalFlag<T>::value) {
        if (diag.controlBoardAbnormalStateFlag != 0) {
            return {false, "RobotDiagnosis: controlBoardAbnormalStateFlag=" +
                               std::to_string(diag.controlBoardAbnormalStateFlag),
                    0.0};
        }
    } else {
        (void)diag;
    }
    return {true, "", 0.0};
}

}  // namespace

WorkspaceBounds defaultWorkspaceForSpec(const aubo_local::RobotSpec& spec) {
    WorkspaceBounds wb;
    const double xy = spec.reach_m + 0.15;
    wb.min_x = -xy;
    wb.max_x = xy;
    wb.min_y = -xy;
    wb.max_y = xy;
    wb.min_z = 0.05;
    wb.max_z = spec.dh.d1 + spec.reach_m + 0.15;
    wb.base_keepout_radius = 0.14;
    wb.base_keepout_height = spec.dh.d1;
    wb.check_all_links = true;
    return wb;
}

double segmentDistance3D(
    const aubo_local::Vec3& a0,
    const aubo_local::Vec3& a1,
    const aubo_local::Vec3& b0,
    const aubo_local::Vec3& b1) {
    constexpr double kEps = 1e-12;
    const aubo_local::Vec3 d1 = VecOps::sub(a1, a0);
    const aubo_local::Vec3 d2 = VecOps::sub(b1, b0);
    const aubo_local::Vec3 r = VecOps::sub(a0, b0);

    const double a = VecOps::dot(d1, d1);
    const double e = VecOps::dot(d2, d2);
    const double f = VecOps::dot(d2, r);

    double s = 0.0;
    double t = 0.0;

    if (a <= kEps && e <= kEps) {
        return std::sqrt(VecOps::dot(r, r));
    }
    if (a <= kEps) {
        s = 0.0;
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = VecOps::dot(d1, r);
        if (e <= kEps) {
            t = 0.0;
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = VecOps::dot(d1, d2);
            const double denom = a * e - b * b;
            if (denom > kEps) {
                s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
            } else {
                s = 0.0;
            }
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }

    const aubo_local::Vec3 diff = {
        (a0.x + d1.x * s) - (b0.x + d2.x * t),
        (a0.y + d1.y * s) - (b0.y + d2.y * t),
        (a0.z + d1.z * s) - (b0.z + d2.z * t),
    };
    return std::sqrt(VecOps::dot(diff, diff));
}

PcSafetyGuard::PcSafetyGuard(const aubo_local::RobotSpec& spec)
    : spec_(spec), workspace_(defaultWorkspaceForSpec(spec)) {}

SafetyCheckResult PcSafetyGuard::checkJoints(const aubo_local::JointArray& q) const {
    SafetyCheckResult res;

    // 1. Finite & joint angle limits
    for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(q[i])) {
            res.ok = false;
            res.reason = "Non-finite joint value at J" + std::to_string(i + 1);
            return res;
        }
        if ((std::isfinite(spec_.joint_limits.min_rad[i]) &&
             q[i] < spec_.joint_limits.min_rad[i] - 1e-9) ||
            (std::isfinite(spec_.joint_limits.max_rad[i]) &&
             q[i] > spec_.joint_limits.max_rad[i] + 1e-9)) {
            std::ostringstream oss;
            oss << "Joint J" << (i + 1) << "=" << aubo_local::radToDeg(q[i])
                << " deg exceeds limit [" << aubo_local::radToDeg(spec_.joint_limits.min_rad[i])
                << ", " << aubo_local::radToDeg(spec_.joint_limits.max_rad[i]) << "] deg";
            res.ok = false;
            res.reason = oss.str();
            return res;
        }
    }

    // 2. Link-level virtual walls / workspace bounds & base keep-out cylinder
    const std::array<aubo_local::Vec3, 7> pts =
        aubo_local::forwardKinematicsJointPositions(q, spec_.dh);

    const size_t start_idx = workspace_.check_all_links ? 2 : 6;
    for (size_t idx = start_idx; idx < pts.size(); ++idx) {
        const aubo_local::Vec3& p = pts[idx];
        if (p.x < workspace_.min_x || p.x > workspace_.max_x ||
            p.y < workspace_.min_y || p.y > workspace_.max_y ||
            p.z < workspace_.min_z || p.z > workspace_.max_z) {
            std::ostringstream oss;
            oss << "Workspace violation at link point[" << idx << "] pos=("
                << p.x << ", " << p.y << ", " << p.z << ")";
            res.ok = false;
            res.reason = oss.str();
            return res;
        }
        if (idx >= 3) {
            const double r_xy = std::hypot(p.x, p.y);
            if (r_xy < workspace_.base_keepout_radius && p.z < workspace_.base_keepout_height) {
                std::ostringstream oss;
                oss << "Base keep-out cylinder violation at link point[" << idx
                    << "] r=" << r_xy << " m, z=" << p.z << " m";
                res.ok = false;
                res.reason = oss.str();
                return res;
            }
        }
    }

    // 3. Capsule-to-capsule self-collision check across non-adjacent link pairs
    if (self_collision_.enabled) {
        struct Pair {
            int a;
            int b;
        };
        static constexpr std::array<Pair, 9> kPairs = {{
            {0, 2}, {0, 3}, {0, 4}, {0, 5},
            {1, 3}, {1, 4}, {1, 5},
            {2, 4}, {2, 5},
        }};

        double min_clr = 1e9;
        for (const Pair& pr : kPairs) {
            const double d = segmentDistance3D(
                pts[pr.a], pts[pr.a + 1], pts[pr.b], pts[pr.b + 1]);
            const double clearance =
                d - (self_collision_.segment_radii_m[pr.a] + self_collision_.segment_radii_m[pr.b]);
            min_clr = std::min(min_clr, clearance);
            if (clearance < self_collision_.min_clearance_m) {
                std::ostringstream oss;
                oss << "Self-collision risk between segment " << pr.a << " and " << pr.b
                    << " (clearance=" << clearance << " m < min="
                    << self_collision_.min_clearance_m << " m)";
                res.ok = false;
                res.min_link_clearance_m = clearance;
                res.reason = oss.str();
                return res;
            }
        }
        res.min_link_clearance_m = min_clr;
    }

    return res;
}

SafetyCheckResult PcSafetyGuard::checkStep(
    const aubo_local::JointArray& q_prev,
    const aubo_local::JointArray& q_next,
    double dt,
    const aubo_local::JointArray& max_vel) const {
    if (dt <= 0.0 || !std::isfinite(dt)) {
        return {false, "Invalid control timestep dt", 0.0};
    }

    for (int i = 0; i < 6; ++i) {
        if (!std::isfinite(q_next[i]) || !std::isfinite(q_prev[i])) {
            return {false, "Non-finite joint step", 0.0};
        }
        const double dq = std::fabs(q_next[i] - q_prev[i]);
        const double max_step = max_vel[i] * dt;
        if (!std::isfinite(max_step) || max_step < 0.0) {
            return {false, "Invalid velocity limit at J" + std::to_string(i + 1), 0.0};
        }
        if (dq > max_step + 1e-9) {
            std::ostringstream oss;
            oss << "Per-tick velocity step exceeded at J" << (i + 1)
                << ": |dq|=" << dq << " rad > max_vel*dt=" << max_step << " rad";
            return {false, oss.str(), 0.0};
        }
    }

    return checkJoints(q_next);
}

SafetyCheckResult checkDiagnosis(
    const aubo_robot_namespace::RobotDiagnosis& diag,
    bool remote_halt_active_low) {
    if (diag.softEmergency) {
        return {false, "RobotDiagnosis: softEmergency active", 0.0};
    }
    if (diag.remoteEmergency) {
        return {false, "RobotDiagnosis: remoteEmergency active", 0.0};
    }
    if (remote_halt_active_low) {
        if (!diag.remoteHalt) {
            return {false, "RobotDiagnosis: remoteHalt triggered (active-low 1->0)", 0.0};
        }
    } else if (diag.remoteHalt) {
        return {false, "RobotDiagnosis: remoteHalt active", 0.0};
    }
    if (diag.robotCollision) {
        return {false, "RobotDiagnosis: robotCollision detected", 0.0};
    }
    if (diag.jointCollisionDetect != 0) {
        return {false, "RobotDiagnosis: jointCollisionDetect mask=" +
                           std::to_string(diag.jointCollisionDetect),
                0.0};
    }
    if (diag.armCanbusStatus != 0) {
        return {false, "RobotDiagnosis: armCanbusStatus error=" +
                           std::to_string(diag.armCanbusStatus),
                0.0};
    }
    if (diag.encoderErrorStatus || diag.encoderLinesError) {
        return {false, "RobotDiagnosis: encoder error detected", 0.0};
    }
    if (diag.jointErrorStatus) {
        return {false, "RobotDiagnosis: jointErrorStatus active", 0.0};
    }
    if (diag.singularityOverSpeedAlarm) {
        return {false, "RobotDiagnosis: singularityOverSpeedAlarm active", 0.0};
    }
    if (diag.robotCurrentAlarm) {
        return {false, "RobotDiagnosis: robotCurrentAlarm active", 0.0};
    }
    if (diag.toolIoError != 0) {
        return {false, "RobotDiagnosis: toolIoError=" + std::to_string(diag.toolIoError), 0.0};
    }
    if (diag.macDataInterruptWarning != 0) {
        return {false, "RobotDiagnosis: macDataInterruptWarning=" +
                           std::to_string(diag.macDataInterruptWarning),
                0.0};
    }
    const SafetyCheckResult cb_chk = checkControlBoardAbnormalFlag(diag);
    if (!cb_chk.ok) {
        return cb_chk;
    }
    return {true, "", 0.0};
}

SafetyCheckResult checkOrpeSafetyStatus(
    const aubo_robot_namespace::OrpeSafetyStatus& status,
    bool ignore_orpe_pause) {
    if (status.systemEmergencyStop != 0) {
        return {false, "OrpeSafetyStatus: systemEmergencyStop active (val=" +
                           std::to_string(static_cast<int>(status.systemEmergencyStop)) + ")",
                0.0};
    }
    if (status.reducedModeError != 0) {
        return {false, "OrpeSafetyStatus: reducedModeError active (val=" +
                           std::to_string(static_cast<int>(status.reducedModeError)) + ")",
                0.0};
    }
    if (status.orpeStop != 0) {
        return {false, "OrpeSafetyStatus: orpeStop active (val=" +
                           std::to_string(static_cast<int>(status.orpeStop)) + ")",
                0.0};
    }
    if (!ignore_orpe_pause && status.orpePause != 0) {
        return {false, "OrpeSafetyStatus: orpePause active (val=" +
                           std::to_string(static_cast<int>(status.orpePause)) + ")",
                0.0};
    }
    for (size_t i = 0; i < sizeof(status.orpeError); ++i) {
        if (status.orpeError[i] != 0) {
            return {false, "OrpeSafetyStatus: orpeError[" + std::to_string(i) + "]=" +
                               std::to_string(status.orpeError[i]),
                    0.0};
        }
    }
    return {true, "", 0.0};
}

bool isFatalRobotEvent(aubo_robot_namespace::RobotEventType event_type, std::string& label_out) {
    using namespace aubo_robot_namespace;
    switch (event_type) {
        case RobotEvent_armCanbusError:
            label_out = "RobotEvent_armCanbusError";
            return true;
        case RobotEvent_remoteHalt:
            label_out = "RobotEvent_remoteHalt";
            return true;
        case RobotEvent_remoteEmergencyStop:
            label_out = "RobotEvent_remoteEmergencyStop";
            return true;
        case RobotEvent_jointError:
            label_out = "RobotEvent_jointError";
            return true;
        case RobotEvent_softEmergency:
            label_out = "RobotEvent_softEmergency";
            return true;
        case RobotEvent_collision:
            label_out = "RobotEvent_collision";
            return true;
        case RobotEvent_ArmPowerOff:
            label_out = "RobotEvent_ArmPowerOff";
            return true;
        case RobotEvent_encoderError:
            label_out = "RobotEvent_encoderError";
            return true;
        case RobotEvent_encoderLinesError:
            label_out = "RobotEvent_encoderLinesError";
            return true;
        case RobotEvent_singularityOverspeed:
            label_out = "RobotEvent_singularityOverspeed";
            return true;
        case RobotEvent_currentAlarm:
            label_out = "RobotEvent_currentAlarm";
            return true;
        case RobotEvent_toolioError:
            label_out = "RobotEvent_toolioError";
            return true;
        case RobotEvent_robotControllerError:
            label_out = "RobotEvent_robotControllerError";
            return true;
        case RobotEvent_socketDisconnected:
            label_out = "RobotEvent_socketDisconnected";
            return true;
        case RobotEvent_robotControlException:
            label_out = "RobotEvent_robotControlException";
            return true;
        case RobotEvent_trackPlayInterrupte:
            label_out = "RobotEvent_trackPlayInterrupte";
            return true;
        case RobotEvent_MacDataInterruptWarning:
            label_out = "RobotEvent_MacDataInterruptWarning";
            return true;
        case RobotEvent_ToolIoError:
            label_out = "RobotEvent_ToolIoError";
            return true;
        case RobotEvent_InterfacBoardSafeIoEvent:
            label_out = "RobotEvent_InterfacBoardSafeIoEvent";
            return true;
        case RobotEvent_RobotErrorInfoNotify:
            label_out = "RobotEvent_RobotErrorInfoNotify";
            return true;
        default:
            return false;
    }
}

}  // namespace aubo_safety
