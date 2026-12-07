#ifndef SAFETY_GUARD_HPP
#define SAFETY_GUARD_HPP

#include <array>
#include <string>

#include "AuboRobotMetaType.h"
#include "aubo_ik.hpp"

namespace aubo_safety {

struct WorkspaceBounds {
    double min_x = -1.50;
    double max_x = 1.50;
    double min_y = -1.50;
    double max_y = 1.50;
    double min_z = 0.05;
    double max_z = 1.70;
    double base_keepout_radius = 0.14;
    double base_keepout_height = 0.25;
    bool check_all_links = true;
};

struct SelfCollisionConfig {
    bool enabled = true;
    double min_clearance_m = 0.015;
    std::array<double, 6> segment_radii_m = {0.085, 0.060, 0.052, 0.042, 0.040, 0.040};
};

struct SafetyCheckResult {
    bool ok = true;
    std::string reason;
    double min_link_clearance_m = 1.0;
};

WorkspaceBounds defaultWorkspaceForSpec(const aubo_local::RobotSpec& spec);

double segmentDistance3D(
    const aubo_local::Vec3& a0,
    const aubo_local::Vec3& a1,
    const aubo_local::Vec3& b0,
    const aubo_local::Vec3& b1);

class PcSafetyGuard {
public:
    explicit PcSafetyGuard(
        const aubo_local::RobotSpec& spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10));

    void setRobotSpec(const aubo_local::RobotSpec& spec) { spec_ = spec; }
    const aubo_local::RobotSpec& spec() const { return spec_; }

    void setWorkspace(const WorkspaceBounds& bounds) { workspace_ = bounds; }
    const WorkspaceBounds& workspace() const { return workspace_; }

    void setSelfCollision(const SelfCollisionConfig& cfg) { self_collision_ = cfg; }
    const SelfCollisionConfig& selfCollision() const { return self_collision_; }

    SafetyCheckResult checkJoints(const aubo_local::JointArray& q) const;

    SafetyCheckResult checkStep(
        const aubo_local::JointArray& q_prev,
        const aubo_local::JointArray& q_next,
        double dt,
        const aubo_local::JointArray& max_vel) const;

private:
    aubo_local::RobotSpec spec_;
    WorkspaceBounds workspace_;
    SelfCollisionConfig self_collision_;
};

SafetyCheckResult checkDiagnosis(
    const aubo_robot_namespace::RobotDiagnosis& diag,
    bool remote_halt_active_low = false);
SafetyCheckResult checkOrpeSafetyStatus(
    const aubo_robot_namespace::OrpeSafetyStatus& status,
    bool ignore_orpe_pause = false);
bool isFatalRobotEvent(aubo_robot_namespace::RobotEventType event_type, std::string& label_out);

}  // namespace aubo_safety

#endif  // SAFETY_GUARD_HPP
