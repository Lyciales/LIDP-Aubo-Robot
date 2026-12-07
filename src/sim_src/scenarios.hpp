#ifndef AUBO_SIM_SCENARIOS_HPP
#define AUBO_SIM_SCENARIOS_HPP

#include <string_view>

#include "../motion_execution.hpp"
#include "../safety_guard.hpp"

namespace aubo_sim {

enum class Scenario { spiral, helical_rot, singular, figure8, linear_rpy };

struct ScenarioParams {
    double diameter_mm = 0.0;  // <= 0 uses scenario default (120 mm spiral, 90 mm helical_rot)
};

double defaultScenarioDiameterMm(Scenario scenario);

aubo_local::Pose defaultTestInitPose();
bool selectSafePoseAnchor(
    const aubo_local::Pose& target_pose,
    const aubo_local::JointArray& reference_joints,
    const aubo_local::RobotSpec& spec,
    const aubo_safety::PcSafetyGuard& guard,
    aubo_local::JointArray& anchor_out);

bool parseScenario(std::string_view name, Scenario& scenario);
aubo_motion::MotionPlan planScenario(Scenario scenario, const aubo_local::JointArray& initial,
                                     const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits,
                                     const ScenarioParams& params = {});
int runFaultChecks(
    const aubo_local::RobotSpec& spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10),
    double velocity = 0.35,
    double acceleration = 0.6,
    double jerk = 3.0);

}  // namespace aubo_sim

#endif  // AUBO_SIM_SCENARIOS_HPP
