#ifndef AUBO_SIM_SCENARIOS_HPP
#define AUBO_SIM_SCENARIOS_HPP

#include <string_view>

#include "motion_execution.hpp"

namespace aubo_sim {

enum class Scenario { spiral, helical_rot, singular, figure8, linear_rpy };

bool parseScenario(std::string_view name, Scenario& scenario);
aubo_motion::MotionPlan planScenario(Scenario scenario, const aubo_local::JointArray& initial,
                                     const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits);

}  // namespace aubo_sim

#endif  // AUBO_SIM_SCENARIOS_HPP
