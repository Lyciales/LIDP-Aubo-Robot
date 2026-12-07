#ifndef AUBO_SIM_SCENARIOS_HPP
#define AUBO_SIM_SCENARIOS_HPP

#include <string_view>
#include <vector>

#include "trajectory_gen.hpp"

namespace aubo_sim {

enum class Scenario { spiral, helical_rot, singular };

struct Plan {
    std::vector<aubo_local::JointArray> approach;
    std::vector<aubo_local::JointArray> path;
    std::vector<aubo_local::Pose> path_poses;
    std::vector<aubo_local::JointArray> return_path;
};

bool parseScenario(std::string_view name, Scenario& scenario);
double orientationErrorRad(const aubo_local::Quat& actual, const aubo_local::Quat& desired);
Plan planScenario(Scenario scenario, const aubo_local::JointArray& initial,
                  const aubo_local::RobotSpec& spec, const aubo_traj::MotionLimits& limits);

}  // namespace aubo_sim

#endif  // AUBO_SIM_SCENARIOS_HPP
