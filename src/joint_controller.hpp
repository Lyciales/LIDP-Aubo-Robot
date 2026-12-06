#ifndef JOINT_CONTROLLER_HPP
#define JOINT_CONTROLLER_HPP

#include <cstdint>
#include <string>

#include "aubo_ik.hpp"
#include "rsdef.h"

class AuboJointController {
public:
    AuboJointController() = default;
    ~AuboJointController();

    AuboJointController(const AuboJointController&) = delete;
    AuboJointController& operator=(const AuboJointController&) = delete;

    void setRobotSpec(const aubo_local::RobotSpec& spec) { spec_ = spec; }
    const aubo_local::RobotSpec& spec() const { return spec_; }

    bool setSdkOfflineModel(aubo_local::RobotModel model);

    bool initialize();
    void uninitialize();
    RSHD handle() const { return rshd_; }

    bool connect(const std::string& ip, int port = 8899);
    void disconnect();
    bool isConnected() const;

    bool startup(
        bool real_robot = false,
        double max_vel = 0.5,
        double max_acc = 0.5,
        double payload_kg = 0.0,
        uint8_t collision_class = 6);
    bool shutdown();

    bool getCurrentJoints(aubo_local::JointArray& q_out, aubo_local::Pose* pose_out = nullptr);

    bool moveJoint(const aubo_local::JointArray& target_q, bool blocking = true);

    bool movePoseViaLocalIK(
        const aubo_local::Pose& target_pose,
        const aubo_local::JointArray& q_ref,
        aubo_local::IkResult* out_ik = nullptr,
        bool blocking = true,
        bool dry_run = false);

    bool verifyWithSdkFK(const aubo_local::JointArray& q, double& pos_err, double& rot_err) const;

private:
    aubo_local::RobotSpec spec_ = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10);
    bool initialized_ = false;
    bool has_context_ = false;
    bool connected_ = false;
    bool started_up_ = false;
    RSHD rshd_ = 0;
};

#endif  // JOINT_CONTROLLER_HPP
