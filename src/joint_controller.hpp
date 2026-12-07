#ifndef JOINT_CONTROLLER_HPP
#define JOINT_CONTROLLER_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "aubo_ik.hpp"

#ifdef _WIN32
#include "rsdef.h"
#else
#include "serviceinterface.h"
#endif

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
#ifdef _WIN32
    RSHD handle() const { return rshd_; }
#else
    ServiceInterface* service() const { return service_.get(); }
#endif

    bool connect(
        const std::string& ip,
        int port = 8899,
        const std::string& username = "aubo",
        const std::string& password = "123456");
    void disconnect();
    bool isConnected() const;
    bool isSimulationMode() const;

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
    bool sdkInverseKinClosedForm(
        const aubo_local::Pose& target_pose,
        std::vector<aubo_local::JointArray>& solutions_out,
        int* err_code_out = nullptr) const;

    // Cross-platform SDK wrappers for TCP2CANBUS streaming & safety monitoring
    bool setRobotEventCallback(RobotEventCallback cb, void* arg);
    bool setWaypointCallback(RealTimeRoadPointCallback cb, void* arg);
    bool setWaypointPush(bool enabled);
    bool getRobotSafetyConfig(aubo_robot_namespace::RobotSafetyConfig& cfg) const;
    bool enterReduceMode();
    bool exitReduceMode();
    bool enterTcp2CanbusMode(int* err_code_out = nullptr);
    bool leaveTcp2CanbusMode();
    bool setWaypointToCanbus(const aubo_local::JointArray& q, int* err_code_out = nullptr);
    bool getRobotSafetyStatus(aubo_robot_namespace::OrpeSafetyStatus& status) const;
    bool getDiagnosisInfo(aubo_robot_namespace::RobotDiagnosis& diag) const;

private:
    aubo_local::RobotSpec spec_ = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10);
    bool initialized_ = false;
    bool has_context_ = false;
    bool connected_ = false;
    bool started_up_ = false;
#ifdef _WIN32
    RSHD rshd_ = 0;
#else
    std::unique_ptr<ServiceInterface> service_;
#endif
};

#endif  // JOINT_CONTROLLER_HPP
