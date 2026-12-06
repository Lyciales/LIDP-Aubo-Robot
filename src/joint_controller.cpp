#include "joint_controller.hpp"

#include <cstring>
#include <iostream>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

AuboJointController::~AuboJointController() {
    uninitialize();
}

bool AuboJointController::setSdkOfflineModel(aubo_local::RobotModel model) {
#ifdef _WIN32
    HMODULE mod = GetModuleHandleA("libserviceinterface.dll");
    if (!mod) {
        std::cerr << "[Controller] libserviceinterface.dll is not loaded\n";
        return false;
    }
    using SetDhFn = void (*)(int);
    void* raw_sym = reinterpret_cast<void*>(
        GetProcAddress(mod, "_ZN6Ikfunc12SetDhParaLenE15aubo_robot_type"));
    if (!raw_sym) {
        std::cerr << "[Controller] Failed to resolve Ikfunc::SetDhParaLen in DLL\n";
        return false;
    }
    SetDhFn set_dh = reinterpret_cast<SetDhFn>(raw_sym);
    set_dh(static_cast<int>(model));
    return true;
#else
    (void)model;
    return false;
#endif
}

bool AuboJointController::initialize() {
    if (initialized_) {
        return true;
    }
    if (rs_initialize() != RS_SUCC) {
        std::cerr << "[Controller] rs_initialize failed\n";
        return false;
    }
    initialized_ = true;

    if (rs_create_context(&rshd_) != RS_SUCC) {
        std::cerr << "[Controller] rs_create_context failed\n";
        rs_uninitialize();
        initialized_ = false;
        return false;
    }
    has_context_ = true;
    return true;
}

void AuboJointController::uninitialize() {
    if (started_up_) {
        shutdown();
    }
    if (connected_) {
        disconnect();
    }
    if (has_context_) {
        rs_destory_context(rshd_);
        has_context_ = false;
    }
    if (initialized_) {
        rs_uninitialize();
        initialized_ = false;
    }
}

bool AuboJointController::connect(const std::string& ip, int port) {
    if (!has_context_) {
        std::cerr << "[Controller] Not initialized\n";
        return false;
    }
    if (connected_) {
        disconnect();
    }
    const int ret = rs_login(rshd_, ip.c_str(), port);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_login(" << ip << ":" << port << ") failed: " << ret << "\n";
        return false;
    }
    connected_ = true;
    return true;
}

void AuboJointController::disconnect() {
    if (has_context_ && connected_) {
        rs_logout(rshd_);
        connected_ = false;
    }
}

bool AuboJointController::isConnected() const {
    if (!has_context_ || !connected_) {
        return false;
    }
    bool status = false;
    if (rs_get_login_status(rshd_, &status) != RS_SUCC) {
        return false;
    }
    return status;
}

bool AuboJointController::startup(
    bool real_robot,
    double max_vel,
    double max_acc,
    double payload_kg,
    uint8_t collision_class) {
    if (!connected_) {
        std::cerr << "[Controller] Cannot startup: not connected\n";
        return false;
    }
    if (payload_kg < 0.0 || payload_kg > spec_.max_payload_kg + 1e-9) {
        std::cerr << "[Controller] Invalid payload " << payload_kg
                  << " kg for " << spec_.name
                  << " (allowed 0.." << spec_.max_payload_kg << " kg)\n";
        return false;
    }
    if (max_vel <= 0.0 || max_acc <= 0.0) {
        std::cerr << "[Controller] Velocity and acceleration must be positive\n";
        return false;
    }
    for (int i = 0; i < ARM_DOF; ++i) {
        if (max_vel > spec_.max_joint_vel_rad_s[i] + 1e-9) {
            std::cerr << "[Controller] Joint " << (i + 1) << " max_vel=" << max_vel
                      << " rad/s exceeds " << spec_.name << " limit ("
                      << spec_.max_joint_vel_rad_s[i] << " rad/s)\n";
            return false;
        }
        if (max_acc > spec_.max_joint_acc_rad_s2[i] + 1e-9) {
            std::cerr << "[Controller] Joint " << (i + 1) << " max_acc=" << max_acc
                      << " rad/s^2 exceeds " << spec_.name << " limit ("
                      << spec_.max_joint_acc_rad_s2[i] << " rad/s^2)\n";
            return false;
        }
    }

    const RobotWorkMode mode = real_robot ? RobotModeReal : RobotModeSimulator;
    int ret = rs_set_work_mode(rshd_, mode);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_set_work_mode failed: " << ret << "\n";
        return false;
    }

    if (real_robot) {
        ToolDynamicsParam tool_dyn;
        std::memset(&tool_dyn, 0, sizeof(tool_dyn));
        tool_dyn.payload = payload_kg;
        ROBOT_SERVICE_STATE state = ROBOT_SERVICE_CLOSED;
        ret = rs_robot_startup(rshd_, &tool_dyn, collision_class, true, true, 1000, &state);
        if (ret != RS_SUCC || state != ROBOT_SERVICE_WORKING) {
            std::cerr << "[Controller] rs_robot_startup failed: ret=" << ret
                      << ", state=" << static_cast<int>(state) << "\n";
            return false;
        }
        started_up_ = true;
    }

    ret = rs_init_global_move_profile(rshd_);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_init_global_move_profile failed: " << ret << "\n";
        return false;
    }

    JointVelcAccParam vel_param;
    JointVelcAccParam acc_param;
    for (int i = 0; i < ARM_DOF; ++i) {
        vel_param.jointPara[i] = max_vel;
        acc_param.jointPara[i] = max_acc;
    }

    ret = rs_set_global_joint_maxvelc(rshd_, &vel_param);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_set_global_joint_maxvelc failed: " << ret << "\n";
        return false;
    }

    ret = rs_set_global_joint_maxacc(rshd_, &acc_param);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_set_global_joint_maxacc failed: " << ret << "\n";
        return false;
    }

    return true;
}

bool AuboJointController::shutdown() {
    if (!has_context_ || !started_up_) {
        return true;
    }
    const int ret = rs_robot_shutdown(rshd_);
    started_up_ = false;
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_robot_shutdown failed: " << ret << "\n";
        return false;
    }
    return true;
}

bool AuboJointController::getCurrentJoints(
    aubo_local::JointArray& q_out,
    aubo_local::Pose* pose_out) {
    if (!connected_) {
        std::cerr << "[Controller] getCurrentJoints: not connected\n";
        return false;
    }
    wayPoint_S wp;
    std::memset(&wp, 0, sizeof(wp));
    const int ret = rs_get_current_waypoint(rshd_, &wp);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_get_current_waypoint failed: " << ret << "\n";
        return false;
    }
    for (int i = 0; i < ARM_DOF; ++i) {
        q_out[i] = wp.jointpos[i];
    }
    if (pose_out != nullptr) {
        pose_out->pos = {wp.cartPos.position.x, wp.cartPos.position.y, wp.cartPos.position.z};
        pose_out->ori = aubo_local::quatNormalize(
            {wp.orientation.w, wp.orientation.x, wp.orientation.y, wp.orientation.z});
    }
    return true;
}

bool AuboJointController::moveJoint(const aubo_local::JointArray& target_q, bool blocking) {
    if (!connected_) {
        std::cerr << "[Controller] moveJoint: not connected\n";
        return false;
    }
    for (int i = 0; i < ARM_DOF; ++i) {
        if (target_q[i] < spec_.joint_limits.min_rad[i] - 1e-9 ||
            target_q[i] > spec_.joint_limits.max_rad[i] + 1e-9) {
            std::cerr << "[Controller] Joint " << (i + 1) << " out of " << spec_.name
                      << " limits: " << aubo_local::radToDeg(target_q[i]) << " deg\n";
            return false;
        }
    }

    double q_buf[ARM_DOF];
    for (int i = 0; i < ARM_DOF; ++i) {
        q_buf[i] = target_q[i];
    }
    const int ret = rs_move_joint(rshd_, q_buf, blocking);
    if (ret != RS_SUCC) {
        std::cerr << "[Controller] rs_move_joint failed: " << ret << "\n";
        return false;
    }
    return true;
}

bool AuboJointController::movePoseViaLocalIK(
    const aubo_local::Pose& target_pose,
    const aubo_local::JointArray& q_ref,
    aubo_local::IkResult* out_ik,
    bool blocking,
    bool dry_run) {
    const aubo_local::IkResult ik = aubo_local::solveBestIK(target_pose, q_ref, spec_);
    if (out_ik != nullptr) {
        *out_ik = ik;
    }
    if (!ik.ok || ik.pos_err > 1e-5) {
        std::cerr << "[Controller] Local PC IK failed to find a valid solution (ok="
                  << ik.ok << ", pos_err=" << ik.pos_err << ")\n";
        return false;
    }
    if (dry_run) {
        return true;
    }
    return moveJoint(ik.joints, blocking);
}

bool AuboJointController::verifyWithSdkFK(
    const aubo_local::JointArray& q,
    double& pos_err,
    double& rot_err) const {
    if (!has_context_) {
        return false;
    }
    double q_buf[ARM_DOF];
    for (int i = 0; i < ARM_DOF; ++i) {
        q_buf[i] = q[i];
    }
    wayPoint_S wp;
    std::memset(&wp, 0, sizeof(wp));
    if (rs_forward_kin(rshd_, q_buf, &wp) != RS_SUCC) {
        return false;
    }

    const aubo_local::Pose sdk_pose{
        {wp.cartPos.position.x, wp.cartPos.position.y, wp.cartPos.position.z},
        {wp.orientation.w, wp.orientation.x, wp.orientation.y, wp.orientation.z},
    };
    const aubo_local::Mat4 T_sdk = aubo_local::poseToMat4(sdk_pose);
    const aubo_local::Mat4 T_local = aubo_local::forwardKinematicsMat(q, spec_.dh);

    pos_err = aubo_local::positionError(
        sdk_pose.pos,
        {T_local[0][3], T_local[1][3], T_local[2][3]});
    rot_err = aubo_local::rotationMatrixError(T_sdk, T_local);
    return true;
}
