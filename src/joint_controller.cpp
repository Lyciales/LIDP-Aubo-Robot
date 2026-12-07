#include "joint_controller.hpp"

#include <cmath>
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
#else
#include <dlfcn.h>
#endif

namespace {

constexpr int kArmDof = aubo_robot_namespace::ARM_DOF;

#ifdef _WIN32
constexpr int kSdkSucc = RS_SUCC;
#else
constexpr int kSdkSucc = aubo_robot_namespace::InterfaceCallSuccCode;
#endif

}  // namespace

AuboJointController::~AuboJointController() {
    uninitialize();
}

bool AuboJointController::setSdkOfflineModel(aubo_local::RobotModel model) {
    using SetDhFn = void (*)(int);
#ifdef _WIN32
    HMODULE mod = GetModuleHandleA("libserviceinterface.dll");
    if (!mod) {
        std::cerr << "[Controller] libserviceinterface.dll is not loaded\n";
        return false;
    }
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
    void* raw_sym = dlsym(RTLD_DEFAULT, "_ZN6Ikfunc12SetDhParaLenE15aubo_robot_type");
    if (!raw_sym) {
        std::cerr << "[Controller] Failed to resolve Ikfunc::SetDhParaLen in libauborobotcontroller.so\n";
        return false;
    }
    SetDhFn set_dh = reinterpret_cast<SetDhFn>(raw_sym);
    set_dh(static_cast<int>(model));
    return true;
#endif
}

bool AuboJointController::initialize() {
    if (initialized_) {
        return true;
    }
#ifdef _WIN32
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
#else
    service_ = std::make_unique<ServiceInterface>();
    initialized_ = true;
    has_context_ = true;
    return true;
#endif
}

void AuboJointController::uninitialize() {
    if (connected_) {
        disconnect();
    }
    started_up_ = false;
#ifdef _WIN32
    if (has_context_) {
        rs_destory_context(rshd_);
        has_context_ = false;
    }
    if (initialized_) {
        rs_uninitialize();
        initialized_ = false;
    }
#else
    if (has_context_) {
        service_.reset();
        has_context_ = false;
    }
    initialized_ = false;
#endif
}

bool AuboJointController::connect(
    const std::string& ip,
    int port,
    const std::string& username,
    const std::string& password) {
    if (!has_context_) {
        std::cerr << "[Controller] Not initialized\n";
        return false;
    }
    if (connected_) {
        disconnect();
    }
#ifdef _WIN32
    (void)username;
    (void)password;
    const int ret = rs_login(rshd_, ip.c_str(), port);
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] rs_login(" << ip << ":" << port << ") failed: " << ret << "\n";
        return false;
    }
#else
    const int ret = service_->robotServiceLogin(
        ip.c_str(), port, username.c_str(), password.c_str());
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] robotServiceLogin(" << ip << ":" << port
                  << ") failed: " << ret << "\n";
        return false;
    }
#endif
    connected_ = true;
    return true;
}

void AuboJointController::disconnect() {
    if (has_context_ && connected_) {
#ifdef _WIN32
        rs_logout(rshd_);
#else
        service_->robotServiceLogout();
#endif
        connected_ = false;
    }
}

bool AuboJointController::isConnected() const {
    if (!has_context_ || !connected_) {
        return false;
    }
    bool status = false;
#ifdef _WIN32
    if (rs_get_login_status(rshd_, &status) != kSdkSucc) {
        return false;
    }
#else
    service_->robotServiceGetConnectStatus(status);
#endif
    return status;
}

bool AuboJointController::isSimulationMode() const {
    if (!connected_) {
        return false;
    }
    aubo_robot_namespace::RobotWorkMode mode{};
#ifdef _WIN32
    const int ret = rs_get_work_mode(rshd_, &mode);
#else
    const int ret = service_->robotServiceGetRobotWorkMode(mode);
#endif
    return ret == kSdkSucc && mode == aubo_robot_namespace::RobotModeSimulator;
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
    if (!std::isfinite(payload_kg) || payload_kg < 0.0 || payload_kg > spec_.max_payload_kg + 1e-9) {
        std::cerr << "[Controller] Invalid payload " << payload_kg
                  << " kg for " << spec_.name
                  << " (allowed 0.." << spec_.max_payload_kg << " kg)\n";
        return false;
    }
    if (!std::isfinite(max_vel) || !std::isfinite(max_acc) || max_vel <= 0.0 || max_acc <= 0.0) {
        std::cerr << "[Controller] Velocity and acceleration must be finite and positive\n";
        return false;
    }
    for (int i = 0; i < kArmDof; ++i) {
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

    const aubo_robot_namespace::RobotWorkMode mode =
        real_robot ? aubo_robot_namespace::RobotModeReal
                   : aubo_robot_namespace::RobotModeSimulator;
#ifdef _WIN32
    int ret = rs_set_work_mode(rshd_, mode);
#else
    int ret = service_->robotServiceSetRobotWorkMode(mode);
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] set work mode failed: " << ret << "\n";
        return false;
    }

    if (real_robot) {
        aubo_robot_namespace::ToolDynamicsParam tool_dyn;
        std::memset(&tool_dyn, 0, sizeof(tool_dyn));
        tool_dyn.payload = payload_kg;

        aubo_robot_namespace::RobotDiagnosis diag{};
        const bool diag_ok = getDiagnosisInfo(diag);
        if (diag_ok && diag.armPowerStatus && !diag.brakeStuats) {
            std::cout << "[Controller] Robot already powered on with brakes released; skipping robot startup.\n";
#ifdef _WIN32
            const int dyn_ret = rs_set_tool_dynamics_param(rshd_, &tool_dyn);
#else
            const int dyn_ret = service_->robotServiceSetToolDynamicsParam(tool_dyn);
#endif
            if (dyn_ret != kSdkSucc) {
                std::cerr << "[Controller] Warning: set tool dynamics param failed: " << dyn_ret << "\n";
                if (payload_kg > 1e-6) {
                    return false;
                }
            }
#ifdef _WIN32
            const int col_ret = rs_set_collision_class(rshd_, collision_class);
#else
            const int col_ret = service_->robotServiceSetRobotCollisionClass(collision_class);
#endif
            if (col_ret != kSdkSucc) {
                std::cerr << "[Controller] Warning: set collision class failed: " << col_ret << "\n";
            }
            started_up_ = true;
        } else {
            aubo_robot_namespace::ROBOT_SERVICE_STATE state =
                aubo_robot_namespace::ROBOT_SERVICE_CLOSED;
#ifdef _WIN32
            ret = rs_robot_startup(rshd_, &tool_dyn, collision_class, true, true, 1000, &state);
#else
            ret = service_->rootServiceRobotStartup(
                tool_dyn, collision_class, true, true, 1000, state);
#endif
            if (ret != kSdkSucc || state != aubo_robot_namespace::ROBOT_SERVICE_WORKING) {
                std::cerr << "[Controller] robot startup failed: ret=" << ret
                          << ", state=" << static_cast<int>(state) << "\n";
                return false;
            }
            started_up_ = true;
        }
    }

#ifdef _WIN32
    ret = rs_init_global_move_profile(rshd_);
#else
    ret = service_->robotServiceInitGlobalMoveProfile();
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] init global move profile failed: " << ret << "\n";
        return false;
    }

    aubo_robot_namespace::JointVelcAccParam vel_param;
    aubo_robot_namespace::JointVelcAccParam acc_param;
    for (int i = 0; i < kArmDof; ++i) {
        vel_param.jointPara[i] = max_vel;
        acc_param.jointPara[i] = max_acc;
    }

#ifdef _WIN32
    ret = rs_set_global_joint_maxvelc(rshd_, &vel_param);
#else
    ret = service_->robotServiceSetGlobalMoveJointMaxVelc(vel_param);
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] set global joint maxvelc failed: " << ret << "\n";
        return false;
    }

#ifdef _WIN32
    ret = rs_set_global_joint_maxacc(rshd_, &acc_param);
#else
    ret = service_->robotServiceSetGlobalMoveJointMaxAcc(acc_param);
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] set global joint maxacc failed: " << ret << "\n";
        return false;
    }

    return true;
}

bool AuboJointController::shutdown() {
    if (!has_context_ || !started_up_) {
        return true;
    }
#ifdef _WIN32
    const int ret = rs_robot_shutdown(rshd_);
#else
    const int ret = service_->robotServiceRobotShutdown();
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] robot shutdown failed: " << ret << "\n";
        return false;
    }
    started_up_ = false;
    return true;
}

bool AuboJointController::getCurrentJoints(
    aubo_local::JointArray& q_out,
    aubo_local::Pose* pose_out) {
    if (!connected_) {
        std::cerr << "[Controller] getCurrentJoints: not connected\n";
        return false;
    }
    aubo_robot_namespace::wayPoint_S wp;
    std::memset(&wp, 0, sizeof(wp));
#ifdef _WIN32
    const int ret = rs_get_current_waypoint(rshd_, &wp);
#else
    const int ret = service_->robotServiceGetCurrentWaypointInfo(wp);
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] get current waypoint failed: " << ret << "\n";
        return false;
    }
    aubo_local::JointArray measured_joints{};
    for (int i = 0; i < kArmDof; ++i) {
        if (!std::isfinite(wp.jointpos[i])) {
            std::cerr << "[Controller] Invalid measured joint J" << i + 1 << '\n';
            return false;
        }
        measured_joints[i] = wp.jointpos[i];
    }
    if (pose_out != nullptr) {
        aubo_local::Pose measured_pose{
            {wp.cartPos.position.x, wp.cartPos.position.y, wp.cartPos.position.z},
            {wp.orientation.w, wp.orientation.x, wp.orientation.y, wp.orientation.z},
        };
        if (!aubo_local::isValidPose(measured_pose)) {
            std::cerr << "[Controller] Invalid measured waypoint pose\n";
            return false;
        }
        measured_pose.ori = aubo_local::quatNormalize(measured_pose.ori);
        *pose_out = measured_pose;
    }
    q_out = measured_joints;
    return true;
}

bool AuboJointController::moveJoint(const aubo_local::JointArray& target_q, bool blocking) {
    if (!connected_) {
        std::cerr << "[Controller] moveJoint: not connected\n";
        return false;
    }
    for (int i = 0; i < kArmDof; ++i) {
        if (!std::isfinite(target_q[i]) ||
            (std::isfinite(spec_.joint_limits.min_rad[i]) &&
             target_q[i] < spec_.joint_limits.min_rad[i] - 1e-9) ||
            (std::isfinite(spec_.joint_limits.max_rad[i]) &&
             target_q[i] > spec_.joint_limits.max_rad[i] + 1e-9)) {
            std::cerr << "[Controller] Joint " << (i + 1) << " out of " << spec_.name
                      << " limits: " << aubo_local::radToDeg(target_q[i]) << " deg\n";
            return false;
        }
    }

    double q_buf[kArmDof];
    for (int i = 0; i < kArmDof; ++i) {
        q_buf[i] = target_q[i];
    }
#ifdef _WIN32
    const int ret = rs_move_joint(rshd_, q_buf, blocking);
#else
    const int ret = service_->robotServiceJointMove(q_buf, blocking);
#endif
    if (ret != kSdkSucc) {
        std::cerr << "[Controller] move_joint failed: " << ret << "\n";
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
    double q_buf[kArmDof];
    for (int i = 0; i < kArmDof; ++i) {
        q_buf[i] = q[i];
    }
    aubo_robot_namespace::wayPoint_S wp;
    std::memset(&wp, 0, sizeof(wp));
#ifdef _WIN32
    if (rs_forward_kin(rshd_, q_buf, &wp) != kSdkSucc) {
        return false;
    }
#else
    if (service_->robotServiceRobotFk(q_buf, kArmDof, wp) != kSdkSucc) {
        return false;
    }
#endif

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

bool AuboJointController::sdkInverseKinClosedForm(
    const aubo_local::Pose& target_pose,
    std::vector<aubo_local::JointArray>& solutions_out,
    int* err_code_out) const {
    solutions_out.clear();
    if (!has_context_) {
        if (err_code_out != nullptr) {
            *err_code_out = -1;
        }
        return false;
    }

    aubo_robot_namespace::Pos sdk_pos{target_pose.pos.x, target_pose.pos.y, target_pose.pos.z};
    aubo_robot_namespace::Ori sdk_ori{
        target_pose.ori.w, target_pose.ori.x, target_pose.ori.y, target_pose.ori.z};

#ifdef _WIN32
    ik_solutions sdk_sols;
    std::memset(&sdk_sols, 0, sizeof(sdk_sols));
    const int ret = rs_inverse_kin_closed_form(rshd_, &sdk_pos, &sdk_ori, &sdk_sols);
    if (err_code_out != nullptr) {
        *err_code_out = ret;
    }
    if (ret != kSdkSucc) {
        return false;
    }
    solutions_out.reserve(static_cast<size_t>(sdk_sols.solution_count));
    for (int s = 0; s < sdk_sols.solution_count; ++s) {
        aubo_local::JointArray q{};
        for (int j = 0; j < kArmDof; ++j) {
            q[j] = sdk_sols.waypoint[s].jointpos[j];
        }
        solutions_out.push_back(q);
    }
    return true;
#else
    std::vector<aubo_robot_namespace::wayPoint_S> wps;
    const int ret = service_->robotServiceRobotIk(sdk_pos, sdk_ori, wps);
    if (err_code_out != nullptr) {
        *err_code_out = ret;
    }
    if (ret != kSdkSucc) {
        return false;
    }
    solutions_out.reserve(wps.size());
    for (const auto& wp : wps) {
        aubo_local::JointArray q{};
        for (int j = 0; j < kArmDof; ++j) {
            q[j] = wp.jointpos[j];
        }
        solutions_out.push_back(q);
    }
    return true;
#endif
}

bool AuboJointController::setRobotEventCallback(RobotEventCallback cb, void* arg) {
    if (!has_context_) {
        return false;
    }
#ifdef _WIN32
    return rs_setcallback_robot_event(rshd_, cb, arg) == kSdkSucc;
#else
    return service_->robotServiceRegisterRobotEventInfoCallback(cb, arg) == kSdkSucc;
#endif
}

bool AuboJointController::setWaypointCallback(RealTimeRoadPointCallback cb, void* arg) {
    if (!connected_) {
        return false;
    }
#ifdef _WIN32
    return rs_setcallback_realtime_roadpoint(rshd_, cb, arg) == kSdkSucc;
#else
    return service_->robotServiceRegisterRealTimeRoadPointCallback(cb, arg) == kSdkSucc;
#endif
}

bool AuboJointController::setWaypointPush(bool enabled) {
    if (!connected_) {
        return false;
    }
#ifdef _WIN32
    return rs_enable_push_realtime_roadpoint(rshd_, enabled) == kSdkSucc;
#else
    return service_->robotServiceSetRealTimeRoadPointPush(enabled) == kSdkSucc;
#endif
}

bool AuboJointController::getRobotSafetyConfig(
    aubo_robot_namespace::RobotSafetyConfig& cfg) const {
    if (!has_context_) {
        return false;
    }
    std::memset(&cfg, 0, sizeof(cfg));
#ifdef _WIN32
    return rs_get_robot_safety_config(rshd_, &cfg) == kSdkSucc;
#else
    return service_->robotServiceGetRobotSafetyConfig(cfg) == kSdkSucc;
#endif
}

bool AuboJointController::enterReduceMode() {
    if (!has_context_) {
        return false;
    }
#ifdef _WIN32
    return rs_enter_reduce_mode(rshd_);
#else
    return service_->robotServiceEnterRobotReduceMode();
#endif
}

bool AuboJointController::exitReduceMode() {
    if (!has_context_) {
        return false;
    }
#ifdef _WIN32
    return rs_exit_reduce_mode(rshd_);
#else
    return service_->robotServiceExitRobotReduceMode();
#endif
}

bool AuboJointController::enterTcp2CanbusMode(int* err_code_out) {
    if (!has_context_) {
        if (err_code_out != nullptr) {
            *err_code_out = -1;
        }
        return false;
    }
#ifdef _WIN32
    const int ret = rs_enter_tcp2canbus_mode(rshd_);
#else
    const int ret = service_->robotServiceEnterTcp2CanbusMode();
#endif
    if (err_code_out != nullptr) {
        *err_code_out = ret;
    }
    return ret == kSdkSucc;
}

bool AuboJointController::leaveTcp2CanbusMode() {
    if (!has_context_) {
        return false;
    }
#ifdef _WIN32
    return rs_leave_tcp2canbus_mode(rshd_) == kSdkSucc;
#else
    return service_->robotServiceLeaveTcp2CanbusMode() == kSdkSucc;
#endif
}

bool AuboJointController::setWaypointToCanbus(
    const aubo_local::JointArray& q,
    int* err_code_out) {
    if (!has_context_) {
        if (err_code_out != nullptr) {
            *err_code_out = -1;
        }
        return false;
    }
    double q_buf[kArmDof];
    for (int i = 0; i < kArmDof; ++i) {
        q_buf[i] = q[i];
    }
#ifdef _WIN32
    const int ret = rs_set_waypoint_to_canbus(rshd_, q_buf);
#else
    const int ret = service_->robotServiceSetRobotPosData2Canbus(q_buf);
#endif
    if (err_code_out != nullptr) {
        *err_code_out = ret;
    }
    return ret == kSdkSucc;
}

bool AuboJointController::getRobotSafetyStatus(
    aubo_robot_namespace::OrpeSafetyStatus& status) const {
    if (!has_context_) {
        return false;
    }
    std::memset(&status, 0, sizeof(status));
#ifdef _WIN32
    return rs_get_robot_safety_status(rshd_, &status) == kSdkSucc;
#else
    return service_->robotServiceGetOrpeSafetyStatus(status) == kSdkSucc;
#endif
}

bool AuboJointController::getDiagnosisInfo(
    aubo_robot_namespace::RobotDiagnosis& diag) const {
    if (!has_context_) {
        return false;
    }
    std::memset(&diag, 0, sizeof(diag));
#ifdef _WIN32
    return rs_get_diagnosis_info(rshd_, &diag) == kSdkSucc;
#else
    return service_->robotServiceGetRobotDiagnosisInfo(diag) == kSdkSucc;
#endif
}
