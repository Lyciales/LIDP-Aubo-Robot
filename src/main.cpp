#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "aubo_ik.hpp"
#include "joint_controller.hpp"
#include "motion_execution.hpp"
#include "safety_guard.hpp"
#include "sim_src/scenarios.hpp"
#include "tcp2can_streamer.hpp"
#include "trajectory_gen.hpp"

namespace {

bool parseModel(const std::string& s, aubo_local::RobotModel& out) {
    if (s == "i10" || s == "I10" || s == "aubo_i10") {
        out = aubo_local::RobotModel::AUBO_I10;
        return true;
    }
    if (s == "i10s" || s == "I10S" || s == "aubo_i10s") {
        out = aubo_local::RobotModel::AUBO_I10S;
        return true;
    }
    if (s == "i5" || s == "I5" || s == "aubo_i5") {
        out = aubo_local::RobotModel::AUBO_I5;
        return true;
    }
    return false;
}

bool parsePositiveDouble(const std::string& s, double& out) {
    if (s.empty()) {
        return false;
    }
    char* end = nullptr;
    const double val = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !std::isfinite(val) || val <= 0.0) {
        return false;
    }
    out = val;
    return true;
}

void printRobotSpec(const aubo_local::RobotSpec& spec) {
    std::cout << "=== Robot Profile: " << spec.name << " (SDK type=" << static_cast<int>(spec.model)
              << ") ===\n"
              << std::fixed << std::setprecision(4)
              << "  DH (m):      d1=" << spec.dh.d1 << ", a2=" << spec.dh.a2
              << ", a3=" << spec.dh.a3 << ", d4=" << spec.dh.d4
              << ", d5=" << spec.dh.d5 << ", d6=" << spec.dh.d6 << "\n"
              << std::setprecision(3)
              << "  Reach/Load:  reach=" << spec.reach_m << " m, max_payload="
              << std::setprecision(1) << spec.max_payload_kg << " kg\n"
              << "  Joint range: J1,J6=unbounded (HW/controller limits), J2..J5=["
              << std::setprecision(1)
              << aubo_local::radToDeg(spec.joint_limits.min_rad[1]) << ", +"
              << aubo_local::radToDeg(spec.joint_limits.max_rad[1]) << "] deg\n"
              << "  Max vel (deg/s): [";
    for (int i = 0; i < 6; ++i) {
        std::cout << std::setprecision(1) << aubo_local::radToDeg(spec.max_joint_vel_rad_s[i])
                  << (i < 5 ? ", " : "");
    }
    std::cout << "]  | Max acc: " << std::setprecision(1)
              << aubo_local::radToDeg(spec.max_joint_acc_rad_s2[0]) << " deg/s^2"
              << " | Max TCP: " << spec.max_tcp_vel_m_s << " m/s\n\n";
}

void printJoints(const char* label, const aubo_local::JointArray& q) {
    std::cout << label << " rad=[";
    for (int i = 0; i < 6; ++i) {
        std::cout << std::fixed << std::setprecision(5) << q[i] << (i < 5 ? ", " : "");
    }
    std::cout << "]  deg=[";
    for (int i = 0; i < 6; ++i) {
        std::cout << std::fixed << std::setprecision(2) << aubo_local::radToDeg(q[i])
                  << (i < 5 ? ", " : "");
    }
    std::cout << "]\n";
}

void printPose(const char* label, const aubo_local::Pose& p) {
    std::cout << label << std::fixed << std::setprecision(5)
              << " pos=(" << p.pos.x << ", " << p.pos.y << ", " << p.pos.z << ")"
              << " ori=(" << p.ori.w << ", " << p.ori.x << ", " << p.ori.y << ", " << p.ori.z
              << ")\n";
}

double maxJointJumpDeg(const aubo_local::JointArray& q_a, const aubo_local::JointArray& q_b) {
    double max_deg = 0.0;
    for (int i = 0; i < 6; ++i) {
        max_deg = std::max(max_deg, std::fabs(aubo_local::radToDeg(q_a[i] - q_b[i])));
    }
    return max_deg;
}

int runOfflineVerification(AuboJointController& ctrl, double floor_z, double jerk_limit) {
    const aubo_local::RobotSpec& spec = ctrl.spec();
    if (!ctrl.setSdkOfflineModel(spec.model)) {
        std::cerr << "Failed to switch SDK offline model to " << spec.name << "\n";
        return 1;
    }

    std::cout << "=== [1/4] Offline Verification: PC-side FK/IK vs SDK (" << spec.name
              << ", 200 random poses) ===\n";
    std::mt19937_64 rng(20261202ULL);
    std::uniform_real_distribution<double> dist(
        aubo_local::degToRad(-170.0),
        aubo_local::degToRad(170.0));

    constexpr int kNumPoses = 200;
    int fk_passed = 0;
    int ik_matched_orig = 0;
    int best_ik_passed = 0;
    double max_fk_pos_err = 0.0;
    double max_fk_rot_err = 0.0;
    double max_ik_pos_err = 0.0;
    double max_ik_rot_err = 0.0;
    double total_ik_us = 0.0;

    for (int iter = 0; iter < kNumPoses; ++iter) {
        aubo_local::JointArray q_orig{};
        if (iter > 0) {
            for (int j = 0; j < 6; ++j) {
                q_orig[j] = dist(rng);
            }
        }

        double fk_pe = 0.0;
        double fk_re = 0.0;
        if (ctrl.verifyWithSdkFK(q_orig, fk_pe, fk_re)) {
            max_fk_pos_err = std::max(max_fk_pos_err, fk_pe);
            max_fk_rot_err = std::max(max_fk_rot_err, fk_re);
            if (fk_pe < 1e-9 && fk_re < 1e-9) {
                ++fk_passed;
            }
        }

        const aubo_local::Pose target = aubo_local::forwardKinematics(q_orig, spec.dh);
        const std::vector<aubo_local::JointArray> all_sols =
            aubo_local::inverseKinematicsAll(target, spec.dh, q_orig[5]);
        const aubo_local::Mat4 T_target = aubo_local::poseToMat4(target);

        bool matched = false;
        for (const aubo_local::JointArray& sol : all_sols) {
            const aubo_local::Mat4 T_chk = aubo_local::forwardKinematicsMat(sol, spec.dh);
            const double pe = aubo_local::positionError(
                {T_chk[0][3], T_chk[1][3], T_chk[2][3]},
                target.pos);
            const double re = aubo_local::rotationMatrixError(T_chk, T_target);
            max_ik_pos_err = std::max(max_ik_pos_err, pe);
            max_ik_rot_err = std::max(max_ik_rot_err, re);

            bool same_pose = true;
            for (int j = 0; j < 6; ++j) {
                if (std::fabs(aubo_local::wrapAngle(sol[j] - q_orig[j])) >= 1e-6) {
                    same_pose = false;
                    break;
                }
            }
            if (same_pose) {
                matched = true;
            }
        }
        if (matched) {
            ++ik_matched_orig;
        }

        aubo_local::JointArray q_near = q_orig;
        q_near[0] = aubo_local::wrapAngle(q_near[0] + 0.05);
        q_near[2] = aubo_local::wrapAngle(q_near[2] - 0.04);
        const aubo_local::IkResult best = aubo_local::solveBestIK(target, q_near, spec);
        total_ik_us += best.solve_time_us;
        if (best.ok && best.pos_err < 1e-9 && best.rot_err < 1e-9) {
            ++best_ik_passed;
        }
    }

    std::cout << std::scientific << std::setprecision(3)
              << "  FK vs SDK rs_forward_kin: " << fk_passed << "/" << kNumPoses
              << " passed (max_pos_err=" << max_fk_pos_err
              << " m, max_rot_err=" << max_fk_rot_err << ")\n"
              << "  IK all-branch match:      " << ik_matched_orig << "/" << kNumPoses
              << " matched (max_pos_err=" << max_ik_pos_err
              << " m, max_rot_err=" << max_ik_rot_err << ")\n"
              << "  solveBestIK() passed:     " << best_ik_passed << "/" << kNumPoses
              << " (avg solve time=" << std::fixed << std::setprecision(2)
              << (total_ik_us / kNumPoses) << " us)\n\n";

    std::cout << "=== [2/4] Side-by-side Check vs SDK closed-form IK ===\n";
    const aubo_local::JointArray q_sample = {0.3, -0.4, 0.8, 0.2, -0.5, 0.7};
    const aubo_local::Pose p_sample = aubo_local::forwardKinematics(q_sample, spec.dh);
    const std::vector<aubo_local::JointArray> local_sols =
        aubo_local::inverseKinematicsAll(p_sample, spec.dh);

    std::vector<aubo_local::JointArray> sdk_sols;
    int ret_cf = 0;
    const bool sdk_ik_ok = ctrl.sdkInverseKinClosedForm(p_sample, sdk_sols, &ret_cf);

    std::cout << "  Local IK branches: " << local_sols.size()
              << " | SDK closed-form IK ret=" << ret_cf
              << ", branches=" << sdk_sols.size() << "\n";
    bool cf_ok = (sdk_ik_ok && !sdk_sols.empty());
    for (size_t s = 0; s < sdk_sols.size(); ++s) {
        double min_branch_diff = 1e9;
        for (const aubo_local::JointArray& lq : local_sols) {
            double d = 0.0;
            for (int j = 0; j < 6; ++j) {
                d = std::max(
                    d,
                    std::fabs(aubo_local::wrapAngle(lq[j] - sdk_sols[s][j])));
            }
            min_branch_diff = std::min(min_branch_diff, d);
        }
        if (min_branch_diff >= 1e-9) {
            cf_ok = false;
        }
        std::cout << "  SDK branch[" << s << "] max_joint_diff vs PC-IK = "
                  << std::scientific << std::setprecision(2) << min_branch_diff << " rad\n";
    }
    std::cout << "\n";

    std::cout << "=== [3/4] 3-Waypoint Cartesian -> PC IK -> rs_move_joint Simulation ("
              << spec.name << ") ===\n";
    aubo_local::JointArray q_start{};
    {
        const aubo_safety::PcSafetyGuard init_guard(spec);
        if (!aubo_sim::selectSafePoseAnchor(
                aubo_sim::defaultTestInitPose(), aubo_local::JointArray{}, spec, init_guard, q_start)) {
            std::cerr << "Failed to solve safe anchor for test init pose (" << spec.name << ")\n";
            return 1;
        }
    }
    aubo_local::JointArray q_prev = q_start;
    const aubo_local::Pose p_start = aubo_local::forwardKinematics(q_prev, spec.dh);
    printJoints("  Start q0:", q_prev);
    printPose("  Start p0:", p_start);

    const std::array<aubo_local::Vec3, 3> offsets = {{
        {0.10, 0.00, 0.00},
        {0.10, 0.10, -0.06},
        {0.00, 0.10, 0.05},
    }};

    bool sim_ok = true;
    aubo_local::JointArray q_wp2 = q_start;
    for (size_t idx = 0; idx < offsets.size(); ++idx) {
        aubo_local::Pose wp_target = p_start;
        wp_target.pos.x += offsets[idx].x;
        wp_target.pos.y += offsets[idx].y;
        wp_target.pos.z += offsets[idx].z;

        const aubo_local::IkResult ik = aubo_local::solveBestIK(wp_target, q_prev, spec);
        std::cout << "  Waypoint " << (idx + 1) << " (dx=" << std::fixed << std::setprecision(2)
                  << offsets[idx].x << ", dy=" << offsets[idx].y << ", dz=" << offsets[idx].z
                  << "): ok=" << (ik.ok ? "true" : "false")
                  << ", branches=" << ik.valid_branch_count
                  << ", time=" << ik.solve_time_us << " us"
                  << ", pos_err=" << std::scientific << std::setprecision(2) << ik.pos_err << " m\n";
        if (!ik.ok || ik.pos_err >= 1e-9 || ik.rot_err >= 1e-9) {
            sim_ok = false;
            break;
        }
        printJoints("    -> rs_move_joint target:", ik.joints);
        if (idx == 1) {
            q_wp2 = ik.joints;
        }
        q_prev = ik.joints;
    }
    std::cout << "\n";

    // [4/4] TCP2CANBUS 200 Hz S-Curve, PC Safety Guard & Halt-Latch Tests
    std::cout << "=== [4/4] TCP2CANBUS 200Hz S-Curve, Safety Guard & Halt-Latch Tests ("
              << spec.name << ") ===\n";

    aubo_safety::PcSafetyGuard guard(spec);
    aubo_safety::WorkspaceBounds wb = guard.workspace();
    wb.min_z = floor_z;
    guard.setWorkspace(wb);

    const aubo_traj::MotionLimits lim =
        aubo_traj::makeMotionLimits(spec, 0.5, 0.8, jerk_limit, 0.005);

    aubo_traj::TrajectoryMetrics metrics{};
    const std::vector<aubo_local::JointArray> traj =
        aubo_traj::generateSCurveTrajectory(q_start, q_wp2, lim, &metrics);

    double goal_err = 0.0;
    if (!traj.empty()) {
        for (int j = 0; j < 6; ++j) {
            goal_err = std::max(goal_err, std::fabs(traj.back()[j] - q_wp2[j]));
        }
    }

    aubo_stream::Tcp2CanStreamer streamer;
    aubo_stream::StreamConfig scfg;
    scfg.dry_run = true;
    scfg.dt = lim.dt;
    aubo_stream::StreamReport srep;
    const bool dry_stream_ok = streamer.streamTrajectory(ctrl, traj, guard, lim, scfg, srep);

    const bool traj_ok = !traj.empty() &&
                         (metrics.peak_vel <= 0.5 + 1e-4) &&
                         (metrics.peak_acc <= 0.8 + 1e-2) &&
                         (metrics.max_step_ratio <= 1.0 + 1e-9) &&
                         (goal_err < 1e-9) &&
                         dry_stream_ok;

    std::cout << std::fixed << std::setprecision(3)
              << "  S-curve 200Hz points=" << metrics.num_points
              << ", dur=" << metrics.duration_s << " s"
              << ", peak_vel=" << metrics.peak_vel << " rad/s"
              << ", peak_acc=" << metrics.peak_acc << " rad/s^2"
              << ", peak_jerk=" << metrics.peak_jerk << " rad/s^3"
              << ", max_step_ratio=" << metrics.max_step_ratio
              << ", dry_stream=" << (dry_stream_ok ? "PASS" : "FAIL") << "\n";
    if (!dry_stream_ok) {
        std::cout << "    Dry stream fail reason: " << srep.halt_reason << "\n";
    }

    // Negative safety tests & continuous J1/J6 wide-angle continuity check
    aubo_local::JointArray q_over_limit = q_start;
    q_over_limit[1] = spec.joint_limits.max_rad[1] + aubo_local::degToRad(1.0);
    const auto r_jlim = guard.checkJoints(q_over_limit);

    aubo_local::JointArray q_wide = q_start;
    q_wide[0] -= 2.0 * aubo_local::kPi;
    q_wide[5] += 2.0 * aubo_local::kPi;
    const auto r_wide = guard.checkJoints(q_wide);
    aubo_local::Pose wide_target = aubo_local::forwardKinematics(q_wide, spec.dh);
    wide_target.pos.z += 0.03;
    const auto ik_wide = aubo_local::solveBestIK(wide_target, q_wide, spec);
    const bool wide_ok = r_wide.ok && ik_wide.ok && (ik_wide.pos_err < 1e-5) &&
                         (maxJointJumpDeg(q_wide, ik_wide.joints) < 15.0);

    aubo_local::JointArray q_floor = q_start;
    q_floor[1] = aubo_local::degToRad(120.0);
    q_floor[2] = aubo_local::degToRad(-20.0);
    const auto r_floor = guard.checkJoints(q_floor);

    // Folded elbow (segment 1 vs segment 3/4/5) triggers capsule self-collision while above floor & base
    aubo_local::JointArray q_self_col = {
        0.0,
        aubo_local::degToRad(-10.0),
        aubo_local::degToRad(174.0),
        aubo_local::degToRad(-90.0),
        aubo_local::degToRad(90.0),
        0.0,
    };
    const auto r_self = guard.checkJoints(q_self_col);
    const bool self_col_matched =
        (!r_self.ok) && (r_self.reason.find("Self-collision") != std::string::npos);

    aubo_local::JointArray q_overspeed = q_start;
    q_overspeed[0] += 0.05;  // 10 rad/s over 5 ms (> 0.5 rad/s limit)
    const auto r_speed = guard.checkStep(q_start, q_overspeed, lim.dt, lim.max_vel);

    const bool neg_ok = (!r_jlim.ok) && wide_ok && (!r_floor.ok) && self_col_matched && (!r_speed.ok);
    std::cout << "  Safety rejections: jlimit_J2=" << (!r_jlim.ok ? "BLOCKED" : "MISS")
              << " | j1_j6_wide=" << (wide_ok ? "OK" : "FAIL")
              << " | floor=" << (!r_floor.ok ? "BLOCKED" : "MISS")
              << " | self_col=" << (self_col_matched ? "BLOCKED" : "MISS")
              << " | overspeed=" << (!r_speed.ok ? "BLOCKED" : "MISS") << "\n";
    if (!r_self.ok) {
        std::cout << "    Self-col reason: " << r_self.reason << "\n";
    }

    // Halt-latch & controller safety evaluator tests
    streamer.resetHalt();
    streamer.injectTestEvent(aubo_robot_namespace::RobotEvent_collision, 1);
    const bool halt_col_ok = streamer.isHaltRequested();

    streamer.resetHalt();
    streamer.injectTestEvent(aubo_robot_namespace::RobotEvent_MacDataInterruptWarning, 2);
    const bool halt_mac_ok = streamer.isHaltRequested();

    aubo_robot_namespace::OrpeSafetyStatus st_bad{};
    st_bad.reducedModeError = 1;
    const auto r_orpe = aubo_safety::checkOrpeSafetyStatus(st_bad);

    aubo_robot_namespace::RobotDiagnosis dg_emg{};
    dg_emg.softEmergency = true;
    const auto r_emg = aubo_safety::checkDiagnosis(dg_emg);

    aubo_robot_namespace::RobotDiagnosis dg_mac{};
    dg_mac.macDataInterruptWarning = 1;
    const auto r_dmac = aubo_safety::checkDiagnosis(dg_mac);

    const bool latch_ok = halt_col_ok && halt_mac_ok && (!r_orpe.ok) && (!r_emg.ok) && (!r_dmac.ok);
    std::cout << "  Halt-latch checks: event_col=" << (halt_col_ok ? "OK" : "FAIL")
              << " | event_mac=" << (halt_mac_ok ? "OK" : "FAIL")
              << " | reduced_err=" << (!r_orpe.ok ? "OK" : "FAIL")
              << " | soft_emg=" << (!r_emg.ok ? "OK" : "FAIL")
              << " | diag_mac=" << (!r_dmac.ok ? "OK" : "FAIL") << "\n";

    const bool all_ok = (fk_passed == kNumPoses) &&
                        (ik_matched_orig == kNumPoses) &&
                        (best_ik_passed == kNumPoses) &&
                        (max_fk_pos_err < 1e-9) &&
                        (max_fk_rot_err < 1e-9) &&
                        (max_ik_pos_err < 1e-9) &&
                        (max_ik_rot_err < 1e-9) &&
                        cf_ok &&
                        sim_ok &&
                        traj_ok &&
                        neg_ok &&
                        latch_ok;
    std::cout << "\nOFFLINE VERIFICATION: " << (all_ok ? "PASSED" : "FAILED") << "\n";
    return all_ok ? 0 : 1;
}

int runLiveController(
    AuboJointController& ctrl,
    AuboJointController* telemetry,
    AuboJointController* safety_monitor,
    const std::string& ip,
    int port,
    const std::string& username,
    const std::string& password,
    bool real_robot,
    bool require_simulator,
    bool execute_move,
    bool use_tcp2can,
    bool test_reduced,
    bool shutdown_on_exit,
    double vel,
    double acc,
    double jerk,
    double floor_z,
    double payload_kg,
    const std::string& log_path) {
    const aubo_local::RobotSpec& spec = ctrl.spec();
    std::cout << "=== Live Controller Mode (" << spec.name << " @ " << ip << ":" << port
              << ", mode=" << (real_robot ? "REAL" : "SIMULATOR")
              << ", transport=" << (use_tcp2can ? "TCP2CANBUS-200Hz" : "MOVE_JOINT")
              << ", action=" << (execute_move ? "MOVE" : "DRY-RUN") << ") ===\n";

    aubo_motion::RunOptions options;
    options.ip = ip;
    options.port = port;
    options.username = username;
    options.password = password;
    options.simulator_only = require_simulator;
    options.real_robot = real_robot;
    options.shutdown_on_exit = shutdown_on_exit;
    options.velocity = vel;
    options.acceleration = acc;
    options.jerk = jerk;
    options.payload_kg = payload_kg;
    options.log_path = log_path;
    options.log_name = use_tcp2can ? "tcp2can" : "move_joint";
    options.stream.dry_run = !execute_move;
    options.stream.enter_reduced_mode = test_reduced;

    aubo_motion::ControllerPosition position;
    if (!aubo_motion::readVerifiedControllerPosition(ctrl, options, position)) {
        return 1;
    }
    const auto& q_curr = position.joints;
    const auto& p_local = position.local;
    printJoints("Current joints:", q_curr);
    printPose("SDK current pose:  ", position.measured);
    printPose("PC-FK current pose:", p_local);
    std::cout << "FK discrepancy vs controller: " << std::scientific << std::setprecision(3)
              << aubo_local::positionError(p_local.pos, position.measured.pos) << " m\n";

    constexpr double kMaxZStepJointJumpDeg = 30.0;
    struct ZCandidate {
        double dz;
        const char* label;
    };
    const std::array<ZCandidate, 2> candidates = {{
        {+0.03, "Target pose (+30mm Z):"},
        {-0.03, "Target pose (-30mm Z):"},
    }};

    aubo_local::Pose target_pose = p_local;
    aubo_local::IkResult ik_res{};
    const char* target_label = candidates[0].label;
    double chosen_jump_deg = 0.0;
    bool candidate_ok = false;

    aubo_local::Pose last_pose = p_local;
    aubo_local::IkResult last_ik{};
    const char* last_label = candidates[0].label;
    double last_jump_deg = 0.0;
    bool last_floor_ok = false;

    for (const auto& cand : candidates) {
        aubo_local::Pose cand_pose = p_local;
        cand_pose.pos.z += cand.dz;
        const aubo_local::IkResult cand_ik = aubo_local::solveBestIK(cand_pose, q_curr, spec);
        const bool ik_valid = cand_ik.ok && cand_ik.pos_err <= 1e-5;
        const bool floor_valid = cand_pose.pos.z >= floor_z - 1e-9;
        const double jump_deg = ik_valid ? maxJointJumpDeg(q_curr, cand_ik.joints) : 0.0;

        last_pose = cand_pose;
        last_ik = cand_ik;
        last_label = cand.label;
        last_jump_deg = jump_deg;
        last_floor_ok = floor_valid;

        if (ik_valid && floor_valid && jump_deg <= kMaxZStepJointJumpDeg) {
            target_pose = cand_pose;
            ik_res = cand_ik;
            target_label = cand.label;
            chosen_jump_deg = jump_deg;
            candidate_ok = true;
            break;
        }
    }

    if (!candidate_ok) {
        printPose(last_label, last_pose);
        if (!last_ik.ok || last_ik.pos_err > 1e-5) {
            std::cerr << "[Controller] Local PC IK failed to find a valid solution for +30mm/-30mm Z (ok="
                      << last_ik.ok << ", pos_err=" << last_ik.pos_err << ")\n";
        } else if (!last_floor_ok) {
            std::cerr << "[SAFETY] Target Z=" << std::fixed << std::setprecision(4)
                      << last_pose.pos.z << " m violates floor_z=" << floor_z << " m\n";
        } else {
            std::cerr << "[SAFETY] Refusing ±30mm Z move due to large IK branch jump: max_joint_delta="
                      << std::fixed << std::setprecision(2) << last_jump_deg
                      << " deg (limit=" << kMaxZStepJointJumpDeg << " deg)\n";
        }
        return 1;
    }

    printPose(target_label, target_pose);
    std::cout << "Local PC IK solved in " << std::fixed << std::setprecision(2)
              << ik_res.solve_time_us << " us (pos_err=" << std::scientific
              << std::setprecision(2) << ik_res.pos_err << " m, max_joint_delta="
              << std::fixed << std::setprecision(2) << chosen_jump_deg << " deg)\n";
    printJoints("Target joint cmd:", ik_res.joints);

    if (use_tcp2can) {
        aubo_safety::PcSafetyGuard guard(spec);
        aubo_safety::WorkspaceBounds wb = guard.workspace();
        wb.min_z = floor_z;
        guard.setWorkspace(wb);

        const aubo_traj::MotionLimits lim =
            aubo_traj::makeMotionLimits(spec, vel, acc, jerk, 0.005);

        aubo_traj::TrajectoryMetrics m_out{};
        aubo_traj::TrajectoryMetrics m_back{};
        const auto traj_out = aubo_traj::generateSCurveTrajectory(q_curr, ik_res.joints, lim, &m_out);
        const auto traj_back = aubo_traj::generateSCurveTrajectory(ik_res.joints, q_curr, lim, &m_back);

        std::cout << std::fixed << std::setprecision(3)
                  << "Generated 200Hz S-curve out=" << m_out.num_points << " pts ("
                  << m_out.duration_s << " s), back=" << m_back.num_points << " pts ("
                  << m_back.duration_s << " s)\n";

        const std::vector<aubo_motion::MotionPhase> phases{{"Stream OUT", traj_out}, {"Stream BACK", traj_back}};
        const bool ok_all = aubo_motion::executeTcp2CanMotion(
            ctrl, phases, guard, lim, options, telemetry, safety_monitor);
        if (!execute_move && ok_all) {
            std::cout << "Dry-run complete (no tcp2canbus stream sent; pass --move to execute).\n";
        }
        return ok_all ? 0 : 1;
    }

    const bool log_enabled = !log_path.empty();
    std::vector<aubo_motion::PathLogSample> sent_logs;
    std::vector<aubo_motion::PathLogSample> recv_logs;
    const auto elapsed_s = [](std::chrono::steady_clock::time_point t0) {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    const auto capture_feedback = [&](std::chrono::steady_clock::time_point t0) {
        if (!log_enabled) {
            return;
        }
        aubo_local::JointArray q_fb{};
        aubo_local::Pose p_fb{};
        if (ctrl.getCurrentJoints(q_fb, &p_fb)) {
            recv_logs.push_back({elapsed_s(t0), p_fb, q_fb});
        }
    };

    if (execute_move) {
        if (!ctrl.startup(real_robot, vel, acc, payload_kg)) {
            return 1;
        }
        const auto t0 = std::chrono::steady_clock::now();
        if (log_enabled) {
            sent_logs.push_back({0.0, target_pose, ik_res.joints});
        }
        if (!ctrl.moveJoint(ik_res.joints)) {
            if (log_enabled) {
                capture_feedback(t0);
                aubo_motion::writePathLogs(log_path, "move_joint", sent_logs, recv_logs, true);
            }
            if (shutdown_on_exit) {
                ctrl.shutdown();
            }
            return 1;
        }
        capture_feedback(t0);

        const bool reached = !require_simulator || aubo_motion::verifyControllerPosition(ctrl, "JointMove target", ik_res.joints);
        std::cout << "Returning to initial pose via JointMove...\n";
        if (log_enabled) {
            sent_logs.push_back({elapsed_s(t0), p_local, q_curr});
        }
        const bool moved_back = ctrl.moveJoint(q_curr);
        capture_feedback(t0);
        bool ok_back = moved_back &&
                       (!require_simulator || aubo_motion::verifyControllerPosition(ctrl, "JointMove return", q_curr)) &&
                       reached;
        if (log_enabled) {
            ok_back = aubo_motion::writePathLogs(log_path, "move_joint", sent_logs, recv_logs, true) && ok_back;
        }
        if (shutdown_on_exit) {
            ok_back = ctrl.shutdown() && ok_back;
        }
        return ok_back ? 0 : 1;
    }

    bool dry_ok = true;
    if (log_enabled) {
        sent_logs.push_back({0.0, target_pose, ik_res.joints});
        dry_ok = aubo_motion::writePathLogs(log_path, "move_joint", sent_logs, recv_logs, false);
    }
    std::cout << "Dry-run complete (no rs_move_joint sent; pass --move to execute).\n";
    return dry_ok ? 0 : 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    aubo_motion::enableUtf8Console();
    aubo_local::RobotModel model = aubo_local::RobotModel::AUBO_I10;
    std::string scenario_name;
    std::string ip;
    int port = 8899;
    std::string username = "aubo";
    std::string password = "123456";
    bool offline = false;
    bool real_robot = false;
    bool require_simulator = false;
    bool execute_move = false;
    bool use_tcp2can = false;
    bool test_reduced = false;
    bool shutdown_on_exit = false;
    double vel = 0.5;
    double acc = 0.5;
    double jerk = 2.0;
    bool vel_set = false;
    bool acc_set = false;
    bool jerk_set = false;
    double floor_z = 0.05;
    double payload_kg = 0.0;
    double diameter_mm = 0.0;
    bool diameter_set = false;
    std::string log_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--model" && i + 1 < argc) {
            const std::string m = argv[++i];
            if (!parseModel(m, model)) {
                std::cerr << "Unknown --model '" << m << "'. Valid: i10, i10s, i5\n";
                return 1;
            }
        } else if (arg == "--scenario" && i + 1 < argc) {
            scenario_name = argv[++i];
        } else if (arg == "--offline") {
            offline = true;
        } else if (arg == "--ip" && i + 1 < argc) {
            ip = argv[++i];
        } else if (arg == "--port" && i + 1 < argc) {
            port = std::atoi(argv[++i]);
        } else if (arg == "--user" && i + 1 < argc) {
            username = argv[++i];
        } else if (arg == "--pass" && i + 1 < argc) {
            password = argv[++i];
        } else if (arg == "--real") {
            real_robot = true;
        } else if (arg == "--require-simulator") {
            require_simulator = true;
        } else if (arg == "--move") {
            execute_move = true;
        } else if (arg == "--tcp2can") {
            use_tcp2can = true;
        } else if (arg == "--test-reduced") {
            test_reduced = true;
        } else if (arg == "--shutdown") {
            shutdown_on_exit = true;
        } else if (arg == "--vel" && i + 1 < argc) {
            vel = std::atof(argv[++i]);
            vel_set = true;
        } else if (arg == "--acc" && i + 1 < argc) {
            acc = std::atof(argv[++i]);
            acc_set = true;
        } else if (arg == "--jerk" && i + 1 < argc) {
            jerk = std::atof(argv[++i]);
            jerk_set = true;
        } else if (arg == "--floor-z" && i + 1 < argc) {
            floor_z = std::atof(argv[++i]);
        } else if (arg == "--payload" && i + 1 < argc) {
            payload_kg = std::atof(argv[++i]);
        } else if (arg == "--diameter" && i + 1 < argc) {
            if (!parsePositiveDouble(argv[++i], diameter_mm)) {
                std::cerr << "--diameter requires a positive number in mm\n";
                return 1;
            }
            diameter_set = true;
        } else if (arg.rfind("--diameter=", 0) == 0) {
            if (!parsePositiveDouble(arg.substr(11), diameter_mm)) {
                std::cerr << "--diameter requires a positive number in mm\n";
                return 1;
            }
            diameter_set = true;
        } else if (arg == "--log-path") {
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                log_path = argv[++i];
            } else {
                log_path = "logs/";
            }
        } else if (arg.rfind("--log-path=", 0) == 0) {
            log_path = arg.substr(11);
            if (log_path.empty()) {
                log_path = "logs/";
            }
        } else if (arg == "--help" || arg == "-h") {
            const char* prog = (argc > 0 && argv[0] != nullptr) ? argv[0] : "aubo_demo";
            std::cout << "Usage:\n"
                      << "  " << prog << " [--model i10|i10s|i5] [--floor-z 0.05] [--jerk 2.0]\n"
                      << "      Run offline FK/IK, safety guard, and 200Hz S-curve verification\n"
                      << "  " << prog << " --ip <IP> [--port 8899] [--user aubo] [--pass 123456] [--model i10|i10s|i5]\n"
                      << "                [--tcp2can] [--test-reduced] [--real | --require-simulator] [--move] [--shutdown]\n"
                      << "                [--log-path [dir_or_prefix]] [--vel 0.5] [--acc 0.5] [--jerk 2.0] [--floor-z 0.05] [--payload 0.0]\n"
                      << "  " << prog << " --scenario <spiral|helical_rot|singular|figure8|linear_rpy|fault_checks>\n"
                      << "                [--offline | --ip <IP> [--port 8899] [--user aubo] [--pass 123456]]\n"
                      << "                [--model i10|i10s|i5] [--real | --require-simulator] [--move] [--shutdown]\n"
                      << "                [--diameter <mm>] [--log-path [dir_or_prefix]] [--test-reduced]\n"
                      << "                [--vel V] [--acc A] [--jerk J] [--floor-z 0.05] [--payload 0.0]\n"
                      << "      Note: positional scenario name is also accepted (e.g. " << prog << " spiral --offline)\n";
            return 0;
        } else if (arg[0] != '-') {
            aubo_sim::Scenario tmp_sc{};
            if (scenario_name.empty() && (arg == "fault_checks" || aubo_sim::parseScenario(arg, tmp_sc))) {
                scenario_name = arg;
            } else if (ip.empty()) {
                ip = arg;
            }
        } else {
            std::cerr << "Unknown or incomplete option: " << arg << '\n';
            return 1;
        }
    }

    if (require_simulator && (real_robot || ip.empty())) {
        std::cerr << "--require-simulator requires a controller IP and cannot be used with --real.\n";
        return 1;
    }
    if (offline && (!ip.empty() || execute_move || real_robot || require_simulator)) {
        std::cerr << "--offline cannot be combined with --ip, --move, --real, or --require-simulator.\n";
        return 1;
    }
    if (diameter_set && scenario_name.empty()) {
        std::cerr << "--diameter is only supported with --scenario spiral or --scenario helical_rot.\n";
        return 1;
    }

    const aubo_local::RobotSpec spec = aubo_local::robotSpec(model);
    printRobotSpec(spec);

    if (!scenario_name.empty()) {
        if (scenario_name == "fault_checks") {
            if (!ip.empty() || execute_move || real_robot || require_simulator) {
                std::cerr << "fault_checks always runs offline and cannot be combined with --ip, --move, --real, or --require-simulator.\n";
                return 1;
            }
            if (diameter_set) {
                std::cerr << "--diameter is only supported for spiral and helical_rot scenarios.\n";
                return 1;
            }
            const double scen_vel = vel_set ? vel : 0.35;
            const double scen_acc = acc_set ? acc : 0.60;
            const double scen_jerk = jerk_set ? jerk : 3.00;
            return aubo_sim::runFaultChecks(spec, scen_vel, scen_acc, scen_jerk);
        }

        aubo_sim::Scenario scenario{};
        if (!aubo_sim::parseScenario(scenario_name, scenario)) {
            std::cerr << "Unknown --scenario '" << scenario_name
                      << "'. Valid: spiral, helical_rot, singular, figure8, linear_rpy, fault_checks\n";
            return 1;
        }
        if (diameter_set &&
            scenario != aubo_sim::Scenario::spiral &&
            scenario != aubo_sim::Scenario::helical_rot) {
            std::cerr << "--diameter is only supported for spiral and helical_rot scenarios.\n";
            return 1;
        }
        if (execute_move && ip.empty()) {
            std::cerr << "--move requires --ip <IP>\n";
            return 1;
        }
        if (real_robot && ip.empty()) {
            std::cerr << "--real requires --ip <IP>\n";
            return 1;
        }

        const double scen_vel = vel_set ? vel : (real_robot ? 0.25 : 0.35);
        const double scen_acc = acc_set ? acc : (real_robot ? 0.50 : 0.60);
        const double scen_jerk = jerk_set ? jerk : (real_robot ? 2.00 : 3.00);
        const aubo_sim::ScenarioParams scen_params{diameter_mm};
        if (scenario == aubo_sim::Scenario::spiral || scenario == aubo_sim::Scenario::helical_rot) {
            const double eff_d =
                diameter_set ? diameter_mm : aubo_sim::defaultScenarioDiameterMm(scenario);
            std::cout << "Scenario parameter: diameter=" << std::fixed << std::setprecision(1)
                      << eff_d << " mm\n";
        }

        aubo_motion::RunOptions options;
        options.ip = ip;
        options.port = port;
        options.username = username;
        options.password = password;
        options.simulator_only = require_simulator;
        options.real_robot = real_robot;
        options.shutdown_on_exit = shutdown_on_exit;
        options.velocity = scen_vel;
        options.acceleration = scen_acc;
        options.jerk = scen_jerk;
        options.floor_z = floor_z;
        options.payload_kg = payload_kg;
        options.log_path = log_path;
        options.log_name = scenario_name;
        options.stream.dry_run = ip.empty() || !execute_move;
        options.stream.enter_reduced_mode = test_reduced;

        return aubo_motion::runPlannedMotion(
            scenario_name,
            spec,
            options,
            [scenario, scen_params](const auto& initial, const auto& s, const auto& limits) {
                return aubo_sim::planScenario(scenario, initial, s, limits, scen_params);
            });
    }

    AuboJointController ctrl;
    AuboJointController telemetry;
    AuboJointController safety_monitor;
    ctrl.setRobotSpec(spec);
    if (!ctrl.initialize()) {
        return 1;
    }

    int exit_code = 1;
    try {
        exit_code = ip.empty()
            ? runOfflineVerification(ctrl, floor_z, jerk)
            : runLiveController(
                  ctrl, &telemetry, &safety_monitor, ip, port, username, password, real_robot,
                  require_simulator, execute_move, use_tcp2can, test_reduced, shutdown_on_exit,
                  vel, acc, jerk, floor_z, payload_kg, log_path);
    } catch (const std::exception& e) {
        std::cerr << "Controller execution failed: " << e.what() << '\n';
    }
    if (!ip.empty() && shutdown_on_exit) {
        ctrl.shutdown();
    }
    return aubo_motion::finishControllerProcess(exit_code, !ip.empty());
}
