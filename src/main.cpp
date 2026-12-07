#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "aubo_ik.hpp"
#include "joint_controller.hpp"
#include "safety_guard.hpp"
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
              << "  Joint range: [" << std::setprecision(1)
              << aubo_local::radToDeg(spec.joint_limits.min_rad[0]) << ", +"
              << aubo_local::radToDeg(spec.joint_limits.max_rad[0]) << "] deg"
              << " (SDK IK safe cutoff; HW ±360 deg)\n"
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
    aubo_local::JointArray q_start = {
        aubo_local::degToRad(0.0),
        aubo_local::degToRad(-15.0),
        aubo_local::degToRad(90.0),
        aubo_local::degToRad(15.0),
        aubo_local::degToRad(90.0),
        aubo_local::degToRad(0.0),
    };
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

    // Negative safety tests
    aubo_local::JointArray q_over_limit = q_start;
    q_over_limit[0] = aubo_local::degToRad(176.0);
    const auto r_jlim = guard.checkJoints(q_over_limit);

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

    const bool neg_ok = (!r_jlim.ok) && (!r_floor.ok) && self_col_matched && (!r_speed.ok);
    std::cout << "  Safety rejections: jlimit=" << (!r_jlim.ok ? "BLOCKED" : "MISS")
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
    const std::string& ip,
    int port,
    const std::string& username,
    const std::string& password,
    bool real_robot,
    bool require_simulator,
    bool execute_move,
    bool use_tcp2can,
    bool test_reduced,
    double vel,
    double acc,
    double jerk,
    double floor_z,
    double payload_kg) {
    const aubo_local::RobotSpec& spec = ctrl.spec();
    std::cout << "=== Live Controller Mode (" << spec.name << " @ " << ip << ":" << port
              << ", mode=" << (real_robot ? "REAL" : "SIMULATOR")
              << ", transport=" << (use_tcp2can ? "TCP2CANBUS-200Hz" : "MOVE_JOINT")
              << ", action=" << (execute_move ? "MOVE" : "DRY-RUN") << ") ===\n";

    if (!ctrl.connect(ip, port, username, password)) {
        return 1;
    }
    std::cout << "Connected: " << (ctrl.isConnected() ? "true" : "false") << "\n";
    if (require_simulator) {
        if (!ctrl.isSimulationMode()) {
            std::cerr << "The controller did not confirm Simulation Robot mode.\n";
            return 1;
        }
        std::cout << "Controller work mode: Simulation Robot\n";
    }

    aubo_local::JointArray q_curr{};
    aubo_local::Pose p_sdk{};
    if (!ctrl.getCurrentJoints(q_curr, &p_sdk)) {
        return 1;
    }

    const aubo_local::Pose p_local = aubo_local::forwardKinematics(q_curr, spec.dh);
    const double fk_diff = aubo_local::positionError(p_local.pos, p_sdk.pos);
    printJoints("Current joints:", q_curr);
    printPose("SDK current pose:  ", p_sdk);
    printPose("PC-FK current pose:", p_local);
    std::cout << "FK discrepancy vs controller: " << std::scientific << std::setprecision(3)
              << fk_diff << " m\n";

    if (fk_diff > 1e-3) {
        std::cerr << "[SAFETY] PC-FK mismatch > 1 mm vs controller pose! "
                  << "Check robot model (--model i10 / i10s / i5) or calibrated DH parameters.\n";
        return 1;
    }

    aubo_local::Pose target_pose = p_local;
    target_pose.pos.z += 0.03;  // +30 mm Z offset
    auto ik_res = aubo_local::solveBestIK(target_pose, q_curr, spec);
    const char* target_label = "Target pose (+30mm Z):";
    if (require_simulator && (!ik_res.ok || ik_res.pos_err > 1e-5)) {
        // The simulator can boot at full extension, where +Z is out of reach.
        target_pose.pos.z = p_local.pos.z - 0.03;
        target_label = "Target pose (-30mm Z):";
        ik_res = aubo_local::solveBestIK(target_pose, q_curr, spec);
    }
    printPose(target_label, target_pose);
    if (!ik_res.ok || ik_res.pos_err > 1e-5) {
        std::cerr << "[Controller] Local PC IK failed to find a valid solution (ok="
                  << ik_res.ok << ", pos_err=" << ik_res.pos_err << ")\n";
        return 1;
    }
    std::cout << "Local PC IK solved in " << std::fixed << std::setprecision(2)
              << ik_res.solve_time_us << " us (pos_err=" << std::scientific
              << std::setprecision(2) << ik_res.pos_err << " m)\n";
    printJoints("Target joint cmd:", ik_res.joints);

    const auto verify_simulated_pose = [&ctrl](const char* phase, const aubo_local::Pose& expected) {
        aubo_local::JointArray measured_joints{};
        aubo_local::Pose measured_pose{};
        if (!ctrl.getCurrentJoints(measured_joints, &measured_pose)) {
            return false;
        }
        const double error = aubo_local::positionError(measured_pose.pos, expected.pos);
        std::cout << std::scientific << std::setprecision(3)
                  << "Controller measured simulated " << phase << " error: " << error << " m\n";
        return error <= 1e-3;
    };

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

        if (execute_move && !ctrl.startup(real_robot, vel, acc, payload_kg)) {
            return 1;
        }

        aubo_stream::Tcp2CanStreamer streamer;
        aubo_stream::StreamConfig scfg;
        scfg.dt = lim.dt;
        // AuboPE's virtual controller does not answer the hardware diagnosis RPC.
        scfg.poll_diagnosis = !require_simulator;
        scfg.dry_run = !execute_move;
        scfg.enter_reduced_mode = test_reduced;

        aubo_stream::StreamReport rep_out{};
        bool ok_all = streamer.streamTrajectory(ctrl, traj_out, guard, lim, scfg, rep_out);
        std::cout << "Stream OUT: ok=" << (ok_all ? "true" : "false")
                  << ", sent=" << rep_out.points_sent << "/" << rep_out.total_points
                  << ", avg_tick=" << rep_out.avg_tick_ms << " ms"
                  << ", max_tick=" << rep_out.max_tick_ms << " ms";
        if (scfg.poll_diagnosis) {
            std::cout << ", mac_buf=[" << rep_out.min_mac_buf << "," << rep_out.max_mac_buf << "]";
        }
        std::cout << "\n";
        if (!ok_all) {
            std::cerr << "Stream OUT halted: " << rep_out.halt_reason << "\n";
        }
        if (ok_all && execute_move && require_simulator) {
            ok_all = verify_simulated_pose("target", target_pose);
        }

        if (ok_all) {
            aubo_stream::StreamReport rep_back{};
            ok_all = streamer.streamTrajectory(ctrl, traj_back, guard, lim, scfg, rep_back);
            std::cout << std::fixed << std::setprecision(3)
                      << "Stream BACK: ok=" << (ok_all ? "true" : "false")
                      << ", sent=" << rep_back.points_sent << "/" << rep_back.total_points
                      << ", avg_tick=" << rep_back.avg_tick_ms << " ms"
                      << ", max_tick=" << rep_back.max_tick_ms << " ms\n";
            if (!ok_all) {
                std::cerr << "Stream BACK halted: " << rep_back.halt_reason << "\n";
            }
        }
        if (ok_all && execute_move && require_simulator) {
            ok_all = verify_simulated_pose("return", p_local);
        }

        if (execute_move) {
            ctrl.shutdown();
        } else {
            std::cout << "Dry-run complete (no tcp2canbus stream sent; pass --move to execute).\n";
        }
        return ok_all ? 0 : 1;
    }

    if (execute_move) {
        if (!ctrl.startup(real_robot, vel, acc, payload_kg)) {
            return 1;
        }
        if (!ctrl.moveJoint(ik_res.joints)) {
            ctrl.shutdown();
            return 1;
        }
    }

    bool ok_back = true;
    if (execute_move) {
        const bool reached = !require_simulator || verify_simulated_pose("target", target_pose);
        std::cout << "Returning to initial pose via JointMove...\n";
        ok_back = ctrl.moveJoint(q_curr) &&
                  (!require_simulator || verify_simulated_pose("return", p_local)) && reached;
        ctrl.shutdown();
    } else {
        std::cout << "Dry-run complete (no rs_move_joint sent; pass --move to execute).\n";
    }

    return ok_back ? 0 : 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    aubo_local::RobotModel model = aubo_local::RobotModel::AUBO_I10;
    std::string ip;
    int port = 8899;
    std::string username = "aubo";
    std::string password = "123456";
    bool real_robot = false;
    bool require_simulator = false;
    bool execute_move = false;
    bool use_tcp2can = false;
    bool test_reduced = false;
    double vel = 0.5;
    double acc = 0.5;
    double jerk = 2.0;
    double floor_z = 0.05;
    double payload_kg = 0.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--model" && i + 1 < argc) {
            const std::string m = argv[++i];
            if (!parseModel(m, model)) {
                std::cerr << "Unknown --model '" << m << "'. Valid: i10, i10s, i5\n";
                return 1;
            }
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
        } else if (arg == "--vel" && i + 1 < argc) {
            vel = std::atof(argv[++i]);
        } else if (arg == "--acc" && i + 1 < argc) {
            acc = std::atof(argv[++i]);
        } else if (arg == "--jerk" && i + 1 < argc) {
            jerk = std::atof(argv[++i]);
        } else if (arg == "--floor-z" && i + 1 < argc) {
            floor_z = std::atof(argv[++i]);
        } else if (arg == "--payload" && i + 1 < argc) {
            payload_kg = std::atof(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            const char* prog = (argc > 0 && argv[0] != nullptr) ? argv[0] : "aubo_demo";
            std::cout << "Usage:\n"
                      << "  " << prog << " [--model i10|i10s|i5] [--floor-z 0.05] [--jerk 2.0]\n"
                      << "      Run offline FK/IK, safety guard, and 200Hz S-curve verification\n"
                      << "  " << prog << " --ip <IP> [--port 8899] [--user aubo] [--pass 123456] [--model i10|i10s|i5]\n"
                      << "                [--tcp2can] [--test-reduced] [--real | --require-simulator] [--move]\n"
                      << "                [--vel 0.5] [--acc 0.5] [--jerk 2.0] [--floor-z 0.05] [--payload 0.0]\n";
            return 0;
        } else if (arg[0] != '-' && ip.empty()) {
            ip = arg;
        }
    }

    if (require_simulator && (real_robot || ip.empty())) {
        std::cerr << "--require-simulator requires a controller IP and cannot be used with --real.\n";
        return 1;
    }

    const aubo_local::RobotSpec spec = aubo_local::robotSpec(model);
    printRobotSpec(spec);

    AuboJointController ctrl;
    ctrl.setRobotSpec(spec);
    if (!ctrl.initialize()) {
        return 1;
    }

    const int exit_code =
        ip.empty()
            ? runOfflineVerification(ctrl, floor_z, jerk)
            : runLiveController(
                  ctrl, ip, port, username, password, real_robot, require_simulator, execute_move,
                  use_tcp2can, test_reduced, vel, acc, jerk, floor_z, payload_kg);

#ifndef _WIN32
    if (require_simulator) {
        // The Linux SDK's receive thread can access a closed socket during logout.
        std::cout.flush();
        std::cerr.flush();
        std::_Exit(exit_code);
    }
#endif
    ctrl.uninitialize();
    return exit_code;
}
