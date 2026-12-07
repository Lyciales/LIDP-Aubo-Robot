#include "scenarios.hpp"

#include "motion_execution.hpp"

#include <iostream>
#include <limits>
#include <string>
#include <string_view>

namespace {

using aubo_local::JointArray;
using aubo_sim::Scenario;

constexpr double kVelocity = 0.35;      // rad/s
constexpr double kAcceleration = 0.6;  // rad/s^2
constexpr double kJerk = 3.0;          // rad/s^3
constexpr char kOptions[] = R"(Cách dùng từ thư mục gốc của project
  ./simulation/run-sim [lệnh]
  ./simulation/run-sim {spiral|helical_rot|singular|figure8|linear_rpy} [--dry-run|--offline]
  ./build/aubo_sim options
  ./build/aubo_sim {spiral|helical_rot|singular|figure8|linear_rpy} {--offline|IP-controller [--dry-run]}
  ./build/aubo_sim fault_checks [--offline]

Lệnh có trong cả run-sim và aubo_sim
  options, --options, -h, --help   Hiển thị danh sách này.
  spiral                          Bám đường xoắn ốc trong mặt phẳng XY.
  helical_rot                     Bám đường xoắn theo trục Z và thay đổi roll, pitch, yaw.
  singular                        Kiểm tra IK tại điểm kỳ dị cổ tay J5 = 0°.
  figure8                         Bám một vòng hình số 8 trong mặt phẳng XY.
  linear_rpy                      Bám đường thẳng xiên và thay đổi roll, pitch, yaw.
  fault_checks                    Thử các trường hợp từ chối của IK và TCP2Can, luôn chạy offline.

Lệnh của run-sim
  network                         Thiết lập mạng host-only cho VM.
  check                           Kiểm tra kết nối và IK. Đây là lệnh mặc định.
  move                            Chạy bài thử dịch chuyển 30 mm bằng JointMove.
  check-200hz                     Kiểm tra quỹ đạo TCP2Can 200 Hz ở chế độ dry-run.
  tcp2can                         Chạy bài thử dịch chuyển 30 mm qua TCP2Can.

Tham số cho các kịch bản chuyển động
  --dry-run   Kiểm tra quỹ đạo từ tư thế hiện tại của VM, không di chuyển.
  --offline   Kiểm tra quỹ đạo từ tư thế 6 khớp bằng 0, không cần bật VM.
)";

int runFaultChecks() {
    using aubo_local::degToRad;
    const auto spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10);
    const auto limits = aubo_traj::makeMotionLimits(spec, kVelocity, kAcceleration, kJerk);
    const aubo_safety::PcSafetyGuard guard(spec);
    const JointArray start{0.0, degToRad(-15.0), degToRad(90.0), degToRad(15.0), degToRad(75.0), 0.0};
    auto target = aubo_local::forwardKinematics(start, spec.dh);
    if (!aubo_local::solveBestIK(target, start, spec).ok || !guard.checkJoints(start).ok) {
        std::cerr << "FAIL fault_checks: the reference pose must pass IK and safety checks\n";
        return 1;
    }

    target.pos.x = spec.reach_m * 3.0;
    const bool ik_rejected = !aubo_local::solveBestIK(target, start, spec).ok;
    std::cout << (ik_rejected ? "PASS" : "FAIL") << " unreachable IK target at X=" << target.pos.x << " m\n";
    target = aubo_local::forwardKinematics(start, spec.dh);
    target.ori = {0.0, 0.0, 0.0, 0.0};
    const bool bad_pose_rejected = !aubo_local::solveBestIK(target, start, spec).ok;
    std::cout << (bad_pose_rejected ? "PASS" : "FAIL") << " invalid IK orientation\n";

    AuboJointController ctrl;
    aubo_stream::Tcp2CanStreamer streamer;
    aubo_stream::StreamConfig config;
    config.dt = limits.dt;
    config.dry_run = true;
    const auto expect_rejection = [&](const char* label, const std::vector<JointArray>& path,
                                      bool by_safety, std::string_view expected_reason) {
        aubo_stream::StreamReport report{};
        const bool accepted = streamer.streamTrajectory(ctrl, path, guard, limits, config, report);
        const bool rejected = !accepted && report.points_sent == 0 && report.halted_by_safety == by_safety &&
                              report.halt_reason.find(expected_reason) != std::string::npos;
        std::cout << (rejected ? "PASS " : "FAIL ") << label << ": " << report.halt_reason
                  << " (sent=" << report.points_sent << ")\n";
        return rejected;
    };

    JointArray out_of_range = start;
    out_of_range[0] = spec.joint_limits.max_rad[0] + degToRad(1.0);
    const bool limit_rejected = expect_rejection("joint limit", {out_of_range}, true, "exceeds limit");

    JointArray too_fast = start;
    too_fast[0] += 4.0 * limits.max_vel[0] * limits.dt;
    const bool speed_rejected = expect_rejection("velocity limit", {start, too_fast}, true, "velocity step exceeded");

    config.dt = std::numeric_limits<double>::quiet_NaN();
    const bool timestep_rejected = expect_rejection("invalid timestep", {start}, true, "Invalid TCP2CAN control timestep");
    config.dt = limits.dt;
    config.dry_run = false;
    const bool offline_rejected = expect_rejection("disconnected controller", {start}, false, "Controller not connected");
    if (ik_rejected && bad_pose_rejected && limit_rejected && speed_rejected && timestep_rejected && offline_rejected) {
        std::cout << "PASS fault_checks\n";
        return 0;
    }
    return 1;
}

}  // namespace

int main(int argc, char* argv[]) {
    const std::string_view command = argc > 1 ? argv[1] : "";
    if (command == "options" || command == "--options" || command == "-h" || command == "--help") {
        if (argc != 2) {
            std::cerr << kOptions;
            return 2;
        }
        std::cout << kOptions;
        return 0;
    }
    if (command == "fault_checks") {
        if (argc == 2 || (argc == 3 && std::string_view(argv[2]) == "--offline")) {
            return runFaultChecks();
        }
        std::cerr << kOptions;
        return 2;
    }

    Scenario scenario{};
    if (argc < 3 || argc > 4 || !aubo_sim::parseScenario(command, scenario) ||
        (argc == 4 && std::string_view(argv[3]) != "--dry-run")) {
        std::cerr << kOptions;
        return 2;
    }

    const std::string_view endpoint = argv[2];
    const bool offline = endpoint == "--offline";
    if (offline && argc == 4) {
        std::cerr << "--offline already implies dry-run\n";
        return 2;
    }
    if (!offline && (endpoint.empty() || endpoint.front() == '-')) {
        std::cerr << kOptions;
        return 2;
    }

    aubo_motion::RunOptions options;
    options.simulator_only = true;
    options.ip = offline ? "" : argv[2];
    options.velocity = kVelocity;
    options.acceleration = kAcceleration;
    options.jerk = kJerk;
    options.stream.dry_run = offline || argc == 4;

    return aubo_motion::runPlannedMotion(command, aubo_local::robotSpec(), options,
        [scenario](const auto& initial, const auto& spec, const auto& limits) {
            return aubo_sim::planScenario(scenario, initial, spec, limits);
        });
}
