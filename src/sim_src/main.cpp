#include "scenarios.hpp"

#include "motion_execution.hpp"

#include <iostream>
#include <string_view>

namespace {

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
            return aubo_sim::runFaultChecks(
                aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10),
                kVelocity,
                kAcceleration,
                kJerk);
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
