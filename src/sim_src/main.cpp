#include "scenarios.hpp"

#include "motion_execution.hpp"

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>

namespace {

using aubo_sim::Scenario;

constexpr double kVelocity = 0.35;      // rad/s
constexpr double kAcceleration = 0.6;  // rad/s^2
constexpr double kJerk = 3.0;          // rad/s^3
constexpr char kOptions[] = R"(Cách dùng từ thư mục gốc của project
  ./simulation/run-sim [lệnh] [tùy_chọn]
  ./simulation/run-sim {spiral|helical_rot|singular|figure8|linear_rpy} [--dry-run|--offline] [--diameter <mm>] [--log-path [đường_dẫn]]
  ./build/aubo_sim options
  ./build/aubo_sim {spiral|helical_rot|singular|figure8|linear_rpy} {--offline|IP-controller [--dry-run]} [--diameter <mm>] [--log-path [đường_dẫn]]
  ./build/aubo_sim fault_checks [--offline]

Lệnh có trong cả run-sim và aubo_sim
  options, --options, -h, --help   Hiển thị danh sách này.
  spiral                          Bám đường xoắn ốc trong mặt phẳng XY (mặc định diameter=120 mm).
  helical_rot                     Bám đường xoắn theo trục Z và thay đổi RPY (mặc định diameter=90 mm).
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
  --dry-run                Kiểm tra quỹ đạo từ tư thế hiện tại của VM, không di chuyển.
  --offline                Kiểm tra quỹ đạo từ tư thế 6 khớp bằng 0, không cần bật VM.
  --diameter <mm>          Đường kính (mm) cho spiral và helical_rot.
  --log-path [đường_dẫn]   Ghi 2 file CSV (*_sent.csv & *_received.csv) với 2 cột (thời gian, setpoint); mặc định logs/.
)";

bool parsePositiveDouble(std::string_view s, double& out) {
    if (s.empty()) {
        return false;
    }
    const std::string str(s);
    char* end = nullptr;
    const double val = std::strtod(str.c_str(), &end);
    if (end == str.c_str() || *end != '\0' || !std::isfinite(val) || val <= 0.0) {
        return false;
    }
    out = val;
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    aubo_motion::enableUtf8Console();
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
    if (argc < 3 || !aubo_sim::parseScenario(command, scenario)) {
        std::cerr << kOptions;
        return 2;
    }

    const std::string_view endpoint = argv[2];
    const bool offline = endpoint == "--offline";
    if (!offline && (endpoint.empty() || endpoint.front() == '-')) {
        std::cerr << kOptions;
        return 2;
    }

    bool dry_run_flag = false;
    double diameter_mm = 0.0;
    bool diameter_set = false;
    std::string log_path;

    for (int i = 3; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--dry-run") {
            dry_run_flag = true;
        } else if (arg == "--diameter") {
            if (i + 1 >= argc || !parsePositiveDouble(argv[++i], diameter_mm)) {
                std::cerr << "--diameter requires a positive number in mm\n";
                return 2;
            }
            diameter_set = true;
        } else if (arg.substr(0, 11) == "--diameter=") {
            if (!parsePositiveDouble(arg.substr(11), diameter_mm)) {
                std::cerr << "--diameter requires a positive number in mm\n";
                return 2;
            }
            diameter_set = true;
        } else if (arg == "--log-path") {
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                log_path = argv[++i];
            } else {
                log_path = "logs/";
            }
        } else if (arg.substr(0, 11) == "--log-path=") {
            log_path = std::string(arg.substr(11));
            if (log_path.empty()) {
                log_path = "logs/";
            }
        } else {
            std::cerr << kOptions;
            return 2;
        }
    }

    if (offline && dry_run_flag) {
        std::cerr << "--offline already implies dry-run\n";
        return 2;
    }
    if (diameter_set && scenario != Scenario::spiral && scenario != Scenario::helical_rot) {
        std::cerr << "--diameter is only supported for spiral and helical_rot scenarios\n";
        return 2;
    }

    const aubo_sim::ScenarioParams scen_params{diameter_mm};
    if (scenario == Scenario::spiral || scenario == Scenario::helical_rot) {
        const double eff_d =
            diameter_set ? diameter_mm : aubo_sim::defaultScenarioDiameterMm(scenario);
        std::cout << "Scenario parameter: diameter=" << std::fixed << std::setprecision(1)
                  << eff_d << " mm\n";
    }

    aubo_motion::RunOptions options;
    options.simulator_only = true;
    options.ip = offline ? "" : argv[2];
    options.velocity = kVelocity;
    options.acceleration = kAcceleration;
    options.jerk = kJerk;
    options.log_path = log_path;
    options.log_name = std::string(command);
    options.stream.dry_run = offline || dry_run_flag;

    return aubo_motion::runPlannedMotion(command, aubo_local::robotSpec(), options,
        [scenario, scen_params](const auto& initial, const auto& spec, const auto& limits) {
            return aubo_sim::planScenario(scenario, initial, spec, limits, scen_params);
        });
}
