// aubo_server: lets LabVIEW (or any TCP client on this PC) drive the robot.
// One request line gets exactly one reply line. Protocol: README/HUONG-DAN-LABVIEW.md

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <windows.h>
#include <mmsystem.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "../joint_controller.hpp"
#include "../motion_execution.hpp"
#include "../tcp2can_streamer.hpp"
#include "server_motion.hpp"

namespace {

using aubo_local::JointArray;
using aubo_server::CartSpeed;
using aubo_server::PoseMmDeg;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kMaxPathPoints = 2000;
constexpr std::size_t kMaxLineBytes = 256 * 1024;
constexpr int kClientIdleSeconds = 60;

constexpr char kUsage[] = R"(Cách dùng: aubo_server [tùy_chọn]
  Không có --ip          Mô phỏng (không cần robot), dùng để dựng giao diện LabVIEW.
  --ip <IP>              Kết nối controller, chỉ đọc vị trí và kiểm tra đường đi (không di chuyển).
  --ip <IP> --move       Cho phép di chuyển. Không có --real thì controller chạy ở chế độ Simulation.
  --real                 Điều khiển tay máy thật (đi kèm --move).
  --require-simulator    Bắt buộc controller đang ở chế độ Simulation (AuboPE).
  --listen <cổng>        Cổng TCP cho LabVIEW trên 127.0.0.1 (mặc định 5005).
  --model i10|i10s|i5    Mặc định i10.
  --port --user --pass   Thông tin đăng nhập controller (8899, aubo, 123456).
  --vel --acc --jerk     Giới hạn khớp (rad/s, rad/s^2, rad/s^3). --real: 0.25 0.5 2.0.
  --floor-z <m>          Tường ảo mặt sàn (mặc định 0.05).
  --payload <kg>         Tải trọng đầu tay máy.
  --reduced              Bật chế độ giảm tốc của controller khi chạy.
  --watchdog-ms <ms>     Đang chạy mà không nhận lệnh trong khoảng này thì dừng (mặc định 1000).
)";

struct Config {
    std::string ip;
    int port = 8899;
    std::string username = "aubo";
    std::string password = "123456";
    int listen_port = 5005;
    bool move = false;
    bool real_robot = false;
    bool require_simulator = false;
    bool reduced = false;
    double vel = 0.0;
    double acc = 0.0;
    double jerk = 0.0;
    double floor_z = 0.05;
    double payload_kg = 0.0;
    int watchdog_ms = 1000;
    aubo_local::RobotSpec spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10);

    bool simulated() const { return ip.empty(); }
    const char* modeName() const {
        if (simulated()) return "SIM";
        if (!move) return "READONLY";
        return real_robot ? "REAL" : "SIMULATOR";
    }
};

bool parseNumber(const std::string& text, double& out) {
    if (text.empty()) {
        return false;
    }
    char* end = nullptr;
    out = std::strtod(text.c_str(), &end);
    return end == text.c_str() + text.size() && std::isfinite(out);
}

std::vector<std::string> split(const std::string& line) {
    std::istringstream stream(line);
    std::vector<std::string> words;
    for (std::string word; stream >> word;) {
        words.push_back(word);
    }
    return words;
}

bool parsePose(const std::vector<std::string>& words, std::size_t first, PoseMmDeg& pose) {
    for (std::size_t i = 0; i < pose.size(); ++i) {
        if (!parseNumber(words[first + i], pose[i])) {
            return false;
        }
    }
    return true;
}

class Session {
public:
    Session(const Config& config, AuboJointController& ctrl, AuboJointController* monitor)
        : config_(config),
          ctrl_(ctrl),
          monitor_(monitor),
          guard_(config.spec),
          limits_(aubo_traj::makeMotionLimits(config.spec, config.vel, config.acc, config.jerk)) {
        auto workspace = guard_.workspace();
        workspace.min_z = config.floor_z;
        guard_.setWorkspace(workspace);
        const double right = aubo_local::kPi * 0.5;
        joints_ = {0.0, 0.0, right, 0.0, right, 0.0};  // start pose of the simulation
    }

    ~Session() {
        requestStop("server closing");
        join();
    }

    std::string handle(const std::string& line) {
        const auto words = split(line);
        if (words.empty()) {
            return "ERR empty command";
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            last_contact_ = Clock::now();
        }
        const std::string& command = words[0];
        try {
            if (command == "HELLO") {
                return std::string("OK aubo_server 1 ") + config_.spec.name + " " + config_.modeName();
            }
            if (command == "PING") return "OK";
            if (command == "STATE") return state();
            if (command == "STOP" || (command == "STREAM" && words.size() == 2 && words[1] == "STOP")) {
                requestStop("stopped by STOP");
                return "OK";
            }
            if (command == "TARGET") return target(words);
            if (command == "JTARGET") return jointTarget(words);
            if (busy()) return "ERR busy (robot is moving; send STOP first)";
            if (command == "SPEED") return speed(words);
            if (command == "PATH") return path(words);
            if (command == "RUN") return run();
            if (command == "STREAM" && words.size() == 2 && words[1] == "START") return startStream();
        } catch (const std::exception& e) {
            return std::string("ERR ") + e.what();
        }
        return "ERR unknown command";
    }

    void requestStop(const std::string& reason) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (isMoving(state_)) {
            if (stop_reason_.empty()) {
                stop_reason_ = reason;
            }
        } else if (state_ == State::Planned) {
            state_ = State::Idle;
            plan_.clear();
            message_ = "path discarded";
        }
    }

private:
    enum class State { Idle, Planned, Starting, Moving, Streaming };

    static bool isMoving(State s) {
        return s == State::Starting || s == State::Moving || s == State::Streaming;
    }
    bool busy() {
        std::lock_guard<std::mutex> lock(mutex_);
        return isMoving(state_);
    }
    void join() {
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    // Only called while the motion thread is not running.
    bool readJoints(JointArray& q) {
        if (config_.simulated()) {
            std::lock_guard<std::mutex> lock(mutex_);
            q = joints_;
            return true;
        }
        if (!ctrl_.getCurrentJoints(q)) {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        joints_ = q;
        return true;
    }

    std::string state() {
        if (!busy()) {
            JointArray q{};
            if (!readJoints(q)) {
                return "ERR cannot read the robot position";
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        const char* name = "IDLE";
        if (state_ == State::Planned) name = "PLANNED";
        if (state_ == State::Starting) name = "STARTING";
        if (state_ == State::Moving) name = "MOVING";
        if (state_ == State::Streaming) name = "STREAMING";
        if (isMoving(state_) && !stop_reason_.empty()) name = "STOPPING";

        const auto pose = aubo_server::toMmDeg(aubo_local::forwardKinematics(joints_, config_.spec.dh));
        std::ostringstream out;
        out.setf(std::ios::fixed);
        out.precision(4);
        out << "OK " << name;
        for (const double v : pose) out << ' ' << v;
        for (const double q : joints_) out << ' ' << aubo_local::radToDeg(q);
        out.precision(1);
        out << ' ' << progress_ * 100.0 << ' ' << message_;
        return out.str();
    }

    std::string speed(const std::vector<std::string>& words) {
        double mm_s = 0.0;
        double deg_s = 0.0;
        if (words.size() != 3 || !parseNumber(words[1], mm_s) || !parseNumber(words[2], deg_s) ||
            mm_s <= 0.0 || deg_s <= 0.0) {
            return "ERR usage: SPEED <mm/s> <deg/s>";
        }
        speed_.linear_m_s = std::min(mm_s / 1000.0, aubo_server::kMaxLinearSpeed);
        speed_.angular_rad_s = std::min(aubo_local::degToRad(deg_s), aubo_server::kMaxAngularSpeed);
        requestStop("speed changed");  // a planned path used the old speed
        std::ostringstream out;
        out << "OK " << speed_.linear_m_s * 1000.0 << ' ' << aubo_local::radToDeg(speed_.angular_rad_s);
        return out.str();
    }

    std::string path(const std::vector<std::string>& words) {
        requestStop("new path");
        if (words.size() < 8 || (words[1] != "STOP" && words[1] != "SMOOTH") || (words.size() - 2) % 6 != 0) {
            return "ERR usage: PATH STOP|SMOOTH x y z rx ry rz [x y z rx ry rz ...]";
        }
        const std::size_t count = (words.size() - 2) / 6;
        if (count > kMaxPathPoints) {
            return "ERR too many points (max 2000)";
        }
        std::vector<aubo_local::Pose> points;
        points.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            PoseMmDeg pose{};
            if (!parsePose(words, 2 + i * 6, pose)) {
                return "ERR point " + std::to_string(i + 1) + ": not a number (use '.' as decimal separator)";
            }
            points.push_back(aubo_server::toPose(pose));
        }
        JointArray start{};
        if (!readJoints(start)) {
            return "ERR cannot read the robot position";
        }
        auto plan = aubo_server::planPath(start, points, words[1] == "SMOOTH", speed_, guard_, limits_);
        const double duration = static_cast<double>(plan.joints.size() - 1) * limits_.dt;

        std::lock_guard<std::mutex> lock(mutex_);
        plan_ = std::move(plan.joints);
        state_ = State::Planned;
        progress_ = 0.0;
        std::ostringstream out;
        out.setf(std::ios::fixed);
        out.precision(2);
        out << "OK " << plan_.size() << ' ' << duration << ' ' << plan.speed_scale;
        message_ = "path planned";
        return out.str();
    }

    std::string run() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (state_ != State::Planned) return "ERR no planned path (send PATH first)";
        }
        return start(false);
    }

    std::string startStream() {
        requestStop("stream mode");
        return start(true);
    }

    std::string start(bool stream) {
        if (!config_.simulated() && !config_.move) {
            return "ERR the server was started without --move";
        }
        join();
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = State::Starting;
        stop_reason_.clear();
        progress_ = 0.0;
        message_ = "starting";
        last_contact_ = Clock::now();
        worker_ = std::thread(&Session::motion, this, stream);
        return "OK";
    }

    std::string target(const std::vector<std::string>& words) {
        PoseMmDeg values{};
        if (words.size() != 7 || !parsePose(words, 1, values)) {
            return "ERR usage: TARGET x y z rx ry rz";
        }
        JointArray from{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (state_ != State::Streaming || !stop_reason_.empty()) return "ERR not streaming";
            from = joints_;
        }
        const auto pose = aubo_server::toPose(values);
        std::string reason;
        if (!aubo_server::LiveTracker::checkTarget(from, pose, guard_, reason)) {
            return "ERR " + reason;  // the previous target stays active
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ != State::Streaming || !tracker_) return "ERR not streaming";
        tracker_->setTarget(pose);
        return "OK";
    }

    // Joint angles in degrees, same checks as TARGET but in joint space.
    std::string jointTarget(const std::vector<std::string>& words) {
        JointArray target{};
        for (std::size_t i = 0; i < target.size(); ++i) {
            double degrees = 0.0;
            if (words.size() != 7 || !parseNumber(words[1 + i], degrees)) {
                return "ERR usage: JTARGET j1 j2 j3 j4 j5 j6 (degrees)";
            }
            target[i] = aubo_local::degToRad(degrees);
        }
        JointArray from{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (state_ != State::Streaming || !stop_reason_.empty()) return "ERR not streaming";
            from = joints_;
        }
        std::string reason;
        if (!aubo_server::LiveTracker::checkJointTarget(from, target, guard_, reason)) {
            return "ERR " + reason;  // the previous target stays active
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ != State::Streaming || !tracker_) return "ERR not streaming";
        tracker_->setJointTarget(target);
        return "OK";
    }

    void finish(const std::string& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = State::Idle;
        plan_.clear();
        tracker_.reset();
        message_ = message;
        std::cout << "[Server] " << message << std::endl;
    }

    // Runs on its own thread so that STATE and STOP keep working during motion.
    void motion(bool stream) {
#ifdef _WIN32
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#endif
        try {
            JointArray q{};
            if (!config_.simulated()) {
                if (!ctrl_.startup(config_.real_robot, config_.vel, config_.acc, config_.payload_kg)) {
                    return finish("FAULT: robot startup failed (see server window)");
                }
                if (!ctrl_.getCurrentJoints(q)) {
                    return finish("FAULT: cannot read the robot position");
                }
            }

            std::optional<aubo_server::PathPlayer> player;
            std::string abort;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (config_.simulated()) {
                    q = joints_;
                }
                joints_ = q;
                if (!stop_reason_.empty()) {
                    abort = stop_reason_ + " (before moving)";
                } else if (stream) {
                    tracker_.emplace(q, guard_, limits_, speed_);
                    state_ = State::Streaming;
                    message_ = "streaming";
                } else {
                    for (std::size_t i = 0; i < q.size(); ++i) {
                        if (std::fabs(q[i] - plan_.front()[i]) > aubo_local::degToRad(0.1)) {
                            abort = "FAULT: robot moved since the path was planned; send PATH again";
                        }
                    }
                    if (abort.empty()) {
                        player.emplace(plan_, limits_.dt);
                        state_ = State::Moving;
                        message_ = "moving";
                    }
                }
                last_contact_ = Clock::now();
            }
            if (!abort.empty()) {
                return finish(abort);
            }

            const auto source = [&](JointArray& next) {
                std::lock_guard<std::mutex> lock(mutex_);
                if (stop_reason_.empty() &&
                    Clock::now() - last_contact_ > std::chrono::milliseconds(config_.watchdog_ms)) {
                    stop_reason_ = "stopped: no command from the client (watchdog)";
                }
                bool more = false;
                if (player) {
                    if (!stop_reason_.empty()) player->requestStop();
                    more = player->next(next);
                    progress_ = player->progress();
                } else {
                    if (!stop_reason_.empty()) tracker_->requestStop();
                    more = tracker_->next(next);
                }
                if (more) joints_ = next;
                return more;
            };

            aubo_stream::StreamReport report;
            bool ok = true;
            if (config_.simulated()) {
                auto tick = Clock::now();
                JointArray next{};
                while (source(next)) {
                    tick += std::chrono::milliseconds(5);
                    std::this_thread::sleep_until(tick);
                }
            } else {
                aubo_stream::StreamConfig stream_config;
                stream_config.dt = limits_.dt;
                stream_config.dry_run = false;
                stream_config.enter_reduced_mode = config_.reduced;
                // AuboPE does not implement the hardware diagnosis RPC.
                stream_config.poll_diagnosis = !config_.require_simulator;
                aubo_stream::Tcp2CanStreamer streamer;
                ok = streamer.streamLive(ctrl_, source, guard_, limits_, stream_config, report, monitor_);
                // The commanded position may be ahead of the robot after a halt.
                if (ctrl_.getCurrentJoints(q)) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    joints_ = q;
                }
            }

            std::string message;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!ok) {
                    message = "FAULT: " + report.halt_reason;
                } else if (tracker_ && !tracker_->fault().empty()) {
                    message = "FAULT: " + tracker_->fault();
                } else {
                    message = stop_reason_.empty() ? "done" : stop_reason_;
                }
            }
            if (report.avg_tick_ms > 0.0) {
                char timing[80];
                std::snprintf(timing, sizeof(timing), " [tick avg %.2f ms, max %.2f ms]",
                              report.avg_tick_ms, report.max_tick_ms);
                message += timing;
            }
            finish(message);
        } catch (const std::exception& e) {
            finish(std::string("FAULT: ") + e.what());
        }
    }

    const Config config_;
    AuboJointController& ctrl_;
    AuboJointController* monitor_;
    aubo_safety::PcSafetyGuard guard_;
    const aubo_traj::MotionLimits limits_;
    CartSpeed speed_;  // written only while no motion thread runs

    std::mutex mutex_;  // protects everything below
    State state_ = State::Idle;
    JointArray joints_{};
    std::vector<JointArray> plan_;
    std::optional<aubo_server::LiveTracker> tracker_;
    std::string stop_reason_;
    std::string message_ = "ready";
    double progress_ = 0.0;
    Clock::time_point last_contact_ = Clock::now();
    std::thread worker_;
};

#ifdef _WIN32
using Socket = SOCKET;
const Socket kNoSocket = INVALID_SOCKET;
void closeSocket(Socket s) { closesocket(s); }
#else
using Socket = int;
const Socket kNoSocket = -1;
void closeSocket(Socket s) { close(s); }
#endif

Socket listenOnLocalhost(int port) {
    const Socket server = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (server == kNoSocket) {
        return kNoSocket;
    }
    int on = 1;
#ifdef _WIN32
    setsockopt(server, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&on), sizeof(on));
#else
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
#endif
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(static_cast<unsigned short>(port));
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // this PC only
    if (bind(server, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
        listen(server, 1) != 0) {
        closeSocket(server);
        return kNoSocket;
    }
    return server;
}

bool sendLine(Socket client, const std::string& reply) {
    const std::string data = reply + "\r\n";
    std::size_t sent = 0;
    while (sent < data.size()) {
#ifdef _WIN32
        const int n = send(client, data.data() + sent, static_cast<int>(data.size() - sent), 0);
#else
        const auto n = send(client, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
#endif
        if (n <= 0) {
            return false;
        }
        sent += static_cast<std::size_t>(n);
    }
    return true;
}

void serveClient(Socket client, Session& session) {
#ifdef _WIN32
    const DWORD timeout = kClientIdleSeconds * 1000;
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof(timeout));
#else
    const timeval timeout{kClientIdleSeconds, 0};
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif
    int on = 1;
    setsockopt(client, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&on), sizeof(on));

    std::string buffer;
    char chunk[4096];
    bool greeted = false;
    for (;;) {
        const auto n = recv(client, chunk, sizeof(chunk), 0);
        if (n <= 0) {
            return;
        }
        buffer.append(chunk, static_cast<std::size_t>(n));
        std::size_t end = 0;
        while ((end = buffer.find('\n')) != std::string::npos) {
            std::string line = buffer.substr(0, end);
            buffer.erase(0, end + 1);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            // Requiring HELLO first drops stray traffic (e.g. a web page posting to localhost).
            if (!greeted && line != "HELLO") {
                sendLine(client, "ERR send HELLO first");
                return;
            }
            greeted = true;
            if (!sendLine(client, session.handle(line))) {
                return;
            }
        }
        if (buffer.size() > kMaxLineBytes) {
            sendLine(client, "ERR line too long");
            return;
        }
    }
}

bool parseArgs(int argc, char* argv[], Config& config) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto text = [&](std::string& out) {
            if (i + 1 >= argc) return false;
            out = argv[++i];
            return true;
        };
        const auto number = [&](double& out) {
            std::string value;
            return text(value) && parseNumber(value, out);
        };
        const auto integer = [&](int& out, int min, int max) {
            double value = 0.0;
            if (!number(value) || value < min || value > max) return false;
            out = static_cast<int>(value);
            return true;
        };
        bool ok = true;
        std::string value;
        if (arg == "--ip") ok = text(config.ip);
        else if (arg == "--port") ok = integer(config.port, 1, 65535);
        else if (arg == "--user") ok = text(config.username);
        else if (arg == "--pass") ok = text(config.password);
        else if (arg == "--listen") ok = integer(config.listen_port, 1, 65535);
        else if (arg == "--move") config.move = true;
        else if (arg == "--real") config.real_robot = true;
        else if (arg == "--require-simulator") config.require_simulator = true;
        else if (arg == "--reduced") config.reduced = true;
        else if (arg == "--vel") ok = number(config.vel) && config.vel > 0.0;
        else if (arg == "--acc") ok = number(config.acc) && config.acc > 0.0;
        else if (arg == "--jerk") ok = number(config.jerk) && config.jerk > 0.0;
        else if (arg == "--floor-z") ok = number(config.floor_z);
        else if (arg == "--payload") ok = number(config.payload_kg) && config.payload_kg >= 0.0;
        else if (arg == "--watchdog-ms") ok = integer(config.watchdog_ms, 200, 10000);
        else if (arg == "--model") {
            ok = text(value);
            if (value == "i10") config.spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10);
            else if (value == "i10s") config.spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I10S);
            else if (value == "i5") config.spec = aubo_local::robotSpec(aubo_local::RobotModel::AUBO_I5);
            else ok = false;
        } else {
            ok = false;
        }
        if (!ok) {
            std::cerr << "Tùy chọn không hợp lệ: " << arg << "\n\n" << kUsage;
            return false;
        }
    }
    if (config.simulated() && (config.move || config.real_robot || config.require_simulator)) {
        std::cerr << "--move, --real và --require-simulator cần --ip <IP>\n";
        return false;
    }
    if (config.real_robot && (!config.move || config.require_simulator)) {
        std::cerr << "--real phải đi cùng --move và không dùng với --require-simulator\n";
        return false;
    }
    if (config.vel == 0.0) config.vel = config.real_robot ? 0.25 : 0.35;
    if (config.acc == 0.0) config.acc = config.real_robot ? 0.50 : 0.60;
    if (config.jerk == 0.0) config.jerk = config.real_robot ? 2.0 : 3.0;
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    aubo_motion::enableUtf8Console();
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout << kUsage;
        return 0;
    }
    Config config;
    if (!parseArgs(argc, argv, config)) {
        return 2;
    }

#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        std::cerr << "WSAStartup failed\n";
        return 1;
    }
    // LabVIEW runs on the same PC; keep the 5 ms control loop ahead of it.
    SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    timeBeginPeriod(1);
#endif

    AuboJointController ctrl;
    AuboJointController monitor;
    ctrl.setRobotSpec(config.spec);
    if (!config.simulated()) {
        aubo_motion::RunOptions options;
        options.ip = config.ip;
        options.port = config.port;
        options.username = config.username;
        options.password = config.password;
        options.simulator_only = config.require_simulator;
        aubo_motion::ControllerPosition position;
        if (!aubo_motion::readVerifiedControllerPosition(ctrl, options, position)) {
            return aubo_motion::finishControllerProcess(1, true);
        }
        if (config.move && !(monitor.initialize() &&
                             monitor.connect(config.ip, config.port, config.username, config.password))) {
            std::cerr << "[Server] Warning: no separate safety monitor connection; polling inside the loop.\n";
        }
    }

    const Socket server = listenOnLocalhost(config.listen_port);
    if (server == kNoSocket) {
        std::cerr << "Cannot listen on 127.0.0.1:" << config.listen_port << " (already in use?)\n";
        return aubo_motion::finishControllerProcess(1, !config.simulated());
    }
    std::cout << "[Server] " << config.spec.name << " mode=" << config.modeName()
              << ", listening on 127.0.0.1:" << config.listen_port << " (Ctrl+C to quit)" << std::endl;

    Session session(config, ctrl, monitor.isConnected() ? &monitor : nullptr);
    for (;;) {
        const Socket client = accept(server, nullptr, nullptr);
        if (client == kNoSocket) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        std::cout << "[Server] client connected" << std::endl;
        serveClient(client, session);
        session.requestStop("stopped: client disconnected");
        closeSocket(client);
        std::cout << "[Server] client disconnected" << std::endl;
    }
}
