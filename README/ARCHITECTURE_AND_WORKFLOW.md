# Kiến trúc hệ thống, Workflow & Lưu đồ thuật toán AUBO-i10 (PC-side IK)

Tài liệu này mô tả kiến trúc tổng thể, luồng vận hành từ đầu đến cuối và lưu đồ thuật toán của các module trong hệ thống điều khiển tay máy **AUBO-i10** (hỗ trợ `i10`, `i10s`, `i5`) theo mô hình **tính toán FK/IK và lập quỹ đạo hoàn toàn trên PC (bypass bộ tính toán IK/planner trong controller)**, hỗ trợ cả **Linux x64** (`ServiceInterface` trong `libauborobotcontroller.so.2.0.16`) và **Windows x64** (`rs_*` C API trong `libserviceinterface.dll`), cùng bộ kiểm thử mô phỏng qua **VirtualBox + AuboPE**.

---

## 1. Kiến trúc & Sơ đồ khối hệ thống chung

Hệ thống được tách thành 5 lớp rõ ràng để tách biệt phần tính toán động học, lập quỹ đạo và kiểm tra an toàn trên PC khỏi lớp giao tiếp mạng SDK và nội suy servo trên tủ điều khiển (Controller / AuboPE VM):

```mermaid
flowchart TD
    subgraph PC["Máy tính điều khiển (Host PC - Linux x64 / Windows x64)"]
        APP["Lớp 1: CLI & Kịch bản\nsrc/main.cpp (aubo_demo)\nsrc/sim_src/* (aubo_sim)\nsimulation/run-sim (launcher VM)"]
        EXEC["Lớp 2: Điều phối & Xác minh\nsrc/motion_execution.hpp, .cpp\n(runPlannedMotion, executeTcp2CanMotion, WaypointRecorder)"]
        PLAN["Lớp 3: Động học & Quỹ đạo 200 Hz\nsrc/aubo_ik.hpp, .cpp (aubo_local)\nsrc/trajectory_gen.hpp, .cpp (aubo_traj)"]
        SAFE["Lớp 4: An toàn & Streaming 5 ms\nsrc/safety_guard.hpp, .cpp (PcSafetyGuard)\nsrc/tcp2can_streamer.hpp, .cpp (Tcp2CanStreamer)"]
        CTRL["Lớp 5: Wrapper SDK đa nền tảng\nsrc/joint_controller.hpp, .cpp (AuboJointController)\nLinux: ServiceInterface (.so) | Windows: rs_* C API (.dll)"]
    end

    subgraph ROBOT["Tủ điều khiển thật hoặc Máy ảo AuboPE (192.168.100.1:8899)"]
        NET["Giao thức TCP/IP Port 8899\nKênh điều khiển chính + Kênh telemetry riêng"]
        SERVO["Nội suy MoveJ / TCP2CANBUS\n& Mô phỏng/Điều khiển 6 trục\n(Bypass bộ giải IK controller)"]
    end

    APP -->|"Tham số CLI / Kịch bản"| EXEC
    APP -->|"Offline benchmark / Fault checks"| PLAN
    EXEC -->|"Lập & kiểm tra kế hoạch nhiều chặng"| PLAN
    EXEC -->|"Preflight & stream từng chặng"| SAFE
    SAFE -->|"Gửi góc khớp q* (5 ms) / Poll safety"| CTRL
    EXEC -.->|"Kết nối telemetry riêng (WaypointPush)"| CTRL
    CTRL <-->|"Socket TCP/IP :8899"| NET
    NET -->|"Chỉ gửi góc khớp đích q*"| SERVO
```

### Bảng phân nhiệm từng module

| Thành phần | File nguồn | Biểu tượng / Thành phần chính | Vai trò trong hệ thống |
| :--- | :--- | :--- | :--- |
| **CLI chính (`aubo_demo`)** | [main.cpp](../src/main.cpp) | `main()`, `runOfflineVerification()`, `runLiveController()` | Phân tích cờ CLI (`--model`, `--scenario`, `--offline`, `--ip`, `--port`, `--user`, `--pass`, `--require-simulator`, `--real`, `--move`, `--shutdown`, `--tcp2can`, `--test-reduced`, `--vel`, `--acc`, `--jerk`, `--floor-z`, `--payload`), chạy benchmark offline, điều khiển live (`±30 mm Z`, giới hạn nhảy khớp `<= 30°`) hoặc 5 kịch bản + `fault_checks`. |
| **CLI & kịch bản (`aubo_sim`)** | [sim_src/main.cpp](../src/sim_src/main.cpp), [scenarios.cpp](../src/sim_src/scenarios.cpp) | `runFaultChecks()`, `parseScenario()`, `planScenario()`, `defaultTestInitPose()`, `selectSafePoseAnchor()` | Chạy 5 kịch bản chuyển động (`spiral`, `helical_rot`, `singular`, `figure8`, `linear_rpy`) với `--offline`/`--dry-run`/live và 6 bài kiểm thử lỗi `fault_checks` (dùng chung với `aubo_demo`). |
| **Launcher mô phỏng** | `simulation/run-sim` *(local, ignored)* | `has_vm_route()`, `run_scenario()` | Cô lập mạng `vboxnet0` (`ip_forward == 0`), kiểm tra MAC VM (`cc:82:7f:52:ad:66`) & cổng `8899`, khóa `flock`, đặt timeout (`30 s` / `90 s`) và gọi `aubo_demo` / `aubo_sim`. |
| **Điều phối & Xác minh** | [motion_execution.hpp](../src/motion_execution.hpp), [motion_execution.cpp](../src/motion_execution.cpp) | `readVerifiedControllerPosition()`, `executeTcp2CanMotion()`, `verifyControllerPosition()`, `WaypointRecorder`, `finishControllerProcess()` | Xác minh kết nối, chế độ simulator, FK ban đầu & giới hạn khớp `J2..J5` (`±174.8°`), preflight các chặng & bước nối, mở kết nối telemetry thứ 2 để đo sai số bám quỹ đạo (`<= 5 mm`, `<= 2°` trên đủ `10/10` phân đoạn) và sai số điểm dừng (`<= 1 mm`, `<= 0.1°`), mặc định giữ nguồn và chỉ tắt robot khi có `--shutdown`. |
| **Động học trên PC** | [aubo_ik.hpp](../src/aubo_ik.hpp), [aubo_ik.cpp](../src/aubo_ik.cpp) | `robotSpec()`, `isValidPose()`, `orientationErrorRad()`, `forwardKinematics()`, `inverseKinematicsAll()`, `solveBestIK()` | Lưu thông số DH & giới hạn của `AUBO-i10` (mặc định), `AUBO-i10S`, `AUBO-i5`; kiểm tra pose hợp lệ, giải FK và tối đa 8 nghiệm IK dạng đóng trên PC. |
| **Sinh quỹ đạo 200 Hz** | [trajectory_gen.hpp](../src/trajectory_gen.hpp), [trajectory_gen.cpp](../src/trajectory_gen.cpp) | `generateSCurveTrajectory()`, `clampJointStep()`, `generateCartesianTrajectory()`, `verifyJointTrajectoryIK()` | Sinh quỹ đạo khớp S-curve 7 đoạn `5 ms`, kẹp bước từng tick, lấy mẫu quỹ đạo Cartesian bậc 5 kèm tự động giãn thời lượng (`6..45 s`) theo giới hạn vel/acc/jerk, và kiểm tra tính liên tục nhánh IK. |
| **Bảo vệ an toàn PC** | [safety_guard.hpp](../src/safety_guard.hpp), [safety_guard.cpp](../src/safety_guard.cpp) | `PcSafetyGuard`, `checkDiagnosis()`, `checkOrpeSafetyStatus()`, `isFatalRobotEvent()` | Kiểm tra giới hạn khớp, bước vận tốc, tường ảo/sàn/trụ chân đế, tự va chạm capsule 3D giữa các khâu, trạng thái ORPE, chẩn đoán controller và sự kiện lỗi nghiêm trọng. |
| **Streaming TCP2CAN** | [tcp2can_streamer.hpp](../src/tcp2can_streamer.hpp), [tcp2can_streamer.cpp](../src/tcp2can_streamer.cpp) | `Tcp2CanStreamer`, `streamTrajectory()`, `onRobotEvent()` | Preflight toàn bộ quỹ đạo, stream chu kỳ `dt` (`5 ms`) fail-closed, đăng ký `RobotEventCallback`, poll `OrpeSafetyStatus` và `RobotDiagnosis` (khi bật), bảo đảm thoát `leaveTcp2CanbusMode()` sạch. |
| **Wrapper SDK đa nền tảng** | [joint_controller.hpp](../src/joint_controller.hpp), [joint_controller.cpp](../src/joint_controller.cpp) | `AuboJointController`, `isSimulationMode()`, `setWaypointCallback()`, `setWaypointPush()`, `setWaypointToCanbus()` | Bọc thống nhất Linux `ServiceInterface` (`sdk/linux/lib/x64/libauborobotcontroller.so.2.0.16`) và Windows C API (`sdk/bin/libserviceinterface.dll`) cho kết nối, FK/IK, `JointMove`, `TCP2CANBUS`, safety và telemetry. |
| **Build đa nền tảng** | [Makefile](../Makefile) | `all`, `sim`, `run`, `test`, `deploy`, `clean` | Tự nhận diện Linux / Windows; link `aubo_demo` & `aubo_sim` với `RUNPATH=$ORIGIN`, copy `.so` nguyên tử bằng `mktemp` + `mv -Tf`, đóng gói triển khai tại `dist/linux-x64/`. |

---

## 2. Workflow vận hành tổng thể

### 2.1. Luồng chính `aubo_demo` (`src/main.cpp`)

Chương trình khởi đầu từ `main()`, chọn mô hình robot (`i10` mặc định, `i10s`, hoặc `i5`), kiểm tra ràng buộc `--require-simulator` (không đi cùng `--real` và bắt buộc có `--ip`), khởi tạo `AuboJointController::initialize()`, sau đó rẽ nhánh theo `--ip`:

```mermaid
flowchart TD
    START(["Bắt đầu main(argc, argv)"]) --> PARSE["Đọc tham số CLI:\n--model, --ip, --port, --user, --pass,\n--require-simulator, --real, --move,\n--tcp2can, --test-reduced, --vel, --acc, --jerk, --floor-z, --payload"]
    PARSE --> SPEC["Lấy cấu hình robotSpec(model)\n& in bảng thông số DH / giới hạn"]
    SPEC --> INIT["ctrl.initialize()\nLinux: new ServiceInterface | Win: rs_initialize + context"]
    INIT -->|"Thất bại"| EXIT1(["Thoát mã lỗi 1"])
    INIT -->|"Thành công"| CHKIP{"Có truyền --ip?"}

    CHKIP -->|"Không (Offline Mode)"| OFF_MODEL["ctrl.setSdkOfflineModel(spec.model)\nĐồng bộ DH nội bộ SDK qua dlsym / GetProcAddress"]
    OFF_MODEL --> OFF_BENCH["runOfflineVerification():\n1. 200 pose FK/IK vs SDK\n2. So sánh sdkInverseKinClosedForm()\n3. Mô phỏng 3 waypoint -> IK\n4. S-curve 200Hz + Safety Guard + Halt-Latch"]
    OFF_BENCH --> FIN["finishControllerProcess(exit_code, !ip.empty())"]

    CHKIP -->|"Có (Live Mode)"| VERIFY["readVerifiedControllerPosition():\nconnect() -> kiểm tra isSimulationMode() nếu cần\n-> getCurrentJoints() -> kiểm tra PC-FK & giới hạn J2..J5 (±174.8°)"]
    VERIFY -->|"Thất bại"| FIN
    VERIFY -->|"Đạt"| TARGET["Tính pose mục tiêu +30 mm Z\n(Nếu vượt tầm với, chạm floor_z hoặc nhảy khớp > 30° -> thử -30 mm Z)"]
    TARGET --> MODE{"Chế độ --tcp2can?"}

    MODE -->|"Có (--tcp2can)"| PLAN2["Sinh S-curve 200Hz cho 2 chặng:\nStream OUT & Stream BACK"]
    PLAN2 --> EXEC2["executeTcp2CanMotion(ctrl, phases, guard, lim, options)\n(Dry-run: chỉ preflight | --move: startup + stream + shutdown nếu có --shutdown)"]
    EXEC2 --> FIN

    MODE -->|"Không (JointMove)"| ISMOVE{"Có cờ --move?"}
    ISMOVE -->|"Không (Dry-run)"| DRY["In nghiệm IK mục tiêu, không di chuyển"] --> FIN
    ISMOVE -->|"Có (--move)"| MOVE["ctrl.startup() -> moveJoint(target) -> verifyControllerPosition\n-> moveJoint(q_curr) -> verifyControllerPosition -> (shutdown nếu --shutdown)"]
    MOVE --> FIN
```

### 2.2. Luồng kiểm thử mô phỏng `aubo_sim` & `simulation/run-sim` (`src/sim_src/` + `src/motion_execution.cpp`)

```mermaid
flowchart TD
    R0(["./simulation/run-sim <action> [--dry-run|--offline]"]) --> FLOCK["Khóa flock phiên duy nhất trên run-sim"]
    FLOCK --> FAULT{"action == fault_checks\nhoặc --offline?"}
    FAULT -->|"fault_checks"| FC["./build/aubo_sim fault_checks\nKiểm tra 6 ca từ chối IK & TCP2Can offline"] --> END_OK(["Trả mã thoát"])
    FAULT -->|"--offline"| SIM_OFF["./build/aubo_sim <scenario> --offline\n(q_init = 0, dry-run preflight)"] --> END_OK
    FAULT -->|"Live / --dry-run trên VM"| NETCHK["Kiểm tra/bật vboxnet0 (192.168.100.11/24),\nip_forward == 0, cổng 192.168.100.1:8899,\nvà MAC VM cc:82:7f:52:ad:66"]

    NETCHK --> DISPATCH{"action là lệnh aubo_demo\nhay kịch bản aubo_sim?"}
    DISPATCH -->|"check / move / check-200hz / tcp2can"| DEMO["Chạy build/aubo_demo --require-simulator\n--vel 0.1 --acc 0.2 (+ cờ tương ứng, timeout 30 s)"] --> END_OK
    DISPATCH -->|"spiral / helical_rot / singular / figure8 / linear_rpy"| SIM["runPlannedMotion() (timeout 90 s,\nvel=0.35, acc=0.6, jerk=3.0, simulator_only=true)"]

    SIM --> READ["readVerifiedControllerPosition()\nXác nhận Simulation Robot, PC-FK & giới hạn J2..J5 (±174.8°)"]
    READ --> PLAN["planScenario(scenario, q_curr, spec, limits)\nSinh Path + Return (thêm Approach nếu |J3| < 15°)"]
    PLAN --> PRE["executeTcp2CanMotion():\n1. Preflight các chặng + bước nối chuyển chặng"]
    PRE -->|"--dry-run"| END_OK
    PRE -->|"Live VM"| TEL["2. Mở kết nối SDK thứ 2 (WaypointRecorder)\nBật setWaypointPush(true) & startup()"]
    TEL --> STREAM["3. Stream Approach -> Path (thu telemetry) -> Return\nMỗi chặng kiểm tra verifyControllerPosition() (<= 1 mm, <= 0.1°)"]
    STREAM --> TRACK["4. reportTracking(): kiểm tra đủ 10/10 phân đoạn,\nmax_pos <= 5 mm, max_ori <= 2°"]
    TRACK --> CLEAN["(shutdown nếu --shutdown) -> finishControllerProcess()"] --> END_OK
```

---

## 3. Thuật toán động học IK & Lập quỹ đạo trên PC

### Thông số Denavit-Hartenberg (DH) chuẩn của AUBO-i10 (Mặc định)

| Khớp $i$ | $\theta_i$ (rad) | $d_i$ (m) | $a_i$ (m) | $\alpha_i$ (rad) | Giới hạn PC-IK | Vận tốc tối đa (SDK cap) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | $q_1$ | `0.1632` | `0.0000` | $+\pi/2$ | `Không giới hạn cứng` *(HW ±360°)* | `178.0 °/s` |
| **2** | $q_2 + \pi/2$ | `0.0000` | `0.6470` | $\pi$ | `±174.8°` | `178.0 °/s` |
| **3** | $q_3$ | `0.0000` | `0.6005` | $\pi$ | `±174.8°` | `180.0 °/s` *(HW 223°/s)* |
| **4** | $q_4 - \pi/2$ | `0.2013` | `0.0000` | $-\pi/2$ | `±174.8°` | `178.0 °/s` |
| **5** | $q_5$ | `0.1025` | `0.0000` | $+\pi/2$ | `±174.8°` | `180.0 °/s` *(HW 237°/s)* |
| **6** | $q_6$ | `0.0940` | `0.0000` | $0$ | `Không giới hạn cứng` *(HW ±360°)* | `180.0 °/s` *(HW 237°/s)* |

*(Tầm với `1.350 m`, tải trọng tối đa `10.0 kg`, gia tốc khớp tối đa theo SDK `180 °/s² = π rad/s²`, phần cứng hỗ trợ quay khớp `±360°` nếu mở khóa trên controller).*

### 3.1. Thuật toán giải toàn bộ 8 nghiệm dạng đóng: `inverseKinematicsAll()` (`src/aubo_ik.cpp`)

Hàm `inverseKinematicsAll(target, dh, q6_fallback)` kiểm tra `isValidPose(target)` trước, sau đó tách bài toán 6 bậc tự do thành bài toán tâm cổ tay (tìm $q_1$), định hướng cổ tay (tìm $q_5, q_6$) và cơ cấu 2 khâu phẳng (tìm $q_3, q_2, q_4$), sinh tối đa $2 \times 2 \times 2 = 8$ nghiệm giải tích:

```mermaid
flowchart TD
    IN(["Đầu vào: target (pos, ori), dh, q6_fallback"]) --> CHK_P{"isValidPose(target)?"}
    CHK_P -->|"Không (NaN / Inf / |q|=0)"| RET_EMPTY(["Trả về vector rỗng"])
    CHK_P -->|"Hợp lệ"| T06["Chuyển pose -> ma trận 4x4 T06\nposeToMat4(target)"]
    T06 --> WRIST["Tính tâm cổ tay trên mặt phẳng XY:\np05 = p06 - d6 * z6\nr = hypot(p05x, p05y)"]
    WRIST --> R_CHK{"r < |d4| - 1e-9?"}
    R_CHK -->|"Có (Vùng chết vai)"| RET_NOW(["Trả về danh sách nghiệm hiện có"])
    R_CHK -->|"Không"| Q1["Tính 2 nhánh vai q1:\nphi = atan2(p05y, p05x), alpha = asin(d4 / r)\nq1 in {phi + alpha, phi + pi - alpha}"]

    Q1 --> LOOP1["Duyệt từng nhánh q1"]
    LOOP1 --> T16["Tính T16 = inv(T1(q1)) * T06\nc5 = clamp(T16[2][2], -1, 1)\nq5_abs = acos(c5)"]
    T16 --> Q5_BRANCH["Nếu q5_abs > 1e-7 -> q5 in {+q5_abs, -q5_abs}\nNgược lại -> q5 = {0.0}"]

    Q5_BRANCH --> LOOP5["Duyệt từng nhánh q5"]
    LOOP5 --> SING{"|sin(q5)| > 1e-7?"}
    SING -->|"Có"| Q6_N["q6 = atan2(T16[2][1]/s5, -T16[2][0]/s5)"]
    SING -->|"Không (Kỳ dị cổ tay)"| Q6_S["q6 = wrapAngle(q6_fallback)"]

    Q6_N --> T14["Tính T14 = T16 * inv(T5(q5) * T6(q6))\npx = T14[0][3], py = T14[1][3]\nd2 = px^2 + py^2"]
    Q6_S --> T14
    T14 --> C3_CHK{"|c3_raw| > 1 + 1e-7?\n(c3_raw = (d2 - a2^2 - a3^2)/(2*a2*a3))"}
    C3_CHK -->|"Có (Ngoài tầm với)"| NEXT5["Bỏ qua nhánh, sang q5/q1 kế tiếp"]
    C3_CHK -->|"Không"| Q3_BRANCH["q3_abs = acos(clamp(c3_raw, -1, 1))\nNếu q3_abs > 1e-7 -> q3 in {+q3_abs, -q3_abs}\nNgược lại -> q3 = {0.0}"]

    Q3_BRANCH --> LOOP3["Duyệt từng nhánh q3"]
    LOOP3 --> Q2Q4["Tính q2 = atan2(-px*k1 + py*k2, px*k2 + py*k1)\nvới k1 = a2 + a3*cos(q3), k2 = a3*sin(q3)\nTính T34 = inv(T2*T3) * T14\nq4 = atan2(T34[0][0], -T34[1][0])"]
    Q2Q4 --> PUSH["Thêm nghiệm {q1, q2, q3, q4, q5, q6}\nvào vector solutions"]
    PUSH --> NEXT_IT["Lặp hết các nhánh (q3, q5, q1)"]
    NEXT5 --> NEXT_IT
    NEXT_IT --> OUT(["Trả về vector tối đa 8 nghiệm"])
```

### 3.2. Thuật toán chọn nghiệm tối ưu & an toàn: `solveBestIK()`

Hàm `solveBestIK(target, q_current, spec, weights)` đo thời gian thực thi (micro giây), lọc nghiệm theo giới hạn khớp của `spec` (xét cả giá trị tương đương $\theta \pm 2\pi$), kiểm chứng sai số FK dư (`pos_err < 1e-6 m`, `rot_err < 1e-6`), và chọn nghiệm gần `q_current` nhất theo hàm chi phí có trọng số $J(q) = \sum_{i=0}^{5} w_i (q_i - q_{\text{cur},i})^2$ với mặc định $w = [1.5, 1.5, 1.2, 1.0, 0.8, 0.5]$:

```mermaid
flowchart TD
    S_IN(["Đầu vào: target, q_current, spec, weights"]) --> T0["Ghi mốc thời gian t0 = steady_clock::now()"]
    T0 --> ALL["Gọi inverseKinematicsAll(target, spec.dh, q_current[5])"]
    ALL --> LOOP["Duyệt từng nghiệm thô raw trong raw_sols"]
    LOOP --> LIM["adjustAngleToLimits() cho cả 6 khớp:\nChọn góc raw[i] + 2*k*pi gần q_current[i] nhất\n(J1, J6 không kẹp ±174.8°; J2..J5 kẹp ±174.8°)"]
    LIM --> LIM_OK{"Đủ 6 khớp trong giới hạn?"}
    LIM_OK -->|"Không"| LOOP
    LIM_OK -->|"Có"| FK_RES["Tính kiểm chứng FK:\nT_fk = forwardKinematicsMat(cand, spec.dh)\npe = positionError, re = rotationMatrixError"]
    FK_RES --> RES_OK{"pe < 1e-6 m\nVÀ re < 1e-6?"}
    RES_OK -->|"Không"| LOOP
    RES_OK -->|"Có"| COST["Tăng valid_branch_count\nTính cost = sum(weights[i] * (cand[i] - q_current[i])^2)"]
    COST --> MIN{"!best.ok HOẶC\ncost < best_cost?"}
    MIN -->|"Có"| UPD["Cập nhật best: joints=cand, pos_err=pe,\nrot_err=re, best_cost=cost"] --> LOOP
    MIN -->|"Không"| LOOP
    LOOP -->|"Hết nghiệm"| T1["Ghi t1, tính solve_time_us = t1 - t0"]
    T1 --> S_OUT(["Trả về IkResult (ok, joints, errors, time)"])
```

### 3.3. Lập quỹ đạo S-curve & Cartesian 200 Hz (`src/trajectory_gen.cpp`)

- **`generateSCurveTrajectory(q_start, q_goal, limits, metrics_out)`**: Quy hoạch profile vô hướng S-curve 7 đoạn đồng bộ cho cả 6 khớp theo trục có tỷ số giới hạn khắt khe nhất, lấy mẫu ở `dt = 5 ms` và kẹp từng bước bằng `clampJointStep()` (`|Δq_i| <= max_vel[i] * dt`).
- **`generateCartesianTrajectory(start, spec, limits, pose_at_progress)`**:
  1. Lấy mẫu tiến độ $u \in [0, 1]$ theo đa thức bậc 5 minimum-jerk $s(u) = 10u^3 - 15u^4 + 6u^5$ (vận tốc và gia tốc đầu/cuối bằng 0).
  2. Giải `solveBestIK()` tại từng điểm bằng nghiệm liền trước làm mốc (`seed`) để bám cùng nhánh cấu hình.
  3. Kiểm tra vận tốc, gia tốc và jerk của cả 6 khớp (`withinMotionLimits()`); nếu vượt ngưỡng, tự động tăng thời lượng từ `6.0 s` theo hệ số `1.5` tới tối đa `45.0 s`.
- **`verifyJointTrajectoryIK(reference, spec, joint_tolerance)`**: Chuyển từng waypoint khớp tham chiếu qua FK → `solveBestIK()` với mốc liền trước và xác nhận độ lệch từng khớp không vượt `joint_tolerance` (kịch bản `singular` dùng `1e-7 rad` khi đi qua điểm kỳ dị `J5 = 0°`).

---

## 4. Lưu đồ truyền thông, điều khiển & an toàn

### 4.1. Luồng truyền thông PC ↔ Controller (`src/joint_controller.cpp`, `src/motion_execution.cpp`)

Lớp `AuboJointController` cung cấp giao diện thống nhất cho cả **Linux** (`ServiceInterface` trong `libauborobotcontroller.so.2.0.16`) và **Windows** (`rs_*` trong `libserviceinterface.dll`):

```mermaid
flowchart TD
    C1["1. Khởi tạo SDK (PC)\nAuboJointController::initialize()\nLinux: ServiceInterface | Win: rs_initialize + rs_create_context"]
    C2["2. Kết nối TCP/IP :8899\nconnect(ip, 8899, user, pass)\n(Linux: robotServiceLogin | Win: rs_login)"]
    C3["3. Xác nhận trạng thái & đọc khớp\nisConnected() + isSimulationMode() (nếu --require-simulator)\ngetCurrentJoints() -> (q_curr, p_sdk) + kiểm tra J2..J5 (±174.8°)"]
    C4["4. Đối chiếu FK trên PC\naubo_local::forwardKinematics(q_curr, spec.dh)\nKiểm tra vị trí <= 1 mm (và hướng <= 0.1° ở simulator)"]
    C5["5. Khởi động & nạp giới hạn\nstartup(real_robot, vel, acc, payload)\nSetWorkMode -> Nếu --real & chưa bật nguồn/chưa nhả phanh thì Startup\n(Nếu đã bật nguồn & nhả phanh -> bỏ qua Startup, chỉ cập nhật payload/collision)\n-> InitProfile + MaxVelc/MaxAcc"]
    C6["6. Thực thi chuyển động qua PC-IK\nJointMove: moveJoint(q*)\nhoặc TCP2CANBUS 200Hz: executeTcp2CanMotion() + WaypointRecorder"]
    C7["7. Xác minh & Đóng phiên\nverifyControllerPosition() (<= 1 mm, <= 0.1°)\n(shutdown nếu --shutdown) -> finishControllerProcess()"]

    C1 --> C2 --> C3 --> C4 --> C5 --> C6 --> C7
```

### 4.2. Lưu đồ kiểm tra an toàn trong `startup()`, `movePoseViaLocalIK()` và `moveJoint()`

#### 4.2.1. Chuỗi kiểm tra an toàn trong `startup()`

```mermaid
flowchart TD
    ST0(["Gọi startup(real, vel, acc, payload)"]) --> ST1{"connected_ == true?"}
    ST1 -->|"Không"| ST_FAIL(["Trả về false"])
    ST1 -->|"Có"| ST2{"0 <= payload <= max_payload_kg\n(0..10 kg với i10)?"}
    ST2 -->|"Không"| ST_FAIL
    ST2 -->|"Có"| ST3{"0 < vel <= max_joint_vel[i]\n0 < acc <= max_joint_acc[i]?"}
    ST3 -->|"Không"| ST_FAIL
    ST3 -->|"Có"| ST4["Thiết lập WorkMode\nNếu real: bỏ qua Startup nếu đã power=1 & brake=0 (chỉ cập nhật payload/collision);\nngược lại gọi startup robot\nKhởi tạo profile & set global maxvelc/maxacc"]
    ST4 --> ST_OK(["Trả về true"])
```

#### 4.2.2. Chuỗi giải IK & gửi lệnh trong `movePoseViaLocalIK()` → `moveJoint()`

```mermaid
flowchart TD
    MV0(["Gọi movePoseViaLocalIK(target_pose, q_ref, dry_run)"]) --> MV1["solveBestIK(target_pose, q_ref, spec_)"]
    MV1 --> MV2{"ik.ok &&\nik.pos_err <= 1e-5 m?"}
    MV2 -->|"Không"| MV_FAIL(["Từ chối lệnh, trả về false"])
    MV2 -->|"Có"| MV3{"dry_run == true?"}
    MV3 -->|"Có"| MV_DRY(["Trả về true (không gửi xuống robot)"])
    MV3 -->|"Không"| MV4["Gọi moveJoint(ik.joints, blocking)"]
    MV4 --> MV5{"J2..J5 nằm trong\nspec_.joint_limits (±174.8°)?"}
    MV5 -->|"Không"| MV_FAIL
    MV5 -->|"Có"| MV6["Gửi JointMove qua SDK\n(Linux: robotServiceJointMove | Win: rs_move_joint)"]
    MV6 --> MV7{"Thành công?"}
    MV7 -->|"Không"| MV_FAIL
    MV7 -->|"Có"| MV_OK(["Hoàn tất di chuyển (true)"])
```

### 4.3. Lưu đồ chế độ `tcp2canbus` 200 Hz & chốt dừng an toàn (`src/tcp2can_streamer.cpp`)

Chế độ `TCP2CANBUS` hoạt động theo nguyên tắc **fail-closed**: mọi lỗi cấu hình `dt`, lỗi đăng ký callback, lỗi đọc trạng thái an toàn hoặc lỗi thoát chế độ CAN đều dừng và trả `false`:

```mermaid
flowchart TD
    T0(["Bắt đầu streamTrajectory(ctrl, traj, guard, limits, cfg)"]) --> T_DT{"dt hữu hạn && dt > 0?"}
    T_DT -->|"Không"| T_HALT(["Từ chối & báo halt_reason"])
    T_DT -->|"Có"| T1["Kiểm tra trước toàn bộ quỹ đạo:\nguard.checkJoints(traj[0]) & guard.checkStep()"]
    T1 -->|"Vi phạm"| T_HALT
    T1 -->|"Đạt"| T2{"cfg.dry_run == true?"}
    T2 -->|"Có"| T_DRY(["Hoàn tất dry-run (không vào tcp2canbus)"])
    T2 -->|"Không (Live)"| T3["Đăng ký setRobotEventCallback(), enterReduceMode(), enterTcp2CanbusMode()\nĐọc & in Initial OrpeSafetyStatus (ghi nhận baseline orpePause) + Initial RobotDiagnosis"]
    T3 -->|"Lỗi đăng ký / đọc đầu / vào mode"| T_HALT
    T3 -->|"Thành công"| T4["Lặp từng điểm k với chu kỳ dt = 5 ms (200 Hz)"]
    T4 --> T5{"halt_requested_ == true\nhoặc guard.checkStep() lỗi?"}
    T5 -->|"Có"| T_STOP["Ngắt stream ngay -> RAII thoát tcp2canbus & reduce_mode"]
    T5 -->|"Không"| T6{"Đến chu kỳ kiểm tra\n(k mod 10 == 0)?"}
    T6 -->|"Có"| T7["Đọc getRobotSafetyStatus() (bắt buộc thành công)\nNếu poll_diagnosis: đọc getDiagnosisInfo()\ncheckOrpeSafetyStatus(..., ignore_baseline_orpe_pause) & checkDiagnosis()"]
    T7 -->|"Đọc lỗi / Phát hiện sự cố"| T_STOP
    T7 -->|"An toàn"| T8["Gửi setWaypointToCanbus(traj[k])\n& sleep_until(next_tick)"]
    T6 -->|"Chưa"| T8
    T8 -->|"Còn điểm"| T4
    T8 -->|"Hết quỹ đạo"| T_CLOSE{"can_guard.close()\n(leaveTcp2CanbusMode) == true?"}
    T_CLOSE -->|"Không"| T_HALT
    T_CLOSE -->|"Có"| T_OK(["Trả về true"])
```

---

## 5. Tham chiếu nhanh các hàm quan trọng

| Module | Tên hàm / Lớp | Nhiệm vụ chính |
| :--- | :--- | :--- |
| `aubo_ik` | `aubo_local::robotSpec(model)` | Trả về bảng DH, tầm với, tải trọng và giới hạn vận tốc/gia tốc/góc khớp cho `AUBO_I10`, `AUBO_I10S`, `AUBO_I5`. |
| `aubo_ik` | `aubo_local::isValidPose()`, `orientationErrorRad()` | Kiểm tra tọa độ hữu hạn, quaternion khác 0 và tính sai số góc quay (rad) giữa 2 quaternion. |
| `aubo_ik` | `aubo_local::forwardKinematics(q, dh)` | Tính pose `(pos, ori)` từ 6 góc khớp bằng phép nhân tuần tự 6 ma trận DH chuẩn. |
| `aubo_ik` | `aubo_local::inverseKinematicsAll(target, dh, q6_fallback)` | Giải tích dạng đóng toàn bộ tối đa 8 nghiệm khớp cho một pose mục tiêu. |
| `aubo_ik` | `aubo_local::solveBestIK(target, q_current, spec, weights)` | Lọc giới hạn khớp, kiểm tra sai số FK dư và chọn nghiệm ít di chuyển khớp nhất. |
| `trajectory_gen` | `aubo_traj::generateSCurveTrajectory(...)` | Sinh quỹ đạo khớp S-curve 7 đoạn 200 Hz kèm kẹp bước `clampJointStep()`. |
| `trajectory_gen` | `aubo_traj::generateCartesianTrajectory(...)` | Lấy mẫu đường Cartesian bậc 5, giải IK liên tục và tự động giãn thời lượng trong giới hạn khớp. |
| `trajectory_gen` | `aubo_traj::verifyJointTrajectoryIK(...)` | Kiểm chứng chuỗi góc khớp tham chiếu qua FK/IK để bảo đảm giữ nguyên nhánh nghiệm. |
| `safety_guard` | `aubo_safety::PcSafetyGuard`, `checkDiagnosis()`, `checkOrpeSafetyStatus()` | Kiểm tra giới hạn khớp, bước vận tốc, vùng làm việc/chân đế, tự va chạm capsule 3D và cờ lỗi controller. |
| `tcp2can_streamer` | `aubo_stream::Tcp2CanStreamer::streamTrajectory(...)` | Truyền waypoint 200 Hz fail-closed, giám sát callback sự kiện, trạng thái ORPE và `RobotDiagnosis`. |
| `motion_execution` | `aubo_motion::executeTcp2CanMotion(...)`, `runPlannedMotion(...)` | Preflight nhiều chặng, mở kết nối telemetry riêng (`WaypointRecorder`), đo sai số bám đường & điểm dừng. |
| `joint_controller` | `AuboJointController` (`setSdkOfflineModel`, `startup`, `moveJoint`, `setWaypointToCanbus`) | Wrapper đa nền tảng Linux (`ServiceInterface`) / Windows (`rs_*`) cho điều khiển, FK/IK và telemetry. |
| `aubo_sim` | `aubo_sim::planScenario(...)`, `selectSafePoseAnchor()`, `runFaultChecks()` | Tạo kế hoạch `Path`/`Return` (thêm `Approach` tới `defaultTestInitPose()` khi `|J3| < 15°`) cho 5 kịch bản và chạy 6 bài kiểm tra từ chối offline. |
