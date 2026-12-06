# Kiến trúc hệ thống, Workflow & Lưu đồ thuật toán AUBO-i10 (PC-side IK)

Tài liệu này mô tả kiến trúc tổng thể, luồng vận hành từ đầu đến cuối và lưu đồ thuật toán của các hàm cốt lõi trong hệ thống điều khiển tay máy **AUBO-i10** theo mô hình **tính toán FK/IK hoàn toàn trên PC (bypass bộ tính toán IK trong controller)** và truyền lệnh góc khớp qua `rs_move_joint`.

---

## 1. Kiến trúc & Sơ đồ khối hệ thống chung

Hệ thống được tách thành 5 lớp rõ ràng để tách biệt phần tính toán động học trên máy tính (PC) khỏi phần giao tiếp mạng và nội suy servo trên tủ điều khiển (Controller):

```mermaid
flowchart TD
    subgraph PC["Máy tính điều khiển (Host PC - Windows x64)"]
        APP["Lớp 1: CLI & Điều phối\nsrc/main.cpp"]
        IK["Lớp 2: Bộ giải FK/IK giải tích\nsrc/aubo_ik.hpp, src/aubo_ik.cpp\n(namespace aubo_local)"]
        CTRL["Lớp 3: Điều khiển & An toàn\nsrc/joint_controller.hpp, .cpp\n(AuboJointController)"]
        SDK["Lớp 4: AUBO Force SDK v1.6.0\nsdk/include/*.h\nsdk/lib/libserviceinterface.dll.a\nsdk/bin/libserviceinterface.dll"]
    end

    subgraph ROBOT["Tủ điều khiển Robot (Controller)"]
        NET["Giao thức TCP/IP\nPort 8899 (Protobuf)"]
        SERVO["Nội suy quỹ đạo khớp\n& Điều khiển Servo 6 trục\n(Bypass bộ giải IK controller)"]
    end

    APP -->|"Pose mục tiêu / Tọa độ khớp"| IK
    APP -->|"Lệnh vận hành & cấu hình"| CTRL
    IK -->|"Nghiệm khớp tối ưu q* (rad)"| CTRL
    CTRL -->|"Hàm thuần C: rs_login, rs_move_joint..."| SDK
    SDK <-->|"Socket TCP/IP :8899"| NET
    NET -->|"Chỉ gửi góc khớp đích q*"| SERVO
```

### Bảng phân nhiệm từng module

| Thành phần | File nguồn | Biểu tượng / Thành phần chính | Vai trò trong hệ thống |
| :--- | :--- | :--- | :--- |
| **CLI & Điều phối** | [src/main.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/main.cpp) | `main()`, `runOfflineVerification()`, `runLiveController()` | Phân tích cờ CLI (`--model`, `--ip`, `--move`, `--real`, `--vel`, `--acc`, `--payload`), điều phối chế độ benchmark offline hoặc chạy live. |
| **Động học trên PC** | [src/aubo_ik.hpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/aubo_ik.hpp), [src/aubo_ik.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/aubo_ik.cpp) | `robotSpec()`, `forwardKinematics()`, `inverseKinematicsAll()`, `solveBestIK()` | Lưu trữ thông số DH & giới hạn của `AUBO-i10` (mặc định), `AUBO-i10S`, `AUBO-i5`; giải FK và toàn bộ tối đa 8 nhánh IK dạng đóng trên PC. |
| **Wrapper điều khiển** | [src/joint_controller.hpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/joint_controller.hpp), [src/joint_controller.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/joint_controller.cpp) | `AuboJointController`, `startup()`, `movePoseViaLocalIK()`, `moveJoint()` | Quản lý vòng đời SDK/context, kiểm tra ngưỡng an toàn (khớp, vận tốc, gia tốc, tải trọng, sai lệch FK), gọi `rs_move_joint`. |
| **Bảo vệ an toàn PC** | [src/safety_guard.hpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/safety_guard.hpp), [src/safety_guard.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/safety_guard.cpp) | `PcSafetyGuard`, `checkDiagnosis()`, `checkOrpeSafetyStatus()`, `isFatalRobotEvent()` | Kiểm tra giới hạn khớp, tường ảo/sàn/trụ chân đế, tự va chạm capsule 3D và trạng thái lỗi controller. |
| **Quỹ đạo S-curve 200Hz** | [src/trajectory_gen.hpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/trajectory_gen.hpp), [src/trajectory_gen.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/trajectory_gen.cpp) | `generateSCurveTrajectory()`, `clampJointStep()` | Sinh quỹ đạo 7 đoạn giới hạn vận tốc/gia tốc/jerk chu kỳ 5 ms và kẹp bước `|Δq_i| <= max_vel_i * dt`. |
| **Streaming TCP2CAN** | [src/tcp2can_streamer.hpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/tcp2can_streamer.hpp), [src/tcp2can_streamer.cpp](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/src/tcp2can_streamer.cpp) | `Tcp2CanStreamer`, `streamTrajectory()`, `onRobotEvent()` | Truyền `rs_set_waypoint_to_canbus` 200 Hz kèm giám sát `RobotEventCallback`, `OrpeSafetyStatus` và `RobotDiagnosis`. |
| **AUBO SDK C API** | [sdk/include/rsdef.h](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/sdk/include/rsdef.h), [sdk/bin/libserviceinterface.dll](file:///c:/Users/KantsubakiKarin/Documents/Necessaries/Aubo_Upgrade/sdk/bin/libserviceinterface.dll) | `rs_initialize`, `rs_login`, `rs_get_current_waypoint`, `rs_move_joint` | Giao tiếp tầng dưới với tủ điều khiển qua TCP/IP port `8899`. |

---

## 2. Workflow vận hành tổng thể (`src/main.cpp`)

Chương trình khởi đầu từ `main()`, chọn mô hình robot (`i10` mặc định, `i10s`, hoặc `i5`), khởi tạo SDK qua `AuboJointController::initialize()`, sau đó rẽ nhánh theo tham số `--ip`:

```mermaid
flowchart TD
    START(["Bắt đầu main(argc, argv)"]) --> PARSE["Đọc tham số CLI:\n--model, --ip, --port, --real,\n--move, --vel, --acc, --payload"]
    PARSE --> SPEC["Lấy cấu hình robotSpec(model)\n& in bảng thông số DH / giới hạn"]
    SPEC --> INIT["ctrl.initialize()\nrs_initialize() -> rs_create_context()"]
    INIT -->|"Thất bại"| EXIT1(["Thoát mã lỗi 1"])
    INIT -->|"Thành công"| CHKIP{"Có truyền --ip?"}

    CHKIP -->|"Không (Offline Mode)"| OFF_MODEL["ctrl.setSdkOfflineModel(spec.model)\nChuyển DH nội bộ DLL sang i10/i10s/i5"]
    OFF_MODEL --> OFF_BENCH["runOfflineVerification():\n1. Benchmark 200 pose FK/IK vs SDK\n2. So sánh rs_inverse_kin_closed_form\n3. Mô phỏng 3 waypoint -> rs_move_joint"]
    OFF_BENCH --> UNINIT["ctrl.uninitialize()\nrs_destory_context() -> rs_uninitialize()"]

    CHKIP -->|"Có (Live Mode)"| CONN["ctrl.connect(ip, port)\nrs_login() & kiểm tra isConnected()"]
    CONN -->|"Thất bại"| UNINIT
    CONN -->|"Thành công"| READQ["ctrl.getCurrentJoints(q_curr, &p_sdk)\nrs_get_current_waypoint()"]
    READQ -->|"Thất bại"| DISC["ctrl.disconnect()\nrs_logout()"]
    READQ -->|"Thành công"| FKCHK{"Sai lệch PC-FK vs p_sdk\nfk_diff <= 1 mm?"}
    FKCHK -->|"Không (> 1 mm)"| SAFETY_ERR["Báo lỗi sai model / DH\nTừ chối di chuyển"] --> DISC
    FKCHK -->|"Đạt"| TARGET["Tính pose mục tiêu\ntarget_pose.pos.z += 0.03 m"]
    TARGET --> ISMOVE{"Có cờ --move?"}
    ISMOVE -->|"Không (Dry-run)"| DRY["movePoseViaLocalIK(..., dry_run=true)\nGiải IK trên PC & in góc khớp đích"] --> DISC
    ISMOVE -->|"Có (--move)"| STARTUP["ctrl.startup(real_robot, vel, acc, payload)\nSet mode, startup robot, set vel/acc"]
    STARTUP -->|"Thất bại"| DISC
    STARTUP -->|"Thành công"| MOVE1["movePoseViaLocalIK(target_pose, q_curr, dry_run=false)\nGiải PC-IK -> rs_move_joint()"]
    MOVE1 --> MOVE2["ctrl.moveJoint(q_curr)\nQuay về vị trí ban đầu"]
    MOVE2 --> SHUT["ctrl.shutdown()\nrs_robot_shutdown()"] --> DISC
    DISC --> UNINIT --> END(["Kết thúc (0 nếu đạt, 1 nếu lỗi)"])
```

---

## 3. Lưu đồ thuật toán xử lý IK trên PC (`src/aubo_ik.cpp`)

### Thông số Denavit-Hartenberg (DH) chuẩn của AUBO-i10 (Mặc định)

| Khớp $i$ | $\theta_i$ (rad) | $d_i$ (m) | $a_i$ (m) | $\alpha_i$ (rad) | Giới hạn mặc định (SDK) | Vận tốc tối đa (SDK cap) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | $q_1$ | `0.1632` | `0.0000` | $+\pi/2$ | `±174.8°` (`±3.0508 rad`) | `178.0 °/s` |
| **2** | $q_2 + \pi/2$ | `0.0000` | `0.6470` | $\pi$ | `±174.8°` | `178.0 °/s` |
| **3** | $q_3$ | `0.0000` | `0.6005` | $\pi$ | `±174.8°` | `180.0 °/s` *(HW 223°/s)* |
| **4** | $q_4 - \pi/2$ | `0.2013` | `0.0000` | $-\pi/2$ | `±174.8°` | `178.0 °/s` |
| **5** | $q_5$ | `0.1025` | `0.0000` | $+\pi/2$ | `±174.8°` | `180.0 °/s` *(HW 237°/s)* |
| **6** | $q_6$ | `0.0940` | `0.0000` | $0$ | `±174.8°` | `180.0 °/s` *(HW 237°/s)* |

*(Tầm với `1.350 m`, tải trọng tối đa `10.0 kg`, gia tốc khớp tối đa theo SDK `180 °/s² = π rad/s²`, phần cứng hỗ trợ quay khớp `±360°` nếu mở khóa trên controller).*

### 3.1. Thuật toán giải toàn bộ 8 nghiệm dạng đóng: `inverseKinematicsAll()`

Hàm `inverseKinematicsAll(target, dh, q6_fallback)` tách bài toán 6 bậc tự do thành bài toán tâm cổ tay (tìm $q_1$), định hướng cổ tay (tìm $q_5, q_6$) và cơ cấu 2 khâu phẳng (tìm $q_3, q_2, q_4$), sinh tối đa $2 \times 2 \times 2 = 8$ nghiệm giải tích:

```mermaid
flowchart TD
    IN(["Đầu vào: target (pos, ori), dh, q6_fallback"]) --> T06["Chuyển pose -> ma trận 4x4 T06\nposeToMat4(target)"]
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

Hàm `solveBestIK(target, q_current, spec, weights)` đo thời gian thực thi (micro giây), lọc nghiệm theo giới hạn khớp của `spec` (xét cả giá trị tương đương $\theta \pm 2\pi$), kiểm chứng sai số FK dư, và chọn nghiệm gần `q_current` nhất theo hàm chi phí có trọng số $J(q) = \sum_{i=0}^{5} w_i (q_i - q_{\text{cur},i})^2$ với mặc định $w = [1.5, 1.5, 1.2, 1.0, 0.8, 0.5]$:

```mermaid
flowchart TD
    S_IN(["Đầu vào: target, q_current, spec, weights"]) --> T0["Ghi mốc thời gian t0 = steady_clock::now()"]
    T0 --> ALL["Gọi inverseKinematicsAll(target, spec.dh, q_current[5])"]
    ALL --> LOOP["Duyệt từng nghiệm thô raw trong raw_sols"]
    LOOP --> LIM["adjustToLimits() cho cả 6 khớp:\nThử {raw[i]-2pi, raw[i], raw[i]+2pi}\ntrong [min_rad, max_rad] gần q_current[i] nhất"]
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

---

## 4. Lưu đồ truyền thông & điều khiển `rs_move_joint` (`src/joint_controller.cpp`)

### 4.1. Luồng truyền thông PC ↔ Controller (TCP/IP Port 8899)

```mermaid
flowchart TD
    C1["1. Khởi tạo SDK (PC)\nmain.cpp -> AuboJointController::initialize()\nrs_initialize() & rs_create_context(&rshd)"]
    C2["2. Kết nối TCP/IP :8899\nconnect(ip, 8899) -> rs_login(rshd, ip, 8899)\nController trả về RobotType & RobotDhPara"]
    C3["3. Đọc trạng thái khớp hiện tại\ngetCurrentJoints() -> rs_get_current_waypoint()\nNhận (q_curr, p_sdk) từ Controller"]
    C4["4. Đối chiếu FK trên PC\naubo_local::forwardKinematics(q_curr, spec.dh)\nKiểm tra |p_local - p_sdk| <= 1 mm"]
    C5["5. Khởi động & nạp giới hạn\nstartup(real_robot, vel, acc, payload)\nrs_set_work_mode() + rs_robot_startup() (nếu --real)\nrs_init_global_move_profile() + maxvelc / maxacc"]
    C6["6. Giải IK trên PC (Bypass IK Controller)\nmovePoseViaLocalIK() -> solveBestIK(target, q_curr, spec)\nTính ra nghiệm khớp tối ưu q* (rad)"]
    C7["7. Gửi lệnh góc khớp xuống Controller\nrs_move_joint(rshd, q*, blocking=true)\nController chỉ nội suy MoveJ(q*) & trả RS_SUCC"]
    C8["8. Dừng & đóng kết nối\nshutdown() -> rs_robot_shutdown()\ndisconnect() -> rs_logout()\nuninitialize() -> rs_destory_context() & rs_uninitialize()"]

    C1 --> C2 --> C3 --> C4 --> C5 --> C6 --> C7 --> C8
```

### 4.2. Lưu đồ kiểm tra an toàn trong `startup()`, `movePoseViaLocalIK()` và `moveJoint()`

Mọi lệnh chuyển động gửi xuống tay máy đều phải đi qua chuỗi chốt chặn an toàn ở phía PC:

#### 4.2.1. Chuỗi kiểm tra an toàn trong `startup()`

```mermaid
flowchart TD
    ST0(["Gọi startup(real, vel, acc, payload)"]) --> ST1{"connected_ == true?"}
    ST1 -->|"Không"| ST_FAIL(["Trả về false"])
    ST1 -->|"Có"| ST2{"0 <= payload <= max_payload_kg\n(0..10 kg với i10)?"}
    ST2 -->|"Không"| ST_FAIL
    ST2 -->|"Có"| ST3{"0 < vel <= max_joint_vel[i]\n0 < acc <= max_joint_acc[i]?"}
    ST3 -->|"Không"| ST_FAIL
    ST3 -->|"Có"| ST4["rs_set_work_mode()\nNếu real: rs_robot_startup(payload)\nrs_init_global_move_profile()\nrs_set_global_joint_maxvelc/maxacc"]
    ST4 --> ST_OK(["Trả về true"])
```

#### 4.2.2. Chuỗi giải IK & gửi lệnh trong `movePoseViaLocalIK()` -> `moveJoint()`

```mermaid
flowchart TD
    MV0(["Gọi movePoseViaLocalIK(target_pose, q_ref, dry_run)"]) --> MV1["solveBestIK(target_pose, q_ref, spec_)"]
    MV1 --> MV2{"ik.ok &&\nik.pos_err <= 1e-5 m?"}
    MV2 -->|"Không"| MV_FAIL(["Từ chối lệnh, trả về false"])
    MV2 -->|"Có"| MV3{"dry_run == true?"}
    MV3 -->|"Có"| MV_DRY(["Trả về true (không gửi xuống robot)"])
    MV3 -->|"Không"| MV4["Gọi moveJoint(ik.joints, blocking)"]
    MV4 --> MV5{"Cả 6 khớp nằm trong\nspec_.joint_limits (±174.8°)?"}
    MV5 -->|"Không"| MV_FAIL
    MV5 -->|"Có"| MV6["Gọi rs_move_joint(rshd_, q_buf, blocking)"]
    MV6 --> MV7{"ret == RS_SUCC?"}
    MV7 -->|"Không"| MV_FAIL
    MV7 -->|"Có"| MV_OK(["Hoàn tất di chuyển (true)"])
```

#### 4.3. Lưu đồ chế độ `tcp2canbus` 200 Hz & chốt dừng an toàn (`src/tcp2can_streamer.cpp`)

Chế độ `--tcp2can` thay thế hoàn toàn planner/safety tầng cao bị bypass trên controller bằng chu trình bảo vệ 2 lớp trên PC và giám sát liên tục từ controller:

```mermaid
flowchart TD
    T0(["Bắt đầu streamTrajectory(traj, guard, limits, cfg)"]) --> T1["Kiểm tra trước toàn bộ quỹ đạo:\nguard.checkJoints(traj[0]) & guard.checkStep()"]
    T1 -->|"Vi phạm"| T_HALT(["Từ chối & báo halt_reason"])
    T1 -->|"Đạt"| T2{"cfg.dry_run == true?"}
    T2 -->|"Có"| T_DRY(["Hoàn tất dry-run (không vào tcp2canbus)"])
    T2 -->|"Không (Live)"| T3["Bật timeBeginPeriod(1), đăng ký RobotEventCallback (chỉ đọc POD)\nNếu --test-reduced: rs_enter_reduce_mode()\nVào rs_enter_tcp2canbus_mode()"]
    T3 --> T4["Lặp từng điểm k với chu kỳ dt = 5 ms (200 Hz)"]
    T4 --> T5{"halt_requested_ == true\nhoặc guard.checkStep() lỗi?"}
    T5 -->|"Có"| T_STOP["Ngắt stream ngay -> RAII thoát tcp2canbus & reduce_mode"]
    T5 -->|"Không"| T6{"Đến chu kỳ kiểm tra\n(k mod 10 == 0)?"}
    T6 -->|"Có"| T7["Poll rs_get_robot_safety_status() & rs_get_diagnosis_info()\nKiểm tra checkOrpeSafetyStatus() & checkDiagnosis()"]
    T7 -->|"Phát hiện lỗi"| T_STOP
    T7 -->|"An toàn"| T8["Gửi rs_set_waypoint_to_canbus(rshd, traj[k])\n& sleep_until(next_tick)"]
    T6 -->|"Chưa"| T8
    T8 -->|"Còn điểm"| T4
    T8 -->|"Hết quỹ đạo"| T_OK(["Thoát tcp2canbus sạch & trả về true"])
```

---

## 5. Tham chiếu nhanh các hàm quan trọng

| Module | Tên hàm | Nhiệm vụ chính |
| :--- | :--- | :--- |
| `aubo_ik` | `aubo_local::robotSpec(model)` | Trả về bảng DH, tầm với, tải trọng và giới hạn vận tốc/gia tốc/góc khớp cho `AUBO_I10`, `AUBO_I10S`, `AUBO_I5`. |
| `aubo_ik` | `aubo_local::forwardKinematics(q, dh)` | Tính pose `(pos, ori)` từ 6 góc khớp bằng phép nhân tuần tự 6 ma trận DH chuẩn. |
| `aubo_ik` | `aubo_local::inverseKinematicsAll(target, dh, q6_fallback)` | Giải tích dạng đóng toàn bộ tối đa 8 nghiệm khớp cho một pose mục tiêu. |
| `aubo_ik` | `aubo_local::solveBestIK(target, q_current, spec, weights)` | Lọc giới hạn khớp, kiểm tra sai số FK dư và chọn nghiệm ít di chuyển khớp nhất. |
| `joint_controller` | `AuboJointController::setSdkOfflineModel(model)` | Gọi hàm nội bộ `Ikfunc::SetDhParaLen` trong `libserviceinterface.dll` để đồng bộ bảng DH khi chạy offline. |
| `joint_controller` | `AuboJointController::startup(...)` | Kiểm tra tải trọng/vận tốc/gia tốc, thiết lập chế độ mô phỏng/thật và nạp profile chuyển động. |
| `joint_controller` | `AuboJointController::movePoseViaLocalIK(...)` | Kết hợp `solveBestIK` trên PC + `moveJoint` (`rs_move_joint`), hỗ trợ chế độ `dry_run`. |
| `joint_controller` | `AuboJointController::verifyWithSdkFK(...)` | Đối chiếu kết quả FK tính trên PC với `rs_forward_kin` của SDK. |
