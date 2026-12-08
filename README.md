# AUBO-i10 SDK (Linux x64 & Windows x64) - C/C++ & PC-side IK Setup

Workspace này hỗ trợ build và triển khai trên cả **Linux x64** (AUBO C++ SDK `libauborobotcontroller.so.2.0.16` từ `AUBO SDK Package/SDK packages/For Linux OS/aubo-sdk-CPP-example.tar.gz`) và **Windows x64** (AUBO Force SDK v1.6.0 từ `AUBO SDK Package\SDK packages\For Windows OS\auboi5-force-sdk-for-windows-x64-v1.6.0.zip`), cấu hình mặc định cho tay máy **AUBO-i10** (hỗ trợ chuyển đổi `--model i10 | i10s | i5`) với bộ giải động học thuận/nghịch (FK/IK) chạy trực tiếp trên PC, module điều khiển `JointMove` / `TCP2CANBUS` 200 Hz và bộ kiểm thử mô phỏng qua TCP/IP.

## Thông số & Giới hạn AUBO-i10 (Mặc định)

| Thông số | AUBO-i10 (Mặc định) | AUBO-i10S | AUBO-i5 |
| :--- | :--- | :--- | :--- |
| **SDK `RobotType`** | `ROBOT_I10_12` (`2`) | `ROBOT_I10S` (`7`) | `ROBOT_I5` (`0`) |
| **DH `d1` (m)** | `0.1632` | `0.1632` | `0.0985` |
| **DH `a2` (m)** | `0.6470` | `0.6320` | `0.4080` |
| **DH `a3` (m)** | `0.6005` | `0.6005` | `0.3760` |
| **DH `d4` (m)** | `0.2013` | `0.2013` | `0.1215` |
| **DH `d5` (m)** | `0.1025` | `0.1025` | `0.1025` |
| **DH `d6` (m)** | `0.0940` | `0.0940` | `0.0940` |
| **Tầm với (Reach)** | `1.350 m` | `1.335 m` | `0.8865 m` |
| **Tải trọng tối đa** | `10.0 kg` | `10.0 kg` | `5.0 kg` |
| **Giới hạn góc khớp (PC-IK)** | `J1, J6`: không giới hạn cứng trên PC *(theo giới hạn phần cứng/controller ±360°)*; `J2..J5`: `±174.8°` | Như `AUBO-i10` | Như `AUBO-i10` |
| **Vận tốc khớp tối đa** | `[178, 178, 180, 178, 180, 180] °/s` *(giới hạn phần cứng J3/J5/J6 là 223/237°/s, SDK cap tại `180°/s = π rad/s`)* | `[178, 178, 180, 178, 180, 180] °/s` | `180 °/s` cả 6 khớp |
| **Gia tốc khớp tối đa (SDK)** | `180 °/s²` (`π rad/s²`) | `180 °/s²` (`π rad/s²`) | `180 °/s²` (`π rad/s²`) |
| **Vận tốc TCP tối đa** | `4.0 m/s` | `4.0 m/s` | `3.0 m/s` |

## Kiến trúc Bypass Controller IK

Thay vì phụ thuộc bộ giải IK / lập kế hoạch Cartesian bên trong tủ điều khiển (controller), luồng điều khiển tính toán hoàn toàn trên máy tính của bạn:

1. **Động học thuận & nghịch giải tích trên PC** (`src/aubo_ik.hpp`, `src/aubo_ik.cpp` — namespace `aubo_local`):
   * Tham số hóa theo `RobotSpec` (`robotSpec(RobotModel::AUBO_I10)` mặc định).
   * Kiểm tra tính hợp lệ của pose/quaternion và sai số hướng (`isValidPose()`, `orientationErrorRad()`).
   * `inverseKinematicsAll()` giải đủ tối đa **8 nghiệm giải tích dạng đóng (closed-form)**.
   * `solveBestIK()` lọc nghiệm nằm trong giới hạn khớp của `RobotSpec`, kiểm tra sai số FK dư và chọn nghiệm có khoảng cách khớp có trọng số nhỏ nhất so với cấu hình hiện tại `q_current` để tránh đảo nhánh đột ngột.
2. **Sinh quỹ đạo S-curve & Cartesian 200 Hz** (`src/trajectory_gen.hpp`, `src/trajectory_gen.cpp`):
   * `generateSCurveTrajectory()` sinh quỹ đạo khớp S-curve 7 đoạn chu kỳ `5 ms` (`200 Hz`) kèm kẹp bước từng tick (`clampJointStep()`: `|Δq_i| <= max_vel_i * dt`).
   * `generateCartesianTrajectory()` lấy mẫu quỹ đạo Cartesian theo tiến độ bậc 5 (`10u³ - 15u⁴ + 6u⁵`), giải IK liên tục theo nghiệm liền trước và tự động kéo dãn thời lượng từ `6 s` tới tối đa `45 s` để bảo đảm không vượt ngưỡng vận tốc, gia tốc và jerk khớp.
   * `verifyJointTrajectoryIK()` đối chiếu quỹ đạo khớp tham chiếu qua FK/IK để bảo đảm không nhảy nhánh (dùng cho kịch bản điểm kỳ dị `singular`).
3. **Điều phối thực thi, kiểm tra an toàn & streaming `tcp2canbus` 200 Hz** (`src/joint_controller.hpp/.cpp`, `src/motion_execution.hpp/.cpp`, `src/safety_guard.hpp/.cpp`, `src/tcp2can_streamer.hpp/.cpp`):
   * `AuboJointController` bọc đa nền tảng `ServiceInterface` (Linux) và `rs_*` C API (Windows), kiểm tra giới hạn góc khớp (`J2..J5`), vận tốc, gia tốc, tải trọng (`0..10 kg` cho AUBO-i10), chế độ simulation (`isSimulationMode()`), bỏ qua bước `robotStartup` dư thừa nếu cánh tay đã bật nguồn (`armPowerStatus=1`) và nhả phanh (`brakeStuats=0`), đồng thời mặc định **giữ nguyên nguồn 48V và nhả phanh sau khi chạy xong** (chỉ tắt robot khi truyền thêm `--shutdown`).
   * `readVerifiedControllerPosition()` đối chiếu `forwardKinematics(q_curr)` trên PC với pose từ controller; nếu lệch vị trí `> 1 mm` (hoặc hướng `> 0.1°` ở chế độ `--require-simulator` / `aubo_sim`) hoặc có khớp `J2..J5` hiện tại vượt ngưỡng an toàn `±174.8°` sẽ từ chối di chuyển (`J1` và `J6` hỗ trợ góc liên tục như `-253°`, `+230°`).
   * `Tcp2CanStreamer` kiểm tra toàn bộ quỹ đạo trước khi gửi và re-check từng tick trên `PcSafetyGuard` (giới hạn khớp, tường ảo/sàn, xi-lanh bảo vệ chân đế, tự va chạm capsule 3D), đồng thời giám sát fail-closed chu kỳ `dt`, `RobotEventCallback`, `OrpeSafetyStatus` (ghi nhận baseline `orpePause` lúc khởi đầu nhưng vẫn giữ E-stop, `orpeStop`, `reducedModeError`, `orpeError`), tùy chọn `RobotDiagnosis` (`poll_diagnosis`) và kiểm tra thoát chế độ `leaveTcp2CanbusMode()`.
   * `executeTcp2CanMotion()` preflight toàn bộ các chặng (`Approach` / `Path` / `Return`) và bước nối giữa các chặng, mở kết nối telemetry riêng (`WaypointRecorder`) để ghi nhận waypoint từ controller không làm nghẽn luồng stream 200 Hz, sau đó xác minh sai số điểm dừng (`<= 1 mm`, `<= 0.1°` cho hướng và từng khớp) và bám quỹ đạo (`<= 5 mm`, `<= 2°` trên đủ `10/10` phân đoạn đường đi).

## Cấu trúc thư mục

* Tài liệu kiến trúc & lưu đồ thuật toán: [README/ARCHITECTURE_AND_WORKFLOW.md](README/ARCHITECTURE_AND_WORKFLOW.md)
* Hướng dẫn chạy mô phỏng qua VirtualBox + AuboPE: [README/HUONG-DAN-MO-PHONG.md](README/HUONG-DAN-MO-PHONG.md)

```text
.
├── .gitignore                              # Ignore sdk/, build/, dist/, simulation/, *.o, *.d, *.out
├── Makefile                                # Tự động nhận diện Linux / Windows (all, sim, run, test, deploy, clean)
├── README.md
├── README/
│   ├── ARCHITECTURE_AND_WORKFLOW.md        # Sơ đồ khối, workflow, lưu đồ thuật toán IK, quỹ đạo & truyền thông
│   ├── HUONG-DAN-LABVIEW.md                # Giao thức aubo_server & cách dựng giao diện LabVIEW (Path / Stream)
│   └── HUONG-DAN-MO-PHONG.md               # Hướng dẫn cấu hình VM, chạy mô phỏng & ma trận module
├── src/
│   ├── aubo_ik.hpp / aubo_ik.cpp           # Bộ giải FK/IK giải tích & kiểm tra pose/orientation (i10 / i10s / i5)
│   ├── joint_controller.hpp / .cpp         # Wrapper đa nền tảng (ServiceInterface trên Linux / rs_* trên Windows)
│   ├── motion_execution.hpp / .cpp         # Điều phối nhiều chặng, kiểm tra FK/điểm dừng/bám đường & telemetry
│   ├── safety_guard.hpp / .cpp             # Tường ảo, giới hạn khớp, tự va chạm capsule & diagnosis/ORPE
│   ├── trajectory_gen.hpp / .cpp           # Sinh quỹ đạo S-curve 7 đoạn, Cartesian 200 Hz & verifyJointTrajectoryIK
│   ├── tcp2can_streamer.hpp / .cpp         # Streaming 5 ms fail-closed + callback sự kiện + chốt dừng an toàn
│   ├── main.cpp                            # CLI aubo_demo (offline benchmark, điều khiển live, 5 kịch bản & fault_checks)
│   ├── server/                             # aubo_server: nhận lệnh TCP từ LabVIEW (path & stream điểm đích)
│   └── sim_src/
│       ├── main.cpp                        # CLI aubo_sim cho các kịch bản mô phỏng & fault_checks
│       └── scenarios.hpp / scenarios.cpp   # Kịch bản spiral, helical_rot, singular, figure8, linear_rpy & fault_checks (dùng chung cho aubo_sim & aubo_demo)
├── sdk/                                    # Thư viện SDK cài cục bộ (bị ignore trong .gitignore)
│   ├── linux/{include,lib/x64}             # AUBO C++ SDK Linux (libauborobotcontroller.so.2.0.16)
│   └── windows/{include,lib/x64}           # AUBO Force SDK v1.6.0 Windows x64 (Makefile tự tạo)
├── build/                                  # Binary & thư viện runtime sau khi build (bị ignore)
├── dist/                                   # Gói triển khai độc lập tạo bởi make deploy (bị ignore)
└── simulation/                             # Script run-sim & máy ảo VirtualBox cục bộ (bị ignore)
```

## Hướng dẫn Build Code

### Yêu cầu công cụ

- **Linux x64**: Trình biên dịch `g++` hỗ trợ **C++17**, `make`, `tar` (trên Ubuntu/Debian: `sudo apt install build-essential`).
- **Windows x64**: MinGW-w64 / MSYS2 UCRT64 (`g++` C++17, `mingw32-make`).

### Bước 1 — Chuẩn bị SDK cục bộ (khi mới clone repo)

Do `sdk/` được đưa vào [`.gitignore`](.gitignore) để repo chỉ theo dõi mã nguồn, bạn cần đặt thư viện SDK vào `sdk/` trước khi biên dịch:

* **Linux x64**: Giải nén bộ SDK từ gói sẵn có trong repo (dùng `cp -a` để giữ nguyên symlinks `.so`):

```bash
mkdir -p sdk/linux/include sdk/linux/lib/x64 /tmp/aubo_linux_sdk
tar -xzf "AUBO SDK Package/SDK packages/For Linux OS/aubo-sdk-CPP-example.tar.gz" -C /tmp/aubo_linux_sdk
cp -a /tmp/aubo_linux_sdk/aubo-sdk-example/src/dependents/robotSDK/inc/. sdk/linux/include/
cp -a /tmp/aubo_linux_sdk/aubo-sdk-example/src/dependents/robotSDK/lib/linux_x64/. sdk/linux/lib/x64/
rm -rf /tmp/aubo_linux_sdk
```

* **Windows x64**: Không cần làm gì. Lần build đầu tiên, [Makefile](Makefile) tự copy header và DLL từ `AUBO SDK Package/SDK packages/For Windows OS/auboi5-sdk-for-windows-x64/` (bản giải nén của `auboi5-force-sdk-for-windows-x64-v1.6.0.zip`) vào `sdk/windows/` và tự tạo import library. Muốn lấy lại SDK từ đầu thì xóa thư mục `sdk/windows/` rồi build lại.

### Bước 2 — Các lệnh build trong `Makefile`

[Makefile](Makefile) tự động phát hiện hệ điều hành (`$(OS)`). Trên Linux, trình biên dịch dùng `-std=c++17 -O2 -Wall -Wextra -isystem sdk/linux/include` và liên kết `-Lsdk/linux/lib/x64 -Wl,-rpath,'$ORIGIN' -lauborobotcontroller -lpthread -ldl` (tự tìm `.so` ngay trong cùng thư mục binary, không cần đặt `LD_LIBRARY_PATH`). Trên Windows dùng cùng cờ biên dịch với `-isystem sdk/windows/include`, liên kết với `sdk/windows/lib/x64` và copy DLL vào cùng thư mục với file `.exe`.

| Target (Linux) | Target (Windows) | Sản phẩm đầu ra | Mô tả |
| :--- | :--- | :--- | :--- |
| `make` / `make all` | `mingw32-make` | `build/aubo_demo` (`aubo_demo.exe`) | Biên dịch chương trình chính và copy runtime SDK (`.so.2*` / `.dll`) vào `build/`. |
| `make sim` | `mingw32-make sim` | `build/aubo_sim` (`aubo_sim.exe`) | Biên dịch bộ kịch bản mô phỏng từ [`src/sim_src/`](src/sim_src/) và copy runtime SDK vào `build/`. |
| `make server` | `mingw32-make server` | `build/aubo_server` (`aubo_server.exe`) | Biên dịch server cho LabVIEW, xem [README/HUONG-DAN-LABVIEW.md](README/HUONG-DAN-LABVIEW.md). |
| `make run` | `mingw32-make run` | — | Build và chạy kiểm thử offline mặc định (`AUBO-i10`). |
| `make test` | `mingw32-make test` | — | Build và chạy kiểm thử offline cho cả 3 model (`i10`, `i10s`, `i5`). |
| `make deploy` | `mingw32-make deploy` | `dist/linux-x64/` (`dist/windows-x64/`) | Build và đóng gói thư mục triển khai độc lập (`aubo_demo` + `libauborobotcontroller.so.2*` / `.dll`). |
| `make clean` | `mingw32-make clean` | — | Xóa binary, runtime SDK trong `build/` và thư mục `dist/` của hệ điều hành đang dùng. |

> Có thể đổi trình biên dịch hoặc cờ tối ưu qua biến `make`, ví dụ: `make CXX=g++-13`.

### Bước 3 — Build & kiểm tra nhanh (Linux x64)

```bash
# 1. Build sạch cả chương trình chính và bộ kịch bản mô phỏng
make clean && make && make sim

# 2. Chạy kiểm thử offline cho cả 3 model (i10, i10s, i5) và bài test lỗi từ chối
make test
./build/aubo_sim fault_checks

# 3. Kiểm tra liên kết động (RUNPATH=$ORIGIN trỏ về build/libauborobotcontroller.so.2)
ldd build/aubo_demo

# 4. Đóng gói bản triển khai độc lập tại dist/linux-x64/
make deploy
```

## Chạy & Triển khai

### Mô phỏng AUBO-i10 qua TCP/IP (VirtualBox + AuboPE)

Máy ảo VirtualBox nằm trong `simulation/vm/` và script điều phối nằm ở `simulation/run-sim` (toàn bộ `simulation/` được bỏ qua trong `.gitignore`). Mã nguồn kịch bản C++ nằm trong [`src/sim_src/`](src/sim_src/) và được build tự động bằng `make sim` thành `build/aubo_sim`.

Từ thư mục gốc trên máy Linux chủ:

```bash
# Kiểm tra toàn bộ lệnh mô phỏng
./simulation/run-sim options

# Thiết lập mạng host-only (vboxnet0) & kiểm tra kết nối + chế độ Simulation Robot + FK
./simulation/run-sim network
./simulation/run-sim check

# Bài thử dịch chuyển 30 mm (aubo_demo với --require-simulator --vel 0.1 --acc 0.2)
./simulation/run-sim move          # JointMove
./simulation/run-sim check-200hz   # TCP2Can dry-run
./simulation/run-sim tcp2can       # TCP2Can 200 Hz thật trên VM

# Các kịch bản bám quỹ đạo & điểm kỳ dị (hỗ trợ thêm --dry-run hoặc --offline)
./simulation/run-sim spiral
./simulation/run-sim helical_rot
./simulation/run-sim singular
./simulation/run-sim figure8
./simulation/run-sim linear_rpy

# Kiểm thử lỗi từ chối offline của IK và TCP2Can
./simulation/run-sim fault_checks
```

Xem chi tiết cấu hình mạng host-only, điều kiện `PASS` và xử lý lỗi tại [README/HUONG-DAN-MO-PHONG.md](README/HUONG-DAN-MO-PHONG.md).

### Chạy live & triển khai trên Linux x64

```bash
# Chạy trực tiếp aubo_sim từ build/
./build/aubo_sim fault_checks
./build/aubo_sim spiral --offline
./build/aubo_sim spiral 192.168.100.1 --dry-run

# Kết nối controller ở chế độ dry-run (KHÔNG di chuyển)
./build/aubo_demo --ip 192.168.1.110 --port 8899 --user aubo --pass 123456 --model i10

# Chạy trên simulator (bắt buộc controller xác nhận RobotModeSimulator) hoặc robot thật (--real)
./build/aubo_demo --ip 192.168.100.1 --port 8899 --model i10 --require-simulator --move
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --real --move --vel 0.3 --acc 0.3 --payload 2.5

# Chế độ TCP2CANBUS 200 Hz với S-curve + kiểm tra an toàn trên PC (dry-run, thêm --move để stream thật)
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --jerk 2.0 --floor-z 0.05
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --move --test-reduced
```

#### Chạy thử 5 kịch bản quỹ đạo & `fault_checks` bằng `aubo_demo` (Robot thật & Simulator)

`aubo_demo` tích hợp sẵn toàn bộ 5 kịch bản (`spiral`, `helical_rot`, `singular`, `figure8`, `linear_rpy`) và `fault_checks` tương tự `run-sim` / `aubo_sim` (có thể truyền qua `--scenario <tên>` hoặc truyền thẳng tên kịch bản). Khi chạy các kịch bản chuyển động:

- **Mặc định là dry-run** (chỉ preflight quỹ đạo, **không** di chuyển robot trừ khi truyền đồng thời `--ip <IP>` và `--move`).
- **Điểm xuất phát của cả 5 kịch bản**: đọc trực tiếp tư thế hiện tại của robot từ controller và bám quỹ đạo ngay tại đó (bỏ qua chặng `Approach`). Chỉ khi chạy `--offline` hoặc khi tay máy đang đứng thẳng gần kỳ dị khuỷu (`|J3| < 15°`), chương trình mới tự sinh chặng `Approach` về tư thế dự phòng `[-0.172358, 0.470342, 0.314201, -179.959503°, 0.864750°, -0.980523°]` qua `selectSafePoseAnchor()`.
- Luồng thực thi: (`Approach` nếu `|J3| < 15°`) → `Path` (bám quỹ đạo 200 Hz qua `TCP2CANBUS`, riêng `singular` quét `J5` từ góc hiện tại về `0°`, đồng thời đo bám đường qua kênh telemetry tách biệt) → `Return` (quay về tư thế khớp ban đầu). Khi kết nối live (`--ip`), chương trình in `Start joints (deg)` và `Start pose` trước khi chạy.
- Khi truyền `--real` mà không chỉ định `--vel`/`--acc`/`--jerk`, `aubo_demo` tự áp dụng giới hạn an toàn bảo thủ (`vel=0.25 rad/s`, `acc=0.50 rad/s²`, `jerk=2.00 rad/s³`). Sau khi chạy xong, chương trình mặc định giữ nguyên nguồn và nhả phanh để sẵn sàng cho lần chạy tiếp theo (chỉ tắt robot nếu truyền `--shutdown`).
- Tham số `--diameter <mm>` áp dụng cho `spiral` (mặc định `120 mm`) và `helical_rot` (mặc định `90 mm`).
- Tham số `--log-path [thư_mục_hoặc_tiền_tố]` ghi 2 file CSV gồm `*_sent.csv` (setpoint gửi đi) và `*_received.csv` (setpoint phản hồi từ controller), mỗi file đúng 2 cột `execution_time_s,setpoint` (nếu không truyền giá trị sau `--log-path` sẽ lưu vào `logs/`). **Luôn chạy dry-run trước và dọn trống vùng làm việc quanh tay máy trước khi truyền `--move`.**

```bash
# 1. Kiểm tra offline (không cần kết nối controller)
./build/aubo_demo --scenario fault_checks
./build/aubo_demo --scenario spiral --offline   # hoặc: ./build/aubo_demo spiral --offline

# 2. Kết nối controller ở chế độ dry-run (đọc khớp, kiểm tra FK, lập & preflight quỹ đạo, KHÔNG di chuyển)
./build/aubo_demo --scenario spiral --ip 192.168.1.110 --model i10

# 3. Chạy trên simulator AuboPE (bắt buộc RobotModeSimulator)
./build/aubo_demo --scenario spiral --ip 192.168.100.1 --model i10 --require-simulator --move

# 4. Chạy thử trên robot thật (mặc định dùng vel=0.25, acc=0.50, jerk=2.00; cầm sẵn E-Stop vật lý)
./build/aubo_demo --scenario spiral      --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0 --diameter 160 --log-path logs/spiral_160
./build/aubo_demo --scenario helical_rot --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0 --diameter 120 --log-path logs/
./build/aubo_demo --scenario singular    --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0
./build/aubo_demo --scenario figure8     --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0
./build/aubo_demo --scenario linear_rpy  --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0
```

Để triển khai sang máy Linux x64 khác, chỉ cần chạy `make deploy` và copy thư mục `dist/linux-x64/` sang máy đích rồi chạy trực tiếp `./aubo_demo ...`.

### Chạy trên Windows x64 (MinGW-w64)

Để triển khai sang máy Windows x64 khác, chạy `mingw32-make deploy` rồi copy thư mục `dist/windows-x64/` sang máy đích (không cần cài trình biên dịch).

```powershell
# Kiểm thử offline cho biến thể AUBO-i10, AUBO-i10S hoặc AUBO-i5
mingw32-make run
.\build\aubo_demo.exe --model i10s
.\build\aubo_demo.exe --model i5

# Kiểm thử fault_checks & kịch bản quỹ đạo offline
.\build\aubo_demo.exe --scenario fault_checks
.\build\aubo_demo.exe --scenario spiral --offline

# Kết nối controller ở chế độ dry-run (đọc góc khớp hiện tại, kiểm tra khớp FK, giải PC-IK +30mm Z, KHÔNG di chuyển)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10
.\build\aubo_demo.exe --scenario spiral --ip 192.168.1.110 --model i10

# Chạy thực tế trên simulator / robot thật (chỉ di chuyển khi truyền --move)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --move
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --real --move --vel 0.3 --acc 0.3 --payload 2.5
.\build\aubo_demo.exe --scenario spiral --ip 192.168.1.110 --model i10 --real --move --floor-z 0.15 --payload 0.0

# Chế độ TCP2CANBUS 200 Hz với S-curve + kiểm tra an toàn trên PC (dry-run, thêm --move để stream thật)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --jerk 2.0 --floor-z 0.05
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --move --test-reduced
```

## Lưu ý kỹ thuật đã xử lý sẵn

1. **Tương thích đa nền tảng Linux & Windows (`src/joint_controller.cpp`)**: Trên Linux, `AuboJointController` sử dụng lớp `ServiceInterface` trong `libauborobotcontroller.so.2.0.16` (đăng nhập qua `--user`/`--pass`, mặc định `aubo`/`123456`, chuyển model offline qua `dlsym` tới `Ikfunc::SetDhParaLen`). Trên Windows, giữ nguyên luồng gọi thuần C (`rs_*`) qua `libserviceinterface.dll`. `src/safety_guard.cpp` dùng kiểm tra compile-time (`HasControlBoardAbnormalFlag`) để tương thích cả `RobotDiagnosis` của SDK Linux v2.0.16 và Windows Force SDK v1.6.0.
2. **Triển khai độc lập trên Linux (`$ORIGIN` RPATH) & cập nhật `.so` nguyên tử**: Binary Linux (`aubo_demo`, `aubo_sim`) đặt `RUNPATH=$ORIGIN` và copy `libauborobotcontroller.so.2*` vào `build/` bằng `mktemp` + `mv -Tf` để không làm lỗi tiến trình đang chạy; gói triển khai sạch được gom tại `dist/linux-x64/` (`make deploy`) và chỉ phụ thuộc thư viện hệ thống chuẩn (`libc`, `libstdc++`, `libm`, `libgcc_s`, `libpthread`).
3. **Fail-closed khi stream TCP2CANBUS, tối ưu 200 Hz mượt & tách kênh giám sát/telemetry (`src/tcp2can_streamer.cpp`, `src/motion_execution.cpp`)**: `Tcp2CanStreamer` từ chối/dừng ngay nếu `dt` không hợp lệ, đăng ký `RobotEventCallback` thất bại, đọc `OrpeSafetyStatus` hoặc `RobotDiagnosis` thất bại, hoặc thoát `leaveTcp2CanbusMode()` thất bại. Ngay khi vào chế độ `tcp2canbus`, streamer in `Initial OrpeSafetyStatus` (tự xử lý baseline `orpePause != 0` và `remoteHalt == 1` thường đóng khi rảnh, đồng thời vẫn giữ nguyên ngắt khẩn cấp E-stop, `orpeStop`, `reducedModeError`, `orpeError`, `RobotDiagnosis`, và `RobotEventCallback`). Khi stream live, `OrpeSafetyStatus`/`RobotDiagnosis` được poll trên luồng nền qua kết nối SDK riêng (`safety_monitor`) thay vì chặn vòng lặp 5 ms, kết hợp nạp đệm trước 8 điểm (40 ms) vào MAC buffer, xả đệm cuối chặng và dùng `PR_SET_TIMERSLACK` + `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` trên Linux để tránh rung/underrun. Ở chế độ simulator (`--require-simulator` / `aubo_sim`), `poll_diagnosis` được tự động tắt vì AuboPE không hỗ trợ RPC chẩn đoán phần cứng; đồng thời `WaypointRecorder` mở kết nối SDK riêng để thu mẫu phản hồi mà không làm trễ chu kỳ gửi lệnh 5 ms.
4. **Không khóa deadzone J1/J6 & chặn đảo nhánh IK (`src/aubo_ik.cpp`, `src/motion_execution.cpp`, `src/main.cpp`)**: `defaultJointLimits()` bỏ giới hạn cứng `±174.8°` ở `J1` và `J6` (`[-inf, +inf]`) và `adjustAngleToLimits()` chọn bội `2π` gần `q_ref` nhất, giúp robot làm việc liên tục ở các góc rộng như `J1=-253°`, `J6=+230°` và chỉ dừng khi gặp điểm kỳ dị IK / pose ngoài tầm với hoặc khớp `J2..J5` vượt `±174.8°`; ở bài test `±30 mm Z`, `aubo_demo` kiểm tra bước nhảy khớp `<= 30°` và tự động fallback sang `-30 mm Z` nếu `+30 mm Z` vượt tầm với hoặc chạm `floor_z`.
5. **Thoát sạch phiên kết nối controller trên Linux (`finishControllerProcess`)**: Với mọi phiên kết nối controller trên Linux (`!ip.empty()`), `finishControllerProcess()` flush `stdout`/`stderr` rồi gọi `std::_Exit()` sau khi đã dừng chuyển động (và gọi `ctrl.shutdown()` nếu người dùng truyền `--shutdown`), tránh lỗi `FD_SET(-1)` (`*** bit out of range 0 - FD_SETSIZE ***`) ở luồng nhận nền SDK Linux khi logout.
6. **Phạm vi theo dõi Git (`.gitignore`)**: Ignore toàn bộ `sdk/`, `build/`, `dist/`, `simulation/`, `*.o`, `*.d`, `*.out`; chỉ track mã nguồn (`src/`), cấu hình build/IDE (`Makefile`, `.vscode/`), và tài liệu (`README.md`, `README/`).
7. **Xử lý runtime Windows (MinGW-w64)**: `Makefile` tự tạo `sdk/windows/lib/x64/libserviceinterface.dll.a` (bằng `objdump` + `dlltool`) để trỏ đúng `libserviceinterface.dll` (thay cho `serviceinterface1.dll`); không copy `MSVCR100.DLL` (x86) và `msvcrt.dll` (Windows có sẵn); `Makefile` dùng `-static -Wl,-Bdynamic -lserviceinterface -Wl,-Bstatic` để nhúng tĩnh runtime C++/pthread của MinGW; trong callback sự kiện chỉ đọc trường POD (`eventType`, `eventCode`), tránh truyền STL qua ranh giới DLL.
