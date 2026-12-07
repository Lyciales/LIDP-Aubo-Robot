# AUBO-i10 SDK (Linux x64 & Windows x64) - C/C++ & PC-side IK Setup

Workspace này hỗ trợ build và triển khai trên cả **Linux x64** (AUBO C++ SDK `libauborobotcontroller.so.2.0.16` từ `AUBO SDK Package/SDK packages/For Linux OS/aubo-sdk-CPP-example.tar.gz`) và **Windows x64** (AUBO Force SDK v1.6.0 từ `AUBO SDK Package\SDK packages\For Windows OS\auboi5-force-sdk-for-windows-x64-v1.6.0.zip`), cấu hình mặc định cho tay máy **AUBO-i10** (hỗ trợ chuyển đổi `--model i10 | i10s | i5`) với bộ giải động học thuận/nghịch (FK/IK) chạy trực tiếp trên PC và module điều khiển `JointMove` / `TCP2CANBUS` 200 Hz.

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
| **Giới hạn góc khớp (SDK)** | `±174.8°` *(khớp ngưỡng IK nội bộ `±3.0508 rad` của DLL và trong mức `±175°` của SDK; phần cứng hỗ trợ tới `±360°`)* | `±174.8°` | `±174.8°` |
| **Vận tốc khớp tối đa** | `[178, 178, 180, 178, 180, 180] °/s` *(giới hạn phần cứng J3/J5/J6 là 223/237°/s, SDK cap tại `180°/s = π rad/s`)* | `[178, 178, 180, 178, 180, 180] °/s` | `180 °/s` cả 6 khớp |
| **Gia tốc khớp tối đa (SDK)** | `180 °/s²` (`π rad/s²`) | `180 °/s²` (`π rad/s²`) | `180 °/s²` (`π rad/s²`) |
| **Vận tốc TCP tối đa** | `4.0 m/s` | `4.0 m/s` | `3.0 m/s` |

## Kiến trúc Bypass Controller IK

Thay vì phụ thuộc bộ giải IK / lập kế hoạch Cartesian bên trong tủ điều khiển (controller), luồng điều khiển tính toán hoàn toàn trên máy tính của bạn:

1. **Động học thuận & nghịch giải tích trên PC** (`src/aubo_ik.hpp`, `src/aubo_ik.cpp` — namespace `aubo_local`):
   * Tham số hóa theo `RobotSpec` (`robotSpec(RobotModel::AUBO_I10)` mặc định).
   * `inverseKinematicsAll()` giải đủ tối đa **8 nghiệm giải tích dạng đóng (closed-form)**.
   * `solveBestIK()` lọc nghiệm nằm trong giới hạn khớp của `RobotSpec`, kiểm tra sai số FK dư và chọn nghiệm có khoảng cách khớp có trọng số nhỏ nhất so với cấu hình hiện tại `q_current` để tránh đảo nhánh đột ngột.
2. **Điều khiển JointMove & `tcp2canbus` 200 Hz** (`src/joint_controller.hpp`, `src/joint_controller.cpp`, `src/safety_guard.hpp`, `src/trajectory_gen.hpp`, `src/tcp2can_streamer.hpp`):
   * Kiểm tra chặt giới hạn góc khớp, vận tốc khớp, gia tốc khớp và tải trọng (`0..10 kg` cho AUBO-i10) trước khi gọi SDK.
   * Khi chạy live với controller, đối chiếu `forwardKinematics(q_curr)` trên PC với pose từ controller (`rs_get_current_waypoint`), nếu lệch `> 1 mm` sẽ từ chối di chuyển để bảo đảm an toàn đúng model robot.
   * `movePoseViaLocalIK()` giải IK ngay trên PC rồi gửi thẳng góc khớp đích qua `rs_move_joint()`.
   * Chế độ **`--tcp2can` (200 Hz / 5 ms)** dùng bộ sinh quỹ đạo S-curve 7 đoạn (`generateSCurveTrajectory`, giới hạn vận tốc/gia tốc/jerk và kẹp bước `|Δq_i| <= max_vel_i * dt`), bộ bảo vệ an toàn phía PC (`PcSafetyGuard`: giới hạn khớp, tường ảo/sàn, xi-lanh bảo vệ chân đế, tự va chạm capsule giữa các khâu), và giám sát liên tục `rs_get_robot_safety_status`, `RobotDiagnosis`, `RobotEventCallback` để dừng khẩn cấp ngay khi có lỗi an toàn, va chạm hoặc đứt quãng buffer MAC.

## Cấu trúc thư mục

* Xem tài liệu chi tiết về sơ đồ khối hệ thống, workflow và lưu đồ thuật toán IK / truyền thông tại [README/ARCHITECTURE_AND_WORKFLOW.md](README/ARCHITECTURE_AND_WORKFLOW.md).

```text
.
├── README/
│   └── ARCHITECTURE_AND_WORKFLOW.md    # Sơ đồ khối, workflow, lưu đồ thuật toán IK & truyền thông
├── sdk/
│   ├── include/                        # Header AUBO Force SDK v1.6.0 (Windows C API)
│   ├── lib/
│   │   ├── libserviceinterface.def     # Danh sách hàm export (146 hàm C API)
│   │   ├── libserviceinterface.dll.a   # Import library cho MinGW g++ (đã sửa tên DLL)
│   │   └── libserviceinterface.lib     # Import library cho MSVC (Visual Studio)
│   ├── bin/                            # Runtime x64 DLLs cho Windows
│   └── linux/
│       ├── include/                    # Header AUBO C++ SDK cho Linux (serviceinterface.h, AuboRobotMetaType.h, ...)
│       └── lib/x64/                    # libauborobotcontroller.so.2.0.16 (+ symlinks & .a)
├── src/
│   ├── aubo_ik.hpp / aubo_ik.cpp             # Bộ giải FK/IK giải tích chạy trên PC (i10 / i10s / i5)
│   ├── joint_controller.hpp / .cpp           # Wrapper điều khiển rs_move_joint & kiểm tra giới hạn
│   ├── safety_guard.hpp / .cpp               # Tường ảo, giới hạn khớp, tự va chạm capsule & diagnosis
│   ├── trajectory_gen.hpp / .cpp             # Bộ sinh quỹ đạo S-curve 7 đoạn 200 Hz & kẹp bước
│   ├── tcp2can_streamer.hpp / .cpp           # Streaming 5 ms + callback sự kiện + chốt dừng an toàn
│   └── main.cpp                              # Benchmark offline & CLI điều khiển robot
└── Makefile
```

## Build & Chạy

### Mô phỏng AUBO-i10 qua TCP/IP

Máy ảo VirtualBox nằm trong `simulation/vm/`. Từ thư mục gốc, chạy `./simulation/run-sim spiral`, `./simulation/run-sim helical_rot` hoặc `./simulation/run-sim singular` để gửi quỹ đạo 200 Hz đến AuboPE. Mã nguồn nằm trong `simulation/sim_src/`. Xem cấu hình mạng host-only và chế độ dry-run trong [hướng dẫn mô phỏng](README/HUONG-DAN-MO-PHONG.md).

### Linux x64 (Khuyến nghị cho triển khai)

`Makefile` tự động nhận diện Linux và liên kết với `sdk/linux/lib/x64/libauborobotcontroller.so` kèm `-Wl,-rpath,'$ORIGIN'`, giúp gói binary tự nạp `.so` cùng thư mục mà không cần cấu hình `LD_LIBRARY_PATH`.

```bash
# Build (g++ -std=c++17 -O2 -Wall -Wextra) và copy libauborobotcontroller.so.2* vào build/
make

# Chạy kiểm thử offline mặc định (AUBO-i10) hoặc toàn bộ 3 model (i10, i10s, i5)
make run
make test

# Đóng gói thư mục triển khai độc lập tại dist/linux-x64/ (gồm aubo_demo + libauborobotcontroller.so.2*)
make deploy

# Kết nối controller ở chế độ dry-run (KHÔNG di chuyển)
./build/aubo_demo --ip 192.168.1.110 --port 8899 --user aubo --pass 123456 --model i10

# Chạy thực tế trên simulator / robot thật (chỉ gửi lệnh di chuyển khi truyền --move)
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --move
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --real --move --vel 0.3 --acc 0.3 --payload 2.5

# Chế độ TCP2CANBUS 200 Hz với S-curve + kiểm tra an toàn trên PC (dry-run, thêm --move để stream thật)
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --jerk 2.0 --floor-z 0.05
./build/aubo_demo --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --move --test-reduced

# Dọn dẹp artifact build Linux & dist/linux-x64
make clean
```

Để triển khai sang máy Linux x64 khác, chỉ cần chạy `make deploy` và copy thư mục `dist/linux-x64/` sang máy đích rồi chạy trực tiếp `./aubo_demo ...`.

### Windows x64 (MinGW-w64)

```powershell
# Build (g++ -std=c++17 -O2 -Wall -Wextra) và copy DLL vào build\
mingw32-make

# Chạy kiểm thử offline mặc định cho AUBO-i10 (benchmark 200 pose FK/IK + mô phỏng 3 waypoint)
mingw32-make run

# Kiểm thử offline cho biến thể AUBO-i10S hoặc AUBO-i5
.\build\aubo_demo.exe --model i10s
.\build\aubo_demo.exe --model i5

# Kết nối controller ở chế độ dry-run (đọc góc khớp hiện tại, kiểm tra khớp FK, giải PC-IK +30mm Z, KHÔNG di chuyển)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10

# Chạy thực tế trên simulator / robot thật (chỉ gửi rs_move_joint khi truyền --move)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --move
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --real --move --vel 0.3 --acc 0.3 --payload 2.5

# Chế độ TCP2CANBUS 200 Hz với S-curve + kiểm tra an toàn trên PC (dry-run, thêm --move để stream thật)
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --jerk 2.0 --floor-z 0.05
.\build\aubo_demo.exe --ip 192.168.1.110 --port 8899 --model i10 --tcp2can --move --test-reduced

# Dọn dẹp thư mục build
mingw32-make clean
```

## Lưu ý kỹ thuật đã xử lý sẵn

1. **Tương thích đa nền tảng Linux & Windows (`src/joint_controller.cpp`)**: Trên Linux, `AuboJointController` sử dụng lớp `ServiceInterface` trong `libauborobotcontroller.so.2.0.16` (đăng nhập qua `--user`/`--pass`, mặc định `aubo`/`123456`, chuyển model offline qua `dlsym` tới `Ikfunc::SetDhParaLen`). Trên Windows, giữ nguyên luồng gọi thuần C (`rs_*`) qua `libserviceinterface.dll`. `src/safety_guard.cpp` dùng kiểm tra compile-time (`HasControlBoardAbnormalFlag`) để tương thích cả `RobotDiagnosis` của SDK Linux v2.0.16 và Windows Force SDK v1.6.0.
2. **Triển khai độc lập trên Linux (`$ORIGIN` RPATH)**: Binary Linux đặt `RUNPATH=$ORIGIN` và đóng gói `libauborobotcontroller.so.2` + `libauborobotcontroller.so.2.0.16` vào `dist/linux-x64/` (`make deploy`), chỉ phụ thuộc các thư viện hệ thống chuẩn (`libc`, `libstdc++`, `libm`, `libgcc_s`, `libpthread`).
3. **Sửa tên DLL trong import library MinGW (Windows)**: File `libserviceinterface.a` gốc của AUBO trỏ nhầm tới `serviceinterface1.dll` gây lỗi thiếu DLL lúc chạy (`-1073741515`). `sdk/lib/libserviceinterface.dll.a` đã được tạo lại bằng `gendef` + `dlltool` để trỏ đúng tới `libserviceinterface.dll`.
4. **Loại bỏ DLL sai kiến trúc / xung đột hệ thống (Windows)**: Đã loại bỏ `MSVCR100.DLL` (x86) và `msvcrt.dll` ra khỏi `sdk/bin/`.
5. **Tránh xung đột runtime C++ trên Windows (`libstdc++-6.dll`, `libwinpthread-1.dll`)**: `Makefile` dùng `-static -Wl,-Bdynamic -lserviceinterface -Wl,-Bstatic` để nhúng tĩnh `libgcc`, `libstdc++` và `libwinpthread` vào file `.exe` trong khi vẫn liên kết động `libserviceinterface.dll`.
6. **Hạn chế truyền STL qua ranh giới DLL**: Ưu tiên đọc trường POD trong callback sự kiện (`RobotEventInfo::eventType`, `eventCode`) và API thuần C trên Windows.
