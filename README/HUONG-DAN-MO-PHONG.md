# Hướng dẫn chạy mô phỏng LIDP-Aubo

> Tài liệu liên quan: [README.md](../README.md) · [Kiến trúc & Lưu đồ thuật toán](ARCHITECTURE_AND_WORKFLOW.md)

LIDP-Aubo chạy trên máy chủ Linux và kết nối qua TCP/IP với AuboPE trong máy ảo **AUBO Controller Clonezilla** để điều khiển mô hình **AUBO-i10**. Tập lệnh điều phối nằm trong `simulation/` (cục bộ, được bỏ qua trong [`.gitignore`](../.gitignore)), còn mã nguồn kịch bản C++ nằm trong [`src/sim_src/`](../src/sim_src/) và build bằng SDK Linux cục bộ (`sdk/linux/`) qua [Makefile](../Makefile).

## 1. Mở máy ảo và chọn chế độ mô phỏng

1. Mở **VirtualBox**, chọn **AUBO Controller Clonezilla** và nhấn **Start** nếu máy ảo đang tắt. Nếu danh sách chưa có máy ảo, dùng **Machine → Add** và chọn `simulation/vm/AUBO Controller Clonezilla/AUBO Controller Clonezilla.vbox` (cùng đĩa `AUBO Controller.vdi`). Toàn bộ thư mục `simulation/` (bao gồm `simulation/vm/` và `simulation/run-sim`) được loại khỏi Git trong [`.gitignore`](../.gitignore).
2. Đợi Ubuntu khởi động và AuboPE mở. Nếu đang ở màn hình desktop, mở biểu tượng **AUBOPE**.
3. Trong AuboPE, mở **Robot Teaching**. Ở mục **Work Mode**, xác nhận **Simulation Robot** đang được chọn và mô hình 3D xuất hiện.

## 2. Thiết lập TCP/IP và kiểm tra kết nối

Mở Terminal **trên máy Linux chủ** và chạy từ thư mục gốc của project. Adapter 1 của VM dùng mạng **Host-only** `vboxnet0`. Máy chủ có IP `192.168.100.11/24`, còn AuboPE lắng nghe trên `192.168.100.1:8899`.

```bash
./simulation/run-sim network
./simulation/run-sim check
```

Trước khi chạy lệnh live trên VM, `run-sim` thực hiện đầy đủ các chốt kiểm tra:
- Khóa phiên chạy duy nhất bằng `flock` (chặn chạy song song nhiều phiên điều khiển).
- Dùng NetworkManager kích hoạt cấu hình **LIDP-Aubo Simulation** khi thiếu tuyến, đồng thời xác minh tuyến tới `192.168.100.1` đi trực tiếp qua `vboxnet0` (`src 192.168.100.11`, không qua gateway) và `/proc/sys/net/ipv4/ip_forward == 0`.
- Kiểm tra cổng TCP `8899` mở và đối chiếu địa chỉ MAC ARP khớp `cc:82:7f:52:ad:66`.
- Gắn giới hạn thời gian (`timeout`: `30 s` cho các lệnh `aubo_demo`, `90 s` cho các kịch bản `aubo_sim`).

Khi `check` thành công, chương trình in `Connected: true` và `Controller work mode: Simulation Robot`, đọc góc khớp hiện tại, đối chiếu FK trên PC với controller (phải đạt `<= 1 mm` vị trí và `<= 0.1°` hướng) và giải IK điểm đích ở chế độ dry-run. Tay máy ảo giữ nguyên vị trí trong bước này.

## 3. Chạy TCP2Can 200 Hz

Chạy `./simulation/run-sim options` để xem tất cả lệnh và tham số. Sau khi build bằng `make sim`, có thể xem cùng danh sách bằng `./build/aubo_sim options`.

```bash
./simulation/run-sim spiral
./simulation/run-sim helical_rot
./simulation/run-sim singular
./simulation/run-sim figure8
./simulation/run-sim linear_rpy
```

| Kịch bản | Chuyển động |
| --- | --- |
| `spiral` | Hai vòng xoắn ốc trong mặt phẳng XY. Đường kính mặc định `120 mm` (bán kính tăng từ `15` lên `60 mm`; chỉnh qua `--diameter <mm>`). Độ cao Z và hướng đầu công tác giữ cố định. |
| `helical_rot` | Hai vòng xoắn ốc không gian đường kính mặc định `90 mm` (bán kính `45 mm`; chỉnh qua `--diameter <mm>`), cao tổng cộng `100 mm`. Biên độ roll, pitch và yaw lần lượt là `±8°`, `±10°` và `±12°` so với hướng đầu công tác lúc bắt đầu đường xoắn. |
| `singular` | Tiến đến điểm kỳ dị cổ tay tại `J5 = 0°` từ góc `J5` hiện tại. Chương trình giải IK ở từng waypoint với nghiệm trước làm mốc, kiểm tra lệch khớp không vượt `1e-7 rad` (`verifyJointTrajectoryIK`), giữ tại điểm kỳ dị 0,5 giây và đọc lại góc J5 từ AuboPE. |
| `figure8` | Bám một vòng hình số 8 rộng 80 mm, cao 50 mm trong mặt phẳng XY. Độ cao Z và hướng đầu công tác giữ cố định. |
| `linear_rpy` | Bám đoạn thẳng dịch `(+70, -30, +50) mm` theo XYZ. Roll, pitch và yaw lần lượt thay đổi `(+12°, -8°, +15°)` so với hướng đầu công tác tại đầu đoạn. |

Cả 5 kịch bản trên đọc trực tiếp tư thế hiện tại của robot từ controller để lập quỹ đạo xuất phát ngay tại đó (bỏ qua chặng `Approach`). Chỉ khi chạy `--offline` hoặc khi tay máy đang duỗi thẳng gần kỳ dị khuỷu (`|J3| < 15°`), chương trình mới tự sinh chặng `Approach` tới tư thế dự phòng `[-0.172358, 0.470342, 0.314201, -179.959503°, 0.864750°, -0.980523°]` qua `selectSafePoseAnchor()`. Bộ chạy dùng chung trong [`src/motion_execution.cpp`](../src/motion_execution.cpp) lập quỹ đạo ở giới hạn `vel = 0.35 rad/s`, `acc = 0.6 rad/s²`, `jerk = 3.0 rad/s³` (`200 Hz` / `5 ms`), kiểm tra trước toàn bộ các chặng (`Approach` nếu có, `Path`, `Return`) và các bước nối giữa chặng. Khi chạy live trên VM, chương trình mở thêm một kết nối SDK riêng cho `WaypointRecorder` để không làm trễ luồng gửi lệnh `5 ms`, gửi góc khớp qua TCP2Can và so sánh mẫu vị trí, hướng do AuboPE trả về với waypoint gần nhất trên đường đã lập. Điều kiện `PASS`:
- Có tối thiểu `5 * duration` mẫu waypoint và phủ đủ `10/10` phân đoạn của đường `Path`.
- Sai số bám quỹ đạo (`Path tracking`): vị trí `<= 5 mm`, hướng `<= 2°`.
- Sai số tại điểm dừng cuối mỗi chặng (`Approach`, `Path`, `Return`): vị trí `<= 1 mm`, hướng `<= 0.1°`, sai số từng khớp `<= 0.1°`.

Thêm `--dry-run` để lập và preflight quỹ đạo từ tư thế hiện tại của VM mà không di chuyển. Thêm `--offline` để kiểm tra từ tư thế 6 khớp bằng 0 mà không cần mở VM. Dùng `--diameter <mm>` để chỉnh đường kính cho `spiral` / `helical_rot`, và `--log-path [thư_mục_hoặc_tiền_tố]` để xuất 2 file CSV (`*_sent.csv` và `*_received.csv`, mỗi file 2 cột `execution_time_s,setpoint`). Có thể gọi trực tiếp binary sau khi build `make sim`:

```bash
./build/aubo_sim spiral --offline --diameter 160 --log-path logs/sim_spiral
./build/aubo_sim spiral 192.168.100.1 --dry-run
./build/aubo_sim spiral 192.168.100.1 --diameter 140 --log-path logs/
./simulation/run-sim helical_rot --diameter 120 --log-path logs/
```

### Kiểm tra lỗi offline

```bash
./simulation/run-sim fault_checks
# hoặc trực tiếp: ./build/aubo_sim fault_checks
```

Bài thử kiểm tra 6 trường hợp từ chối hoàn toàn offline (trả mã khác 0 nếu một kiểm tra thất bại):
1. Đích IK ngoài tầm với (`X = 3 × reach_m`) bị `solveBestIK` từ chối.
2. Quaternion không hợp lệ (`{0, 0, 0, 0}`) bị `solveBestIK` từ chối.
3. Góc khớp vượt giới hạn (`+1°` quá `max_rad`) bị streamer chặn (`points_sent = 0`, `halted_by_safety = true`).
4. Bước vận tốc vượt ngưỡng (`4 × max_vel × dt` trong 1 tick) bị streamer chặn (`points_sent = 0`).
5. Chu kỳ điều khiển `dt = NaN` bị streamer từ chối (`Invalid TCP2CAN control timestep`).
6. Controller chưa kết nối (`dry_run = false`) bị từ chối với `Controller not connected`.

### Bài thử dịch chuyển 30 mm (`aubo_demo`)

```bash
./simulation/run-sim check-200hz
./simulation/run-sim tcp2can
```

`run-sim` gọi `./build/aubo_demo` với `--require-simulator --vel 0.1 --acc 0.2`: `check-200hz` tạo và kiểm tra quỹ đạo ở chế độ dry-run, còn `tcp2can` gửi các điểm khớp qua SDK **TCP2CANBUS** theo chu kỳ **5 ms**. Quan sát mô hình 3D trong AuboPE khi đầu công tác đi **30 mm theo trục Z** rồi quay về. Khi tư thế duỗi thẳng khiến điểm đích phía trên nằm ngoài tầm với, bài thử tự chọn điểm thấp hơn `30 mm` (`-30 mm Z`).

Kiểm tra `Stream OUT: ok=true`, `Stream BACK: ok=true` và hai dòng `Stream ... endpoint`. Bài thử TCP2Can đạt khi mỗi lượt gửi đủ điểm, sai số ở điểm dừng đáp ứng các ngưỡng trên (`<= 1 mm`, `<= 0.1°`) và lệnh trả mã `0`.

Bài thử giữ kiểm tra quỹ đạo trên PC, truy vấn trạng thái an toàn (`OrpeSafetyStatus`) và callback sự kiện (`RobotEventCallback`) của AuboPE. Truy vấn `RobotDiagnosis` (buffer MAC phần cứng) được bỏ qua khi chạy với VM (`poll_diagnosis = false`) vì AuboPE không hỗ trợ RPC này.

Để chạy cùng bài thử bằng **JointMove**, dùng `./simulation/run-sim move`.

## 4. Ma trận module

### Sourcecode mô phỏng và khởi chạy

| Module | Vai trò | Gọi hoặc trả về |
| --- | --- | --- |
| `simulation/run-sim` *(local, ignored)* | Kiểm tra tuyến host-only, MAC, `ip_forward == 0` và cổng SDK. Khóa phiên chạy (`flock`) và đặt thời hạn cho lệnh. | Gọi `aubo_sim` cho các kịch bản và `aubo_demo` cho bài thử 30 mm. |
| [`src/sim_src/main.cpp`](../src/sim_src/main.cpp) | Đọc tham số, chọn kịch bản và đối chiếu 6 ca từ chối của `fault_checks` với lỗi mong đợi. | Gọi `runPlannedMotion` cho các kịch bản chuyển động. |
| [`src/sim_src/scenarios.cpp`](../src/sim_src/scenarios.cpp) và [`scenarios.hpp`](../src/sim_src/scenarios.hpp) | Định nghĩa hình học 5 kịch bản, tư thế mốc và thời gian giữ 0,5 s tại điểm kỳ dị. | Gọi bộ lập quỹ đạo dùng chung và trả về các chặng `Approach`, `Path` và `Return`. |

### Sourcecode xử lý dùng chung

| Module | Trách nhiệm | Xử lý khi phát hiện lỗi |
| --- | --- | --- |
| [`src/motion_execution.cpp`](../src/motion_execution.cpp) | Điều phối các chặng, đối chiếu FK ban đầu, kiểm tra điểm nối, mở kênh telemetry riêng và đánh giá phản hồi waypoint. | Từ chối chạy khi kiểm tra trước thất bại. Báo tên chặng và nguyên nhân nếu không đọc được điểm dừng hoặc sai số vượt ngưỡng. |
| [`src/trajectory_gen.cpp`](../src/trajectory_gen.cpp) | Sinh quỹ đạo S-curve, lấy mẫu đường Cartesian bậc 5, chọn nghiệm IK liên tục và kiểm tra vận tốc, gia tốc, jerk. | Từ chối dữ liệu không hợp lệ, báo waypoint không giải được IK hoặc đường đi vượt giới hạn. |
| [`src/aubo_ik.cpp`](../src/aubo_ik.cpp) | Tính FK, giải IK 8 nhánh, kiểm tra dữ liệu pose (`isValidPose`) và tính sai số hướng (`orientationErrorRad`). | Trả kết quả IK thất bại khi pose không hợp lệ hoặc đích nằm ngoài tầm với. |
| [`src/safety_guard.cpp`](../src/safety_guard.cpp) | Kiểm tra góc khớp, bước vận tốc, vùng làm việc, tự va chạm capsule và trạng thái an toàn từ controller. | Trả về điều kiện bị vi phạm để streamer chặn waypoint hoặc dừng lượt gửi. |
| [`src/tcp2can_streamer.cpp`](../src/tcp2can_streamer.cpp) | Kiểm tra trước từng waypoint, gửi theo chu kỳ đặt và giám sát trạng thái trong lúc stream. | Từ chối bắt đầu nếu `dt` không hợp lệ hoặc đăng ký callback thất bại. Dừng gửi khi đọc trạng thái bắt buộc thất bại, có sự kiện an toàn hoặc SDK từ chối waypoint. Báo lỗi nếu không thoát được chế độ TCP2Can. |
| [`src/joint_controller.cpp`](../src/joint_controller.cpp) | Bọc SDK AUBO đa nền tảng (Linux `ServiceInterface` / Windows `rs_*`) cho đăng nhập, đọc waypoint, gửi lệnh, bật phản hồi và đóng phiên. | Báo lỗi từ SDK và từ chối dữ liệu khớp hoặc pose phản hồi không hợp lệ. |
| [`src/main.cpp`](../src/main.cpp) | Điểm vào của `aubo_demo` cho `JointMove`, `TCP2Can` và bộ kiểm thử offline `make test`. | Dùng các module chung và trả mã lỗi cho trình gọi. |

Khi chạy một đường bám, `run-sim` gọi `aubo_sim`, sau đó `motion_execution` kiểm tra kế hoạch và điều phối `tcp2can_streamer`. Streamer đọc trạng thái và gửi góc khớp qua `joint_controller`. Kết nối phản hồi riêng (`WaypointRecorder`) đọc các waypoint từ AuboPE để đối chiếu với quỹ đạo đã lập.

## 5. Xử lý lỗi thường gặp

| Hiện tượng | Cách xử lý |
| --- | --- |
| Không mở được cổng SDK `8899` | Kiểm tra VM đang chạy và AuboPE đã mở, rồi chạy lại `./simulation/run-sim check`. |
| Thiếu tuyến host-only hoặc không khớp MAC | Trong **VirtualBox → Settings → Network**, kiểm tra **Adapter 1** đang dùng **Host-only Adapter** với `vboxnet0` và MAC `CC:82:7F:52:AD:66`. Chạy lại `./simulation/run-sim network`. |
| `Tuyến đến VM chưa được cô lập qua vboxnet0` | Kiểm tra `ip -4 route get 192.168.100.1` không đi qua `via` gateway và `/proc/sys/net/ipv4/ip_forward` bằng `0`. |
| Controller chưa xác nhận chế độ mô phỏng | Chọn **Simulation Robot** trong **Robot Teaching**, rồi chạy lại `./simulation/run-sim check`. |
| `Controller waypoint disagrees with PC FK` | Kiểm tra model robot đang nạp trong AuboPE khớp với `AUBO-i10` (hoặc truyền `--model` tương ứng khi gọi `aubo_demo`). |
| Có một phiên LIDP-Aubo khác đang chạy | Đợi lệnh trước kết thúc rồi thử lại. |

Trên máy chủ, lệnh dưới đây phải hiển thị `dev vboxnet0` và `src 192.168.100.11`.

```bash
ip -4 route get 192.168.100.1
```
