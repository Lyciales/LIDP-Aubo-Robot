# Hướng dẫn chạy mô phỏng LIDP-Aubo

LIDP-Aubo chạy trên máy chủ Linux và kết nối qua TCP/IP với AuboPE trong máy ảo **AUBO Controller Clonezilla** để điều khiển mô hình **AUBO-i10**. Tập lệnh nằm trong `simulation/` và build chương trình bằng SDK Linux của project.

## 1. Mở máy ảo và chọn chế độ mô phỏng

1. Mở **VirtualBox**, chọn **AUBO Controller Clonezilla** và nhấn **Start** nếu máy ảo đang tắt. Nếu danh sách chưa có máy ảo, dùng **Machine → Add** và chọn `simulation/vm/AUBO Controller Clonezilla/AUBO Controller Clonezilla.vbox`. Thư mục này cũng chứa đĩa `AUBO Controller.vdi` và được loại khỏi Git.
2. Đợi Ubuntu khởi động và AuboPE mở. Nếu đang ở màn hình desktop, mở biểu tượng **AUBOPE**.
3. Trong AuboPE, mở **Robot Teaching**. Ở mục **Work Mode**, xác nhận **Simulation Robot** đang được chọn và mô hình 3D xuất hiện.

## 2. Thiết lập TCP/IP và kiểm tra kết nối

Mở Terminal **trên máy Linux chủ** và chạy từ thư mục gốc của project. Adapter 1 của VM dùng mạng **Host-only** `vboxnet0`. Máy chủ có IP `192.168.100.11/24`, còn AuboPE lắng nghe trên `192.168.100.1:8899`.

```bash
./simulation/run-sim network
./simulation/run-sim check
```

Tập lệnh dùng NetworkManager để kích hoạt cấu hình **LIDP-Aubo Simulation** khi thiếu tuyến. Khi kết nối thành công, chương trình in `Connected: true` và `Controller work mode: Simulation Robot`. Lệnh đọc góc khớp, đối chiếu động học thuận với controller và tính góc khớp cho điểm đích. Tay máy ảo giữ nguyên vị trí trong bước kiểm tra này.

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
| `spiral` | Hai vòng xoắn ốc trong mặt phẳng XY. Bán kính tăng từ 15 lên 60 mm. Độ cao Z và hướng đầu công tác giữ cố định. |
| `helical_rot` | Hai vòng xoắn ốc không gian bán kính 45 mm, cao tổng cộng 100 mm. Biên độ roll, pitch và yaw lần lượt là ±8°, ±10° và ±12° so với hướng đầu công tác lúc bắt đầu đường xoắn. |
| `singular` | Tiến đến điểm kỳ dị cổ tay tại `J5 = 0°` từ `J5 = ±25°`, tùy phía cổ tay ban đầu. Chương trình giải IK ở từng waypoint với nghiệm trước làm mốc, kiểm tra nhánh nghiệm, giữ tại điểm kỳ dị 0,5 giây và đọc lại góc J5 từ AuboPE. |
| `figure8` | Bám một vòng hình số 8 rộng 80 mm, cao 50 mm trong mặt phẳng XY. Độ cao Z và hướng đầu công tác giữ cố định. |
| `linear_rpy` | Bám đoạn thẳng dịch `(+70, -30, +50) mm` theo XYZ. Roll, pitch và yaw lần lượt thay đổi `(+12°, -8°, +15°)` so với hướng đầu công tác tại đầu đoạn. |

Bộ chạy dùng chung kiểm tra trước các chặng tiếp cận, bám đường và quay về tư thế ban đầu. Khi chạy, chương trình gửi góc khớp qua TCP2Can với chu kỳ mục tiêu 5 ms và so sánh mẫu vị trí, hướng do AuboPE trả về với waypoint gần nhất trên đường đã lập. `PASS` yêu cầu nhận mẫu ở cả 10 đoạn của đường đi, sai số bám không quá 5 mm và 2°, sai số ở các điểm dừng không quá 1 mm và 0,1°, cùng sai số từng khớp ở điểm dừng không quá 0,1°.

Thêm `--dry-run` để lập và kiểm tra quỹ đạo từ tư thế hiện tại của VM mà không di chuyển. Thêm `--offline` để kiểm tra từ tư thế 6 khớp bằng 0 mà không cần mở VM. Mã nguồn các kịch bản nằm trong [`src/sim_src/`](../src/sim_src/). `run-sim` tự chạy `make sim` để build từ mã nguồn đó.

### Kiểm tra lỗi offline

```bash
./simulation/run-sim fault_checks
```

Bài thử xác nhận IK từ chối đích ngoài tầm với và quaternion không hợp lệ. Nó cũng xác nhận streamer gửi 0 điểm khi quỹ đạo vượt giới hạn góc, vượt vận tốc giữa hai mẫu, có bước thời gian không hợp lệ hoặc controller chưa kết nối. Lệnh chạy hoàn toàn offline và trả mã khác 0 nếu một trong các kiểm tra không đạt.

### Bài thử dịch chuyển 30 mm

```bash
./simulation/run-sim check-200hz
./simulation/run-sim tcp2can
```

`check-200hz` tạo và kiểm tra quỹ đạo ở chế độ dry-run. `tcp2can` gửi các điểm khớp qua SDK **TCP2CANBUS** theo chu kỳ **5 ms**. Quan sát mô hình 3D trong AuboPE khi đầu công tác đi **30 mm theo trục Z** rồi quay về. Khi tư thế duỗi thẳng khiến điểm đích phía trên nằm ngoài tầm với, bài thử chọn điểm thấp hơn 30 mm.

Kiểm tra `Stream OUT: ok=true`, `Stream BACK: ok=true` và hai dòng `Stream ... endpoint`. Bài thử TCP2Can đạt khi mỗi lượt gửi đủ điểm, sai số ở điểm dừng đáp ứng các ngưỡng trên và lệnh trả mã 0.

Bài thử giữ kiểm tra quỹ đạo trên PC, truy vấn trạng thái an toàn và callback sự kiện của AuboPE. Truy vấn buffer MAC của phần cứng được bỏ qua khi chạy với VM vì AuboPE hết thời gian chờ ở lệnh này.

Để chạy cùng bài thử bằng **JointMove**, dùng `./simulation/run-sim move`.

## 4. Ma trận module

### Sourcecode mô phỏng và khởi chạy

| Module | Vai trò | Gọi hoặc trả về |
| --- | --- | --- |
| [`simulation/run-sim`](../simulation/run-sim) | Kiểm tra tuyến host-only, MAC và cổng SDK. Khóa phiên chạy và đặt thời hạn cho lệnh. | Gọi `aubo_sim` cho các kịch bản và `aubo_demo` cho bài thử 30 mm. |
| [`src/sim_src/main.cpp`](../src/sim_src/main.cpp) | Đọc tham số, chọn kịch bản và so sánh kết quả của `fault_checks` với các lỗi mong đợi. | Gọi `runPlannedMotion` cho các kịch bản chuyển động. |
| [`src/sim_src/scenarios.cpp`](../src/sim_src/scenarios.cpp) và [`scenarios.hpp`](../src/sim_src/scenarios.hpp) | Định nghĩa hình học, tư thế mốc và thời gian giữ tại điểm kỳ dị. | Gọi bộ lập quỹ đạo dùng chung và trả về các chặng tiếp cận, bám đường và quay về. |

### Sourcecode xử lý dùng chung

| Module | Trách nhiệm | Xử lý khi phát hiện lỗi |
| --- | --- | --- |
| [`motion_execution`](../src/motion_execution.cpp) | Điều phối các chặng, đối chiếu FK ban đầu, kiểm tra điểm nối và đánh giá phản hồi waypoint. | Từ chối chạy khi kiểm tra trước thất bại. Báo tên chặng và nguyên nhân nếu không đọc được điểm dừng hoặc sai số vượt ngưỡng. |
| [`trajectory_gen`](../src/trajectory_gen.cpp) | Sinh quỹ đạo S-curve, lấy mẫu đường Cartesian, chọn nghiệm IK liên tục và kiểm tra vận tốc, gia tốc, jerk. | Từ chối dữ liệu không hợp lệ, báo waypoint không giải được IK hoặc đường đi vượt giới hạn. |
| [`aubo_ik`](../src/aubo_ik.cpp) | Tính FK, giải IK, kiểm tra dữ liệu pose và tính sai số hướng. | Trả kết quả IK thất bại khi pose không hợp lệ hoặc đích nằm ngoài tầm với. |
| [`safety_guard`](../src/safety_guard.cpp) | Kiểm tra góc khớp, bước vận tốc, vùng làm việc, va chạm và trạng thái an toàn từ controller. | Trả về điều kiện bị vi phạm để streamer chặn waypoint hoặc dừng lượt gửi. |
| [`tcp2can_streamer`](../src/tcp2can_streamer.cpp) | Kiểm tra trước từng waypoint, gửi theo chu kỳ đặt và giám sát trạng thái trong lúc stream. | Từ chối bắt đầu nếu đăng ký callback bắt buộc thất bại. Dừng gửi khi đọc trạng thái bắt buộc thất bại, có sự kiện an toàn hoặc SDK từ chối waypoint. Báo lỗi nếu không thoát được chế độ TCP2Can. |
| [`joint_controller`](../src/joint_controller.cpp) | Bọc SDK AUBO cho đăng nhập, đọc waypoint, gửi lệnh, bật phản hồi và đóng phiên. | Báo lỗi từ SDK và từ chối dữ liệu khớp hoặc pose phản hồi không hợp lệ. |
| [`src/main.cpp`](../src/main.cpp) | Điểm vào của `aubo_demo` cho JointMove, TCP2Can và bộ test `make test`. | Dùng các module chung và trả mã lỗi cho trình gọi. |

Khi chạy một đường bám, `run-sim` gọi `aubo_sim`, sau đó `motion_execution` kiểm tra kế hoạch và điều phối `tcp2can_streamer`. Streamer đọc trạng thái và gửi góc khớp qua `joint_controller`. Kết nối phản hồi riêng đọc các waypoint từ AuboPE để đối chiếu với quỹ đạo đã lập.

## 5. Xử lý lỗi thường gặp

| Hiện tượng | Cách xử lý |
| --- | --- |
| Không mở được cổng SDK `8899` | Kiểm tra VM đang chạy và AuboPE đã mở, rồi chạy lại `./simulation/run-sim check`. |
| Thiếu tuyến host-only hoặc không khớp MAC | Trong **VirtualBox → Settings → Network**, kiểm tra **Adapter 1** đang dùng **Host-only Adapter** với `vboxnet0` và MAC `CC:82:7F:52:AD:66`. Chạy lại `./simulation/run-sim network`. |
| Controller chưa xác nhận chế độ mô phỏng | Chọn **Simulation Robot** trong **Robot Teaching**, rồi chạy lại `./simulation/run-sim check`. |
| Có một phiên LIDP-Aubo khác đang chạy | Đợi lệnh trước kết thúc rồi thử lại. |

Trên máy chủ, lệnh dưới đây phải hiển thị `dev vboxnet0` và `src 192.168.100.11`.

```bash
ip -4 route get 192.168.100.1
```
