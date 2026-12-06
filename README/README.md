# Hướng Dẫn Sử Dụng Bộ Nguồn Điều Khiển Dòng Điện - Made in LIDP

Hệ thống cấp nguồn dòng điện 2 chiều (bipolar) cho các cuộn dây điện từ (điều khiển nội soi viên nang / cuộn DEMA), gồm các tủ công suất chạy vi điều khiển STM32F411CEU6 giao tiếp qua mạng RS485 với phần mềm điều khiển trên LabVIEW.

---

## 1. Tổng Quan Hệ Thống & Thông Số Kỹ Thuật

| Thông số                                     | Giá trị / Cấu hình                                                                       | Nguồn trong firmware                                                         |
| :------------------------------------------- | :--------------------------------------------------------------------------------------- | :--------------------------------------------------------------------------- |
| **Vi điều khiển & Xung nhịp**                | `STM32F411CEUx`, SYSCLK `100 MHz`                                                        | [Core/Src/main.c](Core/Src/main.c)                                           |
| **Điện áp bus danh định ($V_{\text{bus}}$)** | `48 V` (giới hạn duty $\pm 95\% \approx \pm 45,6\text{ V}$)                              | [Core/Src/control_loop.c](Core/Src/control_loop.c)                           |
| **Tần số PWM & Vòng điều khiển dòng**        | PWM `25 kHz`; vòng lặp PID + Feed-Forward `8,333 kHz` (`DT = 120 µs`)                    | [Core/Src/control_loop.c](Core/Src/control_loop.c)                           |
| **Bộ chuyển đổi ADC**                        | `AD7606` đọc qua `SPI1 + DMA`                                                            | [Core/Src/ad7606.c](Core/Src/ad7606.c)                                       |
| **Ngưỡng bảo vệ quá dòng**                   | $\pm 15,0\text{ A}$ (ngắt PWM ngay lập tức)                                              | [Core/Src/fsm.c](Core/Src/fsm.c)                                             |
| **Truyền thông RS485**                       | Half-Duplex, `115200 bps`, `8-N-1`, trễ quay vòng TX `2 ms`, tối đa 4 tủ (`0x01`–`0x04`) | [Core/Inc/serial.h](Core/Inc/serial.h), [Core/Src/rs485.c](Core/Src/rs485.c) |
| **Màn hình LCD**                             | LCD 16x2 giao tiếp `I2C1` (địa chỉ `0x4E`), cập nhật không chặn CPU mỗi `200 ms`         | [Core/Inc/LCD.h](Core/Inc/LCD.h), [Core/Src/LCD.c](Core/Src/LCD.c)           |

---

## 2. Quy Trình Khởi Động, Đèn LED & Màn Hình LCD

### 2.1. Lưu ý quan trọng khi cấp nguồn
Khi vừa cấp nguồn (`STATE_INIT`), firmware sẽ tự động thực hiện:
1. Khởi tạo LCD (`STARTING...`) và chờ `1000 ms` để nguồn cảm biến ổn định.
2. Thu thập **4096 mẫu ADC** liên tiếp để hiệu chuẩn điểm không (`zero_offset`).

> **Yêu cầu bắt buộc:** Khi bật nguồn cho tủ, cuộn dây và tải phải ở trạng thái **không có dòng điện ($0\text{ A}$)**. Nếu nhiễu quá lớn hoặc dòng không ổn định trong `8000 ms`, tủ sẽ khóa ở trạng thái lỗi và báo lên LCD.

### 2.2. Bảng trạng thái hệ thống (FSM), Đèn LED & LCD

| Trạng thái (`State`) | Mã RS485 | Đèn LED (`PB1` Đỏ / `PB2` Vàng / `PB10` Xanh) | Hiển thị LCD 16x2 | Hành vi PWM |
| :--- | :---: | :--- | :--- | :--- |
| **`STATE_INIT`** | `0` | Cả 3 LED sáng (Đỏ + Vàng + Xanh) | `STARTING...` / `STATE: INIT` | Tắt (`PWM_Stop`) |
| **`STATE_READY`** | `1` | **LED Vàng sáng** (`PB2 = 1`) | Dòng 1: `STATE: READY`<br>Dòng 2: `I: +00.00 A` | Tắt (`PWM_Stop`) |
| **`STATE_RUN`** | `2` | **LED Xanh sáng** (`PB10 = 1`) | Dòng 1: `STATE: RUN`<br>Dòng 2: `I: ±XX.XX A` | Đang điều khiển PID + FF |
| **`STATE_FAULT`** | `3` | **LED Đỏ sáng** (`PB1 = 1`) | Dòng 1: `STATE: FAULT`<br>Dòng 2: `I: ±XX.XX A` | Khóa cứng (`PWM_Stop`) |

### 2.3. Các thông báo lỗi khởi động ADC trên LCD (`ADC INIT ERROR`)
Nếu khởi tạo hoặc hiệu chuẩn điểm 0 thất bại, LCD sẽ dừng ở màn hình `ADC INIT ERROR` kèm chi tiết ở dòng 2:
- `TIMER START ERR`: Lỗi khởi động `TIM1`.
- `ADC OVERRUN` / `ADC BUSY HIGH`: Xung `CONVST` trùng khi AD7606 chưa bận xong hoặc chân `BUSY` (`PA3`) kẹt mức cao.
- `DMA START ERROR` / `SPI ERROR`: Lỗi truyền nhận `SPI1` DMA với AD7606.
- `ADC NO SAMPLES`: Không nhận được mẫu nào từ AD7606 trong lúc hiệu chuẩn.
- `ZERO TOO NOISY`: Biên độ nhiễu 0-A vượt ngưỡng `ZERO_MAX_SPAN` (`128` counts).
- `ZERO DRIFT`: Giá trị trung bình 0-A bị trôi vượt `ZERO_MAX_MEAN_DRIFT` (`8.0` counts).

---

## 3. Hướng Dẫn Vận Hành Trên Giao Diện LabVIEW

### 3.1. Giải thích các cụm chức năng trên Front Panel

1. **Kết nối & Cấu hình Serial (góc trên bên trái):**
   - `VISA RS-485 Resource`: Chọn cổng COM của bộ chuyển đổi USB–RS485 (ví dụ `COM1`, `COMx`).
   - `Serial Settings`: Để đúng chuẩn `baud rate = 115200`, `data bits = 8`, `parity = None`, `stop bits = 1.0`, `flow control = None`.
   - `Number of Nodes`: Số lượng tủ cần đọc/điều khiển liên tục (`1` đến `4`).
   - `Connect` / `STOP`: Bắt đầu hoặc dừng vòng lặp giao tiếp trên LabVIEW.
   - `Loop Time` / `Send Time`: Hiển thị thời gian chu kỳ vòng lặp truyền thông và thời gian gửi lệnh (để theo dõi tốc độ polling).

2. **Cài đặt thông số PID & Thông số tải R/L (`Gains` + nút `Set Gains`):**
   - `Target`: `0` = gửi đồng thời cho tất cả các tủ (**Broadcast**, không chờ phản hồi); `1..4` = gửi đích danh tủ tương ứng (phản hồi `0x91`).
   - `Kp`, `Ki`, `Kd`: Hệ số PID vòng dòng.
   - `R` ($\Omega$), `L` ($\text{mH}$): Điện trở thuần và độ tự cảm của cuộn dây. Firmware tự quy đổi sang hệ số Feed-Forward theo $V_{\text{bus}} = 48\text{ V}$:
     $$K_{\text{ff}} = \frac{R}{48.0}, \qquad K_{\text{ff},L} = \frac{L_{\text{mH}} \times 10^{-3}}{48.0}$$
     *(Nhập `R = 0, L = 0` nếu muốn tắt hoàn toàn khâu Feed-Forward để thử riêng PID).*
   - Bấm **`Set Gains`** để đẩy bộ tham số xuống tủ.

3. **Điều khiển dòng từng tủ (`Individual Setpoint`):**
   - `Current 1` .. `Current 4`: Giá trị dòng đặt (đơn vị Ampe, chấp nhận số dương và số âm, độ phân giải `0,01 A`).
   - `Enable 1` .. `Enable 4`: Nút bật/tắt xuất dòng cho từng tủ (`OFF` = `STATE_READY`, `ON` = `STATE_RUN`).

4. **Phát sóng tự động trên STM32 (`Set Sine Params` + nút `Sine`):**
   - `Target`: Địa chỉ tủ nhận lệnh (`0` = Broadcast, `1..4` = đích danh).
   - `Amplitude`: Biên độ đỉnh–đỉnh $I_{\text{pp}}$ (Ampe, tối đa `30 App`, tức đỉnh $\pm I_{\text{pp}}/2$).
   - `Frequency`: Tần số phát (Hz, tối đa `1000 Hz`).
   - Bấm **`Sine`** để kích hoạt bộ tạo sóng nội bộ ngay trong ngắt `8,333 kHz` của STM32 (không phụ thuộc tốc độ polling RS485).
   - > **Lưu ý dạng sóng:** Firmware hiện tại trong [Core/Src/control_loop.c](Core/Src/control_loop.c) đang phát **xung vuông đối xứng** $\pm I_{\text{pp}}/2$ (duty cycle `50%`). Nếu cần phát sóng sin thuần, chuyển dòng gán `current_setpoint` sang `sine_amplitude * sinf(sine_phase)` và biên dịch lại.

5. **Giám sát (`Values`, `Sent Message`, `Response Message`, Đồ thị `Current 1..4`):**
   - `Slave 01..04 State` / `Temp` / `Current`: Trạng thái chạy, nhiệt độ *(hiện firmware để dự phòng `0`)*, và dòng điện thực tế đo được (Ampe).
   - `Current 1..4` (biểu đồ): Đồ thị dòng điện theo thời gian thực của từng tủ.
   - `Sent Message` / `Response Message`: Chuỗi byte hex vừa gửi và nhận để kiểm tra lỗi giao tiếp.

### 3.2. Trình tự thao tác chuẩn khi chạy thí nghiệm
1. Đảm bảo tải không có dòng, bật nguồn các tủ và đợi LCD hiện **`STATE: READY`** (đèn LED Vàng sáng).
2. Trên LabVIEW: chọn đúng **`VISA RS-485 Resource`**, nhập **`Number of Nodes`**, kiểm tra `115200 / 8 / None / 1.0`.
3. Bấm **`Connect`** để bắt đầu đọc trạng thái. Kiểm tra `Response Message` có dữ liệu trả về và `Loop Time` ổn định.
4. *(Nếu cần chỉnh tải/PID)* Nhập `Target`, `Kp`, `Ki`, `Kd`, `R`, `L` rồi bấm **`Set Gains`**.
5. Vận hành dòng:
   - **Chế độ DC / Bậc thang:** Nhập `Current 1..4`, sau đó bật nút `Enable` tương ứng (đèn LED trên tủ chuyển sang Xanh lá).
   - **Chế độ Xung vuông / Tần số:** Nhập `Target`, `Amplitude` ($I_{\text{pp}}$), `Frequency` (Hz) và bấm **`Sine`**.
6. **Khi kết thúc:** Tắt các nút `Enable` (hoặc tắt `Sine`) để đưa dòng về `0 A` (`STATE_READY`) trước khi bấm **`STOP`** trên LabVIEW và ngắt nguồn tủ.

---

## 4. An Toàn & Xử Lý Lỗi (`STATE_FAULT`)

- **Cắt quá dòng tức thời:** Trong `FSM_Update()` ([Core/Src/fsm.c](Core/Src/fsm.c)), nếu $|I_{\text{feedback}}| > 15,0\text{ A}$, tủ lập tức gọi `PWM_Stop()`, xóa lệnh chạy về `0`, chuyển sang **`STATE_FAULT`** (LED Đỏ sáng, LCD hiển thị `STATE: FAULT`).
- **Quy trình Reset thoát `STATE_FAULT`:**
  1. Kiểm tra nguyên nhân quá dòng / ngắn mạch / chạm tải trước khi chạy lại.
  2. Trên LabVIEW, tắt hết `Enable 1..4` về `OFF` (gửi lệnh `0`) để đặt dòng mong muốn về `0`.
  3. Đảm bảo chân phần cứng **`PB0`** ở mức cao (`GPIO_PIN_SET`) theo điều kiện reset trong [Core/Src/fsm.c](Core/Src/fsm.c) — tủ sẽ tự trở về `STATE_READY` (LED Vàng).
  4. *(Nếu dính `ADC INIT ERROR` lúc mới bật nguồn)* Kiểm tra kết nối AD7606 / nguồn cảm biến dòng và cấp lại nguồn cho tủ.

---

## 5. Cấu Hình & Nạp Firmware Cho Nhiều Tủ

Khi build/nạp firmware bằng STM32CubeIDE cho từng tủ:
1. Mở [Core/Inc/serial.h](Core/Inc/serial.h) và đổi `#define SLAVE_ID` thành ID riêng của tủ (`0x01`, `0x02`, `0x03`, `0x04`).
2. Kiểm tra thông số mặc định trong [Core/Src/control_loop.c](Core/Src/control_loop.c):
   - Mặc định hiện tại: `Kp = 0.55f`, `Ki = 14.6f`, `Kd = 0.0f`, `R = 1.0f`.
   - Độ tự cảm mặc định tự chọn theo ID: `SLAVE_ID == 0x02` dùng `11.55f mH`; các ID khác dùng `11.87f mH`.
3. Nếu vừa chỉnh sửa file từ bên ngoài STM32CubeIDE, chọn project và bấm **`F5` (Refresh)** trước khi Build & Flash.

---

## 6. Tóm Tắt Giao Thức Truyền Thông RS485

Mỗi bản tin có cấu trúc:
```text
[0xAA] [Address] [Command] [Length] [Payload (Length bytes)] [Checksum] [0x0A]
```
- `Checksum` = XOR tất cả các byte từ `Address` đến hết `Payload`.
- Mọi giá trị `float` dùng chuẩn **IEEE-754 32-bit Big-Endian (`SGL`)**.

| Mã lệnh | Tên lệnh | Payload gửi xuống MCU | Phản hồi MCU (`0x80 \| Cmd`) |
| :---: | :--- | :--- | :--- |
| **`0x03`** | Đọc trạng thái (`CMD_READ_STATUS`) | `Length = 0` (rỗng) | `0x83`, `Length = 5`: `[State(1B), Temp(2B), Current*100 int16 BE(2B)]` |
| **`0x10`** | Ghi điều khiển đơn (`CMD_WRITE_CONTROL`) | `Length = 5`: `[State(1B), Reserved(2B), Current*100 int16 BE(2B)]` | `0x90`, `Length = 5` (như trên) |
| **`0x11`** | Cài đặt Gain & R/L (`CMD_SET_GAINS`) | **Mới (`Length = 20`)**: `[R_ohm(4B), L_mH(4B), Kp(4B), Ki(4B), Kd(4B)]`<br>**Cũ (`Length = 16`)**: `[K_ff(4B), Kp(4B), Ki(4B), Kd(4B)]` | Nếu Unicast: `0x91`, `Length = 5`<br>Nếu Broadcast (`0x00`): không phản hồi |
| **`0x12`** | Phát sóng nội bộ (`CMD_SINE_CONTROL`) | `Length = 9`: `[State(1B), I_pp(4B float BE), Freq_Hz(4B float BE)]` | Nếu Unicast: `0x92`, `Length = 5`<br>Nếu Broadcast (`0x00`): không phản hồi |
| **`0x20`** | Điều khiển đồng thời (`CMD_BROADCAST_CONTROL`) | `Length = 12`, Address `0x00`: 4 block × 3 byte `[State(1B), Current*100 int16 BE(2B)]` | Không phản hồi |

---

## 7. Khắc Phục Sự Cố Thường Gặp

- **Tủ báo `ZERO TOO NOISY` / `ZERO DRIFT` khi mới bật:** Đảm bảo không có dòng điện chạy qua cuộn dây trong lúc khởi động và nguồn cấp cho mạch đo dòng (shunt/cảm biến) đã ổn định.
- **Bấm `Set Gains` hoặc `Sine` nhưng tủ không nhận lệnh:** Kiểm tra trên LabVIEW các số thực gửi đi phải ép kiểu **`SGL` (32-bit float Big-Endian)** và đúng `Length` (`20` hoặc `16` cho `0x11`; `9` cho `0x12`).
- **`Loop Time` tăng đột biến (ví dụ từ `5–11 ms` vọt lên `35+ ms`):**
  1. Kiểm tra trong Windows Device Manager → USB Serial Port → *Port Settings → Advanced*: đặt **Latency Timer = `1 ms`**.
  2. Nếu chỉ bị khi đang chạy dòng lớn: kiểm tra nhiễu EMI từ dây công suất ghép sang cáp RS485 hoặc dây I2C LCD (gây mất gói/timeout).
  3. Kiểm tra nút `Set Gains` trên LabVIEW không bị kẹt ở trạng thái nhấn giữ liên tục và nhánh đọc phản hồi `0x91` đọc đủ `11 byte`.
- **Dòng không đạt đủ biên độ ở tần số cao:** Kiểm tra giới hạn điện áp nguồn bus theo công thức tải R–L:
  $$V_{\text{peak}} = \sqrt{(R \cdot I_{\text{peak}})^2 + (2\pi f L \cdot I_{\text{peak}})^2} \le 0,95 \cdot V_{\text{bus}} \approx 45,6\text{ V}$$
  Nếu $V_{\text{peak}}$ vượt $45,6\text{ V}$, cần giảm tần số/biên độ hoặc nâng điện áp nguồn DC bus phần cứng.
