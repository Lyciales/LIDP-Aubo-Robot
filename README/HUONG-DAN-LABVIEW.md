# Điều khiển robot AUBO bằng LabVIEW

```text
LabVIEW (giao diện)  ──TCP 127.0.0.1:5005──>  aubo_server  ──TCP2CAN 200 Hz──>  Controller / Robot
chọn điểm, jog, STOP                          IK, làm mượt, kiểm tra an toàn
```

LabVIEW chỉ gửi **điểm đích**. Mọi thứ cần đúng nhịp 5 ms nằm trong `aubo_server`. Một giao diện LabVIEW duy nhất có hai chế độ:

| Chế độ | Cách dùng | Dùng khi |
| :--- | :--- | :--- |
| **Path** | Gửi cả danh sách điểm → server tính và kiểm tra → bấm Run | Quỹ đạo biết trước |
| **Stream** | Bật stream → gửi điểm đích bất cứ lúc nào, robot bám theo | Jog, joystick, bám theo camera/cảm biến |

---

## 1. Chạy server

```powershell
mingw32-make server
```

| Lệnh | Chế độ | Robot có chạy? |
| :--- | :--- | :--- |
| `.\build\aubo_server.exe` | `SIM`: mô phỏng trong server, không cần controller | Không. **Dùng để dựng giao diện** |
| `.\build\aubo_server.exe --ip 192.168.1.110` | `READONLY`: đọc vị trí thật, kiểm tra đường đi | Không (`RUN` và `STREAM START` bị từ chối) |
| `.\build\aubo_server.exe --ip 192.168.100.1 --move --require-simulator` | `SIMULATOR`: AuboPE | Robot ảo |
| `.\build\aubo_server.exe --ip 192.168.1.110 --move --real --floor-z 0.15 --payload 0.5 --reduced` | `REAL` | **Có** |

`--move` mà không có `--real` sẽ chuyển controller sang chế độ Simulation. Xem mọi tùy chọn bằng `.\build\aubo_server.exe --help`. Tắt server bằng `Ctrl+C`.

## 2. Quy ước

- **Pose** = `x y z rx ry rz`: mm và độ, hệ tọa độ đế robot, `R = Rz·Ry·Rx`.
- Pose là của **mặt bích** (đầu khớp 6), **chưa cộng chiều dài tool**. Tường ảo sàn cũng chỉ biết đến mặt bích: nếu có gắn tool, đặt `--floor-z` = độ cao sàn + chiều dài tool.
- Tốc độ mặc định 50 mm/s và 10 °/s, tối đa 250 mm/s và 45 °/s. Giới hạn khớp (`--vel`, `--acc`) có thể làm robot chạy chậm hơn.
- Chế độ Stream: mỗi điểm đích chỉ được cách vị trí hiện tại tối đa **200 mm và 45°**.
- Đang chạy mà server không nhận lệnh nào trong **1 giây** thì robot dừng êm (watchdog). Mất kết nối cũng dừng.

## 3. Giao thức

Mỗi yêu cầu là **một dòng** (kết thúc bằng CR LF) và nhận **đúng một dòng** trả lời, bắt đầu bằng `OK` hoặc `ERR <lý do>`. Số dùng **dấu chấm** thập phân. Lệnh đầu tiên sau khi kết nối phải là `HELLO`.

| Lệnh | Trả lời khi thành công | Ghi chú |
| :--- | :--- | :--- |
| `HELLO` | `OK aubo_server 1 AUBO-i10 SIM` | Từ cuối là chế độ server |
| `STATE` | `OK <trạng_thái> x y z rx ry rz j1 j2 j3 j4 j5 j6 <tiến_độ_%> <thông_báo>` | Khi đang chạy là vị trí **lệnh**, không phải đo |
| `SPEED 50 10` | `OK 50 10` | mm/s, °/s. Hủy đường đi đã tính |
| `PATH STOP x y z rx ry rz …` | `OK <số_mẫu> <thời_gian_s> <hệ_số_tốc_độ>` | Dừng tại từng điểm. Robot **chưa** chạy |
| `PATH SMOOTH x y z rx ry rz …` | như trên | Chạy liên tục, bo tròn góc (không đi đúng qua đỉnh góc) |
| `RUN` | `OK` | Chạy đường đã tính |
| `STREAM START` | `OK` | Chờ `STATE` báo `STREAMING` rồi mới gửi `TARGET` |
| `TARGET x y z rx ry rz` | `OK` | Bị từ chối thì điểm đích cũ vẫn giữ nguyên |
| `JTARGET j1 j2 j3 j4 j5 j6` | `OK` | Góc khớp (độ). Mỗi khớp đi riêng tới đích, tốc độ = `deg/s` của `SPEED`. Mỗi lần lệch tối đa 30° so với vị trí hiện tại. Chuyển qua lại với `TARGET` không bị giật. Bị từ chối thì đích cũ giữ nguyên |
| `STREAM STOP` / `STOP` | `OK` | Giảm tốc rồi dừng |
| `PING` | `OK` | |

`SMOOTH` bo góc càng nhiều khi tốc độ càng cao: một góc vuông bị cắt khoảng **4 mm ở 50 mm/s**, 7 mm ở 100 mm/s và **44 mm ở 250 mm/s** (với tốc độ xoay mặc định). Cần đi đúng qua điểm thì dùng `STOP` hoặc giảm `SPEED`. Việc kiểm tra an toàn áp dụng trên đường đã bo.

Đường đi bắt đầu từ vị trí hiện tại của robot, gồm các đoạn thẳng, tối đa 2000 điểm và 600 s. `hệ_số_tốc_độ` < 1 nghĩa là server đã giảm tốc để không vượt giới hạn khớp.

**Trạng thái:** `IDLE`, `PLANNED`, `STARTING` (đang cấp nguồn/nhả phanh), `MOVING`, `STREAMING`, `STOPPING`. Khi về `IDLE`, phần thông báo cho biết kết quả: `done`, `stopped by …` hoặc `FAULT: …`.

---

## 4. Cấu trúc project LabVIEW

Tạo thư mục `LabVIEW/` và project `AuboControl.lvproj` (File → Create Project → Blank Project):

```text
AuboControl.lvproj
├── Main.vi                      giao diện duy nhất
├── Controls/                    (đều là Type Def)
│   ├── QueueItem.ctl            cluster { Action: enum, Line: string }
│   └── RobotState.ctl           cluster { State: string, Pose: DBL[], Joints: DBL[], Progress: DBL, Message: string }
└── SubVIs/
    ├── Aubo_Command.vi          gửi 1 dòng, nhận 1 dòng (mọi giao tiếp đi qua đây)
    ├── Aubo_Connect.vi
    ├── Aubo_Disconnect.vi
    ├── Aubo_ReadState.vi
    ├── Aubo_FormatPose.vi
    ├── Aubo_BuildPathLine.vi
    └── Aubo_JoystickTarget.vi   (tùy chọn)
```

`Action` là enum gồm đúng 4 mục theo thứ tự: `Connect`, `Send`, `Disconnect`, `Exit`.

Làm theo thứ tự dưới đây. Mỗi subVI chạy thử được ngay khi server đang ở chế độ `SIM`. Subvi nào cũng nối `error in` → các hàm → `error out`.

## 5. Các subVI

### 5.1 `Aubo_Command.vi`

| Đầu vào | Đầu ra |
| :--- | :--- |
| `connection ID` (TCP refnum), `Command` (string), `timeout ms` (I32, mặc định 2000), `error in` | `connection ID out`, `OK?` (bool), `Reply` (string), `error out` |

1. **Concatenate Strings**: `Command` + **Carriage Return Constant** + **Line Feed Constant**.
2. **TCP Write**: `connection ID`, chuỗi vừa ghép, `timeout ms`.
3. **TCP Read**: chuột phải đầu `mode` → Create Constant → chọn **CRLF**; `bytes to read` = 4096; `timeout ms`.
4. **Trim Whitespace** trên `data out` → `Reply`.
5. **String Subset** (offset 0, length 2) → **Equal?** `"OK"` → `OK?`.

`ERR` **không** phải lỗi LabVIEW: giữ `error out` sạch để vòng giao tiếp không đứt. Chỉ lỗi TCP mới vào error cluster.

Để VI này ở chế độ **non-reentrant** (mặc định). Chỉ một vòng lặp được gọi nó, nếu không câu hỏi và câu trả lời sẽ lẫn nhau.

### 5.2 `Aubo_Connect.vi`

Vào: `address` (mặc định `127.0.0.1`), `port` (U16, 5005), `error in`. Ra: `connection ID`, `Server info` (string), `error out`.

**TCP Open Connection** (timeout 3000) → `Aubo_Command` với `HELLO` → `Reply` ra `Server info`.

### 5.3 `Aubo_Disconnect.vi`

`Aubo_Command` với `STOP` → **TCP Close Connection**. Đặt **Clear Errors.vi** sau cùng, vì ngắt kết nối khi server đã tắt là bình thường.

### 5.4 `Aubo_FormatPose.vi`

Vào: `Pose` (mảng DBL 6 phần tử). Ra: `Text` (string).

**Index Array** (kéo ra 6 đầu ra) → **Format Into String** với format:

```text
%.;%.4f %.4f %.4f %.4f %.4f %.4f
```

`%.;` ép dấu chấm thập phân, kể cả khi Windows đang dùng dấu phẩy. **Đừng bỏ nó.**

### 5.5 `Aubo_ReadState.vi`

Vào: `connection ID`, `error in`. Ra: `connection ID out`, `RobotState`, `error out`.

1. `Aubo_Command` với `STATE`.
2. Case Structure theo `OK?`. Trong case TRUE dùng **Scan From String** trên `Reply`, format:

```text
%.;OK %s %f %f %f %f %f %f %f %f %f %f %f %f %f
```

3. Đầu ra theo thứ tự: 1 string (`State`), 6 số (`Build Array` → `Pose`), 6 số (`Build Array` → `Joints`), 1 số (`Progress`). Đầu ra **remaining string** qua **Trim Whitespace** là `Message`.
4. **Bundle By Name** vào `RobotState`. Case FALSE: `State` = `"?"`, `Message` = `Reply`.

Các đầu ra số của Scan From String phải là DBL (nối một hằng DBL vào đầu `default value`).

### 5.6 `Aubo_BuildPathLine.vi`

Vào: `Path` (mảng DBL 2D, N hàng × 6 cột), `Smooth?` (bool). Ra: `Line` (string).

1. **Select**: `Smooth?` → `"PATH SMOOTH"` / `"PATH STOP"` làm giá trị đầu của shift register.
2. **For Loop** auto-index `Path` (mỗi vòng một hàng) → `Aubo_FormatPose`.
3. **Concatenate Strings**: shift register + `" "` + `Text` → shift register → `Line`.

---

## 6. `Main.vi`

### 6.1 Front panel

```text
┌ Kết nối ───────────────────────────────────────────────────────────────┐
│ Address [127.0.0.1]  Port [5005]  (Connect) (Disconnect)  Server info: …│
├ Trạng thái ────────────────┬ Mode (Tab Control) ───────────────────────┤
│ State:    IDLE             │ [ Path ] [ Stream ]                       │
│ Pose:     x y z rx ry rz   │  Path:   Path (mảng 2D N×6)               │
│ Joints:   j1 … j6          │          [x] Smooth                       │
│ Progress: ▓▓▓▓░░░░         │          (Add current) (Load CSV)         │
│ Message:  …                │          (Save CSV) (Clear)               │
│ mm/s [50]  °/s [10]        │          (Plan)  (RUN)  Plan result: …    │
│ (Apply speed)              │  Stream: (Start stream) (Stop stream)     │
│                            │          Target (mảng 6)                  │
│ Last reply: …              │          Step mm [5]  Step ° [2]          │
│                            │          Jog: X− X+ Y− Y+ Z− Z+           │
│        ███ STOP ███        │               RX− RX+ RY− RY+ RZ− RZ+     │
└────────────────────────────┴───────────────────────────────────────────┘
(Quit)
```

- Đặt tên (label) đúng như trên, các case bên dưới dùng theo tên đó.
- Mọi nút: Mechanical Action = **Latch When Released**. Riêng **STOP**: **Latch When Pressed**. Các nút **jog**: **Switch When Pressed** (nút Latch không được ghi bằng local variable, LabVIEW báo lỗi "Boolean latch action is incompatible with local variables"; xem mục 6.5 bước 5).
- Nút STOP to, màu đỏ, nằm **ngoài** Tab Control để chế độ nào cũng bấm được. Gán phím tắt: chuột phải → Advanced → Key Navigation → `Escape`.
- `Jog` là **một cluster** gồm 12 nút bool, đúng thứ tự `X−, X+, Y−, Y+, Z−, Z+, RX−, RX+, RY−, RY+, RZ−, RZ+` (chuột phải viền cluster → Reorder Controls In Cluster để kiểm tra).

### 6.2 Kiến trúc block diagram

Hai vòng lặp song song, nối với nhau bằng một queue:

```text
Obtain Queue (QueueItem) ──┬──> [1] UI loop:   While ─ Event Structure ─ Enqueue Element
                           │
                           └──> [2] Comm loop: While ─ Dequeue (50 ms) ─ thực hiện ─ đọc STATE
                                      Shift registers: connection ID, Connected?, Previous state
Release Queue sau khi cả hai vòng kết thúc
```

**Chỉ vòng [2] được dùng TCP.** Vòng [1] chỉ đưa việc vào queue, nên giao diện không bị đơ và các lệnh không chen nhau.

### 6.3 Vòng [1]: các Event case

| Event | Việc làm |
| :--- | :--- |
| `Connect`: Value Change | Enqueue `{Connect, ""}` |
| `Disconnect`: Value Change | Enqueue `{Disconnect, ""}` |
| `STOP`: Value Change | **Enqueue Element At Opposite End** `{Send, "STOP"}` (chen lên đầu hàng) |
| `Mode` (tab): Value Change | Giống STOP: đổi chế độ luôn dừng trước |
| `Apply speed` | Format Into String `%.;SPEED %.1f %.1f` → Enqueue `{Send, …}` |
| `Plan` | `Aubo_BuildPathLine` → Enqueue `{Send, Line}` |
| `RUN` | Enqueue `{Send, "RUN"}` |
| `Add current` | **Build Array**(`Path`, `RobotState.Pose`) → `Path` (thêm 1 hàng) |
| `Load CSV` | **Read Delimited Spreadsheet.vi**, delimiter `,`, format `%.;%f` → `Path` |
| `Save CSV` | **Write Delimited Spreadsheet.vi**, delimiter `,`, format `%.;%.4f` |
| `Clear` | Ghi mảng 2D rỗng vào `Path` |
| `Start stream` | Enqueue `{Send, "STREAM START"}` |
| `Stop stream` | Enqueue `{Send, "STREAM STOP"}` |
| `Jog`: Value Change | Xem 6.5 |
| `Quit` hoặc `Panel Close?` | Enqueue `{Exit, ""}` rồi dừng vòng [1]. Với `Panel Close?`, nối TRUE vào `discard?` |

File CSV: mỗi dòng 6 số `x,y,z,rx,ry,rz`, không có dòng tiêu đề.

### 6.4 Vòng [2]: giao tiếp

Mỗi vòng lặp làm lần lượt:

**Bước A.** **Dequeue Element** với `timeout` = 50 ms. Nếu `timed out?` = FALSE, Case theo `Action`:

- `Connect`: `Aubo_Connect` → lưu `connection ID`, `Connected?` = TRUE, hiện `Server info`. Nếu chế độ là `REAL`, đổi màu `Server info` sang đỏ.
- `Send`: nếu `Connected?`: `Aubo_Command` với `Line`, `timeout ms` = **10000** → hiện `Reply` vào `Last reply`. Nếu `Line` bắt đầu bằng `PATH`, hiện thêm vào `Plan result`.
- `Disconnect`: `Aubo_Disconnect`, `Connected?` = FALSE.
- `Exit`: `Aubo_Disconnect` rồi dừng vòng lặp.

**Bước B** (chạy ở mọi vòng, kể cả sau bước A, nếu `Connected?`):

1. `Aubo_ReadState` → cập nhật các indicator.
2. Nếu `State` = `STREAMING` **và** `Previous state` ≠ `STREAMING`: ghi `RobotState.Pose` vào `Target` (local variable). **Chưa gửi gì ở vòng này.**
3. Còn nếu `State` = `STREAMING`: `Aubo_FormatPose(Target)` → ghép `"TARGET "` → `Aubo_Command`. Nếu `OK?` = FALSE, hiện `Reply` vào `Last reply` và ghi `RobotState.Pose` lại vào `Target`.
4. Lưu `State` vào `Previous state`.

> **Bước 2 bắt buộc phải có.** Nếu không đặt `Target` bằng vị trí hiện tại khi bắt đầu stream, robot sẽ chạy ngay tới giá trị cũ còn nằm trên giao diện.

**Bước C.** Bật/tắt nút theo trạng thái bằng Property Node `Disabled` (0 = bật, 2 = mờ):

| Nút | Chỉ bật khi `State` là |
| :--- | :--- |
| `Apply speed`, `Plan`, `Start stream` | `IDLE`, `PLANNED` |
| `RUN` | `PLANNED` |
| `Stop stream`, `Jog` | `STREAMING` |
| `STOP` | luôn bật khi `Connected?` |

Không disable cả Tab Control.

**Lỗi TCP:** nếu error cluster báo lỗi ở bước A hoặc B: hiện lỗi vào `Last reply`, đặt `Connected?` = FALSE, rồi **Clear Errors** để vòng lặp vẫn sống và có thể Connect lại.

### 6.5 Jog (chế độ Stream)

Trong event `Jog`: Value Change:

1. **Cluster To Array** → **Search 1D Array** tìm `TRUE` → `i`. Nếu `i` < 0 thì bỏ qua.
2. **Quotient & Remainder**(`i`, 2) → `axis` = thương, số dư 0 → dấu −1, số dư 1 → dấu +1.
3. `step` = `Step mm` nếu `axis` < 3, ngược lại `Step °`.
4. **Index Array**(`Target`, `axis`) + dấu × `step` → **Replace Array Subset** → `Target`.
5. Ghi hằng cluster 12 FALSE vào `Jog` (local variable) để nhả nút. Event chỉ đọc `NewVal` nên nút Switch không tự nhả. Ghi bằng local variable không kích hoạt lại event.

Mỗi lần bấm dịch điểm đích một bước; vòng [2] tự gửi đi. Bạn cũng có thể sửa trực tiếp `Target`, hoặc ghi `Target` từ nguồn khác (camera, cảm biến): chỉ cần ghi vào local variable, **không gọi TCP ở nơi khác**.

### 6.5b Jog theo khớp (chế độ Stream)

Thêm cụm bool **`JointJog`** (12 nút `J1−, J1+ … J6−, J6+`, **Switch When Pressed**; không đặt tên `Joints` vì trùng indicator `Joints`), mảng `JTarget` (6 số, độ) và bool `Joint mode?` (FALSE = đang jog Descartes, TRUE = đang jog khớp).

- Event `JointJog`: Value Change: copy nội dung case `Jog` rồi nối lại `NewVal`. Trong Formula Node đặt `step = 2.0` và `axis = floor(button / 2.0)`. Formula Node chia theo số thực nên `axis = button / 2` làm tròn 1,5 thành 2, 3,5 thành 4, 5,5 thành 6 và các nút Y+, Rx+, Rz+ bị lệch trục; phải dùng `floor` (áp dụng cả cho case `Jog`). Đưa mảng vào Formula Node qua một Case Structure theo `Joint mode?`: FALSE → indicator `Joints` hiện tại, TRUE → `JTarget`. Kết quả ghi vào `JTarget`, ghi 12 FALSE vào `JointJog`, ghi TRUE vào `Joint mode?`. Không đồng bộ như vậy thì `JTarget` còn giá trị cũ và robot sẽ bị kéo ngược về chỗ cũ.
- Event `Jog`: Value Change (6.5): làm tương tự theo chiều ngược lại: Case Structure theo `Joint mode?`: TRUE → indicator `Pose` hiện tại, FALSE → `Target`. Ghi FALSE vào `Joint mode?`.
- Vòng [2], bước B.1 (vừa vào `STREAMING`): ghi `RobotState.Joints` vào `JTarget` cùng lúc với `Pose` → `Target`, ghi FALSE vào `Joint mode?`.
- Vòng [2], bước B.3: dùng hai node **Select** theo `Joint mode?`: một cho chuỗi (`"JTARGET"` / `"TARGET"`), một cho mảng (`JTarget` / `Target`), rồi `Aubo_FormatPose` và `Aubo_Command` như cũ. `Aubo_FormatPose` chỉ nối 6 số bằng `%.4f` nên dùng được cho cả hai. **Chỉ gửi một lệnh mỗi vòng.**
- Nếu bị từ chối (`OK?` = FALSE): hiện `Reply` vào `Last reply` và ghi lại `Pose` → `Target`, `Joints` → `JTarget`.

### 6.6 Joystick (tùy chọn): `Aubo_JoystickTarget.vi`

Dùng các VI trong **Connectivity → Input Device Control** (Initialize Joystick, Acquire Input Data). Gọi trong vòng [2], trước bước B.3, khi `State` = `STREAMING`:

Với mỗi trục `i` (0…5):

```text
v      = giá trị joystick đã chuẩn hóa về −1…+1, coi |v| < 0.15 là 0
t      = Target[i] + v * rate * 0.05          (rate: 50 mm/s cho x y z, 10 °/s cho rx ry rz)
lead   = 20 (mm) cho x y z, 5 (°) cho rx ry rz
diff   = t − Pose[i]
nếu i ≥ 3:  diff = diff − 360 * round(diff / 360)      (góc quay vòng ±180°)
Target[i] = Pose[i] + min(max(diff, −lead), +lead)
```

Giới hạn `lead` giữ cho điểm đích không chạy xa trước robot, nên thả cần là robot dừng gần như ngay. Nên thêm một nút "giữ để cho phép" (deadman) trên joystick.

---

## 7. Thứ tự chạy thử

1. **`SIM`**: Connect → thấy `State = IDLE` và pose cập nhật.
2. Path: `Add current`, sửa x thêm 50 → `Add current`… → `Plan` → `RUN`. Thử bấm `STOP` giữa chừng.
3. Stream: `Start stream` → jog từng trục → `Stop stream`.
4. Thử đổi tab lúc đang chạy (robot phải dừng) và Abort VI lúc đang chạy (robot phải dừng).
5. **`READONLY`** với robot thật: so pose trên LabVIEW với teach pendant (khi pendant đang chọn mặt bích, không chọn tool). `x y z` phải khớp; quy ước góc `rx ry rz` **chưa được đối chiếu** với pendant nên hãy so cả góc trước khi nhập điểm theo số trên pendant. `Plan` thử đường đi.
6. **`SIMULATOR`** (AuboPE) nếu có.
7. **`REAL`**: dọn trống vùng làm việc, **cầm sẵn E-stop**, dùng `--reduced`, `SPEED 20 5`, di chuyển 20–30 mm trước. Sau mỗi lần chạy, xem thông báo `tick avg … max …`: `avg` phải xấp xỉ 5.00 ms.

**Nút STOP trên LabVIEW không thay thế được nút E-stop.**

## 8. Sự cố thường gặp

| Hiện tượng | Nguyên nhân / cách xử lý |
| :--- | :--- |
| TCP Open Connection lỗi 63 | Server chưa chạy hoặc sai cổng |
| Lỗi 56 (timeout) hoặc không kết nối được lần hai | Server chỉ phục vụ một client; đóng VI cũ trước |
| Lỗi 66 (server đóng kết nối) | Chưa gửi `HELLO`, hoặc im lặng quá 60 s |
| `ERR … not a number` | Thiếu `%.;` trong format string |
| `ERR target too far` | Nhập nhầm mét thay vì mm, hoặc `Target` chưa được khởi tạo |
| `stopped: no command from the client (watchdog)` | Vòng [2] bị chậm hơn 1 s: đang bật Highlight Execution, hoặc có dialog trong vòng [2] |
| `ERR busy` | Robot đang chạy; bấm STOP trước |
| `FAULT: robot moved since the path was planned` | Robot đã dịch sau khi `Plan`; bấm `Plan` lại |
| `FAULT: …` khác | Xem cửa sổ server; kiểm tra teach pendant trước khi chạy tiếp |

## 9. Giới hạn cần biết

- Tọa độ chưa tính tool (TCP offset) và chưa kiểm tra va chạm với vật xung quanh; chỉ có tường ảo sàn, vùng quanh đế và tự va chạm.
- `PATH` giữ đúng giới hạn gia tốc khớp. Khi **dừng giữa chừng** và khi **Stream**, gia tốc khớp có thể vượt `--acc` một chút (vẫn dưới giới hạn phần cứng).
- E-stop, va chạm hay lỗi controller làm stream **dừng ngay lập tức**, không giảm tốc.
