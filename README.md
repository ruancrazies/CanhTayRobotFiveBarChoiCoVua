# Robot cờ vua five-bar: bản tổng hợp cuối cùng

Thư mục này là **một phần mềm duy nhất**, tổng hợp từ các nguồn:

| Nguồn | Lấy gì |
| --- | --- |
| `chessrobot` (file zip) | Toàn bộ cách chơi: camera + YOLO nhận nước đi của người, Stockfish, máy trạng thái (FSM), Move Planner (khay quân bị ăn, ô dự trữ phong cấp), kiểm tra lại bàn cờ bằng camera sau mỗi nước (VERIFY), phục hồi lỗi, chơi tiếp ván dở, `config/settings.yaml`, hiệu chỉnh camera, tab Cấu hình |
| `chessrobot_src/fivebar_app` | Điều khiển thủ công (đi tới điểm / ô cờ, nhích X-Y, theo góc khớp, hình cánh tay chuyển động), tab Kích thước cánh tay + chân ESP32, giám sát ESP32, chạy động cơ bước thật |
| `chessrobot_src/thuphancung` | Firmware ESP32 (thư mục `firmware/` ở đây) và toàn bộ chức năng thử từng bộ phận của `hw_tester_gui.py` |

Điểm mới so với các bản cũ:

- **Một firmware cho mọi việc**: firmware test `thuphancung` (đã chạy được trên mạch). Ván cờ, điều khiển tay, kiểm tra phần cứng đều dùng chung một cổng COM.
- **Ván cờ chạy cánh tay thật** đúng chuỗi gắp thả của chessrobot (bắt quân ra khay, nhập thành, en passant, phong cấp lấy quân dự trữ), trên 2 động cơ bước + trục Z (động cơ bước Nema17 + A4988, tới công tắc TRÊN/DƯỚI) + servo kẹp.
- **Điều khiển thủ công có trục Z và tay kẹp thật** (Nâng Z / Hạ Z / Dừng Z, Mở / Đóng kẹp theo góc từng loại quân, gửi góc servo bất kỳ).
- **Tab Kiểm tra phần cứng**: mọi nút của `hw_tester_gui.py` + **kiểm tra tự động toàn bộ mạch** (bảng ĐẠT / CẦN XEM / LỖI).
- **Tab Kiểm tra camera & YOLO**: xem camera, nạp model bất kỳ, nhận diện thử, vẽ khung, chia quân theo ô.
- **Tab Cấu hình phần cứng**: y hệt tab Kích thước cánh tay của fivebar_app, thêm tốc độ / gia tốc khớp, thông số động cơ Z, góc servo mở/kẹp từng loại quân.

## Cấu trúc thư mục

```
chessrobot_final/
├─ Chay.bat                 bấm đúp để chạy chương trình
├─ final_app/               phần mềm tổng hợp (điểm vào: python -m final_app.main)
│  ├─ main.py               dòng lệnh, nối mọi thứ
│  ├─ robot.py              cánh tay thật: chạy chuỗi gắp thả của Move Planner trên firmware test
│  ├─ owner.py              chủ phần cứng của ván cờ (HardwareOwner của chessrobot, thay robot)
│  ├─ hw_autotest.py        kiểm tra tự động toàn bộ mạch
│  ├─ hw_noise.py           thống kê nhiễu encoder (như hw_tester_gui)
│  └─ gui/                  cửa sổ chính, tab Kiểm tra phần cứng, tab Kiểm tra camera & YOLO
├─ desktop_app/             lõi chessrobot (FSM, GameState, engine, vision, kinematics, các tab Chơi / Hiệu chỉnh / Cấu hình)
├─ fivebar_app/             điều khiển thủ công, cấu hình phần cứng, giám sát ESP32, động cơ bước / Z / servo
├─ firmware/                firmware ESP32 (PlatformIO): src/main.cpp, platformio.ini
├─ config/                  settings.yaml (mọi thông số), local.yaml (cổng COM của máy này)
├─ data/                    models/yolo (weights.pt), calibration, games (ván đang chơi, PGN)
├─ stockfish/               Stockfish cho Windows (kèm giấy phép GPL và mã nguồn)
├─ tools/, docs/            bộ đọc chú thích settings.yaml, SPEC.md, CONFIG_REFERENCE.md
```

Đã bỏ (không cần cho bản cuối): bộ test pytest, firmware chính cũ của chessrobot (giao thức HOME/MOVE), bộ sinh header firmware, `testi2c`, `as5600_check`.

## 1. Cài đặt (một lần)

Python 3.10 trở lên. Mở PowerShell trong thư mục này:

```powershell
pip install -r requirements.txt
```

YOLO (để chơi bằng model và dùng tab Kiểm tra camera & YOLO):

```powershell
pip install "ultralytics>=8.4,<8.5"
```

## 2. Nạp firmware cho ESP32 (một lần)

Firmware ở `firmware/` **chỉ điều khiển ngoại vi**: nhận lệnh, phát xung (kể cả tăng / giảm tốc), báo bộ đếm xung và góc encoder thô. Mọi phép tính nằm trên máy tính: phương trình cánh tay (`desktop_app/kinematics`), YOLO (`desktop_app/vision`), nước cờ (Stockfish), bù góc và góc servo (`fivebar_app/angle_servo.py`). Bảng hiệu chỉnh encoder: `data/calibration/encoder_table.json`, tạo bằng `python -m tools.hieu_chinh_encoder --motor 1` (tháo tay máy trước).

Với PlatformIO:

```powershell
cd firmware; pio run -t upload
```

Hoặc Arduino IDE: board "ESP32 Dev Module" (không cần cài thư viện), mở `firmware/src/main.cpp`.

Nếu ESP32 còn chạy firmware cũ của chessrobot, huy hiệu ở đầu cửa sổ báo **"firmware cũ (chessrobot) – nạp firmware/ của bản này"**.

## 3. Đặt cổng COM

Sửa `config/local.yaml`:

```yaml
serial:
  port: COM3
```

(hoặc chạy với `--port COM5`; xem cổng bằng `python -m serial.tools.list_ports -v`). Một cổng COM chỉ một chương trình dùng được: đóng Serial Monitor / `hw_tester_gui.py` trước.

## 4. Chạy

Bấm đúp `Chay.bat`, hoặc:

```powershell
python -m final_app.main
```

| Lệnh | Ý nghĩa |
| --- | --- |
| `python -m final_app.main` | Robot thật: camera + YOLO + ESP32, đủ 8 tab |
| `python -m final_app.main --port COM5` | Chỉ định cổng ESP32 |
| `python -m final_app.main --no-esp32` | Không mở cổng serial (chỉ camera, YOLO, hiệu chỉnh) |
| `python -m final_app.main --demo` | Không cần phần cứng: bấm quân để đi, cánh tay chỉ vẽ trên hình |
| `python -m final_app.main --check-esp32` | Thử kết nối ESP32 rồi thoát |
| `python -m final_app.main --no-gui` | Kiểm tra cấu hình và tầm với cánh tay rồi thoát |

## 5. Quy trình lần đầu trên robot thật

1. **Kiểm tra phần cứng** → khung *Kiểm tra tự động toàn bộ mạch* → **▶ Chạy kiểm tra**. Đặt cánh tay ở chỗ trống trước. Mục nào **LỖI / CẦN XEM** thì thử riêng bộ phận đó bằng các nút ở trên (giống `hw_tester_gui.py`). Mục *Động cơ Z + công tắc* in thời gian Z đi hết hành trình.
2. **Cấu hình phần cứng**: kiểm tra kích thước cánh tay, vi bước TB6600 (phải khớp công tắc DIP), tốc độ khớp, tốc độ / gia tốc và thời gian hành trình Z (lấy từ bước 1), góc mở / kẹp servo. **Áp dụng** để dùng ngay, **Lưu vào settings.yaml** để giữ lại (bản cũ ở `settings.yaml.bak`). Không cần nạp lại firmware.
3. **Điều khiển thủ công**: đặt cánh tay thật đúng **vị trí nghỉ** như trên hình → tick **Gửi xuống động cơ thật** (lần đầu tự Đồng bộ) → thử Nâng/Hạ Z, Mở/Đóng kẹp, Đến ô, Về vị trí nghỉ.
4. **Hiệu chỉnh camera**: thông số camera (bàn cờ caro), bốn góc bàn cờ, ảnh bàn trống, ánh xạ bàn cờ sang robot (nút đưa đầu kẹp tới ô chạy cánh tay thật).
5. **Kiểm tra camera & YOLO**: nạp model, **Nhận diện 1 ảnh** hoặc **liên tục**, xem quân trên từng ô có khớp thế cờ ban đầu không.
6. **Chơi cờ**: chọn camera, model, chế độ, màu quân → **Bật YOLO** → **Bắt đầu**. Robot về vị trí nghỉ (mở kẹp, nâng Z tới công tắc TRÊN, về điểm đỗ `layout.park`), kiểm tra thế cờ, rồi chơi như chessrobot.

## Các tab

| Tab | Nội dung |
| --- | --- |
| **Chơi cờ** | Tab Chơi của chessrobot: camera + YOLO, Stockfish 5 mức, chọn màu, Đi lại, PGN, xác nhận nước đi bằng tay khi cần |
| **Điều khiển thủ công** | Như fivebar_app: đi tới (X, Y) / click lên hình, đến ô a1…h8, vị trí nghỉ, khay quân bị ăn, nhích X/Y, theo góc α β; **trục Z và tay kẹp thật**: Nâng Z, Hạ Z (tới công tắc), **Dừng Z**, Mở kẹp, Đóng kẹp (chọn góc theo loại quân), **gửi góc servo**; khung động cơ bước thật (± N xung, quay liên tục, bật driver, Đồng bộ); ô **Bỏ qua trục Z khi chơi cờ** khi chưa lắp Z |
| **Kiểm tra phần cứng** | Như `hw_tester_gui.py`: 2 động cơ bước (quay ±, N xung, ±1 vòng, Home tới công tắc, Zero, HALT, Enable, tốc độ, gia tốc, xung/vòng), động cơ bước trục Z A4988 (thanh trượt tốc độ ±, Nâng / Dừng / Hạ, Dừng gấp, Về TRÊN, Zero, bật driver, vị trí Z), servo (thanh trượt, 0/90/180, tắt xung, quét, xung µs, chuỗi thử, bit-bang, tự tắt), 2 công tắc hành trình (đèn, đếm, LIMSAFE), 2 encoder AS5600 đọc thẳng qua I2C, mỗi con một bus: #1 SDA = D21, SCL = D22; #2 SDA = RX2 (GPIO16), SCL = TX2 (GPIO17) (đồng hồ, góc, số vòng, Zero, báo nam châm), dò I2C, **đo nhiễu encoder** (phổ, histogram, bảng bộ lọc, lưu CSV), bảng trạng thái và nhật ký tiếng Việt, **kiểm tra tự động toàn bộ mạch** |
| **Kiểm tra camera & YOLO** | Ảnh camera (đã / chưa chỉnh méo), kích thước, tốc độ khung; nạp model `.pt`/`.onnx` bất kỳ và so lớp với 14 lớp chương trình chơi cần; nhận diện 1 ảnh / liên tục, khung + độ tin cậy, thời gian mỗi ảnh, số lượng từng lớp; lưới bàn cờ và quân trên từng ô (theo hiệu chỉnh 4 góc), so với thế cờ ban đầu; lưu ảnh |
| **Hiệu chỉnh camera** | Tab Hiệu chỉnh của chessrobot |
| **Cấu hình phần cứng** | Tab Kích thước cánh tay của fivebar_app (l, m, n, k, ô cờ, viền, Z, bộ truyền, kiểm tra tầm với 64 ô, chân ESP32) + **Chuyển động khi chơi**, **Động cơ trục Z**, **Servo kẹp** |
| **Cấu hình chung** | Tab Cấu hình của chessrobot: mọi khóa của `settings.yaml` |
| **Nhật ký** | Log của chương trình |

Ở đầu cửa sổ: trạng thái chương trình, **Vị trí khớp: đã / CHƯA đồng bộ**, huy hiệu **ESP32**, nút **DỪNG KHẨN CẤP** (luôn bấm được, gửi `STOP` dừng ngay động cơ bước và động cơ Z).

## Cần biết

- **Không có homing khớp bằng công tắc**: firmware đếm xung từ 0 khi bật nguồn. Vị trí khớp được biết sau khi **Đồng bộ** (tab Điều khiển thủ công). Nếu bấm Bật chương trình khi chưa đồng bộ, chương trình coi cánh tay đang ở vị trí trên hình (sau khi mở là vị trí nghỉ) và ghi cảnh báo vào Nhật ký. ESP32 khởi động lại (dòng `READY`) thì mất đồng bộ.
- Hai công tắc hành trình là công tắc **trục Z** (TRÊN = chân 35, DƯỚI = chân 34). Chương trình gửi `LIMSAFE 0` mỗi khi kết nối để firmware không dừng động cơ bước khi Z chạm công tắc.
- Trục Z là **động cơ bước thứ 3** của firmware (Nema17 + A4988, EN = D4, STEP = D18, DIR = D19, MS1/MS2/MS3 nối 3V3 = 1/16 bước = 3200 xung/vòng), lệnh `ST 3 ...`, chiều "+" = NÂNG. Firmware **tự dừng Z** khi chạm công tắc theo chiều đang chạy (dòng `ZSTOP,top|bottom,<vị trí>`) và từ chối chạy tiếp về phía công tắc đang chạm (`ERR,zlimit`), kể cả khi chạy tay ở tab Kiểm tra phần cứng. Tốc độ, gia tốc, giảm tốc gần công tắc và thời gian chờ (`Z_TIMEOUT`) do máy tính quyết định (`electrical.z_axis` trong settings.yaml): đổi không cần nạp lại firmware.
- Bấm **Nâng Z** mà trục Z đi xuống (chương trình báo `LIMIT_Z` "Z chạy ngược chiều"): đổi `electrical.z_axis.raise_dir_high` (true ↔ false), không cần nạp lại firmware. Chỉnh dòng A4988 bằng biến trở Vref cho hợp với Nema17 (Vref ≈ 8 × I × 0,1 Ω với điện trở cảm 0,1 Ω).
- Lỗi phần cứng trong ván (Z không tới công tắc, cả 2 công tắc cùng báo chạm, động cơ dừng trước đích, mất kết nối, chưa đồng bộ) dừng tất cả và đưa chương trình về trạng thái lỗi; xử lý xong thì homing lại.
- Model `data/models/yolo/weights.pt` đi kèm có **12 lớp** (`white_pawn`…). Tab Kiểm tra camera & YOLO dùng được model này, nhưng khi chơi chương trình (như chessrobot) cần đủ **14 lớp** theo thứ tự `P N B R Q K p n b r q k hand robot_gripper`; model khác bị từ chối và chương trình đề nghị dùng OpenCV dự phòng.
- Nhiều giá trị trong `settings.yaml` còn nằm trong danh sách `assumed` (chưa đo trên robot thật): vị trí khay quân bị ăn, ô dự trữ, điểm đỗ, góc kẹp... Chương trình vẫn chạy nhưng ghi cảnh báo; hãy đo và sửa ở tab Cấu hình phần cứng / Cấu hình chung.
