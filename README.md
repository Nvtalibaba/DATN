# Cánh Tay Robot 6 Bậc Tự Do Viết Thư Pháp

Đồ án thiết kế, mô phỏng, chế tạo và điều khiển tay máy khớp quay 6 bậc tự do (`6-DOF`) phục vụ bài toán viết thư pháp. Toàn bộ hệ thống được xây dựng khép kín từ khâu tạo quỹ đạo chữ viết, tính toán động học – quy hoạch quỹ đạo – phân tích dao động và huấn luyện bộ điều khiển `Deep-LQR`, mô phỏng đa vật lý trên `MuJoCo`, cho đến bo mạch điều khiển PCB `4` lớp và firmware thời gian thực trên vi điều khiển `STM32H723ZGT6`.

---

## 1. Tổng quan kiến trúc hệ thống

Hệ thống làm việc theo chuỗi xử lý từ trên xuống dưới gồm 4 lớp:

<!-- AUTO:ARCH:START -->
```text
Tool ghép chữ (.xlsx)  ──►  Phân tích dao động & Huấn luyện Deep-LQR (MuJoCo / Colab)
   │
   ▼
Phần mềm điều khiển PC (Python HMI - realtime_gon.py)
   │  Động học thuận/nghịch 6-DOF, nội suy hướng SLERP, S-Curve C2,
   │  điều khiển Deep-LQR, lọc chống rung, hiển thị 3D & đồ thị thời gian thực
   │  [UART 460800 / 921600 / 2000000 baud, CRC16/CCITT-FALSE 0x29B1]
   ▼
Bo mạch điều khiển trung tâm (STM32H723ZGT6 v4.61 + PCB 4 lớp)
   │  Phát xung STEP/DIR đồng bộ 6 trục (TIM8 + DMA1, chu kỳ 10 µs),
   │  đọc 6 kênh Encoder 4000 CPR, LQR/chống rung nhúng, khóa phanh PB14 & E-STOP
   ▼
Cơ cấu chấp hành & phần cơ khí 6 bậc
   6 Driver Leadshine HBS57 (4000 STEP/vòng) + Động cơ bước vòng kín + Phanh điện từ khâu 2, 3
```
<!-- AUTO:ARCH:END -->

### Thông số kỹ thuật chính

<!-- AUTO:SPECS:START -->
| Hạng mục | Thông số |
| :--- | :--- |
| Cấu trúc cơ khí | Tay máy khớp quay 6 bậc (`6-DOF`), tư thế gốc `Home = (0, 90, 0, 0, -90, 0)°` |
| Tỷ số truyền 6 khớp | `18 : 70 : 100 : 33 : 21 : 1` |
| Độ phân giải truyền động | Vi bước Driver `HBS57`: `4000` STEP/vòng; phản hồi Encoder quang `1000 PPR × 4 = 4000 CPR` (khớp `1:1`) |
| Động học & Điều khiển | FK bằng ma trận `SE(3)`; IK giải tích 8 nghiệm liên tục; nội suy hướng `SO(3)` bằng Quaternion `SLERP`; bộ điều khiển `Deep-LQR` vòng kín kết hợp chống rung (Input Shaper / Notch / phân tích cộng hưởng) |
| Quy hoạch quỹ đạo | 3 pha (`d1` tiếp cận, `d2` viết nét với độ nhấn trục `Z` từ `-3` đến `+15 mm`, `d3` về gốc), hồ sơ vận tốc S-Curve `C2` giảm tốc góc cua, sai số tích lũy bước nguyên bằng `0` |
| Vi điều khiển & Truyền thông | `STM32H723ZGT6` (bo lõi `LXB723ZG-P1`, firmware v4.61), `USART1` DMA Ring Buffer (`460800 / 921600 / 2000000` baud), kiểm tra `CRC16` (`0x29B1`), tần số xung tối đa `50 kHz` |
| Phần cứng & Nguồn cấp | PCB mở rộng `4 lớp` thiết kế trên KiCad 10; 3 nguồn độc lập: `54V` (6 driver HBS57), `24V` (qua E-STOP & rơ-le phanh khâu 2, 3), `5V` (mạch điều khiển) |
<!-- AUTO:SPECS:END -->

---

## 2. Cấu trúc thư mục

<!-- AUTO:TREE:START -->
```text
DATN/
├── code/
│   ├── STM32/
│   │   ├── test_mach_domino/             # Code & giao diện kiểm thử phần cứng mạch domino
│   │   ├── ko_lqr/                       # 128 tệp
│   │   └── lqr/                          # 174 tệp
│   ├── tool_ghep_ki_tu/                  # Bộ nét chữ nguồn (.xlsx), phần mềm ghép chữ và thư mục xuất quỹ đạo
│   └── arduino/                          # Các phiên bản thử nghiệm ban đầu trên Arduino Mega 2560
├── LQR/
│   ├── colap/                            # Dữ liệu & kết quả huấn luyện Deep-LQR V6 trên Colab
│   ├── mujoco/                           # Mô phỏng động lực học 6-DOF trên MuJoCo và lưới STL từ SolidWorks
│   └── thuyết minh lqr/                  # Thuyết minh & biểu đồ phân tích bộ điều khiển LQR
├── phân tích dao động/
│   ├── thuyết minh phân tích giao động/  # Thuyết minh phân tích dao động
│   └── tính toán, mô phỏng, kết quả/     # 9 chuyên đề (Modal, cộng hưởng K1–K3, Input Shaper, Lyapunov, FRF, LuGre)
├── mô phỏng cách viết thư pháp/          # Mô phỏng tương tác nét bút lông 6-DOF trên trình duyệt (.html)
├── bản vẽ/
│   ├── mạch/                             # 31 tệp
│   └── robot/                            # Bản vẽ cơ khí 2D và mô hình lắp ráp 3D tay máy 6 bậc
├── báo cáo/
│   ├── mẫu thuyết minh/                  # Biểu mẫu & quy định trình bày thuyết minh ĐATN
│   └── thuyết minh/                      # Thuyết minh tổng hợp (LQR + Phân tích dao động) & ảnh thực nghiệm HIL
├── tài liệu tham khảo/
│   ├── Bài báo+giáo trình/               # Bài báo khoa học, giáo trình robot 6-DOF & tài liệu điều khiển
│   └── stm32/                            # Datasheet, tài liệu vi điều khiển STM32H723 & driver HBS57
├── README.md                             # Tài liệu giới thiệu & hướng dẫn sử dụng
└── LICENSE                               # Điều khoản bản quyền
```
<!-- AUTO:TREE:END -->

---

## 3. Cài đặt môi trường

Yêu cầu **Python 3.10+** (khi cài trên Windows nên chọn `Add Python to PATH` và giữ mặc định `tcl/tk`).

- Gói thư viện tối thiểu để chạy phần mềm ghép chữ và giao diện điều khiển:
  ```powershell
  pip install numpy scipy matplotlib openpyxl pyserial
  ```
- Nếu chạy thêm bộ kiểm thử tự động và mô phỏng động lực học MuJoCo:
  ```powershell
  pip install pytest mujoco
  ```
- Phần mềm phụ trợ (chỉ cần khi chỉnh sửa firmware hoặc mạch): **STM32CubeIDE** (hoặc STM32CubeCLT) và **KiCad 10.0+**.

---

## 4. Hướng dẫn sử dụng

<!-- AUTO:USAGE:START -->
### Bước 1: Tạo file quỹ đạo chữ thư pháp (`.xlsx`)
1. Vào thư mục `code/tool_ghep_ki_tu/3_Tool_Tu_Ghep_Chu_Va_Xuat_Excel/` và mở `Mo_Tool_Ghep_Chu.cmd` hoặc `Mo_Tool_Ghep_Chu.pyw`.
2. Chọn bộ dữ liệu nét chữ nguồn trong `code/tool_ghep_ki_tu/`:
   - `0_full kí tự`: bộ chữ cái và dấu thanh tiếng Việt gốc.
3. Nhập nội dung cần viết, bấm **Ghép chữ & Xem trước** để kiểm tra bố cục trong tầm với, sau đó xuất file `.xlsx`.

### Bước 2: Kiểm tra phần cứng & nạp firmware *(bỏ qua nếu chỉ chạy mô phỏng)*
1. Kiểm tra sơ đồ đấu dây tủ điện và đủ 3 nguồn cấp:
   - `54V` cấp cho 6 driver `Leadshine HBS57` (đặt vi bước `4000` STEP/vòng).
   - `24V` đi qua nút dừng khẩn cấp `E-STOP` và module rơ-le cấp cho phanh điện từ khâu 2, khâu 3.
   - `5V` cấp cho mạch điều khiển *(rút jumper cấp nguồn MCU nếu cắm USB trực tiếp vào bo lõi STM32 để nạp/debug)*.
2. Biên dịch và nạp firmware v4.61 vào bo `STM32H723ZGT6` (bản chính `code/STM32/ko_lqr`):
   ```powershell
   # Biên dịch kiểm tra (.elf / .bin / .hex)
   code\STM32\ko_lqr\stm\ENCODER\build_bin.bat
   ```
3. Cắm cáp USB-UART nối mạch với máy tính và nhả nút `E-STOP`.

### Bước 3: Chạy phần mềm điều khiển & viết chữ
```powershell
cd code\STM32\ko_lqr\python
python -B realtime_gon.py
```

Trình tự thao tác trên giao diện:
1. **Kết nối phần cứng** *(bỏ qua nếu chỉ mô phỏng offline)*: bấm **Quét** -> chọn cổng COM (mặc định `460800` baud) -> **Kết nối**. Kiểm tra vùng làm việc trống, mở **Phanh (PB14)** -> bật **ON** -> bật **ENA 1..6**, đưa tay máy về tư thế `(0, 90, 0, 0, -90, 0)°` rồi bấm **Set gốc** (hoặc **Về home**).
2. **Nạp và kiểm tra quỹ đạo**: bấm **Nhập quỹ đạo** để chọn file `.xlsx` -> bấm **Kiểm tra quỹ đạo** (xem trước điểm và đường TCP 3D).
3. **Lập lịch thời gian & chạy thử**: bấm **Tính thời gian** -> cấu hình chế độ `Deep-LQR` / chống rung (nếu dùng) -> chạy **Mô phỏng quỹ đạo 3D (offline)** để kiểm tra va chạm trước khi chạy thật.
4. **Thực thi**: cố định giấy đúng cao độ chuẩn `Z = 0 mm` -> bấm **run_qd**. Có thể dùng **Tạm dừng / Tiếp tục** khi viết, hoặc bấm **STOP** / nhấn nút nấm `E-STOP` để ngắt khẩn cấp và khóa phanh ngay lập tức.
<!-- AUTO:USAGE:END -->

---

## 5. Mô phỏng, phân tích dao động, kiểm thử & hồ sơ PCB

<!-- AUTO:SIM_PCB:START -->
- **Mô phỏng động lực học 6 khớp trên MuJoCo:**
  ```powershell
  LQR\mujoco\v2\2_DIEU_KHIEN_CANH_TAY_6DOF.bat
  python -B LQR\mujoco\v2\dieu_khien_canh_tay_6dof.py
  ```
- **Mô phỏng nét bút thư pháp 6-DOF (trình duyệt):** mở trực tiếp `mô phỏng cách viết thư pháp/m_ph_ng_th_ph_p_vi_t_robot_6_dof.html`.
- **Phân tích dao động & chống rung:** xem `9` chuyên đề tính toán/mô phỏng tại `phân tích dao động/tính toán, mô phỏng, kết quả/` và thuyết minh tại `phân tích dao động/thuyết minh phân tích giao động/`.
- **Chạy bộ kiểm thử tự động (Pytest):**
  ```powershell
  python -B -m pytest -p no:cacheprovider -q code\STM32\lqr\python\tests
  ```
<!-- AUTO:SIM_PCB:END -->

---

## 6. Một số lưu ý khi vận hành

- **Không thấy cổng COM khi bấm Quét:** kiểm tra lại cáp USB-UART và driver chip chuyển đổi (`CH340` / `CP2102`).
- **Phần mềm không cho phát xung chạy:** kiểm tra xem nút `E-STOP` đã nhả chưa, đã bật **Phanh (PB14) -> MỞ**, **ON** và **ENA 1..6** chưa, hoặc có driver nào đang báo `ALARM`. Khi test bo STM32 rời trên bàn chưa nối động cơ/encoder, có thể bật tùy chọn `Bỏ qua Encoder` và `Bỏ qua ALARM`.
- **Nét viết quá nhạt hoặc đè quá sâu:** căn chỉnh lại chiều cao gá kẹp bút sao cho đầu bút vừa chạm nhẹ mặt giấy tại mốc `Z = 0 mm` trước khi chạy `run_qd`.

---

## 7. Bản quyền & Quyền sở hữu

Copyright © 2026 **Nguyễn Văn Tuấn** ([@Nvtalibaba](https://github.com/Nvtalibaba)). **All Rights Reserved.**

Kho lưu trữ này được công khai trên GitHub chỉ nhằm mục đích xem, tham khảo trực tiếp và đánh giá học thuật/năng lực. Mọi hành vi sao chép, chỉnh sửa, phân phối lại, đặt gia công mạch hoặc sử dụng mã nguồn, firmware, bản vẽ cơ khí/PCB, dữ liệu chữ viết và tài liệu trong dự án cho mục đích học thuật, cá nhân hay thương mại đều **phải có sự đồng ý bằng văn bản của tác giả**.

Xem chi tiết điều khoản tại tệp [LICENSE](LICENSE). Liên hệ xin phép sử dụng: `101210061@sv1.dut.udn.vn`.
