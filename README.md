# Cánh Tay Robot 6 Bậc Tự Do Viết Thư Pháp

Đồ án thiết kế, mô phỏng, chế tạo và điều khiển tay máy khớp quay 6 bậc tự do (`6-DOF`) phục vụ bài toán viết thư pháp. Toàn bộ hệ thống được xây dựng khép kín từ khâu tạo quỹ đạo chữ viết, tính toán động học – quy hoạch quỹ đạo trên máy tính, mô phỏng đa vật lý cho đến bo mạch điều khiển 2 lớp và firmware thời gian thực trên vi điều khiển `STM32H723ZGT6`.

---

## 1. Tổng quan kiến trúc hệ thống

Hệ thống làm việc theo chuỗi xử lý từ trên xuống dưới gồm 4 lớp:

```text
Tool ghép chữ (.xlsx)
   │
   ▼
Phần mềm điều khiển PC (Python HMI - realtime.py)
   │  Động học thuận/nghịch 6-DOF, nội suy hướng SLERP,
   │  quy hoạch quỹ đạo S-Curve C2, hiển thị 3D & đồ thị
   │  [UART 460800 baud, CRC16/CCITT-FALSE 0x29B1]
   ▼
Bo mạch điều khiển trung tâm (STM32H723ZGT6 + PCB 2 lớp)
   │  Phát xung STEP/DIR đồng bộ 6 trục (TIM8 + DMA1, chu kỳ 10 µs),
   │  đọc 6 kênh Encoder, khóa an toàn phanh PB14 & E-STOP
   ▼
Cơ cấu chấp hành & phần cơ khí 6 bậc
   6 Driver Leadshine HBS57 + Động cơ bước vòng kín + Phanh điện từ khâu 2, 3
```

### Thông số kỹ thuật chính

| Hạng mục | Thông số |
| :--- | :--- |
| Cấu trúc cơ khí | Tay máy khớp quay 6 bậc (`6-DOF`), tư thế gốc `Home = (0, 90, 0, 0, -90, 0)°` |
| Tỷ số truyền 6 khớp | `18 : 70 : 100 : 33 : 21 : 1` |
| Động học | FK bằng ma trận biến đổi đồng nhất `SE(3)`; IK giải tích 8 nghiệm chọn nhánh liên tục; nội suy hướng `SO(3)` bằng Quaternion `SLERP` |
| Quy hoạch quỹ đạo | 3 pha (`d1` tiếp cận, `d2` viết nét với độ nhấn trục `Z` từ `-3` đến `+15 mm`, `d3` về gốc), hồ sơ vận tốc S-Curve `C2` có giảm tốc trước góc cua, sai số tích lũy bước nguyên bằng `0` |
| Vi điều khiển & Truyền thông | `STM32H723ZGT6` (bo lõi `LXB723ZG-P1`), `USART1` DMA Ring Buffer `460800` baud, khung truyền có kiểm tra `CRC16` (`0x29B1`), tần số xung tối đa `50 kHz` |
| Phần cứng & Nguồn cấp | PCB mở rộng 2 lớp thiết kế trên KiCad 10; 3 nguồn độc lập: `54V` (6 driver HBS57), `24V` (qua E-STOP và rơ-le cấp phanh khâu 2, 3), `5V` (mạch điều khiển) |

---

## 2. Cấu trúc thư mục

```text
DATN/
├── code/
│   ├── STM32/
│   │   ├── python/                 # Giao diện điều khiển (realtime.py), module toán học (modules/) và unit test (tests/)
│   │   └── stm/                    # Firmware STM32H723 (ENCODER/) và script biên dịch/nạp (build_stm32.bat)
│   ├── tool_ghep_ki_tu/            # Bộ dữ liệu nét chữ gốc, phần mềm ghép chữ và thư mục lưu file .xlsx đầu ra
│   ├── arduino/                    # Các phiên bản mã nguồn thử nghiệm ban đầu trên Arduino Mega 2560 (v1, v2_1, v2_3)
│   ├── IMU/                        # Đọc và ghi log cảm biến quán tính ICM20602 để đo rung động đầu bút
│   └── xu_ly_anh/                  # Mã nguồn mở rộng cho xử lý ảnh căn chỉnh nét viết
├── LQR/
│   └── mujoco/                     # Mô phỏng động lực học 6 khớp trên MuJoCo và lưới 3D xuất từ SolidWorks
├── mô phỏng đầu bút/               # Mô phỏng biến dạng nét bút lông theo độ sâu nhấn trục Z
├── bản vẽ/
│   ├── robot/                      # Bản vẽ cơ khí 2D và mô hình lắp ráp 3D của 6 khâu tay máy
│   └── mach/                       # Hồ sơ KiCad 10: bo lõi lxb723, mạch điều khiển 2 lớp (kèm Gerber/BOM/CPL/3D) và sơ đồ đấu nối tủ điện
├── báo cáo/                        # Thuyết minh đồ án và dữ liệu thực nghiệm
└── tài liệu tham khảo/             # Datasheet linh kiện, tài liệu driver HBS57 và bo STM32H723
```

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

### Bước 1: Tạo file quỹ đạo chữ thư pháp (`.xlsx`)
1. Vào thư mục `code\tool_ghep_ki_tu\3_Tool_Tu_Ghep_Chu_Va_Xuat_Excel\` và mở `Mo_Tool_Ghep_Chu.cmd` (hoặc `Mo_Tool_Ghep_Chu.pyw`).
2. Chọn bộ dữ liệu chữ nguồn:
   - `0_full kí tự`: bộ 29 chữ cái và dấu thanh tiếng Việt.
   - `1_Excel_10_ky_tu_Z_co_dinh_0_nhac_tren_15mm`: chữ nét đều (`Z = 0 mm`, nhấc bút `15 mm`).
   - `2_Excel_10_ky_tu_Z_video_-3_den_0_nhac_15mm`: chữ có độ nhấn ngòi (`Z` từ `-3 mm` đến `0 mm`) tạo nét thanh – nét đậm.
3. Nhập nội dung cần viết, bấm **Ghép chữ & Xem trước** để kiểm tra bố cục trong tầm với, sau đó xuất file `.xlsx` (mặc định lưu vào `code\tool_ghep_ki_tu\quỹ đạo sau khi ghép\`).

### Bước 2: Kiểm tra phần cứng & nạp firmware (bỏ qua nếu chỉ chạy mô phỏng)
1. Đối chiếu sơ đồ đấu dây tủ điện tại `bản vẽ\mach\sơ đồ đấu nối tổng quan\so_do_dau_noi_tong_quan.pdf` và kiểm tra đủ 3 nguồn:
   - `54V` cấp cho 6 driver `Leadshine HBS57`.
   - `24V` đi qua nút dừng khẩn cấp `E-STOP` và module rơ-le cấp cho phanh điện từ khâu 2, khâu 3.
   - `5V` cấp vào cầu đấu `J_PWR` của mạch điều khiển *(rút jumper `JP_5V_MCU` nếu cắm USB trực tiếp vào bo lõi STM32 để nạp/debug)*.
2. Nạp firmware vào bo `STM32H723ZGT6` (chỉ cần làm lần đầu hoặc sau khi sửa code C):
   ```powershell
   code\STM32\stm\ENCODER\build_stm32.bat --flash
   ```
   Nếu chỉ muốn biên dịch kiểm tra (không nạp): chạy `code\STM32\stm\ENCODER\build_stm32.bat`.
3. Cắm cáp USB-UART nối mạch với máy tính và nhả nút `E-STOP`.

### Bước 3: Chạy phần mềm điều khiển & viết chữ
```powershell
cd code\STM32\python
python -B realtime.py
```

Trình tự thao tác trên giao diện:
1. **Kết nối phần cứng** *(bỏ qua nếu chỉ mô phỏng offline)*: bấm **Quét** -> chọn cổng COM (mặc định `460800` baud) -> **Kết nối**. Sau khi kiểm tra vùng làm việc trống, mở **Phanh (PB14)** -> bật **ON** -> bật **ENA 1..6**, đưa tay máy về tư thế `(0, 90, 0, 0, -90, 0)°` rồi bấm **Set gốc** (hoặc **Về home**).
2. **Nạp và kiểm tra quỹ đạo**: bấm **Nhập quỹ đạo** để chọn file `.xlsx` -> bấm **Kiểm tra quỹ đạo** (có thể mở xem trước điểm và đường TCP 3D).
3. **Lập lịch thời gian & chạy thử**: bấm **Tính thời gian** (nhấn lần 1 tính tự động theo giới hạn vận tốc/gia tốc; nhấn lần 2 để nhập tay `t_d1, t_d2, t_d3`) -> chạy **Mô phỏng quỹ đạo 3D (offline)** để kiểm tra va chạm trước khi chạy thật.
4. **Thực thi**: cố định giấy đúng cao độ chuẩn `Z = 0 mm` -> bấm **run_qd**. Có thể dùng **Tạm dừng / Tiếp tục** trong quá trình viết, hoặc bấm **STOP** / nhấn nút nấm `E-STOP` để ngắt khẩn cấp và khóa phanh ngay lập tức.

---

## 5. Mô phỏng, kiểm thử & hồ sơ gia công PCB

- **Chạy mô phỏng động lực học 6 khớp trên MuJoCo:**
  ```powershell
  python LQR\mujoco\dieu_khien_xoay_6_khop_mujoco.py
  ```
- **Chạy bộ kiểm thử tự động (Pytest):**
  ```powershell
  cd code\STM32\python
  python -B -m pytest -p no:cacheprovider -q tests
  ```
- **Hồ sơ thiết kế mạch (KiCad 10.0+):**
  - Bo lõi STM32H723: `bản vẽ/mach/bo lxb723/lxb723_core_board.kicad_pro`
  - Mạch điều khiển 2 lớp: `bản vẽ/mach/mạch điều khiển/robot6dof_shield.kicad_pro`
    *(Bộ file đặt gia công JLCPCB đã xuất sẵn gồm `gerber/robot6dof_shield_jlcpcb_gerber.zip`, `bom.csv`, `cpl.csv` và mô hình 3D trong thư mục `3d/`).*
  - Sơ đồ đấu nối tổng quan: `bản vẽ/mach/sơ đồ đấu nối tổng quan/so_do_dau_noi_tong_quan.kicad_pro`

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

