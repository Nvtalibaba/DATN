# ĐẶC TẢ KỸ THUẬT PHẦN CỨNG BO MẠCH ĐIỀU KHIỂN ROBOT 6-DOF (`robot6dof_shield`)

> **Nguồn chuẩn hợp nhất (SSOT — Cập nhật đồng bộ 100%):** Tài liệu này quy định kiến trúc mạch nguyên lý, bảng ánh xạ chân đế bo lõi `STM32H723ZGT6 (LXB723ZG-P1)` cắm ngửa `Face-Up` và giao diện đấu nối ngoại vi chuẩn công nghiệp trong thư mục `E:\DATN\bản vẽ\mach\mạch điều khiển\`, khớp song ánh **1-đối-1** với:
> 1. **Bản SMT 4 Lớp đặt xưởng tự hàn tay:** [`gia công smt\robot6dof_shield.kicad_sch`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/m%E1%BA%A1ch%20%C4%91i%E1%BB%81u%20khi%E1%BB%83n/gia%20c%C3%B4ng%20smt/robot6dof_shield.kicad_sch) (`SHA256=8690b7c3f88e446e`) & [`gia công smt\robot6dof_shield.kicad_pcb`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/m%E1%BA%A1ch%20%C4%91i%E1%BB%81u%20khi%E1%BB%83n/gia%20c%C3%B4ng%20smt/robot6dof_shield.kicad_pcb) (`SHA256=390bbaf47f2c5316`, **208 mạng điện = 189 mạng định tuyến tín hiệu/nguồn + 19 chân độc lập**, `161` ký hiệu = `152` linh kiện mua + `9` `MH/TP`).
> 2. **Danh mục mua hàng 12 cột chuẩn Live Web:** [`gia công smt\BOM_MUA_LINH_KIEN_SMT.csv`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/m%E1%BA%A1ch%20%C4%91i%E1%BB%81u%20khi%E1%BB%83n/gia%20c%C3%B4ng%20smt/BOM_MUA_LINH_KIEN_SMT.csv) & [`gia công smt\BOM_MUA_LINH_KIEN_SMT.md`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/m%E1%BA%A1ch%20%C4%91i%E1%BB%81u%20khi%E1%BB%83n/gia%20c%C3%B4ng%20smt/BOM_MUA_LINH_KIEN_SMT.md).
> 3. **Sơ đồ đấu nối tổng quan tủ điện 3 miền nguồn (`54VDC / 24VDC / 5VDC`):** [`so_do_dau_noi_tong_quan.kicad_sch`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/s%C6%A1%20%C4%91%E1%BB%93%20%C4%91%E1%BA%A5u%20n%E1%BB%91i%20t%E1%BB%95ng%20quan/so_do_dau_noi_tong_quan.kicad_sch) & [`bo lxb723\lxb723_core_board.kicad_sch`](file:///E:/DATN/b%E1%BA%A3n%20v%E1%BA%BD/mach/bo%20lxb723/lxb723_core_board.kicad_sch).

---

## 1. TỔNG QUAN KIẾN TRÚC PHẦN CỨNG & THÔNG SỐ CHUẨN SẢN XUẤT

Hệ thống mạch điều khiển trung tâm đóng vai trò bo mở rộng công nghiệp (*Industrial Shield*) đón bo lõi **`STM32H723ZGT6 (LXB723ZG-P1, 550 MHz)`** cắm **ngửa chip lên trời (`Face-Up`)** qua 2 đế cái `PinSocket_2x30_P2.54mm_Vertical` (`J20, J21`, tâm cách tâm `38.10 mm`), giao tiếp trực tiếp với **6 bộ Driver bước vòng kín `Leadshine HBS57` (`54VDC`)**, **cụm Rơ-le bán dẫn cách ly quang `SSR-10DD/25DD` đóng cắt 2 Phanh điện từ `24VDC` (Khâu 2 & Khâu 3)** và **Công tắc dừng khẩn cấp `E-STOP` 2 kênh độc lập (`ISO 13849-1 PL d`)**:

| Hạng mục kỹ thuật | Bản Gia Công SMT (`gia công smt\robot6dof_shield`) | Tương Thích Mở Rộng THT | Chuẩn Kiểm Định Thực Tế |
| :--- | :--- | :--- | :--- |
| **Kích thước & Cấu trúc lớp** | **4 Lớp (`JLC04161H-7628`)**, **`99.0 × 99.0 mm`**, dày `1.6 mm`, `1 oz Cu` (`In1.Cu = Solid GND 100%`, `In2.Cu = +5V & +3V3`, spoke `0.55 mm` đồng nhất 4 lớp) | Nguyên lý THT đồng bộ `100%` netlist (`≤ 100.0 × 100.0 mm` khi đặt xưởng 4 lớp THT) | `Edge.Cuts` khép kín, `Rule Area` đủ 4 lớp Cu `Ø7.10 mm >= Ø6.80 mm` quanh 4 lỗ ốc `M3` (`MH1..MH4`) |
| **Số lượng ký hiệu & BOM** | **`161` ký hiệu** = **`152` linh kiện mua (`36` mã BOM)** + **`9` cơ khí/điểm đo** (`MH1..4`, `TP_3V3, TP_5V1, TP_5VIN1, TP_BRK1, TP_GND1`) | **`161` ký hiệu** đồng bộ 1-1 (`DIP-20`, `TO-220`, trở `1/4W`, tụ cắm, diode `DO-15/DO-201/DO-35`) | `verify_bom_12col.py` = `VERIFY PASS 100%` |
| **Độ rộng dây đồng, Via & Lỗ THT** | Tín hiệu **`0.30–0.40 mm`**; Nguồn logic **`0.72–0.85 mm`**; Nguồn chính/Phanh **`1.50–1.80 mm`** (neckdown `1.20 mm`); `494` Via (`Ø0.60–0.80/0.30–0.40 mm`, **`0 via-in-SMD-pad`**, `min_gap >= 0.203 mm`); Domino `3.50 mm` lỗ thành phẩm **`FHS Ø1.20 mm`** (xưởng khoan thô `Ø1.35 mm` trước mạ HASL), `DC-005` rãnh mạ `FHS 1.0×3.0 mm` | Vành đồng chân cắm THT `≥ 0.30 mm`, lỗ khoan `d_lead + 0.25..0.30 mm` | `median(detour_ratio) = 0.945 <= 1.35`, `0` góc `90°`, `0` bẫy axit `< 85°` |
| **Chuẩn trình bày bản vẽ** | **12 Khung chức năng Bento**, `100%` phông **`Segoe UI >= 1.27 mm`** tiếng Việt có dấu, `0` đè chữ/cắt khung | **12 Khung chức năng Bento**, `100%` phông **`Segoe UI >= 1.27 mm`** tiếng Việt có dấu, `0` đè chữ/cắt khung | `46/46 ERC --severity-all = 0`, `audit_and_lint_schematic_erc.py = 8/8 PASS`, `62/62 DRC = 0/0/0` |

---

## 2. CHI TIẾT CÁC KHỐI MẠCH CHỨC NĂNG & AN TOÀN ĐIỆN HỌC

### 2.1. Khối Nguồn Vào `+5VDC`, Chống Ngược Cực Tổn Hao Thấp & Cách Ly Nguồn USB (`J_PWR1, F1, Q_PWR1, D1, JP_5V_MCU1`)
- **Đầu vào nguồn điều khiển `J_PWR1` (`DC-005 5.5×2.1 mm`):** `Chân 1 = /+5VIN` (nhận nguồn Adapter/Tủ điện `+5VDC`), `Chân 2, 3 = GND` (`GND_5V` logic).
- **Bảo vệ quá dòng, chống ngược cực P-MOSFET & kẹp xung TVS:**
  1. Cầu chì tự phục hồi PTC **`F1`** (`JK-MSMD200-24V 2A` trên bản SMT / `Bourns MF-R250 2.5A` trên bản THT) nối từ `/+5VIN` sang `/+5V_PROT`.
  2. P-MOSFET công suất nội trở siêu thấp **`Q_PWR1`** (`AOD4185` `TO-252-2` trên bản SMT / `SUP90P06-09L` hoặc `IPP80P03P4L-04` `TO-220-3 Logic-Level` mở bão hòa ở $V_{GS} = -4.5\,\text{V}$, `LCSC C537256` trên bản THT; cực `Gate` kéo xuống `GND` qua `R_QG1 = 10 kΩ`, `Drain (2) = /+5V_PROT`, `Source (3) = +5V`): dẫn thông gần như không sụt áp ($\Delta V < 15\,\text{mV}$) khi cấp đúng cực và khóa tức thì khi cắm ngược cực nguồn.
  3. Diode TVS một chiều **`D1`** (`SMBJ5.0A` `600W` / `P6KE6.8A`) kẹp xung quá áp ngay trên bus `+5V`, kết hợp dàn tụ lọc phân tầng `C1 (100 µF 16V, C86607) + C2 (10 µF, C86604) + C4 (100 nF)` và đèn báo nguồn `LED1` + `R_LED1 (1 kΩ)`.
- **Jumper cách ly chống xông ngược nguồn `JP_5V_MCU1` (`1x02 2.54 mm`):** Nối giữa bus `+5V` (`Chân 1`) và đường `/5V_MCU` cấp vào `J20.3, J20.4` (`Chân 2`, kèm cụm tụ lọc riêng `C_MCU4 22 µF + C_MCU3 10 µF + C_MCU1, C_MCU2 100 nF`). Khi cắm cáp USB-C trực tiếp vào cổng `U11` trên bo lõi `LXB723ZG-P1` để nạp/debug độc lập, mở `JP_5V_MCU1` để cách ly tuyệt đối nguồn `+5V` tủ điện khỏi `VBUS` máy tính.
- **Cổng phân phối nguồn phụ `5V` & `GND`:** `J_5V_OUT1, J_GND_OUT1` dùng đế cái `PinSocket_1x02_P2.54mm_Vertical` (`J_5V_OUT1`: `1, 2 = +5V`; `J_GND_OUT1`: `1, 2 = GND`) trên cả 2 bản, phục vụ đấu nối tham chiếu Common-Cathode (`PUL-, DIR-, ENA-, ALM-, EGND` của 6 Driver `HBS57`) và công tắc `E-STOP`.

### 2.2. Khối Đệm Xuất Xung Điều Khiển 6 Trục `3.3V -> 5.0V` (`U2, U3, U4` — Common-Cathode `Leadshine HBS57`)
- Sử dụng **3 IC đệm dòng `74HCT245`** (`74HCT245D` `SOIC-20W` / `SN74HCT245N` `DIP-20`, `VCC = +5V`, `Pin 1 DIR = +5V` chiều cố định `A -> B`, `Pin 19 /OE = GND`, mỗi IC có tụ khử nhiễu `C_BUF1..3 = 100 nF` sát chân `VCC`):
  - **`U2` (`STEP1..6`):** Nhận `/PE9_STEP1, /PB4_STEP2, /PD12_STEP3, /PA0_STEP4, /PC6_STEP5, /PE5_STEP6` (`Pin 2..7`, có trở kéo xuống `R_PD_S1..6 = 10 kΩ` / `4.7 kΩ` tại `PB4` chống xung giả lúc MCU Reset; `Pin 8, 9 = GND`), xuất mức CMOS `5.0V` (`Pin 18..13`) qua **6 trở phối hợp trở kháng nối tiếp `R_ST1..6 = 33 Ω`** ra `/STEP1_OUT../STEP6_OUT` (`J_AXIS1..6.4`).
  - **`U3` (`DIR1..6`):** Nhận `/PD0_DIR1, /PD1_DIR2, /PD3_DIR3, /PD4_DIR4, /PD5_DIR5, /PD6_DIR6` (`Pin 2..7`, kéo xuống `R_PD_D1..6 = 10 kΩ`; `Pin 8, 9 = GND`), xuất qua **`R_DR1..6 = 33 Ω`** ra `/DIR1_OUT../DIR6_OUT` (`J_AXIS1..6.3`).
  - **`U4` (`ENA1..6` + `PB14_BRAKE`):** Nhận `/PE2_ENA1, /PE6_ENA2, /PE7_ENA3, /PE8_ENA4, /PE10_ENA5, /PE12_ENA6` (`Pin 2..7`, kéo lên `+3V3` qua `R_PU_EN1..6 = 10 kΩ` để mặc định kích hoạt Opto `ENA` ngắt mô-men giữ an toàn khi MCU Reset), xuất qua **`R_EN1..6 = 33 Ω`** ra `/ENA1_OUT../ENA6_OUT` (`J_AXIS1..6.1`). Kênh thứ 7 (`Pin 8 -> Pin 12`) đệm tín hiệu mở phanh `/PB14_BRAKE`. Với nội trở Opto `HBS57` (`270 Ω`), dòng kích xung đạt $(5.0 - 1.2)/(270 + 33) \approx 12.5\,\text{mA}$ nằm chính giữa vùng tối ưu `7–20 mA`.

### 2.3. Khối Thu Xung Encoder Vòng Kín 12 Kênh & Cảnh Báo Lỗi `ALM1..6` (`5V -> 3.3V` — `U5, U6, U7`)
- **12 kênh Encoder Quadrature `A/B` (`U5` cho Trục `1..3`, `U6` cho Trục `4..6`):**
  - Mỗi ngõ vào `/ENC1_A_IN../ENC6_B_IN` (`J_AXIS1..6.5,6`) có trở kéo lên `+5V` **`R_PU_E1..12 = 2.2 kΩ`** (tương thích cả ngõ ra Open-Collector lẫn Push-Pull `5V`) và **mắt lọc thông thấp `RC = 100 Ω (R_E1..12) + 220 pF 50V C0G (C_E1..12)`** ($f_c = \frac{1}{2\pi \cdot 100 \cdot 220\text{pF}} \approx 7.23\,\text{MHz} \gg 10 f_{\text{enc,max}}$, tuyệt đối không dùng Opto chậm `PC817`).
  - Sau lọc RC, tín hiệu đi vào IC đệm chịu áp `5V` (**`SN74LVC245ADWR` / `SN74LVC245AN`**, `VCC = +3.3V`, có bảo vệ `I_off` chống cấp nguồn ngược) hạ mức sạch về `3.3V` đưa vào Timer Encoder của `STM32H723` (`U5 -> /PA8_ENC1A, /PE11_ENC1B, /PA15_ENC2A, /PB3_ENC2B, /PA6_ENC3A, /PA7_ENC3B`; `U6 -> /PB6_ENC4A, /PB7_ENC4B, /PF0_ENC5A, /PF1_ENC5B, /PF11_ENC6A, /PF12_ENC6B`).
- **6 kênh Báo lỗi Driver `ALM1..6` (`U7`):**
  - Ngõ vào `/ALM1_IN../ALM6_IN` (`J_AXIS1..6.2`) có trở kéo lên `+5V` **`R_PU_A1..6 = 4.7 kΩ`**, đi qua trở hạn dòng nối tiếp **`R_ALM1..6 = 1 kΩ`** + diode Zener kẹp quá áp **`DZ1..6 = 3.9V` (`BZT52C3V9` `C2114` / `BZX55C3V9` `C895233`, $I_R < 3\,\mu\text{A} @ 1\,\text{V}$ tránh sụt áp vùng knee dưới `1 mA`)** trước khi vào ngõ vào chịu áp `5V` của `U7` (`SN74LVC245A`, `VCC = +3.3V`) xuất về `/PF2_ALM1, /PF3_ALM2, /PF4_ALM3, /PF5_ALM4, /PE13_ALM5, /PE14_ALM6`.

### 2.4. Khối Khóa Liên Động Kép Phanh Điện Từ `PB14` (Cách Ly Quang `SSR-10DD/25DD`) & `E-STOP` 2 Kênh (`ISO 13849-1 PL d`)
- **Mạch lái ngõ kích quang `SSR-10DD/25DD` tại `J_BRK1` (`1: +5V`, `2: /BRK_OUT_N`):**
  - **Fail-Safe mặc định khóa phanh:** Chân `/PB14_BRAKE` có trở kéo xuống `R_PD_BRK1 = 10 kΩ` và cực `Gate` của N-MOSFET **`Q_BRK1`** (`AOD4184A` / `IRLZ44NPBF`) có trở khóa `R_PD_G1 = 10 kΩ` xuống `GND`. Khi mất nguồn, MCU đang Reset hoặc lỗi Watchdog `200 ms`, `Q_BRK1` ngắt hoàn toàn $\implies$ `/BRK_OUT_N` hở $\implies$ `SSR` ngắt $\implies$ lò xo cơ khí kẹp cứng trục Khâu 2 & Khâu 3 tức thì.
  - **LƯU Ý CÁCH LY ĐIỆN HỌC BẮT BUỘC (`5V` vs `24V`):** Trên mạch có gắn diode Schottky dập xung **`D_BRK1` (`SS34` / `1N5822`, Anode tại `/BRK_OUT_N`, Cathode nối lên `+5V`)** và đèn chỉ thị `LED_BRK1` + `R_LBRK1 (1 kΩ)`. Cổng `J_BRK1` được thiết kế chuyên biệt để cấp áp kích **`5VDC`** vào ngõ điều khiển cách ly quang **`3(+), 4(-)` của Rơ-le bán dẫn `SSR-10DD / SSR-25DD` (`3–32VDC Input`)** (hoặc đầu vào Opto `5V` cách ly). **TUYỆT ĐỐI CẤM đấu trực tiếp nguồn `+24VDC` vào chân `J_BRK1.2 (/BRK_OUT_N)`** để tránh xông ngược `+24V` qua `D_BRK1` vào bus `+5V`! Phía ngõ tải công suất `1(+), 2(-)` của `SSR` đóng cắt đường `+24V_SAFE` (sau tiếp điểm thường đóng `NC1` của `E-STOP`) nuôi 2 phanh từ `24VDC` Khâu 2 & Khâu 3 (mỗi phanh mắc song song ngược cực diode dập xung `1N5408`), giữ `0V_24V` **cách ly điện Galvanic 100%** khỏi `GND_5V`.
- **Cổng Dừng khẩn cấp `J_ESTOP1` (`1: ESTOP_IN`, `2: +5V`):**
  - Tiếp điểm 1 (`NC1`) của nút nấm `E-STOP` cắt cứng vật lý nguồn `+24VDC` cấp cho phanh độc lập hoàn toàn với vi điều khiển.
  - Tiếp điểm 2 (`NC2` thường đóng) nối từ `J_ESTOP1.2 (+5V)` trả về `J_ESTOP1.1`, đi qua mạch chia/lọc bảo vệ **`R_EXP1 (4.7 kΩ) + R_PD_ESTOP1 (10 kΩ) + C_ESTOP1 (100 nF) + DZ_EXP1 (3.9V: BZT52C3V9 / BZX55C3V9)`** đưa mức cao chuẩn (`~3.38V`, không bị dòng rò vùng knee dưới `1 mA` của Zener `3.3V` kéo sụt áp) vào chân `/PC0` (`J20.7`). Ngay khi nhấn `E-STOP` hoặc đứt dây cáp, mạch hở khiến `R_PD_ESTOP1` kéo `/PC0 = LOW` để STM32H7 ngắt xung Timer tức thì (`< 2 µs`).

### 2.5. Khối Giao Tiếp `UART1` (`460800 bps`) & 7 Rào Mở Rộng `J_PA1..J_PG1`
- **Cổng `J_UART1` (`1x03 2.54 mm`):** `Chân 1 = GND`, `Chân 2 = TX` (từ `/UART1_TX` `PA9 / J21.5` qua `R_UART1 = 47 Ω` + Schottky kép kẹp hai biên `D_UTX1`), `Chân 3 = RX` (qua `R_UART2 = 330 Ω` + `D_URX1` về `/UART1_RX` `PA10 / J21.6`); trong đó `D_UTX1, D_URX1` giữ chung `BAT54S` (`SOT-23`, `C47546`, $C_j < 10\,\text{pF}$, `1:GND, 2:+3V3, 3:Sig`) trên cả 2 bản để không làm méo sườn xung `460800 bps`.

---

## 3. BẢNG TỔNG HỢP SƠ ĐỒ CHÂN ĐẤU NỐI NGOẠI VI (KHỚP 1-1 VỚI `sơ đồ đấu nối tổng quan`)

| Ký hiệu Giắc | Loại Đầu Nối Thực Tế | Sơ Đồ Từng Chân (`Pin 1 .. Pin N`) | Thiết Bị Đấu Nối Bên Ngoài Tủ Điện |
| :---: | :--- | :--- | :--- |
| **`J_PWR1`** | Giắc nguồn `DC-005` (`5.5×2.1 mm`) | `1: /+5VIN` · `2: GND` · `3: GND` | Bộ nguồn `5VDC` nuôi mạch điều khiển (`+5V_DC` & `GND_5V`) |
| **`J_5V_OUT1`** | Đế cắm `1×02P` (`2.54 mm`) | `1: +5V` · `2: +5V` | Cấp `+5V` sau bảo vệ cho tiếp điểm 2 `E-STOP` / phụ kiện `5V` |
| **`J_GND_OUT1`** | Đế cắm `1×02P` (`2.54 mm`) | `1: GND` · `2: GND` | Mass logic `GND_5V` chung với `PUL-, DIR-, ENA-, ALM-, EGND` của 6 Driver `HBS57` |
| **`J_ESTOP1`** | Domino `2P` (`3.50 mm`, `KF350-2P`) | `1: ESTOP_IN (-> /PC0)` · `2: +5V` | Tiếp điểm thường đóng thứ 2 (`NC2`) của Công tắc dừng khẩn cấp `E-STOP` |
| **`J_BRK1`** | Domino `2P` (`3.50 mm`, `KF350-2P`) | `1: +5V` · `2: /BRK_OUT_N` (`Q_BRK1` Drain) | Ngõ kích cách ly quang `3(+), 4(-)` của **`SSR-10DD / SSR-25DD`** đóng cắt 2 Phanh `24V` |
| **`J_AXIS1..6`** | `6 ×` Domino `6P` (`3.50 mm`, `WJ350V-06P`) | **`1: /ENAk_OUT`** (`EN`) · **`2: /ALMk_IN`** (`AL`) · **`3: /DIRk_OUT`** (`DR`) · **`4: /STEPk_OUT`** (`ST`) · **`5: /ENCk_A_IN`** (`A+`) · **`6: /ENCk_B_IN`** (`B+`) | Đấu 1-đối-1 sang `ENA+, ALM+, DIR+, PUL+, ENC_EA+, ENC_EB+` của 6 bộ **`Driver HBS57 - Khớp 1..6`** |
| **`J_UART1`** | Header `1×03P` (`2.54 mm`) | `1: GND` · `2: TX (PA9)` · `3: RX (PA10)` | Giao tiếp `USART1` (`460800 bps`, CRC16 `0x29B1`) với máy tính chủ / USB-UART |
| **`JP_5V_MCU1`** | Jumper `1×02P` (`2.54 mm`) | `1: +5V` · `2: /5V_MCU` (`J20.3,4`) | Đóng khi nuôi bo lõi từ `J_PWR1`; mở khi cắm cáp USB-C trực tiếp vào `U11` trên bo lõi |
| **`J_PA1..J_PG1`** | `7 ×` Header đôi `2.54 mm` | `J_PA1 (2x4)`, `J_PB1 (2x6)`, `J_PC1 (2x6)`, `J_PD1 (2x5)`, `J_PE1 (2x3)`, `J_PF1 (2x4)`, `J_PG1 (2x8)` | Đưa toàn bộ GPIO dự phòng Port `A..G` và chân `GND` ra rào cắm mở rộng |

---

## 4. BẢNG ÁNH XẠ CHÂN CHUẨN ĐẾ CÁI `PinSocket_2x30` (`J20`, `J21` — BO LÕI CẮM NGỬA `FACE-UP`)

> **Quy tắc vật lý chống nhầm chẵn–lẻ:** Bo lõi `LXB723ZG-P1` hàn kim đực `U9, U10` ở mặt đáy và cắm **ngửa chip `STM32H723ZGT6` lên trên (`Face-Up`, `Col 1` bên phải $\rightarrow$ `Col 30` bên trái)** vào hai đế cái `PinSocket_2x30_P2.54mm_Vertical` (`J20, J21`). Bảng chân dưới đây được trích xuất tự động từ Netlist XML của `robot6dof_shield.kicad_sch`, khớp 100% thực tế vật lý:

### 4.1. Đế Trái/Trên `J20` (`LXB723_LEFT_2x30` — 60 Chân)

| Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng |
| :-: | :--- | :-: | :--- | :-: | :--- | :-: | :--- |
| **1** | `+3V3` | **16** | `/PC2_C` | **31** | `/PF15` | **46** | **`/PB14_BRAKE`** |
| **2** | `+3V3` | **17** | `/PA5` | **32** | `/PG0` | **47** | `/PB15` |
| **3** | `/5V_MCU` | **18** | `/PA4` | **33** | `/PG1` | **48** | `/PB12` |
| **4** | `/5V_MCU` | **19** | `/PA3` | **34** | `/PE7_ENA3` | **49** | `/PD9` |
| **5** | `/PA12` (`USB_DP`) | **20** | `/PA6_ENC3A` | **35** | `/PE9_STEP1` | **50** | `/PD8` |
| **6** | `/PA11` (`USB_DM`) | **21** | `/PA7_ENC3B` | **36** | `/PE8_ENA4` | **51** | `/PD11` |
| **7** | **`/PC0` (`ESTOP`)** | **22** | `/PC4` | **37** | `/PE11_ENC1B` | **52** | `/PD10` |
| **8** | `/PC1` | **23** | `/PC5` | **38** | `/PE10_ENA5` | **53** | `/PF6` |
| **9** | `/PA0_STEP4` | **24** | `/PB0` | **39** | `/PE13_ALM5` | **54** | `/PF10` |
| **10** | `/PA1` | **25** | `/PB1` | **40** | `/PE12_ENA6` | **55** | `/PF7` |
| **11** | **`NC` (Cách ly `VREF`)** | **26** | `/PB2` | **41** | `/PB11` | **56** | `/PF8` |
| **12** | `/PA2` | **27** | `/PF11_ENC6A` | **42** | `/PE14_ALM6` | **57** | `/PG6` |
| **13** | `GND` | **28** | `/PF12_ENC6B` | **43** | `/PB10` | **58** | `/PF9` |
| **14** | `GND` | **29** | `/PF13` | **44** | `/PE15` | **59** | `/PD13` |
| **15** | `/PC3_C` | **30** | `/PF14` | **45** | `/PB13` | **60** | `/PD12_STEP3` |

### 4.2. Đế Phải/Dưới `J21` (`LXB723_RIGHT_2x30` — 60 Chân)

| Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng | Chân | Tín hiệu / Mạng |
| :-: | :--- | :-: | :--- | :-: | :--- | :-: | :--- |
| **1..4** | `GND` (`1, 2, 3, 4`) | **18** | `/PE3` | **33** | `/PG11` | **48** | `/PA8_ENC1A` |
| **5** | **`/UART1_TX` (`PA9`)** | **19** | `/PE2_ENA1` | **34** | `/PG10` | **49** | `/PC9` |
| **6** | **`/UART1_RX` (`PA10`)** | **20** | `/PB8` | **35** | `/PG9` | **50** | `/PC8` |
| **7** | `/PF0_ENC5A` | **21** | `/PB9` | **36** | `/PD7` | **51** | `/PC7` |
| **8** | `/PC13` | **22** | `/PE0` | **37** | `/PD6_DIR6` | **52** | `/PC6_STEP5` |
| **9** | `/PF2_ALM1` | **23** | `/PE1` | **38** | `/PD5_DIR5` | **53** | `/PG8` |
| **10** | `/PF1_ENC5B` | **24** | `/PB7_ENC4B` | **39** | `/PD4_DIR4` | **54** | `/PG7` |
| **11** | `/PF3_ALM2` | **25** | `/PB6_ENC4A` | **40** | `/PD3_DIR3` | **55** | `/PG5` |
| **12** | `/PF4_ALM3` | **26** | `/PB5` | **41** | `/PD2` | **56** | `/PG4` |
| **13** | `/PF5_ALM4` | **27** | `/PB4_STEP2` | **42** | `/PC10` | **57** | `/PG3` |
| **14** | **`NC` (Cách ly `VBAT`)** | **28** | `/PB3_ENC2B` | **43** | `/PA15_ENC2A` | **58** | `/PG2` |
| **15** | `/PE6_ENA2` | **29** | `/PG15` | **44** | `/PD1_DIR2` | **59** | `/PD15` |
| **16** | `/PE5_STEP6` | **30** | `/PG14` | **45** | `/PD0_DIR1` | **60** | `/PD14` |
| **17** | `/PE4` | **31, 32** | `31:/PG13`, `32:/PG12` | **46, 47** | `46:/PC12`, `47:/PC11` | — | — |
