# HƯỚNG DẪN ĐẤU NỐI TỦ ĐIỆN & CHỌN LINH KIỆN NGOẠI VI ROBOT 6-DOF

> **Đồng bộ 1-1 tuyệt đối giữa 3 tầng thiết kế (`v3.0 — 2026-12-04`):**
> - Sơ đồ đấu nối tổng quan: [`so_do_dau_noi_tong_quan.kicad_sch`](file:///E:/DATN/bản%20vẽ/mach/sơ%20đồ%20đấu%20nối%20tổng%20quan/so_do_dau_noi_tong_quan.kicad_sch) · [`so_do_dau_noi_tong_quan.pdf`](file:///E:/DATN/bản%20vẽ/mach/sơ%20đồ%20đấu%20nối%20tổng%20quan/so_do_dau_noi_tong_quan.pdf)
> - Mạch điều khiển chính thức (SMT 4 lớp): [`robot6dof_shield.kicad_sch`](file:///E:/DATN/bản%20vẽ/mach/mạch%20điều%20khiển/gia%20công%20smt/robot6dof_shield.kicad_sch)
> - Quy chuẩn đấu nối hệ thống gồm **5 khung chức năng (19 khối thực thể)** trên khổ giấy **A0**.

---

## 1. CẢNH BÁO AN TOÀN ĐIỆN HỌC BẮT BUỘC TRƯỚC KHI ĐẤU DÂY

1. **TUYỆT ĐỐI KHÔNG dùng rơ-le cơ cuộn 24V (như Omron MY2N-D2) hay đưa `+24V` vào `J_BRK1.2`:**
   - Trên bo mạch `robot6dof_shield`, chân `J_BRK1.2` (`BRK_OUT_N`) nối qua MOSFET `Q_BRK1` (`AOD4184A`) và **có diode Schottky `D_BRK1 (SS34)` kẹp bảo vệ ngược thẳng lên đường nguồn `+5V`**.
   - Nếu đưa `+24V` vào `J_BRK1.2`, điện áp `24V` sẽ **xông ngược qua `D_BRK1` vào bus `+5V`**, phá hủy ngay `STM32H723`, `74HCT245`, `74LVC245A` và làm rơ-le kẹt không nhả!
   - **Giải pháp chuẩn duy nhất:** Bắt buộc dùng **Relay bán dẫn DC-DC cách ly quang `SSR-10DD` hoặc `SSR-25DD`** (đầu vào kích `3-32VDC` nối với `5V` của `J_BRK1`; đầu ra tải DC đóng cắt `+24V` cách ly hoàn toàn).
2. **Phân tách 3 miền Mass (`GND`) nhưng BẮT BUỘC khép kín hồi lưu Encoder `EGND <-> GND_5V`:**
   - **Miền động lực `0V_54V`:** Chỉ nối giữa bộ nguồn `54VDC` và chân `GND_PWR` của 6 Driver `HBS57` bằng dây nguồn công suất riêng (`16–18 AWG`). **KHÔNG nối chung với `0V_24V` hay `GND_5V`**, tuyệt đối không để dòng động lực chạy vòng qua bo điều khiển.
   - **Miền phanh & quạt `0V_24V`:** Chỉ nối giữa bộ nguồn `24VDC`, cực âm 2 cuộn phanh từ (`BRK_J2`, `BRK_J3`) và quạt tản nhiệt `FAN1 24V`. **KHÔNG nối chung với `GND_5V`.**
   - **Miền logic `GND_5V`:** Mass chuẩn `5V` của bo điều khiển (`J_PWR1.2,3` & `J_GND_OUT1`), nối tới:
     - Cực âm chung Opto điều khiển `DRVk.5` (**`PUL-/DIR-/ENA-/ALM-`**) trên cả 6 Driver `HBS57`.
     - Chân tham chiếu **`DRVk.13 (EGND)`** của cả 6 Driver `HBS57` (chỉ nối bằng dây tham chiếu tín hiệu về điểm sao `J_GND_OUT1` / `GND_5V` để làm mốc đọc xung `ENC_EA+/EB+`). **Lý do bắt buộc:** Trên `HBS57` thật, khối Opto `PUL-/DIR-/ENA-/ALM-` cách ly hoàn toàn với khối Encoder `EGND`. Vì bo mạch đọc trực tiếp ngõ ra đơn cực `ENC_EA+ / ENC_EB+` (`DRVk.14, 15 -> J_AXISk.5, 6`) so với `GND_5V`, nếu bỏ nổi `EGND` không nối về `GND_5V` sẽ hở mạch hồi lưu (`Floating Return`), mất xung Encoder hoặc dội nhiễu `54V` vào `74LVC245A`.
3. **Quy tắc chiều cắm bo lõi `LXB723ZG-P1` & Jumper `JP_5V_MCU1` khi nạp code / debug:**
   - **Bắt buộc cắm ngửa (`Face-Up` / `CHIP UP`):** Cắm bo lõi `STM32H723ZGT6` (`LXB723ZG-P1`) **ngửa mặt chip MCU lên trên** vào 2 hàng đế cái `J20, J21`, **cổng `USB-C` & rào `SWD` quay sang mép phải**, **chân `Pin 1` ở góc trên-phải** khớp đúng khung lụa `LXB723ZG-P1 (CHIP UP / PIN1 TOP-RIGHT)` và mũi tên `->` trên bo `robot6dof_shield` (tuyệt đối **không cắm úp** làm đảo chéo nguồn `+5V / +3V3 / GND`).
   - Khi cắm cáp **USB-C hoặc ST-Link V2** vào bo lõi `LXB723ZG-P1`: **BẮT BUỘC RÚT JUMPER `JP_5V_MCU1`** để tránh xung đột nguồn `5V` VBUS.
   - Khi vận hành tủ điện độc lập bằng nguồn ngoài tại `J_PWR1`: **ĐÓNG JUMPER `JP_5V_MCU1`**.

---

## 2. SƠ ĐỒ 5 KHUNG ĐẤU NỐI TRÊN TỦ ĐIỆN (19 KHỐI)

| Khung | Tên khối trên bản vẽ | Ký hiệu | Chức năng & Đấu nối chính xác |
| :---: | :--- | :--- | :--- |
| **1** | Bộ nguồn DC riêng | `U_PWR1` | Xuất 3 nguồn độc lập: `54VDC-10A` (`+54V / 0V_54V`), `24VDC-3A` (`+24V / 0V_24V`), `5VDC-3A` (`+5V / GND_5V` giắc `DC-005`) |
| **1** | Công tắc dừng khẩn cấp | `SW_ESTOP1` | Nút nhấn giữ 2 cặp tiếp điểm thường đóng độc lập (**`NC1`** cắt nguồn phanh `+24V`; **`NC2`** nối `J_ESTOP1.2 (+5V)` về `J_ESTOP1.1 (/PC0)`) |
| **2** | Relay bán dẫn phanh | `K_BRK1` | `SSR-10DD / SSR-25DD`: chân `3(+) <- J_BRK1.1 (+5V)`, `4(-) <- J_BRK1.2 (BRK_OUT_N)`; tải `1(+) <- +24V_QUA_ESTOP`, `2(-) -> +24V_SW` |
| **2** | Phanh từ Khâu 2 & Khâu 3 | `BRK_J2`, `BRK_J3` | Đấu song song sau chân `2(-)` của `K_BRK1` và về `0V_24V`; **mắc diode `1N5408` ngược song song ngay sát mỗi cuộn phanh** |
| **2** | Quạt tản nhiệt tủ điện | `FAN1` | Quạt `24VDC` đấu trực tiếp vào `+24V_DC / 0V_24V` (**trước `SW_ESTOP1` và `K_BRK1`** để quạt luôn chạy làm mát Driver khi nhấn E-STOP) |
| **3** | Mạch điều khiển 6-DOF | `U_CTRL1` | Bo `robot6dof_shield` (`LXB723ZG-P1` **cắm ngửa `Face-Up / CHIP UP`**, mặt chip STM32 ngửa lên trên, cổng `USB-C` quay sang phải): `J_PWR1`, `J_5V_OUT1`, `J_GND_OUT1`, `J_ESTOP1`, `J_BRK1`, `J_UART1`, `J_AXIS1..6` |
| **4** | 6 Driver & 6 Motor kín | `DRV1..6`, `MOT1..6` | `Leadshine HBS57` nhận tín hiệu Common-Cathode từ `J_AXIS1..6`, cấp `54V`, xuất 4 dây pha + 6 dây Encoder tới `57HSE2.2N/3N` |
| **5** | Máy tính HMI & USB-TTL | `U_PC1` | Kết nối PC chạy Python HMI qua `J_UART1` (`460800 bps 8N1`, CRC16 `0x29B1`, cắm chéo `TX <-> RX`, `USB-TTL` mức `3.3V`) & nạp SWD `ST-Link V2` |

---

## 3. BẢNG ÁNH XẠ CHÂN ĐẤU NỐI CHI TIẾT (`robot6dof_shield` <-> NGOẠI VI)

### 3.1. Cụm Nguồn, An Toàn, Phanh & Giao Tiếp (`U_CTRL1` Phía Trái)

| Giắc trên PCB | Loại chân / Vỏ | Chân 1 | Chân 2 | Chân 3 | Đấu tới đâu trên sơ đồ tổng quan |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **`J_PWR1`** | Jack tròn `DC-005` (`5.5×2.1 mm`) | **`+5VIN`** (trục giữa) | **`GND_5V`** (vỏ) | **`GND_5V`** (vỏ phụ) | Nguồn `Adapter 5VDC-3A` (`U_PWR1.5, U_PWR1.6`); qua cầu chì tự phục hồi `F1 2A PTC` (`JK-MSMD200-24V`, `Itrip=4A`) + MOSFET chống ngược cực `Q_PWR1` |
| **`J_5V_OUT1`** | Rào cái `1×2P 2.54 mm` | **`+5V`** (sau `Q_PWR1`) | **`+5V`** (sau `Q_PWR1`) | — | Nối vào `NC2_VÀO` của nút `SW_ESTOP1` (tiếp điểm phụ thứ 2) |
| **`J_GND_OUT1`** | Rào cái `1×2P 2.54 mm` | **`GND_5V`** | **`GND_5V`** | — | Điểm sao chia dây Mass logic `GND_5V` tới **`DRVk.5` (`PUL-/DIR-/ENA-/ALM-`)** và **`DRVk.13` (`EGND`)** |
| **`J_ESTOP1`** | Domino `2P 3.5 mm` (`KF350`) | **`/PC0` (`ESTOP_IN`)** | **`+5V`** | — | Đấu qua `NC2` của `SW_ESTOP1`: bình thường đóng nối `+5V -> /PC0` (`RUN`); ấn E-STOP mở mạch, trở `R_PD_ESTOP1 (10kΩ)` kéo `/PC0` về `0V` (`STOP`) |
| **`J_BRK1`** | Domino `2P 3.5 mm` (`KF350`) | **`+5V`** | **`BRK_OUT_N` (`Q_BRK1`)** | — | Pin 1 $\rightarrow$ chân **`3(+)`** `SSR-10DD/25DD`; Pin 2 $\rightarrow$ chân **`4(-)`** `SSR-10DD/25DD` *(TUYỆT ĐỐI KHÔNG NỐI 24V)* |
| **`J_UART1`** | Header đực `1×3P 2.54 mm` | **`GND_5V`** | **`UART1_TX` (`/PA9`)** | **`UART1_RX` (`/PA10`)** | Pin 1 $\leftrightarrow$ `GND` USB-TTL; Pin 2 (`TX`) $\rightarrow$ **`RXD`** USB-TTL; Pin 3 (`RX`) $\leftarrow$ **`TXD`** USB-TTL (`3.3V TTL`) |

### 3.2. Cụm 6 Giắc Điều Khiển Trục (`J_AXIS1..J_AXIS6` — Chuẩn `Common-Cathode`)

Mỗi giắc `J_AXISk` (`k = 1..6`) trên `robot6dof_shield` là rào/domino **6 chân (`AXISk_6P`)** tương thích 1-1 với Driver `HBS57`:

| Chân `J_AXISk` | Ký hiệu mạch | Mức logic & Bảo vệ trên PCB | Chân tương ứng trên `Leadshine HBS57` (`DRVk`) | Lưu ý đấu nối thực tế |
| :---: | :--- | :--- | :--- | :--- |
| **Pin 1** | `ENk` | Ngõ ra `5V` (`74HCT245 + 33Ω`), kèm **`10kΩ` pull-up `+3.3V`** (`Safe Torque Off`: mặc định xuất `+5V` ngắt momen khi MCU Reset) | `ENA+` (`DRVk.3`) | Bắt buộc khớp mức Enable theo cấu hình firmware |
| **Pin 2** | `ALMk` | Ngõ vào kéo lên `+5V` qua **`4.7kΩ`** (`R_PU_A1..6`) + nối tiếp **`1kΩ`** (`R_ALM1..6`) + Zener **`3.9V`** (`BZT52C3V9`) $\rightarrow$ `74LVC245A` (`U7`) | `ALM+` (`DRVk.4`) | Kéo xuống `GND_5V` khi Driver báo lỗi |
| **Pin 3** | `DIRk` | Ngõ ra `5V` (`74HCT245 + 33Ω`) | `DIR+` (`DRVk.2`) | Đảo chiều quay trục |
| **Pin 4** | `STEPk` | Ngõ ra `5V` (`74HCT245 + 33Ω`) | `PUL+` (`DRVk.1`) | Xung STEP tốc độ cao |
| **Pin 5** | `ENCk_A+` | Ngõ vào kéo lên `+5V` qua **`2.2kΩ`** (`R_PU_E1..12`) + lọc RC (**`100Ω + 220pF C0G`**, `fc ≈ 7.23 MHz`) $\rightarrow$ `74LVC245A` (`U5, U6` 5V-tolerant) | `ENC_EA+` (`DRVk.14`) | Trích nhánh song song từ dây `EA+` giữa `MOTk.7` và `DRVk.14` |
| **Pin 6** | `ENCk_B+` | Ngõ vào kéo lên `+5V` qua **`2.2kΩ`** (`R_PU_E1..12`) + lọc RC (**`100Ω + 220pF C0G`**, `fc ≈ 7.23 MHz`) $\rightarrow$ `74LVC245A` (`U5, U6` 5V-tolerant) | `ENC_EB+` (`DRVk.15`) | Trích nhánh song song từ dây `EB+` giữa `MOTk.8` và `DRVk.15` |
| *Chung 6 trục* | `GND_5V` | Từ `J_GND_OUT1` / `U_PWR1.6` | **`PUL-/DIR-/ENA-/ALM-` (`DRVk.5`)** & **`EGND` (`DRVk.13`)** | Chụm chung cực âm tín hiệu điều khiển vào 1 cọc và nối liên thông tham chiếu **`EGND -> GND_5V`** |

### 3.3. Đấu Nối Cực Tải Relay Bán Dẫn `SSR-10DD / SSR-25DD` & 2 Phanh Từ `24V`

1. Cực **`1 (+)`** (`SSR`): Đấu từ nguồn **`+24V_DC`** $\rightarrow$ qua cầu chì ống **`3A`** $\rightarrow$ qua tiếp điểm **`NC1`** của `SW_ESTOP1` $\rightarrow$ vào chân **`1 (+)`** của `SSR`.
2. Cực **`2 (-)`** (`SSR`): Ra dây **`+24V_SW`** $\rightarrow$ chia nhánh vào cực Dương (`+`) của `BRK_J2` (Khâu 2) và `BRK_J3` (Khâu 3).
3. Cực Âm (`-`) của `BRK_J2` và `BRK_J3` đấu về **`0V_24V`**.
4. **Diode dập xung ngược `1N5408` (bắt buộc):** Hàn ngay sát 2 đầu dây mỗi cuộn phanh — **đầu có vạch bạc (Cathode) nối cực `+24V_SW`**, **đầu đen (Anode) nối cực `0V_24V`** (nếu đấu ngược sẽ nổ cầu chì `3A` ngay khi cấp điện!).

---

## 4. DANH MỤC LINH KIỆN & VẬT TƯ TỦ ĐIỆN ĐỀ XUẤT MUA (KÈM LINK ĐẶT HÀNG TRỰC TIẾP)

> **Tài liệu danh mục chèn báo cáo & bảng tính mua hàng đồng bộ 1-1:**
> - Bản Word chèn thẳng thuyết minh Đồ án (khổ A4 dọc, không vỡ cột): [`DANH_MUC_LINH_KIEN_DE_CHEN_BAO_CAO.docx`](file:///E:/DATN/bản%20vẽ/mach/DANH_MUC_LINH_KIEN_DE_CHEN_BAO_CAO.docx)
> - Bảng tính Excel bấm mở link mua 1 chạm: [`DANH_MUC_MUA_LINH_KIEN_KEM_LINK.xlsx`](file:///E:/DATN/bản%20vẽ/mach/mạch%20điều%20khiển/gia%20công%20smt/DANH_MUC_MUA_LINH_KIEN_KEM_LINK.xlsx)
> - BOM chi tiết 36 mã trên mạch điều khiển SMT: [`BOM_MUA_LINH_KIEN_SMT.md`](file:///E:/DATN/bản%20vẽ/mach/mạch%20điều%20khiển/gia%20công%20smt/BOM_MUA_LINH_KIEN_SMT.md)

| STT | Tên linh kiện / Vật tư | Quy cách kỹ thuật bắt buộc | Số lượng | Link web đặt mua trực tiếp (Bấm mở ngay) | Ghi chú chọn mua |
| :---: | :--- | :--- | :---: | :--- | :--- |
| 0 | **Bo lõi MCU `STM32H723ZGT6` (`LXB723ZG-P1`)** | ARM Cortex-M7 `550 MHz`, `1MB Flash`, `2×30P` cắm ngửa `Face-Up` vào `J20, J21` | **1 bo** | [Shopee VN](https://shopee.vn/search?keyword=STM32H723ZGT6%20core%20board) · [Hshop](https://hshop.vn/search?q=STM32H723) · [MCU LCSC C2847644](https://www.lcsc.com/product-detail/C2847644.html) | Hàn 2 hàng kim đực `2×30P` ở đáy bo lõi, cắm ngửa mặt chip lên trên (`CHIP UP`) |
| 1 | Driver vòng kín `Leadshine HBS57` | `24–50/54VDC`, nhận xung `5V–24V`, có ngõ `ALM+`, ngõ Encoder `EA+/EB+` | **6 bộ** | [CNC3DS](https://cnc3ds.com/products/dong-co-hybrid-servo-2-2nm-hbs57-57hse2-2-pfde) · [CNC Việt Pro](https://cncvietpro.com/product/2-2nm-dong-co-hybrid-57hse2.2n-driver-hbs57/) · [Kỷ Nguyên Máy](https://kynguyenmay.vn/products/bo-pfde-dong-co-hybrid-servo-2-2nm-57hse2-2n-plus-driver-hbs57) | Đi kèm bộ dây cáp Encoder DB15 / giắc công nghiệp chuẩn của motor |
| 2 | Động cơ bước vòng kín `57HSE2.2N / 57HSE3N` | Size `57`, tích hợp Encoder `1000 CPR`, lực giữ `2.2–3.0 N.m` (**4 thường + 2 có phanh `24V`**) | **6 bộ** | • Bản thường (4 bộ): [Mạch Việt CNC](https://machviet.com/bo-dong-co-hybrid-servo-pfde-2-2nm-57hse2-2n-va-driver-hbs57.html) · [Shopee VN](https://shopee.vn/search?keyword=57HSE2.2N%20HBS57)<br>• Có phanh 24V (2 bộ): [Shopee VN (Có phanh)](https://shopee.vn/search?keyword=57HSE%20phanh%20tu%2024V) · [CNC3DS](https://cnc3ds.com/search?type=product&q=57HSE) | Riêng **Khâu 2 & Khâu 3** bắt buộc chọn bản tích hợp sẵn **phanh từ giữ tải `24VDC`** |
| 3 | Bộ nguồn tổ ong `54VDC` *(hoặc `48VDC` chỉnh lên `54VDC`)* | Công suất tối thiểu `500W` (`~10A`) | **1 bộ** | [Thegioiic](https://www.thegioiic.com/search?q=Meanwell+48V+10A) · [Nshopvn](https://nshopvn.com/?s=nguon+to+ong+48V&post_type=product) · [Shopee VN](https://shopee.vn/search?keyword=nguon%20to%20ong%2048V%2010A) | Cấp riêng cho 6 chân `+Vdc / GND_PWR` của `HBS57` (`HBS57` tối đa ~`60VDC` đỉnh — chỉnh `Vadj` chuẩn `54VDC`) |
| 4 | Bộ nguồn tổ ong `24VDC-3A..5A` (`75W–120W`) | Điện áp chuẩn `24VDC ±5%`, dòng `>= 3A` (khuyên dùng `MeanWell LRS-75-24`) | **1 bộ** | [Thegioiic](https://www.thegioiic.com/search?q=LRS-75-24) · [Hshop](https://hshop.vn/search?q=LRS-75-24) · [Nshopvn](https://nshopvn.com/?s=nguon+to+ong+24V+5A&post_type=product) | Cấp riêng cho 2 phanh từ `24V` + quạt tủ điện `24V` (`0V_24V` cách ly hoàn toàn `GND_5V`) |
| 5 | Adapter nguồn `5VDC-3A` jack tròn `DC-005` (`5.5×2.1 mm`) | Tâm dương (`+`), vỏ âm (`-`), kim lỗ `2.1mm` khớp `DC-005` kim `2.0mm`, ổn áp `5.0V–5.2V` | **1 bộ** | [Thegioiic](https://www.thegioiic.com/search?q=Adapter+5V+3A) · [Hshop](https://hshop.vn/search?q=Adapter+5V+3A) · [Banlinhkien](https://banlinhkien.com/search?q=Adapter+5V+3A) | Cắm trực tiếp vào `J_PWR1`; chọn loại có tụ lọc sạch, không sụt áp dưới `4.8V` |
| 6 | **Relay bán dẫn `SSR-10DD` hoặc `SSR-25DD` + đế tản nhiệt** | Đầu vào kích `3–32VDC`, đầu ra **DC-DC `5–60VDC`**, dòng tải `10A / 25A` | **1 bộ** | [Thegioiic](https://www.thegioiic.com/search?q=SSR-10DD) · [Nshopvn](https://nshopvn.com/?s=SSR-10DD&post_type=product) · [Hshop](https://hshop.vn/search?q=SSR-10DD) · [Banlinhkien](https://banlinhkien.com/search?q=SSR-10DD) | **KHÔNG mua loại `DA` (AC output)** hay rơ-le cơ `24V`! Phải đúng mã **`DD`** (DC-to-DC) |
| 7 | Nút nhấn dừng khẩn cấp `E-STOP` 2 khối tiếp điểm | Đầu nấm đỏ nhấn giữ xoay nhả (`LA38-11ZS` / `XB2-BS542`), gồm **2 khối `NC` tách rời** | **1 bộ** | [Nshopvn](https://nshopvn.com/?s=LA38&post_type=product) · [Thegioiic](https://www.thegioiic.com/search?q=XB2-BS542) · [IC Đây Rồi](https://icdayroi.com/search?query=LA38) | Lắp 2 cặp `NC` độc lập: `NC1` chịu dòng cắt `+24V` phanh; `NC2` cấp tín hiệu logic `+5V -> J_ESTOP1.1` |
| 8 | Diode dập xung `1N5408` (`3A - 1000V`) | Gói `DO-201AD` chân cắm to | **2–4 con** | [Thegioiic](https://www.thegioiic.com/search?q=1N5408) · [IC Đây Rồi](https://icdayroi.com/search?query=1N5408) · [LCSC C75992](https://www.lcsc.com/product-detail/C75992.html) | Hàn song song ngược cực ngay sát cuộn phanh `BRK_J2`, `BRK_J3` (vạch bạc nối `+24V_SW`) |
| 9 | Cầu chì ống thủy tinh + vỏ giữ dây & CB tổng | Định mức `3A` (bảo vệ nhánh `24V` phanh), `10A–15A` (`54V`) & `MCB 2P 16A` đầu vào `220VAC` | **1 bộ** | [Thegioiic (Cầu chì 3A)](https://www.thegioiic.com/search?q=Cau+chi+ong+3A) · [Thegioiic (MCB 2P)](https://www.thegioiic.com/search?q=MCB+2P+16A) · [Nshopvn](https://nshopvn.com/?s=vo+cau+chi&post_type=product) | Cầu chì `3A` lắp ngay sau nguồn `+24V` trước vào `NC1 E-STOP` |
| 10 | Quạt tản nhiệt tủ điện `24VDC` | Kích thước `80×80 mm` hoặc `120×120 mm`, `24VDC` kèm lưới chắn | **1–2 cái** | [Thegioiic](https://www.thegioiic.com/search?q=Quat+24V+80x80) · [Nshopvn](https://nshopvn.com/?s=quat+24V+8x8&post_type=product) · [Banlinhkien](https://banlinhkien.com/search?q=quat+24V) | Đấu trước `E-STOP` và `SSR` để tản nhiệt liên tục cho Driver & SSR |
| 11 | Mạch chuyển `USB-TTL` (`FT232RL / CP2102`) & `ST-Link V2` | Chọn module **có gạt/chân mức logic `3.3V`**, dây cắm `Dupont cái-cái` | **1 bộ** | [Thegioiic FT232RL](https://www.thegioiic.com/search?q=FT232RL) · [Hshop ST-Link V2](https://hshop.vn/search?q=ST-Link+V2) · [IC Đây Rồi](https://icdayroi.com/search?query=ST-Link+V2) · [Banlinhkien](https://banlinhkien.com/search?q=ST-Link+V2) | `USB-TTL` nối `J_UART1` (`460800 bps`); `ST-Link V2` nạp `STM32H723` qua bo lõi (nhớ rút `JP_5V_MCU1`) |
| 12 | Cáp bọc giáp chống nhiễu `RVVP`, Dây nguồn & Cos kim | Nguồn `54V/24V`: đồng `16–18 AWG`; tín hiệu `STEP/DIR/ENC`: cáp bọc lưới `RVVP 6×0.3mm²` (`22 AWG`) + đầu cos kim | **Theo tủ** | [Thegioiic (Cáp chống nhiễu)](https://www.thegioiic.com/search?q=Cap+chong+nhieu+6+loi) · [Shopee VN (RVVP 6x0.3)](https://shopee.vn/search?keyword=cap%20chong%20nhieu%20RVVP%206%20loi) · [Nshopvn (Cos kim)](https://nshopvn.com/?s=dau+cos+kim&post_type=product) | Bấm đầu cos kim `E0508/E1508`, nối lưới chống nhiễu 1 đầu về mass vỏ tủ; chia rõ màu dây (`Đỏ: +V`, `Đen: 0V/GND`) |
