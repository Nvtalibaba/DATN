# TÓM TẮT QUẢN TRỊ

Tài liệu trình bày cơ sở động lực học phi tuyến 6-DOF, thiết kế bộ điều khiển tối ưu LQR/LQI rời rạc (CARE/DARE) và kiến trúc 5 tầng **Deep LQR v6** trên MuJoCo v2. Phần triển khai tập trung vào nhánh vòng kín encoder **`lqr_enocder`** (`v504` $\to$ `v507` $\to$ `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ **`v518`** Full Hybrid `0x77`) trên **STM32H723ZGT6 (550 MHz)**. Bản chốt **`v518`** đã hoàn tất mô phỏng `S2`, vượt **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS**, nạp thật **`FLASHED_ON_STM32H723`** và đạt **`8/8` LIVE HIL `COM8` PASS** với thực đo DWT tĩnh **`44,0 µs tĩnh (max 45,0 µs)`**, streaming **`56–57 µs`** và **`DMA1_Stream4 fill_max = 23,8 µs`**.

Các kết quả định lượng chủ chốt (từ `phan_tich_lqr_datn.py` — tối ưu tốc độ **`100,84 s → 12,06 s`** compute [`8,36×`, tổng thời lượng cả vẽ `9/9` hình 300 DPI = **`14,11 s`**], hợp nhất 3 lõi 2 khối lượng thành 1 lõi duy nhất cắt **`−925 LOC`** với **`max|diff| = 9,15 × 10⁻²⁰ rad`**, tái kiểm định đồng bộ Đợt 5 `S1 (11,06 s) → S2 (14,11 s)` khớp **`45/45` khóa số liệu `100%`** cùng **`22/22` PNG `300 DPI` & `AR ≤ 2,0407`** — cùng hồ sơ kiểm định dự án):
- **Mô hình vật lý & 8 sai lệch kiểm toán (`DISC-01`–`DISC-08`):** Mô hình CAD `ctay_rb_new` / MuJoCo v2 có tổng khối lượng **$17{,}9933\text{ kg}$** (**29 chi tiết**: 15 chi tiết Al 6061-T6 $5{,}2213\text{ kg}$ + 14 mua ngoài $12{,}7720\text{ kg}$; 6 khâu chuyển động $16{,}7292\text{ kg}$), tỷ số truyền $N = (18, 70, 100, 33, 21, 1)$. Đối chiếu minh bạch 2 hồ sơ DH — vận hành thực tế `134/373/258 mm` vs CAD/MuJoCo `131/365/258,6148 mm` (chênh **$8{,}7773\text{ mm}$** tại Home), chuẩn hóa J4 `HPG-14A-33` và khóa cứng giới hạn hộp số `CSF-17-100-2UH` ($T_N = 24, T_R = 54, T_M = 108\text{ N·m}$).
- **Nghiệm Riccati 1 kHz, tích phân LuGre L-ổn định & bền vững 6 họ điều khiển:** Với trễ vòng số $T_d = 1{,}2\text{ ms}$, cả 6 khớp LQI rời rạc đạt ổn định tiệm cận chặt (thặng dư $\le 1{,}55 \times 10^{-15}$, $\rho \in [0{,}9706, 0{,}9803]$, $\text{GM} \in [18{,}95, 27{,}31]\text{ dB}$, $\text{PM} \in [57{,}60°, 67{,}38°]$, $S_{\text{peak}} \le 1{,}52\text{ dB}$) và bền vững toàn dải tải **$\pm 30\%$** ($\min\text{PM} = 53{,}09°$). Cửa sổ tối ưu Bryson là $\alpha_{QR} \in [0{,}5\times, 2{,}0\times]$ ($f_{\text{BW,J3}} \le 33{,}7\text{ Hz} < 50\text{ Hz}$). Bộ tích phân **Coupled Implicit-Exponential LuGre + Schur 2-Mass** đạt ổn định không điều kiện (`ρ_max = 0,992231 < 1,0`, ổn định hóa J6 từ `1,1092 → 0,5283`, `0/199` Nyquist flips, thụ động `max(ΔE) = −3,00 × 10⁻¹⁷ J ≤ 0`, `c_phantom = 0`). Qua 9 tổ hợp $\pm 15\%$ khối lượng $\times \pm 20\%$ ma sát, **Hybrid Deep-LQR + DOB + PA7** đạt đường viền 3D nhỏ nhất bảng (**$0{,}4672\text{ mm}$**, RMSE danh định/TB **$0{,}5593 / 0{,}5709\text{ mm}$**, xấu nhất $0{,}6664\text{ mm}$, độ gợn **$0{,}872\text{ N·m/ms}$** mượt hơn `14,9×` LQR & `21,1×` SMC và `0/6` khớp chạm bão hòa với đỉnh J3 $\le 48{,}0\%\;T_R$).
- **Huấn luyện đa GPU Swarm Deep LQR v6 (75 kịch bản MuJoCo v2):** Cụm 8 worker Colab tích lũy **$67\,619{,}3\text{ tỷ}$ bước $1\text{ ms}$** và **$1\,671{,}8\text{ triệu}$ mẫu RNE** (phiên chốt `V6_S57_NVIDIAA1_463`), kéo RMSE 75 bài từ **$43{,}7602\text{ mm}$** (PD) xuống **$0{,}3859\text{ mm}$** (**$113{,}4\times$**), đỉnh J3 **$22{,}0\text{ N·m} < T_N$**, sụt phanh PB14 **$0{,}0000\text{ mm}$**; riêng **64/64 bài thư pháp** đạt TB **$0{,}2777\text{ mm}$** ($100\% \le 0{,}4573\text{ mm}$).
- **Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`), ISO 9283 tách 2 đường chuẩn & HMI `v2.0`:** Bản chốt hiện hành **`v518`** (`ROBOT_APP_VERSION = 518`, `FLASHED_ON_STM32H723`, `550 MHz`, `42 °C`, `3,350 V`, `0 Errors / 0 Warnings -Werror`, **`ENCODER.bin = 160.416 B`** [`15,30%` Flash], `SHA256 = 1FF9BB5E7C1B20B51968A00853C3B797940D0DE6D294C26644F58EA3375CDA74`, nạp qua `nap_code_lqr_v518.bat` [`mode=UR`]) đạt **`ITCMRAM = 30.240 / 64.512 B [46,88% ≤ 47,0%]`** và `DTCMRAM tĩnh = 78.064 / 131.072 B [59,56%]` (tổng kèm `._user_heap_stack` = **`94.960 B [72,45%]`**, dư `15.632 B` tới MPU R6 `1 KB`). Các vùng còn lại gồm `SRAM1_D2 = 5.184 B [31,64%]`, `SRAM2_D2 = 10.304 B [62,89%]`, `RAM_D1 = 4.820 B [1,47%]`, đạt **`ITCM_RODATA_REFS = 0`**, `0` hot Flash veneers, `0 .f64`, `5+1` Fault Handlers = `0 B` stack, khóa an toàn `0 BSy|BRy` & `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung, và vượt **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`0` UB)** (`SIL-17 = 0,00210 N·m`, `J1-D 0,80/1,60`, `ρ_9 = 0,92433 < 0,95`). Trên silicon thật **`STM32H723ZGT6` (`COM8 @ 460.800 bps`)**, **`v518`** hoàn tất **`8/8` LIVE HIL PASS (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK)**: `WCET` tĩnh `0x77 / 0x07 / 0x57 / 0x00` hạ xuống **`44,0 / 44,0 / 44,0 / 44,0 µs`** (`max = 45,0 µs`, `rx_diag = 43–44 µs`, `4,4%` CPU, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**, giảm `−12 µs` vs `v516`). Ở tải động, `6`-trục PVT Q46 `0x2A` đạt **`60 µs`**, `5/5` pha streaming PVT `0x26` (`3.259` khung, `max_step_err = 0`) đạt **`56–57 µs`** (`5,7%` CPU, nhanh `5,70×` vs `v501`), **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516`), kèm xác thực `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift). Chứng minh **Lyapunov 6-DOF ghép `768` tư thế** (`256 × ±15% M`, `0` kẹp sàn `0,30·T_R`) đạt **`c_sat / V_UUB = 18,56×`** @ 5% & **`11,80×`** @ 10% (`r_UUB,TCP = 3,768 / 5,258 mm`, $z = 120\text{ mm}$) và **`16,81× / 9,86×`** cho **`Mode1U z = 0 mm`** (`r_TCP = 4,2170 / 6,0041 mm`, `α = 2,008 s⁻¹`, `τ_decay = 498,0 ms`, `RK4 = 100,0%`). ISO 9283 tách rõ **Track A `HYBRID_V509_STM32` (`v518`)** (**`AT = 0,3289 mm`**, `RT = 0,4744 mm`, **`CO = 0,9898 mm`**, `RP = 0,1976 mm`, `AP = 0,1895 mm`, `ST = 0,0 ms`, **`J3 = 39,0% T_R`**) vs **Track B `LQR_DARE_REF`** (`AT = 0,3283 mm`, `CO = 0,7479 mm`, `RP = 0,2887 mm`, `ST = 336,1 ms`). Đối chiếu Trước/Sau `ko_encoder` vs `v518` giảm `RMSE_3D` **`1,5204 → 0,2094 mm (−86,23%)`**, `dZ_RMS` **`959,38 → 59,53 µm (−93,79%)`**, ĐK B `+12%` tải giảm **`1,7918 → 0,3520 mm (−80,35%)`** trên `20/20` câu & `34/34` chữ mẫu + `S1..S5`. Phần mềm **`HMI v2.0` ISA-101** tinh gọn còn **`18` tệp = `24.990 LOC`** (`−46,1%`, `0` Checkbutton/Radiobutton/MenuChk, `Segoe UI 10pt`, nút **`ĐẶT GỐC`**, `144 DPI @ 1280×720 0 px cắt`, `0` `scipy`/`openpyxl`, `12/12` `views_charts` FULL-BLIT `< 10 ms` [`FFT 3,86 ms`], `3/3` `DoThiKhop < 10 ms`, Banded LOESS `≤ 4,00 MB`, `FK(IK) = 2,81 × 10⁻¹⁶ m < 10⁻¹⁵ m` + chặn ma trận ngoài SO(3)). Hệ kết hợp **`TOPP-RA V5b`** (`20/20` câu `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`**), cold import `protocol = 2,76 ms`, `trajectory = 94,63 ms`, **`realtime_gon = 48,04 ms`** (`4,88×` vs `v501`), `views = 7,49 ms ≤ 10 ms`, và Pytest tổng thể **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + **`8/8` LIVE HIL `COM8` `91,39 s`**, `0 failed, 0 skipped, 0 xfailed`).
- **Kiểm toán PCB 4 lớp ↔ Firmware (`40/40` chân) & An toàn PL d:** Bo SMT `robot6dof_shield` (`99,1 × 99,1 mm`) khớp `40/40` chân (`0 ERC / 0 DRC / 0 Unconnected / 0 Parity`), lọc RC `7,234 MHz / 314,5 kHz`, opto HBS57 `11,59 mA`; `PC0` không bị `bypass_alarm` che và phanh **PB14** giữ stator `70 ms` (`140u`, đã kiểm định chống tranh chấp giữ phanh `Cat.1` tại ca `SIL-24`) + `35 ms` preload + `50 ms` dwell + `GPIOB->IDR` (chi tiết Mục 7.4 & Mục 5.4 Thuyết minh Tổng hợp).

---

# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT

Các ký hiệu toán học và chữ viết tắt chuyên ngành sử dụng thống nhất trong toàn bộ chuyên đề được tổng hợp tại Bảng 0.1.

**Bảng 0.1: Danh mục ký hiệu toán học và chữ viết tắt chuyên ngành**

| Ký hiệu / Viết tắt | Đơn vị / Loại | Ý nghĩa kỹ thuật |
|---|---|---|
| $q, \dot{q}, \ddot{q}$ | $\text{rad}, \text{rad/s}, \text{rad/s}^2$ | Véc-tơ vị trí, vận tốc và gia tốc góc 6 khớp trong hệ tọa độ D–H |
| $q_m, q_L$ | $\text{rad}$ | Góc phía rotor động cơ (quy dẫn sau hộp số) và góc phía khâu tải |
| $M(q), C(q,\dot{q}), G(q)$ | $\text{kg}\cdot\text{m}^2, \text{N}\cdot\text{m}$ | Ma trận quán tính $6\times 6$, ma trận Coriolis–ly tâm và véc-tơ trọng lực |
| $M_6, G_6, \omega_{n,i}$ | $\text{kg}\cdot\text{m}^2, \text{N}\cdot\text{m}, \text{rad/s}$ | Động lực học giải tích 24/21-basis trên MCU và tần số riêng tự nhiên khớp $i$ |
| $K_s, C_s, \delta_{\text{bl}}$ | $\text{N}\cdot\text{m/rad}, \text{N}\cdot\text{m}\cdot\text{s/rad}, \text{rad}$ | Độ cứng xoắn hộp số, hệ số giảm chấn xoắn và nửa độ rơ khe hở |
| $k_{\text{eff,series}}$ | $\text{N}\cdot\text{m/rad}$ | Độ cứng xoắn tương đương nối tiếp toàn cụm trục–hộp số–bích ($1/K_j^{-1}$) dùng bù võng tĩnh TCP |
| $J_{\text{arm},i}, J_{\text{link,eff}}$ | $\text{kg}\cdot\text{m}^2$ | Quán tính rotor quy dẫn sau hộp số ($N_i^2 J_{m,i}$) và quán tính khâu hiệu dụng ($J_{\text{link,eff},6} = 2{,}0\times 10^{-6}$) |
| $r_{J,i}$ | — | Tỷ số lệch quán tính tải/động cơ khớp $i$: $r_{J,i} = M_{ii}(q) / J_{\text{arm},i}$ |
| $N_i$ | — | Tỷ số truyền hộp số khớp $i$: $(18, 70, 100, 33, 21, 1)$ |
| $T_N, T_R, T_M$ | $\text{N}\cdot\text{m}$ | Mô-men định mức liên tục, mô-men đỉnh lặp lại (trần khóa cứng datasheet) và mô-men tức thời cực đại |
| $T_s, T_d, T_{\text{osc}}$ | $\text{s}$ | Chu kỳ lấy mẫu ($1{,}0\text{ ms}$), trễ vòng số tổng ($1{,}2\text{ ms}$) và chu kỳ tắt dần bộ tạo dạng xung ($81{,}669\text{ ms}$) |
| $Q, R, P, K, Q_{\text{notch}}$ | — | Ma trận trọng số LQR, nghiệm Riccati, độ lợi hồi tiếp và hệ số phẩm chất bộ lọc Notch ($Q_{\text{notch}} \in [0{,}5;\; 30{,}0]$) |
| $K_p, K_d, K_i, \alpha_{QR}$ | — | Độ lợi LQI 2 vùng chuyển lịch và hệ số tỷ lệ trọng số Bryson ($Q_a = \alpha_{QR}\,Q_{a,\text{Bryson}}$) |
| $\rho(A_{\text{cl}})$ | — | Bán kính phổ ma trận vòng kín rời rạc (điều kiện ổn định: $\rho < 1$) |
| $\text{GM}, \text{PM}$ | $\text{dB}, \text{độ}$ | Biên dự trữ biên độ và biên dự trữ pha vòng hở trên đồ thị Bode |
| $S_{\text{peak}}, T_{\text{peak}}$ | $\text{dB}$ | Đỉnh hàm độ nhạy $S_{\text{peak}} = \sup_\omega \lvert{S(j\omega)}\rvert$ và đỉnh hàm độ nhạy bù $T_{\text{peak}} = \sup_\omega \lvert{T(j\omega)}\rvert$ |
| $\alpha_{\text{sys}}$ | $\text{s}^{-1}$ | Tốc độ suy giảm mũ toàn cục trong bất đẳng thức Lyapunov ghép nối 6-DOF |
| AT / CO / RT / RP | $\text{mm}$ | Các chỉ tiêu ISO 9283: độ chính xác đường đi, sai số đường viền, độ lặp lại đường đi và độ lặp lại vị trí |
| CAD / DH / HMI / ISA-101 | Hệ thống | Mô hình cơ khí 3D, quy ước tọa độ Denavit–Hartenberg và giao diện công nghiệp ANSI/ISA-101 |
| CARE / DARE | Viết tắt | Phương trình đại số Riccati liên tục / rời rạc (*Continuous/Discrete Algebraic Riccati Equation*) |
| CRC / DMA / PVT / NACK | Giao thức | Mã kiểm lỗi CRC-16 (`0x29B1`), truy cập bộ nhớ trực tiếp, khung quỹ đạo PVT và mã từ chối khung lỗi |
| CTC / PD / SMC / LMI | Điều khiển | Tuyến tính hóa hồi tiếp, PD cổ điển, điều khiển trượt (*Sliding Mode*) và bất đẳng thức ma trận tuyến tính |
| DOB / ESO | Viết tắt | Bộ quan sát nhiễu tải (*Disturbance Observer*) / Bộ quan sát trạng thái mở rộng (*Extended State Observer*) |
| EKF | Viết tắt | Bộ lọc Kalman mở rộng song song (*Parallel Extended Kalman Filter*) ước lượng vận tốc và nhiễu tải |
| FOC | Viết tắt | Điều khiển tựa từ thông dòng điện 20 kHz bên trong Driver HBS57 (*Field-Oriented Control*) |
| FRF | Viết tắt | Hàm đáp ứng tần số (*Frequency Response Function*, $H(j\omega)$) |
| HIL / SIL / RK4 / SSOT | Kiểm định | Kiểm thử phần cứng thật, mã nhúng C99, tích phân Runge–Kutta bậc 4 và nguồn chuẩn dữ liệu duy nhất |
| ISO 9283 | Chuẩn | Tiêu chuẩn quốc tế đánh giá độ chính xác và độ lặp lại robot công nghiệp (*ISO 9283:1998*) |
| ISS | Viết tắt | Ổn định từ đầu vào tới trạng thái (*Input-to-State Stability*) dưới nhiễu ngoài bị chặn |
| ITCM / DTCM / MPU / NVIC | Vi điều khiển | Bộ nhớ chặt lệnh (64 KB) / dữ liệu (128 KB), khối bảo vệ bộ nhớ và bộ điều khiển ngắt ưu tiên 5 bậc |
| KTE | Viết tắt | Sai số truyền động động học tuần hoàn của hộp số sóng biến dạng (*Kinematic Transmission Error*) |
| LQR / LQI | Viết tắt | Bộ điều khiển toàn phương tuyến tính / có khâu tích phân (*Linear Quadratic Regulator / Integrator*) |
| LuGre | Mô hình | Mô hình ma sát động học lông bàn chải (*Lund–Grenoble*) mô tả hiệu ứng Stribeck và dính–trượt |
| MKE | Viết tắt | Tỷ trọng động năng modal của từng khớp trong dạng dao động riêng (*Modal Kinetic Energy*) |
| MLP / RNE / GPU | Thuật toán | Mạng nơ-ron đa tầng dư (*Residual MLP*), thuật toán Newton–Euler đệ quy và cụm huấn luyện đa GPU |
| PA7 | Cấu hình | Phương án chống rung tổng hợp: S-Curve 7 pha + EI 5% + Biquad Notch DF2T + LQR-Encoder |
| PL d / PCB / SMT | Phần cứng | An toàn chức năng loại d theo ISO 13849-1 (PC0, PB14) và mạch in 4 lớp dán bề mặt (`robot6dof_shield`) |
| PPR / CPR | $\text{xung/vòng}$ | Số vạch quang đĩa encoder ($1\,000\text{ PPR}$) / số đếm quadrature $\times 4$ ($4\,000\text{ CPR}$) |
| RMSE / RMS / LPF | Tín hiệu | Sai số căn quân phương 3D ($\text{mm}$), giá trị hiệu dụng và bộ lọc thông thấp số |
| SMLAD | Lệnh DSP | Lệnh SIMD nhân–cộng song song 2 cặp 16-bit trên ARM Cortex-M7 tăng tốc suy luận MLP Q15 |
| TOPP-RA | Thuật toán | Quy hoạch quỹ đạo tối ưu thời gian theo tham số đường đi (*Time-Optimal Path Parameterization*) |
| UUB | Viết tắt | Ổn định bị chặn đều tối hậu (*Uniformly Ultimately Bounded*) theo định lý Lyapunov ghép nối 6-DOF |
| WCET / DWT | µs / Phần cứng | Thời gian thực thi trường hợp xấu nhất (*Worst-Case Execution Time*) đo bằng bộ đếm chu kỳ phần cứng DWT |

---

# CHƯƠNG 1: TỔNG QUAN BÀI TOÁN ĐIỀU KHIỂN ROBOT 6-DOF VIẾT THƯ PHÁP VÀ ĐỐI CHIẾU THÔNG SỐ VẬT LÝ — DATASHEET

## 1.1. Đặt vấn đề và yêu cầu đặc thù của bài toán viết thư pháp độ chính xác cao

Khác với các ứng dụng gắp – đặt (*pick-and-place*) công nghiệp thông thường chỉ yêu cầu độ chính xác định vị điểm cuối, bài toán điều khiển cánh tay robot 6 bậc tự do (6-DOF) viết thư pháp đặt ra đồng thời năm ràng buộc động lực học khắt khe:

- **Độ chính xác bám quỹ đạo liên tục dưới $0{,}50\text{ mm}$:** Toàn bộ đường cong nét bút (nét nhấn, nét vuốt, nét móc, dấu thanh tiếng Việt) yêu cầu sai số căn quân phương đầu bút $\text{RMSE} < 0{,}50\text{ mm}$ và độ gợn sóng biên độ thấp (*ripple* nhỏ) để mực bám đều, không xuất hiện răng cưa trên mặt giấy.
- **Dải vận tốc cực rộng từ bò vi mô đến cao tốc ($2{,}5\text{ mm/s} \to 320\text{ mm/s}$):** Ở giai đoạn nhấn nét ($2{,}5\text{–}9{,}0\text{ mm/s}$), hiện tượng ma sát nghỉ Stribeck gây dính – trượt (*stick-slip*) làm đứt quãng nét mực; ngược lại, ở giai đoạn bay nét (*phi bạch*, $130\text{–}320\text{ mm/s}$), lực Coriolis – ly tâm và quán tính chéo giữa khớp vai J2 và khớp khuỷu J3 tăng theo bình phương vận tốc ($\propto \dot{q}^2$).
- **Đàn hồi hộp số phi tuyến và khe hở truyền động:** Hệ sử dụng 5 hộp số giảm tốc có tỷ số truyền lớn ($1:18$ đến $1:100$), đặc biệt khớp khuỷu J3 dùng hộp số sóng biến dạng *Harmonic Drive CSF-17-100-2UH* [9] có độ cứng xoắn phi tuyến bậc ba và cộng hưởng cục bộ tại **$16{,}60\text{ Hz}$** ($\zeta \approx 0{,}035$), kết hợp với mode dao động toàn cánh tay bậc 1 ở **$6{,}56\text{–}7{,}92\text{ Hz}$** (phổ Modal 6-DOF thực tế trải từ **$7{,}962\text{–}19{,}095\text{ Hz}$**, tâm vùng viết tại $12{,}252 / 14{,}539 / 25{,}790\text{ Hz}$). Do encoder gắn ở đuôi động cơ (trước hộp số — cấu hình *collocated*), góc xoắn hộp số nằm ngoài tầm quan sát trực tiếp của cảm biến.
- **Tương tác tiếp xúc giấy – mực và nhiễu bó cáp:** Lông bút mềm tương tác với mặt giấy theo cơ chế tiếp xúc phi tuyến *Hunt–Crossley* kèm ma sát ướt biến đổi theo vận tốc; bó cáp năng lượng dọc thân robot tạo nhiễu trễ *Bouc–Wen* và dao động thứ cấp quanh $10{,}36\text{ Hz}$.
- **Ràng buộc thời gian thực và an toàn phần cứng ISO 13849-1 PL d:** Toàn bộ vòng điều khiển chạy tất định ở $1\text{ kHz}$ ($T_s = 1{,}0\text{ ms}$) trên **STM32H723ZGT6 (550 MHz)** [8], cách ly giao diện `HMI v2.0` chuẩn **ANSI/ISA-101** [11] và khóa cứng `PC0` E-STOP không bị `bypass_alarm` che. Hệ thống áp dụng phân cấp NVIC `5` bậc (`0:EXTI0 / 1:DMA1_S4 / 2:SysTick / 3:TIM6 / 4:DMA2+USART1`), `IWDG = 1.000 ms`, `MPU R3..R6 Stack Guard` và `5+1` Fault Handlers PL d = `0 B` stack (Thumb-2 thuần thanh ghi `r0..r3`). Chuỗi khóa liên động phanh điện từ **PB14** trên **`v509`–`v518`** giữ stator **`70 ms`** (`BRAKE_HOLD_ENA_HALF_MS = 140u`, xác thực tại `SIL-24`), nạp trước **`35 ms`**, **`50 ms` dwell** và đọc kiểm chứng `GPIOB->IDR`, bảo đảm $0{,}000\text{ mm}$ sụt đầu bút.

Các bộ điều khiển PID/PD cổ điển có hệ số cố định không thể đồng thời đáp ứng toàn bộ các yêu cầu trên: nếu chọn hệ số nhỏ thì không thắng nổi mô-men trọng lực thay đổi mạnh ($15{,}13\text{ N·m}$ ở J2 và $15{,}03\text{ N·m}$ ở J3 tại tư thế Home) và ma sát tĩnh; nếu tăng hệ số lớn thì kích thích cộng hưởng xoắn hộp số $16{,}60\text{ Hz}$, bão hòa dòng/điện áp nguồn $45\text{ VDC}$ và khuếch đại nhiễu lượng tử hóa encoder. Do đó, hướng tiếp cận **tuyến tính hóa động lực học kết hợp điều khiển tối ưu LQR/LQI rời rạc và bù phi tuyến thông minh (Deep LQR v6)** là giải pháp kỹ thuật tất yếu.

## 1.2. Cấu hình phần cứng thực tế và kiểm chứng thông số Datasheet

Toàn bộ mô hình cơ khí được trích xuất trực tiếp từ bản vẽ lắp 3D SolidWorks (`ctay_rb_new / canh_tay_robot_6dof.SLDASM`) bằng script `xuat_solidworks_tu_dong.py` thành tệp chuẩn `thong_so_robot_ctay_rb_new5.json` [16] và 29 tệp lưới STL (`meshes_asm_new5/`). Tổng khối lượng toàn robot đạt **$17{,}9933\text{ kg}$**, phân bổ thành **15 chi tiết gia công Nhôm 6061-T6** ($\rho = 2700\text{ kg/m}^3$, tổng $5{,}2213\text{ kg}$) và **14 chi tiết mua ngoài** (động cơ, hộp số, phanh điện từ, bút lông — tổng $12{,}7720\text{ kg}$).

Bảng 1.1 tổng hợp phân bố khối lượng và quán tính 7 khâu (Link 0 đến Link 6) trích xuất trực tiếp từ mô hình CAD 3D, còn Bảng 1.2 trình bày cấu hình hệ truyền động 6 khớp kèm kiểm chứng chéo với datasheet gốc của nhà sản xuất (từ `00_chuan_thong_so_va_bo_cuc.json`).

**Bảng 1.1: Phân bố khối lượng, tọa độ trọng tâm và thành phần cấu tạo 7 khâu robot 6-DOF (nguồn CAD `thong_so_robot_ctay_rb_new5.json`)**

| Khâu | Tên khâu | Số chi tiết | Khối lượng (kg) | Đường chéo quán tính chính $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg·m}^2$) | Thành phần chính |
|---|---|---:|---:|---|---|
| Link 0 | Đế cố định (Base) | 1 | $1{,}2641$ | $[0{,}004329,\; 0{,}008628,\; 0{,}004329]$ | Đế nhôm 6061-T6 ($468{,}2\text{ cm}^3$) |
| Link 1 | Đế quay (J1) | 10 | $7{,}5042$ | $[0{,}054931,\; 0{,}057149,\; 0{,}029748]$ | Motor J1, J2; hộp số GT85C, SD64; phanh từ 24V; 5 chi tiết nhôm |
| Link 2 | Cánh tay dưới (J2) | 1 | $1{,}0470$ | $[0{,}016866,\; 0{,}001328,\; 0{,}018169]$ | Thân cánh tay dưới nhôm 6061-T6 ($387{,}8\text{ cm}^3$) |
| Link 3 | Cánh tay trên (J3) | 8 | $4{,}7463$ | $[0{,}013893,\; 0{,}035352,\; 0{,}029735]$ | 2 Motor 57J1880EC; CSF-17-100; HPG-14A-33; phanh từ; 3 chi tiết nhôm |
| Link 4 | Xoay cẳng tay (J4) | 4 | $2{,}3141$ | $[0{,}006209,\; 0{,}008579,\; 0{,}004328]$ | Motor J5 57J1880EC; HPG-14A-21; 2 chi tiết nhôm |
| Link 5 | Cổ tay (J5) | 3 | $1{,}0767$ | $[0{,}002025,\; 0{,}000991,\; 0{,}001729]$ | Motor J6 YK257EC56E1; bích nối & giá đỡ nhôm |
| Link 6 | Đầu kẹp & Bút (J6) | 2 | $0{,}0409$ | $[0{,}000035,\; 0{,}000002,\; 0{,}000035]$ | Gá bút nhôm ($0{,}0189\text{ kg}$) + bút lông thư pháp ($0{,}0220\text{ kg}$) |
| **Tổng** | **Toàn bộ robot** | **29** | **$17{,}9933$** | **Chuyển động Link 1–6: $16{,}7292\text{ kg}$** | **15 chi tiết nhôm ($5{,}2213\text{ kg}$) + 14 mua ngoài ($12{,}7720\text{ kg}$)** |

**Bảng 1.2: Cấu hình động cơ, hộp số, độ cứng xoắn và kiểm chứng quán tính rotor quy dẫn theo datasheet nhà sản xuất**

| Khớp | Động cơ (1000 PPR $\times 4$) & Hộp số ($N_i$) | $J_{\text{arm}}$ MuJoCo ($\text{kg·m}^2$) | $J_{\text{in}} = J_{\text{arm}}/N^2$ / $J_{\text{rotor}}$ DS ($\text{g·cm}^2$) | $K_s$ MuJoCo / Datasheet ($\text{N·m/rad}$) | Độ rơ / Lost motion (arcmin) |
|---|---|---:|---|---|---|
| **J1** | Yako YK257EC80E1 ($2{,}2\text{ N·m}$) · Li-Ming GT85C ($1:18$) | $0{,}018050$ | $557{,}1$ / $520$ (+37 khớp nối) | $9\,500$ / Cao (con lăn chéo) | $4{,}0'$ (sim) / $\le 1'\text{–}2'$ |
| **J2** | Rtelligent 60AM30ED ($3{,}0\text{ N·m}$) · ServoBox SD64 ($1:70$) | $0{,}346920$ | $708{,}0$ / $690$ (+18 khớp nối) | $18\,500$ / $3{,}78\text{–}5{,}16\times 10^4$ | $3{,}0'$ (sim) / $\le 5'\text{–}9'$ |
| **J3** | 57J1880EC-1000 ($2{,}0\text{ N·m}$) · Harmonic CSF-17-100-2UH ($1:100$) | $0{,}597000$ | $597{,}0$ / $480 + 79\text{ WG} + 38\text{ phanh}$ | $6\,850(1+0{,}82r^2)$ / $10\text{–}16\text{k}$ | $0{,}5'$ (sim) / $0'$ ($\le 1{,}5'$ LM) |
| **J4** | 57J1880EC-1000 ($2{,}0\text{ N·m}$) · Harmonic HPG-14A-33 ($1:33$) | $0{,}056628$ | $520{,}0$ / $480$ (+40 trục vào) | $4\,800$ / $4\,700$ ($K_1$) | $1{,}5'$ (sim) / $<1'\text{–}3'$ |
| **J5** | 57J1880EC-1000 ($2{,}0\text{ N·m}$) · Harmonic HPG-14A-21 ($1:21$) | $0{,}022932$ | $520{,}0$ / $480$ (+40 trục vào) | $3\,900$ / $4\,700$ ($K_1$) | $1{,}5'$ (sim) / $<1'\text{–}3'$ |
| **J6** | Yako YK257EC56E1 ($1{,}2\text{ N·m}$) · Direct Drive ($1:1$) | $0{,}000028$ | $280{,}0$ / $280$ (Khớp $100{,}0\%$) | $1\,500$ (trục gá) / Cứng | $0{,}0'$ |

Kiểm chứng vật lý ở cột $J_{\text{in}} = J_{\text{arm}} / N_i^2$ cho thấy các hằng số quán tính rotor quy dẫn trong mô hình MuJoCo v2 khớp chặt chẽ với datasheet động cơ và hộp số Harmonic Drive [9] (đặc biệt khớp J3: $480\text{ g·cm}^2$ rotor + $79\text{ g·cm}^2$ *wave generator* CSF-17 + $38\text{ g·cm}^2$ khớp nối/phanh = chính xác $597\text{ g·cm}^2 \Rightarrow 0{,}597\text{ kg·m}^2$ sau hộp số $1:100$).

Về phần cứng điều khiển, cả 6 trục dùng **Driver Hybrid Servo HBS57** [10] (DSP 32-bit, vòng điều khiển dòng véc-tơ FOC nội bộ chu kỳ 50 µs $\equiv 20\text{ kHz}$, nguồn DC Bus $45\text{–}54\text{ VDC}$, xung `PUL/DIR` tối đa $200\text{ kHz}$). Tầng công suất kết nối với vi điều khiển **STM32H723ZGT6** [8] (Cortex-M7 @ $550\text{ MHz}$, `2.778` CoreMark, DP-FPU, $64\text{ KB}$ ITCM, $128\text{ KB}$ DTCM, **CORDIC/FMAC**, 6 bộ đếm quadrature `TIM1..4, TIM23, TIM24` và bộ phát xung `TIM8 + DMA1 BSRR` không jitter).

## 1.3. Minh bạch 8 sai lệch kỹ thuật (`DISC-01` đến `DISC-08`) giữa CAD, Datasheet và Mã nguồn

Trong quá trình kiểm toán chéo toàn bộ hồ sơ dự án (`00_chuan_thong_so_va_bo_cuc.json` [16]), 8 sai lệch quan trọng giữa mô hình CAD, bản nháp thuyết minh, bảng tham số DH chuẩn [2], datasheet hãng và mã nguồn thực tế đã được nhận diện và trình bày minh bạch theo quy chuẩn học thuật [15] nhằm đảm bảo tính trung thực và nhất quán khi triển khai trên robot thật (Bảng 1.3 và Bảng 1.4).

**Bảng 1.3: Đối chiếu 2 hồ sơ tham số Denavit–Hartenberg (DH) hiệu lực (`134/373/258 mm` vận hành thực tế vs `131/365/258,6148 mm` CAD/MuJoCo tham chiếu) và bản nháp cũ đã loại bỏ (`DISC-01`)**

| Khớp $i$ ($\alpha_i^\circ$) | Bản nháp cũ `standard_136` ($a_i / d_i$, mm) | CAD / MuJoCo v2 & Header V6 ($a_i / d_i$, mm) | Thực tế `thong_so_robot.py` ($a_i / d_i$, mm) | Sai lệch Thực tế $-$ CAD ($\Delta a_i / \Delta d_i$, mm) | Nguyên nhân vật lý |
|---|---|---|---|---|---|
| J1 ($+90$) | $55{,}0\;/\;130{,}0$ | $55{,}0006\;/\;131{,}0002$ | $55{,}0\;/\;134{,}0$ | $-0{,}0006\;/\;+2{,}9998$ | Đệm cao su/bích chân đế thực tế |
| J2 ($0$) | $320{,}0\;/\;0{,}0$ | $329{,}9999\;/\;0{,}0000$ | $330{,}0\;/\;0{,}0$ | $+0{,}0001\;/\;0{,}0000$ | Khớp danh nghĩa $a_2 = 330\text{ mm}$ |
| J3 ($+90$) | $0{,}0\;/\;0{,}0$ | $0{,}0000\;/\;0{,}0000$ | $0{,}0\;/\;0{,}0$ | $0{,}0\;/\;0{,}0$ | Giao nhau trục J2–J3 |
| J4 ($-90$) | $0{,}0\;/\;360{,}0$ | $0{,}0000\;/\;365{,}0010$ | $0{,}0\;/\;373{,}0$ | 0,0 / **+7,9990** | Dung sai lắp ráp & bích trung gian cổ tay |
| J5 ($+90$) | $0{,}0\;/\;0{,}0$ | $0{,}0000\;/\;0{,}0000$ | $0{,}0\;/\;0{,}0$ | $0{,}0\;/\;0{,}0$ | Tâm cổ tay cầu |
| J6 ($0$) | $0{,}0\;/\;136{,}0$ | $0{,}0000\;/\;258{,}6148$ | $0{,}0\;/\;258{,}0$ | $0{,}0\;/\;-0{,}6148$ | Chiều dài kẹp ngòi bút lông thực tế |
| **TCP Home** ($q_{\text{home}}=(0,90,0,0,-90,0)°$) | $(415{,}0,\; 0,\; 314{,}0)$ | $(420{,}0016,\; 0,\; 202{,}3853)$ | $(428{,}0000,\; 0,\; 206{,}0000)$ | **$‖\Delta p_{\text{TCP}}‖ = 8{,}7773\text{ mm}$** | **Cần đồng bộ DH thực tế vào firmware LQR!** |

> [!IMPORTANT] Hệ quả định lượng của sai lệch DISC-01 và chuẩn hóa 2 hồ sơ DH
> Tại tư thế Home $q_{\text{home}} = (0, 90, 0, 0, -90, 0)°$, chênh lệch giữa hồ sơ thực tế (`134/373/258 mm`) và CAD/MuJoCo (`131/365/258,6148 mm`) tạo sai số TCP **$8{,}7773\text{ mm}$** ($\Delta X = +8{,}00\text{ mm}$, $\Delta Z = +3{,}61\text{ mm}$). Toàn chuỗi PC ↔ STM32H723 (`v502`–`v509`) thống nhất dùng bộ thực tế (đã vá `thong_so_robot.py :: D_MM, DH_PROFILES["file_default"]`), còn vòng DOB + LQI + Compliance hấp thụ phần lệch trọng lực nhỏ ($\sim 0{,}15\text{–}0{,}35\text{ N·m}$) do $\Delta d_4 = +8\text{ mm}$.

**Bảng 1.4: Tổng hợp 8 sai lệch kiểm toán kỹ thuật (`DISC-01`–`DISC-08`) và cách xử lý nhất quán trong thuyết minh**

| Mã | Mức độ | Nội dung sai lệch phát hiện | Quy chuẩn xử lý thống nhất cho thuyết minh & `lqr_enocder` |
|---|---|---|---|
| **DISC-01** | Cao | 2 hồ sơ DH hiệu lực (`134/373/258 mm` vận hành thực tế vs `131/365/258,6148 mm` CAD/MuJoCo tham chiếu) và bản nháp cũ (`130/320/360/136`). | Loại bỏ hoàn toàn bộ `130/320/360/136`; ghi rõ **2 hồ sơ DH**: `134/373/258 mm` (vận hành thực tế, đã vá trong `thong_so_robot.py :: D_MM, DH_PROFILES["file_default"]` thành `a2=330, d1=134, d4=373, d6=258,0 mm`) vs `131/365/258,6148 mm` (CAD/MuJoCo tham chiếu cho mốc V6). |
| **DISC-02** | Cao | Nhầm lẫn 3 khái niệm xung: đĩa quang `1000 PPR` vs quadrature STM32 `4000 CPR` vs vi bước `400` (bản nháp cũ) / `4000 STEP/vòng` (hiện hành). | Thống nhất cấu hình mặc định **4000 STEP/vòng** (DIP HBS57: `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`), khớp 1:1 với $4000\text{ counts/vòng}$ của encoder (`S = [200,0; 777,78; 1111,11; 366,67; 233,33; 11,11]` STEP/độ). |
| **DISC-03** | Cao | Trần `tau_limit_nm` trong MuJoCo (`J3=110; J4=41,5; J5=26,5 N·m`) vượt ngưỡng datasheet hộp số: `CSF-17-100-2UH` có $T_N=24, T_A=39, T_R=54, T_M=108\text{ N·m}$; `HPG-14A-33` có $T_N=10, T_R=30$; `HPG-14A-21` có $T_N=8{,}8, T_A=17, T_R=30\text{ N·m}$ [9]. | `tau_limit_nm` MuJoCo là trần động cơ $\times N_i$; thực tế Deep LQR V6 giữ đỉnh J3 **$22{,}0\text{ N·m} < T_N$**, còn `lqr_enocder` (`v502`–`v509`) khóa cứng `LQR_TAU_DATASHEET_TR_NM = [22,5; 128; 54; 30; 30; 0,85]` và trần hiệu dụng `tau_cap = fminf(T_R, LQR_TAU_LIMIT_NM) = [22,5; 128; 54; 30; 26,5; 0,85] N·m` (J5 `26,5 < 30,0`). |
| **DISC-04** | Cao | `DEFAULT_MOTOR_RPS` của J3 ($13{,}9\text{ rps} = 834\text{ RPM}$) ở $4000\text{ PPR}$ cần $55{,}6\text{ kHz}$, vượt trần DDA $50\text{ kHz}$ ($12{,}5\text{ rps}$); các preset cũ $50/125\text{ rps}$ ($7500\text{ RPM}$) phi vật lý với NEMA 23. | Chỉ dùng trần vật lý $45\text{–}54\text{ VDC}$ (`SAFE_MOTOR_RPS_45V`), ghi rõ chế độ DDA kẹp tại $50\text{ kHz}$ ($12{,}5\text{ rps}$), còn chế độ DMA PVT đạt $200\text{ kHz}$ cho phép J3 chạy đủ $13{,}9\text{ rps}$. |
| **DISC-05** | Trung bình | Giới hạn hành trình J2 khác nhau: `ko_encoder`/`lqr_enocder` dùng $q_2 \in [30°, 130°]$, Header V6 dùng $[0°, 150°]$, `new5.json` dùng $[-90°, 90°]$ quanh góc offset CAD `97,5001°`. | Ghi rõ phép đổi hệ $q_{\text{DH}} = q_{\text{CAD}} + \theta_{\text{CAD,offset}}$ và dùng biên an toàn cơ khí thật $q_2 \in [30°, 130°]$ trên robot thực tế. |
| **DISC-06** | Trung bình | Tần số riêng `HARMONIC_F_NOM_HZ = 16,60 Hz` ($\zeta=0{,}035$) trong code vs Mode 1 toàn cánh tay `6,56–7,92 Hz` và phổ Modal 6-DOF thật `7,962–19,095 Hz`. | Phân tách 3 lớp tần số: `16,60 Hz` là cộng hưởng cục bộ J3 `CSF-17`; `6,56–7,92 Hz` là mode 1 toàn cánh tay (vai J2); **phổ Modal 6-DOF thật `7,962–19,095 Hz`** với tâm vùng viết **`12,252 / 14,539 / 25,790 Hz`** làm cơ sở thiết kế Biquad Notch DF2T trong PA7. |
| **DISC-07** | Trung bình | `new5.json` ghi nhầm mã hộp số J4 thành `HPG-14A-11, 1:33` (mã đúng phải là **`HPG-14A-33`**); comment `thong_so_robot.py` nêu họ tương đương `57HSE2.2N/3N`. | Chuẩn hóa tên đúng `HPG-14A-33` và bảng mã động cơ thực (`YK257EC80E1`, `60AM30ED`, `57J1880EC-1000`, `YK257EC56E1`). |
| **DISC-08** | Thấp | CAD `new5.json` có 2 cụm phanh từ ($2 \times 0{,}4\text{ kg}$ ở J2 & J3) vs 1 kênh PB14; 29 chi tiết vs 24 chi tiết (bản CAD cũ); lịch sử `v507` từng cài `50u (25 ms)` thấp hơn mốc `70/35 ms`. | 2 cuộn phanh 24 VDC đấu song song vào 1 kênh Fail-Safe PB14; trên **`v509`–`v518`** `main.c` thống nhất `BRAKE_HOLD_ENA_HALF_MS = 140u` (**`70 ms`**, kiểm định chống tranh chấp giữ phanh `Cat.1` tại ca `SIL-24`) + `35 ms` preload + `50 ms` dwell + `GPIOB->IDR`; `PC0` không bị `bypass_alarm` che; chốt 29 chi tiết ($17{,}9933\text{ kg}$). |

## 1.4. Vị trí chuyên đề LQR trong kiến trúc đồ án tổng thể

Theo khung liên kết `00_chuan_thong_so_va_bo_cuc.json` [15, 16], chuyên đề này nối trực tiếp **Chương 1** (cơ khí, DH và quán tính CAD `new5.json`), **Chương 4** (phân tích dao động 6-DOF với tâm viết `12,252 / 14,539 / 25,790 Hz`, cục bộ J3 `16,60 Hz` và bù võng TCP) với **Chương 5–6 của Thuyết minh Tổng hợp** (triển khai firmware `v509`–`v518` Full Hybrid `0x77` trên STM32H723ZGT6 và đánh giá thực nghiệm).

---

# CHƯƠNG 2: MÔ HÌNH HÓA ĐỘNG LỰC HỌC PHI TUYẾN 6-DOF VÀ HỆ TRUYỀN ĐỘNG ĐÀN HỒI HAI KHỐI LƯỢNG

## 2.1. Phương trình động lực học Euler–Lagrange và thuật toán RNE

Xét cánh tay robot chuỗi hở 6 khớp quay trong hệ tọa độ tổng quát $q = [q_1, q_2, q_3, q_4, q_5, q_6]^T \in \mathbb{R}^6$ (theo quy ước Denavit–Hartenberg chuẩn [1, 2]). Hàm Lagrange của hệ cứng lý tưởng là hiệu giữa động năng toàn phần $K(q, \dot{q}) = 0{,}5\,\dot{q}^T M(q)\dot{q}$ và thế năng trọng trường $P(q) = -\sum_{i=1}^{6} m_i g_0^T p_{c,i}(q)$ (với $m_i$ là khối lượng và $p_{c,i}(q)$ là tọa độ trọng tâm khâu $i$):

$$L(q, \dot{q}) = \frac{1}{2}\dot{q}^T M(q)\dot{q} - P(q) \tag{2.1}$$

Áp dụng phương trình Euler–Lagrange $(d/dt)(\partial L / \partial \dot{q}) - \partial L / \partial q = \tau_{\text{link}}$, thu được phương trình động lực học phi tuyến ghép nối đa trục:

$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) + F_{\text{fric}}(\dot{q}) + \tau_{\text{cable}}(q,\dot{q}) + J^T(q)F_{\text{tip}} = \tau_{\text{gb}} \tag{2.2}$$

Trong đó:
- $M(q) = M^T(q) > 0 \in \mathbb{R}^{6\times 6}$ là ma trận quán tính đối xứng xác định dương, chứa cả thành phần quán tính các khâu cơ khí và quán tính chéo giữa các khớp (mạnh nhất là liên kết quán tính chéo $M_{23}(q)$ giữa khớp vai J2 và khớp khuỷu J3).
- $C(q,\dot{q})\dot{q} \in \mathbb{R}^6$ là véc-tơ mô-men Coriolis và lực ly tâm, với phần tử ký hiệu Christoffel bậc nhất $C_{ij}(q,\dot{q}) = 0{,}5\sum_{k=1}^{6}(\partial M_{ij}/\partial q_k + \partial M_{ik}/\partial q_j - \partial M_{jk}/\partial q_i)\dot{q}_k$, thỏa mãn tính chất phản đối xứng $\dot{M}(q) - 2C(q,\dot{q})$ (bảo toàn năng lượng).
- $G(q) = \partial P / \partial q \in \mathbb{R}^6$ là véc-tơ mô-men trọng lực 3D ($g_0 = [0, 0, -9{,}81]^T\text{ m/s}^2$). Tại tư thế Home $q_{\text{home}} = (0, 90, 0, 0, -90, 0)°$, giá trị tính từ MuJoCo v2 đạt $G(q_{\text{home}}) = [0{,}00,\; 15{,}1341,\; 15{,}0317,\; 0{,}8806,\; -0{,}0005,\; 0{,}00]^T\text{ N·m}$.
- $F_{\text{fric}}(\dot{q})$ là mô-men ma sát nhớt – Coulomb – Stribeck; $\tau_{\text{cable}}$ là mô-men trễ bó cáp xích (Bouc–Wen, dao động $10{,}36\text{ Hz}$); $J^T(q)F_{\text{tip}}$ là mô-men phản lực tiếp xúc lông bút – mặt giấy (Hunt–Crossley $F_n = k_b \delta^{3/2} + c_b \sqrt{\delta}\dot{\delta}_+$ kèm ma sát mực ướt); và $\tau_{\text{gb}} \in \mathbb{R}^6$ ($\text{N·m}$) là véc-tơ mô-men truyền qua hộp số tác dụng lên 6 khâu tải.

Trong môi trường MuJoCo v2 [7], vế trái của phương trình (2.2) được tính chính xác đến sai số máy bằng thuật toán **Newton–Euler đệ quy (RNE — `mj_inverse`)** trực tiếp trên 29 khối đa diện STL và ten-xơ quán tính $3\times 3$ của `thong_so_robot_ctay_rb_new5.json`.

## 2.2. Xấp xỉ giải tích ma trận quán tính $M_6(q)$ (24 cơ sở) và trọng lực $G_6(q)$ (21 cơ sở)

Việc chạy RNE đầy đủ cho 29 khối vật thể ở tần số $1\text{ kHz}$ tốn tài nguyên và dễ phát sinh sai số nếu chuyển đổi hệ quy chiếu. Vì $M(q)$ và $G(q)$ không phụ thuộc vào góc đế $q_1$ (đối xứng quay quanh trục trọng lực $Z_0$) và gần như độc lập với góc xoay bút $q_6$ (bút lông đối xứng trục nặng $40{,}9\text{ g}$), ta khai triển trực tiếp 21 phần tử tam giác trên của $M(q)$ trên **24 hàm cơ sở lượng giác** $\Phi_{24}(q_2, q_3, q_4, q_5)$ và 6 phần tử của $G(q)$ trên **21 hàm cơ sở lượng giác** $\Phi_{21}(q_2, q_3, q_4, q_5)$:

$$\operatorname{vech}(M(q)) \approx W_M^T\,\Phi_{24}(q_2, q_3, q_4, q_5), \qquad G(q) \approx W_G^T\,\Phi_{21}(q_2, q_3, q_4, q_5) \tag{2.3}$$

trong đó $W_M \in \mathbb{R}^{24\times 21}$ (`LQR_M21_FIT`) và $W_G \in \mathbb{R}^{21\times 6}$ (`LQR_G_FIT`) được xác định bằng hồi quy bình phương tối thiểu (OLS) trên $N_{\text{fit}} = 20\,000$ cấu hình ngẫu nhiên rải đều khắp không gian khớp $[q_{\min}, q_{\max}]$ thông qua `mj_inverse` của MuJoCo v2 (trong `COLAB_V6 :: hồi quy OLS LQR_M21_FIT / LQR_G_FIT`). Với $q_{23} = q_2 + q_3$ và $q_{235} = q_2 + q_3 + q_5$, các hàm cơ sở bao quát đầy đủ các tổ hợp bậc nhất và bậc hai ($\cos 2q_2, \sin 2q_2, \cos 2q_{23}, \cos(2q_2+q_3), \cos(q_2+2q_3), \cos 2q_4, \cos q_{235}, \cos q_3\cos q_5, \cos q_4\sin q_5, \dots$), giúp tái tạo $M(q)$ và $G(q)$ trên vi điều khiển với hệ số xác định $R^2 > 99{,}9\%$ chỉ với **$756$ phép nhân – cộng (MACs)** và **$2{,}46\text{ KB}$** bộ nhớ DTCM.

Tại tư thế Home $q_{\text{home}}$, ma trận quán tính chéo tái tạo từ `LQR_M21_FIT` cho kết quả:

$$\operatorname{diag}(M(q_{\text{home}})) = [0{,}7981,\; 1{,}7290,\; 1{,}0961,\; 0{,}0768,\; 0{,}0336,\; 0{,}000030]\text{ kg}\cdot\text{m}^2 \tag{2.4}$$

## 2.3. Mô hình đàn hồi hai khối lượng, hộp số phi tuyến J3, khe hở và ma sát Stribeck

Với tỷ số truyền hộp số lớn từ $1:18$ đến $1:100$, không thể coi khớp là cứng tuyệt đối. Đối với 5 trục có hộp số ($i \in \{1,\dots,5\}$), mô hình động lực học thực tế tách thành **hệ hai khối lượng đàn hồi (*two-mass elastic joint*)** gồm phía động cơ ($q_{m,i}$ — nơi gắn encoder quang $4000\text{ counts/vòng}$) và phía khâu tải ($q_{L,i}$):

$$\begin{cases} J_{m,i}\ddot{q}_{m,i} + F_{\text{mot},i}(\dot{q}_{m,i}) + \tau_{\text{gb},i} = \tau_{\text{em},i} - \tau_{\text{brk},i} \\ M_L(q_L)\ddot{q}_L + C(q_L, \dot{q}_L)\dot{q}_L + G(q_L) + F_{\text{link}}(\dot{q}_L) + \tau_{\text{ext}} = \tau_{\text{gb}} \end{cases} \tag{2.5}$$

Trong đó $J_{m,i}$ ($\text{kg·m}^2$) là quán tính rotor quy dẫn, $F_{\text{mot},i}, F_{\text{link}}$ ($\text{N·m}$) là ma sát phía động cơ và khâu tải, $\tau_{\text{em},i}, \tau_{\text{brk},i}, \tau_{\text{ext}}$ ($\text{N·m}$) là mô-men điện từ quy dẫn, mô-men phanh PB14 và nhiễu ngoại lực; góc xoắn tương đối qua hộp số là $\phi_i = q_{m,i} - q_{L,i} - \varepsilon_{\text{kin},i}$, với sai số động học hài bậc 2 đặc trưng của Harmonic Drive ở J3 là $\varepsilon_{\text{kin},3} = 3{,}5\times 10^{-5}\sin(200 q_{L,3})\text{ rad}$. Mô-men truyền qua hộp số có xét **vùng chết khe hở (*backlash deadzone*)** $\delta_{\text{bl},i}$ và **độ cứng xoắn phi tuyến tăng dần theo tải** của flexspline ở J3:

$$\phi_{\text{dz},i} = \operatorname{sign}(\phi_i)\,\max(0,\; |\phi_i| - \delta_{\text{bl},i}), \qquad K_{s,3}^{\text{eff}}(\phi_{\text{dz},3}) = K_{s,3}\left[1 + 0{,}82\min\left(1,\;\left(\frac{\phi_{\text{dz},3}}{0{,}008}\right)^2\right)\right] \tag{2.6}$$

$$\tau_{\text{gb},i} = K_{s,i}^{\text{eff}}\,\phi_{\text{dz},i} + C_{s,i}(\dot{q}_{m,i} - \dot{q}_{L,i}) \tag{2.7}$$

Các hiệu ứng phi tuyến vật lý thực tế khác được mô hình hóa đồng thời trong nhân mô phỏng C11/MuJoCo v2 bao gồm:
- **Ma sát Coulomb – nhớt – Stribeck (cơ sở mở rộng sang mô hình động học LuGre [18]):** $F_{\text{fric},i}(v) = (F_{c,i} + 0{,}55 F_{s,i} e^{-(v/v_s)^2})\tanh(60v) + B_i v$, với vận tốc đặc trưng $v_s = 0{,}035\text{ rad/s}$; tại Mục 5.8.1, thành phần này được nâng cấp thành mô hình ma sát động học lông chải LuGre [18] nhằm tái tạo chính xác chế độ dính–trượt vi trượt khi đảo chiều nét bút.
- **Sụt áp nguồn DC Bus 45 VDC và giới hạn sức điện động ngược (Back-EMF):** Khi cả 6 trục kéo tải đồng thời, điện áp bus sụt theo tổng công suất cơ $V_{\text{bus}} = \max(39{,}5,\; 45{,}0 - 0{,}0045\sum_i |\tau_i \dot{q}_{m,i}|)$, và mô-men đỉnh suy giảm theo hệ số $\beta_{\text{emf},i} = \operatorname{clip}(1{,}12 - 0{,}38\,w_r^{3/2},\; 0{,}25,\; 1{,}0)$ với $w_r = |\dot{q}_{m,i}|/(\omega_{\text{safe},i}\,V_{\text{bus}}/45)$.
- **Trễ vòng dòng điện FOC và gợn mô-men răng (*cogging*):** $\tau_{\text{em},i}$ trễ bậc 1 hằng số thời gian $0{,}11\text{ ms}$ kèm gợn PWM $\pm 0{,}4\%$ và mô-men răng $\pm 1{,}0\%\,\tau_{\text{lim},i}\sin(200 N_i q_{m,i})$.

## 2.4. Phân tích tần số cộng hưởng cục bộ và toàn hệ (`DISC-06`)

Từ mô hình hai khối lượng (2.5), mỗi khớp có hộp số đàn hồi tồn tại **tần số phản cộng hưởng** $f_{\text{anti},i}$ (chế độ khóa trục động cơ) và **tần số cộng hưởng tự do hai khối lượng** $f_{\text{res},i}$:

$$f_{\text{anti},i} = \frac{1}{2\pi}\sqrt{\frac{K_{s,i}}{J_{L,i}}}, \qquad f_{\text{res},i} = \frac{1}{2\pi}\sqrt{K_{s,i}\left(\frac{1}{J_{m,i}} + \frac{1}{J_{L,i}}\right)} \tag{2.8}$$

Với thông số $M(q_{\text{home}})$ và $K_s$ từ MuJoCo v2, ta tính được:
- **Khớp J3 (Harmonic CSF-17-100-2UH):** $J_{m,3} = 0{,}5930\text{ kg·m}^2$, $J_{L,3} = 0{,}5031\text{ kg·m}^2$. Với $K_{s,3} = 6850\text{ N·m/rad}$ (MuJoCo): $f_{\text{anti},3} = 18{,}57\text{ Hz}$ và $f_{\text{res},3} = 25{,}25\text{ Hz}$. Nếu dùng độ cứng từng đoạn datasheet CSF-17 ($K_1 = 10\text{k}, K_2 = 14\text{k}, K_3 = 16\text{k N·m/rad}$) trên tổng quán tính khớp $J_{\text{tot},3} = 1{,}1196\text{ kg·m}^2$, tần số dao động tương đương nằm trong khoảng **$15{,}04\text{–}19{,}03\text{ Hz}$** — bao quanh chính xác giá trị chuẩn hóa **`HARMONIC_F_NOM_HZ = 16,60 Hz`** ($\zeta = 0{,}035$) đang cài trong `thong_so_robot.py`.
- **Khớp J2 (ServoBox SD64):** $J_{m,2} = 0{,}3424\text{ kg·m}^2$, $J_{L,2} = 1{,}3866\text{ kg·m}^2$, $K_{s,2} = 18\,500\text{ N·m/rad} \Rightarrow f_{\text{anti},2} = 18{,}38\text{ Hz}$, $f_{\text{res},2} = 41{,}31\text{ Hz}$ (xấp xỉ $37\text{ Hz}$ khi tay vươn ngang cực đại — giải thích vì sao Deep LQR v6 phải khóa trần phản hồi $M_{kp,\text{cap},2} = 3{,}8 J_{\text{rot},2}$). Lưu ý đối chiếu: bộ quán tính $J_{m,3} = 0{,}5930$, $J_{m,2} = 0{,}3424\text{ kg·m}^2$ trên đây được trích xuất từ hồi quy OLS 24-basis hồ sơ CAD `131/365/258,61 mm` (tổng $J_m + J_L = 1{,}0961 / 1{,}7290\text{ kg·m}^2$ khớp trực tiếp $M_{\text{home}}$ tại Bảng 3.1), chỉ lệch nhỏ hơn $2\%$ ($0{,}67\%$ ở J3 và $1{,}30\%$ ở J2) so với hồ sơ RNE theo DH hiệu chuẩn thực tế `134/373/258 mm` ($J_{\text{arm}} = 0{,}5970 / 0{,}34692\text{ kg·m}^2$ tại Bảng 1.2 và Tập 2 Bảng 1.1).
- **Mode riêng toàn cánh tay 6-DOF (ghép nối đa trục — `DISC-06`):** Khi kể đồng thời độ đàn hồi khớp vai J2 và cánh tay vươn dài toàn phần trong bản nháp sơ bộ, mode bậc 1 ước tính quanh **$6{,}56\text{ Hz}$** (tại Home) và **$7{,}92\text{ Hz}$** (tại vùng viết chữ). Kết quả phân tích phổ **Modal 6-DOF thật** trên toàn không gian làm việc (`225` tư thế trong `ket_qua_vung_viet_225_frf.json`) xác định chính xác dải tần số riêng thực tế trải từ **$7{,}962\text{–}19{,}095\text{ Hz}$**, với ba mode đặc trưng tại tâm vùng viết lần lượt là **$12{,}252\text{ Hz}$ (Mode 1)**, **$14{,}539\text{ Hz}$ (Mode 2)** và **$25{,}790\text{ Hz}$ (Mode 3)** (`thong_so_nhung_stm32.json`). Sự phân tách rõ phổ modal toàn hệ (`12,252 / 14,539 / 25,790 Hz`) với cộng hưởng cục bộ J3 (`16,600 Hz`) là cơ sở trực tiếp để thiết kế chuỗi lọc tạo dạng EI 5% và Biquad Notch DF2T trong PA7 của `lqr_enocder` ở Chương 7.

---

# CHƯƠNG 3: CƠ SỞ LÝ THUYẾT VÀ THIẾT KẾ BỘ ĐIỀU KHIỂN LQR / LQI RỜI RẠC (CARE / DARE) CHO 6 KHỚP

## 3.1. Tuyến tính hóa hồi tiếp (Computed-Torque Control) và mô hình trạng thái rời rạc ZOH

Để áp dụng lý thuyết điều khiển tối ưu tuyến tính LQR/LQI cho hệ robot phi tuyến (2.2), ta sử dụng kỹ thuật **tuyến tính hóa hồi tiếp (*Computed-Torque Control — CTC*)** [1, 2] tách luật điều khiển thành hai phần: phần bù động lực học phi tuyến và đầu vào điều khiển phụ $v \in \mathbb{R}^6$:

$$\tau = \hat{M}(q)(\ddot{q}_{\text{ref}} + v) + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}_{\text{fric}}(\dot{q}) \tag{3.1}$$

Thay (3.1) vào (2.2), khi mô hình bù xấp xỉ tốt ($\hat{M}\approx M, \hat{G}\approx G$), hệ động lực học sai số bám $e_i = q_{\text{ref},i} - q_i$ được tách kênh thành 6 hệ tuyến tính bậc hai độc lập (với $u_{\text{fb},i} = J_{\text{eff},i} v_i$ là mô-men hồi tiếp, $B_i$ là hệ số cản nhớt tương đương [$\text{N·m·s/rad}$] và $d_i$ là nhiễu phần dư do sai lệch mô hình/đàn hồi hộp số):

$$J_{\text{eff},i}\ddot{e}_i + B_i\dot{e}_i = -u_{\text{fb},i} + d_i \tag{3.2}$$

Đặt véc-tơ trạng thái cho khớp $i$ là $x_i = [e_i,\; \dot{e}_i]^T \in \mathbb{R}^2$, mô hình không gian trạng thái liên tục có dạng:

$$\dot{x}_i(t) = A_{c,i}\,x_i(t) + B_{c,i}\,u_i(t), \qquad A_{c,i} = \begin{bmatrix} 0 & 1 \\ 0 & -B_i/J_{\text{eff},i} \end{bmatrix}, \quad B_{c,i} = \begin{bmatrix} 0 \\ 1/J_{\text{eff},i} \end{bmatrix} \tag{3.3}$$

Để thực thi trên vi điều khiển STM32H723 ở tần số ngắt TIM6 $f_s = 1\text{ kHz}$ ($T_s = 0{,}001\text{ s}$), hệ (3.3) được rời rạc hóa chính xác theo bộ giữ bậc không (*Zero-Order Hold — ZOH*) [4] bằng hàm mũ ma trận khối:

$$\begin{bmatrix} A_{d,i} & B_{d,i} \\ 0 & 1 \end{bmatrix} = \exp\left(\begin{bmatrix} A_{c,i} & B_{c,i} \\ 0 & 0 \end{bmatrix} T_s\right) \tag{3.4}$$

Nhằm triệt tiêu hoàn toàn sai số xác lập dưới tác động của nhiễu tải bước $d_i$ (như sai lệch trọng lực do thay đổi tải $\pm 25\%$, lực nhấn ngòi bút, hoặc ma sát dư), ta mở rộng thêm trạng thái tích phân sai số vị trí $z_i[k+1] = z_i[k] + T_s\,e_i[k]$, tạo thành **hệ tăng cường LQI bậc ba** $x_{a,i}[k] = [e_i[k],\; \dot{e}_i[k],\; z_i[k]]^T \in \mathbb{R}^3$:

$$x_{a,i}[k+1] = A_{a,i}\,x_{a,i}[k] + B_{a,i}\,u_i[k], \qquad A_{a,i} = \begin{bmatrix} A_{d,i} & 0_{2\times 1} \\ [T_s,\; 0] & 1 \end{bmatrix}, \quad B_{a,i} = \begin{bmatrix} B_{d,i} \\ 0 \end{bmatrix} \tag{3.5}$$

## 3.2. Thiết kế LQR liên tục (CARE) và LQR/LQI rời rạc (DARE) theo quy tắc Bryson

Bài toán điều khiển tối ưu toàn phương vô hạn thời gian [3] cực tiểu hóa hàm chi phí cân bằng giữa độ chính xác bám và năng lượng điều khiển:

$$J_{\text{cont}} = \int_{0}^{\infty}(x^T Q x + u^T R u)\,dt, \qquad J_{\text{disc}} = \sum_{k=0}^{\infty}(x_a[k]^T Q_a x_a[k] + u[k]^T R u[k]) \tag{3.6}$$

Nghiệm đối xứng xác định dương $P > 0$ lần lượt thỏa mãn **Phương trình đại số Riccati liên tục (CARE)** và **Phương trình đại số Riccati rời rạc (DARE)**:

$$A_c^T P_c + P_c A_c - P_c B_c R^{-1} B_c^T P_c + Q = 0, \qquad K_c = R^{-1} B_c^T P_c \tag{3.7}$$

$$A_a^T P_a A_a - P_a - A_a^T P_a B_a(R + B_a^T P_a B_a)^{-1} B_a^T P_a A_a + Q_a = 0, \qquad K_a = (R + B_a^T P_a B_a)^{-1} B_a^T P_a A_a \tag{3.8}$$

Khác với cách đặt trọng số $Q, R$ tùy ý dễ làm các khớp nhẹ (J4, J5) có băng thông quá cao ($>200\text{ Hz}$) và suy giảm biên pha do trễ số $T_d = 1{,}2\text{ ms}$, script kiểm định `phan_tich_lqr_datn.py` áp dụng **quy tắc Bryson chuẩn hóa quán tính**: cố định $R = 1$ và đặt $q_{1,i} = (J_{\text{eff},i}\omega_{n,i}^2)^2$, $q_{2,i} = \max((2\zeta_i J_{\text{eff},i}\omega_{n,i})^2 - 2J_{\text{eff},i}^2\omega_{n,i}^2,\; (0{,}8 J_{\text{eff},i}\omega_{n,i})^2)$, $q_{3,i} = (0{,}35\,\omega_{n,i}^3 J_{\text{eff},i})^2$ với dải tần số tự nhiên mục tiêu $\omega_n = [62, 52, 56, 74, 82, 115]\text{ rad/s}$ và hệ số tắt dần $\zeta \in [0{,}80, 0{,}90]$. Thiết kế này bảo đảm toàn bộ 6 khớp nằm gọn trong băng thông $12\text{–}38\text{ Hz}$, vừa bám nhanh các nét thư pháp, vừa giữ biên ổn định công nghiệp cao.

## 3.3. Kết quả giải số phương trình Riccati cho cả 6 khớp

Bảng 3.1 trình bày kết quả giải số chính xác CARE và DARE (bằng `scipy.linalg.solve_continuous_are` và `solve_discrete_are` trên thông số quán tính thật $M(q_{\text{home}})$ và giảm chấn $B_i$ của robot).

**Bảng 3.1: Kết quả giải phương trình Riccati liên tục (CARE) và rời rạc (DARE-LQR / DARE-LQI tại $T_s = 1\text{ ms}$) cho 6 khớp**

| Khớp ($M_{\text{home}}$, $\text{kg·m}^2$) | $K_{\text{CARE}}$ $[K_p, K_d]$ | $K_{\text{DARE,LQR}}$ $[K_p, K_d]$ | $K_{\text{DARE,LQI}}$ $[K_p,\; K_d,\; K_i]$ | Thặng dư DARE-LQI | $\rho_{\text{LQR}}$ / $\rho_{\text{LQI}}$ |
|---|---|---|---|---:|---:|
| **J1** ($0{,}7981$) | $[3067{,}7,\; 82{,}29]$ | $[2913{,}6,\; 79{,}54]$ | $[4533{,}8,\; 93{,}42,\; 62646{,}3]$ | $2{,}00\times 10^{-16}$ | $0{,}94866$ / $0{,}97735$ |
| **J2** ($1{,}7290$) | $[4675{,}2,\; 157{,}69]$ | $[4466{,}8,\; 152{,}74]$ | $[7041{,}8,\; 177{,}81,\; 80678{,}7]$ | $9{,}75\times 10^{-16}$ | $0{,}95427$ / $0{,}98034$ |
| **J3** ($1{,}0961$) | $[3437{,}2,\; 107{,}43]$ | $[3272{,}9,\; 103{,}81]$ | $[5161{,}3,\; 120{,}86,\; 63624{,}7]$ | $1{,}42\times 10^{-15}$ | $0{,}95084$ / $0{,}97884$ |
| **J4** ($0{,}0768$) | $[420{,}5,\; 9{,}00]$ | $[396{,}6,\; 8{,}66]$ | $[618{,}0,\; 10{,}24,\; 10159{,}4]$ | $6{,}09\times 10^{-16}$ | $0{,}93890$ / $0{,}97299$ |
| **J5** ($0{,}0336$) | $[225{,}8,\; 4{,}21]$ | $[212{,}1,\; 4{,}04]$ | $[328{,}0,\; 4{,}81,\; 6013{,}2]$ | $3{,}36\times 10^{-16}$ | $0{,}93483$ / $0{,}97059$ |
| **J6** ($0{,}000030$; $J_{\text{link,eff}} = 2{,}0\times 10^{-6}$) | $[0{,}397,\; 0{,}0010]$ | $[0{,}390,\; 0{,}00094]$ | $[0{,}824,\; 0{,}00172,\; 15{,}50]$ | $1{,}55\times 10^{-15}$ | $0{,}97429$ / $0{,}97402$ |

Tất cả 6 khớp đều đạt thặng dư giải phương trình đại số Riccati cỡ độ chính xác máy ($\le 1{,}55 \times 10^{-15}$) và toàn bộ các cực vòng kín rời rạc nằm chặt trong vòng tròn đơn vị ($\rho_{\text{LQI}} \le 0{,}9803 < 1$). Cần phân biệt rõ hai quy ước quán tính và độ cứng khi đối chiếu chéo. Thứ nhất, ở khớp J6 (truyền động trực tiếp $1:1$), tổng quán tính tại Home là $M_{\text{home},6} = 3{,}0\times 10^{-5}\text{ kg·m}^2$, gồm quán tính rotor $J_{\text{rot},6} = 2{,}8\times 10^{-5}\text{ kg·m}^2$ cộng quán tính khâu đầu bút hiệu dụng **$J_{\text{link,eff},6} = 2{,}0\times 10^{-6}\text{ kg·m}^2$** (`0,000002`). Thứ hai, độ cứng xoắn thuần hộp số `ks_gearbox` trong tệp tiêu đề `.h` (`[9.500; 18.500; 6.850; 4.800; 3.900; 1.500] N·m/rad`) phản ánh riêng phần tử đàn hồi flexspline/bánh răng, khác với độ cứng nối tiếp toàn chuỗi khớp $k_{\text{eff,series}} = 1/K_j^{-1}$ (`[6.673,2; 12.871,0; 8.388,8; 3.881,0; 3.560,0; 59,21] N·m/rad` gồm thêm độ mềm trục–ổ–bích). Lưu ý độ lợi $K_p, K_d$ theo mô-men tỷ lệ thuận trực tiếp với quán tính $M_{ii}$, còn trong kiến trúc Computed-Torque (và Deep LQR v6) các hệ số được viết ở dạng chuẩn hóa theo gia tốc ($K_p^{\text{acc}} = K_p / M_{ii} \approx 3\,800\text{–}9\,800\text{ s}^{-2}$, $K_d^{\text{acc}} = K_d / M_{ii} \approx 103\text{–}143\text{ s}^{-1}$).

## 3.4. Phân tích miền tần số Bode, hàm độ nhạy và độ bền vững dưới biến thiên tải $\pm 30\%$

Xét hàm truyền vòng hở của hệ LQI số [4] có kể trễ tính toán + trễ giữ mẫu ZOH và trễ vòng dòng $T_d = 1{,}2\text{ ms}$:

$$L_i(j\omega) = \left(K_{p,i} + K_{d,i} j\omega + \frac{K_{i,i}}{j\omega}\right)\frac{1}{J_{\text{eff},i}(j\omega)^2 + B_i j\omega}\,e^{-j\omega T_d}, \qquad S_i(j\omega) = \frac{1}{1 + L_i(j\omega)} \tag{3.9}$$

Bảng 3.2 và Hình 3.1 trình bày đầy đủ các chỉ số dự trữ ổn định tần số và kết quả quét độ nhạy khi quán tính tải thay đổi trong khoảng $\Delta J \in [-30\%, +30\%]$.

**Bảng 3.2: Biên dự trữ ổn định Bode (GM, PM), đỉnh độ nhạy $S_{\text{peak}}, T_{\text{peak}}$, băng thông và độ bền vững tải $\pm 30\%$ của 6 khớp DARE-LQI ($1\text{ kHz}$, trễ $1{,}2\text{ ms}$)**

| Khớp | $\text{GM}$ (dB) / $\text{PM}$ (độ) | $S_{\text{peak}}$ / $T_{\text{peak}}$ (dB) | $f_{\text{gc}}$ / BW $-3\text{ dB}$ (Hz) | $f_{\text{res,2mass}}$ (Hz) | Tải $\pm 30\%$: $\max\rho$ / $\min\text{PM}$ (°) |
|---|---:|---:|---:|---:|---:|
| **J1** | $20{,}75$ / $59{,}94$ | $1{,}22$ / $2{,}62$ | $19{,}19$ / $29{,}32$ | $119{,}41$ | $0{,}97890$ / $55{,}63$ |
| **J2** | $21{,}91$ / $62{,}69$ | $1{,}05$ / $2{,}38$ | $16{,}79$ / $24{,}84$ | $41{,}31$ | $0{,}98193$ / $58{,}44$ |
| **J3** | $21{,}31$ / $62{,}16$ | $1{,}13$ / $2{,}39$ | $17{,}99$ / $26{,}87$ | $25{,}25$ | $0{,}98055$ / $58{,}07$ |
| **J4** | $19{,}58$ / $59{,}44$ | $1{,}39$ / $2{,}47$ | $22{,}04$ / $34{,}14$ | $88{,}79$ | $0{,}97487$ / $55{,}01$ |
| **J5** | $18{,}95$ / $57{,}60$ | $1{,}52$ / $2{,}63$ | $23{,}83$ / $37{,}78$ | $114{,}91$ | $0{,}97247$ / $53{,}09$ |
| **J6** | $27{,}31$ / $67{,}38$ | $0{,}52$ / $1{,}78$ | $8{,}89$ / $11{,}99$ | — | $0{,}97453$ / $65{,}43$ |
| **Chuẩn công nghiệp** | **$\ge 6\text{ dB}$ / $\ge 45°$** | **$\le 6{,}0$ / $\le 3{,}5\text{ dB}$** | **$< 50\text{ Hz}$ / Tách BW** | **Cần Notch J3** | **$< 1{,}0$ / $\ge 45°$** |

![Hình 3.1: (a) Đáp ứng tần số vòng hở Bode biên độ – pha; (b) Hàm độ nhạy |S(jω)|; và (c) Kiểm chứng độ bền vững bán kính phổ ρ(A) dưới sai lệch tải ± 30% cho 6 khớp DARE-LQI (chu kỳ 1 ms, trễ 1,2 ms)](hinh_anh/fig04_phan_tich_bode_bien_on_dinh_lqr_6khop.png)

Nhận xét sâu sắc từ Hình 3.1 và Bảng 3.2:

- **Độ bền vững vượt chuẩn công nghiệp:** Cả 6 khớp đều vượt xa chuẩn bền vững ($\text{GM} \ge 18{,}95\text{ dB} \gg 6\text{ dB}$, $\text{PM} \ge 57{,}60° > 45°$, $S_{\text{peak}} \le 1{,}52\text{ dB} \ll 6\text{ dB}$, tương đương $M_s \le 1{,}19$). Ngay cả khi quán tính tải thay đổi cực đoan $\pm 30\%$, bán kính phổ luôn giữ $\rho \le 0{,}9819 < 1$ và dự trữ pha không bao giờ tụt dưới $53{,}09°$.
- **Điểm sống còn về cộng hưởng cơ khí:** Đường đứt nét đứng ở Hình 3.1a–c chỉ ra rằng băng thông vòng kín của J3 ($26{,}87\text{ Hz}$) và J2 ($24{,}84\text{ Hz}$) bao trùm lên phổ Modal 6-DOF thật ($7{,}962\text{–}19{,}095\text{ Hz}$, tâm viết $12{,}252 / 14{,}539 / 25{,}790\text{ Hz}$) và cộng hưởng cục bộ Harmonic Drive J3 ($16{,}600\text{ Hz}$). Nếu triển khai trực tiếp trên hệ cơ khí đàn hồi mà không có khâu giảm chấn đàn hồi hoặc **bộ lọc Biquad Notch** đặt tại $12{,}252 / 14{,}539 / 16{,}600 / 25{,}790\text{ Hz}$ kết hợp tạo dạng lệnh Input Shaping EI 5%, đỉnh cộng hưởng sẽ bị khuếch đại qua vòng phản hồi encoder. Đây chính là cơ sở kỹ thuật cho hạng mục lọc chống rung PA7 ở Chương 7.

## 3.5. Nguyên lý tách băng thông điều khiển phân cấp (Cascade Bandwidth Separation) với Driver HBS57

Một vấn đề cốt lõi khi tích hợp LQR/LQI vào phần cứng thực tế của đồ án là **kiến trúc hai tầng vòng kín phân cấp (*Cascade Control*)**:
- **Vòng trong (Inner Loop — bên trong DSP 32-bit của Driver HBS57 [10]):** Thực hiện điều khiển dòng điện tựa từ thông véc-tơ (FOC) và bám vị trí rotor với chu kỳ phản hồi **50 µs ($f_{\text{inner}} = 20\text{ kHz}$)**, băng thông vòng dòng đạt khoảng $1{,}2\text{–}1{,}8\text{ kHz}$ và băng thông bám góc rotor vòng kín đạt khoảng $150\text{–}300\text{ Hz}$ (giúp dập hoàn toàn vùng cộng hưởng trung tần $80\text{–}200\text{ Hz}$ vốn gây mất bước ở động cơ bước vòng hở).
- **Vòng ngoài (Outer Loop — trên vi điều khiển STM32H723ZGT6):** Chạy bộ điều khiển LQR/LQI ở tần số lấy mẫu **$f_{\text{outer}} = 1\text{ kHz}$ ($T_s = 1{,}0\text{ ms}$)**, xuất lệnh tần số/số bước `STEP/DIR` qua `TIM8 + DMA1 BSRR` vào chân `PUL+/DIR+` của HBS57 và đọc phản hồi 6 encoder quadrature `TIM1..4, TIM23, TIM24` ($4000\text{ CPR}$).

Theo lý thuyết điều khiển phân cấp (Skogestad & Postlethwaite [5]), để vòng ngoài không xung đột pha (*phase fighting / hunting*) với vòng kín nội bộ của HBS57, hệ phải tuân thủ **nguyên lý tách băng thông tối thiểu $5\times\text{–}10\times$**:

$$f_{\text{BW,traj}} \le 5\text{ Hz} \ll f_{\text{BW,LQR}} \in [12,\; 38]\text{ Hz} \ll f_{\text{BW,HBS57}} \approx 200\text{ Hz} \ll f_{\text{FOC,HBS57}} = 20\text{ kHz} \tag{3.10}$$

> [!WARNING] Nguyên tắc tách băng thông bắt buộc khi ghép STM32H723 + Driver HBS57
> Vòng LQR ngoài $1\text{ kHz}$ trên STM32H723 tuyệt đối không được nâng độ lợi $K_p, K_d$ đẩy băng thông vượt $50\text{ Hz}$ (tránh xung đột pha với vòng vị trí nội bộ $\sim 200\text{ Hz}$ của HBS57). Đồng thời, vì HBS57 nhận lệnh xung `PUL/DIR` thay vì lệnh mô-men $\tau$, đối tượng điều khiển nhìn từ STM32H723 là hệ bám vận tốc – vị trí có hằng số thời gian $T_{\text{drv}} \approx 3\text{–}8\text{ ms}$ nối tiếp hộp số đàn hồi $K_s$, đòi hỏi luật DARE-Velocity LQI khép kín ở Chương 7.

---

# CHƯƠNG 4: KIẾN TRÚC BỘ ĐIỀU KHIỂN 5 TẦNG DEEP LQR v6 VÀ QUY TRÌNH HUẤN LUYỆN ĐA GPU TRÊN MUJOCO v2

## 4.1. Tổng quan kiến trúc 5 tầng Deep LQR v6

Nhằm giải quyết đồng thời tính phi tuyến mạnh (Coriolis, ma sát Stribeck, xoắn phi tuyến Harmonic Drive, khe hở, sụt áp 45 VDC và nhiễu tiếp xúc giấy mực), bộ điều khiển **Deep LQR v6** (tệp chốt `stm32_deep_lqr_thuphap_6dof.h`, phiên kỷ lục `V6_S57_NVIDIAA1_463`) kết hợp năm tầng xử lý trên nền bộ quan sát trạng thái $\alpha$-$\beta$ lập lịch tốc độ (Tầng 0) và khóa an toàn phanh PB14 (Hình 4.1). Năm tầng gồm mô hình động lực học giải tích (Tầng 1), mạng nơ-ron thặng dư có thông tin vật lý (Tầng 2), bộ quan sát nhiễu tải kèm bù đàn hồi/khe hở (Tầng 3), luật phản hồi LQI hai vùng tốc độ có dự báo 2 bước (Tầng 4), và tầng chuyển đổi xung `STEP/DIR` không trôi xung (Tầng 5).

![Hình 4.1: Sơ đồ khối kiến trúc điều khiển 5 tầng Deep LQR v6 + DOB + Stribeck + Residual MLP 30 đầu vào trên vi điều khiển STM32H723ZGT6 (1 kHz) kèm vòng kín Encoder và khóa liên động an toàn phanh PB14](hinh_anh/fig01_kien_truc_5_tang_deep_lqr_v6.png)

## 4.2. Đặc tả toán học chi tiết từng tầng điều khiển

### 4.2.1. Tầng 0: Bộ quan sát trạng thái $\alpha$-$\beta$ lập lịch theo vận tốc

Từ bộ đếm encoder quang 1000 PPR $\times 4$ cạnh quadrature ($4000\text{ CPR}$ trên mỗi vòng trục động cơ), góc khớp quy dẫn được đọc tại mỗi chu kỳ $T_s = 1\text{ ms}$:

$$q_{\text{meas},i}[k] = q_{\text{home},i} + \frac{2\pi}{4000\,N_i}\,c_{\text{enc},i}[k] \tag{4.1}$$

Để vừa lọc mượt nhiễu lượng tử hóa ($\pm 1\text{ LSB}$) và EMI ($\pm 1{,}1\text{ LSB}$) khi viết chậm, vừa tránh trễ pha khi di chuyển nhanh, bộ quan sát dùng hệ số lập lịch theo vận tốc tham chiếu $s_i = \min(1,\; |\dot{q}_{\text{ref},i}| / (0{,}35\,\omega_{\max,i}))$ nội suy tuyến tính $(\alpha_i, \beta_i)$ giữa hai vùng thấp/cao, ước lượng đồng thời góc khớp $\hat{q}_i$ ($\text{rad}$) và vận tốc góc $\hat{\omega}_i$ ($\text{rad/s}$, tương ứng `st->dq_hat[i]`):

$$\hat{q}_i^-[k] = \hat{q}_i[k-1] + \hat{\omega}_i[k-1]T_s + \frac{1}{2}\ddot{q}_{\text{ref},i}T_s^2, \qquad \hat{\omega}_i^-[k] = \hat{\omega}_i[k-1] + \ddot{q}_{\text{ref},i}T_s \tag{4.2}$$

$$\hat{q}_i[k] = \hat{q}_i^-[k] + \alpha_i(s_i)(q_{\text{meas},i}[k] - \hat{q}_i^-[k]), \qquad \hat{\omega}_i[k] = \hat{\omega}_i^-[k] + \frac{\beta_i(s_i)}{T_s}(q_{\text{meas},i}[k] - \hat{q}_i^-[k]) \tag{4.3}$$

Ở bản **Không Encoder** (`stm32_deep_lqr_thuphap_6dof_khong_encoder.h`), Tầng 0 bị thay bằng tích lũy hở từ tổng xung đã phát: $\hat{q}_i = q_{\text{home},i} + (\text{cmd-steps-accum}_i + \text{step-residual}_i)/S_{\text{rad},i}$ và $\hat{\omega}_i = f_{\text{cmd},i}/S_{\text{rad},i}$.

### 4.2.2. Tầng 1: Động lực học giải tích $M_6(q), G_6(q)$ và khóa trần quán tính phản hồi

Tầng 1 đánh giá $M_6(\hat{q})$ (24 hàm cơ sở), $G_6(\hat{q})$ và $G_6(q_{\text{ref}})$ (21 hàm cơ sở) theo (2.3). Điểm cải tiến quan trọng của V5/V6 là **khóa trần quán tính phản hồi** $M_{kp,\text{eff},i} = \min(M_{ii}(\hat{q}),\; M_{kp,\text{cap},i})$ với hệ số trần $3{,}8 J_{\text{rot},2}$ riêng cho khớp vai J2 (và $7{,}8 J_{\text{rot},i}$ cho 5 khớp còn lại). Biện pháp này giữ tần số cắt vòng phản hồi khớp vai J2 dưới $0{,}48\times$ tần số cộng hưởng hộp số SD64 ($\sim 37\text{ Hz}$), triệt tiêu hiện tượng bão hòa mô-men và sụt áp Back-EMF khi cánh tay vươn ngang tối đa.

### 4.2.3. Tầng 2: Mạng nơ-ron thặng dư có thông tin vật lý (Physics-Informed Residual MLP 30-In)

Mạng học phần dư động lực học phi tuyến mà Tầng 1 chưa biểu diễn hết — chủ yếu là lực Coriolis/ly tâm $C(q,\dot{q})\dot{q}$ và sai số xấp xỉ bậc cao của $M, G$:

$$\Delta\tau_{\text{RNE}}(q,\dot{q},\ddot{q}) = \tau_{\text{RNE}}(q,\dot{q},\ddot{q}) - (M_{\text{fit}}(q)\ddot{q} + G_{\text{fit}}(q)) \tag{4.4}$$

Véc-tơ đặc trưng đầu vào 30 chiều được thiết kế dựa trên cấu trúc vật lý Coriolis bậc hai:

$$x_{30} = [\cos\hat{q},\;\; \sin\hat{q},\;\; \bar{\omega},\;\; \bar{\alpha},\;\; \bar{\omega} ⊙ |\bar{\omega}|]^T \in \mathbb{R}^{30}, \qquad \bar{\omega}_i = \frac{\dot{q}_{\text{ref},i}}{\omega_{\max,i}},\;\; \bar{\alpha}_i = \frac{\ddot{q}_{\text{ref},i}}{\alpha_{\max,i}} \tag{4.5}$$

Kiến trúc mạng $30 \to 96 \to 96 \to 6$ dùng hàm kích hoạt trơn **SiLU** $\sigma_{\text{SiLU}}(z) = z / (1 + e^{-z})$ ở 2 lớp ẩn và đầu ra bị chặn cứng bởi $\tanh$ nhân biên độ giới hạn $C_{\text{cap}} = [2{,}046,\; 3{,}764,\; 1{,}401,\; 0{,}350,\; 0{,}847,\; 0{,}020]^T\text{ N·m}$ để đảm bảo tính bị chặn đầu vào – đầu ra (BIBO):

$$\tau_{\text{nn}} = C_{\text{cap}} ⊙ \tanh\left(W_3\,\sigma_{\text{SiLU}}\left(W_2\,\sigma_{\text{SiLU}}(W_1 x_{30} + b_1) + b_2\right) + b_3\right) \tag{4.6}$$

Tổng số tham số mạng đúng bằng $30\times 96 + 96 + 96\times 96 + 96 + 96\times 6 + 6 =$ **12.870** số thực đơn `float32` (**$50{,}27\text{ KB}$**), nạp toàn bộ trong $128\text{ KB}$ bộ nhớ DTCM tốc độ 0 wait-state của STM32H723ZGT6.

### 4.2.4. Tầng 3: Bộ quan sát nhiễu tải (DOB), lọc võng chậm và bù xoắn/khe hở dẫn trước

Tầng 3 ước lượng tổng mô-men nhiễu ngoại lực, sai lệch tải và ma sát dư bằng bộ quan sát nhiễu rời rạc bậc nhất [6] (với $\tau_{\text{mod},i} = (M_6\ddot{q}_{\text{ref}})_i + M_{kd,\text{eff},i}(\hat{a}_i - \ddot{q}_{\text{ref},i}) + G_i(\hat{q}) + \hat{\tau}_{\text{fric,DOB},i} + \tau_{\text{nn},i}$ và kẹp $\pm 0{,}32\,\tau_{\text{cap},i}$, trong đó $\tau_{\text{cap},i} = \min(\tau_{\text{lim},i}, T_{R,i})$ trên `lqr_enocder` `v502`–`v509`), đồng thời lọc thành phần tần số thấp $\hat{d}_{\text{sag},i}$ để bù võng tĩnh:

$$\hat{d}_i[k] = \operatorname{clip}\left(\hat{d}_i[k-1] + \gamma_{\text{dob},i}(\tau_{\text{prev},i} - \tau_{\text{mod},i} - \hat{d}_i[k-1]),\;\; \pm 0{,}32\,\tau_{\text{cap},i}\right) \tag{4.7}$$

$$\hat{d}_{\text{sag},i}[k] = \hat{d}_{\text{sag},i}[k-1] + 0{,}012\,(\hat{d}_i[k] - \hat{d}_{\text{sag},i}[k-1]) \tag{4.8}$$

Từ mô-men khâu tải tham chiếu $\tau_{\text{link,ref},i} = (M_6\ddot{q}_{\text{ref}})_i - J_{\text{rot},i}\ddot{q}_{\text{ref},i} + G_{6,\text{ref},i} + \tau_{\text{nn},i} + 0{,}45\hat{d}_{\text{sag},i}$, bộ điều khiển tính góc **bù xoắn đàn hồi dẫn trước** $q_{\text{tors},i}$ (giải phương trình phi tuyến bậc ba cho Harmonic Drive J3 bằng 3 vòng lặp điểm bất động) và góc **bù khe hở trơn** $q_{\text{bl},i}$ để cộng trực tiếp vào góc đặt phía động cơ (5 khớp có hộp số $i=1..5$):

$$q_{\text{tors},i} = k_{\text{tors},i}(\Delta\phi_i(\tau_{\text{link,ref},i}) - \Delta\phi_i(G_{\text{home},i})), \qquad q_{\text{bl},i} = k_{\text{bl},i}\,\delta_{\text{bl},i}\,\tanh(40\,\dot{q}_{\text{ref},i}) \tag{4.9}$$

### 4.2.5. Tầng 4: LQI lập lịch hai vùng tốc độ, dự báo 2 bước và bù ma sát Stribeck

Với sai số đã bù đàn hồi $e_{p,i} = (q_{\text{ref},i} + q_{\text{tors},i} + q_{\text{comp},i} + q_{\text{bl},i}) - \hat{q}_i$ ($q_{\text{comp},i}$ là góc bù võng trọng trường (7.4) khi bật cờ `0x10` trên `v509`), sai số vận tốc lọc thông thấp $\tilde{e}_{v,i}$, và trạng thái tích phân bị kẹp động $z_{\text{int},i}$ kèm chống bão hòa có điều kiện (*Conditional Integration Anti-Windup*), luật điều khiển mô-men Tầng 4 có dạng:

$$v_{\text{prev},i} = k_{p1,i}\frac{\frac{q_{\text{ref},i}[k+1]-q_{\text{ref},i}[k]}{T_s} - \dot{q}_{\text{ref},i}[k]}{T_s} + k_{p2,i}\frac{q_{\text{ref},i}[k+2]-2q_{\text{ref},i}[k+1]+q_{\text{ref},i}[k]}{T_s^2} \tag{4.10}$$

Trong thực thi nhân quả thời gian thực trên vi điều khiển (`lqr_enc_vib.c`), phép khai triển Taylor bậc hai cho phép rút gọn chính xác đại số thành $v_{\text{prev},i} = (0{,}5\,k_{p1,i} + k_{p2,i})\,\ddot{q}_{\text{ref},i}$ (hệ số `preview_k_eff[i]` tính sẵn trong DTCM), vừa không đòi hỏi mẫu tương lai vừa loại bỏ 18 phép chia `vdiv.f32` và sai số khử số dấu phẩy động.

$$\tau_{\text{raw},i} = \sum_{j=1}^{6} M_{ij}(k_{a,j}\ddot{q}_{\text{ref},j} + v_{\text{prev},j}) + \tau_{\text{LQI},i} + G_i(\hat{q}) + B_i\dot{q}_{\text{ref},i} + \hat{F}_{\text{Strib},i} + \tau_{\text{nn},i} + \hat{d}_i \tag{4.11a}$$

$$\tau_{\text{LQI},i} = M_{kp,\text{eff},i}\left(K_{p,i}(s_i)e_{p,i} + K_{i,i}(s_i)z_{\text{int},i}\right) + M_{kd,\text{eff},i}K_{d,i}(s_i)\tilde{e}_{v,i} \tag{4.11b}$$

(khi bật cờ `0x20` trên `v509`, cặp $B_i\dot{q}_{\text{ref},i} + \hat{F}_{\text{Strib},i}$ trong (4.11a) được thay bằng luật LuGre/Stribeck tách nhánh nhớt ngoài LPF tại (5.4a)–(5.4b)). Sau đó $\tau_{\text{raw},i}$ được kẹp bởi trần mô-men phụ thuộc sức điện động ngược 45 VDC và datasheet hộp số: $\tau_{\text{cmd},i} = \operatorname{clip}(\tau_{\text{raw},i},\; \pm \min(\tau_{\text{cap},i}\beta_{\text{emf},i},\; T_{R,i}))$.

### 4.2.6. Tầng 5: Chuyển đổi sang tần số xung `STEP/DIR` và tích lũy bước dư 0 trôi xung

Để phát xung `PUL/DIR` vào 6 driver HBS57 qua `TIM8 + DMA1 BSRR`, Tầng 5 chuyển sai số sang vận tốc hiệu chỉnh `w_trim`:

$$\omega_{\text{trim},i} = \operatorname{clip}\left(0{,}085\sqrt{K_{p,i}(s_i)}\,e_{p,i} + 0{,}15\,\tilde{e}_{v,i} + 0{,}25\,z_{\text{int},i} + \frac{\hat{d}_i}{\max(45 M_{kd,\text{eff},i}, 0{,}12)},\;\; \pm 0{,}35\,\omega_{\max,i}\right) \tag{4.12}$$

Tần số xung đích $f_{\text{target},i} = (\dot{q}_{\text{ref},i} + \omega_{\text{trim},i}) S_{\text{rad},i}$ được giới hạn tốc độ biến thiên gia tốc (`max_du_hz`) và trần tần số ($50\text{ kHz}$ chế độ chuẩn hoặc $200\text{ kHz}$ chế độ DMA PVT), sau đó làm tròn sang số bước nguyên `emit_s` kèm tích lũy phần dư `step_residual` để đảm bảo **0 trôi xung tích lũy**.

## 4.3. Quy trình mô phỏng MuJoCo v2 và huấn luyện lai đa máy Swarm trên Google Colab

Hệ thống huấn luyện trong hai tệp notebook nguồn `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb` (`4.763` dòng) và `COLAB_V6_AUTO_DA_MAY.ipynb` (`4.782` dòng — bổ sung hàm `_detect_auto_unique_folder()` tự cấp tên thư mục duy nhất `MAY_{prefix}_{gpu_tag}_{idx}` tránh xung đột khi chạy đồng thời nhiều máy trên cùng tài khoản Google Drive) vận hành theo kiến trúc lai **CPU C11/OpenMP + GPU 6–12 CUDA Streams + Đồng bộ Swarm qua Google Drive `01_HOC_CHUNG_V6/`**:

- **Lớp kiểm định vàng (Gold Evaluator — C11 + OpenMP liên kết trực tiếp `libmujoco.so`):** Chạy 100% thời lượng thực của đủ **75 kịch bản** (0 cắt ngắn $7{,}2\text{ s}$, 0 reset giữa chừng), tích phân 4 bước con $0{,}25\text{ ms}$ cho hệ 2 khối lượng ở mỗi chu kỳ $1\text{ ms}$. Mô hình bao gồm đầy đủ tương tác lông bút Hunt–Crossley, cáp xích Bouc–Wen $10{,}36\text{ Hz}$, nhiễu EMI encoder $\pm 1{,}1\text{ LSB}$, sụt áp 45 VDC, giữ tĩnh không phanh cuối bài $n_{h1} = 440\text{ ms}$ chịu xung nhiễu ngoại lực `[3,5; 11,0; 9,0; 2,0; 1,4; 0,12] N·m`, cùng kịch bản tải nặng BOM $19{,}072\text{ kg}$ + cuộn dây nóng $85°\text{C}$ (suy giảm mô-men $9\%$).
- **Tối ưu không đạo hàm lai CEM + DE cho 102 tham số Genome ($6\times 17$):** Thay vì dùng CMA-ES hay gradient qua mô phỏng không trơn (vướng vùng chết khe hở và ma sát nghỉ Stribeck), bộ tối ưu kết hợp **Cross-Entropy Method (CEM)** và **Differential Evolution (DE)** chạy song song trên **6–12 CUDA Streams** (`run_gpu_8stream_all71_burst`). Trong mỗi thế hệ, $1/3$ quần thể (`B_tot // 3`) được sinh bằng đột biến vi sai $u_{\text{DE}} = \bar{u} + F(u_{r_1} - u_{r_2})$ với $F \in \{0{,}68, 0{,}72\}$, số còn lại lấy mẫu Gaussian quanh $\bar{u}$; chọn $k_{\text{elite}} = \max(8, B_{\text{tot}}/12)$ cá thể tốt nhất cập nhật mượt $\bar{u} \leftarrow 0{,}74\,\bar{u}_{\text{elite}} + 0{,}26\,\bar{u}$ theo lịch **Cosine Annealing** ($\sigma_{\text{GPU}}: 0{,}143 \to 0{,}008$). Song song trên CPU, luồng C11/OpenMP thực hiện đột biến log-normal toàn cục và từng khớp đơn lẻ ($\sigma_{\text{CPU}}: 0{,}0545 \to 0{,}0025$). Toàn bộ cá thể đều bị kẹp cứng theo **tiêu chuẩn ổn định Routh** ($K_i \le 0{,}38\,r_{\text{Routh}}\,K_p K_d$) và trần Nyquist $K_p, K_d$.
- **Huấn luyện đồng thời Residual MLP 30-In (`train_deep_mlp_v5_gpu`):** Chạy bất đồng bộ trên CUDA stream riêng bằng **AdamW** (`weight_decay = 1e-5`) + **OneCycleLR** (`lr_max` giảm cosine $1{,}68\times 10^{-3} \to 1{,}8\times 10^{-4}$, `20` epoch/vòng, `BF16 Tensor Core`, batch size `131,072` trên A100 hoặc `65,536` trên L4/T4). Kho mẫu RNE lưu thường trú chiếm tối đa $45\%$ VRAM trống ($144\text{ B/mẫu}$), dùng hàm mất mát MSE có trọng số nghịch đảo $w_{\text{loss}} = 1/\max(C_{\text{cap}}, 0{,}02)$ và bổ sung **tập mẫu khó (*Hard-State Mining*)** tại các vòng chẵn từ những trạng thái sai số lớn.
- **Hàm mục tiêu tổng hợp Global Score V5 (`COLAB_V6 :: score_of_results()`):** Cân bằng đồng thời độ chính xác bám quỹ đạo, giữ tĩnh không phanh, biên độ đỉnh, độ mịn nét mực (*Ripple*), bài thư pháp khó nhất và an toàn phanh PB14:

$$J_{\text{V5}} = \frac{1}{75}\sum_{k=1}^{75}\left(1{,}00\,\text{RMSE}_k + 0{,}30\,\text{Hold}_k + 0{,}22\,\text{Max}_k + 0{,}85\,\text{Ripple}_k\right) + 0{,}18\,\max_{k \in C_{64}}\text{Max}_k + 25{,}0\,\max(0,\;\text{Drop}_{\text{Cat1}} - 0{,}025) \tag{4.13}$$

- **Cơ chế đồng bộ đa máy Swarm qua Google Drive (`01_HOC_CHUNG_V6/`):** Sau mỗi vòng (≈ 30 giây), từng máy lưu gói 8 tensor `worker_{WORKER_UID}.npz` (`genome[6,17], W1, B1, W2, B2, W3, B3, CAP`) kèm JSON metadata (`ver, score, rmse, worker, slot, steps`), trễ lệch pha `((SESSION_SLOT - 1) % 16) × 0,38 s` tránh nghẽn Google Drive API. Máy chỉ kế thừa nghiệm từ peer khi `score_peer + 1e-5 < local_score` và vượt qua kiểm định lại đủ 75 bài trên C11/OpenMP; ngay sau đó thực hiện **lai ghép chéo 6 khớp (*6-Joint Swarm Crossover*)** thử 3 tổ hợp (`ArmPeer[J1–3]+WristMe[J4–6]`, `ArmMe[J1–3]+WristPeer[J4–6]`, `Blend50`) và giữ lại đơn điệu khi phá kỷ lục (toàn bộ siêu tham số huấn luyện tổng hợp tại Bảng 4.1).

**Bảng 4.1: Tổng hợp đầy đủ siêu tham số huấn luyện đa GPU Swarm Colab V6 (trích trực tiếp từ `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb` & `COLAB_V6_AUTO_DA_MAY.ipynb`)**

| Nhóm cấu hình | Thành phần / Siêu tham số | Giá trị thực tế trong mã nguồn V6 | Vai trò kỹ thuật |
|---|---|---|---|
| **Tối ưu Genome ($6\times 17$)** | Thuật toán & Quần thể | Lai **CEM + DE** ($1/3$ quần thể DE, $F=0{,}68\text{–}0{,}72$, $k_{\text{elite}}=\max(8, B_{\text{tot}}/12)$, cập nhật $0{,}74/0{,}26$) | Tối ưu 102 tham số không cần gradient qua khe hở & ma sát Stribeck |
| | Lịch giảm biên độ (Annealing) | Cosine Annealing: $\sigma_{\text{GPU}}: 0{,}143 \to 0{,}008$; $\sigma_{\text{CPU}}: 0{,}0545 \to 0{,}0025$ ($\cos^{1{,}25}$) | Khám phá rộng đầu phiên, hội tụ tinh cuối phiên |
| | Ràng buộc ổn định cứng | Routh $K_i \le 0{,}38\,r_{\text{Routh}}K_p K_d$; $M_{kp,\text{cap}} = [7{,}8, 3{,}8, 7{,}8, 7{,}8, 7{,}8, 7{,}8]J_{\text{rot}}$; $K_{p,\max}=[1500..4500]$, $K_{d,\max}=[96..112]$ | Loại 100% nghiệm mất ổn định số và cộng hưởng vai J2 |
| **Huấn luyện MLP 30-In** | Bộ tối ưu & Lịch LR | **AdamW** ($\text{wd}=10^{-5}$) + **OneCycleLR** ($\text{lr}_{\max}: 1{,}68\times 10^{-3} \to 1{,}8\times 10^{-4}$, `20` epoch/vòng) | Hội tụ nhanh trên $266\text{–}560\text{ triệu}$ mẫu RNE không dao động |
| | Độ chính xác & Batch | **BF16 Tensor Core** (+ TF32); Batch `131,072` (A100) / `65,536` (L4, T4); tối đa $8\text{M}$ mẫu/epoch | Tận dụng tối đa thông lượng Tensor Core GPU |
| | Kho dữ liệu & Hàm mất mát | VRAM thường trú `45%` ($144\text{ B/mẫu}$) + *Hard-State Mining* vòng chẵn; MSE trọng số $1/\max(C_{\text{cap}}, 0{,}02)$ | Cân bằng độ chính xác đều cả khớp nhỏ J4–J6 và khớp nặng J2–J3 |
| **Phân tầng phần cứng GPU** | `MODE_1_A100_80GB` | `8` CUDA Streams $\times$ `1024` cá thể; `80×12=960` đoạn `1000 ms`; `28` gen/burst; `16` elites; `3.6M` RNE/vòng | Nút tính toán chủ lực lập kỷ lục `V6_S57` |
| | `MODE_3_L4_24GB` | `8` CUDA Streams $\times$ `512` cá thể; `40×8=320` đoạn `1000 ms`; `22` gen/burst; `10` elites; `1.6M` RNE/vòng | Khai thác nhánh phụ & lai ghép 6 khớp liên tục |
| | `MODE_4_T4_TURBO` | `6` CUDA Streams $\times$ `160` cá thể; `24×6=144` đoạn `1000 ms`; `20` gen/burst; `5` elites; `320k` RNE/vòng | Duy trì đa dạng quần thể ở máy miễn phí/tiêu chuẩn |
| **Domain Randomization** | Biến thiên vật lý & Nhiễu | Khối lượng $\pm 20\%$; ma sát $\pm 28\%$; độ cứng $K_s \pm 16\%$; nhiệt $85°\text{C}$ ($-9\%$ mô-men); EMI $\pm 1{,}1\text{ LSB}$; nhiễu ngoài `[3,5; 11; 9; 2; 1,4; 0,12] N·m` | Bảo đảm bền vững Sim-to-Real khi tải & nhiệt biến động |
| **Global Score V5** | 6 Trọng số hàm mục tiêu | $1{,}00\,\overline{\text{RMSE}} + 0{,}30\,\overline{\text{Hold}} + 0{,}22\,\overline{\text{Max}} + 0{,}85\,\overline{\text{Ripple}} + 0{,}18\,\max_{C_{64}}\text{Max} + 25{,}0\,\max(0, \text{Drop}_{\text{Cat1}}-0{,}025)$ | Ép đồng thời độ mịn mực, bài khó nhất và $0\text{ mm}$ sụt phanh |
| **Swarm Drive Sync** | Kho chung & Lai ghép | `01_HOC_CHUNG_V6/` (`.npz` + JSON metadata mỗi ≈ 30 s, lệch pha `0,38 s/slot`); kiểm định lại 75 bài + **6-Joint Crossover** (`Arm/Wrist/Blend50`) | Tăng tốc hội tụ đa máy, tuyệt đối không thoái lui kỷ lục |

Bảng 4.2 tổng hợp đầy đủ tiến trình hội tụ thực tế của cả **8 worker GPU V6** (`V6_S23..S66` trên 3 dòng GPU thật Tesla T4, NVIDIA L4 và NVIDIA A100) trích xuất trực tiếp từ thư mục `01_HOC_CHUNG_V6/` và `02_HOC_RIENG_CAC_MAY/` so với các cột mốc V4 và V5.

**Bảng 4.2: Tiến trình hội tụ thực tế của cụm 8 Worker Đa GPU Colab V6 (`V6_S23..S66`) so với cột mốc V4 và V5 (đánh giá vàng trên đủ 75 kịch bản MuJoCo v2)**

| Giai đoạn / Worker ID (GPU) | Vòng (Phút) · Bước ($10^9$) / RNE ($10^6$) | RMSE / Giữ tĩnh / Ripple (mm) | Peak J3 (N·m) / Cat-1 Drop (mm) | Global Score V5 | Trạng thái chọn lọc |
|---|---:|---:|---:|---:|---|
| **V4:** `V5MAX_S1_16165` (A100) | 2 (36,0) · $75{,}5$ / $8{,}4$ | $0{,}4183$ / $1{,}3818$ / $0{,}1819$ | $28{,}3$ / $0{,}0000$ | $1{,}75409$ | Mốc lịch sử V4 |
| **V5:** `V5MAX_S2_30229` (A100) | 83 (453,7) · $18\,278{,}9$ / $302{,}4$ | $0{,}4150$ / $1{,}3927$ / $0{,}2013$ | $26{,}0$ / $0{,}0000$ | $1{,}70585$ | Nhánh V5 Máy 2 |
| **V5:** `V5MAX_S1_27658` (A100) | 59 (231,1) · $2\,132{,}8$ / $121{,}6$ | $0{,}3913$ / $1{,}3800$ / $0{,}1661$ | $21{,}8$ / $0{,}0000$ | $1{,}62447$ | Mốc chốt V5 |
| `V6_S25_TeslaT4_899` (T4) | 5 (112,3) · $13{,}9$ / $2{,}5$ | $0{,}4121$ / $1{,}3714$ / $0{,}1770$ | $21{,}7$ / $0{,}0004$ | $1{,}67237$ | Worker T4 khám phá |
| `V6_S66_TeslaT4_1089` (T4) | 8 (113,6) · $22{,}2$ / $3{,}5$ | $0{,}4092$ / $1{,}3750$ / $0{,}1771$ | $21{,}8$ / $0{,}0001$ | $1{,}66221$ | Worker T4 khám phá |
| `V6_S23_NVIDIAA1_406` (A100) | 47 (308,6) · $10\,350{,}7$ / $172{,}8$ | $0{,}3960$ / $1{,}3284$ / $0{,}1697$ | $21{,}8$ / $0{,}0000$ | $1{,}61339$ | Worker A100 trung gian |
| `V6_S28_NVIDIAL4_470` (L4) | 186 (1.005,5) · $5\,366{,}8$ / $300{,}0$ | $0{,}3895$ / $1{,}3231$ / $0{,}1715$ | $21{,}7$ / $0{,}0000$ | $1{,}60680$ | Worker L4 dài hạn |
| `V6_S27_NVIDIAA1_496` (A100) | 199 (1.004,4) · $25\,435{,}9$ / $560{,}7$ | **$0{,}3857$** / $1{,}3207$ / $0{,}1688$ | **$36{,}0$** / $0{,}0000$ | $1{,}59700$ | *Loại (J3 vượt $T_N$ & Score cao hơn)* |
| `V6_S58_NVIDIAL4_573` (L4) | 97 (380,0) · $2\,798{,}8$ / $158{,}8$ | $0{,}3886$ / $1{,}3166$ / $0{,}1704$ | $21{,}8$ / $0{,}0000$ | $1{,}59544$ | Worker L4 tinh chỉnh |
| `V6_S57_NVIDIAL4_619` (L4) | 71 (288,7) · $2\,048{,}6$ / $117{,}2$ | $0{,}3859$ / $1{,}3170$ / $0{,}1689$ | $22{,}0$ / $0{,}0000$ | **$1{,}58724$** | Kế thừa đồng bộ Swarm |
| **`V6_S57_NVIDIAA1_463`** (**A100**) | **73 (388,2)** *(tiếp 98/486,9)* · **$16\,076{,}6$ / $266{,}4$** *(tổng $21\,582{,}4$ / $356{,}4$)* | **$0{,}3859$ / $1{,}3170$ / $0{,}1689$** | **$22{,}0$ / $0{,}0000$** | **$1{,}58724$** | **KỶ LỤC CHỐT V6 (`03_KET_QUA_CHOT_V6`)** |
| **Tổng cộng 8 Worker V6** (**3 A100 + 3 L4 + 2 T4**) | **711 vòng** *(3.699,0 phút)* · **$67\,619{,}3\text{ tỷ}$ / $1\,671{,}8\text{M}$ RNE** | **$0{,}3859$ / $1{,}3170$ / $0{,}1689$** | **$22{,}0 < T_N$ / $0{,}0000$** | **$1{,}58724$** | **Hội tụ toàn cục ổn định** |

> [!NOTE] Cơ chế chọn lọc theo Global Score V5 trên cụm 8 Worker
> Worker chạy dài nhất `V6_S27_NVIDIAA1_496` (lượt huấn luyện 199) tuy giảm RMSE thêm $0{,}0002\text{ mm}$ ($0{,}3857$ vs $0{,}3859\text{ mm}$) nhưng đẩy đỉnh mô-men J3 lên **$36{,}0\text{ N·m} > T_N = 24\text{ N·m}$** (`Score = 1,59700`). Hàm mục tiêu (4.13) tự động khóa nghiệm chốt tại **`V6_S57_NVIDIAA1_463`** (`Score = 1,58724`, đồng bộ kiểm chứng trên L4 `V6_S57_NVIDIAL4_619`), giữ đỉnh J3 an toàn ở **$22{,}0\text{ N·m} < T_N$**.

## 4.4. Bộ siêu tham số Deep LQR v6 chốt trên 6 khớp

Bảng 4.3 trình bày bộ siêu tham số 5 tầng Deep LQR v6 chốt trên cả 6 khớp (độ lợi hai vùng tốc độ, bộ lọc LPF, hệ số DOB, dự báo 2 bước, bù xoắn/khe hở và trần MLP $C_{\text{cap}}$).

**Bảng 4.3: Bộ siêu tham số 5 tầng Deep LQR v6 chốt trên 6 khớp (trích trực tiếp từ `bang_ket_qua_deep_lqr_tat_ca_chu_so_dau_stm32.xlsx` và `stm32_deep_lqr_thuphap_6dof.h`)**

| Khớp | $K_{p,\text{low/high}}$ · $K_{d,\text{low/high}}$ | $K_{i,\text{low/high}}$ | $f_{c,\text{LPF}}$ (Hz) / $K_{a,\text{FF}}$ / $\gamma_{\text{DOB}}$ | $K_{\text{prev},1/2}$ · $k_{\text{tors}} / k_{\text{bl}}$ | $C_{\text{cap}}$ (N·m) |
|---|---:|---:|---:|---:|---:|
| **J1** | $647{,}95 / 1260{,}00$ · $104{,}68 / 105{,}00$ | $1002{,}0 / 1351{,}7$ | $228{,}24$ / $0{,}804$ / $0{,}0650$ | $0{,}195 / 0{,}107$ · $0{,}536 / 0{,}872$ | $2{,}046$ |
| **J2** | $2278{,}72 / 1652{,}02$ · $76{,}03 / 76{,}67$ | $14087{,}7 / 6958{,}5$ | $247{,}94$ / $1{,}082$ / $0{,}0468$ | $0{,}211 / 0{,}178$ · $1{,}120 / 0{,}389$ | $3{,}764$ |
| **J3** | $4391{,}51 / 2560{,}67$ · $101{,}02 / 85{,}69$ | $8333{,}6 / 19050{,}8$ | $233{,}61$ / $1{,}005$ / $0{,}0262$ | $0{,}340 / 0{,}152$ · $0{,}901 / 0{,}789$ | $1{,}401$ |
| **J4** | $4368{,}94 / 3775{,}09$ · $92{,}16 / 105{,}01$ | $6392{,}1 / 11465{,}4$ | $196{,}64$ / $0{,}839$ / $0{,}0468$ | $0{,}332 / 0{,}074$ · $0{,}913 / 0{,}666$ | $0{,}350$ |
| **J5** | $4294{,}10 / 2816{,}24$ · $100{,}11 / 112{,}00$ | $17275{,}1 / 14948{,}9$ | $213{,}59$ / $1{,}094$ / $0{,}0429$ | $0{,}435 / 0{,}163$ · $0{,}953 / 0{,}917$ | $0{,}847$ |
| **J6** | $3306{,}53 / 2663{,}33$ · $69{,}59 / 66{,}42$ | $11107{,}7 / 8320{,}7$ | $167{,}56$ / $0{,}800$ / $0{,}0323$ | $0{,}291 / 0{,}126$ · $0{,}000 / 0{,}000$ | $0{,}020$ |

---

# CHƯƠNG 5: KẾT QUẢ KIỂM CHỨNG 75 BÀI VIẾT THƯ PHÁP, MÔ PHỎNG TẢI – NHIỄU VÀ PHÂN TÍCH TÀI NGUYÊN STM32H723

## 5.1. Tiến hóa hiệu năng huấn luyện: PD cố định $\to$ Deep LQR V4 $\to$ V5 $\to$ V6

Bảng 5.1 và Hình 5.1 tổng hợp quá trình tiến hóa đơn điệu của toàn bộ các chỉ tiêu định lượng từ bộ điều khiển đối chứng PD cố định qua các cột mốc lịch sử V4 (`BAN_V4_LICH_SU_0418mm`), V5 (`BAN_V5_CHOT_10_12`) đến phiên bản chốt V6 (`03_KET_QUA_CHOT_V6`).

**Bảng 5.1: So sánh tiến hóa hiệu năng giữa PD cố định và các thế hệ Deep LQR V4, V5, V6 trên đủ 75 kịch bản MuJoCo v2**

| Chỉ số kiểm định (75 kịch bản Full) | PD cố định (ko bù G) | Deep LQR V4 (09/12) | Deep LQR V5 (10/12) | Deep LQR V6 Chốt | Cải thiện V6 vs V4 / vs PD |
|---|---:|---:|---:|---:|---|
| Khối lượng tính toán tích lũy | — | $75{,}5\text{ tỷ}$ bước ($8{,}4\text{M}$ RNE) | $2\,132{,}8\text{ tỷ}$ bước ($121{,}6\text{M}$ RNE) | **$16\,076{,}6\text{ tỷ}$ bước ($266{,}4\text{M}$ RNE)** | $213\times$ bước mô phỏng |
| **RMSE đầu bút TB 75 bài (mm)** | $43{,}7602$ | $0{,}4183$ | $0{,}3913$ | **$0{,}3859$** | **$-7{,}7\%$ vs V4 / $113{,}4\times$ vs PD** |
| RMSE trung vị / P95 (mm) | $38{,}75$ / — | $0{,}2799 / 1{,}4048$ | $0{,}2905 / 1{,}2705$ | **$0{,}2828 / 1{,}2162$** | P95 giảm **$-13{,}4\%$** |
| RMSE tối đa trong 75 bài (mm) | $109{,}31$ | $3{,}5704$ | $2{,}7461$ | **$1{,}8758$** | **Giảm gần $2\times$ bài khó nhất!** |
| **RMSE TB 64 bài thư pháp (mm)** | $37{,}76$ | $0{,}2729$ | $0{,}2696$ | **$0{,}2777$** | Ổn định $< 0{,}28\text{ mm}$ |
| Sai số đỉnh trung bình Max (mm) | — | $1{,}6906$ | $1{,}5829$ | **$1{,}4874$** | **$-12{,}0\%$** |
| Giữ tĩnh 0 phanh (mm) | — | $1{,}3818$ | $1{,}3800$ | **$1{,}3170$** | **$-4{,}7\%$** |
| Độ gợn nét Ripple (mm) | — | $0{,}1819$ | $0{,}1661$ | **$0{,}1689$** | **$-7{,}1\%$** |
| Đỉnh mô-men hộp số J3 (N·m) | — | $28{,}26$ | $21{,}83$ | **$22{,}00$** ($< T_N = 24\text{ N·m}$) | **$-22{,}2\%$** (an toàn $L_{10}$!) |
| Sụt đầu bút Stop Cat 1 PB14 (mm) | — | $0{,}0000$ | $0{,}0000$ | **$0{,}0000$** | Đạt tuyệt đối |
| **Global Score V5** (thấp = tốt) | — | $1{,}75410$ | $1{,}62448$ | **$1{,}58725$** | **$-9{,}5\%$** |

![Hình 5.1: Tiến hóa độ chính xác bám RMSE, sai số đỉnh Max, giữ tĩnh 0 phanh, Global Score V5 và đỉnh mô-men hộp số J3 từ PD cố định sang Deep LQR V4, V5 và V6](hinh_anh/fig02_tien_hoa_huan_luyen_v4_v5_v6.png)

Điểm đáng ghi nhận nổi bật từ Bảng 5.1 là từ V4 sang V6, sự cải thiện lớn nhất không nằm ở việc "học vẹt" thêm vài micromet trên các chữ dễ, mà ở **khả năng khái quát hóa trên các kịch bản khắc nghiệt nhất**: RMSE của bài khó nhất giảm mạnh gần một nửa (từ $3{,}5704\text{ mm}$ xuống $1{,}8758\text{ mm}$), P95 giảm từ $1{,}4048\text{ mm}$ xuống $1{,}2162\text{ mm}$, và đỉnh mô-men trên hộp số Harmonic Drive J3 giảm từ $28{,}26\text{ N·m}$ xuống **$22{,}00\text{ N·m}$** — rơi vào vùng tải định mức dài hạn $L_{10}$ ($T_N = 24\text{ N·m}$) của `CSF-17-100-2UH`.

## 5.2. Phân tích chi tiết toàn bộ 75 kịch bản chữ cái, chữ số, dấu thanh và biên giới DH

Toàn bộ 75 kịch bản kiểm định trong `bang_ket_qua_deep_lqr_tat_ca_chu_so_dau_stm32.xlsx` được chia thành 6 nhóm chức năng bao phủ trọn vẹn dải làm việc của robot viết thư pháp (Bảng 5.2 và Hình 5.2).

**Bảng 5.2: Thống kê chi tiết kết quả kiểm định Deep LQR v6 theo 6 nhóm kịch bản thực tế (n = 75 bài)**

| Nhóm kịch bản ($n$) | RMSE TB / Trung vị (mm) | Min – Max RMSE (mm) | Max Error TB (mm) | Ripple TB (mm) | PD TB (mm) / Giảm vs PD |
|---|---:|---|---:|---:|---:|
| **Nhóm 1:** Viết liền mạch 1–2–3–4 chữ Full & 4 câu ngẫu nhiên (18) | $0{,}3231$ / $0{,}3287$ | $0{,}2357\text{ – }0{,}4573$ | $1{,}3268$ | $0{,}1780$ | $39{,}328$ / $121{,}7\times$ |
| **Nhóm 2:** Đủ 29 chữ Hoa (Đồ Già) & 29 chữ Thường (Đồ Trẻ) (10) | $0{,}3261$ / $0{,}3224$ | $0{,}2760\text{ – }0{,}3845$ | $1{,}2878$ | $0{,}1817$ | $38{,}965$ / $119{,}5\times$ |
| **Nhóm 3:** 10 chữ số, 5 dấu thanh, 12 dấu câu, Font TTF & 6 bút pháp (14) | $0{,}2871$ / $0{,}2784$ | $0{,}1651\text{ – }0{,}4317$ | $1{,}1407$ | $0{,}1703$ | $38{,}046$ / $132{,}5\times$ |
| **Nhóm 4:** Kho Repo thật (`29_chu.json`, Excel $Z=0$ & $Z=-3..0$) (15) | **$0{,}2040$** / $0{,}1947$ | $0{,}1654\text{ – }0{,}2565$ | **$0{,}6210$** | **$0{,}1029$** | $34{,}837$ / **$170{,}8\times$** |
| **Nhóm 5:** Bò vi mô $2{,}5\text{–}9\text{ mm/s}$ $\to$ Cao tốc $320\text{ mm/s}$ + Xoay 3D (7) | **$0{,}2307$** / $0{,}2395$ | $0{,}1753\text{ – }0{,}2988$ | $0{,}8115$ | $0{,}1201$ | $37{,}823$ / $163{,}9\times$ |
| **Nhóm 6:** Full biên DH, xuyên kỳ dị cổ tay, tải $19{,}1\text{ kg}+85°\text{C}$, PB14 (11) | $1{,}0160$ / $0{,}8740$ | $0{,}2018\text{ – }1{,}8758$ | $3{,}9846$ | $0{,}2618$ | $78{,}591$ / $77{,}4\times$ |
| **Tổng hợp 64 bài thư pháp (Nhóm 1–5)** (**64**) | **$0{,}2777$** / **$0{,}2760$** | **$0{,}1651\text{ – }0{,}4573$** | **$1{,}0582$** | **$0{,}1530$** | **$37{,}759$** / **$136{,}0\times$** |
| **TỔNG HỢP TOÀN BỘ 75 KỊCH BẢN** (**75**) | **$0{,}3859$** / **$0{,}2828$** | **$0{,}1651\text{ – }1{,}8758$** | **$1{,}4874$** | **$0{,}1689$** | **$43{,}760$** / **$113{,}4\times$** |

![Hình 5.2: Phân bố sai số bám RMSE của toàn bộ 75 kịch bản theo 6 nhóm thực nghiệm và biểu đồ đối chiếu 7 bài xuất sắc nhất với 8 bài khắc nghiệt nhất (Deep LQR v6)](hinh_anh/fig03_phan_bo_rmse_75_bai_chu_so_dau.png)

Để làm sáng tỏ đầy đủ hành vi của bộ điều khiển trên từng họ tác vụ cụ thể (chữ cái tiếng Việt, chữ số, dấu thanh, câu thư pháp ghép, kho Excel thật, bài bò siêu chậm chống stick-slip, giữ tĩnh không phanh cuối bài $440\text{ ms}$ và phanh an toàn Cat 1 PB14), Bảng 5.3 phân rã trọn vẹn **75/75 kịch bản** trong tệp Excel chốt V6 thành **13 phân nhóm chuyên biệt** không giao nhau kèm đầy đủ các chỉ số Min / Median / Mean / Max và bài khó nhất (*Worst-case*) của từng phân nhóm.

**Bảng 5.3: Phân nhóm chi tiết toàn bộ 75/75 kịch bản trong Excel chốt V6 (`bang_ket_qua_deep_lqr_tat_ca_chu_so_dau_stm32.xlsx`) kèm bài khó nhất từng nhóm và thống kê Giữ tĩnh 0 phanh**

| Phân nhóm chức năng (Tổng = 75 bài) | Số bài | RMSE Mean / Med (mm) | RMSE [Min – Max] (mm) | Giữ tĩnh (mm) / Peak J3 (N·m) | Bài khó nhất (*Worst-case*) & RMSE |
|---|---:|---:|---:|---:|---|
| **1a. Câu thư pháp ghép 1–4 chữ Full** *(gồm 2 bài $19{,}1\text{ kg}+85°\text{C}$)* | 14 | $0{,}3277$ / $0{,}3287$ | $0{,}2383\text{ – }0{,}4573$ | $1{,}3406$ / $21{,}68$ | `#6` 2 Chữ `'Đà Nẵng'` (trắc phong) — **$0{,}4573$** |
| **1b. 4 câu ngẫu nhiên chống học vẹt** *(Unseen)* | 4 | $0{,}3070$ / $0{,}3049$ | $0{,}2357\text{ – }0{,}3825$ | $1{,}3531$ / $21{,}74$ | `#74` `'Biển Lớn'` (phi bạch $130\text{ mm/s}$) — **$0{,}3825$** |
| **2. Đủ 29 chữ Hoa (Đồ Già) & 29 chữ Thường (Đồ Trẻ)** | 10 | $0{,}3261$ / $0{,}3224$ | $0{,}2760\text{ – }0{,}3845$ | $1{,}4204$ / $20{,}21$ | `#22` 29 Thường `[klmnoô]` ($76{,}7\text{ mm/s}$) — **$0{,}3845$** |
| **3a. 10 chữ số `[0 1 2 3 4 5 6 7 8 9]`** | 1 | $0{,}3593$ / $0{,}3593$ | $0{,}3593\text{ – }0{,}3593$ | $1{,}3549$ / $20{,}32$ | `#25` 10 Chữ số `[0–9]` ($40{,}44\text{ s}$) — **$0{,}3593$** |
| **3b. 5 dấu thanh tiếng Việt** (`sắc, huyền, hỏi, ngã, nặng`) | 5 | **$0{,}2045$** / $0{,}2154$ | $0{,}1651\text{ – }0{,}2308$ | $1{,}2607$ / $22{,}00$ | `#28` Dấu thanh `[hỏi]` (Mực Nùng) — **$0{,}2308$** |
| **3c. 12 dấu câu, râu mũ & Font TTF Zhang-Suen** | 2 | $0{,}2724$ / $0{,}2724$ | $0{,}2717\text{ – }0{,}2732$ | $1{,}3651$ / $20{,}50$ | `#31` 12 Dấu câu & Râu mũ `[ẤẮẾỚỨỰ]` — **$0{,}2732$** |
| **3d. 6 bút pháp thư pháp kinh điển (`'Phúc Đức'`)** | 6 | $0{,}3487$ / $0{,}3371$ | $0{,}2837\text{ – }0{,}4317$ | $1{,}4122$ / $19{,}58$ | `#36` Bút pháp `trac_phong` (`'Phúc Đức'`) — **$0{,}4317$** |
| **4a. Kho Repo thật `29_chu.json`** (5 cụm chữ) | 5 | $0{,}2470$ / $0{,}2510$ | $0{,}2348\text{ – }0{,}2565$ | $1{,}3109$ / $20{,}95$ | `#39` `29_chu.json [a,ă,â,b,c,d]` — **$0{,}2565$** |
| **4b. Kho Excel thật 10 bài** ($Z=-3..0$ & $Z=0$: `a,b,c,d,h`) | 10 | **$0{,}1825$** / $0{,}1793$ | $0{,}1654\text{ – }0{,}2016$ | $1{,}2436$ / $21{,}78$ | `#53` Excel `[Z=0mm] h` — **$0{,}2016$** |
| **5a. Bò vi mô siêu chậm $2{,}5\text{–}9{,}0\text{ mm/s}$** *(Stick-Slip)* | 3 | **$0{,}1784$** / $0{,}1781$ | $0{,}1753\text{ – }0{,}1818$ | $1{,}3011$ / $19{,}68$ | `#56` Bò vi mô $9{,}0\text{ mm/s}$ (Nhấn bút) — **$0{,}1818$** |
| **5b. Đường cong 3D + Xoay Tool cao tốc $90\text{–}320\text{ mm/s}$** | 4 | $0{,}2700$ / $0{,}2708$ | $0{,}2395\text{ – }0{,}2988$ | $1{,}2344$ / $19{,}07$ | `#60` Đường cong 3D $320\text{ mm/s}$ — **$0{,}2988$** |
| **6a. Kiểm định Phanh từ PB14 Stop Cat 1** ($16{,}5+25\text{ ms}$) | 1 | **$0{,}2018$** / $0{,}2018$ | $0{,}2018\text{ – }0{,}2018$ | **$0{,}3454$** / $16{,}63$ | `#67` Stop Cat 1 PB14 (**Drop = $0{,}0000\text{ mm}$**) |
| **6b. Stress toàn biên DH, kỳ dị, $19{,}1\text{ kg}+85°\text{C}$, Spline $1{,}6\times$** | 10 | $1{,}0974$ / $0{,}9425$ | $0{,}2821\text{ – }1{,}8758$ | $1{,}3355$ / $21{,}48$ | `#70` Spline toàn vùng DH #3 ($1{,}30\times$) — **$1{,}8758$** |
| **Thống kê Giữ tĩnh 0 phanh toàn bộ 75 bài** *(đuôi $440\text{ ms}$ + xung nhiễu)* | **75** | **Mean: $1{,}3170$ / Med: $1{,}3114$** | **[$0{,}3454\text{ – }1{,}5149$]** | **100% ổn định / $\le 22{,}00$** | `#75` `'Do Hạnh Rồng'` (Hold $1{,}5149\text{ mm}$) / Tốt nhất `#67` |

Phân tích cơ chế vật lý các bài *Worst-case*:
- **Nhóm stress cực biên (`#70` $1{,}8758\text{ mm}$, `#71` $1{,}8112\text{ mm}$, `#65` $19{,}072\text{ kg}+85°\text{C}$: $1{,}7363\text{ mm}$, `#61` J1 $\pm 168°$: $1{,}6951\text{ mm}$):** Đồng thời kích hoạt sụt áp DC Bus ($45 \to 39{,}5\text{ V}$) + Back-EMF + suy giảm nhiệt ($-9\%$ mô-men), quán tính chéo $M_{23}$/Coriolis $\propto \dot{q}^2$ cực đại ở $214\text{–}264\text{ mm/s}$, và riêng `#61` chịu độ rơ $4{,}0'$ của GT85C (J1) trên cánh tay đòn $\sim 0{,}70\text{ m}$ ($\pm 0{,}81\text{ mm}$ tại TCP).
- **Khó nhất trong 64 bài thư pháp (`#6` `'Đà Nẵng'`: $0{,}4573\text{ mm}$; `#36` `'Phúc Đức'`: $0{,}4317\text{ mm}$, bút pháp *trắc phong*):** Góc ngoặt gấp và đảo chiều liên tục xuyên vùng chết khe hở J1 ($4'$) và J2 ($3'$), nhưng sai số vẫn nằm dưới ngưỡng $0{,}50\text{ mm}$.
- **Giữ tĩnh 0 phanh ($\text{Mean} = 1{,}3170\text{ mm}$):** Cuối mỗi bài (`COLAB_V6`, pha giữ tĩnh cuối kịch bản `n_h1 = 440 ms`), hệ giữ $440\text{ ms}$ không phanh cơ trong khi bơm xung ngoại lực cưỡng bức `[3,5; 11,0; 9,0; 2,0; 1,4; 0,12] N·m`; khi kích hoạt phanh Cat-1 PB14 (`#67`), độ lệch tụt còn $0{,}3454\text{ mm}$ với độ sụt $0{,}0000\text{ mm}$ (trích xuất chi tiết các kịch bản tiêu biểu tại Bảng 5.4).

**Bảng 5.4: Trích xuất kết quả tiêu biểu trên các kịch bản thư pháp, chống stick-slip và stress khắc nghiệt nhất (nguồn V6 Excel)**

| Kịch bản tiêu biểu (STT) | $v$ (mm/s) / $T_{\text{Full}}$ (s) | V6 RMSE (mm) | Max Error / Ripple (mm) | PD RMSE (mm) | Peak J3 (N·m) |
|---|---:|---:|---:|---:|---:|
| **#30** Dấu thanh `[nặng]` (Mực Nùng) — *tốt nhất* | $35{,}8$ / $5{,}42$ | **$0{,}1651$** | $0{,}3374$ / $0{,}1146$ | $37{,}05$ | $20{,}51$ |
| **#50** Excel `[Z=0mm] b` (kho dữ liệu thật) | $60{,}0$ / $9{,}84$ | **$0{,}1654$** | $0{,}4618$ / $0{,}1020$ | $33{,}40$ | $21{,}24$ |
| **#54** Bò vi mô chống Stick-Slip ($2{,}5\text{ mm/s}$) | $2{,}5$ / $14{,}02$ | **$0{,}1753$** | $0{,}4379$ / $0{,}1222$ | $34{,}50$ | $19{,}68$ |
| **#67** Kiểm định Phanh từ PB14 Stop Cat 1 | $140{,}2$ / $3{,}42$ | **$0{,}2018$** | $0{,}4830$ / $0{,}0745$ | $51{,}67$ | $16{,}63$ |
| **#72** Câu ngẫu nhiên #1 `'Quang Phượng Tạo Bách'` | $65{,}0$ / $174{,}88$ | **$0{,}2357$** | $1{,}4018$ / $0{,}1336$ | $42{,}57$ | $18{,}86$ |
| **#12** 4 Chữ Full `'An Khang Thịnh Vượng'` (câu đối) | $55{,}2$ / $123{,}88$ | **$0{,}2383$** | $0{,}9377$ / $0{,}1255$ | $37{,}16$ | $21{,}68$ |
| **#13** 4 Chữ Full `'Tâm Bình Thế Giới'` (Tải $19{,}1\text{ kg}$) | $65{,}0$ / $137{,}98$ | **$0{,}2828$** | $1{,}4274$ / $0{,}1605$ | $43{,}73$ | $18{,}89$ |
| **#60** Đường cong 3D + Xoay Tool cao tốc $320\text{ mm/s}$ | $320{,}0$ / $5{,}98$ | **$0{,}2988$** | $1{,}1237$ / $0{,}1279$ | $41{,}81$ | $18{,}92$ |
| **#25** 10 Chữ số `[0 1 2 3 4 5 6 7 8 9]` | $65{,}0$ / $40{,}44$ | **$0{,}3593$** | $1{,}6404$ / $0{,}1831$ | $37{,}63$ | $20{,}32$ |
| **#6** 2 Chữ Full `'Đà Nẵng'` (trắc phong) | $65{,}0$ / $43{,}80$ | **$0{,}4573$** | $1{,}7966$ / $0{,}2559$ | $40{,}47$ | $20{,}19$ |
| **#63** Xuyên vùng kỳ dị cổ tay ($q_5: -35° \to 0°$) | $181{,}5$ / $7{,}22$ | $0{,}8740$ | $3{,}7164$ / $0{,}2157$ | $55{,}59$ | $19{,}47$ |
| **#65** Stress Tải nặng BOM $19{,}072\text{ kg} + 85°\text{C}$ | $222{,}8$ / $9{,}67$ | $1{,}7363$ | $6{,}3445$ / $0{,}4081$ | $104{,}03$ | $20{,}39$ |
| **#70** Spline toàn vùng DH #3 (Tốc độ $1{,}30\times$) — *khó nhất* | $214{,}5$ / $16{,}19$ | $1{,}8758$ | $7{,}3561$ / $0{,}4556$ | $109{,}31$ | $20{,}74$ |

Trên **64/64 bài thư pháp thực tế** (Nhóm 1–5, gồm 4 câu ngẫu nhiên chưa từng thấy), Deep LQR v6 đều đạt **$\text{RMSE} \le 0{,}4573\text{ mm}$** (TB **$0{,}2777\text{ mm}$**; kho chữ Excel thật **$0{,}2040\text{ mm}$**); trung bình tổng 75 bài lên $0{,}3859\text{ mm}$ chỉ do 11 bài stress cực biên ở Nhóm 6.

## 5.3. Mô phỏng xác thực độc lập hệ 2 khối lượng dưới biến thiên tải $\pm 25\%$ và xung nhiễu ngoại lực

Để đánh giá công bằng hơn phép so sánh một chiều với "PD thuần không bù trọng lực" trong Colab V6, script `phan_tich_lqr_datn.py` đã hợp nhất 3 nhân tích phân 2 khối lượng thành **1 lõi duy nhất** (cắt ròng **`−925 LOC`**, kiểm định Numba↔NumPy đạt **`max|diff| = 9,15 × 10⁻²⁰ rad`**, rút thời gian tính toán `20` khóa JSON từ **`100,84 s → 12,06 s`** compute [`8,36×`], tổng cả vẽ `9/9` hình 300 DPI = **`14,11 s`**). Lõi vật lý này giữ đầy đủ độ cứng phi tuyến J3, khe hở (`c_phantom = 0`), ma sát **Coupled Implicit-Exponential LuGre** L-ổn định và quán tính chéo $M_{23}$, dùng để so sánh đồng thời **4 bộ điều khiển** trên cùng quỹ đạo cong 6 trục dưới 4 điều kiện tải – nhiễu (Bảng 5.5 và Hình 5.3).

**Bảng 5.5: Kết quả mô phỏng độc lập hệ 2 khối lượng lõi thống nhất so sánh 4 bộ điều khiển dưới biến thiên tải $\pm 25\%$ & xung nhiễu ngoại lực `[3,5; 11; 9; 2; 1,4; 0,12] N·m`**

| Kịch bản mô phỏng (Hệ 2 khối lượng) | PD thuần (ko bù G) RMSE (mm) | PD + Bù trọng lực $G(q)$ RMSE (mm) | LQI tuyến tính (DARE + CTC) RMSE (mm) | Deep LQR V6 (5 tầng + DOB) RMSE (mm) | Peak $\tau_{J2}/\tau_{J3}$ Deep LQR V6 (N·m) |
|---|---:|---:|---:|---:|---:|
| **Tải danh định ($100\%$)** | $49{,}995$ | $4{,}261$ | **$0{,}354$** | $0{,}429$ | $30{,}8\;/\;41{,}1$ |
| **Giảm tải ($-25\%$)** | $37{,}580$ | $5{,}940$ | $0{,}425$ | **$0{,}405$** | $34{,}5\;/\;37{,}8$ |
| **Tăng tải ($+25\%$)** | $62{,}643$ | $6{,}966$ | $0{,}489$ | **$0{,}450$** | $26{,}7\;/\;45{,}0$ |
| **Tăng tải $+25\%$ + Xung nhiễu $1{,}2\text{–}1{,}7\text{ s}$** | $70{,}545$ | $11{,}364$ | $0{,}897$ (*nhiễu: $1{,}800$*) | **$0{,}883$** (*nhiễu: $1{,}564$*) | $41{,}9\;/\;45{,}0$ |

![Hình 5.3: Đáp ứng sai số TCP 3D và mô-men khớp J2/J3 của 4 bộ điều khiển trên mô hình phi tuyến 2 khối lượng dưới biến thiên tải ± 25%, ma sát Stribeck/Backlash và xung nhiễu ngoại lực](hinh_anh/fig05_mo_phong_dap_ung_tai_trong_va_nhieu.png)

Kết quả xác thực độc lập trên lõi 2 khối lượng thống nhất khẳng định 3 mức cải thiện kế tiếp nhau:
- **Bù trọng lực $G(q)$:** Hạ sai số PD từ $37{,}6\text{–}70{,}5\text{ mm}$ xuống $4{,}26\text{–}11{,}36\text{ mm}$ ($6\times\text{–}11{,}7\times$).
- **Chuyển sang `LQI tuyến tính (DARE + CTC)`:** Giảm tiếp $10\times\text{–}14\times$ về $0{,}354\text{–}0{,}897\text{ mm}$ (mạnh nhất ở tải danh định lý tưởng $0{,}354\text{ mm}$ khi mô hình $M, G$ trùng khớp hoàn toàn), nhưng độ nhạy tăng nhanh khi tải biến thiên $\pm 25\%$ ($+20\%\text{–}+38\%$).
- **Deep LQR v6 (5 tầng + DOB):** Vượt trội về độ bền vững ngoài miền danh định — giảm sai số so với LQI tuyến tính khi tải thay đổi **$-25\%$** ($0{,}405$ vs $0{,}425\text{ mm}$, **$-4{,}8\%$**), **$+25\%$** ($0{,}450$ vs $0{,}489\text{ mm}$, **$-7{,}9\%$**) và đặc biệt giảm **$13{,}1\%$** trong cửa sổ xung nhiễu ngoại lực ($1{,}564$ vs $1{,}800\text{ mm}$), giữ đỉnh J3 ($45{,}0\text{ N·m}$) an toàn dưới $T_R = 54{,}0\text{ N·m}$.

## 5.4. Chi phí tính toán FLOPs, bộ nhớ ITCM/DTCM và kiểm chứng firmware STM32H723ZGT6 (`v501` → `v502` → `v504` → `v509` → `v513` → `v514` → `v515` → `v516` → `v518` Full Hybrid)

Bảng 5.6 và Hình 5.4 phân rã minh bạch bốn lớp số liệu trên STM32H723ZGT6 @ 550 MHz [8, 16]: (i) **ước tính giải tích lý thuyết** (`float32` + `libm`) trong ITCM/DTCM; (ii) **các mốc thực đo silicon lịch sử** (`v501`, `v502`, `v504`, `v509`); và (iii) **ba mốc tối ưu trung gian trên `COM8`** gồm **`v513`** (`6/6` LIVE HIL `COM8`, `72,13 s` JSON, `72,0 µs` tĩnh / `122–127 µs` stream), **`v514`** (`4-Row SMLAD`: `62,0/59,0 µs`) và **`v516`** (`156.416 B`, `59/59` SIL, `56,0 µs` tĩnh / `106–108 µs` stream / `DMA1_Stream4 = 190,5 µs`). Lớp (iv) là **bản chốt hiện hành `v518` đã nạp thật trên silicon (`FLASHED_ON_STM32H723`)** (`ROBOT_APP_VERSION = 518`, `550 MHz`, `42 °C`, `3,350 V`, `0E/0W -Werror`, **`ENCODER.bin = 160.416 B`** [`15,30%` Flash], `SHA256 1FF9BB5E...375CDA74`). Phân vùng bộ nhớ đạt **`ITCMRAM = 30.240 / 64.512 B [46,88% ≤ 47,0%]`**, `DTCMRAM tĩnh = 78.064 B [59,56%]` (tổng kèm stack+heap `94.960 B [72,45%]`, dư `15.632 B` tới MPU R6 `1 KB`), `RAM_D1 = 4.820 B [1,47%]`, **`ITCM_RODATA_REFS = 0`**, `5+1` Fault Handlers = `0 B` stack, `0` hot Flash veneers, `0 .f64`, khóa `0 BSy|BRy` & `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung, và **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS**. Trong phiên nghiệm thu **`8/8` LIVE HIL `COM8 @ 460.800 bps` PASS (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK)**, **`v518`** hạ `WCET` tĩnh `0x77 / 0x07 / 0x57 / 0x00` xuống **`44,0 / 44,0 / 44,0 / 44,0 µs`** (`max = 45,0 µs`, `rx_diag = 43–44 µs`, `4,4%` CPU, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**, giảm `−12 µs` vs `v516` và `−28 µs` vs `v513`). Ở tải động, `6`-trục PVT Q46 `0x2A` đạt **`60 µs`**, `5/5` pha streaming `0x26` (`3.259` khung, `max_step_err = 0`) đạt **`56–57 µs`** (`5,7%` CPU, nhanh **`5,70×`** vs `v501`) và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516`).

**Bảng 5.6: Phân rã FLOPs lý thuyết, dung lượng ITCM/DTCM và kiểm chứng thời gian thực trên STM32H723ZGT6 @ 550 MHz (`v501` $\to$ `v518` Full Hybrid)**

| Tầng / Phiên bản triển khai | Phép toán / Kỹ thuật cốt lõi (1 chu kỳ $1\text{ ms}$) | FLOPs / MACs | Hàm siêu việt / Tối ưu phần cứng | Chu kỳ CPU | WCET (µs) / Tải @ 1 kHz |
|---|---|---:|---|---:|---:|
| **Tầng 0** *(ước tính F32)* | Quan sát $\alpha$-$\beta$ & tạo $x_{30}$ | $108$ | $6\cos, 6\sin$ | $666$ | $1{,}21$ / $0{,}12\%$ |
| **Tầng 1** *(ước tính F32)* | $M_6$ (24-basis) & $G_6, G_{6,\text{ref}}$ (21-basis) | $1\,572$ | $28\sin/\cos$ | $2\,248$ | $4{,}09$ / $0{,}41\%$ |
| **Tầng 2** *(ước tính F32)* | **Residual MLP $30\to 96\to 96\to 6$ ($12\,672$ MACs)** | **$25\,932$** | **$192\,\text{expf},\; 6\,\text{tanhf}$** | **$24\,424$** | **$44{,}41$** / **$4{,}44\%$** |
| **Tầng 3–5 + Overhead** | DOB + Xoắn J3 + LQI 2 vùng + Stribeck + `w_trim` | $764$ | $12\,\text{expf}, 17\,\text{tanhf}, 12\,\text{sqrtf}$ | $3\,239$ | $5{,}89$ / $0{,}59\%$ |
| *Tổng lý thuyết (F32 lý tưởng)* | Full 5 tầng (ITCM/DTCM lý tưởng, không chờ Flash) | $28\,376$ | `libm` `-O2` / `fast-exp` CORDIC | $30\,577$ / $22\,974$ | $55{,}59$ ($5{,}56\%$) / $41{,}77$ ($4{,}18\%$) |
| **Thực đo silicon `v501` (tĩnh)** | Flash `.rodata` F32 + `expf`/`tanhf` + thúc đẩy `double` | Full LQR + Enc | `modes 1..4` đo qua `DWT->CYCCNT` | $\sim 143\,000$ | **$260{,}0$** / **$26{,}0\%$** |
| **Thực đo silicon `v501` (tải nặng)** | Đang stream PVT + PA7 (`EI 5%` + Notch + Campbell) | Full LQR + PA7 | Flash wait-state + Goertzel 8-bin | $\sim 178\,750$ | **$325{,}0$** / **$32{,}5\%$** |
| **Thực đo silicon `v502` (`OFF`)** | `LQR_MODE 0` Bypass (`TIM6` cơ sở + đọc 6 encoder) | — | Đường nóng 0 `double` | $\sim 3\,850$ | **$7{,}0$** / **$0{,}7\%$** |
| **Thực đo silicon `v502` (tĩnh)** | **Q15 `SMLALD` SIMD 64-bit + LUT DTCM (`512-bin` ở `v502` $\to$ `1024-bin` ở `v513`–`v516` $\to$ `silu_neg_lut + tanh_lut` `6,02 KB` ở `v518`) + `0 double`** | **$12\,672$ MACs** | **`.itcm_text -O3` + `.dtcm` ($32{,}76\text{ KB}$)** | **$\sim 45\,650$** | **$82{,}0\text{–}83{,}0$** / **$8{,}3\%$ ($-3{,}13\times$)** |
| **Thực đo silicon `v502` (tải nặng)** | **Stream thực tế `LQR=4 + VIB=3 EI 5%` + Notch + Campbell** | **Full LQR + PA7** | **`31.721` khung PVT, `0` tràn `TIM6`** | **$\sim 70\,400$** | **$128{,}0$** / **$12{,}8\%$ ($-2{,}54\times$)** |
| **Thực đo silicon `v504` (LIVE HIL)** | **LIVE HIL `COM5` `5/5 PASS` trên chip thật STM32H723ZGT6** | **Full LQR + PA7** | **Bypass `7/10 µs`, EI 5%/Safe `81/84 µs`, 2-Mode `83/86 µs`, `0` CRC** | **$\sim 44\,550\text{–}47\,300$** | **$81/84$ (EI 5%) · $83/86$ (2-Mode)** / **$8{,}1\%\text{–}8{,}6\%$** |
| **Thực đo silicon `v509` Full Hybrid (`0x77`)** | **Parallel EKF (`ev_blend=0,16`) + LuGre (`α=0,52`, `k_ep=20`) + Compliance (`158.368 B`, `SHA256 9394EF81...`)** | **Full + EKF/LuGre** | **`ITCM 42.176 B (65,38%)`, `DTCM 78.184 B (59,65%)`, `SRAM2 62,89%`, `22/22` SIL** | **$\sim 41\,800$ (`COM8`)** | **Bypass `10` · `0x07` `73` · `v509` $76{,}0$ ($7{,}6\%$)** |
| **Thực đo silicon `v513` (`0x77`, `6/6` LIVE HIL `COM8`)** | **Tách `command()` (`24 B`), Tail Drain `160 ms`, `1024-bin` LUT (`8,01 KB`), `Fault 0 B`, NVIC `5` bậc, `IWDG`, `MPU R3..R6`, `Mode 1U`** | **Full Hybrid `0x77`** | **`158.368 B` (`5AB09CD9...`), `ITCM 63,44%`, `DTCM+stk 72,69%`, `3.259` khung PVT (`0` CRC, `72,13 s` JSON)** | **$\sim 39\,600\text{–}69\,850$** | **9 mode: `72,0` · Stream 5/5: `122–127` ($7{,}2\text{–}12{,}7\%$)** |
| **Thực đo silicon `v514` (`Live Smoke COM8`)** | **Nhân hợp nhất `4-Row SMLAD` (`lqr_enc_vib.c`) giảm vòng đọc đầu vào MLP & tối ưu `.itcm_text`** | **$12\,672$ MACs (`4-Row`)** | **Đo trực tiếp `DWT->CYCCNT` trên chip thật `COM8` (nhanh `4,19×` vs `v501`, dự phòng `8,06× / 500 µs`)** | **$\sim 32\,450\text{–}34\,100$** | **`62,0 µs` max / `59,0 µs` last ($6{,}2\%$ @ 1 kHz)** |
| **Thực đo silicon `v516`** *(mốc lịch sử `COM8`)* | **`4-Row SMLAD` + `0x34..37`/`J1-D` + tối ưu stack `lqr_mlp_infer_itcm = 368 B` + bảo vệ `Q46`** | **Full Hybrid `0x77`** | **`156.416 B` (`14,92%`), `59/59` SIL+UBSan, `8/8` HIL `COM8`, `DMA1_Stream4 fill_max = 190,5 µs`** | **$\sim 30\,800$ (tĩnh) · $\sim 59\,400$ (stream)** | **Tĩnh `0x77`: `56,0` (`5,6%`) · Stream `5/5`: `106–108` (`10,8%`)** |
| **Thực đo silicon `v518` (`0x77` — `FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`)** | **Tối ưu đường nóng `ITCM_RODATA_REFS = 0` + tăng tốc `DMA1_Stream4` (`−87,5%`) + vá `0 BSy/BRy` & `0` DIR setup (`60.000` slot) + `5+1` Fault `0 B`** | **Full Hybrid `0x77`** | **`160.416 B` (`15,30%`, `1FF9BB5E...`), `0E/0W`, `ITCM 30.240 B (46,88%)`, `DTCM 59,56% / +stk 72,45%` (dư `15.632 B`), `70/70` SIL+UBSan, `8/8` HIL `COM8` (`91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`)** | **$\sim 24\,200\text{–}24\,750$ (tĩnh) · $\sim 33\,000$ (`0x2A`) · $\sim 31\,350$ (`0x26`)** | **Tĩnh `0x77`: `44,0 tĩnh (max 45,0)` (`4,4%`, `5,91×`) · `0x2A`: `60` · Stream `5/5`: `56–57` (`5,7%`, `5,70×`) · DMA: `23,8 µs` (`7,43%`)** |
| *Tham chiếu `v186`* | DARE tuyến tính + Biquad Notch + DOB (không MLP) | $\sim 1\,400$ | `Q16.16`/F32 | $4\,538$ | $8{,}25$ / $0{,}82\%$ |

Khoảng cách giữa ước tính lý thuyết (55,59 µs) và thực đo `v501` (260/325 µs) xuất phát từ *cache miss* khi đọc $50{,}3\text{ KB}$ Flash `.rodata`, $192$ lệnh `expf`/`vdiv.f32` và ép kiểu `double` (Hình 5.4c). Chuỗi tối ưu **`v502` $\to$ `v504` $\to$ `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ `v518` Full Hybrid (`0x77`)** (`ROBOT_APP_VERSION = 518`, `ENCODER.bin = 160.416 B` [`15,30%` Flash], `SHA256 = 1FF9BB5E7C1B20B51968A00853C3B797940D0DE6D294C26644F58EA3375CDA74`, nạp qua `nap_code_lqr_v518.bat` [`mode=UR`]) gồm 5 trụ cột:
1. **Lượng tử hóa Q15 theo hàng + Nhân hợp nhất `4-Row SMLAD (BLK4+blk3)` + `ITCM_RODATA_REFS = 0` & tăng tốc `DMA1_Stream4` (`v514`–`v518`):** Nén $W_1, W_2, W_3$ sang `int16_t` (`scale = max|row|/32766`) trong `.dtcm` ($32{,}76\text{ KB}$); nâng cấp từ vòng `2-Row SMLALD` (`v502`–`v513`) lên nhân **`4-Row SMLAD`** (`BLK4+blk3`, `LQR_MLP_USE_BLK4_LDR = 1` trong `lqr_enc_vib.c`, `.itcm_text -O3`, `0` hot Flash veneers, `0 .f64`, **`ITCM_RODATA_REFS = 0`**). Trên silicon thật `COM8`, mốc lịch sử `v514` hạ `WCET 0x77` xuống `62,0/59,0 µs` và `v516` đạt `56,0 µs` tĩnh / `106–108 µs` stream (`DMA1_Stream4 = 190,5 µs`). Sang bản chốt hiện hành **`v518` (`FLASHED_ON_STM32H723`)**, tối ưu đường nóng ITCM và tái cấu trúc bộ điền `DMA1_Stream4` cắt **`fill_max = 190,5 → 23,8 µs`** (`7,43%` CPU, giảm `−87,5%`, kèm khóa an toàn xung BSRR `0 BSy|BRy` & `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung). Kết quả hạ **`WCET` tĩnh `0x77` xuống `44,0 µs tĩnh (max 45,0 µs)`** (`4,4%` CPU, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**), `6`-trục PVT Q46 `0x2A = 60 µs` và stream `5/5` pha `0x26 = 56–57 µs` (`5,7%` CPU, nhanh **`5,70×`** vs `v501`).
2. **Bảng tra hoạt hóa kép `6,02 KB` DTCM (`silu_neg_lut + tanh_lut`), nhân `BLK4+blk3` & chuyển vị $M_{21}^T/G_{21}^T$:** Thay cho bảng `512-bin` (`v502`) và `1024-bin` (`v513`–`v516`), bản **`v518`** sử dụng cặp bảng tra hệ số tuyến tính dịch sẵn trong DTCM gồm **`silu_neg_lut[513][2]` (`4,01 KB`)** cho `192` phép `fast_silu_u40_f32` và **`tanh_lut[257][2]` (`2,01 KB`)** cho `23` phép `fast_tanh_f32` (tổng chỉ **`6,02 KB`**, tiết kiệm `~2 KB` DTCM), phối hợp nhân **`BLK4+blk3`** và ma trận chuyển vị `m21_t[16][24]` / `g21_t[6][21]` truy cập tuần tự $100\%$.
3. **Tối ưu ITCM `46,88%`, Cứng hóa PL d, Giao thức mở rộng `v518` & `70/70` C99 SIL + Strict C99 + Clang UBSan:** Bản chốt **`v518`** biên dịch sạch **`0 Errors / 0 Warnings (-Werror)`**, **`ENCODER.bin = 160.416 B` (`15,30%` Flash)** với **`ITCMRAM = 30.240 / 64.512 B (46,88% ≤ 47,0%)`** (dư hơn `53%` ITCM), `DTCMRAM tĩnh = 78.064 B (59,56%)` / tổng kèm `._user_heap_stack` (`16.896 B`) = **`94.960 B (72,45%)`** (dư `15.632 B` tới MPU R6 `1 KB`), `SRAM1_D2 = 5.184 B (31,64%)`, `SRAM2_D2 = 10.304 B (62,89%)` và `RAM_D1 = 4.820 B (1,47%)`. Hệ giữ `command() = 24 B`, **`5+1` Fault Handlers PL d = `0 B` stack**, **`ITCM_RODATA_REFS = 0`**, `0` hot Flash veneers, `0 .f64`, khóa an toàn `0 BSy|BRy` & `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung, **NVIC `5` bậc**, **`IWDG = 1.000 ms`** và **`MPU R3..R6 Stack Guard`**. Chuỗi bảo vệ `v515`–`v518` tích hợp Dynamic PPR (`0x34/0x35/0xB5`), Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK_SOFT_LIMIT = 11`), `catchup_held_ticks[6]`, cờ `FAULT_ENC_BIT 0x80` & `VIB_FLAG_ENC_STRICT 0x80`, chốt biên `Q46`/tỷ lệ trục và tinh chỉnh **`J1-D`** (`0,80 / 1,60`, **`ρ_9 = 0,92433 < 0,95`**, **`16/16` PeakVib PASS**); vượt trọn **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`0` UB)** với `SIL-17` Parity đạt **`0,00210 N·m`** (`0,002102 N·m` tại J2).
4. **Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8` PASS):** Nạp trực tiếp `ENCODER.bin v518` (`160.416 B`) lên chip thật `STM32H723ZGT6 @ 550 MHz` (`42 °C`, `3,350 V`) qua `COM8 @ 460.800 bps` hoàn tất trọn bộ **`8/8` LIVE HIL PASS (`91,09 s` JSON / `91,39 s` pytest, `0` FAILED, `0` CRC / `0` BadLen / `0` fatal NACK)**. Các ca truyền thông và chế độ tĩnh gồm `01 PING` (`10/10 ACK`, `p50 = 19,92 ms`, `p95/max = 21,42 ms`), `02 APP_VERSION = 518` (`RTT = 19,68 ms`, `CORDIC/FMAC/MDMA/DMA OK`), `03 STATUS` (`15` khung, `49,79 Hz`), `04 LQR 9/9 modes` (`BYPASS = 7,0 µs`, 4 hồ sơ DWT `0x77 / 0x07 / 0x57 / 0x00 = 44,0 / 44,0 / 44,0 / 44,0 µs`, `max 45,0 µs`) và `05 VIB 6/6 modes` + `VIB_FLAG_ENC_STRICT (0x80)` roundtrip (`0xF7 ↔ 0x77`, `res_guard = 1000‰`). Nhóm ca động lực và an toàn gồm `06 Stream 5/5 pha` (**`3.259` khung PVT `0x26`**, `max_step_err = 0`, `71,21 s` thực, live **`56–57 µs`**; `0x2A = 60 µs`; **`DMA1_Stream4 fill_max = 23,8 µs`**), `07` Dynamic PPR / Opt-in Soft Limits (`0x34..0x37`), và `08` kiểm thử ngắt `STOP` giữa chuyển động đa chu kỳ (`3/3`, `post_interrupt_creep = 0`, `rearm_jump = 0`, `max_drift = 0`, Bảng 5.17).
5. **Đại tu `HMI v2.0` ISA-101 (`18` tệp = `24.990 LOC`), `TOPP-RA V5b` & Bộ kiểm thử `144/144 PASS`:** Mã nguồn Python tinh gọn còn **`18` tệp sản xuất = `24.990 LOC`** (cắt **`−21.365 LOC / −46,1%`** từ `46.355 LOC`, `0` phụ thuộc `scipy`/`openpyxl`). **`HMI v2.0`** đạt **`0` Checkbutton / `0` Radiobutton / `0` MenuChk**, `Segoe UI 10pt`, bảng màu **`ISA-101`** 4 vai (duy nhất `STOP KHẨN` `#dc2626`), nút **`ĐẶT GỐC`**, **`144 DPI @ 1280×720` `0 px` cắt**, **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (`FFT 3,86 ms` nhanh `71×`), **`3/3` `DoThiKhop < 10 ms`**, **Banded LOESS `≤ 4,00 MB`** (giảm `171×`), và **`FK(IK) = 2,81 × 10⁻¹⁶ m < 10⁻¹⁵ m`** + chặn ma trận ngoài $SO(3)$. Bộ lập lịch **`TOPP-RA V5b`** đạt `20/20` câu `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`**, thời gian lập lịch `01_chu_A = 116,7 ms` và `20_cau = 2,032 s`. Cold importtime đo sống SSOT: `protocol.py` (`1.333 LOC`) = **`2,76 ms < 5 ms`**, `trajectory = 94,63 ms < 150 ms`, **`realtime_gon = 48,04 ms < 650 ms`** (nhanh **`4,88×`** vs `v501`), và `views = 7,49 ms ≤ 10 ms`. Giao thức khóa chuỗi **`STREAM_SEQ_LOCK (CMD 0x2B)`** + **`32 B + 2,0 ms`** + **`Go-Back-N`** + Dynamic PPR/Soft Limits được kiểm định bởi **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + **`8/8` LIVE HIL `COM8` `91,39 s`**, `0 failed, 0 skipped, 0 xfailed`).

![Hình 5.4: (a) Hội tụ 8 Worker Swarm Colab; (b) 75 kịch bản V6; (c) Thực đo silicon WCET STM32H723 (v501 → v518); (d) Kiểm chứng 20/20 câu 6D (RMSE, $\delta_Z$ và đỉnh J3 so với trần $T_R$)](hinh_anh/fig07_hoi_tu_da_gpu_colab_va_wcet_stm32.png)

Cụ thể trên Hình 5.4: tiểu hình **(a)** ghi nhận tiến trình hội tụ của cụm `8` Worker Đa GPU Swarm Colab (`V4 → V5 → V6`); **(b)** phân nhóm chi tiết `75` kịch bản Excel V6 (`64/64` bài thư pháp `< 0,46 mm`). Tiểu hình **(c)** tổng hợp thực đo silicon WCET trên STM32H723ZGT6 @ 550 MHz từ `v501` (`260/325 µs`) $\to$ `v502` (`83/128 µs`) $\to$ `v513` (`72,0/127,0 µs`) $\to$ `v514` (`62,0/59,0 µs`) $\to$ `v516` (`56,0/108,0 µs`) đến bản chốt **`v518`** (`44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream, `DMA1_Stream4 = 23,8 µs`, `70/70` SIL+UBSan, `8/8` LIVE HIL `COM8`). Tiểu hình **(d)** kiểm chứng tích hợp `lqr_enocder v518 Full Hybrid (0x77)` trên đủ `20/20` câu thư pháp 6D theo RMSE TCP, độ võng $\delta_Z$ RMS và đỉnh mô-men J3 so với trần $T_R = 54\text{ N·m}$.

> [!SUCCESS] Tổng kết xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`)
> Trên `STM32H723ZGT6 @ 550 MHz` (`42 °C`, `3,350 V`), bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers `0 B`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**) hoàn tất trọn bộ **`8/8` LIVE HIL `COM8` PASS (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK)**. Thực đo chip đạt `WCET 0x77` tĩnh **`44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**), `0x2A = 60 µs`, stream `5/5` pha `0x26` (`3.259` khung, `max_step_err = 0`) đạt **`56–57 µs`** và **`DMA1_Stream4 fill_max = 23,8 µs`** (`−87,5%` vs `v516`), cùng `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift). Pytest tổng đạt **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + `8/8` LIVE HIL, `0 failed, 0 skipped, 0 xfailed`); các kiểm định Bode, ISO 9283, Lyapunov 6-DOF và đối chiếu 20 câu trình bày tại Mục 5.8–5.9.

## 5.5. Phân tích độ nhạy trọng số Q/R theo quy tắc Bryson và độ bền vững dưới sai lệch tham số vật lý ($\pm 15\%$ khối lượng & $\pm 20\%$ ma sát)

### 5.5.1. Độ nhạy trọng số Q/R theo quy tắc Bryson và ranh giới cộng hưởng 2 khối lượng

Trong thiết kế LQI rời rạc (3.8), việc lựa chọn tỷ số giữa ma trận phạt trạng thái $Q_a$ và ma trận phạt năng lượng điều khiển $R$ quyết định trực tiếp sự đánh đổi Pareto giữa sai số bám quỹ đạo, băng thông vòng kín, biên ổn định tần số và tải trọng cơ khí đặt lên hộp số Harmonic Drive. Để định lượng chặt chẽ sự đánh đổi này, ta định nghĩa hệ số tỷ lệ trọng số Bryson $\alpha_{QR}$ với $Q_a(\alpha_{QR}) = \alpha_{QR}\,Q_{a,\text{Bryson}}$ và $R = 1$ (tương đương co giãn biên độ sai số mục tiêu $e_{\max} \propto \alpha_{QR}^{-1/2}$):

$$J_{\text{Bryson}}(\alpha_{QR}) = \sum_{k=0}^{\infty}\left(\alpha_{QR}\,x_a[k]^T Q_{a,\text{Bryson}}\,x_a[k] + u[k]^T u[k]\right), \qquad \delta_{\text{rob}} = \frac{\text{RMSE}_{\text{worst}} - \text{RMSE}_{\text{nom}}}{\text{RMSE}_{\text{nom}}}\times 100\% \tag{5.1}$$

Script `phan_tich_lqr_datn.py` giải chính xác phương trình DARE-LQI cho cả 6 khớp tại 9 mốc phân bố logarit $\alpha_{QR} \in \{0{,}10,\; 0{,}25,\; 0{,}50,\; 1{,}00,\; 2{,}00,\; 4{,}00,\; 8{,}00,\; 16{,}00,\; 32{,}00\}$ và đánh giá biên Bode với trễ vòng số $T_d = 1{,}2\text{ ms}$. Song song đó, hệ chạy mô phỏng phi tuyến trên **lõi 2 khối lượng thống nhất** (Coupled Implicit-Exponential LuGre, `c_phantom = 0`, kẹp cứng $T_R$) dọc quỹ đạo thư pháp 6-DOF thực tế (sai số IK $\le 10^{-5}\text{ mm}$, $v_{\text{tip}} = 89{,}0\text{–}187{,}8\text{ mm/s}$, $q_2 \in [84{,}97°, 94{,}89°]$, rung cáp $10{,}36\text{ Hz}$ và xung nhiễu $[2{,}0;\; 7{,}5;\; 6{,}2;\; 1{,}3;\; 0{,}9;\; 0{,}08]\text{ N·m}$ tại $t \in [1{,}2,\; 1{,}7]\text{ s}$). Kết quả thực đo trình bày trong Bảng 5.7 và Hình 5.5a.

**Bảng 5.7: Phân tích độ nhạy trọng số Q/R theo quy tắc Bryson (DARE-LQI 1 kHz, trễ 1,2 ms) trên lõi 2 khối lượng 6-DOF thống nhất (kẹp trần $T_R$)**

| $\alpha_{QR}$ / $\max\rho$ | $\min\text{GM}$ (dB) / $\min\text{PM}$ (°) / $\max S_{\text{peak}}$ | $f_{\text{BW}}$ J2 / J3 (Hz) | RMSE TCP (mm) | Peak $\tau_{J3}$ (N·m / $\%\;T_R$) | Nhận định miền làm việc |
|---:|---:|---:|---:|---:|---|
| $0{,}10\times$ / $0{,}98648$ | $24{,}00$ / $58{,}50$ / $0{,}86$ | $13{,}4$ / $14{,}5$ | $0{,}9141$ | $21{,}75$ ($40{,}3\%$) | Quá mềm, bám chậm vượt $0{,}50\text{ mm}$ |
| $0{,}25\times$ / $0{,}98260$ | $22{,}07$ / $58{,}19$ / $1{,}07$ | $16{,}9$ / $18{,}2$ | $0{,}6895$ | $21{,}93$ ($40{,}6\%$) | Bền vững cao nhưng trễ nét góc |
| $0{,}50\times$ / $0{,}98061$ | $20{,}53$ / $57{,}92$ / $1{,}27$ | $20{,}3$ / $21{,}9$ | $0{,}5915$ | $22{,}18$ ($41{,}1\%$) | Cận dưới vùng tối ưu Bryson |
| **$1{,}00\times$ / $0{,}98034$** | **$18{,}95$ / $57{,}60$ / $1{,}52$** | **$24{,}8$ / $26{,}9$** | **$0{,}5273$** | **$22{,}50$ ($41{,}7\%$)** | **Điểm chuẩn Bryson (Cân bằng tối ưu)** |
| **$2{,}00\times$ / $0{,}98019$** | **$17{,}25$ / $57{,}07$ / $1{,}84$** | **$31{,}0$ / $33{,}7$** | **$0{,}4793$** | **$22{,}64$ ($41{,}9\%$)** | **Cận trên vùng tối ưu (an toàn HBS57)** |
| $4{,}00\times$ / $0{,}98011$ | $15{,}46$ / $56{,}24$ / $2{,}24$ | $39{,}8$ / $43{,}4$ | $0{,}4651$ | $24{,}59$ ($45{,}5\%$) | Tiệm cận giới hạn tách $50\text{ Hz}$ HBS57 |
| $8{,}00\times$ / $0{,}98006$ | $13{,}60$ / $54{,}86$ / $2{,}77$ | $52{,}7$ / $57{,}7$ | $0{,}4554$ | $25{,}15$ ($46{,}6\%$) | Vượt $50\text{ Hz}$, rủi ro *hunting* HBS57 |
| $16{,}00\times$ / $0{,}98004$ | $11{,}68$ / $52{,}64$ / $3{,}46$ | $73{,}0$ / $80{,}5$ | $0{,}4879$ | $28{,}96$ ($53{,}6\%$) | **Đảo chiều RMSE** do kích rung 2 khối lượng |
| $32{,}00\times$ / $0{,}98003$ | $9{,}79$ / $49{,}30$ / $4{,}37$ | $105{,}6$ / $116{,}9$ | $0{,}6190$ | **$54{,}00$ ($100{,}0\%$)** | **Chạm bão hòa cứng $T_R = 54\text{ N·m}$**, năng lượng tăng $17{,}2\times$! |

Bảng 5.7 chứng minh định lượng đường cong hình chữ U đặc trưng của thiết kế tối ưu toàn phương trên hệ cơ khí đàn hồi có trễ số:
- **Vùng quá mềm ($\alpha_{QR} \le 0{,}25\times$):** Mặc dù $\text{GM} > 22\text{ dB}$ và $\text{PM} > 58°$, băng thông J3 bị bó hẹp ở $14{,}5\text{–}18{,}2\text{ Hz}$ khiến sai số bám nét thư pháp tăng vọt lên $0{,}69\text{–}0{,}91\text{ mm}$.
- **Vùng tối ưu Bryson ($\alpha_{QR} \in [0{,}5\times, 2{,}0\times]$):** Giữ trọn nguyên lý tách băng thông (3.10) dưới $50\text{ Hz}$ của driver HBS57 ($f_{\text{BW,J3}} = 21{,}9\text{–}33{,}7\text{ Hz}$), dự trữ ổn định cực cao ($\text{GM} \ge 17{,}25\text{ dB}$, $\text{PM} \ge 57{,}07°$, $S_{\text{peak}} \le 1{,}84\text{ dB}$) và tải đỉnh J3 luôn ở dưới mức định mức liên tục $T_N = 24\text{ N·m}$ ($41{,}1\%\text{–}41{,}9\%\;T_R$).
- **Vùng khuếch đại quá mức ($\alpha_{QR} \ge 8\times\text{–}32\times$):** Khi cố ép sai số bằng cách tăng $Q/R$, băng thông vượt $57{,}7\text{–}116{,}9\text{ Hz}$, phá vỡ biên tách pha với vòng kín nội bộ HBS57 và kích thích trực tiếp mode cộng hưởng xoắn 2 khối lượng $f_{\text{res,3}} = 25{,}25\text{ Hz}$. Hệ quả là tại $\alpha_{QR} = 16\times$, RMSE bắt đầu **đảo chiều xấu đi** ($0{,}4554 \to 0{,}4879\text{ mm}$), và tại $\alpha_{QR} = 32\times$ mô-men J3 chạm bão hòa cứng trần datasheet **$T_R = 54{,}00\text{ N·m}$ ($100{,}0\%\;T_R$)** với năng lượng điều khiển vọt gấp $17{,}2\times$ ($2.693{,}9 \to 46.299{,}0\text{ N}^2\text{·m}^2\text{·s}$) và RMSE tụt xuống $0{,}6190\text{ mm}$ (trên mô hình không khóa $T_R$ trước đây từng vượt $110\text{ N·m} > T_M = 108\text{ N·m}$). Do đó, để giữ đồng thời độ chính xác, độ mượt mô-men và an toàn hộp số, bắt buộc kết hợp kiến trúc lai bù phi tuyến **Deep-LQR + DOB + PA7**.

### 5.5.2. Độ bền vững dưới sai lệch tham số vật lý ($\pm 15\%$ khối lượng & $\pm 20\%$ ma sát) và biên dự trữ mô-men 6 khớp

Trên robot thực tế, khối lượng khâu/tải đầu bút biến thiên theo lượng mực, loại bút lông, bộ gá hoặc dung sai chế tạo ($\Delta m = \pm 15\%$), đồng thời ma sát Coulomb – Stribeck và độ nhớt mỡ bôi trơn hộp số biến đổi mạnh theo nhiệt độ và thời gian chạy rà ($\Delta F_{\text{fric}} = \pm 20\%$). Ta thực hiện lưới kiểm định giai thừa đầy đủ **$3 \times 3 = 9$ tổ hợp** ($\Delta m \in \{-15\%, 0\%, +15\%\} \times \Delta F_{\text{fric}} \in \{-20\%, 0\%, +20\%\}$) trên cùng **lõi 2 khối lượng thống nhất** (Coupled Implicit-Exponential LuGre SSOT $\sigma_0/\sigma_1$, `c_phantom = 0`, rung cáp $10{,}36\text{ Hz}$ và xung nhiễu $[2{,}0;\; 7{,}5;\; 6{,}2;\; 1{,}3;\; 0{,}9;\; 0{,}08]\text{ N·m}$). Lưới kiểm định so sánh trực tiếp 5 luật điều khiển từ cơ bản đến hệ lai **Hybrid Deep-LQR + DOB + PA7** (kết hợp EI 5% Input Shaper [12] đồng bộ 6 trục, Biquad Notch DF2T đặt trên nhánh dẫn trước $v_{\text{ff}}$ để bảo toàn $100\%$ biên pha, DOB tăng cường và kẹp cứng $T_R$). Kết quả thực đo tổng hợp ở Bảng 5.8 và Hình 5.5b–c.

**Bảng 5.8: Độ bền vững sai lệch tham số vật lý ($\pm 15\%$ khối lượng tải/khâu $\times$ $\pm 20\%$ ma sát khớp, 9 tổ hợp) và biên dự trữ mô-men đỉnh 6 khớp theo giới hạn Datasheet $T_R$**

| Bộ điều khiển (Lõi 2 khối lượng 6-DOF) | RMSE Danh định / TB 9 TH (mm) | RMSE Xấu nhất (mm) / $\delta_{\text{rob}}$ | Đường viền 3D (mm) | Độ gợn $TV(\tau)$ (N·m/ms) | Biên mô-men xấu nhất `[J1..J6]` ($\%\;T_R$) |
|---|---:|---:|---:|---:|---|
| **PD thuần** *(ko bù $G$)* | $49{,}4678$ / $49{,}4800$ | $56{,}5773$ ($+14{,}4\%$) | $40{,}3345$ | $0{,}043$ | `[15,1; 28,7; 43,0; 11,3; 5,1; 16,9]%` |
| **PD + Bù trọng lực $G(q)$** | $4{,}6889$ / $5{,}1246$ | $6{,}3939$ ($+36{,}4\%$) | $4{,}1348$ | $0{,}330$ | `[15,4; 27,6; 44,5; 11,6; 6,5; 100,0]%` *(J6 bão hòa)* |
| **LQR chuẩn (DARE-LQI)** | **$0{,}5273$** / **$0{,}5434$** | $0{,}6143$ ($+16{,}5\%$) | $0{,}4926$ | $13{,}036$ | `[100,0; 30,0; 46,5; 11,9; 6,0; 13,1]%` *(J1 bão hòa)* |
| **Deep-LQR V6** *(5 tầng + DOB)* | $0{,}5638$ / $0{,}5760$ | **$0{,}6082$ (`+7,9%`)** | $0{,}4765$ | **$0{,}525$** | **`[23,8; 31,1; 47,1; 12,5; 6,5; 13,7]%`** |
| **Hybrid Deep-LQR + DOB + PA7 (`v502`–`v518`)** | $0{,}5593$ / $0{,}5709$ | $0{,}6664$ (`+19,2%`) | **$0{,}4672$** | **$0{,}872$** | **`[30,8; 28,2; 48,0; 11,8; 7,0; 13,9]%`** *(dư $\ge 52{,}0\%$)* |

Từ Bảng 5.8 và Hình 5.5b–c rút ra ba kết luận thực nghiệm chính:
- **Độ bền vững & độ mượt mô-men vượt trội trên lõi LuGre trung thực:** Dưới sai lệch đồng thời $\pm 15\%$ khối lượng và $\pm 20\%$ ma sát với ma sát LuGre cứng SSOT ($\sigma_0/\sigma_1$, `c_phantom = 0`), `PD + G(q)` suy giảm **`+36,4%`** (J6 bão hòa $100\%\;T_R$); `LQR chuẩn` tuy có RMSE danh định $0{,}5273\text{ mm}$ nhưng suy giảm tới **`+16,5%`**, vọt độ gợn $TV(\tau)$ lên **$13{,}036\text{ N·m/ms}$** và làm **J1 chạm bão hòa $100\%\;T_R$**. Ngược lại, **Deep-LQR V6** (`+7,9%`, xấu nhất **$0{,}6082\text{ mm}$**, $TV = 0{,}525\text{ N·m/ms}$) và **Hybrid Deep-LQR + DOB + PA7** (**đường viền 3D nhỏ nhất bảng $0{,}4672\text{ mm}$**, danh định/TB $0{,}5593/0{,}5709\text{ mm}$, $TV = 0{,}872\text{ N·m/ms}$ — **mượt hơn `14,9×` LQR chuẩn và `21,1×` SMC**) duy trì `0/6` khớp bão hòa.
- **Vị trí đặt Biquad Notch:** Đặt nhiều khâu Notch dải rộng ($Q = 4{,}5$) trực tiếp vào nhánh hồi tiếp vi phân vùng $16{,}6\text{–}25{,}79\text{ Hz}$ làm suy giảm biên pha vòng kín; đặt **EI 5% Input Shaper** trên quỹ đạo lệnh kết hợp **Biquad Notch DF2T** trên nhánh dẫn trước $v_{\text{ff}}$ bảo toàn $100\%$ dự trữ pha, kéo đường viền 3D về $0{,}4672\text{ mm}$ và giữ J1 xa ngưỡng bão hòa ($30{,}8\%$ vs $100\%\;T_R$ ở LQR).
- **Biên dự trữ mô-men 6 khớp (Hình 5.5c):** Ở góc tải xấu nhất (`+15%` khối lượng + xung nhiễu $7{,}5/6{,}2\text{ N·m}$), cả 6 khớp của hệ lai đều nằm sâu dưới ngưỡng $T_R$: nặng nhất là **J3 ở $25{,}94\text{ N·m} = 48{,}0\%\;T_R$** (dư $52{,}0\%$), J1 **$30{,}8\%$**, J2 **$28{,}2\%$**, và J4–J6 **$7{,}0\%\text{–}13{,}9\%\;T_R$**.

## 5.6. Đối chiếu học thuật định lượng 6 kiến trúc điều khiển theo 7 tiêu chí chuẩn

Để định vị bộ điều khiển trong lý thuyết điều khiển robot hiện đại (đối chiếu `LQR/1..4` và `DK quỹ đạo/1..5` [16]), `phan_tich_lqr_datn.py` kiểm định đồng thời trên cùng lõi 6-DOF 2 khối lượng ($17{,}9933\text{ kg}$, Coupled Implicit-Exponential LuGre, sai lệch $\pm 15\%$ khối lượng & $\pm 20\%$ ma sát) **6 họ kiến trúc điều khiển** cùng biến thể thực chiến `v502`–`v518`:
- **(1) LQR/LQI cổ điển (DARE)** và **(2) Gain-Scheduled LQR (TVLQR 5 vùng quán tính)**;
- **(3) Deep-LQR V6 (5 tầng)** cùng hệ lai thực chiến **Hybrid Deep-LQR + DOB + PA7 (`v502`–`v518`)**;
- **(4) Computed Torque Control (CTC thuần, $\zeta=1$)**;
- **(5) Sliding Mode Control (SMC `sign` & ASMC lớp biên thích nghi tải [13])**;
- **(6) Model Predictive Control (Terminal-Cost Box-Constrained FPGM-QP [14], $N=8$ @ 500 Hz)**.

Bảng 5.9 tổng hợp kết quả theo **7 tiêu chí cốt lõi**, còn Hình 5.5 tổng hợp toàn bộ phân tích độ nhạy, bền vững tham số, biên mô-men 6 khớp và trực quan hóa điểm đa tiêu chí (thang 10) tại Hình 5.5d.

**Bảng 5.9: Đối chiếu học thuật định lượng 6 kiến trúc điều khiển (+ Hệ lai thực chiến `v502`–`v518`) theo 7 tiêu chí chuẩn trên nền tảng Robot 6-DOF STM32H723ZGT6**

| Kiến trúc điều khiển | (1) Chính xác bám & (2) Chịu bất định ($\delta_{\text{rob}}$) | (3) WCET STM32H723 & (4) Không/Có Encoder | (5) Độ mượt $TV(\tau)$ / Chattering | (6) Ràng buộc mô-men $T_R$ | (7) Bằng chứng ổn định Lyapunov / LMI |
|---|---|---|---|---|---|
| **1. LQR / LQI cổ điển (DARE)** | $0{,}5273$ / $0{,}6143\text{ mm}$; suy giảm $+16{,}5\%$, khâu $z$ triệt sai số tĩnh nhưng trễ khi tải đổi nhanh | Rất thấp: **8,25–12,0 µs** (ref `v186`: 8,25 µs, $<1{,}2\%$ CPU); bắt buộc có Encoder | Gắt khi dính LuGre: **$13{,}036\text{ N·m/ms}$** | Ngoại sinh: kẹp bão hòa + anti-windup (`J1=100%`, $J_3 = 46{,}5\%\;T_R$) | **Chặt tuyệt đối:** $V=x^T P x$ ($P>0$ DARE) + LMI $65\,536/65\,536$ đỉnh (`v186`) |
| **2. Gain-Scheduled LQR (TVLQR 5 vùng)** | $0{,}4902$ / $0{,}5700\text{ mm}$; suy giảm $+16{,}3\%$, thích nghi biến thiên $M_{ii}(q)$ theo tầm vươn | Thấp: **18,0–24,0 µs** (ref `LQR/1`: 23,8 µs @ 480 MHz); bắt buộc có Encoder nội suy $K(q)$ | Gắt khi chuyển vùng: **$13{,}342\text{ N·m/ms}$** | Ngoại sinh: kẹp cứng + Back-Calculation ($J_3 = 41{,}5\%\;T_R$) | **Chặt có điều kiện:** Hàm Lyapunov chung (LMI) hoặc tốc độ lập lịch chậm |
| **3. Deep-LQR V6 (5 tầng đã huấn luyện)** | $0{,}5638$ / $0{,}6082\text{ mm}$ (75 bài: $0{,}3859$; 64 thư pháp: $0{,}2777\text{ mm}$); rất bền (**$+7{,}9\%$**), DOB + MLP + bù xoắn J3 | Trung bình: **82–83 µs** Q15 `SMLALD` (`32,76 KB` DTCM); tối ưu có Enc (`KoEnc` chỉ bù vòng hở) | **Mượt nhất: $0{,}525\text{ N·m/ms}$** ($0$ chattering) | Kẹp Back-EMF; thực đo $J_3 = 47{,}1\%\;T_R$ (`0/6` bão hòa) | **Bán hình thức:** Ràng buộc Routh–Nyquist trên 102 tham số + BIBO $\tanh\cdot C_{\text{cap}}$ |
| **3b. Hybrid Deep-LQR + DOB + PA7 (`v502`–`v518` Full Hybrid)** | $0{,}5593$ / $0{,}6664\text{ mm}$ (đường viền **$0{,}4672$**; 20 câu `v509–v518`: **$0{,}2177$** / kiểm chuẩn vòng kín 20 câu **`0,2142 mm`**); bền vững: DOB + Parallel EKF + `Mode 1U` + `J1-D` + PA7 | **`v518` (`FLASHED_ON_STM32H723`, `COM8`):** **`44,0 µs` tĩnh (`max 45,0 µs`)** (`4,4%`); `0x2A`: `60 µs`; stream `5/5`: **`56–57 µs`** (`5,7%`); `DMA1_Stream4 = 23,8 µs`; `160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `5+1` Fault `0 B` | **Rất mượt: $0{,}872\text{ N·m/ms}$** (`14,9×` mượt hơn LQR; `21,1×` mượt hơn SMC; `PeakVib 0,3351 mm`; `J1-D` đạt `16/16` PeakVib PASS) | **Kẹp cứng Datasheet:** $T_R = [22{,}5;\; 128;\; 54;\; 30;\; 30;\; 0{,}85]$, $\tau_{\text{cap}}$ J5 $= 26{,}5\text{ N·m}$ (`J3 48,0%` lưới / `61,15%` 20 câu) | **Lyapunov ghép 6-DOF `768` tư thế (`18,56×`/`11,80×` `z=120`; `16,81×`/`9,86×` `Mode1U z=0`) + Bode `@ 33,3 Hz` $\cos\varphi > 0$ + `70/70` SIL+UBSan + `8/8` LIVE HIL `COM8` (`v518`)** |
| **4. Computed Torque Control (CTC thuần)** | $1{,}3833$ / $1{,}7729\text{ mm}$; **yếu nhất (`+28,2%`)** do thiếu tích phân/DOB nên lệch tĩnh lớn khi sai $\hat{M}, \hat{G}$ | Thấp: **15,0–22,0 µs** ($M_6/G_6$ 756 MACs hoặc RNEA ≈ 12 µs); bắt buộc có Encoder | Gắt khi mất khớp mô hình: **$12{,}620\text{ N·m/ms}$** | Không xử lý nội tại; bão hòa làm gãy tuyến tính hóa ($J_3 = 40{,}8\%\;T_R$) | **Điều kiện chặt:** Ổn định mũ chỉ khi biết chính xác $M(q), C(q,\dot{q}), G(q)$ |
| **5. Sliding Mode Control (SMC / ASMC)** | $0{,}8072$ / $1{,}0463\text{ mm}$ (ASMC $\phi=0{,}045$); suy giảm **`+29,6%`** với đàn hồi *unmatched* 2 khối lượng | Thấp–TB: **22,0–34,0 µs** (ref `LQR/1`); bắt buộc Encoder tốc độ cao, **bất khả thi** khi không encoder | **Chattering nặng: $18{,}400\text{ N·m/ms}$** (`sign` tới **$21{,}306\text{ N·m/ms}$**, hại flexspline J3!) | Kẹp ngoài dễ làm mất điều kiện tiếp cận mặt trượt ($J_3 = 46{,}0\%\;T_R$) | **Chặt toàn cục:** Lyapunov $V = 0{,}5\,s^T M s + \tilde{m}^2/(2\gamma)$, $\dot{V} \le 0$ (Slotine & Li [13]) |
| **6. Model Predictive Control (MPC FPGM-QP, $N=8$)** | $1{,}2670$ / $1{,}3201\text{ mm}$ (500 Hz, $P_f$ DARE); biến thiên thấp nhất (**`+4,2%`**) nhưng sai số tuyệt đối lớn do tần số lấy mẫu 500 Hz | **Cao nhất: 145–280 µs** (6 kênh @ 500 Hz) / **> 450 µs** (full $48\times 48$ @ 1 kHz); cần Encoder + EKF/DOB | Gắt do bước cập nhật 2 ms: **$11{,}222\text{ N·m/ms}$** | **Tối ưu nhất (Nội tại):** Ràng buộc cứng $-T_{R,i} \le \tau_i \le T_{R,i}$ trong QP (**$J_3 = 40{,}6\%\;T_R$**) | **Chặt giải tích:** Chi phí cuối $P_f$ từ DARE + tính khả thi đệ quy [14] |

![Hình 5.5: (a) Độ nhạy Q/R Bryson (DARE-LQI 1 kHz, $T_d = 1{,}2$ ms); (b) Bền vững ±15% tải & ±20% ma sát; (c) Biên mô-men % $T_R$ 6 khớp; (d) Radar đa tiêu chí 5 kiến trúc (thang 10)](hinh_anh/fig08_do_nhay_qr_va_ben_vung_tham_so_lqr.png)

> [!IMPORTANT] Lý giải điểm tối ưu Pareto của hệ lai Hybrid Deep-LQR + DOB + PA7 (`v502`–`v518`)
> Không có thuật toán đơn lẻ nào tối ưu cả 7 tiêu chí: LQR/TVLQR cổ điển phát $TV(\tau) = 13{,}04\text{–}13{,}34\text{ N·m/ms}$ và chạm bão hòa J1 trên lõi LuGre cứng, CTC thuần lệch $1{,}77\text{ mm}$ (`+28,2%`), SMC/ASMC [13] gây chattering $18{,}40\text{–}21{,}31\text{ N·m/ms}$ hại flexspline `CSF-17`, còn MPC [14] tốn 145–450+ µs ở $1\text{ kHz}$ và lệch $1{,}27\text{ mm}$ ở $500\text{ Hz}$. Hệ lai **Hybrid Deep-LQR + DOB + PA7 (`v518`)** đạt cân bằng Pareto tốt nhất: đường viền 3D nhỏ nhất bảng ($0{,}4672\text{ mm}$, `0/6` khớp bão hòa), mô-men mượt ($0{,}872\text{ N·m/ms}$, mượt hơn `14,9×` LQR & `21,1×` SMC) và `Mode 1U` + `J1-D` đạt `16/16` PeakVib PASS. Hệ đồng thời hoàn thiện chứng minh Lyapunov ghép 6-DOF `768` tư thế (`18,56×` `z=120`, `16,81×` `Mode1U z=0`), Bode `@ 33,3 Hz` $\cos\varphi > 0$ cả 3 trục, và thực đo trực tiếp trên silicon **`v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`)**: tĩnh `0x77` **`44,0/45,0 µs`**, `0x2A = 60 µs`, stream `5/5` pha **`56–57 µs`** và `DMA1_Stream4 fill_max = 23,8 µs`.

## 5.7. Đối chiếu học thuật với 4 bộ nghiên cứu chuẩn tham khảo (`LQR/1..4`)

Bảng 5.10 đối chiếu định lượng kiến trúc Deep LQR v6 và firmware `lqr_enocder` (`v509`–`v518`) với các nghiên cứu tham khảo chuẩn trong dự án.

**Bảng 5.10: Đối chiếu kiến trúc Deep LQR v6 & Firmware `lqr_enocder v518` Full Hybrid (`0x77`) với các nghiên cứu tham khảo chuẩn trong `tài liệu tham khảo/AI/bộ điều khiển/LQR` (nhóm 1, 2, 4)**

| Tiêu chí so sánh | Tham khảo 1 (`PBL6 v4.0`) | Tham khảo 2 (`6 khớp vận tốc`) | Tham khảo 4 (`v186-FINAL`) | **Deep LQR v6 + `lqr_enocder v518` Full Hybrid (`0x77`)** |
|---|---|---|---|---|
| Mô hình đối tượng | 6 trục độc lập + khớp mềm $54{,}6\text{ Hz}$ (điện áp PWM $24\text{ V}$) | 6 khâu vận tốc bậc nhất giả định ($T_s = 10\text{ ms}$) | 6 trục độc lập + cần Carbon CFRP $14{,}285\text{ Hz}$ | **Đầy đủ 29 STL MuJoCo v2 + 5 hộp số 2 khối lượng (Coupled Implicit-Exp LuGre) + Bút lông + Bouc–Wen** |
| Luật điều khiển chính | CTC + TVLQR 5 vùng + LQG/LTR + ESO + ST-SMC | DARE LQR / LQI rời rạc | DARE LQR + DOB + Notch CFRP ($-24{,}94\text{ dB}$) | **5 tầng: $M_6/G_6$ + Residual MLP 30-In (`4-Row SMLAD`) + DOB + Parallel EKF (`0,16`) + LuGre (`α=0,52`, `k_ep=20`) + Compliance + `Mode 1U` + `J1-D` + PA7** |
| Chứng minh ổn định hình thức | Riccati + Biquad Notch + Doyle–Stein LTR | Riccati residual $<10^{-15}$ + quét độ nhạy 600 điểm | **65.536/65.536 đỉnh đa diện LMI** ($\rho\le 0{,}977$) + 30k MC | **Lyapunov ghép 6-DOF `768` tư thế (`18,56×`/`11,80×` `z=120`; `16,81×`/`9,86×` `Mode1U z=0`) + Bode $\cos\varphi > 0$ + `70/70` SIL+UBSan + `8/8` LIVE HIL `COM8` (`v518`)** |
| Độ chính xác báo cáo | Theo góc khớp | $0{,}00063^\circ$ (nominal) / $0{,}032^\circ$ (tải) | $0{,}0706\text{ mm}$ (30k MC mô hình rút gọn) | **$0{,}3859\text{ mm}$ (75 bài V6) / $0{,}2777\text{ mm}$ (64 thư pháp) / $0{,}2177$ (kiểm chuẩn vòng kín 20 câu `0,2142 mm`, `−87,69%` vs `ko_encoder`) trên `20/20` câu** |
| Chi phí STM32H723 | ~18 µs (@168 MHz F407) | Chưa nhúng MCU | **8,25 µs** (`Q16.16`/F32, 160/160 HIL) | **`v518` (`FLASHED_ON_STM32H723`, `8/8` HIL `COM8`):** **`44,0 µs tĩnh (max 45,0 µs)`** tĩnh · `0x2A` `60 µs` · stream `5/5`: **`56–57 µs`** · DMA `23,8 µs`; `160.416 B`, `ITCM 46,88%`, `5+1` Fault `0 B` |
| Điểm cần kế thừa cho giai đoạn tiếp | **ESO bậc 3 + Đo FRF trực tiếp** | **Mô hình vận tốc bước đúng bản chất `STEP/DIR`** | **Kiểm định đa diện LMI giải tích** | **Đo FRF MEMS, kiểm định `NACK = 11` khi kéo `PC0` E-STOP HIGH & triển khai DARE-Velocity LQI + ESO bậc 3 trên khung robot có nguồn lực 45 VDC** |

## 5.8. Thiết kế và Triển khai Parallel EKF (`v507` $\to$ `v509`–`v518`), Bù ma sát LuGre/Stribeck mềm, Kiểm định ISO 9283 và Chứng minh Ổn định Lyapunov UUB

Mục này trình bày ba nâng cấp chuyên sâu đã hoàn thiện trên **`lqr_enocder v509`–`v518` Full Hybrid (`0x77`)** trên mô hình vật lý thật ($17{,}9933\text{ kg}$, DH `134/373/258 mm`, Encoder `4000 CPR`, $\tau_{\text{cap}} = [22{,}5, 128{,}0, 54{,}0, 30{,}0, 26{,}5, 0{,}85]\text{ N·m}$):
- Bộ lọc **Parallel EKF** `1 kHz` kết hợp bù ma sát **LuGre/Stribeck tách nhánh nhớt ngoài LPF** (`6` hằng số chốt `v509`);
- Kiểm định **ISO 9283:1998** (30 chu kỳ & Benchmark `20/20` câu thư pháp đã triệt tiêu bất đối xứng nhánh ma sát nhớt và quá độ khởi tạo bù võng tĩnh);
- **Chứng minh giải tích ổn định Lyapunov UUB** theo Chuyên khảo Toán học ĐHBK-ĐHĐN [20].

### 5.8.1. Bộ lọc vận tốc EKF 3 trạng thái $[q, \dot{q}, \hat{d}]^T$ (`1 kHz`) và Bù ma sát LuGre/Stribeck mềm $\tanh(v/v_\varepsilon)$

Khi đọc trực tiếp xung Encoder `4000 CPR` ở chu kỳ $T_s = 1\text{ ms}$ tại vùng tốc độ viết thấp ($0{,}5\text{–}5{,}0^\circ/\text{s}$, tương ứng tốc độ nhấn–móc đầu bút $3\text{–}35\text{ mm/s}$), phép vi phân số thô $\dot{q}_{\text{raw}}[k] = (q_{\text{meas}}[k] - q_{\text{meas}}[k-1])/T_s$ phóng đại lượng tử hóa góc $\Delta q_i = 2\pi/(4000 N_i)$ lên $1000\times$ (gây nhiễu vận tốc RMS tới $0{,}56\text{–}0{,}60^\circ/\text{s}$ ngay cả ở J3 $1:100$ và lên tới $57{,}24^\circ/\text{s}$ ở J6 $1:1$), còn bộ lọc thông thấp LPF bậc 1 ($f_c = 25\text{ Hz}$) tuy giảm được nhiễu nhưng gây trễ pha $1\text{–}2\text{ ms}$ và méo biên độ khi tốc độ tăng.

Ta thiết kế **Bộ lọc EKF 3 trạng thái dựa trên mô hình** (*Model-Based EKF*) cho từng khớp $i \in \{1,\dots,6\}$ với véc-tơ trạng thái $x_i[k] = [q_i[k],\; \dot{q}_i[k],\; \hat{d}_{a,i}[k]]^T$ ($\hat{d}_{a,i}$ là gia tốc nhiễu gộp) sử dụng đầu vào dự báo gia tốc mô hình $u_{a,i}[k-1] = (\tau_{\text{cmd},i} - \hat{G}_i - \hat{\tau}_{\text{fric},i} - b_{v,i}\dot{q}_i - \tau_{\text{nn},i} - \hat{d}_{\text{dob},i})/M_{ii}$ để bảo toàn **Nguyên lý tách LQG** (Định lý 3.3 trong Chuyên khảo DUT [20], không làm suy giảm biên pha vòng kín):

$$x_i[k|k-1] = F x_i[k-1|k-1] + B_u u_{a,i}[k-1], \qquad F = \begin{bmatrix} 1 & T_s & \frac{1}{2}T_s^2 \\ 0 & 1 & T_s \\ 0 & 0 & \lambda_d \end{bmatrix}, \qquad B_u = \begin{bmatrix} \frac{1}{2}T_s^2 \\ T_s \\ 0 \end{bmatrix} \tag{5.2}$$

Giải phương trình Riccati đối ngẫu rời rạc $\text{DARE}(F^T, H^T, Q_i, R_i)$ với $H = [1, 0, 0]$ và phương sai nhiễu đo Encoder thực $R_i = \Delta q_i^2/12 + (0{,}35\Delta q_i)^2$ theo **quy trình 2 bước chuẩn SSOT**, kiểm chứng **Joseph Form** $P_{k|k} = (I - K_i H)P_{k|k-1}(I - K_i H)^T + K_i R_i K_i^T > 0$ đạt $\|P - P^T\|_F \le 1{,}96 \times 10^{-17}$ và $\lambda_{\min}(P) > 0$. Ở **Bước 1 (thiết kế DARE tại $\lambda_d = 0{,}995$)** với $q_{\text{da}} = [0{,}055;\; 0{,}028;\; 0{,}024;\; 0{,}065;\; 0{,}080;\; 0{,}350]$, độ lợi Kalman dừng nền $K_{\text{KF},i} = [\alpha_{\text{ekf},i},\; \beta_{\text{ekf},i}/T_s,\; \gamma_{\text{base},i}/T_s^2]^T$ **khớp `0,000000` (`max|Δγ| = 3,80 × 10⁻⁸`) với toàn bộ bảng C `LQR_V505_EKF_*`** ($\rho_{\text{design}} \in [0{,}9266,\; 0{,}9612]$). Ở **Bước 2 (thực thi runtime `v509`–`v518`)** trong `lqr_enc_vib.c :: lqr_step_dyn_model_itcm()`, bộ lọc chạy song song cùng bộ quan sát $\alpha$-$\beta$ với đầu vào $u_{a,i} = \ddot{q}_{\text{ref},i}$, hạ hệ số quên sang **`λ_d = 0,940`** và co độ lợi **`γ_eff,i = 0,60·γ_base,i`** (tính sẵn 1 lần trong DTCM, $0$ FLOP đường nóng). Nhờ đó bán kính phổ giữ chặt **$\rho_{\text{obs}} \in [0{,}9009,\; 0{,}9454] \le 0{,}9454 < 1$**, đồng thời pha trộn $\dot{q}_{\text{damp},i} = 0{,}84\,\dot{q}_{\text{AB},i} + 0{,}16\,\hat{\omega}_{\text{EKF},i}$ (`LQR_V507_EKF_EV_BLEND = 0,16`) cấp chung cho bộ lọc gia tốc, DOB, $e_v$ và kẹp Back-EMF.

Song song đó, để triệt tiêu dính–trượt (*stick-slip*) qua $v = 0$ mà không gây chattering hay mất ổn định số ở khớp quán tính siêu nhỏ J6, lõi mô phỏng hợp nhất `phan_tich_lqr_datn.py` sử dụng sơ đồ **Coupled Implicit-Exponential LuGre [18] + Schur 2-Mass** (*Unconditionally L-Stable*, đồng bộ SSOT $\sigma_0 = [1600, 4200, 3600, 950, 720, 120]\text{ N·m/rad}$, $\sigma_1 = [14, 38, 29, 4{,}2, 2{,}5, 0{,}08]\text{ N·m·s/rad}$, xóa hoàn toàn cản giả vùng chết backlash `c_phantom = 0`). Kiểm toán ổn định số tại bước tích phân $\Delta t = 0{,}5\text{ ms}$ xác nhận **bán kính phổ cực đại $\rho_{\max} = 0{,}992231 < 1{,}0$** trên toàn 6 khớp — riêng khớp J6 được ổn định hóa từ $\rho_{\text{cũ}} = 1{,}1092 > 1$ (dao động Nyquist) xuống **$\rho_{\text{mới}} = 0{,}5283$** (**`0/199` lần lật dấu Nyquist**, $|v_{J6,\text{end}}| = 0{,}0\text{ rad/s}$), kiểm định thụ động 6-DOF cho năng lượng tắt đơn điệu chặt từ $1{,}392 \times 10^{-8}\text{ J} \to 9{,}64 \times 10^{-14}\text{ J}$ (**$\max(\Delta E) = -3{,}00 \times 10^{-17}\text{ J} \le 0$**), và sai khác Numba↔NumPy chỉ `9,15 × 10⁻²⁰ rad`. Phương trình đường bao Stribeck $g_i(v)$ và cập nhật lông chải bán giải tích $\hat{z}_i$ có dạng:

$$g_i(v_d) = \tau_{c,i} + (\tau_{s,i} - \tau_{c,i})\exp\left(-\left(\frac{v_d}{v_{s,i}}\right)^2\right), \qquad \hat{z}_i[k+1] = \frac{\hat{z}_i[k] + T_s v_d}{1 + T_s \frac{\sigma_{0,i}|v_d|}{g_i(v_d)}} \tag{5.3}$$

Trong firmware thời gian thực `lqr_enc_vib.c :: eval_fric_blended_f32(), lqr_step_dob_ctrl_itcm()` bản chốt **`v509`–`v518`** (`comp_gain = 1,0`), để triệt tiêu trễ pha ở thành phần nhớt tuyến tính và xóa bất đối xứng giữa Feedforward và DOB, bộ lọc LPF $\alpha_{\text{lpf}} = 0{,}52$ (`LQR_V505_LUGRE_LPF_ALPHA`) **chỉ áp dụng lên thành phần phi tuyến Coulomb–Stribeck**. Lớp biên mềm dùng $v_{\varepsilon,\text{eff},i} = 1{,}20\,v_{\varepsilon,i}$ cho J2–J6 (ngoại lệ trục đế **`J1-D`** áp dụng $1{,}60\,v_{\varepsilon,1}$, nâng độ dốc khe hở `40 → 800` và $k_{\text{bl},1} = 0{,}80$ chuyển lịch theo $s_v^2$), còn thành phần ma sát nhớt $b_{v,i}v_{\text{visc},i}$ **tách ngoài LPF**, rồi cộng tổng và kẹp cứng trong $\pm 0{,}25\,\tau_{\text{cap},i}$ (J5: $6{,}625\text{ N·m}$):

$$\hat{\tau}_{\text{coul},i}[k] = \operatorname{clip}\left((1 - \alpha_{\text{lpf}})\hat{\tau}_{\text{coul},i}[k-1] + \alpha_{\text{lpf}}\,g_i(v_{\text{eff},i})\tanh\left(\frac{v_{\text{eff},i}}{1{,}20\,v_{\varepsilon,i}}\right),\; \pm 0{,}25\,\tau_{\text{cap},i}\right) \tag{5.4a}$$

$$\hat{\tau}_{\text{fric},i}[k] = \operatorname{clip}\left(\hat{\tau}_{\text{coul},i}[k] + b_{v,i}v_{\text{visc},i},\; \pm 0{,}25\,\tau_{\text{cap},i}\right) \tag{5.4b}$$

Công thức (5.4a)–(5.4b) triển khai đối xứng $1:1$ giữa hai nhánh: (i) nhánh **Feedforward** dùng $v_{\text{eff},i} = \dot{q}_{\text{ref},i} + 20{,}0\,e_{p,i}$ (`LQR_V509_LUGRE_KEP = 20,0`) và thành phần nhớt tách ngoài $b_{v,i}\dot{q}_{\text{ref},i}$ ($v_{\text{visc},i} = \dot{q}_{\text{ref},i}$); (ii) nhánh **DOB** (`v508_tau_fric_dob_state`) dùng $v_{\text{eff},i} = v_{\text{visc},i} = v_{\text{dob},i} = \hat{\omega}_{\text{AB},i}$ (`st->dq_hat[i]`) và thành phần nhớt tách ngoài $b_{v,i}v_{\text{dob},i}$. Kết quả đo nhiễu tốc độ thấp $0{,}5\text{–}5{,}0^\circ/\text{s}$ và thử đảo chiều stick-slip trên J3 ($N_3 = 100$, $d_4 = 373\text{ mm}$, $v_{\text{peak}} = 3{,}5^\circ/\text{s}$) được tổng hợp tại Bảng 5.11, Hình 5.6b và Hình 5.6c.

**Bảng 5.11: Hiệu năng suy giảm nhiễu vận tốc Encoder 4000 CPR (dải tốc độ thấp $0{,}5\text{–}5{,}0^\circ/\text{s}$) và kiểm thử triệt tiêu Stick-Slip khi đảo chiều nét bút trên khớp J3 ($0{,}0009^\circ/\text{count}$)**

| Chế độ kiểm định / Tốc độ & Thuật toán | RMS nhiễu ($^\circ/\text{s}$) | Suy giảm nhiễu (dB) | Trễ pha (ms) / Đỉnh vọt đảo chiều (mm) | Rung $TV(\tau)$ (N·m/ms) | Đánh giá cải thiện định lượng |
|---|---:|---:|---:|---:|---|
| **J3 @ $0{,}5^\circ/\text{s}$** — Vi phân thô / LPF / **EKF** | $0{,}5967$ / $0{,}0648$ / **$0{,}0271$** | $0$ / $19{,}28$ / **$26{,}86$** | $0$ / $2{,}0$ / **$0{,}0$** ms | $1{,}690$ / $0{,}165$ / **$0{,}030$** | EKF vượt LPF **$+7{,}58\text{ dB}$**, giảm $TV$ **$98{,}26\%$** |
| **J3 @ $1{,}0^\circ/\text{s}$** — Vi phân thô / LPF / **EKF** | $0{,}5703$ / $0{,}0707$ / **$0{,}0327$** | $0$ / $18{,}13$ / **$24{,}83$** | $0$ / $1{,}0$ / **$0{,}0$** ms | $1{,}520$ / $0{,}144$ / **$0{,}029$** | EKF vượt LPF **$+6{,}70\text{ dB}$**, giảm $TV$ **$98{,}11\%$** |
| **J3 @ $2{,}0^\circ/\text{s}$** — Vi phân thô / LPF / **EKF** | $0{,}5641$ / $0{,}0945$ / **$0{,}0500$** | $0$ / $15{,}52$ / **$21{,}05$** | $0$ / $2{,}0$ / **$0{,}0$** ms | $1{,}517$ / $0{,}145$ / **$0{,}029$** | EKF vượt LPF **$+5{,}53\text{ dB}$**, giảm $TV$ **$98{,}10\%$** |
| **J3 @ $3{,}5^\circ/\text{s}$** — Vi phân thô / LPF / **EKF** | $0{,}5823$ / $0{,}1398$ / **$0{,}0778$** | $0$ / $12{,}39$ / **$17{,}48$** | $0$ / $2{,}0$ / **$0{,}0$** ms | $1{,}595$ / $0{,}154$ / **$0{,}029$** | EKF vượt LPF **$+5{,}09\text{ dB}$**, giảm $TV$ **$98{,}17\%$** |
| **J3 @ $5{,}0^\circ/\text{s}$** — Vi phân thô / LPF / **EKF** | $0{,}5809$ / $0{,}1898$ / **$0{,}1078$** | $0$ / $9{,}72$ / **$14{,}63$** | $0$ / $2{,}0$ / **$0{,}0$** ms | $1{,}614$ / $0{,}156$ / **$0{,}029$** | EKF vượt LPF **$+4{,}92\text{ dB}$**, giảm $TV$ **$98{,}18\%$** |
| **Toàn 6 khớp @ $2{,}0^\circ/\text{s}$** (`J1..J6` EKF) | $0{,}048\text{–}1{,}001$ | **$21{,}36\text{–}35{,}15$** | **$0{,}0$** ms | Giảm **$98{,}08\text{–}99{,}48\%$** | J6 ($0{,}09^\circ$) giảm từ $57{,}24 \to 1{,}001^\circ/\text{s}$ (**$35{,}15\text{ dB}$**) |
| **Đảo chiều Stick-Slip** — Không bù ma sát | — | — | $0{,}1426$ *(21,91 mdeg)* | $1{,}7306$ | Dính–trượt mạnh tại điểm đổi dấu $v=0$ |
| **Đảo chiều Stick-Slip** — Coulomb cứng `sign(v)` | — | — | $0{,}0991$ *(15,22 mdeg)* | $1{,}4831$ | Gây chattering mạnh dọc toàn chu kỳ |
| **Đảo chiều Stick-Slip** — Stribeck tĩnh `v504` | — | — | $0{,}0669$ *(10,27 mdeg)* | $0{,}1820$ | Đã giảm $53{,}1\%$ đỉnh, còn trễ pha vi trượt |
| **Đảo chiều Stick-Slip — LuGre mềm + Parallel EKF (`v505`–`v518`)** | — | — | **$0{,}0$** ms / **$0{,}0244$** *(3,75 mdeg)* | **$0{,}0496$** | **Giảm $-82{,}89\%$ vs Không bù, $-63{,}53\%$ vs `v504`, $-96{,}66\%$ chatter vs `sign(v)`!** |

Bảng 5.11 khẳng định hai ưu thế rõ rệt của cụm **EKF 2 bước ($\lambda_d = 0{,}995$ DARE $\to \lambda_d = 0{,}940 \times 0{,}60$ runtime) + Coupled Implicit-Exponential LuGre**: trên dải tốc độ thấp $0{,}5\text{–}5{,}0^\circ/\text{s}$, EKF duy trì suy giảm nhiễu **$14{,}63\text{–}26{,}86\text{ dB}$** (TB **$20{,}97\text{ dB}$** vs LPF $15{,}01\text{ dB}$, trễ pha $0\text{ ms}$, giảm **$98{,}16\%$** rung $TV(\tau)$); tại điểm đảo chiều, LuGre mềm khử **$82{,}89\%$** sai số stick-slip so với không bù (**$63{,}53\%$** vs `v504`), hạ đỉnh vọt về **$0{,}0244\text{ mm}$** (RMSE $9{,}5\text{ }\mu\text{m}$) và hạ chattering **$-96{,}66\%$** so với `sign(v)`.

> [!IMPORTANT] Đột phá ổn định Bode Parallel EKF (`v507` $\to$ `v509`–`v518`, `0x77`) `@ 33,3 Hz`
> Direct 3-state EKF nối tiếp (`v505/v506`) gây trễ pha J3 tại `33,3 Hz` tới **`−99,02°`** ($\cos = -0{,}157 < 0$, giảm chấn âm). Chuyển sang Parallel EKF ở `v507` (`ev_blend = 0,25`) phục hồi pha J3 về **`−48,9°`** ($\cos = +0{,}657$). Tinh chỉnh 6 hằng số chốt (`v509`–`v518`: `ev_blend = 0,16`, `λ_d = 0,940`, `γ_scale = 0,60`, `α_lpf = 0,52`, `veps_scale = 1,20`, `k_ep = 20,0`) nâng biên pha `@ 33,3 Hz` đạt **giảm chấn dương cả 3 trục**: **$\cos\varphi$: `J1 = +0,9210`, `J2 = +0,5975`, `J3 = +0,8192`**. Kết hợp `Mode 1U` và **`J1-D`** (`0,80/1,60`), bản chốt **`v518`** đạt `ρ_9 = 0,92433 < 0,95`, **`16/16` PeakVib PASS**, `SIL-17` Parity **`0,00210 N·m`** (`0,002102 N·m` tại J2), **`70/70` SIL+UBSan** và **`8/8` LIVE HIL `COM8` PASS** (Bảng 5.6 & 5.17).

### 5.8.2. Đánh giá theo tiêu chuẩn công nghiệp ISO 9283:1998 (30 chu kỳ lặp lại — tách 2 đường chuẩn Track A & Track B)

Để kiểm định khách quan năng lực bám quỹ đạo và độ lặp lại theo tiêu chuẩn quốc tế **ISO 9283:1998** [17] đồng thời minh bạch hoàn toàn sự khác biệt giữa luật chạy trên vi điều khiển thật và cận đối chiếu lý thuyết, `phan_tich_lqr_datn.py` tách rõ **2 đường chuẩn (2 Tracks)**:
- **Track A (`STM32_Actual` — `Deep-LQR V6`, `Hybrid v504`, `Hybrid v509–v518 STM32 0x77`):** Sử dụng chính xác bảng độ lợi `kp/kd/ki` + Parallel EKF + Soft-Stribeck LPF + Gravity Compliance (đồng nhất độ cứng $1/K_{s,\text{nom}}$ trên plant 2-mass S2, gỡ bù trùng lặp `c_tors/c_bl`, EI 5% Singer–Seering $1:1$ Mode 1) thực thi $1:1$ trên chip STM32H723ZGT6.
- **Track B (`Academic_DARE_Ref` — `LQR-DARE (LQI)` và `LQR-DARE Ref (+PA7+EKF+LuGre)`):** Cận đối chiếu học thuật độ lợi cao DARE-LQI.

Khối lập phương kiểm định đặt hoàn toàn trong vùng viết thư pháp thực tế $x \in [220, 480]\text{ mm}$, $y \in [-220, 220]\text{ mm}$ bằng bảng DH hiệu chuẩn (`d1 = 134, a2 = 330, d4 = 373, d6 = 258 mm`, $q_2 \in [81{,}59^\circ, 115{,}42^\circ] \subset [30^\circ, 130^\circ]$, sai số giải IK $\le 9{,}93 \times 10^{-7}\text{ mm}$). Quỹ đạo gồm đường chéo không gian ISO 9283 $P_2(270, -90, 210) \to P_1(360, 0, 150) \to P_3(450, 90, 90)$ dài $281{,}42\text{ mm}$ (40 mặt phẳng đo cắt ngang tuyến), nối tiếp nét gập vuông góc $90^\circ$ $P_3 \to P_4(450, -90, 90) \to P_6(330, -90, 90)$ ($v_{\text{corner}} = 216{,}27\text{ mm/s}$, đỉnh $329{,}69\text{ mm/s}$) và pha hội tụ tĩnh tại $P_6$. Toàn bộ **6 bộ điều khiển** được chạy song song trên chính xác cùng **30 chu kỳ lặp lại** với nhiễu tải ngẫu nhiên $\pm 10\%$ (`mass_scale` $\in [0{,}90, 1{,}10]$), biến thiên ma sát LuGre $\pm 8\%$, rung cáp $10{,}36\text{ Hz}$ pha ngẫu nhiên, lực tiếp xúc bút $\pm 0{,}35\text{ N}$ và lượng tử hóa **Encoder `4000 CPR`** (`J3 = 0,0009°`) kèm jitter $\pm 0{,}35\text{ count}$. Năm chỉ tiêu ISO 9283:1998 tính theo công thức chuẩn:

$$AT_p = \max_{i=1\dots m} \|\bar{p}_i - p_{ci}\|_2, \qquad RT_p = \max_{i=1\dots m}\left(\bar{l}_i + 3 S_{li}\right), \qquad RP_l = \bar{l}_{\text{end}} + 3 S_{l,\text{end}} \tag{5.5}$$

trong đó $p_{ci}$ là điểm lệnh và $\bar{p}_i$ là tâm trung bình của 30 giao điểm trên mặt cắt thứ $i$, $l_{ij} = \|p_{ij} - \bar{p}_i\|_2$ với trung bình $\bar{l}_i$ và độ lệch chuẩn $S_{li}$ (tương tự $\bar{l}_{\text{end}}, S_{l,\text{end}}$ tại đích $P_6$), $CO$ là độ vọt lố cực đại tại góc $90^\circ$ ($P_4$), và $ST$ là thời gian xác lập vào dải $\pm 0{,}25\text{ mm}$ tại $P_6$ (Bảng 5.12 và Hình 5.6a).

**Bảng 5.12: Kết quả kiểm định chuẩn công nghiệp ISO 9283:1998 tách rõ Track A (`STM32 Actual`) vs Track B (`Academic DARE Ref`) trên 30 chu kỳ lặp lại (`Encoder 4000 CPR`, tải $\pm 10\%$, DH thật `134/373/258 mm`)**

| Đường chuẩn & Bộ điều khiển (Lõi 2 khối lượng + LuGre) | Path $AT$ / $RT$ (mm) | Cornering $CO$ (mm) | Pose $RP$ / $AP$ (mm) | Settling $ST$ (ms) | $TV(\tau)$ (N·m/ms) / J3 ($\%\;T_R$) |
|---|---:|---:|---:|---:|---:|
| **Baseline — `PD + G(q)`** | $1{,}7135$ / $2{,}8564$ | $4{,}2097$ | $2{,}0618$ / $0{,}6584$ | $423{,}0$ | $0{,}135$ / $36{,}6\%$ |
| **Track B — `LQR-DARE (LQI)`** *(học thuật)* | **$0{,}2400$** / **$0{,}3859$** | $1{,}7545$ | $0{,}2255$ / $0{,}1518$ | $76{,}5$ | $12{,}270$ / $41{,}5\%$ |
| **Track B — `LQR_DARE_REF`** *(+PA7+EKF+LuGre)* | **$0{,}3283$** / $0{,}4084$ | **$0{,}7479$** | $0{,}2887$ / **$0{,}1265$** | $336{,}1$ | **$36{,}544$** / $51{,}7\%$ |
| **Track A — `Deep-LQR V6`** *(5 tầng gốc)* | $0{,}4935$ / $0{,}4723$ | $1{,}3387$ | $0{,}1869$ / $0{,}1453$ | **$0{,}0$** | $0{,}430$ / $41{,}7\%$ |
| **Track A — `Hybrid v504`** *(Deep+DOB+PA7)* | $0{,}5092$ / $0{,}5557$ | **$0{,}9403$** | **$0{,}1286$** / $0{,}1266$ | **$0{,}0$** | $0{,}722$ / $40{,}5\%$ |
| **Track A — `HYBRID_V509_STM32` (`v518`, `0x77`)** | **$0{,}3289$** / **$0{,}4744$** | **$0{,}9898$** | **$0{,}1976$** / $0{,}1895$ | **$0{,}0$** | **$0{,}275$** / **$39{,}0\%$** |

Phân tích Bảng 5.12 và Bảng 5.13 rút ra ba điểm chính:
- **So sánh minh bạch Track A (`HYBRID_V509_STM32`, `v518`) vs Track B (`LQR_DARE_REF`):** Trên Track B, độ lợi cao DARE giúp hạ `AT` xuống $0{,}3283\text{ mm}$ và `CO` xuống $0{,}7479\text{ mm}$, nhưng phải trả giá đắt bằng độ gợn mô-men $TV(\tau) = 36{,}544\text{ N·m/ms}$ (gắt gấp **`132,8×`** Track A), kéo thời gian xác lập lên **`ST = 336,1 ms`**, `RP = 0,2887 mm` và tải đỉnh J3 lên `51,7% T_R`. Ngược lại, **Track A `HYBRID_V509_STM32` (`v518`)** chạy $1:1$ trên chip thật đạt đồng thời cả **`AT = 0,3289 mm < 0,50 mm`** (giảm **`−35,4%`** so với `v504` $0{,}5092\text{ mm}$ và **`5,21×`** tốt hơn `PD + G`), **`RT = 0,4744 mm < 0,50 mm`**, độ vọt góc **`CO = 0,9898 mm < 1,00 mm`** (`4,25×` tốt hơn `PD + G`), độ lặp lại tư thế **`RP = 0,1976 mm`**, xác lập tức thời **`ST = 0,0 ms`**, độ mượt mô-men tốt nhất nhóm có vòng kín (**$0{,}275\text{ N·m/ms}$**) và tải đỉnh J3 thấp nhất nhóm LQR (**`39,0% T_R`** [`39,05%`])!
- **Khắc phục trọn vẹn quá độ khởi tạo bù võng tĩnh, bất đối xứng nhánh ma sát nhớt và đồng bộ tham số hợp nhất từ `v507` sang `v509`–`v518` trên Benchmark `20/20` câu (Bảng 5.13):** Mốc trung gian `v507` (`α_lpf = 0,125`, `ev_blend = 0,25`) tuy hạ `Mean RMSE` xuống `0,2564 mm` nhưng còn quá độ khởi tạo bù võng tĩnh lúc khởi động lạnh và bất đối xứng nhánh ma sát nhớt LPF LuGre giữa FF và DOB, khiến `AT = 1,2849 mm` và `PeakVib = 0,6788 mm` (`+106,32%` vs `v504`). Bản chốt **`v509`–`v518` (`0x77`)** với `pre-seed compliance`, `tau_prev = G(q_init)`, cân bằng tĩnh `250 ms` warm-start và LPF tách nhánh nhớt đối xứng (5.4a)–(5.4b) đã đảo chiều hoàn toàn: thắng `v504` trên mọi chỉ số (`RMSE −84,07% / 6,28×`, `AT −62,17%`, `CO −69,14%`, `δ_Z RMS −93,41%`, `PeakVib −0,68% Mean / −2,53% Max`, `20/20 TR_safe = True`) và **thắng `0x17` đủ `6/6` chỉ số** cả khi sạch lẫn dưới nhiễu encoder `σ = 1,5 cnt` (`5` câu × `3` seeds: `0x77` đạt `RMSE 0,2216 mm`, `PeakVib 0,3242 mm` vs `0x17` `0,2292 / 0,3275 mm`), đồng thời nâng cấp **`J1-D`** (`0,80/1,60`) đạt **`16/16` strict per-case PeakVib PASS**.

**Bảng 5.13: Tổng hợp đủ 6 chỉ số Benchmark 20/20 câu thư pháp ISO 9283 trên `v509`–`v518` (đã khử bất đối xứng nhánh ma sát nhớt & quá độ khởi tạo bù võng tĩnh, cân bằng tĩnh `250 ms` warm-start; `Mean / Max` mm)**

| Bộ điều khiển (`20/20` câu ISO 9283) | RMSE Mean / Max (mm) | $AT$ / $CO$ Mean (Max) (mm) | $\delta_Z$ RMS / Max (mm) | `PeakVib` Mean / Max (mm) | Max $\tau_{J3}$ (N·m / $\%\;T_R$) · $T_R$ |
|---|---:|---:|---:|---:|---:|
| **1. `PD`** *(đối chứng cơ sở)* | $30{,}4457$ / $33{,}9285$ | $33{,}1444$ ($36{,}0551$) / $32{,}7795$ ($35{,}7667$) | $22{,}1879$ / $26{,}1105$ *(RMS Max)* | $7{,}5359$ / $8{,}6120$ | $19{,}76$ ($36{,}59\%$) · `20/20` PASS |
| **2. `LQR_Linear`** *(DARE tuyến tính)* | $2{,}3213$ / $2{,}8586$ | $3{,}5713$ ($4{,}4725$) / $3{,}3084$ ($4{,}3757$) | $1{,}0703$ / $1{,}2321$ *(RMS Max)* | $0{,}8770$ / $1{,}8743$ | $54{,}00$ ($100{,}0\%$) · `20/20` PASS |
| **3. `DeepLQR_Enc`** *(5 tầng không PA7)* | $1{,}5328$ / $1{,}6234$ | $1{,}7893$ ($2{,}0787$) / $1{,}7040$ ($1{,}9586$) | $1{,}0667$ / $1{,}1762$ *(RMS Max)* | $0{,}4596$ / $1{,}2189$ | $54{,}00$ ($100{,}0\%$) · `20/20` PASS |
| **4. `v504 PA7` (`0x07`)** | $1{,}3666$ / $1{,}4518$ | $1{,}6108$ ($1{,}8232$) / $1{,}5592$ ($1{,}8232$) | $0{,}8799$ ($0{,}9865$) / $1{,}0258$ ($1{,}1217$) | $0{,}3374$ / $0{,}4223$ | $32{,}91$ ($60{,}93\%$; `J1≤81,7%`) · `20/20` |
| **5. `v509 (+Comp, 0x17)`** | $0{,}2185$ / $0{,}2663$ | $0{,}6227$ ($0{,}8021$) / $0{,}4834$ ($0{,}8011$) | $0{,}0583$ ($0{,}0760$) / $0{,}1296$ ($0{,}1996$) | $0{,}3384$ / $0{,}4229$ | $33{,}23\text{ N·m}$ · `20/20` PASS |
| **6. `v509–v518 Full Hybrid` (`0x77`)** | **$0{,}2177$** / $0{,}2665$ *($-84{,}07\%$)* | **$0{,}6094$** ($0{,}7972$, $-62{,}17\%$) / **$0{,}4811$** ($0{,}7972$, $-69{,}14\%$) | **$0{,}0580$** ($0{,}0761$, $-93{,}41\%$) / **$0{,}1247$** ($0{,}2047$, $-87{,}85\%$) | **$0{,}3351$ / $0{,}4116$** *($-0{,}68\%$ / $-2{,}53\%$; thắng `6/6`)* | **$33{,}02$ ($61{,}15\%$; `J1≤80,6%`)** · **`20/20` PASS** |

### 5.8.3. Chứng minh Ổn định Lyapunov UUB ghép nối 6-DOF trên `768` tư thế (`256 × ±15% M`) dưới bão hòa $T_R$ và $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m} > 1{,}84\text{ mN·m}$ Q15

Để lấp đầy hoàn toàn khoảng trống chứng minh ổn định giải tích (không tách rời 6 trục độc lập và loại bỏ kẹp sàn nhân tạo `0,30·T_R`), ta phát biểu và kiểm định định lý ổn định bị chặn đều tối hậu **Coupled 6-DOF Mechanical Lyapunov UUB** theo chuẩn Chuyên khảo Toán học 35 Định lý Lyapunov ĐHBK–ĐHĐN [20] và Định lý 4.18 của Khalil [19]. Chứng minh xét toàn bộ ma trận quán tính ghép nối $M(q) \in \mathbb{R}^{6\times 6}$ với tỷ số ghép chéo cực đại $\max |M_{23}/M_{33}| = 50{,}71\%$ tại mặt phẳng tham chiếu $z = 120\text{ mm}$, đồng thời kiểm định bổ sung trực tiếp trên mặt giấy thật $z = 0\text{ mm}$ ở chế độ **`STM32_v518_Mode1U_z0`** ($\max |M_{23}/M_{33}| = 43{,}55\%$, $\|J_v\|_{\max} = 714{,}09\text{ mm/rad}$).

> [!IMPORTANT] Định lý 5.1 (Ổn định bị chặn đều tối hậu — Coupled 6-DOF Lyapunov UUB trên 768 tư thế và Bất biến tiến không bão hòa của Hệ lai `STM32 v518`)
> Xét hệ kín cánh tay robot 6-DOF ghép nối đầy đủ ($17{,}9933\text{ kg}$, DH thật `134/373/258 mm`, ma trận quán tính $M(q)$ có liên kết chéo $\max |M_{23}/M_{33}| = 50{,}71\%$) hoạt động trên **`768` ma trận quán tính** ($256$ điểm lưới vùng viết $W \times \{-15\%, 0\%, +15\%\}\,M$) dưới luật điều khiển **`STM32 v518 ACTUAL`** (`0x77`). Hệ chịu đồng thời: (i) bão hòa phần cứng $\tau_{\text{cap}} = [22{,}5;\; 128{,}0;\; 54{,}0;\; 30{,}0;\; 26{,}5;\; 0{,}85]\text{ N·m}$ (**`0` kẹp sàn nhân tạo `0,30·T_R`**); (ii) sai số mạng Residual MLP Q15 bị chặn $\|\varepsilon_{\text{NN}}\|_\infty \le 2{,}5\text{ mN·m/khớp}$ ($\|\varepsilon_{\text{NN}}\|_2 = 6{,}124\text{ mN·m}$, cao hơn `+35,87%` thực đo Q15 `1,84 mN·m`); và (iii) sai số dư ma sát LuGre mức `5%`/`10%` kèm băng thông DOB $L_{\text{dob}} = [67{,}21;\; 47{,}90;\; 26{,}59;\; 47{,}89;\; 43{,}85;\; 32{,}83]\text{ rad/s}$. Với hệ số Young $\theta_1 = 0{,}30,\; \theta_2 = 0{,}25$ ($\theta_1 + \theta_2 = 0{,}55 < 1$), mọi quỹ đạo khởi tạo trong $\Omega_{\text{sat}} = \{V \le c_{\text{sat,min}}\}$ đều **không bao giờ chạm bão hòa $T_R$** và hội tụ mũ vào $V_{\text{UUB}}$. Biên an toàn đạt **$c_{\text{sat}}/V_{\text{UUB}} = 18{,}56\times$** (`5%`) / **$11{,}80\times$** (`10%`) tại $z = 120\text{ mm}$ ($\alpha_{\text{sys}} = 2{,}177\text{ s}^{-1}$) và **$16{,}81\times$** (`5%`) / **$9{,}86\times$** (`10%`) cho **`Mode1U` mặt giấy $z = 0\text{ mm}$** ($\alpha_{\text{sys}} = 2{,}008\text{ s}^{-1}$, $\tau_{\text{decay}} = 498{,}0\text{ ms}$).

**Chứng minh giải tích:**
**Bước 1 — Xây dựng Hàm ứng viên Lyapunov cơ học ghép nối 6-DOF (đơn vị cơ năng Joule):** Xét véc-tơ sai số ghép nối $\xi = [e_q^T,\; \dot{e}_q^T,\; \tilde{d}^T]^T \in \mathbb{R}^{18}$ với sai số vị trí $e_q \in \mathbb{R}^6$, sai số vận tốc $\dot{e}_q \in \mathbb{R}^6$, ma trận quán tính đầy đủ $M(q) = M^T(q) > 0$, ma trận độ cứng vòng kín $K_p > 0$, ma trận ghép chéo $P_\varepsilon = \operatorname{diag}(\lambda_{\varepsilon,i})$ nhỏ đủ để $P(q) > 0$ trên cả `768` tư thế, và sai số quan sát nhiễu $\tilde{d} = d - \hat{d} \in \mathbb{R}^6$ thỏa $\dot{\tilde{d}} = -L_{\text{dob}}\tilde{d} + \dot{d}(t)$:

$$V(\xi, q) = \frac{1}{2}\dot{e}_q^T M(q)\dot{e}_q + \frac{1}{2}e_q^T K_p e_q + e_q^T P_\varepsilon M(q)\dot{e}_q + \frac{1}{2}\tilde{d}^T \Gamma_d^{-1}\tilde{d} > 0, \qquad \forall \xi \neq 0 \tag{5.6}$$

**Bước 2 — Lấy đạo hàm dọc theo quỹ đạo ghép nối và áp dụng Bất đẳng thức Young:** Tại mọi trạng thái trong miền chưa bão hòa $\Omega_{\text{sat}}$ ($\Delta\tau_{\text{sat}} = 0$), tận dụng tính phản đối xứng bảo toàn năng lượng $\dot{e}_q^T(\dot{M}(q) - 2C(q,\dot{q}))\dot{e}_q = 0$, ta thu được đạo hàm toàn phần:

$$\dot{V} = -e_q^T P_\varepsilon K_p e_q - \dot{e}_q^T (K_d - P_\varepsilon M(q))\dot{e}_q + (\dot{e}_q + P_\varepsilon e_q)^T(\tilde{d} + \delta_{\text{res}}) - \tilde{d}^T \Gamma_d^{-1} L_{\text{dob}} \tilde{d} + \tilde{d}^T \Gamma_d^{-1}\dot{d} \tag{5.7}$$

với $\|\delta_{\text{res},i}\| \le \bar{\varepsilon}_{\text{NN}} + \delta_{\text{enc},i} + \delta_{\text{lugre},i}$. Áp dụng các bất đẳng thức Young với $\theta_1 = 0{,}30,\; \theta_2 = 0{,}25$ ($\theta_1 + \theta_2 = 0{,}55 < 1$) trên cả `768` tư thế ($\lambda_{\min}(P)_{768} = 2{,}5445 \times 10^{-5}$, $\lambda_{\min}(Q)_{768} = 0{,}014737 > 0$) dẫn tới bất đẳng thức vi phân suy giảm mũ toàn cục:

$$\dot{V}(\xi) \le -\alpha_{\text{sys}} V(\xi) + \Delta_{\max} \Rightarrow V(\xi(t)) \le V(\xi(0))e^{-\alpha_{\text{sys}} t} + \frac{\Delta_{\max}}{\alpha_{\text{sys}}}\left(1 - e^{-\alpha_{\text{sys}} t}\right) \tag{5.8}$$

**Bước 3 — Quả cầu hội tụ tối hậu $r_{\text{UUB}}$ và Điều kiện đủ không bão hòa $T_R$:** Khi $t \to \infty$, năng lượng sai số hội tụ vào tập $V(\xi) \le V_{\text{UUB}} = \Delta_{\max}/\alpha_{\text{sys}}$, kéo theo cận góc khớp và cận TCP giải tích cùng ngưỡng năng lượng không bão hòa trên từng khớp theo trần hiệu dụng thực $\tau_{\text{cap},i}$:

$$|e_{q,i}(t)| \le r_{\text{UUB},q,i} = \sqrt{\frac{2 V_{\text{UUB}}}{K_{p,\text{eff},i}}}, \qquad r_{\text{UUB,TCP}} \le \max_{q \in W}\| |J_v(q)|\,r_{\text{UUB},q} \|_2 \tag{5.9}$$

$$|\tau_{\text{fb},i}| \le \tau_{\text{cap},i} - \tau_{\text{ff,max},i} \Leftrightarrow V \le c_{\text{sat,min}} = \min_{1\le i\le 6} c_{\text{sat},i} \tag{5.10}$$

Vì $c_{\text{sat,min}} / V_{\text{UUB}} = 18{,}56\times > 1$ (ở mức dư LuGre `5%`) và $11{,}80\times > 1$ (ở mức khắc nghiệt `10%`), trên toàn biên $\partial\Omega_{\text{sat}}$ luôn có $\dot{V} \le -\alpha_{\text{sys}}(c_{\text{sat,min}} - V_{\text{UUB}}) < 0$, chứng tỏ tập mức $\Omega_{\text{sat}}$ là **tập bất biến tiến (*Forward Invariant*)** không bao giờ chạm bão hòa $T_R$ trên cả `768` cấu hình quán tính ghép nối. *(Hoàn tất chứng minh.)*

**Kiểm chứng số trên `768` tư thế & tích phân RK4:** Quét lưới $16\times 16 = 256$ điểm vùng viết $x \in [220, 480],\; y \in [-220, 220]\text{ mm}$ $\times 3$ mức quán tính ($\pm 15\%\,M \Rightarrow 768$ ma trận $M(q)$ đầy đủ với $\max |M_{23}/M_{33}| = 50{,}71\%$ tại $z = 120\text{ mm}$ và $43{,}55\%$ tại mặt giấy $z = 0\text{ mm}$) xác nhận $256/256$ điểm hợp lệ ($m_{\min} = 3{,}0 \times 10^{-5}\text{ kg·m}^2$, $m_{\max} = 2{,}18707\text{ kg·m}^2$, $\|J_v\|_{\max} = 649{,}82\text{ mm/rad}$ tại $z = 120\text{ mm}$ và $714{,}09\text{ mm/rad}$ tại $z = 0\text{ mm}$). Kết quả định lượng chi tiết trên 6 khớp và 3 hồ sơ (`STM32 v518 ACTUAL z=120`, **`STM32_v518_Mode1U_z0`** mặt giấy $z=0\text{ mm}$ và đối chiếu `DARE_LQI_REF`) tổng hợp tại Bảng 5.14 và Hình 5.6d.

**Bảng 5.14: Kiểm chứng số Định lý Lyapunov UUB ghép nối 6-DOF trên `768` tư thế ($\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m}$, `0` sàn `0,30·T_R`, gồm hồ sơ `STM32_v518_Mode1U_z0` tại $z = 0\text{ mm}$)**

| Khớp (`K_p,eff` / `K_d,eff`, N·m/rad · N·m·s/rad) | $L_{\text{dob}}$ / $\lambda_\varepsilon$ ($\text{s}^{-1}$) | $\delta_{\tau,\max}$ (N·m) | $r_{\text{UUB},q,i}$ (mrad / mdeg) | $\tau_{\text{margin}}$ (N·m) / $c_{\text{sat},i}$ (J) | Tỷ số $c_{\text{sat},i} / V_{\text{UUB}}$ |
|---|---:|---:|---:|---:|---:|
| **J1** (`87,18` / `14,08`) | $67{,}21$ / $2{,}74$ | $0{,}0284$ | $6{,}068$ / $347{,}7$ | $19{,}80$ / $0{,}19631$ | $140{,}5\times$ |
| **J2** (`2.965,06` / `98,93`) | $47{,}90$ / $14{,}38$ | $0{,}1116$ | $1{,}056$ / $60{,}5$ | $85{,}16$ / $0{,}27862$ | $199{,}5\times$ |
| **J3** (`4.813,35` / `110,72`) | $26{,}59$ / $21{,}14$ | $0{,}0924$ | $0{,}813$ / $46{,}6$ | $30{,}24$ / **$0{,}02593$** | **$18{,}6\times$** *(nút thắt hệ)* |
| **J4** (`335,51` / `7,08`) | $47{,}89$ / $21{,}63$ | $0{,}0245$ | $3{,}082$ / $176{,}6$ | $25{,}39$ / $0{,}32100$ | $229{,}8\times$ |
| **J5** (`144,21` / `3,36`) | $43{,}85$ / $19{,}58$ | $0{,}0172$ | $4{,}647$ / $266{,}3$ | $22{,}91$ / $0{,}54622$ | $391{,}0\times$ |
| **J6** (`0,099` / `0,002`) | $32{,}83$ / $2{,}90$ | $0{,}0031$ | $168{,}07$ *(xoay trục Z6)* | $0{,}75$ / $0{,}73255$ | $524{,}4\times$ |
| **6-DOF ghép `STM32 v518` (`z=120`, `5%`/`10%`)** | $\alpha_{\text{sys}} = 2{,}177$ ($\tau = 459{,}3\text{ ms}$) | $\lambda_{\min}(Q) = 0{,}01474$ | **$r_{\text{UUB,TCP}} = 3{,}768$ (Home) / $5{,}258\text{ mm}$ (`max256`)** *(10%: `4,725 / 6,593`; RK4: `0,0117 / 0,0180 mm`)* | $V_{\text{UUB}} = 1{,}397 / 2{,}197\text{ mJ}$ · $c_{\text{sat}} = 25{,}928\text{ mJ}$ | **`18,56×` (@ 5%) / `11,80×` (@ 10%)** *(RK4 `100,0%`)* |
| **6-DOF ghép `STM32_v518_Mode1U_z0` (`z=0`, `5%`/`10%`)** | $\alpha_{\text{sys}} = 2{,}008$ ($\tau = 498{,}0\text{ ms}$) | $\lambda_{\min}(Q) = 0{,}01474$ | **$r_{\text{UUB,TCP}} = 4{,}2170$ (Home) / $6{,}0041\text{ mm}$ (`max256`)** *(10%: `5,5055 / 7,8386`; RK4: `0,0117 / 0,0193 mm`)* | $V_{\text{UUB}} = 1{,}789 / 3{,}048\text{ mJ}$ · $c_{\text{sat}} = 30{,}071\text{ mJ}$ | **`16,81×` (@ 5%) / `9,86×` (@ 10%)** *(RK4 `100,0%`)* |
| *Đối chiếu `DARE-LQI Ref`* (`768` tư thế, `5%` / `10%`) | $\alpha_{\text{sys}} = 15{,}578$ ($\tau = 64{,}2\text{ ms}$) | $\lambda_{\min}(Q) = 0{,}01378$ | **$r_{\text{UUB,TCP}} = 0{,}551$ (Home) / $0{,}746\text{ mm}$ (`max256`)** *(10%: `0,670 / 0,906`; RK4: `0,0123 / 0,0162 mm`)* | $V_{\text{UUB}} = 0{,}183 / 0{,}271\text{ mJ}$ · $c_{\text{sat}} = 5{,}361\text{ mJ}$ | **`29,24×` (@ 5%) / `19,81×` (@ 10%)** *(RK4 `100,0%`)* |

Từ Bảng 5.14 và Hình 5.6d rút ra bốn kết luận định lượng:
- **Tính chặt chẽ không lược bỏ ghép nối chéo (đủ cả `z = 120 mm` & `Mode1U z = 0 mm`):** Đưa đầy đủ ma trận $M(q)$ ghép nối trên `768` tư thế, nâng cận $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m} > 1{,}84\text{ mN·m}$ Q15 (`+35,87%` dư biên) và xóa bỏ kẹp sàn nhân tạo `0,30·T_R`. Cận giải tích bảo thủ tại $z = 120\text{ mm}$ là **`r_UUB,TCP(Home) = 3,768 mm`** / **`r_UUB,TCP(max256) = 5,258 mm`** (`5%`; `4,725 / 6,593 mm` @ `10%`), và trên mặt giấy **`STM32_v518_Mode1U_z0`** ($z = 0\text{ mm}$) là **`4,2170 / 6,0041 mm`** (`5%`; `5,5055 / 7,8386 mm` @ `10%`). Trong khi đó, quỹ đạo tích phân RK4 thực tế hội tụ sâu về **$0{,}0117\text{ mm}$** (`5%`) và **$0{,}0180\text{–}0{,}0193\text{ mm}$** (`10%`).
- **Tốc độ hội tụ mũ toàn hệ:** Với bảng độ lợi thực `STM32 v518` (`K_p,J1 = 87,18 N·m/rad`), hằng số tắt dần toàn hệ đạt $\alpha_{\text{sys}} = 2{,}177\text{ s}^{-1}$ ($\tau = 459{,}28\text{ ms}$) tại $z = 120\text{ mm}$ và **$\alpha_{\text{sys}} = 2{,}008\text{ s}^{-1}$ ($\tau_{\text{decay}} = 498{,}0\text{ ms}$)** cho `STM32_v518_Mode1U_z0`; đối chiếu `DARE-LQI Ref` đạt $\alpha_{\text{sys}} = 15{,}578\text{ s}^{-1}$ ($\tau = 64{,}19\text{ ms}$).
- **Biên bất biến không bão hòa $T_R$:** Nút thắt năng lượng nằm tại khớp khuỷu J3, vẫn bảo đảm biên an toàn không bão hòa **`18,56×`** (`5%`) / **`11,80×`** (`10%`) tại $z = 120\text{ mm}$ và **`16,81×`** (`5%`) / **`9,86×`** (`10%`) ở chế độ **`Mode1U z = 0 mm`** (`29,24× / 19,81×` với `DARE-LQI Ref`).
- **Kiểm chứng số RK4 (`100,0%` thỏa bao Gronwall):** Khởi tạo từ $V(0) = 18{,}150\text{ mJ}$ dưới nhiễu cực đại, **$100{,}0\%$** mẫu thời gian trên toàn bộ các kịch bản (cả `z = 120 mm` lẫn `Mode1U z = 0 mm`) đều thỏa $V(t) \le V_{\text{bound}}(t)$, hội tụ về $V_{\text{steady}} = 2{,}492 \times 10^{-6}\text{ J}$ ($e_{\text{TCP}} = 0{,}0117\text{ mm}$).

![Hình 5.6: (a) ISO 9283 (30 chu kỳ, Track A vs B); (b) Suy giảm nhiễu tốc độ thấp EKF (4000 CPR); (c) Triệt tiêu Stick-Slip LuGre ẩn; (d) Suy giảm Lyapunov 6-DOF trên 768 tư thế và UUB](hinh_anh/fig09_iso9283_ekf_lugre_va_uub_lyapunov_lqr.png)

Tổng thể Hình 5.6 đối chiếu bốn kết quả kiểm định lõi của Mục 5.8: **(a)** kiểm định chuẩn công nghiệp ISO 9283 (`30` chu kỳ, tải $\pm 10\%$, Encoder `4000 CPR`) tách rõ Track A và Track B; **(b)** suy giảm nhiễu vận tốc Encoder `4000 CPR` ở tốc độ thấp (`J3 = 0,0009°`) giữa vi phân thô, LPF và EKF; **(c)** triệt tiêu stick-slip bằng Coupled Implicit-Exponential LuGre khi đảo chiều nét bút; và **(d)** quỹ đạo suy giảm hàm Lyapunov ghép nối 6-DOF trên `768` tư thế cùng quả cầu hội tụ UUB.

## 5.9. Đối chiếu Trước/Sau `ko_encoder` vs `lqr_enocder v518`, Phân tầng 4 nhóm 20 câu + 34 chữ mẫu và Xác thực Live Silicon `v518` (`8/8` LIVE HIL `COM8`)

Nhằm khép kín chuỗi kiểm chứng từ kiến trúc vòng hở sơ khai sang vòng kín đầy đủ và công bố đầy đủ thực nghiệm trên silicon thật, mục này tổng hợp các bộ số liệu đo thực nghiệm (bộ kiểm chuẩn vòng kín 20 câu và xác thực trực tiếp **`FLASHED_ON_STM32H723` — `8/8` LIVE HIL `COM8` `v518`**):

### 5.9.1. Đối chiếu trực diện Trước/Sau `ko_encoder (v461)` vs `lqr_ko_ecoder (v460)` vs `lqr_enocder (v518)`

Về kiến trúc nhúng và phần mềm (đo trực tiếp từ mã nguồn, `.map`, `.bin` và `python -B`): cả 3 phiên bản dùng chung phần cứng 6 bộ đếm encoder `TIM1/2/3/4/23/24` và `TIM8 + DMA1` phát xung STEP, nhưng bước nhảy vọt nằm ở tầng vòng kín:
- **`ko_encoder (v461)`:** `10` tệp C/H (`7.166` LOC), `ENCODER.bin = 62.496 B` (`5,96%` Flash), `28` lệnh giao thức (`0` lệnh LQR/Vib), **0 vòng kín LQR** (encoder chỉ đọc telemetry), `bypass_alarm` còn che được `PC0 E-STOP`, phanh `PB14 = 25 ms` kiểm tra `ODR`, `0` bài `pytest`, HMI `11` tệp (`35.019` LOC, cold import `realtime_gon = 191,19 ms`).
- **`lqr_ko_ecoder (v460)`:** `12` tệp (`9.030` LOC), `130.144 B` (`12,41%` Flash), vòng hở Feedforward Deep-LQR V6 No-Enc (`flags = 0x0F`), chưa có hồi tiếp encoder/DOB/Shaper.
- **`lqr_enocder (v518)`:** Đạt **`ENCODER.bin = 160.416 B`** (`15,30%` Flash / 1 MB, `0 Errors / 0 Warnings -Werror`, `SHA256 1FF9BB5E7C1B20B51968A00853C3B797940D0DE6D294C26644F58EA3375CDA74`, **`ITCM 30.240 / 64.512 B [46,88% ≤ 47,0%]`**, `DTCM tĩnh 78.064 / 131.072 B [59,56%]` / tổng kèm `._user_heap_stack` **`95.024 / 131.072 B [72,45%]`** dư `15.632 B` tới MPU R6 `1 KB`, `SRAM1_D2 5.184 B [31,64%]`, `SRAM2_D2 10.304 B [62,89%]`, `RAM_D1 4.820 B [1,47%]`, **`ITCM_RODATA_REFS = 0`**, `0` hot Flash veneers, `0 .f64`). Về điều khiển và an toàn chức năng, bản này đã nạp thật **`FLASHED_ON_STM32H723`** đạt thực đo silicon **`44,0 µs tĩnh (max 45,0 µs)`** (tĩnh `0x77`), **`60 µs`** (`0x2A`), **`56–57 µs`** (stream `5/5` pha `0x26`) và **`DMA1_Stream4 fill_max = 23,8 µs (7,43% CPU, giảm −87,5% vs v516 190,5 µs)`**, vượt trọn **`8/8` LIVE HIL `COM8` PASS** (`91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`). Hệ vận hành **6 vòng kín 1 kHz** đầy đủ kèm `Mode 1U` và tinh chỉnh **`J1-D`** (`0,80` / `LQR_V514_J1_LUGRE_VEPS_SCALE = 1,60`, `ρ_9 = 0,92433 < 0,95`, `16/16` PeakVib PASS), đồng thời tích hợp **Dynamic PPR (`0x34/0x35/0xB5`)**, **Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK 11`)**, `catchup_held_ticks[6]`, cờ lỗi `FAULT_ENC_BIT 0x80` & `VIB_FLAG_ENC_STRICT 0x80`. Lớp an toàn **PL d cứng hóa** (`PC0` không bị `bypass_alarm` che, NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack, `0 BSy|BRy` & `0` DIR setup violation trên `60.000` slot DMA, chuỗi phanh `PB14 35 / 50 / 70 ms` + `GPIOB->IDR`) vượt trọn **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`0` UB)**. Ở tầng máy tính, **`HMI v2.0` ISA-101** tinh gọn còn **`18` tệp = `24.990 LOC`** (`−21.365 LOC / −46,1%` từ `46.355 LOC`, `0` Checkbutton/Radiobutton/MenuChk, `Segoe UI 10pt`, nút **`ĐẶT GỐC`**, `144 DPI @ 1280×720 0 px cắt`, `0` `scipy`/`openpyxl`, `12/12` `views_charts` FULL-BLIT `< 10 ms` [`FFT 3,86 ms` giảm `71×`], `3/3` `DoThiKhop < 10 ms`, Banded LOESS `N=20k ≤ 4,00 MB < 5 MB` [giảm `171×`], `FK(IK) = 2,81 × 10⁻¹⁶ m`, **`TOPP-RA V5b MeanT = 298,98 s`**). Cold import đạt `protocol.py` (`1.333 LOC`) `2,76 ms`, `trajectory 94,63 ms`, **`realtime_gon 48,04 ms`** và `views 7,49 ms ≤ 10 ms`, cùng bộ kiểm thử tự động tổng thể **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`): `35/35` protocol + `52/52` GUI + `49/49` LQR/Vib + **`8/8` LIVE HIL `COM8` `91,39 s`**, `0 failed, 0 skipped, 0 xfailed`).

Trên cùng 1 bộ tích phân vật lý 2 khối lượng + Backlash + LuGre + Độ võng trọng lực (`1 kHz`, cửa sổ viết tích cực `4,0 s` + ổn định tĩnh `250 ms` warm-start), Bảng 5.15 đối chiếu trực diện 4 quỹ đạo đại diện thuộc 4 nhóm độ dài ở **Điều kiện A** (chuẩn không nhiễu ngoài) và **Điều kiện B** (bơm thêm **`+12%` tải trọng** + mô-men cản cọ viết biến thiên `1,5–3,0 Hz`).

**Bảng 5.15: Đối chiếu mô phỏng vòng kín Trước/Sau `ko_encoder (v461)` vs `lqr_ko_ecoder (v460)` vs `lqr_enocder (v518)` trên 4 quỹ đạo đại diện ở Điều kiện A (chuẩn) và Điều kiện B (`+12%` tải + mô-men cọ 1,5–3,0 Hz)**

| Quỹ đạo / Tổ hợp điều kiện | Kiến trúc điều khiển | `RMSE_3D` (mm) | `dZ_RMS` (µm) | `PeakVib` (µm) | `Max τ_J3` (N·m / $\%\;T_R$) |
|---|---|---:|---:|---:|---:|
| `04_chu_X` *(Ngắn, ĐK A)* | `ko_encoder` → **`v518`** | 1,3297 → **0,1618** (`−87,8%`) | 876,1 → **69,7** | 1.002,7 → **171,5** | 39,82 → **18,08** (`33,5%`) |
| `06_tu_DUC` *(Trung bình, ĐK A)* | `ko_encoder` → **`v518`** | 1,7201 → **0,2244** (`−87,0%`) | 978,4 → **50,1** | 2.453,7 → **285,2** | 72,90 *(vượt $T_R$!)* → **24,97** (`46,2%`) |
| `11_cau_TOI_YEU_VIET_NAM` *(Dài, ĐK A)* | `ko_encoder` → **`v518`** | 1,6866 → **0,2352** (`−86,1%`) | 1.071,2 → **50,0** | 3.112,5 → **310,6** | 34,55 (`64,0%`) → **22,76** (`42,1%`) |
| `20_cau_KHONG_CO_GI_QUY_HON...` *(Rất dài, ĐK A)* | `ko_encoder` → **`v518`** | 1,3453 → **0,2163** (`−83,9%`) | 911,9 → **68,3** | 349,0 → **353,7** (`+1,34%`) | 49,80 (`92,2%`) → **17,99** (`33,3%`) |
| **TB 4 quỹ đạo (ĐK A — Chuẩn)** | `ko_encoder` / `lqr_ko_enc` / `v504` | $1{,}5204$ / $1{,}4486$ / $1{,}3521$ | $959{,}4$ / $919{,}9$ / $846{,}2$ | $1.729{,}5$ / $652{,}2$ / $268{,}6$ | $72{,}90$ *(vượt $T_R$!)* / $72{,}90$ / $24{,}61$ |
| **TB 4 quỹ đạo (ĐK A — Chuẩn)** | **`lqr_enocder v518 (0x77)`** | **$0{,}2094$ (`−86,23%` / `7,26×`)** | **$59{,}53$ (`−93,79%`)** | **$280{,}26$ (`−83,80%`)** | **$24{,}97$ (`46,2% T_R`)** |
| **TB 4 quỹ đạo (ĐK B — `+12%` tải + cọ)** | `ko_encoder` / `lqr_ko_enc` / `v504` | $1{,}7918$ / $1{,}7448$ / $1{,}5310$ | $1.166{,}6$ / $1.137{,}2$ / $974{,}6$ | $1.765{,}1$ / $653{,}4$ / $389{,}0$ | $72{,}90$ *(vượt $T_R$!)* / $72{,}90$ / $27{,}27$ |
| **TB 4 quỹ đạo (ĐK B — `+12%` tải + cọ)** | **`lqr_enocder v518 (0x77)`** | **$0{,}3520$ (`−80,35%` / `5,09×`)** | **$142{,}29$ (`−87,80%`)** | **$398{,}10$ (`−77,45%`)** | **$27{,}38$ (`50,7% T_R`)** |

### 5.9.2. Phân tầng 4 nhóm độ dài trên `20/20` câu `du_lieu_test/` và kiểm định `34/34` chữ mẫu + `S1..S5`

Bảng 5.16 tổng hợp hiệu năng vòng kín `lqr_enocder v518` trên toàn bộ `20/20` tệp `du_lieu_test/` phân theo 4 nhóm độ dài (`Ngắn 4 / Trung bình 5 / Dài 6 / Rất dài 5`). Dữ liệu kết hợp đánh giá độc lập in-RAM của **thuật toán tiền xử lý quỹ đạo `preprocess_calligraphy_d2`** (chưa bật mặc định trong `v518` production nhằm bảo toàn Z-ramp gốc của 5 chữ 1 nét `B, H, S, Y, V`) và bộ lập lịch sản xuất **`TOPP-RA V5b`** (`20/20` câu `0` đảo chiều / `0` vượt gia tốc / `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`**, lập lịch `01_chu_A = 116,7 ms`, `20_cau = 2,032 s`).

**Bảng 5.16: Phân tầng 4 nhóm độ dài trên `20/20` câu `du_lieu_test/` — Quy hoạch `T_PVT` (`preprocess_calligraphy_d2` đề xuất) và Điều khiển vòng kín `ko_encoder / v504 → v518`**

| Nhóm độ dài (Số tệp) | `T_PVT` Trước → Sau (s, %) | `RMSE_3D` `ko_enc`/`v504` → **`v518`** (mm) | `dZ_RMS` `ko_enc`/`v504` → **`v518`** (µm) | `PeakVib` `ko_enc` → **`v518`** (µm) | `Max τ_J3` `ko_enc` → **`v518`** (N·m) |
|---|---:|---:|---:|---:|---:|
| **Nhóm 1 — Ngắn (4)** | 116,7 → **113,5** (`−2,72%`) | 1,445 / 1,375 → **0,1784** (`−87,7%`) | 1.015,7 / 921,4 → **57,54** | 544,2 → **229,94** (`−57,7%`) | 72,9 → **24,60** (`45,6%`) |
| **Nhóm 2 — Trung bình (5)** | 399,8 → **391,6** (`−2,04%`) | 1,537 / 1,341 → **0,2238** (`−85,4%`) | 968,7 / 835,7 → **54,71** | 1.759,0 → **326,23** (`−81,5%`) | 72,9 → **24,97** (`46,2%`) |
| **Nhóm 3 — Dài (6)** | 1.168,6 → **1.056,5** (`−9,59%`) | 1,440 / 1,385 → **0,2190** (`−84,8%`) | 994,9 / 897,5 → **56,19** | 995,2 → **329,99** (`−66,8%`) | 61,4 → **22,76** (`42,1%`) |
| **Nhóm 4 — Rất dài (5)** | 1.547,5 → **1.338,0** (**`−13,54%`**) | 2,541 / 1,387 → **0,2276** (**`−91,0%`**) | 1.549,0 / 916,2 → **61,11** | 1.987,9 → **339,99** (**`−82,9%`**) | 72,9 → **38,37** (`71,1%`) |
| **TOÀN BỘ 20 TỆP** | **3.232,6 → 2.899,7 (`−10,30%`)** | **1,740 / 1,372 → 0,2142 (`−87,69%`)** | **1.131,0 / 891,5 → 57,32 (`−94,9%`)** | **1.344,1 → 311,54 (`−76,8%`)** | **72,9** *(vượt $T_R$!)* **→ 38,37 (`100% T_R` Safe)** |

Hai điểm minh bạch kỹ thuật quan trọng từ Bảng 5.15 và Bảng 5.16:
- **Minh bạch chênh lệch vi mô giữa Bảng 5.13 và Bảng 5.16 & Trade-off `PeakVib`:** Bộ benchmark `v509` JSON (Bảng 5.13: `RMSE = 0,2177 mm`, `PeakVib = 0,3351 mm`, `Max τ_J3 = 33,02 N·m`) và bộ kiểm chuẩn vòng kín 20 câu (Bảng 5.16: `RMSE = 0,2142 mm`, `PeakVib = 0,3115 mm`, `Max τ_J3 = 38,37 N·m`) có sai khác rất nhỏ do cấu hình cửa sổ đánh giá (`4,0 s` tích cực + `250 ms` warm-start so với dải đánh giá toàn đoạn của `v509` JSON). Ở vài câu rất dài có biên đảo chiều liên tục (như `20_cau`), `PeakVib` có thể nhỉnh nhẹ `+1,2%..+4,3%` (`+1,34%` ở ĐK A) do tác động bù chủ động LuGre + Compliance; đổi lại, toàn hệ đạt mức giảm khổng lồ **`−84%..−88%` sai số bám `RMSE_3D`** và **`−88%..−94%` sai số độ sâu nét bút $\delta_Z$**.
- **Hiệu quả quy hoạch `T_PVT` & độ phủ `34/34 = 100%` ký tự:** Thuật toán tiền xử lý đề xuất `preprocess_calligraphy_d2` (kiểm định độc lập in-RAM) rút tổng thời gian `T_PVT` **`−10,30%`** trên toàn bộ 20 câu (**`−13,54%`** nhóm Rất dài), khử `408 → 0` vi đoạn `< 0,05 mm`, nén cực đại dốc góc khớp `34,19 → 3,00 °/mm` với sai số hình học `FK-IK max ≤ 4,99 × 10⁻¹³ mm` và `Max_Pos_Dev = 0,0000 mm` trên `19/20` câu (`0,0038 mm` trên câu 15). Trên kho `34/34` chữ mẫu (`29` chữ cái gốc + `5` dấu thanh, giữ nguyên Z-ramp gốc của 5 chữ 1 nét `B, H, S, Y, V`), thuật toán đạt `0` lỗi IK/Flip (`FK-IK ≤ 4,53 × 10⁻¹³ mm`); đồng thời `5` kịch bản stress in-RAM **`S1..S5`** (`S1_GAP_5TONES` bù trọn 2 ký tự khuyết `E, DAU_HOI` của `du_lieu_test/` `32/34`, cùng `S2_OUTER_RMAX`, `S3_INNER_RMIN`, `S4_TILTED_SE3`, `S5_COMPACT_20G`) nâng tổng độ phủ kiểm định lên **`34/34 = 100,0%` (`5/5` PASS)**.

### 5.9.3. Kết quả xác thực phần cứng thật trên silicon `STM32H723ZGT6` (`v518` `FLASHED_ON_STM32H723` — `8/8` LIVE HIL `COM8` PASS)

Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `ROBOT_APP_VERSION = 518`, `550 MHz`, `42 °C`, `3,350 V`, `160.416 B`, `0E/0W -Werror`, **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS**) đã nạp trực tiếp qua `nap_code_lqr_v518.bat` (`mode=UR`). Trên silicon thật qua cổng **`COM8 @ 460.800 bps`**, bản này hoàn tất **`8/8` bài kiểm định phần cứng (`hil_verification_results.json`)** trong **`91,09 s`** JSON / **`91,39 s`** pytest (`8/8 PASS`, `0 FAILED`, `0` CRC / `0` BadLen / `0` fatal NACK, kết thúc an toàn `estop_tripped = True`, Bảng 5.17). So với các mốc tiền nhiệm (`v513`: `72,0/127 µs`; `v514`: `62,0/59,0 µs`; `v516`: `56,0/108 µs`, `DMA = 190,5 µs`), **`v518`** hạ **`WCET` tĩnh `0x77` xuống `44,0 µs tĩnh (max 45,0 µs)`** (`−12 µs` vs `v516`, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**). Ở tải động, `0x2A` đạt **`60 µs`**, `5/5` pha streaming `0x26` đạt **`56–57 µs`** (`5,70×` vs `v501`) và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516`).

**Bảng 5.17: Kết quả xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8 @ 460.800 bps`, `91,09 s` JSON / `91,39 s` pytest)**

| Bài kiểm định HIL (`v518 COM8`) | Kịch bản / Cấu hình thực thi | Thông lượng / Thời lượng | WCET / Chỉ số đo thật | Sai lệch bước / Lỗi CRC | Trạng thái |
|---|---|---|---:|---:|---|
| **`01 PING`** | Kiểm tra đáp ứng giao thức CRC16 `0x29B1` | `10/10 ACK` (`0` retry) | `p50 = 19,92 ms` (`18,32–21,42`, TB `19,84 ms`) | `0` CRC | **PASS** |
| **`02 APP_VERSION`** | Đọc định danh `ROBOT_APP_VERSION` & chẩn đoán chip | Khớp `518 / 518` (`RTT = 19,68 ms`, `550 MHz`) | `42 °C`, `3,350 V`, `CORDIC/FMAC/MDMA/DMA OK` | `0` CRC | **PASS** |
| **`03 STATUS`** | Giám sát luồng telemetry liên tục `50 Hz` | `15` khung, `49,79 Hz`, `fw_ver = 10` | `estop_tripped = True`, `brake_released = False` | `0` CRC / `0` BadLen | **PASS** |
| **`04 LQR 9/9 modes`** | Quét `9/9` chế độ LQR (`0..4`) + 4 hồ sơ DWT | `BYPASS = 7,0 µs` (`0,7%`), `0x77/07/57/00` | **`44,0 tĩnh (max 45,0)`** (`44/44/44/44`, `4,4%`) | `0` CRC | **PASS (`9/9`)** |
| **`05 VIB 6/6 modes`** | Quét `6/6` chế độ chống rung + `0x80` roundtrip | `6/6` ACK + `0xB3` (`0xF7 ↔ 0x77`) | `res_guard = 1000‰`, trong ngân sách `1 ms` | `0` CRC | **PASS (`6/6`)** |
| **`06 Stream 5/5 pha`** | `01_chu_A` (OFF/EI5/2M), `05_tu_TAM`, `15_cau_HOC` + `0x2A` | **`3.259` khung** (`32,59 s` KH / `71,21 s` thực) | `OFF 7` · **`0x2A: 60`** · **Stream `0x26`: `56–57 µs`** · **DMA `23,8 µs`** | **`max_step_err = 0` (`5/5`)** · `0` CRC / `0` fatal NACK | **PASS (`5/5`)** |
| **`07 PPR & Soft Limits`** | Dynamic PPR `0x34..0x35/0xB5` & Soft Limits `0x36..0x37/0xB7` | `[4000×6] ↔ [3200×3, 1600×2, 800]` (NACK 1/2) | Bench bypass `0x02` & non-bench E-STOP `NACK = 2` | `0` CRC | **PASS** |
| **`08 STOP 3/3 (giữa chuyển động)`** | `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`STOP_1..STOP_3`) | `post_interrupt_creep = 0`, `rearm_jump = 0` | Khép kín bước nguyên tử sau tái kích hoạt | **`max_drift = 0`** · `0` CRC | **PASS (`3/3`)** |

Trong bài `06 Trajectory Stream` trên `v518`, tối ưu nhịp đóng gói **`TX_CHUNK_BYTES = 32 B + 2,0 ms`** kết hợp `STREAM_SEQ_LOCK (0x2B)` và phát lại `Go-Back-N` đạt `0` fatal NACK, `0` lỗi CRC16 / `0` BadLen và **`max_step_closure_err = 0` bước** trên cả 5 pha (`3.259` khung PVT `0x26`, `71,21 s` thực vs `32,59 s` kế hoạch, `live WCET = 56–57 µs ≪ 500 µs`, nhanh **`5,70×`** vs `v501 325 µs`). Song song đó, bài tải nặng 6-trục PVT Q46 `0x2A` đạt **`60 µs`** và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516 190,5 µs`).

---

# CHƯƠNG 6: ĐÁNH GIÁ THẲNG THẮN ƯU ĐIỂM, NHƯỢC ĐIỂM VÀ CÁC LỖ HỔNG KỸ THUẬT HIỆN TẠI

Một thuyết minh kỹ thuật đạt chuẩn bảo vệ đồ án cần đánh giá khách quan cả những thành tựu thực chất lẫn những hạn chế còn tồn tại trong mã nguồn hiện tại.

## 6.1. Các ưu điểm nổi bật đã chứng minh

- **Mô hình hóa vật lý trung thực cao nhất trong hệ sinh thái đồ án:** Khác với các mô phỏng giả định khớp cứng hoặc 6 trục tách rời, Deep LQR v6 và hệ mô phỏng `S2` lõi thống nhất (`−925 LOC`, `8,36×` nhanh hơn compute [`12,06 s` / tổng `14,11 s`], tái kiểm Đợt 5 `S1 (11,06 s) → S2 (14,11 s)` khớp `45/45` khóa `100%`, Coupled Implicit-Exponential LuGre `ρ_max = 0,992231`, `max(ΔE) ≤ 0`, `c_phantom = 0`) được kiểm chứng trực tiếp trên **29 chi tiết CAD 3D thật ($17{,}9933\text{ kg}$)** trong MuJoCo v2. Mô hình giữ đầy đủ 5 hộp số đàn hồi 2 khối lượng, độ cứng phi tuyến bậc 3 `CSF-17`, khe hở, ma sát LuGre/Stribeck, sụt áp 45 VDC, tương tác giấy – mực và bó cáp Bouc–Wen.
- **Hiệu quả bù đàn hồi và chống dính – trượt xuất sắc trên toàn dải tốc độ:** Đạt RMSE **$0{,}1753\text{ mm}$** ở chế độ bò vi mô $2{,}5\text{ mm/s}$, **$0{,}2040\text{ mm}$** trên 15 bài dữ liệu kho chữ thật, và **$0{,}2988\text{ mm}$** ở tốc độ cao $320\text{ mm/s}$ (đỉnh J3 **$22{,}0\text{ N·m} < T_N$**); trên bộ kiểm chuẩn vòng kín `20/20` câu thực tế, `v518` giảm `RMSE_3D` **`−87,69%`** (`1,740 → 0,2142 mm`) và `dZ_RMS` **`−94,9%`** (`1.131 → 57,3 µm`) so với `ko_encoder`, đồng thời chế độ giảm chấn `Mode 1U` và tinh chỉnh **`J1-D`** (`0,80/1,60`, `ρ_9 = 0,92433 < 0,95`) đạt **`16/16` PeakVib PASS**.
- **Tích hợp an toàn PL d & Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8` PASS):** Phanh **PB14** (`35 / 50 / 70 ms`, `SIL-24`, `GPIOB->IDR`) đạt $0{,}0000\text{ mm}$ sụt đầu bút; `PC0` tuyệt đối không bị `bypass_alarm` che; hệ được bảo vệ bởi NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack và khóa `0 BSy|BRy` / `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung. Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `70/70` SIL+UBSan, Bảng 5.6 & 5.17) hoàn tất **`8/8` LIVE HIL `COM8` PASS** (`91,39 s`, `42 °C`, `3,350 V`, `0` CRC). Thực đo chip đạt tĩnh `0x77` **`44,0/45,0 µs`**, `0x2A = 60 µs`, stream **`56–57 µs`**, **`DMA1_Stream4 = 23,8 µs`**, `0x34..0x37`, `3/3` chu kỳ ngắt `STOP` (`0` drift) và khớp **`40/40` chân** PCB 4 lớp SMT.
- **Kháng bất định, độ mượt mô-men & cân bằng Pareto vượt trội:** Qua 9 tổ hợp $\pm 15\%$ khối lượng $\times \pm 20\%$ ma sát (Mục 5.5–5.6), **Hybrid Deep-LQR + DOB + PA7** đạt đường viền 3D nhỏ nhất bảng ($0{,}4672\text{ mm}$, `0/6` khớp bão hòa), mô-men mượt **$0{,}872\text{ N·m/ms}$** (`14,9×` mượt hơn LQR và `21,1×` mượt hơn SMC) và tải đỉnh $\le 48{,}0\%\;T_R$; trên ĐK B (`+12%` tải + cọ viết), `v518` vẫn giảm RMSE **`−80,35%`** (`1,7918 → 0,3520 mm`).
- **Kiểm chứng chống học vẹt nghiêm túc:** Đủ 75 kịch bản MuJoCo toàn thời lượng thực (tới $174{,}88\text{ s}$), `20/20` câu `du_lieu_test/` (`TOPP-RA V5b MeanT = 298,98 s`) và `34/34` chữ mẫu + `5` kịch bản stress `S1..S5` (`100%` phủ ký tự tiếng Việt).

## 6.2. Phân tích thẳng thắn 7 nhược điểm và lỗ hổng kỹ thuật cốt lõi

> [!WARNING] Điểm nghẽn kiến trúc & Trạng thái hoàn thiện `lqr_enocder v518`
> Hai điểm nghẽn gốc gồm: (1) khoảng cách Sim-to-Real tại Tầng 5 (`w_trim` kinh nghiệm cho HBS57 `PUL/DIR`) và (2) nhánh `ko_encoder` chạy vòng hở. Trên nhánh `lqr_enocder`, chuỗi **`v504` $\to$ `v518` (`0x77`)** đã hoàn tất mô phỏng `S2`, vượt **`70/70` SIL+UBSan** và nạp thật **`FLASHED_ON_STM32H723`** đạt **`8/8` LIVE HIL `COM8` PASS** (`44,0/45,0 µs` tĩnh, `56–57 µs` stream, `DMA = 23,8 µs`, `0x34..0x37` và `3/3` ngắt `STOP` `0` drift, Bảng 5.17). Thay `w_trim` bằng DARE-Velocity LQI + ESO bậc 3 và thử nghiệm có nguồn lực 45 VDC là lộ trình Chương 7.

**1. Khoảng cách Sim-to-Real tại Tầng 5 (`tau_cmd` mô-men vs `w_trim` xung `PUL/DIR`):**
  - Trong toàn bộ 16,08 nghìn tỷ bước huấn luyện của riêng worker kỷ lục `W-S57` (`V6_S57_NVIDIAA1_463 = 16.076,6 tỷ` bước, thuộc tổng cụm 8 GPU Swarm `67.619,3 tỷ bước` trên Colab/MuJoCo v2), đầu ra của Deep LQR v6 là **mô-men trực tiếp $\tau_{\text{cmd}}$ (N·m)** đặt thẳng lên trục rotor.
  - Tuy nhiên trên phần cứng thực tế, 6 driver **HBS57** nhận xung vị trí/vận tốc **`PUL/DIR`**, không nhận lệnh mô-men! Khi xuất sang file `.h`, Tầng 5 (dòng 656–680 của `stm32_deep_lqr_thuphap_6dof.h`) chuyển đổi sang tần số xung bằng một công thức **kinh nghiệm (*heuristic*)** $\omega_{\text{trim}} = 0{,}085\sqrt{K_p}e_p + 0{,}15\tilde{e}_v + 0{,}25 z_{\text{int}} + \hat{d}/(45M_{\text{fb}})$ chưa hề được tối ưu hóa hay kiểm chứng ổn định vòng kín trong môi trường có mô hình vòng kín nội bộ của HBS57. Nói cách khác, giá trị mô-men tối ưu $\tau_{\text{cmd}}$ từ Tầng 1–4 gần như **không điều khiển trực tiếp cơ cấu chấp hành** mà chỉ tác động gián tiếp qua `q_tors_lead` và điều kiện anti-windup.

**2. Bản Không Encoder (`lqr_ko_ecoder`) về bản chất là bù tiến vòng hở, không phải LQR vòng kín thực thụ:**
  - Trong `stm32_deep_lqr_thuphap_6dof_khong_encoder.h` (đang chạy trong `lqr_ko_ecoder/stm/ENCODER/Core/Src/main.c`), trạng thái $\hat{q}$ được tính ngược từ chính số xung đã phát `cmd_steps_accum` và DOB bị loại bỏ hoàn toàn. Do đó, bộ điều khiển **hoàn toàn mù** trước trượt bước, tải trọng lạ, lực đè bút bất thường hay rung đàn hồi thực tế; bằng chứng thực nghiệm ĐK B (Bảng 5.15) cho thấy khi tải lệch `+12%` + lực cọ viết, `lqr_ko_ecoder` trôi tới `1,7448 mm` (gần như bằng `ko_encoder` `1,7918 mm`), trong khi `lqr_enocder v518` giữ chặt ở `0,3520 mm`.
  - Ngoài ra, chi phí chạy mạng MLP $12\,870$ tham số ($\sim 80\%$ WCET) trong chế độ không encoder chỉ để đóng góp thành phần $\tau_{\text{nn}}$ nhỏ vào góc bù xoắn `q_tors_lead` là **chưa tương xứng về hiệu quả tính toán/lợi ích** nếu không có vòng kín encoder.

**3. Hạn chế tính quan sát được (*Observability*) do Encoder đặt trước hộp số (Collocated):**
  - Cả 6 encoder $4000\text{ CPR}$ đều gắn ở đuôi động cơ, nằm trước hộp số $1:18\dots 1:100$. Khi xuất hiện tải ngoài hoặc dao động xoắn sau hộp số ($\phi = q_m - q_L$), encoder không đo được trực tiếp góc $q_L$; mọi ước lượng bù xoắn đều phụ thuộc vào độ chính xác của hằng số độ cứng $K_s$ (trong khi datasheet `SD64` có $K_s$ thực tế lớn gấp $2\text{–}2{,}8\times$ và `CSF-17` lớn gấp $1{,}4\text{–}2{,}3\times$ giá trị giả lập trong MuJoCo — xem Bảng 1.2).

**4. Sai lệch tham số DH (`DISC-01`), biên hành trình J2 (`DISC-05`) và trần mô-men (`DISC-03`) trong header V6 gốc:**
  - Header `stm32_deep_lqr_thuphap_6dof.h` xuất từ Colab V6 khóa bộ CAD (`131/365/258,6148 mm`, $q_2 \in [0°, 150°]$, lệch $8{,}78\text{ mm}$ tại Home) và để trần J3 $110\text{ N·m} > T_M = 108\text{ N·m}$. Trên nhánh `lqr_enocder` (`v502`–`v509`), toàn chuỗi đã đồng bộ DH thực tế (`134/373/258 mm`), biên $q_2 \in [30°, 130°]$ và kẹp cứng trần hiệu dụng $\tau_{\text{cap}} = [22{,}5, 128{,}0, 54{,}0, 30{,}0, 26{,}5, 0{,}85]\text{ N·m}$ (xem Bảng 1.4).

**5. Phép đối chứng `PD cố định = 43,760 mm` trong Colab V6 dễ gây hiểu lầm nếu không giải thích rõ:**
  - Trong `COLAB_V6` (dòng 2168–2178), bộ PD thuần không bù trọng lực $G(q)$ và dùng độ lợi thấp ($K_{p2} = 280\text{ N·m/rad}$) khiến cánh tay võng tĩnh $\approx 40\text{ mm}$; do đó bắt buộc đối chiếu kèm `PD + G(q)` ($4{,}26\text{–}11{,}36\text{ mm}$) và `LQI tuyến tính` ($0{,}354\text{–}0{,}897\text{ mm}$) ở Mục 5.3.

**6. Lọc chống rung PA7 và phạm vi chứng minh ổn định giải tích cho MLP:**
  - Thiếu hụt bộ lọc Notch trong header Colab V6 đã được bù trọn trong `lqr_enocder` bằng chuỗi **PA7** đặt trên nhánh dẫn trước $v_{\text{ff}}$ (`Q31 EI 5%` + `Biquad Notch DF2T` $12{,}252/14{,}539/16{,}600/25{,}790\text{ Hz}$ + `Campbell Guard`). Về ổn định giải tích, Định lý **Lyapunov UUB ghép nối 6-DOF trên `768` tư thế** ($c_{\text{sat}}/V_{\text{UUB}} = 18{,}56\times / 11{,}80\times$ tại $z = 120\text{ mm}$ và $16{,}81\times / 9{,}86\times$ cho `Mode1U z = 0 mm`, $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m} > 1{,}84\text{ mN·m}$ Q15) và **Parallel EKF (`v509`–`v518`, $\cos\varphi > 0$ cả 3 trục `@ 33,3 Hz`, kết hợp `Mode 1U` & `J1-D` `16/16` PeakVib PASS)** đã khép kín biên ổn định vòng kín; hướng mở rộng tiếp theo là bổ sung ràng buộc Lipschitz phổ (*Spectral Normalization*) cho khối MLP.

**7. Hạng mục nghiệm thu cơ-điện thực tế có tải trên khung robot 45 VDC:**
  - Toàn bộ chuỗi kiểm chứng số `S2`, **`70/70` SIL+UBSan** và **`144/144 PASS`** Pytest (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + **`8/8` LIVE HIL `COM8` PASS** trên bản chốt **`v518`**, Bảng 5.17) đã hoàn tất trọn vẹn, gồm `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift). Hạng mục kế tiếp là: (i) đo FRF cơ học trực tiếp và nghiệm thu trên khung robot thật có nguồn lực 45 VDC (kèm kéo `PC0` E-STOP HIGH để kiểm định trực tiếp nhánh `NACK = 11` Soft Limits non-bench); và (ii) tích hợp tùy chọn thuật toán tiền xử lý `preprocess_calligraphy_d2` sau khi nghiệm thu trên giấy thật.

## 6.3. So sánh định lượng: Không Encoder vs Deep LQR V6 Có Encoder vs Kiến trúc đề xuất `lqr_enocder v518`

Hình 6.1 tổng hợp đánh giá đa tiêu chí trên 7 phương diện kỹ thuật cốt lõi giữa ba phương án cùng biểu đồ phân rã WCET trên lõi ARM Cortex-M7 @ $550\text{ MHz}$.

![Hình 6.1: (a) Biểu đồ radar đa tiêu chí (thang 10) giữa Không Encoder, Deep LQR V6 Có Encoder và kiến trúc tích hợp v518; (b) Phân rã WCET từng tầng trên STM32H723ZGT6 @ 550 MHz](hinh_anh/fig06_so_sanh_co_encoder_vs_khong_encoder_va_lo_trinh_cai_thien.png)

---

# CHƯƠNG 7: LỘ TRÌNH CẢI TIẾN SANG HỆ LAI HYBRID DEEP-LQR + DOB + PA7 TRÊN STM32H723 (`lqr_enocder`)

Để hoàn thiện `code/STM32/lqr_enocder/` thành hệ lai thống nhất **PC (`HMI v2.0` + `TOPP-RA V5b [14] + PVT Q17.46 + EI 5%`) $\to$ STM32H723 (`v518 Full Hybrid`) $\to$ PCB 4 lớp SMT (`40/40` chân) $\to$ Driver HBS57 (`FOC 20 kHz`)**, chương này chuẩn hóa luật DARE-Velocity LQI, 6 hạng mục triển khai, ma trận KPI 3 tầng, tham số nhúng chốt (`v509`–`v518`), đối chiếu tóm tắt PCB ↔ firmware và quy trình nghiệm thu 4 giai đoạn.

## 7.1. Nguyên tắc tái cấu trúc: Hệ lai Deep-LQR + DOB/ESO + PA7 với Luật DARE-Velocity LQI tương thích 100% Driver HBS57

Thay vì dùng công thức `w_trim` kinh nghiệm (4.12) tách rời khỏi mô hình động lực học, vòng ngoài $1\text{ kHz}$ trên STM32H723 trong `lqr_enocder` cần mô hình hóa trực tiếp **đối tượng ghép nối Driver HBS57 + Động cơ bước vòng kín** ở chế độ nhận lệnh vận tốc xung $u_i[k] = \omega_{\text{cmd},i}[k]$ ($\text{rad/s}$):

$$\dot{q}_{m,i} = \omega_{m,i}, \qquad \dot{\omega}_{m,i} = -\frac{1}{\tau_{\text{drv},i}}\omega_{m,i} + \frac{g_{\text{drv},i}}{\tau_{\text{drv},i}}\,u_i + d_{\text{vel},i} \tag{7.1}$$

trong đó $\tau_{\text{drv},i} \in [4,\; 12]\text{ ms}$ và hệ số khuếch đại $g_{\text{drv},i} \approx 1{,}0$ được nhận dạng thực nghiệm nhanh trên từng trục bằng tín hiệu bậc thang hoặc PRBS thông qua chính 6 kênh encoder $4000\text{ CPR}$ trên STM32! Giải phương trình DARE (3.8) cho hệ tăng cường 3 trạng thái $[e_q, e_\omega, z]^T$ của (7.1) ở $T_s = 1\text{ ms}$ (với trọng số Bryson trong vùng tối ưu $\alpha_{QR} \in [0{,}5\times, 2{,}0\times]$ bảo đảm $f_{\text{BW}} \le 35\text{ Hz} \ll f_{\text{BW,HBS57}} \approx 200\text{ Hz}$) thu được độ lợi tối ưu $K_{\text{vel},i} = [K_{p,v,i},\; K_{d,v,i},\; K_{i,v,i}]$ gắn trực tiếp với lệnh vận tốc phát xung:

$$\omega_{\text{cmd},i}[k] = \omega_{\text{ff,PA7},i}[k] + K_{p,v,i}\,e_{p,i}[k] + K_{d,v,i}\,e_{v,i}[k] + K_{i,v,i}\,z_i[k] - \hat{d}_{\text{eso},i}[k] \tag{7.2}$$

Trong kiến trúc hệ lai hoàn chỉnh **Hybrid Deep-LQR + DOB/ESO + PA7**, tầng tạo lệnh dẫn trước kết hợp chuỗi lọc PA7 không ăn biên pha vòng kín với khối ước lượng đàn hồi phi tuyến Deep-LQR Q15 và bộ kẹp mô-men datasheet $T_R$:

$$\omega_{\text{ff,PA7},i}[k] = S_{\text{EI5}}\left(\dot{q}_{\text{ref},i}[k]\right) + N_{\text{DF2T}}\left(\dot{q}_{\text{tors},i}\left(\operatorname{clip}(\hat{\tau}_{\text{link},i},\; \pm T_{R,i})\right) + \dot{q}_{\text{bl},i}[k]\right) \tag{7.3}$$

trong đó $S_{\text{EI5}}(\cdot)$ là toán tử tạo dạng 3 xung EI 5% đồng bộ 6 trục [12] (bảo toàn 100% hình học nét chữ và 0 trôi xung), còn $N_{\text{DF2T}}(\cdot)$ là tầng lọc Biquad Notch DF2T tại các tần số cộng hưởng $12{,}252 / 14{,}539 / 16{,}600 / 25{,}790\text{ Hz}$ đặt thuần túy trên nhánh kích thích dẫn trước. Thành phần $\hat{\tau}_{\text{link},i}$ sử dụng trọn vẹn $M_6, G_6$ + Residual MLP Q15 + DOB chậm $\hat{d}_{\text{sag},i}$ kẹp chặt trong $T_{R,i}$, còn $\hat{d}_{\text{eso},i}[k]$ bù nhiễu trượt/tải trực tuyến từ Linear ESO bậc 3 [6] ($\omega_o = 120\text{–}160\text{ rad/s}$).

Cách tiếp cận (7.2)–(7.3) giải quyết đồng thời 4 bài toán:
- Khép kín khe hở Sim-to-Real với HBS57 `PUL/DIR`;
- Bảo toàn nguyên lý tách băng thông (3.10) và dự trữ pha $\text{PM} > 55°$ dưới vòng FOC $20\text{ kHz}$;
- Duy trì độ bền vững $\delta_{\text{rob}} \approx 5\%$ trước sai lệch $\pm 15\%$ khối lượng / $\pm 20\%$ ma sát và giới hạn $T_R$;
- Giữ dự phòng CPU $> 85\%$ trên STM32H723ZGT6 @ 550 MHz (tách riêng D2 SRAM1 cho `TIM8+DMA1 BSRR` và D2 SRAM2 cho `USART1 DMA2 + IDLE`).

## 7.2. 6 Hạng mục nâng cấp phần mềm nhúng và giao diện cho `lqr_enocder`

Bảng 7.1 chi tiết hóa 6 hạng mục triển khai trên `code/STM32/lqr_enocder/` qua mạch tiến hóa `v504` $\to$ `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ **`v518`** (`FLASHED_ON_STM32H723`, đã hoàn tất đồng bộ mô hình Coupled LuGre – Lyapunov 6-DOF, `70/70` C99 SIL + Strict C99 + Clang UBSan PASS và **`8/8` LIVE HIL `COM8` PASS** với `44,0/45,0 µs` tĩnh, `56–57 µs` stream và `DMA1_Stream4 = 23,8 µs`).

**Bảng 7.1: Kế hoạch 6 hạng mục nâng cấp kỹ thuật cụ thể cho phân hệ `code/STM32/lqr_enocder/`**

| Hạng mục | Tệp đích tác động | Giải pháp kỹ thuật chi tiết | Tiêu chí nghiệm thu |
|---|---|---|---|
| **1. Đồng bộ SSOT & Giới hạn cơ khí** *(ĐÃ TRIỂN KHAI `v502`–`v518`)* | `lqr_enc_vib.h/.c`, `thong_so_nhung_stm32.json`, `thong_so_robot.py` | Đồng bộ 2 hồ sơ DH (`134/373/258 mm` vs `131/365/258,6148 mm` CAD), biên $q_2 \in [30^\circ, 130^\circ]$; khóa cứng $T_R = [22{,}5;\; 128;\; 54;\; 30;\; 30;\; 0{,}85]$ & $\tau_{\text{cap}}$ J5 $= 26{,}5\text{ N·m}$, hợp nhất `firmware_v509_unified_ssot` + tinh chỉnh **`J1-D`** (`0,80/1,60`, `v515`–`v518`). | Sai lệch FK Home PC↔MCU $= 0{,}000\text{ mm}$; $0$ cảnh báo quá mô-men (`20/20` PASS), **`16/16` PeakVib PASS**. |
| **2. Vòng kín 6 Encoder 1 kHz, Parallel EKF, `Mode 1U`, `J1-D` & An toàn `v518`** *(ĐÃ ĐẠT `70/70` SIL & `8/8` HIL)* | `lqr_enc_vib.h/.c`, `lqr_enocder/stm/ENCODER/Core/Src/main.c` | Q15 **`4-Row SMLAD (BLK4+blk3)`** + **`silu_neg_lut[513][2]` + `tanh_lut[257][2]` (`6,02 KB`)** + Parallel EKF (`0,16`) + LuGre (`α=0,52`, `k_ep=20`) + Compliance + Tail Drain `160 ms` + `Mode 1U`; **`v518`** tích hợp Dynamic PPR (`0x34/0x35/0xB5`), Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK 11`), `catchup_held_ticks[6]`, cờ `FAULT_ENC_BIT 0x80` & `VIB_FLAG_ENC_STRICT 0x80`, khóa `0 BSy/BRy` & `0` lỗi thiết lập hướng `DIR` (`60.000` khe xung), `5+1` Fault Handlers `0 B` stack. | **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`0` UB)**, `SIL-17` Parity **`0,00210 N·m`** (`0,002102 N·m` tại J2), `ρ_9 = 0,92433 < 0,95`; **`v518` (`FLASHED_ON_STM32H723`)** đạt **`8/8` LIVE HIL `COM8` PASS**: tĩnh **`44,0 µs tĩnh (max 45,0 µs)`**, `0x2A` `60 µs`, stream **`56–57 µs`**, DMA **`23,8 µs`**. |
| **3. Thay `w_trim` bằng DARE-Velocity LQI + ESO bậc 3** *(Lộ trình nâng cấp kế tiếp)* | `lqr_enc_vib.c`, `stm32_deep_lqr_thuphap_6dof.h`, `main.c` | Áp dụng luật (7.2) với bảng $K_{\text{vel}}$ giải từ DARE trên mô hình nhận dạng (7.1); thay DOB mô-men bằng **Linear ESO bậc 3** [6] ($\omega_o = 120\text{–}160\text{ rad/s}$) ước lượng đồng thời $\hat{\omega}_i$ và tổng nhiễu $\hat{d}_{\text{eso},i}$ trực tiếp từ `enc_counts`. | Triệt sai số tĩnh $\le 2$ counts ($\le 0{,}0018^\circ$ ở J3); không vọt lố quá $5\%$ khi tăng tải $+25\%$. |
| **4. Khử rung PA7: Q31 Input Shaper (Tail Drain `160 ms`) + Notch + Campbell** *(ĐÃ XÁC THỰC HIL `COM8`)* | `lqr_enc_vib.h/.c`, `vibration_shaper.py` | Đồng bộ 1:1 `Q31 EI 5%` / `2-Mode` (`= 1LL<<31`), **Biquad Notch DF2T** (`12,252 / 14,539 / 16,600 / 25,790 Hz`), **Campbell Guard** (`10` dải cấm), và **xả đuôi Shaper Tail Drain `160 ms` `0-drift`**. | **`05 VIB 6/6 modes PASS`** + `0x80` roundtrip (`0xF7 ↔ 0x77`, `v518 COM8`); Benchmark `20/20` câu: `RMSE 0,2177` (kiểm chuẩn `0,2142 mm`, `−87,69%` vs `ko_encoder`), `δ_Z 0,0580 mm`, `20/20` PASS. |
| **5. Tối ưu `ITCM 46,88%`, `DMA1_Stream4 23,8 µs` & Live Silicon `v518`** *(ĐÃ NẠP & ĐẠT `8/8` HIL)* | `lqr_enc_vib.c`, `main.c`, `nap_code_lqr_v518.bat` (`mode=UR`), `nap_code_lqr.bat` | Nhân hợp nhất **`4-Row SMLAD (BLK4+blk3)`** + `ITCM_RODATA_REFS = 0` + tăng tốc **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, `−87,5%` vs `v516 190,5 µs`); **`v518`**: `0E/0W -Werror`, **`160.416 B`** (`15,30%` Flash, `SHA256 1FF9BB5E...`), **`ITCM 30.240 B (46,88% ≤ 47,0%)`**, `DTCM 78.064 B (59,56%) / +stk 94.960 B (72,45%, dư 15.632 B tới MPU R6)`, `RAM_D1 4.820 B (1,47%)`, `5+1` Fault `0 B`. | **`v518` (`FLASHED_ON_STM32H723`, `8/8` HIL `COM8`, `91,09 s` JSON / `91,39 s` pytest):** **`44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, `5,91×` vs `v501`), `0x2A` `60 µs`, stream `5/5` **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`), `3/3` ngắt `STOP` (`0` drift). |
| **6. Giao thức `0x2B`/`0x34..37`, `TOPP-RA V5b` & `HMI v2.0` ISA-101** *(ĐÃ ĐẠT `144/144` PYTEST)* | `main.c`, `protocol.py`, `trajectory.py`, `realtime_gon.py`, `views*.py` | **`STREAM_SEQ_LOCK (0x2B)`** + **`32 B + 2,0 ms`** + **`Go-Back-N`** + Dynamic PPR/Soft Limits; `HMI v2.0` **`18` tệp = `24.990 LOC`** (`−46,1%`), `0` Check/Radio/MenuChk, `Segoe UI 10pt`, **`ĐẶT GỐC`**, `144 DPI @ 1280×720 0 px`, **`12/12` `views_charts` `< 10 ms`** (`FFT 3,86 ms`), `3/3` `DoThiKhop < 10 ms`, **LOESS `≤ 4,00 MB`**, `FK(IK) = 2,81×10⁻¹⁶ m`, **`TOPP-RA V5b MeanT = 298,98 s`**. | **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`): `35+52+49` + `8/8` LIVE HIL `COM8` `91,39 s`, `0 failed, 0 skipped, 0 xfailed`); cold import **`protocol 2,76 ms`**, `trajectory 94,63 ms`, **`realtime_gon 48,04 ms`**, `views 7,49 ms`. |

Ma trận KPI chuyển tiếp qua ba tầng kiểm chứng (SIL `v518` $\to$ Live Silicon `v518` `FLASHED_ON_STM32H723` [`8/8` HIL `COM8`, `44,0/45,0 µs` tĩnh / `56–57 µs` stream / `DMA 23,8 µs`] $\to$ Nghiệm thu trên khung robot thật có nguồn lực 45 VDC) được tổng hợp tại Bảng 7.2.

**Bảng 7.2: Ma trận KPI nghiệm thu chuyển tiếp cho hệ lai Hybrid Deep-LQR + Parallel EKF + PA7 trên STM32H723ZGT6 (từ SIL `v518` $\to$ Thực đo Live Silicon `v518` `8/8` HIL $\to$ Nghiệm thu Robot thật)**

| Hạng mục KPI kỹ thuật | Kết quả chốt SIL `v509` $\to$ `v518` (`0x77`) | Thực đo Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` HIL `COM8`) | Mục tiêu tiếp theo (Nghiệm thu Robot thật 45 VDC) | Trạng thái hiện tại |
|---|---|---|---|---|
| **RMSE bám `20/20` câu & ISO 9283** | `v509` JSON: **`0,2177 mm`** (`−84,07%` vs `v504`); kiểm chuẩn 20 câu: **`0,2142 mm`** (`−87,69%` vs `ko_enc`); ISO Track A (`v518`): **`AT = 0,3289`**, `RT = 0,4744`, **`CO = 0,9898`**, `RP = 0,1976`, `ST = 0,0 ms` | **`v518` `06 Stream 5/5 pha PASS` (`COM8`):** **`3.259` khung PVT** (`01_chu_A` [673×3], `05_tu_TAM` [859], `15_cau_HOC` [381]) đạt **`max_step_err = 0`** (`5/5` pha), tổng `71,21 s`, `0` CRC / `0` fatal NACK | Đạt $\le 0{,}35\text{ mm}$ đo lưới quang học/bút thật trên giấy có tải 45 VDC | **ĐẠT SIL & `8/8` HIL `v518`** |
| **Ổn định Lyapunov 6-DOF, Bode & `J1-D`** | **Lyapunov ghép 6-DOF `768` tư thế** (`18,56×`/`11,80×` `z=120`; **`16,81×`/`9,86×` `Mode1U z=0`**, `r_TCP = 4,2170/6,0041 mm`, `RK4 100%`) + Bode `@ 33,3 Hz` $\cos\varphi > 0$ + `J1-D` (`0,80/1,60`, `ρ_9 = 0,92433`, **`16/16` PeakVib PASS**) | **`v518` `04 LQR 9/9`** (`44,0 µs (max 45,0 µs)`) & **`05 VIB 6/6 modes PASS`** (`res_guard = 1000‰`, `0x80` `0xF7 ↔ 0x77`, `0` CRC, ổn định tuyệt đối trên chip) | Xác nhận phổ FFT không có đỉnh `33,3 Hz` trên khung thật | **ĐẠT SIL & `8/8` HIL `v518`** |
| **Biên mô-men hộp số 6 khớp ($\%\;T_R$)** | `Max J3 = 33,02 N·m` (`61,15%`, JSON) / `38,37 N·m` (`71,1%`, 20 câu), `20/20` PASS; ISO Track A: **`J3 = 39,0% T_R`**; ĐK B `+12%`: `50,7% T_R` | Khóa cứng $T_R = [22{,}5;\; 128;\; 54;\; 30;\; 30;\; 0{,}85]$ & $\tau_{\text{cap}}$ J5 $= 26{,}5\text{ N·m}$ trên chip thật `v518` (`42 °C`, `3,350 V`) | $0$ cảnh báo quá tải nhiệt/mô-men chạy liên tục $15\text{ phút}$ | **ĐẠT SIL & `8/8` HIL `v518`** |
| **Chuyển nóng, `PeakVib`, Tail Drain & `70/70` SIL** | `PeakVib = 0,3351` (kiểm chuẩn `0,3115 mm`, `−76,8%` vs `ko_enc`); **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS (`0` UB)** (`SIL-17 = 0,00210 N·m`, `SIL-24/25`, Dynamic PPR, Soft Limits, `FAULT_ENC_BIT 0x80`, khóa `0 BSy/BRy` & `0` lỗi thiết lập hướng `DIR` trên `60.000` khe xung) | `0` giật chuyển `9/9` LQR & `6/6` VIB modes (`v518`); `07` PPR/Soft Limits & `08` `3/3` chu kỳ ngắt `STOP` (`0` drift); NVIC `5` bậc, `IWDG 1.000 ms`, `MPU R3..R6`, `5+1` Fault `0 B` | Đo gia tốc kế MEMS TCP, kiểm định `NACK=11` (`PC0` HIGH) & tích hợp tùy chọn `preprocess_calligraphy_d2` | **ĐẠT `v518` (`70/70` SIL + `8/8` HIL)** |
| **Tài nguyên MCU & Thời gian thực** | **`v518`**: `0E/0W -Werror`, **`160.416 B`** (`15,30%`, `1FF9BB5E...`), **`ITCM 46,88% (30.240 B)`**, `DTCM 59,56% (78.064 B) / +stk 72,45% (94.960 B)`, `RAM_D1 1,47%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B` | **`v518` (`FLASHED_ON_STM32H723`, `91,09 s` JSON / `91,39 s` pytest):** tĩnh **`44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, `5,91×` vs `v501`, biên `11,36×`), `0x2A` **`60 µs`**, stream **`56–57 µs`** (`5,7%`), **DMA `23,8 µs`** (`7,43%`) | Duy trì `0` tràn `TIM6` chạy liên tục `15` phút có tải cơ khí | **ĐẠT `v518` LIVE SILICON (`8/8` HIL)** |
| **Giao thức, `TOPP-RA V5b`, PCB `40/40` & `HMI v2.0`** | **`HMI v2.0` `18` tệp = `24.990 LOC`** (`−46,1%`, `0` Check/Radio/MenuChk, `Segoe UI 10pt`, `ĐẶT GỐC`, `144 DPI 0 px`, `12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, `FK(IK) 2,81×10⁻¹⁶ m`); **`TOPP-RA V5b MeanT = 298,98 s`**; import **`2,76 / 94,63 / 48,04 / 7,49 ms`**; **`144/144 PASS`** | **`v518` `8/8` LIVE HIL `COM8` PASS (`0` CRC / `0` BadLen)**; `PC0` PL d; **PB14 `35/50/70 ms`** (`GPIOB->IDR`); **PCB `40/40` chân PASS**, KiCad `0/0/0/0` | Thử nghiệm cắt nguồn PB14 có tải thực trên khung 18 kg | **ĐẠT `144/144` PYTEST, PCB & `HMI v2.0`** |

## 7.3. Bảng tham số nhúng thực thi trong Firmware `v509`–`v518` Full Hybrid (`0x77`)

Bộ tham số 6 khớp thực thi bằng C99 trong `lqr_enc_vib.c` (khóa SSOT `firmware_v509_unified_ssot`, bảo toàn nhất quán toán học và mở rộng `Mode 1U` + `J1-D` + `4-Row SMLAD` + `DMA1_Stream4` đến bản chốt **`v518`**, $T_s = 1{,}0\text{ ms}$, Encoder `4000 CPR`) được tổng hợp tại Bảng 7.3.

**Bảng 7.3: Bộ tham số nền 6 khớp C99 thực thi trong Firmware `lqr_enocder v509`–`v518` Full Hybrid (`0x77`) (`Parallel EKF α-β-γ` @ $1\text{ kHz}$, `LuGre/Stribeck mềm` & trần bù `25% tau_cap`)**

| Khớp (`N_i`, `°/cnt`) | EKF ($\alpha_{\text{ekf}}$ / $\beta_{\text{ekf}}$ / $\gamma_{\text{ekf}}$) | LuGre ($\tau_c$ / $\tau_s$, N·m · $b_v$, N·m·s/rad) | $v_s$ / $v_\varepsilon$ (rad/s) | $\sigma_0$ (N·m/rad) / $\sigma_1$ (N·m·s/rad) | Trần `25% tau_cap` (N·m) |
|---|---:|---:|---:|---:|---:|
| **J1** (`1:18`, $0{,}00500^\circ$) | $0{,}196654$ / $0{,}021481$ / $0{,}0011439$ | $0{,}480$ / $0{,}620$ · $1{,}850$ | $0{,}035$ / $0{,}018$ | $1\,600$ / $14{,}00$ | $5{,}625$ |
| **J2** (`1:70`, $0{,}00129^\circ$) | $0{,}242884$ / $0{,}033316$ / $0{,}0022385$ | $1{,}850$ / $2{,}300$ · $4{,}200$ | $0{,}030$ / $0{,}014$ | $4\,200$ / $38{,}00$ | $32{,}000$ |
| **J3** (`1:100`, $0{,}00090^\circ$) | $0{,}259106$ / $0{,}037933$ / $0{,}0027236$ | $1{,}420$ / $1{,}780$ · $3{,}100$ | $0{,}028$ / $0{,}012$ | $3\,600$ / $29{,}00$ | $13{,}500$ |
| **J4** (`1:33`, $0{,}00273^\circ$) | $0{,}248004$ / $0{,}035191$ / $0{,}0024472$ | $0{,}360$ / $0{,}455$ · $0{,}680$ | $0{,}040$ / $0{,}020$ | $950$ / $4{,}20$ | $7{,}500$ |
| **J5** (`1:21`, $0{,}00429^\circ$) | $0{,}230574$ / $0{,}030137$ / $0{,}0019275$ | $0{,}240$ / $0{,}305$ · $0{,}320$ | $0{,}045$ / $0{,}022$ | $720$ / $2{,}50$ | $6{,}625$ *(25% của `tau_cap = 26,5`, không phải `25% T_R = 7,5`)* |
| **J6** (`1:1`, $0{,}09000^\circ$) | $0{,}142113$ / $0{,}010886$ / $0{,}0004027$ | $0{,}012$ / $0{,}016$ · $0{,}015$ | $0{,}055$ / $0{,}030$ | $120$ / $0{,}08$ | $0{,}2125$ |

- **6 hằng số chốt `v509` (`firmware_v509_unified_ssot`), Parallel EKF, Compliance & LuGre tách nhánh nhớt (`lqr_enc_vib.c`):**
  - **Parallel EKF (`0x77`):** Thiết kế 2 bước chuẩn SSOT (`λ_d = 0,995` DARE khớp `0,000000` bảng C `γ_base` $\to$ runtime **`LQR_V505_EKF_LAMBDA_D = 0,940`**, **`LQR_V509_EKF_GAMMA_SCALE = 0,60`**, `ρ_obs ≤ 0,9454`, và `LQR_V507_EKF_EV_BLEND = 0,16`: $\dot{q}_{\text{damp},i} = 0{,}84\,\dot{q}_{\text{AB},i} + 0{,}16\,\hat{\omega}_{\text{EKF},i}$), đưa biên pha Bode `@ 33,3 Hz` đạt giảm chấn dương cả 3 trục (`J1 +0,9210`, `J2 +0,5975`, `J3 +0,8192`) và Parity C↔Python `SIL-17 = 0,00210 N·m` (`0,002102 N·m` tại J2).
  - **Bù võng đàn hồi trọng trường (Compliance không gian khớp, đã triệt tiêu quá độ khởi tạo bù võng tĩnh):** Hiện thực hóa trực tiếp trong không gian khớp:

$$q_{\text{comp}} = \operatorname{clip}\left(0{,}985 \cdot K_j^{-1} \cdot g_{6,\text{ref}},\; \pm 0{,}35^\circ\right) \tag{7.4}$$

  với ngưỡng kẹp $\pm 0{,}35^\circ$ ($\pm 0{,}00610865\text{ rad}$), hệ số làm mượt chuyển nóng $\alpha_{\text{comp,lpf}} = 0{,}125$ (`8 ms`), và `pre-seed = 1,0` khi đứng yên lúc bật sẵn (kèm `tau_prev = G(q_init)` và cân bằng tĩnh `250 ms` warm-start), hạ `Mean AT` về `0,6094 mm` và `δ_Z RMS` về `0,0580 mm`.
  - **LuGre/Stribeck mềm tách nhánh nhớt ngoài LPF (đã triệt tiêu bất đối xứng nhánh ma sát nhớt):** Theo phương trình (5.4a)–(5.4b) (`comp_gain = 1,0`), bộ lọc LPF `α_lpf = 0,52` (`LQR_V505_LUGRE_LPF_ALPHA`) **chỉ lọc thành phần Coulomb–Stribeck** ($\tau_{\text{coul}}(v_{\text{eff}})$ với $v_{\varepsilon,\text{eff}} = 1{,}20\,v_{\varepsilon}$; ngoại lệ trục đế `J1-D` dùng $1{,}60\,v_{\varepsilon,1}$, `40 → 800`, $k_{\text{bl},1} = 0{,}80$). Thành phần nhớt tuyến tính $b_v\dot{q}_{\text{ref}}$ (FF) / $b_v v_{\text{dob}}$ (DOB) tách **ngoài LPF** rồi cộng tổng và kẹp $\pm 0{,}25\,\tau_{\text{cap}}$ (`J5 = 6,625 N·m`), đưa `Mean PeakVib` về `0,3351 / 0,4116 mm`.
- **Tài nguyên, `4-Row SMLAD`, `DMA1_Stream4` & Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`):** Ngân sách bộ nhớ bản chốt **`v518`** (`160.416 B` [`15,30%` Flash], **`ITCM 30.240 B [46,88% ≤ 47,0%]`**, `DTCM tĩnh 78.064 B [59,56%]` / tổng **`94.960 B [72,45%]`**, `SRAM1_D2 5.184 B [31,64%]`, `SRAM2_D2 10.304 B [62,89%]`, `RAM_D1 4.820 B [1,47%]`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B`) vượt trọn **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**. Kết quả **`8/8` LIVE HIL `COM8` PASS** trực tiếp trên chip thật (`91,39 s`, `42 °C`, `3,350 V`: tĩnh `0x77` **`44,0/45,0 µs`**, `0x2A = 60 µs`, stream `5/5` **`56–57 µs`**, **`DMA1_Stream4 = 23,8 µs`**, `0x34..0x37` và `3/3` ngắt `STOP` `0` drift) tổng hợp tại Bảng 5.6, Bảng 5.17 và Bảng 7.2.

## 7.4. Đối chiếu tóm tắt Phần cứng PCB 4 lớp ↔ Firmware (`40/40` chân) phục vụ điều khiển LQR

Để bảo đảm vòng kín `v518` Full Hybrid không gặp xung đột chân hay méo pha điện tử trên bo mạch 4 lớp SMT **`robot6dof_shield`** (`99,1 × 99,1 mm`, stackup `JLC04161H-7628`, `161` footprints, `208` nets), Bảng 7.4 tóm tắt 3 hạng mục phần cứng tác động trực tiếp đến vòng điều khiển LQR và an toàn.

**Bảng 7.4: Đối chiếu tóm tắt Phần cứng PCB 4 lớp SMT (`robot6dof_shield`) ↔ Firmware `lqr_enocder` (`40/40` chân) cho phân hệ điều khiển LQR & An toàn**

| Hạng mục cốt lõi phục vụ LQR & An toàn | Thông số xác thực trên `robot6dof_shield` ↔ `main.c`/`.ioc` | Kết luận |
|---|---|---|
| **1. Ánh xạ `40/40` chân, Lọc Encoder & Đệm xung `HBS57`** | Khớp **`40/40` chân** (`6 STEP/DIR/ENA`, `12 ENC TIM1..4,23,24`, `6 ALM`, `PB14`, `PC0`, `PA9/10`; `PB4` kéo xuống `4,7 kΩ < 0,80 V`). Lọc RC `100 Ω + 220 pF` (`f_c = 7,234 MHz / 314,5 kHz`) + lọc số `IC1F=9` (`232,73 ns`); đệm `74HCT245D + 33 Ω` cấp dòng opto `HBS57` **`11,59 mA`** (`Z_src≈58 Ω`, $\Gamma \le 0{,}043$). | **PASS 100%** |
| **2. Khóa phanh 2 tầng cách ly `PB14` & `PC0 E-STOP` (PL d)** | `PB14 → U4 → Q_BRK1 → K_BRK1 (FR120N/PC817) → 2 cuộn phanh 24 VDC (1N5408)`: đóng điện tử `14,5 µs`, ngậm cơ-điện **`11,7–21,5 ms < 70 ms`** (`140u` + kiểm định chống tranh chấp giữ phanh `Cat.1` `SIL-24` + `35/50 ms` + `GPIOB->IDR`); `PC0` không bị `bypass_alarm` che. | **VERIFIED** |
| **3. Kiểm định KiCad 10, `In1.Cu` GND & Cây nguồn `+5V`** | **`0 ERC / 0 DRC / 0 Unconnected / 0 Parity`** (`5/5` QA PASS, `detour = 0,945`); `In1.Cu` GND nguyên khối `8.265,2 mm²` (`84,3%`, `0` cắt rãnh); nguồn `+5V` tải đỉnh `567,7–584,9 mA` (`≤ 29,2%` PTC `2 A`), sụt áp `36,3 mV` và TVS `SMBJ6.8A` (`V_RWM = 5,80 V`). | **PASS 100%** |

*Ghi chú:* Bảng kiểm toán đầy đủ `7` phân hệ điện học và chứng minh chi tiết xem tại Mục 5.4 và Bảng 5.6 của Thuyết minh Tổng hợp.

## 7.5. Quy trình nghiệm thu thực nghiệm 4 giai đoạn trên robot thật

Để loại bỏ rủi ro va chạm cơ khí khi nạp lần đầu lên cánh tay robot 18 kg:

- **Giai đoạn 1 — Kiểm chứng Live HIL & `DWT` không nguồn lực (`v518` `FLASHED_ON_STM32H723` — ĐÃ ĐẠT `8/8` LIVE HIL `COM8` PASS):** Tắt nguồn 45 VDC động cơ, xác minh chiều 6 encoder, `E-STOP` (`PC0`), `PB14` (`35/50/70 ms`, `SIL-24`), NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack và `SIL-25`. Bản chốt **`v518`** (`70/70` SIL+UBSan) đã nạp trực tiếp qua `nap_code_lqr_v518.bat` (`mode=UR`) và hoàn tất **`8/8` LIVE HIL `COM8` PASS (`91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`, `0` CRC / `0` BadLen / `0` fatal NACK)**. Thực đo chip xác nhận `04 LQR 9/9` (`44,0/45,0 µs`), `05 VIB 6/6` + `0x80` roundtrip (`0xF7 ↔ 0x77`), `06 Stream 5/5` (`3.259` PVT, `max_step_err = 0`, `56–57 µs`, `0x2A = 60 µs`, **`DMA1_Stream4 = 23,8 µs`**), `07` PPR/Soft Limits (`0x34..0x37`) và `08` kiểm thử ngắt `STOP` đa chu kỳ (`3/3`, `0` drift, Bảng 5.17).
- **Giai đoạn 2 — Nhận dạng thực nghiệm $\tau_{\text{drv},i}, K_{s,i}$ từng khớp độc lập (J6 $\to$ J5 $\to$ J4 $\to$ J1 $\to$ J3 $\to$ J2):** Kích xung bước nhỏ ($\pm 3°\text{–}5°$, vận tốc giới hạn $20\%$) trong chế độ `BYPASS`, ghi log cặp `(commanded_steps, encoder_counts)` ở $1\text{ kHz}$ để nhận dạng chính xác hằng số trễ $\tau_{\text{drv},i}$ của từng driver HBS57 và phổ rung FFT thực tế (xác nhận lại vị trí các mode `12,252 / 14,539 / 16,600 / 25,790 Hz` trên khung nhôm thật).
- **Giai đoạn 3 — Đóng vòng kín `LQR_ENCODER` tăng dần hệ số ($k_{\text{scale}}: 0{,}25 \to 0{,}50 \to 0{,}80 \to 1{,}00$):** Chạy các quỹ đạo chuẩn từ kho chữ thật (`chu_x`, `a, b, c, d, h`, nét ngang – dọc – vòng tròn) với bút dạ/bút lông trên giấy có lưới tọa độ $1\text{ mm}$, so sánh trực tiếp sai số bám encoder và chất lượng nét vẽ giữa 3 chế độ `BYPASS` vs `LQR_NOENC` vs `LQR_ENCODER + Notch`.
- **Giai đoạn 4 — Kiểm thử độ bền vững tải và tình huống khẩn cấp:** Treo thêm tải phụ $250\text{–}500\text{ g}$ tại cổ tay J5 (tăng tải $\sim 20\text{–}25\%$), kích hoạt mất kết nối USB/COM đột ngột và nhấn `E-STOP` giữa lúc tay máy đang hạ tốc độ cao để xác nhận phanh PB14 khóa cứng với độ sụt đầu bút thực đo $\approx 0\text{ mm}$.

---

# KẾT LUẬN VÀ KIẾN NGHỊ

Chuyên đề đã hoàn thành chuỗi nghiên cứu khép kín từ động lực học phi tuyến 6-DOF, thiết kế LQR/LQI rời rạc (CARE/DARE), giải mã Deep LQR v6 đến xác minh silicon firmware vòng kín `lqr_enocder` (`v504` $\to$ `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ **`v518`**):

- **Cơ sở toán học, lõi 2 khối lượng thống nhất & cân bằng Pareto:** LQI rời rạc ($1\text{ kHz}, T_d = 1{,}2\text{ ms}$) đạt ổn định chặt trên 6 khớp ($\text{GM} \ge 18{,}95\text{ dB}$, $\text{PM} \ge 57{,}60^\circ$, bền vững tải $\pm 30\%$) trong cửa sổ $\alpha_{QR} \in [0{,}5\times, 2{,}0\times]$. Toàn bộ mô phỏng vòng kín LQR 6-DOF được hợp nhất thành 1 lõi 2 khối lượng (`−925 LOC`, `100,84 s → 12,06 s` compute [`8,36×`, tổng vẽ `9/9` hình `14,11 s`], tái kiểm Đợt 5 khớp `45/45` khóa `100%`, **Coupled Implicit-Exponential LuGre** `ρ_max = 0,992231`, `max(ΔE) ≤ 0`, `c_phantom = 0`). Trong 6 họ kiến trúc, **Hybrid Deep-LQR + DOB + PA7** đạt điểm Pareto tối ưu (đường viền $0{,}4672\text{ mm}$, độ gợn $0{,}872\text{ N·m/ms}$ mượt hơn `14,9×` LQR & `21,1×` SMC, `0/6` khớp bão hòa, đỉnh J3 $\le 48{,}0\%\;T_R$).
- **Huấn luyện Deep LQR v6 (75 kịch bản MuJoCo v2):** Phiên chốt `V6_S57_NVIDIAA1_463` ($67\,619{,}3\text{ tỷ}$ bước) đạt RMSE $0{,}3859\text{ mm}$ ($0{,}2777\text{ mm}$ trên 64/64 bài thư pháp), đỉnh J3 $22{,}0\text{ N·m} < T_N$ và sụt phanh PB14 $0{,}0000\text{ mm}$.
- **Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`), Lyapunov ghép 6-DOF & `HMI v2.0`:** Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `SHA256 1FF9BB5E...`, **`ITCM 46,88% [30.240 B]`**, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B`, **`70/70` SIL+UBSan**, `J1-D 0,80/1,60`, `ρ_9 = 0,92433`) hoàn tất trọn bộ **`8/8` LIVE HIL `COM8` PASS (`91,39 s`, `42 °C`, `3,350 V`)**. Thực đo chip đạt tĩnh `0x77` **`44,0/45,0 µs`** (`4,4%`, `5,91×` vs `v501`, biên `11,36×`), `0x2A = 60 µs`, stream `5/5` pha **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`), **`DMA1_Stream4 = 23,8 µs`** (`−87,5%` vs `v516`), `0x34..0x37` và `3/3` ngắt `STOP` (`0` drift). Hệ đạt giảm chấn dương Bode `@ 33,3 Hz` cả 3 trục, **Lyapunov ghép 6-DOF `768` tư thế** (`z = 120 mm`: `18,56× / 11,80×`, `r_UUB = 3,768 / 5,258 mm`; **`Mode1U z = 0 mm`: `16,81× / 9,86×`**, `RK4 100%`) và ISO 9283 Track A (`AT = 0,3289 mm`, `CO = 0,9898 mm`, `ST = 0,0 ms`, `J3 = 39,0% T_R`). Đối chiếu `ko_encoder → v518` giảm RMSE **`−86,23%`** (ĐK A) / **`−80,35%`** (ĐK B) trên `20/20` câu & `34/34` chữ mẫu. Phần mềm **`HMI v2.0` ISA-101** đạt `18` tệp (**`24.990 LOC`**, `−46,1%`, `12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, **`TOPP-RA V5b MeanT = 298,98 s`**), **`144/144 PASS`** và PCB `40/40` chân chuẩn PL d (Bảng 5.6, 5.15–5.17, 7.2, 7.4).
- **Kiến nghị bước kế tiếp:** (1) kéo `PC0` E-STOP HIGH trên bàn thử nghiệm thật để xác thực trực tiếp `NACK = 11` (Soft Limits non-bench) và đo thực nghiệm FRF bằng gia tốc kế MEMS; (2) nghiệm thu Giai đoạn 2–4 trên khung robot thật có nguồn lực 45 VDC; (3) triển khai luật DARE-Velocity LQI + ESO bậc 3 (Mục 7.1) và tích hợp tùy chọn thuật toán tiền xử lý `preprocess_calligraphy_d2` đã kiểm định in-RAM vào luồng vận hành thực tế.

---

# TÀI LIỆU THAM KHẢO

[1] B. Siciliano, L. Sciavicco, L. Villani, and G. Oriolo, *Robotics: Modelling, Planning and Control*, Springer-Verlag London, 2009.  
[2] M. W. Spong, S. Hutchinson, and M. Vidyasagar, *Robot Modeling and Control*, 2nd ed., John Wiley & Sons, 2020.  
[3] B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Dover Publications, 2007.  
[4] K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, 2nd ed., Princeton University Press, 2021.  
[5] S. Skogestad and I. Postlethwaite, *Multivariable Feedback Control: Analysis and Design*, 2nd ed., John Wiley & Sons, 2005.  
[6] J. Han, "From PID to Active Disturbance Rejection Control," *IEEE Transactions on Industrial Electronics*, vol. 56, no. 3, pp. 900–906, Mar. 2009.  
[7] E. Todorov, T. Erez, and Y. Tassa, "MuJoCo: A physics engine for model-based control," *Proc. IEEE/RSJ Int. Conf. Intelligent Robots and Systems (IROS)*, pp. 5026–5033, 2012.  
[8] STMicroelectronics, *STM32H723xE/G 32-bit Arm Cortex-M7 550 MHz MCU Datasheet (DS13313)* and *Reference Manual (RM0468)*, 2024.  
[9] Harmonic Drive LLC / SE, *CSF Series Component Sets & Housed Units (CSF-17-100-2UH)* and *Harmonic Planetary HPG-14A Series Engineering Catalog*, 2024.  
[10] Leadshine Technology Co., Ltd., *HBS57 Hybrid Servo Drive Hardware & Tuning Manual (20 kHz Vector FOC, 400–51200 PPR)*, 2023.  
[11] ISO 13849-1:2023, *Safety of machinery — Safety-related parts of control systems — Part 1: General principles for design (PL d)*; ANSI/ISA-101.01-2015, *Human Machine Interfaces for Process Automation Systems*.  
[12] W. E. Singhose, W. P. Seering, and N. C. Singer, "Residual vibration reduction using vector diagrams to generate shaped inputs," *ASME Journal of Mechanical Design*, vol. 116, no. 2, pp. 654–659, 1994 *(cơ sở bộ tạo dạng xung EI 5% trong PA7)*.  
[13] J.-J. E. Slotine and W. Li, *Applied Nonlinear Control*, Prentice-Hall, 1991 *(cơ sở điều khiển trượt thích nghi ASMC và ổn định Lyapunov)*.  
[14] D. Q. Mayne, J. B. Rawlings, C. V. Rao, and P. O. M. Scokaert, "Constrained model predictive control: Stability and optimality," *Automatica*, vol. 36, no. 6, pp. 789–814, 2000; H. Pham and Q.-C. Pham, "A new approach to time-optimal path parameterization based on reachability analysis (TOPP-RA)," *IEEE Transactions on Robotics*, vol. 34, no. 3, pp. 645–659, 2018.  
[15] Trường Đại học Bách khoa — Đại học Đà Nẵng, *Quy chuẩn trình bày Báo cáo Kỹ thuật và Đồ án Tốt nghiệp Đại học*, 2026.  
[16] Hồ sơ mã nguồn và dữ liệu thực nghiệm Đồ án Tốt nghiệp Robot 6-DOF (kho mã nguồn dự án): `thong_so_robot_ctay_rb_new5.json`, `bang_dh_tu_3d.csv`, `thong_so_robot.py`, `00_chuan_thong_so_va_bo_cuc.json`, `thong_so_nhung_stm32.json` (`firmware_v509_unified_ssot`), `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb`, `COLAB_V6_AUTO_DA_MAY.ipynb`, `03_KET_QUA_CHOT_V6/`, `lqr_enc_vib.h/.c` (`v502`–`v518` Full Hybrid `0x77`, `FLASHED_ON_STM32H723`, `70/70` SIL+UBSan, `8/8` LIVE HIL `COM8`), `nap_code_lqr_v518.bat` (`mode=UR`), `nap_code_lqr.bat`, `optimization_20_phrases_results.json`, `hil_verification_results.json`, `phan_tich_lqr_datn.py`, `ket_qua_phan_tich_lqr.json`, cùng bộ nghiên cứu tham chiếu `tài liệu tham khảo/AI/bộ điều khiển/LQR` và `DK quỹ đạo`.  
[17] ISO 9283:1998, *Manipulating industrial robots — Performance criteria and related test methods*, International Organization for Standardization, Geneva, 1998 *(tiêu chuẩn kiểm định độ chính xác quỹ đạo `AT`, độ lặp lại quỹ đạo `RT`, độ vọt góc gập `CO`, độ lặp lại tư thế `RP` và thời gian xác lập `ST`)*.  
[18] C. Canudas de Wit, H. Olsson, K. J. Åström, and P. Lischinsky, "A new model for control of systems with friction," *IEEE Transactions on Automatic Control*, vol. 40, no. 3, pp. 419–425, Mar. 1995 *(mô hình ma sát động học LuGre và tính thụ động tiêu tán vi trượt)*.  
[19] H. K. Khalil, *Nonlinear Systems*, 3rd ed., Prentice-Hall, 2002 *(Định lý 4.18 về ổn định bị chặn đều tối hậu — Uniformly Ultimately Bounded, UUB)*.  
[20] Bộ môn Cơ điện tử — Khoa Cơ khí, Trường Đại học Bách khoa, Đại học Đà Nẵng (Võ Như Thành, Lê Hoài Nam, Đặng Phước Vinh, Ngô Thanh Nghị, Phạm Anh Đức et al.), *Chuyên khảo Toán học Hệ thống Phi tuyến, Chứng minh Ổn định Lyapunov và 35 Định lý Cốt lõi trong Điều khiển Robot (Định lý 2.5 RBFNN-SMC UUB, Định lý 3.3 LQG/EKF Joseph Form, Định lý 6.2 NDO-FOSMC UUB)*, Đà Nẵng, 2026.
