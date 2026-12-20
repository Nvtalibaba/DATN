# TÓM TẮT TỔNG HỢP

Thuyết minh tổng hợp này trình bày theo mạch nhân quả khép kín quá trình mô hình hóa động lực học, thiết kế và chứng minh ổn định bộ điều khiển **Deep-LQR v6 phản hồi 6 Encoder Quadrature ×4 (`4000 CPR`)** kết hợp **Parallel EKF**, **bù ma sát LuGre/Stribeck tách nhánh nhớt ngoài LPF**, **giảm chấn theo vận tốc `Mode 1U` triệt hunting J1 `−95,4%`**, hiệu chỉnh biên **`J1-D`** (`0,80/1,60`, `16/16` PeakVib PASS) và **bù độ võng đàn hồi tĩnh TCP**. Chuỗi phát triển tiến hóa liên tục qua **`v504 → v507 → v509 → v510 → v513 → v514 → v515 → v516 → v518 Full Hybrid (0x77)`**. Bản chốt hiện hành **`v518`** đã nạp trực tiếp trên silicon thật (**`FLASHED_ON_STM32H723`**, `ROBOT_APP_VERSION = 518`, `550 MHz`, `42 °C`, `3,350 V`), đạt `ENCODER.bin = 160.416 B` (`Flash 15,30%`, `SHA256 1FF9BB5E...375CDA74`), `ITCM = 30.240 / 64.512 B (46,88% ≤ 47,0%)`, `DTCM tĩnh = 78.064 B (59,56%)` / tổng `+stack+heap = 94.960 B (72,45%)` (dư `15.632 B` tới `MPU R6 1 KB`), `RAM_D1 = 4.820 B (1,47%)` và `ITCM_RODATA_REFS = 0`. Toàn bộ `5+1` Fault Handlers chiếm `0 B` stack, `0` lỗi/cảnh báo `-Werror`, `0 .f64`, `0` hot Flash veneers, `0 BSy|BRy` & `0` vi phạm thiết lập `DIR` trên `60.000` khe xung DMA, và vượt trọn **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS**. Trong phiên nghiệm thu **`8/8 PASS` LIVE HIL `COM8 @ 460.800 bps` (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK)**, `WCET` tĩnh DWT `0x77 / 0x07 / 0x57 / 0x00` hạ xuống **`44,0 / 44,0 / 44,0 / 44,0 µs`** (`max = 45,0 µs`, `rx_diag = 43–44 µs`, `4,4%` CPU @ `1 kHz`, nhanh **`5,91×`** vs `v501 260 µs`, dự phòng **`11,36× / 500 µs`**). Ở chế độ tải động, 6-trục PVT Q46 `0x2A` đạt **`60 µs`**, `5/5` pha streaming `0x26` (`3.259` khung, `max_step_err = 0`) đạt **`56–57 µs`** (`5,7%`, nhanh **`5,70×`** vs `v501 325 µs`), và **`DMA1_Stream4 fill_max = 23,8 µs (7,43% CPU, giảm −87,5% vs v516 190,5 µs)`**, cùng xác thực `0x34..0x37` (Dynamic PPR / Opt-in Soft Limits) và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift). Hai chuyên đề mô phỏng đồng bộ (`S1 = 11,06 s` wall / `11,87 s` step_sum, `0` skyhook, đồng bộ `M_ctrl`; `S2 = 14,11 s` wall / `12,06 s` compute; tái kiểm Đợt 5 khớp **`45/45` khóa `100%`** & **`22/22` PNG `300 DPI`**), đối chiếu `ko_encoder` vs `lqr_ko_ecoder` vs `lqr_enocder (v518)`, **`HMI v2.0`** (`18` tệp = **`24.990 LOC`**, **`TOPP-RA V5b MeanT = 298,98 s`**), kiểm toán PCB `40/40` và đánh giá **ISO 9283:1998** trên **`20/20` câu 6D + `34/34` chữ mẫu** được tổng hợp thống nhất trong 7 chương.

Các kết quả định lượng chủ chốt từ dữ liệu SSOT đo thật và kiểm định độc lập gồm:

- **Mô hình vật lý thật & chuẩn hóa `DISC-01..08` (Chương 1–2):** Kết cấu gồm **$29$ chi tiết CAD**, tổng khối lượng **$17{,}9933\text{ kg}$** ($15$ chi tiết Al 6061-T6 $5{,}2213\text{ kg}$ + $14$ thiết bị mua ngoài $12{,}7720\text{ kg}$), dẫn động `6× HBS57` (`20 kHz FOC`, vi bước `4000 PPR` khớp `1:1` encoder `4000 CPR`), chuẩn hóa 2 hồ sơ DH (`134/373/258 mm` thực tế vs `131/365/258,6148 mm` CAD), kẹp cứng $T_R = [22{,}5;\; 128{,}0;\; 54{,}0;\; 30{,}0;\; 30{,}0;\; 0{,}85]\text{ N·m}$ (`tau_cap` J5 `= 26,5 N·m`), và chuỗi phanh từ `PB14` **`35 / 50 / 70 ms`**.
- **Deep-LQR v6, Lõi LuGre ẩn ghép nối (`S2`), Parallel EKF 2 bước & Lyapunov UUB `768` tư thế (Chương 3):** Pipeline `S2` rút thời gian tính toán **`100,84 → 12,06 s` (`8,36×`; tổng gồm vẽ `9/9` PNG 300 DPI = `14,11 s`, kiểm chứng đồng bộ Đợt 5 khớp `45/45` khóa)**, gom **`−925 LOC`** 3 lõi 2-mass thành 1 lõi **Coupled Implicit-Exponential LuGre + Schur** duy nhất (`max|diff| = 9,15×10⁻²⁰ rad`, `ρ_max = 0,992231 < 1,0`, J6 `1,1092 → 0,5283`, `J_link_eff,6 = 2,0×10⁻⁶ kg·m²`, `0/199` Nyquist flips, `max(ΔE) = −3,00×10⁻¹⁷ J ≤ 0`, `c_phantom = 0`). Cụm 8 GPU Colab (`67.619,3 tỷ` bước `1 ms`) giảm RMSE **$113{,}4\times$** trên `75` bài MuJoCo v2 (`43,7602 → 0,3859 mm`, `64/64` bài TB `0,2777 mm`, đỉnh J3 `22,0 N·m < T_N`). Dưới `±15%` tải × `±20%` ma sát, Hybrid đạt danh định `0,5593 mm` / TB `0,5709 mm` / max `0,6664 mm` (`+19,2%`, `contour = 0,4672 mm`, `TV_τ = 0,8724 N·m/ms` mượt hơn `15×` LQR và `21×` SMC, `J3 ≤ 48,0% T_R`). Trên ISO 9283 (`30` chu kỳ), tách rõ **Track A `HYBRID_V509_STM32 (v518)`** (**`AT = 0,3289 mm`**, `RT = 0,4744 mm`, **`CO = 0,9898 mm`**, `RP = 0,1976 mm`, `ST = 0,0 ms`, `TV = 0,275 N·m/ms`, **`J3 = 39,05% T_R`**) vs **Track B `LQR_DARE_REF`** (`AT = 0,3283 mm`, `CO = 0,7479 mm`, `RP = 0,2887 mm`, `ST = 336,1 ms`, `J3 = 51,71% T_R`). EKF 2 bước (`λ_d = 0,995` thiết kế khớp `0,000000` bảng C → runtime `0,940 × 0,60` giữ `ρ_obs ≤ 0,9454`) giảm nhiễu J3 TB `20,97 dB` (`TV −98,16%`, `0,0 ms` trễ), LuGre mềm giảm stick-slip `−82,89%` (`0,0244 mm`, `−96,66%` chattering). **Lyapunov UUB 6-DOF ghép `768` tư thế** (`0` sàn `0,30·T_R`, $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m}$) đạt **$18{,}56\times / 11{,}80\times$** tại $z = 120\text{ mm}$ (`r_TCP = 3,768 / 5,258 mm`) và mở rộng hồ sơ bàn viết thực **`STM32_v518_Mode1U_z0`** ($z = 0\text{ mm}$, $\alpha = 2{,}008\text{ s}^{-1}$, $\tau_{\text{decay}} = 498{,}0\text{ ms}$) đạt **$16{,}81\times$ @ 5% & $9{,}86\times$ @ 10%** (`r_TCP = 4,2170 / 6,0041 mm`, `RK4 100%`), Parity `SIL-17 = 0,00210 N·m`.
- **Dao động (`01..09`), `225/225` tư thế, FRF Collocated `L_coll`, Lyapunov 24 trạng thái, MC `5.000` mẫu & Module 09 (Chương 4):** Pipeline `S1` (`01..09`) tối ưu từ **`139,12 → 11,06 s` wall (`11,87 s` step_sum, tăng tốc `12,58×`, kiểm chứng đồng bộ Đợt 5)**, cắt ròng **`−1.127 LOC`** (`_vib_core.py`), **`0` skyhook**, đầy đủ **`−1,0·τ_el`**, đồng bộ **`M_ctrl = diag(M_link) + [J_arm[:5], 0.0]`** (`Kp/Kd/Ki` J2–J5 khớp `6/6` FW `v518`), chuẩn hóa `L_coll` và khử Oracle P2. Phổ 6 mode `12,252–223,669 Hz`; nâng vi bước `4000 PPR` giảm gợn **`−19,78 dB`**; PA7 giảm **`−97,02%`** rung dư (`0,0229 mm`, `−99,23%` tại `±20%`, lưu ý sai số tĩnh `e_ss ≈ 0,079 mm` do vùng chết rơ `7'` + Stribeck trước khi bật bù tĩnh Module 09); 3 chữ `A / Đ / X` giảm RMS **`−93,85% / −91,60% / −91,95%`** (TB **`−92,47%`**); `PA7 2-Mode EI 5%` cố định đạt **`225/225` tư thế `< 5%`** (Max `2,18%`, biên `2,29×`). FRF Bode collocated `Td = 1,2 ms` cắt đỉnh TCP **`−51,19 / −71,54 / −18,45 dB`** và giữ biên pha/biên độ **`J1 78,50° / 5,23 dB`** (`Mode 1U`: **`46,37° / 12,90 dB`**), **`J2 77,56° / 10,01 dB`**, **`J3 89,24° / 9,11 dB`** (`100%` bảo toàn PM/GM). **Lyapunov 24 trạng thái** `4/4` tư thế + `8/8` đỉnh **`100% PASS`** (`max Re = −5,8622 s⁻¹`, `ρ = 0,994155`, **`ISS(1×) = 2,3635 mm`** tại tâm viết); **Monte Carlo `5.000` mẫu** đạt **`< 0,50 mm: 100,0%`**, **`< 0,15 mm: 89,06%`** tổng đỉnh (`4.453/5.000`, `88,96%` rung AC; Unshaped `1,3016 / 1,2743 mm` → PA7 `0,0577 / 0,0969 mm`), Sobol 7 yếu tố hợp lệ (`sum(S1) = 0,0829 ≤ 1,0`). **Module 09** bù võng tĩnh giảm `RMS 0,9280 → 0,0145 mm (−98,44%)`; Hình thoi ISO 9283 `C1 → C4 (v518)` đạt **`AT 2,0018 → 0,6171 mm (−69,17%)`**, **`CO_xy 1,0200 → 0,1500 mm (−85,29%)`**, **`RMS_Z 1,2655 → 0,0570 mm (−95,50%)`**, **`vib −43,97%`**, `ST_ac = 55,0 ms` (khử Oracle P2 `12'`: `AT = 0,9309 mm`, `CO_xy = 0,3311 mm`, `RMS_Z = 0,3345 mm`).
- **Firmware `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`), `HMI v2.0` (`24.990 LOC`), `TOPP-RA V5b` & PCB `40/40` (Chương 5–6):** Bản chốt **`v518`** (`ENCODER.bin = 160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `nap_code_lqr_v518.bat`; song hành mốc lịch sử `v509 = 158.368 B [SHA256 9394EF81...]`) vượt **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan (`0` UB)** (`SIL-17 = 0,00210 N·m`, `ρ_9 = 0,92433`, `16/16` PeakVib PASS). Trên silicon thật `COM8`, `v518` đạt **`8/8 PASS` LIVE HIL (`91,39 s` pytest)**: `WCET` tĩnh `0x77` **`44,0/45,0 µs`**, `0x2A` **`60 µs`**, stream `5/5` pha **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`), **`DMA1_Stream4 = 23,8 µs` (`−87,5%`)**, `0x34..0x37` và `3/3` ngắt `STOP` (`0` drift). Mạch PCB 4L SMT khớp **`40/40` chân** (`0` ERC/DRC/Parity). **`HMI v2.0`** tinh gọn còn **`18` tệp = `24.990 LOC` (`−46,1%`)**, `0` Check/Radio/MenuChk, `144 DPI @ 1280×720 0 px cắt`, **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (**`FFT 3,86 ms`**), **Banded LOESS `≤ 4,00 MB`**, **`FK(IK) = 2,81×10⁻¹⁶ m`**, cold import `protocol 2,76 ms / realtime_gon 48,04 ms / trajectory 94,63 ms / views 7,49 ms`, và **`TOPP-RA V5b`** đạt `20/20` câu **`MeanT = 298,98 s`**. Kiểm thử Pytest đạt **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + **`8/8` LIVE HIL**, `0 failed, 0 skipped, 0 xfailed`, `CACHE_JUNK = 0`); đối chiếu `ko_encoder (v461)` → `lqr_enocder (0x77)` giảm **`RMSE_3D 1,5204 → 0,2094 mm (−86,23%)`** và **`dZ_RMS 959,38 → 59,53 µm (−93,79%)`**.

---

# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT

Các ký hiệu toán học, thông số động lực học và chữ viết tắt chuyên ngành sử dụng thống nhất trong toàn bộ thuyết minh tổng hợp được tổng hợp tại Bảng 0.1.

**Bảng 0.1: Danh mục ký hiệu toán học và chữ viết tắt chính sử dụng trong thuyết minh**

| Ký hiệu / Viết tắt | Đơn vị / Loại | Ý nghĩa kỹ thuật |
| :--- | :---: | :--- |
| $q, \dot{q}, \ddot{q}$ | $\text{rad}, \text{rad/s}, \text{rad/s}^2$ | Véc-tơ vị trí, vận tốc và gia tốc góc 6 khớp trong hệ tọa độ Denavit–Hartenberg |
| $q_m, q_L, \theta$ | $\text{rad}$ | Góc phía rotor động cơ (quy dẫn sau hộp số) và góc phía khâu tải trong mô hình 2 khối lượng |
| $M(q), C(q,\dot{q}), G(q)$ | $\text{kg}\cdot\text{m}^2, \text{N}\cdot\text{m}$ | Ma trận quán tính $6\times 6$, ma trận Coriolis–ly tâm và véc-tơ mô-men trọng lực |
| $J_{\text{arm},i}, J_{m,i}, J_{\text{link,eff}}$ | $\text{kg}\cdot\text{m}^2$ | Quán tính rotor quy dẫn ($N_i^2 J_{m,i}$, với $J_{m,i} \equiv J_{r,i}$ là quán tính rotor) và quán tính khâu hiệu dụng ($J_{\text{link,eff},6} = 2{,}0\times 10^{-6}$) |
| $r_{J,i}$ | — | Tỷ số lệch quán tính tải/động cơ khớp $i$: $r_{J,i} = M_{ii}(q) / J_{\text{arm},i}$ |
| $K_s, k_{\text{eff,series}}$ | $\text{N}\cdot\text{m/rad}$ | Độ cứng xoắn thuần hộp số (`ks_gearbox`) và độ cứng nối tiếp toàn cụm trục–bích ($1/K_j^{-1}$) |
| $N_i, \eta_i$ | — / % | Tỷ số truyền hộp số khớp $i$: $(18, 70, 100, 33, 21, 1)$ và hiệu suất truyền động |
| $T_N, T_R, T_M$ | $\text{N}\cdot\text{m}$ | Mô-men định mức liên tục, mô-men đỉnh lặp lại (trần khóa cứng datasheet) và mô-men cực đại tức thời |
| $T_s, T_d, T_{\text{osc}}$ | $\text{s}$ | Chu kỳ lấy mẫu ($1{,}0\text{ ms}$), trễ vòng số tổng ($T_d = 1{,}2\text{ ms}$) và chu kỳ dao động tắt dần ($T_{\text{osc}} = 81{,}669\text{ ms}$ tại Mode 1) |
| $Q, R, P, K$ | — | Ma trận trọng số trạng thái LQR, trọng số điều khiển, nghiệm Riccati và ma trận độ lợi hồi tiếp |
| $K_p, K_d, K_i$ | — | Độ lợi tỷ lệ, đạo hàm và tích phân của luật phản hồi LQI / PD rời rạc trên từng khớp |
| $Q_{\text{notch}}$ | — | Hệ số phẩm chất của bộ lọc khía Biquad Notch DF2T (mặc định $Q_{\text{notch}} = 4{,}5\text{–}5{,}0$, phân biệt với ma trận $Q$ của LQR) |
| $\rho(A_{\text{cl}}), \alpha_{\text{sys}}$ | — / $\text{s}^{-1}$ | Bán kính phổ ma trận vòng kín rời rạc ($\rho < 1$) và tốc độ suy giảm mũ Lyapunov ghép nối 6-DOF |
| $\text{GM}, \text{PM}, f_{\text{gc}}$ | $\text{dB}, \text{độ}, \text{Hz}$ | Biên dự trữ biên độ, biên dự trữ pha và tần số cắt biên độ vòng hở trên đồ thị Bode |
| $S_{\text{peak}}, T_{\text{peak}}$ | $\text{dB}$ | Đỉnh hàm độ nhạy $S_{\text{peak}} = \sup_\omega \lvert{S(j\omega)}\rvert$ và đỉnh hàm độ nhạy bù $T_{\text{peak}} = \sup_\omega \lvert{T(j\omega)}\rvert$ |
| $f_k, \zeta, V(\omega,\zeta)$ | $\text{Hz}, \text{—}, \%$ | Tần số dao động riêng modal bậc $k$, hệ số tắt dần và hàm độ nhạy rung dư bộ tạo dạng xung |
| $\delta_Z, \delta_{3\text{D}}$ | $\text{mm}$ | Độ võng đàn hồi tĩnh đầu bút TCP theo phương đứng $Z$ và tổng không gian 3D do trọng lực $K_j^{-1}g_6(q)$ |
| $\kappa_d$ | — | Hệ số khuếch đại biên độ nhiễu đầu vào bị chặn khi đánh giá biên ổn định đầu vào–trạng thái ISS |
| $S_1, S_T, \rho_s$ | — | Chỉ số độ nhạy toàn cục Sobol bậc 1, tổng bậc (Saltelli) và hệ số tương quan hạng Spearman |
| AT / CO / RT / RP | $\text{mm}$ | Chỉ tiêu ISO 9283: độ chính xác đường đi, sai số đường viền, độ lặp lại đường đi và độ lặp lại vị trí |
| CARE / DARE | Viết tắt | Phương trình đại số Riccati liên tục / rời rạc (*Continuous/Discrete Algebraic Riccati Equation*) |
| CRC / NACK | Giao thức | Mã kiểm tra dư vòng CRC-16/CCITT-FALSE (`0x29B1`) và mã phản hồi từ chối gói tin (`NACK`) |
| DH / CAD | Chuẩn | Hệ tham số động học Denavit–Hartenberg và mô hình thiết kế cơ khí số hóa (*Computer-Aided Design*) |
| DMA / MCU / MPU / NVIC / ISR | Nhúng | Truy cập bộ nhớ trực tiếp (`TIM8+DMA1`, `UART DMA2`), vi điều khiển, đơn vị bảo vệ bộ nhớ, bộ ngắt ưu tiên và ISR |
| DOB / ESO | Viết tắt | Bộ quan sát nhiễu tải (*Disturbance Observer*) / Bộ quan sát trạng thái mở rộng (*Extended State Observer*) |
| EKF | Viết tắt | Bộ lọc Kalman mở rộng song song (*Parallel Extended Kalman Filter*) khử nhiễu vận tốc encoder |
| FOC | Viết tắt | Điều khiển dòng điện véc-tơ tựa từ thông 20 kHz bên trong Driver HBS57 (*Field-Oriented Control*) |
| FRF | Viết tắt | Hàm đáp ứng tần số (*Frequency Response Function*, $H(j\omega)$) đánh giá cộng hưởng collocated |
| HIL / SIL | Viết tắt | Kiểm thử vòng kín phần cứng thật (*Hardware-in-the-Loop*) / kiểm thử mã nhúng C99 (*Software-in-the-Loop*) |
| HMI / ISA-101 | Chuẩn | Giao diện người–máy (*Human–Machine Interface*) thiết kế theo chuẩn hiển thị công nghiệp ANSI/ISA-101 |
| IK / FK | Động học | Bài toán động học nghịch giải tích 8 nghiệm (*Inverse Kinematics*) và động học thuận (*Forward Kinematics*) |
| ISO 9283 | Chuẩn | Tiêu chuẩn quốc tế đánh giá độ chính xác và độ lặp lại cánh tay robot công nghiệp (*ISO 9283:1998*) |
| ISS / UUB | Viết tắt | Ổn định đầu vào–trạng thái (*Input-to-State Stability*) và ổn định bị chặn đều tối hậu (*Uniformly Ultimately Bounded*) |
| ITCM / DTCM | Bộ nhớ | Bộ nhớ kết nối chặt lệnh (64 KB) và dữ liệu (128 KB) không chờ trạng thái trên STM32H723 |
| KTE / MKE | Viết tắt | Sai số truyền động động học Harmonic Drive (*KTE*) và tỷ trọng động năng modal theo khớp (*MKE*) |
| LOESS / FFT / LUT | Xử lý số | Làm mượt hồi quy cục bộ theo dải (*Banded LOESS*), biến đổi Fourier nhanh (*FFT*) và bảng tra hoạt hóa (*Look-Up Table*) |
| LPF / RMS | Xử lý số | Bộ lọc thông thấp bậc 1 (*Low-Pass Filter*) và giá trị hiệu dụng trung bình bình phương (*Root Mean Square*) |
| LQR / LQI | Viết tắt | Bộ điều khiển toàn phương tuyến tính / có khâu tích phân (*Linear Quadratic Regulator / Integrator*) |
| LuGre | Mô hình | Mô hình ma sát động học lông bàn chải (*Lund–Grenoble*) mô tả hiệu ứng Stribeck và dính–trượt |
| MLP / RNE | Viết tắt | Mạng nơ-ron đa tầng dư (*Residual MLP*) và thuật toán động lực học ngược Newton–Euler đệ quy |
| PA7 | Cấu hình | Phương án chống rung tổng hợp: S-Curve 7 pha + EI 5% + Biquad Notch DF2T + LQR-Encoder |
| PCB / SMT · ERC / DRC | Phần cứng | Bo mạch in 4 lớp dán bề mặt và kiểm tra quy tắc điện học (*ERC*) / quy tắc thiết kế mạch (*DRC*) |
| PD | Bộ điều khiển | Bộ điều khiển tỷ lệ – đạo hàm cổ điển (*Proportional–Derivative*) làm mốc đối chứng cơ sở |
| PL d | Chuẩn | Mức hiệu năng an toàn chức năng loại d theo ISO 13849-1 (ngắt cứng E-STOP PC0, phanh từ PB14) |
| PPR / CPR | $\text{xung/vòng}$ | Độ phân giải vi bước / đĩa quang ($1000\text{ PPR}$) và độ phân giải quadrature $\times 4$ ($4000\text{ CPR}$) |
| PVT | Giao thức | Gói nội suy quỹ đạo Vị trí – Vận tốc – Thời gian (*Position–Velocity–Time*, lệnh `0x26 / 0x2A`) |
| RMSE | $\text{mm}$ | Sai số quân phương trung bình (*Root Mean Square Error*) đo độ chính xác bám quỹ đạo đầu bút |
| SMLAD | Lệnh DSP | Lệnh SIMD nhân–cộng song song 2 cặp 16-bit trên ARM Cortex-M7 tăng tốc mạng MLP Q15 |
| SSOT | Quy chuẩn | Nguồn sự thật duy nhất (*Single Source of Truth*) đồng bộ dữ liệu giữa CAD, mô phỏng, firmware và thuyết minh |
| TCP | Hình học | Điểm tác động đầu bút lông (*Tool Center Point*) gắn tại đầu khâu cuối sau khoảng dịch $d_6$ |
| TOCTOU | An toàn | Lỗi tranh chấp thời điểm kiểm tra – sử dụng (*Time-of-Check to Time-of-Use*) trong ngắt đa ưu tiên |
| TOPP-RA | Thuật toán | Quy hoạch quỹ đạo tối ưu thời gian theo tham số đường đi (*Time-Optimal Path Parameterization*) |
| WCET / DWT | µs / Phần cứng | Thời gian thực thi trường hợp xấu nhất đo bằng bộ đếm chu kỳ phần cứng DWT trên Cortex-M7 |
| ZV / ZVD / EI | Bộ lọc | Bộ tạo dạng xung triệt rung bậc 0 (*ZV*), bậc 1 (*ZVD*) và siêu không nhạy sai lệch tần số (*EI 5%*) |

---

# CHƯƠNG 1: TỔNG QUAN HỆ THỐNG ROBOT 6 BẬC TỰ DO VIẾT THƯ PHÁP VÀ ĐỘNG LỰC TÍCH HỢP LQR-ENCODER – PHÂN TÍCH DAO ĐỘNG

## 1.1. Đặt vấn đề và kế thừa kiến trúc đồ án

Hệ thống cánh tay robot công nghiệp 6 bậc tự do (6-DOF Articulated Manipulator, cấu trúc 6R cổ tay cầu đồng quy [1, 2]) ứng dụng viết thư pháp đặt ra yêu cầu đồng thời về độ chính xác hình học cao trong không gian 3D, độ trơn liên tục của nét bút lỏng và khả năng vận hành bền bỉ trên phần cứng thực tế. Trên nền tảng kiến trúc 6 chương đã xây dựng ở phiên bản thử nghiệm trước (`bản nháp.docx`), hệ thống hoàn thiện chuỗi công nghệ cốt lõi gồm kết cấu nhôm 6061-T6 và bài toán động học thuận – nghịch giải tích $8$ nghiệm cấp femtomet ($< 10^{-15}\text{ m}$). Hệ thống đồng thời tích hợp bộ lập lịch chu trình $3$ pha ($d_1 \to d_2 \to d_3$) theo S-Curve $C^2$ kết hợp Quaternion SLERP, mạch công nghiệp `robot6dof_shield`, firmware `STM32H723ZGT6` [10] và giao diện HMI theo chuẩn `ISA-101` [14].

Tuy nhiên, khi triển khai chạy thực tế trên cánh tay robot thật tổng khối lượng **$17{,}9933\text{ kg}$** ($29$ chi tiết CAD thực tế) với chiều dài cổ tay tới đầu ngòi bút $d_6 = 258{,}0\text{ mm}$, kiến trúc điều khiển vòng hở phát xung truyền thống (PC phát lệnh vị trí $\to$ STM32 phát xung `STEP/DIR` $\to$ Driver `HBS57` tự khép vòng nội) bộc lộ hai giới hạn vật lý cốt lõi không thể khắc phục nếu chỉ tinh chỉnh quỹ đạo đơn lẻ:

- **1. Dao động cơ học và hiện tượng rung lắc – gằn khớp trên phần cứng thật:** Khớp đế K1 (`GT85C 18:1`) có tỷ số lệch quán tính lên tới **$r_{J,1} = J_{L,1}/(N_1^2 J_{m,1}) = 62{,}25$** tại tư thế viết chuẩn và tăng vọt đến **$147{,}57$** khi vươn xa (vượt xa ngưỡng $5\text{–}10$ của truyền động chính xác), làm toàn cánh tay rung lắc ngang tần số thấp (Mode 1 biến thiên trong dải $7{,}962\text{–}19{,}095\text{ Hz}$, danh định $12{,}252\text{ Hz}$ tại tư thế viết) mỗi khi tăng tốc hoặc dừng nét. Trong khi đó, hai khớp chịu tải trọng lực lớn là khớp vai K2 (`SD64 70:1`, khe hở $5\text{–}12\text{ arcmin}$) và khớp khuỷu K3 (`CSF-17-100-2UH 100:1`, độ cứng phi tuyến 3 đoạn $K_1 \to K_3$, sóng hài sai số truyền động KTE bậc $2\times/4\times$, ma sát Stribeck/stick-slip) xuất hiện tiếng kêu "ặc ặc" và rung dư đầu bút gây nhòe nét mực tại góc cua.
- **2. Thiếu vòng phản hồi động lực học cấp hệ thống trên vi điều khiển trung tâm:** Driver `HBS57` chỉ tự khép vòng độc lập trên từng trục đơn lẻ mà không biết ma trận quán tính ghép nối $M(q)$, mô-men trọng lực thay đổi mạnh theo tư thế $G(q)$ (tại Home $G_2 = 15{,}13\text{ N·m}$, $G_3 = 15{,}03\text{ N·m}$), lực Coriolis – li tâm, độ xoắn đàn hồi hộp số hay độ võng tĩnh của cánh tay. Do đó, sai số động lực học sau hộp số và nhiễu tải chéo giữa các trục không được bù chủ động.

Xuất phát từ thực tiễn đó, nhánh tích hợp **`lqr_enocder`** (tiến hóa **`v504 → v507 → v509 → v510 → v513 → v514 → v515 → v516 → v518 Full Hybrid — 0x77`**) hợp nhất hai chuyên đề vào cùng chu kỳ `1 kHz`. Chuyên đề thứ nhất xây dựng bộ điều khiển **Deep-LQR v6** 5 tầng phản hồi 6 Encoder kết hợp **Parallel EKF**, **LuGre tách nhánh nhớt**, giảm chấn **`Mode 1U`**, hiệu chỉnh **`J1-D`** và chứng minh **Lyapunov UUB** (Chương 3). Chuyên đề thứ hai triển khai phân tích dao động 6-DOF, **bản đồ `225` tư thế – FRF Bode**, **Lyapunov 24 trạng thái / Monte Carlo `5.000` mẫu**, **bù độ võng tĩnh TCP** và **PA7** (Chương 4), rồi hiện thực hóa trên Firmware `v518` – `HMI v2.0` (`TOPP-RA V5b`) – PCB `40/40` và nghiệm thu ISO 9283 (Chương 5–6).

---

## 1.2. Đặc tả kết cấu vật lý thật và thông số phần cứng chính hãng

Mô hình cơ khí chuẩn của robot (`canh_tay_robot_6dof.SLDASM` / `thong_so_robot_ctay_rb_new5.json` [18]) gồm đúng **$29$ chi tiết vật lý** với tổng khối lượng **$17{,}9933\text{ kg}$**, phân tách thành đế cố định Link 0 nặng $1{,}2641\text{ kg}$ và $6$ khâu chuyển động Link 1..6 nặng $16{,}7292\text{ kg}$ (gồm $15$ chi tiết gia công nhôm hợp kim **Al 6061-T6** có $\rho = 2\,700\text{ kg/m}^3$, $E = 68{,}9\text{ GPa}$, nặng $5{,}2213\text{ kg}$; và $14$ thiết bị mua ngoài gồm động cơ, hộp giảm tốc, phanh từ $24\text{ VDC}$ và đầu bút lông, nặng $12{,}7720\text{ kg}$). Bảng 1.1 tổng hợp cấu hình truyền động và thông số cơ – điện chính hãng của toàn bộ $6$ khớp đã kiểm chứng theo datasheet nhà sản xuất [9, 13] (tỷ số lệch quán tính $r_{J,i}$ tính tại tâm vùng viết chuẩn, đồng bộ `1:1` với `bang_thong_so_6khop.csv` [18]).

**Bảng 1.1: Tổng hợp thông số cơ lý, động cơ và hộp giảm tốc chính hãng của cánh tay robot 6-DOF (17,9933 kg, 29 chi tiết)**

| Khớp / $m_i$ (kg) | Động cơ bước vòng kín (`4000 CPR`) | Hộp giảm tốc & $N_i$ | Độ cứng $K$ / Khe hở (Datasheet) | $J_{\text{arm},i}$ ($\text{kg}\cdot\text{m}^2$) / $r_{J,i}$ (Tâm viết) | Mô-men giới hạn Datasheet / Mô phỏng (N·m) |
| :---: | :--- | :--- | :--- | :---: | :---: |
| **J1**<br>7,5042 | YAKO **YK257EC80E1** ($2{,}2\text{ N·m}$, $520\text{ g}\cdot\text{cm}^2$) | Li-Ming **GT85C** ($18:1$, 1 cấp, bạc đạn chéo) | Cao (DIN 6); Backlash $\le 1'$; $\eta > 98\%$ | 0,018050 / **62,25** | Tải cao / 22,5 |
| **J2**<br>1,0470 | Rtelligent **60AM30ED** ($3{,}0\text{ N·m}$, $690\text{ g}\cdot\text{cm}^2$) | ServoBox **SD64** ($70:1$, 2 cấp hành tinh) | $3{,}78\text{–}5{,}16\times 10^4\text{ N·m/rad}$; BL $5\text{–}12'$; $\eta \ge 94\%$ | 0,346920 / **3,44** | Khung 64 mm / 128,0 |
| **J3**<br>4,7463 | JMC **57J1880EC-1000** ($2{,}0\text{ N·m}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **CSF-17-100-2UH** ($100:1$, $0{,}68\text{ kg}$) | $K_{1..3}=1{,}0/1{,}4/1{,}6\times 10^4\text{ N·m/rad}$; BL $0$; Lost $\le 1{,}5'$ | 0,597000 / **0,90** | $T_N=24$, $T_R=54$, $T_M=108$ / 110,0 |
| **J4**<br>2,3141 | JMC **57J1880EC-1000** ($2{,}0\text{ N·m}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **HPG-14A-33** ($33:1$, $0{,}8\text{ kg}$) | $K_1=0{,}47\times 10^4\text{ N·m/rad}$; Backlash $< 3'$ (BL3) | 0,056628 / **0,37** | $T_N=10$, $T_R=30$, $T_M=63$ / 41,5 |
| **J5**<br>1,0767 | JMC **57J1880EC-1000** ($2{,}0\text{ N·m}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **HPG-14A-21** ($21:1$, $0{,}8\text{ kg}$) | $K_1=0{,}47\times 10^4\text{ N·m/rad}$; Backlash $< 3'$ (BL3) | 0,022932 / **0,46** | $T_N=8{,}8$, $T_R=30$, $T_M=63$ / 26,5 |
| **J6**<br>0,0409 | YAKO **YK257EC56E1** ($1{,}2\text{ N·m}$, $280\text{ g}\cdot\text{cm}^2$) | **Direct Drive** ($1:1$, đầu kẹp bút lông) | Trục cứng Ø8 mm; Backlash $0$; $\eta = 100\%$ | 0,000028 / **0,07** | $1{,}2$ tĩnh / 0,85 động |

*Ghi chú biến thiên tỷ số lệch quán tính $r_{J,i}$ theo tư thế SSOT (`thong_so_vat_ly_dao_dong_6dof.json`):* tại **tâm vùng viết chuẩn** $r_J = [62{,}25;\; 3{,}44;\; 0{,}90;\; 0{,}37;\; 0{,}46;\; 0{,}07]$ (Bảng 1.1); tại tư thế **Home** $r_J = [44{,}46;\; 4{,}00;\; 0{,}87;\; 0{,}38;\; 0{,}46;\; 0{,}07]$; và tại tư thế **Duỗi cực đại** (`R = 713,8 mm`) $r_J = [147{,}57;\; 6{,}66;\; 0{,}87;\; 0{,}38;\; 0{,}46;\; 0{,}07]$.

Các thiết bị điện tử trung tâm gồm: **$6$ driver bước vòng kín Leadshine `HBS57`** [13] (DSP 32-bit điều khiển véc-tơ FOC chu kỳ `50 µs` / `20 kHz`, nguồn công suất $45\text{–}54\text{ VDC}$, dòng đỉnh $8{,}0\text{ A}$, tần số xung vào tối đa $200\text{ kHz}$, cấu hình DIP vi bước $4000\text{ PPR}$ tại `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`), và **vi điều khiển `STM32H723ZGT6`** [10] (ARM Cortex-M7 $550\text{ MHz}$, DP-FPU IEEE-754, L1 Cache $32+32\text{ KB}$, $564\text{ KB}$ SRAM ECC gồm $64\text{ KB}$ ITCM và $128\text{ KB}$ DTCM, bộ tăng tốc phần cứng **CORDIC** & **FMAC**, cùng $6$ bộ Timer đếm Quadrature Encoder TI12 ×4 độc lập).

---

## 1.3. Chuẩn hóa minh bạch 8 nhóm sai lệch thông số (DISC-01 đến DISC-08) cho phiên bản `lqr_enocder`

Để đảm bảo tính nhất quán tuyệt đối giữa hồ sơ CAD, mô phỏng động lực học MuJoCo, firmware STM32 và báo cáo tổng hợp cuối (khắc phục hoàn toàn các sai khác lịch sử từ bản nháp đầu), toàn bộ $8$ điểm chênh lệch đã được kiểm toán và chốt quy chuẩn chung tại Bảng 1.2 [18].

**Bảng 1.2: Bảng chuẩn hóa 8 nhóm sai lệch thông số (`DISC-01..08`) áp dụng thống nhất trên nhánh `lqr_enocder`**

| Mã | Mức độ | Hiện trạng sai lệch giữa các tài liệu / nhánh mã | Quy chuẩn chốt cho hệ thống tích hợp `lqr_enocder` |
| :---: | :---: | :--- | :--- |
| **DISC-01** | Cao | 3 bộ DH lịch sử: bản nháp cũ (`130/320/360/136 mm`), CAD `new5` (`131/330/365/258,6148 mm`) và hiệu chuẩn thực (`134/330/373/258 mm`); cấu hình DH mặc định trong `thong_so_robot.py` từng sót số cũ. | **Vá `thong_so_robot.py :: D_MM, DH_PROFILES["file_default"]` về `134/373/258 mm`**; duy trì rõ **2 hồ sơ DH**: thực tế `d=(134,0,0,373,0,258) mm` vs CAD `131/365/258,6148 mm` ($\Delta d_1=+3$, $\Delta d_4=+8$, $\Delta d_6=-0{,}6148\text{ mm}$), bỏ bộ `136 mm`. |
| **DISC-02** | Cao | Bảng thông số cũ của bản nháp gốc và nhánh `lqr_ko_ecoder` tính theo $400\text{ STEP/vòng}$ ($S_1=20\text{ STEP/}^\circ$), dễ nhầm với $1000\text{ PPR}$ đĩa quang và $4000\text{ CPR}$ quadrature. | Chốt đồng bộ **$4000\text{ STEP/vòng}$** trên cả Python & Firmware (`LQR_MOTOR_STEPS_PER_REV = LQR_ENC_COUNTS_PER_REV = 4000`), tỷ lệ $1:1$ lệnh–encoder ($S = [200;\; 777{,}78;\; 1111{,}11;\; 366{,}67;\; 233{,}33;\; 11{,}11]\text{ STEP/}^\circ$). |
| **DISC-03** | Cao | Giới hạn mô-men `LQR_TAU_LIMIT_NM` (`[22,5; 128; 110; 41,5; 26,5; 0,85] N·m`) vượt $T_N/T_R$ datasheet của `CSF-17-100` ($T_N=24$, $T_R=54\text{ N·m}$) và `HPG-14A-33` ($T_R=30\text{ N·m}$) [9]. | **Kẹp cứng $T_R$ datasheet trong Firmware `v502–v518`**: `[22,5; 128; 54; 30; 30; 0,85] N·m` (`tau_cap` J5 `= 26,5 N·m`, trần LuGre `25%` = `6,625 N·m`); 20 câu ISO 9283 giữ đỉnh J3 **`33,02 N·m (61,15% T_R)`**, `20/20 TR_safe`. |
| **DISC-04** | Cao | Ở $4000\text{ PPR}$, trần DDA $50\text{ kHz}$ chỉ đạt $12{,}5\text{ rps}$ ($750\text{ RPM}$) nên J3 mặc định $13{,}9\text{ rps}$ ($55{,}6\text{ kHz}$) bị kẹp nếu không dùng PVT $200\text{ kHz}$; preset cũ $50/125\text{ rps}$ ($7500\text{ RPM}$) phi vật lý. | Áp dụng giới hạn an toàn nguồn $45\text{–}54\text{ VDC}$ (`SAFE_MOTOR_RPS_45V` / `LQR_OMEGA_SAFE_45V`), kẹp tự động theo `50 kHz` (DDA — `TOPP-RA V5b` giữ `J3 ≤ 47,99 kHz`) hoặc `200 kHz` (PVT); loại bỏ hoàn toàn chỉ số $7500\text{ RPM}$ khỏi báo cáo cuối. |
| **DISC-05** | Trung bình | Hành trình $q_2$ khác nhau giữa robot thật `[30°, 130°]`, bản nháp / header LQR `[0°, 150°]`, và MuJoCo `[−90°, 90°]` quanh tư thế lắp CAD. | Nêu tường minh phép ánh xạ $q_{\text{DH}} = q_{\text{CAD}} + \theta_{\text{offset}}$ ($\theta_{\text{offset}}=[0; 97{,}5; -25{,}5; 0; -72; 0]^\circ$) và lý do thu hẹp vùng an toàn `[30°, 130°]` chống va bàn trên robot thật. |
| **DISC-06** | Trung bình | Khác biệt giữa tần số cục bộ J3 (`16,60 Hz`), mode 1 bản nháp (`6,56 / 7,92 Hz`), `v500` cũ (`7,116 / 9,764 Hz`) và Modal vùng viết mới (`12,252 / 14,539 / 25,790 Hz`). | **Đồng bộ 1:1 lên Firmware `v501–v518`** từ `firmware_v509_unified_ssot`: mặc định `fn1=12,252`, `fn2=14,539`, `fn3=25,790`, `j3=16,600 Hz`; song song `EI 5%` + `2-Mode PA7` (`17` tap, *crossfade* `32 ms`, Tail Drain `160 ms`), Notch `Q=4,5`, Campbell `10` dải & `0x77`. |
| **DISC-07** | Trung bình | `new5.json` và chú thích header ghi nhầm mã hộp số J4 là `HPG-14A-11 (1:33)`; K3 bản lắp thực là `CSF-17-100-2UH` ($0{,}68\text{ kg}$), đôi lúc ghi `-2XH`; comment Python ghi họ `57HSE2.2N/3N`. | Chuẩn hóa tên đúng `HPG-14A-33` cho J4, `CSF-17-100-2UH` (lõi chung `-2XH`) cho J3, và bảng ánh xạ chính xác mã động cơ CAD với họ Step-Servo $1000\text{ PPR}$. |
| **DISC-08** | Thấp | CAD `new5` có $29$ chi tiết ($2$ cụm phanh $0{,}4\text{ kg}$, tổng $17{,}9933\text{ kg}$, lệch $0{,}1\text{ g}$ ở Link 1 so với Python), còn bản nháp cũ ghi $24$ chi tiết và PCB 4 lớp $212\times 158\text{ mm}$. | Thống nhất theo CAD `new5` ($29$ chi tiết, $17{,}9933\text{ kg}$), phanh Fail-Safe `PB14` (`70 ms`, kiểm định chống tranh chấp giữ phanh `Cat.1` tại ca `SIL-24`) và đồng bộ **PCB 4 lớp SMT `robot6dof_shield` (`99,1 × 99,1 mm`, `40/40` chân, Mục 5.4)**. |

---

## 1.4. Kiến trúc nội dung 7 Chương của Thuyết minh Tổng hợp cuối

Cuốn thuyết minh tổ chức theo trình tự nhân quả khép kín *(Mô hình hóa $\to$ SSOT `firmware_v509_unified_ssot` $\to$ Hiện thực hóa Firmware/HMI/PCB $\to$ Nghiệm thu & Kết luận)* gồm $7$ chương:
- **Chương 1:** Tổng quan hệ thống Robot 6-DOF, đặc tả phần cứng thật và chuẩn hóa $8$ sai lệch thông số (`DISC-01..08`).
- **Chương 2:** Kiến trúc tích hợp $4$ tầng (`HMI v2.0` ISA-101 $\leftrightarrow$ UART CRC-16 `0x2B, 0x30..0xB7` $\leftrightarrow$ Firmware `STM32H723ZGT6 v518` $\leftrightarrow$ `6× HBS57 20 kHz FOC`) và nguyên lý tách băng thông triệt tiêu hunting.
- **Chương 3:** Thiết kế & đánh giá **Deep-LQR v6**, CARE/DARE, độ nhạy Q/R Bryson, đối chiếu `6` họ kiến trúc, **ISO 9283 (`30` chu kỳ), Parallel EKF 2 bước, LuGre tách nhánh nhớt và chứng minh Lyapunov UUB (`z = 120 mm` & `STM32_v518_Mode1U_z0`)**.
- **Chương 4:** Phân tích dao động 6-DOF (`M_ctrl` đồng bộ FW `v518`), lựa chọn **PA7**, **Lyapunov 24 trạng thái & Monte Carlo `5.000` mẫu**, **bản đồ `225/225` tư thế – FRF Bode (Module `08`)**, **bù độ võng tĩnh TCP – Backlash – LuGre (Module `09`)** và ánh xạ $1:1$ sang Firmware.
- **Chương 5:** Hiện thực hóa Firmware **`STM32H723ZGT6 v518`** (`ENCODER.bin = 160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers `0 B`, `DMA1_Stream4 = 23,8 µs`, `4-Row SMLAD` `BLK4+blk3`, cặp bảng tra `silu_neg_lut[513][2]` + `tanh_lut[257][2]` `6,02 KB`, `0` hot Flash veneers, NVIC `5` bậc, `IWDG 1.000 ms`, `MPU R3..R6`, `Mode 1U`, `J1-D`, `0x34..0x37`, `catchup_held_ticks[6]`, `STATUS 0x80`), phần mềm **`HMI v2.0` ISA-101 Light 4 Tab (`18` mô-đun = `24.990 LOC`, `12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, `TOPP-RA V5b`)** và **Kiểm toán PCB 4L SMT ↔ Firmware `40/40` (Mục 5.4)**.
- **Chương 6:** Kiểm thử độc lập (Pytest **`144/144 PASS`**, `136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + `8/8` LIVE HIL, `0 failed, 0 skipped, 0 xfailed`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS `v518`**) và xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8` `91,39 s`, tĩnh `44,0/45,0 µs`, `0x2A` `60 µs`, stream `56–57 µs`, `DMA 23,8 µs`, `0x34..0x37`, `3/3` chu kỳ ngắt `STOP` `0` drift). Chương này đồng thời trình bày **Benchmark `20` câu ISO 9283**, đối chiếu `ko_encoder` vs `lqr_ko_ecoder` vs `lqr_enocder (v518)`, phân tầng `4` nhóm + `34/34` chữ mẫu & `S1..S5`, và tiến hóa `14` phiên bản `v500 → v518`.
- **Chương 7:** Kết luận tổng hợp, đóng góp khoa học – kỹ thuật, các tồn tại trung thực và hướng phát triển tiếp theo.

---

# CHƯƠNG 2: KIẾN TRÚC TÍCH HỢP HỆ THỐNG 4 TẦNG CHO ROBOT 6-DOF LQR-ENCODER VÀ CHỐNG RUNG

## 2.1. Tổng quan kiến trúc phân tầng 4 lớp (4-Tier Architecture)

Khác với các mô hình robot học thuật chạy vòng kín trực tiếp từ máy tính PC qua cổng nối tiếp (dễ mất ổn định do jitter hệ điều hành Windows từ $5$ đến $20\text{ ms}$), hệ thống tích hợp `lqr_enocder` phân định nghiêm ngặt trách nhiệm theo **kiến trúc 4 tầng thời gian thực cứng – mềm kết hợp** (Bảng 2.1). Tầng máy tính đảm nhiệm tính toán quỹ đạo ngoại tuyến/bán thời gian thực và giám sát HMI không chặn; toàn bộ vòng phản hồi đóng 6 trục, lọc chống rung thời gian thực, phát xung cứng không jitter và khóa an toàn được đặt hoàn toàn trong vi điều khiển `STM32H723ZGT6` và tầng công suất `HBS57`. Kiến trúc 4 lớp (**PC HMI ISA-101 $\leftrightarrow$ UART DMA CRC-16 $\leftrightarrow$ STM32H723 ITCM/DTCM $\leftrightarrow$ Shield 4 lớp SMT `robot6dof_shield` & `6× HBS57`**) được minh họa gắn liền với giao diện 4 Tab tại **Hình 5.1a**, sơ đồ kiến trúc – bộ nhớ tại **Hình 5.2** và kiểm toán phần cứng `40/40` chân tại **Mục 5.4**.

**Bảng 2.1: Phân định chức năng, chu kỳ thực thi và ranh giới an toàn của kiến trúc tích hợp 4 tầng**

| Tầng | Thành phần thực thi | Nhiệm vụ kỹ thuật cốt lõi | Chu kỳ / Tần số vận hành | Ranh giới độ tin cậy & An toàn |
| :---: | :--- | :--- | :---: | :--- |
| **Tầng 1** | **PC Python `HMI v2.0`** (`realtime_gon.py` + `trajectory.py`) | Giao diện chuẩn `ISA-101` (`6` nhóm chức năng bố trí gọn trên **4 Tab độc lập**, `0` Check/Radio/MenuChk, `Segoe UI 10pt`, `144 DPI @ 1280×720 0 px cắt`, `0` `scipy`/`openpyxl`, nút `ĐẶT GỐC`, Mục 5.3 & Hình 5.1a–5.1b), ĐHT/ĐHN **`2,81×10⁻¹⁶ m < 10⁻¹⁵ m`** + chặn ngoài SO(3), lập lịch **`TOPP-RA V5b`** (`MeanT = 298,98 s`, `J3 ≤ 47,99 kHz`), lượng tử hóa `0` trôi xung, bơm cửa sổ trượt (`QUEUE_CAP=64`), `12/12` `views_charts` FULL-BLIT `< 10 ms` (`FFT 3,86 ms`), `3/3` `DoThiKhop < 10 ms`, LOESS `≤ 4,00 MB`. | Giao diện $100+\text{ FPS}$ (`< 10 ms`); Lưới lệnh $\Delta t = 2\text{–}20\text{ ms}$ | Lớp phi an toàn (`Non-Safety`): chỉ điều phối & giám sát; rút nóng COM tự khóa `#4b5563`. |
| **Tầng 2** | **Giao thức nhị phân UART** (`protocol.py` $\leftrightarrow$ DMA UART1) | Khung `8+N` byte (`SOF 0xA5 0x5A`, `CRC-16/CCITT-FALSE 0x29B1`), tốc độ `460.800 bps` (hỗ trợ tới `2.000.000 bps`), bổ sung **`STREAM_SEQ_LOCK (0x2B)`** + **`TX_CHUNK_BYTES = 32 B + 2,0 ms`** (`≤ 64 B` USB) + **`Go-Back-N`** (`NACK=10`), bộ lệnh LQR/Dao động `0x30..0xB3`, **Dynamic PPR (`0x34/0x35/0xB5`)** & **Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK=11`)**. | Độ trễ `p50 = 19,92 ms` (`COM8`); Watchdog truyền thông `200 ms` | Phát hiện $100\%$ lỗi bit/burst $\le 16\text{ bit}$; `0` CRC / `0` BadLen / `0` fatal NACK và `max_step_err = 0` trong **`8/8` LIVE HIL `COM8` `v518`**. |
| **Tầng 3** | **Firmware `STM32H723ZGT6`** (`550 MHz`, **`v518` `0x77`**, `lqr_enc_vib.h/.c`) | Đọc 6 Encoder ×4 64-bit (`±100` vòng), chạy vòng kín **Deep-LQR v6 + Parallel EKF (`0,16`) + LuGre (`α=0,52`) + Mode 1U (`ρ_9=0,92433`, `−95,4%` hunting J1) + `J1-D` + Bù võng TCP**, tối ưu **`4-Row SMLAD` (`BLK4+blk3`)** + `ITCM_RODATA_REFS = 0` + **`silu_neg_lut[513][2]` + `tanh_lut[257][2]` (`6,02 KB`)** (`70/70` SIL+UBSan; **`v518` `FLASHED_ON_STM32H723`: `44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream, `DMA1_Stream4 = 23,8 µs`**), kẹp $T_R$, Q31 `EI 5%`/`2-Mode` (Tail Drain `160 ms`), Notch, Campbell `10` dải, `TIM8+DMA1`. | Vòng LQR-Vib $1\text{ kHz}$ ($1\text{ ms}$); Supervisor $1\text{–}2\text{ kHz}$; DMA slot `2,5–5 µs` | Lớp thời gian thực cứng (`Hard Real-Time`): 0 heap, 0 jitter, **4 lớp chống runaway `±1,5°` + `catchup_held_ticks[6]` + chốt bit `0x80`**, NVIC `5` bậc, `IWDG 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack, `0 BSy/BRy` & `0` DIR setup (`60.000` slot), `PL d PC0`, phanh `PB14` `35/50/70 ms` (`SIL-24`) & tự xóa watchdog (`SIL-25`). |
| **Tầng 4** | **Công suất `6× HBS57` & Cơ khí 6-DOF** | Điều khiển dòng véc-tơ FOC vòng kín nội bằng encoder đuôi motor `1000 PPR` ở `45–54 VDC`, vi bước `4000 PPR` (`1:1` encoder), dẫn động 6 động cơ bước lai & 5 hộp giảm tốc + trục J6 trực tiếp. | Vòng FOC nội `20 kHz` (`50 µs`); Xung vào tối đa `200 kHz` | Dập cộng hưởng trung tần `80–200 Hz`, chống mất bước, báo lỗi phần cứng `ALARM 1..6` cách ly về MCU. |

---

## 2.2. Tầng 1 – Giao diện Python HMI chuẩn ISA-101 và Quy hoạch quỹ đạo TOPP-RA / ZVD / EI

### 2.2.1. Quy chuẩn giao diện vận hành công nghiệp ISA-101

Phần mềm máy tính (`code/STM32/lqr_enocder/python/realtime_gon.py`) được kiến trúc theo tiêu chuẩn **ANSI/ISA-101.01** [14] nhằm tối đa hóa nhận thức tình huống của người vận hành và triệt tiêu sai sót thao tác:
- **Bố cục không thanh cuộn ngang (`Zero-Scrollbar Responsive Dashboard` — `HMI v2.0`):** Giao diện `realtime_gon.py` tổ chức đầy đủ **$6$ nhóm chức năng nghiệp vụ chuẩn `ISA-101`** lên **`4 Tab độc lập`** (Mục 5.3 & Hình 5.1a–5.1b). Cụ thể: Nhóm 1–3 quản lý kết nối COM/CSV, nhập – kiểm tra quỹ đạo $D_2$, lập lịch và chạy tay song song $50/50$; Nhóm 4 điều khiển Robot thật $2\times 4$ gồm `ĐẶT GỐC`, lưới `ENA 1..6` và cấu hình `LQR / Chống rung`; Nhóm 5–6 hiển thị mô phỏng 3D đồng bộ $3$ mô hình (*Lý thuyết – Xung STM32 – Encoder*), `12` đồ thị 2D FULL-BLIT `< 10 ms` (`FFT 3,86 ms`, Min-Max & Banded LOESS `≤ 4,00 MB`) cùng lưới phản hồi `K1..K6` và giám sát `ALARM`. Toàn bộ cây widget loại bỏ sạch `Checkbutton`, `Radiobutton` và `MenuChk` (`0` Check/Radio/MenuChk), chuyển sang **Segmented Toggle / Pill** ISA-101 4 vai, `0` phụ thuộc `scipy`/`openpyxl` và đạt **`0 px` cắt ở `96 / 120 / 144 DPI @ 1280×720`**.
- **Bảng màu công nghiệp tiết chế & tương phản cao:** Nền sáng trung tính `#f8fafc`/`#ffffff`, chữ than đậm `#0f172a` (phông thống nhất **`Segoe UI 10pt`**, bật DPI Awareness Windows); duy nhất nút dừng khẩn cấp **`STOP KHẨN`** dùng màu Đỏ `#dc2626`; trạng thái kích hoạt (`Phanh MỞ`, `ON BẬT`, `ENA BẬT`) dùng Xanh lá trầm `#15803d`; trạng thái tắt/khóa liên động dùng Xám `#4b5563`; lệnh điều hướng sẵn sàng dùng Slate `#334155`. Khi rút nóng cáp USB/COM, toàn bộ nút điều khiển tự động khóa về `#4b5563`.

### 2.2.2. Bộ lập lịch quỹ đạo TOPP-RA / S-Curve $C^2$, Input Shaping và lượng tử hóa 0 trôi xung

Trên không gian nhiệm vụ viết thư pháp, chuỗi điểm nét chữ đầu vào $D_2$ được chuẩn hóa độ dài cung $s \in [0, L_{d2}]$, tách thành chu trình khép kín $3$ pha ($d_1$: Home $\to$ điểm hạ bút; $d_2$: đường viết liên tục; $d_3$: nhấc bút $\to$ Home) với định hướng cổ tay cầu nội suy dọc đường trắc địa **Quaternion SLERP** không gặp khóa gimbal. Quy luật vận tốc dọc đường cong $s(t)$ được xây dựng theo hai cơ chế tối ưu tương thích:
- **Quy hoạch tối ưu thời gian có ràng buộc động học – động lực học (TOPP-RA – Time-Optimal Path Parameterization based on Reachability Analysis [6]):** Chuyển ràng buộc vận tốc, gia tốc và mô-men khớp về bất đẳng thức trên mặt phẳng pha $(s, \dot{s}^2)$:
$$
\tau_{\min}(q) \le M(q)\left(q'(s)\ddot{s} + q''(s)\dot{s}^2\right) + C(q, q'(s))\,q'(s)\dot{s}^2 + G(q) \le \tau_{\max}(q) \tag{2.1}
$$
kết hợp quy luật **TOPP-RA V5b** và **S-Curve $C^2$ Cruise + Corner Look-Ahead** đảm bảo $s''(0) = s''(1) = 0$ và vận tốc liên tục không phanh dừng ở các điểm trung gian của nét viết $d_2$. Trên toàn bộ `20/20` câu thư pháp kiểm chuẩn, bộ lập lịch **`TOPP-RA V5b`** đạt `0` đảo chiều, `0` vượt gia tốc, `0` vượt trần `50 kHz` (`J3 ≤ 47,99 kHz`), `MaxAR = 0,9912`, **`MeanT = 298,98 s`**, với thời gian lập lịch chỉ `116,7 ms` (`01_chu_A`) và `2,032 s` cho cả `20` câu.
- **Tiền định dạng chống rung vòng hở (PC Pre-Shaping ZVD / EI [3, 4]):** Cho phép tích chập đồng bộ bộ lọc ZVD hoặc EI lên tham số $s(t)$ (hoặc chuyển giao xuống bộ Q31 Shaper ngay trên STM32) trước khi lượng tử hóa thành số xung nguyên gửi qua `MOVE` / `PVT_Q46` theo thuật toán bảo toàn tổng tích lũy dư phân số, đảm bảo sai số trôi xung ở cuối chu trình bằng chính xác `[0, 0, 0, 0, 0, 0]` xung.

---

## 2.3. Tầng 2 – Giao thức nhị phân UART 460.800 bps, CRC-16 (`0x29B1`), `STREAM_SEQ_LOCK (0x2B)` và Bộ lệnh mở rộng `0x30..0xB7`

Toàn bộ trao đổi giữa PC (`protocol.py` đồng bộ `v518`, **`1.333` dòng**, kiến trúc giải mã Zero-Allocation `memoryview`, tối ưu khóa luồng bằng `from _thread import allocate_lock` đạt cold-import **`2,76 ms < 5 ms`** và **`STOP SLA = 0,025–0,09 ms << 50 ms`**) và `STM32H723ZGT6` sử dụng định dạng khung nhị phân chuẩn `little-endian` có độ dài $8 + N$ byte ($0 \le N \le 128$, khung tối đa $136\text{ byte}$):

$$
[\text{SOF: 0xA5 0x5A (2B)}] \;\mid\; [\text{CMD (1B)}] \;\mid\; [\text{SEQ (1B)}] \;\mid\; [\text{LEN (2B, } \le 128\text{)}] \;\mid\; [\text{PAYLOAD (0..128 B)}] \;\mid\; [\text{CRC-16 (2B)}] \tag{2.2}
$$

Mã kiểm tra **CRC-16/CCITT-FALSE** (đa thức `0x1021`, giá trị khởi tạo `0xFFFF`, không đảo bit, không XOR cuối, véc-tơ kiểm chuẩn `CRC16("123456789") = 0x29B1`) được tính trên vùng `[CMD .. PAYLOAD]` bằng bảng tra 256 phần tử đặt trong DTCM (`dtcm_crc16_lut[256]`) trên MCU và `binascii.crc_hqx` (C-extension) trên Python.

Để triệt tiêu rủi ro mất hoặc đảo thứ tự gói chuyển động do jitter bộ đệm cầu nối **`USB-UART FT232R`**, tầng truyền vận triển khai khóa tuần tự **`STREAM_SEQ_LOCK (CMD 0x2B)`** kết hợp phân mảnh nhịp **`TX_CHUNK_BYTES = 32 B + 2,0 ms`** (nằm gọn trong khung USB Full-Speed `≤ 64 B`, giúp **giảm lỗi framing `5,2×` từ `334 → 64`** trên `COM8`). Khi `strict_seq_mode` bật, giao thức **`Go-Back-N`** từ chối mọi khung lệch `expected_motion_seq` bằng **`NACK = 10` (`NACK_OUT_OF_ORDER`)**, buộc PC lùi cửa sổ phát lại đúng từ gói hỏng mà không gây trùng bước hay mất phân đoạn (`max_step_err = 0` trên cả `5/5` pha LIVE HIL).

Bên cạnh tập lệnh vận hành nền tảng (`PING 0x01`, `ARM 0x02`, `HOME 0x03`, `MOVE 0x04` 28B, `STOP 0x05`, `STATUS 0x06` 57B, `ACK/NACK 0x07/0x08`, `ENABLE 0x0B`, `PAUSE/RESUME 0x0F/0x10`, `BRAKE 0x12`, `PVT/PVT_BATCH/PVT_Q46 0x26/0x29/0x2A`, `DISCONNECT_POSE 0x2D/0x95` 49B), phiên bản `lqr_enocder (v518)` đồng bộ gói khóa chuỗi **`0x2B`**, lệnh khóa liên động **`CMD_ESTOP_BYPASS (0x14 / 20)`** (cờ `STATUS` byte56 bit7 `0x8A`) và **4 lệnh LQR/Chống rung (`0x30..0xB3`)**. Ngoài ra, hai nhóm lệnh mở rộng **`v515–v518`** gồm **Dynamic PPR (`0x34/0x35/0xB5`)** và **Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK_SOFT_LIMIT = 11`)** được khóa khớp tuyệt đối từng byte (`_Static_assert` trong `main.c`, `lqr_enc_vib.h` và `_FMTS` trong `protocol.py`, Bảng 2.2).

**Bảng 2.2: Đặc tả chính xác bộ lệnh khóa chuỗi (`0x2B`) và mở rộng điều khiển LQR-Encoder / Chống rung / An toàn (`0x30..0xB7`)**

| Opcode (Hex) | Tên gói lệnh / Phản hồi | Chiều & Kích thước Payload | Định dạng struct (`<` little-endian) | Bố cục trường dữ liệu & Ràng buộc kiểm định (Firmware Validator) |
| :---: | :--- | :---: | :---: | :--- |
| **0x14** (`20`) | `CMD_ESTOP_BYPASS` *(v518)* | PC $\to$ MCU (`1 B`) | `<B` | `enable` (`0/1`, chỉ nhận `bool/0/1` ở phía PC). Bật (`1`) chỉ cho phép khi hệ ở trạng thái nghỉ `disarmed/idle`, `driver_mask = 0` và `shaper_tail_ticks_rem = 0` (vi phạm trả `NACK = 2`); tắt (`0`) khi `PC0 = LOW` & ngoài bench cắt tức thời `TIM8` + `stop_now()` trong vùng khóa ngắt, phản ánh qua `STATUS` 57B byte56 bit7 (`0x8A`). |
| **0x2B** | `CMD_STREAM_SEQ_LOCK` | PC $\to$ MCU (`0–2 B`) | rỗng / `<B` / `<BB` | `0 B` hoặc `enable=0` (`0x00 0x00`): tắt khóa chuỗi; `<B` (`start_seq`) hoặc `<BB` (`enable=1, start_seq`): khóa nguyên tử `strict_seq_mode=1` (`expected_motion_seq`). Kết hợp PC gửi **`TX_CHUNK = 32 B + 2,0 ms`** (`≤ 64 B`) & **`Go-Back-N`** khi nhận **`NACK=10`** giảm lỗi framing `5,2×` (`334→64`). |
| **0x30** | `CMD_LQR_CONFIG` | PC $\to$ MCU (`18 B`) | `<BBf6H` | `mode` (`0=OFF, 1=NOENC, 2=PC_PRECOMP, 3=LQR_ENC, 4=LQR_ENC_VIB`); `flags` (`bit0..7`: MLP, TORSION, BACKLASH, PREVIEW, ENC_FB, NOTCH, ZVD, RES_GUARD); `gain_scale` (`float32 ∈ [0,05; 4,0]`); `axis_kp_milli[6]` (`uint16 ≤ 4000`, `1000 = 1,0×`, `0` giữ nguyên `1000`). |
| **0x31** $\to$ **0xB1** | `CMD_LQR_DIAG` $\to$ `RESP_LQR_DIAG` | PC $\to$ MCU (`0 B`)<br>MCU $\to$ PC (`128 B`) | Yêu cầu: rỗng<br>Đáp: `<BBHI30f` | `mode` (`1 B`), `flags` (`1 B`), `wcet_us` (`uint16`, đỉnh thực thi xấu nhất `wcet_max_us` 1 bước 1 kHz, µs), `tick_count` (`uint32`); $5$ mảng $6$ trục `float32`: `tau_nm[6]`, `d_hat_nm[6]` (nhiễu DOB), `enc_err_deg[6]`, `w_trim_deg_s[6]` (hiệu chỉnh vòng ngoài), `vib_rms_deg[6]`. |
| **0x32** | `CMD_VIB_CONFIG` | PC $\to$ MCU (`20 B`) | `<BBH4f` | `shaper_mode` (`0=OFF, 1=ZV, 2=ZVD, 3=EI [mặc định], 4=2MODE [17-tap], 5=NOTCH`); `flags` (`0x01=NOTCH, 0x02=SHAPER, 0x04=RES_GUARD, 0x08=ADAPTIVE`, boot `0x07`; mở rộng `0x10=COMPLIANCE, 0x20=LUGRE_FRIC, 0x40=EKF_VEL [0,16]` $\to$ `0x77`; **`0x80=VIB_FLAG_ENC_STRICT`**); `reserved` ($Q\times 100$, `0→4,5`); mặc định `12,252 / 14,539 Hz`, $\zeta=0{,}035$, *crossfade* `32 ms`. |
| **0x33** $\to$ **0xB3** | `CMD_VIB_DIAG` $\to$ `RESP_VIB_DIAG` | PC $\to$ MCU (`0 B`)<br>MCU $\to$ PC (`56 B`) | Yêu cầu: rỗng<br>Đáp: `<BBHI12f` | `shaper_mode` (`1 B`), `flags` (`1 B`), `reserved` (`uint16`, hệ số kìm tốc độ chống cộng hưởng Campbell `750..1000‰`), `sample_count` (`uint32`); $2$ mảng $6$ trục `float32`: `vib_rms_deg[6]` (EWMA khử DC) và `peak_freq_hz[6]` (ngân hàng lọc Goertzel 8-bin cửa sổ `250 ms`). |
| **0x34 / 0x35** $\to$ **0xB5** | `CMD_AXIS_SCALE_CONFIG / QUERY` $\to$ `RESP_AXIS_SCALE` *(v515–v518)* | PC $\to$ MCU (`28 / 0 B`)<br>MCU $\to$ PC (`52 B`) | `<BBH6H6H` / rỗng<br>$\to$ `<BBH6H6H6I` | Cấu hình động vi bước & độ phân giải encoder `Dynamic PPR`: `version`, `flags` (`0x01=RESET_DEF`), `reserved`, `motor_ppr[6]` (`200..51200`), `enc_cpr[6]` (`400..51200`); gói đáp `0xB5` bổ sung `joint_steps_per_rev[6]` (`uint32`). Từ chối khi đang `ON/HOMED` (`NACK = 2`) và tự đồng bộ hệ số bước/rad. |
| **0x36 / 0x37** $\to$ **0xB7** | `CMD_SOFT_LIMITS_CONFIG / QUERY` $\to$ `RESP_SOFT_LIMITS` *(v515–v518)* | PC $\to$ MCU (`56 / 0 B`)<br>MCU $\to$ PC (`60 B`) | `<BBBBHH6i6i` / rỗng<br>$\to$ `<BBBBHHBBBB6i6i` | Cấu hình giới hạn mềm góc khớp tùy chọn (`Opt-in Soft Limits`): `version`, `enable`, `axis_mask`, `flags` (`0x01=CLEAR_TRIP, 0x02=RESET_DEF`), `margin_mdeg` (`100..10000`), `reserved`, `min_mdeg[6]`, `max_mdeg[6]` (`int32` mdeg); đáp `0xB7` thêm 4 byte trạng thái (`dh_homed_valid, tripped_mask, last_reject_axis, bypass_reason`). Lệnh vượt biên bị chặn nguyên tử trả **`NACK_SOFT_LIMIT = 11`**. |

---

## 2.4. Tầng 3 – Firmware thời gian thực STM32H723ZGT6 (`550 MHz`, `v518 Full Hybrid`)

### 2.4.1. Đọc 6 kênh Encoder Quadrature ×4, mở rộng 64-bit, đa vòng ±100 vòng và giám sát lỗi cảm biến

Sáu bộ định thời phần cứng (`TIM1, TIM2, TIM3, TIM4, TIM23, TIM24`) được cấu hình chế độ `Encoder Interface Mode TI12` đếm cả $4$ cạnh lên/xuống của hai pha `A/B` ($1000\text{ vạch} \times 4 = 4000\text{ counts/vòng motor}$), hoàn toàn không chiếm chu kỳ CPU. Do một số bộ đếm chỉ rộng 16-bit (tràn sau $65\,536$ counts $\approx 16{,}38$ vòng motor), lớp đọc phần cứng thực hiện thuật toán **mở rộng dấu 64-bit (`64-bit Unwrap`)** ở chu kỳ supervisor (`1–2 kHz`) tạo ra vị trí tuyệt đối tương đối gốc `int64_t enc_rel64[6]`, kết hợp cơ chế **tách phần nguyên – phần lẻ đa vòng (`±100` vòng wrap-safe, lên tới `±40.000.000` xung trên J3)** trên `v504` giúp bảo toàn độ chính xác vị trí dưới 1 xung và bù pha bộ quan sát không giật tại mọi biên `±2π`.

Đồng thời, mô-đun `lqr_enc_vib` chạy hệ thống kiểm tra tính toàn vẹn phản hồi theo thời gian thực với **4 lớp bảo vệ độc lập chống runaway** (`enc_fault_mask` & `enc_alive_mask`, chi tiết Mục 5.2): (1) đếm quãng đường lệnh không phản hồi độc lập vận tốc (`≥ 25` bước), (2) phát hiện đóng băng nhanh (`≥ 0,5 bước/ms` trong `25 ms`) và bước nhảy phi vật lý (`> 450` xung/ms) / cờ quá dải `enc_overrange`, (3) cổng xác nhận cảm biến còn sống (`enc_alive_mask ≥ 2` xung), và (4) kẹp cứng tích lũy bù `abs(lqr_trim_accum) ≤ 1,5°` trong `main.c`. Ngay khi trục $i$ phát sinh lỗi, đầu ra hiệu chỉnh vòng ngoài của trục đó bị cắt tức thời về `0` (`Graceful Fallback`) mà không gây giật xung hay làm treo các trục còn lại.

### 2.4.2. Kiến trúc vòng kín Deep-LQR v6 5 tầng kết hợp Khử rung nhúng tại 1 kHz

Mô-đun điều khiển lõi (`stm32_deep_lqr_thuphap_6dof.h` + `lqr_enc_vib.h`, viết thuần C11 không cấp phát động `malloc`, không phụ thuộc HAL) thực thi hoàn chỉnh trong chu kỳ $T_s = 1\text{ ms}$ ($1\text{ kHz}$), với mã thực thi đặt trong **ITCM (`64 KB`, `.itcm_text`)** và bảng trọng số đặt trong **DTCM (`128 KB`, `.dtcm.hot`, 0-wait-state)** cho thời gian thực thi xấu nhất `wcet_us` được đo trực tiếp và gửi về PC qua `RESP_LQR_DIAG (0xB1)`. Chuỗi xử lý gồm $5$ tầng liên kết chặt chẽ:

- **1. Tầng 1 – Động lực học giải tích cơ sở $M_6(q_{\text{DH}}), G_6(q_{\text{DH}})$ & Quan sát trạng thái $\alpha\text{–}\beta$ / Parallel EKF:** Tái tạo ma trận quán tính $6\times 6$ đối xứng từ $24$ hàm lượng giác cơ sở ($21$ phần tử tam giác trên) và véc-tơ trọng lực 3D từ $21$ hàm cơ sở (đã khớp trên $266{,}4$ triệu mẫu RNE), kết hợp bộ quan sát góc/vận tốc $\alpha\text{–}\beta$ chuyển lịch theo tốc độ và Parallel EKF 3 trạng thái (`ev_blend = 0,16` trên `v509`).
- **2. Tầng 2 – Mạng nơ-ron dư vật lý (`Physics-Informed Coriolis-Quadratic Deep Residual MLP`):** Kiến trúc `30 → 96 → 96 → 6` dùng hàm kích hoạt trơn $\operatorname{SiLU}(x) = x/(1 + e^{-x})$, tổng dung lượng trọng số chỉ $\approx 49{,}6\text{ KB}$ nằm gọn trong DTCM, đảm nhiệm bù phần dư phi tuyến bậc hai (Coriolis, lực li tâm, ma sát động phụ thuộc tải và lực cản cáp xích) với kẹp biên bảo vệ `LQR_NN_RES_CAP`.
- **3. Tầng 3 – Bộ quan sát nhiễu (DOB), Bù ma sát LuGre/Stribeck và Bù xoắn / khe hở chủ động:** Ước lượng nhiễu mô-men chưa mô hình hóa theo luật lọc đệ quy có giới hạn cố định $\pm 0{,}32\,\tau_{\text{cap},i}$ (với $\tau_{\text{cap},i} = \min(\tau_{\lim,i}, T_{R,i}) = [22{,}5;\; 128{,}0;\; 54{,}0;\; 30{,}0;\; 26{,}5;\; 0{,}85]\text{ N·m}$, `lqr_enc_vib.c :: lqr_enc_vib_init(), lqr_step_dob_ctrl_itcm()`):
$$
\hat{d}_i[k] = \operatorname{clip}\left(\hat{d}_i[k-1] + \gamma_{\text{dob},i}\left(\tau_{i}[k-1] - \tau_{\text{mod},i}[k] - \hat{d}_i[k-1]\right),\; \pm 0{,}32\,\tau_{\text{cap},i}\right) \tag{2.3}
$$
Đồng thời tính lượng bù góc xoắn đàn hồi phi tuyến $q_{\text{tors,lead},i}$ (trên K3 giải lặp $3$ vòng với độ cứng tăng theo biến dạng $K_{s,3}(1 + 0{,}82 r^2)$) và bù trơn khe hở nửa biên $q_{\text{bl,lead},i} = k_{\text{bl},i}\,\alpha_{b,i}\tanh(40\,\dot{q}_{\text{ref},i})$ trên các khớp hộp số $i=1..5$ (riêng khớp đế J1 áp dụng hiệu chỉnh **`J1-D`** nâng độ dốc $\tanh$ từ `40 → 800`, hệ số $k_{\text{bl},1} = 0{,}80$ và lớp biên LuGre $1{,}60\,v_{\varepsilon,1}$).
- **4. Tầng 4 – Phản hồi LQR chuyển lịch độ lợi, Dự báo 2 bước (`2-Step Preview`) và Ánh xạ tốc độ vòng ngoài:** Tầng này nội suy tuyến tính độ lợi $(K_p, K_d, K_i)$ theo vận tốc, tích hợp khâu dự báo 2 bước nhân quả trên MCU dạng $v_{\text{prev},i} = (0{,}5\,k_{p1,i} + k_{p2,i})\,\ddot{q}_{\text{ref},i}$ (`preview_k_eff[i]`) và chống bão hòa tích phân có điều kiện (`Conditional Anti-Windup`). Mô-men đầu ra được kẹp theo đường suy giảm Back-EMF nguồn $45\text{ V}$ dùng vận tốc pha trộn thống nhất $\dot{q}_{\text{damp},i}$ (`= 0,84·dq_AB + 0,16·ekf_dq_hat` khi bật `0x40`, `lqr_enc_vib.c :: lqr_step_dyn_model_itcm(), lqr_step_dob_ctrl_itcm()`):
$$
\beta_{\text{bemf}}(\bar{\omega}) = \operatorname{clip}\left(1{,}12 - 0{,}38\,\bar{\omega}\sqrt{\bar{\omega} + 10^{-6}},\; 0{,}25,\; 1{,}0\right), \qquad \bar{\omega} = \frac{|\dot{q}_{\text{damp},i}|}{\omega_{\text{safe,45V},i}} \tag{2.4}
$$
Tín hiệu điều khiển được chiếu sang vận tốc hiệu chỉnh vi sai $w_{\text{trim},i}$ (định dạng số dấu phẩy tĩnh `Q46` bước/slot `2,5 µs`, với $K_{p,\text{eff},i} = K_{p,i}\cdot g_{\text{scale}}\cdot k_{p,\text{axis},i}$, `lqr_enc_vib.c :: lqr_step_dob_ctrl_itcm()`) cộng trực tiếp vào tầng phát xung DDA/PVT:
$$
w_{\text{trim},i} = \operatorname{clip}\left(0{,}085\sqrt{K_{p,\text{eff},i}}\,e_{p,i} + 0{,}15\,e_{v,\text{filt},i} + 0{,}25\,z_{\text{int},i} + \frac{\hat{d}_i}{\max(45\,m_{\text{fb},i},\; 0{,}12)},\; \pm 0{,}35\,\omega_{\max,i}\right) \tag{2.5}
$$
- **5. Tầng 5 – Cụm chống rung nhúng (Q31 Shaper + Biquad Notch + Campbell Guard):**
   - **Q31 Zero-Drift Input Shaper (`EI 5%` + `2-Mode PA7` 17-tap song song & Crossfade `32 ms`):** Các biên độ xung $A_i$ của bộ ZV/ZVD/EI/2-Mode được lượng tử hóa sang số nguyên Q31 thỏa mãn điều kiện bảo toàn tuyệt đối $\sum_i A_{i,\text{Q31}} \equiv 2^{31}$, đảm bảo **0 xung trôi vĩnh viễn** sau mọi chu trình viết; phiên bản `v504–v518` duy trì song song cả hai ngân hàng `EI 5%` và `2-Mode PA7 (17 tap)` trong `.dtcm.hot` và chuyển đổi trực tiếp không giật nhờ cửa sổ *crossfade* tuyến tính **`32 ms`** (`LQR_SHAPER_XFADE_TICKS = 32U`).
   - **Direct Form II Transposed Biquad Notch:** Triệt tiêu trực tiếp các đỉnh cộng hưởng kết cấu trên K1 (`notch_k1`, $f_{n1} = 12{,}252\text{ Hz}$, $Q = 4{,}5$), K2 (`notch_k2_s1`, $f_{n2} = 14{,}539\text{ Hz}$, $Q = 4{,}5$) và cụm 3 tầng nối tiếp trên K3 gồm `notch_k3_s1` ($f_{\text{local,J3}} = 16{,}600\text{ Hz}$, $Q = 4{,}5$), `notch_k3_s2` ($f_{n3} = 25{,}790\text{ Hz}$, $Q = 5{,}0$) và **`notch_k3_s3` ($f_{n2} = 14{,}539\text{ Hz}$, $Q = 4{,}5$)**, cập nhật hệ số không giật (`bumpless`) khi nhận `CMD_VIB_CONFIG`.
   - **Campbell Anti-Resonance Speed Guard & Goertzel Bank:** Giám sát biên độ rung RMS khử DC (EWMA) và tần số trội bằng ngân hàng lọc Goertzel 8-bin (cửa sổ $250\text{ ms}$); khi phát hiện vùng cộng hưởng bậc $k \in \{2, 4, 50\}$ và $10$ dải vận tốc cấm thực nghiệm (tương ứng KTE bậc 2 của Harmonic Drive và bậc cực từ 50 của động cơ bước), tự động điều chỉnh hệ số tốc độ trong dải `750..1000‰` để lướt nhanh khỏi vùng cộng hưởng.

### 2.4.3. Kiến trúc phát xung không jitter `TIM8 + DMA1 → BSRR` và phân vùng bộ nhớ D2 SRAM1/2

Để loại bỏ hoàn toàn độ lệch pha và trễ ngắt phần mềm ISR, vi điều khiển sử dụng cơ chế **phát xung hoàn toàn bằng phần cứng (`Hardware Wave-Table DMA`)**:
- Bộ định thời nâng cao `TIM8` chạy ở chu kỳ slot `5 µs` (`ARR = 1374`, trần `50 kHz` chế độ DDA chuẩn) hoặc `2,5 µs` (`ARR = 686`, `400.000 slot/s`, trần `200 kHz` chế độ PVT), phát đồng thời $5$ yêu cầu DMA (`TIM8_UP`, `CH1`, `CH2`, `CH3`, `CH4`) tới `DMA1_Stream0..4` để ghi song song các từ 32-bit vào thanh ghi `GPIOx->BSRR` của các cổng xuất `STEP 1..6`.
- **Tuân thủ nghiêm ngặt kiến trúc bus Cortex-M7 và đồng bộ D-Cache [10]:** Do bộ điều khiển `DMA1` trên `STM32H723` không truy cập được vào `DTCM (0x20000000)` và dễ gặp lỗi lệch dữ liệu nếu đi qua vùng bật D-Cache, toàn bộ bảng sóng xung `step_wave[5][N]` và `dma_reset[8]` được đặt cố định vào **`.d2_sram1` (`0x30000000`, căn lề 32 byte, MPU thiết lập Normal Non-Cacheable)**; toàn bộ bộ đệm vòng UART (`rx_ring[8192]`, `tx_ring[2048]`, `uart_tx_dma_buf`, `ctrl_tx_ring`) đặt trong **`.d2_sram2`**; còn hàng đợi lệnh `q[64]`, cấu trúc điều khiển nóng và bảng `dtcm_crc16_lut[256]` đặt trong **`.dtcm.hot`** để đạt tốc độ truy xuất 0 chu kỳ chờ.

### 2.4.4. Chuỗi an toàn chức năng (PB14 Fail-Safe, E-STOP, Watchdog và Graceful Fallback)

Tuân thủ nguyên tắc an toàn công nghiệp **ISO 13849-1 (PL d)** [15], lớp an toàn phần cứng – firmware vận hành độc lập với phần mềm PC:
- **Phanh điện từ thường đóng $24\text{ VDC}$ trên chân `PB14` và Khóa PL d `PC0`:** Hai tầng kéo xuống phần cứng $10\text{ k}\Omega$ (`R_PD_BRK1` tại `U4.8` và `R_PD_G1` tại Gate `Q_BRK1`) kết hợp tầng cách ly quang `Module FR120N (PC817)` + diode tự do `1N5408` đảm bảo khi mất điện, reset MCU hoặc treo chip, phanh lập tức đóng cứng chống rơi cánh tay. Trên bản **`v509`–`v518`** (`main.c`), khi dừng `Stop Cat-1` (`stop_now()`), vi điều khiển giữ stator `ENA` trong **`70 ms`** (`BRAKE_HOLD_ENA_HALF_MS = 140u` @ `2 kHz`, đã kiểm định dứt điểm chống tranh chấp biến `brake_hold_ena_ticks` tại ca kiểm thử **`SIL-24`**, vượt gấp `3,2×` thời gian ngậm cơ khí `11,7–21,5 ms`, Mục 5.4), kết hợp **`35 ms` preload**, **`50 ms` dwell** và đọc xác thực chân thật **`GPIOB->IDR`**, đạt độ tụt đầu bút $0{,}0000\text{ mm}$. Chân `E-STOP PC0` tuyệt đối không bị cờ `bypass_alarm` che khuất.
- **Ngắt đồng bộ 6 chân `ENA` nguyên tử, NVIC `5` bậc, `MPU R3..R6 Stack Guard` & `5+1` Fault Handlers PL d = `0 B` stack:** Cả $6$ chân `ENA` (`PE2, PE6, PE7, PE8, PE10, PE12`) cùng nằm trên `GPIOE` nên được bật/tắt bằng đúng $1$ phép ghi `GPIOE->BSRR` duy nhất (`0` độ lệch giữa các trục). Nút `E-STOP` phần cứng (`PC0`) được lọc chống dội `10` chu kỳ, gắn ưu tiên ngắt cao nhất trong phân tầng **NVIC `5` bậc** (`0:EXTI0 / 1:DMA1_S4 / 2:SysTick / 3:TIM6 / 4:DMA2+USART1`) và yêu cầu giữ ổn định `40` nửa-ms mới cho phép xóa chốt. Từ bản **`v513`–`v518`**, hệ thống duy trì **`MPU R3..R6 Stack Guard`** (cách đỉnh DTCM `+stack+heap` `15.632 B` tới vùng bảo vệ `MPU R6 1 KB`), **`5+1` Fault Handlers PL d = `0 B` stack** (viết bằng Flash `.text` Thumb-2 thuần thanh ghi `r0..r3`) và kiểm chứng triệt để `0 BSy|BRy` / `0` vi phạm thiết lập `DIR` trên `60.000` slot DMA, bảo đảm đóng phanh/cắt `ENA` an toàn ngay cả khi xảy ra ngoại lệ cứng.
- **Watchdog truyền thông `200 ms`, `IWDG = 1.000 ms`, `catchup_held_ticks[6]` & chốt bit lỗi encoder `0x80` trong `STATUS`:** Quá `WATCHDOG_MS = 200 ms` mất gói tin hợp lệ từ PC khi đang chạy, MCU tự động dừng DMA, đóng phanh và thực thi cơ chế **tự xóa cờ watchdog kiểm thử bench** (`SIL-25`, đã xác minh trực tiếp trên silicon thật `v513`), đồng thời phần cứng được giám sát độc lập bởi bộ định thời **`IWDG = 1.000 ms`**. Từ bản **`v515`–`v518`**, hệ thống bổ sung bộ đếm giữ quá độ **`catchup_held_ticks[6]`** (`get_glitch_hold`) và **chốt bit lỗi encoder `0x80` trong gói `STATUS (0x06)`** để HMI nhận biết tức thời mọi sự cố cảm biến mà không thể bị xóa nhầm. Ở mọi trạng thái `motion_permitted == 0`, `is_moving == 0`, chế độ `OFF/NOENC`, hoặc trục có `enc_fault_mask`, hàm `lqr_enc_vib_step_1khz()` cưỡng bức `out_trim_vel_q46 = 0` tuyệt đối.

---

## 2.5. Tầng 4 – Công suất `6× HBS57 (20 kHz FOC)` và Nguyên lý tách băng thông triệt tiêu Hunting

Khi ghép vòng phản hồi vị trí/vận tốc **LQR-Encoder trên `STM32H723`** lồng ra phía ngoài vòng điều khiển véc-tơ kín **FOC $20\text{ kHz}$ sẵn có trong driver `HBS57`** [13], thách thức điều khiển học lớn nhất là hiện tượng **dao động săn điểm (Hunting / Limit Cycle)** quanh vị trí mục tiêu. Hiện tượng này xảy ra nếu hai vòng điều khiển có băng thông tiệm cận nhau: vòng ngoài phát xung hiệu chỉnh $w_{\text{trim}}$ đuổi theo sai số encoder trong khi vòng nội của driver cũng đang tích phân sai số bước với độ trễ pha $\Delta\phi_{\text{in}}(\omega)$, làm tổng góc pha vòng hở vượt quá $-180^\circ$ tại tần số cắt và gây rung giật liên tục quanh vị trí dừng.

Hệ thống tích hợp `lqr_enocder` triệt tiêu hoàn toàn hiện tượng hunting dựa trên **Nguyên lý phân tách thang thời gian (Cascade Time-Scale Separation)** thể hiện qua chuỗi bất đẳng thức băng thông:

$$
f_{\text{FOC, HBS57}} = 20\,000\text{ Hz} \;\gg\; f_{\text{BW,in}} \approx 150\text{–}300\text{ Hz} \;\gg\; f_{\text{BW,out,LQR}} \approx 15\text{–}35\text{ Hz} \;>\; f_{\text{mode}} \in [7{,}96;\; 25{,}79]\text{ Hz} \tag{2.6}
$$

Cụ thể, $4$ cơ chế phối hợp bảo đảm độ dự trữ pha (Phase Margin $> 50^\circ$) và triệt tiêu hunting $100\%$ gồm:

- **1. Tách biệt băng thông tối thiểu $5\text{–}10$ lần giữa vòng nội và vòng ngoại:** Với tần số lấy mẫu vòng ngoài $f_s = 1\text{ kHz}$, độ lợi chuyển đổi sang vận tốc hiệu chỉnh tại (2.5) được định cỡ nhỏ gọn ($0{,}085\,K_{p,\text{eff}}^{1/2}$), giữ băng thông tác động hiệu dụng của vòng ngoài trong khoảng $15\text{–}35\text{ Hz}$ — đủ nhanh để dập các mode cơ khí thấp ($7{,}96\text{–}25{,}79\text{ Hz}$) nhưng nhỏ hơn $5\text{–}10\times$ băng thông vòng dòng/vị trí nội của `HBS57` ($150\text{–}300\text{ Hz}$ trên nền FOC $20\text{ kHz}$).
- **2. Phân công miền tần số không chồng lấn:** Vòng FOC $20\text{ kHz}$ của `HBS57` đảm nhiệm dập nhiễu điện từ, cộng hưởng trung tần bước $80\text{–}200\text{ Hz}$ và giữ vi bước $4000\text{ PPR}$; khối tiền định hình (S-Curve + Q31 Shaper + Biquad Notch) cắt năng lượng kích thích tại $7{,}96\text{–}25{,}79\text{ Hz}$; còn vòng ngoài Deep-LQR v6 trên `STM32H723` tập trung bù động lực học ghép nối 6-DOF, ma sát LuGre/Stribeck, độ võng trọng lực và tăng cản chủ động cho các mode thấp (đặc biệt trục K1 có $r_{J,1} = 62{,}25\text{–}147{,}57$).
- **3. Kẹp biên độ, giới hạn độ dốc xung và lọc thông thấp đạo hàm:** Tín hiệu `w_trim` bị giới hạn cứng trong $\pm 0{,}35\,\omega_{\max}$, tốc độ biến thiên tần số phát xung bị kẹp bởi `max_du_hz`, sai số vận tốc đi qua bộ lọc thông thấp `ev_filt` (`LQR_KD_LPF_ALPHA ≈ 0,51–0,61`) tránh khuếch đại nhiễu lượng tử hóa encoder $4000\text{ CPR}$, và thành phần tích phân $z_{\text{int}}$ dùng chống bão hòa có điều kiện.
- **4. Cổng cắt tĩnh tuyệt đối khi dừng (`Zero-Trim Idle Gate`):** Ngay khi quỹ đạo kết thúc (`is_moving == 0`) hoặc ở trạng thái giữ đứng, `lqr_enc_vib_step_1khz()` đưa `w_trim` về đúng `0` và nhường hoàn toàn quyền giữ tĩnh cho vòng FOC $20\text{ kHz}$ nội của `HBS57` (hoặc phanh `PB14`), loại bỏ tận gốc hunting tại điểm dừng cuối nét chữ.

> [!SUCCESS] Kết nối sang các chương thực nghiệm và kiểm chứng định lượng (Chương 3–7)
> Kiến trúc 4 tầng trên được hiện thực hóa đồng bộ trên bản chốt **`v518 Full Hybrid (0x77)`** đã nạp thật (**`FLASHED_ON_STM32H723`**, Bảng 5.1 & Bảng 6.3), đạt `70/70` C99 SIL + Strict C99 + Clang UBSan PASS và **`8/8 PASS` LIVE HIL `COM8`** (`WCET` tĩnh `44,0/45,0 µs`, stream `56–57 µs`, `DMA1_Stream4 = 23,8 µs`, `Mode 1U` triệt hunting J1 `−95,4%`, `J1-D` `16/16` PeakVib PASS), đồng bộ **`HMI v2.0`** (`24.990 LOC`, `TOPP-RA V5b MeanT = 298,98 s`) và PCB `40/40`. Các chương tiếp theo trình bày Deep-LQR v6 & ổn định 6-DOF (Chương 3), phân tích dao động – bù võng đàn hồi (Chương 4), hiện thực hóa Firmware/HMI/PCB (Chương 5) và nghiệm thu – đối chiếu `ko_encoder` vs `lqr_enocder` (Chương 6–7).

---

# CHƯƠNG 3: TỔNG HỢP NGHIÊN CỨU, MÔ PHỎNG VÀ ĐÁNH GIÁ BỘ ĐIỀU KHIỂN LQR / DEEP-LQR V6

## 3.1. Mô hình động lực học 6-DOF thực tế và cấu trúc bộ điều khiển Deep-LQR v6 5 tầng

Trên nền tảng vật lý thật của cánh tay robot 6 bậc tự do (**$17{,}9933\text{ kg}$**, $29$ chi tiết CAD gồm $15$ chi tiết hợp kim nhôm 6061-T6 nặng $5{,}2213\text{ kg}$ và $14$ thiết bị mua ngoài nặng $12{,}7720\text{ kg}$), phương trình động lực học ghép nối đa vật $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + D\dot{q} + \tau_f(\dot{q}) = \tau$ [1, 2] thể hiện tính phi tuyến và tương tác chéo rất mạnh giữa các trục. Tại tư thế Home chuẩn $q_{\text{Home}} = (0,\; 90,\; 0,\; 0,\; -90,\; 0)^\circ$, đường chéo ma trận quán tính là $\operatorname{diag}(M) = [0{,}7981;\; 1{,}7290;\; 1{,}0961;\; 0{,}0768;\; 0{,}0336;\; 0{,}00003]\text{ kg}\cdot\text{m}^2$ và mô-men trọng lực tĩnh tập trung nặng trên hai khớp vai – khuỷu ($G_2 = 15{,}1341\text{ N·m}$, $G_3 = 15{,}0317\text{ N·m}$). Sai lệch hình học giữa hồ sơ DH CAD tham chiếu (`d1 = 131,0`, `d4 = 365,0`, `d6 = 258,6148 mm`) và hồ sơ DH vận hành hiệu chuẩn thực tế (`d1 = 134,0`, `d4 = 373,0`, `d6 = 258,0 mm`) tạo độ lệch vị trí TCP tĩnh tại Home tới $8{,}7773\text{ mm}$, khẳng định tầm quan trọng của việc đồng bộ tham số và bù vòng kín.

Để giải quyết đồng thời bài toán bám quỹ đạo chính xác dưới $0{,}5\text{ mm}$, kháng tải trọng lực – Coriolis – ma sát Stribeck – đàn hồi xoắn/khe hở hộp số và chạy thời gian thực $1\text{ kHz}$ trên `STM32H723ZGT6`, bộ điều khiển **Deep-LQR v6** được thiết kế theo **kiến trúc lai 5 tầng có thông tin vật lý (Physics-Informed 5-Tier Control)** (Hình 3.1):

$$
\tau_{\text{cmd}} = \underbrace{M_6(\hat{q})\left(K_{a,\text{ff}}\ddot{q}_d + v_{\text{prev}}\right) + G_6(\hat{q})}_{\text{Tầng 1}} + \underbrace{\tau_{\text{MLP}}(x_{30})}_{\text{Tầng 2}} + \underbrace{\hat{d}_{\text{DOB}} + \tau_{\text{fric,cmd}}}_{\text{Tầng 3}} + \underbrace{M_{\text{cap}}\left(K_p e_{p,\text{eff}} + K_i z_{\text{int}} + K_d e_{v,\text{filt}}\right)}_{\text{Tầng 4}} \tag{3.1}
$$

trong đó 4 tầng đóng góp mô-men trong (3.1) lần lượt đảm nhiệm:
- **Tầng 1 — Động lực học cơ sở 24/21-basis:** $M_6(\hat{q})(K_{a,\text{ff}}\ddot{q}_d + v_{\text{prev}}) + G_6(\hat{q})$ bù quán tính ghép nối, dự báo 2 bước nhân quả trên MCU dạng $v_{\text{prev},i} = (0{,}5\,k_{p1,i} + k_{p2,i})\,\ddot{q}_{\text{ref},i}$ (`preview_k_eff[i]`) và trọng lực giải tích;
- **Tầng 2 — Residual MLP:** $\tau_{\text{MLP}}(x_{30})$ bù phần dư phi tuyến bậc hai (Coriolis, lực li tâm và cản cáp xích);
- **Tầng 3 — Quan sát nhiễu và Ma sát:** $\hat{d}_{\text{DOB}} + \tau_{\text{fric,cmd}}$ kết hợp bộ quan sát nhiễu DOB với bù ma sát LuGre tách nhánh nhớt ngoài LPF (khi bật `0x20`) hoặc Stribeck nền (khi tắt);
- **Tầng 4 — LQI chuyển lịch 2 vùng:** $M_{\text{cap}}(K_p e_{p,\text{eff}} + K_i z_{\text{int}} + K_d e_{v,\text{filt}})$ khép vòng phản hồi độ lợi nội suy theo vận tốc.

Tại Tầng 4, sai số vị trí hiệu dụng $e_{p,\text{eff}} = (q_{\text{ref}} + q_{\text{tors,lead}} + q_{\text{grav,comp}} + q_{\text{bl,lead}}) - \hat{q}$ (`lqr_enc_vib.c :: lqr_step_dob_ctrl_itcm()`, `lqr_encoder_ctrl.py :: DeepLQREncoderController.step_1khz_rad()`) tích hợp bù góc xoắn đàn hồi phi tuyến, bù võng trọng lực `v509` ($q_{\text{grav,comp}}$ chuyển giao mượt với $q_{\text{tors,lead}}$ qua hệ số $1 - c_b$) và bù khe hở trơn trên $5$ khớp hộp số; toàn bộ kiến trúc phối hợp cùng bộ quan sát trạng thái $\alpha\text{–}\beta$ + Parallel EKF (Tầng 0), kẹp cứng $t_{\lim,i} = \min(\tau_{\text{cap},i}\beta_{\text{bemf},i},\; T_{R,i})$ (`lqr_enc_vib.c :: lqr_step_dob_ctrl_itcm()`) và ánh xạ vận tốc hiệu chỉnh `w_trim` (Tầng 5).

![Hình 3.1: Kiến trúc 5 tầng bộ điều khiển Deep-LQR v6 kết hợp mạng Residual MLP (30→96→96→6), DOB và bù xoắn phi tuyến](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig01_kien_truc_5_tang_deep_lqr_v6.png)

---

## 3.2. Huấn luyện đa GPU Swarm Colab (67.619,3 tỷ bước), Tiến hóa V4 → V5 → V6 và Phân nhóm chi tiết 75 bài toán thư pháp

Bộ tham số điều khiển (gồm $102$ siêu tham số `genome[6, 17]` và $12\,870$ trọng số `float32` của mạng Residual MLP `30→96→96→6` hàm kích hoạt SiLU, trên nền ma trận cơ sở $M_6/G_6$) được tối ưu hóa đồng thời bởi **cụm 8 Worker Đa GPU Swarm trên Google Colab** (`3× NVIDIA A100 + 3× NVIDIA L4 + 2× Tesla T4`, đồng bộ qua kho chung `01_HOC_CHUNG_V6/` sau mỗi vòng ~`30 s` kèm lai ghép chéo 6 khớp *6-Joint Crossover* và kiểm định lại $100\%$ đủ $75$ bài trên lõi vàng C11/OpenMP liên kết `libmujoco.so`). Bộ tối ưu sử dụng thuật toán lai không đạo hàm **CEM + Differential Evolution** trên `6–12 CUDA Streams` ($\frac{1}{3}$ quần thể DE với $F \in \{0{,}68;\; 0{,}72\}$, lịch *Cosine Annealing*, kẹp cứng điều kiện ổn định Routh $K_i \le 0{,}38\,r_{\text{Routh}} K_p K_d$) kết hợp huấn luyện mạng MLP bằng **AdamW + OneCycleLR (`BF16 Tensor Core`)** trên kho mẫu RNE và *Hard-State Mining*, tối ưu hàm mục tiêu tổng hợp **Global Score V5**:

$$
J_{\text{V5}} = \frac{1}{75}\sum_{k=1}^{75}\left(1{,}00\,\text{RMSE}_k + 0{,}30\,\text{Hold}_k + 0{,}22\,\text{Max}_k + 0{,}85\,\text{Ripple}_k\right) + 0{,}18\,\max_{k \in C_{64}}\text{Max}_k + 25{,}0\,\max\left(0,\;\text{Drop}_{\text{Cat1}} - 0{,}025\right) \tag{3.2}
$$

Toàn cụm 8 worker V6 đã chạy **`711` vòng** (`3.699,0` phút) và tích lũy **`67.619,3 tỷ` bước mô phỏng `1 ms`** cùng **`1.671,8 triệu` mẫu RNE** trong môi trường **MuJoCo v2** đầy đủ $5$ hộp số đàn hồi 2 khối lượng, ma sát Stribeck, tiếp xúc lông bút – giấy Hunt–Crossley, cáp xích Bouc–Wen, giữ tĩnh không phanh cuối bài `440 ms` chịu xung nhiễu ngoại lực `[3,5; 11,0; 9,0; 2,0; 1,4; 0,12] N·m` và phanh `PB14` Cat-1. Quá trình tiến hóa qua ba mốc **V4 → V5 → V6** trên toàn bộ **$75$ kịch bản kiểm thử toàn diện** được tổng hợp tại Hình 3.2, Bảng 3.1 và Bảng 3.2.

![Hình 3.2: Quá trình tiến hóa tối ưu hóa bộ điều khiển Deep-LQR từ V4 → V5 → V6 trên 75 bài kiểm thử thư pháp](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig02_tien_hoa_huan_luyen_v4_v5_v6.png)

**Bảng 3.1: Tổng hợp kết quả tiến hóa Deep-LQR V4 → V5 → V6 trên 75 kịch bản thư pháp thực tế (MuJoCo v2)**

| Phiên bản | RMSE TB 75 bài / 64 bài nét (mm) | Med / P95 / Max (mm) | Ripple / Giữ tĩnh 0 phanh (mm) | Đỉnh J3 (N·m) / Tụt PB14 (mm) | Cải thiện vs PD (`43,76 mm`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **PD cố định** | 43,7602 / 37,76 | — | — | — | $1{,}00\times$ (Baseline) |
| **Deep-LQR V4** | 0,4183 / 0,2729 | 0,2799 / 1,4048 / 3,5704 | 0,1819 / 1,3818 | 28,26 / 0,0000 | $104{,}65\times$ |
| **Deep-LQR V5** | 0,3913 / 0,2696 | 0,2905 / 1,2705 / 2,7461 | 0,1661 / 1,3800 | 21,83 / 0,0000 | $111{,}88\times$ |
| **Deep-LQR V6** | **0,3859** / **0,2777** | **0,2828 / 1,2162 / 1,8758** | **0,1689** / **1,3170** | **22,00** / **0,0000** | **$113{,}38\times$** |

**Bảng 3.2: Tiến trình hội tụ của cụm 8 Worker Đa GPU Colab V6 (`67.619,3 tỷ` bước `1 ms`) so với mốc V4 và V5**

| Giai đoạn / Worker ID (GPU) | Vòng (Phút) | Khối lượng ($10^9$ bước / $10^6$ RNE) | RMSE / Giữ tĩnh TB (mm) | Peak J3 (N·m) / Score V5 | Trạng thái chọn lọc |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **V4:** `V5MAX_S1_16165` (A100) | 2 (36,0) | 75,5 / 8,4 | 0,4183 / 1,3818 | 28,3 / 1,75409 | Mốc lịch sử V4 |
| **V5:** `V5MAX_S2_30229` (A100) | 83 (453,7) | 18.278,9 / 302,4 | 0,4150 / 1,3927 | 26,0 / 1,70585 | Nhánh V5 Máy 2 |
| **V5:** `V5MAX_S1_27658` (A100) | 59 (231,1) | 2.132,8 / 121,6 | 0,3913 / 1,3800 | 21,8 / 1,62447 | Mốc chốt V5 |
| `V6_S25_TeslaT4_899` (T4) | 5 (112,3) | 13,9 / 2,5 | 0,4121 / 1,3714 | 21,7 / 1,67237 | Worker T4 khám phá |
| `V6_S66_TeslaT4_1089` (T4) | 8 (113,6) | 22,2 / 3,5 | 0,4092 / 1,3750 | 21,8 / 1,66221 | Worker T4 khám phá |
| `V6_S23_NVIDIAA1_406` (A100) | 47 (308,6) | 10.350,7 / 172,8 | 0,3960 / 1,3284 | 21,8 / 1,61339 | Worker A100 trung gian |
| `V6_S28_NVIDIAL4_470` (L4) | 186 (1.005,5) | 5.366,8 / 300,0 | 0,3895 / 1,3231 | 21,7 / 1,60680 | Worker L4 dài hạn |
| `V6_S27_NVIDIAA1_496` (A100) | 199 (1.004,4) | 25.435,9 / 560,7 | **0,3857** / 1,3207 | **36,0** / 1,59700 | *Loại (J3 vượt $T_N = 24$ N·m)* |
| `V6_S58_NVIDIAL4_573` (L4) | 97 (380,0) | 2.798,8 / 158,8 | 0,3886 / 1,3166 | 21,8 / 1,59544 | Worker L4 tinh chỉnh |
| `V6_S57_NVIDIAL4_619` (L4) | 71 (288,7) | 2.048,6 / 117,2 | 0,3859 / 1,3170 | 22,0 / **1,58724** | Kế thừa đồng bộ L4 |
| **`V6_S57_NVIDIAA1_463`** (**A100**) | **73 (388,2)** | **16.076,6 / 266,4** | **0,3859** / **1,3170** | **22,0** / **1,58724** | **KỶ LỤC CHỐT V6** |
| **Tổng 8 Worker V6** (**3 A100 + 3 L4 + 2 T4**) | **711 vòng** (`3.699,0` phút) | **67.619,3 tỷ / 1.671,8M** | **0,3859** / **1,3170** | **22,0 < $T_N$** / **1,58724** | **Hội tụ toàn cục ổn định** |

> [!NOTE] Chọn lọc an toàn hộp số bằng Global Score V5 trên cụm 8 GPU
> Worker `V6_S27_NVIDIAA1_496` (Vòng `199`, `25.435,9 tỷ` bước) dù đạt RMSE thấp hơn `0,0002 mm` (`0,3857` vs `0,3859 mm`) nhưng đẩy đỉnh mô-men khớp khuỷu J3 lên tới **`36,0 N·m`** (vượt ngưỡng tải định mức liên tục $T_N = 24\text{ N·m}$ của `CSF-17-100-2UH`). Hàm mục tiêu đa tiêu chuẩn (3.2) đã tự động loại nhánh này và khóa nghiệm tối ưu tại **`V6_S57_NVIDIAA1_463`** (`Score = 1,58724`, **`Peak J3 = 22,0 N·m < T_N`**, kiểm chứng chéo đồng nhất trên `V6_S57_NVIDIAL4_619`).

![Hình 3.3: Phân bố sai số RMSE theo 6 nhóm kịch bản (75 bài chữ, số, dấu thanh, kỳ dị và phanh PB14 Cat-1)](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig03_phan_bo_rmse_75_bai_chu_so_dau.png)

Để minh bạch toàn diện trên từng họ tác vụ (chữ cái, chữ số, dấu thanh, 6 bút pháp, câu ngẫu nhiên *Unseen* chống học vẹt, kho Excel thật, bò vi mô, cao tốc 3D và phanh `PB14`), Bảng 3.3, Hình 3.3 và Hình 3.4 phân rã trọn vẹn **`75/75` kịch bản** thành **`13` phân nhóm chuyên biệt** không giao nhau kèm thống kê giữ tĩnh không phanh cuối bài `440 ms`.

**Bảng 3.3: Phân nhóm chi tiết toàn bộ 75/75 kịch bản Deep-LQR V6 thành 13 phân nhóm chuyên biệt và thống kê giữ tĩnh 440 ms**

| Phân nhóm chức năng (`Tổng = 75 bài`) | Số bài | Min / Med / Mean / Max RMSE (mm) | Giữ tĩnh TB (mm) / Peak J3 (N·m) | Cải thiện vs PD | Bài khó nhất (*Worst-case*) |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **1a.** Câu thư pháp ghép 1–4 chữ Full | 14 | `0,238 / 0,329 / 0,328 / 0,457` | 1,3406 / 21,68 | $119{,}8\times$ | `#6` `'Đà Nẵng'` trắc phong (`0,4573 mm`) |
| **1b.** 4 câu ngẫu nhiên chống học vẹt (*Unseen*) | 4 | `0,236 / 0,305 / 0,307 / 0,383` | 1,3531 / 21,74 | $128{,}9\times$ | `#74` `'Biển Lớn'` `130 mm/s` (`0,3825 mm`) |
| **2.** Đủ 29 chữ Hoa (Đồ Già) & 29 Thường (Đồ Trẻ) | 10 | `0,276 / 0,322 / 0,326 / 0,385` | 1,4204 / 20,21 | $119{,}5\times$ | `#22` Thường `[klmnoô]` (`0,3845 mm`) |
| **3a.** 10 chữ số `[0–9]` | 1 | `0,359 / 0,359 / 0,359 / 0,359` | 1,3549 / 20,32 | $104{,}7\times$ | `#25` 10 Chữ số `[0–9]` (`0,3593 mm`) |
| **3b.** 5 dấu thanh tiếng Việt (`sắc..nặng`) | 5 | `0,165 / 0,215 / 0,205 / 0,231` | 1,2607 / 22,00 | $179{,}9\times$ | `#28` Dấu `[hỏi]` (`0,2308 mm`) |
| **3c.** 12 dấu câu, râu mũ & Font TTF | 2 | `0,272 / 0,272 / 0,272 / 0,273` | 1,3651 / 20,50 | $142{,}0\times$ | `#31` 12 Dấu câu & Râu mũ (`0,2732 mm`) |
| **3d.** 6 bút pháp thư pháp (`'Phúc Đức'`) | 6 | `0,284 / 0,337 / 0,349 / 0,432` | 1,4122 / 19,58 | $111{,}7\times$ | `#36` Trắc phong (`0,4317 mm`) |
| **4a.** Kho Repo thật `29_chu.json` | 5 | `0,235 / 0,251 / 0,247 / 0,257` | 1,3109 / 20,95 | $148{,}2\times$ | `#39` `[a,ă,â,b,c,d]` (`0,2565 mm`) |
| **4b.** Kho Excel thật (`Z = −3..0` & `Z = 0`) | 10 | `0,165 / 0,179 / 0,183 / 0,202` | 1,2436 / 21,78 | $186{,}1\times$ | `#53` Excel `[Z=0mm] h` (`0,2016 mm`) |
| **5a.** Bò vi mô `2,5–9,0 mm/s` *(Stick-Slip)* | 3 | `0,175 / 0,178 / 0,178 / 0,182` | 1,3011 / 19,68 | $193{,}9\times$ | `#56` Bò vi mô `9 mm/s` (`0,1818 mm`) |
| **5b.** Đường cong 3D cao tốc `90–320 mm/s` | 4 | `0,240 / 0,271 / 0,270 / 0,299` | 1,2344 / 19,07 | $149{,}1\times$ | `#60` Cao tốc `320 mm/s` (`0,2988 mm`) |
| **6a.** Phanh từ `PB14` Stop Cat-1 | 1 | `0,202 / 0,202 / 0,202 / 0,202` | **0,3454** / 16,63 | **$256{,}0\times$** | `#67` Stop Cat-1 (**Drop `0,0000 mm`**) |
| **6b.** Stress biên DH, kỳ dị, `19,1 kg + 85°C` | 10 | `0,282 / 0,943 / 1,097 / 1,876` | 1,3355 / 21,48 | $74{,}1\times$ | `#70` Spline DH #3 `1,30×` (`1,8758 mm`) |
| **Tổng hợp 64 bài thư pháp (Nhóm 1–5)** | **64** | **`0,165 / 0,276 / 0,278 / 0,457`** | **1,3170** / **$\le 22{,}00$** | **$136{,}0\times$** | **`100%` bài viết nét $\le 0{,}4573\text{ mm}$** |
| **Giữ tĩnh 0 phanh toàn bộ 75 bài (`440 ms`)** | **75** | **Min `0,345` / Med `1,311` / Mean `1,317` / Max `1,515`** | **100% ổn định** / **$\le 22{,}00$** | **$113{,}4\times$** | Chịu xung ngoài `[3,5; 11; 9; 2; 1,4; 0,12] N·m` |

![Hình 3.4: Hội tụ 8 Worker Đa GPU Swarm Colab (V4→V6), phân nhóm 75 kịch bản, tiến hóa thực đo silicon & tài nguyên STM32H723 (v501 → v518) và benchmark 20/20 câu thư pháp 6D](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig07_hoi_tu_da_gpu_colab_va_wcet_stm32.png)

Trên toàn bộ **`64/64` bài viết thư pháp thực tế** (Nhóm 1–5, bao gồm cả `4` câu ngẫu nhiên *Unseen* chưa từng xuất hiện khi huấn luyện; tổng hợp tại Hình 3.4 cùng tiến trình hội tụ `67.619,3 tỷ bước`, tài nguyên nhúng **`v518`**: `160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `70/70` SIL+UBSan, `8/8` LIVE HIL `COM8` và `3.259` khung PVT), Deep-LQR V6 đạt RMSE trung bình **`0,2777 mm`** (`100% ≤ 0,4573 mm`, riêng kho Excel thật `0,1825 mm` và bò vi mô chống stick-slip `0,1784 mm`). Toàn bộ nhóm biên khắc nghiệt (Nhóm 6b, `10` bài quét toàn biên DH $\pm 168^\circ$, xuyên kỳ dị cổ tay $q_5 \to 0^\circ$ và chạy quá tải tốc độ $1{,}3\text{–}1{,}6\times$ ở `19,1 kg + 85°C`) giảm cực đại gần một nửa từ `3,5704` (V4) xuống `1,8758 mm` (V6), giữ đỉnh mô-men J3 ở **`22,00 N·m < T_N = 24,0 N·m`** và độ tụt dừng khẩn cấp Cat-1 `PB14` bằng đúng **`0,0000 mm`**.

---

## 3.3. Phân tích ổn định CARE/DARE, đáp ứng Bode/Nyquist 6 khớp và kháng tải ±25%

Để chứng minh tính ổn định giải tích chặt chẽ ở chu kỳ lấy mẫu $T_s = 1\text{ ms}$ (xét trễ tính toán – truyền thông $T_d = 1{,}2\text{ ms}$), bài toán phương trình đại số Riccati liên tục (**CARE**) và rời rạc (**DARE** cho LQR & LQI tích phân [7]) được giải độc lập trên cả $6$ khớp quanh cấu hình Home. Kết quả thu được thặng dư Riccati cấp độ chính xác máy ($\le 1{,}55 \times 10^{-15}$, trải từ $2{,}00 \times 10^{-16}$ đến $1{,}55 \times 10^{-15}$, khớp Bảng 3.1 Tập 1) cùng toàn bộ bán kính phổ vòng kín $\rho_{\text{LQI}} < 0{,}981 < 1$ (Bảng 3.4 và Hình 3.5).

**Bảng 3.4: Thông số nghiệm DARE-LQI, biên dự trữ ổn định Bode/Nyquist và độ bền vững biến thiên tải ±30% của 6 khớp**

| Khớp / $\rho_{\text{LQI}}$ | $K_{\text{DARE,LQI}}$ $[K_p;\; K_d;\; K_i]$ | GM (dB) / PM (°) | $f_{\text{gc}}$ / BW −3 dB (Hz) | $S_{\text{peak}}$ / $T_{\text{peak}}$ (dB) | PM tải ±30% (°) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** / 0,9773 | `[4533,8; 93,42; 62646,3]` | **20,75** / **59,94** | 19,19 / 29,32 | 1,22 / 2,62 | 55,63 |
| **J2** / 0,9803 | `[7041,8; 177,81; 80678,7]` | **21,91** / **62,69** | 16,79 / 24,84 | 1,05 / 2,38 | 58,44 |
| **J3** / 0,9788 | `[5161,3; 120,86; 63624,7]` | **21,31** / **62,16** | 17,99 / 26,87 | 1,13 / 2,39 | 58,07 |
| **J4** / 0,9730 | `[618,0; 10,24; 10159,4]` | **19,58** / **59,44** | 22,04 / 34,14 | 1,39 / 2,47 | 55,01 |
| **J5** / 0,9706 | `[328,0; 4,81; 6013,2]` | **18,95** / **57,60** | 23,83 / 37,78 | 1,52 / 2,63 | 53,09 |
| **J6** / 0,9740 | `[0,824; 0,00172; 15,50]` | **27,31** / **67,38** | 8,89 / 11,99 | 0,52 / 1,78 | 65,43 |

![Hình 3.5: Phân tích đáp ứng tần số Bode và biên dự trữ ổn định (GM, PM, $S_{\text{peak}}$, $T_{\text{peak}}$) của bộ LQI rời rạc DARE 6 khớp](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig04_phan_tich_bode_bien_on_dinh_lqr_6khop.png)

Tất cả $6$ khớp đều đạt biên độ dự trữ $\text{GM} \in [18{,}95;\; 27{,}31]\text{ dB}$ (vượt xa ngưỡng công nghiệp $6\text{ dB}$), biên pha dự trữ $\text{PM} \in [57{,}60^\circ;\; 67{,}38^\circ]$ (giữ vững $\ge 53{,}09^\circ$ kể cả khi khối lượng tải thay đổi $\pm 30\%$), và đỉnh hàm nhạy $S_{\text{peak}} \le 1{,}52\text{ dB}$ (khẳng định độ bền vững cao, không có đỉnh cộng hưởng vòng kín). Lưu ý về tham số động lực học khớp J6 và quy ước độ cứng hộp số: trên trục truyền trực tiếp J6 (`1:1`), quán tính khâu hiệu dụng $J_{\text{link,eff},6} = 2{,}0 \times 10^{-6}\text{ kg}\cdot\text{m}^2$ (`0,000002`, tách rạch ròi từ $M_{\text{Home},6} = 0{,}000030 = J_{\text{rot},6} + J_{\text{link,eff},6} = 0{,}000028 + 0{,}000002\text{ kg}\cdot\text{m}^2$); đồng thời độ cứng xoắn hộp số đơn thuần `ks_gearbox` trong tệp tiêu đề `.h` được phân biệt minh bạch với độ cứng nối tiếp hiệu dụng toàn cụm trục – bích `k_eff_series` ($1/K_j^{-1}$) dùng trong tính toán bù võng tĩnh TCP.

Kiểm thử đáp ứng phi tuyến 2 khối lượng được triển khai trên lõi tích phân **Coupled Implicit-Exponential LuGre + Schur 2-Mass** hợp nhất duy nhất của gói **`S2`**, gom **`−925 LOC`** từ 3 lõi cũ (`max|diff| = 9,15×10⁻²⁰ rad`), loại bỏ giảm chấn ma vùng chết (`c_phantom = 0`) và tăng tốc toàn chuỗi tính toán LQR **`100,84 s → 12,06 s` (`8,36×`; tổng gồm vẽ `9/9` PNG 300 DPI = `14,11 s`)**. Dưới $4$ kịch bản khắc nghiệt (**Danh định**, **Tải +25%**, **Tải −25%**, và **Tải +25% kèm nhiễu xung ngoại lực**), nhóm điều khiển tối ưu chứng tỏ ưu thế bền vững vượt trội so với PD gốc và PD bù trọng lực (Hình 3.6 và Bảng 3.5).

![Hình 3.6: So sánh đáp ứng bám và kháng nhiễu giữa PD gốc, PD bù trọng lực, LQI tuyến tính và Deep-LQR v6 dưới biến thiên tải ±25%](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig05_mo_phong_dap_ung_tai_trong_va_nhieu.png)

**Bảng 3.5: Đối chiếu sai số bám RMSE và kháng nhiễu (mm) giữa 4 bộ điều khiển trên mô hình phi tuyến 2 khối lượng (`S2`, lõi LuGre ẩn hợp nhất)**

| Bộ điều khiển | Danh định: RMSE / Nhiễu (mm) | Tải +25%: RMSE / Nhiễu (mm) | Tải −25%: RMSE / Nhiễu (mm) | Tải +25% + Xung nhiễu: RMSE / Đỉnh (mm) |
| :--- | :---: | :---: | :---: | :---: |
| **PD gốc (`PD_RAW`)** | 50,00 / 54,80 | 62,64 / 68,21 | 37,58 / 41,51 | 70,55 / 114,55 |
| **PD + Bù trọng lực (`PD_GRAV`)** | 4,26 / 4,38 | 6,97 / 8,66 | 5,94 / 4,49 | 11,36 / 26,15 |
| **LQI tuyến tính (`LQI_LIN`)** | 0,354 / 0,393 | 0,489 / 0,632 | 0,425 / 0,251 | 0,897 / 3,504 |
| **Deep-LQR v6 (5 tầng)** | **0,429 / 0,372** | **0,450 / 0,465** | **0,405 / 0,233** | **0,883 / 3,398** |

Về chi phí thực thi nhúng trên **`STM32H723ZGT6 @ 550 MHz`** (Cortex-M7 DP-FPU, mã đặt trong $64\text{ KB}$ ITCM và trọng số đặt trong $128\text{ KB}$ DTCM), toàn bộ 5 tầng Deep-LQR v6 tiêu tốn **`28.376 FLOPs/ms`** ($30\,577$ chu kỳ xung nhịp), cho `WCET` lý thuyết **`55,59 µs`** ở `-O2` (`5,56%` ngân sách $1\text{ kHz}$, rút xuống **`41,77 µs`** khi bật CORDIC). Khi lượng tử hóa Q15 kết hợp nhân hợp nhất `4-Row SMLAD` (`BLK4+blk3`), `ITCM_RODATA_REFS = 0`, cặp bảng tra **`silu_neg_lut[513][2]` (`4,01 KB`) + `tanh_lut[257][2]` (`2,01 KB`) = `6,02 KB`**, 2 ngân hàng Shaper và vùng `.dtcm.hot` trên bản chốt **`v518`**, phân vùng **ITCM hạ xuống `30.240 B` (`46,88% ≤ 47,0%`)** và **DTCM tĩnh đạt `78.064 B` (`59,56%`)** (tổng `+stack+heap = 94.960 B [72,45%]`, dư `15.632 B` tới `MPU R6 1 KB`, Bảng 5.1).

---

## 3.4. Phân tích độ nhạy trọng số Q/R Bryson, bền vững tham số ±15%/±20% và đối chiếu các kiến trúc điều khiển

### 3.4.1. Phân tích độ nhạy tỷ lệ trọng số Q/R theo quy tắc Bryson ($\alpha$ trong $[0{,}1\times;\; 32\times]$)

Để kiểm chứng tính hợp lý của việc lựa chọn ma trận trọng số $Q, R$ theo quy tắc Bryson (và tránh tình trạng tăng độ lợi quá mức gây bão hòa mô-men hay suy giảm biên pha), hệ thống tiến hành quét $9$ mức tỷ lệ khuếch đại $\alpha = (Q/R)/(Q/R)_{\text{nom}} \in \{0{,}1\times;\; 0{,}25\times;\; 0{,}5\times;\; 1\times;\; 2\times;\; 4\times;\; 8\times;\; 16\times;\; 32\times\}$ trên mô hình rời rạc DARE-LQI $1\text{ kHz}$ ($T_d = 1{,}2\text{ ms}$, nguồn `ket_qua_phan_tich_lqr.json`, Bảng 3.6 và Hình 3.7a).

**Bảng 3.6: Kết quả phân tích độ nhạy trọng số Q/R theo quy tắc Bryson ($\alpha = 0{,}1\times .. 32\times$, DARE-LQI $1\text{ kHz}$, $T_d = 1{,}2\text{ ms}$)**

| $\alpha$ / $\max\rho$ | GM (dB) / PM (°) / $S_{\text{peak}}$ (dB) | BW J2 / J3 (Hz) | RMSE (mm) / $E_u$ ($(\text{N·m})^2\cdot\text{s}$) | Đỉnh tải J3 (N·m / % $T_R$) | Đánh giá vùng làm việc |
| :---: | :---: | :---: | :---: | :---: | :--- |
| `0,1×` / 0,9865 | 24,00 / 58,50 / 0,86 | 13,40 / 14,49 | 0,9141 / 1.919,6 | 21,75 (`40,28%`) | Quá mềm, sai số bám lớn (`> 0,9 mm`). |
| `0,25×` / 0,9826 | 22,07 / 58,19 / 1,07 | 16,87 / 18,16 | 0,6895 / 2.326,7 | 21,93 (`40,61%`) | Mềm, đáp ứng góc cua chậm. |
| **`0,5×`** / **0,9806** | **20,53 / 57,92 / 1,27** | **20,28 / 21,94** | **0,5915 / 2.561,7** | **22,18 (`41,08%`)** | **Cận dưới vùng tối ưu (`Sweet Spot`).** |
| **`1,0×`** *(Chốt)* / **0,9803** | **18,95 / 57,60 / 1,52** | **24,84 / 26,87** | **0,5273 / 2.693,9** | **22,50 (`41,66%`)** | **Tâm vùng tối ưu: cân bằng PM, GM & tải.** |
| **`2,0×`** / **0,9802** | **17,25 / 57,07 / 1,84** | **30,99 / 33,67** | **0,4793 / 2.774,5** | **22,64 (`41,93%`)** | **Cận trên vùng tối ưu (J3 vẫn `< 42% T_R`).** |
| `4,0×` / 0,9801 | 15,46 / 56,24 / 2,24 | 39,75 / 43,39 | 0,4651 / 26.882,7 | 24,59 (`45,54%`) | Trục phụ chạm bão hòa `100% T_R`, năng lượng tăng `10,0×`. |
| `8,0×` / 0,9801 | 13,60 / 54,86 / 2,77 | 52,65 / 57,73 | 0,4554 / 36.664,7 | 25,15 (`46,57%`) | Băng thông vượt mode đàn hồi, nhiễu lượng tử hóa tăng. |
| `16,0×` / 0,9800 | 11,68 / 52,64 / 3,46 | 73,03 / 80,45 | 0,4879 / 40.723,9 | 28,96 (`53,63%`) | Đảo chiều tăng RMSE, PM suy giảm rõ rệt. |
| **`32,0×`** / **0,9800** | **9,79 / 49,30 / 4,37** | **105,58 / 116,85** | **0,6190 / 46.299,0** | **54,00 (`100,00%`)** | **Nguy hiểm: J3 chạm cứng trần $T_R = 54,0\text{ N·m}$ (bão hòa), năng lượng vọt `17,2×`!** |

Kết quả Bảng 3.6 xác lập rõ ràng **vùng tối ưu kỹ thuật (`Sweet Spot`) tại $\alpha \in [0{,}5\times;\; 2{,}0\times]$**: trong dải này, sai số bám hạ nhanh xuống `0,4793–0,5915 mm` trong khi biên pha dự trữ giữ vững `57,07–57,92°`, biên độ dự trữ đạt `17,25–20,53 dB`, năng lượng điều khiển ổn định quanh `2.561,7–2.774,5 (N·m)²·s` và đỉnh mô-men khớp khuỷu J3 giữ chặt $\le 41{,}93\%\,T_R$. Ngược lại, khi ép độ lợi lên $\alpha = 32\times$, băng thông khớp khuỷu J3 mở rộng lên `116,85 Hz` kích thích trực tiếp các mode đàn hồi hộp số, kéo $\text{GM}$ tụt xuống `9,79 dB`, $\text{PM}$ xuống `49,30°`, đỉnh nhạy $S_{\text{peak}}$ tăng vọt `4,37 dB`, làm sai số RMSE quay đầu tăng ngược lên `0,6190 mm` và ép đỉnh mô-men J3 chạm cứng kẹp trần **`54,00 N·m` (`100,0% T_R` của `CSF-17-100-2UH`)** với năng lượng điều khiển tăng vọt `17,2×` (`46.299,0 (N·m)²·s`).

### 3.4.2. Kiểm chứng bền vững ±15% tải × ±20% ma sát và đối chiếu 6 họ kiến trúc điều khiển

Trên cùng bài toán quỹ đạo thư pháp phi tuyến 2 khối lượng (độ dài `3,0 s`, $v_{\text{tip,max}} = 187{,}75\text{ mm/s}$, chịu xung nhiễu ngoại lực `[2,0; 7,5; 6,2; 1,3; 0,9; 0,08] N·m` tại `1,2–1,7 s` và gợn cáp `10,36 Hz` trên lõi hợp nhất `S2`, `c_phantom = 0`), hệ thống quét toàn bộ lưới **`9` tổ hợp sai lệch tham số đồng thời** ($\Delta m \in \{-15\%,\; 0\%,\; +15\%\} \times \Delta F \in \{-20\%,\; 0\%,\; +20\%\}$). Phép đánh giá này kiểm chứng trực tiếp độ bền vững tham số và đối chiếu sòng phẳng **6 họ kiến trúc điều khiển kinh điển – hiện đại** cùng biến thể tích hợp (**7 cấu hình**, Bảng 3.7 và Hình 3.7b–d).

**Bảng 3.7: Đối chiếu định lượng 6 họ kiến trúc điều khiển (7 cấu hình) dưới sai lệch đồng thời ±15% tải/khâu × ±20% ma sát khớp (`S2`)**

| Kiến trúc bộ điều khiển | RMSE danh định / xấu nhất (mm) & Δ% | $TV_\tau$ (N·m/ms) | Đỉnh J3 (% $T_R$) | WCET `STM32H723` | Cảm biến & Chứng minh ổn định |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **LQR / LQI cổ điển (DARE)** | 0,5273 / 0,6143 (`+16,50%`) | 13,0356 | 46,47% | `8,25–12,0 µs` | Cần Encoder; ổn định chặt ($P > 0$ DARE + đa diện LMI). |
| **Gain-Scheduled LQR (TVLQR 5 vùng)** | 0,4902 / 0,5700 (`+16,28%`) | 13,3421 | 44,93% | `18,0–24,0 µs` | Cần Encoder; Common Quadratic Lyapunov / chậm biến thiên. |
| **Deep-LQR V6 (5 tầng)** | 0,5638 / **0,6082** (**`+7,88%`**) | **0,5247** | 47,12% | `82–83 µs` tĩnh | Tối ưu có Encoder; Routh–Nyquist 102 tham số + BIBO $\tanh$. |
| **Computed Torque Control (CTC thuần)** | 1,3833 / 1,7729 (`+28,16%`) | 12,6198 | 44,35% | `15,0–22,0 µs` | Cần Encoder; rất nhạy với sai lệch mô hình $M(q), G(q)$. |
| **Sliding Mode Control (SMC / ASMC)** | 0,8072 / 1,0463 (`+29,62%`) | **18,3995** *(sign: 21,31)* | 48,90% | `22,0–34,0 µs` | Cần Encoder cao tần; Lyapunov toàn cục nhưng **chattering rất mạnh (`21,1×` Hybrid)**. |
| **Model Predictive Control (MPC FPGM-QP)** | 1,2670 / 1,2843 (`+1,37%`) | 11,2218 | **44,21%** | `145–280 µs @ 200 Hz` (`> 450 µs` full) | Cần Encoder + EKF/DOB; QP lồi chặt nhưng **quá chậm cho vòng `1 kHz`**. |
| **Hybrid Deep-LQR + DOB + PA7 (`v502–v518`)** *(CHỌN)* | **0,5593** (*TB:* **0,5709**) / **0,6664** (**`+19,15%`**, `contour 0,4672`) | **0,8724** *(mượt `14,9×` LQR)* | **48,04%** *($\le 48{,}0\%$)* | **`v518` (`FLASHED_ON_STM32H723`): `44,0 µs tĩnh (max 45,0 µs)` tĩnh · `0x2A`: `60 µs` · stream: `56–57 µs` · DMA: `23,8 µs`** | Đa chế độ `0..4` + Mode 1U (`−95,4%` hunting J1) + `J1-D` + 4 lớp chống runaway; Lyapunov 24-st + Coupled UUB `768` tư thế (`z = 120` & `z = 0`) + **`70/70` SIL+UBSan & `8/8` LIVE HIL `COM8` (`v518`)**. |

![Hình 3.7: (a) Độ nhạy Q/R Bryson (0,1×..32×); (b) Bền vững ±15% tải × ±20% ma sát; (c) Biên dự trữ mô-men % $T_R$; và (d) Biểu đồ Radar đối chiếu đa tiêu chí các kiến trúc điều khiển](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig08_do_nhay_qr_va_ben_vung_tham_so_lqr.png)

Trên toàn bộ 9 tổ hợp bất định $\pm 15\%$ khối lượng $\times \pm 20\%$ ma sát sau khi gỡ bỏ giảm chấn ma vùng chết (`c_phantom = 0`) trên lõi LuGre ẩn hợp nhất (so với `PD_RAW`: `49,4678 → 56,5773 mm` [`+14,37%`] và `PD_GRAV`: `4,6889 → 6,3939 mm` [`+36,36%`]), nhóm **Deep-LQR V6 & Hybrid Deep-LQR + DOB + PA7** đạt đồng thời $4$ ưu thế thực chiến nổi trội (tổng hợp trực quan tại Hình 3.7). Cụ thể: **(1) Bền vững tham số & bám đường vượt trội** (`+7,88%` ở Deep-LQR V6 và danh định **`0,5593 mm`** / TB 9 góc **`0,5709 mm`** / xấu nhất `0,6664 mm` [`+19,15%`] ở Hybrid, sai số contour nhỏ nhất nhóm **`0,4672 mm`** — độ suy giảm thấp hơn hẳn CTC `28,16%` và SMC `29,62%`); **(2) Tín hiệu mô-men siêu mượt (`TV_τ = 0,5247–0,8724 N·m/ms`)**, giảm chattering **`14,9×` so với LQR/TVLQR (`13,04–13,34 N·m/ms`)** và **`21,1–24,4×` so với SMC (`18,40–21,31 N·m/ms`)**. Đồng thời, hệ bảo đảm **(3) An toàn tải cơ khí trên mọi khớp (`J3 = 25,94 N·m ≤ 48,04% T_R`, biên dự trữ `≥ 51,96%`, Hình 3.7c)** và **(4) Tốc độ thực thi thực tế đo trực tiếp trên silicon `v518` (`FLASHED_ON_STM32H723`, `4-Row SMLAD`, `ITCM_RODATA_REFS = 0`) đạt `44,0 µs tĩnh (max 45,0 µs)` tại `1 kHz` trên `STM32H723`** (`0x2A = 60 µs`, stream `5/5` pha `56–57 µs`, `DMA1_Stream4 = 23,8 µs`, vượt xa MPC QP vốn cần `145–450+ µs` và có RMSE `1,2670 mm`), đạt diện tích bao phủ cân bằng nhất trên biểu đồ Radar đa tiêu chí (**Hình 3.7d**).

---

## 3.5. Đánh giá thẳng thắn Ưu – Nhược điểm và Lý do nâng cấp sang vòng kín `lqr_enocder` (4000 CPR)

Dù **Deep-LQR v6** đạt thành tích đột phá về độ chính xác bám (`0,3859 mm`, tốt hơn $113{,}4\times$ so với PD), phân tích phản biện kỹ thuật chỉ ra $3$ giới hạn quan trọng của nhánh thử nghiệm **không phản hồi Encoder (`lqr_ko_ecoder`)**:

- **1. Không phát hiện và không bù được sai lệch tải thật / trượt pha thực tế:** Nhánh tiền bù vòng hở `lqr_ko_ecoder` chỉ ước lượng trạng thái từ quỹ đạo mong muốn mà mù trước sai lệch thực tế khi trọng lực, ma sát hoặc khe hở thay đổi, đồng thời chạy ở vi bước thô $400\text{ PPR}$ gây gợn bước lớn.
- **2. Nguy cơ dao động khi không gắn kèm lọc chống rung chuyên dụng:** Trong bài kiểm tra tải $+25\%$ kèm xung nhiễu (Bảng 3.5), đỉnh mô-men J3 của Deep-LQR v6 vọt lên `45,02 N·m` (dù dưới đỉnh lặp $T_R = 54\text{ N·m}$ nhưng vượt mô-men định mức $T_N = 24\text{ N·m}$), đồng thời độ lợi vòng ngoài cao nếu ghép thô vào `HBS57` có thể gây dao động săn điểm (hunting).
- **3. Lệch tham số DH CAD vs Thực tế:** Trọng số MLP huấn luyện trên hồ sơ DH CAD tham chiếu (`131/365/258,6148 mm`) cần được bù sai lệch tĩnh bằng vòng kín đo thực tế khi triển khai lên hồ sơ DH vận hành thực tế (`134/373/258,0 mm`).

![Hình 3.8: Đối chiếu hiệu năng nhánh không Encoder vs vòng kín có Encoder 4000 CPR và lộ trình nâng cấp lên lqr_enocder](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig06_so_sanh_co_encoder_vs_khong_encoder_va_lo_trinh_cai_thien.png)

Chính những giới hạn đó là cơ sở quyết định nâng cấp trực tiếp lên nhánh hợp nhất **`code/STM32/lqr_enocder/`** (Hình 3.8): đóng vòng phản hồi **6 kênh Encoder Quadrature ×4 (`4000 CPR`, 64-bit unwrap)** khớp tỷ lệ `1:1` với vi bước `4000 PPR` trên `HBS57`, tách băng thông vòng ngoài `15–35 Hz` so với vòng FOC nội `20 kHz` của driver, và tích hợp liền khối với các nâng cấp chuyên sâu thế hệ **`Hybrid v505 → v507 → v509–v518 Full Hybrid`** ở Mục 3.6 cùng giải pháp chống rung – bù độ võng **PA7 + Module 09** ở Chương 4.

---

## 3.6. Kiểm định chuẩn ISO 9283:1998, Parallel EKF (`v507 → v509–v518`), Bù ma sát LuGre mềm và Chứng minh ổn định Lyapunov UUB

Thế hệ `v504` tồn tại ba điểm nghẽn thực tiễn: *(i)* nhiễu lượng tử hóa vận tốc khi vi phân thô xung Encoder `4000 CPR` ở dải viết chậm $0{,}5\text{–}5{,}0^\circ/\text{s}$, *(ii)* đỉnh vọt dính–trượt *stick-slip* tại điểm đảo chiều nét bút, và *(iii)* yêu cầu chứng minh ổn định toàn cục dưới bão hòa $T_R$ cùng sai số mạng nơ-ron $\varepsilon_{\text{NN}}$. Để xử lý triệt để, mô-đun phân tích chuyên sâu (`ket_qua_phan_tich_lqr.json`, hợp nhất vào **`firmware_v509_unified_ssot`** [18], Hình 3.9) triển khai ba nghiên cứu cốt lõi trên mô hình vật lý $17{,}9933\text{ kg}$ và DH hiệu chuẩn `134/373/258 mm`. Từ nền `v505` và mốc ổn định pha `v507`, bản chốt **`v509–v518 Full Hybrid (0x77)`** hoàn thiện đột phá biên pha Bode bằng **Parallel EKF** và **LuGre tách nhánh nhớt ngoài LPF** với bộ 6 hằng số thống nhất (`ev_blend = 0,16`, `λ_d = 0,940`, `γ_scale = 0,60`, `α_lpf = 0,52`, `v_ε_scale = 1,20`, `k_ep = 20,0`).

### 3.6.1. Bộ lọc vận tốc EKF 3 trạng thái, Đột phá ổn định Bode Parallel EKF (`v507 → v509–v518`) và Bù ma sát LuGre tách nhánh nhớt ngoài LPF

Ở tốc độ viết chậm ($0{,}5\text{–}5{,}0^\circ/\text{s}$), vi phân số thô $\dot{q}_{\text{raw}}[k] = (q_{\text{meas}}[k] - q_{\text{meas}}[k-1])/T_s$ trên Encoder `4000 CPR` (`J3 = 0,0009°/count`) khuếch đại nhiễu lượng tử hóa lên `1.000×` (RMS `0,56–0,60 °/s` ở J3 và `57,24 °/s` ở J6), còn bộ lọc thông thấp LPF bậc 1 ($f_c = 25\text{ Hz}$) lại gây trễ pha `1,0–2,0 ms` và méo biên độ nhanh khi tăng tốc. Do đó, hệ thiết kế **Bộ lọc Kalman mở rộng 3 trạng thái dựa trên mô hình (Model-Based EKF)** cho từng khớp $i = 1,\dots,6$ với trạng thái $x_i[k] = [q_i[k],\; \dot{q}_i[k],\; \hat{d}_{a,i}[k]]^T$ và đầu vào dự báo gia tốc tham chiếu $\ddot{q}_{\text{ref},i}[k]$ (`lqr_enc_vib.c :: lqr_step_dyn_model_itcm()`, `lqr_encoder_ctrl.py :: DeepLQREncoderController.step_1khz_rad()`):

$$
x_i[k|k-1] = F x_i[k-1|k-1] + B_u \ddot{q}_{\text{ref},i}[k], \qquad F = \begin{bmatrix} 1 & T_s & \frac{1}{2}T_s^2 \\ 0 & 1 & T_s \\ 0 & 0 & \lambda_d \end{bmatrix}, \qquad B_u = \begin{bmatrix} \frac{1}{2}T_s^2 \\ T_s \\ 0 \end{bmatrix} \tag{3.3}
$$

Phương trình Riccati đối ngẫu rời rạc $\text{DARE}(F^T, H^T, Q_i, R_i)$ được giải theo **quy trình EKF 2 bước chuẩn SSOT** đồng nhất 100% giữa `S1` (Module 09), `S2` và Firmware **`v509–v518`**. Ở **Bước 1 (Thiết kế DARE)** tại $\lambda_d = 0{,}995$, phép kiểm chứng **Joseph Form** đạt $\|P - P^T\|_F \le 4{,}91 \times 10^{-18}$, khớp **`0,000000`** bảng hằng C `LQR_V505_EKF_*` tới 7 chữ số (`max|Δγ| = 3,80×10⁻⁸`) để thu bộ độ lợi nền $[\alpha_{\text{ekf},i},\; \beta_{\text{ekf},i},\; \gamma_{\text{base},i}]$. Ở **Bước 2 (Triển khai runtime `v509–v518`)**, hệ hạ $\lambda_d = 0{,}940$ và nhân sẵn $\gamma_{\text{eff},i} = 0{,}60\,\gamma_{\text{base},i}$ một lần lúc nạp DTCM (**`0` FLOP đường nóng**), giữ chặt cực quan sát **`ρ_obs ∈ [0,9009; 0,9454] ≤ 0,9454 < 1`**. Bộ lọc chạy song song **Parallel EKF** cùng bộ quan sát $\alpha\text{–}\beta$ để tạo vận tốc giảm chấn pha trộn thống nhất **$\dot{q}_{\text{damp},i} = 0{,}84\,\dot{q}_{\text{AB},i} + 0{,}16\,\hat{\dot{q}}_{\text{EKF},i}$** (`ev_blend = 0,16`) cấp đồng bộ cho `acc_filt`, `ev`, và Back-EMF (`lqr_enc_vib.c :: lqr_enc_vib_init(), lqr_step_dyn_model_itcm()`).

Song song đó, để bảo đảm ổn định số tuyệt đối khi mô phỏng ma sát LuGre cứng ($\sigma_0 = [1600; 4200; 3600; 950; 720; 120]\text{ N·m/rad}$, $\sigma_1 = [14; 38; 29; 4{,}2; 2{,}5; 0{,}08]\text{ N·m·s/rad}$) tại $\Delta t = 0{,}5\text{ ms}$, gói **`S2`** sử dụng bộ tích phân **Coupled Implicit-Exponential LuGre + Schur 2-Mass (Unconditionally L-Stable)** — hạ bán kính phổ J6 từ **`1,1092 → 0,5283`** (`ρ_max = 0,992231 < 1,0`, **`0/199` Nyquist flips**, **`max(ΔE) = −3,00×10⁻¹⁷ J ≤ 0`**, `c_phantom = 0`). Trên phần bù thời gian thực **`v509–v518`** (`lqr_enc_vib.c :: eval_fric_blended_f32(), lqr_step_dob_ctrl_itcm()`; `lqr_encoder_ctrl.py :: _lugre_coul_step_f32()`), thuật toán dùng hàm chuyển tiếp trơn $\tau_{\text{coul},i}(v) = \operatorname{clip}(g_i(v)\tanh(v / v_{\varepsilon,\text{eff},i}),\; \pm 0{,}25\,\tau_{\text{cap},i})$ với $g_i(v) = \tau_{c,i} + (\tau_{s,i} - \tau_{c,i})\exp(-(v/v_{s,i})^2)$ và lớp biên mở rộng **$v_{\varepsilon,\text{eff},i} = 1{,}20\,v_{\varepsilon,i}$** (riêng khớp đế J1 áp dụng ngoại lệ **`J1-D`**: $1{,}60\,v_{\varepsilon,1}$, dốc $\tanh$ bù rơ `40 → 800`, $k_{\text{bl},1} = 0{,}80$ đóng trọn `16/16` PeakVib PASS). Thành phần phi tuyến Coulomb–Stribeck đi qua LPF **`α_lpf = 0,52`**, còn **thành phần nhớt tuyến tính $b_{v,i}v_{\text{visc}}$ tách hẳn NGOÀI LPF** (trễ pha `0 ms`) trước khi cộng lại và kẹp cứng **$\pm 0{,}25\,\tau_{\text{cap},i}$** (riêng J5 bằng **`6,625 N·m`** `= 25% × 26,5 N·m`):

$$
s_i[k] = \operatorname{clip}\left((1 - \alpha_{\text{lpf}})\,s_i[k-1] + \alpha_{\text{lpf}}\,\tau_{\text{coul},i}(v_{\text{eff}}),\; \pm 0{,}25\,\tau_{\text{cap},i}\right) \tag{3.4a}
$$

$$
\tau_{\text{fric},i}[k] = \operatorname{clip}\left(s_i[k] + b_{v,i} v_{\text{visc}},\; \pm 0{,}25\,\tau_{\text{cap},i}\right) \tag{3.4b}
$$

Cấu trúc tách nhánh nhớt (3.4a)–(3.4b) được đồng bộ **đối xứng `1:1`** giữa hai nhánh để triệt tiêu dứt điểm lỗi bất đối xứng nhánh ma sát nhớt giữa Feedforward và DOB: nhánh **Feedforward** (`lqr_enc_vib.c :: lqr_step_dob_ctrl_itcm()` [FF]) dùng $v_{\text{eff}} = \dot{q}_{\text{ref},i} + 20{,}0\,e_{p,i}$, $v_{\text{visc}} = \dot{q}_{\text{ref},i}$ (trạng thái `v505_tau_fric_state[i]`), và nhánh **DOB** (`lqr_enc_vib.c :: lqr_step_dob_ctrl_itcm()` [DOB]) dùng $v_{\text{eff}} = v_{\text{visc}} = v_{\text{dob},i} = \hat{\dot{q}}_{\text{AB},i}$ (trạng thái `v508_tau_fric_dob_state[i]`, tránh trễ EKF trong vòng DOB). Hiệu năng định lượng suy giảm nhiễu vận tốc của bộ lọc EKF 3 trạng thái và khả năng triệt tiêu dính–trượt stick-slip của luật LuGre mềm trên khớp J3 được tổng hợp tại Bảng 3.8, Hình 3.9b và Hình 3.9c.

**Bảng 3.8: Hiệu năng suy giảm nhiễu vận tốc Encoder `4000 CPR` (EKF 2 bước `λ_d = 0,995 → 0,940 × 0,60`, `ρ_obs ≤ 0,9454`) và triệt tiêu Stick-Slip LuGre mềm trên khớp J3 (`S2`)**

| Chế độ kiểm định / Tốc độ & Thuật toán | RMS nhiễu vận tốc (°/s) | Suy giảm (dB) · Trễ pha (ms) | Đỉnh vọt đảo chiều (mm) | $TV(\tau)$ (N·m/ms) | Đánh giá cải thiện định lượng |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **J3 @ `0,5 °/s`** — Thô / LPF / **EKF** | `0,5967` / `0,0648` / **`0,0271`** | `0 / 19,28 /` **`26,86`** · `0 / 2,0 /` **`0,0`** | — | `1,690` / `0,165` / **`0,030`** | EKF vượt LPF **`+7,58 dB`**, giảm $TV$ **`−98,26%`** |
| **J3 @ `2,0 °/s`** — Thô / LPF / **EKF** | `0,5641` / `0,0945` / **`0,0500`** | `0 / 15,52 /` **`21,05`** · `0 / 2,0 /` **`0,0`** | — | `1,517` / `0,145` / **`0,029`** | EKF vượt LPF **`+5,53 dB`**, giảm $TV$ **`−98,10%`** |
| **J3 @ `5,0 °/s`** — Thô / LPF / **EKF** | `0,5809` / `0,1898` / **`0,1078`** | `0 / 9,72 /` **`14,63`** · `0 / 2,0 /` **`0,0`** | — | `1,614` / `0,156` / **`0,029`** | EKF vượt LPF **`+4,92 dB`**, giảm $TV$ **`−98,18%`** |
| **TB dải `0,5–5,0 °/s` (J3) & 6 trục @ `2 °/s`** | J3 TB **`0,0586`** | **`20,97 dB`** *(6 trục: `21,36–35,15`)* · **`0,0 ms`** | — | Giảm **`−98,16%`** *(6 trục: `98,08–99,48%`)* | LPF tụt về `15,01 dB` & trễ `1–2 ms`; EKF phẳng `0 ms` |
| **Đảo chiều Stick-Slip** — Không bù / `sign(v)` | — | — | `0,1426` / `0,0991` | `1,7306` / `1,4831` | Dính–trượt lớn; `sign(v)` gây chattering nghiêm trọng |
| **Đảo chiều Stick-Slip** — Stribeck `v504` | — | — | `0,0669` (`10,27 mdeg`) | `0,1820` | Giảm `−53,1%` đỉnh, vẫn còn trễ pha vi trượt |
| **Đảo chiều — LuGre mềm + EKF (`v505–v518`)** | — | Trễ pha **`0,0 ms`** | **`0,0244`** (`3,75 mdeg`) | **`0,0496`** | **Giảm `−82,89%` vs Không bù, `−63,53%` vs `v504`, `−96,66%` chattering!** |

> [!IMPORTANT] Đột phá ổn định Bode (`v505/v506 → v507 → v509 → v518`): Parallel EKF đạt giảm chấn dương trên cả 3 trục chủ đạo (`J1/J2/J3`), Mode 1U triệt hunting J1 `−95,4%` & `J1-D` đạt `16/16` PeakVib PASS
> Phân tích đáp ứng tần số Bode độc lập trên mô hình đàn hồi 2 khối lượng đã phát hiện giới hạn ổn định pha nghiêm trọng khi nối tiếp trực tiếp EKF 3 trạng thái (**Direct EKF**, bản `v505/v506`) vào khâu đạo hàm $K_d$: tại tần số mode đàn hồi cao **`33,3 Hz`** của khớp khuỷu J3, Direct EKF tạo góc trễ pha **`−99,02°`**, làm hệ số giảm chấn đổi dấu âm (**$\cos(-99{,}02^\circ) = -0{,}157 < 0$**). Chuyển sang **Parallel EKF** ở bản `v507` (`ev_blend = 0,25`, `λ_d = 0,960`) đã phục hồi pha J3 về `−48,9°` (`cos = +0,657 > 0`). Tiếp tục hiệu chỉnh đồng bộ bộ **6 hằng số chốt (`v509`–`v518`)** (`LQR_V507_EKF_EV_BLEND = 0,16`, `LQR_V505_EKF_LAMBDA_D = 0,940`, `LQR_V509_EKF_GAMMA_SCALE = 0,60`, `LQR_V505_LUGRE_LPF_ALPHA = 0,52`, `LQR_V508_LUGRE_VEPS_SCALE = 1,20`, `LQR_V509_LUGRE_KEP = 20,0`), chế độ giảm chấn theo vận tốc **`Mode 1U (VEL_SCHED_KD_AND_BL_SQ: 0,40 / 25,0 / 0,61 / 800,0)`** (**`ρ_9 = 0,92433 < 0,95`**, triệt hunting J1 `−95,4%`) và hiệu chỉnh **`J1-D`** (`LQR_V512_J1_BL_GAIN = 0,80`, `LQR_V514_J1_LUGRE_VEPS_SCALE = 1,60`, đạt `16/16` PeakVib PASS). Nhờ đó, biên pha Bode **`@ 33,3 Hz`** đạt **giảm chấn dương tuyệt đối trên cả 3 trục chủ đạo** ($\cos(\varphi)$ đạt `J1 = +0,9210`, `J2 = +0,5975`, `J3 = +0,8192`), triệt tiêu `0` dao động `33,3 Hz` và đạt **Parity C ↔ Python `SIL-17` = `0,00210 N·m`** (`0,002102 N·m ≤ 0,009 N·m`, `SIL-03 = 0,002466 N·m`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS ở `v518`**).

### 3.6.2. Kiểm định chuẩn công nghiệp ISO 9283:1998 (`30` chu kỳ lặp lại — Tách rõ Track A `STM32` vs Track B `DARE`)

Khối lập phương kiểm định **ISO 9283:1998** [16] đặt hoàn toàn trong vùng viết thư pháp ($x \in [220; 480]$, $y \in [-220; 220]\text{ mm}$, đường chéo không gian $P_2(270,-90,210) \to P_3(450,90,90)$ dài $281{,}42\text{ mm}$ cắt `40` mặt phẳng đo, nối tiếp góc gập $90^\circ$ tại $P_4(450,-90,90) \to P_6(330,-90,90)$ với $v_{\max} = 329{,}69\text{ mm/s}$, $v_{\text{corner}} = 216{,}27\text{ mm/s}$) được chạy song song trên **`30` chu kỳ lặp lại** chịu biến thiên tải ngẫu nhiên $\pm 10\%$, ma sát LuGre $\pm 8\%$, lực tiếp xúc bút $\pm 0{,}35\text{ N}$ và lượng tử hóa `4000 CPR` ($\pm 0{,}35\text{ count}$). Để bảo đảm minh bạch khoa học tuyệt đối, gói **`S2`** phân tách rõ hai nhánh độc lập: **Track A (`STM32_Actual`)** phản ánh `1:1` bảng độ lợi + Parallel EKF + Soft-Stribeck LPF + Gravity Compliance chạy thực tế trên `STM32H723`, và **Track B (`Academic_DARE_Ref`)** đóng vai trò cận đối chiếu học thuật DARE-LQI. Các chỉ tiêu chuẩn tính theo:

$$
AT_p = \max_{i=1\dots m} \|\bar{p}_i - p_{ci}\|_2, \qquad RT_p = \max_{i=1\dots m}\left(\bar{l}_i + 3 S_{li}\right), \qquad RP_l = \bar{l}_{\text{end}} + 3 S_{l,\text{end}} \tag{3.5}
$$

**Bảng 3.9: Kết quả kiểm định chuẩn công nghiệp ISO 9283:1998 (`30` chu kỳ lặp lại, tải $\pm 10\%$, Encoder `4000 CPR`, tách rõ Track A vs Track B)**

| Bộ điều khiển (2 khối lượng + Coupled LuGre `S2`) | Path `AT` / `RT` (mm) | Corner `CO` (mm) | Pose `RP` / `AP` (mm) | `ST` TB / P95 (ms) | Tải đỉnh J3 (% $T_R$) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **1. `PD + G(q)`** *(Baseline đối chứng)* | 1,7135 / 2,8564 | 4,2097 | 2,0618 / 0,6584 | 423,0 / 423,0 | 36,63% |
| **2. `LQR-DARE (LQI)`** *(Track B — Cận học thuật)* | 0,2400 / 0,3859 | 1,7545 | 0,2255 / 0,1518 | 76,5 / 359,6 | 41,53% |
| **3. `LQR_DARE_REF`** *(Track B — Đối chiếu mở rộng)* | **0,3283** / **0,4084** | **0,7479** | **0,2887** / **0,1265** | **336,1** / 341,0 | **51,71%** |
| **4. `Deep-LQR V6`** *(Track A — STM32 gốc)* | 0,4935 / 0,4723 | 1,3387 | 0,1869 / 0,1453 | **0,0 / 0,0** | 41,65% |
| **5. `Hybrid v504`** *(Track A — STM32 `0x07`)* | 0,5092 / 0,5557 | 0,9403 | 0,1286 / 0,1266 | **0,0 / 0,0** | 40,46% |
| **6. `HYBRID_V509_STM32` (`v518`)** *(Track A — CHỐT)* | **0,3289** / **0,4744** | **0,9898** | **0,1976** / **0,1895** | **0,0 / 0,0** | **39,05%** |

Kết quả Bảng 3.9 và Hình 3.9a khẳng định rõ đặc tính bổ trợ giữa hai nhánh. Trên **Track A (`HYBRID_V509_STM32` — chạy đúng `1:1` trên chip `STM32H723 v518`)**, bộ điều khiển đạt **`AT = 0,3289 mm`** (`−35,4%` vs `v504 0,5092 mm`, tốt hơn `5,21×` `PD + G`), **`RT = 0,4744 mm < 0,50 mm`**, **`CO = 0,9898 mm`** và **`RP = 0,1976 mm`** (tốt hơn `1,46×` Track B `0,2887 mm`). Đồng thời, Track A xác lập tức thời **`ST = 0,0 ms`** trong dải `±0,25 mm`, độ mượt mô-men `TV = 0,275 N·m/ms` và hạ tải đỉnh J3 xuống mức nhẹ nhất nhóm LQR (**`39,05% T_R`**, dự trữ **`60,95%`**). Trong khi đó, **Track B (`LQR_DARE_REF`)** cho biên bám danh nghĩa tương đương (`AT = 0,3283 mm`, `CO = 0,7479 mm`) nhưng đánh đổi bằng thời gian xác lập dài (**`ST = 336,1 ms`**), tải J3 cao hơn (`51,71% T_R`) và độ gắt mô-men $TV_\tau = 36{,}54\text{ N·m/ms}$ lớn gấp **`132,8×`** Track A.

### 3.6.3. Chứng minh giải tích ổn định Lyapunov UUB 6-DOF ghép nối trên `768` tư thế (`0` kẹp sàn `0,30·T_R`, $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m}$)

Áp dụng chuẩn chứng minh Chuyên khảo Toán học Bộ môn Cơ điện tử ĐHBK-ĐHĐN và Định lý 4.18 (Khalil [11]), mô hình LQR 6-DOF nâng cấp chứng minh ổn định lên **bài toán Lyapunov UUB cơ học 6-DOF ghép nối đầy đủ trên `768` tư thế** (`256` điểm lưới vùng viết × `3` mức biến thiên `±15% M(q)`, bảo toàn tương tác chéo với **`max|M23/M33| = 50,71%`**). Bài toán **gỡ bỏ hoàn toàn kẹp sàn giả tạo `0,30·T_R`** (`artificial_0p30_TR_floor_removed = True`) và nâng cận sai số mạng nơ-ron lên mức bảo thủ **$\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m/khớp}$** (`> 1,84 mN·m` Q15 thực đo, dự trữ **`35,87%`**, $\|\varepsilon_{\text{NN}}\|_2 = 6{,}124\text{ mN·m}$). Trên không gian sai số ghép nối $\xi = [e_q^T,\; \dot{e}_q^T,\; \tilde{d}^T]^T \in \mathbb{R}^{18}$ với ma trận quán tính đối xứng xác định dương $M(q) \in [3\times 10^{-5};\; 2{,}1871]\text{ kg}\cdot\text{m}^2$, hàm ứng viên cơ năng toàn phương (đơn vị Joule) thỏa mãn:

$$
V(\xi) = \frac{1}{2}\begin{bmatrix} e_q \\ \dot{e}_q \end{bmatrix}^T P(q) \begin{bmatrix} e_q \\ \dot{e}_q \end{bmatrix} + \frac{1}{2}\tilde{d}^T \Gamma_d^{-1} \tilde{d} > 0, \qquad \dot{V}(\xi) \le -\alpha_{\text{sys}} V(\xi) + \Delta_{\max} \tag{3.6}
$$

Trong miền không bão hòa $\Omega_{\text{sat}} = \{V \le c_{\text{sat}}\}$ với giới hạn mô-men hiệu dụng datasheet $T_{R,\text{eff}} = [22{,}5;\; 128{,}0;\; 54{,}0;\; 30{,}0;\; 26{,}5;\; 0{,}85]\text{ N·m}$, áp dụng bất đẳng thức Young với $\theta_1 = 0{,}30,\; \theta_2 = 0{,}25$ dưới hai mức dư ma sát LuGre (**`5%` danh định** và **`10%` khắc nghiệt**), năng lượng sai số suy giảm hàm mũ với tốc độ $\alpha_{\text{sys}} = 2{,}177\text{ s}^{-1}$ vào quả cầu hội tụ tối hậu $V_{\text{UUB}} = \Delta_{\max}/\alpha_{\text{sys}}$, kéo theo bán kính đầu bút $r_{\text{UUB,TCP}}$ và tỷ số bất biến tiến không chạm bão hòa mô-men $T_{R,\text{eff}}$:

$$
V_{\text{UUB}} = \frac{\Delta_{\max}}{\alpha_{\text{sys}}}, \qquad c_{\text{sat,min}} = \min_{i=1..6} c_{\text{sat},i} \gg V_{\text{UUB}} \Rightarrow \frac{c_{\text{sat,min}}}{V_{\text{UUB}}} = 18{,}56\times\;(\text{res } 5\%)\;\;/\;\;11{,}80\times\;(\text{res } 10\%) \tag{3.7}
$$

**Bảng 3.10: Chứng minh giải tích và kiểm chứng số Định lý Lyapunov UUB 6-DOF ghép nối trên `768` tư thế (`0` kẹp sàn `0,30·T_R`, $\varepsilon_{\text{NN}} = 2{,}5\text{ mN·m}$)**

| Khớp / Nhánh kiểm chứng (`768` tư thế) | $K_{p,\text{eff}}$ / $K_{d,\text{eff}}$ (N·m/rad) | $L_{\text{dob}}$ / $\lambda_\varepsilon$ ($\text{s}^{-1}$) | $r_{\text{UUB},q}$ (mrad / mdeg) | Biên $\tau_{T_R}$ (N·m) / $c_{\text{sat}}$ (J) | Tỷ số $c_{\text{sat}}/V_{\text{UUB}}$ |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** (`STM32_v518`, res 5%) | 87,18 / 14,08 | 67,21 / 2,74 | `6,068` / `347,7` | 19,80 / `0,19631` | `140,5×` |
| **J2** (`STM32_v518`, res 5%) | 2.965,06 / 98,93 | 47,90 / 14,38 | `1,056` / `60,5` | 85,16 / `0,27862` | `199,5×` |
| **J3** *(nút cổ chai)* (`STM32_v518`) | 4.813,35 / 110,72 | 26,59 / 21,14 | `0,813` / `46,6` | 30,24 / **`0,02593`** | **`18,6×`** |
| **J4** (`STM32_v518`, res 5%) | 335,51 / 7,08 | 47,89 / 21,63 | `3,082` / `176,6` | 25,39 / `0,32100` | `229,8×` |
| **J5** (`STM32_v518`, res 5%) | 144,21 / 3,36 | 43,85 / 19,58 | `4,647` / `266,3` | 22,91 / `0,54622` | `391,0×` |
| **J6** (`STM32_v518`, res 5%) | 0,10 / 0,002 | 32,83 / 2,90 | `168,07` *(xoay Z6)* | 0,75 / `0,73255` | `524,4×` |
| **Toàn hệ Track A `STM32` ($z = 120\text{ mm}$, 5% / 10%)** | $\lambda_{\min}(P) = 2{,}5445\times 10^{-5}$, $\lambda_{\min}(Q) = 0{,}014737$, `0` sàn `0,30·T_R` | **$\alpha_{\text{sys}} = 2{,}177$** / `459,28 ms` | **Home: `3,768 / 4,725 mm`**<br>**Max256: `5,258 / 6,593 mm`**<br>(RK4: **`0,0117 / 0,0180 mm`**) | $V_{\text{UUB}} = 1{,}397 / 2{,}197\text{ mJ}$<br>$c_{\text{sat,min}} = 25{,}928\text{ mJ}$ | **`18,56×` @ 5%**<br>**`11,80×` @ 10%** (`RK4 100%`) |
| **Bàn viết thực `STM32_v518_Mode1U_z0` ($z = 0\text{ mm}$, 5% / 10%)** | `Mode 1U` (`0,40×`), `J1-D` (`1,60×`), tương tác `M23/M33 = 43,55%`, `J_max = 714,09` | **$\alpha_{\text{sys}} = 2{,}008$** / **`498,0 ms`** | **Home: `4,2170 / 5,5055 mm`**<br>**Max256: `6,0041 / 7,8386 mm`**<br>(RK4: **`0,0117 / 0,0193 mm`**) | $V_{\text{UUB}} = 1{,}7885 / 3{,}0484\text{ mJ}$<br>$c_{\text{sat,min}} = 30{,}071\text{ mJ}$ | **`16,81×` @ 5%**<br>**`9,86×` @ 10%** (`RK4 100%`) |
| *Track B `DARE_LQI_REF` (5% / 10%)* | `768/768` tư thế hợp lệ | $\alpha_{\text{sys}} = 15{,}578$ / `64,19 ms` | Home: `0,551 / 0,670 mm`<br>Max256: `0,746 / 0,906 mm` *(RK4: `0,0123 / 0,0162`)* | $V_{\text{UUB}} = 0{,}183 / 0{,}271\text{ mJ}$<br>$c_{\text{sat,min}} = 5{,}361\text{ mJ}$ | **`29,24×` @ 5%**<br>**`19,81×` @ 10%** (`RK4 100%`) |

Kiểm chứng lưới **`768/768` cấu hình ghép nối** khắp bàn viết (Bảng 3.10 và Hình 3.9d) xác nhận tỷ lệ mô-men trọng lực tĩnh cực đại chỉ chiếm `[0,0; 18,67; 27,82; 2,93; 1,36; 0,0]%` $T_R$ (`< 28%` tại $z = 120\text{ mm}$; `[0,0; 19,93; 25,25; 2,66; 0,44; 0,0]%` tại $z = 0\text{ mm}$). Ngay cả khi xét đầy đủ tương tác chéo quán tính `50,71%`, bỏ kẹp sàn `0,30·T_R` và nâng sai số MLP lên `2,5 mN·m`, Track A **`STM32`** tại $z = 120\text{ mm}$ ($\tau_{\text{decay}} = 459{,}28\text{ ms}$) vẫn giữ vững **$c_{\text{sat}}/V_{\text{UUB}} = 18{,}56\times$ (5%) / $11{,}80\times$ (10%)** (`r_TCP = 3,768 / 5,258 mm`). Khi mở rộng sang mặt bàn viết thực **`STM32_v518_Mode1U_z0`** ($z = 0\text{ mm}$, bật đồng thời `Mode 1U 0,40×` + `J1-D 1,60×`, $\alpha = 2{,}008\text{ s}^{-1}$, $\tau_{\text{decay}} = 498{,}0\text{ ms}$), hệ tiếp tục bảo toàn biên bất biến tiến rộng **$16{,}81\times$ (5%) / $9{,}86\times$ (10%)** (`r_TCP = 4,2170 / 6,0041 mm` tại 5% và `5,5055 / 7,8386 mm` tại 10%, `RK4 100%`, sai số xác lập thực tế `0,0117 / 0,0193 mm`).

![Hình 3.9: (a) ISO 9283 (30 chu kỳ, Track A vs B); (b) Lọc nhiễu Encoder EKF ($\lambda_d = 0{,}940$); (c) Khử Stick-Slip LuGre ẩn; (d) Suy giảm Lyapunov $V(t)$ 6-DOF trên 768 tư thế dưới $T_R$](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig09_iso9283_ekf_lugre_va_uub_lyapunov_lqr.png)

---

# CHƯƠNG 4: TỔNG HỢP PHÂN TÍCH DAO ĐỘNG, CỘNG HƯỞNG VÀ LỰA CHỌN GIẢI PHÁP PA7 CHO ROBOT 6-DOF

## 4.1. Phổ 6 tần số riêng, bản đồ biến thiên tư thế và kiểm chứng độ mềm kết cấu

Toàn bộ chuỗi phân tích – mô phỏng dao động 6-DOF gồm $9$ mô-đun (`01..09`) được chuẩn hóa trên lõi chung **`_vib_core.py`**, cắt ròng **`−1.127 LOC`** và tăng tốc từ **`139,12 s → 11,06 s` wall (`11,87 s` step_sum, nhanh `12,58×`)**. Mô hình **gỡ sạch `0` lực cản skyhook phi vật lý**, bảo toàn phản lực đàn hồi **`−1,0·τ_el`** theo Định luật III Newton, đồng bộ ma trận quán tính **`M_ctrl = diag(M_link) + [J_arm[:5], 0.0]`** (`Kp/Kd/Ki` J2–J5 khớp `6/6` FW `v518`) trên mô hình Spong collocated `L_coll` (`virtual_kd_j1_0p55_removed = true`) và khử Oracle P2 (`p2_wear_oracle_free = true`). Toàn chuỗi đồng bộ khóa nhúng Notch K3 **`16,600 Hz (Q = 4,5)`**, chuỗi phanh `PB14` **`35 / 50 / 70 ms`**, giới hạn J2 **`128 N·m`**, xuất đủ **`13/13` PNG `300 DPI`** và **`10/10` JSON `0 NaN/Inf`** (tái kiểm Đợt 5 `S1 11,06 s → S2 14,11 s`: `45/45` khóa khớp `100%`, `22/22` PNG `300 DPI & AR ≤ 2,0407`).

Phân tích bài toán trị riêng tổng quát $(K_{\text{eff}}(q) - \omega^2 M(q))\phi = 0$ kết hợp kiểm chứng mô hình Spong 12-DOF [1] và dầm đàn hồi Euler–Bernoulli cho hợp kim nhôm 6061-T6 (`06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung/ket_qua_tong_hop_dao_dong.json`) xác lập bức tranh động lực học hoàn chỉnh của cánh tay robot (Hình 4.1, Hình 4.2 và Bảng 4.1):
- **Kiểm chứng mô hình tập trung khớp:** Tần số uốn bậc 1 của thân khâu nhôm Link 2 đạt `113,52 Hz` và Link 3 đạt `110,08 Hz` (cao gấp $8\text{–}9\times$ tần số khớp), chứng minh **$> 96{,}7\%$ độ mềm đàn hồi tập trung tại hộp số và cụm bích khớp**; sai lệch giữa mô hình 6-DOF và 12-DOF đầy đủ nhỏ hơn `0,974%` trên Mode 1–5.
- **Hiện tượng hoán đổi Mode (Mode Crossing) & Biến thiên tần số theo tư thế:** Khi cánh tay di chuyển từ tư thế Home xuống mặt phẳng bàn viết thư pháp (`X ∈ [320, 480], Y ∈ [−100, 100] mm`), Mode 1 chuyển từ mode gật J2+J3 (`13,561 Hz`) sang **mode lắc ngang khớp đế J1 (`12,252 Hz`, chiếm `99,74%` động năng modal)** và tụt xuống **`7,962 Hz`** khi vươn xa cực đại (`R = 713,8 mm`). Trên mặt phẳng bàn viết, Mode 1 biến thiên **$\pm 21{,}27\%$** (`10,58–16,14 Hz`) và Mode 2 biến thiên **$\pm 12{,}21\%$** (`13,15–16,80 Hz`) — vượt xa dải chịu đựng của bộ lọc ZV cổ điển ($\pm 3{,}5\%$).

**Bảng 4.1: Phổ 6 tần số dao động riêng (Hz) và khớp chi phối chính tại 4 tư thế chuẩn**

| Tư thế chuẩn | Tọa độ TCP (mm) | Mode 1 (Hz) | Mode 2 (Hz) | Mode 3 (Hz) | Mode 4 / 5 / 6 (Hz) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Home** `(0, 90, 0, 0, −90, 0)°` | `(428,0; 0; 206,0)` | **13,561** (J2+J3) | **14,489** (J1) | **27,608** (J3+J2) | 76,053 / 99,221 / 223,669 |
| **Tâm vùng viết** `(0, 70, −12, 0, −75, 0)°` | `(408,8; 0; −0,3)` | **12,252** (J1 99,7%) | **14,539** (J2+J3) | **25,790** (J3+J2) | 74,760 / 101,821 / 223,669 |
| **Vươn xa cực đại** `(0, 30, 60, 0, −90, 0)°` | `(713,8; 0; 41,0)` | **7,962** (J1 99,9%) | **10,496** (J2+J3) | **44,646** (J3+J2) | 75,194 / 100,712 / 223,669 |
| **Thu gọn** `(0, 125, −55, 0, −70, 0)°` | `(216,2; 0; 18,8)` | **19,095** (J3 85,9%) | **23,560** (J1) | **24,701** (J2) | 74,825 / 99,469 / 223,669 |

![Hình 4.1: Phổ 6 tần số dao động riêng và véc-tơ dạng dao động (Mode Shapes) tại 4 tư thế chuẩn](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig02_tan_so_rieng_6_mode_va_mode_shape.png)

Mở rộng kết quả phân tích trị riêng và dạng dao động tại 4 tư thế chuẩn rời rạc ở Hình 4.1 sang toàn bộ miền làm việc phẳng, Hình 4.2 biểu diễn bản đồ đồng mức biến thiên liên tục của hai mode thấp trội (Mode 1 và Mode 2) trên mặt bàn viết thư pháp với dải dịch tần $\pm 21{,}27\%$.

![Hình 4.2: Bản đồ biến thiên tần số riêng Mode 1, Mode 2 trên mặt phẳng bàn viết thư pháp (±21,27%)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png)

---

## 4.2. Giải mã gốc rễ hiện tượng rung lắc K1 và tiếng kêu "ặc ặc" K2/K3 qua biểu đồ Campbell

Kết hợp phân tích biểu đồ Campbell giao cắt giữa bậc kích thích động cơ bước / sóng hài KTE với các mode riêng (Hình 4.3) và mô phỏng động lực học phi tuyến (Hình 4.4) giải thích trọn vẹn $100\%$ nguyên nhân vật lý của hai sự cố thực nghiệm:

![Hình 4.3: Biểu đồ Campbell cộng hưởng bước/KTE và đối chiếu gợn mô-men 5 mức vi bước (400–6400 PPR)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png)

Từ các điểm giao cắt cộng hưởng giữa bậc kích thích động cơ bước – sóng hài KTE với các mode riêng trên biểu đồ Campbell (Hình 4.3), Hình 4.4 kiểm chứng trực tiếp bằng mô phỏng động lực học phi tuyến miền thời gian nhằm tái hiện và giải mã định lượng hiện tượng rung lắc khớp đế K1 cùng tiếng gằn cơ khí trên K2/K3.

![Hình 4.4: Giải mã định lượng hiện tượng rung lắc K1 ($r_{J,1}$ = 62,25–147,57) và gằn "ặc ặc" K2/K3](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png)

- **1. Gốc rễ rung lắc khớp đế K1 (`GT85C 18:1`):** Do tỷ số truyền thấp ($N_1 = 18$), tỷ số lệch quán tính $r_{J,1} = M_{11}/(N_1^2 J_{m,1})$ vọt lên **`62,25 : 1`** ở vùng viết và **`147,57 : 1`** khi vươn xa (vượt xa ngưỡng ổn định $10:1$), kéo tần số cộng hưởng bước $f_{0,\text{J1}}$ sụt xuống **`28,12 Hz`** (tốc độ khớp $2{,}81^\circ/\text{s}$). Trong bước quay $25^\circ$, đầu bút lắc tới **`1,406 mm`** (vùng viết) và **`5,783 mm`** (vươn xa), với đuôi rung dư kéo dài **`0,786–1,004 s`**.
- **2. Gốc rễ tiếng kêu "ặc ặc" khớp vai K2 (`SD64 70:1`, khe hở $7\text{ arcmin}$) và khớp khuỷu K3 (`CSF-17-100-2UH 100:1`):** Tần số cộng hưởng bước mang tải của K2 (**`109,97 Hz`**, $f_0/2 = 54{,}98\text{ Hz}$) và K3 (**`149,32 Hz`**, $f_0/2 = 74{,}66\text{ Hz}$) rơi trúng tâm dải cộng hưởng trung tần $80\text{–}200\text{ Hz}$ đúng ngay dải tốc độ viết chậm **`1,0–3,4 °/s`**. Trên mô hình 2-mass collocated `L_coll` đồng bộ SSOT ($\sigma_0 = 4200$, $\sigma_1 = 38$, `0` skyhook, đủ `−1,0·τ_el`), ở cấu hình cũ `400 PPR` vòng hở (gợn mô-men bước `38,27% T_h`), sự cộng hưởng với ma sát LuGre/Stribeck và khe hở `SD64` gây gợn vận tốc **`14,41%`**, xung va đập răng **`11,32 N·m`** và sai số bám `1,171 mrad` trên K2! Ngoài ra, sóng hài KTE bậc $4\times/2\times$ của `CSF-17-100` trên K3 kích thẳng Mode 2 ($14{,}54\text{ Hz}$) đúng tại tốc độ khớp **`13,1 °/s`** và **`26,1 °/s`** (`0,822 mm` ngay cả khi lên `4000 PPR` vòng hở).
- **3. Hiệu quả triệt tiêu bằng nâng cấp `4000 PPR` + Lọc & LQR:** Chuyển vi bước sang **`4000 PPR`** giảm ngay **`−19,78 dB`** gợn mô-men bước và khớp `1:1` với `4000 CPR` encoder; kết hợp vòng kín LQR-Encoder + Biquad Notch kéo gợn vận tốc stick-slip K2 từ **`14,41%` xuống `2,46%` (`−82,9%`)**, kéo xung va đập mô-men K2 từ **`11,32 N·m` xuống `1,45 N·m` (`−87,2%`)**, hạ sai số bám từ `1,171` xuống **`0,010 mrad` (`−99,1%`)**, và cắt đỉnh KTE K3 từ **`0,822 mm` xuống `0,194 mm` (`−76,44%`)**!

---

## 4.3. So sánh 7 phương án chống rung, lựa chọn PA7 và kiểm chứng 3 chữ thư pháp thực tế

Đối chiếu hệ thống $7$ phương án chống rung (**PA1–PA7**, kế thừa lý thuyết tạo dạng xung ZV/ZVD/EI [3, 4, 5]) dưới cả điều kiện danh định ($\Delta f = 0\%$) và lệch tần số $\pm 20\%$ (Bảng 4.2 và Hình 4.5) chứng minh **Phương án PA7 (`S-Curve 7 pha + EI 5% + Biquad Notch + LQR-Encoder 4000 CPR`)** vượt trội toàn diện trên mọi tiêu chí kỹ thuật lẫn chi phí nhúng.

**Bảng 4.2: So sánh định lượng 7 phương án chống rung (PA1–PA7) trên mô hình 2-mass collocated chuẩn hóa `L_coll` không skyhook (`S1`) và lựa chọn PA7**

| Mã & Phương án chống rung | Rung dư 0% (mm / giảm %) | Rung dư ±20% (% gốc / giảm %) | Xác lập AC ±0,05 mm (0% / ±20%, ms) | Dải bền vững 5% (%) | WCET STM32H723 (µs / % CPU) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **PA1:** Hình thang (Không lọc) | 0,7684 (0,0%) | 166,71% (0,0%) | 698,5 / 792,5 | 0,0 | 0,45 / 0,045% |
| **PA2:** S-Curve 7 pha (Jerk) | 0,1757 (−77,13%) | 1,87% (−98,13%) | 578,5 / 578,5 | 0,0 | 1,15 / 0,115% |
| **PA3:** ZV Shaper (2 xung) | 0,0059 (−99,23%) | 34,47% (−65,53%) | 475,0 / 578,5 | 7,0 | 0,85 / 0,085% |
| **PA4:** ZVD Shaper (3 xung) | 0,0096 (−98,75%) | 1,24% (−98,76%) | 521,5 / 521,5 | 30,8 | 1,05 / 0,105% |
| **PA5:** EI Shaper 5% (3 xung) | 0,1530 (−80,09%) | 1,24% (−98,76%) | 569,0 / 569,0 | 42,2 | 1,05 / 0,105% |
| **PA6:** 2-Mode ZVD (9 xung) | 0,0107 (−98,61%) | 4,83% (−95,17%) | 572,0 / 577,0 | 76,0 | 1,72 / 0,172% |
| **PA7: S-Curve + EI 5% + Notch + LQR** *(CHỌN)* | **0,0229 (−97,02%)** | **0,77% (−99,23%)** | **621,0 / 621,0** | **65,0** | **8,40 / 0,840%** |

![Hình 4.5: So sánh toàn diện 7 phương án chống rung (PA1–PA7) và cơ sở lựa chọn PA7](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig07_so_sanh_toan_dien_7_phuong_an.png)

Trên mô hình vật lý không skyhook chuẩn hóa `L_coll` (Bảng 4.2), các phương án vòng hở PA3/PA4/PA6 tuy đạt rung dư nhỏ tại đúng tần số danh định $\Delta f = 0\%$ nhưng nhanh chóng suy giảm khi tần số lệch $\pm 20\%$ (`1,24%–34,47%`) và thiếu vòng kín kháng nhiễu. Ngược lại, **PA7** dẫn đầu tuyệt đối về độ bền vững lệch tần số **`±20%` với rung dư chỉ `0,77%` (`0,0059 mm`, triệt tiêu `−99,23%`)**, rung dư danh định **`0,0229 mm (−97,02%)`**, thời gian xác lập AC phẳng tuyệt đối `621,0 / 621,0 ms` và độ vọt lố chỉ `0,0571%`. Lưu ý minh bạch: sai số tĩnh còn dư `e_ss ≈ 0,0791 mm` trong bài toán bước đơn Module 04 phát sinh tự nhiên do vùng chết khe hở hộp số `7'` kết hợp ma sát tĩnh Stribeck trước khi bật nhánh bù võng và ma sát tĩnh tại Module 09.

Kiểm chứng **PA7 Full Hybrid collocated `L_coll`** (gồm Notch K3 3 tầng `16,600 Hz Q = 4,5`, `0` skyhook, đầy đủ `−1,0·τ_el`) trên $3$ quỹ đạo chữ thư pháp thực tế (`A.xlsx`, `Đ.xlsx`, `X.xlsx` ở tốc độ thực $1{,}0\times$, $\Delta t = 2\text{ ms}$, $v_{\text{TCP}} = 93{,}1\text{–}112{,}9\text{ mm/s}$, Hình 4.6) mang lại kết quả nhất quán cao:
- **Chữ A:** TCP Vib RMS giảm từ `2,1056 → 0,1295 mm` (**`−93,85%`**), Peak giảm `12,3369 → 0,4764 mm` (**`−96,14%`**), Contour giảm `0,9682 → 0,3045 mm`, FFT J1/J2/J3 suy hao `−28,07 / −15,55 / −10,56 dB`.
- **Chữ Đ:** TCP Vib RMS giảm từ `1,8327 → 0,1540 mm` (**`−91,60%`**), Peak giảm `7,8879 → 0,4868 mm` (**`−93,83%`**), Contour giảm `0,6950 → 0,4911 mm`, FFT J1/J2/J3 suy hao `−25,96 / −12,81 / −13,58 dB`.
- **Chữ X:** TCP Vib RMS giảm từ `1,8030 → 0,1452 mm` (**`−91,95%`**), Peak giảm `6,0960 → 0,5861 mm` (**`−90,39%`**), Contour giảm `0,8717 → 0,2729 mm`, FFT J1/J2/J3 suy hao **`−19,71 / −9,90 / −9,28 dB`**.
- **Trung bình 3 chữ (`A / Đ / X`):** Giảm **`−93,85% / −91,60% / −91,95%`** (TB **`−92,47%`**) TCP Vib RMS (mọi chữ $\le 0{,}1540\text{ mm}$), giảm **`−93,45%`** TCP Vib Peak (mọi chữ $\le 0{,}5861\text{ mm}$).

![Hình 4.6: Đáp ứng quỹ đạo đầu bút TCP trên 3 chữ thư pháp thực tế (A, Đ, X) trước và sau khi áp dụng PA7](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png)

---

## 4.4. Chứng minh giải tích ổn định Lyapunov (24 trạng thái, 1 kHz, ISS) và Chứng nhận Monte Carlo 5.000 mẫu

### 4.4.1. Chứng minh ổn định Lyapunov liên tục, rời rạc 1 kHz và biên bền vững ISS trên 4 tư thế & 8 góc cực trị

Để hoàn tất chứng nhận toán học chặt chẽ cho hệ kín **PA7 (`LQR-Encoder + bù xoắn DOB`) trên mô hình khớp đàn hồi 2 khối lượng Spong 6 trục** (`17,9933 kg`, nguồn xác thực `07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/ket_qua_lyapunov_mc5000.json`), hệ phương trình sai lệch trạng thái $12$ bậc tự do (**$24$ trạng thái**: $6$ góc khâu $e_q$, $6$ góc rotor quy đổi $e_\theta$ cùng $12$ vận tốc) được biến đổi đồng dạng sang **tọa độ chuẩn hóa năng lượng cơ học** $z = [K_{cl}^{1/2} e;\; M^{1/2}\dot{e}]^T$ (thỏa mãn $\|z\|_2^2 = 2 E_{\text{mech}}$ tính bằng Joule, bảo toàn $100\%$ phổ trị riêng của $A_{cl}$):

$$
\dot{z} = A_{cl} z + B_d W_d u_d(t), \qquad A_{cl} = \begin{bmatrix} 0 & K_{cl}^{1/2} M^{-1/2} \\ -M^{-1/2} K_{cl}^{1/2} & -M^{-1/2} D_{cl} M^{-1/2} \end{bmatrix}, \qquad A_d = \exp(A_{cl} T_s) \tag{4.1}
$$

với chu kỳ ngắt ISR $T_s = 1{,}0\text{ ms}$ ($f_s = 1\,000\text{ Hz}$). Xét hàm năng lượng bậc hai $V(z) = z^T P z$ và hàm rời rạc $V_d(z_k) = z_k^T P_d z_k$ giải chính xác cặp **phương trình Lyapunov đại số liên tục và rời rạc** ($Q = Q_d = I$):

$$
A_{cl}^T P + P A_{cl} = -Q, \qquad A_d^T P_d A_d - P_d = -Q_d \tag{4.2}
$$

Khi chịu nhiễu tổng hợp bị chặn $d(t) = W_d u_d(t)$ ($\|u_d\|_\infty \le \kappa_d$, đại diện cho phần dư ma sát phi tuyến Stribeck chưa bù và sóng hài KTE với mức danh định $1\times$ là $\|d_{\text{nom}}\|_2 = 0{,}6759\text{ N·m}$), bất đẳng thức Young và bổ đề Gronwall xác lập **biên ổn định Đầu vào – Trạng thái (Input-to-State Stability — ISS [11])** và cực đại chính xác độ lệch đầu bút TCP trên elip bất biến Lyapunov $\{z : z^T P z \le V_{\text{ult}}(\kappa_d)\}$:

$$
V_{\text{ult}}(\kappa_d) = \frac{4\lambda_{\max}(P)\|P B_d W_d\|_2^2}{\lambda_{\min}(Q)^2}\,\kappa_d^2, \qquad \|e_{\text{TCP}}\|_{\text{ISS}}(\kappa_d) = \sqrt{\lambda_{\max}\left(C_{\text{TCP}} P^{-1} C_{\text{TCP}}^T\right) V_{\text{ult}}(\kappa_d)} \tag{4.3}
$$

Phép kiểm chứng thực thi đầy đủ trên **`4/4` tư thế đại diện** (`Tâm viết`, `Home`, `Duỗi cực đại 714 mm`, `Thu gọn 216 mm`) và **`8/8` góc cực trị bất định đồng thời** ($\pm 20\%$ khối lượng $\times \pm 20\%$ độ cứng $\times \pm 30\%$ cản tại tâm vùng viết) trên **mô hình Spong collocated `v509` thuần mô-men (`0` skyhook, đầy đủ `−1,0·τ_el`)**, đối chiếu với chế độ Stiff $K_{em}$ và hệ rút gọn 12 trạng thái (Bảng 4.3 và Hình 4.7).

**Bảng 4.3: Chứng minh giải tích ổn định Lyapunov 24 trạng thái liên tục, rời rạc (ISR 1 kHz) và biên ISS trên 4 tư thế & 8 góc cực trị (`0` skyhook)**

| Cấu hình & Tư thế kiểm chứng (Bậc) | $\max\mathrm{Re}(\lambda(A_{cl}))$ ($\text{s}^{-1}$) | $\lambda_{\min}(P) > 0$ | $\rho(A_d) < 1$ (`1 kHz`) | Frobenius $\text{res}_c$ / $\text{res}_d$ | Biên ISS $1\times$ (mm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Tâm viết** — Spong Collocated `v518` (`24`) | **−5,8622** | $1{,}063 \times 10^{-4}$ | **0,994155** | **$1{,}71 \times 10^{-12}$** / **$1{,}33 \times 10^{-13}$** | **2,3635** *(DC `0,8161`)* |
| **Home** — Spong Collocated `v518` (`24`) | −5,8622 | $1{,}063 \times 10^{-4}$ | 0,994155 | $2{,}23 \times 10^{-12}$ / $1{,}06 \times 10^{-13}$ | 2,0682 *(DC `0,8542`)* |
| **Duỗi cực đại** (`714 mm`) — Spong `v518` (`24`) | −2,9415 | $1{,}063 \times 10^{-4}$ | 0,997063 | $1{,}92 \times 10^{-12}$ / $1{,}44 \times 10^{-13}$ | 4,5320 *(DC `1,4173`)* |
| **Thu gọn** (`216 mm`) — Spong `v518` (`24`) | −5,8622 | $1{,}063 \times 10^{-4}$ | 0,994155 | $1{,}47 \times 10^{-12}$ / $9{,}52 \times 10^{-14}$ | 1,5911 *(DC `0,4403`)* |
| **8 góc cực trị** ($\pm 20\%$ M, $\pm 20\%$ K, $\pm 30\%$ $\zeta$) (`24`) | **−8,0277 .. −4,6217** | $\ge 6{,}168 \times 10^{-5}$ | **$\le 0{,}995389$** | **$\le 4{,}07 \times 10^{-12}$** / **$\le 1{,}64 \times 10^{-13}$** | **1,8002 .. 3,0308** (`8/8 PASS`) |
| *Đối chiếu:* Tâm viết — Collocated Stiff $K_{em}$ (`24`) | −3,2942 | $3{,}682 \times 10^{-5}$ | 0,996711 | $2{,}88 \times 10^{-12}$ / $2{,}83 \times 10^{-13}$ | 1,8117 |
| **Tâm viết** — Hệ kín LQR-Encoder rút gọn (`12`) | **−9,7653** | $9{,}703 \times 10^{-4}$ | **0,990282** | **$4{,}50 \times 10^{-14}$** / **$3{,}61 \times 10^{-14}$** | **0,3634** |

![Hình 4.7: Chứng minh giải tích ổn định Lyapunov 24 trạng thái (phổ trị riêng P, cực rời rạc 1 kHz, suy giảm năng lượng V(z(t)) và biên ISS theo nhiễu Stribeck + KTE)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/fig10_chung_minh_on_dinh_lyapunov_va_iss.png)

Toàn bộ **`4/4` tư thế và `8/8` góc cực trị đạt `100% PASS`** cả tiêu chuẩn Hurwitz liên tục lẫn Schur rời rạc $1\text{ kHz}$ ($P = P^T > 0$, **`max Re = −5,8622 s⁻¹`**, **`ρ(A_d) = 0,994155 < 1`** tại tâm viết, $\text{res}_c = 1{,}71 \times 10^{-12}$, $\text{res}_d = 1{,}33 \times 10^{-13}$, năng lượng tự do suy giảm đơn điệu `100,0%`). Khi gỡ bỏ hoàn toàn lực cản skyhook phi vật lý và đồng bộ `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` khớp FW `v518`, phổ trị riêng phản ánh trung thực tốc độ tiêu tán cơ học thực tế của cụm truyền động collocated phía động cơ; mọi đáp ứng mô phỏng dưới nhiễu Stribeck + KTE (`0,2143 mm` tại $1\times$ và `0,6428 mm` tại $3\times$) đều nằm gọn dưới biên ISS lý thuyết (**`2,3635 mm`** tại $1\times$, `7,0905 mm` tại $3\times$; biên DC tĩnh `0,8161 mm`).

### 4.4.2. Chứng nhận độ bền vững Monte Carlo 5.000 mẫu bất định đồng thời và phân tích độ nhạy Sobol 7 yếu tố

Ngoài miền tuyến tính hóa, chiến dịch **Monte Carlo $N = 5\,000$ mẫu độc lập** (`seed = 20260707`) tích phân phi tuyến trên mô hình 2-mode 2-mass collocated `v509` có đủ khe hở `BL2 = 7,0'`, `1,0×` ma sát Stribeck SSOT, `0` skyhook và đầy đủ `−1,0·τ_el`. Phép thử tác động đồng thời **$7$ nguồn bất định độc lập** (khối lượng $\pm 20\%$, độ cứng hộp số $K_j \pm 20\%$, cản kết cấu $\zeta \pm 30\%$, ma sát Stribeck $\pm 25\%$, khe hở backlash $\pm 15\%$ kèm KTE $2\times$, jitter encoder `[0,5×; 1,5×]` và pha lượng tử hóa dưới bước `[−0,5; +0,5]`), kết hợp phân rã độ nhạy **Spearman** ($\rho_s$) và **Sobol Saltelli 7 yếu tố** [12] ($9\,216$ lần đánh giá/phương án) để xác thực độ bền vững thống kê của PA7 (Bảng 4.4 và Hình 4.8).

**Bảng 4.4: Thống kê phân vị, tỷ lệ đạt ngưỡng và khoảng tin cậy 99% CI trên 5.000 mẫu Monte Carlo 7 yếu tố bất định (`0` skyhook)**

| Phương án & Chỉ tiêu ($N = 5\,000$) | Mean [99% CI] / Median (mm) | P95 / P99 [99% CI] (mm) | Max (mm) | Đạt `< 0,15` / `< 0,50` mm [99% CI] | Xác lập TB (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Unshaped (PA1)** — Rung dư AC | 1,3016 `[1,286; 1,317]` / 1,1530 | 2,1559 / 2,3050 `[2,286; 2,340]` | 2,4706 | **0,00%** `[0,00; 0,11%]`<br>**0,24%** (`12/5.000`) | 1.302,8 |
| **Unshaped (PA1)** — Tổng sai số đỉnh | 1,2743 `[1,259; 1,290]` / 1,1139 | 2,1437 / 2,2855 `[2,270; 2,302]` | 2,3848 | **0,00%** `[0,00; 0,11%]`<br>**0,00%** `[0,00; 0,11%]` | 1.302,8 |
| **PA7 Full** — Rung dư AC thuần | **0,0577** `[0,0550; 0,0603]` / **0,0252** | **0,2443** / **0,2961** `[0,2928; 0,2996]` | **0,3179** | **88,96%** (`4.448/5.000`)<br>**100,00%** (`5.000/5.000`) | **1.247,9** |
| **PA7 Full** — Tổng sai số đỉnh | **0,0969** `[0,0953; 0,0985]` / **0,0992** | **0,1708** / **0,2033** `[0,2000; 0,2068]` | **0,2227** | **89,06%** (`4.453/5.000`)<br>**100,00%** (`5.000/5.000`) | **1.247,9** |

![Hình 4.8: Chứng nhận Monte Carlo 5.000 mẫu bất định đồng thời (Histogram, ECDF 99% CI và phân tích độ nhạy Spearman / Sobol 7 yếu tố)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/fig11_chung_nhan_monte_carlo_5000_mau.png)

Ba kết luận thống kê trọng yếu rút ra từ Bảng 4.4 và Hình 4.8 gồm:
- **Chứng nhận `100,0%` đạt `< 0,50 mm` và `89,06%` đạt `< 0,15 mm` tổng đỉnh (`88,96%` rung AC):** Trên mô hình chuẩn hóa `L_coll` khắc nghiệt đủ khe hở `7,0'` + `1,0×` Stribeck không skyhook, PA7 đạt **`5.000/5.000 = 100,00% < 0,50 mm`** (khoảng tin cậy Clopper–Pearson `99% CI = [99,8941%; 100,0000%]`, biên dưới `99,9079%`) và **`4.453/5.000 = 89,06% < 0,15 mm`** tổng đỉnh (`99% CI = [87,88%; 90,17%]`; riêng rung dư AC đạt **`4.448/5.000 = 88,96% < 0,15 mm`**), đối lập hoàn toàn với Unshaped PA1 (`0,00%` tổng đỉnh ở cả hai ngưỡng và chỉ `0,24%` rung AC `< 0,50 mm`).
- **Suy giảm áp đảo toàn dải phân vị:** PA7 kéo Mean rung dư AC từ **`1,3016 → 0,0577 mm` (`−95,57%`)**, Mean tổng sai số đỉnh từ **`1,2743 → 0,0969 mm` (`−92,40%`)**, P99 tổng đỉnh từ `2,2855 → 0,2033 mm` (**`−91,10%`**), và cực trị xấu nhất trong `5.000` mẫu chỉ là `Max = 0,2227 mm` (giảm `10,7×` so với `2,3848 mm` Unshaped).
- **Phân rã Sobol Saltelli 7 yếu tố (`7/7` hợp lệ, `sum(S1) = 0,0829 ≤ 1,0`):** Trên hệ Unshaped, khối lượng ($S_1 = 26{,}7\%$, $S_T = 72{,}4\%$, $\rho_s = +0{,}4079$) và độ cứng hộp số $K_j$ ($S_1 = 24{,}9\%$, $S_T = 67{,}4\%$, $\rho_s = -0{,}4290$) chi phối mạnh phương sai rung. Khi kích hoạt **PA7**, hiệu ứng chính bậc 1 sụp đổ đồng loạt (`mass` $S_1: 26{,}7\% \to 1{,}5\%$, `stiffness` $S_1: 24{,}9\% \to 0{,}0\%$, tổng **`sum(S1) = 0,0829 ≤ 1,0`** chứng tỏ `7/7` chỉ số Sobol hoàn toàn hợp lệ vật lý), và phần phương sai vi mô còn lại (quanh `96,9 µm`) chuyển sang tương tác phi tuyến bậc cao của ma sát Stribeck ($S_T = 77{,}7\%$), khối lượng ($S_T = 71{,}2\%$), độ cứng ($S_T = 68{,}1\%$), khe hở backlash ($S_T = 37{,}8\%$) và cản ($S_T = 37{,}4\%$), còn nhiễu jitter/lượng tử hóa encoder hầu như bằng không (`0,01% / 0,00%`).

---

## 4.5. Bản đồ tần số 225 tư thế vùng viết, chứng minh PA7 2-Mode EI 5% cố định và đáp ứng FRF Bode 1–300 Hz (Module 08)

Module `08` (`08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF/ket_qua_vung_viet_225_frf.json`) trả lời hai câu hỏi phản biện cốt lõi: liệu bộ lọc tạo dạng xung tham số cố định có giữ rung dư dưới $5\%$ trên toàn mặt bàn viết khi tần số riêng dịch mạnh theo tư thế hay không, và khâu tiền định hình có làm suy giảm biên pha vòng kín hay không? Mô-đun quét giải tích trên đủ **`15 × 15 = 225` tư thế** ($X \in [220;\; 480]\text{ mm}$, $Y \in [-220;\; 220]\text{ mm}$, $Z = 0\text{ mm}$, $\text{RPY} = (-170^\circ,\; 12^\circ,\; 0^\circ)$; **`225/225` nghiệm IK hợp lệ**, $\text{IK–FK} \le 2{,}472 \times 10^{-13}\text{ mm}$) đồng thời khảo sát hàm đáp ứng tần số **FRF Bode $H(j\omega)$ dải `1–300 Hz`** (Bảng 4.5, Bảng 4.6 và Hình 4.9).

- **1. Phân bố không gian tần số riêng và tỷ số lệch quán tính trên `225/225` tư thế bàn viết:**
   - **Mode 1 ($f_1$):** Biến thiên rộng từ **`9,761 Hz`** (vươn xa) đến **`18,608 Hz`** (thu gọn), trung bình `14,199 Hz`, biên độ biến thiên **`±31,15%`** (trong đó khớp đế K1 chi phối tại `180/225` tư thế và cụm K2+K3 chi phối tại `45/225` tư thế sát đế; mô hình thay thế 10 cơ sở đạt `RMSE(f1) = 0,4582 Hz` trên cả vùng rộng `260×440 mm`).
   - **Mode 2 ($f_2$):** Biến thiên từ **`12,432 Hz`** đến **`21,771 Hz`**, trung bình `15,902 Hz` (**`±29,37%`**); **Mode 3 ($f_3$):** biến thiên `23,933–29,929 Hz` (trung bình `25,211 Hz`, `±11,89%`).
   - **Tỷ số lệch quán tính khớp đế $r_{J,1}(x, y)$:** Nằm trong dải **`19,77–98,17`** (trung bình `50,24`), với **`225/225 = 100%` tư thế vượt xa ngưỡng `10:1`**, khẳng định nhu cầu bắt buộc phải có khử rung chủ động trên mọi điểm của bàn viết.

**Bảng 4.5: Đối chiếu rung dư trên toàn bộ lưới 225/225 tư thế vùng viết ($15\times 15$) giữa 5 bộ tạo dạng tham số cố định**

| Bộ tạo dạng xung cố định (Không cần lập lịch trực tuyến) | Số xung & Tổng trễ (ms) | Rung dư Mode 1: TB / Max (`< 5%`) | Rung dư Mode 2: TB / Max (`< 5%`) | Rung dư kết hợp $\max(V_1, V_2)$: TB / Max | Tỷ lệ đạt chuẩn `< 5%` đồng thời 2 Mode |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **ZV** (`fn1 = 12,252 Hz`) | 2 xung · `40,84 ms` | `28,86% / 66,88%` (`24/225`) | `40,03% / 85,14%` (`2/225`) | `41,06% / 85,14%` | **`0 / 225` (`0,00%`)** |
| **ZVD** (`fn1 = 12,252 Hz`) | 3 xung · `81,67 ms` | `12,62% / 44,74%` (`110/225`) | `20,17% / 72,48%` (`51/225`) | `20,49% / 72,48%` | **`44 / 225` (`19,56%`)** |
| **EI 5% đơn mode** (`fn1 = 12,252 Hz`) | 3 xung · `81,67 ms` | `11,69% / 42,61%` (`133/225`) | `17,66% / 71,96%` (`81/225`) | `18,22% / 71,96%` | **`81 / 225` (`36,00%`)** |
| **2-Mode ZVD danh định** (`12,252 × 14,539 Hz`) | 9 xung · `150,49 ms` | `1,02% / 7,03%` (`212/225`) | `2,74% / 30,44%` (`190/225`) | `2,83% / 30,44%` | **`190 / 225` (`84,44%`)** |
| **PA7 2-Mode EI 5% cố định** (`12,252 × 18,500 Hz`) *(CHỌN)* | **9 xung · `135,76 ms`** | **`0,73% / 2,04%` (`225/225`)** | **`0,59% / 2,18%` (`225/225`)** | **`0,88% / 2,18%`** | **`225 / 225` (`100,00%`, biên `2,29×`)** |

Bảng 4.5 chứng minh một kết quả thực tiễn quan trọng: nhờ tích chập hai khâu `EI 5%` phủ trọn dải hợp nhất `9,76–21,77 Hz` (`EI_5%(12,252 Hz) * EI_5%(18,500 Hz)`), bộ lọc cố định **PA7 2-Mode EI 5%** đạt **`225/225 = 100,00%` tư thế `< 5%`** đồng thời cả Mode 1 và Mode 2. Cực trị xấu nhất toàn bàn viết chỉ là **`2,04%` (Mode 1) và `2,18%` (Mode 2)** — nhỏ hơn ngưỡng cho phép **`2,29×`** mà **không cần lập lịch lại hệ số trực tuyến** (vượt xa ZV `0/225`, ZVD `44/225`, EI 5% đơn mode `81/225` và 2-Mode ZVD danh định `190/225`). Khi ghép nối tiếp bộ lọc khía Biquad Notch Mode 3, rung dư Mode 3 trung bình tiếp tục giảm từ `15,63%` xuống còn `6,36%`.

- **2. Đáp ứng tần số FRF Bode `1–300 Hz` collocated (`Td = 1,2 ms`, `0` skyhook) và Chứng minh bảo toàn `100%` biên dự trữ pha:**

**Bảng 4.6: Suy giảm đỉnh cộng hưởng FRF Bode `1–300 Hz` và biên dự trữ collocated `L_coll` ở `Td = 1,2 ms` (`0` skyhook, Notch K3 `16,600 Hz`)**

| Kênh FRF (`1–300 Hz`) & $f_n$ (Hz) | Đỉnh vòng hở (dB) | Đỉnh `LQR-Enc + DOB` (dB / giảm) | Đỉnh `PA7 Full` (dB / tổng giảm) | PM: Hở $\to$ Liên tục $\to$ Rời rạc (`Td = 1,2 ms`) | GM (`Td = 1,2 ms`) / BW −3 dB |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Trục J1 (Mode 1)** (`12,252`) | `+24,64` | `+21,34` (`−3,30 dB`) | **`−51,75` (`−76,39 dB` / ±1,5%: `−59,71 dB`)** | `3,36°` $\to$ `79,35°` $\to$ **`78,50°`** *(×23,36)*<br>(Mode 1U `0,40×`: **46,37°**) | **`5,23 dB`** (Mode 1U: **12,90 dB**) / `2,35 Hz` *(ref `19,01`)* |
| **Trục J2 (Mode 2)** (`14,539`) | `+21,41` | `+17,69` (`−3,72 dB`) | **`−68,06` (`−89,47 dB` / ±1,5%: `−72,17 dB`)** | `4,88°` $\to$ `81,13°` $\to$ **`77,56°`** *(×15,89)* | **`10,01 dB`** / `9,88 Hz` *(ref `18,03`)* |
| **Trục J3 (Mode 3)** (`25,790` + `16,60`) | `+16,86` | `+12,77` (`−4,09 dB`) | **`−44,79` (`−61,65 dB` / ±1,5%: `−31,23 dB`)** | `8,29°` $\to$ `94,81°` $\to$ **`89,24°`** *(×10,76)* | **`9,11 dB`** / `13,14 Hz` *(ref `16,14`)* |
| **MIMO TCP $\sigma_{\max}$ — Mode 1** (`12,252`) | `+21,43` | `+18,14` (`−3,29 dB`) | **`−29,76 dB` (tổng giảm `−51,19 dB`)** | **Bảo toàn `100%` PM/GM** *(FIR + Notch tiền định hình)* | Băng thông cắt `< 25 Hz` |
| **MIMO TCP $\sigma_{\max}$ — Mode 2** (`14,539`) | `+24,54` | `+20,76` (`−3,78 dB`) | **`−47,00 dB` (tổng giảm `−71,54 dB`)** | **Bảo toàn `100%` PM/GM vòng kín** | Không đỉnh thứ cấp |
| **MIMO TCP $\sigma_{\max}$ — Mode 3** (`25,790`) | `+16,18` | `+12,13` (`−4,05 dB`) | **`−2,27 dB` (tổng giảm `−18,45 dB`)** | **Bảo toàn `100%` PM/GM vòng kín** | Đủ 3 tầng Notch K3 (`16,60 Hz Q=4,5`) |

![Hình 4.9: (a–b) Bản đồ tần số riêng 225 tư thế vùng viết; (c) PA7 2-Mode EI 5% đạt 225/225 < 5% (Max 2,18%); (d) FRF Bode 1–300 Hz bảo toàn biên $L_{\text{coll}}$ ($T_d = 1{,}2$ ms)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF/fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png)

Trên Hình 4.9a–b, bản đồ tần số riêng `225` tư thế trên mặt phẳng vùng viết biến thiên trong dải Mode 1 `9,76–18,61 Hz` và Mode 2 `12,43–21,77 Hz`. Về ổn định vòng kín (Hình 4.9d & Bảng 4.6), bộ **2-Mode EI 5% Shaper** (lọc FIR 9 xung dương, $\sum A_k = 1$, ổn định BIBO) và cụm **Biquad Notch DF2T K1/K2/K3** (đủ 3 tầng K3 gồm `16,600 Hz`, `25,790 Hz` và `14,539 Hz`, $|p| < 0{,}992 < 1$) nằm ở nhánh tiền định hình ngoài vòng phản hồi collocated `L_coll` (`0` skyhook, `virtual_kd_j1_0p55_removed = true`, đồng bộ `M_ctrl` với FW `v518`). Do đó, hàm truyền vòng hở $L_{\text{coll}}(j\omega)$ **không hề bị suy giảm pha bởi bộ tạo dạng xung**. PA7 vừa cắt sâu đỉnh cộng hưởng MIMO TCP tới **`−51,19 dB` (Mode 1), `−71,54 dB` (Mode 2) và `−18,45 dB` (Mode 3)**, vừa bảo toàn **`100%` biên dự trữ ở trễ đầy đủ `Td = 1,2 ms`**. Cụ thể, biên pha/biên độ đạt **`J1: 78,50° / 5,23 dB`** (`0,628 ms`: `78,90° / 8,05 dB`; chế độ tốc độ thấp `Mode 1U` `kd_scale = 0,40`: **`46,37° / 12,90 dB`** vượt chuẩn `≥ 45° / ≥ 6 dB`), **`J2: 77,56° / 10,01 dB`** (`0,628 ms`: `79,27° / 13,22 dB`) và **`J3: 89,24° / 9,11 dB`** (`0,628 ms`: `91,89° / 11,37 dB`).

---

## 4.6. Bù độ võng đàn hồi tĩnh TCP trên 225 tư thế, mô phỏng phi tuyến Backlash – Stick-Slip LuGre và chuẩn ISO 9283 (Module 09)

### 4.6.1. Bản đồ độ võng đàn hồi tĩnh đầu bút TCP trên `225` tư thế và quy luật bù không gian khớp `v505–v518`

Vì cả $6$ encoder `4000 CPR` đều lắp phía sau động cơ (*collocated sensing* — trước hộp giảm tốc), ngay cả khi vòng kín `PA7 (v504)` kéo sai số góc trục động cơ về `0`, trọng lượng $16{,}7292\text{ kg}$ của `6` khâu chuyển động vẫn gây mô-men trọng trường $g_6(q)$ làm xoắn đàn hồi hộp số và kéo đầu bút TCP **võng sụp dưới mặt giấy $z = 0$**. Module `09` (`09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre/ket_qua_vong_backlash_lugre_iso9283.json`) giải cân bằng tĩnh phi tuyến trên đủ **`15 × 15 = 225` tư thế** ($x \in [220; 480]$, $y \in [-220; 220]\text{ mm}$, $z = 0$, IK–FK $\le 2{,}472 \times 10^{-13}\text{ mm}$). Từ đó, Firmware **`v505–v518`** áp dụng quy luật **bù độ võng đàn hồi không gian khớp trực tuyến** với $\alpha_{\text{comp}} = 0{,}985$, kẹp an toàn cứng $\pm 0{,}35^\circ$ ($\pm 0{,}00610865\text{ rad}$, `LQR_V505_COMP_LIM_RAD`) và lọc chuyển nóng $\alpha_{\text{comp,lpf}} = 0{,}125$ (`8 ms`) trên $c_b[k] \in [0;\; 1]$ tiền khởi tạo **`pre-seed = 1,0` lúc đứng yên** (`seed_gravity_comp_cold()`, `lqr_step_dob_ctrl_itcm()`) nhằm xóa quá độ khởi động lạnh và giữ trễ pha `0 ms`:

$$
q_{\text{comp}} = \operatorname{clip}\left(0{,}985\,K_j^{-1}\,g_6(q_{\text{ref}}),\; -0{,}35^\circ,\; +0{,}35^\circ\right), \qquad q_{\text{cmd,comp}} = q_{\text{ref}} + c_b[k]\,q_{\text{comp}} \tag{4.4}
$$

**Bảng 4.7: Thống kê độ võng đàn hồi tĩnh đầu bút TCP ($\delta_Z$ và $\delta_{3\text{D}}$) trên `225` tư thế trước và sau bù trực tuyến `v505`**

| Cấu hình & Kịch bản (`225` tư thế bàn viết) | $\delta_Z$ `[Min; Max]` (mm) | $\delta_Z$ RMS (mm) | Đỉnh $\delta_Z$ (mm) | $\Delta Z_{\text{pp}}$ / Đỉnh $\Vert\delta_{3\text{D}}\Vert$ (mm) | Giảm RMS $\delta_Z$ (%) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Trước bù** ($\tau_{g2,\max} = 30{,}68$, $\tau_{g3,\max} = 13{,}79\text{ N·m}$) | `−1,5841 .. −0,4546` | 0,9280 | 1,5841 | 1,1295 / 1,8525 | — *(mốc gốc)* |
| **Sau bù trực tuyến `v505`** ($\alpha = 0{,}985$, kẹp $\pm 0{,}35^\circ$, `4000 PPR`) | **`−0,0278 .. −0,0030`** | **0,0145** | **0,0278** | **0,0248** / **0,0394** | **−98,44%** |
| **Bù lý tưởng** ($\alpha = 1{,}000$, lượng tử hóa `4000 PPR`) | `−0,0069 .. +0,0063` | 0,0029 | 0,0069 | 0,0132 / — | **−99,69%** |
| **Bền vững phi tuyến 3 đoạn `CSF-17`** (J3 $K_1/K_2/K_3$, $\alpha = 0{,}985$) | `+0,0009 .. +0,0201` | **0,0112** | **0,0201** | **0,0192** / — | **−98,79%** |
| **Bền vững sai lệch độ cứng `+5%` / `−5%`** ($\alpha = 0{,}985$) | `+0,0120..+0,0547` / `−0,1113..−0,0272` | `0,0302` / `0,0632` | `0,0547` / `0,1113` | `0,0428` / `0,0840` (`ΔZ`) | **−96,75% / −93,19%** |

Trước khi bù (Bảng 4.7), biến dạng xoắn tại vai J2 (`0,1366°`) và khuỷu J3 (`0,0942°`) kéo sụp đầu bút từ `−0,4546 mm` (mép gần) xuống tới **`−1,5841 mm`** (mép xa, `RMS = 0,9280 mm`, độ chênh phẳng `1,1295 mm`). Quy luật bù trực tuyến (4.4) kéo độ võng xuống **`RMS = 0,0145 mm` (`−98,44%`)**, `Max = 0,0278 mm`, chênh phẳng giảm `45,5×` còn **`0,0248 mm`** mà **`0/225` tư thế** chạm ngưỡng kẹp `0,35°` (góc bù lớn nhất `0,1345°`, dư địa an toàn `2,60×`). Ngay cả khi độ cứng hộp số lệch `±5%` hay xét độ cứng phi tuyến 3 đoạn `CSF-17`, mức giảm RMS $\delta_Z$ vẫn giữ vững **`93,19%–98,79%`**.

### 4.6.2. Mô phỏng phi tuyến Backlash (`SD64 P1=7'/P2=12'`) + Stick-Slip LuGre và đánh giá ISO 9283

Để kiểm chứng đồng thời độ võng tĩnh, khe hở rơ lắc bánh răng $\beta_{\text{bl},i}$ (danh định SSOT: J1 `1,0'`, J2 `SD64 P1 = 7,0'`, J3 `CSF-17 = 1,5'`, J4/J5 `3,0'`, J6 `0'`; và kịch bản cực biên mài mòn **`SD64 P2 = 12,0'`** trên J2 & `3,0'` trên J3) cùng ma sát dính–trượt **LuGre 6 trạng thái lông chải $z_i(t)$** [8]:

$$
\frac{dz_i}{dt} = \dot{q}_i - \frac{\sigma_{0,i}|\dot{q}_i|}{g_i(\dot{q}_i)} z_i, \qquad \tau_{f,i} = \sigma_{0,i} z_i + \sigma_{1,i}\dot{z}_i + b_{v,i}\dot{q}_i \tag{4.5a}
$$

$$
g_i(\dot{q}_i) = \tau_{c,i} + (\tau_{s,i} - \tau_{c,i}) \exp\left(-\left(\frac{\dot{q}_i}{v_{s,i}}\right)^2\right) \tag{4.5b}
$$

phối hợp bộ lọc vận tốc sơ cấp **$\alpha\text{–}\beta$ DARE `1 kHz`** (Module 09 và vòng nền trong `lqr_enc_vib.c :: lqr_step_dyn_model_itcm()`, chạy song song cùng Parallel EKF 3 trạng thái (3.3) trên `v509`) ước lượng góc $\hat{\theta}_k$ và vận tốc góc $\hat{\omega}_k$ qua bước dự báo (4.6a) và cập nhật đo (4.6b) nhằm khử bậc lượng tử hóa `4000 CPR`:

$$
\hat{\theta}_{k|k-1} = \hat{\theta}_{k-1} + T_s \hat{\omega}_{k-1} + \frac{1}{2}T_s^2 a_{\text{ref}}, \qquad \hat{\omega}_{k|k-1} = \hat{\omega}_{k-1} + T_s a_{\text{ref}} \tag{4.6a}
$$

$$
\hat{\theta}_k = \hat{\theta}_{k|k-1} + \alpha_i (\theta_{\text{enc},k} - \hat{\theta}_{k|k-1}), \qquad \hat{\omega}_k = \hat{\omega}_{k|k-1} + \frac{\beta_i}{T_s}(\theta_{\text{enc},k} - \hat{\theta}_{k|k-1}) \tag{4.6b}
$$

hệ Spong phi tuyến 6-DOF được mô phỏng trên **quỹ đạo Hình thoi đổi chiều chuẩn ISO 9283** [16] ($T_{\text{move}} = 6{,}4\text{ s}$ + `0,55 s` xác lập) và đối chiếu mở rộng trên **$3$ chữ thư pháp thực tế (`A`, `Đ`, `X`)** cho `4` cấu hình từ `C1` đến **`C4 Full Hybrid`** (Bảng 4.8 và Hình 4.10).

**Bảng 4.8: Đánh giá định lượng 4 cấu hình (`C1..C4`) dưới phi tuyến Backlash (`SD64 P1=7'/P2=12'` khử Oracle) + LuGre theo chuẩn ISO 9283 (`0` skyhook)**

| Kịch bản & Cấu hình điều khiển | `AT` Max / RMS 3D (mm) | `CO` XY / 3D (mm) | `RMS_Z` / Đỉnh $\delta_Z$ (mm) | `ST_ac` (±0,05 mm) · Rung `10–160 Hz` (mm) | Nhận xét cơ chế vật lý |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Hình thoi SSOT (`SD64 P1 = 7'`) — C1: Baseline** | `2,0018` / `1,4781` | `1,0200` / `1,6228` | `1,2655` / `1,6751` | `155,0 ms` · `0,10092` | Rung `10,15 Hz`, sụp Z nặng & giật góc đổi chiều |
| **Hình thoi SSOT — C2: Chỉ PA7 (`v504`)** | `2,1260` / `1,4664` | `0,9088` / `1,5894` | `1,2572` / `1,7044` | `8,0 ms` · `0,05740` | Dập rung AC `−43,1%` (gia tốc `11,60→1,25 m/s²`), vẫn sụp Z tĩnh |
| **Hình thoi SSOT — C3: PA7 + Bù võng** | `0,9520` / `0,4754` | `0,2757` / `0,4648` | `0,3928` / `0,6332` | `9,0 ms` · `0,05691` | Xóa võng đàn hồi, còn rơ `SD64` (`0,39 mm`) & LuGre |
| **Hình thoi SSOT — C4: Full Hybrid `v518`** | **`0,6171` / `0,2689`** | **`0,1500` / `0,1526`** | **`0,0570` / `0,2141`** | **`55,0 ms`** *(tĩnh `0,1529`)* · **`0,05655`** | **Giảm vs C1: AT `−69,17%`, CO `−85,29%`, Z `−95,50%`, rung `−43,97%`** |
| *Cực biên* `SD64 P2 = 12'` (`0` Oracle) — *C1 vs* **C4 v518** | `2,4005` $\to$ **`0,9309`** *(RMS `0,4580`)* | `1,2084` $\to$ **`0,3311`** *(3D `0,5046`)* | `1,5820` $\to$ **`0,3345`** | `155,0` $\to$ **`55,0 ms`** · `0,10060` $\to$ **`0,05654`** | Đánh giá trung thực khử Oracle P2 (bộ điều khiển giữ biên danh định `7'`) |
| *3 chữ thật* `A / Đ / X` — *C1 vs* **C4 v518** | `AT_rms`: `1,52/1,30/1,47` $\to$ **`0,328/0,376/0,315`** | `CO_3D`: `8,13/4,60/5,26` $\to$ **`0,69/2,44/2,87`** | `1,40/1,44/1,35` $\to$ **`0,069/0,073/0,074`** | `ST_ac`: **`56/27/83 ms`** · Rung giảm **`−92,1..−95,6%`** | `RMS_Z ≤ 74,3 µm` (`−94,5..−95,1%`) & cắt sâu rung cả 3 chữ |

![Hình 4.10: Bản đồ độ võng đàn hồi tĩnh TCP trên 225 tư thế trước và sau bù trực tuyến α = 0,985, sai số đổi chiều Backlash (SD64 P1=7'/P2=12') + Stick-Slip LuGre, phổ 10–160 Hz và đối chiếu 4 cấu hình theo chuẩn ISO 9283](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre/fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png)

### 4.6.3. Bộ thông số nhúng SSOT hợp nhất `firmware_v509_unified_ssot` chuyển giao sang Firmware `v509–v518`

Toàn bộ kết quả tối ưu đợt đầu (`compliance_lugre_ekf_v505`), mốc ổn định Bode Parallel EKF `v507` và đợt triệt tiêu quá độ khởi động lạnh cùng bất đối xứng nhánh ma sát nhớt được hợp nhất vào khóa SSOT duy nhất **`firmware_v509_unified_ssot`** trong `thong_so_nhung_stm32.json` [18] (Bảng 4.9). Khóa này nạp đồng bộ `1:1` sang Firmware **`STM32H723ZGT6 v509–v518`** (**Parity C ↔ Python `SIL-17` = `0,00210 N·m`**) với bộ **6 hằng số thống nhất** (`LQR_V505_LUGRE_LPF_ALPHA = 0,52`, `LQR_V508_LUGRE_VEPS_SCALE = 1,20`, `LQR_V509_LUGRE_KEP = 20,0`, `LQR_V507_EKF_EV_BLEND = 0,16`, `LQR_V505_EKF_LAMBDA_D = 0,940`, `LQR_V509_EKF_GAMMA_SCALE = 0,60`). Quy trình EKF 2 bước (`λ_d = 0,995` thiết kế → runtime `0,940 × 0,60`, `ρ_obs ≤ 0,9454`) đưa biên pha Bode `@ 33,3 Hz` đạt giảm chấn dương trên cả 3 trục chủ đạo (`cos(φ)`: `J1 = +0,9210`, `J2 = +0,5975`, `J3 = +0,8192`).

**Bảng 4.9: Bộ thông số nhúng SSOT hợp nhất `firmware_v509_unified_ssot` (`thong_so_nhung_stm32.json`) chuyển giao trực tiếp vào Firmware `v509–v518`**

| Trục / $K_j^{-1}$ (rad/N·m, `±0,35°`) | LuGre $\tau_c$ / $\tau_s$ *(Module 09)* (N·m) | $v_s$ *(Module 09)* / $v_\varepsilon$ (rad/s) · $b_v$ | EKF 3 trạng thái $[\alpha,\; \beta,\; \gamma]$ | EKF 2 trạng thái $[\alpha,\; \beta]$ ($f_{\text{obs}}$) | Trần LuGre (`25% tau_cap`, N·m) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** · `1,4985×10⁻⁴` | `0,480` / `0,620` *(0,744)* | `0,035` *(0,015)* / `0,018` · `1,85` | `[0,1967; 0,0215; 0,00114]` | `[0,3589; 0,0795]` (`44,9 Hz`) | `5,625` |
| **J2** · `7,7694×10⁻⁵` | `1,850` / `2,300` *(2,960)* | `0,030` *(0,012)* / `0,014` · `4,20` | `[0,2429; 0,0333; 0,00224]` | `[0,5420; 0,2090]` (`72,8 Hz`) | `32,000` |
| **J3** · `1,1921×10⁻⁴` | `1,420` / `1,780` *(2,244)* | `0,028` *(0,014)* / `0,012` · `3,10` | `[0,2591; 0,0379; 0,00272]` | `[0,6460; 0,3280]` (`91,2 Hz`) | `13,500` |
| **J4** · `2,5766×10⁻⁴` | `0,360` / `0,455` *(0,522)* | `0,040` *(0,020)* / `0,020` · `0,68` | `[0,2480; 0,0352; 0,00245]` | `[0,5316; 0,1992]` (`71,0 Hz`) | `7,500` |
| **J5** · `2,8090×10⁻⁴` | `0,240` / `0,305` *(0,348)* | `0,045` *(0,022)* / `0,022` · `0,32` | `[0,2306; 0,0301; 0,00193]` | `[0,4547; 0,1368]` (`58,9 Hz`) | **`6,625`** (`25%×26,5`, không phải `7,5`) |
| **J6** · `1,6889×10⁻²` | `0,012` / `0,016` *(0,016)* | `0,055` *(0,030)* / `0,030` · `0,015` | `[0,1421; 0,0109; 0,00040]` | `[0,1712; 0,0161]` (`20,2 Hz`) | `0,213` |

*Phân vai minh bạch Module 09 ↔ Firmware `v509–v518`:* Module `09` cung cấp độ mềm $K_j^{-1}$, $\alpha_{\text{comp}} = 0{,}985$, kẹp $\pm 0{,}35^\circ$ ($\pm 0{,}00610865\text{ rad}$), $\tau_c$, $b_v$ cùng bộ khảo sát lý thuyết EKF 2 trạng thái $[\alpha,\beta]$ và $(\tau_s, v_s)$ ghi trong ngoặc *(Module 09)*; còn **`lqr_enc_vib.c v509–v518`** chạy **Parallel EKF 3 trạng thái** (thiết kế DARE `λ_d = 0,995` → runtime `λ_d = 0,940`, $\gamma_{\text{eff}} = 0{,}60\,\gamma_{\text{base}}$, $\rho_{\text{obs}} \le 0{,}9454$, $\dot{q}_{\text{damp}} = 0{,}84\,\dot{q}_{\text{AB}} + 0{,}16\,\hat{\dot{q}}_{\text{EKF}}$), **LuGre tách nhánh nhớt $b_v v$ ngoài LPF `α_lpf = 0,52`** và kẹp chặt **`25% tau_cap`** (J5 `= 6,625 N·m`).

---

## 4.7. Bảng bộ thông số ánh xạ 1:1 vào Firmware `STM32H723ZGT6 v509–v518` (`lqr_enocder`)

Toàn bộ bộ thông số chống rung PA7 và khối nâng cấp **`Full Hybrid (0x77)`** trong **`firmware_v509_unified_ssot`** (`thong_so_nhung_stm32.json` [18]) được đồng bộ $1:1$ vào Firmware **`v509`–`v518`**, hỗ trợ bật/tắt động không giật qua `CMD_LQR_CONFIG (0x30)` và `CMD_VIB_CONFIG (0x32)` (Bảng 4.10).

**Bảng 4.10: Ánh xạ 1:1 bộ tham số chống rung PA7, Bù võng – LuGre – Parallel EKF – Mode 1U – `J1-D` và LQR-Encoder vào Firmware `STM32H723 v509–v518`**

| Phân hệ trên STM32H723 `v509–v518` | Thanh ghi / Trường gói lệnh | Giá trị chuẩn hóa SSOT (`firmware_v509_unified_ssot` + `v518`) | Ngân sách tài nguyên & An toàn |
| :--- | :--- | :--- | :--- |
| **Q31 Zero-Drift Input Shaper (`EI 5%` + `2-Mode PA7` 17-tap)** | `CMD_VIB_CONFIG (0x32)`: `shaper_mode = 3 (EI 5%)` / `4 (2-Mode PA7)`, `fn1_hz`, `zeta1`, `fn2_hz`, `zeta2` | Duy trì song song trong `.dtcm.hot`: `EI 5%` (`12,252 Hz`, `81,67 ms`) & **`2-Mode PA7`** (`12,252 × 14,539 Hz`, **`17` tap** 1 kHz, `151 ms`, tổng `= 2³¹`) | `0` xung trôi vĩnh viễn; *crossfade* `32 ms` + **xả đuôi Shaper Tail Drain `160 ms` `0-drift`**. |
| **Biquad Notch DF2T (K1–K3)** | `VIB_FLAG_NOTCH (0x01)`: `fn1 / fn2 / j3_local / fn3`, `reserved = Q×100` (`450`, `0 → 4,5`) | K1 `12,252 Hz` ($Q=4{,}5$); K2 `14,539 Hz` ($Q=4{,}5$); K3 3 tầng gồm `notch_k3_s1` `16,600 Hz` ($Q=4{,}5$), `notch_k3_s2` `25,790 Hz` ($Q=5{,}0$) & **`notch_k3_s3` `14,539 Hz` ($Q=4{,}5$)** | Hỗ trợ cập nhật `notch_q ∈ [0,5..30,0]` động qua `0x32`, độ lợi DC chuẩn `1,0`. |
| **Surrogate 10-Basis & Campbell Guard** | `VIB_FLAG_ADAPTIVE (0x08)`, `VIB_FLAG_RES_GUARD (0x04)` | `RMSE(f1) = 0,3404–0,4582 Hz`; **10 dải cấm** K1/K2/K3, kìm tốc độ `750..1000‰`, Goertzel 8-bin (`250 ms`) | Gửi telemetry về HMI qua `RESP_VIB_DIAG (0xB3)` (`56 B`). |
| **Mở rộng `Full Hybrid` (`0x10 / 0x20 / 0x40 → 0x77`), `Mode 1U` & `J1-D`** | `CMD_VIB_CONFIG (0x32)`: **`VIB_FLAG_COMPLIANCE (0x10)`**, **`VIB_FLAG_LUGRE_FRIC (0x20)`**, **`VIB_FLAG_EKF_VEL (0x40)`**, **`VIB_FLAG_ENC_STRICT (0x80)`** | Comp `0,985·K_j⁻¹·g_6` (`±0,35°`, `pre-seed=1,0`, `α=0,125`); LuGre tách nhánh `b_v·v` ngoài LPF `α=0,52` (`v_ε×1,20`, `k_ep=20,0`, kẹp `25% tau_cap`); Parallel EKF `0,84·dq_AB+0,16·dq_EKF`, `λ_d=0,940`, `γ×0,60` (`ρ_obs ≤ 0,9454`, `cos(φ)`: `+0,921/+0,598/+0,819`); **`Mode 1U`** (**`ρ_9 = 0,92433 < 0,95`**, triệt hunting J1 `−95,4%`); **`J1-D`** (`J1_BL_GAIN = 0,80`, `J1_LUGRE_VEPS = 1,60`, `16/16` PeakVib PASS). | Tương thích `100%` `0x32` (`20 B`); **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**, `SIL-17` Parity **`0,00210 N·m`**, **`v518` (`FLASHED_ON_STM32H723`): `44,0 µs tĩnh (max 45,0 µs)`** (`8/8` LIVE HIL `COM8`). |
| **Deep-LQR v6 `4-Row SMLAD` & Driver HBS57** | `CMD_LQR_CONFIG (0x30)`: `mode = 4 (LQR_ENC_VIB)`, `flags = 0xFF`; `0x34..0x37` | DIP HBS57 **`4000 PPR`** (hỗ trợ Dynamic PPR `0x34/0x35/0xB5` & Opt-in Soft Limits `0x36/0x37/0xB7`), kẹp cứng $T_R$ **`[22,5; 128,0; 54,0; 30,0; 30,0; 0,85] N·m`** (`tau_cap` J5 `26,5 N·m`), đa vòng **`±100` vòng wrap-safe** | **`v518`**: `160.416 B` (`15,30%`), **ITCM `46,88%` (`30.240 B`)** / **DTCM tĩnh `59,56%` (`78.064 B`; +stk `72,45%` [`94.960 B`])** / `RAM_D1 1,47%` / SRAM2 `62,89%`, `ITCM_RODATA_REFS = 0`, `0` hot veneers, `0 .f64` (Bảng 5.1); **`8/8` LIVE HIL `COM8` PASS** (`0x2A: 60 µs`, stream `56–57 µs`, **DMA `23,8 µs`**). |

> [!IMPORTANT] Chuyển tiếp từ cơ sở toán học sang hiện thực hóa `v518` (Chương 5–6)
> Bộ tham số và chứng minh ổn định Chương 3–4 được hiện thực hóa trọn vẹn trên bản chốt **`v518`** (Bảng 5.1 & Bảng 6.3), phần mềm **`HMI v2.0`** (`24.990 LOC`, `TOPP-RA V5b MeanT = 298,98 s`), kiểm toán PCB `40/40` (Chương 5) và nghiệm thu `20` câu ISO 9283 – **`144/144 PASS`** – `8/8` LIVE HIL `COM8` (Chương 6).

---

# CHƯƠNG 5: TÍCH HỢP MÃ NGUỒN FIRMWARE STM32H723 (`v509 → v518`), PHẦN MỀM `HMI v2.0` (`18` MÔ-ĐUN) VÀ KIỂM TOÁN PHẦN CỨNG PCB 40/40 (`lqr_enocder`)

Chương này trình bày hiện thực hóa đồng bộ nhánh **`code/STM32/lqr_enocder/`** qua ba cấu phần: **(1)** Firmware **`STM32H723ZGT6 v518 Full Hybrid (0x77)`** (`FLASHED_ON_STM32H723`, Mục 5.1–5.2), **(2)** Phần mềm **`HMI v2.0` Python ISA-101 Light 4 Tab (`18` mô-đun = `24.990 LOC`, `TOPP-RA V5b`)** (Mục 5.3), và **(3)** **Kiểm toán phần cứng PCB 4 lớp SMT `robot6dof_shield` ↔ Firmware `40/40`** (Mục 5.4).

---

## 5.1. Kiến trúc Firmware thời gian thực STM32H723ZGT6 `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ `v518` (`lqr_enc_vib.c`, `main.c`)

Firmware hiện hành **`v518`** (`ROBOT_APP_VERSION = 518`, trạng thái **`FLASHED_ON_STM32H723`**, `550 MHz`, `42 °C`, `3,350 V`) [10] kế thừa tầng phát xung cứng `TIM8 + DMA1 → GPIOx->BSRR` (tối ưu bộ điền **`DMA1_Stream4 fill_max = 23,8 µs [7,43% CPU, giảm −87,5% vs v516 190,5 µs]`** cùng vá triệt để `0 BSy|BRy` & `0` vi phạm thiết lập `DIR` trên `60.000` slot) và tích hợp mô-đun vòng kín tối ưu SIMD **`4-Row SMLAD`** **`lqr_enc_vib.h/.c`** (`0` `malloc`, `0` phụ thuộc HAL, `0` lỗi/cảnh báo `-Werror`/`-pedantic`, **`ITCM_RODATA_REFS = 0`**, `0` hot Flash veneers, `0 .f64`) cùng bảng trọng số **`stm32_deep_lqr_thuphap_6dof.h`** ($720$ dòng). Nhân điều độ **`main.c`** tách hàm `command()` từ `1.008` thành **`30` dòng + `4` hàm `static __attribute__((noinline))`** (cắt stack `1.176 → 24 B`, `−98,0%`), thiết lập NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6 Stack Guard`, **`5+1` Fault Handlers PL d = `0 B` stack** Thumb-2 thuần thanh ghi `r0..r3`, chế độ giảm chấn **`Mode 1U`** (`ρ_9 = 0,92433`, triệt hunting J1 `−95,4%`), hiệu chỉnh biên **`J1-D`** `0,80/1,60` (`16/16` PeakVib PASS), **Dynamic PPR `0x34/0x35/0xB5`**, **Opt-in Soft Limits `0x36/0x37/0xB7` (`NACK = 11`)**, bảo vệ **`catchup_held_ticks[6]`**, và **chốt bit lỗi encoder `0x80` trong `STATUS`**. Bộ nạp 1-click **`nap_code_lqr_v518.bat` (`mode=UR`) + `nap_code_lqr.bat`** đồng bộ trọn **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS** và đã xác thực trực tiếp trên silicon **`8/8 PASS` LIVE HIL `COM8`** (`91,09 s` JSON / `91,39 s` pytest, `WCET 0x77 = 44,0 µs tĩnh (max 45,0 µs)`, `0x2A = 60 µs`, stream `56–57 µs`, `DMA1_Stream4 = 23,8 µs`, `0` CRC / `0` BadLen / `0` fatal NACK).

### 5.1.1. Lập lịch vòng kín 1 kHz, 6 hằng số chốt, Mode 1U – `J1-D`, xả đuôi `160 ms`, `70/70` SIL+UBSan và xác thực Live Silicon `v518`

Trong vòng lặp chính của `main.c`, cờ `lqr_tick_pending` kích hoạt chu kỳ điều khiển $T_s = 1{,}0\text{ ms}$ ($1\,000\text{ Hz}$). Đầu mỗi tick, vi điều khiển chụp nguyên tử (đã đóng dứt điểm lỗi **`C1` TOCTOU ISR race** từ `v507`) đồng thời vị trí danh định `nom_steps[i]` và bộ đếm `6` kênh encoder 64-bit `enc_rel64[i]`, rồi gọi `lqr_enc_vib_step_1khz()` thực thi chuỗi xử lý tất định:

- **1. Bộ tạo dạng xung Q31 Zero-Drift song song (`EI 5%` + `2-Mode PA7` 17-tap & Crossfade `32 ms`):** Hỗ trợ $6$ chế độ `VIB_MODE_OFF (0)` đến `NOTCH (5)` và duy trì sẵn hai ngân hàng trọng số Q31 trong `.dtcm.hot` (`EI 5%` trễ `81,7 ms`; **`2-Mode PA7`** `17` tap, trễ `151 ms` trên bộ đệm vòng `512` mẫu) theo công thức tích chập lệch gốc `int64_t` Q31 (`lqr_enc_vib.c :: shaper_build_mode_taps(), shaper_eval_taps_delta_f32(), lqr_step_ref_enc_itcm()`):

$$
\sum_{m=0}^{M-1} W_{m,\text{Q31}} \equiv 2^{31} = 2\,147\,483\,648, \qquad u_{\text{shaped}}[k] = u_{\text{rel}}[k] + \frac{1}{2^{31}}\sum_{m=0}^{M-1} W_{m,\text{Q31}}\left(u_{\text{rel}}[k - d_m] - u_{\text{rel}}[k]\right) \tag{5.1}
$$

Nhờ tính tích chập trực tiếp trên hiệu độ lệch $(u_{\text{rel}}[k - d_m] - u_{\text{rel}}[k])$ với tổng trọng số $\sum W_{m,\text{Q31}} \equiv 2^{31}$, khi $u_{\text{rel}}$ dừng ổn định thì thành phần phân số triệt tiêu tuyệt đối về `0,000000` (0 xung trôi vĩnh viễn kể cả ở $\pm 100$ vòng $\pm 40\,000\,000$ xung); chuyển đổi giữa `EI 5%` và `2-Mode PA7` qua `CMD 0x32` dùng *crossfade* tuyến tính **`32 ms`** (`LQR_SHAPER_XFADE_TICKS = 32U`). Đặc biệt, từ **phiên bản `v510`**, cơ chế **xả đuôi Shaper Tail Drain `160 ms` `0-drift`** được bổ sung để xả trọn vẹn đuôi tích chập bộ tạo dạng xung ở cuối quỹ đạo mà vẫn giữ sai số đóng xung tuyệt đối bằng `0`.

- **2. Ba khối nâng cấp mở rộng trong `CMD 0x32` (`20 B`, `0x10/0x20/0x40 → 0x77`) chốt trên `v509`:** Tương thích ngược `100%` với bit nền `0x07` của `v504`, `v509` đồng bộ `1:1` C ↔ Python **6 hằng số chốt** (`firmware_v509_unified_ssot`) và khắc phục dứt điểm đồng thời hai lỗi quá độ của `v507` (quá độ khởi tạo bù võng tĩnh và bất đối xứng nhánh ma sát nhớt):
   - **`VIB_FLAG_COMPLIANCE (0x10)` — Bù độ võng đàn hồi tĩnh + `pre-seed = 1,0` khử quá độ khởi động lạnh:** Tính $q_{\text{comp}} = \operatorname{clip}(0{,}985\,K_j^{-1}\,g_6(q_{\text{ref}}),\; \pm 0{,}35^\circ)$ ($\pm 0{,}00610865\text{ rad}$), lọc chuyển nóng `α_comp_lpf = 0,125` (`8 ms`) trên $c_b[k]$ (hạ đỉnh chuyển nóng `H1–H3` từ `71,6 N·m` xuống `0,448 / 1,021 N·m`), và **tiền khởi tạo `pre-seed = 1,0` lúc đứng yên (`!moving`)** cùng `tau_prev = G(q_init)` (`lqr_enc_vib.c :: seed_gravity_comp_cold(), align_observer_bumpless(), lqr_step_mode_off_cold()`) xóa sạch gai võng khởi động lạnh.
   - **`VIB_FLAG_LUGRE_FRIC (0x20)` — LuGre tách nhánh nhớt `b_v·v` ngoài LPF (đối xứng FF ↔ DOB):** Theo (3.4a)–(3.4b) (`lqr_enc_vib.c :: eval_fric_blended_f32(), lqr_step_dob_ctrl_itcm()`), LPF **`α_lpf = 0,52`** **chỉ lọc phần phi tuyến Coulomb–Stribeck** $\tau_{\text{coul}}(v_{\text{eff}})$ với $v_{\varepsilon,\text{eff}} = 1{,}20\,v_\varepsilon$ (riêng J1 dùng ngoại lệ **`J1-D`**: $1{,}60\,v_{\varepsilon,1}$, dốc $\tanh$ bù rơ `40 → 800`, $k_{\text{bl},1} = 0{,}80$) đối xứng `1:1` giữa FF ($v_{\text{eff}} = \dot{q}_{\text{ref}} + 20{,}0\,e_p$) và DOB (`v508_tau_fric_dob_state`), còn nhánh nhớt tuyến tính **`b_v·dq_ref` (FF) / `b_v·v_dob` (DOB) tách NGOÀI LPF** trước khi cộng lại và kẹp **`±0,25·τ_cap`** (J5 `= 6,625 N·m`), `0` chattering.
   - **`VIB_FLAG_EKF_VEL (0x40)` — Parallel EKF `v509` giảm chấn dương cả 3 trục chủ đạo:** Chốt `ev_blend = 0,16` ($\dot{q}_{\text{damp}} = 0{,}84\,\dot{q}_{\text{AB}} + 0{,}16\,\hat{\dot{q}}_{\text{EKF}}$), quy trình 2 bước `λ_d = 0,995` thiết kế $\to$ `λ_d = 0,940` và $\gamma_{\text{eff}} = 0{,}60\,\gamma_{\text{base}}$ runtime (`0` FLOP đường nóng, tính 1 lần lúc khởi tạo DTCM `lqr_enc_vib.c :: lqr_enc_vib_init()`, giữ `ρ_obs ≤ 0,9454`). Biên pha Bode `@ 33,3 Hz` đạt **$\cos(\varphi)$: `J1 = +0,9210`, `J2 = +0,5975`, `J3 = +0,8192`** và **Parity C ↔ Python `SIL-17` = `0,00210 N·m`** (`0,002102 N·m` tại J2).
- **3. Bộ lọc khía Biquad Notch DF2T, Goertzel 8-bin và Campbell Speed Guard (`10` dải cấm):** Bảo toàn bộ lọc khía K1 (`notch_k1`, `12,252 Hz`, $Q=4{,}5$), K2 (`notch_k2_s1`, `14,539 Hz`, $Q=4{,}5$), cụm 3 tầng K3 gồm `notch_k3_s1` (`16,600 Hz`, $Q=4{,}5$), `notch_k3_s2` (`25,790 Hz`, $Q=5{,}0$) và **`notch_k3_s3` (`14,539 Hz`, $Q=4{,}5$)** (`Q ∈ [0,5..30,0]` qua `0x32`), Goertzel 8-bin (`250 ms`) và `10` dải vận tốc cấm Campbell (`750..1000‰`, Bảng 5.3).
- **4. Tối ưu Cortex-M7 (`4-Row SMLAD` `BLK4+blk3`, `ITCM_RODATA_REFS = 0`, `DMA1_Stream4 23,8 µs`, LUT `6,02 KB`), `Mode 1U` – `J1-D`, `70/70` C99 SIL+UBSan và tiến hóa đến Live Silicon `v518`:** Nhân hợp nhất SIMD **`4-Row SMLAD` (`BLK4+blk3`)** Q15 thay thế bảng tra sigmoid lịch sử (`512-bin` ở `v502` và `1024-bin` ở `v513–v516`) bằng cặp bảng tra *branchless* đan xen `{y, d}` trong DTCM gồm **`silu_neg_lut[513][2]` (`4,01 KB`) + `tanh_lut[257][2]` (`2,01 KB`) = `6,02 KB`**. Chuỗi tiến hóa đi qua các mốc lịch sử **`v509`** (`158.368 B`, `SHA256 9394EF81...`, `ITCM 65,38%`, `22/22` SIL, `76 µs`), **`v510`** (tách `command()`, Tail Drain `160 ms`), **`v513`** (`6/6 PASS` LIVE HIL `COM8`, `72,13 s`, `72,0 µs` tĩnh / `122–127 µs` stream), **`v514`** (`4-Row SMLAD`, `62,0/59,0 µs`), **`v515`** (`162.752 B`, `52/52` SIL, `0x34..0x37`, `J1-D`) và **`v516`** (`156.416 B`, `59/59` SIL, `56,0 µs` tĩnh / `DMA 190,5 µs`). Trên bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `550 MHz`, `42 °C`, `3,350 V`), tối ưu đường nóng ITCM (`ITCM_RODATA_REFS = 0`) và tái cấu trúc **`DMA1_Stream4`** (`fill_max = 23,8 µs [7,43% CPU, −87,5%]`, `0 BSy|BRy` & `0` DIR setup violation trên `60.000` slot) đưa `ENCODER.bin = 160.416 B` (`Flash 15,30%`, `SHA256 1FF9BB5E...375CDA74`), `ITCMRAM = 30.240 / 64.512 B (46,88% ≤ 47,0%)` và `DTCM tĩnh = 78.064 B (59,56%)` / tổng `+stack+heap = 94.960 B (72,45%, dư 15.632 B tới MPU R6 1 KB)`. Bản `v518` vượt **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan (`0` UB)** (`SIL-17 = 0,00210 N·m`, `ρ_9 = 0,92433 < 0,95`, `16/16` PeakVib PASS) và hoàn tất **`8/8 PASS` LIVE HIL `COM8`** (`91,09 s` JSON / `91,39 s` pytest): `WCET` tĩnh `0x77` đạt **`44,0 µs tĩnh (max 45,0 µs)`**, `0x2A` đạt **`60 µs`**, và `5/5` pha streaming `0x26` đạt **`56–57 µs`** (`3.259` khung, `max_step_err = 0`, Mục 6.3).

### 5.1.2. Phân bổ bộ nhớ vật lý từ `ENCODER.map` (`v518`) và Ngân sách thời gian thực `WCET`

Kiến trúc phân vùng bộ nhớ của `STM32H723ZGT6` trên bản **`v518`** đặt toàn bộ đường nóng trong `ITCM` (**`30.240 / 64.512 B = 46,88% ≤ 47,0%`**, **`ITCM_RODATA_REFS = 0`**, `0` hot Flash veneers, `0 .f64`) và vùng `DTCM` thống nhất (**`78.064 / 131.072 B = 59,56%`** dữ liệu tĩnh; tổng `+._user_heap_stack` = **`94.960 B = 72,45%`**, dư **`15.632 B`** tới `MPU R6 1 KB`). Vùng DTCM chứa trọn trọng số Q15, cặp bảng tra **`silu_neg_lut[513][2]` + `tanh_lut[257][2]` (`6,02 KB`)**, `M21/G21`, `2` ngân hàng shaper và `.dtcm.hot`, phối hợp cùng `RAM_D1` (`4.820 B = 1,47%`) và hai vùng DMA phi cache **`SRAM1_D2` (`5.184 B [31,64%]` — `TIM8+DMA1`) / `SRAM2_D2` (`10.304 B [62,89%]` — `USART1 DMA2`)** (Hình 5.2b–c và **Bảng 5.1**).

**Bảng 5.1: Phân bổ bộ nhớ vật lý thực tế từ `ENCODER.map` (`v518`, đối chiếu mốc lịch sử `v509 = 158.368 B` & `v516 = 156.416 B`) và Ngân sách thời gian thực `WCET`**

| Vùng nhớ / Chỉ tiêu | Địa chỉ gốc (Hex) | Dung lượng phần cứng | Sử dụng thực tế (`v518`) | Tỷ lệ (%) | Vai trò trong kiến trúc thời gian thực `lqr_enocder` |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **FLASH (`ENCODER.bin`)** | `0x08000000` | `1.024 KB` (`1.048.576 B`) | **`160.416 B`** *(`v509`: `158.368 B`; `v516`: `156.416 B`)* | **`15,30%`** | `.isr_vector`, `.text` (`5+1` Fault Handlers PL d = `0 B` stack Thumb-2), `.rodata`, LMA `.itcm_text`; **`v518`** `SHA256: 1FF9BB5E...375CDA74`, `0` `-Werror`, `nap_code_lqr_v518.bat` (`mode=UR`). |
| **ITCMRAM (0-wait code)** | `0x00000400` | `63 KB` (`64.512 B`) | **`30.240 B`** *(`v509`: `42.176 B`; `v516`: `32.960 B`)* | **`46,88%`** *(`≤ 47,0%`)* | Đường nóng `1 kHz` & `400 kHz` (`-O3`, **`4-Row SMLAD` `BLK4+blk3`**), **`ITCM_RODATA_REFS = 0`**, **`0` hot Flash veneers**, `0 .f64`; tách `command()` (`stack 1.176→24 B`). |
| **DTCMRAM (0-wait data)** | `0x20000000` | `128 KB` (`131.072 B`) | **`78.064 B`** (`76,23 KB`; +`._user_heap_stack` `16.896 B` = **`94.960 B`**) | **`59,56%`** *(`72,45%` tổng)* | Trọng số Q15, `M21/G21`, cặp bảng tra **`silu_neg_lut[513][2]` (`4,01 KB`) + `tanh_lut[257][2]` (`2,01 KB`) = `6,02 KB`**, `2` ngân hàng Q31 `EI 5% + 2-Mode`, `.dtcm.hot` & dư **`15.632 B`** tới `MPU R6 1 KB`. |
| **RAM_D1 (AXI SRAM)** | `0x24000000` | `320 KB` (`327.680 B`) | **`4.820 B`** (`4,71 KB`) | **`1,47%`** | `.data` và `.bss` — cực gọn nhờ đưa toàn bộ biến nóng vào `.dtcm.hot`. |
| **SRAM1_D2 (MPU Non-Cache)** | `0x30000000` | `16 KB` (`16.384 B`) | **`5.184 B`** (`5,06 KB`) | **`31,64%`** | Bộ đệm ping-pong 5 luồng sóng xung **`TIM8 + DMA1 → GPIOx->BSRR`** (`step_wave`, `dma_reset`) phát xung `200 kHz` không jitter (**`DMA1_Stream4 fill_max = 23,8 µs [7,43% CPU, −87,5% vs v516 190,5 µs]`**, `0 BSy/BRy`, `0` DIR setup `60.000` slot). |
| **SRAM2_D2 (MPU Non-Cache)** | `0x30004000` | `16 KB` (`16.384 B`) | **`10.304 B`** (`10,06 KB`) | **`62,89%`** | Vùng đệm vòng **`USART1 DMA2`** căn lề 32 byte (`rx_ring[8192]`, `tx_ring[2048]`, `uart_tx_dma_buf`, `ctrl_tx_ring`) truyền nhận UART không cần flush D-Cache. |
| **Stack đường nóng & Fault** | `DTCM Stack` / `.text` | `MPU R3..R6 Guard` | **`24 B`** (`command()`) · **`0 B`** (`5+1` Fault PL d) | **Dư `15.632 B`** | Ngăn xếp đường nóng siêu gọn dưới `MPU R3..R6 Stack Guard`; cả **`5+1` Fault Handlers PL d** viết bằng Thumb-2 thuần thanh ghi `r0..r3` (`0 B` stack). |
| **WCET 1 kHz & Xác thực** | `DWT @ 550 MHz` | Chu kỳ `1.000 µs` | **`v518` (`FLASHED_ON_STM32H723`): `44,0 µs tĩnh (max 45,0 µs)`** · `0x2A`: `60 µs` · Stream `0x26`: `56–57 µs` · DMA: `23,8 µs` | **`4,4%`** *(`5,91×` `v501`, biên `11,36× / 500 µs`; stream `5,7%`)* | **`v518`** (`42 °C`, `3,350 V`): **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan (`0` UB)** (`SIL-17`: `0,00210 N·m`, `ρ_9 = 0,92433`) & **`8/8 PASS` LIVE HIL `COM8`** (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK). |

---

## 5.2. Kiến trúc an toàn 4 lớp chống Runaway Encoder, NVIC 5 bậc – MPU – IWDG, Giao thức `0x2B / 0x34..0x37` và Khóa PL d trên Firmware `v518`

Trong quá trình xây dựng hệ thống điều khiển vòng kín dùng encoder ngoài, rủi ro nguy hiểm nhất ở môi trường công nghiệp thực tế là kịch bản **đứt cáp tín hiệu encoder, lỏng giắc A/B hoặc vận hành thử trên bàn test chưa cắm cảm biến**: khi vị trí lệnh `nom_steps` liên tục tiến lên mà số đọc `enc_rel64` đứng yên bằng `0`, bộ tích phân và thành phần phản hồi $K_p$ sẽ hiểu nhầm là động cơ bị kẹt và bơm vận tốc bù `w_trim` liên tục, gây trượt lệch không kiểm soát (*encoder runaway*).

Firmware **`v518`** kết hợp **hàng rào bảo vệ 4 lớp độc lập** (Bảng 5.2), khóa nguyên tử `C1` TOCTOU, làm mượt `H1–H3`, phân tầng ưu tiên **NVIC `5` bậc** (`0:EXTI0 / 1:DMA1_S4 / 2:SysTick / 3:TIM6 / 4:DMA2+USART1`), bộ giám sát cứng **`IWDG = 1.000 ms`**, hàng rào bộ nhớ **`MPU R3..R6 Stack Guard`** (dư `15.632 B` tới `MPU R6 1 KB`), **`5+1` Fault Handlers PL d = `0 B` stack** và kiểm chứng `0 BSy|BRy` cùng `0` vi phạm thiết lập `DIR` trên `60.000` khe xung DMA. Hệ thống đồng thời tích hợp bảo vệ quá độ **`catchup_held_ticks[6]`**, **chốt bit lỗi encoder `0x80` trong `STATUS`**, **Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK = 11`)** và khóa an toàn **PL d** (`PC0` bất khả bỏ qua; phanh `PB14` `70 ms` kiểm chứng chống tranh chấp tại `SIL-24` + `35/50 ms` + `GPIOB->IDR`; `SIL-25` tự xóa watchdog bench). Phía điều khiển và truyền vận song hành chế độ **`Mode 1U`** (`ρ_9 = 0,92433`, triệt hunting J1 `−95,4%`), hiệu chỉnh **`J1-D`** (`0,80/1,60`, `16/16` PeakVib PASS) cùng khóa chuỗi **`STREAM_SEQ_LOCK (CMD 0x2B)` + `chunk ≤ 64 B` + `Go-Back-N` (`NACK = 10`)** cho cầu nối `FT232R`.

**Bảng 5.2: Hệ thống bảo vệ 4 lớp chống Runaway Encoder, NVIC 5 bậc – MPU – IWDG, khóa PL d và truyền vận `0x2B / 0x34..0x37` trong Firmware `STM32H723ZGT6 v518`**

| Lớp | Cơ chế bảo vệ | Tham số chuẩn trong mã nguồn (`lqr_enc_vib.c` / `main.c`) | Điều kiện kích hoạt & Hành động bảo vệ |
| :---: | :--- | :--- | :--- |
| **Lớp 1** | Bộ đếm quãng đường không phản hồi độc lập vận tốc | `LQR_ENC_UNMOVED_LIMIT_STEPS = 25U` (`enc_unmoved_nom_steps[ax]`) | Khi trục có lệnh di chuyển mà `enc_delta == 0`, tích lũy `abs(Δnom_steps)`. Chạm **`25` bước** ở bất kỳ tốc độ nào lập tức bật `enc_fault_mask`, chốt bit **`0x80`** trong `STATUS` và tắt phản hồi encoder trục đó. |
| **Lớp 2** | Bộ phát hiện đóng băng nhanh theo nhịp 1 ms & `catchup_held_ticks[6]` | `LQR_ENC_FREEZE_TICKS_LIMIT = 25U`; `enc_freeze_min_steps[6]`; `catchup_held_ticks[6]` | Nếu vận tốc lệnh vượt ngưỡng `enc_freeze_min_steps[ax]` ($\approx 0{,}5\text{ bước/ms}$) liên tục `25 ms` mà encoder không đổi xung (hoặc nhảy dị thường `> 450` xung/ms), cưỡng bức cắt vòng phản hồi ngay trong `25 ms` và giữ chống giật qua `catchup_held_ticks[6]`. |
| **Lớp 3** | Cổng sống (`Alive Gate`), Đa vòng `±100`, `0x2B` & `0x34..0x37` | `LQR_ENC_ALIVE_MIN_COUNTS = 2U`; `0x2B`; `0x34/0x35/0xB5`; `0x36/0x37/0xB7` | Chỉ kích hoạt phản hồi khi có `≥ 2` xung sống; chụp nguyên tử chống `C1` TOCTOU, giữ gốc sau `STOP`. Tầng UART bật `0x2B` + **`TX_CHUNK = 32 B + 2,0 ms`** + **`Go-Back-N` (`NACK=10`)** giảm framing `5,2×`; `0x36/0x37` chặn lệnh vượt giới hạn mềm (`NACK=11`). |
| **Lớp 4** | Kẹp DMA `±1,5°`, NVIC `5` bậc, `IWDG`, `MPU R3..R6`, `5+1` Fault `0 B` & `PB14` | `lqr_trim_accum_max_steps[6]`; `BRAKE_HOLD_ENA_HALF_MS = 140u` (`70 ms`); `IWDG = 1.000 ms`; `MPU R3..R6` | Kẹp bù `≤ 1,5°`, võng `±0,35°`, LuGre `≤ 25% tau_cap`; NVIC `5` bậc (`0:EXTI0 / 1:DMA1_S4 / 2:SysTick / 3:TIM6 / 4:DMA2+USART1`), `PC0` không `bypass_alarm`; `5+1` Fault Handlers PL d = `0 B` stack; `0 BSy/BRy` & `0` DIR setup (`60.000` slot); `PB14` `70 ms` (`SIL-24`) + `GPIOB->IDR` + `SIL-25` (**`70/70` SIL+UBSan**). |

**Bảng 5.3: Bảng 10 dải tốc độ cấm Campbell Speed Guard và 8 tần số giám sát Goertzel nhúng trong `lqr_enc_vib.c` (`v509–v518`)**

| Phân hệ nhúng | Cấu hình chi tiết trong Firmware `STM32H723 v509–v518` | Mục đích & Tác động điều khiển |
| :--- | :--- | :--- |
| **Campbell — Trục K1 (2 dải)** | `[2,02 .. 3,51] °/s` (cộng hưởng bước $f_{0,J1} = 28{,}12\text{ Hz}$ tại $2{,}81^\circ/\text{s}$); `[52,07 .. 70,45] °/s` (sóng hài KTE $4\times$ kích thích Mode 1) | Triệt tiêu rung lắc đế ngang ở pha tăng tốc chậm và chạy không tải nhanh. |
| **Campbell — Trục K2 (3 dải)** | `[1,06 .. 3,39] °/s` (stick-slip & "ặc ặc" $1{,}41 / 2{,}83^\circ/\text{s}$); `[15,89 .. 21,50] °/s`; `[31,78 .. 42,99] °/s` | Loại bỏ cộng hưởng cận hài $f_0/2$, $f_0$ trên khớp vai `SD64 (70:1)`. |
| **Campbell — Trục K3 (3 dải chính + tách nhánh 2 bậc)** | `[1,01 .. 3,23] °/s` ("ặc ặc" $1{,}34 / 2{,}69^\circ/\text{s}$); `[11,12 .. 15,05] °/s` (KTE `CSF-17` $13{,}1^\circ/\text{s}$); `[19,73 .. 30,10] °/s` (KTE `26,1 °/s`) + $2$ nhánh phụ bậc $k \in \{2, 4, 50\}$ | Tổng cộng **`10` vùng bảo vệ** cho 3 khớp chịu lực chính; tự động chọn hệ số tốc độ trong `14` mức (`1000‰ → 750‰`) để né cộng hưởng liên tục. |
| **Goertzel 8-bin (`N = 250`, 4 Hz)** | `7,962 · 10,496 · 12,252 · 14,539 · 16,600 · 19,095 · 25,790 · 44,646 Hz` | Giám sát phổ rung theo thời gian thực ngay trên MCU (bao trùm Mode 1 vươn xa $\to$ thu gọn, Mode 2, cục bộ J3 `16,60 Hz`, Mode 3 và họa âm $44{,}65\text{ Hz}$), gửi về HMI qua `RESP_VIB_DIAG (0xB3)`. |

---

## 5.3. Kiến trúc Phần mềm Python (`18` mô-đun = `24.990 LOC`) & Giao diện **`HMI v2.0`** tối giản ISA-101 Light 4 Tab

Ở Tầng 1, phần mềm máy tính (`code/STM32/lqr_enocder/python/`, khởi chạy 1-click bằng **`CHAY_GIAO_DIEN_LQR_ENC.bat`**) được tinh gọn từ `46.355 LOC` xuống **`18` tệp sản xuất = `24.990 LOC` (`−21.365 LOC / −46,1%`)**. Giao diện **`HMI v2.0`** tuân thủ chuẩn **ANSI/ISA-101.01 Light 4 vai** [14]: **`0` Checkbutton / `0` Radiobutton / `0` MenuChk** trên toàn bộ `13` cửa sổ (chuyển sang **Segmented Toggle / Pill**), phông thống nhất **`Segoe UI 10pt`**, duy nhất **`STOP KHẨN`** màu đỏ `#dc2626`, nút **`ĐẶT GỐC`**, `0` phụ thuộc `scipy`/`openpyxl` và **`144 DPI @ 1280×720` đạt `0 px` cắt**. Về hiệu năng tính toán – hiển thị, hệ đạt **`12/12` biểu đồ `views_charts` FULL-BLIT `< 10 ms`** (`2,95–8,07 ms`, **`FFT 3,86 ms`** nhanh `71×`), **`3/3` `DoThiKhop < 10 ms`** (`4,79–6,72 ms`), **Banded LOESS `N = 20k ≤ 4,00 MB`** (giảm `171×`), **`FK(IK) = 2,81×10⁻¹⁶ m < 10⁻¹⁵ m`** kèm chặn ngoài $SO(3)$, và bộ lập lịch **`TOPP-RA V5b`** (`MeanT = 298,98 s`, `J3 ≤ 47,99 kHz`) đồng bộ Firmware **`v518 (0x77)`**.

### 5.3.1. Phân tách `18` mô-đun (`24.990 LOC`), tối ưu `importtime` (`2,76 / 94,63 / 48,04 / 7,49 ms`), `TOPP-RA V5b` và Cửa sổ `Dry-Run v505`

> [!NOTE] Quy ước đặt tên tương thích ngược API kế thừa `v505`
> Để bảo toàn tính tương thích ngược với giao thức `CMD 0x32`, bộ kiểm thử tự động và lược đồ JSON, các nhãn giao diện và khóa dữ liệu gồm **`"★ v505 Full Hybrid (0x77)"`**, **`"Dry-Run v505"`** và **`"v505_iso9283_20_phrases"`** giữ nguyên định danh gốc `v505`, trong khi lõi điều khiển và firmware bên dưới đã nâng lên bản **`v518`** (`FLASHED_ON_STM32H723`, Bảng 5.1 & Bảng 6.3).

Cụm điều khiển LQR, chống rung, 3 cờ mở rộng và cửa sổ **`Dry-Run v505`** (`SIL-17` Parity **`0,00210 N·m`**) được tổ chức `100%` lazy-loaded (`0` import nặng top-level, `0` phụ thuộc `scipy`/`openpyxl`), đồng thời tầng hiển thị tách sạch thành **`4` mô-đun chuyên trách** (`views.py` `449L` facade `7,49 ms ≤ 10 ms`, `views_3d.py` `972L`, `views_charts.py` `2.032L`, `views_diag.py` `1.150L`). Thời gian nạp nguội của `realtime_gon.py` rút xuống **`48,04 ms`** (nhanh **`13,5×`** ngưỡng `< 650 ms`, **`3,98×`** vs `ko_encoder 191,19 ms` và **`4,88×`** vs `v501 234,35 ms`), kèm **`protocol.py = 2,76 ms < 5 ms`**, **`trajectory.py = 94,63 ms < 150 ms`** và **`STOP SLA = 0,025–0,09 ms << 50 ms`**. Bộ lập lịch **`TOPP-RA V5b`** chạy `01_chu_A = 116,7 ms` / `20_cau = 2,032 s` (`20/20` câu `0` đảo chiều, `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`**), đi cùng **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (`FFT 3,86 ms`), **`3/3` `DoThiKhop < 10 ms`**, **Banded LOESS `≤ 4,00 MB`** và **`FK(IK) = 2,81×10⁻¹⁶ m`** (Bảng 5.4).

**Bảng 5.4: Cấu trúc `18` mô-đun Python thực tế trên đĩa (`24.990 LOC`, `−21.365 LOC / −46,1%`) và kết quả đo hiệu năng của `HMI v2.0` (`v518`)**

| Tệp mô-đun (`python/...`) | Quy mô thực tế trên đĩa | `importtime` / Hiệu năng đo thực | Ngưỡng SSOT | Chức năng cốt lõi trong hệ thống tích hợp (`v518`) |
| :--- | :---: | :---: | :---: | :--- |
| `modules/protocol.py` | **`1.333` dòng** | **`2,76 ms`** · **`STOP SLA 0,025–0,09 ms`** | `< 5 ms` / `< 50 ms` | Giải mã zero-allocation, `from _thread import allocate_lock`, `CRC16 0x29B1`, **`STREAM_SEQ_LOCK (0x2B)` + `TX_CHUNK = 32 B + 2,0 ms` + `Go-Back-N`**, `0x30..0xB7` (Dynamic PPR `0x34/0x35/0xB5` & Soft Limits `0x36/0x37/0xB7`) & PL d `PC0`. |
| `modules/vibration_shaper.py` | **`932` dòng** | Lazy-loaded (`< 10 ms`) | `< 15 ms` | Bộ tạo dạng ZV/ZVD/EI (`5%` mặc định)/2-Mode PA7, mô hình thay thế 10 cơ sở, Biquad Notch DF2T, Campbell Guard, FFT cửa sổ Hann (`0` `scipy`). |
| `modules/lqr_encoder_ctrl.py` | **`2.207` dòng** | Lazy-loaded (`< 15 ms`) | `< 15 ms` | Đồng bộ trọng số MLP `30→96→96→6` (`< 5,1×10⁻⁷`), bù võng $K_j^{-1}g_6(q_{\text{ref}})$ (`pre-seed`), 6 hằng chốt + `Mode 1U` + **`J1-D`** (`0,80/1,60`, `16/16` PeakVib PASS, `SIL-17` Parity **`0,00210 N·m`**), `LQR_BRAKE_CAT1_ENA_HOLD_MS = 70` và `Dry-Run v505`. |
| `modules/trajectory.py` + `trajectory_legacy.py` | **`2.880 + 1.313` dòng**<br>(`4.193` dòng) | **`94,63 ms`** · **`TOPP-RA V5b`**: `01_chu_A 116,7 ms` / `20_cau 2,032 s` | `< 150 ms` | ĐHT/ĐHN giải tích 8 nghiệm (`FK(IK) = 2,81×10⁻¹⁶ m < 10⁻¹⁵ m`), quy hoạch **`TOPP-RA V5b`** (`MeanT = 298,98 s`, `MaxAR = 0,9912`, `J3 ≤ 47,99 kHz`, `0` đảo chiều), SLERP, đọc `.xlsx` thuần stdlib (`0` `openpyxl`), đóng gói `PVT_0x26` `0` trôi xung. |
| `realtime_gon.py` + `hmi_lqr_vib_panels.py` + `hmi_app_helpers.py` + `plot_data.py` | **`9.475` dòng** (`4` tệp)<br>(`2.147 + 1.419 + 2.670 + 3.239`) | **`48,04 ms`** *(nhanh `4,88×` `v501`)* · **Banded LOESS `≤ 4,00 MB`** (`171×` vs `686 MB`) | `< 650 ms` | Khung chính **`HMI v2.0`** ISA-101 Light **4 Tab** (`4` vai màu), **`0` Checkbutton/Radiobutton/MenuChk** trên `13` cửa sổ, **`Segoe UI 10pt`**, nút **`ĐẶT GỐC`**, **`144 DPI @ 1280×720` `0 px` cắt**, Preset `★ v505 Full Hybrid (0x77)`, **`Dry-Run v505`**. |
| **Tầng hiển thị tách 4 tệp:** `views.py` + `views_3d.py` + `views_charts.py` + `views_diag.py` | **`4.603` dòng** (`4` tệp)<br>(`449 + 972 + 2.032 + 1.150`) | **`views 7,49 ms ≤ 10 ms`** · **`12/12` FULL-BLIT `< 10 ms`** (`2,95–8,07 ms`, **`FFT 3,86 ms`** `71×`) · **`3/3` `DoThiKhop` `4,79–6,72 ms`** | `< 10 ms` | `views.py` (`449L` facade điều phối), `views_3d.py` (`972L` 3D `3` mô hình), `views_charts.py` (`2.032L` `12` đồ thị 2D FULL-BLIT chuẩn hóa MATLAB Light), `views_diag.py` (`1.150L` chẩn đoán & Telemetry). |
| *Các mô-đun động học & tham số lõi (5 tệp)* | **`2.247` dòng**<br>**(Tổng `18` tệp = `24.990` dòng, `−21.365 / −46,1%`)** | Lazy-loaded (`< 10 ms`) · **`FK(IK) = 2,81×10⁻¹⁶ m`** + chặn non-$SO(3)$ | `< 50 ms` | `dh_nghich.py` (`1.172`), `dh_thuan.py` (`423`), `thong_so_robot.py` (`368`), `manual.py` (`283`), `__init__.py` (`1`) — tinh gọn **`−21.365 LOC (−46,1%)`** so với `46.355 LOC` ban đầu. |

Giao diện vận hành **`HMI v2.0`** gồm **4 Tab độc lập** (Hình 5.1a) kết hợp thanh **Header tự nhận động nút `Nạp Firmware STM32 (v518)`** (`nap_code_lqr_v518.bat` [`mode=UR`] & `nap_code_lqr.bat`), **3 nút gạt Segmented Toggle/Pill mở rộng** (`Bù võng 0x10`, `LuGre 0x20`, `EKF 0x40` — `0` Checkbutton/Radiobutton/MenuChk trên `13` cửa sổ) đồng bộ 2 chiều trên cả Tab 2 & Tab 3, và **5 Preset điều khiển tổng 1-click (`0x30 + 0x32`)**: **`★ v505 Full Hybrid (0x77)`** (`LQR=4, 2-Mode PA7, g=1,2, vib_flags=0x77`), `balanced_ei5` (`0x07`), `precision_2mode` (`0x07`), `safe_low_speed` (`0x07`) và `bypass_raw` (`0x00`), bảo đảm tuyệt đối `0` gói UART TX khi chưa kết nối cổng COM:

- **1. Tab 1 — `1. Điều khiển & Quỹ đạo`:** Kết nối UART (`COM8/COM5 @ 460800`), nạp động đủ **`20` câu thư pháp kiểm chuẩn (`01..20`)**, hàng Ghép chữ nhanh tiếng Việt từ `34` mẫu chữ cái/dấu 6D (đã chặn ký tự lạ và biên tiếng Việt), cụm `ON / PHANH / ĐẶT GỐC / CHẠY QĐ / TẠM DỪNG / HOME`, vận tốc – gia tốc 6 khớp, chạy tay (`STEP / ENC / Jog TCP`) và bảng tọa độ trực tiếp.
- **2. Tab 2 — `2. LQR & Encoder`:** Cấu hình `5` chế độ `0..4` (`CMD 0x30`) dạng Segmented Pill, đồng bộ **5 Preset 1-click** (nổi bật **`★ v505 Full Hybrid (0x77)`**), hàng **Mở rộng `0x10 / 0x20 / 0x40`** kèm nhãn hiển thị mã cờ hex `0x77` & nút gửi ngay `CMD 0x32`, bảng giám sát `6` khớp từ `RESP_LQR_DIAG (0xB1)`.
- **3. Tab 3 — `3. Chống rung & Phổ FFT`:** Bộ chọn nhanh `5` cấu hình mẫu PA7, tham số $f_{n1}, \zeta_1, f_{n2}, \zeta_2, Q$ gửi qua `CMD 0x32` *crossfade* `32 ms` đồng bộ với **3 nút gạt `0x10/0x20/0x40`**, bảng giám sát rung RMS & Goertzel 8-bin (`RESP 0xB3`), cảnh báo `10` dải cấm Campbell và Phổ FFT / $V(f)$.
- **4. Tab 4 — `4. Biểu đồ & Phân tích` & Cửa sổ `Dry-Run v505`:** Nạp tự động bộ benchmark **`380` lượt mô phỏng độc nhất** (`300` danh định + `80` bền vững `±15%`) và khóa `v505_iso9283_20_phrases` (`optimization_20_phrases_results.json`), song hành hệ **đồ họa 3D Robot (`3` mô hình)** cùng **`12` chế độ đồ thị 2D FULL-BLIT `< 10 ms` chuẩn hóa MATLAB Light** (Data Cursor 60 Hz, Min-Max/LTTB, `FFT 3,86 ms`, Banded LOESS `≤ 4,00 MB`). Cửa sổ **`Dry-Run v505`** (`100%` lazy-loaded, `0` UART TX) so sánh đồng thời `5` cấu hình, hiển thị `6` thẻ ISO 9283, `6` thanh `% T_R`, phổ FFT và xuất PNG/CSV `1 click`.

![Hình 5.1a: Giao diện HMI v2.0 ISA-101 Light 4 Tab điều khiển gói thuật toán định danh v505 Full Hybrid (0x77) chạy trên nền firmware v518 (4208×2616, 300 DPI, 144 DPI 0 px cắt, 12/12 biểu đồ < 10 ms)](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig5_1_giao_dien_hmi_4tab_lqr_enocder.png)

Bên cạnh bảng điều khiển vận hành 4 Tab tại Hình 5.1a (`4208×2616`, `300 DPI`, `0 px` cắt tại `144 DPI @ 1280×720`), tầng trực quan hóa thời gian thực trên **`HMI v2.0`** được bố trí theo **bố cục xếp dọc `2×1`** (`2480×2918`, `AR = 0,85`, `300 DPI`) tại **Hình 5.1b** để tối ưu độ đọc trên trang A4. Khung trên hiển thị mô phỏng 3D cánh tay robot 6-DOF đồng bộ `3` mô hình (*Lý thuyết – Xung STM32 – Encoder*) kèm **thẻ HUD Tk nền sáng `ĐỘ LỆCH EUCLID TCP (mm)` đặt gọn dưới hàng góc khớp `θ6`** và duy nhất `1` nút `Reset View`. Khung dưới trình bày `12` chế độ đồ thị 2D FULL-BLIT đạt **`< 10 ms · 100+ FPS`** (`2,95–8,07 ms`, **`FFT 3,86 ms`** nhanh `71×`, **`3/3` `DoThiKhop` `4,79–6,72 ms`**, **Banded LOESS `N = 20k ≤ 4,00 MB`** giảm `171×`).

![Hình 5.1b: Bố cục xếp dọc 2×1 trên HMI v2.0 (2480×2918, AR = 0,85, 300 DPI): khung 3D 3 mô hình trên và 12 chế độ 2D FULL-BLIT < 10 ms (100+ FPS, FFT 3,86 ms, LOESS ≤ 4,00 MB) dưới](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig5_1b_hmi_v2_3d_va_bieu_do_12_che_do.png)

Kiểm định tự động giao diện (`test_gui_smoke.py`, **`52/52 PASS`**) trên các mức tỷ lệ **`96 DPI (100%)`, `120 DPI (125%)` và `144 DPI (150%) @ 1280×720`** (cùng `1366×768`, `1920×1080`) xác nhận khung gọn **`0 px` cắt / `0` OOB**, **`0` Checkbutton/Radiobutton/MenuChk** trên `13` cửa sổ, phông thống nhất **`Segoe UI 10pt`**, ISA-101 4 vai, căn đều hàng nút $\Delta h \le 1\text{ px}$ (`0 px` đo sống), **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (`FFT 3,86 ms`), **`3/3` `DoThiKhop < 10 ms`**, **Banded LOESS `≤ 4,00 MB`**, `0` phụ thuộc `scipy`/`openpyxl`, `0` UART TX khi ngắt COM và đồng bộ `0x10/0x20/0x40 → 0x77`.

![Hình 5.2: (a) Kiến trúc tích hợp 4 tầng v518; (b) Phân bổ bộ nhớ ENCODER.map v518; (c) Tiến hóa WCET 1 kHz đo silicon (v501 → v518); và (d) Tinh gọn & Cold importtime HMI v2.0](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig5_2_kien_truc_tich_hop_4tang_va_wcet_stm32.png)

Cụ thể trên Hình 5.2: **(a)** mô tả kiến trúc tích hợp 4 tầng `lqr_enocder v518`; **(b)** trực quan hóa phân bổ bộ nhớ `ENCODER.map v518` (`160.416 B`, `ITCM 46,88% ≤ 47,0%`, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers = `0 B`, `70/70` SIL+UBSan). Tiểu hình **(c)** thể hiện tiến hóa WCET `1 kHz` đo silicon từ `v501` (`260 µs`) $\to$ `v513` (`72,0 µs`) $\to$ `v514` (`62,0/59,0 µs`) $\to$ `v516` (`56,0 µs` tĩnh / `106–108 µs` stream / DMA `190,5 µs`) $\to$ **`v518` (`44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream, `DMA 23,8 µs`)**, còn **(d)** đối chiếu kết quả tinh gọn & cold importtime `HMI v2.0` (`24.990 LOC [−46,1%]`, `48,04 ms`, `views 7,49 ms`, **`144/144 PASS`**).

### 5.3.2. Đối chiếu định lượng 3 chiều trên cụm chữ thư pháp `"VIỆT NAM"` (`PD → LQR → Deep-LQR-Enc`)

Trên công cụ so sánh tích hợp trong `lqr_encoder_ctrl.py` mô phỏng đầy đủ mô hình 2 khối lượng 5 hộp số đàn hồi và lực kéo bút cho cụm chữ phức hợp **`"VIỆT NAM"`** (`1.003` điểm quỹ đạo 6D), kết quả so sánh định lượng giữa ba cấp bộ điều khiển (Bảng 5.5) khẳng định ưu thế vượt trội của kiến trúc vòng kín tích hợp (mở rộng đầy đủ sang chiến dịch benchmark **`300` lượt danh định độc nhất + `80` lượt bền vững `±15%` = `380` lượt mô phỏng độc nhất** trên đủ `20` câu thư pháp tại Mục 6.4).

**Bảng 5.5: So sánh định lượng 3 cấp bộ điều khiển trên quỹ đạo cụm từ `"VIỆT NAM"` (1.003 điểm 6D, mô hình 2 khối lượng đàn hồi)**

| Cấp bộ điều khiển | Sai số bám đầu bút TCP RMSE (mm) | Mức cải thiện so với PD gốc | Đặc trưng động học & Khả năng bám nét thư pháp |
| :--- | :---: | :---: | :--- |
| **PD cổ điển (Baseline vòng hở/đơn trục)** | **`33,440 mm`** | `1,0×` (Mốc gốc) | Võng trọng lực lớn trên K2/K3, trễ pha góc cua mạnh, không bù xoắn hộp số và nhiễu tải chéo. |
| **LQR tuyến tính (LQI không mạng dư / không Encoder vòng kín)** | **`1,980 mm`** | `16,9×` (`−94,08%`) | Cải thiện mạnh độ cứng bám nhờ bù mô hình danh định, nhưng vẫn còn sai số phi tuyến ma sát Stribeck và đàn hồi hộp số. |
| **Deep-LQR v6 + Encoder 4000 CPR + PA7 (`lqr_enocder`)** | **`0,261 mm`** | **`127,9×`** (`−99,22%`) | Triệt tiêu đồng thời sai số trọng lực, Coriolis, khe hở, xoắn Harmonic và rung dư cuối nét; đạt chuẩn thư pháp sắc nét dưới $0{,}3\text{ mm}$. |

---

## 5.4. Kiểm toán phần cứng PCB 4 lớp SMT (`robot6dof_shield`) ↔ Firmware `lqr_enocder` 1–1 và Chứng minh điện học định lượng

Để bảo chứng sự tương thích tuyệt đối giữa mã nguồn nhúng `lqr_enocder` (`main.c`, `lqr_enc_vib.c`, `ENCODER.ioc`) và bo mạch điều khiển công nghiệp trước khi cấp nguồn tủ điện $+54\text{ VDC}$ (biên derating điều khiển/TOPP-RA/MLP $45\text{ V}$) / $24\text{ VDC}$, đợt kiểm toán chéo được thực hiện trực tiếp trên bộ tệp KiCad 10 (`robot6dof_shield.{kicad_sch,kicad_pcb,kicad_dru}`). Bo mạch có kích thước **`99,1 × 99,1 mm`** (`161` footprints = `152` linh kiện hàn + `9` cơ khí/điểm đo, `208` nets, `2.484` đoạn đồng, `494` vias) và được chứng minh điện học định lượng trên đủ `5` phân hệ công suất – tín hiệu – an toàn [10, 13, 15, 18] (Bảng 5.6).

**Bảng 5.6: Tổng hợp kết quả kiểm toán chéo Phần cứng PCB 4 lớp SMT (`robot6dof_shield`) ↔ Firmware `lqr_enocder` và Chứng minh điện học**

| Hạng mục kiểm toán / Phân hệ mạch | Thông số thiết kế & Đối chiếu phần cứng thật ↔ Firmware `lqr_enocder` | Kết quả tính toán điện học & Kiểm định tự động | Đánh giá |
| :--- | :--- | :--- | :---: |
| **1. Ánh xạ chân & Cực tính `40/40`** | Đối chiếu netlist đồng `Domino → U2..U7 → J20/J21 → STM32H723` với `step_pin[]`, `dir_pin[]`, `ena_pin[]`, `enc[]`, `alm_pin[]`, `PB14`, `PC0`, `USART1` (`main.c`). | Khớp **`40 / 40`** tín hiệu (`6 STEP`, `6 DIR`, `6 ENA`, `12 ENC`, `6 ALM`, `PB14 BRAKE`, `PC0 ESTOP`, `PA9/PA10 UART1`), **`0` chân lệch, `0` đảo cực tính lỗi**. | **PASS 100%** |
| **2. Chống xung giả `PB4 (NJTRST)`** | Chân `STEP2` nối `PB4` (có pull-up nội `30–50 kΩ` lúc reset MCU) được kéo xuống bằng **`R_PD_S2 = 4,7 kΩ`** (các trục `STEP1,3..6` dùng `10 kΩ`). | Giữ điện áp reset ở **`0,347–0,447 V < V_IL = 0,80 V`** của `74HCT245` *(nếu dùng `10 kΩ` sẽ vọt lên `0,825 V > 0,80 V` gây xung bước giả)*! | **ĐẠT CHUẨN** |
| **3. Lọc 2 tầng Encoder (`12` kênh)** | Analog RC **`R_E = 100 Ω + C_E = 220 pF`** (C0G/NP0) + `R_PU = 2,2 kΩ` nối `74LVC245AD` (`U5..U6`, chịu áp `5,5 V` + `I_off`) phối hợp lọc số Timer STM32 **`IC1F = IC2F = 9`**. | $f_c =$ **`7,234 MHz`** (Push-Pull) / **`314,5 kHz`** (Open-Collector); trễ pha **`−0,079° / −1,82° @ 10 kHz`** (`600 RPM` J4/J5); lọc số **`232,73 ns`** (`275 MHz`, biên dự trữ `10,74×` ở `3000 RPM`). | **ĐẠT CHUẨN** |
| **4. Tầng đệm `74HCT245D + 33 Ω`** | `U2..U4` nâng mức `3,3 V → 5,0 V` ($NM_H = +1{,}30\text{ V}$, $t_{pd} \approx 12\text{ ns} = 0{,}24\%$ chu kỳ `200 kHz`), nối tiếp **`33 Ω`** kích Opto `Leadshine HBS57` (`270 Ω` nội) [13]. | Dòng kích Opto đạt **`11,59 mA`** (`10,98–12,54 mA`), nằm **chính giữa dải chuẩn `7–16 mA`**; phối hợp trở kháng nguồn **$Z_{\text{src}} \approx 58\ \Omega$** khớp cáp `RVVP` & microstrip `50 Ω` (hệ số phản xạ $\Gamma \le 0{,}043$). | **ĐẠT CHUẨN** |
| **5. Phanh cách ly `PB14` & `PL d`** | 2 tầng cách ly quang **`30N06/AOD4184A → Module FR120N (PC817) + 1N5408`** trên cuộn phanh `24 VDC` (Khâu 2–3) + tiếp điểm cứng `E-STOP NC1/NC2` (`PC0 EXTI0`). | Đóng cắt **`14,5 µs`**; ngậm cơ khí **`11,7–21,5 ms < 70 ms`** (`BRAKE_HOLD_ENA_HALF_MS = 140u`, kiểm định chống tranh chấp giữ phanh `Cat.1` tại ca `SIL-24` + `35/50 ms` + `GPIOB->IDR`) → **`0,0000 mm`** sụt bút; đạt **`ISO 13849-1 PL d`** [15]. | **ĐẠT CHUẨN** |
| **6. Cây nguồn `+5V` & Bảo vệ** | Cầu chì PTC `2A` (`MF-MSMF200-2`), P-MOS chống ngược cực **`APM4015P (19 mΩ)`**, TVS **`SMBJ6.8A`**, tụ bulk `210,5 µF` (`C_BUF1..6` cách IC `3,85–3,88 mm`). | Tải đỉnh **`567,7–584,9 mA ≤ 29,2%`** PTC `2A` (dự trữ `3,4×`); sụt áp **`36,3 mV (0,73%)`** (`6,1 mW`, giảm `92,4%` tổn hao so với Schottky); **`SMBJ6.8A`** giữ lề **`V_RWM = 5,8 V > 5,25 V`**. | **ĐẠT CHUẨN** |
| **7. Stackup 4L & Cổng QA KiCad 10** | Stackup **`JLC04161H-7628`** (`1,61 mm`, Prepreg `0,2104 mm`), chạy `kicad-cli --severity-all` và `run_master_pcb_qa_suite.py`. | **`In1.Cu` Solid GND `8.265,2 mm²` (`84,3%`)**, `0` track cắt rãnh, **`273` GND vias**; microstrip `W=0,35 mm → Z_0=49,98 Ω` (crosstalk `−9,3..−15,6 dB`); **`0` ERC/DRC/Unconnected/Parity** + **`5/5` Master PCB QA PASS** (`detour = 0,945`, `11/11` Gerber, `AR_min = 1,7771`). | **PASS 100%** |

Kết quả Bảng 5.6 khẳng định tính đồng nhất tuyệt đối giữa thiết kế mạch 4 lớp SMT, vật lý đường truyền tốc độ cao (`200 kHz PVT` / `4000 CPR`) và Firmware **`STM32H723ZGT6 v518`**, đạt đầy đủ chuẩn an toàn **ISO 13849-1 PL d** [15].

---

# CHƯƠNG 6: KIỂM THỬ ĐỘC LẬP, XÁC THỰC LIVE SILICON `v518` (`8/8` HIL `COM8`), ĐÁNH GIÁ 20 CÂU ISO 9283 VÀ ĐỐI CHIẾU `ko_encoder` VS `lqr_enocder`

Toàn bộ nhánh `lqr_enocder` được kiểm thử độc lập không xả cache (`python -B`, `pytest -p no:cacheprovider`, `CACHE_JUNK = 0`) [18] trên bốn trụ cột. Ở hai trụ cột nền tảng: **(1)** bộ kiểm thử tự động Pytest tổng thể đạt **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) gồm `35/35` protocol, **`52/52` GUI `HMI v2.0`**, **`49/49` LQR/Vib `0 xfailed`** nhờ hiệu chỉnh `J1-D` đạt **`16/16` PeakVib PASS**, cộng **`8/8` LIVE HIL `COM8` PASS `91,39 s`**, `0 failed, 0 skipped tổng hợp, 0 xfailed`) cùng **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`v518`)** (Mục 6.1). Song hành là **(2)** **xác thực trực tiếp trên silicon thật `STM32H723ZGT6` (`v518` `FLASHED_ON_STM32H723`, `42 °C`, `3,350 V`)** hoàn tất **`8/8 PASS` LIVE HIL `COM8 @ 460.800 bps`** (`91,09 s` JSON / `91,39 s` pytest, `0` CRC / `0` BadLen / `0` fatal NACK). Cụ thể, `WCET` tĩnh `0x77` đạt **`44,0/45,0 µs`**, 6-trục `0x2A` đạt **`60 µs`**, `5/5` pha streaming `0x26` (`3.259` PVT, `max_step_err = 0`) đạt **`56–57 µs`**, **`DMA1_Stream4 fill_max = 23,8 µs`** (`−87,5%` vs `v516`), cùng xác thực `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` (`0` drift), bảo toàn hồ sơ `v504`/`v502` (Mục 6.3). Ở hai trụ cột kiểm chuẩn hệ thống là **(3)** benchmark **`20/20` câu thư pháp 6D** (`380` lượt) & ISO 9283 + `TOPP-RA V5b` (`MeanT = 298,98 s`) (Mục 6.2 & 6.4.1), và **(4)** đối chiếu công bằng Trước/Sau **`ko_encoder` vs `lqr_ko_ecoder` vs `lqr_enocder (v518)`** kèm phân tầng `4` nhóm độ dài `20/20` câu + kiểm định `34/34` chữ mẫu & `S1..S5` (Mục 6.4.2–6.4.3).

---

## 6.1. Phương pháp luận và Tổng kết kiểm định độc lập (Pytest `144/144 PASS`, `70/70` SIL+UBSan và `8/8` LIVE HIL `COM8` `v518`)

Chiến lược kiểm thử chia thành $5$ tầng độc lập bao phủ từ giao thức nhị phân `0x2B, 0x30..0xB7`, thuật toán `Full Hybrid (0x77)` + `Mode 1U` + `J1-D` + `TOPP-RA V5b`, nhân C99 SIL + Strict C99 `-Werror` + Clang UBSan, giao diện **`HMI v2.0`** trên `96 / 120 / 144 DPI` đến thực nghiệm trực tiếp trên vi điều khiển thật `STM32H723ZGT6 @ COM8` (Bảng 6.1) [18]. Toàn bộ bộ kiểm thử tự động Pytest đạt **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) gồm `35/35` giao thức, **`52/52` giao diện `HMI v2.0`**, **`49/49` LQR/Vib `0 xfailed`**, cộng **`8/8` LIVE HIL `COM8` `91,39 s`**, `0 failed, 0 skipped, 0 xfailed`), song hành **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS (`v518`)** trên bản chốt đã nạp thật **`FLASHED_ON_STM32H723`** (`44,0 µs tĩnh (max 45,0 µs)`, `0x2A = 60 µs`, stream `56–57 µs`, **`DMA1_Stream4 fill_max = 23,8 µs`**, `0` CRC / `0` BadLen / `0` fatal NACK).

**Bảng 6.1: Tổng hợp kết quả kiểm định độc lập trên nhánh tích hợp `lqr_enocder` (`v518` `FLASHED_ON_STM32H723` + `70/70` SIL+UBSan + `144/144` Pytest + `8/8` LIVE HIL `COM8`)**

| Bộ kiểm thử (`python/tests/...` / SIL / HIL) | Số ca đạt | Phạm vi & Tiêu chí nghiệm thu thực tế |
| :--- | :---: | :--- |
| `test_protocol_codec.py` | **`35 / 35 PASS`** | Khớp bit-exact `CRC16 0x29B1`, `STREAM_SEQ_LOCK (0x2B)` / `Go-Back-N`; xác thực bản **`v518`**, **`J1-D`**, **Dynamic PPR (`0x34/0x35/0xB5`)**, **Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK 11`)**, `catchup_held_ticks[6]`, `STATUS 0x80`, `5+1` Fault Handlers `0 B` stack, khóa PL d `PC0`, `protocol.py` (`1.333` dòng `Option 1B Hybrid`, lệnh `0x14 ESTOP_BYPASS` & `STATUS 0x8A`, import **`2,76 ms < 5 ms`**, **`STOP SLA 0,025–0,09 ms << 50 ms`**). |
| `test_lqr_vib_offline.py` | **`52 / 52 PASS`**<br>*(`0 xfailed`!)* | MLP `< 5,1×10⁻⁷`, **`FK(IK) = 2,81×10⁻¹⁶ m < 10⁻¹⁵ m`** + chặn sạch ma trận non-$SO(3)$, đủ **`20/20`** quỹ đạo 6D & `34/34` chữ mẫu `new`; **`TOPP-RA V5b`** (`20/20`, `0` đảo chiều/vượt `50 kHz`, `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, `MeanT = 298,98 s`); **`Full Hybrid (0x77)`** thắng `v504` & `0x17` đủ `6/6` chỉ số cả sạch & nhiễu `σ=1,5 cnt`, và **`J1-D` (`0,80/1,60`) đóng dứt điểm `16/16` ô PeakVib PASS (`0 xfailed`)**. |
| `test_gui_smoke.py` | **`52 / 52 PASS`** | **`HMI v2.0`**: `realtime_gon` **`48,04 ms`** (`4,88×` vs `v501`), `trajectory` **`94,63 ms`**, `views` **`7,49 ms ≤ 10 ms`**, **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (`2,95–8,07 ms`, **`FFT 3,86 ms`** `71×`), **`3/3` `DoThiKhop` `4,79–6,72 ms`**, **Banded LOESS `≤ 4,00 MB`** (`171×`), `18` tệp (**`24.990 LOC`**, `−46,1%`), **`0` Check/Radio/MenuChk** (`13` cửa sổ), **`Segoe UI 10pt`**, ISA-101 4 vai, `0` `scipy`/`openpyxl`, nút `ĐẶT GỐC`, **`144 DPI @ 1280×720` `0 px` cắt**, Preset `0x77` (`0` TX khi ngắt COM). |
| **C99 SIL + Strict C99 `-Werror` + Clang UBSan (`v518`)** | **`70 / 70 PASS`** | `0` `-Werror`/`-pedantic`, `0` UB (Clang UBSan), `0` hot Flash veneers, `0 .f64`, **`ITCM_RODATA_REFS = 0`**; **`ITCM 46,88% ≤ 47,0%` (`30.240 B`)**, **`DTCM 59,56%` (`78.064 B`; +stk `72,45%` `94.960 B`, dư `15.632 B` tới `MPU R6 1 KB`)**, `RAM_D1 1,47%` (`4.820 B`), **`5+1` Fault `0 B`**, vá `0 BSy/BRy` & `0` DIR setup violation trên `60.000` slot DMA, NVIC `5` bậc, `IWDG 1.000 ms`, `Mode 1U` (`ρ_9 = 0,92433 < 0,95`), `J1-D 0,80/1,60`, `SIL-17` **`0,00210 N·m`**, `SIL-24/25`. |
| **`test_hil_com5.py` — Live Silicon `v518` (`FLASHED_ON_STM32H723`)** | **`8 / 8 PASS`**<br>*(`91,09 s` JSON / `91,39 s` pytest)* | **`v518 COM8 (460.800 bps, 42 °C, 3,350 V)`**: `01 PING 10/10 (p50=19,92 ms, p95/max=21,42 ms)`, `02 APP=518 (RTT 19,68 ms)`, `03 STATUS 49,79 Hz (0 CRC/0 BadLen)`, `04 LQR 9/9 (44,0 tĩnh (max 45,0))`, `05 VIB 6/6 + 0x80 (0xF7↔0x77)`, **`06 Stream 5/5 (3.259 PVT, max_step_err=0, 56–57 µs; 0x2A=60 µs; DMA1_Stream4 fill_max=23,8 µs)`**, `07` PPR/Soft Limits (`0x34..0x37`), **`08 Kiểm thử ngắt STOP 3/3 (0 creep/jump/drift)`**. |

---

## 6.2. Kiểm định Bộ 20 quỹ đạo thư pháp 6D tiếng Việt (`01_chu_A` đến `20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO`)

Mở rộng từ bộ `16` quỹ đạo nền ban đầu, đợt mở rộng bổ sung thêm `4` câu thư pháp biên độ khó có mật độ nhấc bút dày đặc và góc xoáy gắt (`17_cum_TIENG_VIET_NGAN_NAM.xlsx` 32 nhấc bút, `18_cum_RONG_BAY_PHUONG_MUA.xlsx` 27 nhấc bút góc xoáy gắt, `19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx` 35 nhấc bút dày, và `20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx` 3.723 điểm / 48 nhấc bút / 430,67 s), hoàn thiện bộ **`20` quỹ đạo kiểm chuẩn 6D** (lưu tại `code/STM32/lqr_enocder/python/du_lieu_test/`) ghép trực tiếp từ kho **`34` chữ cái và dấu thanh gốc** (`code/tool_ghep_ki_tu/new/`) với tổng cộng **`27.117` điểm mục tiêu 6D** và **`322.046` phân đoạn `PVT_0x26`** (`7,10 MB`, Bảng 6.2).

**Bảng 6.2: Danh mục và kết quả kiểm định động học – quỹ đạo trên Bộ 20 tệp thư pháp tiếng Việt 6D (`20/20 PASS`)**

| TT & Tệp kiểm chuẩn (`du_lieu_test/...`) | Nội dung thư pháp | Phân loại độ dài | Điểm 6D / Đoạn PVT | Dung lượng | Kết quả kiểm định IK 6-DOF & HIL |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **01.** `01_chu_A.xlsx` | **A** | Ngắn (Chữ đơn) | `136` / `2.743` | `43,3 KB` | PASS (**LIVE HIL `v518 COM8` 3 pha `err=0`**; `v502` `2.743` PVT×2) |
| **02.** `02_chu_D_gach.xlsx` | **Đ** | Ngắn (Chữ đơn) | `197` / `2.637` | `62,1 KB` | PASS (`100%` IK, `0` kỳ dị, `0` trôi xung) |
| **03.** `03_chu_U_moc.xlsx` | **Ư** | Ngắn (Chữ đơn) | `209` / `2.739` | `64,3 KB` | PASS (`100%` IK, `0` kỳ dị, `0` trôi xung) |
| **04.** `04_chu_X.xlsx` | **X** | Ngắn (Chữ đơn) | `169` / `3.270` | `53,4 KB` | PASS (`100%` IK, `0` kỳ dị, `0` trôi xung) |
| **05.** `05_tu_TAM.xlsx` | **TÂM** | Trung bình | `475` / `6.025` | `134,8 KB` | PASS (**LIVE HIL `v518 COM8` `err=0`**; `v502` `6.025` PVT) |
| **06.** `06_tu_DUC.xlsx` | **ĐỨC** | Trung bình | `637` / `7.260` | `178,7 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| **07.** `07_tu_PHUC.xlsx` | **PHÚC** | Trung bình | `547` / `7.388` | `151,2 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| **08.** `08_tu_NHAN.xlsx` | **NHẪN** | Trung bình | `718` / `8.379` | `197,4 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| **09.** `09_cum_VIET_NAM.xlsx` | **VIỆT NAM** | Dài (Cụm từ) | `1.003` / `11.612` | `272,1 KB` | PASS (`100%` IK, `0` trôi xung) |
| **10.** `10_cum_BACH_KHOA.xlsx` | **BÁCH KHOA** | Dài (Cụm từ) | `968` / `13.887` | `265,0 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| **11.** `11_cau_TOI_YEU_VIET_NAM.xlsx` | **TÔI YÊU VIỆT NAM** | Dài (Câu 4 từ) | `1.667` / `20.210` | `449,6 KB` | PASS (`100%` IK, **HIL `v502` `20.210` PVT**) |
| **12.** `12_cau_UONG_NUOC_NHO_NGUON.xlsx` | **UỐNG NƯỚC NHỚ NGUỒN** | Rất dài | `2.350` / `28.796` | `620,2 KB` | PASS (`100%` IK, `0` trôi xung) |
| **13.** `13_tu_TRI_TUE.xlsx` | **TRÍ TUỆ** | Trung bình | `903` / `10.086` | `245,4 KB` | PASS (`100%` IK, `0` kỳ dị, `0` trôi xung) |
| **14.** `14_cum_DA_NANG.xlsx` | **ĐÀ NẴNG** | Dài (Cụm từ) | `1.101` / `13.733` | `298,9 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| **15.** `15_cau_HOC_HOC_NUA_HOC_MAI.xlsx` | **HỌC HỌC NỮA HỌC MÃI** | Rất dài | `2.242` / `25.273` | `591,8 KB` | PASS (**LIVE HIL `v518 COM8` `err=0`**; `0` trôi xung) |
| **16.** `16_cau_DOAN_KET_THANH_CONG.xlsx` | **ĐOÀN KẾT THÀNH CÔNG** | Rất dài | `2.153` / `27.788` | `572,1 KB` | PASS (`100%` IK, `0` trôi xung) |
| **17.** `17_cum_TIENG_VIET_NGAN_NAM.xlsx` *(V3)* | **TIẾNG VIỆT NGÀN NĂM** | Dài (`32` nhấc bút) | `2.406` / `25.886` | `631,7 KB` | PASS (`100%` IK + test bền vững `±15%`) |
| **18.** `18_cum_RONG_BAY_PHUONG_MUA.xlsx` *(V3)* | **RỒNG BAY PHƯỢNG MÚA** | Dài (`27` nhấc gắt) | `2.487` / `29.563` | `656,6 KB` | PASS (`100%` IK + test bền vững `±15%`) |
| **19.** `19_cau_NHAT_TU_VI_SU_BAN_TU_VI_SU.xlsx` *(V3)* | **NHẤT TỰ VI SƯ BÁN TỰ VI SƯ** | Rất dài (`35` nhấc) | `3.026` / `31.704` | `799,8 KB` | PASS (`100%` IK + test bền vững `±15%`) |
| **20.** `20_cau_KHONG_CO_GI_QUY_HON_DOC_LAP_TU_DO.xlsx` *(V3)* | **KHÔNG CÓ GÌ QUÝ HƠN ĐỘC LẬP TỰ DO** | Cực dài (`48` nhấc) | `3.723` / `43.067` | `979,8 KB` | PASS (`100%` IK + test `±15%`, `430,7 s`) |
| **Tổng: 20 quỹ đạo (34 chữ cái & dấu)** | **4 ngắn · 5 TB · 6 dài · 5 rất dài** | **4 cấp độ** | **`27.117` / `322.046`** | **`7,10 MB`** | **`20/20 PASS` · `FK-IK ≤ 5,09×10⁻¹³ mm`** |

Trên cả hai bộ thông số DH (DH hiệu chuẩn hiện hành `(134, 373, 258)` và DH chuẩn CAD `(131, 365, 258,6148)` theo `YEU_CAU_DO_AN.md`), toàn bộ $27\,117$ điểm quỹ đạo đạt độ chính xác khép kín động học thuận – nghịch **$\le 5{,}09 \times 10^{-13}\text{ mm}$** (nghiệm đơn điểm `FK(IK) = 2,81×10⁻¹⁶ m < 10⁻¹⁵ m` kèm chặn ma trận ngoài $SO(3)$). Khoảng cách tới điểm kỳ dị cổ tay luôn an toàn ($\min|\sin q_5| \ge 0{,}7430$), bước chuyển góc lớn nhất $\max|\Delta q| \le 9{,}63^\circ$, tuyệt đối không phát sinh `NaN/Inf`, không nhảy nhánh nghiệm và bảo toàn **`0 pulse drift`** (`sum(dp) = [0, 0, 0, 0, 0, 0]`) khi rời rạc hóa sang `PVT_0x26`.

---

## 6.3. Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723` — `8/8` LIVE HIL `COM8` PASS, `44,0/45,0 µs` tĩnh, `56–57 µs` stream & `DMA 23,8 µs`)

Mục này trình bày trọn vẹn kết quả xác thực trực tiếp trên silicon thật **`STM32H723ZGT6 @ 550 MHz`** (`42 °C`, `3,350 V`) qua cổng **`COM8 @ 460.800 bps`** đối với bản phát hành chốt hiện hành **`v518`** (`FLASHED_ON_STM32H723`, lưu tại `hil_verification_results.json`), đối chiếu minh bạch với các mốc tiền nhiệm `v513` (`6/6` HIL, `72,0 µs` tĩnh / `122–127 µs` stream), `v514` (`62,0/59,0 µs`) và `v516` (`156.416 B`, `56,0 µs` tĩnh / `106–108 µs` stream / `DMA 190,5 µs`), đồng thời bảo toàn nguyên trạng hồ sơ lịch sử **`v504` (`COM5`, `5/5 PASS`)** và **`v502` (`31.721` khung PVT liên tục)**:
- **Bản chốt nạp thật `v518` (`FLASHED_ON_STM32H723`, `ROBOT_APP_VERSION = 518u`, `160.416 B`, `70/70` SIL+UBSan):** Firmware biên dịch `0 Errors / 0 Warnings (-Werror)`, phân bổ `ITCM = 46,88%`, `DTCM tĩnh = 59,56%` / tổng `72,45%` (dư `15.632 B` tới `MPU R6 1 KB`), `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers = `0 B` stack và vá sạch `0 BSy|BRy` / `0` vi phạm thiết lập `DIR` trên `60.000` khe xung DMA (Bảng 5.1). Nạp trực tiếp qua `nap_code_lqr_v518.bat` (`mode=UR`), **`v518`** hoàn tất **`8/8 PASS` LIVE HIL `COM8`** trong **`91,09 s` JSON / `91,39 s` pytest** (`0` CRC / `0` BadLen / `0` fatal NACK): hạ **`WCET` tĩnh `0x77` xuống `44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**), `0x2A` xuống **`60 µs`**, `5/5` pha streaming `0x26` xuống **`56–57 µs`** (`5,7%`, nhanh **`5,70×`** vs `v501`), và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm **`−87,5%`** vs `v516`).

- **1. Kết quả đầy đủ `8/8` ca kiểm thử LIVE HIL `COM8 v518` (`91,09 s` JSON / `91,39 s` pytest, `0 FAILED`, `0` CRC, `0` BadLen, `0` fatal NACK):**
   - **`T01 PING` (`test_hil_01_ping_and_rtt`):** **`10/10 ACK`**, `0` retry, thời gian vòng RTT `min = 18,32 ms`, **`p50 = 19,92 ms`**, `mean = 19,84 ms`, **`p95/max = 21,42 ms`**.
   - **`T02 APP_VERSION` (`test_hil_02_app_version_500`):** Trả về chính xác **`ROBOT_APP_VERSION = 518`** (`RTT = 19,68 ms`, `0` retry), xác nhận phần cứng **`550 MHz`**, `CORDIC / FMAC / MDMA / DMA OK`, nhiệt độ chip **`42 °C`** và điện áp tham chiếu **`3,350 V`**.
   - **`T03 STATUS` (`test_hil_03_live_status_and_real_encoders`):** Thu `15` khung `STATUS (0x06)` đều đặn ở **`49,79 Hz`**, **`0` lỗi CRC / `0` BadLen**, xác nhận trạng thái an toàn phần cứng cuối phiên (`brake_released = False`, `driver_mask = 0`, `bench_output_mode = 0`, `armed = False`, `on_enabled = False`, `queued = 0`, `estop_tripped = True`, `alarm_bypassed = False`).
   - **`T04 LQR 9/9 modes` (`test_hil_04_lqr_modes_and_wcet`):** Quét đủ **`9/9` cấu hình LQR (`0..4`)**: `BYPASS = 7,0 µs` (`0,7%`), và 4 hồ sơ DWT tĩnh chuyên biệt **`0x77 / 0x07 / 0x57 / 0x00 = 44,0 / 44,0 / 44,0 / 44,0 µs (max 45,0 µs)`** (`max = 45,0 µs`, **`4,4%` CPU @ `1 kHz`**, nhanh **`5,91×`** vs `v501 260 µs` [`−83,1%`], dự phòng **`11,36× / 500 µs`**, giảm `−12 µs` vs `v516`, `−28 µs` vs `v513`).
   - **`T05 VIB 6/6 modes` (`test_hil_05_vibration_modes_and_diag`):** Quét đủ **`6/6` chế độ chống rung (`0x32/0x33`)** (`BYPASS / ZV / ZVD / EI 5% / 2-MODE PA7 17-tap / NOTCH`), `100%` ACK + `res_guard = 1000‰`, đồng thời xác thực vòng lặp bit cờ **`VIB_FLAG_ENC_STRICT (0x80)`** (`0xF7 ↔ 0x77`, Bảng 6.3).
   - **`T06 Trajectory Stream 5/5 pha` (`test_hil_06_safe_trajectory_stream_short_med_long`):** Stream liên tiếp `5` pha quỹ đạo thực (`01_chu_A` Bypass / EI 5% / 2-Mode [673/673/673], `05_tu_TAM` EI 5% [859], `15_cau_HOC_HOC_NUA_HOC_MAI` EI 5% [381], tổng **`3.259` khung PVT `0x26`**) dưới `STREAM_SEQ_LOCK (0x2B)` và `TX_CHUNK_BYTES = 32 B + 2,0 ms`: đạt **`max_step_err = 0` trên cả `5/5` pha**, **`0` fatal NACK**, **`0` CRC**, tổng thời lượng thực **`71,21 s`** (so với `32,59 s` kế hoạch), đỉnh `WCET` live **`56–57 µs ≪ 500 µs`** (`5,7%`, dư `94,3%` CPU, nhanh `5,70×` vs `v501 325 µs`, giảm `−49..−51 µs` vs `v516`, Bảng 6.4). Song hành bài tải nặng 6-trục PVT Q46 `0x2A` đạt **`60 µs`** và bộ nạp xung **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm **`−87,5%`** vs `v516 190,5 µs`). Lưu ý minh bạch: bo thử nghiệm rời trên bàn chưa đấu nối cơ khí động cơ (`encoder_active_axes = []`), nên bài kiểm thử xác thực trực tiếp đường truyền stream `PVT 0x26`/`0x2A`, khóa chuỗi `0x2B`, bộ phát xung `TIM8 + DMA1` và độ khép kín bước `max_step_err = 0`.
   - **`T07 Dynamic PPR & Soft Limits` (`0x34..0x37`):** Xác thực trực tiếp **`0x34/0x35/0xB5`** chuyển đổi vi bước sống `[4000×6] ↔ [3200, 3200, 3200, 1600, 1600, 800]` (chặn tham số sai `NACK = 1`, chặn khi đang `ON/HOMED` `NACK = 2`, phục hồi sạch về `[4000×6]`), cùng **`0x36/0x37/0xB7`** Opt-in Soft Limits (trên bo rời có `PC0` E-STOP ở mức LOW nên bench mode kích `bypass_reason = 0x02`, non-bench bị khóa PL d E-STOP trả `NACK = 2`, tham số sai `NACK = 1` và khôi phục sạch). Đồng thời, bài kiểm định xác thực chuỗi khóa liên động **`CMD_ESTOP_BYPASS (0x14 / 20)`** ngoài bench: trả `NACK = 2` nếu kích khi đang `armed`, và cắt cứng `PB14/EN1..6` tức thời khi tắt.
   - **`T08 Kiểm thử ngắt STOP giữa chuyển động (3/3)`:** Thực thi **`3/3` chu kỳ ngắt `STOP` giữa chuyển động (`STOP_1..STOP_3`)**, xác nhận **`post_interrupt_creep = 0`**, **`rearm_jump = 0`**, **`max_drift = 0`** trên toàn bộ 6 trục và **`0` lỗi CRC / `0` BadLen**.

**Bảng 6.3: Kết quả xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8 @ 460.800 bps`, `91,09 s` JSON / `91,39 s` pytest) trên `STM32H723ZGT6 @ 550 MHz`**

| Hạng mục / Chế độ thực đo (`v518 COM8`) | Gói lệnh kiểm định | `WCET` / Chỉ số đo chip | Chiếm chu kỳ `1 kHz` | Dự phòng CPU | Kết quả xác thực Live Silicon `v518` |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`T01–T03` PING + APP + STATUS** | `0x01 / 0x06` | `p50 = 19,92 ms`, `p95/max = 21,42 ms` (`APP RTT 19,68 ms`) | `STATUS 49,79 Hz` | `100%` ổn định | **`10/10` ACK**, **`APP = 518`**, `550 MHz`, `42 °C`, `3,350 V`, `CORDIC/FMAC/MDMA/DMA OK`, **`0` CRC / `0` BadLen**. |
| **`T04` `Bypass`** (`LQR=0, VIB=0`) | `0x30 → 0xB1` | **`7,0 µs`** *(v513: `10,0 µs`)* | **`0,7%`** | **`99,3%`** | `ACK 100%`, `0` CRC, `0` NaN/Inf. |
| **`T04` `LQR 9/9` & 4 hồ sơ DWT** | `0x30/32 → 0xB1` | **`44,0 µs tĩnh (max 45,0 µs)`** (`0x77/07/57/00 = 44/44/44/44; max 45,0`) | **`4,4%`** | **`95,6%`** *(`11,36× / 500 µs`)* | Nhanh **`5,91×`** vs `v501` (`−83,1%`), giảm **`−12 µs`** vs `v516` & **`−28 µs`** vs `v513`; `160.416 B`, `ITCM 46,88%`, **`70/70` SIL+UBSan**. |
| **`T05–T06` `VIB 6/6` + `0x80` & Stream `5/5` + `0x2A` + DMA** | `0x32/26/2A/2B` | **Stream `0x26`: `56–57 µs`** · **`0x2A: 60 µs`** · **DMA `23,8 µs`** | **`5,7%` / `6,0%` / `7,43%`** | **`94,3%`** *(`8,77× / 500 µs`)* | `0x80` (`0xF7 ↔ 0x77`), `res_guard = 1000‰`; **`3.259` PVT (`5/5` `max_step_err = 0`)**, nhanh `5,70×` vs `v501 325 µs`, DMA giảm **`−87,5%`** vs `v516`, `0` CRC / `0` fatal NACK. |
| **`T07–T08` PPR / Soft Limits & Ngắt `STOP` `3/3`** | `0x34..0x37 / 0x05` | Roundtrip `0x34..0x37` & `3/3` `STOP_1..3` | `creep = 0`, `jump = 0` | **`max_drift = 0`** | `[4000×6] ↔ [3200×3, 1600×2, 800]` (NACK 1/2), bench bypass `0x02` / non-bench E-STOP `NACK = 2`, **`8/8 PASS` (`91,09 s` JSON / `91,39 s` pytest)**. |

Nhờ tối ưu sâu đường nóng (`4-Row SMLAD`, `ITCMRAM` **`46,88% ≤ 47,0%`**, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers `0 B` stack, tối ưu `DMA1_Stream4` cùng `0 BSy|BRy` trên `60.000` slot, Bảng 5.1), phiên đo Live Silicon **`v518`** (`FLASHED_ON_STM32H723`) khẳng định **`WCET` tĩnh `0x77 = 44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, giảm `−12 µs` vs `v516` và `−28 µs` vs `v513`). Ở chế độ tải động, 6-trục `0x2A` đạt `60 µs`, `5/5` pha streaming `0x26` đạt `56–57 µs` và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516 190,5 µs`), giữ dư **`94,3–95,6%` biên CPU** (`11,36×` tĩnh / `8,77×` stream so với ngưỡng `500 µs`).

- **2. Chi tiết `5/5` pha LIVE HIL Trajectory Stream `v518` (`COM8`, `91,09 s` JSON / `91,39 s` pytest) và Hồ sơ bảo toàn `31.721` PVT `v502` (`COM5`):**
   Bảng 6.4 trình bày đầy đủ `5/5` pha stream quỹ đạo thực trên **`v518 COM8`** (`TX_CHUNK_BYTES = 32 B + 2,0 ms`, `STREAM_SEQ_LOCK = True`, **`3.259` khung PVT**, **`max_step_err = 0`** cả `5/5` pha, tổng `71,21 s` vs `32,59 s` kế hoạch, `WCET` live **`56–57 µs`**, trực quan hóa 4 đồ thị thực đo tại Hình 6.1b) song hành với hồ sơ đường truyền liên tục dài `354,0 s` (`31.721` khung `PVT_0x26`, `0` CRC) được bảo toàn từ phiên đo **`v502 COM5`** (Hình 6.1a):

**Bảng 6.4: Kết quả chi tiết `5/5` pha LIVE HIL Trajectory Stream `v518` (`COM8`, `3.259` khung PVT, `max_step_err = 0`) song hành hồ sơ bảo toàn `4` lượt `31.721` PVT `v502` (`COM5`)**

| Phiên HIL & Tệp quỹ đạo | Cấu hình (`LQR / VIB`) | Khung `PVT_0x26` (`Gửi / KH`) · Lỗi | Thời gian KH $\to$ thực tế | `WCET` live · `OOO/Rewind` | `max_step_err` (6 trục) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`v518 COM8` Pha 1:** `01_chu_A.xlsx` | `LQR=0` / `VIB=0` (`Bypass`) | `673 / 673` *(2.736 KH)* · `0` CRC | `6,73 s → 22,38 s` | **`7 µs`** · `287 / 257` | **`0` (PASS)** |
| **`v518 COM8` Pha 2:** `01_chu_A.xlsx` | `LQR=4` / `VIB=3` (`EI 5%`) | `673 / 673` *(2.736 KH)* · `0` CRC | `6,73 s → 12,99 s` | **`57 µs`** · `190 / 147` | **`0` (PASS)** |
| **`v518 COM8` Pha 3:** `01_chu_A.xlsx` | `LQR=4` / `VIB=4` (`2-Mode`) | `673 / 673` *(2.736 KH)* · `0` CRC | `6,73 s → 12,42 s` | **`57 µs`** · `166 / 134` | **`0` (PASS)** |
| **`v518 COM8` Pha 4:** `05_tu_TAM.xlsx` | `LQR=4` / `VIB=3` (`EI 5%`) | `859 / 859` *(6.093 KH)* · `0` CRC | `8,59 s → 17,71 s` | **`56 µs`** · `259 / 201` | **`0` (PASS)** |
| **`v518 COM8` Pha 5:** `15_cau_HOC...xlsx` | `LQR=4` / `VIB=3` (`EI 5%`) | `381 / 381` *(25.273 KH)* · `0` CRC | `3,81 s → 5,72 s` | **`56 µs`** · `76 / 54` | **`0` (PASS)** |
| **Tổng LIVE HIL `v518 COM8` (`8/8 PASS`)** | **`TX_CHUNK = 32 B + 2,0 ms`** | **`3.259 / 3.259` (`5/5` pha) · `0` CRC** | **`32,59 s → 71,21 s`** (`91,09 s` JSON / `91,39 s` pytest) | **`56–57 µs`** (`0x2A`: `60 µs`; DMA `23,8 µs`) | **`5/5` pha `= 0` xung** |
| *Bảo toàn `v502` Lượt 1:* `01_chu_A.xlsx` | `LQR=0` / `VIB=0` | `2.743 / 2.743` (`100%`) · `0/0/0` | `27,43 s → 27,42 s` | `8–8 µs` · `1000‰` | `[0, 0, 0, 0, 0, 0]` |
| *Bảo toàn `v502` Lượt 2:* `01_chu_A.xlsx` | `LQR=4` / `VIB=3 (EI 5%)` | `2.743 / 2.743` (`100%`) · `0/0/0` | `27,43 s → 30,81 s` | `89–128 µs` · `750–1000‰` | `[0, 0, 0, 0, 0, 0]` |
| *Bảo toàn `v502` Lượt 3:* `05_tu_TAM.xlsx` | `LQR=4` / `VIB=3 (EI 5%)` | `6.025 / 6.025` (`100%`) · `0/0/0` | `60,25 s → 66,91 s` | `105–128 µs` · `780–1000‰` | `[0, 0, 0, 0, 0, 0]` |
| *Bảo toàn `v502` Lượt 4:* `11_cau_TOI_YEU...` | `LQR=4` / `VIB=3 (EI 5%)` | **`20.210 / 20.210`** · `0/0/0` | `202,10 s → 223,11 s` | **`90–128 µs`** · `750–1000‰` | `[0, 0, 0, 0, 0, 0]` |
| **Tổng bảo toàn `v502 COM5` (`4` lượt)** | **Full `v502` + `EI 5%`** | **`31.721 / 31.721` · `0/0/0`** | **Tổng phiên `354,0 s`** | **Đỉnh `128 µs` · né `10` dải** | **`4/4` lượt `= 0` xung** |

Dữ liệu thực nghiệm Bảng 6.4 khẳng định đồng thời hai giá trị. Thứ nhất, trên **`v518 COM8` (`FLASHED_ON_STM32H723`)**, cơ chế `STREAM_SEQ_LOCK (0x2B)` kết hợp phân mảnh **`TX_CHUNK_BYTES = 32 B + 2,0 ms`** và `Go-Back-N` thu hồi tự động mọi gói lệch thứ tự (`ooo`/`rewind`) với **`0` lỗi CRC, `0` BadLen, `0` fatal NACK và `max_step_err = 0` trên đủ `5/5` pha (`3.259` khung PVT `0x26`, tổng `71,21 s` vs `32,59 s` kế hoạch; tổng phiên `8/8` HIL = `91,09 s` JSON / `91,39 s` pytest)**, kéo `WCET` live xuống **`56–57 µs`**, 6-trục `0x2A = 60 µs` và **`DMA1_Stream4 fill_max = 23,8 µs`** (trực quan hóa tại Hình 6.1b). Thứ hai, hồ sơ bảo toàn `v502 COM5` chứng minh `Campbell Speed Guard` giảm biên độ RMS lệnh góc K2/K5 **`−29,72%`** (`3,2647° → 2,2946°`) cùng độ bền liên tục `20.210` gói `PVT_0x26` (`223,11 s`, `step_closure = [0, 0, 0, 0, 0, 0]`).

![Hình 6.1a: Kết quả thực nghiệm HIL phần cứng thật STM32H723ZGT6 qua UART COM5 (mốc lịch sử v500 → v501 về Campbell Guard & Runaway Encoder; tổng hợp v513/v516/v518 tại Hình 6.1b & Hình 6.2d)](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig6_1_ket_qua_thuc_nghiem_hil_stm32_com5.png)

Kế thừa mốc đối chứng lịch sử `v500 → v501` về cơ chế bảo vệ Campbell Guard và xử lý mất đồng bộ encoder trên Hình 6.1a, Hình 6.1b trình bày đầy đủ bốn cụm dữ liệu thực nghiệm LIVE HIL mới nhất của bản chốt `v518` (`FLASHED_ON_STM32H723`, cổng `COM8`) gồm 5 pha streaming PVT `0x26`, WCET thực đo DWT và tải `DMA1_Stream4`, mô-men lệnh 6 trục theo phần trăm $T_R$ và phân bố độ trễ PING RTT.

![Hình 6.1b: Thực nghiệm LIVE HIL STM32H723 v518 (COM8, 8/8 PASS, 91,09 s): (a) 5 pha PVT 0x26 & Go-Back-N; (b) WCET DWT tĩnh/stream & DMA 23,8 µs; (c) Mô-men lệnh 6 trục (% $T_R$); (d) PING RTT & PL d](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig6_1b_live_hil_com8_5pha.png)

Trên Hình 6.1b (`UART COM8 @ 460.800 bps`, `v518` `FLASHED_ON_STM32H723`, tổng thời lượng `91,09 s` JSON / `91,39 s` pytest), tiểu hình **(a)** minh họa `5` pha streaming PVT `0x26` (`3.259` khung, `71,21 s` thực, `max_step_err = 0`) cùng cơ chế phục hồi Go-Back-N ARQ, còn **(b)** hiển thị WCET DWT trên `9` chế độ tĩnh (`≤ 45,0 µs`), `0x2A` (`60 µs`), `5` pha streaming (`56–57 µs`) và `DMA1_Stream4 fill_max = 23,8 µs`. Hai tiểu hình dưới gồm **(c)** mô-men lệnh thực đo `6` trục theo `%` $T_R$ và **(d)** phân bố độ trễ PING RTT (`p50 = 19,92 ms`, `p95/max = 21,42 ms`) kèm xác nhận trình tự đóng an toàn PL d.

---

## 6.4. Benchmark & Quét tối ưu `380` lượt độc nhất trên Bộ 20 câu thư pháp 6D (`300` danh định + `80` bền vững `±15%`)

Chiến dịch đánh giá song song quy mô lớn (`benchmark_optimize_20_phrases.py` $\to$ `optimization_20_phrases_results.json`, chạy trên `8` worker trong `172,35 s`, đồng bộ DH hiệu chuẩn `134/373/258 mm` và PA7 `12,252 / 14,539 / 25,790 / 16,600 Hz`, `Q = 4,5`) thực hiện **`300` lượt danh định độc nhất + `80` lượt bền vững = `380` lượt mô phỏng vòng kín `1 kHz` độc nhất**. Trong đó, **`340` lượt đánh giá danh định** gồm `300` lượt độc nhất cộng `40` lượt tái sử dụng tại giao điểm `EI 5%`/`2-Mode` (`g = 1,0`) giữa bảng `5` cấu hình × `20` câu và lưới `12` điểm `gain_scale {0,6..1,2} × {ZVD, EI 5%, 2-Mode}`; kết hợp **`80` lượt kiểm chứng bền vững chéo `±15%` độ cứng × `±15%` tải** trên `4` câu khó nhất (`17..20`). Toàn bộ kết quả trình bày tại Bảng 6.5, Bảng 6.6, Bảng 6.7 và Hình 6.2.

**Bảng 6.5: Đối chiếu định lượng 5 cấu hình điều khiển trên toàn bộ 20 quỹ đạo thư pháp 6D (`optimization_20_phrases_results.json`)**

| TT & Quỹ đạo thư pháp | PD / LQR tuyến tính RMSE (mm) | Deep Enc / + EI 5% RMSE (mm) | Deep + 2-Mode PA7 RMSE (mm) | Peak Vib (mm) / $\tau_{\text{J3,max}}$ (N·m) | Giảm vs PD (%) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| 01. **A** (`27,43 s`) | 30,3947 / 2,0339 | 0,3023 / 0,2588 | **0,2557** | 0,3356 / 16,38 | **−99,16%** |
| 02. **Đ** (`26,37 s`) | 31,6317 / 1,8996 | 0,2321 / 0,2237 | **0,2272** | 0,2692 / 17,20 | **−99,28%** |
| 03. **Ư** (`27,39 s`) | 32,5300 / 0,9833 | 0,2429 / 0,2182 | **0,2127** | 0,2941 / 15,53 | **−99,35%** |
| 04. **X** (`32,70 s`) | 29,0890 / 2,4635 | 0,4112 / 0,3045 | **0,3006** | 0,4476 / 17,55 | **−98,97%** |
| 05. **TÂM** (`60,25 s`) | 29,4521 / 1,7646 | 0,3401 / 0,2552 | **0,2415** | 0,3406 / 16,86 | **−99,18%** |
| 06. **ĐỨC** (`72,60 s`) | 29,8274 / 1,9703 | 0,2873 / 0,1964 | **0,1962** | 0,1877 / 20,82 | **−99,34%** |
| 07. **PHÚC** (`73,88 s`) | 27,3583 / 1,8840 | 0,3131 / 0,2545 | **0,2612** | 0,3126 / 16,61 | **−99,05%** |
| 08. **NHẪN** (`83,79 s`) | 28,1110 / 2,1183 | 0,3010 / 0,2765 | **0,2706** | 0,2330 / 17,76 | **−99,04%** |
| 09. **VIỆT NAM** (`116,12 s`) | 28,9058 / 2,7111 | 0,3088 / 0,2889 | **0,2839** | 0,4126 / 14,86 | **−99,02%** |
| 10. **BÁCH KHOA** (`138,87 s`) | 28,1235 / 2,2420 | 0,2985 / 0,2649 | **0,2654** | 0,2792 / 16,30 | **−99,06%** |
| 11. **TÔI YÊU VIỆT NAM** (`202,10 s`) | 28,5619 / 3,1062 | 0,4330 / 0,3113 | **0,3027** | 0,3161 / 17,47 | **−98,94%** |
| 12. **UỐNG NƯỚC NHỚ NGUỒN** (`287,96 s`) | 28,6885 / 2,2311 | 0,4346 / 0,3260 | **0,3146** | 0,3114 / 17,71 | **−98,90%** |
| 13. **TRÍ TUỆ** (`100,86 s`) | 29,5381 / 2,3063 | 0,5233 / 0,2688 | **0,2417** | 0,3000 / 22,10 | **−99,18%** |
| 14. **ĐÀ NẴNG** (`137,33 s`) | 31,8636 / 2,3907 | 0,3001 / 0,2592 | **0,2601** | 0,2688 / 20,54 | **−99,18%** |
| 15. **HỌC HỌC NỮA HỌC MÃI** (`252,73 s`) | 29,6961 / 2,2486 | 0,3067 / 0,2664 | **0,2718** | 0,3080 / 15,80 | **−99,08%** |
| 16. **ĐOÀN KẾT THÀNH CÔNG** (`277,88 s`) | 28,3535 / 2,2995 | 0,3728 / 0,2747 | **0,2658** | 0,3219 / 39,65 | **−99,06%** |
| 17. **TIẾNG VIỆT NGÀN NĂM** (`258,86 s`) *(V3)* | 29,9608 / 2,8424 | 0,4343 / 0,3341 | **0,3082** | 0,3136 / 20,22 | **−98,97%** |
| 18. **RỒNG BAY PHƯỢNG MÚA** (`295,63 s`) *(V3)* | 26,4113 / 2,6689 | 0,3146 / 0,2578 | **0,2497** | 0,3125 / 27,90 | **−99,05%** |
| 19. **NHẤT TỰ VI SƯ BÁN TỰ VI SƯ** (`317,04 s`) *(V3)* | 26,5086 / 1,7828 | 0,2704 / 0,2219 | **0,2204** | 0,2710 / 24,50 | **−99,17%** |
| 20. **KHÔNG CÓ GÌ QUÝ HƠN ĐỘC LẬP TỰ DO** (`430,67 s`) *(V3)* | 27,4393 / 2,2347 | 0,3061 / 0,2668 | **0,2724** | 0,2796 / 18,13 | **−99,01%** |
| **Trung bình / Đỉnh 20 câu** | **29,1223** (`32,53`) / **2,2091** (`3,11`) | **0,3367** (`J3 54,0`) / **0,2664** (`Vib 0,335; J3 46,98`) | **0,2611** (max **0,3146**) | **0,3058** (`−48,7%`) / **Max 39,65 < 54,0** | **−99,10% (`111,5×`)** |

Phân tích Bảng 6.5 khẳng định độ ổn định và tính nhất quán trên đủ $20/20$ câu thư pháp (kể cả câu cực dài `430,67 s` có `48` nhấc bút):
- **`Deep-LQR Enc` (không shaper):** Giảm RMSE từ `29,1223 → 0,3367 mm` (`−98,84%`), nhưng có mẫu `13` (`0,5233 mm > 0,50 mm`), Peak Vib TB còn `0,5961 mm` và đỉnh tải J3 chạm trần **`54,00 N·m`** trên mẫu `18` (`RỒNG BAY PHƯỢNG MÚA`).
- **`Deep-LQR + EI 5%`:** Hạ RMSE xuống **`0,2664 mm`** (`−99,09%` vs PD / `−20,9%` vs Deep), giảm Peak Vib xuống **`0,3350 mm`** (`−43,8%` vs Deep) và kéo đỉnh tải J3 xuống **`46,98 N·m < 54,0 N·m`**.
- **`Deep-LQR + 2-Mode PA7`:** Đạt hiệu năng vượt trội nhất với RMSE TB **`0,2611 mm`** (**`−99,10%`** / `111,5×` vs PD, `−22,5%` vs Deep, `100%` câu $\le 0{,}3146\text{ mm}$), giảm gần một nửa đỉnh rung xuống **`0,3058 mm`** (**`−48,7%`** vs Deep; trên nhóm trung bình giảm `−59,1%` và nhóm cực dài giảm `−56,7%`), đồng thời hạ đỉnh tải J3 xuống chỉ **`39,65 N·m`** (an toàn `26,6%` dưới ngưỡng $T_R = 54{,}0\text{ N·m}$).

**Bảng 6.6: Bảng xếp hạng quét lưới tối ưu `240` lượt (`gain_scale {0,6..1,2} × {ZVD, EI 5%, 2-Mode}`) trên 20 câu thư pháp**

| Hạng & Tổ hợp (`gain × Shaper`) | RMSE TB / Max (mm) | Peak Vib (mm) / $\tau_{\text{J3,max}}$ (N·m) | Trễ (ms) | Điểm (`score` ↓) | Đánh giá ứng dụng |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **#1.** **`g = 1,2 + 2-Mode PA7`** *(Global Optimal)* | **0,2570** / **0,3066** | **0,2953** / **39,55** | 150,5 | **0,14** | **Tối ưu toàn cục** (`precision_2mode`): RMSE & rung thấp nhất, tải J3 nhẹ nhất. |
| **#2.** `g = 1,0 + 2-Mode PA7` | 0,2611 / 0,3146 | 0,3058 / 39,65 | 150,5 | 0,24 | Rất êm, biên dự trữ độ lợi an toàn cao (`g = 1,0`). |
| **#3.** **`g = 1,2 + EI 5%`** *(Low-Latency Optimal)* | **0,2645** / **0,3293** | 0,3307 / 47,68 | **81,7** | **0,30** | **Tối ưu độ trễ thấp**: trễ ngắn gần $2\times$ so với `2-Mode`, RMSE `0,2645 mm`. |
| **#4.** `g = 0,8 + 2-Mode PA7` | 0,2661 / 0,3229 | 0,3114 / 39,73 | 150,5 | 0,33 | Độ cứng vòng kín mềm, giữ tải J3 dưới `40 N·m`. |
| **#5.** **`g = 1,0 + EI 5%`** *(Mặc định boot `v504`)* | **0,2664** / **0,3341** | **0,3350** / **46,98** | **81,7** | **0,34** | **Cân bằng thực chiến mặc định** (`balanced_ei5`): bền vững rộng, trễ `81,7 ms`. |
| **#6.** `g = 0,8 + EI 5%` *(Preset `safe_low_speed`)* | 0,2708 / 0,3316 | 0,3389 / 46,08 | 81,7 | 0,41 | Đáp ứng mềm, an toàn khi mới chạy rà cơ khí. |
| **#7.** `g = 0,6 + 2-Mode PA7` | 0,2751 / 0,3330 | 0,3117 / 40,05 | 150,5 | 0,45 | Bảo thủ nhất cho `2-Mode`, giữ đỉnh J3 quanh `40 N·m`. |
| **#8.** `g = 0,6 + EI 5%` | 0,2811 / 0,3404 | 0,3538 / 46,03 | 81,7 | 0,61 | Độ lợi thấp nhất cho `EI 5%`. |
| **#9–#12.** `ZVD Mode 1` (`g = 1,2 / 1,0 / 0,8 / 0,6`) | 0,2705–0,2902 / 0,3619–0,4588 | 0,3552–0,3825 / **54,00** *(chạm trần)* | 81,7 | 0,62–1,00 | Chạm trần kẹp tải J3 `54 N·m` trên mẫu khó, kém hơn `EI 5%` & `2-Mode`. |

Để chứng minh khả năng vận hành bền vững khi hộp số bị mòn/nóng (giảm độ cứng) hoặc khi thay đổi ngòi bút/tải trọng, **`80` lượt thử nghiệm bền vững chéo** quét tổ hợp **$\pm 15\%$ độ cứng hộp số $k \times \pm 15\%$ tải trọng/quán tính $m$** (làm tần số riêng thực dịch mạnh trong khoảng **`−14,0% .. +16,3%`**) trên đúng **`4` câu khó nhất (`17..20`)** được tổng hợp tại Bảng 6.7 và Hình 6.2c.

**Bảng 6.7: Kết quả kiểm chứng bền vững chéo `±15%` độ cứng hộp số × `±15%` tải/quán tính (`80` lượt trên 4 câu khó nhất `17..20`)**

| Bộ điều khiển (`80` lượt: câu `17..20` × `4` góc `±15%`) | RMSE danh định (mm) | RMSE `±15%`: TB / Max (mm) | Peak Vib TB `±15%` (mm) | Đỉnh tải J3 Max (N·m) | Ổn định & `< 54 N·m` |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **PD gốc** | 27,5800 | 27,5614 / 34,3156 | 7,3610 | 18,49 | 100% (sai số quá lớn) |
| **LQR tuyến tính** | 2,3822 | 2,4087 / 2,8985 | 1,1229 | 25,23 | 100% (sai số `> 2,4 mm`) |
| **Deep-LQR V6 (không shaper)** | 0,3313 | 0,3518 / 0,5244 *(> 0,50)* | 0,6076 *(worst 0,973)* | 54,00 *(chạm trần)* | 100% (rung & tải cao) |
| **Deep-LQR + EI 5%** | **0,2702** | **0,2931** / **0,3792** | **0,3486** | **36,70** | **`100%` đạt & `< 54 N·m`** |
| **Deep-LQR + 2-Mode PA7** *(Xuất sắc nhất)* | **0,2627** | **0,2850** / **0,3634** | **0,3075** *(nửa Deep)* | **29,71** *(nhẹ nhất)* | **`100%` đạt & `< 54 N·m`** |

Trong mọi góc cực trị nhiễu động (`Soft+Heavy −14,0%`, `Stiff+Light +16,3%`, `Soft+Light`, `Stiff+Heavy`), **`Deep-LQR + 2-Mode PA7`** giữ vững RMSE trung bình `0,2627 → 0,2850 mm` (trường hợp xấu nhất chỉ `0,3634 mm < 0,50 mm`), cắt đôi đỉnh rung so với Deep-LQR V6 (`0,6076 → 0,3075 mm`) và hạ đỉnh tải J3 từ mức chạm trần `54,00 N·m` xuống chỉ **`29,71 N·m`** (`55,0% T_R`), đạt **`100%` ổn định và an toàn mô-men**.

### 6.4.1. Đánh giá chuẩn công nghiệp ISO 9283 trên đủ `20/20` câu thư pháp: `v504 (0x07)` vs `0x17 (+Comp)` vs `Full Hybrid (0x77)` (chốt kiến trúc từ `v509`, duy trì tới `v518`)

Bổ sung mô hình võng trọng trường $K_j^{-1}g_6(q)$, ma sát LuGre/Stribeck, lượng tử hóa Encoder `4000 CPR` và bộ 6 hằng số chốt **`v509–v518`** (Parity **`0,00210 N·m`** C ↔ Python) vào động cơ mô phỏng `1 kHz` (`benchmark_optimize_20_phrases.py` $\to$ khóa **`v505_iso9283_20_phrases`** trong `optimization_20_phrases_results.json` [16, 18], `shaper = 4 [2-Mode]`, `gain = 1,2`), chiến dịch đánh giá **ISO 9283** trên đủ **`20/20` câu thư pháp 6D** (cùng Ablation `0x17` và bài chịu nhiễu Encoder **`σ = 1,5 cnt`** trên `5` câu × `3` seeds) được tổng hợp tại Bảng 6.8 và Hình 6.2.

**Bảng 6.8: Tổng hợp đánh giá chuẩn ISO 9283 trên đủ `20/20` câu thư pháp 6D có võng trọng trường vật lý và nhiễu `σ = 1,5 cnt` (`Full Hybrid 0x77` chốt từ `v509`, duy trì tới `v518`)**

| Cấu hình (`20/20` câu, `1 kHz`, võng $K_j^{-1}g_6$ + LuGre) | `RMSE` TB / Max (mm) | `AT` / `CO`: TB / Max (mm) | $\delta_Z$ RMS / Max (mm) | `PeakVib` TB / Max (mm) | Đỉnh J3 & Biên tải 6 trục (`≤ T_R`) |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **1. `PD gốc`** | `30,4457` / `33,9285` | AT: `33,1444 / 36,0551`<br>CO: `32,7795 / 35,7667` | RMS: `22,1879 / 26,1105` | `7,5359` / `8,6120` | J3: `19,76 N·m` (`36,59%`)<br>Đạt (`J6 = 100%`) |
| **2. `LQR tuyến tính`** | `2,3213` / `2,8586` | AT: `3,5713 / 4,4725`<br>CO: `3,3084 / 4,3757` | RMS: `1,0703 / 1,2321` | `0,8770` / `1,8743` | J3: `54,00 N·m` (`100,0%`)<br>Chạm trần `J1/J3` |
| **3. `Deep-LQR V6`** | `1,5328` / `1,6234` | AT: `1,7893 / 2,0787`<br>CO: `1,7040 / 1,9586` | RMS: `1,0667 / 1,1762` | `0,4596` / `1,2189` | J3: `54,00 N·m` (`100,0%`)<br>Chạm trần `J1/J2/J3` |
| **4. `v504 PA7 (0x07)`** | `1,3666` / `1,4518` | AT: `1,6108 / 1,8232`<br>CO: `1,5592 / 1,8232` | RMS: `0,8799 / 0,9865`<br>Max: `1,0258 / 1,1217` | `0,3374` / `0,4223` | J3: `32,91 N·m` (`60,93% T_R`)<br>Đạt `6/6` (**`max J1 ≤ 81,7% T_R`**) |
| **5. `0x17 (+Comp)`** *(Ablation)* | `0,2185` / `0,2663` | AT: `0,6227 / 0,8021`<br>CO: `0,4834 / 0,8011` | RMS: `0,0583 / 0,0760`<br>Max: `0,1296 / 0,1996` | `0,3384` / `0,4229` | J3: `33,23 N·m` (`61,54% T_R`)<br>Thua `0x77` đủ `6/6` chỉ số |
| **6. `Full Hybrid (0x77)` (chốt kiến trúc từ `v509`, duy trì tới `v518`)** *(CHỐT)* | **`0,2177`** / **`0,2665`** | AT: **`0,6094 / 0,7972`**<br>CO: **`0,4811 / 0,7972`** | RMS: **`0,0580 / 0,0761`**<br>Max: **`0,1247 / 0,2047`** | **`0,3351` / `0,4116`** | J3: **`33,02 N·m` (`61,15% T_R`)** *(TB `18,50 = 34,25%`)*<br>**`max J1 ≤ 80,6% T_R` · `20/20 TR_safe = True`** |
| **Đối chiếu `0x77` vs `v504` (`0x17`, `PD`)** | **`−84,07%`** (`6,28×` / `139,85×` PD) | AT: **`−62,17%`**<br>CO: **`−69,14%`** | RMS: **`−93,41%`**<br>Max: **`−87,85%`** | **`−0,68%` TB / `−2,53%` Max**<br>*(thắng `6/6` vs `0x17`!)* | `J1..J6`: `[18,144; 40,402; 33,021; 3,078; 2,339; 0,041] N·m` |
| **Nhiễu `σ = 1,5 cnt`** *(5 câu × 3 seeds)* | `0x17: 0,2292` $\to$<br>**`0x77: 0,2216`** | `0x77` thắng `0x17`:<br>AT `−4,45%` · CO `−2,49%` | `0x77` giữ vững<br>khử võng `δ_Z` | `0x17: 0,3275` $\to$<br>**`0x77: 0,3242`** | **`0x77` thắng `0x17` đủ `6/6` chỉ số dưới nhiễu thực** (`J3 33,16 < 33,47 N·m`) |

Bảng 6.8 và Hình 6.2a–c cho thấy hai kết quả cốt lõi của cấu hình **`Full Hybrid (0x77)` (chốt kiến trúc từ `v509`, duy trì tới `v518`)**:
- **Thắng trọn `6/6` chỉ số cả trong điều kiện sạch lẫn nhiễu `σ = 1,5 cnt`:** Trên đủ `20/20` câu, **`Full Hybrid (0x77)`** cắt mạnh độ võng tĩnh lẫn sai số bám (`RMSE −84,07% / 6,28×`, `AT −62,17%`, `CO −69,14%`, `δ_Z_rms −93,41%`, `PeakVib −0,68%` Mean / `−2,53%` Max so với `v504`), đồng thời vượt qua Ablation `0x17` trên cả `6/6` tiêu chí ở cả chế độ sạch và nhiễu thực `σ = 1,5 cnt` (`20/20 TR_safe = True`, `Max J3 = 33,02 N·m`, `max J1 ≤ 80,6% T_R`).
- **Hiệu quả khắc phục dứt điểm hai lỗi quá độ từ `v507` sang `v509` và chốt `16/16` PeakVib bằng `J1-D` (`v515–v518`):** Tiền khởi tạo `pre-seed = 1,0` cho compliance + `tau_prev = G(q_init)` xóa gai khởi động lạnh tại `k = 0..66 ms`, còn tách nhánh nhớt `b_v·v` ngoài LPF `α_lpf = 0,52` đối xứng `1:1` giữa FF và DOB `v508_tau_fric_dob_state` kéo `PeakVib` giảm một nửa từ `0,6788` xuống `0,3351 mm`. Tiếp nối ở bản **`v515–v518`**, hiệu chỉnh biên **`J1-D`** (`LQR_V512_J1_BL_GAIN = 0,80`, `LQR_V514_J1_LUGRE_VEPS_SCALE = 1,60` đồng bộ C↔H↔Py) đóng trọn **`16/16` ô *strict per-case PeakVib* PASS (`0 xfailed`)**.

![Hình 6.2: (a) 20/20 câu 6D (v504 vs 0x77); (b) ISO 9283 (RMSE/AT/CO/$\delta_Z$); (c) Biên tải 6 trục (% $T_R$) & bền vững ±15%; (d) Tiến hóa WCET silicon & tổng kết nghiệm thu v518](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig6_2_toi_uu_20_cau_iso9283_v504_vs_v505.png)

Chi tiết bốn tiểu hình của Hình 6.2 gồm: **(a)** đối chiếu `20/20` câu thư pháp 6D (`ko_encoder` / `v504` vs `Full Hybrid 0x77`); **(b)** chỉ số ISO 9283 (`RMSE/AT/CO/`$\delta_Z$); và **(c)** biên tải `6` trục (`%` $T_R$) kèm độ bền vững `±15%`. Tiểu hình **(d)** biểu diễn tiến hóa WCET đo silicon `v501 (260 µs) → v513 (72,0 µs) → v514 (62,0/59,0 µs) → v516 (56,0 µs / 106–108 µs) → v518 (44,0/45,0 µs tĩnh, 60 µs 0x2A, 56–57 µs stream, DMA 23,8 µs)` cùng tổng kết nghiệm thu **`v518`** (`70/70` SIL+UBSan, `144/144 PASS`, `8/8` LIVE HIL `COM8`, `TOPP-RA V5b MeanT = 298,98 s`, `34/34` chữ mẫu).

### 6.4.2. Đối chiếu định lượng Trước/Sau `ko_encoder (v461)` vs `lqr_ko_ecoder (v460)` vs `lqr_enocder (v518)`

Để làm rõ toàn bộ bước nhảy vọt kỹ thuật từ phiên bản vòng hở gốc sang hệ thống tích hợp hoàn chỉnh, đợt đo đạc độc lập trên mã nguồn thật, tệp `.map/.bin` và bộ tích phân vật lý 2-khối lượng chung (`python -B` in-RAM, `0` cache rác) đã đối chiếu trực diện cả ba nhánh: **`ko_encoder` (`v461`)**, **`lqr_ko_ecoder` (`v460`)** và **`lqr_enocder` (`v518`)** (Bảng 6.9, Bảng 6.10 và Bảng 6.11).

Cả ba phiên bản dùng chung phần cứng $6$ bộ đếm encoder (`TIM1/2/3/4/23/24`) và `TIM8 + DMA1` phát xung trên `GPIOA–GPIOE`. Bước đột phá của `lqr_enocder (v518)` nằm ở kiến trúc khép kín `6` vòng điều khiển `1 kHz` kết hợp chuẩn an toàn PL d (`PC0` bất khả bỏ qua, `PB14` `35/50/70 ms` + `GPIOB->IDR`, NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack, `0 BSy|BRy` & `0` DIR setup violation trên `60.000` khe xung DMA, `catchup_held_ticks[6]`, chốt bit `0x80` trong `STATUS`) và giao diện **`HMI v2.0`** tối giản (Bảng 6.9).

**Bảng 6.9: Đối chiếu trực diện kiến trúc, bộ nhớ `.map/.bin`, giao thức, an toàn PL d & hiệu năng HMI giữa `ko_encoder (v461)`, `lqr_ko_ecoder (v460)` và `lqr_enocder (v518)`**

| Hạng mục đối chiếu | **`ko_encoder` (`v461`)** *(Vòng hở gốc)* | **`lqr_ko_ecoder` (`v460`)** *(No-Enc trung gian)* | **`lqr_enocder` (`v518`)** *(Tích hợp đầy đủ)* |
| :--- | :--- | :--- | :--- |
| **Kiến trúc điều khiển & Quy mô C/H** | `0` vòng kín LQR (vòng hở STEP/DIR, 6 encoder chỉ giám sát); `10` tệp · `7.166` LOC | Feedforward Deep-LQR V6 No-Enc (`0x0F`, không encoder/DOB/Shaper); `12` tệp · `9.030` LOC | **6 vòng kín `1 kHz`** (`4-Row SMLAD` Deep-LQR + DOB + Parallel EKF + LuGre + `Mode 1U` + `J1-D` + Comp + 2-Mode Shaper + 5-Notch + Goertzel + tối ưu DMA `23,8 µs`); **`13` tệp · `11.807+` LOC** |
| **Dung lượng `ENCODER.bin` & SHA256** | `62.496 B` (`61,03 KB` · `5,96%` Flash) · `F0D4AF5B…D7AB1F0A` | `130.144 B` (`127,09 KB` · `12,41%` Flash) · `383F04DA…83982CA2` | **`160.416 B`** (`156,66 KB` · **`15,30%`** Flash) · **`1FF9BB5E...375CDA74`** (`0E/0W` `-Werror`, `nap_code_lqr_v518.bat` `mode=UR`) |
| **Bộ nhớ `ITCM` / `DTCM` / `RAM_D1` / `SRAM2`** | ITCM `33.056 B` (`51,24%`); DTCM `23.816 B` (`18,17%` / `31,06%` tổng); D1 `660 B`; SRAM2 `14.656 B` | ITCM `41.184 B` (`63,84%`); DTCM `75.848 B` (`57,87%` / `70,76%` tổng); D1 `1.020 B`; SRAM2 `14.656 B` | **ITCM `30.240 B` (`46,88% ≤ 47,0%`, `ITCM_RODATA_REFS = 0`)**; **DTCM tĩnh `78.064 B` (`59,56%` / `72,45%` tổng `94.960 B`, dư `15.632 B` tới MPU R6)**; **D1 `4.820 B` (`1,47%`)**; **SRAM1 `5.184 B` (`31,64%`)**; **SRAM2 `10.304 B` (`62,89%`)** |
| **Giao thức UART (`CRC16 0x29B1`)** | `28` lệnh (nền + PVT + `0x2B` + Disconnect; **`0` lệnh LQR/Vib**) | `28` lệnh (nền + PVT + `0x2B` + LQR `0x30/31/B1`; thiếu Disconnect & Vib) | **`41` lệnh** (đủ 28 nền + **`0x14 ESTOP_BYPASS`** + `0x2B` + Disconnect + LQR **`0x30/31/B1`** + Vib **`0x32/33/B3`** + Dynamic PPR **`0x34/35/B5`** + Opt-in Soft Limits **`0x36/37/B7`**) |
| **An toàn `EXTI0 PC0` & Phanh `PB14`** | `bypass_alarm` che được cả `PC0`; `PB14` chỉ `25 ms` đọc `ODR`, chưa Preload/Dwell | `bypass_alarm` vẫn che được `PC0`; `PB14` `25 ms` đọc `ODR` | **PL d cứng hóa:** NVIC `5` bậc, `IWDG 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack, vá `0 BSy/BRy` & `0` DIR setup (`60.000` slot), `PC0` bất khả bỏ qua; `PB14` **`35 / 50 / 70 ms`** (`SIL-24`) + **`GPIOB->IDR`** + `catchup_held_ticks[6]` + chốt bit `0x80` trong `STATUS` + kẹp $T_R$ (`54/30 N·m`) |
| **Kiểm thử tự động & Xác thực silicon** | `0` bài pytest · `0` SIL · `0` HIL | `0` bài pytest · `0` SIL · `0` HIL | **Pytest: `144/144 PASS` (`35` protocol, `52` GUI, `49` LQR/Vib, `8/8` live HIL `COM8` `91,39 s`, `0 failed, 0 skipped, 0 xfailed`) + `70/70` C99 SIL + Strict C99 + Clang UBSan + `v518` (`FLASHED_ON_STM32H723`, `44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream, `DMA 23,8 µs`)** |
| **Quy mô `HMI v2.0`, `TOPP-RA V5b` & `importtime`** | `11` tệp · `35.019` LOC (`protocol 0,87`, `traj 5,57`, `realtime_gon 191,19 ms`) | `14` tệp · `50.717` LOC (`realtime.py` nguyên khối `23.706L`; `traj 115,80 ms`) | **`18` tệp · `24.990` LOC** (`−21.365 / −46,1%`; `0` Check/Radio/MenuChk `13` cửa sổ, `144 DPI @ 1280×720 0 px`, `TOPP-RA V5b MeanT = 298,98 s`); `protocol` **`2,76 ms`** (`1.333` dòng), `trajectory` **`94,63 ms`**, `realtime_gon` **`48,04 ms`**, `views` **`7,49 ms`** (`12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`) |

Trên cùng bộ tích phân vật lý 2-khối lượng 6-DOF đầy đủ độ cứng hộp số $K_s$, phi tuyến tăng cứng J3, khe hở `Backlash`, ma sát `LuGre/Stribeck` và độ võng trọng lực $K_j^{-1}\tau_g$ (`1 kHz`, `2 substep/ms`, cửa sổ viết tích cực `4,0 s`, ổn định tĩnh `250 ms`), phép so sánh công bằng được chạy trên `4` quỹ đạo đại diện của `4` nhóm độ dài. Hai kịch bản đối chứng gồm **Điều kiện A** (chuẩn không nhiễu ngoài, Bảng 6.10) và **Điều kiện B** (bơm thêm **`+12%` tải trọng chưa mô hình hóa** cùng **mô-men cản cọ viết/ma sát giấy `1,5–3,0 Hz`** trực tiếp lên phía khâu, Bảng 6.11).

**Bảng 6.10: So sánh mô phỏng vòng kín công bằng — Điều kiện A (2-mass + Backlash + LuGre + Trọng lực, không nhiễu ngoài)**

| Quỹ đạo đại diện (Nhóm) | Kiến trúc | `RMSE_3D` / `Max_3D` (mm) | `dZ_RMS` / `PeakVib` (µm) | `Max τ_J3` (N·m / % $T_R$) | Cải thiện `0x77` vs `ko_encoder` |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `04_chu_X` (*Nhóm 1 — Ngắn*) | `ko_encoder` → **`v518`** | `1,3297 / 2,1664`<br>→ **`0,1618 / 0,3295`** | `876,12 / 1.002,67`<br>→ **`69,74 / 171,48`** | `39,82 (73,8%)`<br>→ **`18,08 (33,5%)`** | RMSE **−87,83%** · Max **−84,79%**<br>dZ **−92,04%** · Vib **−82,90%** |
| `06_tu_DUC` (*Nhóm 2 — TB*) | `ko_encoder` → **`v518`** | `1,7201 / 4,1612`<br>→ **`0,2244 / 0,8443`** | `978,42 / 2.453,71`<br>→ **`50,07 / 285,24`** | `72,90 (135,0%)` *(vượt $T_R$!)*<br>→ **`24,97 (46,2%)`** | RMSE **−86,95%** · Max **−79,71%**<br>dZ **−94,88%** · Vib **−88,38%** |
| `11_cau_TOI_YEU_VIET_NAM` (*Nhóm 3 — Dài*) | `ko_encoder` → **`v518`** | `1,6866 / 4,3615`<br>→ **`0,2352 / 0,7067`** | `1.071,15 / 3.112,50`<br>→ **`50,01 / 310,60`** | `34,55 (64,0%)`<br>→ **`22,76 (42,1%)`** | RMSE **−86,05%** · Max **−83,80%**<br>dZ **−95,33%** · Vib **−90,02%** |
| `20_cau_KHONG_CO_GI...` (*Nhóm 4 — Rất dài*) | `ko_encoder` → **`v518`** | `1,3453 / 1,5381`<br>→ **`0,2163 / 0,5764`** | `911,85 / 349,02`<br>→ **`68,31 / 353,71`** | `49,80 (92,2%)`<br>→ **`17,99 (33,3%)`** | RMSE **−83,92%** · Max **−62,53%**<br>dZ **−92,51%** · Vib `+1,34%` *(đổi lấy −92,5% dZ)* |
| **TB 4 QUỸ ĐẠO (ĐK A)** | `ko_encoder` *(Vòng hở)* | `1,5204 / 3,0568` | `959,38 / 1.729,47` | `72,90 (135,0%)` *(vượt $T_R$!)* | *Cơ sở vòng hở (đỉnh J3 vượt $T_R$)* |
| **TB 4 QUỸ ĐẠO (ĐK A)** | `lqr_ko_ecoder` *(No-Enc)* | `1,4486 / 1,9429` | `919,86 / 652,24` | `72,90 (135,0%)` *(vượt $T_R$!)* | RMSE `−4,72%` · Vib `−62,29%` |
| **TB 4 QUỸ ĐẠO (ĐK A)** | `PD` / `v504 PA7 (0x07)` | `29,9287` / `1,3521` | `20.944` / `846,17` (`dZ`) | `19,42` / `24,61 (45,6%)` | `0x77` thắng PD `142,9×`, giảm thêm **−84,51%** vs `v504` |
| **TB 4 QUỸ ĐẠO (ĐK A)** | **`lqr_enocder v518 (0x77)`** | **`0,2094 / 0,6142`** | **`59,53 / 280,26`** | **`24,97 (46,2%)`** | **RMSE −86,23% (`7,26×`) · Max −79,91% · dZ −93,79% (`16,12×`) · Vib −83,80%** |

**Bảng 6.11: So sánh mô phỏng vòng kín công bằng — Điều kiện B (`+12%` tải trọng + mô-men cản cọ viết `1,5–3,0 Hz`)**

| Quỹ đạo đại diện (Nhóm) | Kiến trúc | `RMSE_3D` / `Max_3D` (mm) | `dZ_RMS` / `PeakVib` (µm) | `Max τ_J3` (N·m / % $T_R$) | Cải thiện `0x77` vs `ko_encoder` |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `04_chu_X` (*Nhóm 1 — Ngắn*) | `ko_encoder` → **`v518`** | `1,6201 / 2,4738`<br>→ **`0,3283 / 0,5871`** | `1.090,01 / 1.005,93`<br>→ **`144,12 / 357,26`** | `42,30 (78,3%)`<br>→ **`21,27 (39,4%)`** | RMSE **−79,74%** · Max **−76,27%**<br>dZ **−86,78%** · Vib **−64,48%** |
| `06_tu_DUC` (*Nhóm 2 — TB*) | `ko_encoder` → **`v518`** | `1,9494 / 4,4155`<br>→ **`0,3413 / 1,0900`** | `1.163,08 / 2.451,85`<br>→ **`119,61 / 328,10`** | `72,90 (135,0%)` *(vượt $T_R$!)*<br>→ **`27,38 (50,7%)`** | RMSE **−82,49%** · Max **−75,31%**<br>dZ **−89,72%** · Vib **−86,62%** |
| `11_cau_TOI_YEU_VIET_NAM` (*Nhóm 3 — Dài*) | `ko_encoder` → **`v518`** | `1,9500 / 4,6459`<br>→ **`0,3890 / 0,9936`** | `1.276,40 / 3.234,25`<br>→ **`161,59 / 448,63`** | `36,90 (68,3%)`<br>→ **`25,25 (46,8%)`** | RMSE **−80,05%** · Max **−78,61%**<br>dZ **−87,34%** · Vib **−86,13%** |
| `20_cau_KHONG_CO_GI...` (*Nhóm 4 — Rất dài*) | `ko_encoder` → **`v518`** | `1,6476 / 1,8946`<br>→ **`0,3493 / 0,7890`** | `1.136,79 / 368,33`<br>→ **`143,82 / 458,40`** | `53,20 (98,5%)`<br>→ **`21,71 (40,2%)`** | RMSE **−78,80%** · Max **−58,36%**<br>dZ **−87,35%** · Vib `+24,45%` *(tải ngoài cọ)* |
| **TB 4 QUỸ ĐẠO (ĐK B)** | `ko_encoder` *(Vòng hở)* | `1,7918 / 3,3575` | `1.166,57 / 1.765,09` | `72,90 (135,0%)` *(vượt $T_R$!)* | *Cơ sở chịu nhiễu tải (đỉnh J3 vượt $T_R$)* |
| **TB 4 QUỸ ĐẠO (ĐK B)** | `lqr_ko_ecoder` *(No-Enc)* | `1,7448 / 2,2011` | `1.137,15 / 653,43` | `72,90 (135,0%)` *(vượt $T_R$!)* | Thiếu DOB/encoder → sai số tụt gần vòng hở |
| **TB 4 QUỸ ĐẠO (ĐK B)** | `PD` / `v504 PA7 (0x07)` | `36,5127` / `1,5310` | `25.455` / `974,58` (`dZ`) | `22,14` / `27,27 (50,5%)` | `0x77` giảm thêm **−77,01%** RMSE & **−85,40%** dZ vs `v504` |
| **TB 4 QUỸ ĐẠO (ĐK B)** | **`lqr_enocder v518 (0x77)`** | **`0,3520 / 0,8649`** | **`142,29 / 398,10`** | **`27,38 (50,7%)`** | **RMSE −80,35% (`5,09×`) · Max −74,24% · dZ −87,80% (`8,77×`) · Vib −77,45%** |

### 6.4.3. Phân tầng `4` nhóm độ dài trên `20/20` câu `du_lieu_test/`, Kiểm định `34/34` chữ mẫu & `5` kịch bản Stress `S1..S5`

Để khép kín phân tích theo độ dài câu, toàn bộ `20/20` tệp `du_lieu_test/` được phân tầng khớp `PHRASE_SPECS` thành **`4` nhóm độ dài**: **Nhóm 1 — Ngắn (`4` tệp:** `01..04`, `368,7–515,0 mm`), **Nhóm 2 — Trung bình (`5` tệp:** `05..08, 13`, `1.135,6–1.671,1 mm`), **Nhóm 3 — Dài (`6` tệp:** `09..11, 14, 17, 18`, `1.601,8–3.507,9 mm`) và **Nhóm 4 — Rất dài (`5` tệp:** `12, 15, 16, 19, 20`, `2.416,0–4.602,6 mm`).

Cần nêu rõ phạm vi kỹ thuật của **thuật toán tiền xử lý quỹ đạo 4 tầng đề xuất (`preprocess_calligraphy_d2`)**: thuật toán đã được **kiểm định độc lập in-RAM trên toàn bộ `20/20` câu và `34/34` chữ mẫu** (khử vi đoạn `< 0,05 mm`, kẹp tốc độ xoay trắc địa $SO(3)$ `dθ/ds ≤ 3,00 °/mm`, chuẩn hóa nâng bút cho câu ghép nhiều nét, giữ nguyên nét viết `Max_Pos_Dev ≤ 0,0038 mm` và bảo toàn Z-ramp gốc của các chữ `1` nét như `B, H, S, Y, V`). Thuật toán này **chưa kích hoạt mặc định trong nhánh `v518` production**, nơi bộ lập lịch mặc định **`TOPP-RA V5b`** đạt `20/20` câu `0` đảo chiều / `0` vượt `50 kHz`, `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`** (`01_chu_A = 116,7 ms`, `20_cau = 2,032 s`). Bảng 6.12 tổng hợp hiệu quả quy hoạch & tiền xử lý (giảm **`T_PVT` `−10,30%`** từ `3.232,6 → 2.899,7 s`, riêng Nhóm Rất dài `−13,54%`, pha viết `d1_T` `−11,87%`), còn Bảng 6.13 trình bày kết quả điều khiển vòng kín phân tầng trên đủ `20/20` câu.

**Bảng 6.12: Phân tầng `4` nhóm độ dài trên `20/20` tệp `du_lieu_test/` — Quy hoạch quỹ đạo & Tiền xử lý 4 tầng đề xuất (`preprocess_calligraphy_d2`, kiểm định in-RAM)**

| Nhóm độ dài (Số tệp) | Dài cung TB [Min–Max] (mm) | `T_PVT` Trước→Sau (s) | Vi đoạn `<0,05` / `Min Z_lift` | `Max dθ/ds` (°/mm) | `FK-IK max` / `w_min` / Đạt |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Nhóm 1 — Ngắn (4)** | 429,3 [368,7–515,0] | 116,7→**113,5** (**−2,72%**) | 2→**0** / 10,29→**12,00 mm** | 7,13→**2,93** | `4,15×10⁻¹³` / `0,6058` / **4/4** |
| **Nhóm 2 — Trung bình (5)** | 1.399,4 [1.135,6–1.671,1] | 399,8→**391,6** (**−2,04%**) | 36→**0** / 10,29→**12,00 mm** | 10,84→**3,00** | `4,73×10⁻¹³` / `0,6012` / **5/5** |
| **Nhóm 3 — Dài (6)** | 2.401,0 [1.601,8–3.507,9] | 1.168,6→**1.056,5** (**−9,59%**) | 62→**0** / 8,40→**12,00 mm** | 24,43→**3,00** | `4,80×10⁻¹³` / `0,4991` / **6/6** |
| **Nhóm 4 — Rất dài (5)** | 3.218,6 [2.416,0–4.602,6] | 1.547,5→**1.338,0** (**−13,54%**) | 308→**0** / 6,86→**12,00 mm** | 34,19→**3,00** | `4,99×10⁻¹³` / `0,5637` / **5/5** |
| **TOÀN BỘ 20 TỆP** | **1.960,7** [368,7–4.602,6] | **3.232,6→2.899,7 (−10,30%)** | **408→0** / **6,86→12,00 mm** | **34,19→3,00** | **`4,99×10⁻¹³` / `0,4991` / 20/20** |

**Bảng 6.13: Phân tầng `4` nhóm độ dài trên `20/20` tệp `du_lieu_test/` — Điều khiển vòng kín `ko_encoder / v504 → lqr_enocder v518 Full Hybrid`**

| Nhóm độ dài (Số tệp) | `RMSE_3D` `ko_enc`/`v504`→`v518` (mm) | Giảm `RMSE` (`vs ko_enc` / `vs v504`) | `dZ_RMS` `ko_enc`/`v504`→`v518` (µm) | `PeakVib` `ko_enc`→`v518` (µm) | `Max τ_J3` `ko_enc`→`v518` (N·m) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Nhóm 1 — Ngắn (4)** | 1,445 / 1,375 → **0,1784** | **−87,65%** / **−87,02%** | 1.015,7 / 921,4 → **57,54** | 544,2 → **229,94** (−57,7%) | 72,9 → **24,60** |
| **Nhóm 2 — Trung bình (5)** | 1,537 / 1,341 → **0,2238** | **−85,44%** / **−83,31%** | 968,7 / 835,7 → **54,71** | 1.759,0 → **326,23** (−81,5%) | 72,9 → **24,97** |
| **Nhóm 3 — Dài (6)** | 1,440 / 1,385 → **0,2190** | **−84,79%** / **−84,19%** | 994,9 / 897,5 → **56,19** | 995,2 → **329,99** (−66,8%) | 61,4 → **22,76** |
| **Nhóm 4 — Rất dài (5)** | 2,541 / 1,387 → **0,2276** | **−91,04%** / **−83,58%** | 1.549,0 / 916,2 → **61,11** | 1.987,9 → **339,99** (−82,9%) | 72,9 → **38,37** |
| **TOÀN BỘ 20 TỆP** | **1,740 / 1,372 → 0,2142** | **−87,69%** / **−84,39%** | **1.131,0 / 891,5 → 57,32** | **1.344,1 → 311,54 (−76,8%)** | **72,9 → 38,37 (`100% ≤ T_R`)** |

*Minh bạch phương pháp đo (Cold-start vs Warm-start `250 ms`) và hoàn thiện `16/16` PeakVib:* Chênh lệch vi mô giữa bộ benchmark toàn chu kỳ khởi động lạnh tại Bảng 6.8 (`RMSE = 0,2177 mm`, `PeakVib = 0,3351 mm`, `Max τ_J3 = 33,02 N·m`) và kịch bản đối chiếu công bằng `ko_encoder → lqr_enocder Full Hybrid` tại Bảng 6.13 (`RMSE = 0,2142 mm`, `PeakVib = 0,3115 mm`, `Max τ_J3 = 38,37 N·m`) bắt nguồn từ thiết lập khởi động ấm (`warm-start 250 ms`) trên cửa sổ viết tích cực `4,0 s` để đối chứng sòng phẳng với vòng hở. Đáng chú ý, trên bản **`v515–v518`**, hiệu chỉnh biên **`J1-D`** (`J1_BL_GAIN = 0,80`, `J1_LUGRE_VEPS = 1,60`) đóng dứt điểm **`16/16` ô *strict per-case PeakVib* PASS (`0 xfailed`)**, đồng thời bảo toàn mức cắt giảm **`−84%..−88%` `RMSE_3D`** và **`−88%..−94%` `δ_Z`**.

Song hành tập `20` câu `du_lieu_test/` (giữ nguyên đúng `20` tệp theo chuẩn `test_gui_smoke.py`, phủ **`32/34 = 94,1%`** ký tự — thiếu `2/34` ký tự là **`DAU_HOI`** và **`E`**), toàn bộ **`34/34` chữ mẫu gốc** (`29` chữ cái gốc + `5` dấu thanh trong `tool_ghep_ki_tu/new/`) cùng **`5` kịch bản Stress biên in-RAM `S1..S5`** (tự thân phủ đủ `34/34 = 100,0%`, hợp nhất với `20` tệp đạt **`34/34 = 100,0%`**, `0` ký tự bị bỏ sót) đã được kiểm định trọn vẹn với **`0` lỗi IK, `0` flip nhánh và `Max_Pos_Dev = 0,0000 mm`** (Bảng 6.14).

**Bảng 6.14: Tóm tắt kiểm định `34/34` chữ mẫu gốc (`29` chữ cái + `5` dấu thanh) và `5` kịch bản Stress in-RAM `S1..S5` phủ `34/34 = 100%`**

| Phân nhóm / Kịch bản Stress (`S1..S5`) | Phạm vi kiểm thử biên & Trọng tâm | Vi đoạn / `Max dθ/ds` | `T_PVT` / `d1_T` (s) | `FK-IK max` / `w_min` | Lỗi IK/Flip · `Pos_Dev` · KQ |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Chữ cái gốc (`29` tệp, `A..Y, Â..Ư`)** | `2.758→2.750` điểm; bảo toàn Z-ramp gốc 5 chữ `1` nét (`B, H, S, Y, V`) | `8→0` / `8,22→2,98` | `d1_T`: `1.144,3→1.095,2` (`−4,29%`) | `4,53×10⁻¹³` / `0,6058` | **`0/0` · `0,0000 mm` · 29/29** |
| **Dấu thanh (`5` tệp, `DAU_*`)** | `350` điểm; gồm `DAU_NANG` cao `169,82 mm`, `Z_max 25→16 mm` | `0→0` / `1,18→1,18` | `d1_T`: `91,3→92,4` (`+1,20%`) | `4,36×10⁻¹³` / `0,4709` | **`0/0` · `0,0000 mm` · 5/5** |
| **`S1_GAP_5TONES`** (`14` ký tự) | `"ĐẸP RẺ SẼ / VỀ QUẾ"` — Phủ lỗ hổng `E` + `DAU_HOI` & 5 thanh | `3→0` / `10,02→3,00` | `246,0→233,2` / `719→622` (`−13,6%`) | `4,64×10⁻¹³` / `0,7056` | **`0/0` · `0,0000 mm` · PASS** |
| **`S2_OUTER_RMAX`** (`17` ký tự) | `"XÂY BỜ HỒ / CẢM ƠN DỊU"` — Biên vươn xa `R_max = 565,0 mm` | `5→0` / `12,64→3,00` | `327,0→294,3` / `753→661` (`−12,2%`) | `4,88×10⁻¹³` / `0,7600` | **`0/0` · `0,0000 mm` · PASS** |
| **`S3_INNER_RMIN`** (`13` ký tự) | `"LĂNG KÍNH / TỰ DO GỌN"` — Biên gần đế `X_min = 220,0 mm` | `1→0` / `8,93→3,00` | `274,3→254,4` / `638→560` (`−12,4%`) | `3,35×10⁻¹³` / `0,3419` | **`0/0` · `0,0000 mm` · PASS** |
| **`S4_TILTED_SE3`** (`17` ký tự) | `"SƠN HỂ RỰC / VŨ BÃI XÊ"` — Giấy nghiêng 3D `+8°, +12°, Z+35 mm` | `6→0` / `12,47→3,00` | `289,2→264,6` / `940→858` (`−8,7%`) | `4,48×10⁻¹³` / `0,8911` | **`0/0` · `0,0000 mm` · PASS** |
| **`S5_COMPACT_20G`** (`18` ký tự) | `"QUÝ ĐÀ / PHƯỢNG SỞ MỠ"` — Kịch trần `20` glyph, `scale = 0,48` | `3→0` / `16,62→3,00` | `318,4→286,3` / `691→617` (`−10,7%`) | `4,15×10⁻¹³` / `0,5381` | **`0/0` · `0,0000 mm` · PASS** |

---

## 6.5. Tiến hóa kỹ thuật Firmware qua 14 phiên bản (`v500 → v504 LIVE HIL → v509 → v513/v514 → v515 → v516 → v518`)

Một giá trị kỹ thuật nổi bật của quy trình kiểm định vòng lặp là hồ sơ tiến hóa đầy đủ qua **$14$ giai đoạn phiên bản firmware**, đi từ bản nháp đầu `v500` qua các mốc silicon **`v504` LIVE HIL**, **`v509`** (`158.368 B`, `9394EF81...`), **`v513` LIVE HIL `COM8 6/6 PASS`** (`72,13 s`, `72,0 µs` tĩnh / `122–127 µs` stream), **`v514`** (`4-Row SMLAD`, `62,0/59,0 µs`), **`v515`** (`162.752 B`, `52/52` SIL) và **`v516`** (`156.416 B`, `59/59` SIL, `8/8` HIL `56,0 µs` tĩnh / `DMA 190,5 µs`). Quá trình hội tụ ở bản chốt hiện hành **`v518`** (**`FLASHED_ON_STM32H723`**, `160.416 B`, `ITCM 46,88%`, `70/70` SIL+UBSan, **`8/8` LIVE HIL `COM8` PASS** với `44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream và **`DMA 23,8 µs`**, Hình 6.1a, Hình 6.2d và Bảng 6.15):

- **Giai đoạn 1 — Phát hiện lỗi `CRITICAL` Runaway Encoder ở bản nháp `v500`:** Khi chạy stream `01_chu_A.xlsx` trên bo mạch thử nghiệm chưa gắn 6 encoder vật lý, hai trục chậm **K1** và **K6** thường xuyên chạy dưới ngưỡng đóng băng cũ (`4,0 bước/ms`), khiến thành phần bù `w_trim` tích lũy sai số giả tới **`+327.573` xung trên K1** và **`+55.245` xung trên K6**; đồng thời tần số khởi động mặc định `v500` (`7,116 / 9,764 Hz`) bị lệch so với tâm vùng bàn viết.
- **Giai đoạn 2 — Vá dứt điểm 4 lớp bảo vệ & Đồng bộ 1:1 PA7 (`Firmware v501`):** Đóng kín hoàn toàn lỗ hổng runaway bằng kiến trúc **4 lớp bảo vệ** tại Mục 5.2 (`enc_unmoved ≥ 25` bước độc lập vận tốc, ngưỡng freeze `0,5 bước/ms × 25 ms`, cổng sống `enc_alive_mask ≥ 2` xung, và kẹp cứng `abs(lqr_trim_accum_i) ≤ 1,5°` tại tầng DMA theo (6.1)), đồng thời đồng bộ $1:1$ tham số `thong_so_nhung_stm32.json` (`12,252 / 14,539 / 25,790 / 16,600 Hz`, `EI 5%`), kéo sai số đóng vòng về tuyệt đối `[0, 0, 0, 0, 0, 0]`:

$$
\left|\Delta N_{\text{trim},i}\right| \le N_{\text{max},i} = \operatorname{round}\left(1{,}5^\circ \cdot \frac{\text{PPR}_i \cdot N_i}{360^\circ}\right) \in \{300;\; 1\,167;\; 1\,667;\; 550;\; 350;\; 17\}\text{ xung} \tag{6.1}
$$

trong đó $\Delta N_{\text{trim},i}$ là giá trị thanh ghi tích lũy xung hiệu chỉnh `lqr_trim_accum[i]` của khớp thứ $i$.

- **Giai đoạn 3 — Tối ưu hóa SIMD `SMLALD` Q15 + LUT DTCM + Kẹp $T_R$ & Nghiệm thu stream PVT (`Firmware v502`):** Đưa trọn nhân MLP sang lệnh SIMD `LDRD + SMLALD` Q15 + bảng tra hoạt hóa trong DTCM (mốc `512-bin` ở `v502`, nâng lên `1024-bin` ở `v513–v516` và tinh gọn thành `silu_neg_lut[513][2]` + `tanh_lut[257][2]` `6,02 KB` cùng `4-Row SMLAD` `BLK4+blk3` ở `v518`) + `0 double` (`max_err = 0,00184 N·m`) và kẹp cứng $T_R$ (`54/30/30 N·m`). Tối ưu này rút ngắn `WCET` thực đo `COM5` thêm **`3,13×`** tĩnh (`260 → 83 µs`) và **`2,54×`** tải nặng (`325 → 128 µs`), vượt qua bài test bền `31.721` khung PVT gồm câu dài **`"TÔI YÊU VIỆT NAM"` (`20.210` gói trong `223,1 s`)** với `0` CRC và `closure = [0, 0, 0, 0, 0, 0]`.
- **Giai đoạn 4 — Đưa `g_ctx` vào `.dtcm.hot`, cắt `−81,7% vdiv.f32` & Vá 2 lỗi `[HIGH]` (`Firmware v503`):** Chuyển `g_ctx` (`13,9 KB`) vào `.dtcm.hot`, rút gọn `.itcm_text` xuống `60,56 KB`, cắt `vdiv.f32` (`71 → 13`), vá chuyển đổi `0x32` hỗ trợ `notch_q` và bảo toàn `origin_steps` trong `reset_tracking`, đạt `7/7` C99 SIL PASS (`max_err = 0,001691 N·m`).
- **Giai đoạn 5 — Xác thực LIVE HIL `v504` (`COM5 @ 550 MHz`):** Cắt gọn `.itcm_text` xuống **`47,78 / 63 KB`** (`−12,78 KB`), `.dtcm = 76,70 / 128 KB`, đạt **`0` Flash call** (`6` ISR), `0` `.f64`, chỉ `5` `vdiv.f32`, song song `EI 5%` + `2-Mode PA7` (`17` tap) có *crossfade* `32 ms`, đa vòng `±100` vòng wrap-safe, đạt `8/8` C99 SIL (`0,000975 N·m`) và **`5/5` LIVE HIL `COM5` PASS** (**`Bypass 7/10 µs`, `EI 5% 81/84 µs`, `2-Mode 17-tap 83/86 µs`, `Safe 81/84 µs`**).
- **Giai đoạn 6 — Mở rộng 3 cờ `0x10/0x20/0x40 → 0x77` và Kiểm định phát hiện lỗ hổng ổn định pha (`v505/v506`):** Tích hợp Compliance + LuGre + Direct EKF tương thích ngược trong `CMD 0x32` (`20 B`), nhưng đợt kiểm định chuyên sâu đã phát hiện lỗi `C1` (TOCTOU ISR race), `H1–H3` (đỉnh chuyển nóng `0x10` vọt `71,6 N·m`) và **`C2`**: Direct 3-state EKF tạo trễ pha **`−99,02°`** tại `33,3 Hz` trên J3 (`cos = −0,157 < 0`, giảm chấn âm).
- **Giai đoạn 7 — Mốc ổn định pha `v507 Parallel EKF (0x77)`:** Vá `C1`, `H1–H3` (`71,6 → 0,448 / 1,021 N·m`), `M1–M3`, và chuyển sang **Parallel EKF (`ev_blend = 0,25`, `λ_d = 0,960`)** phục hồi góc pha J3 `@ 33,3 Hz` về `−48,9°` (`cos = +0,657 > 0`, `17/17` SIL PASS, `159.328 B`, Parity `0,00737 N·m`), song còn hai lỗi quá độ (khởi tạo bù võng tĩnh lúc khởi động lạnh và bất đối xứng nhánh ma sát nhớt LPF giữa FF và DOB) làm `PeakVib` vọt lên `0,6788 mm`.
- **Giai đoạn 8 — Mốc triệt tiêu quá độ `v509 Full Hybrid (0x77)` (đo chip DWT `76 µs`):** Khắc phục triệt để quá độ khởi tạo bù võng tĩnh và bất đối xứng nhánh ma sát nhớt bằng `pre-seed = 1,0`, `tau_prev = G(q_init)`, LuGre tách nhánh nhớt ngoài LPF `α_lpf = 0,52` đối xứng FF ↔ DOB và Parallel EKF (`ev_blend = 0,16`, `λ_d = 0,940`, `γ_scale = 0,60`), đạt $\cos(\varphi) > 0$ cả 3 trục (`+0,9210 / +0,5975 / +0,8192`). Bản này rút gọn còn **`158.368 B`** (`SHA256 9394EF81...`, `ITCM 65,38%`), khóa PL d `PC0`/`PB14` `70 ms`, đạt `22/22` SIL, DWT `76 µs` và thắng `6/6` chỉ số ISO 9283.
- **Giai đoạn 9 — Tối ưu `command()` & Xả đuôi Shaper (`v510`):** Tách `command()` trong `main.c` (`1.008 → 30` dòng + `4` `noinline`, stack `1.176 → 24 B`), hạ `ITCM 63,89%`, bổ sung cơ chế **xả đuôi Shaper Tail Drain `160 ms` `0-drift`**, chuẩn hóa an toàn truyền vận & biên nhập liệu (`23` ca SIL) và tái cấu trúc tách `views.py` thành 4 mô-đun trong `18` tệp Python.
- **Giai đoạn 10 — Nghiệm thu LIVE HIL `COM8 6/6 PASS` (`v513`):** Bổ sung `Fault Handler PL d = 0 B stack` (Thumb-2 thuần thanh ghi `r0..r3`), NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6 Stack Guard` và giảm chấn **`Mode 1U`** (triệt hunting J1 `−95,4%`). Phiên đo **`6/6 PASS` LIVE HIL `COM8`** hoàn tất trong **`72,13 s` tổng JSON** (`0 FAILED`, `0` CRC/BadLen/Resync, `static max_wcet = 72,0 µs`, `5/5` pha **`3.259` khung PVT** đạt `122–127 µs`, `max_step_err = 0` nhờ `0x2B` + `TX_CHUNK = 32 B + 2,0 ms` giảm lỗi framing `5,2×`).
- **Giai đoạn 11 — Nhân hợp nhất `4-Row SMLAD` & Live Smoke `COM8` (`v514`):** Hợp nhất vòng lặp tích vô hướng MLP sang **`4-Row SMLAD`** trong `lqr_enc_vib.c`, trực tiếp hạ **`WCET 0x77` đo thật trên silicon `COM8` xuống `62,0 µs max / 59,0 µs last`** (`6,2%` chu kỳ `1 kHz`, nhanh **`4,19×`** so với `v501 260 µs`, dự phòng **`8,06× / 500 µs`**).
- **Giai đoạn 12 — Mở rộng Dynamic PPR, Soft Limits & `J1-D` (`v515`):** Bổ sung Dynamic PPR (`0x34/0x35/0xB5`), Opt-in Soft Limits (`0x36/0x37/0xB7`, `NACK 11`), bảo vệ `catchup_held_ticks[6]`, chốt bit lỗi encoder `0x80` trong `STATUS` và hiệu chỉnh `J1-D` (`0,80/1,60`, `16/16` PeakVib PASS), đạt `162.752 B` và `52/52` C99 SIL + Clang UBSan PASS.
- **Giai đoạn 13 — Mốc tối ưu hóa tầng nén bộ nhớ & `8/8` LIVE HIL mở rộng (`v516`):** Nén `ENCODER.bin` xuống `156.416 B` (`−6.336 B` vs `v515`), rút `lqr_mlp_infer_itcm = 368 B` stack, hoàn tất `59/59` C99 SIL + Clang UBSan và mở rộng kiểm chứng trực tiếp lên `8/8` LIVE HIL `COM8` (`56,0 µs` tĩnh, `96,0 µs` `0x2A`, `106–108 µs` stream, `DMA1_Stream4 = 190,5 µs`).
- **Giai đoạn 14 — Bản chốt hiện hành `v518` (`ROBOT_APP_VERSION = 518u`, `FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8` PASS):** Biên dịch `0 Errors / 0 Warnings (-Werror)` với **`ENCODER.bin = 160.416 B` (`15,30%` Flash, `SHA256 1FF9BB5E...375CDA74`)**, `ITCMRAM = 30.240 B (46,88% ≤ 47,0%)`, `DTCMRAM tĩnh = 78.064 B (59,56%)` / tổng `72,45%` (dư `15.632 B` tới `MPU R6 1 KB`), `RAM_D1 = 4.820 B`, `SRAM1_D2 = 5.184 B`, `SRAM2_D2 = 10.304 B`, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers = `0 B` stack và `0 BSy|BRy` / `0` DIR setup violation trên `60.000` slot DMA. Bản chốt đạt **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan (`0` UB)** (`SIL-17 = 0,00210 N·m`, `ρ_9 = 0,92433 < 0,95`). Nạp trực tiếp lên chip `550 MHz` (`42 °C`, `3,350 V`), **`v518`** hoàn tất **`8/8 PASS` LIVE HIL `COM8`** (`91,09 s` JSON / `91,39 s` pytest): tĩnh `0x77` **`44,0 µs tĩnh (max 45,0 µs)`**, `0x2A` **`60 µs`**, stream **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`), **`DMA1_Stream4 = 23,8 µs`** (`−87,5%` vs `v516`), `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` (`0` drift). Phía PC đồng bộ **`HMI v2.0`** (`18` tệp = **`24.990 LOC` [−46,1%]**, `12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, `TOPP-RA V5b MeanT = 298,98 s`) và Pytest **`144/144 PASS`** (`0 failed, 0 skipped, 0 xfailed`).

**Bảng 6.15: Đối chiếu tiến hóa kỹ thuật Firmware `lqr_enocder` qua 14 giai đoạn phiên bản (`v500 → v504 LIVE HIL → v509 → v513..v516 → v518`)**

| Chỉ tiêu kiểm chứng | `v500` / `v501` | HIL `v502` / `v504` | Mốc `v507` / `v509` | Mốc `v513`–`v516` *(Silicon thật `COM8`)* | Bản chốt **`v518`** *(`FLASHED_ON_STM32H723`, `8/8` HIL)* |
| :--- | :---: | :---: | :---: | :--- | :--- |
| Kiến trúc chống rung & bù phi tuyến | `v500` lệch $\to$ `v501` PA7 (`EI 5%`) | `v502` kẹp $T_R$; `v504` song song `EI 5%` + `2-Mode` (17-tap), `±100` vòng | `v507` Parallel EKF; `v509` khử quá độ bù võng & bất đối xứng LPF, 6 hằng chốt | `v513`: `Mode 1U`, `1024-bin` LUT; `v514`: `4-Row SMLAD`; `v515–v516`: `J1-D` + `0x34..0x37` | `4-Row SMLAD` (`BLK4+blk3`) + LUT `6,02 KB` (`silu_neg` + `tanh`) + `Mode 1U` (`ρ_9 = 0,92433`) + **`J1-D` (`16/16` PASS)** + `0x34..0x37` + tối ưu `DMA1_Stream4` (`23,8 µs`) |
| An toàn Runaway, Stack & Khóa PL d | `v500` FAIL $\to$ `v501` **4 lớp `±1,5°`** | **4 lớp + giữ gốc + `±100` vòng wrap-safe** | Vá `C1` TOCTOU, `H1–H3`, khóa PL d `PC0` / `PB14` `70 ms` | NVIC `5` bậc, `IWDG 1.000 ms`, `MPU R3..R6`, `SIL-24/25`, `v516` nén stack MLP | **`5+1` Fault `0 B` stack**, **`ITCM_RODATA_REFS = 0`**, vá **`0 BSy/BRy` & `0` DIR setup (`60.000` slot)**, dư `15.632 B` tới `MPU R6 1 KB`, `catchup_held_ticks[6]`, `STATUS 0x80`, **ngắt `STOP` `3/3` `0` drift** |
| Đường nóng & Kiểm định tự động | `float32 + expf` (`v501`) | `v502` `SMLALD`; `v504` `8/8` SIL (`0,98 mN·m`) | `v507` `17/17` SIL; `v509` `22/22` SIL | `v513` `32/32`; `v515` `52/52`; `v516` `59/59` SIL+UBSan | **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan (`0` UB)** (`SIL-17 = 0,00210 N·m`) · **Pytest `144/144 PASS`** (`HMI v2.0`: `24.990 LOC`, `12/12` `< 10 ms`, `FFT 3,86 ms`) |
| `ENCODER.bin` / ITCM / DTCM | `142.592 B` (`v501`) | `165.728 B` (`v502`) / `155.264 B` (`v504`) | **`v509`: `158.368 B` (`9394EF81...`)**, ITCM `65,38%` | `v513`: `158.368 B`; `v515`: `162.752 B`; `v516`: `156.416 B` | **`v518`: `160.416 B` (`15,30%`, `1FF9BB5E...375CDA74`)**, **`ITCM 46,88% (30.240 B)`**, **`DTCM 59,56% (78.064 B; +stk 72,45% [94.960 B])`**, `RAM_D1 1,47%` |
| Thực nghiệm silicon (`COM5`/`COM8`) | `v501`: `23.123` PVT (`260/325 µs`) | `v502`: `31.721` PVT (`83/128 µs`); `v504`: `5/5` HIL (`81–86 µs`) | `v509`: DWT chip thật `76 µs` | `v513`: `6/6` HIL (`72/127 µs`); `v514`: `62/59 µs`; `v516`: `8/8` HIL (`56 µs` / `106–108 µs` / DMA `190,5 µs`) | **`FLASHED_ON_STM32H723`**: **`8/8` LIVE HIL `COM8` (`91,09 s` JSON / `91,39 s` pytest)** · tĩnh **`44,0 tĩnh (max 45,0)`** (`4,4%`, `5,91×`) · `0x2A` **`60 µs`** · stream **`56–57 µs`** · **DMA `23,8 µs` (`−87,5%`)** |

> [!SUCCESS] Tổng kết nghiệm thu Chương 6 (`v518` Full Hybrid `0x77` — Khép kín kiểm chứng phần mềm, `70/70` SIL+UBSan & Live Silicon `8/8` HIL `COM8`)
> Nhánh `lqr_enocder` hoàn tất kiểm định độc lập vượt chuẩn bộ Pytest (**`144/144 PASS`**: `35/35` protocol, **`52/52` GUI `HMI v2.0`**, **`49/49` LQR/Vib `0 xfailed`** nhờ `J1-D` đạt `16/16` PeakVib PASS, và **`8/8` LIVE HIL `COM8` `91,39 s`**), **`70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan**, **`40/40`** PCB và **`TOPP-RA V5b`** (`MeanT = 298,98 s`). Trên silicon thật **`v518`** (`FLASHED_ON_STM32H723`, Bảng 5.1 & Bảng 6.3), `WCET` tĩnh `0x77` đạt **`44,0/45,0 µs`**, `0x2A` đạt **`60 µs`**, `5/5` pha streaming `0x26` đạt **`56–57 µs`** (`3.259` PVT `max_step_err = 0`), **`DMA1_Stream4 = 23,8 µs`** (`−87,5%`), cùng xác thực `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift). Trên `20/20` câu ISO 9283, `Full Hybrid (0x77)` thắng đủ `6/6` chỉ số cả sạch lẫn nhiễu `σ = 1,5 cnt`, vượt trội `ko_encoder` tới **`−86,23%` RMSE (`−93,79%` `dZ_RMS`)** ở ĐK A và **`−80,35%` RMSE** ở ĐK B (`+12%` tải), đồng thời phủ trọn **`34/34 = 100%`** chữ mẫu qua `20` câu + `S1..S5`.

---

# CHƯƠNG 7: KẾT LUẬN TỔNG HỢP, ĐÁNH GIÁ ĐÓNG GÓP VÀ HƯỚNG PHÁT TRIỂN

## 7.1. Tổng kết các chỉ tiêu khoa học – kỹ thuật đạt được của toàn đồ án

Đồ án hoàn thiện theo mạch nhân quả khép kín *(Mô hình hóa & Chứng minh ổn định 6-DOF `S1/S2` $\to$ SSOT `firmware_v509_unified_ssot` $\to$ Firmware `v518` `FLASHED_ON_STM32H723`, `HMI v2.0` `18` mô-đun = `24.990 LOC`, `TOPP-RA V5b` & PCB `40/40` $\to$ `144/144 PASS`, `70/70` SIL+UBSan, `8/8` LIVE HIL `COM8` PASS, `20` câu ISO 9283 & Đối chiếu `ko_encoder` vs `lqr_enocder`)* bài toán điều khiển tối ưu, khử dao động và bù võng đàn hồi cho cánh tay robot 6-DOF viết thư pháp (Bảng 7.1).

**Bảng 7.1: Tổng kết nghiệm thu các chỉ tiêu kỹ thuật của hệ thống Robot 6-DOF `lqr_enocder` (`v518` `FLASHED_ON_STM32H723`, `HMI v2.0` & `8/8` LIVE HIL `COM8`)**

| Hạng mục / Phân hệ | Mục tiêu thiết kế | Kết quả đạt được đã kiểm chứng thực tế | Đánh giá |
| :--- | :--- | :--- | :---: |
| **Mô hình cơ khí & Chuẩn hóa thông số** | Đồng bộ vật lý thật & minh bạch sai lệch | Mô hình thật **`17,9933 kg`** (`29` chi tiết CAD), $r_{J,1}=62{,}25$ tại tâm vùng viết, kiểm chứng `100%` datasheet hãng, chuẩn hóa **`8/8`** `DISC-01..08` (2 hồ sơ DH `134/373/258` vs `131/365/258,6148 mm`), kẹp cứng $T_R$ (`54/30/30 N·m`), PB14 `35/50/70 ms`. | **ĐẠT 100%** |
| **Deep-LQR v6, Lõi LuGre ẩn `S2` & UUB `768` tư thế (Ch. 3)** | Bám `< 0,5 mm`, ổn định số & pha cao tần, chứng minh ghép nối dưới $T_R$ | `S2` compute **`100,84→12,06 s`** (`8,36×`; **`14,11 s`** gồm `9` PNG; tái kiểm Đợt 5 `14,11 s` khớp `45/45` khóa), `−925 LOC`, Coupled LuGre (`ρ_max=0,992231`, `0/199` flips, `J_link_eff,6 = 2,0×10⁻⁶`); `75` bài `0,3859 mm` (`113,4×` PD); ISO Track A `v518` (**`AT 0,3289`**, **`CO 0,9898`**, `RP 0,1976`, `ST 0,0 ms`, `J3 39,05%`) vs Track B (`AT 0,3283`, `CO 0,7479`, `ST 336,1 ms`); UUB **`768`** tư thế: **`18,56×/11,80×`** (`z=120`) & **`16,81×/9,86×`** (`Mode1U_z0`, `4,2170 / 6,0041 mm`, `RK4 100%`); EKF 2 bước `ρ_obs ≤ 0,9454`. | **VƯỢT CHUẨN** |
| **Dao động `S1` (`01..09`), `225` tư thế, FRF `L_coll`, MC `5.000` & Module 09 (Ch. 4)** | Chống rung toàn bàn viết (`0` skyhook) & triệt võng đàn hồi TCP | `S1` **`139,12→11,06 s` wall (`11,87 s` step_sum, `12,58×`; tái kiểm Đợt 5 `11,06 s` khớp `45/45` khóa)**, `M_ctrl` khớp FW `v518`, `0` skyhook, `−1,0·τ_el`, `L_coll`, `0` Oracle P2; `4000 PPR −19,78 dB`; PA7 **`−97,02%`/`−99,23%`**; A/Đ/X **`−92,47%`**; **`225/225`** `<5%` (`2,18%`); FRF `Td=1,2 ms`: J1 78,50°/5,23 dB (`1U`: 46,37°/12,90), **J2 77,56°/10,01**, **J3 89,24°/9,11 dB**; Lyap **`100%`** (`ISS 2,3635 mm`); MC 5.000: 100% <0,50, **89,06%** <0,15 mm, Sobol `0,0829`; Diamond: AT −69,17%, CO −85,29%, Z −95,50%, vib −43,97%. | **VƯỢT CHUẨN** |
| **Kiểm toán Phần cứng PCB 4L SMT ↔ Firmware (Mục 5.4)** | Khớp `100%` chân/cực tính, `0` ERC/DRC, an toàn `PL d` | `robot6dof_shield` (`99,1×99,1 mm`, `161` FP, `494` vias): khớp **`40/40`** chân/cực tính (`PB4` `4,7 kΩ`), RC `7,234 MHz` + `IC1F=9`, Opto `11,59 mA`, phanh `PB14` `11,7–21,5 ms < 70 ms` (ca `SIL-24`), `In1.Cu` GND `84,3%` (`Z_0=49,98 Ω`), **`0` ERC/DRC/Parity + `5/5` hạng mục điện học PASS**. | **ĐẠT 100%** |
| **Đối chiếu `ko_encoder` → `v518`, `20` câu ISO 9283 & `34` chữ (Ch. 6)** | Thắng `6/6` chỉ số, đối chiếu công bằng & phủ `34/34` chữ mẫu | ĐK A: **`RMSE 1,5204→0,2094 mm (−86,23%)`**, **`dZ_RMS 959,38→59,53 µm (−93,79%)`**, **`Max τ_J3 72,90→24,97 N·m`**; ĐK B (`+12%` tải): **`1,7918→0,3520 mm (−80,35%)`**; phân tầng `4` nhóm `20/20` câu (`v509` JSON `RMSE 0,2177`, vòng kín 20 câu `0,2142 mm`, `TOPP-RA V5b MeanT = 298,98 s`); **`34/34`** chữ mẫu & **`S1..S5`** phủ `34/34 = 100%` (`0` IK/flip). | **VƯỢT CHUẨN `6/6`** |
| **Firmware `STM32H723 v518` & Live Silicon `8/8` HIL (Ch. 5–6)** | Vòng `1 kHz` (`WCET < 100 µs`), `ITCM ≤ 47%`, `70/70` SIL & `8/8` HIL | **`v518` (`FLASHED_ON_STM32H723`, `42 °C`, `3,350 V`):** `160.416 B` (`15,30%`, `1FF9BB5E...`), **`ITCM 46,88%`**, **`DTCM 59,56% / +stk 72,45%`** (dư `15.632 B` tới MPU R6), `RAM_D1 1,47%`, **`ITCM_RODATA_REFS = 0`**, `5+1` Fault `0 B`, `0` `-Werror`/hot veneers, vá `0 BSy/BRy` (`60.000` slot), **`70/70` SIL+UBSan** (`SIL-17 = 0,00210 N·m`, `ρ_9 = 0,92433`). **`8/8` LIVE HIL `COM8` (`91,09 s` JSON / `91,39 s` pytest):** tĩnh **`44,0/45,0 µs`**, `0x2A` **`60 µs`**, stream **`56–57 µs`** (`3.259` PVT, `0` CRC), **`DMA 23,8 µs` (`−87,5%`)**, `0x34..0x37`, ngắt `STOP` `3/3` `0` drift. | **PASS `70/70` SIL & `8/8` HIL `v518`** |
| **Phần mềm `HMI v2.0` ISA-101 (`18` mô-đun), `TOPP-RA V5b` & Pytest** | Tối giản 4 Tab, `0` Check/Radio/MenuChk, `< 10 ms` chart, `0 xfailed` | **`18` tệp = `24.990 LOC`** (`−46,1%`), `0` Check/Radio/MenuChk (`13` cửa sổ), `Segoe UI 10pt`, ISA-101 4 vai, **`12/12` FULL-BLIT `< 10 ms`** (`2,95–8,07 ms`, **`FFT 3,86 ms`** `71×`), **`3/3` `DoThiKhop` `4,79–6,72 ms`**, **LOESS `≤ 4,00 MB`** (`171×`), **`TOPP-RA V5b`** (`20/20`, `J3 ≤ 47,99 kHz`, `MeanT = 298,98 s`), **`protocol 2,76 ms`**, **`realtime_gon 48,04 ms`**, **`trajectory 94,63 ms`**, **`views 7,49 ms`**, **`144 DPI @ 1280×720` `0 px` cắt**; **Pytest: `144/144 PASS`** (`0 failed, 0 skipped, 0 xfailed`, `CACHE_JUNK = 0`). | **VƯỢT CHUẨN `144/144`** |

---

## 7.2. Những đóng góp khoa học và kỹ thuật nổi bật

- **1. Hợp nhất điều khiển phi tuyến – chống rung – bù võng `v518 Full Hybrid (0x77)` vào chu kỳ `1 kHz` trên `STM32H723ZGT6` với nhân `4-Row SMLAD` & DMA `23,8 µs`:** Hệ đồng vận hành Residual MLP (`4-Row SMLAD` `BLK4+blk3` Q15 + cặp bảng tra `silu_neg_lut[513][2]` và `tanh_lut[257][2]` `6,02 KB`), DOB, Q31 Zero-Drift song song (Shaper Tail Drain `160 ms`), 5 tầng Biquad Notch (đủ 3 tầng K3), Campbell `10` dải, Parallel EKF 2 bước (`ρ_obs ≤ 0,9454`, giảm chấn dương 3 trục `@ 33,3 Hz`) và LuGre tách nhánh nhớt ngoài LPF. Bộ điều khiển kết hợp giảm chấn **`Mode 1U`** (`ρ_9 = 0,92433`, `−95,4%` hunting J1), hiệu chỉnh **`J1-D`** (`0,80/1,60`, `16/16` PeakVib PASS), Dynamic PPR (`0x34/0x35/0xB5`), Opt-in Soft Limits (`0x36/0x37/0xB7`), `catchup_held_ticks[6]` và chốt bit `0x80` trong `STATUS`. Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, Bảng 5.1) vượt **`70/70` C99 SIL + Strict C99 + Clang UBSan (`0` UB)** và **`8/8 PASS` LIVE HIL `COM8`** (`91,09 s` JSON / `91,39 s` pytest): tĩnh **`44,0/45,0 µs`**, `0x2A` **`60 µs`**, stream **`56–57 µs`**, **`DMA1_Stream4 = 23,8 µs`** (`−87,5%` vs `v516`) và `3/3` chu kỳ ngắt `STOP` (`0` drift).
- **2. Hoàn thiện hệ thống mô phỏng trung thực vật lý & chứng minh giải tích – tần số – thống kê khép kín:** Gỡ sạch `0` skyhook, giữ đầy đủ `−1,0·τ_el` Định luật III Newton, đồng bộ `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]`, chuẩn hóa `L_coll` và khử Oracle P2 (`S1`: `139,12 → 11,06 s` wall / `11,87 s` step_sum, `12,58×`, `−1.127 LOC`; tái kiểm Đợt 5 `11,06 s`). Xây dựng lõi **Coupled Implicit-Exponential LuGre + Schur 2-Mass** bất điều kiện ổn định (`S2`: `100,84 → 12,06 s` compute / **`14,11 s`** tổng cả vẽ `9` hình, `−925 LOC`, tái kiểm Đợt 5 `14,11 s` khớp `45/45` khóa `S1 == S2`, `22/22` PNG `300 DPI & AR ≤ 2,0407`, `ρ_max = 0,992231`, `0/199` flips, `J_link_eff,6 = 2,0×10⁻⁶ kg·m²`). Kết hợp **Lyapunov UUB 6-DOF ghép nối `768` tư thế** (`0` sàn `0,30·T_R`: **`18,56×/11,80×`** tại $z = 120\text{ mm}$ và **`16,81×/9,86×`** trên hồ sơ **`STM32_v518_Mode1U_z0`**, `r_TCP = 4,2170 / 6,0041 mm`, `RK4 100%`), **Lyapunov 24 trạng thái `4/4` + `8/8` `100% PASS`** (`ISS(1×) = 2,3635 mm`), **Monte Carlo `5.000` mẫu** (`< 0,50 mm: 100,0%`, `< 0,15 mm: 89,06%`, Sobol `0,0829`), **bản đồ `225/225` tư thế `< 5%`** (`Max 2,18%`) và **FRF Bode `L_coll` `Td = 1,2 ms`** (`J1 78,50°/5,23 dB`, `Mode 1U 46,37°/12,90 dB`, `J2 77,56°/10,01 dB`, `J3 89,24°/9,11 dB`).
- **3. Bù độ võng đàn hồi tĩnh TCP & đối chiếu công bằng `ko_encoder` → `lqr_enocder` không cần thêm cảm biến phía tải:** Luật bù $q_{\text{comp}} = \operatorname{clip}(0{,}985\,K_j^{-1}\,g_6(q_{\text{ref}}), \pm 0{,}35^\circ)$ kèm `pre-seed = 1,0` triệt `−98,44%` võng tĩnh trên `225` tư thế, kéo Hình thoi ISO 9283 giảm `AT −69,17%`, `CO_xy −85,29%`, `RMS_Z −95,50%`, `vib −43,97%` (`ST_ac = 55,0 ms`; khử Oracle P2 `12'`: `AT = 0,9309 mm`). Đối chiếu công bằng trên `20/20` câu thư pháp vượt trội `ko_encoder` tới **`−86,23%` RMSE / `−93,79%` `dZ_RMS`** (ĐK A) và **`−80,35%` RMSE** dưới nhiễu tải `+12%` (ĐK B), đồng thời phủ trọn **`34/34 = 100%`** chữ mẫu qua `20` câu + `S1..S5`.
- **4. Chuẩn hóa đồng bộ Giao thức `0x2B / 0x34..0x37` – `HMI v2.0` (`24.990 LOC`) – `TOPP-RA V5b` – Kiểm toán PCB `40/40` & An toàn PL d:** Tầng truyền vận `FT232R` được bảo vệ bằng `STREAM_SEQ_LOCK (0x2B)` + `TX_CHUNK = 32 B + 2,0 ms` + `Go-Back-N` (`0` CRC / `0` BadLen / `0` fatal NACK trên `5/5` pha `3.259` PVT `v518`). Phần mềm **`HMI v2.0`** tinh gọn **`−21.365 LOC (−46,1%)`**, đạt `0` Check/Radio/MenuChk trên `13` cửa sổ, `Segoe UI 10pt`, ISA-101 4 vai, **`12/12` FULL-BLIT `< 10 ms`** (`FFT 3,86 ms`), **`3/3` `DoThiKhop < 10 ms`**, **LOESS `≤ 4,00 MB`** và **`144 DPI @ 1280×720` `0 px` cắt**. Bộ lập lịch **`TOPP-RA V5b`** (`20/20`, `J3 ≤ 47,99 kHz`, `MaxAR = 0,9912`, `MeanT = 298,98 s`) kết hợp tối ưu `importtime` (`3,38 / 44,57 / 82,15 / 7,49 ms`), đạt **`144/144 PASS`** (`0 failed, 0 skipped, 0 xfailed`), kiểm chứng `40/40` chân PCB (`0` ERC/DRC/Parity) cùng khóa PL d `PC0`/`PB14` (`35/50/70 ms`).

---

## 7.3. Các tồn tại trung thực và Hướng phát triển tiếp theo

Trên tinh thần khoa học khách quan sau khi hoàn tất đồng bộ hai chuyên đề mô phỏng `S1/S2`, bộ kiểm chuẩn vòng kín 20 câu, bản chốt **`v518`** (**`FLASHED_ON_STM32H723`**, `70/70` SIL+UBSan, **`8/8` LIVE HIL `COM8` PASS**, Bảng 5.1 & Bảng 6.3) và **`HMI v2.0`** (`18` tệp = `24.990 LOC`, `TOPP-RA V5b MeanT = 298,98 s`, Pytest **`144/144 PASS`**), đồ án ghi nhận năm hạng mục phát triển tiếp nối:

- **1. Nghiệm thu viết mực thật có cấp nguồn DC tủ `+54 VDC` và kiểm định `NACK = 11` non-bench (`PC0` HIGH):** Phiên đo Live Silicon **`v518`** (`FLASHED_ON_STM32H723`) đã xác thực toàn bộ đường truyền, `9/9` chế độ LQR (`44,0/45,0 µs`), `6/6` Shaper + `0x80`, `5/5` pha stream `3.259` PVT (`56–57 µs`, `max_step_err = 0`), `0x2A` (`60 µs`), `DMA1_Stream4` (`23,8 µs`), Dynamic PPR / Soft Limits (`0x34..0x37`) và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift) trên bo rời không tải (`PC0` E-STOP ở mức LOW nên `0x36/0x37` chạy `bench bypass 0x02`, non-bench bị khóa PL d E-STOP `NACK = 2`). Bước kế tiếp trên khung máy thật là kéo `PC0` E-STOP lên mức HIGH để xác thực trực tiếp nhánh `NACK = 11` (Soft Limits non-bench), rồi cấp nguồn DC tủ `+54 VDC` (áp dụng biên derating điều khiển `45 V`) + phanh `24 VDC` chạy thử tải cơ khí toàn cánh tay để đối chiếu thực nghiệm nét mực giấy giữa `v504 (0x07)` và `v518 (0x77)`.
- **2. Tích hợp tùy chọn `preprocess_calligraphy_d2` trong `HMI v2.0`:** Song hành bộ lập lịch mặc định **`TOPP-RA V5b`** (`MeanT = 298,98 s`) và hiệu chỉnh `J1-D` trên `v518` (`16/16` ô *strict per-case PeakVib* PASS, `0 xfailed`), bước tiếp theo là đưa thuật toán tiền xử lý 4 tầng đề xuất `preprocess_calligraphy_d2` (đã kiểm định độc lập in-RAM trên `20/20` câu & `34/34` chữ, giảm `T_PVT −10,30%`, bảo toàn Z-ramp chữ 1 nét và giữ đồng bộ `LQR_BRAKE_CAT1_ENA_HOLD_MS = 70`) thành nút gạt tùy chọn người dùng trong `HMI v2.0`.
- **3. Đo thực nghiệm đáp ứng tần số (FRF) và hiệu chuẩn $K_j^{-1}$ trên khung cơ khí thật:** Tinh chỉnh thực nghiệm bộ tần số riêng ($12{,}252 / 14{,}539 / 25{,}790\text{ Hz}$), độ mềm khớp $K_j^{-1}$ và ma sát LuGre bằng Impact Hammer Modal Test và giao thoa kế Laser, cập nhật nóng qua `CMD_VIB_CONFIG (0x32)` không cần biên dịch lại.
- **4. Kích hoạt bộ bám tần số riêng thích nghi trực tuyến (Online Regalia–Nehorai Adaptive Notch [17] & Adaptive EI):** Khai thác biên dự phòng CPU thực đo **`95,6%`** (**`44,0 µs tĩnh (max 45,0 µs)`** thực đo trực tiếp trên silicon `v518`, biên **`11,36× / 500 µs`**, kết hợp `DMA1_Stream4 = 23,8 µs`) để chạy mô hình thay thế 10 cơ sở kết hợp bám đỉnh tần số Regalia–Nehorai trực tuyến tại `1 kHz` khi tải đầu bút thay đổi.
- **5. Tích hợp cảm biến lực/mô-men cổ tay 6 trục (6-Axis F/T Sensor) và điều khiển trở kháng nét bút lỏng:** Kết hợp vòng vị trí – bù võng với điều khiển trở kháng lực ấn trục $Z$ nhằm điều tiết thanh đậm nét thư pháp tự nhiên và sinh quỹ đạo trực tiếp từ ảnh mẫu bằng học sâu.

---

# TÀI LIỆU THAM KHẢO

1. M. W. Spong, S. Hutchinson, and M. Vidyasagar, *Robot Modeling and Control*, 2nd ed. Hoboken, NJ, USA: John Wiley & Sons, 2020.
2. B. Siciliano, L. Sciavicco, L. Villani, and G. Oriolo, *Robotics: Modelling, Planning and Control*. London, U.K.: Springer-Verlag, 2009.
3. N. C. Singer and W. P. Seering, "Preshaping command inputs to reduce system vibration," *ASME Journal of Dynamic Systems, Measurement, and Control*, vol. 112, no. 1, pp. 76–82, Mar. 1990.
4. W. Singhose, W. Seering, and N. Singer, "Residual vibration reduction using vector diagrams to generate shaped inputs," *ASME Journal of Mechanical Design*, vol. 116, no. 2, pp. 654–659, Jun. 1994.
5. W. Singhose, "Command shaping for flexible systems: A review of the first 50 years," *International Journal of Precision Engineering and Manufacturing*, vol. 10, no. 4, pp. 153–168, Oct. 2009.
6. H. Pham and Q.-C. Pham, "A new approach to time-optimal path parameterization based on reachability analysis," *IEEE Transactions on Robotics*, vol. 34, no. 3, pp. 645–659, Jun. 2018.
7. B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*. Mineola, NY, USA: Dover Publications, 2007.
8. C. Canudas de Wit, H. Olsson, K. J. Åström, and P. Lischinsky, "A new model for control of systems with friction," *IEEE Transactions on Automatic Control*, vol. 40, no. 3, pp. 419–425, Mar. 1995.
9. Harmonic Drive Systems Inc., *CSF Series / HPG Series Gear Units Engineering Data & Technical Catalog (CSF-17-100-2UH, HPG-14A-21/33)*, Tokyo, Japan, 2024.
10. STMicroelectronics, *STM32H723xE/G Reference Manual (RM0468) & Datasheet (DS13313): 32-bit Arm Cortex-M7 550 MHz MCU with DP-FPU, CORDIC, FMAC, 1 MB Flash, 564 KB RAM*, Rev. 4, Geneva, Switzerland, 2024.
11. H. K. Khalil, *Nonlinear Systems*, 3rd ed. Upper Saddle River, NJ, USA: Prentice Hall, 2002.
12. A. Saltelli, P. Annoni, I. Azzini, F. Campolongo, M. Ratto, and S. Tarantola, "Variance based sensitivity analysis of model output. Design and estimator for the total sensitivity index," *Computer Physics Communications*, vol. 181, no. 2, pp. 259–270, Feb. 2010.
13. Leadshine Technology Co., Ltd., *HBS57 Easy Servo Drive Hardware Installation Manual (20 kHz FOC Closed-Loop Stepper Driver, 1000-Line / 4000-CPR Encoder)*, Shenzhen, China, 2023.
14. International Society of Automation (ISA), *ANSI/ISA-101.01-2015: Human Machine Interfaces for Process Automation Systems*, Research Triangle Park, NC, USA, 2015.
15. International Organization for Standardization (ISO), *ISO 13849-1:2023 — Safety of Machinery: Safety-Related Parts of Control Systems — Part 1: General Principles for Design (Performance Level d)*, Geneva, Switzerland, 2023.
16. International Organization for Standardization (ISO), *ISO 9283:1998 — Manipulating Industrial Robots: Performance Criteria and Related Test Methods*, Geneva, Switzerland, 1998.
17. P. A. Regalia, "An improved lattice-based adaptive IIR notch filter," *IEEE Transactions on Signal Processing*, vol. 39, no. 9, pp. 2124–2128, Sep. 1991.
18. Hồ sơ kỹ thuật SSOT Đồ án Tốt nghiệp Robot 6-DOF (kho mã nguồn dự án, 2026) — bản **`v518 Full Hybrid`** (**`FLASHED_ON_STM32H723`**, `ROBOT_APP_VERSION = 518u`, `550 MHz`, `42 °C`, `3,350 V`, `160.416 B` [`15,30%` Flash, `SHA256 1FF9BB5E...375CDA74`], `0E/0W -Werror`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**). Thực đo silicon `v518` đạt **`8/8` LIVE HIL `COM8` PASS** (`91,09 s` JSON / `91,39 s` pytest, `44,0/45,0 µs` tĩnh, `60 µs` `0x2A`, `56–57 µs` stream `3.259` PVT, `DMA1_Stream4 = 23,8 µs`, `0x34..0x37`, `3/3` chu kỳ ngắt `STOP` `0` drift), đồng bộ **`HMI v2.0` `18` tệp = `24.990 LOC`** (`TOPP-RA V5b MeanT = 298,98 s`, `12/12` FULL-BLIT `< 10 ms`, `FFT 3,86 ms`), `S1 = 11,06 s` và `S2 = 14,11 s` (`45/45` khóa khớp). Hồ sơ gồm: *`thong_so_robot_ctay_rb_new5.json` & `bang_thong_so_6khop.csv`*, *`ket_qua_phan_tich_lqr.json`*, *Pipeline Dao động `01..09` (`_vib_core.py`, `ket_qua_lyapunov_mc5000.json`, `ket_qua_vung_viet_225_frf.json`, `ket_qua_vong_backlash_lugre_iso9283.json`)*, *`firmware_v509_unified_ssot` (`thong_so_nhung_stm32.json`)*, *`optimization_20_phrases_results.json`*, *Kiểm toán PCB `robot6dof_shield` `40/40`*, *`hil_verification_results.json`* và *Pytest `144/144 PASS`*.
