# LỜI NÓI ĐẦU

Trong lĩnh vực tự động hóa và robot công nghiệp, bài toán điều khiển cánh tay robot 6 bậc tự do (6-DOF Articulated Manipulator) ứng dụng viết thư pháp đòi hỏi đồng thời độ chính xác động học cao và độ ổn định cơ khí xuất sắc dọc theo toàn bộ quỹ đạo nét chữ. Khác với tác vụ gắp – đặt thông thường, quá trình viết thư pháp liên tục bằng ngòi bút lông mềm (chiều dài cổ tay tới đầu bút $d_6 = 258{,}0\text{ mm}$) khuếch đại trực tiếp mọi rung động xoắn của hộp giảm tốc và sai số bước động cơ thành vệt gợn sóng, nhòe mực hoặc vọt lố tại các góc chuyển hướng.

Trên mô hình vật lý thật ($17{,}9933\text{ kg}$, $29$ chi tiết CAD, $6$ động cơ bước vòng kín `1.000 PPR`, $6$ driver `HBS57`, $5$ hộp giảm tốc `GT85C / SD64 / CSF-17-100-2UH / HPG-14A-33 / HPG-14A-21`), thực nghiệm ban đầu ghi nhận rõ **rung lắc ngang mạnh ở khớp đế K1** và **tiếng gằn "ặc ặc" ở khớp vai K2, khớp khuỷu K3**. Chuyên đề trình bày trọn chuỗi nghiên cứu đồng bộ 9 mô-đun (`01..09`) được tối ưu pipeline từ **`139,12 s → 11,06 s`** wall (**`11,87 s`** step_sum, tăng tốc `12,58×`, tái kiểm Đợt 5 `11,06 s` khớp **`45/45` khóa `S1 == S2`**). Lõi tính toán hợp nhất `_vib_core.py` (`−1.127 LOC`, `13/13` PNG `300 DPI`, `10/10` JSON `0 NaN/Inf`) loại bỏ hoàn toàn *skyhook* ảo, giữ đầy đủ phản lực **`−1,0·τ_el`** theo Định luật III Newton, đồng bộ `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` khớp `6/6` firmware `v518` và khử Oracle P2. Các nội dung trọng tâm gồm mô hình Spong, phổ Modal 6-DOF/12-DOF và biểu đồ Campbell; so sánh 7 phương án chống rung (PA1–PA7) trên 3 chữ thật (`A`, `Đ`, `X`); chứng minh ổn định Lyapunov/ISS (`4/4` tư thế + `8/8` đỉnh `100%` PASS, `ISS(1×) = 2,3635 mm`), Monte Carlo `5.000` mẫu (`89,06% < 0,15 mm`) + Sobol `7` yếu tố, cùng bản đồ `225` tư thế và FRF Bode `L_coll` (`T_d = 1,2 ms`). Chuyên đề khép kín chuỗi bù võng TCP – Backlash – LuGre – Parallel EKF – `Mode 1U` – `J1-D` trên firmware **`v504 → v518 Full Hybrid (0x77)`**. Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**) hoàn tất **`8/8` LIVE HIL `COM8` PASS (`91,39 s`)** với `WCET 0x77` **`44,0/45,0 µs`**, stream **`56–57 µs`** và **`DMA1_Stream4 = 23,8 µs`** (chi tiết Bảng 4.11–4.14), đồng bộ với `HMI v2.0` (`24.990 LOC`, `FFT 3,86 ms`, `TOPP-RA V5b MeanT = 298,98 s`, **`144/144 PASS`**) và PCB `40/40` chân.

---

# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT

Các ký hiệu toán học, thông số động lực học và chữ viết tắt chuyên ngành sử dụng thống nhất trong toàn bộ chuyên đề được tổng hợp tại Bảng 0.1.

**Bảng 0.1: Danh mục ký hiệu toán học và chữ viết tắt chính sử dụng trong thuyết minh**

| Ký hiệu / Viết tắt | Đơn vị / Loại | Ý nghĩa kỹ thuật |
| :--- | :---: | :--- |
| $q, \theta$ | $\text{rad}$ | Véc-tơ góc khớp phía khâu tải và véc-tơ góc rotor quy dẫn về đầu ra ($\theta_i = \theta_{m,i}/N_i$) |
| $M(q), C(q,\dot{q}), G(q)$ | $\text{kg}\cdot\text{m}^2, \text{N}\cdot\text{m}$ | Ma trận quán tính $6\times 6$, ma trận Coriolis–ly tâm và véc-tơ mô-men trọng lực |
| $J_{\text{arm},i}, J_{\text{link,eff}}$ | $\text{kg}\cdot\text{m}^2$ | Quán tính rotor quy dẫn ($N_i^2 J_{m,i}$, quy ước $J_{m,i} \equiv J_{r,i}$) và quán tính khâu hiệu dụng ($J_{\text{link,eff},6} = 2{,}0\times 10^{-6}$) |
| $r_{J,i}$ | — | Tỷ số lệch quán tính tải/rotor khớp $i$: $r_{J,i} = M_{ii}(q) / J_{\text{arm},i}$ |
| $K_{\text{gb}}, K_{\text{eff}}, k_{\text{eff,series}}$ | $\text{N}\cdot\text{m/rad}$ | Độ cứng xoắn thuần hộp số (`ks_gearbox`) và độ cứng nối tiếp toàn cụm trục–bích ($1/K_j^{-1}$) |
| $K_j, D_j, \zeta$ | $\text{N}\cdot\text{m/rad}, \text{N}\cdot\text{m}\cdot\text{s/rad}, \text{—}$ | Ma trận độ cứng khớp nối tiếp, giảm chấn kết cấu và hệ số tắt dần tỷ đối |
| $\Delta\varphi, \tau_{\text{el}}, \alpha_b$ | $\text{rad}, \text{N}\cdot\text{m}, \text{rad}$ | Góc xoắn đàn hồi hộp số ($\theta - q$), mô-men xoắn đàn hồi và nửa độ rơ khe hở |
| $\delta_Z, \kappa_d$ | $\text{mm}, \text{—}$ | Độ võng đàn hồi tĩnh đầu bút theo trục $Z$ và biên độ nhiễu chuẩn hóa ($\lVert u_d \rVert_\infty \le \kappa_d$) trong phân tích ISS |
| $f_k, f_{ar}, f_r$ | $\text{Hz}$ | Tần số riêng modal bậc $k$, tần số phản cộng hưởng và tần số cộng hưởng tự do 2 khối lượng |
| $f_{1,\text{J1}}, f_0$ | $\text{Hz}$ | Tần số riêng 1-DOF tách trục J1 và tần số cộng hưởng tự nhiên của động cơ bước mang tải |
| $N_i, \eta_i$ | — / % | Tỷ số truyền hộp giảm tốc khớp $i$: $(18, 70, 100, 33, 21, 1)$ và hiệu suất truyền động |
| $T_N, T_R, T_M$ | $\text{N}\cdot\text{m}$ | Mô-men định mức liên tục, mô-men đỉnh lặp lại (trần khóa cứng datasheet) và mô-men cực đại tức thời |
| $T_s, T_d, T_{\text{osc}}$ | $\text{s}$ | Chu kỳ lấy mẫu ($1{,}0\text{ ms}$), trễ vòng số tổng ($1{,}2\text{ ms}$) và chu kỳ tắt dần bộ tạo dạng xung ($T_{\text{osc}} = 81{,}669\text{ ms}$, ký hiệu $T_d$ ở Mục 2.5) |
| $Q, Q_{\text{notch}}$ | — | Ma trận trọng số trạng thái LQR ($Q$) và hệ số phẩm chất bộ lọc khía Biquad Notch ($Q_{\text{notch}} \in [0{,}5;\; 30{,}0]$, mặc định $4{,}5$) |
| $A_{\text{cl}}, \tau_g$ | — / $\text{ms}$ | Ma trận trạng thái hệ vòng kín rời rạc 24 trạng thái và trễ nhóm của bộ tạo dạng xung |
| $V(\omega, \zeta)$ | % | Hàm độ nhạy biên độ rung dư của bộ tạo dạng xung (*Input Shaper*) |
| $S_1, S_T$ | — | Chỉ số độ nhạy bậc một và độ nhạy toàn phần Sobol trong phân tích Monte Carlo |
| $\text{GM}, \text{PM}, \rho$ | $\text{dB}, \text{độ}, \text{—}$ | Biên dự trữ biên độ, biên dự trữ pha collocated và bán kính phổ vòng kín rời rạc |
| AT / CO / RMS | $\text{mm}$ | Độ chính xác đường đi, sai số đường viền phẳng và sai số căn quân phương theo ISO 9283 |
| CAD / DH / HMI / SSOT | Hệ thống | Mô hình cơ khí 3D, quy ước Denavit–Hartenberg, giao diện ISA-101 và nguồn chuẩn dữ liệu duy nhất |
| CRC / DMA / PVT / NACK | Giao thức | Mã kiểm lỗi CRC-16 (`0x29B1`), truy cập bộ nhớ trực tiếp, khung quỹ đạo PVT và mã từ chối khung lỗi |
| EKF | Viết tắt | Bộ lọc Kalman mở rộng song song (*Parallel Extended Kalman Filter*) ước lượng vận tốc – nhiễu |
| FOC | Viết tắt | Điều khiển dòng điện véc-tơ tựa từ thông 20 kHz bên trong Driver HBS57 (*Field-Oriented Control*) |
| FRF | Viết tắt | Hàm đáp ứng tần số (*Frequency Response Function*, $H(j\omega)$) đo đặc tính cộng hưởng |
| HIL / SIL | Viết tắt | Kiểm thử vòng kín phần cứng thật (*Hardware-in-the-Loop*) / kiểm thử mã C99 (*Software-in-the-Loop*) |
| ISS | Viết tắt | Ổn định từ đầu vào tới trạng thái (*Input-to-State Stability*) của hệ 24 trạng thái dưới nhiễu bị chặn |
| ITCM / DTCM | Bộ nhớ | Bộ nhớ kết nối chặt lệnh (64 KB) và dữ liệu (128 KB) không trễ trên STM32H723 |
| KTE | Viết tắt | Sai số truyền động động học tuần hoàn của hộp số Harmonic Drive (*Kinematic Transmission Error*) |
| LQR / LQI | Viết tắt | Bộ điều khiển toàn phương tuyến tính / có khâu tích phân (*Linear Quadratic Regulator / Integrator*) |
| LuGre | Mô hình | Mô hình ma sát động học lông bàn chải (*Lund–Grenoble*) mô phỏng dính–trượt và Stribeck |
| MAC / MKE | Viết tắt | Tiêu chuẩn đảm bảo dạng dao động (*Modal Assurance Criterion*) và tỷ trọng động năng modal |
| PA1–PA7 | Cấu hình | 7 phương án chống rung đối chiếu; PA7 chọn lọc gồm S-Curve + EI 5% + Biquad Notch + LQR-Encoder |
| PCB / LPF / ISR | Phần cứng | Mạch in 4 lớp SMT (`robot6dof_shield`), bộ lọc thông thấp và trình phục vụ ngắt thời gian thực |
| PL d | Chuẩn | Mức hiệu năng an toàn chức năng loại d theo ISO 13849-1 (E-STOP PC0, khóa phanh PB14) |
| PPR / CPR | $\text{xung/vòng}$ | Độ phân giải vi bước / đĩa quang ($1\,000\text{ PPR}$) và độ phân giải đếm quadrature $\times 4$ ($4\,000\text{ CPR}$) |
| TCP | Viết tắt | Điểm tác động đầu ngòi bút (*Tool Center Point*) trong không gian Descartes 3D |
| TOPP-RA / RMSE / MIMO | Thuật toán | Quy hoạch quỹ đạo tối ưu thời gian, sai số căn quân phương 3D và hệ đa vào – đa ra |
| WCET / DWT | µs / Phần cứng | Thời gian thực thi trường hợp xấu nhất đo bằng bộ đếm chu kỳ phần cứng DWT trên Cortex-M7 |
| ZV / ZVD / EI | Bộ lọc | Các bộ tạo dạng xung chống rung: *Zero Vibration*, *ZV Derivative* và *Extra-Insensitive* (5%) |

---

# CHƯƠNG 1: TỔNG QUAN BÀI TOÁN DAO ĐỘNG TRÊN CÁNH TAY ROBOT 6 BẬC TỰ DO VIẾT THƯ PHÁP

## 1.1. Đặt vấn đề và tính cấp thiết của phân tích dao động

Cánh tay robot 6-DOF viết thư pháp vận hành ở tầm với $R_{\text{TCP}} \approx 320\text{–}480\text{ mm}$ (duỗi tối đa $713{,}8\text{ mm}$) với bề rộng nét mực chỉ $0{,}5\text{–}2{,}0\text{ mm}$. Độ đàn hồi tập trung tại hộp giảm tốc và mặt bích kết hợp hệ số cản nhỏ ($\zeta \approx 0{,}035$) làm các kích thích gần dải mode thấp ($7{,}9\text{–}26\text{ Hz}$) gây rung dư kéo dài gần $1\text{ s}$ và sai lệch nét chữ nhiều milimét. Do hệ ghép đồng thời ba loại hộp số (`GT85C`, `SD64`, `CSF-17-100-2UH` / `HPG-14A`) cùng driver `HBS57` (FOC nội $20\text{ kHz}$), bài toán triệt rung đòi hỏi mô hình hóa động lực học chuẩn từ CAD/datasheet để lý giải tận gốc hiện tượng thực nghiệm và chọn bộ điều khiển bền vững theo tư thế, đủ nhẹ cho vòng ngắt $1\text{ kHz}$ trên `STM32H723ZGT6`.

---

## 1.2. Đặc tả kết cấu vật lý thật và thông số phần cứng chính hãng

### 1.2.1. Cấu trúc khối lượng, quán tính và độ cứng quy đổi 6 khớp

Mô hình cơ khí chuẩn của robot (`canh_tay_robot_6dof.SLDASM` / `thong_so_robot_ctay_rb_new5.json`) gồm đúng **$29$ chi tiết vật lý** với tổng khối lượng **$17{,}9933\text{ kg}$**: đế cố định Link 0 nặng $1{,}2641\text{ kg}$ và $6$ khâu chuyển động Link 1..6 nặng $16{,}7292\text{ kg}$ (gồm $15$ chi tiết gia công hợp kim nhôm **Al 6061-T6** có $\rho = 2700\text{ kg/m}^3$, $E = 68{,}9\text{ GPa}$, $\nu = 0{,}33$, $\sigma_y = 276\text{ MPa}$, nặng $5{,}2213\text{ kg}$; và $14$ thiết bị mua ngoài nặng $12{,}7720\text{ kg}$). Sai số khớp nối hình học giữa tọa độ TCP trên CAD và mô hình Denavit–Hartenberg hiệu chuẩn đạt $0{,}00676\text{ mm}$, và sai số bảo toàn tính thụ động ma trận Coriolis đạt $1{,}322 \times 10^{-12}\text{ W}$.

Tại mỗi khớp $i$, độ cứng xoắn tổng hiệu dụng $K_{\text{eff},i}$ được xác định từ $3$ phần tử đàn hồi mắc nối tiếp gồm hộp giảm tốc ($K_{\text{gb},i}$), cụm mặt bích – gá lắp cơ khí ($K_{\text{flange},i}$) và độ cứng điện từ quy đổi đầu ra của động cơ ($K_{\text{em},i} = N_i^2 N_r \tau_{h,i}$):

$$
\frac{1}{K_{\text{eff},i}} = \frac{1}{K_{\text{gb},i}} + \frac{1}{K_{\text{flange},i}} + \frac{1}{K_{\text{em},i}} \tag{1.1}
$$

Bảng 1.1 tổng hợp đầy đủ các thông số cơ lý, quán tính, độ cứng tổng và tỷ số lệch quán tính $r_{J,i} = M_{ii}(q) / J_{\text{arm},i}$ được trích xuất trực tiếp từ mô-đun động lực học 6-DOF (`01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc/bang_thong_so_6khop.csv`).

**Bảng 1.1: Thông số khối lượng, quán tính, độ cứng nối tiếp và tỷ số lệch quán tính 6 khớp robot 6-DOF**

| Khớp ($N_i$) | $m_i$ (kg) / $J_{\text{arm},i}$ ($\text{kg}\cdot\text{m}^2$) | $M_{ii}$ Home / Viết / Duỗi ($\text{kg}\cdot\text{m}^2$) | $r_{J,i}$ (Viết / Duỗi) | $K_{\text{gb}}$ / $K_{\text{eff}}$ ($\text{N·m/rad}$) | Cản $b_i$ ($\text{N·m·s/rad}$) / $\tau_c$ ($\text{N·m}$) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** (18) | 7,5042 / 0,018050 | 0,8026 / 1,1236 / 2,6636 | **62,25 / 147,57** | 12.000 / **6.673,2** | 1,85 / 0,48 |
| **J2** (70) | 1,0470 / 0,346920 | 1,3877 / 1,1926 / 2,3113 | 3,44 / 6,66 | 48.129 / **12.871,0** | 4,20 / 1,85 |
| **J3** (100) | 4,7463 / 0,597000 | 0,5202 / 0,5391 / 0,5202 | 0,90 / 0,87 | 11.500 / **8.388,8** | 3,10 / 1,42 |
| **J4** (33) | 2,3141 / 0,056628 | 0,0214 / 0,0207 / 0,0214 | 0,37 / 0,38 | 4.700 / **3.881,0** | 0,68 / 0,36 |
| **J5** (21) | 1,0767 / 0,022932 | 0,0106 / 0,0106 / 0,0106 | 0,46 / 0,46 | 4.700 / **3.560,0** | 0,32 / 0,24 |
| **J6** (1) | 0,0409 / 0,000028 | 0,000002 / 0,000002 / 0,000002 ($J_{\text{link,eff},6}$) | 0,07 / 0,07 | $\infty$ / **59,21** | 0,015 / 0,012 |

> [!IMPORTANT] Phát hiện vật lý cốt lõi về khớp đế K1 từ Bảng 1.1
> Tỷ số lệch quán tính $r_{J,1} = M_{11}/(N_1^2 J_{m,1})$ tại khớp đế K1 tăng vọt từ **$44{,}46$** (tư thế Home) lên **$62{,}25$** (tâm vùng viết) và chạm ngưỡng cực đoan **$147{,}57$** khi duỗi cần cực đại ($R = 714\text{ mm}$), vượt xa ngưỡng ổn định $5\text{–}10$ của hệ truyền động servo! Trong khi đó, phép kiểm chứng ngược $J_{\text{in},i} = J_{\text{arm},i}/N_i^2$ khớp chặt chẽ với datasheet rotor của cả $6$ động cơ (`520`, `690`, `480 + 79 wave generator`, `280 g·cm²`). Riêng với khớp truyền trực tiếp J6 ($1:1$), quán tính khâu đầu bút hiệu dụng $J_{\text{link,eff},6} = 2{,}0 \times 10^{-6}\text{ kg}\cdot\text{m}^2$ (`0,000002`) cho tỷ số nhất quán $r_{J,6} = 0{,}000002 / 0{,}000028 = 0{,}07$ theo công thức đầu mục, tách bạch với tổng quán tính trục tại Home $M_{\text{Home},6} = J_{\text{rot},6} + J_{\text{link,eff},6} = 0{,}000028 + 0{,}000002 = 0{,}000030\text{ kg}\cdot\text{m}^2$ dùng trong bài toán Riccati. Đồng thời, cần phân biệt minh bạch giữa độ cứng xoắn hộp số đơn thuần `ks_gearbox` trong tệp tiêu đề `.h` (`[9.500; 18.500; 6.850; 4.800; 3.900; 1.500] N·m/rad`) với độ cứng nối tiếp hiệu dụng toàn cụm trục – bích `k_eff_series` ($1/K_j^{-1} = [6.673{,}2;\; 12.871{,}0;\; 8.388{,}8;\; 3.881{,}0;\; 3.560{,}0;\; 59{,}21]\text{ N·m/rad}$) dùng cho tính toán modal và bù võng tĩnh TCP.

### 1.2.2. Bảng thông số phần cứng đối chiếu từ Datasheet nhà sản xuất

Toàn bộ thông số cơ – điện của hộp giảm tốc, động cơ bước vòng kín, driver `HBS57` và vi điều khiển `STM32H723ZGT6` đã được đối chiếu trực tiếp từ catalog nhà sản xuất (Harmonic Drive LLC/SE [6], Li-Ming & ServoBox [7], Leadshine / YAKO / Rtelligent / JMC [8], STMicroelectronics [9]) tại Bảng 1.2 và Bảng 1.3.

**Bảng 1.2: Thông số kỹ thuật chính hãng của 5 hộp giảm tốc và trục truyền động trực tiếp J6**

| Khớp · Mã hiệu chuẩn (Hãng) | Kết cấu & Tỷ số | Độ cứng xoắn Datasheet ($\text{N·m/rad}$) | Khe hở / Lost Motion ($\text{arcmin}$) | Mô-men định mức / $T_R$ / Tức thời ($\text{N·m}$) | Hiệu suất $\eta$ (%) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **J1** · Li-Ming **GT85C** [7] | Bàn xoay hành tinh 1 cấp DIN 6 + bạc đạn chéo ($18:1$) | $\sim 1{,}2\times 10^4$ (kèm bích $K_{\text{eff}}=6{,}67\times 10^3$) | Backlash $\le 1$; Lost $\le 2$ | $T_R = 22{,}5$; lặp lại $\pm 10\text{ arcsec}$ | $> 98\%$ |
| **J2** · ServoBox **SD64** [7] | Hành tinh răng nghiêng 2 cấp mặt bích ($70:1$) | $3{,}78\text{–}5{,}16\times 10^4$ ($11\text{–}15\text{ N·m/}'$) | P0 $\le 5$; P1 $\le 7\text{–}9$; P2 $\le 9\text{–}12$ | $T_R = 128{,}0$ (chuẩn SSOT đồng bộ `thong_so_robot.py` & `lqr_enc_vib.c`) | $\ge 94\%$ |
| **J3** · Harmonic **CSF-17-100-2UH** (`-2XH`) [6] | Sóng biến dạng vỏ kín + bạc đạn chéo ($100:1$, $0{,}68\text{ kg}$) | $K_1=1{,}0\times 10^4$ ($T\le 3{,}9$); $K_2=1{,}4\times 10^4$ ($T\le 12$); $K_3=1{,}6\times 10^4$ | Backlash $0$; Lost $\le 1{,}5$ | $T_N=24$ / $T_A=39$ / $T_R=54{,}0$ / $T_M=108$ | $85\text{–}90\%$ |
| **J4** · Harmonic **HPG-14A-33** [6] | Hành tinh vòng đàn hồi ($33:1$, $0{,}8\text{ kg}$) | $K_1 = 0{,}47\times 10^4$; $K_m = 3{,}0\times 10^4$ | $< 3$ (BL3) / $< 1$ (BL1) | $T_N=10$ / $T_A=20$ / $T_R=30{,}0$ / $T_M=63$ | $\ge 90\%$ |
| **J5** · Harmonic **HPG-14A-21** [6] | Hành tinh vòng đàn hồi ($21:1$, $0{,}8\text{ kg}$) | $K_1 = 0{,}47\times 10^4$; $K_m = 3{,}0\times 10^4$ | $< 3$ (BL3) / $< 1$ (BL1) | $T_N=8{,}8$ / $T_A=17$ / $T_R=30{,}0$ ($\tau_{\text{cap}}=26{,}5$) / $T_M=63$ | $\ge 90\%$ |
| **J6** · Direct Drive | Truyền thẳng trục Ø8 mm ($1:1$) | Điện từ $K_{\text{em}} = 60\text{ N·m/rad}$ | $0$ | $T_R = 0{,}85$ (động cơ giữ $1{,}2\text{ N·m}$) | $100\%$ |

**Bảng 1.3: Thông số động cơ bước vòng kín, Driver HBS57, STM32H723ZGT6 và chuẩn an toàn**

| Thành phần | Mã hiệu / Cấu hình | Thông số điện – cơ chuẩn Datasheet | Đặc tính động lực học & An toàn |
| :--- | :--- | :--- | :--- |
| Động cơ J1 | YAKO **YK257EC80E1** [8] | NEMA 23, $T_h = 2{,}2\text{ N·m}$, $I = 5\text{ A}$, $R = 0{,}40\ \Omega$, $L = 2{,}0\text{ mH}$, $J_{m,1} = 520\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1\,000\text{ PPR}$ ($4\,000\text{ CPR}$ quadrature ×4), bước $1{,}8^\circ$ |
| Động cơ J2 | Rtelligent **60AM30ED** [8] | NEMA 24, $T_h = 3{,}0\text{ N·m}$, $I = 5\text{ A}$, $R = 0{,}50\ \Omega$, $L = 2{,}2\text{ mH}$, $J_{m,2} = 690\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1\,000\text{ PPR}$ ($4\,000\text{ CPR}$), chịu tải trọng lực vai |
| Động cơ J3..J5 | JMC **57J1880EC-1000** [8] | NEMA 23, $T_h = 2{,}0\text{ N·m}$, $I = 5\text{ A}$, $R = 0{,}36\ \Omega$, $L = 0{,}7\text{–}1{,}4\text{ mH}$, $J_{m,3..5} = 480\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1\,000\text{ PPR}$ ($4\,000\text{ CPR}$), tương đương họ `57HSE2.2N/3N` |
| Động cơ J6 | YAKO **YK257EC56E1** [8] | NEMA 23, $T_h = 1{,}2\text{ N·m}$, $I = 4\text{–}5\text{ A}$, $R = 0{,}43\ \Omega$, $L = 1{,}4\text{–}1{,}8\text{ mH}$, $J_{m,6} = 280\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1\,000\text{ PPR}$ ($4\,000\text{ CPR}$), dẫn động trực tiếp $1:1$ |
| Driver 6 trục | Leadshine **HBS57** [8] | DSP 32-bit, nguồn $16\text{–}70\text{ VDC}$ (chạy thực $45\text{–}54\text{ VDC}$), đỉnh $8\text{ A}$, xung max $200\text{ kHz}$ | Vòng FOC nội 50 µs ($20\text{ kHz}$); DIP `4000 PPR`: `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`; mô-men phẳng tới $500\text{ RPM}$, định mức $1\,000\text{ RPM}$ |
| Vi điều khiển | **STM32H723ZGT6** [9] | ARM Cortex-M7 $550\text{ MHz}$, DP-FPU, L1 Cache $32+32\text{ KB}$, $564\text{ KB}$ SRAM ECC ($64\text{ KB}$ ITCM / $128\text{ KB}$ DTCM) | Tăng tốc phần cứng **CORDIC** & **FMAC**; $6$ Timer Quadrature Encoder (`TIM1..4, 23, 24`); phát xung `TIM8 + DMA1 → BSRR` không jitter |
| An toàn & `HMI v2.0` | **ISA-101** & **ISO 13849 PL d** [10] | **`HMI v2.0` `18` tệp = `24.990 LOC`** (`−46,1%` từ `46.355`; **`0` Check/Radio/MenuChk**, `Segoe UI 10pt`, nút **`ĐẶT GỐC`**, `144 DPI @ 1280×720 0 px`, `12/12` FULL-BLIT `< 10 ms`, **`FFT 3,86 ms`**, `3/3` `DoThiKhop < 10 ms`, **LOESS `≤ 4,00 MB`**, `FK(IK) = 2,81×10⁻¹⁶ m`, **`TOPP-RA V5b MeanT = 298,98 s`**); import **`protocol 2,76 ms`**, `trajectory 94,63 ms`, **`realtime_gon 48,04 ms`**, `views 7,49 ms` | Phanh `24 VDC` Fail-Safe `PB14` (**`35 / 50 / 70 ms`**, `140u` giữ stator, `SIL-24`, đọc ngược `GPIOB->IDR`); `PC0` không bị `bypass_alarm` che; NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, `5+1` Fault Handlers `0 B` stack, `0 BSy/BRy` & `0` DIR setup (`60.000` slot) + `catchup_held_ticks[6]` + cờ `FAULT_ENC_BIT 0x80` |

---

## 1.3. Chẩn đoán minh bạch 5 nhóm sai lệch trọng yếu tác động trực tiếp đến dao động (trích từ `DISC-01..08`)

Kiểm toán chéo toàn dự án (`00_chuan_thong_so_va_bo_cuc.json`) ghi nhận $8$ sai lệch giữa bản nháp cũ (`bản nháp.docx`), hồ sơ CAD (`new5.json`), mã nguồn Python (`thong_so_robot.py`) và datasheet hãng. Bảng 1.4 trích gọn **$5$ sai lệch tác động trực tiếp đến phổ tần số riêng, biên độ cộng hưởng và giới hạn mô-men dao động (`DISC-01, 03, 04, 06, 08`)**; đầy đủ cả $8$ mục (gồm `DISC-02` vi bước `4000 PPR`, `DISC-05` biên $q_2 \in [30^\circ, 130^\circ]$ và `DISC-07` mã hộp số `HPG-14A-33`) được lập bảng chi tiết tại **Bảng 1.4 (Chuyên đề LQR)** và **Bảng 1.2 (Thuyết minh Tổng hợp)**.

**Bảng 1.4: Danh mục 5 nhóm sai lệch thông số trọng yếu tác động trực tiếp đến mô phỏng dao động (trích từ `DISC-01..08`)**

| Mã | Mức độ | Sai lệch phát hiện qua kiểm toán chéo | Quy chuẩn thống nhất áp dụng trong chuyên đề dao động |
| :---: | :---: | :--- | :--- |
| **DISC-01** | Cao | 3 bộ DH lịch sử: bản nháp cũ (`130/320/360/136 mm`), CAD `new5` (`131/330/365/258,6148 mm`) và hiệu chuẩn thực tế (`134/330/373/258,0 mm`); dòng 275 `thong_so_robot.py` đã vá chuẩn. | Dùng bộ DH vận hành thực tế `d=(134, 0, 0, 373, 0, 258)`, `a=(55, 330, 0, 0, 0, 0) mm` (`cad_to_dh_err = 0,00676 mm`) đối chiếu CAD tham chiếu; bỏ hoàn toàn bộ `136 mm` cũ. |
| **DISC-03** | Cao | Trần `tau_limit_nm` JSON cũ (J3 `110 N·m`, J4 `41,5 N·m`) vượt giới hạn datasheet `CSF-17-100` ($T_R=54\text{ N·m}$) và `HPG-14A-33` ($T_R=30\text{ N·m}$). | Khóa cứng theo SSOT firmware `v509`–`v518`: $T_R = [22{,}5;\; 128{,}0;\; 54{,}0;\; 30{,}0;\; 30{,}0;\; 0{,}85]\text{ N·m}$, $\tau_{\text{cap}}$ J5 $= 26{,}5\text{ N·m}$ (trần `25%` LuGre J5 $= 6{,}625\text{ N·m}$). |
| **DISC-04** | Cao | Ở $4000\text{ PPR}$, trần DDA $50\text{ kHz}$ kẹp tại $12{,}5\text{ rps}$ ($750\text{ RPM}$, J3 $45^\circ/\text{s}$), thấp hơn J3 $13{,}9\text{ rps}$ (`55,6 kHz`); preset cũ `50/125 rps` (`7500 RPM`) phi vật lý. | Áp dụng trần DDA $12{,}5\text{ rps}$ (`50 kHz`) hoặc PVT $50\text{ rps}$ (`200 kHz`) trong vùng nguồn an toàn $45\text{–}54\text{ VDC}$. |
| **DISC-06** | Trung bình | Khác biệt giữa `HARMONIC_F_NOM_HZ = 16,60 Hz`, bản nháp (`6,56 / 7,92 Hz`) và mô hình 6-DOF có $K_{\text{eff}}$ nối tiếp (`7,96–13,56 Hz`). | Phân tách rõ: `16,60 Hz` là tần số cục bộ J3 (`CSF-17` vùng $K_1\text{–}K_2$: `15,06–17,82 Hz`), còn `7,96–13,56 Hz` là Mode 1 toàn cánh tay 6-DOF theo tư thế. |
| **DISC-08** | Thấp | CAD `new5` gồm $29$ chi tiết ($2$ cụm phanh $0{,}4\text{ kg}$, $17{,}9933\text{ kg}$), bản nháp cũ ghi $24$ chi tiết và PCB cũ $212\times 158\text{ mm}$. | Thống nhất $29$ chi tiết ($17{,}9933\text{ kg}$), phanh `PB14` (`70 ms`, ca kiểm thử `SIL-24`) và bo 4 lớp SMT `robot6dof_shield` (`99,1 × 99,1 mm`, Mục 4.7). |

---

## 1.4. Hiện tượng dao động thực nghiệm trên mô hình thật (Rung lắc K1 & Kêu "ặc ặc" K2/K3)

Thực nghiệm vận hành ban đầu trên mô hình thật ghi nhận rõ hai nhóm biểu hiện cơ học:
- **Rung lắc ngang biên độ lớn ở khớp đế K1:** Khi cánh tay quay quanh trục đứng $Z_0$ ở trạng thái vươn ra bàn viết, thân máy lắc mạnh lúc khởi động và dao động dư kéo dài gần $1\text{ s}$ sau khi dừng. Nguyên nhân gốc đến từ độ lệch quán tính khổng lồ $r_{J,1} = 62{,}25\text{–}147{,}57$ đi cùng độ cứng nối tiếp thấp ($K_{\text{eff},1} = 6\,673{,}2\text{ N·m/rad}$), kéo tần số riêng xoay thân xuống còn $7{,}96\text{–}12{,}25\text{ Hz}$ và tần số cộng hưởng bước tụt xuống $18{,}35\text{–}28{,}12\text{ Hz}$.
- **Hiện tượng kêu "ặc ặc" và gằn cơ khí ở K2 và K3:** Khi chạy chậm ở tốc độ viết ($1\text{–}3{,}5^\circ/\text{s}$) hoặc đổi tốc đột ngột, K2 và K3 phát tiếng gằn nhịp lặp do bốn cơ chế cộng hưởng đồng thời:
  1. Tần số cộng hưởng bước $f_0$ của K2 ($109{,}97\text{ Hz}$) và K3 ($149{,}32\text{ Hz}$) rơi trúng vùng trung tần $80\text{–}200\text{ Hz}$ tại $1{,}0\text{–}3{,}4^\circ/\text{s}$, khuếch đại mạnh ở vi bước thô $400\text{ PPR}$ (gợn mô-men $38{,}27\%\,T_h$);
  2. Va đập khe hở $7\text{ arcmin}$ của hộp số `SD64` (K2) kết hợp dính–trượt (Stick-Slip) do $\tau_s = 2{,}96 > \tau_c = 1{,}85\text{ N·m}$;
  3. Sóng hài sai số động học KTE bậc $2\times$ và $4\times$ trên `CSF-17-100` (K3) đánh trúng Mode 2 ($14{,}54\text{ Hz}$) và Mode 3 ($25{,}79\text{ Hz}$);
  4. Xung độ giật (jerk) từ quy luật hình thang hoặc truyền lệnh gián đoạn.

---

# CHƯƠNG 2: CƠ SỞ LÝ THUYẾT MÔ HÌNH HÓA DAO ĐỘNG VÀ PHƯƠNG PHÁP CHỐNG RUNG

## 2.1. Mô hình khớp đàn hồi 2 khối lượng (Spong) và độ cứng phi tuyến 3 đoạn hộp số sóng

Theo mô hình khớp đàn hồi kinh điển của **Spong (1987)** [1], mỗi khớp quay thứ $i$ được mô tả bằng hai tọa độ độc lập: góc phía khâu tải $q_i$ ($\text{rad}$) và góc rotor quy đổi về đầu ra $\theta_i = \theta_{m,i}/N_i$ ($\text{rad}$), liên kết qua độ cứng xoắn nối tiếp $K_j \equiv K_{\text{eff}}$ ($\text{N·m/rad}$) từ (1.1) và giảm chấn kết cấu $D_j$ ($\text{N·m·s/rad}$):

$$
J_L \ddot{q} + D_L \dot{q} + K_j (q - \theta) + D_j (\dot{q} - \dot{\theta}) = -\tau_{\text{ext}} \tag{2.1}
$$

$$
J_{m,\text{ref}} \ddot{\theta} + B_{m,\text{ref}} \dot{\theta} - K_j (q - \theta) - D_j (\dot{q} - \dot{\theta}) = N \eta \tau_m \tag{2.2}
$$

trong đó $J_L, D_L$ là quán tính ($\text{kg}\cdot\text{m}^2$) và cản nhớt phía tải; $J_{m,\text{ref}} = N^2 J_m$, $B_{m,\text{ref}}$ là quán tính và cản rotor quy dẫn; $\tau_{\text{ext}}, \tau_m$ ($\text{N·m}$) là mô-men ngoại lực và mô-men trục động cơ; $\eta$ là hiệu suất hộp số. Hệ (2.1)–(2.2) đặc trưng bởi tần số phản cộng hưởng ($f_{ar}$) và tần số cộng hưởng tự do 2 khối lượng ($f_r$):

$$
f_{ar} = \frac{1}{2\pi}\sqrt{\frac{K_j}{J_L}}, \qquad f_r = \frac{1}{2\pi}\sqrt{K_j\left(\frac{1}{J_L} + \frac{1}{J_{m,\text{ref}}}\right)} = f_{ar}\sqrt{1 + r_J} \tag{2.3}
$$

Trên khớp khuỷu K3 dùng hộp số sóng **Harmonic Drive `CSF-17-100-2UH`** [6], đặc tuyến mô-men xoắn đàn hồi $\tau_{\text{el}}(\Delta\varphi)$ với $\Delta\varphi = \theta - q$ tuân theo quy luật phi tuyến 3 đoạn đối xứng kèm trễ năng lượng (hysteresis):

$$
\tau_{\text{el}}(\Delta\varphi) = \begin{cases} K_1 \Delta\varphi, & |\Delta\varphi| \le \varphi_1 \\ \operatorname{sgn}(\Delta\varphi)\left[T_1 + K_2(|\Delta\varphi| - \varphi_1)\right], & \varphi_1 < |\Delta\varphi| \le \varphi_2 \\ \operatorname{sgn}(\Delta\varphi)\left[T_2 + K_3(|\Delta\varphi| - \varphi_2)\right], & |\Delta\varphi| > \varphi_2 \end{cases} \tag{2.4}
$$

trong đó theo datasheet chính hãng: $T_1 = 3{,}9\text{ N·m}$, $K_1 = 1{,}0\times 10^4\text{ N·m/rad}$ ($\varphi_1 = 0{,}39\text{ mrad}$), $T_2 = 12{,}0\text{ N·m}$, $K_2 = 1{,}4\times 10^4\text{ N·m/rad}$ ($\varphi_2 = 0{,}97\text{ mrad}$), và $K_3 = 1{,}6\times 10^4\text{ N·m/rad}$.

---

## 2.2. Phương trình Euler–Lagrange 6-DOF/12-DOF, bài toán trị riêng và chỉ số MAC

Mở rộng mô hình Spong cho toàn bộ tay máy 6 bậc tự do với véc-tơ tọa độ khâu $q \in \mathbb{R}^6$ và véc-tơ tọa độ rotor quy đổi $\theta \in \mathbb{R}^6$, áp dụng phương trình Euler–Lagrange thu được hệ động lực học ghép nối $12$ bậc tự do ($24$ trạng thái):

$$
M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + D_L \dot{q} + \tau_f(\dot{q}) + K_j (q - \theta) + D_j (\dot{q} - \dot{\theta}) = 0 \tag{2.5}
$$

$$
J_m \ddot{\theta} + B_m \dot{\theta} - K_j (q - \theta) - D_j (\dot{q} - \dot{\theta}) = \tau_m \tag{2.6}
$$

trong đó $J_m, B_m$ là các ma trận đường chéo quán tính và cản rotor quy đổi, $\tau_m \in \mathbb{R}^6$ ($\text{N·m}$) là véc-tơ mô-men động cơ quy dẫn về phía khớp ($N\eta\tau_{\text{mot}}$). Tuyến tính hóa (2.5) quanh tư thế $q_0$ (với $\delta q = q - q_0$, $K_{\text{eff}}(q_0) = K_j + (\partial G/\partial q)|_{q_0}$) và đặt $\delta q(t) = \phi e^{j\omega t}$ dẫn về **bài toán trị riêng tổng quát**:

$$
\left(K_{\text{eff}}(q_0) - \omega_k^2 M(q_0)\right)\phi_k = 0, \qquad f_k(q_0) = \frac{\omega_k(q_0)}{2\pi}, \qquad k = 1, \dots, 6 \tag{2.7}
$$

Tỷ trọng động năng modal của khớp $j$ trong dạng dao động riêng thứ $k$ (Modal Kinetic Energy – MKE) và mức độ tương quan dạng dao động giữa hai cấu hình khác nhau (Modal Assurance Criterion – MAC [5]) được xác định bởi:

$$
\text{MKE}_{k,j} = \frac{\phi_{k,j}\sum_{m=1}^{6} M_{jm}\phi_{k,m}}{\phi_k^T M \phi_k} \times 100\%, \qquad \operatorname{MAC}(\phi_i, \psi_j) = \frac{\left|\phi_i^T \psi_j\right|^2}{\left(\phi_i^T \phi_i\right)\left(\psi_j^T \psi_j\right)} \tag{2.8}
$$

---

## 2.3. Mô hình dầm đàn hồi Euler–Bernoulli cho khâu nhôm 6061-T6

Để kiểm chứng xem có thể bỏ qua độ uốn liên tục của thân khâu nhôm Al 6061-T6 hay không, hai khâu dài chính (Link 2 dài $L_2 = 0{,}330\text{ m}$ mang tải đầu mút $M_{\text{tip},2} = 8{,}178\text{ kg}$; Link 3 dài $L_3 = 0{,}373\text{ m}$ mang tải đầu mút $M_{\text{tip},3} = 3{,}432\text{ kg}$) được mô hình hóa theo phương trình dầm công-xôn **Euler–Bernoulli**:

$$
E I \frac{\partial^4 w(x,t)}{\partial x^4} + \rho A \frac{\partial^2 w(x,t)}{\partial t^2} = 0, \qquad f_{\text{beam},r} = \frac{\lambda_r^2}{2\pi L^2}\sqrt{\frac{E I}{\rho A}} \tag{2.9}
$$

với nghiệm trị riêng $\lambda_r$ thỏa phương trình siêu việt có khối lượng đầu mút ($\mu = M_{\text{tip}} / m_{\text{beam}}$):

$$
1 + \cos\lambda\cosh\lambda + \mu\lambda\left(\cos\lambda\sinh\lambda - \sin\lambda\cosh\lambda\right) = 0 \tag{2.10}
$$

và độ cứng góc uốn tương đương $k_{\text{beam},\theta} = 3EI/L$. Kết quả giải số (trình bày chi tiết tại Chương 3) chứng minh tần số uốn bậc 1 của thân nhôm vượt trên $110\text{ Hz}$ và độ mềm thân khâu chỉ chiếm $2{,}68\text{–}3{,}29\%$, khẳng định $> 96{,}7\%$ biến dạng đàn hồi nằm tại khớp và hộp giảm tốc.

---

## 2.4. Cơ chế cộng hưởng động cơ bước, sóng hài KTE, khe hở và ma sát Stribeck/LuGre

1. **Tần số cộng hưởng bước cơ bản của động cơ bước lai 2 pha** ($N_r = 50$ cặp cực, bước đủ $1{,}8^\circ$):
$$
f_{0,i} = \frac{1}{2\pi}\sqrt{\frac{N_r \tau_{h,i}}{J_{m,i} + M_{ii}(q)/N_i^2}} \tag{2.11}
$$
Khi tần số xung bước trùng $f_0$ hoặc bán hài $f_0/2$ (đặc biệt trong dải trung tần $80\text{–}200\text{ Hz}$), độ gợn mô-men bước dạng răng cưa $\Delta\tau_{\text{step}} \approx T_h \sin(\pi / m_{\mu})$ (với $m_{\mu} = \text{PPR}/200$ là hệ số vi bước) kích thích rung động dữ dội. Tăng vi bước từ $400\text{ PPR}$ ($m_\mu = 2$) lên $4000\text{ PPR}$ ($m_\mu = 20$) làm giảm biên độ gợn mô-men đi $9{,}74$ lần ($\approx -19{,}78\text{ dB}$).

2. **Sóng hài sai số truyền động động học KTE** của hộp số sóng Harmonic Drive và hành tinh theo góc trục motor $\theta_m$:
$$
\theta_{\text{KTE}}(\theta_m) = A_1 \sin(2\theta_m + \varphi_1) + A_2 \sin(4\theta_m + \varphi_2) \tag{2.12}
$$
kích thích các bậc $2\times$ và $4\times$ tốc độ quay trục motor $f_m$ (cộng bậc từ trường $50\times$ và bước đủ $200\times$ trên biểu đồ Campbell).

3. **Vùng chết khe hở hộp số (`SD64`, `HPG-14A`, `GT85C`, với nửa góc rơ $\alpha_b$ [$\text{rad}$]) và ma sát động học Stribeck/LuGre [4]** (độ võng lông chải $z_i$ [$\text{rad}$], độ cứng $\sigma_{0,i}$ [$\text{N·m/rad}$], giảm chấn $\sigma_{1,i}$ và ma sát nhớt $b_i \equiv b_{v,i}$ [$\text{N·m·s/rad}$]):
$$
\tau_{\text{bl}}(\Delta\varphi, \Delta\dot{\varphi}) = \begin{cases} K_j(\Delta\varphi - \alpha_b) + D_j \Delta\dot{\varphi}, & \Delta\varphi > \alpha_b \\ 0, & |\Delta\varphi| \le \alpha_b \\ K_j(\Delta\varphi + \alpha_b) + D_j \Delta\dot{\varphi}, & \Delta\varphi < -\alpha_b \end{cases} \tag{2.13}
$$

$$\dot{z}_i = \dot{q}_i - \frac{\sigma_{0,i}\,|\dot{q}_i|}{g_i(\dot{q}_i)} z_i, \qquad \tau_{f,i} = \sigma_{0,i} z_i + \sigma_{1,i}\dot{z}_i + b_i \dot{q}_i \tag{2.14a}$$

$$g_i(\dot{q}_i) = \tau_{c,i} + (\tau_{s,i} - \tau_{c,i})\exp\left[-\left(\frac{\dot{q}_i}{v_{s,i}}\right)^2\right] \tag{2.14b}$$

---

## 2.5. Lý thuyết tạo dạng xung khử rung dư (Input Shaping: ZV, ZVD, EI, 2-Mode)

Input Shaping (Singer & Seering, 1990 [2]) thực hiện tích chập lệnh gốc $r(t)$ với chuỗi xung chuẩn hóa $S(t) = \sum_{i=1}^{N_p} A_i\delta(t - t_i)$ ($\sum A_i = 1$, $A_i > 0$, $t_1 = 0$). Với hệ số tắt dần nửa chu kỳ $K = \exp(-\zeta\pi / \sqrt{1-\zeta^2})$ và chu kỳ tắt dần $T_d = 2\pi / (\omega_n\sqrt{1-\zeta^2})$, **hàm độ nhạy rung dư** được định nghĩa bởi:

$$
V(\omega, \zeta) = e^{-\zeta\omega t_{N_p}}\sqrt{\left(\sum_{i=1}^{N_p} A_i e^{\zeta\omega t_i}\cos(\omega_d t_i)\right)^2 + \left(\sum_{i=1}^{N_p} A_i e^{\zeta\omega t_i}\sin(\omega_d t_i)\right)^2} \tag{2.15}
$$

Công thức đóng xác định $(A_i, t_i)$ cho bốn họ bộ tạo dạng xung:
- **ZV (2 xung, trễ $0{,}5\,T_d$):**
$$
A_1 = \frac{1}{1+K}, \quad A_2 = \frac{K}{1+K}; \qquad t_1 = 0, \quad t_2 = \frac{T_d}{2} \tag{2.16}
$$
- **ZVD (3 xung, trễ $1{,}0\,T_d$, thỏa $\partial V/\partial\omega|_{\omega_n}=0$):**
$$
A_1 = \frac{1}{(1+K)^2}, \quad A_2 = \frac{2K}{(1+K)^2}, \quad A_3 = \frac{K^2}{(1+K)^2}; \qquad t_i = \left[0,\; \frac{T_d}{2},\; T_d\right] \tag{2.17}
$$
- **EI – Extra-Insensitive (3 xung, dung sai $V_{\text{tol}} = 5\%$, trễ $1{,}0\,T_d$, dải bền vững $\sim 41\%$ [3]):**
$$
A_1 \approx \frac{1+V_{\text{tol}}}{4} + 0\text{,}800\zeta + 1\text{,}233 V_{\text{tol}}\zeta, \quad A_3 \approx \frac{1+V_{\text{tol}}}{4} - 0\text{,}832\zeta + 1\text{,}415 V_{\text{tol}}\zeta, \quad A_2 = 1 - A_1 - A_3 \tag{2.18}
$$
  *Chú thích triển khai:* Công thức (2.18) là xấp xỉ đa thức bậc nhất của Singhose (tại $\zeta = 0{,}035$, $V_{\text{tol}} = 0{,}05$ cho $V(f_{n1}) = 4{,}8345\%$); trong bộ tạo dạng xung SSOT thực thi trên Python (`vibration_shaper.py`), biên độ xung sử dụng nghiệm đóng tắt dần chuẩn $A_1 = (K + v_{\text{eff}})/[K(1+K)^2]$ với $v_{\text{eff}} = 0{,}96\,V_{\text{tol}}$, đạt chính xác $V(f_{n1}) = 4{,}8000\%$ và dải bền vững $W = 41{,}76\%$.
- **2-Mode Convolved Shaper ($S_{12} = S_1 ∗ S_2$):** Tích chập trực tiếp $2$ bộ tạo dạng thành phần tạo thành chuỗi $4$ xung (`ZV∗ZV`) hoặc $9$ xung (`ZVD∗ZVD`) triệt đồng thời hai tần số riêng $f_{n1}$ và $f_{n2}$.

---

## 2.6. Bộ lọc khía thích nghi Biquad Notch và kiến trúc LQR-Encoder ngoài vòng FOC 20 kHz

Để triệt tiêu rãnh cộng hưởng hẹp của Mode 2 ($14{,}539\text{ Hz}$) và sóng hài KTE mà không cộng thêm độ trễ lớn như 2-Mode Shaper $9$ xung, sử dụng **bộ lọc khía số bậc 2 Direct Form II Transposed (Biquad Notch)**:

$$
H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}, \qquad \omega_0 = \frac{2\pi f_0(q)}{f_s}, \qquad \alpha = \frac{\sin\omega_0}{2Q} \tag{2.19}
$$

$$
a_0 = 1 + \alpha, \qquad b_0 = b_2 = \frac{1}{a_0}, \qquad b_1 = a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad a_2 = \frac{1 - \alpha}{a_0} \tag{2.20}
$$

Bên cạnh lớp tiền định dạng vòng hở (S-Curve + EI + Biquad Notch), vòng phản hồi kín **LQR-Encoder** trên `STM32H723ZGT6` (lấy mẫu $1\text{ kHz}$, đọc $6$ bộ đếm Quadrature ×4 `4000 CPR`) tối thiểu hóa phiếm hàm $J = \int_0^\infty (x^T Q x + u^T R u)\,\mathrm{d}t$ ($K_{\text{LQR}} = R^{-1} B^T P$) và xuất vận tốc hiệu chỉnh vi sai $w_{\text{trim}}$ có băng thông tác động hiệu dụng giới hạn ở $15\text{–}35\text{ Hz}$. Nhờ tuân thủ **nguyên lý phân tách thang thời gian** ($f_{\text{FOC, HBS57}} = 20\text{ kHz} \gg f_{\text{BW,in}} \approx 150\text{–}300\text{ Hz} \gg f_{\text{BW,out,LQR}} \approx 15\text{–}35\text{ Hz} > f_{\text{mode}}$) kết hợp cắt tĩnh `w_trim = 0` khi dừng, vòng LQR-Encoder vừa khử sai số tĩnh do ma sát Stribeck + khe hở `SD64` (điều mọi phương án vòng hở không làm được), vừa không bao giờ gây dao động săn điểm (hunting) với vòng FOC nội của `HBS57`.

---

# CHƯƠNG 3: KẾT QUẢ PHÂN TÍCH MODAL, TẦN SỐ RIÊNG THEO TƯ THẾ VÀ CƠ CHẾ CỘNG HƯỞNG K1, K2, K3

## 3.1. Kiểm chứng mô hình Spong 2 khối lượng và phân tích độ mềm kết cấu nhôm 6061-T6

Mô hình động lực học 6-DOF/12-DOF được xây dựng trực tiếp từ ma trận khối lượng và ten-xơ quán tính CAD `new5.json`, kiểm chứng qua $4$ tư thế chuẩn (`Home`, `Tâm vùng viết`, `Duỗi cực đại`, `Thu gọn`). Hình 3.1 trình bày sơ đồ khối lượng – độ cứng 2 khối Spong, phân rã tỷ trọng độ cứng nối tiếp giữa hộp số / mặt bích / điện từ và mức độ chênh lệch quán tính cực đoan tại khớp K1.

![Hình 3.1: Mô hình khớp đàn hồi 2 khối lượng Spong, phân bố độ cứng nối tiếp và tỷ số lệch quán tính 6 khớp](../tính toán, mô phỏng, kết quả/01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc/fig01_mo_hinh_2_khoi_spong_va_thong_so.png)

Giải phương trình siêu việt Euler–Bernoulli (2.10) cho hai khâu nhôm Al 6061-T6 chính thu được:
- **Khâu 2 (Cánh tay dưới, $L = 0{,}330\text{ m}$, $A = 11{,}751\text{ cm}^2$, $I = 74{,}523\text{ cm}^4$, $\mu = 7{,}811$):** Nghiệm $\lambda_1 = 0{,}7814$, tần số uốn riêng bậc 1 đạt **$f_{\text{beam},1} = 113{,}52\text{ Hz}$** (gấp $8{,}37$ lần Mode 1 tại Home), độ cứng góc tương đương $466\,785\text{ N·m/rad}$ $\Rightarrow$ thân nhôm chỉ đóng góp **$2{,}68\%$** tổng độ mềm đàn hồi.
- **Khâu 3 (Cẳng tay, $L = 0{,}373\text{ m}$, $A = 11{,}721\text{ cm}^2$, $I = 44{,}568\text{ cm}^4$, $\mu = 2{,}907$):** Nghiệm $\lambda_1 = 0{,}9884$, tần số uốn riêng bậc 1 đạt **$f_{\text{beam},1} = 110{,}08\text{ Hz}$**, độ cứng góc tương đương $246\,978\text{ N·m/rad}$ $\Rightarrow$ thân nhôm chỉ đóng góp **$3{,}29\%$** tổng độ mềm đàn hồi.

Như vậy, trên $96{,}7\%$ biến dạng đàn hồi của cánh tay tập trung tại hộp giảm tốc và bích gá khớp; sai lệch giữa mô hình 6-DOF và mô hình Spong đầy đủ 12-DOF (bao gồm $6$ mode rotor tần số cao $225{,}15\text{–}248{,}18\text{ Hz}$ và $7\,851\text{ Hz}$) nhỏ hơn **$0{,}974\%$** trên toàn bộ Mode 1–5.

---

## 3.2. Kết quả phân tích Modal 6 bậc tự do và hiện tượng hoán đổi dạng dao động (Mode Crossing)

Bảng 3.1 tổng hợp $6$ tần số dao động riêng, khớp chi phối chính (theo tỷ trọng động năng modal MKE) và sai lệch 12-DOF tại $4$ tư thế đại diện trong không gian làm việc (`02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/ket_qua_modal_6dof.json`).

**Bảng 3.1: Phổ 6 tần số dao động riêng (Hz) và khớp chi phối chính (MKE) tại 4 tư thế chuẩn**

| Tư thế (Góc khớp $q_1..q_6$ độ) | Tọa độ TCP (mm) | Mode 1 (Hz / MKE) | Mode 2 (Hz / MKE) | Mode 3 (Hz / MKE) | Mode 4 / 5 / 6 (Hz · J4/J5/J6) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Home** `(0, 90, 0, 0, -90, 0)` | `(428,0; 0; 206,0)` | **13,561** (J2: 70,9%, J3: 27,7%) | **14,489** (J1: 98,5%) | **27,608** (J3: 70,2%, J2: 27,9%) | 76,053 (97,4%) / 99,221 (97,4%) / 223,669 (100%) |
| **Tâm vùng viết** `(0, 70, -12, 0, -75, 0)` | `(408,8; 0; -0,3)` | **12,252** (J1: 99,7%) | **14,539** (J2: 66,9%, J3: 32,7%) | **25,790** (J3: 65,4%, J2: 32,7%) | 74,760 (95,5%) / 101,821 (94,9%) / 223,669 (100%) |
| **Duỗi cực đại** `(0, 30, 60, 0, -90, 0)` | `(713,8; 0; 41,0)` | **7,962** (J1: 99,9%) | **10,496** (J2: 76,9%, J3: 22,9%) | **44,646** (J3: 71,9%, J2: 22,1%) | 75,194 (96,5%) / 100,712 (93,4%) / 223,669 (100%) |
| **Thu gọn** `(0, 125, -55, 0, -70, 0)` | `(216,2; 0; 18,8)` | **19,095** (J3: 85,9%, J2: 12,9%) | **23,560** (J1: 98,4%) | **24,701** (J2: 86,0%, J3: 12,8%) | 74,825 (93,0%) / 99,469 (93,6%) / 223,669 (100%) |

![Hình 3.2: Phổ tần số dao động riêng 6 mode và véc-tơ dạng dao động riêng (Mode Shapes) tại 4 tư thế chuẩn](../tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig02_tan_so_rieng_6_mode_va_mode_shape.png)

Phân tích Bảng 3.1 và Hình 3.2 phát hiện ba quy luật động lực học trọng yếu:
1. **Hiện tượng hoán đổi mode (Mode Crossing):** Tại tư thế Home đứng cao, Mode 1 là dao động gật dọc trong mặt phẳng thẳng đứng (J2+J3 tại $13{,}561\text{ Hz}$), còn Mode 2 là dao động lắc ngang của khớp đế J1 ($14{,}489\text{ Hz}$). Khi cánh tay vươn xuống bàn viết, mô-men quán tính $M_{11}$ tăng vọt khiến **mode lắc ngang J1 tụt xuống trở thành Mode 1 thấp nhất ($12{,}252\text{ Hz}$, $99{,}74\%$ động năng tại J1)**, và tiếp tục giảm xuống **$7{,}962\text{ Hz}$** khi duỗi cực đại ($R = 713{,}8\text{ mm}$).
2. **Ghép cặp động lực học chặt J2–J3:** Mode 2 ($14{,}539\text{ Hz}$) là dao động đồng pha của cặp vai – khuỷu (J2 $66{,}89\%$ + J3 $32{,}72\%$), còn Mode 3 ($25{,}790\text{ Hz}$) là dao động ngược pha (J3 $65{,}39\%$ + J2 $32{,}71\%$). Các mode cổ tay Mode 4–6 ($74{,}8\text{–}223{,}7\text{ Hz}$) tách xa hoàn toàn khỏi băng thông nét chữ.
3. **Độ nhạy theo độ cứng phi tuyến `CSF-17-100` & Tải đầu bút:** Khi tải K3 tăng qua $3$ vùng độ cứng datasheet ($K_1 = 10\,000 \to K_2 = 14\,000 \to K_3 = 16\,000\text{ N·m/rad}$), Mode 1 (J1) hầu như bất biến ($12{,}251\text{–}12{,}252\text{ Hz}$), trong khi Mode 2 tăng từ $14{,}278 \to 14{,}846 \to 15{,}019\text{ Hz}$ và Mode 3 tăng từ $24{,}957 \to 27{,}044 \to 27{,}936\text{ Hz}$ ($+11{,}9\%$). Nếu lắp thêm tải phụ $0{,}5\text{ kg}$ tại cổ tay, Mode 1–3 giảm còn $11{,}77 / 13{,}64 / 23{,}56\text{ Hz}$ và Mode 4–6 tụt mạnh về $46{,}2\text{–}54{,}2\text{ Hz}$.

---

## 3.3. Bản đồ biến thiên tần số riêng trên không gian làm việc và hàm đại diện 10-Basis

Quét toàn bộ không gian khớp $(q_2, q_3)$ trên $525$ điểm lưới hợp lệ và tập trung khảo sát mặt phẳng bàn viết thư pháp $X \in [320, 480]\text{ mm}$, $Y \in [-100, 100]\text{ mm}$ ($289$ điểm) cùng vùng chữ thực tế `A, Đ, X` ($56$ điểm) cho kết quả minh họa trên Hình 3.3 và Bảng 3.2.

![Hình 3.3: Bản đồ biến thiên tần số riêng Mode 1, Mode 2 trên không gian khớp (q₂, q₃) và mặt phẳng bàn viết thư pháp](../tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png)

**Bảng 3.2: Thống kê biên độ biến thiên tần số riêng Mode 1–3 theo các vùng làm việc**

| Vùng khảo sát (Số điểm lưới hợp lệ) | Mode 1: Min – Max / TB (Hz) | Biến thiên Mode 1 ($\pm\%$) | Mode 2: Min – Max / TB (Hz) | Biến thiên Mode 2 ($\pm\%$) | Mode 3: Min – Max / TB (Hz) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Toàn không gian khớp $(q_2, q_3)$ (525 điểm) | 7,962 – 19,320 / 12,385 | $\pm 45{,}86\%$ | 10,312 – 38,935 / 18,290 | $\pm 78{,}25\%$ | 23,933 – 57,438 / 34,759 |
| Mặt phẳng bàn viết $320\text{–}480 \times \pm 100\text{ mm}$ (289 điểm) | **10,577 – 16,144 / 13,087** | **$\pm 21{,}27\%$** | **13,145 – 16,798 / 14,955** | **$\pm 12{,}21\%$** | 24,097 – 27,943 / 25,462 |
| Vùng nét chữ thực tế `A, Đ, X` (56 điểm) | **11,788 – 14,124 / 12,912** | **$\pm 9{,}05\%$** | **14,115 – 15,676 / 14,898** | **$\pm 5{,}24\%$** | — |

Kết quả Bảng 3.2 xác lập một tiêu chuẩn thiết kế đặc biệt quan trọng: trên mặt phẳng bàn viết thư pháp, tần số riêng Mode 1 biến thiên **$\pm 21{,}27\%$**. Do đó, mọi bộ lọc chống rung có dải bền vững hẹp như ZV ($\pm 3{,}5\%$) chắc chắn sẽ thất bại khi ngòi bút đi từ mép gần ra mép xa bàn giấy. Hệ thống bắt buộc dùng bộ tạo dạng bền vững ít nhất $\pm 20\%$ (EI 5%) hoặc cập nhật tần số động qua **hàm đại diện 10 hàm cơ sở lượng giác** $\Phi(q_2, q_3) = [1, \cos q_2, \sin q_2, \cos q_3, \sin q_3, \cos(q_2+q_3), \sin(q_2+q_3), \cos^2 q_2, \cos^2 q_3, \cos q_2\cos q_3]$ (đạt $\text{RMSE}(f_1) = 0{,}3404\text{ Hz}$ để tính trực tiếp trên `STM32H723`).

---

## 3.4. Phân tích cộng hưởng động cơ bước, biểu đồ Campbell và lý giải định lượng K1, K2, K3

### 3.4.1. Biểu đồ Campbell, vùng tốc độ cấm và tối ưu mức vi bước (400–6400 PPR)

Xây dựng biểu đồ Campbell giao cắt giữa các bậc kích thích (KTE $2\times$, KTE $4\times$, cực từ điện $50\times$, bước đủ $200\times$) với các mode kết cấu ($12{,}252;\; 14{,}539;\; 25{,}790\text{ Hz}$) và tần số cộng hưởng bước nội tại $f_0$ của từng động cơ cho kết quả trực quan tại Hình 3.4, Bảng 3.3 và Bảng 3.4 (`03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/ket_qua_cong_huong_k1_k2_k3.json`).

![Hình 3.4: Biểu đồ Campbell giao cắt cộng hưởng KTE/bước và đối chiếu gợn mô-men 5 mức vi bước (400–6400 PPR)](../tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png)

**Bảng 3.3: Tần số cộng hưởng bước $f_0$, các dải tốc độ CẤM (Avoid Bands) và dải KHUYẾN NGHỊ trên K1, K2, K3**

| Khớp | $f_0$ Không tải / Vùng viết / $f_0/2$ (Hz) | Dải tốc độ CẤM 1 (Cộng hưởng bước / Stick-Slip) | Dải tốc độ CẤM 2 & 3 (Cộng hưởng sóng hài KTE) | Dải tốc độ khớp KHUYẾN NGHỊ |
| :---: | :---: | :--- | :--- | :---: |
| **J1** | 223,64 / **28,12** / 14,06 | `2,02 – 3,51 °/s` (`0,101 – 0,176 rps`) | KTE $4\times \to$ Mode 1: `52,07 – 70,45 °/s` (`2,60 – 3,52 rps`) | **`6,0 – 42,0 °/s`** (`0,30 – 2,10 rps`) |
| **J2** | 231,66 / **109,97** / 54,98 | **`1,06 – 3,39 °/s`** (`0,206 – 0,660 rps`) — kêu "ặc ặc" | KTE $4\times$: `15,89 – 21,50 °/s`; KTE $2\times$: `31,78 – 42,99 °/s` | **`4,5 – 15,0 °/s`** (`0,88 – 2,92 rps`) |
| **J3** | 205,98 / **149,32** / 74,66 | **`1,01 – 3,23 °/s`** (`0,280 – 0,896 rps`) — kêu "ặc ặc" | KTE $4\times$: `11,12 – 15,05 °/s`; KTE $2\times$: `19,73 – 30,10 °/s` | **`4,0 – 11,0 °/s`** (`1,11 – 3,06 rps`) |

**Bảng 3.4: So sánh định lượng 5 mức vi bước Driver HBS57 (`400` đến `6400 PPR`)**

| Vi bước (PPR) · Tỉ lệ Enc 4000 | Độ phân giải J1 / J2 / J3 (°/xung) | Lượng tử TCP tại J1 ($R=410\text{ mm}$) | Gợn mô-men (% $T_h$ / dB) | Trần DDA 50 / PVT 200 kHz (rps) | Đánh giá lựa chọn |
| :---: | :---: | :---: | :---: | :---: | :--- |
| 400 (0,10 : 1) | 0,0500 / 0,0129 / 0,0090 | 357,79 µm | 38,27% / 0,00 dB | 125,0 / 500,0 | **KHÔNG DÙNG:** Bước thô $0{,}9^\circ$, kích mạnh tiếng "ặc ặc" |
| 800 (0,20 : 1) | 0,0250 / 0,0064 / 0,0045 | 178,90 µm | 19,51% / −5,85 dB | 62,5 / 250,0 | Còn gợn bước lớn ở tốc độ viết chậm |
| 1600 (0,40 : 1) | 0,0125 / 0,0032 / 0,0023 | 89,45 µm | 9,80% / −11,83 dB | 31,25 / 125,0 | Tốt vòng hở nhưng lệch tỉ lệ 0,4:1 với Encoder |
| **4000 (1,00 : 1)** | **0,0050 / 0,0013 / 0,0009** | **35,78 µm** | **3,93% / −19,78 dB** | **12,5 / 50,0** | **TỐI ƯU CHỌN:** Giảm ≈ 20 dB gợn bước, khớp 1:1 Encoder |
| 6400 (1,60 : 1) | 0,0031 / 0,0008 / 0,0006 | 22,36 µm | 2,45% / −23,86 dB | 7,81 / 31,25 | Dư độ phân giải, bóp trần tốc độ DDA xuống 469 RPM |

### 3.4.2. Giải thích định lượng 100% hiện tượng rung lắc K1 và kêu "ặc ặc" K2/K3

Mô phỏng động lực học phi tuyến tái hiện chính xác cả hai hiện tượng vật lý trên mô hình thật (Hình 3.5):

![Hình 3.5: Mô phỏng giải thích định lượng hiện tượng rung lắc K1 (khởi động/dừng), gằn stick-slip/backlash K2 và đỉnh cộng hưởng KTE K3](../tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png)

- **Lý giải rung lắc K1 (bước chuyển $25^\circ$, thời gian lệnh $458{,}5\text{ ms}$):** Tại tư thế tâm viết ($f_{1,\text{J1}} = 12{,}27\text{ Hz}$ theo 1-DOF tách trục J1, $M_{11} = 1{,}124\text{ kg}\cdot\text{m}^2$, $r_{J,1} = 62{,}25$), biên độ lắc TCP trong chuyển động đạt **$1{,}406\text{ mm}$**, rung dư sau khi dừng đạt **$0{,}767\text{ mm}$** và mất tới **$786\text{ ms}$** mới tắt về dưới $0{,}05\text{ mm}$. Tại tư thế duỗi cực đại ($f_{1,\text{J1}} = 7{,}97\text{ Hz}$, $r_{J,1} = 147{,}57$, $R = 714\text{ mm}$; đối chiếu Modal 6-DOF: 12,252 / 7,962 Hz ở Bảng 3.1), biên độ lắc trong chuyển động vọt lên **$5{,}783\text{ mm}$** và thời gian rung dư kéo dài **$1{,}004\text{ s}$**!
- **Lý giải tiếng kêu "ặc ặc" K2 ($v_{\text{ref}} = 2{,}6^\circ/\text{s}$ — nằm trọn trong dải cấm `1,06–3,39 °/s`, mô hình 2-mass collocated `0` skyhook, đầy đủ `−1,0·τ_el`, đồng bộ SSOT $\sigma_0 = 4.200$, $\sigma_1 = 38$):** Ở chế độ $400\text{ PPR}$ vòng hở, gợn bước $38{,}27\%\,T_h$ cộng hưởng cùng $f_0 = 109{,}97\text{ Hz}$, ma sát LuGre/Stribeck và khe hở $7\text{ arcmin}$ của `SD64`. Tổ hợp này gây **gợn vận tốc tới $14{,}41\%$**, **xung va đập mô-men đỉnh – đỉnh `11,32 N·m`** và sai số bám `1,171 mrad`, tạo tiếng "ặc ặc" đanh gọn trong thân hộp số. Khi chuyển sang **$4\,000\text{ PPR} + \text{LQR-Encoder}$**, gợn vận tốc giảm xuống còn **$2{,}46\%$** (**`−82,9%`**), va đập mô-men giảm còn **$1{,}45\text{ N·m}$** (**`−87,2%`**) và sai số bám tụt về **$0{,}010\text{ mrad}$** (**`−99,1%`**), triệt tiêu tiếng kêu cơ khí!
- **Lý giải cộng hưởng KTE trên K3 (`CSF-17-100`, quét tốc độ):** Đỉnh cộng hưởng KTE $2\times$ kích Mode 2 ($14{,}54\text{ Hz}$) xuất hiện đúng tại tốc độ khớp **$26{,}1^\circ/\text{s}$** ($7{,}25\text{ rps}$), gây rung TCP đạt **$0{,}822\text{ mm}$** ở `400 PPR` và vẫn giữ nguyên **$0{,}820\text{ mm}$** ở `4000 PPR` vòng hở — chứng minh một kết luận kỹ thuật sắc bén: **chỉ tăng vi bước không thể khử được cộng hưởng KTE của Harmonic Drive**. Khi bổ sung **Biquad Notch + LQR-Encoder** (không dùng cản ảo), đỉnh cộng hưởng tại $26{,}1^\circ/\text{s}$ sụt từ $0{,}822\text{ mm}$ xuống chỉ còn **$0{,}194\text{ mm}$** (**$-76{,}44\%$**)!

---

# CHƯƠNG 4: SO SÁNH 7 PHƯƠNG ÁN CHỐNG RUNG, MÔ PHỎNG THƯ PHÁP, CHỨNG NHẬN LYAPUNOV – MONTE CARLO, 225 TƯ THẾ – FRF VÀ BÙ VÕNG TCP – BACKLASH – LUGRE (ISO 9283)

## 4.1. Đường cong độ nhạy rung dư và đối chiếu toàn diện 7 phương án chống rung (PA1–PA7)

Để chọn cấu hình điều khiển tối ưu triển khai lên `STM32H723ZGT6`, $7$ phương án từ đơn giản đến kết hợp vòng kín (**PA1..PA7**) được đánh giá trên cùng một bài kiểm tra chuẩn: góc di chuyển $25^\circ$, $v_{\max} = 75^\circ/\text{s}$, $a_{\max} = 600^\circ/\text{s}^2$, $j_{\max} = 5\,200^\circ/\text{s}^3$, $R = 409\text{ mm}$, tần số danh định $f_{n1} = 12{,}252\text{ Hz}$, $f_{n2} = 14{,}539\text{ Hz}$, $\zeta = 0{,}035$. Mỗi phương án được kiểm thử đồng thời ở điều kiện danh định ($0\%$) và lệch tần số khắc nghiệt **$-20\%$ và $+20\%$** (phủ sát biến thiên $\pm 21{,}27\%$ trên mặt phẳng bàn viết). Đường cong độ nhạy $V(\omega,\zeta)$ và đồ thị đối chiếu toàn diện được thể hiện tại Hình 4.1, Hình 4.2 và Bảng 4.1 (`04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/ket_qua_so_sanh_chong_rung.json`).

![Hình 4.1: Đường cong độ nhạy rung dư V(ω, ζ) của các bộ tạo dạng xung ZV, ZVD, EI (5%) và 2-Mode ZVD](../tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig06_duong_cong_do_nhay_zv_zvd_ei_2mode.png)

Từ đặc tính bề rộng hố triệt rung lý thuyết $V(\omega, \zeta)$ của các bộ tạo dạng xung trên Hình 4.1, Hình 4.2 tiếp tục đối chiếu định lượng trực tiếp cả 7 phương án chống rung (PA1–PA7) trên mô hình 2-mass collocated theo bốn tiêu chí đồng thời: biên độ rung dư danh định, độ bền vững khi lệch tần số $\pm 20\%$, thời gian xác lập và tải CPU thực thi trên vi điều khiển STM32H723.

![Hình 4.2: Đối chiếu toàn diện 7 phương án chống rung (PA1–PA7) về biên độ rung dư, độ bền vững ±20%, thời gian xác lập và tải CPU STM32H723](../tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig07_so_sanh_toan_dien_7_phuong_an.png)

**Bảng 4.1: Bảng đối chiếu định lượng 7 phương án chống rung (PA1–PA7) trên mô hình 2-mass collocated (`0` skyhook, đầy đủ `−1,0·τ_el`) dưới sai lệch tần số 0% và ±20%**

| Mã & Phương án chống rung | Rung dư 0% / ±20% (mm, giảm %) | Sai số tĩnh (mm) | Lệnh · Xác lập AC ±0,05 mm (0% / ±20%, ms) | Dải bền vững 5% (%) | WCET STM32H723 (µs / % CPU) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **PA1:** Hình thang (Không lọc) | 0,7684 (0,0%) / 1,2810 (0,0%) | 0,0364 | 456,5 · 698,5 / 792,5 | 0,0 | 0,45 / 0,045% |
| **PA2:** S-Curve 7 pha (Jerk) | 0,1757 (−77,1%) / 0,0144 (−98,1%) | 0,0421 | 562,5 · 578,5 / 578,5 | 0,0 | 1,15 / 0,115% |
| **PA3:** ZV Shaper (2 xung) | 0,0059 (−99,2%) / 0,2649 (−65,5%) | 0,0405 | 496,5 · 475,0 / 578,5 | 7,0 | 0,85 / 0,085% |
| **PA4:** ZVD Shaper (3 xung) | 0,0096 (−98,8%) / 0,0095 (−98,8%) | 0,0019 | 536,0 · 521,5 / 521,5 | 30,8 | 1,05 / 0,105% |
| **PA5:** EI Shaper 5% (3 xung) | 0,1530 (−80,1%) / 0,0095 (−98,8%) | 0,0275 | 536,0 · 569,0 / 569,0 | 42,2 | 1,05 / 0,105% |
| **PA6:** 2-Mode ZVD (9 xung) | 0,0107 (−98,6%) / 0,0371 (−95,2%) | 0,0862 | 600,0 · 572,0 / 577,0 | 76,0 | 1,72 / 0,172% |
| **PA7: S-Curve + EI + Notch + LQR** *(CHỌN)* | **0,0229 (−97,02%)** / **0,0059 (−99,23%)** | **0,0791** *(vùng chết rơ `7'` + Stribeck trước bù Mục 09)* | **638,0** · **621,0 / 621,0** | **65,0** | **8,40 / 0,840%** *(Full `v518` silicon: `44,0/45,0 µs` tĩnh; `60 µs` `0x2A`; `56–57 µs` stream; DMA `23,8 µs`)* |

> [!SUCCESS] Cơ sở khoa học lựa chọn Phương án PA7 (`S-Curve + EI 5% + Biquad Notch + LQR-Encoder`)
> 1. **Bền vững lệch tần ±20% & xác lập ổn định:** Trên mô hình collocated chuẩn hóa `L_coll` (`0` skyhook, đầy đủ `−1,0·τ_el`), **PA7** cắt rung dư **`−97,02%`** ở danh định (`0,0229 mm`) và **`−99,23%`** ở biên lệch tần khắc nghiệt `±20%` (`0,0026 mm` tại `−20%`, `0,0059 mm` tại `+20%`), phủ trọn biến thiên $\pm 21{,}27\%$ mặt bàn viết; xác lập AC `621,0 / 621,0 ms` (nhanh hơn PA1 `698,5 / 792,5 ms`), vọt lố chỉ `0,0571%`. Phần dư tĩnh `e_ss ≈ 0,079 mm` (`0,0791 mm`) trong bài thử Mục 04 xuất phát từ vùng chết rơ `7'` (`SD64`) + ma sát nghỉ Stribeck trước khi kích hoạt bù võng–backlash–LuGre tĩnh tại Mục 09.
> 2. **Triệt rung động đa trục, KTE và nhẹ CPU:** Khối lọc + LQR-Encoder của PA7 chỉ tốn `8,40 µs/chu kỳ` (**`0,84%`** ISR $1\text{ kHz}$). Toàn bộ vòng kín **Full Hybrid (`0x77`)** gồm MLP Q15 + Parallel EKF + LuGre + Notch K3 3 tầng trên bản chốt **`v518`** (`FLASHED_ON_STM32H723`, Bảng 4.11 & 4.14) đạt thực đo silicon **`44,0 µs tĩnh (max 45,0 µs)`** (`4,4%` CPU, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**). Ở chế độ tải động, `0x2A` đạt `60 µs`, stream `5/5` pha `0x26` đạt `56–57 µs` (`5,7%`, nhanh `5,70×` vs `v501`) và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516`).

---

## 4.2. Kiểm chứng mô phỏng trên 3 quỹ đạo chữ thư pháp thực tế (`A.xlsx`, `Đ.xlsx`, `X.xlsx`)

Phương án **PA7** được kiểm chứng trên $3$ quỹ đạo chữ thư pháp thực tế (`code/tool_ghep_ki_tu/new/`: `A.xlsx`, `Đ.xlsx`, `X.xlsx`) ở tốc độ viết thực $1{,}0\times$ ($\Delta t = 2\text{ ms}$, thời lượng $14{,}35\text{–}31{,}82\text{ s}$, $v_{\text{TCP,max}} = 93{,}1\text{–}112{,}9\text{ mm/s}$, sai số khép kín IK–FK $< 3{,}93 \times 10^{-13}\text{ mm}$), đối chiếu 3 chế độ trên cùng mô hình **6-DOF 2-mass Spong collocated Định luật III Newton (`0` skyhook, đầy đủ `−1,0·τ_el`, có $G(q)$, backlash, Stribeck, KTE và Notch K3 3 tầng gồm `16,600 Hz`)**:
- **Baseline:** `400 PPR` không lọc;
- **Open Shaped:** vòng hở `4000 PPR + S-Curve + EI + Notch K3 3 tầng`;
- **PA7 Full:** `4000 PPR + Full Hybrid v509–v518 Collocated` (Hình 4.3, Hình 4.4 và Bảng 4.2).

![Hình 4.3: Đáp ứng quỹ đạo đầu bút TCP trên 3 chữ thư pháp thực tế (A, Đ, X) trước và sau khi áp dụng PA7](../tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png)

Để lý giải nguyên nhân vật lý phía sau mức giảm mạnh rung động quỹ đạo miền thời gian trên Hình 4.3, Hình 4.4 phân tách phổ biên độ FFT của cả 6 khớp trước và sau khi kích hoạt PA7 Full, cho thấy đỉnh năng lượng tại các mode cộng hưởng thấp trên cụm K1–K3 bị suy hao sâu từ $9{,}3$ đến $28{,}1\text{ dB}$.

![Hình 4.4: Phổ tần số FFT dao động 6 khớp trước và sau chống rung PA7 (suy hao 9,3–28,1 dB trên K1–K3)](../tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig09_pho_fft_dao_dong_6_khop.png)

**Bảng 4.2: Tổng hợp kết quả mô phỏng chống rung trên 3 chữ thư pháp thực tế (`A`, `Đ`, `X`, tốc độ thực 1,0×, mô hình 6-DOF collocated `0` skyhook, $\Delta t = 2\text{ ms}$)**

| Chữ mẫu (Điểm / Thời lượng / $v_{\text{TCP,max}}$) | Chế độ điều khiển | TCP Vib RMS / Peak (mm) | Rung sau dừng (mm) | Contour XY RMS / P95 (mm) | Suy hao đỉnh FFT J1 / J2 / J3 (dB) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **Chữ A** (`120` điểm, `14,35 s`, `104,1 mm/s`) | Baseline (`400 PPR`) | 2,1056 / 12,3369 | 1,9594 | 0,9682 / 1,6747 | — |
| | Open Shaped (`4000 PPR`) | 1,7358 / 2,4961 | 1,8905 | 0,8253 / 1,5174 | — |
| | **PA7 Full** (`+ Hybrid v518`) | **0,1295 (−93,85%)** / **0,4764 (−96,14%)** | **0,1240** | **0,3045 (−68,55%) / 0,7510** | **28,07 / 15,55 / 10,56** |
| **Chữ Đ** (`127` điểm, `31,82 s`, `93,1 mm/s`) | Baseline (`400 PPR`) | 1,8327 / 7,8879 | 1,8265 | 0,6950 / 1,2880 | — |
| | Open Shaped (`4000 PPR`) | 1,7428 / 3,1370 | 1,8772 | 0,7935 / 1,4775 | — |
| | **PA7 Full** (`+ Hybrid v518`) | **0,1540 (−91,60%)** / **0,4868 (−93,83%)** | **0,1643** | **0,4911 (−29,34%) / 0,9321** | **25,96 / 12,81 / 13,58** |
| **Chữ X** (`131` điểm, `29,24 s`, `112,9 mm/s`) | Baseline (`400 PPR`) | 1,8030 / 6,0960 | 1,7883 | 0,8717 / 1,3186 | — |
| | Open Shaped (`4000 PPR`) | 1,7316 / 2,7956 | 1,8241 | 0,8288 / 1,3043 | — |
| | **PA7 Full** (`+ Hybrid v518`) | **0,1452 (−91,95%)** / **0,5861 (−90,39%)** | **0,2282** | **0,2729 (−68,69%) / 0,4376** | **19,71 / 9,90 / 9,28** |

Tính trung bình trên 3 chữ thật (`ket_qua_tong_hop_dao_dong.json`), khi gỡ bỏ hoàn toàn thành phần giảm chấn nhân tạo *skyhook* và giữ đúng tải trọng trường $G(q)$ + phản lực đàn hồi `−1,0·τ_el`: chế độ vòng hở `Open Shaped` tuy dập đỉnh rung động từ `6,1–12,3 mm` xuống `2,50–3,14 mm` nhưng vẫn còn sai lệch đàn hồi tĩnh `≈ 1,73–1,89 mm`. Chỉ khi đóng vòng kín **PA7 Full (`Hybrid v509–v518`)**, biên độ rung RMS giảm mạnh **`−93,85% / −91,60% / −91,95%`** trên lần lượt 3 chữ `A / Đ / X` (trung bình **`−92,47%`**, $\le 0{,}1540\text{ mm}$), đỉnh rung giảm trung bình **`−93,45%`** ($\le 0{,}5861\text{ mm}$), rung sau dừng tụt từ `1,79–1,96 mm` xuống **`0,124–0,228 mm`**, và đỉnh phổ FFT cộng hưởng trên K1–K3 suy hao sâu từ **`−9,28` đến `−28,07 dB`**.

---

## 4.3. Bảng bộ thông số nhúng chuẩn trực tiếp vào Firmware `STM32H723ZGT6` (`lqr_enocder`)

Toàn bộ kết quả tối ưu đã được đóng gói vào tệp `06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung/thong_so_nhung_stm32.json` (`firmware_v509_unified_ssot` và bảng `lqr_stm32_v509_runtime_gains` với `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` khớp `6/6` độ lợi `Kp/Kd/Ki` của firmware `v518`). Cấu hình này đồng bộ $1:1$ với bản chốt **`lqr_enocder v518`** (`0x77`, `FLASHED_ON_STM32H723`, **Notch K3 `16,600 Hz (Q = 4,5)`**, phanh **PB14 `35 / 50 / 70 ms`**, giới hạn **J2 `128 N·m`**, `70/70` SIL+UBSan & `8/8` LIVE HIL `COM8`, chi tiết Bảng 4.11 & 4.14). Hệ thống đồng thời hỗ trợ tinh chỉnh động qua `CMD_VIB_CONFIG (0x32)` (`20 B`), `CMD_LQR_CONFIG (0x30)` (`18 B`), Dynamic PPR (`0x34/0x35/0xB5`) và Opt-in Soft Limits (`0x36/0x37/0xB7`) (Bảng 4.3).

**Bảng 4.3: Bộ thông số cấu hình chống rung & LQR-Encoder chuẩn nhúng trực tiếp cho STM32H723ZGT6 (`thong_so_nhung_stm32.json`)**

| Khối thuật toán nhúng | Tham số cấu hình (`CMD 0x30 / 0x32`) | Giá trị chốt cuối (Module 06) | Chi tiết triển khai & Ngân sách WCET (ISR 1 kHz) |
| :--- | :--- | :--- | :--- |
| **Q31 Input Shaper (Mode 1)** | `shaper_mode = VIB_MODE_EI (3)` (hoặc `ZVD = 2`), `fn1_hz`, `zeta1` | **`fn1 = 12,252 Hz`**, **`zeta1 = 0,035`** (trễ tổng `81,669 ms`, trễ nhóm `38,470 ms`) | Hệ số Q31 EI 5%: `[629516729; 1012791304; 505175615]` (tổng chính xác `2147483648 = 1LL<<31`, `0` xung trôi); bước trễ 1 kHz `[0, 41, 82]` ticks; **WCET = `1,05 µs`**. |
| **Biquad Notch DF2T (K1–K3)** | `VIB_FLAG_NOTCH (0x01)`, `1 / 1 / 3` tầng (`K1 / K2 / K3`) | **`fn1 = 12,252 Hz`** ($Q=4{,}5$), **`fn2 = 14,539 Hz`** ($Q=4{,}5$), **K3 cục bộ `16,600 Hz` ($Q = 4{,}5$)**, **`fn3 = 25,790 Hz`** ($Q=5{,}0$) | Tại `fs = 1000 Hz`: K1 `b0=0,99153, b1=−1,97718, a2=0,98305`; K2/K3 Mode 2 `b0=0,98997, b1=−1,97168, a2=0,97993`; **K3 `16,600 Hz` (`Q=4,5`) `b0=0,98856, b1=−1,96638, a2=0,97713`**; K3 Mode 3 `b0=0,98412, b1=−1,94246, a2=0,96825`; **WCET = `1,35 µs`**. |
| **Campbell Speed Guard** | `VIB_FLAG_RES_GUARD (0x04)`, **10 dải cấm** & bậc $k \in \{2, 4, 50\}$ | Kìm tỷ lệ `750..1000‰`; bảo vệ **10 dải/đỉnh cấm** K1 (`2,02–3,51` & `52,07–70,45 °/s`), K2 (`1,06–3,39` [1,41/2,83], `15,89–21,50`, `31,78–42,99 °/s`), K3 (`1,01–3,23` [1,34/2,69], `11,12–15,05`, `19,73–30,10 °/s`) | Giám sát RMS khử DC + đỉnh phổ Goertzel 8-bin (`250 ms`), gửi về PC qua `RESP_VIB_DIAG (0xB3)` (`56 B`); đã xác thực **`05 VIB 6/6 modes PASS`** (`res_guard = 1000‰`, kèm `VIB_FLAG_ENC_STRICT 0x80` roundtrip `0xF7 ↔ 0x77`) trên `v518 COM8`. |
| **Surrogate thích nghi tư thế** | `VIB_FLAG_ADAPTIVE (0x08)`, 10-basis $\hat{f}_1(q_2, q_3)$ | `c_f1 = [20,918; −0,938; −6,040; 0,187; −5,995; −1,748; 1,100; −5,173; −3,047; −0,085]` | Sai số ước lượng `RMSE(f1) = 0,3404 Hz` trên toàn không gian khớp; chi phí chỉ $10$ phép MAC trên FPU Cortex-M7. |
| **LQR-Encoder 6 trục, `Mode 1U`, `J1-D`, PB14 & HBS57** | `mode = LQR_MODE_LQR_ENC_VIB (4)`, `flags = 0x77` (`v518` Full Hybrid), DIP HBS57 | **`4000 PPR`** (`SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`); SSOT $T_R =$ [22,5; **128**; 54; 30; 30; 0,85] N·m, $\tau_{\text{cap}}$ J5 $= 26{,}5\text{ N·m}$; `Mode 1U` + `J1-D` (`0,80/1,60`, `ρ_9 = 0,92433`, `16/16` PeakVib PASS); **PB14 `35 / 50 / 70 ms`** | **`v518` (`FLASHED_ON_STM32H723`, `8/8` HIL `COM8` `91,09 s` JSON / `91,39 s` pytest):** tĩnh `0x77` **`44,0 µs tĩnh (max 45,0 µs)`** (`4,4%`, `5,91×` vs `v501`), `0x2A = 60 µs`, stream `5/5` **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`, `0` CRC), **DMA `23,8 µs`** (`7,43%`); `160.416 B` (`15,30%`), `ITCM 46,88%`, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B`, **`70/70` SIL+UBSan** (Bảng 4.11 & 4.14). |

---

## 4.4. Chứng minh giải tích ổn định Lyapunov (Liên tục / Rời rạc / ISS) và Chứng nhận Monte Carlo 5.000 mẫu

### 4.4.1. Chứng minh giải tích ổn định Lyapunov liên tục, rời rạc 1 kHz và biên ổn định bền vững ISS

Để hoàn tất chứng nhận toán học chặt chẽ cho hệ kín **LQR-Encoder + khớp đàn hồi 2 khối lượng Spong 6 trục** (`17,9933 kg`, sử dụng thông số từ `thong_so_vat_ly_dao_dong_6dof.json` và bộ độ lợi `lqr_encoder_6dof_gains` trong Module `07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/run_07_lyapunov_va_monte_carlo.py`), ta xét hệ phương trình sai lệch trạng thái 12 bậc tự do ($24$ trạng thái: $6$ góc khâu $e_q$, $6$ góc rotor quy đổi $e_\theta$ cùng $12$ vận tốc). Hệ được biến đổi đồng dạng sang **hệ tọa độ chuẩn hóa năng lượng cơ học** $z = [K_{cl}^{1/2} e;\; M^{1/2} \dot{e}]^T \in \mathbb{R}^{24}$, thỏa mãn $\|z\|_2^2 = 2 E_{\text{mech}}$ (tính bằng Joule), bảo toàn $100\%$ phổ trị riêng của $A_{cl}$ và tối ưu hóa số điều kiện giải số:

$$
\dot{z} = A_{cl} z + B_d W_d u_d(t), \qquad A_{cl} = \begin{bmatrix} 0 & K_{cl}^{1/2} M^{-1/2} \\ -M^{-1/2} K_{cl}^{1/2} & -M^{-1/2} D_{cl} M^{-1/2} \end{bmatrix}, \qquad A_{d} = \exp(A_{cl} T_s) \tag{4.1}
$$

với chu kỳ ngắt ISR $T_s = 1{,}0\text{ ms}$ ($f_s = 1\,000\text{ Hz}$). Xét hàm năng lượng bậc hai $V(z) = z^T P z$ và hàm rời rạc $V_d(z_k) = z_k^T P_d z_k$, ta giải chính xác cặp **phương trình Lyapunov đại số liên tục và rời rạc** (với $Q = Q_d = I$):

$$
A_{cl}^T P + P A_{cl} = -Q, \qquad A_{d}^T P_d A_{d} - P_d = -Q_d \tag{4.2}
$$

Khi chịu nhiễu tổng hợp bị chặn $d(t) = W_d u_d(t)$ ($\|u_d\|_\infty \le \kappa_d$, đại diện cho phần dư ma sát phi tuyến Stribeck chưa bù và sóng hài sai số truyền động KTE với mức danh định $1\times$ là $\|d_{\text{nom}}\|_2 = 0{,}6759\text{ N·m}$), lấy đạo hàm $\dot{V}(z)$ kết hợp bất đẳng thức Young và bổ đề Gronwall dẫn tới **biên ổn định Đầu vào – Trạng thái (Input-to-State Stability – ISS)** theo Khalil [11]:

$$
\dot{V}(z) \le -\frac{\lambda_{\min}(Q)}{2\lambda_{\max}(P)} V(z) + \frac{2\|P B_d W_d\|_2^2}{\lambda_{\min}(Q)} \kappa_d^2 \;\Rightarrow\; V_{\text{ult}}(\kappa_d) = \frac{4\lambda_{\max}(P)\|P B_d W_d\|_2^2}{\lambda_{\min}(Q)^2} \kappa_d^2 \tag{4.3}
$$

Cực đại chính xác sai lệch đầu bút TCP trên hình elip bất biến Lyapunov $\{z : z^T P z \le V_{\text{ult}}(\kappa_d)\}$ được xác định tường minh bằng công thức dạng đóng không bảo thủ quá mức:

$$
\|e_{\text{TCP}}\|_{\text{ISS}}(\kappa_d) = \max_{z^T P z \le V_{\text{ult}}} \|C_{\text{TCP}} z\|_2 = \sqrt{\lambda_{\max}\left(C_{\text{TCP}} P^{-1} C_{\text{TCP}}^T\right) V_{\text{ult}}(\kappa_d)} \tag{4.4}
$$

Phép kiểm chứng được thực thi trên mô hình vật lý **Spong 24 trạng thái collocated thuần (`0` skyhook, đầy đủ phản lực `−1,0·τ_el` Định luật III Newton)** tại toàn bộ **$4$ tư thế đại diện** (`Tâm viết`, `Home`, `Duỗi cực đại 714 mm`, `Thu gọn`) cùng **$8$ đỉnh bất định cực trị đồng thời** ($\pm 20\%$ khối lượng $\times$ $\pm 20\%$ độ cứng $\times$ $\pm 30\%$ cản tại tâm vùng viết). Kết quả cũng được đối chiếu song song với chế độ Stiff-$K_{\text{em}}$ collocated và hệ rút gọn 12 trạng thái (Bảng 4.4 và Hình 4.5).

**Bảng 4.4: Kết quả chứng minh giải tích ổn định Lyapunov liên tục, rời rạc (ISR 1 kHz) và biên ISS (`0` skyhook, đầy đủ `−1,0·τ_el`) trên 4 tư thế chuẩn và 8 góc cực trị**

| Cấu hình & Tư thế kiểm chứng (Bậc) | $\max\mathrm{Re}(\lambda)$ ($\text{s}^{-1}$) | $\lambda_{\min}(P)$ ($> 0$) | $\rho(A_d)$ ($< 1$) | Sai số Frobenius LT / RR ($< 10^{-11}$) | Biên ISS $1\times$ Stribeck+KTE (mm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Tâm viết** — Spong 24-st collocated `v518` (24) | **−5,8622** | $1{,}063 \times 10^{-4}$ | **0,994155** | **$1{,}71 \times 10^{-12}$** / **$1{,}33 \times 10^{-13}$** | **2,3635** |
| **Home** — Spong 24-st collocated `v518` (24) | −5,8622 | $1{,}063 \times 10^{-4}$ | 0,994155 | $2{,}23 \times 10^{-12}$ / $1{,}06 \times 10^{-13}$ | 2,0682 |
| **Duỗi cực đại** (`714 mm`) — Spong 24-st (24) | −2,9415 | $1{,}063 \times 10^{-4}$ | 0,997063 | $1{,}92 \times 10^{-12}$ / $1{,}44 \times 10^{-13}$ | 4,5320 |
| **Thu gọn** (`216 mm`) — Spong 24-st (24) | −5,8622 | $1{,}063 \times 10^{-4}$ | 0,994155 | $1{,}47 \times 10^{-12}$ / $9{,}52 \times 10^{-14}$ | 1,5911 |
| **8 góc cực trị** ($\pm 20\%$ M/K, $\pm 30\%$ $\zeta$) (24) | **−8,0277 .. −4,6217** | $\ge 6{,}168 \times 10^{-5}$ | **$\le 0{,}995389$** | **$\le 4{,}07 \times 10^{-12}$** / **$\le 1{,}64 \times 10^{-13}$** | **1,8002 .. 3,0308** |
| *Đối chiếu:* Tâm viết — Spong Stiff-$K_{\text{em}}$ (24) | −3,2942 | $3{,}682 \times 10^{-5}$ | 0,996711 | $1{,}76 \times 10^{-12}$ / $3{,}19 \times 10^{-13}$ | 1,8117 |
| **Tâm viết** — Hệ kín LQR-Encoder rút gọn (12) | **−9,7653** | $9{,}703 \times 10^{-4}$ | **0,990282** | **$4{,}50 \times 10^{-14}$** / **$3{,}61 \times 10^{-14}$** | **0,3634** |

![Hình 4.5: Chứng minh giải tích ổn định Lyapunov (phổ trị riêng P, cực rời rạc 1 kHz, suy giảm năng lượng V(z(t)) và biên ISS theo nhiễu Stribeck + KTE)](../tính toán, mô phỏng, kết quả/07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/fig10_chung_minh_on_dinh_lyapunov_va_iss.png)

> [!SUCCESS] Kết luận chứng minh giải tích Lyapunov `0` skyhook (`4/4` tư thế + `8/8` đỉnh `100%` PASS)
> 1. **100% đạt chuẩn Hurwitz/Schur không dùng cản ảo *skyhook*:** Đồng bộ quán tính điều khiển `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` (`Kp/Kd/Ki` J2–J5 khớp `6/6` firmware `v518`), toàn bộ **`4/4` tư thế** và **`8/8` đỉnh bất định cực trị** đều xác định dương tuyệt đối ($P, P_d > 0$), sai số Frobenius liên tục $\le 4{,}07 \times 10^{-12} \ll 10^{-11}$, rời rạc $\le 1{,}64 \times 10^{-13}$, $\max\mathrm{Re}(\lambda) = -5{,}8622\text{ s}^{-1}$ và $\rho(A_d) = 0{,}994155 < 1$ tại tâm viết ($\le 0{,}997063$ ở tư thế duỗi cực đại $714\text{ mm}$).
> 2. **Biên ISS bảo thủ giải tích vs đáp ứng thực tế:** Khi loại bỏ *skyhook* ảo và dùng bảng độ lợi khớp `v518`, cận ISS bảo thủ của hệ 24 trạng thái tại tâm viết thu hẹp về **`2,3635 mm`** (rút gọn 12 trạng thái: `0,3634 mm`); toàn bộ đáp ứng mô phỏng thực tế dưới nhiễu $1\times\text{–}3\times$ Stribeck+KTE (**`0,2143–0,6428 mm`**) đều nằm sâu bên trong bao ISS lý thuyết (`2,3635–7,0905 mm`, dự trữ `11×`) với $V(z(t))$ suy giảm đơn điệu $100\%$.

### 4.4.2. Chứng nhận độ bền vững Monte Carlo 5.000 mẫu bất định đồng thời và phân tích độ nhạy Sobol 7 yếu tố

Kiểm chứng ngoài miền tuyến tính hóa thực hiện chiến dịch **Monte Carlo $N = 5\,000$ mẫu độc lập** (`seed = 20260707`, mô hình collocated `0` skyhook, đầy đủ `−1,0·τ_el`, giữ nguyên full khe hở `BL2 = 7,0'` và `1,0×` ma sát SSOT $f_c$) kích đồng thời **`7` nguồn bất định vật lý độc lập**:
- Khối lượng khâu/tải $\pm 20\%$ và độ cứng xoắn hộp số $K_j \pm 20\%$ (dịch tần tổng hợp $-18{,}35\%$ tới $+22{,}47\%$);
- Hệ số cản kết cấu $\zeta \pm 30\%$ và ma sát phi tuyến Stribeck $\pm 25\%$ (`1,0×` SSOT $f_c$, bộ bù PA7 chỉ dùng giá trị danh định);
- Khe hở backlash `SD64` $\pm 15\%$ quanh mức đầy đủ `7,0'` kèm KTE $2\times$;
- Tách riêng **Yếu tố #6** (`encoder_jitter_scale ∈ [0,5×; 1,5×]`) và **Yếu tố #7** (`encoder_quant_phase ∈ [−0,5; +0,5]` lượng tử hóa vi bước độc lập).

Phân vị với khoảng tin cậy `99% CI` (Clopper–Pearson và Bootstrap $2\,000$ lần) tổng hợp ở Bảng 4.5, cùng phân tích độ nhạy **Spearman** ($\rho_s$) và **Sobol Saltelli 7 yếu tố** ($S_1, S_T$, $N_{\text{base}} = 1\,024 \Rightarrow 9\,216$ lần đánh giá/phương án [12]) trên Hình 4.6 (`bang_phan_vi_monte_carlo.csv`).

**Bảng 4.5: Thống kê phân vị, tỷ lệ đạt ngưỡng và khoảng tin cậy 99% CI trên 5.000 mẫu Monte Carlo bất định đồng thời 7 yếu tố (`0` skyhook, Unshaped vs PA7)**

| Phương án & Chỉ tiêu ($N = 5\,000$) | Mean [99% CI] / Median (mm) | P95 / P99 [99% CI] (mm) | Max (mm) | Đạt $< 0{,}15$ / $< 0{,}50\text{ mm}$ [99% CI] | Xác lập TB (ms) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Unshaped (PA1)** — Rung dư AC | 1,3016 [1,2858; 1,3174] / 1,1530 | 2,1559 / 2,3050 [2,2862; 2,3403] | 2,4706 | **0,00%** `[0,00;0,11%]` / **0,24%** `[0,10;0,48%]` | 1.302,8 |
| **Unshaped (PA1)** — Tổng sai số đỉnh | 1,2743 [1,2585; 1,2901] / 1,1139 | 2,1437 / 2,2855 [2,2698; 2,3024] | 2,3848 | **0,00%** `[0,00;0,11%]` / **0,00%** `[0,00;0,11%]` | 1.302,8 |
| **PA7 Full** — Rung dư AC thuần | **0,0577** [0,0550; 0,0603] / **0,0252** | **0,2443** / **0,2961** [0,2928; 0,2996] | **0,3179** | **88,96%** `[87,77;90,07%]` / **100,00%** `[99,89;100%]` | **1.247,9** |
| **PA7 Full** — Tổng sai số đỉnh | **0,0969** [0,0953; 0,0985] / **0,0992** | **0,1708** / **0,2033** [0,2000; 0,2068] | **0,2227** | **89,06%** `[87,88;90,17%]` / **100,00%** `[99,89;100%]` | **1.247,9** |

![Hình 4.6: Chứng nhận Monte Carlo 5.000 mẫu bất định đồng thời (Histogram, ECDF 99% CI và phân tích độ nhạy Spearman / Sobol 7 yếu tố)](../tính toán, mô phỏng, kết quả/07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung/fig11_chung_nhan_monte_carlo_5000_mau.png)

Phân tích Bảng 4.5 và Hình 4.6 rút ra ba kết quả trọng yếu:
1. **Triệt rung mạnh mẽ trên toàn miền bất định 7 yếu tố:** So với PA1 (có `0/5.000` mẫu đạt `< 0,50 mm` về tổng đỉnh), **PA7** giảm trung bình rung dư AC **`−95,57%`** (`1,3016 → 0,0577 mm`), giảm tổng đỉnh **`−92,40%`** (`1,2743 → 0,0969 mm`), giảm `P99` tổng đỉnh **`−91,10%`** (`2,2855 → 0,2033 mm`), và mẫu cực trị xấu nhất (`0,2227 mm`) vẫn thấp hơn **`2,25×`** ngưỡng tiêu chuẩn thư pháp `0,50 mm`.
2. **Độ tin cậy thống kê `99% CI`:** Đủ **`5.000/5.000` (`100,0%`)** mẫu PA7 đạt **`< 0,50 mm`** (Clopper–Pearson hai phía `[99,8941%; 100%]`, một phía `≥ 99,9079%`), **`4.453/5.000` (`89,06%`)** mẫu đạt ngưỡng siêu chặt **`< 0,15 mm`** về tổng đỉnh (riêng rung dư AC thuần đạt **`4.448/5.000` = `88,96%` `< 0,15 mm`**).
3. **Kiểm toán Sobol 7 yếu tố hợp lệ `7/7` (`sum(S_1) = 0,0829 ≤ 1,0`):** Trên PA1, hai yếu tố tuyến tính chi phối là khối lượng ($S_1 = 26{,}7\%,\; S_T = 72{,}4\%,\; \rho_s = +0{,}4079$) và độ cứng $K_j$ ($S_1 = 24{,}9\%,\; S_T = 67{,}4\%,\; \rho_s = -0{,}4290$). Khi bật **PA7**, thành phần bậc 1 của mọi yếu tố đều bị nén sâu ($\sum_{i=1}^{7} S_{1,i} = 0{,}0829 \le 1{,}0$, `7/7` chỉ số hợp lệ không âm); phương sai dư siêu nhỏ (`≈ 97 µm`) chuyển sang các tương tác phi tuyến bậc cao của ma sát Stribeck ($S_T = 77{,}7\%$), khối lượng ($S_T = 71{,}2\%$), độ cứng ($S_T = 68{,}1\%$), khe hở backlash ($37{,}8\%$) và cản ($37{,}4\%$), còn lượng tử hóa và jitter Encoder `4000 CPR` chỉ chiếm $< 0{,}02\%$ ($S_T = 0{,}01\% / 0{,}00\%$).

---

## 4.5. Bản đồ tần số riêng 225 tư thế vùng viết thư pháp và phân tích đáp ứng tần số FRF $H(j\omega)$

### 4.5.1. Quét lưới 15 × 15 = 225 tư thế phủ kín bàn viết và chứng minh rung dư $V(f, \zeta) < 5\%$ cố định tham số

Mở rộng kết quả quét vùng viết trung tâm ở Mục 3.3, mô-đun `08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF/run_08_ban_do_225_tu_the_va_frf.py` khảo sát đầy đủ trên **lưới $15 \times 15 = 225$ tư thế** phủ kín mặt bàn viết thư pháp thực tế: $x \in [220,\; 480]\text{ mm}$, $y \in [-220,\; +220]\text{ mm}$ (diện tích $260 \times 440\text{ mm}$), $z = z_{\text{write}} = 0{,}0\text{ mm}$ và tư thế ngòi bút chuẩn $R_{\text{write}} = \text{RPY}(-170^\circ,\; 12^\circ,\; 0^\circ)$. Phép tính sử dụng đúng hình học DH hiệu chuẩn (`134 / 373 / 258 mm`), ma trận quán tính $M(q)$ và độ cứng nối tiếp $K_j$ của $29$ chi tiết ($17{,}9933\text{ kg}$). Tại từng nút lưới $(x_m, y_n)$, hệ giải động học nghịch 6-DOF và bài toán trị riêng tổng quát:

$$
\det\left(K_j - \omega_k^2(x_m, y_n)\,M\left(q(x_m, y_n)\right)\right) = 0, \qquad r_{J,1}(x_m, y_n) = \frac{M_{11}\left(q(x_m, y_n)\right)}{J_{\text{arm},1}} \tag{4.5}
$$

Toàn bộ **`225 / 225` tư thế (`100,0%`)** đều hợp lệ trong giới hạn khớp cứng với sai số khép kín IK–FK cực đại chỉ **`2,47 × 10⁻¹³ mm`**:
- **Mode 1 $f_1(x, y)$:** Biến thiên từ **`9,761 Hz`** (mép xa nhất $x = 480\text{ mm}, |y| = 220\text{ mm}$) lên **`18,608 Hz`** (mép thu gần $x = 220\text{ mm}, y = 0\text{ mm}$), trung bình `14,199 Hz`, biên độ biến thiên lên tới **`±31,15%`** (trong đó `180/225` điểm do J1 chi phối và `45/225` điểm ở mép gần xảy ra hoán đổi mode sang J2/J3).
- **Mode 2 $f_2(x, y)$:** Biến thiên từ **`12,432 Hz`** tới **`21,771 Hz`** (trung bình `15,902 Hz`, **`±29,37%`**); dải hợp nhất hai mode trội trải rộng liên tục trên toàn miền **`9,761–21,771 Hz`** (tỷ số đỉnh/đáy $2{,}23\times$).
- **Mode 3 $f_3(x, y)$:** Biến thiên ổn định hơn từ **`23,933 Hz`** tới **`29,929 Hz`** (trung bình `25,211 Hz`, **`±11,89%`**).
- **Tỷ số lệch quán tính khớp đế $r_{J,1}(x, y)$:** Dao động từ **`19,77`** tới **`98,17`** (trung bình `50,24`), tức **`100%` toàn bộ $225$ vị trí** trên mặt bàn viết đều vượt ngưỡng $10{:}1$ từ $2{,}0$ đến $9{,}8$ lần.

Nhằm kiểm chứng khả năng triệt rung không cần chuyển đổi tham số theo vị trí (Zero Gain-Scheduling), hàm độ nhạy rung dư lý thuyết $V(f, \zeta = 0{,}035)$ theo (2.15) được tính trực tiếp trên **toàn bộ $225$ tư thế** cho $5$ cấu hình bộ tạo dạng xung có **tham số cố định** (Bảng 4.6). Năm cấu hình gồm `ZV`, `ZVD`, `EI 5%` đơn mode ($f_{n1} = 12{,}252\text{ Hz}$), `2-Mode ZVD danh định` ($12{,}252 \times 14{,}539\text{ Hz}$), và **`2-Mode EI 5% PA7 cố định`** ghép tích chập $S_{\text{EI}}(12{,}252\text{ Hz}) ∗ S_{\text{EI}}(18{,}500\text{ Hz})$ (`9` xung dương chuẩn hóa, tổng trễ $135{,}76\text{ ms}$, trễ nhóm $63{,}96\text{ ms}$, tổng trọng số Q31 chính xác $2^{31} = 2\,147\,483\,648$ với $0$ xung trôi).

**Bảng 4.6: Đối chiếu biên độ rung dư lý thuyết $V(f, \zeta = 0{,}035)$ trên toàn bộ 225 tư thế bàn viết với bộ tham số cố định (không đổi theo vị trí)**

| Bộ tạo dạng xung cố định (Tần số thiết kế) | Số xung / Tổng trễ (ms) | Mode 1 (`9,76–18,61 Hz`): TB / Max (%) · Đạt $< 5\%$ | Mode 2 (`12,43–21,77 Hz`): TB / Max (%) · Đạt $< 5\%$ | Cả 2 mode: Max (%) | Đạt $< 5\%$ cả 2 mode (225 điểm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **ZV** (`12,252 Hz`) | 2 / 40,83 | 28,86 / 66,88 · 24/225 (10,7%) | 40,03 / 85,14 · 2/225 (0,9%) | 85,14 | **0/225 (0,0%)** |
| **ZVD** (`12,252 Hz`) | 3 / 81,67 | 12,62 / 44,74 · 110/225 (48,9%) | 20,17 / 72,48 · 51/225 (22,7%) | 72,48 | **44/225 (19,6%)** |
| **EI 5% đơn mode** (`12,252 Hz`) | 3 / 81,67 | 11,69 / 42,61 · 133/225 (59,1%) | 17,66 / 71,96 · 81/225 (36,0%) | 71,96 | **81/225 (36,0%)** |
| **2-Mode ZVD danh định** (`12,252 × 14,539 Hz`) | 9 / 150,49 | 1,02 / 7,03 · 212/225 (94,2%) | 2,74 / 30,44 · 190/225 (84,4%) | 30,44 | **190/225 (84,4%)** |
| **2-Mode EI 5% PA7 cố định** (`12,252 × 18,500 Hz`) | **9 / 135,76** | **0,73 / 2,04** · **225/225 (100%)** | **0,59 / 2,18** · **225/225 (100%)** | **2,18** | **225/225 (100,0%)** |

Bảng 4.6 chứng minh trên bàn viết $260 \times 440\text{ mm}$ ($\pm 31{,}15\%$ biến thiên tần số), các bộ lọc đơn mode cố định chỉ đạt $0\%\text{–}36{,}0\%$ tư thế dưới $5\%$. Ngược lại, **2-Mode EI 5% PA7 cố định** (`12,252 × 18,500 Hz`) rút trễ ngắn hơn `14,73 ms` so với 2-Mode ZVD (`135,76` vs `150,49 ms`), giữ rung dư cực đại ở **`2,04%`** (Mode 1) và **`2,18%`** (Mode 2) — đạt **`225/225 (100%) < 5%`** mà **không cần đổi tham số theo vị trí**; ghép thêm Biquad Notch $f_3 = 25{,}790\text{ Hz}$ ($Q = 5{,}0$) hạ rung dư TB Mode 3 từ `15,63%` xuống `6,36%`.

### 4.5.2. Hàm đáp ứng tần số FRF Bode $H(j\omega)$ (1–300 Hz), suy giảm cộng hưởng và biên ổn định collocated ($T_d = 1{,}2\text{ ms}$)

Trên mô hình đầy đủ **Spong 12 bậc tự do ($24$ trạng thái, `0` skyhook)** tại tâm vùng viết thư pháp, ma trận hàm truyền động học $H_{\text{CL}}(j\omega) = \left[(-\omega^2 M_{12} + j\omega D_{12,\text{cl}} + K_{12,\text{cl}})^{-1} F_{\text{cl}}\right]_{1:6,\;1:6}$ được ghép nối tiếp sau tầng tiền định hình ổn định chặt gồm `2-Mode EI 5%` và `Biquad Notch DF2T` ($f_s = 1\,000\text{ Hz}$, kênh J3 đủ 3 khâu nối tiếp `14,539 / 16,600 / 25,790 Hz`, tổng `1/1/3` khâu trên `K1/K2/K3`) theo biểu thức tần số chính xác:

$$
H_{\text{PA7}}(j\omega) = H_{\text{CL, LQR+DOB}}(j\omega)\,P_{\text{FF}}(j\omega), \qquad P_{\text{FF}}(j\omega) = S_{\text{2M}}(j\omega)\,\operatorname{diag}\left(H_{N1},\; H_{N2},\; H_{N2}H_{N,\text{16,6}}H_{N3},\; 1,\; 1,\; 1\right) \tag{4.6}
$$

trong đó $S_{\text{2M}}(j\omega) = \sum_{k=1}^{9} A_k e^{-j\omega t_k}$, $H_{N_r}(e^{j\omega T_s})$ là Biquad Notch tại $f_1, f_2, 16{,}600\text{ Hz}, f_3$, và biên độ MIMO TCP chuẩn hóa DC $0\text{ dB}$ là $\bar{H}_{\text{TCP}}(j\omega) = \sigma_{\max}(J_{\text{pos}} H(j\omega)) / \sigma_{\max}(J_{\text{pos}})$. Góc dự trữ pha (`PM°`) và dự trữ biên (`GM dB`) của vòng kín collocated chuẩn hóa `L_coll` (đồng bộ `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` khớp 6/6 độ lợi `Kp/Kd/Ki` của firmware `v518`, gỡ hệ số ảo `kd_j1 = 0,55`) được kiểm định đồng thời ở chế độ rời rạc `0,628 ms`, trễ vòng số toàn phần **`v509–v518` $T_d = 1{,}2\text{ ms}$** và chế độ giảm chấn tốc độ thấp `Mode 1U` (`kd_scale = 0,40`) (Bảng 4.7 và Hình 4.7).

**Bảng 4.7: Định lượng suy giảm đỉnh cộng hưởng FRF (1–300 Hz, `0` skyhook) tại $f_1, f_2, f_3$ và Biên ổn định collocated chuẩn hóa `L_coll` (PM / GM tại $T_d = 1{,}2\text{ ms}$)**

| Kênh / Chỉ tiêu đánh giá FRF (`writing_center`, $1\text{–}300\text{ Hz}$) | Vòng hở không lọc (PA1) | Vòng kín LQR-Enc Collocated | PA7 toàn phần (2-Mode + Notch 3 tầng K3 + LQR) | Mức suy giảm / Cải thiện PA7 vs Vòng hở |
| :--- | :---: | :---: | :---: | :---: |
| **Đỉnh Mode 1 ($f_1 = 12{,}252\text{ Hz}$)** — Đơn trục J1 / MIMO TCP (dB) | `+24,64` / `+21,43` | `+21,34` / `+18,14` | **`−51,75`** (`−35,08` dải $\pm 1{,}5\%$) / **`−29,76`** | **−76,39 dB** (J1) · **−51,19 dB** (TCP) |
| **Đỉnh Mode 2 ($f_2 = 14{,}539\text{ Hz}$)** — Đơn trục J2 / MIMO TCP (dB) | `+21,41` / `+24,54` | `+17,69` / `+20,76` | **`−68,06`** (`−50,76` dải $\pm 1{,}5\%$) / **`−47,00`** | **−89,47 dB** (J2) · **−71,54 dB** (TCP) |
| **Đỉnh Mode 3 ($f_3 = 25{,}790\text{ Hz}$)** — Đơn trục J3 / MIMO TCP (dB) | `+16,86` / `+16,18` | `+12,77` / `+12,13` | **`−44,79`** (`−14,37` dải $\pm 1{,}5\%$) / **`−2,27`** | **−61,65 dB** (J3) · **−18,45 dB** (TCP) |
| **Biên collocated trục J1** — `0,628 ms` / **`T_d = 1,2 ms`** *(Mode 1U)* | `3,36°` ($f_{gc}=12{,}24\text{ Hz}$) | `78,90°` (`8,05 dB`) / **`78,50°` (`5,23 dB`)** (Mode 1U: **46,37° / 12,90 dB**) | **Bảo toàn `78,50°` / `5,23 dB`** (Mode 1U: **46,37° / 12,90 dB**) | **Tăng PM `23,36×`**, Mode 1U `GM = 12,90 dB` |
| **Biên collocated trục J2** — `0,628 ms` / **`T_d = 1,2 ms`** | `4,88°` ($f_{gc}=14{,}53\text{ Hz}$) | `79,27°` (`13,22 dB`) / **`77,56°` (`10,01 dB`)** | **Bảo toàn `77,56°` / `10,01 dB`** (`T_d = 1,2 ms`) | **Tăng PM `15,89×`**, `GM = 10,01 dB` |
| **Biên collocated trục J3** — `0,628 ms` / **`T_d = 1,2 ms`** | `8,29°` ($f_{gc}=25{,}60\text{ Hz}$) | `91,89°` (`11,37 dB`) / **`89,24°` (`9,11 dB`)** | **Bảo toàn `89,24°` / `9,11 dB`** (`T_d = 1,2 ms`) | **Tăng PM `10,76×`**, `GM = 9,11 dB` |

![Hình 4.7: Bản đồ tần số riêng f₁(x,y), f₂(x,y) trên 225 tư thế vùng viết, chứng minh rung dư PA7 < 5% cố định và đồ thị FRF Bode H(jω) (1–300 Hz) kèm biên collocated Td = 1,2 ms](../tính toán, mô phỏng, kết quả/08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF/fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png)

> [!SUCCESS] Kết luận định lượng từ Bản đồ 225 tư thế và FRF Bode collocated ($T_d = 1{,}2\text{ ms}$)
> Bộ định hình `2-Mode EI 5%` cố định (`12,252 × 18,500 Hz`, `9` xung Q31, $T = 135{,}76\text{ ms}$) đạt **`225/225` điểm (`100,0%`) $< 5\%$** (`Max = 2,18%`) mà không cần chuyển bảng theo tư thế. Nhờ đặt tiền định hình ngoài vòng phản hồi [13], **PA7** bảo toàn nguyên vẹn biên ổn định collocated chuẩn hóa `L_coll` tại trễ toàn phần **`T_d = 1,2 ms`**: **J1 `78,50° / 5,23 dB`** (khi bật giảm chấn **`Mode 1U` `kd_scale = 0,40`**: **`46,37° / 12,90 dB`** đạt chuẩn `≥ 45° / ≥ 6 dB`), **J2 `77,56° / 10,01 dB`** và **J3 `89,24° / 9,11 dB`**. Đồng thời, PA7 khoét sâu các đỉnh cộng hưởng MIMO TCP tới **`−51,19 / −71,54 / −18,45 dB`** tại $f_1, f_2, f_3$.

---

## 4.6. Bù độ võng đàn hồi TCP trên 225 tư thế, phi tuyến Backlash – Stick-Slip LuGre và đánh giá chuẩn ISO 9283

### 4.6.1. Bản đồ độ võng đàn hồi tĩnh/bán tĩnh đầu bút TCP trên 225 tư thế và quy luật bù trực tuyến

Trong cấu trúc phần cứng thật của đồ án, toàn bộ $6$ encoder `4000 CPR` đều gắn phía sau động cơ (trước hộp giảm tốc — *collocated sensing*). Do đó, ngay cả khi vòng kín `PA7 (v504)` giữ sai số góc phía trục động cơ tiến về $0$, trọng lượng thực $16{,}7292\text{ kg}$ của $6$ khâu chuyển động vẫn tác dụng mô-men trọng trường $\tau_g(q)$ làm xoắn các hộp giảm tốc theo phương trình cân bằng tĩnh Spong (2.5), kéo đầu bút TCP bị **võng sụp xuống dưới mặt phẳng giấy viết $z = 0$**:

$$
\Delta q_{\text{elast}}(q) = -K_j^{-1}\tau_g(q), \qquad \delta_{\text{TCP}}(x,y) = J_v(q)\,\Delta q_{\text{elast}}(q) = -J_v(q)\,K_j^{-1}\tau_g(q) \tag{4.7}
$$

Để triệt tiêu sụp đầu bút gây nhòe mực ở mép xa và đứt nét ở mép gần mà không cần thêm cảm biến phía tải, firmware `v505–v509` tích hợp trực tuyến quy luật **bù độ võng đàn hồi tĩnh/bán tĩnh** với $\alpha_{\text{comp}} = 0{,}985$, ngưỡng kẹp cứng $\Delta q_{\max} = 0{,}35^\circ$ ($\pm 0{,}00610865\text{ rad}$), hệ số làm mượt chuyển nóng `α_comp_lpf = 0,125` (`8 ms`) và `pre-seed = 1,0` khi đứng yên lúc bật sẵn:

$$
q_{\text{cmd,comp}} = q_{\text{ref}} + \operatorname{clip}\left(\alpha_{\text{comp}}\,K_j^{-1}\tau_g(q_{\text{ref}}),\; -\Delta q_{\max},\; +\Delta q_{\max}\right), \qquad \Delta q_{\max} = 0\text{,}35^\circ \tag{4.8}
$$

Mô-đun `09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre/run_09_bu_vong_backlash_lugre_iso9283.py` giải chính xác phương trình cân bằng tĩnh phi tuyến $q_{\text{act}} + \Delta q_{\text{elast}}(\tau_g(q_{\text{act}})) = q_{\text{cmd}}$ (sai số hội tụ $< 10^{-11}\text{ rad}$, đồng thời đối chiếu với xấp xỉ tuyến tính Jacobian sai khác cực đại chỉ $0{,}00252\text{ mm}$) trên toàn bộ lưới **$15 \times 15 = 225$ tư thế** mặt bàn viết ($x \in [220, 480]\text{ mm}$, $y \in [-220, +220]\text{ mm}$, $z = 0\text{ mm}$). Kết quả kiểm chứng trên mô hình danh định, mô hình phi tuyến 3 đoạn hộp số sóng `CSF-17-100` (J3) và kịch bản bất định độ cứng hộp số $\pm 5\%$ được tổng hợp tại Bảng 4.8.

**Bảng 4.8: Thống kê độ võng đàn hồi tĩnh đầu bút TCP ($\delta_Z$ và $\|\delta_{\text{TCP}}\|_{3\text{D}}$) trên 225 tư thế bàn viết trước và sau bù trực tuyến $K_j^{-1}\tau_g(q)$**

| Cấu hình & Kịch bản kiểm chứng (225 tư thế bàn viết) | $\delta_Z$ Min .. Max (mm) | $\delta_Z$ RMS / Đỉnh (mm) | Chênh phẳng $\Delta Z_{\text{pp}}$ (mm) | Đỉnh $‖\delta_{3\text{D}}‖$ (mm) | Mức giảm RMS $\delta_Z$ (%) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Trước bù** ($\tau_{g2,\max} = 30{,}68\text{ N·m}$, $\tau_{g3,\max} = 13{,}79\text{ N·m}$) | `−1,5841 .. −0,4546` | 0,9280 / 1,5841 | 1,1295 | 1,8525 | — *(mốc chuẩn)* |
| **Sau bù trực tuyến `v505–v509`** ($\alpha = 0{,}985$, kẹp $\pm 0{,}35^\circ$, `4000 PPR`) | **`−0,0278 .. −0,0030`** | **0,0145** / **0,0278** | **0,0248** | **0,0394** | **−98,44%** |
| **Bù toàn phần lý tưởng** ($\alpha = 1{,}000$, lượng tử hóa `4000 PPR`) | `−0,0069 .. +0,0063` | 0,0029 / 0,0069 | 0,0132 | — | **−99,69%** |
| **Bền vững phi tuyến 3 đoạn `CSF-17`** (J3 $K_1/K_2/K_3$, giữ $\alpha = 0{,}985$) | **`+0,0009 .. +0,0201`** | **0,0112** / **0,0201** | **0,0192** | — | **−98,79%** |
| **Bền vững bất định độ cứng $+5\%$ / $-5\%$** (giữ cố định $\alpha = 0{,}985$) | `+0,0120 .. +0,0547` / `−0,1113 .. −0,0272` | `0,0302` / `0,0547` · `0,0632` / `0,1113` | `0,0428` / `0,0840` | — | **−96,75% / −93,19%** |

Bảng 4.8 chỉ rõ trước khi bù, xoắn tĩnh cực đại ở J2 ($0{,}1366^\circ$) và J3 ($0{,}0942^\circ$) kéo đầu bút sụp từ **$-0{,}4546\text{ mm}$** xuống **$-1{,}5841\text{ mm}$** ($\Delta Z_{\text{pp}} = 1{,}1295\text{ mm}$). Quy luật bù (4.8) với $\alpha_{\text{comp}} = 0{,}985$ giảm RMS $\delta_Z$ **`98,44%`** (còn **`0,0145 mm`**), thu hẹp chênh phẳng $45{,}6\times$ về **`0,0248 mm`**, giữ $\|\delta_{3\text{D}}\|_{\max} = 0{,}0394\text{ mm}$ (`0/225` điểm chạm ngưỡng kẹp $0{,}35^\circ$, góc bù max $0{,}1345^\circ$), và duy trì triệt võng **`−93,19%` đến `−98,79%`** cả khi `CSF-17` phi tuyến 3 đoạn hoặc lệch độ cứng $\pm 5\%$.

### 4.6.2. Mô phỏng phi tuyến Backlash – Stick-Slip LuGre tại góc đổi chiều và đánh giá chuẩn ISO 9283

Để kiểm chứng đồng thời độ võng tĩnh, khe hở rơ lắc hộp số (Backlash Dead-Zone) và dao động dính – trượt (Stick-Slip) khi các trục đổi chiều vận tốc qua $0$, hệ Spong 6-DOF phi tuyến đầy đủ được tích phân trên **quỹ đạo Hình thoi đổi chiều chuẩn ISO 9283**. Quỹ đạo chạy qua $P_0(450, 0) \to P_1(375, +85) \to P_2(300, 0) \to P_3(375, -85) \to P_0(450, 0)\text{ mm}$ ($z = 0\text{ mm}$, $T_{\text{move}} = 6{,}40\text{ s}$ kèm $0{,}55\text{ s}$ giữ tĩnh xác lập) và được kiểm chứng mở rộng trên **$3$ chữ thư pháp thực tế (`A.xlsx`, `Đ.xlsx`, `X.xlsx`)**.

Trên từng khớp $i = 1,\dots,6$, đối tượng mô phỏng kết hợp khe hở $\beta_{\text{bl},i}$ (J1 `1,0'`, J2 `SD64 P1 = 7,0'` / cực biên `P2 = 12,0'` với **khử hoàn toàn Oracle P2** — bộ bù chỉ dùng tham số danh định P1) và **mô hình ma sát động học LuGre 6 trạng thái lông chải $z_i(t)$** theo hệ phương trình (2.14a)–(2.14b) [4]. Để triệt tiêu hoàn toàn trễ pha ở ma sát nhớt tuyến tính đồng thời xóa bất đối xứng nhánh ma sát nhớt giữa Feedforward và DOB, firmware thực thi **`lqr_enc_vib.c :: eval_fric_blended_f32(), lqr_step_dob_ctrl_itcm()` (`v509`–`v518`)** áp dụng bộ lọc LPF $\alpha_{\text{lpf}} = 0{,}52$ **chỉ lên thành phần phi tuyến Coulomb–Stribeck** ($g_i(v_{\text{eff},i})$ từ (2.14b), lớp biên mềm $v_{\varepsilon,\text{eff},i} = 1{,}20\,v_{\varepsilon,i}$; ngoại lệ trục đế `J1-D` dùng $1{,}60\,v_{\varepsilon,1}$), còn thành phần nhớt tuyến tính $b_{v,i}v_{\text{visc},i}$ **tách ngoài LPF**, rồi cộng tổng và kẹp cứng $\pm 0{,}25\,\tau_{\text{cap},i}$:

$$
\hat{\tau}_{\text{coul},i}[k] = \operatorname{clip}\left((1 - \alpha_{\text{lpf}})\hat{\tau}_{\text{coul},i}[k-1] + \alpha_{\text{lpf}}\,g_i(v_{\text{eff},i})\tanh\left(\frac{v_{\text{eff},i}}{1\text{,}20\,v_{\varepsilon,i}}\right),\; \pm 0\text{,}25\,\tau_{\text{cap},i}\right) \tag{4.9a}
$$

$$
\hat{\tau}_{\text{fric},i}[k] = \operatorname{clip}\left(\hat{\tau}_{\text{coul},i}[k] + b_{v,i}v_{\text{visc},i},\; \pm 0\text{,}25\,\tau_{\text{cap},i}\right) \tag{4.9b}
$$

Trong kiến trúc đầy đủ kết hợp tầng `PA7` và bù võng (4.8), hai cơ chế bổ trợ gồm:
1. **Bù rơ lắc theo dấu tải & LuGre đối xứng `v509`:** Trên trục chịu trọng lực (J2, J3), mặt răng tiếp xúc phụ thuộc dấu mô-men tổng $\tau_{\text{load},i} = \tau_{g,i} + \hat{\tau}_{f,i} + (M\ddot{q}_{\text{ref}})_i$ (Module 09 khảo sát $\Delta\theta_{\text{bl+f},i} = \gamma_{\text{bl}}(\beta_{\text{bl},i}/2)\tanh(\tau_{\text{load},i}/\tau_{\text{th},i}) + K_{j,i}^{-1}\hat{\tau}_{f,\text{LuGre},i}$ kẹp $0{,}30\,T_{N,i}$). Trên firmware **`v509`**, công thức (4.9a)–(4.9b) chạy đối xứng $1:1$ giữa nhánh **Feedforward** ($v_{\text{eff},i} = \dot{q}_{\text{ref},i} + 20{,}0\,e_{p,i}$, tách nhớt $b_{v,i}\dot{q}_{\text{ref},i}$ ngoài LPF) và nhánh **DOB** (`v508_tau_fric_dob_state`, $v_{\text{eff},i} = v_{\text{visc},i} = v_{\text{dob},i} = \hat{\omega}_{\text{AB},i}$, tách nhớt $b_{v,i}v_{\text{dob},i}$ ngoài LPF), kẹp $\pm 0{,}25\,\tau_{\text{cap},i}$.
2. **Bộ lọc trạng thái EKF ($\alpha$-$\beta$ DARE tại $f_s = 1\text{ kHz}$ [15]):** Thay sai phân vận tốc thô bằng bước dự báo (4.10a) và cập nhật đo (4.10b) cho ước lượng góc $\hat{\theta}_k$ ($\text{rad}$) và vận tốc góc rotor quy đổi $\hat{\omega}_k$ ($\text{rad/s}$):

$$
\hat{\theta}_{k|k-1} = \hat{\theta}_{k-1} + T_s \hat{\omega}_{k-1} + \frac{1}{2}T_s^2 a_{\text{ref}}, \qquad \hat{\omega}_{k|k-1} = \hat{\omega}_{k-1} + T_s a_{\text{ref}} \tag{4.10a}
$$

$$
\hat{\theta}_k = \hat{\theta}_{k|k-1} + \alpha_i (\theta_{\text{enc},k} - \hat{\theta}_{k|k-1}), \qquad \hat{\omega}_k = \hat{\omega}_{k|k-1} + \frac{\beta_i}{T_s}(\theta_{\text{enc},k} - \hat{\theta}_{k|k-1}) \tag{4.10b}
$$

với cặp $(\alpha_i, \beta_i)$ tính chính xác từ phương trình Riccati rời rạc DARE ứng với phương sai lượng tử hóa Encoder `4000 CPR` $R_i = \Delta q_{\text{enc},i}^2 / 12$. Kết quả đối chiếu $4$ cấu hình theo bộ tiêu chuẩn công nghiệp **ISO 9283:1998** [14] (`AT` — Path Accuracy 3D, `CO` — Cornering Overshoot / Quadrant Glitch tại góc đổi chiều, `ST` — Settling Time vào dải $\pm 0{,}15\text{ mm}$ và $\pm 0{,}10\text{ mm}$, `RMS_Z` — độ phẳng nét Z, cùng biên độ rung dải $10\text{–}160\text{ Hz}$) được trình bày tại Bảng 4.9 và Hình 4.8.

**Bảng 4.9: Đánh giá định lượng 4 cấu hình điều khiển theo chuẩn ISO 9283:1998 và biên độ rung "ặc-ặc" dải 10–160 Hz (`0` skyhook, `−1,0·τ_el`, Hình thoi đổi chiều & 3 chữ thật A, Đ, X)**

| Kịch bản & Cấu hình điều khiển | `AT` Max / RMS 3D (mm) | `CO` XY / 3D (mm) | `RMS_Z` / Đỉnh $\delta_Z$ (mm) | `ST` $\pm 0{,}15$/$0{,}10$ (ms) · Rung `10–160 Hz` (mm) | Nhận xét cơ chế vật lý |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Hình thoi SSOT (`SD64 P1 = 7'`) — C1: Không bù** | 2,0018 / 1,4781 | 1,0200 / 1,6228 | 1,2655 / 1,6751 | `ST_ac 155,0` (`>550`) · 0,10092 | Rung mạnh `12,8 Hz`, sụp Z nặng & giật góc đổi chiều |
| **Hình thoi SSOT — C2: Chỉ PA7 (`v504`)** | 2,1260 / 1,4664 | 0,9088 / 1,5894 | 1,2572 / 1,7044 | `ST_ac 8,0` (`>550`) · 0,05740 | Dập rung AC `−43,1%`, nhưng vẫn sụp Z tĩnh `1,26 mm` |
| **Hình thoi SSOT — C3: PA7 + Bù võng** | 0,9520 / 0,4754 | 0,2757 / 0,4648 | 0,3928 / 0,6332 | `ST_ac 9,0` (`>550`) · 0,05691 | Xóa võng đàn hồi, còn lệch khe hở `SD64` (`0,39 mm`) & LuGre |
| **Hình thoi SSOT — C4: Full Hybrid `v518`** | **0,6171 / 0,2689** | **0,1500 / 0,1526** | **0,0570 / 0,2141** | **`ST_ac 55,0`** (`e_end 0,153`) · **0,05655** | **Giảm vs C1: AT −69,17%, CO −85,29%, Z −95,50%, Vib −43,97%** |
| *Cực biên `SD64 P2 = 12'` (0 Oracle) — C1 / C3 /* **C4 `v518`** | 2,40 / 1,28 / **0,9309** | 1,21 / 0,46 / **0,3311** | 1,58 / 0,71 / **0,3345** | `ST_ac` 155 / 9 / **55,0** · 0,1006 / 0,0569 / **0,0565** | Trung thực khi không biết trước P2: vẫn giảm AT `−61,2%`, Z `−78,8%` |
| *Chữ A thật (`14,35 s`) — C1 vs* **C4 `v518`** | RMS 1,518 → **0,328** | 8,132 → **0,685** | 1,396 → **0,069** | `ST15` $350$ → **60,0** · 1,5112 → **0,0665** | Giảm `RMS_Z` **−95,1%**, rung `10–160 Hz` **−95,6%** |
| *Chữ Đ thật (`31,82 s`) — C1 vs* **C4 `v518`** | RMS 1,304 → **0,376** | 4,603 → **2,443** | 1,438 → **0,073** | `ST_ac` **27,0** · 0,8298 → **0,0474** | Giảm `RMS_Z` **−95,0%**, rung `10–160 Hz` **−94,3%** |
| *Chữ X thật (`29,24 s`) — C1 vs* **C4 `v518`** | RMS 1,474 → **0,315** | 5,257 → **2,865** | 1,352 → **0,074** | `ST_ac` **83,0** · 0,4719 → **0,0373** | Giảm `RMS_Z` **−94,5%**, rung `10–160 Hz` **−92,1%** |

![Hình 4.8: Bản đồ độ võng đàn hồi TCP trên 225 tư thế trước và sau bù trực tuyến, sai số đổi chiều Backlash + Stick-Slip LuGre (phổ 10–160 Hz) và đối chiếu 4 cấu hình theo chuẩn ISO 9283](../tính toán, mô phỏng, kết quả/09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre/fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png)

### 4.6.3. Phân vai Module 09 và bộ thông số nhúng hợp nhất Firmware `v509–v518` (`firmware_v509_unified_ssot`)

Để bảo đảm tính minh bạch dữ liệu (đồng bộ tham số hợp nhất giữa mô phỏng và firmware), Bảng 4.10 đối chiếu trực tiếp hai lớp thông số:
- **Lớp khảo sát lý thuyết Module `06/09` (`compliance_lugre_ekf_v505`):** Cung cấp 1:1 thông số bù độ võng ($K_j^{-1}$, $\alpha_{\text{comp}} = 0{,}985$, kẹp $\pm 0{,}35^\circ$), ma sát Coulomb $\tau_c$ và ma sát nhớt $b_v$, đi cùng bảng khảo sát **EKF 2 trạng thái ($\alpha, \beta$)** và **LuGre gốc** ($v_s = 0{,}012\text{–}0{,}030\text{ rad/s}$) phục vụ mô phỏng Hình thoi ISO 9283 ở Bảng 4.9.
- **Lớp thực thi Firmware chốt `lqr_enc_vib.c v509–v518` (`0x77`, khóa `firmware_v509_unified_ssot`):** Nạp trực tiếp bù võng (4.8) ($\alpha_{\text{comp}} = 0{,}985$, kẹp $\pm 0{,}35^\circ = \pm 0{,}00610865\text{ rad}$, $\alpha_{\text{comp,lpf}} = 0{,}125$ [`8 ms`], `pre-seed = 1,0` + warm-start `250 ms`) và LuGre tách nhánh nhớt $b_v v$ ngoài LPF (4.9a)–(4.9b) (`LUGRE_LPF_ALPHA = 0,52`, `VEPS_SCALE = 1,20` [`J1-D: 1,60`], `KEP = 20,0`, kẹp `25%` $\tau_{\text{cap}} = [5{,}625;\; 32{,}0;\; 13{,}5;\; 7{,}5;\; 6{,}625;\; 0{,}2125]\text{ N·m}$). Khối **Parallel EKF 3 trạng thái 2 bước** giải DARE tại `λ_d = 0,995` (khớp `0,000000` bảng C `γ_base`) rồi chạy runtime với `λ_d = 0,940`, `γ_scale = 0,60` (`ρ_obs ≤ 0,9454`, pha trộn $\dot{q}_{\text{damp},i} = 0{,}84\,\dot{q}_{\text{AB},i} + 0{,}16\,\hat{\omega}_{\text{EKF},i}$).

**Bảng 4.10: Đối chiếu thông số nhúng giữa khảo sát Module 09 (`compliance_lugre_ekf_v505`) và Firmware chốt `lqr_enc_vib.c v509–v518` (ISR 1 kHz)**

| Trục | $K_j^{-1}$ ($\text{rad/N·m}$) · $\Delta q_{\max}$ (°) *(1:1 FW)* | LuGre $\tau_c$ *(1:1)* / $\tau_s$ Module 09 → FW `v509–v518` (N·m) | $v_s$ Module 09 → FW `v509–v518` ($\text{rad/s}$) / $b_v$ *(1:1)* | EKF 2-State Module 09 $[\alpha_i,\; \beta_i]$ (`1 kHz`) | Parallel EKF 3-State nền FW `v509–v518` $[\alpha,\; \beta,\; \gamma]$ (`λ_d=0,995→0,940`, `γ×0,60`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** | `1,49853 × 10⁻⁴` · 0,35 | 0,480 / 0,744 → **0,620** | 0,015 → **0,035** / 1,850 | `[0,35891; 0,07946]` | `[0,1967; 0,0215; 0,00114]` |
| **J2** | `7,76940 × 10⁻⁵` · 0,35 | 1,850 / 2,960 → **2,300** | 0,012 → **0,030** / 4,200 | `[0,54198; 0,20895]` | `[0,2429; 0,0333; 0,00224]` |
| **J3** | `1,19207 × 10⁻⁴` · 0,35 | 1,420 / 2,244 → **1,780** | 0,014 → **0,028** / 3,100 | `[0,64597; 0,32804]` | `[0,2591; 0,0379; 0,00272]` |
| **J4** | `2,57663 × 10⁻⁴` · 0,35 | 0,360 / 0,522 → **0,455** | 0,020 → **0,040** / 0,680 | `[0,53162; 0,19923]` | `[0,2480; 0,0352; 0,00245]` |
| **J5** | `2,80897 × 10⁻⁴` · 0,35 | 0,240 / 0,348 → **0,305** | 0,022 → **0,045** / 0,320 | `[0,45467; 0,13680]` | `[0,2306; 0,0301; 0,00193]` |
| **J6** | `1,68890 × 10⁻²` · 0,35 | 0,012 / 0,0162 → **0,016** | 0,030 → **0,055** / 0,015 | `[0,17120; 0,01606]` | `[0,1421; 0,0109; 0,00040]` |

### 4.6.4. Đột phá ổn định Bode Parallel EKF (`v507` $\to$ `v509` $\to$ `v513` $\to$ `v514` $\to$ `v515` $\to$ `v516` $\to$ `v518`, `0x77`), chuỗi xác thực silicon và nghiệm thu 20/20 câu ISO 9283

Trong quá trình tiến hóa firmware vòng kín `lqr_enocder`, phân tích tần số Bode và kiểm toán nhúng đã giải quyết tận gốc bài toán giảm chấn âm `33,3 Hz`, hunting khớp đế J1, xả đuôi shaper và tối ưu tốc độ trên silicon qua 7 cột mốc liên tục:
1. **Direct 3-state EKF (`v505/v506`):** Đưa trực tiếp vận tốc EKF vào nhánh vi phân $K_d$ gây trễ pha J3 tại `33,3 Hz` tới **`−99,02°`** ($\cos = -0{,}157 < 0$ — **giảm chấn âm** tự kích dao động).
2. **Mốc trung gian `v507` Parallel EKF (`ev_blend = 0,25`):** Pha trộn song song với vòng $\alpha$-$\beta$ giúp phục hồi pha J3 tại `33,3 Hz` về **`−48,9°`** ($\cos = +0{,}657 > 0$) và rút `Mean RMSE` 20 câu xuống `0,2564 mm`, nhưng còn tồn tại quá độ khởi tạo bù võng tĩnh khi khởi động lạnh và bất đối xứng nhánh ma sát nhớt LPF `8 ms` (`0,125`) giữa Feedforward và DOB, khiến `Mean AT = 1,2849 mm` và `Mean PeakVib` vọt lên `0,6788 mm` (`+106,32%` vs `v504`).
3. **Mốc `v509` Full Hybrid (`0x77`, `158.368 B`, `SHA256 9394EF81...`, đo chip `COM8 = 76 µs`):** Vá đồng bộ 1:1 C ↔ Python (khử bất đối xứng nhánh ma sát nhớt, quá độ khởi tạo bù võng tĩnh và hợp nhất tham số) với cân bằng tĩnh `250 ms` warm-start và **6 hằng số chốt** (`LUGRE_LPF_ALPHA = 0,52`, `LUGRE_VEPS_SCALE = 1,20`, `LUGRE_KEP = 20,0`, `EKF_EV_BLEND = 0,16`, `EKF_LAMBDA_D = 0,940`, `EKF_GAMMA_SCALE = 0,60`). Biên pha Bode `@ 33,3 Hz` đạt **giảm chấn dương sâu trên cả 3 trục chủ đạo**: **$\cos\varphi$ đạt `J1 = +0,9210`, `J2 = +0,5975`, `J3 = +0,8192`**; đạt `22/22` C99 SIL PASS, và **thắng toàn diện đủ `6/6` chỉ số** trên benchmark `20/20` câu ISO 9283 (Bảng 4.11).
4. **Mốc `v513` (`6/6` LIVE HIL `COM8` PASS):** Tách `command()` (`24 B` stack), xả đuôi Shaper Tail Drain `160 ms` `0-drift`, `1024-bin` LUT (`8,01 KB`), `Fault Handler PL d = 0 B stack`, NVIC `5` bậc, `IWDG = 1.000 ms`, `MPU R3..R6`, giảm chấn `Mode 1U`, và hoàn tất trọn bộ **`6/6` LIVE HIL `COM8` PASS (`72,13 s` tổng JSON, `3.259` khung PVT `0x26`, `max_step_err = 0` trên `5/5` pha, `0` lỗi CRC/BadLen/Resync, `WCET` tĩnh `0x77 = 72,0 µs`, tải nặng streaming `122–127 µs`)**.
5. **Mốc `v514` (`Live Smoke COM8` — `4-Row SMLAD`):** Hợp nhất vòng nhân tích vô hướng MLP thành nhân **`4-Row SMLAD`** trong `lqr_enc_vib.c`, đo thực tế trên silicon thật `COM8` hạ **`WCET 0x77` xuống `62,0 µs max / 59,0 µs last`** (`6,2%` chu kỳ `1 kHz`, nhanh **`4,19×`** so với `v501 260 µs`, dự phòng **`8,06× / 500 µs`**).
6. **Mốc lịch sử `v516` (`156.416 B`, `59/59` SIL+UBSan, `8/8` LIVE HIL `COM8`):** Kế thừa `v515` (`162.752 B` / `52/52` SIL, Dynamic PPR `0x34..B5`, Soft Limits `0x36..B7`, `J1-D` `0,80` / `LQR_V514_J1_LUGRE_VEPS_SCALE = 1,60`, `ρ_9 = 0,92433 < 0,95`, `16/16` PeakVib PASS), mốc `v516` hạ `WCET` tĩnh `0x77` xuống `56,0 µs`, streaming `0x26` xuống `106–108 µs`, song bộ điền `DMA1_Stream4` vẫn tốn `190,5 µs`.
7. **Bản chốt hiện hành `v518` (`ROBOT_APP_VERSION = 518`, `FLASHED_ON_STM32H723`, `70/70` C99 SIL + Strict C99 `-Werror` + Clang UBSan PASS, `8/8` LIVE HIL `COM8` PASS):** Tối ưu sâu đường nóng ITCM (`ITCM_RODATA_REFS = 0`, `0` hot Flash veneers, `0 .f64`), tái cấu trúc bộ điền **`DMA1_Stream4`** (`fill_max = 190,5 → 23,8 µs` [`7,43%` CPU, giảm **`−87,5%`**]), khóa an toàn xung BSRR (`0 BSy|BRy`) cùng thời gian thiết lập hướng DIR trên `60.000` khe xung và hoàn thiện `5+1` Fault Handlers = `0 B` stack. Bản **`v518`** biên dịch sạch **`0 Errors / 0 Warnings (-Werror)`**, **`ENCODER.bin = 160.416 B`** (`15,30%` Flash, `SHA256 1FF9BB5E7C1B20B51968A00853C3B797940D0DE6D294C26644F58EA3375CDA74`, nạp qua `nap_code_lqr_v518.bat` [`mode=UR`]), **`ITCMRAM = 30.240 / 64.512 B (46,88% ≤ 47,0%)`**, `DTCMRAM tĩnh = 78.064 B (59,56%)` / tổng `+stack+heap = 94.960 B (72,45%, dư 15.632 B tới MPU R6 1 KB)`, `RAM_D1 = 4.820 B (1,47%)`, `SIL-17 = 0,00210 N·m`. Nạp thực tế lên chip `STM32H723ZGT6 @ 550 MHz` (`42 °C`, `3,350 V`), **`v518`** hoàn tất trọn bộ **`8/8` LIVE HIL `COM8 @ 460.800 bps` PASS (`91,09 s` JSON / `91,39 s` pytest)**. Thực đo silicon hạ `WCET` tĩnh `0x77 / 0x07 / 0x57 / 0x00` xuống **`44,0 / 44,0 / 44,0 / 44,0 µs`** (`max = 45,0 µs`, `rx_diag = 43–44 µs`, `4,4%`, nhanh **`5,91×`** vs `v501`, dự phòng **`11,36× / 500 µs`**, giảm `−12 µs` vs `v516` và `−28 µs` vs `v513`). Ở tải động, `6`-trục PVT Q46 `0x2A` đạt `60 µs`, `5/5` pha streaming `0x26` đạt `56–57 µs` (`3.259` khung, `max_step_err = 0`, `0` CRC / `0` BadLen / `0` fatal NACK), kèm xác thực `0x34..0x37` và kiểm thử ngắt `STOP` giữa chuyển động đa chu kỳ (`3/3`, `0` drift, Mục 4.8).

**Bảng 4.11: Kết quả đột phá Bode Parallel EKF (`v509` $\to$ `v518`, `0x77`), `Mode 1U` + `J1-D`, đủ 6 chỉ số benchmark 20/20 câu ISO 9283 và xác thực Live Silicon `v518` (`8/8` HIL `COM8`)**

| Hạng mục kiểm định & Đối chiếu (`lqr_enocder`) | Giá trị trước (`v504 0x07` / `v507` / `0x17`) | Kết quả thực đo **`v509` $\to$ `v518` Full Hybrid (`0x77`)** | Ý nghĩa kỹ thuật & Trạng thái xử lý |
| :--- | :---: | :---: | :--- |
| **Biên pha Bode `@ 33,3 Hz` ($\cos\varphi$), `Mode 1U` & `J1-D`** | Direct EKF `−99,02°` (`−0,157`); `v507` J3 `−48,9°` (`+0,657`) | **$\cos\varphi$: `J1 +0,9210` · `J2 +0,5975` · `J3 +0,8192`** · `Mode 1U` + **`J1-D 0,80/1,60` (`ρ_9 = 0,92433`, `16/16` PeakVib PASS)** | Giảm chấn dương 3 trục + triệt hunting J1; **`70/70` SIL+UBSan (`v518`)**, `SIL-17 = 0,00210 N·m` |
| **`20/20` câu ISO 9283 — `RMSE` Mean / Max (mm)** | `PD 30,4457/33,9285` · `LQR 2,3213` · `Deep 1,5328` · `v504 1,3666/1,4518` · `0x17 0,2185/0,2663` | **`0,2177 / 0,2665`** (**`−84,07%` / `6,28×`** vs `v504`; bộ kiểm chuẩn vòng kín 20 câu: **`0,2142 mm`**, `−87,69%` vs `ko_enc`) | Đột phá vượt cả `v507` (`0,2564`) lẫn `0x17` (`0,2185`) trên toàn bộ `20/20` câu |
| **`20/20` câu ISO 9283 — `AT` / `CO` Mean (Max) (mm)** | `v504`: `AT 1,6108 (1,8232)` · `CO 1,5592 (1,8232)`; `0x17`: `AT 0,6227 (0,8021)` · `CO 0,4834 (0,8011)` | **`AT 0,6094 (0,7972, −62,17%)`** · **`CO 0,4811 (0,7972, −69,14%)`** | Khử quá độ khởi tạo bù võng tĩnh (`250 ms` warm-start) cắt hơn nửa `AT` so với mốc `v507` (`1,2849 mm`) |
| **`20/20` câu ISO 9283 — `δ_Z` RMS / Max (mm)** | `v504`: `0,8799 (0,9865)` / `1,0258 (1,1217)`; `0x17`: `0,0583 (0,0760)` / `0,1296 (0,1996)` | **`0,0580 (0,0761, −93,41%)`** / **`0,1247 (0,2047, −87,85%)`** | Độ phẳng nét Z đạt dưới `0,06 mm` RMS, triệt tiêu nhòe mực/đứt nét trên toàn bàn viết |
| **`20/20` câu — `PeakVib`, Tail Drain & Nhiễu `σ=1,5 cnt`** | `v504`: `0,3374 / 0,4223`; `v507`: `0,6788`; `0x17`: `0,3384 / 0,4229` (nhiễu `0,2292 / 0,3275`) | **`0,3351 / 0,4116`** (kiểm chuẩn vòng kín: `0,3115 mm`, `−76,8%` vs `ko_enc`); nhiễu `σ=1,5`: **`0,2216 / 0,3242`**; **Tail Drain `160 ms` `0-drift`** | Khử bất đối xứng ma sát nhớt, quá độ khởi tạo bù võng & chuẩn hóa truyền vận; **`0x77` thắng `0x17` `6/6`**; `J1-D` đạt `16/16` PeakVib PASS |
| **An toàn mô-men, `70/70` SIL+UBSan & Khóa PL d** | `v504`: `Max J3 = 32,91 N·m` (`60,93% T_R`, `J1 ≤ 81,7%`); `0x17`: `33,23 N·m` | **`Max J3 = 33,02 N·m (61,15% T_R)`** (kiểm chuẩn 20 câu: `38,37 N·m = 71,1%`), **`20/20 TR_safe = True`** | `PC0` PL d; NVIC `5` bậc, `IWDG`, `MPU`, `5+1` Fault `0 B`; `0 BSy/BRy` & `0` DIR setup (`60.000` slot); `PB14 35/50/70 ms`; `v518` có `0x34..37`, `FAULT_ENC_BIT 0x80` |
| **Xác thực Live Silicon (`v518`)** | Nền lịch sử: `v504` (`83/86`), `v509` (`76`), `v513` (`72/127`), `v514` (`62`), `v516` (`56/108 µs`, DMA `190,5 µs`) | **`v518` (`FLASHED_ON_STM32H723`, `8/8` HIL `COM8`, `91,09 s` JSON / `91,39 s` pytest):** tĩnh `0x77` **`44,0 tĩnh (max 45,0)`** (`4,4%`, `5,91×` vs `v501`); `0x2A` **`60 µs`**; stream `5/5` **`56–57 µs`**; **DMA `23,8 µs`** (`7,43%`, `−87,5%`) | `0E/0W -Werror`, **`160.416 B`** (`15,30%`, `1FF9BB5E...`), **`ITCM 46,88%`**, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `42 °C`, `3,350 V`, **`70/70` SIL+UBSan**, `0x34..0x37` & `3/3` ngắt `STOP` (`0` drift) |

> [!SUCCESS] Kết luận Mục 4.6 — Xác thực trọn vẹn `S1` (`11,06 s`), `70/70` SIL+UBSan & Live Silicon `v518` (`8/8` HIL `COM8`)
> Bù võng trực tuyến triệt `98,44%` $\delta_Z$ trên 225 tư thế; mô phỏng ISO 9283 Hình thoi (`0` skyhook, `0` Oracle P2) cắt `AT −69,17%`, `CO −85,29%`, `RMS_Z −95,50%`; 6 hằng số chốt đạt giảm chấn dương Bode `@ 33,3 Hz` cả 3 trục kết hợp `Mode 1U` + `J1-D` (`0,80/1,60`, `ρ_9 = 0,92433`, `16/16` PeakVib PASS). Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `ITCM 46,88%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault Handlers `0 B`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**) hoàn tất trọn bộ **`8/8` LIVE HIL `COM8` PASS (`91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`, `0` CRC / `0` fatal NACK)**. Thực đo chip đạt `WCET` tĩnh `0x77 = 44,0/45,0 µs`, `0x2A = 60 µs`, `05 VIB 6/6` + `0x80`, stream `5/5` pha `56–57 µs` (`3.259` PVT, `max_step_err = 0`), **`DMA1_Stream4 fill_max = 23,8 µs`** (`−87,5%` vs `v516`), cùng `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`0` drift).

---

## 4.7. Đối chiếu tóm tắt Phần cứng PCB 4 lớp SMT ↔ Firmware (`40/40` chân) về EMC, Dao động & `HMI v2.0`

Để bảo chứng rằng kết quả chống rung `PA7` và vòng kín `v518` không bị suy giảm bởi nhiễu điện từ, trễ pha phần cứng hay xung đột chân tín hiệu trên bo mạch 4 lớp SMT **`robot6dof_shield`** (`99,1 × 99,1 mm`, `161` footprints, `208` nets), Bảng 4.12 tóm tắt $4$ hạng mục cốt lõi liên quan trực tiếp đến dao động, tính toàn vẹn tín hiệu và phần mềm `HMI v2.0`. Bảng kiểm toán đầy đủ `7` phân hệ điện học và chi tiết `18` mô-đun Python được trình bày tại **Mục 5.3–5.4 / Bảng 5.4 & 5.6 của Thuyết minh Tổng hợp**.

**Bảng 4.12: Đối chiếu tóm tắt phần cứng PCB 4 lớp SMT (`robot6dof_shield`) ↔ Firmware `lqr_enocder` (`40/40` chân) về EMC, Dao động & `HMI v2.0`**

| Phân hệ phần cứng / HMI | Chỉ tiêu định lượng đã kiểm chứng trên `robot6dof_shield` & `v518` | Tác động trực tiếp đến độ ổn định dao động & an toàn |
| :--- | :--- | :--- |
| **1. Ánh xạ `40/40` chân & KiCad 10 QA** | Khớp **`40/40` chân** (`6 STEP/DIR/ENA`, `12 ENC`, `6 ALM`, `PB14`, `PC0`, `PA9/10`), `PB4` kéo xuống `4,7 kΩ < 0,80 V`; **`0 ERC / 0 DRC / 0 Unconnected / 0 Parity`**, `5/5` QA PASS (`detour = 0,945`). | Đảm bảo chiều dương khớp DH, `0` xung bước giả khi reset và đọc 6 kênh Encoder (`TIM1..4,23,24`) đồng bộ tuyệt đối. |
| **2. Lọc 2 tầng Encoder & Đệm xung `HBS57`** | Lọc RC `100 Ω + 220 pF` (`f_c = 7,234 MHz` PP / `314,5 kHz` OC; trễ pha chỉ `−0,079° / −1,82° @ 10 kHz`) + lọc số `IC1F=9` (`232,73 ns`); đệm `74HCT245D + 33 Ω` cấp dòng opto **`11,59 mA`** (`Z_src≈58 Ω`, $\Gamma \le 0{,}043$). | Triệt nhiễu gai EMI tủ điện mà không làm méo pha phản hồi vận tốc vòng kín LQR-Encoder & Parallel EKF; dập vọt lố cạnh xung `200 kHz`. |
| **3. Phanh cách ly `PB14` & Stackup `In1.Cu` GND** | Phanh 2 tầng quang (`FR120N/PC817`, `11,7–21,5 ms < 70 ms`, chuỗi `35 / 50 / 70 ms`, `SIL-24`) + `PC0` PL d + NVIC `5` bậc + `IWDG 1.000 ms` + `MPU R3..R6` + `5+1` Fault Handlers `0 B` + `0 BSy/BRy` (`60.000` slot); mặt đất nguyên khối `In1.Cu` **`8.265,2 mm²` (`84,3%`, `0` đường cắt)**, `Z_0 = 49,98 Ω`, giảm xuyên âm `−9,3..−15,6 dB`; nguồn `+5V` `SMBJ6.8A` (`≤ 29,2%` PTC `2 A`). | Triệt tiêu sụt đầu bút (`0,0000 mm` drop), chống sụt áp quá độ khi phát xung đồng thời 6 trục và nâng miễn nhiễu EMC tủ điều khiển. |
| **4. Phần mềm `HMI v2.0`, `TOPP-RA V5b` & Giao thức `v518`** | **`18` tệp = `24.990 LOC`** (`−46,1%`), `0` Check/Radio/MenuChk, `Segoe UI 10pt`, `ISA-101`, `ĐẶT GỐC`, `144 DPI @ 1280×720 0 px`, **`12/12` `views_charts` FULL-BLIT `< 10 ms`** (`FFT 3,86 ms`), `3/3` `DoThiKhop < 10 ms`, **LOESS `≤ 4,00 MB`**, `FK(IK) = 2,81×10⁻¹⁶ m`, **`TOPP-RA V5b MeanT = 298,98 s`**; import **`2,76 / 94,63 / 48,04 / 7,49 ms`**; **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + `8/8` LIVE HIL `91,39 s`, `0 failed, 0 skipped, 0 xfailed`), giao thức `0x2B`, `0x34..B5`, `0x36..B7`. | Giám sát phổ FFT (`3,86 ms`) & 12 đồ thị `< 10 ms` gọn nhẹ, lập lịch `TOPP-RA V5b` mượt không đảo chiều và đồng bộ bit-exact với firmware **`v518`**. |

*Ghi chú:* Chi tiết kiểm toán đầy đủ 7 phân hệ điện học PCB và cấu trúc 18 mô-đun Python xem tại Mục 5.3–5.4 và Bảng 5.4, Bảng 5.6 của Thuyết minh Tổng hợp.

*(Danh sách đầy đủ `18` tệp sản phẩm Python và thời gian nạp nguội từng mô-đun được tổng hợp tại Bảng 5.4 của Thuyết minh Tổng hợp.)*

---

## 4.8. Kiểm chứng tích hợp Trước/Sau (`ko_encoder` vs `v518`), Phân tầng 4 nhóm 20 câu và Xác thực Live Silicon `v518` (`8/8` LIVE HIL `COM8`)

Để hoàn tất đánh giá từ góc nhìn chống rung và kiểm chứng phần cứng thực tế cho toàn bộ hệ `lqr_enocder v518`, Bảng 4.13 tổng hợp trực diện biên độ rung `PeakVib`, độ phẳng nét bút `dZ_RMS`, `RMSE_3D` và đỉnh tải hộp số `Max τ_J3` giữa phiên bản cơ sở vòng hở **`ko_encoder (v461)`** và **`lqr_enocder (v518 Full Hybrid)`** trên 4 nhóm độ dài phủ kín `20/20` câu `du_lieu_test/` (kèm Điều kiện B bơm thêm `+12%` tải trọng + mô-men cản cọ `1,5–3,0 Hz`). Song song đó, Bảng 4.14 tổng hợp trọn bộ **`8/8` LIVE HIL `COM8 @ 460.800 bps` PASS** trực tiếp trên bản chốt **`v518` (`FLASHED_ON_STM32H723`, `91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`)**.

**Bảng 4.13: Đối chiếu chống rung Trước/Sau (`ko_encoder` / `v504` $\to$ `lqr_enocder v518`) phân tầng 4 nhóm độ dài trên `20/20` câu `du_lieu_test/` và kịch bản nhiễu tải ĐK B**

| Phân tầng / Điều kiện kiểm định | `T_PVT` Trước → Sau (s, %) | `PeakVib` `ko_enc` → **`v518`** (µm) | `dZ_RMS` `ko_enc`/`v504` → **`v518`** (µm) | `RMSE_3D` `ko_enc` → **`v518`** (mm) | `Max τ_J3` `ko_enc` → **`v518`** (N·m) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Nhóm 1 — Ngắn (4 tệp)** | 116,7 → **113,5** (`−2,72%`) | 544,2 → **229,9** (`−57,7%`) | 1.015,7 / 921,4 → **57,5** | 1,445 → **0,1784** (`−87,7%`) | 72,9 → **24,60** (`45,6%`) |
| **Nhóm 2 — Trung bình (5 tệp)** | 399,8 → **391,6** (`−2,04%`) | 1.759,0 → **326,2** (`−81,5%`) | 968,7 / 835,7 → **54,7** | 1,537 → **0,2238** (`−85,4%`) | 72,9 → **24,97** (`46,2%`) |
| **Nhóm 3 — Dài (6 tệp)** | 1.168,6 → **1.056,5** (`−9,59%`) | 995,2 → **330,0** (`−66,8%`) | 994,9 / 897,5 → **56,2** | 1,440 → **0,2190** (`−84,8%`) | 61,4 → **22,76** (`42,1%`) |
| **Nhóm 4 — Rất dài (5 tệp)** | 1.547,5 → **1.338,0** (`−13,54%`) | 1.987,9 → **340,0** (`−82,9%`) | 1.549,0 / 916,2 → **61,1** | 2,541 → **0,2276** (`−91,0%`) | 72,9 → **38,37** (`71,1%`) |
| **TOÀN BỘ 20 CÂU (`du_lieu_test/`)** | **3.232,6 → 2.899,7 (`−10,30%`)** | **1.344,1 → 311,5 (`−76,8%`)** | **1.131,0 / 891,5 → 57,3 (`−94,9%`)** | **1,740 → 0,2142 (`−87,69%`)** | **72,9** *(vượt $T_R$!)* **→ 38,37 (`100%` Safe)** |
| **4 đại diện ĐK A** *(chuẩn)* / **ĐK B** *(`+12%` tải + cọ)* | — *(cùng quỹ đạo chuẩn)* | 1.729,5→**280,3** / 1.765,1→**398,1** | 959,4→**59,5** / 1.166,6→**142,3** | 1,520→**0,2094** / 1,792→**0,3520** | 72,9 *(vượt $T_R$!)* → **24,97 / 27,38** |

Ghi chú minh bạch kỹ thuật đối chiếu Bảng 4.11 và Bảng 4.13:
1. **Lý giải chênh vi mô & đánh đổi `PeakVib`:** Bộ kiểm chuẩn vòng kín 20 câu (Bảng 4.13: cửa sổ viết tích cực `4,0 s` + cân bằng tĩnh `250 ms` warm-start cho `RMSE = 0,2142 mm`, `PeakVib = 0,3115 mm`, `Max τ_J3 = 38,37 N·m`) chênh rất nhẹ so với bộ `v509` JSON toàn đoạn ở Bảng 4.11 (`0,2177 / 0,3351 mm / 33,02 N·m`). Trên `v518`, tinh chỉnh `J1-D` (`0,80/1,60`, `ρ_9 = 0,92433 < 0,95`) khép chặt biên rung từng câu đạt **`16/16` PeakVib PASS** (`0` xfail), đồng thời giữ mức giảm **`−84%..−88%` RMSE** và **`−88%..−94%` độ lệch độ sâu $\delta_Z$**. Riêng quỹ đạo `11_cau_TOI_YEU_VIET_NAM` có `Max τ_J3 = 34,55 N·m (64,0%)` ở ĐK A và `36,90 N·m (68,3%)` ở ĐK B, đều an toàn dưới trần `T_R = 54 N·m`.
2. **Thuật toán tiền xử lý đề xuất `preprocess_calligraphy_d2`, `TOPP-RA V5b` & phủ `34/34` ký tự:** Cột `T_PVT` (`−10,30%` toàn bộ 20 câu; `−13,54%` nhóm Rất dài) ghi nhận kết quả kiểm định độc lập in-RAM của `preprocess_calligraphy_d2` (chưa kích hoạt mặc định trong `v518` production, giữ nguyên Z-ramp gốc của 5 chữ 1 nét `B, H, S, Y, V`, đạt `FK-IK max ≤ 4,99 × 10⁻¹³ mm` và `0` lỗi IK/Flip trên `34/34` chữ mẫu + `5` kịch bản stress `S1..S5`). Song song đó, bộ lập lịch sản xuất **`TOPP-RA V5b`** đạt `20/20` câu `0` đảo chiều / `0` vượt gia tốc / `J3 ≤ 47,99 kHz < 50 kHz`, `MaxAR = 0,9912`, **`MeanT = 298,98 s`** (`01_chu_A = 116,7 ms`, `20_cau = 2,032 s`).

**Bảng 4.14: Kết quả xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8 @ 460.800 bps`, `91,09 s` JSON / `91,39 s` pytest)**

| Bài kiểm định HIL (`v518 COM8 @ 460.800 bps`) | Phạm vi & Cấu hình kiểm chứng | Thông lượng / Thời lượng | WCET / Chỉ số đo thật | Sai lệch bước / CRC | Trạng thái |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`01 PING`** | Kiểm tra đáp ứng giao thức `CRC16 0x29B1` | `10/10 ACK` (`0` retry) | `p50 = 19,92 ms` (`18,32–21,42`, TB `19,84 ms`) | `0` CRC | **PASS** |
| **`02 APP_VERSION`** | Đọc định danh `ROBOT_APP_VERSION` & chẩn đoán chip | Khớp `518 / 518` (`RTT = 19,68 ms`, `550 MHz`) | `42 °C`, `3,350 V`, `CORDIC/FMAC/MDMA/DMA OK` | `0` CRC | **PASS** |
| **`03 STATUS`** | Telemetry liên tục `50 Hz` & cờ an toàn `E-STOP`/`PB14` | `15` khung, `49,79 Hz`, `fw_ver = 10` | `estop_tripped = True`, `brake_released = False` | `0` CRC / `0` BadLen | **PASS** |
| **`04 LQR 9/9 modes`** | Quét `9/9` chế độ LQR (`0..4`) + 4 hồ sơ DWT | `BYPASS = 7,0 µs`, `0x77/07/57/00` | **`44,0 tĩnh (max 45,0)`** (`44/44/44/44`, `4,4%`) | `0` CRC | **PASS (`9/9`)** |
| **`05 VIB 6/6 modes`** | Quét `6/6` chế độ chống rung + `0x80` roundtrip | `6/6` ACK + `0xB3` (`0xF7 ↔ 0x77`) | `res_guard = 1000‰`, trong ngân sách `1 ms` | `0` CRC | **PASS (`6/6`)** |
| **`06 Stream 5/5 pha`** | `01_chu_A` (OFF/EI5/2M), `05_tu_TAM`, `15_cau_HOC` + `0x2A` | **`3.259` khung** (`32,59 s` KH / `71,21 s` thực) | `OFF 7` · **`0x2A: 60`** · **Stream `0x26`: `56–57 µs`** · **DMA `23,8 µs`** | **`max_step_err = 0` (`5/5`)** · `0` CRC / `0` fatal NACK | **PASS (`5/5`)** |
| **`07 PPR & Soft Limits`** | Dynamic PPR `0x34..0x35/0xB5` & Soft Limits `0x36..0x37/0xB7` | `[4000×6] ↔ [3200×3, 1600×2, 800]` (NACK 1/2) | Bench bypass `0x02` & non-bench E-STOP `NACK = 2` | `0` CRC | **PASS** |
| **`08 STOP 3/3 (giữa chuyển động)`** | `3/3` chu kỳ ngắt `STOP` giữa chuyển động (`STOP_1..STOP_3`) | `post_interrupt_creep = 0`, `rearm_jump = 0` | Khép kín bước nguyên tử sau tái kích hoạt | **`max_drift = 0`** · `0` CRC | **PASS (`3/3`)** |

Đặc biệt trong bài `06 Trajectory Stream` trên **`v518` (`FLASHED_ON_STM32H723`)**, nhịp đóng gói **`TX_CHUNK_BYTES = 32 B + 2,0 ms`** kết hợp `STREAM_SEQ_LOCK (0x2B)` và `Go-Back-N` đạt `0` fatal NACK, `0` lỗi CRC16 / `0` BadLen và **`max_step_err = 0` bước** trên cả `5/5` pha chạy thật (`3.259` khung PVT `0x26`, `32,59 s` kế hoạch / `71,21 s` thực, `live WCET = 56–57 µs` [`5,7%`, nhanh **`5,70×`** vs `v501 325 µs`, giảm `−49..−51 µs` vs `v516`]). Song song đó, 6-trục PVT Q46 `0x2A` đạt **`60 µs`** và **`DMA1_Stream4 fill_max = 23,8 µs`** (`7,43%` CPU, giảm `−87,5%` vs `v516 190,5 µs`).

---

# CHƯƠNG 5: ĐÁNH GIÁ ƯU – NHƯỢC ĐIỂM THẲNG THẮN VÀ HƯỚNG CẢI THIỆN TÍCH HỢP HỆ THỐNG LQR-ENCODER

## 5.1. Đối chiếu khách quan với hồ sơ tham khảo `BAN_CUOI_PHAN_TICH_DAO_DONG_v160_FINAL`

Quá trình đánh giá đối chiếu giữa chuyên đề hiện tại và hồ sơ tham khảo trước đó (`tài liệu tham khảo/AI/phân tích dao động/3/BAN_CUOI_PHAN_TICH_DAO_DONG_v160_FINAL`: $465$ tệp, $175$ chương, $318$ chế độ C99 Q31, $120\,000$ mẫu Monte Carlo) giúp nhận diện rõ những tinh hoa cần kế thừa và những sai lệch mô hình cần thẳng thắn loại bỏ (Bảng 5.1).

**Bảng 5.1: So sánh khách quan giữa chuyên đề hiện tại (bám phần cứng thật) và hồ sơ tham khảo `v160_FINAL`**

| Tiêu chí đánh giá | Hồ sơ tham khảo `v160_FINAL` (465 tệp, 175 chương) | Chuyên đề hiện tại (`01..09` tích hợp `lqr_enocder`) | Nhận xét kỹ thuật thẳng thắn |
| :--- | :--- | :--- | :--- |
| **Độ trung thực phần cứng thật** | Đưa nhiều giả định phần cứng **không có trên robot thật** (ngàm bút **Carbon CFRP `14,285 Hz`**, giảm chấn **TMD Den Hartog**, cảm biến **IMU**, mô phỏng gió HVAC, sóng sánh mực, địa chấn). | **100% bám sát phần cứng thật** (`17,9933 kg`, `29` chi tiết CAD `new5.json` nhôm 6061-T6, **0 skyhook**, đầy đủ `−1,0·τ_el` Định luật III Newton, datasheet `GT85C / SD64 / CSF-17-100-2UH / HPG-14A / HBS57 / STM32H723`). | Bản hiện tại loại bỏ hoàn toàn cả phần cứng ảo lẫn cản *skyhook* ảo, bảo vệ vững chắc trước hội đồng chấm đồ án. |
| **Khả năng lý giải hiện tượng thật** | Tập trung vào rung ngàm bút CFRP $14{,}285\text{ Hz}$ và thử $318$ chế độ shaper rời rạc; không lý giải trực tiếp tiếng "ặc ặc" của hộp số `SD64` hay lệch quán tính K1. | Lý giải định lượng trọn vẹn cả $3$ hiện tượng thật: $r_{J,1}=62{,}25\text{–}147{,}57$ gây lắc K1; $f_0 = 110\text{–}149\text{ Hz}$ + backlash `SD64` (`−82,9%` gợn vận tốc) + KTE `CSF-17` (`−76,44%`) gây "ặc ặc" K2/K3; và độ võng tĩnh trọng trường $\delta_Z = -0{,}45\text{..}-1{,}58\text{ mm}$ làm nhòe/đứt nét bút lông. | Đi thẳng vào vấn đề vận hành thực tế mà sinh viên gặp trên robot. |
| **Kiểm chứng toán học & độ gọn nhúng** | Điểm mạnh nổi bật: lượng tử hóa **Q31 0 LSB**, chứng minh **Lyapunov $A^T P + PA = -Q$**, kiểm thử **Monte Carlo $120\,000$ mẫu**, nhưng cồng kềnh ($318$ mode C99, báo cáo $436$ trang dàn trải). | Kế thừa trên **`L_coll` (`11,06 s` wall / `11,87 s` step_sum, tái kiểm định `S1 11,06 s → S2 14,11 s: 45/45` khóa `100%`, `−1.127 LOC`, `0` Oracle P2)**: **Q31 0 trôi**, **Lyapunov `4/4`+`8/8`** (`−5,8622`, `ρ=0,994155`, **`ISS 2,3635 mm`**), **MC `5.000`** (`100% <0,50`, **`89,06% <0,15 mm`**), **Sobol `7/7`** (`0,0829`), **`225` tư thế `<5%`**, **FRF `Td=1,2 ms`**, **ISO Diamond (`RMS_Z −95,50%`)**, **`v518` (`FLASHED_ON_STM32H723`, `70/70` SIL + `8/8` HIL `COM8`, `44,0/45,0 µs` tĩnh / `56–57 µs` stream / DMA `23,8 µs`)** & **PCB `40/40`**. | Hội tụ độ chặt toán học, trung thực vật lý (`13/13` PNG 300 DPI mới, `10/10` JSON `0 NaN/Inf`), **`144/144 PASS`** (`136` offline (`48,25 s`, `−75,96%` vs `200,72 s`) + `8/8` HIL) & `HMI v2.0` (`24.990 LOC`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, `TOPP-RA V5b 298,98 s`). |

---

## 5.2. Đánh giá thẳng thắn Ưu điểm và Nhược điểm tồn tại của chuyên đề

### 5.2.1. Các ưu điểm nổi trội đã kiểm chứng
1. **Nhất quán tuyệt đối mô hình vật lý (`0` skyhook, `0` Oracle P2, chuẩn hóa `L_coll`) & hiệu năng pipeline `01..09`:** Pipeline `01..09` hợp nhất lõi `_vib_core.py` (cắt ròng `−1.127 LOC`, tăng tốc `12,58×` từ `139,12 s → 11,06 s` wall / `11,87 s` step_sum, tái kiểm Đợt 5 `S1 11,06 s → S2 14,11 s` khớp `45/45` khóa `100%` & `22/22` PNG `300 DPI`, xuất `13/13` PNG 300 DPI mới & `10/10` JSON `0 NaN/Inf`). Mô hình đồng bộ `M_ctrl = diag(M_link) + [J_arm[:5], 0.0]` khớp `6/6` firmware `v518`, loại bỏ `100%` *skyhook* ảo và bảo toàn phản lực `−1,0·τ_el` theo Định luật III Newton. Kết cấu khớp CAD `29` chi tiết (`17,9933 kg`), sai số CAD–DH (`0,00676 mm`), thụ động Coriolis ($1{,}322 \times 10^{-12}\text{ W}$), Euler–Bernoulli (`> 96,7%` độ mềm tại khớp) và trần hiệu dụng $\tau_{\text{cap}}$ (J2 `128 N·m`, J5 `26,5 N·m`).
2. **Triệt rung, bù võng & giảm chấn dương Bode `@ 33,3 Hz`:** Trên mô hình collocated trung thực, **PA7** giảm rung dư `−97,02%` (`−99,23%` khi lệch tần $\pm 20\%$), giảm rung RMS 3 chữ thật `A / Đ / X` lần lượt **`−93,85% / −91,60% / −91,95%`** (TB **`−92,47%`**), giảm gợn stick-slip K2 `−82,9%` (va đập mô-men `−87,2%`) và KTE K3 `−76,44%`. Cấu hình `Full Hybrid (0x77)` kết hợp `Mode 1U` + `J1-D` (`0,80/1,60`, `ρ_9 = 0,92433`, `16/16` PeakVib PASS) triệt `98,44%` $\delta_Z$ trên 225 tư thế, cắt ISO 9283 Hình thoi (`AT −69,17%`, `CO −85,29%`, `RMS_Z −95,50%`), đạt giảm chấn dương Bode cả 3 trục và giảm `PeakVib −76,8%` / `dZ_RMS −94,9%` / `RMSE −87,69%` trên `20/20` câu so với `ko_encoder` (Bảng 4.11 & 4.13).
3. **Chứng nhận toán học, PCB `40/40` chân & Xác thực Live Silicon `v518` (`FLASHED_ON_STM32H723`, `8/8` LIVE HIL `COM8`):** Hệ Spong 24 trạng thái ổn định Lyapunov `4/4` tư thế + `8/8` đỉnh (`max Re = −5,8622 s⁻¹`, `ρ = 0,994155`, **`ISS(1×) = 2,3635 mm`**), MC `5.000` mẫu đạt **`100,0% < 0,50 mm`** & **`89,06% < 0,15 mm`** cùng Sobol `7/7` hợp lệ (`sum(S_1) = 0,0829 ≤ 1,0`). Toàn bộ `225/225` điểm bàn viết đạt `< 5%`, còn biên collocated `T_d = 1,2 ms` đạt J1 `78,50° / 5,23 dB` (`Mode 1U`: `46,37° / 12,90 dB`), **J2 `77,56° / 10,01 dB`** và **J3 `89,24° / 9,11 dB`**. Bản chốt **`v518`** (`FLASHED_ON_STM32H723`, `160.416 B`, `SHA256 1FF9BB5E...`, **`ITCM 46,88%`**, `DTCM 59,56% / +stk 72,45%`, `ITCM_RODATA_REFS = 0`, `5+1` Fault `0 B`, **`70/70` C99 SIL + Strict C99 + Clang UBSan PASS**) hoàn tất trọn bộ **`8/8` LIVE HIL `COM8` PASS (`91,09 s` JSON / `91,39 s` pytest, `42 °C`, `3,350 V`)**. Thực đo chip đạt `WCET` tĩnh `0x77` **`44,0/45,0 µs`**, `0x2A = 60 µs`, stream `5/5` pha **`56–57 µs`** (`3.259` PVT, `max_step_err = 0`, `0` CRC), **`DMA1_Stream4 fill_max = 23,8 µs`** (`−87,5%` vs `v516`), `0x34..0x37` và `3/3` chu kỳ ngắt `STOP` (`0` drift); đồng bộ PCB `40/40` chân, **`144/144 PASS`** (`0 failed, 0 skipped, 0 xfailed`) và **`HMI v2.0`** (`24.990 LOC`, `FFT 3,86 ms`, `LOESS ≤ 4,00 MB`, `TOPP-RA V5b MeanT = 298,98 s`, Bảng 4.12–4.14).

### 5.2.2. Bốn nhược điểm & điểm tồn tại cần nhìn nhận thẳng thắn
1. **Chưa đo FRF cơ học trực tiếp có tải 45 VDC & chưa kiểm định `NACK = 11` non-bench (`PC0` HIGH):** Toàn bộ chuỗi mô phỏng `S1` (`11,06 s` wall / tái kiểm `11,06 s`, `0` skyhook, `0` Oracle P2), **`70/70` SIL+UBSan** và **`8/8` LIVE HIL `COM8` PASS** trên bản chốt **`v518`** (Bảng 4.14) đã hoàn tất. Tuy nhiên, thí nghiệm HIL hiện chạy trên bo rời không tải động cơ nên `PC0` E-STOP ở mức LOW (`0x36/0x37` kích `bench bypass 0x02`, nhánh non-bench bị khóa E-STOP `NACK = 2`). Do đó, hệ số cản $\zeta = 0{,}035$, độ cứng $K_{\text{flange}}$ và nhánh `NACK = 11` (Soft Limits non-bench khi kéo `PC0` HIGH) cần xác nhận trực tiếp bằng gia tốc kế MEMS 3 trục trên khung nhôm khi cấp tải 45 VDC.
2. **Bo góc cục bộ của EI trên góc nhọn (`Contour XY Max`):** Trễ nhóm $38{,}47\text{ ms}$ của EI kết hợp phản lực đàn hồi thực (`0` skyhook) còn để `Contour XY Max = 1,80–3,58 mm` tại đỉnh góc nhọn gãy đột ngột trên 3 chữ `A, Đ, X`.
3. **Chưa bật `VIB_FLAG_ADAPTIVE` ngoài bàn viết chuẩn:** Khi vươn ngoài vùng $260 \times 440\text{ mm}$, cần kích hoạt hàm đại diện 10-basis $\hat{f}_1(q_2, q_3)$ (`RMSE = 0,3404 Hz`).
4. **Giới hạn quan sát của `Collocated Encoder`:** Encoder gắn trước hộp số nên không đo trực tiếp biến dạng xoắn phía tải; dù chuỗi bù võng + LuGre tách nhánh nhớt + Parallel EKF đã giảm `93,41%–95,50%` $\delta_Z$ RMS, vẫn cần hiệu chuẩn định kỳ khi hộp số mài mòn.

---

## 5.3. Đề xuất lộ trình cải thiện tích hợp vào hệ thống `lqr_enocder`

Bốn ưu tiên hoàn thiện kế tiếp cho robot 6-DOF trên nền bản chốt **`v518`** (sau khi đã chốt trọn `S1` `11,06 s` / tái kiểm định `11,06 s`, `70/70` SIL+UBSan và **`8/8` LIVE HIL `COM8` PASS** trực tiếp trên silicon `FLASHED_ON_STM32H723` với `44,0/45,0 µs` tĩnh, `56–57 µs` stream và `DMA1_Stream4 = 23,8 µs`):
1. **Kích hoạt `VIB_FLAG_ADAPTIVE (0x08)`, kiểm định `NACK = 11` non-bench (`PC0` HIGH) & đóng gói `preprocess_calligraphy_d2`:** Trên nền bản **`v518`** đã xác thực `0x34..0x37`, `0x80` và `3/3` chu kỳ ngắt `STOP` giữa chuyển động trực tiếp trên silicon `COM8`, bước kế tiếp là kéo chân `PC0` E-STOP lên mức HIGH trên bàn máy thật để xác nhận nhánh chặn `NACK = 11` (Soft Limits non-bench). Song song đó, hệ thống sẽ bật hàm đại diện 10-basis $\hat{f}_1(q_2, q_3)$ khi vận hành ngoài bàn viết $260 \times 440\text{ mm}$ và đóng gói tùy chọn `preprocess_calligraphy_d2` (`T_PVT −10,30%`).
2. **Định dạng xung theo độ dài cung $s(t)$ và Corner Look-Ahead:** Tích chập EI trên $s(t)$ trước bước giải IK kết hợp giảm tốc nhìn trước tại góc gãy $90^\circ$ nhằm kéo `Contour XY Max < 0,20 mm` tại các góc ngoặt gắt.
3. **Đo FRF thực nghiệm bằng gia tốc kế MEMS và kiểm chuẩn ISO 9283 tại TCP có tải 45 VDC:** Khai thác `RESP_LQR_DIAG (0xB1)` & `RESP_VIB_DIAG (0xB3)` cùng gia tốc kế MEMS 3 trục và đồng hồ so mặt Z trên khung máy thật để xác nhận trực tiếp $f_1, f_2, f_3, \zeta$ và $\delta_Z < 0{,}05\text{–}0{,}10\text{ mm}$.
4. **Bảo trì dự đoán từ phổ Goertzel nhúng:** Theo dõi `peak_freq_hz[6]` và `vib_rms_deg[6]` từ `0xB3` trên HMI để cảnh báo sớm dịch tần $> 10\%$ hoặc tăng hài KTE $2\times$ do lỏng bu-lông bích nhôm hoặc mòn khe hở `SD64`.

---

# TÀI LIỆU THAM KHẢO

[1] Spong, M. W. (1987), "Modeling and Control of Elastic Joint Robots", *ASME Journal of Dynamic Systems, Measurement, and Control*, Vol. 109(4), pp. 310–319.
[2] Singer, N. C., & Seering, W. P. (1990), "Preshaping Command Inputs to Reduce System Vibration", *ASME Journal of Dynamic Systems, Measurement, and Control*, Vol. 112(1), pp. 76–82.
[3] Singhose, W., Seering, W., & Singer, N. (1994), "Residual Vibration Reduction Using Vector Diagrams to Generate Shaped Inputs", *ASME Journal of Mechanical Design*, Vol. 116(2), pp. 654–659.
[4] Canudas de Wit, C., Olsson, H., Åström, K. J., & Lischinsky, P. (1995), "A New Model for Control of Systems with Friction", *IEEE Transactions on Automatic Control*, Vol. 40(3), pp. 419–425.
[5] Allemang, R. J. (2003), "The Modal Assurance Criterion – Twenty Years of Use and Abuse", *Sound and Vibration*, Vol. 37(8), pp. 14–23.
[6] Harmonic Drive LLC / Harmonic Drive SE, *CSF Series Strain Wave Gears (CSF-17-100-2UH / -2XH) & Harmonic Planetary HPG-14A Engineering Catalogs*.
[7] Li-Ming Machinery Co., Ltd. & ServoBox, *GT Series High-Precision Hollow Rotary Reducers (GT85C) & SD Series Planetary Reducers (SD64) Technical Specifications*.
[8] Leadshine Technology Co., Ltd., *HBS57 Hybrid Servo Drive Manual*; YAKO Automation, *YK257EC80E1 / YK257EC56E1 Datasheets*; Rtelligent, *60AM30ED Datasheet*; JMC, *57J1880EC-1000 Datasheet*.
[9] STMicroelectronics, *STM32H723xE/G Arm Cortex-M7 32-bit MCU Datasheet (DS13313) & Reference Manual (RM0468)*.
[10] ANSI/ISA-101.01 (*Human Machine Interfaces for Process Automation Systems*); ISO 13849-1 (*Safety of Machinery – Performance Level d*); IEC 62061.
[11] Khalil, H. K. (2002), *Nonlinear Systems* (3rd Edition), Prentice Hall — Lyapunov Stability Theory & Input-to-State Stability (ISS).
[12] Saltelli, A., Annoni, P., Azzini, I., Campolongo, F., Ratto, M., & Tarantola, S. (2010), "Variance Based Sensitivity Analysis of Model Output. Design and Estimator for the Total Sensitivity Index", *Computer Physics Communications*, Vol. 181(2), pp. 259–270.
[13] Singhose, W. (2009), "Command Shaping for Flexible Systems: A Review of the First 50 Years", *International Journal of Precision Engineering and Manufacturing*, Vol. 10(4), pp. 153–168.
[14] ISO 9283:1998, *Manipulating industrial robots — Performance criteria and related test methods*, International Organization for Standardization, Geneva.
[15] Kalata, P. R. (1984), "The Tracking Index: A Generalized Parameter for α-β and α-β-γ Target Trackers", *IEEE Transactions on Aerospace and Electronic Systems*, Vol. AES-20(2), pp. 174–182.
