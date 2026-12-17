# THUYẾT MINH CHUYÊN SÂU: MÔ HÌNH HÓA ĐỘNG LỰC HỌC, THIẾT KẾ BỘ ĐIỀU KHIỂN TỐI ƯU LQR / DEEP-LQR v6 VÀ LỘ TRÌNH NÂNG CẤP VÒNG KÍN ENCODER CHO CÁNH TAY ROBOT 6 BẬC TỰ DO VIẾT THƯ PHÁP (STM32H723ZGT6)

**Đơn vị:** Trường Đại học Bách khoa — Đại học Đà Nẵng (ĐHBK-ĐHĐN)  
**Đề tài tổng thể:** *Nghiên cứu, thiết kế và điều khiển cánh tay robot 6 bậc tự do ứng dụng viết thư pháp*  
**Phạm vi tài liệu:** Chuyên đề Bộ điều khiển LQR / LQI rời rạc (CARE/DARE) và Bộ điều khiển 5 tầng Deep LQR v6 trên nền tảng MuJoCo v2 & Vi điều khiển STM32H723ZGT6 (550 MHz)  
**Nguồn chuẩn dữ liệu (SSOT):** `thong_so_robot_ctay_rb_new5.json`, `bang_dh_tu_3d.csv`, `thong_so_robot.py` (v345), `00_chuan_thong_so_va_bo_cuc.json`, `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb`, `03_KET_QUA_CHOT_V6/*`, `ket_qua_phan_tich_lqr.json`  
**Năm thực hiện:** Đà Nẵng, Năm 2026

---

# TÓM TẮT QUẢN TRỊ

Tài liệu này trình bày toàn diện cơ sở toán học, mô hình hóa động lực học phi tuyến, thiết kế bộ điều khiển tối ưu toàn phương tuyến tính có tích phân (LQR/LQI liên tục và rời rạc), phân tích kiến trúc 5 tầng **Deep LQR v6** đã huấn luyện trên môi trường vật lý MuJoCo v2, đồng thời đưa ra đánh giá phản biện thẳng thắn và lộ trình nâng cấp cụ thể cho nhánh phần mềm – firmware có phản hồi encoder **`lqr_enocder`** của dự án cánh tay robot 6 bậc tự do (6-DOF) viết thư pháp sử dụng vi điều khiển **STM32H723ZGT6 (550 MHz)**.

Các kết quả kiểm chứng định lượng chủ chốt (trích xuất và tính toán trực tiếp bằng `phan_tich_lqr_datn.py` từ dữ liệu thật):
- **Mô hình vật lý thực tế (SolidWorks `ctay_rb_new` / MuJoCo v2):** Tổng khối lượng **$17.9933\text{ kg}$** gồm **29 chi tiết** (15 chi tiết gia công nhôm 6061-T6 nặng $5.2213\text{ kg}$ và 14 chi tiết mua ngoài nặng $12.7720\text{ kg}$); đế cố định $1.2641\text{ kg}$, 6 khâu chuyển động $16.7292\text{ kg}$; bộ tỷ số truyền hộp số $N = (18, 70, 100, 33, 21, 1)$.
- **Minh bạch 8 sai lệch kỹ thuật (`DISC-01`–`DISC-08`):** Tài liệu đối chiếu tường minh ba bộ thông số Denavit–Hartenberg (DH) đang tồn tại trong hồ sơ dự án, đặc biệt làm rõ sai lệch **$8.7773\text{ mm}$** tại tọa độ đầu bút Home giữa mô hình CAD/MuJoCo ($d_1 = 131.0002, d_4 = 365.0010, d_6 = 258.6148\text{ mm}$) và robot thực tế đã hiệu chuẩn trong `thong_so_robot.py` ($d_1 = 134.0, d_4 = 373.0, d_6 = 258.0\text{ mm}$), cũng như cảnh báo vượt ngưỡng mô-men danh định của hộp số Harmonic Drive `CSF-17-100-2UH` ($T_N = 24, T_R = 54, T_M = 108\text{ N·m}$ so với trần `tau_limit_nm = 110 Nm` trong MuJoCo) và lỗi ghi nhầm mã hộp số J4 (`HPG-14A-33` bị ghi thành `HPG-14A-11`).
- **Kết quả giải phương trình Riccati (CARE/DARE 1 kHz):** Với bộ trọng số Bryson chuẩn hóa theo quán tính khớp và xét trễ tính toán – giữ bậc không $T_d = 1.2\text{ ms}$, cả 6 khớp LQI rời rạc đều đạt ổn định tiệm cận chặt với thặng dư Riccati $\le 1.55 \times 10^{-15}$, bán kính phổ $\rho \in [0.9706, 0.9803] < 1$, biên dự trữ biên độ **$\text{GM} \in [18.95, 27.31]\text{ dB}$**, biên dự trữ pha **$\text{PM} \in [57.60°, 67.38°]$**, đỉnh độ nhạy **$‖S‖_{(\infty)} \in [0.52, 1.52]\text{ dB} \ll 6\text{ dB}$**, và duy trì ổn định tuyệt đối ($\max\rho = 0.9819 < 1$, $\min\text{ PM} = 53.09°$) trên toàn dải biến thiên tải **$\pm 30\%$**.
- **Hiệu năng Deep LQR v6 trên 75 kịch bản MuJoCo v2:** Qua 73 vòng huấn luyện đa GPU Swarm ($16{,}076.6\text{ tỷ}$ bước mô phỏng $1\text{ ms}$ và $266.4\text{ triệu}$ mẫu RNE), RMSE trung bình đầu bút giảm từ **$43.7602\text{ mm}$** (PD cố định không bù trọng lực) xuống **$0.4183\text{ mm}$** (V4), **$0.3913\text{ mm}$** (V5) và **$0.3859\text{ mm}$** (V6 — giảm **$113.4\times$**), Global Score V5 giảm từ $1.7541 \to 1.5872$, đỉnh tải J3 đạt $22.0\text{ N·m}$ ($< T_N = 24\text{ N·m}$), và độ sụt phanh PB14 Stop Cat 1 bằng **$0.0000\text{ mm}$**. Riêng **64 bài viết thư pháp thực tế** đạt RMSE trung bình **$0.2777\text{ mm}$**.
- **Tài nguyên nhúng STM32H723ZGT6 (550 MHz):** Mạng Residual MLP 30 đầu vào ($30\to 96\to 96\to 6$) gồm $12{,}870$ tham số `float32` ($50.27\text{ KB}$), tổng bộ nhớ DTCM **$53.64\text{ KB} / 128\text{ KB}$ ($41.91\%$)**; tổng chi phí tính toán **$28{,}376\text{ FLOPs/ms}$**, WCET ước tính **$55.59\text{ }\mu\text{s}$** với `libm` chuẩn (`5.56%` CPU @ 1 kHz) và **$41.77\text{ }\mu\text{s}$** khi tối ưu `fast-exp`/CORDIC (bản không encoder bỏ DOB/Observer đo ước lượng $\approx 28.5\text{ }\mu\text{s}$).
- **Phát hiện lỗ hổng cốt lõi & Lộ trình `lqr_enocder`:** Tài liệu chỉ rõ khoảng cách *Sim-to-Real* giữa đầu ra mô-men $\tau_{\text{cmd}}$ trong MuJoCo và chế độ phát xung `PUL/DIR` trên driver HBS57 qua công thức `w_trim` kinh nghiệm, xác nhận `lqr_enocder\stm\ENCODER\Core\Src\main.c` hiện chưa kết nối tệp header V6 vào vòng lặp TIM6 1 kHz, và đề xuất 6 hạng mục nâng cấp thiết yếu (chuyển sang DARE-LQI khép kín vận tốc – vị trí tách băng thông dưới vòng FOC 20 kHz của HBS57, thêm bộ lọc Biquad Notch nối tầng $16.60\text{ Hz} / 7.92\text{ Hz}$, đồng bộ DH thực tế `134/373/258`, và chuyển chế độ mượt không giật).

---

# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT

| Ký hiệu / Viết tắt | Đơn vị | Ý nghĩa kỹ thuật |
|---|---|---|
| $q, \dot{q}, \ddot{q}$ | $\text{rad}, \text{rad/s}, \text{rad/s}^2$ | Véc-tơ vị trí, vận tốc và gia tốc góc 6 khớp trong hệ tọa độ D–H |
| $q_m, q_L$ | $\text{rad}$ | Góc phía rotor động cơ (quy dẫn sau hộp số) và góc phía khâu tải |
| $M(q), C(q,\dot{q}), G(q)$ | $\text{kg·m}^2, \text{N·m}$ | Ma trận quán tính $6\times 6$, ma trận Coriolis–ly tâm và véc-tơ trọng lực |
| $K_s, C_s, \delta_{\text{bl}}$ | $\text{N·m/rad}, \text{N·m·s/rad}, \text{rad}$ | Độ cứng xoắn, hệ số giảm chấn xoắn và nửa độ rơ khe hở hộp số |
| $N_i$ | — | Tỷ số truyền hộp số khớp $i$: $(18, 70, 100, 33, 21, 1)$ |
| $T_s, T_d$ | $\text{s}$ | Chu kỳ lấy mẫu vòng điều khiển ($1.0\text{ ms}$) và trễ vòng số tổng ($1.2\text{ ms}$) |
| $Q, R, P, K$ | — | Ma trận trọng số trạng thái, trọng số điều khiển, nghiệm Riccati và độ lợi hồi tiếp |
| $\rho(A_{\text{cl}})$ | — | Bán kính phổ ma trận vòng kín rời rạc (điều kiện ổn định: $\rho < 1$) |
| $\text{GM}, \text{PM}, ‖S‖_{(\infty)}$ | $\text{dB}, \text{độ}, \text{dB}$ | Biên dự trữ biên độ, biên dự trữ pha và chuẩn vô cùng hàm độ nhạy |
| CARE / DARE | — | Phương trình đại số Riccati liên tục / rời rạc (*Continuous/Discrete Algebraic Riccati Equation*) |
| CTC | — | Điều khiển tính toán mô-men tuyến tính hóa hồi tiếp (*Computed-Torque Control*) |
| DOB / ESO | — | Bộ quan sát nhiễu tải (*Disturbance Observer*) / Bộ quan sát trạng thái mở rộng (*Extended State Observer*) |
| FOC | — | Điều khiển tựa từ thông dòng điện 20 kHz bên trong Driver HBS57 (*Field-Oriented Control*) |
| LQR / LQI | — | Bộ điều khiển toàn phương tuyến tính / có khâu tích phân (*Linear Quadratic Regulator / Integrator*) |
| MLP / RNE | — | Mạng nơ-ron đa tầng (*Multi-Layer Perceptron*) / Thuật toán Newton–Euler đệ quy |
| PPR / CPR | $\text{xung/vòng}$ | Số vạch quang đĩa encoder ($1000\text{ PPR}$) / số đếm quadrature $\times 4$ ($4000\text{ CPR}$) |
| RMSE | $\text{mm}$ | Sai số căn quân phương đầu bút 3D (*Root Mean Square Error*) |
| WCET | $\mu\text{s}$ | Thời gian thực thi trường hợp xấu nhất (*Worst-Case Execution Time*) |

---

# CHƯƠNG 1: TỔNG QUAN BÀI TOÁN ĐIỀU KHIỂN ROBOT 6-DOF VIẾT THƯ PHÁP VÀ ĐỐI CHIẾU THÔNG SỐ VẬT LÝ — DATASHEET

## 1.1. Đặt vấn đề và yêu cầu đặc thù của bài toán viết thư pháp độ chính xác cao

Khác với các ứng dụng gắp – đặt (*pick-and-place*) công nghiệp thông thường chỉ yêu cầu độ chính xác định vị điểm cuối, bài toán điều khiển cánh tay robot 6 bậc tự do (6-DOF) viết thư pháp đặt ra đồng thời năm ràng buộc động lực học khắt khe:

- **Độ chính xác bám quỹ đạo liên tục dưới $0.50\text{ mm}$:** Toàn bộ đường cong nét bút (nét nhấn, nét vuốt, nét móc, dấu thanh tiếng Việt) yêu cầu sai số căn quân phương đầu bút $\text{RMSE} < 0.50\text{ mm}$ và độ gợn sóng biên độ thấp (*ripple* nhỏ) để mực bám đều, không xuất hiện răng cưa trên mặt giấy.
- **Dải vận tốc cực rộng từ bò vi mô đến cao tốc ($2.5\text{ mm/s} \to 320\text{ mm/s}$):** Ở giai đoạn nhấn nét ($2.5\text{–}9.0\text{ mm/s}$), hiện tượng ma sát nghỉ Stribeck gây dính – trượt (*stick-slip*) làm đứt quãng nét mực; ngược lại, ở giai đoạn bay nét (*phi bạch*, $130\text{–}320\text{ mm/s}$), lực Coriolis – ly tâm và quán tính chéo giữa khớp vai J2 và khớp khuỷu J3 tăng theo bình phương vận tốc ($\propto \dot{q}^2$).
- **Đàn hồi hộp số phi tuyến và khe hở truyền động:** Hệ sử dụng 5 hộp số giảm tốc có tỷ số truyền lớn ($1:18$ đến $1:100$), đặc biệt khớp khuỷu J3 dùng hộp số sóng biến dạng *Harmonic Drive CSF-17-100-2UH* có độ cứng xoắn phi tuyến bậc ba và cộng hưởng cục bộ tại **$16.60\text{ Hz}$** ($\zeta \approx 0.035$), kết hợp với mode dao động toàn cánh tay bậc 1 ở **$6.56\text{–}7.92\text{ Hz}$**. Do encoder gắn ở đuôi động cơ (trước hộp số — cấu hình *collocated*), góc xoắn hộp số nằm ngoài tầm quan sát trực tiếp của cảm biến.
- **Tương tác tiếp xúc giấy – mực và nhiễu bó cáp:** Lông bút mềm tương tác với mặt giấy theo cơ chế tiếp xúc phi tuyến *Hunt–Crossley* kèm ma sát ướt biến đổi theo vận tốc; bó cáp năng lượng dọc thân robot tạo nhiễu trễ *Bouc–Wen* và dao động thứ cấp quanh $10.36\text{ Hz}$.
- **Ràng buộc thời gian thực và an toàn phần cứng ISO 13849-1 PL d:** Toàn bộ vòng điều khiển phải chạy tất định ở tần số $1\text{ kHz}$ ($T_s = 1.0\text{ ms}$) trên vi điều khiển **STM32H723ZGT6 (550 MHz)**, bảo toàn khóa liên động phanh điện từ thường đóng 24 VDC trên chân **PB14** (*Preload* $35\text{ ms}$, dừng khẩn cấp *Stop Cat 1* giữ ENA $25\text{ ms}$ đảm bảo $0.000\text{ mm}$ sụt đầu bút) và cách ly khỏi giao diện HMI chuẩn ANSI/ISA-101.

Các bộ điều khiển PID/PD cổ điển có hệ số cố định không thể đồng thời đáp ứng toàn bộ các yêu cầu trên: nếu chọn hệ số nhỏ thì không thắng nổi mô-men trọng lực thay đổi mạnh ($15.13\text{ N·m}$ ở J2 và $15.03\text{ N·m}$ ở J3 tại tư thế Home) và ma sát tĩnh; nếu tăng hệ số lớn thì kích thích cộng hưởng xoắn hộp số $16.60\text{ Hz}$, bão hòa dòng/điện áp nguồn $45\text{ VDC}$ và khuếch đại nhiễu lượng tử hóa encoder. Do đó, hướng tiếp cận **tuyến tính hóa động lực học kết hợp điều khiển tối ưu LQR/LQI rời rạc và bù phi tuyến thông minh (Deep LQR v6)** là giải pháp kỹ thuật tất yếu.

## 1.2. Cấu hình phần cứng thực tế và kiểm chứng thông số Datasheet

Toàn bộ mô hình cơ khí được trích xuất trực tiếp từ bản vẽ lắp 3D SolidWorks (`ctay_rb_new / canh_tay_robot_6dof.SLDASM`) bằng script `xuat_solidworks_tu_dong.py` thành tệp chuẩn `thong_so_robot_ctay_rb_new5.json` và 29 tệp lưới STL (`meshes_asm_new5/`). Tổng khối lượng toàn robot đạt **$17.9933\text{ kg}$**, phân bổ thành **15 chi tiết gia công Nhôm 6061-T6** ($\rho = 2700\text{ kg/m}^3$, tổng $5.2213\text{ kg}$) và **14 chi tiết mua ngoài** (động cơ, hộp số, phanh điện từ, bút lông — tổng $12.7720\text{ kg}$).

Bảng 1.1 tổng hợp phân bố khối lượng và quán tính 7 khâu (Link 0 đến Link 6) trích xuất trực tiếp từ mô hình CAD 3D, còn Bảng 1.2 trình bày cấu hình hệ truyền động 6 khớp kèm kiểm chứng chéo với datasheet gốc của nhà sản xuất (từ `00_chuan_thong_so_va_bo_cuc.json`).

*Bảng 1.1: Phân bố khối lượng, tọa độ trọng tâm và thành phần cấu tạo 7 khâu robot 6-DOF (nguồn CAD `thong_so_robot_ctay_rb_new5.json`)*

| Khâu | Tên khâu | Số chi tiết | Khối lượng (kg) | Đường chéo quán tính chính $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg·m}^2$) | Thành phần chính |
|---|---|---:|---:|---|---|
| Link 0 | Đế cố định (Base) | 1 | $1.2641$ | $[0.004329,\; 0.008628,\; 0.004329]$ | Đế nhôm 6061-T6 ($468.2\text{ cm}^3$) |
| Link 1 | Đế quay (J1) | 10 | $7.5042$ | $[0.054931,\; 0.057149,\; 0.029748]$ | Motor J1, J2; hộp số GT85C, SD64; phanh từ 24V; 5 chi tiết nhôm |
| Link 2 | Cánh tay dưới (J2) | 1 | $1.0470$ | $[0.016866,\; 0.001328,\; 0.018169]$ | Thân cánh tay dưới nhôm 6061-T6 ($387.8\text{ cm}^3$) |
| Link 3 | Cánh tay trên (J3) | 8 | $4.7463$ | $[0.013893,\; 0.035352,\; 0.029735]$ | 2 Motor 57J1880EC; CSF-17-100; HPG-14A-33; phanh từ; 3 chi tiết nhôm |
| Link 4 | Xoay cẳng tay (J4) | 4 | $2.3141$ | $[0.006209,\; 0.008579,\; 0.004328]$ | Motor J5 57J1880EC; HPG-14A-21; 2 chi tiết nhôm |
| Link 5 | Cổ tay (J5) | 3 | $1.0767$ | $[0.002025,\; 0.000991,\; 0.001729]$ | Motor J6 YK257EC56E1; bích nối & giá đỡ nhôm |
| Link 6 | Đầu kẹp & Bút (J6) | 2 | $0.0409$ | $[0.000035,\; 0.000002,\; 0.000035]$ | Gá bút nhôm ($0.0189\text{ kg}$) + bút lông thư pháp ($0.0220\text{ kg}$) |
| **Tổng** | **Toàn bộ robot** | **29** | **$17.9933$** | **Chuyển động Link 1–6: $16.7292\text{ kg}$** | **15 chi tiết nhôm ($5.2213\text{ kg}$) + 14 mua ngoài ($12.7720\text{ kg}$)** |

*Bảng 1.2: Cấu hình động cơ, hộp số, độ cứng xoắn và kiểm chứng quán tính rotor quy dẫn theo datasheet nhà sản xuất*

| Khớp | Động cơ (Encoder 1000 PPR $\times 4$) | Hộp số chuẩn & Tỷ số $N_i$ | $J_{\text{arm}}$ MuJoCo ($\text{kg·m}^2$) | $J_{\text{in}} = J_{\text{arm}}/N^2$ ($\text{g·cm}^2$) | $J_{\text{rotor}}$ Datasheet ($\text{g·cm}^2$) | $K_s$ MuJoCo / Datasheet ($\text{N·m/rad}$) | Độ rơ / Lost motion (arcmin) |
|---|---|---|---:|---:|---:|---|---|
| **J1** | Yako YK257EC80E1 ($2.2\text{ N·m}$) | Li-Ming GT85C ($1:18$) | $0.018050$ | $557.1$ | $520$ (Khớp +37 khớp nối) | $9{,}500$ / Cao (con lăn chéo) | $4.0'$ (sim) / $\le 1'\text{–}2'$ |
| **J2** | Rtelligent 60AM30ED ($3.0\text{ N·m}$) | ServoBox SD64 ($1:70$) | $0.346920$ | $708.0$ | $690$ (Khớp +18 khớp nối) | $18{,}500$ / $3.78\text{–}5.16\times 10^4$ | $3.0'$ (sim) / $\le 5'\text{–}9'$ |
| **J3** | 57J1880EC-1000 ($2.0\text{ N·m}$) | Harmonic CSF-17-100-2UH ($1:100$) | $0.597000$ | $597.0$ | $480 + 79\text{ WG} + 38\text{ phanh}$ | $6{,}850(1+0.82r^2)$ / $10\text{–}16\text{k}$ | $0.5'$ (sim) / $0'$ ($\le 1.5'$ LM) |
| **J4** | 57J1880EC-1000 ($2.0\text{ N·m}$) | Harmonic HPG-14A-33 ($1:33$) | $0.056628$ | $520.0$ | $480$ (Khớp +40 trục vào) | $4{,}800$ / $4{,}700$ ($K_1$) | $1.5'$ (sim) / $<1'\text{–}3'$ |
| **J5** | 57J1880EC-1000 ($2.0\text{ N·m}$) | Harmonic HPG-14A-21 ($1:21$) | $0.022932$ | $520.0$ | $480$ (Khớp +40 trục vào) | $3{,}900$ / $4{,}700$ ($K_1$) | $1.5'$ (sim) / $<1'\text{–}3'$ |
| **J6** | Yako YK257EC56E1 ($1.2\text{ N·m}$) | Direct Drive ($1:1$) | $0.000028$ | $280.0$ | $280$ (Khớp $100.0\%$) | $1{,}500$ (trục gá) / Cứng | $0.0'$ |

Kiểm chứng vật lý ở cột $J_{\text{in}} = J_{\text{arm}} / N_i^2$ cho thấy các hằng số quán tính rotor quy dẫn trong mô hình MuJoCo v2 khớp chặt chẽ với datasheet động cơ và hộp số (đặc biệt khớp J3: $480\text{ g·cm}^2$ rotor + $79\text{ g·cm}^2$ *wave generator* CSF-17 + $38\text{ g·cm}^2$ khớp nối/phanh = chính xác $597\text{ g·cm}^2 \Rightarrow 0.597\text{ kg·m}^2$ sau hộp số $1:100$).

Về phần cứng điều khiển, cả 6 trục dùng **Driver Hybrid Servo HBS57** (DSP 32-bit, vòng điều khiển dòng vector FOC nội bộ chu kỳ $50\text{ }\mu\text{s} \equiv 20\text{ kHz}$, nguồn DC Bus $45\text{–}54\text{ VDC}$, tần số xung `PUL/DIR` tối đa $200\text{ kHz}$) kết nối với vi điều khiển **STM32H723ZGT6** (Cortex-M7 @ $550\text{ MHz}$, $2778$ CoreMark, DP-FPU, $64\text{ KB}$ ITCM, $128\text{ KB}$ DTCM, bộ tăng tốc phần cứng **CORDIC** và **FMAC**, 6 bộ đếm quadrature phần cứng `TIM1..4, TIM23, TIM24` và bộ phát xung `TIM8 + DMA1 BSRR` không jitter).

## 1.3. Minh bạch 8 sai lệch kỹ thuật (`DISC-01` đến `DISC-08`) giữa CAD, Datasheet và Mã nguồn

Trong quá trình kiểm toán chéo toàn bộ hồ sơ dự án (`00_chuan_thong_so_va_bo_cuc.json`), 8 sai lệch quan trọng giữa mô hình CAD, bản nháp thuyết minh, datasheet hãng và mã nguồn thực tế đã được nhận diện và cần trình bày minh bạch trong thuyết minh khoa học để đảm bảo tính trung thực và nhất quán khi triển khai trên robot thật (Bảng 1.3 và Bảng 1.4).

*Bảng 1.3: Đối chiếu 3 bộ tham số Denavit–Hartenberg (DH) chuẩn đang tồn tại trong dự án (`DISC-01`)*

| Khớp $i$ | $\alpha_i$ (độ) | Bản nháp cũ `standard_136` ($a_i / d_i$, mm) | Mô hình CAD / MuJoCo v2 & Header V6 ($a_i / d_i$, mm) | Hiệu chuẩn robot thực tế `thong_so_robot.py` ($a_i / d_i$, mm) | Sai lệch Thực tế $-$ CAD ($\Delta a_i / \Delta d_i$, mm) | Nguyên nhân vật lý |
|---|---:|---|---|---|---|---|
| J1 | $+90$ | $55.0\;/\;130.0$ | $55.0006\;/\;131.0002$ | $55.0\;/\;134.0$ | $-0.0006\;/\;+2.9998$ | Đệm cao su/bích chân đế thực tế |
| J2 | $0$ | $320.0\;/\;0.0$ | $329.9999\;/\;0.0000$ | $330.0\;/\;0.0$ | $+0.0001\;/\;0.0000$ | Khớp danh nghĩa $a_2 = 330\text{ mm}$ |
| J3 | $+90$ | $0.0\;/\;0.0$ | $0.0000\;/\;0.0000$ | $0.0\;/\;0.0$ | $0.0\;/\;0.0$ | Giao nhau trục J2–J3 |
| J4 | $-90$ | $0.0\;/\;360.0$ | $0.0000\;/\;365.0010$ | $0.0\;/\;373.0$ | $0.0\;/\;\mathbf{+7.9990}$ | Dung sai lắp ráp & bích trung gian cổ tay |
| J5 | $+90$ | $0.0\;/\;0.0$ | $0.0000\;/\;0.0000$ | $0.0\;/\;0.0$ | $0.0\;/\;0.0$ | Tâm cổ tay cầu |
| J6 | $0$ | $0.0\;/\;136.0$ | $0.0000\;/\;258.6148$ | $0.0\;/\;258.0$ | $0.0\;/\;-0.6148$ | Chiều dài kẹp ngòi bút lông thực tế |
| **TCP Home** | $q_{\text{home}}=(0,90,0,0,-90,0)°$ | $(415.0,\; 0,\; 314.0)$ | $(420.0016,\; 0,\; 202.3853)$ | $(428.0000,\; 0,\; 206.0000)$ | **$‖\Delta p_{\text{TCP}}‖ = 8.7773\text{ mm}$** | **Cần đồng bộ DH thực tế vào firmware LQR!** |

> [!IMPORTANT] Hệ quả định lượng của sai lệch DISC-01
> Tại tư thế Home $q_{\text{home}} = (0, 90, 0, 0, -90, 0)°$, sự khác biệt $d_1 = 134$ vs $131\text{ mm}$ và $d_4 = 373$ vs $365\text{ mm}$ gây ra độ lệch vị trí đầu bút lên tới **$8.7773\text{ mm}$** ($\Delta X = +8.00\text{ mm}$, $\Delta Z = +3.61\text{ mm}$) nếu sử dụng sai bảng DH trong bài toán động học thuận/nghịch. Đồng thời, trong `thong_so_robot.py` dòng 274 nhãn mô tả của `DH_PROFILES["file_default"]` vẫn ghi chú thích cũ (`d1=131, d4=365, d6=258.6148`) dù giá trị hoạt động thực ở dòng 20 là `(134, 0, 0, 373, 0, 258)`. Trong bộ điều khiển Deep LQR v6, vòng DOB + LQI hấp thụ được sai lệch mô-men trọng lực nhỏ ($\sim 0.15\text{–}0.35\text{ N·m}$) do $\Delta d_4 = +8\text{ mm}$, nhưng khi triển khai nhánh `lqr_enocder` cần cập nhật bảng $M(q), G(q)$ và DH về đúng bộ số đo thực tế `(134, 330, 373, 258)`.

*Bảng 1.4: Tổng hợp 8 sai lệch kiểm toán kỹ thuật (`DISC-01`–`DISC-08`) và cách xử lý nhất quán trong thuyết minh*

| Mã | Mức độ | Nội dung sai lệch phát hiện | Quy chuẩn xử lý thống nhất cho thuyết minh & `lqr_enocder` |
|---|---|---|---|
| **DISC-01** | Cao | 3 bộ DH song song: bản nháp (`130/320/360/136`) vs CAD/Header V6 (`131/330/365/258.615`) vs đo thực tế (`134/330/373/258.0`). | Loại bỏ hoàn toàn bộ `130/320/360/136`; ghi rõ kết quả MuJoCo V6 chạy trên CAD `new5`, còn robot thật & `lqr_enocder` hiệu chuẩn theo `134/330/373/258.0`. |
| **DISC-02** | Cao | Nhầm lẫn 3 khái niệm xung: đĩa quang `1000 PPR` vs quadrature STM32 `4000 CPR` vs vi bước `400` (bản nháp cũ) / `4000 STEP/vòng` (hiện hành). | Thống nhất cấu hình mặc định **4000 STEP/vòng** (DIP HBS57: `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`), khớp 1:1 với $4000\text{ counts/vòng}$ của encoder (`S = [200.0, 777.78, 1111.11, 366.67, 233.33, 11.11]` STEP/độ). |
| **DISC-03** | Cao | Trần `tau_limit_nm` trong MuJoCo (`J3=110, J4=41.5, J5=26.5 Nm`) vượt ngưỡng datasheet hộp số: `CSF-17-100-2UH` có $T_N=24, T_A=39, T_R=54, T_M=108\text{ N·m}$; `HPG-14A-33` có $T_N=10, T_R=30$; `HPG-14A-21` có $T_N=8.8, T_A=17\text{ N·m}$. | Làm rõ `tau_limit_nm` trong MuJoCo là trần khả năng sinh mô-men của động cơ $\times N_i$; trong vận hành thực tế bộ điều khiển Deep LQR V6 giữ đỉnh J3 ở **$22.0\text{ N·m} < T_N = 24\text{ N·m}$**, và đề xuất kẹp cứng giới hạn mô-men phần mềm ở ngưỡng $T_R$ datasheet trong `lqr_enocder`. |
| **DISC-04** | Cao | `DEFAULT_MOTOR_RPS` của J3 ($13.9\text{ rps} = 834\text{ RPM}$) ở $4000\text{ PPR}$ cần $55.6\text{ kHz}$, vượt trần DDA $50\text{ kHz}$ ($12.5\text{ rps}$); các preset cũ $50/125\text{ rps}$ ($7500\text{ RPM}$) phi vật lý với NEMA 23. | Chỉ dùng trần vật lý $45\text{–}54\text{ VDC}$ (`SAFE_MOTOR_RPS_45V`), ghi rõ chế độ DDA kẹp tại $50\text{ kHz}$ ($12.5\text{ rps}$), còn chế độ DMA PVT đạt $200\text{ kHz}$ cho phép J3 chạy đủ $13.9\text{ rps}$. |
| **DISC-05** | Trung bình | Giới hạn hành trình J2 khác nhau: `ko_encoder`/`lqr_enocder` dùng $q_2 \in [30°, 130°]$, Header V6 dùng $[0°, 150°]$, `new5.json` dùng $[-90°, 90°]$ quanh góc offset CAD `97.5001°`. | Ghi rõ phép đổi hệ $q_{\text{DH}} = q_{\text{CAD}} + \theta_{\text{CAD,offset}}$ và dùng biên an toàn cơ khí thật $q_2 \in [30°, 130°]$ trên robot thực tế. |
| **DISC-06** | Trung bình | Tần số riêng `HARMONIC_F_NOM_HZ = 16.60 Hz` ($\zeta=0.035$) trong code vs Mode 1 toàn cánh tay `6.56 Hz` (Home) / `7.92 Hz` (vùng viết) trong bản nháp. | Phân biệt rạch ròi: `16.60 Hz` là tần số riêng cục bộ khớp J3 CSF-17 (tải trung bình), còn `6.56–7.92 Hz` là mode bậc 1 ghép nối đa trục toàn cánh tay (chi phối bởi độ đàn hồi vai J2). |
| **DISC-07** | Trung bình | `new5.json` ghi nhầm mã hộp số J4 thành `HPG-14A-11, 1:33` (mã đúng phải là **`HPG-14A-33`**); comment `thong_so_robot.py` nêu họ tương đương `57HSE2.2N/3N`. | Chuẩn hóa tên đúng `HPG-14A-33` và bảng mã động cơ thực (`YK257EC80E1`, `60AM30ED`, `57J1880EC-1000`, `YK257EC56E1`). |
| **DISC-08** | Thấp | CAD `new5.json` có 2 cụm phanh từ ($2 \times 0.4\text{ kg}$ ở J2 & J3) vs 1 kênh PB14; 29 chi tiết vs 24 chi tiết (bản CAD cũ); làm tròn Link 1 $7.5042$ vs $7.5041\text{ kg}$. | Giải thích 2 cuộn phanh 24 VDC đấu song song vào 1 kênh kích Fail-Safe PB14; dùng thống nhất 29 chi tiết ($17.9933\text{ kg}$). |

## 1.4. Vị trí chuyên đề LQR trong kiến trúc đồ án tổng thể

Theo khung liên kết tại `00_chuan_thong_so_va_bo_cuc.json`, chuyên đề này đóng vai trò cầu nối trực tiếp giữa **Chương 2** (Mô hình hóa cơ khí, bảng DH và quán tính CAD `new5.json`), **Chương 3** (Quy hoạch quỹ đạo mượt S-Curve và phân tích dao động cơ khí $6.56\text{–}7.92\text{ Hz}$ / $16.60\text{ Hz}$), và **Chương 5–6** (Triển khai firmware thời gian thực STM32H723ZGT6 và đánh giá thực nghiệm so sánh các luật điều khiển).

---

# CHƯƠNG 2: MÔ HÌNH HÓA ĐỘNG LỰC HỌC PHI TUYẾN 6-DOF VÀ HỆ TRUYỀN ĐỘNG ĐÀN HỒI HAI KHỐI LƯỢNG

## 2.1. Phương trình động lực học Euler–Lagrange và thuật toán RNE

Xét cánh tay robot chuỗi hở 6 khớp quay trong hệ tọa độ tổng quát $q = [q_1, q_2, q_3, q_4, q_5, q_6]^T \in \mathbb{R}^6$ (theo quy ước Denavit–Hartenberg chuẩn). Hàm Lagrange của hệ cứng lý tưởng được xác định bởi hiệu giữa động năng toàn phần $K(q, \dot{q}) = \frac{1}{2}\dot{q}^T M(q)\dot{q}$ và thế năng trọng trường $P(q) = -\sum_{i=1}^{6} m_i g_0^T p_{c,i}(q)$:

$$L(q, \dot{q}) = \frac{1}{2}\dot{q}^T M(q)\dot{q} - P(q) \tag{2.1}$$

Áp dụng phương trình Euler–Lagrange $(d/dt)(\partial L / \partial \dot{q}) - \partial L / \partial q = \tau_{\text{link}}$, thu được phương trình động lực học phi tuyến ghép nối đa trục:

$$M(q)\ddot{q} + C(q, \dot{q})\dot{q} + G(q) + F_{\text{fric}}(\dot{q}) + \tau_{\text{cable}}(q,\dot{q}) + J^T(q)F_{\text{tip}} = \tau_{\text{gb}} \tag{2.2}$$

Trong đó:
- $M(q) = M^T(q) > 0 \in \mathbb{R}^{6\times 6}$ là ma trận quán tính đối xứng xác định dương, chứa cả thành phần quán tính các khâu cơ khí và quán tính chéo giữa các khớp (mạnh nhất là liên kết quán tính chéo $M_{23}(q)$ giữa khớp vai J2 và khớp khuỷu J3).
- $C(q,\dot{q})\dot{q} \in \mathbb{R}^6$ là véc-tơ mô-men Coriolis và lực ly tâm, với phần tử ký hiệu Christoffel bậc nhất $C_{ij}(q,\dot{q}) = \frac{1}{2}\sum_{k=1}^{6}(\partial M_{ij}/\partial q_k + \partial M_{ik}/\partial q_j - \partial M_{jk}/\partial q_i)\dot{q}_k$, thỏa mãn tính chất phản đối xứng $\dot{M}(q) - 2C(q,\dot{q})$ (bảo toàn năng lượng).
- $G(q) = \partial P / \partial q \in \mathbb{R}^6$ là véc-tơ mô-men trọng lực 3D ($g_0 = [0, 0, -9.81]^T\text{ m/s}^2$). Tại tư thế Home $q_{\text{home}} = (0, 90, 0, 0, -90, 0)°$, giá trị tính từ MuJoCo v2 đạt $G(q_{\text{home}}) = [0.00,\; 15.1341,\; 15.0317,\; 0.8806,\; -0.0005,\; 0.00]^T\text{ N·m}$.
- $F_{\text{fric}}(\dot{q})$ là mô-men ma sát nhớt – Coulomb – Stribeck; $\tau_{\text{cable}}$ là mô-men trễ bó cáp xích theo mô hình Bouc–Wen và dao động $10.36\text{ Hz}$; $J^T(q)F_{\text{tip}}$ là mô-men phản lực tiếp xúc lông bút – mặt giấy (mô hình Hunt–Crossley $F_n = k_b \delta^{3/2} + c_b \sqrt{\delta}\dot{\delta}_+$ và lực ma sát mực ướt phụ thuộc vận tốc trượt).

Trong môi trường MuJoCo v2, vế trái của phương trình (2.2) được tính chính xác đến sai số máy bằng thuật toán **Newton–Euler đệ quy (RNE — `mj_inverse`)** trực tiếp trên 29 khối đa diện STL và ten-xơ quán tính $3\times 3$ của `thong_so_robot_ctay_rb_new5.json`.

## 2.2. Xấp xỉ giải tích ma trận quán tính $M_6(q)$ (24 cơ sở) và trọng lực $G_6(q)$ (21 cơ sở)

Việc chạy RNE đầy đủ cho 29 khối vật thể ở tần số $1\text{ kHz}$ tốn tài nguyên và dễ phát sinh sai số nếu chuyển đổi hệ quy chiếu. Vì $M(q)$ và $G(q)$ không phụ thuộc vào góc đế $q_1$ (đối xứng quay quanh trục trọng lực $Z_0$) và gần như độc lập với góc xoay bút $q_6$ (bút lông đối xứng trục nặng $40.9\text{ g}$), ta khai triển trực tiếp 21 phần tử tam giác trên của $M(q)$ trên **24 hàm cơ sở lượng giác** $\Phi_{24}(q_2, q_3, q_4, q_5)$ và 6 phần tử của $G(q)$ trên **21 hàm cơ sở lượng giác** $\Phi_{21}(q_2, q_3, q_4, q_5)$:

$$\operatorname{vech}(M(q)) \approx W_M^T\,\Phi_{24}(q_2, q_3, q_4, q_5), \qquad G(q) \approx W_G^T\,\Phi_{21}(q_2, q_3, q_4, q_5) \tag{2.3}$$

trong đó $W_M \in \mathbb{R}^{24\times 21}$ (`LQR_M21_FIT`) và $W_G \in \mathbb{R}^{21\times 6}$ (`LQR_G_FIT`) được xác định bằng hồi quy bình phương tối thiểu (OLS) trên $N_{\text{fit}} = 20{,}000$ cấu hình ngẫu nhiên rải đều khắp không gian khớp $[q_{\min}, q_{\max}]$ thông qua `mj_inverse` của MuJoCo v2 (trong `COLAB_V6`, L1398–1456). Với $q_{23} = q_2 + q_3$ và $q_{235} = q_2 + q_3 + q_5$, các hàm cơ sở bao quát đầy đủ các tổ hợp bậc nhất và bậc hai ($\cos 2q_2, \sin 2q_2, \cos 2q_{23}, \cos(2q_2+q_3), \cos(q_2+2q_3), \cos 2q_4, \cos q_{235}, \cos q_3\cos q_5, \cos q_4\sin q_5, \dots$), giúp tái tạo $M(q)$ và $G(q)$ trên vi điều khiển với hệ số xác định $R^2 > 99.9\%$ chỉ với **$756$ phép nhân – cộng (MACs)** và **$2.46\text{ KB}$** bộ nhớ DTCM.

Tại tư thế Home $q_{\text{home}}$, ma trận quán tính chéo tái tạo từ `LQR_M21_FIT` cho kết quả:

$$\operatorname{diag}(M(q_{\text{home}})) = [0.7981,\; 1.7290,\; 1.0961,\; 0.0768,\; 0.0336,\; 0.000030]\text{ kg·m}^2 \tag{2.4}$$

## 2.3. Mô hình đàn hồi hai khối lượng, hộp số phi tuyến J3, khe hở và ma sát Stribeck

Với tỷ số truyền hộp số lớn từ $1:18$ đến $1:100$, không thể coi khớp là cứng tuyệt đối. Đối với 5 trục có hộp số ($i \in \{1,\dots,5\}$), mô hình động lực học thực tế tách thành **hệ hai khối lượng đàn hồi (*two-mass elastic joint*)** gồm phía động cơ ($q_{m,i}$ — nơi gắn encoder quang $4000\text{ counts/vòng}$) và phía khâu tải ($q_{L,i}$):

$$\begin{cases} J_{m,i}\ddot{q}_{m,i} + F_{\text{mot},i}(\dot{q}_{m,i}) + \tau_{\text{gb},i} = \tau_{\text{em},i} - \tau_{\text{brk},i} \\ M_L(q_L)\ddot{q}_L + C(q_L, \dot{q}_L)\dot{q}_L + G(q_L) + F_{\text{link}}(\dot{q}_L) + \tau_{\text{ext}} = \tau_{\text{gb}} \end{cases} \tag{2.5}$$

Trong đó góc xoắn tương đối qua hộp số là $\phi_i = q_{m,i} - q_{L,i} - \varepsilon_{\text{kin},i}$, với sai số động học hài bậc 2 đặc trưng của Harmonic Drive ở J3 là $\varepsilon_{\text{kin},3} = 3.5\times 10^{-5}\sin(200 q_{L,3})\text{ rad}$. Mô-men truyền qua hộp số có xét **vùng chết khe hở (*backlash deadzone*)** $\delta_{\text{bl},i}$ và **độ cứng xoắn phi tuyến tăng dần theo tải** của flexspline ở J3:

$$\phi_{\text{dz},i} = \operatorname{sign}(\phi_i)\,\max(0,\; |\phi_i| - \delta_{\text{bl},i}), \qquad K_{s,3}^{\text{eff}}(\phi_{\text{dz},3}) = K_{s,3}\left[1 + 0.82\min\left(1,\;\left(\frac{\phi_{\text{dz},3}}{0.008}\right)^2\right)\right] \tag{2.6}$$

$$\tau_{\text{gb},i} = K_{s,i}^{\text{eff}}\,\phi_{\text{dz},i} + C_{s,i}(\dot{q}_{m,i} - \dot{q}_{L,i}) \tag{2.7}$$

Các hiệu ứng phi tuyến vật lý thực tế khác được mô hình hóa đồng thời trong nhân mô phỏng C11/MuJoCo v2 bao gồm:
- **Ma sát Coulomb – nhớt – Stribeck:** $F_{\text{fric},i}(v) = (F_{c,i} + 0.55 F_{s,i} e^{-(v/v_s)^2})\tanh(60v) + B_i v$, với vận tốc đặc trưng $v_s = 0.035\text{ rad/s}$.
- **Sụt áp nguồn DC Bus 45 VDC và giới hạn sức điện động ngược (Back-EMF):** Khi cả 6 trục kéo tải đồng thời, điện áp bus sụt theo tổng công suất cơ $V_{\text{bus}} = \max(39.5,\; 45.0 - 0.0045\sum_i |\tau_i \dot{q}_{m,i}|)$, và mô-men đỉnh suy giảm theo hệ số $\beta_{\text{emf},i} = \operatorname{clip}(1.12 - 0.38\,w_r^{3/2},\; 0.25,\; 1.0)$ với $w_r = |\dot{q}_{m,i}|/(\omega_{\text{safe},i}\,V_{\text{bus}}/45)$.
- **Trễ vòng dòng điện FOC và gợn mô-men răng (*cogging*):** $\tau_{\text{em},i}$ trễ bậc 1 hằng số thời gian $0.11\text{ ms}$ kèm gợn PWM $\pm 0.4\%$ và mô-men răng $\pm 1.0\%\,\tau_{\text{lim},i}\sin(200 N_i q_{m,i})$.

## 2.4. Phân tích tần số cộng hưởng cục bộ và toàn hệ (`DISC-06`)

Từ mô hình hai khối lượng (2.5), mỗi khớp có hộp số đàn hồi tồn tại **tần số phản cộng hưởng** $f_{\text{anti},i}$ (chế độ khóa trục động cơ) và **tần số cộng hưởng tự do hai khối lượng** $f_{\text{res},i}$:

$$f_{\text{anti},i} = \frac{1}{2\pi}\sqrt{\frac{K_{s,i}}{J_{L,i}}}, \qquad f_{\text{res},i} = \frac{1}{2\pi}\sqrt{K_{s,i}\left(\frac{1}{J_{m,i}} + \frac{1}{J_{L,i}}\right)} \tag{2.8}$$

Với thông số $M(q_{\text{home}})$ và $K_s$ từ MuJoCo v2, ta tính được:
- **Khớp J3 (Harmonic CSF-17-100-2UH):** $J_{m,3} = 0.5930\text{ kg·m}^2$, $J_{L,3} = 0.5031\text{ kg·m}^2$. Với $K_{s,3} = 6850\text{ N·m/rad}$ (MuJoCo): $f_{\text{anti},3} = 18.57\text{ Hz}$ và $f_{\text{res},3} = 25.25\text{ Hz}$. Nếu dùng độ cứng từng đoạn datasheet CSF-17 ($K_1 = 10\text{k}, K_2 = 14\text{k}, K_3 = 16\text{k N·m/rad}$) trên tổng quán tính khớp $J_{\text{tot},3} = 1.1196\text{ kg·m}^2$, tần số dao động tương đương nằm trong khoảng **$15.04\text{–}19.03\text{ Hz}$** — bao quanh chính xác giá trị chuẩn hóa **`HARMONIC_F_NOM_HZ = 16.60 Hz`** ($\zeta = 0.035$) đang cài trong `thong_so_robot.py`.
- **Khớp J2 (ServoBox SD64):** $J_{m,2} = 0.3424\text{ kg·m}^2$, $J_{L,2} = 1.3866\text{ kg·m}^2$, $K_{s,2} = 18{,}500\text{ N·m/rad} \Rightarrow f_{\text{anti},2} = 18.38\text{ Hz}$, $f_{\text{res},2} = 41.31\text{ Hz}$ (xấp xỉ $37\text{ Hz}$ khi tay vươn ngang cực đại — giải thích vì sao Deep LQR v6 phải khóa trần phản hồi $M_{kp,\text{cap},2} = 3.8 J_{\text{rot},2}$).
- **Mode riêng toàn cánh tay 6-DOF (ghép nối đa trục):** Khi kể đồng thời độ đàn hồi khớp vai J2 và cánh tay vươn dài toàn phần, mode dao động bậc 1 toàn hệ giảm xuống **$6.56\text{ Hz}$** (tại Home) và **$7.92\text{ Hz}$** (tại vùng viết chữ). Sự phân tách rõ hai dải tần này ($7.92\text{ Hz}$ toàn hệ vs $16.60\text{ Hz}$ cục bộ J3) là cơ sở thiết kế bộ lọc triệt rung cho `lqr_enocder` ở Chương 7.

---

# CHƯƠNG 3: CƠ SỞ LÝ THUYẾT VÀ THIẾT KẾ BỘ ĐIỀU KHIỂN LQR / LQI RỜI RẠC (CARE / DARE) CHO 6 KHỚP

## 3.1. Tuyến tính hóa hồi tiếp (Computed-Torque Control) và mô hình trạng thái rời rạc ZOH

Để áp dụng lý thuyết điều khiển tối ưu tuyến tính LQR/LQI cho hệ robot phi tuyến (2.2), ta sử dụng kỹ thuật **tuyến tính hóa hồi tiếp (*Computed-Torque Control — CTC*)** tách luật điều khiển thành hai phần: phần bù động lực học phi tuyến và đầu vào điều khiển phụ $v \in \mathbb{R}^6$:

$$\tau = \hat{M}(q)(\ddot{q}_{\text{ref}} + v) + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}_{\text{fric}}(\dot{q}) \tag{3.1}$$

Thay (3.1) vào (2.2), khi mô hình bù xấp xỉ tốt ($\hat{M}\approx M, \hat{G}\approx G$), hệ động lực học sai số bám $e_i = q_{\text{ref},i} - q_i$ được tách kênh thành 6 hệ tuyến tính bậc hai độc lập (kèm nhiễu phần dư $d_i$ do sai lệch mô hình và đàn hồi hộp số):

$$J_{\text{eff},i}\ddot{e}_i + B_i\dot{e}_i = -u_{\text{fb},i} + d_i \tag{3.2}$$

Đặt véc-tơ trạng thái cho khớp $i$ là $x_i = [e_i,\; \dot{e}_i]^T \in \mathbb{R}^2$, mô hình không gian trạng thái liên tục có dạng:

$$\dot{x}_i(t) = A_{c,i}\,x_i(t) + B_{c,i}\,u_i(t), \qquad A_{c,i} = \begin{bmatrix} 0 & 1 \\ 0 & -B_i/J_{\text{eff},i} \end{bmatrix}, \quad B_{c,i} = \begin{bmatrix} 0 \\ 1/J_{\text{eff},i} \end{bmatrix} \tag{3.3}$$

Để thực thi trên vi điều khiển STM32H723 ở tần số ngắt TIM6 $f_s = 1\text{ kHz}$ ($T_s = 0.001\text{ s}$), hệ (3.3) được rời rạc hóa chính xác theo bộ giữ bậc không (*Zero-Order Hold — ZOH*) bằng hàm mũ ma trận khối:

$$\begin{bmatrix} A_{d,i} & B_{d,i} \\ 0 & 1 \end{bmatrix} = \exp\!\left(\begin{bmatrix} A_{c,i} & B_{c,i} \\ 0 & 0 \end{bmatrix} T_s\right) \tag{3.4}$$

Nhằm triệt tiêu hoàn toàn sai số xác lập dưới tác động của nhiễu tải bước $d_i$ (như sai lệch trọng lực do thay đổi tải $\pm 25\%$, lực nhấn ngòi bút, hoặc ma sát dư), ta mở rộng thêm trạng thái tích phân sai số vị trí $z_i[k+1] = z_i[k] + T_s\,e_i[k]$, tạo thành **hệ tăng cường LQI bậc ba** $x_{a,i}[k] = [e_i[k],\; \dot{e}_i[k],\; z_i[k]]^T \in \mathbb{R}^3$:

$$x_{a,i}[k+1] = A_{a,i}\,x_{a,i}[k] + B_{a,i}\,u_i[k], \qquad A_{a,i} = \begin{bmatrix} A_{d,i} & 0_{2\times 1} \\ [T_s,\; 0] & 1 \end{bmatrix}, \quad B_{a,i} = \begin{bmatrix} B_{d,i} \\ 0 \end{bmatrix} \tag{3.5}$$

## 3.2. Thiết kế LQR liên tục (CARE) và LQR/LQI rời rạc (DARE) theo quy tắc Bryson

Bài toán điều khiển tối ưu toàn phương vô hạn thời gian cực tiểu hóa hàm chi phí cân bằng giữa độ chính xác bám và năng lượng điều khiển:

$$J_{\text{cont}} = \int_{0}^{\infty}(x^T Q x + u^T R u)\,dt, \qquad J_{\text{disc}} = \sum_{k=0}^{\infty}(x_a[k]^T Q_a x_a[k] + u[k]^T R u[k]) \tag{3.6}$$

Nghiệm đối xứng xác định dương $P > 0$ lần lượt thỏa mãn **Phương trình đại số Riccati liên tục (CARE)** và **Phương trình đại số Riccati rời rạc (DARE)**:

$$A_c^T P_c + P_c A_c - P_c B_c R^{-1} B_c^T P_c + Q = 0, \qquad K_c = R^{-1} B_c^T P_c \tag{3.7}$$

$$A_a^T P_a A_a - P_a - A_a^T P_a B_a(R + B_a^T P_a B_a)^{-1} B_a^T P_a A_a + Q_a = 0, \qquad K_a = (R + B_a^T P_a B_a)^{-1} B_a^T P_a A_a \tag{3.8}$$

Khác với cách đặt trọng số $Q, R$ tùy ý dễ làm các khớp nhẹ (J4, J5) có băng thông quá cao ($>200\text{ Hz}$) và suy giảm biên pha do trễ số $T_d = 1.2\text{ ms}$, script kiểm định `phan_tich_lqr_datn.py` áp dụng **quy tắc Bryson chuẩn hóa quán tính**: cố định $R = 1$ và đặt $q_{1,i} = (J_{\text{eff},i}\omega_{n,i}^2)^2$, $q_{2,i} = \max((2\zeta_i J_{\text{eff},i}\omega_{n,i})^2 - 2J_{\text{eff},i}^2\omega_{n,i}^2,\; (0.8 J_{\text{eff},i}\omega_{n,i})^2)$, $q_{3,i} = (0.35\,\omega_{n,i}^3 J_{\text{eff},i})^2$ với dải tần số tự nhiên mục tiêu $\omega_n = [62, 52, 56, 74, 82, 115]\text{ rad/s}$ và hệ số tắt dần $\zeta \in [0.80, 0.90]$. Thiết kế này bảo đảm toàn bộ 6 khớp nằm gọn trong băng thông $12\text{–}38\text{ Hz}$, vừa bám nhanh các nét thư pháp, vừa giữ biên ổn định công nghiệp cao.

## 3.3. Kết quả giải số phương trình Riccati cho cả 6 khớp

Bảng 3.1 trình bày kết quả giải số chính xác CARE và DARE (bằng `scipy.linalg.solve_continuous_are` và `solve_discrete_are` trên thông số quán tính thật $M(q_{\text{home}})$ và giảm chấn $B_i$ của robot).

*Bảng 3.1: Kết quả giải phương trình Riccati liên tục (CARE) và rời rạc (DARE-LQR / DARE-LQI tại $T_s = 1\text{ ms}$) cho 6 khớp*

| Khớp | $M_{\text{home}}$ ($\text{kg·m}^2$) | $K_{\text{CARE}}$ $[K_p, K_d]$ | $K_{\text{DARE,LQR}}$ $[K_p, K_d]$ | $K_{\text{DARE,LQI}}$ $[K_p,\; K_d,\; K_i]$ | Thặng dư DARE-LQI | $\rho_{\text{LQR}}$ | $\rho_{\text{LQI}}$ |
|---|---:|---|---|---|---|---:|---:|
| **J1** | $0.7981$ | $[3067.7,\; 82.29]$ | $[2913.6,\; 79.54]$ | $[4533.8,\; 93.42,\; 62646.3]$ | $2.00\times 10^{-16}$ | $0.94866$ | $0.97735$ |
| **J2** | $1.7290$ | $[4675.2,\; 157.69]$ | $[4466.8,\; 152.74]$ | $[7041.8,\; 177.81,\; 80678.7]$ | $9.75\times 10^{-16}$ | $0.95427$ | $0.98034$ |
| **J3** | $1.0961$ | $[3437.2,\; 107.43]$ | $[3272.9,\; 103.81]$ | $[5161.3,\; 120.86,\; 63624.7]$ | $1.42\times 10^{-15}$ | $0.95084$ | $0.97884$ |
| **J4** | $0.0768$ | $[420.5,\; 9.00]$ | $[396.6,\; 8.66]$ | $[618.0,\; 10.24,\; 10159.4]$ | $6.09\times 10^{-16}$ | $0.93890$ | $0.97299$ |
| **J5** | $0.0336$ | $[225.8,\; 4.21]$ | $[212.1,\; 4.04]$ | $[328.0,\; 4.81,\; 6013.2]$ | $3.36\times 10^{-16}$ | $0.93483$ | $0.97059$ |
| **J6** | $0.00003$ | $[0.397,\; 0.0010]$ | $[0.390,\; 0.00094]$ | $[0.824,\; 0.00172,\; 15.50]$ | $1.55\times 10^{-15}$ | $0.97429$ | $0.97402$ |

Tất cả 6 khớp đều đạt thặng dư giải phương trình đại số Riccati cỡ độ chính xác máy ($\le 1.55 \times 10^{-15}$) và toàn bộ các cực vòng kín rời rạc nằm chặt trong vòng tròn đơn vị ($\rho_{\text{LQI}} \le 0.9803 < 1$). Lưu ý quan trọng là độ lợi $K_p, K_d$ theo mô-men tỷ lệ thuận trực tiếp với quán tính $M_{ii}$, còn trong kiến trúc Computed-Torque (và Deep LQR v6) các hệ số được viết ở dạng chuẩn hóa theo gia tốc ($K_p^{\text{acc}} = K_p / M_{ii} \approx 3800\text{–}9800\text{ s}^{-2}$, $K_d^{\text{acc}} = K_d / M_{ii} \approx 103\text{–}143\text{ s}^{-1}$).

## 3.4. Phân tích miền tần số Bode, hàm độ nhạy và độ bền vững dưới biến thiên tải $\pm 30\%$

Xét hàm truyền vòng hở của hệ LQI số có kể trễ tính toán + trễ giữ mẫu ZOH và trễ vòng dòng $T_d = 1.2\text{ ms}$:

$$L_i(j\omega) = \left(K_{p,i} + K_{d,i} j\omega + \frac{K_{i,i}}{j\omega}\right)\frac{1}{J_{\text{eff},i}(j\omega)^2 + B_i j\omega}\,e^{-j\omega T_d}, \qquad S_i(j\omega) = \frac{1}{1 + L_i(j\omega)} \tag{3.9}$$

Bảng 3.2 và Hình 3.1 trình bày đầy đủ các chỉ số dự trữ ổn định tần số và kết quả quét độ nhạy khi quán tính tải thay đổi trong khoảng $\Delta J \in [-30\%, +30\%]$.

*Bảng 3.2: Biên dự trữ ổn định Bode (GM, PM), chuẩn độ nhạy ‖S‖∞, băng thông và độ bền vững tải $\pm 30\%$ của 6 khớp DARE-LQI ($1\text{ kHz}$, trễ $1.2\text{ ms}$)*

| Khớp | $\text{GM}$ (dB) | $\text{PM}$ (độ) | $f_{\text{gc}}$ (Hz) | $‖S‖_{(\infty)}$ (dB) | $‖T‖_{(\infty)}$ (dB) | Băng thông $-3\text{ dB}$ (Hz) | $f_{\text{res,2mass}}$ (Hz) | $\max\rho_{\pm 30\%}$ | $\min\text{PM}_{\pm 30\%}$ (độ) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **J1** | $20.75$ | $59.94$ | $19.19$ | $1.22$ | $2.62$ | $29.32$ | $119.41$ | $0.97890$ | $55.63$ |
| **J2** | $21.91$ | $62.69$ | $16.79$ | $1.05$ | $2.38$ | $24.84$ | $41.31$ | $0.98193$ | $58.44$ |
| **J3** | $21.31$ | $62.16$ | $17.99$ | $1.13$ | $2.39$ | $26.87$ | $25.25$ | $0.98055$ | $58.07$ |
| **J4** | $19.58$ | $59.44$ | $22.04$ | $1.39$ | $2.47$ | $34.14$ | $88.79$ | $0.97487$ | $55.01$ |
| **J5** | $18.95$ | $57.60$ | $23.83$ | $1.52$ | $2.63$ | $37.78$ | $114.91$ | $0.97247$ | $53.09$ |
| **J6** | $27.31$ | $67.38$ | $8.89$ | $0.52$ | $1.78$ | $11.99$ | — | $0.97453$ | $65.43$ |
| **Chuẩn công nghiệp** | **$\ge 6\text{ dB}$** | **$\ge 45°$** | **$< 50\text{ Hz}$** | **$\le 6.0\text{ dB}$** | **$\le 3.5\text{ dB}$** | **Tách băng thông** | **Cần Notch J3** | **$< 1.0$** | **$\ge 45°$** |

![Hình 3.1: Đáp ứng tần số vòng hở Bode biên độ – pha, hàm độ nhạy |S(jω)| và kiểm chứng độ bền vững bán kính phổ ρ(A) dưới sai lệch tải ± 30% cho 6 khớp DARE-LQI (chu kỳ 1 ms, trễ 1.2 ms).](hinh_anh/fig04_phan_tich_bode_bien_on_dinh_lqr_6khop.png)

Nhận xét sâu sắc từ Hình 3.1 và Bảng 3.2:

- **Độ bền vững vượt chuẩn công nghiệp:** Cả 6 khớp đều vượt xa chuẩn bền vững ($\text{GM} \ge 18.95\text{ dB} \gg 6\text{ dB}$, $\text{PM} \ge 57.60° > 45°$, $‖S‖_{(\infty)} \le 1.52\text{ dB} \ll 6\text{ dB}$, tương đương $M_s \le 1.19$). Ngay cả khi quán tính tải thay đổi cực đoan $\pm 30\%$, bán kính phổ luôn giữ $\rho \le 0.9819 < 1$ và dự trữ pha không bao giờ tụt dưới $53.09°$.
- **Điểm sống còn về cộng hưởng cơ khí:** Đường đứt nét đứng ở Hình 3.1a–c chỉ ra rằng băng thông vòng kín của J3 ($26.87\text{ Hz}$) và J2 ($24.84\text{ Hz}$) bao trùm lên tần số cộng hưởng cục bộ Harmonic Drive J3 ($16.60\text{ Hz}$) và mode 1 toàn cánh tay ($7.92\text{ Hz}$). Nếu triển khai trực tiếp trên hệ cơ khí đàn hồi mà không có khâu giảm chấn đàn hồi hoặc **bộ lọc Biquad Notch** đặt tại $16.60\text{ Hz}$ (và/hoặc tạo dạng lệnh Input Shaping tại $7.92\text{ Hz}$), đỉnh cộng hưởng sẽ bị khuếch đại qua vòng phản hồi encoder. Đây chính là cơ sở kỹ thuật cho hạng mục lọc chống rung ở Chương 7.

## 3.5. Nguyên lý tách băng thông điều khiển phân cấp (Cascade Bandwidth Separation) với Driver HBS57

Một vấn đề cốt lõi khi tích hợp LQR/LQI vào phần cứng thực tế của đồ án là **kiến trúc hai tầng vòng kín phân cấp (*Cascade Control*)**:
- **Vòng trong (Inner Loop — bên trong DSP 32-bit của Driver HBS57):** Thực hiện điều khiển dòng điện tựa từ thông vector (FOC) và bám vị trí rotor với chu kỳ phản hồi **$50\text{ }\mu\text{s}$ ($f_{\text{inner}} = 20\text{ kHz}$)**, băng thông vòng dòng đạt khoảng $1.2\text{–}1.8\text{ kHz}$ và băng thông bám góc rotor vòng kín đạt khoảng $150\text{–}300\text{ Hz}$ (giúp dập hoàn toàn vùng cộng hưởng trung tần $80\text{–}200\text{ Hz}$ vốn gây mất bước ở động cơ bước vòng hở).
- **Vòng ngoài (Outer Loop — trên vi điều khiển STM32H723ZGT6):** Chạy bộ điều khiển LQR/LQI ở tần số lấy mẫu **$f_{\text{outer}} = 1\text{ kHz}$ ($T_s = 1.0\text{ ms}$)**, xuất lệnh tần số/số bước `STEP/DIR` qua `TIM8 + DMA1 BSRR` vào chân `PUL+/DIR+` của HBS57 và đọc phản hồi 6 encoder quadrature `TIM1..4, TIM23, TIM24` ($4000\text{ CPR}$).

Theo lý thuyết điều khiển phân cấp (Skogestad & Postlethwaite), để vòng ngoài không xung đột pha (*phase fighting / hunting*) với vòng kín nội bộ của HBS57, hệ phải tuân thủ **nguyên lý tách băng thông tối thiểu $5\times\text{–}10\times$**:

$$f_{\text{BW,traj}} \le 5\text{ Hz} \ll f_{\text{BW,LQR}} \in [12,\; 38]\text{ Hz} \ll f_{\text{BW,HBS57}} \approx 200\text{ Hz} \ll f_{\text{FOC,HBS57}} = 20\text{ kHz} \tag{3.10}$$

> [!WARNING] Nguyên tắc tách băng thông bắt buộc khi ghép STM32H723 + Driver HBS57
> Vòng LQR ngoài $1\text{ kHz}$ trên STM32H723 tuyệt đối không được nâng độ lợi $K_p, K_d$ đẩy băng thông vượt $50\text{ Hz}$ (tránh xung đột pha với vòng vị trí nội bộ $\sim 200\text{ Hz}$ của HBS57). Đồng thời, vì HBS57 nhận lệnh xung `PUL/DIR` thay vì lệnh mô-men $\tau$, đối tượng điều khiển nhìn từ STM32H723 là hệ bám vận tốc – vị trí có hằng số thời gian $T_{\text{drv}} \approx 3\text{–}8\text{ ms}$ nối tiếp hộp số đàn hồi $K_s$, đòi hỏi luật DARE-Velocity LQI khép kín ở Chương 7.

---

# CHƯƠNG 4: KIẾN TRÚC BỘ ĐIỀU KHIỂN 5 TẦNG DEEP LQR v6 VÀ QUY TRÌNH HUẤN LUYỆN ĐA GPU TRÊN MUJOCO v2

## 4.1. Tổng quan kiến trúc 5 tầng Deep LQR v6

Nhằm giải quyết đồng thời tính phi tuyến mạnh (Coriolis, ma sát Stribeck, xoắn phi tuyến Harmonic Drive, khe hở, sụt áp 45 VDC và nhiễu tiếp xúc giấy mực), bộ điều khiển **Deep LQR v6** (tệp chốt `stm32_deep_lqr_thuphap_6dof.h`, phiên kỷ lục `V6_S57_NVIDIAA1_463`) kết hợp mô hình động lực học giải tích (Tầng 1), mạng nơ-ron thặng dư có thông tin vật lý (Tầng 2), bộ quan sát nhiễu tải và bù đàn hồi/khe hở (Tầng 3), luật phản hồi LQI lập lịch hai vùng tốc độ kèm dự báo 2 bước (Tầng 4), và tầng chuyển đổi xung `STEP/DIR` không trôi xung (Tầng 5), trên nền tảng bộ quan sát trạng thái $\alpha$-$\beta$ lập lịch tốc độ (Tầng 0) và khóa an toàn phanh PB14 (Hình 4.1).

![Hình 4.1: Sơ đồ khối kiến trúc điều khiển 5 tầng Deep LQR v6 + DOB + Stribeck + Residual MLP 30 đầu vào trên vi điều khiển STM32H723ZGT6 (1 kHz) kèm vòng kín Encoder và khóa liên động an toàn phanh PB14.](hinh_anh/fig01_kien_truc_5_tang_deep_lqr_v6.png)

## 4.2. Đặc tả toán học chi tiết từng tầng điều khiển

### 4.2.1. Tầng 0: Bộ quan sát trạng thái $\alpha$-$\beta$ lập lịch theo vận tốc

Từ bộ đếm encoder quang 1000 PPR $\times 4$ cạnh quadrature ($4000\text{ CPR}$ trên mỗi vòng trục động cơ), góc khớp quy dẫn được đọc tại mỗi chu kỳ $T_s = 1\text{ ms}$:

$$q_{\text{meas},i}[k] = q_{\text{home},i} + \frac{2\pi}{4000\,N_i}\,c_{\text{enc},i}[k] \tag{4.1}$$

Để vừa lọc mượt nhiễu lượng tử hóa ($\pm 1\text{ LSB}$) và nhiễu EMI ($\pm 1.1\text{ LSB}$) khi viết chậm, vừa tránh trễ pha khi di chuyển nhanh, bộ quan sát dùng hệ số lập lịch theo vận tốc tham chiếu $s_i = \min(1,\; |\dot{q}_{\text{ref},i}| / (0.35\,\omega_{\max,i}))$ nội suy tuyến tính $(\alpha_i, \beta_i)$ giữa hai vùng thấp/cao, kết hợp dự báo gia tốc tham chiếu $\ddot{q}_{\text{ref},i}$:

$$\hat{q}_i^-[k] = \hat{q}_i[k-1] + \dot{\hat{q}}_i[k-1]T_s + \frac{1}{2}\ddot{q}_{\text{ref},i}T_s^2, \qquad \dot{\hat{q}}_i^-[k] = \dot{\hat{q}}_i[k-1] + \ddot{q}_{\text{ref},i}T_s \tag{4.2}$$

$$\hat{q}_i[k] = \hat{q}_i^-[k] + \alpha_i(s_i)(q_{\text{meas},i}[k] - \hat{q}_i^-[k]), \qquad \dot{\hat{q}}_i[k] = \dot{\hat{q}}_i^-[k] + \frac{\beta_i(s_i)}{T_s}(q_{\text{meas},i}[k] - \hat{q}_i^-[k]) \tag{4.3}$$

Ở bản **Không Encoder** (`stm32_deep_lqr_thuphap_6dof_khong_encoder.h`), Tầng 0 bị thay bằng tích lũy hở từ tổng xung đã phát: $\hat{q}_i = q_{\text{home},i} + (\text{cmd-steps-accum}_i + \text{step-residual}_i)/S_{\text{rad},i}$ và $\dot{\hat{q}}_i = f_{\text{cmd},i}/S_{\text{rad},i}$.

### 4.2.2. Tầng 1: Động lực học giải tích $M_6(q), G_6(q)$ và khóa trần quán tính phản hồi

Tầng 1 đánh giá $M_6(\hat{q})$ (24 hàm cơ sở), $G_6(\hat{q})$ và $G_6(q_{\text{ref}})$ (21 hàm cơ sở) theo (2.3). Điểm cải tiến quan trọng của V5/V6 là **khóa trần quán tính phản hồi** $M_{kp,\text{eff},i} = \min(M_{ii}(\hat{q}),\; M_{kp,\text{cap},i})$ với hệ số trần $3.8 J_{\text{rot},2}$ riêng cho khớp vai J2 (và $7.8 J_{\text{rot},i}$ cho 5 khớp còn lại). Biện pháp này giữ tần số cắt vòng phản hồi khớp vai J2 dưới $0.48\times$ tần số cộng hưởng hộp số SD64 ($\sim 37\text{ Hz}$), triệt tiêu hiện tượng bão hòa mô-men và sụt áp Back-EMF khi cánh tay vươn ngang tối đa.

### 4.2.3. Tầng 2: Mạng nơ-ron thặng dư có thông tin vật lý (Physics-Informed Residual MLP 30-In)

Mạng học phần dư động lực học phi tuyến mà Tầng 1 chưa biểu diễn hết — chủ yếu là lực Coriolis/ly tâm $C(q,\dot{q})\dot{q}$ và sai số xấp xỉ bậc cao của $M, G$:

$$\Delta\tau_{\text{RNE}}(q,\dot{q},\ddot{q}) = \tau_{\text{RNE}}(q,\dot{q},\ddot{q}) - (M_{\text{fit}}(q)\ddot{q} + G_{\text{fit}}(q)) \tag{4.4}$$

Véc-tơ đặc trưng đầu vào 30 chiều được thiết kế dựa trên cấu trúc vật lý Coriolis bậc hai:

$$x_{30} = [\cos\hat{q},\;\; \sin\hat{q},\;\; \bar{\omega},\;\; \bar{\alpha},\;\; \bar{\omega} ⊙ |\bar{\omega}|]^T \in \mathbb{R}^{30}, \qquad \bar{\omega}_i = \frac{\dot{q}_{\text{ref},i}}{\omega_{\max,i}},\;\; \bar{\alpha}_i = \frac{\ddot{q}_{\text{ref},i}}{\alpha_{\max,i}} \tag{4.5}$$

Kiến trúc mạng $30 \to 96 \to 96 \to 6$ dùng hàm kích hoạt trơn **SiLU** $\sigma_{\text{SiLU}}(z) = z / (1 + e^{-z})$ ở 2 lớp ẩn và đầu ra bị chặn cứng bởi $\tanh$ nhân biên độ giới hạn $C_{\text{cap}} = [2.046,\; 3.764,\; 1.401,\; 0.350,\; 0.847,\; 0.020]^T\text{ N·m}$ để đảm bảo tính bị chặn đầu vào – đầu ra (BIBO):

$$\tau_{\text{nn}} = C_{\text{cap}} ⊙ \tanh\left(W_3\,\sigma_{\text{SiLU}}\left(W_2\,\sigma_{\text{SiLU}}(W_1 x_{30} + b_1) + b_2\right) + b_3\right) \tag{4.6}$$

Tổng số tham số mạng đúng bằng $30\times 96 + 96 + 96\times 96 + 96 + 96\times 6 + 6 =$ **12,870** số thực đơn `float32` (**$50.27\text{ KB}$**), nạp toàn bộ trong $128\text{ KB}$ bộ nhớ DTCM tốc độ 0 wait-state của STM32H723ZGT6.

### 4.2.4. Tầng 3: Bộ quan sát nhiễu tải (DOB), lọc võng chậm và bù xoắn/khe hở dẫn trước

Tầng 3 ước lượng tổng mô-men nhiễu ngoại lực, sai lệch tải và ma sát dư bằng bộ quan sát nhiễu rời rạc bậc nhất (bị chặn $\pm 0.32\,\tau_{\text{lim},i}$), đồng thời lọc thành phần tần số thấp $\hat{d}_{\text{sag},i}$ để bù độ võng tĩnh của hộp số đàn hồi:

$$\hat{d}_i[k] = \operatorname{clip}\left(\hat{d}_i[k-1] + \gamma_{\text{dob},i}(\tau_{\text{prev},i} - \tau_{\text{mod},i} - \hat{d}_i[k-1]),\;\; \pm 0.32\,\tau_{\text{lim},i}\right) \tag{4.7}$$

$$\hat{d}_{\text{sag},i}[k] = \hat{d}_{\text{sag},i}[k-1] + 0.012\,(\hat{d}_i[k] - \hat{d}_{\text{sag},i}[k-1]) \tag{4.8}$$

Từ mô-men khâu tải tham chiếu $\tau_{\text{link,ref},i} = (M_6\ddot{q}_{\text{ref}})_i - J_{\text{rot},i}\ddot{q}_{\text{ref},i} + G_{6,\text{ref},i} + \tau_{\text{nn},i} + 0.45\hat{d}_{\text{sag},i}$, bộ điều khiển tính góc **bù xoắn đàn hồi dẫn trước** $q_{\text{tors},i}$ (giải phương trình phi tuyến bậc ba cho Harmonic Drive J3 bằng 3 vòng lặp điểm bất động) và góc **bù khe hở trơn** $q_{\text{bl},i}$ để cộng trực tiếp vào góc đặt phía động cơ (5 khớp có hộp số $i=1..5$):

$$q_{\text{tors},i} = k_{\text{tors},i}(\Delta\phi_i(\tau_{\text{link,ref},i}) - \Delta\phi_i(G_{\text{home},i})), \qquad q_{\text{bl},i} = k_{\text{bl},i}\,\delta_{\text{bl},i}\,\tanh(40\,\dot{q}_{\text{ref},i}) \tag{4.9}$$

### 4.2.5. Tầng 4: LQI lập lịch hai vùng tốc độ, dự báo 2 bước và bù ma sát Stribeck

Với sai số đã bù đàn hồi $e_{p,i} = (q_{\text{ref},i} + q_{\text{tors},i} + q_{\text{bl},i}) - \hat{q}_i$, sai số vận tốc lọc thông thấp bậc nhất $\tilde{e}_{v,i}$, và trạng thái tích phân bị kẹp động $z_{\text{int},i}$ kèm chống bão hòa có điều kiện (*Conditional Integration Anti-Windup*), luật điều khiển mô-men đầy đủ của Tầng 4 có dạng:

$$v_{\text{prev},i} = k_{p1,i}\frac{\frac{q_{\text{ref}}[k+1]-q_{\text{ref}}[k]}{T_s} - \dot{q}_{\text{ref}}[k]}{T_s} + k_{p2,i}\frac{q_{\text{ref}}[k+2]-2q_{\text{ref}}[k+1]+q_{\text{ref}}[k]}{T_s^2} \tag{4.10}$$

$$\tau_{\text{raw},i} = \sum_{j=1}^{6} M_{ij}(k_{a,j}\ddot{q}_{\text{ref},j} + v_{\text{prev},j}) + M_{kp,\text{eff},i}(K_p(s_i)e_{p,i} + K_i(s_i)z_{\text{int},i}) + M_{kd,\text{eff},i}K_d(s_i)\tilde{e}_{v,i} + G_i(\hat{q}) + B_i\dot{q}_{\text{ref},i} + \hat{F}_{\text{Strib},i} + \tau_{\text{nn},i} + \hat{d}_i \tag{4.11}$$

Sau đó $\tau_{\text{raw},i}$ được kẹp bởi trần mô-men phụ thuộc sức điện động ngược 45 VDC ($\tau_{\text{cmd},i} = \operatorname{clip}(\tau_{\text{raw},i},\; \pm \tau_{\text{lim},i}\beta_{\text{emf},i})$).

### 4.2.6. Tầng 5: Chuyển đổi sang tần số xung `STEP/DIR` và tích lũy bước dư 0 trôi xung

Để phát xung `PUL/DIR` vào 6 driver HBS57 qua `TIM8 + DMA1 BSRR`, Tầng 5 chuyển sai số sang vận tốc hiệu chỉnh `w_trim`:

$$\omega_{\text{trim},i} = \operatorname{clip}\left(0.085\sqrt{K_{p,i}(s_i)}\,e_{p,i} + 0.15\,\tilde{e}_{v,i} + 0.25\,z_{\text{int},i} + \frac{\hat{d}_i}{\max(45 M_{kd,\text{eff},i}, 0.12)},\;\; \pm 0.35\,\omega_{\max,i}\right) \tag{4.12}$$

Tần số xung đích $f_{\text{target},i} = (\dot{q}_{\text{ref},i} + \omega_{\text{trim},i}) S_{\text{rad},i}$ được giới hạn tốc độ biến thiên gia tốc (`max_du_hz`) và trần tần số ($50\text{ kHz}$ chế độ chuẩn hoặc $200\text{ kHz}$ chế độ DMA PVT), sau đó làm tròn sang số bước nguyên `emit_s` kèm tích lũy phần dư `step_residual` để đảm bảo **0 trôi xung tích lũy**.

## 4.3. Quy trình mô phỏng MuJoCo v2 và huấn luyện lai đa máy Swarm trên Google Colab

Hệ thống huấn luyện trong `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb` sử dụng kiến trúc lai **CPU C11/OpenMP + GPU 8 CUDA Streams + Đa phiên Google Colab đồng bộ qua Google Drive**:

- **Lớp kiểm định vàng (Gold Evaluator — C11 + OpenMP liên kết trực tiếp `libmujoco.so`):** Chạy 100% thời lượng thực của **75 kịch bản** (0 cắt ngắn $7.2\text{ s}$, 0 reset giữa chừng), tích phân 4 bước con $0.25\text{ ms}$ cho hệ 2 khối lượng ở mỗi chu kỳ $1\text{ ms}$, đầy đủ tương tác lông bút Hunt–Crossley, cáp xích Bouc–Wen $10.36\text{ Hz}$, nhiễu EMI encoder $\pm 1.1\text{ LSB}$, sụt áp 45 VDC, và kịch bản tải nặng BOM $19.072\text{ kg}$ + cuộn dây nóng $85°\text{C}$ (suy giảm mô-men $9\%$).
- **Tối ưu 102 siêu tham số bộ điều khiển (Genome $6\times 17$):** Kết hợp phương pháp tiến hóa **Cross-Entropy Method (CEM)** và **Differential Evolution (DE)** chạy song song trên **8 CUDA Streams** (hàng chục nghìn cá thể robot mô phỏng đồng thời trên các đoạn $1000\text{ ms}$ có ngẫu nhiên hóa miền *Domain Randomization*: tải $\pm 20\%$, ma sát $\pm 28\%$, độ cứng hộp số $\pm 16\%$, nhiệt độ suy giảm $0\text{–}9\%$). Mọi cá thể đều bị ràng buộc cứng theo **tiêu chuẩn ổn định Routh** ($K_i \le 0.38\,r_{\text{Routh}}\,K_p K_d$) và trần Nyquist.
- **Huấn luyện đồng thời Residual MLP 30-In:** Song song với tìm kiếm tiến hóa, kho dữ liệu RNE lưu thường trú trên VRAM (tối đa $45\%$ VRAM GPU) thu thập mẫu từ không gian khớp ngẫu nhiên, quỹ đạo thư pháp và **tập mẫu khó (*Hard-State Mining*)** tại các điểm có sai số $> 0.045\text{ mm}$, huấn luyện bằng **AdamW + OneCycleLR** với **BF16 Tensor Core**.
- **Hợp tác đa GPU Swarm (8 phiên song song — A100, L4, Tesla T4):** Các máy định kỳ đồng bộ cá thể tốt nhất vào kho chung `01_HOC_CHUNG_V6/`, lai ghép (*crossover*) và chọn lọc đơn điệu theo hàm mục tiêu **Global Score V5**:

$$J_{\text{V5}} = \frac{1}{75}\sum_{k=1}^{75}\left(\text{RMSE}_k + 0.30\,\text{Hold}_k + 0.22\,\text{Max}_k + 0.85\,\text{Ripple}_k\right) + 0.18\,\max_{k \in C_{64}}\text{Max}_k + 25.0\,\max(0,\;\text{Drop}_{\text{Cat1}} - 0.025) \tag{4.13}$$

Tổng khối lượng điện toán tích lũy đến phiên chốt V6 (`V6_S57_NVIDIAA1_463`, Vòng 73, 388.2 phút) đạt **$16{,}076{,}649.7\text{ triệu}$ bước mô phỏng $1\text{ ms}$** ($\approx 16.08\text{ nghìn tỷ}$ bước) và **$266{,}400{,}000$ mẫu động lực học ngược RNE**.

## 4.4. Bộ siêu tham số Deep LQR v6 chốt trên 6 khớp

*Bảng 4.1: Bộ siêu tham số 5 tầng Deep LQR v6 chốt trên 6 khớp (trích trực tiếp từ `bang_ket_qua_deep_lqr_tat_ca_chu_so_dau_stm32.xlsx` và `stm32_deep_lqr_thuphap_6dof.h`)*

| Khớp | $K_{p,\text{low}}$ / $K_{p,\text{high}}$ | $K_{d,\text{low}}$ / $K_{d,\text{high}}$ | $K_{i,\text{low}}$ / $K_{i,\text{high}}$ | $f_{c,\text{LPF}}$ (Hz) | $K_{a,\text{FF}}$ | $\gamma_{\text{DOB}}$ | $K_{\text{prev},1/2}$ | $k_{\text{tors}}$ / $k_{\text{bl}}$ | $C_{\text{cap}}$ (N·m) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **J1** | $647.95 / 1260.00$ | $104.68 / 105.00$ | $1002.0 / 1351.7$ | $228.24$ | $0.804$ | $0.0650$ | $0.195 / 0.107$ | $0.536 / 0.872$ | $2.046$ |
| **J2** | $2278.72 / 1652.02$ | $76.03 / 76.67$ | $14087.7 / 6958.5$ | $247.94$ | $1.082$ | $0.0468$ | $0.211 / 0.178$ | $1.120 / 0.389$ | $3.764$ |
| **J3** | $4391.51 / 2560.67$ | $101.02 / 85.69$ | $8333.6 / 19050.8$ | $233.61$ | $1.005$ | $0.0262$ | $0.340 / 0.152$ | $0.901 / 0.789$ | $1.401$ |
| **J4** | $4368.94 / 3775.09$ | $92.16 / 105.01$ | $6392.1 / 11465.4$ | $196.64$ | $0.839$ | $0.0468$ | $0.332 / 0.074$ | $0.913 / 0.666$ | $0.350$ |
| **J5** | $4294.10 / 2816.24$ | $100.11 / 112.00$ | $17275.1 / 14948.9$ | $213.59$ | $1.094$ | $0.0429$ | $0.435 / 0.163$ | $0.953 / 0.917$ | $0.847$ |
| **J6** | $3306.53 / 2663.33$ | $69.59 / 66.42$ | $11107.7 / 8320.7$ | $167.56$ | $0.800$ | $0.0323$ | $0.291 / 0.126$ | $0.000 / 0.000$ | $0.020$ |

---

# CHƯƠNG 5: KẾT QUẢ KIỂM CHỨNG 75 BÀI VIẾT THƯ PHÁP, MÔ PHỎNG TẢI – NHIỄU VÀ PHÂN TÍCH TÀI NGUYÊN STM32H723

## 5.1. Tiến hóa hiệu năng huấn luyện: PD cố định $\to$ Deep LQR V4 $\to$ V5 $\to$ V6

Bảng 5.1 và Hình 5.1 tổng hợp quá trình tiến hóa đơn điệu của toàn bộ các chỉ tiêu định lượng từ bộ điều khiển đối chứng PD cố định qua các cột mốc lịch sử V4 (`BAN_V4_LICH_SU_0418mm`), V5 (`BAN_V5_CHOT_10_12`) đến phiên bản chốt V6 (`03_KET_QUA_CHOT_V6`).

*Bảng 5.1: So sánh tiến hóa hiệu năng giữa PD cố định và các thế hệ Deep LQR V4, V5, V6 trên đủ 75 kịch bản MuJoCo v2*

| Chỉ số kiểm định (75 kịch bản Full) | PD cố định (ko bù G) | Deep LQR V4 (09/12) | Deep LQR V5 (10/12) | Deep LQR V6 Chốt | Cải thiện V6 vs V4 / vs PD |
|---|---:|---:|---:|---:|---|
| Khối lượng tính toán tích lũy | — | $75.5\text{ tỷ}$ bước ($8.4\text{M}$ RNE) | $2{,}132.8\text{ tỷ}$ bước ($121.6\text{M}$ RNE) | **$16{,}076.6\text{ tỷ}$ bước ($266.4\text{M}$ RNE)** | $213\times$ bước mô phỏng |
| **RMSE đầu bút TB 75 bài (mm)** | $43.7602$ | $0.4183$ | $0.3913$ | **$0.3859$** | **$-7.7\%$ vs V4 / $113.4\times$ vs PD** |
| RMSE trung vị / P95 (mm) | $38.75$ / — | $0.2799 / 1.4048$ | $0.2905 / 1.2705$ | **$0.2828 / 1.2162$** | P95 giảm **$-13.4\%$** |
| RMSE tối đa trong 75 bài (mm) | $109.31$ | $3.5704$ | $2.7461$ | **$1.8758$** | **Giảm gần $2\times$ bài khó nhất!** |
| **RMSE TB 64 bài thư pháp (mm)** | $37.76$ | $0.2729$ | $0.2696$ | **$0.2777$** | Ổn định $< 0.28\text{ mm}$ |
| Sai số đỉnh trung bình Max (mm) | — | $1.6906$ | $1.5829$ | **$1.4874$** | **$-12.0\%$** |
| Giữ tĩnh 0 phanh (mm) | — | $1.3818$ | $1.3800$ | **$1.3170$** | **$-4.7\%$** |
| Độ gợn nét Ripple (mm) | — | $0.1819$ | $0.1661$ | **$0.1689$** | **$-7.1\%$** |
| Đỉnh mô-men hộp số J3 (N·m) | — | $28.26$ | $21.83$ | **$22.00$** ($< T_N = 24\text{ N·m}$) | **$-22.2\%$** (an toàn $L_{10}$!) |
| Sụt đầu bút Stop Cat 1 PB14 (mm) | — | $0.0000$ | $0.0000$ | **$0.0000$** | Đạt tuyệt đối |
| **Global Score V5** (thấp = tốt) | — | $1.75410$ | $1.62448$ | **$1.58725$** | **$-9.5\%$** |

![Hình 5.1: Tiến hóa độ chính xác bám RMSE, sai số đỉnh Max, giữ tĩnh 0 phanh, Global Score V5 và đỉnh mô-men hộp số J3 từ PD cố định sang Deep LQR V4, V5 và V6.](hinh_anh/fig02_tien_hoa_huan_luyen_v4_v5_v6.png)

Điểm đáng ghi nhận nổi bật từ Bảng 5.1 là từ V4 sang V6, sự cải thiện lớn nhất không nằm ở việc "học vẹt" thêm vài micromet trên các chữ dễ, mà ở **khả năng khái quát hóa trên các kịch bản khắc nghiệt nhất**: RMSE của bài khó nhất giảm mạnh gần một nửa (từ $3.5704\text{ mm}$ xuống $1.8758\text{ mm}$), P95 giảm từ $1.4048\text{ mm}$ xuống $1.2162\text{ mm}$, và đỉnh mô-men trên hộp số Harmonic Drive J3 giảm từ $28.26\text{ N·m}$ xuống **$22.00\text{ N·m}$** — rơi vào vùng tải định mức dài hạn $L_{10}$ ($T_N = 24\text{ N·m}$) của `CSF-17-100-2UH`.

## 5.2. Phân tích chi tiết toàn bộ 75 kịch bản chữ cái, chữ số, dấu thanh và biên giới DH

Toàn bộ 75 kịch bản kiểm định trong `bang_ket_qua_deep_lqr_tat_ca_chu_so_dau_stm32.xlsx` được chia thành 6 nhóm chức năng bao phủ trọn vẹn dải làm việc của robot viết thư pháp (Bảng 5.2 và Hình 5.2).

*Bảng 5.2: Thống kê chi tiết kết quả kiểm định Deep LQR v6 theo 6 nhóm kịch bản thực tế (n = 75 bài)*

| Nhóm kịch bản | Số bài | RMSE TB (mm) | Trung vị (mm) | Min – Max RMSE (mm) | Max Error TB (mm) | Ripple TB (mm) | PD cố định TB (mm) | Hệ số giảm vs PD |
|---|---:|---:|---:|---|---:|---:|---:|---:|
| **Nhóm 1:** Viết liền mạch 1–2–3–4 chữ Full & 4 câu ngẫu nhiên | 18 | $0.3231$ | $0.3287$ | $0.2357\text{ – }0.4573$ | $1.3268$ | $0.1780$ | $39.328$ | $121.7\times$ |
| **Nhóm 2:** Đủ 29 chữ Hoa (Đồ Già) & 29 chữ Thường (Đồ Trẻ) | 10 | $0.3261$ | $0.3224$ | $0.2760\text{ – }0.3845$ | $1.2878$ | $0.1817$ | $38.965$ | $119.5\times$ |
| **Nhóm 3:** 10 chữ số, 5 dấu thanh, 12 dấu câu, Font TTF & 6 bút pháp | 14 | $0.2871$ | $0.2785$ | $0.1651\text{ – }0.4317$ | $1.1407$ | $0.1670$ | $38.046$ | $132.5\times$ |
| **Nhóm 4:** Kho Repo thật (`29_chu.json`, Excel $Z=0$ & $Z=-3..0$) | 15 | **$0.2040$** | $0.1947$ | $0.1654\text{ – }0.2565$ | **$0.6210$** | **$0.1014$** | $34.837$ | **$170.8\times$** |
| **Nhóm 5:** Bò vi mô $2.5\text{–}9\text{ mm/s}$ $\to$ Cao tốc $320\text{ mm/s}$ + Xoay 3D | 7 | **$0.2307$** | $0.2395$ | $0.1753\text{ – }0.2988$ | $0.8115$ | $0.1201$ | $37.823$ | $163.9\times$ |
| **Nhóm 6:** Full biên DH, xuyên kỳ dị cổ tay, tải $19.1\text{ kg}+85°\text{C}$, PB14 | 11 | $1.0160$ | $0.8740$ | $0.2018\text{ – }1.8758$ | $3.9846$ | $0.2602$ | $78.591$ | $77.4\times$ |
| **Tổng hợp 64 bài thư pháp (Nhóm 1–5)** | **64** | **$0.2777$** | **$0.2760$** | **$0.1651\text{ – }0.4573$** | **$1.0582$** | **$0.1530$** | **$37.759$** | **$136.0\times$** |
| **TỔNG HỢP TOÀN BỘ 75 KỊCH BẢN** | **75** | **$0.3859$** | **$0.2828$** | **$0.1651\text{ – }1.8758$** | **$1.4874$** | **$0.1689$** | **$43.760$** | **$113.4\times$** |

![Hình 5.2: Phân bố sai số bám RMSE của toàn bộ 75 kịch bản theo 6 nhóm thực nghiệm và biểu đồ đối chiếu 7 bài xuất sắc nhất với 8 bài khắc nghiệt nhất (Deep LQR v6).](hinh_anh/fig03_phan_bo_rmse_75_bai_chu_so_dau.png)

*Bảng 5.3: Trích xuất kết quả tiêu biểu trên các kịch bản thư pháp, chống stick-slip và stress khắc nghiệt nhất (nguồn V6 Excel)*

| STT | Kịch bản tiêu biểu | Vận tốc (mm/s) | $T_{\text{Full}}$ (s) | Deep LQR V6 RMSE (mm) | Max Error (mm) | Ripple (mm) | PD RMSE (mm) | Peak J3 (N·m) |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| #30 | Dấu thanh `[nặng]` (Mực Nùng) — *tốt nhất* | $35.8$ | $5.42$ | **$0.1651$** | $0.3374$ | $0.1146$ | $37.05$ | $20.51$ |
| #50 | Excel `[Z=0mm] b` (kho dữ liệu thật) | $60.0$ | $9.84$ | **$0.1654$** | $0.4618$ | $0.1020$ | $33.40$ | $21.24$ |
| #54 | Bò vi mô chống Stick-Slip ($2.5\text{ mm/s}$) | $2.5$ | $14.02$ | **$0.1753$** | $0.4379$ | $0.1222$ | $34.50$ | $19.68$ |
| #67 | Kiểm định Phanh từ PB14 Stop Cat 1 | $140.2$ | $3.42$ | **$0.2018$** | $0.4830$ | $0.0745$ | $51.67$ | $16.63$ |
| #72 | Câu ngẫu nhiên #1 `'Quang Phượng Tạo Nghiêm'` | $65.0$ | $174.88$ | **$0.2357$** | $1.4018$ | $0.1336$ | $42.57$ | $18.86$ |
| #12 | 4 Chữ Full `'An Khang Thịnh Vượng'` (câu đối) | $55.2$ | $123.88$ | **$0.2383$** | $0.9377$ | $0.1255$ | $37.16$ | $21.68$ |
| #13 | 4 Chữ Full `'Tâm Bình Thế Giới'` (Tải $19.1\text{ kg}$) | $65.0$ | $137.98$ | **$0.2828$** | $1.4274$ | $0.1605$ | $43.73$ | $18.89$ |
| #60 | Đường cong 3D + Xoay Tool cao tốc $320\text{ mm/s}$ | $320.0$ | $5.98$ | **$0.2988$** | $1.1237$ | $0.1279$ | $41.81$ | $18.92$ |
| #25 | 10 Chữ số `[0 1 2 3 4 5 6 7 8 9]` | $65.0$ | $40.44$ | **$0.3593$** | $1.6404$ | $0.1831$ | $37.63$ | $20.32$ |
| #6 | 2 Chữ Full `'Đà Nẵng'` (trắc phong) | $65.0$ | $43.80$ | **$0.4573$** | $1.7966$ | $0.2559$ | $40.47$ | $20.19$ |
| #63 | Xuyên vùng kỳ dị cổ tay ($q_5: -35° \to 0°$) | $181.5$ | $7.22$ | $0.8740$ | $3.7164$ | $0.2157$ | $55.59$ | $19.47$ |
| #65 | Stress Tải nặng BOM $19.072\text{ kg} + 85°\text{C}$ | $222.8$ | $9.67$ | $1.7363$ | $6.3445$ | $0.4081$ | $104.03$ | $20.39$ |
| #70 | Spline toàn vùng DH #3 (Tốc độ $1.30\times$) — *khó nhất* | $214.5$ | $16.19$ | $1.8758$ | $7.3561$ | $0.4556$ | $109.31$ | $20.74$ |

Phân tích thống kê ở Hình 5.2 làm rõ một nhận định rất quan trọng: trên **100% các bài viết thư pháp thực tế (64/64 bài thuộc Nhóm 1–5, bao gồm cả 4 câu ngẫu nhiên chưa từng thấy để chống học vẹt)**, Deep LQR v6 đều đạt **$\text{RMSE} \le 0.4573\text{ mm}$** (trung bình **$0.2777\text{ mm}$**, riêng kho chữ Excel thật của đồ án đạt **$0.2040\text{ mm}$**). Nguyên nhân duy nhất kéo trung bình tổng 75 bài lên $0.3859\text{ mm}$ là 11 bài stress phá hủy ở Nhóm 6 (quét hết biên cơ khí $\pm 168°$, xuyên điểm kỳ dị cổ tay $q_5 = 0°$ và chạy quá tải tốc độ $1.3\times\text{–}1.6\times$ với cuộn dây $85°\text{C}$).

## 5.3. Mô phỏng xác thực độc lập hệ 2 khối lượng dưới biến thiên tải $\pm 25\%$ và xung nhiễu ngoại lực

Để đánh giá công bằng hơn phép so sánh một chiều với "PD thuần không bù trọng lực" trong Colab V6, script `phan_tich_lqr_datn.py` đã xây dựng bộ mô phỏng độc lập hệ 2 khối lượng 6-DOF có đầy đủ độ cứng phi tuyến J3, khe hở, ma sát Stribeck và quán tính chéo $M_{23}$, so sánh đồng thời **4 bộ điều khiển** trên cùng quỹ đạo cong 6 trục dưới 4 điều kiện tải – nhiễu (Bảng 5.4 và Hình 5.3).

*Bảng 5.4: Kết quả mô phỏng độc lập hệ 2 khối lượng so sánh 4 bộ điều khiển dưới biến thiên tải $\pm 25\%$ & xung nhiễu ngoại lực `[3.5, 11, 9, 2, 1.4, 0.12] N·m`*

| Kịch bản mô phỏng (Hệ 2 khối lượng) | PD thuần (ko bù G) RMSE (mm) | PD + Bù trọng lực $G(q)$ RMSE (mm) | LQI tuyến tính (DARE + CTC) RMSE (mm) | Deep LQR V6 (5 tầng + DOB) RMSE (mm) | Peak $\tau_{J2}/\tau_{J3}$ Deep LQR V6 (N·m) |
|---|---:|---:|---:|---:|---:|
| **Tải danh định ($100\%$)** | $50.039$ | $4.320$ | $0.441$ | **$0.336$** | $30.6\;/\;41.5$ |
| **Giảm tải ($-25\%$)** | $37.623$ | $5.976$ | $0.498$ | **$0.320$** | $34.3\;/\;38.0$ |
| **Tăng tải ($+25\%$)** | $62.688$ | $7.016$ | $0.548$ | **$0.419$** | $26.9\;/\;45.2$ |
| **Tăng tải $+25\%$ + Xung nhiễu $1.2\text{–}1.7\text{ s}$** | $70.609$ | $11.418$ | $0.917$ (*nhiễu: $1.777$*) | **$0.872$** (*nhiễu: $1.542$*) | $41.7\;/\;45.1$ |

![Hình 5.3: Đáp ứng sai số TCP 3D và mô-men khớp J2/J3 của 4 bộ điều khiển trên mô hình phi tuyến 2 khối lượng dưới biến thiên tải ± 25%, ma sát Stribeck/Backlash và xung nhiễu ngoại lực.](hinh_anh/fig05_mo_phong_dap_ung_tai_trong_va_nhieu.png)

Kết quả xác thực độc lập này khẳng định rõ ba kết luận khoa học:

- **Vai trò của bù trọng lực $G(q)$:** Chỉ riêng việc bù trọng lực đã giảm sai số PD từ $50.0\text{–}70.6\text{ mm}$ xuống $4.3\text{–}11.4\text{ mm}$ ($6\times\text{–}11\times$).
- **Bước nhảy từ `PD + G` sang `LQI tuyến tính (DARE + CTC)`:** Giảm tiếp sai số xuống **$0.44\text{–}0.92\text{ mm}$** (giảm **$10\times\text{–}13\times$** nhờ triệt sai số tĩnh bằng khâu tích phân và bù quán tính $M(q)\ddot{q}$).
- **Lợi thế định lượng thực chất của Deep LQR v6:** Tiếp tục giảm thêm **$24\%\text{–}36\%$** sai số bám ở trạng thái làm việc bình thường ($0.336\text{ mm}$ vs $0.441\text{ mm}$ danh định; $0.320\text{ mm}$ vs $0.498\text{ mm}$ khi tải $-25\%$) và giảm **$13.2\%$** sai số trong vùng chịu xung nhiễu ngoại lực ($1.542\text{ mm}$ vs $1.777\text{ mm}$) nhờ bộ quan sát DOB + bù xoắn dẫn trước $q_{\text{tors}}$ + bù khe hở $q_{\text{bl}}$ + Residual MLP, trong khi mô-men đỉnh J3 ($45.1\text{ N·m}$) vẫn nằm an toàn dưới giới hạn đỉnh lặp $T_R = 54.0\text{ N·m}$ của hộp số `CSF-17-100-2UH`.

## 5.4. Chi phí tính toán FLOPs, bộ nhớ DTCM và thời gian thực thi WCET trên STM32H723ZGT6

Bảng 5.5 phân rã chính xác khối lượng phép tính dấu phẩy động đơn (`float32`), số chu kỳ xung nhịp ước tính trên lõi ARM Cortex-M7 @ $550\text{ MHz}$ (khi mã đặt trong ITCM 64 KB và trọng số đặt trong DTCM 128 KB, 0 wait-state) và dung lượng bộ nhớ của từng tầng trong `STM32_DeepLQR_Step1kHz_Preview`.

*Bảng 5.5: Phân rã FLOPs, chu kỳ CPU, thời gian WCET (Cortex-M7 @ 550 MHz) và bộ nhớ DTCM của Deep LQR v6*

| Tầng thuật toán | Phép toán cốt lõi (1 chu kỳ $1\text{ ms}$) | Số FLOPs | Hàm siêu việt (`sin/cos/exp/tanh/sqrt`) | Chu kỳ ước tính (libm `-O2`) | WCET ($\mu\text{s}$) | Tỷ trọng WCET |
|---|---|---:|---|---:|---:|---:|
| **Tầng 0** | Quan sát $\alpha$-$\beta$ & tạo $x_{30}$ | $108$ | $6\cos, 6\sin$ | $666$ | $1.21$ | $2.2\%$ |
| **Tầng 1** | $M_6$ (24-basis) & $G_6, G_{6,\text{ref}}$ (21-basis) | $1{,}572$ | $28\sin/\cos$ | $2{,}248$ | $4.09$ | $7.4\%$ |
| **Tầng 2** | **Residual MLP $30\to 96\to 96\to 6$ ($12{,}672$ MACs)** | **$25{,}932$** | **$192\,\text{expf},\; 6\,\text{tanhf}$** | **$24{,}424$** | **$44.41$** | **$79.9\%$** |
| **Tầng 3** | DOB + Xoắn phi tuyến J3 (3 iter) + Khe hở | $380$ | $6\,\text{expf},\; 11\,\text{tanhf}$ | $1{,}445$ | $2.63$ | $4.7\%$ |
| **Tầng 4** | LQI 2 vùng + Preview 2 bước + Stribeck + EMF | $264$ | $6\,\text{expf},\; 6\,\text{tanhf},\; 6\,\text{sqrtf}$ | $1{,}080$ | $1.96$ | $3.5\%$ |
| **Tầng 5** | `w_trim` + Giới hạn gia tốc + Tích lũy bước | $120$ | $6\,\text{sqrtf}$ | $264$ | $0.48$ | $0.9\%$ |
| *Overhead* | Gọi hàm, lưu/khôi phục ngữ cảnh ngắt TIM6 | — | — | $450$ | $0.82$ | $1.5\%$ |
| **TỔNG CỘNG** | **Full 5 tầng Có Encoder (libm chuẩn `-O2`)** | **$28{,}376$** | **$40\text{ trig}, 204\text{ exp}, 23\text{ tanh}, 12\text{ sqrt}$** | **$30{,}577$** | **$55.59\text{ }\mu\text{s}$** | **$5.56\%$ CPU @ 1 kHz** |
| *Tối ưu hóa* | Dùng `fast-exp` đa thức / CORDIC phần cứng STM32H723 | $28{,}376$ | Xấp xỉ nhanh 12–15 cyc | $\approx 22{,}974$ | **$41.77\text{ }\mu\text{s}$** | **$4.18\%$ CPU** |
| *Thực đo/ước tính* | Bản `lqr_ko_ecoder` (bỏ DOB & Observer) | $\sim 27{,}800$ | Giảm $12\text{ trig}, 12\text{ exp/tanh}$ | $\sim 15{,}675$ | **$\approx 28.5\text{ }\mu\text{s}$** | **$2.85\%$ CPU** |
| *Tham chiếu `v186`* | DARE tuyến tính + Biquad Notch + DOB (không MLP) | $\sim 1{,}400$ | $0$ (dùng `Q16.16`/F32) | $4{,}538$ | **$8.25\text{ }\mu\text{s}$** | **$0.82\%$ CPU** |

Về bộ nhớ, tổng dung lượng chiếm dụng trong **128 KB DTCM** là **$53.64\text{ KB}$ ($41.91\%$)** — gồm $50.27\text{ KB}$ cho $12{,}870$ trọng số MLP, $2.46\text{ KB}$ cho $M_{21}/G$, và $0.91\text{ KB}$ cho bảng siêu tham số & trạng thái — để dư trên $74\text{ KB}$ DTCM cho ngăn xếp và bộ đệm vòng DMA. Như vậy, **Tầng 2 (MLP) chiếm gần $80\%$ tổng thời gian thực thi và $93.7\%$ dung lượng DTCM**, nhưng toàn bộ vòng điều khiển vẫn chỉ tiêu thụ $2.85\%\text{–}5.56\%$ tải CPU ở $1\text{ kHz}$ (còn $>94\%$ biên dự phòng CPU).

> [!SUCCESS] Khả thi thời gian thực STM32H723ZGT6 và Đạt chuẩn viết thư pháp
> Deep LQR v6 đạt RMSE trung bình **$0.2777\text{ mm}$** trên 64/64 bài viết thư pháp thực tế (100% đạt $< 0.50\text{ mm}$), giữ đỉnh tải Harmonic Drive J3 dưới mức danh định dài hạn ($22.00 < 24.0\text{ N·m}$), và chỉ tiêu thụ $41.91\%$ DTCM cùng $4.18\%\text{–}5.56\%$ tải CPU @ 1 kHz trên lõi ARM Cortex-M7 @ 550 MHz.

## 5.5. Đối chiếu học thuật với 4 bộ nghiên cứu chuẩn tham khảo (`LQR/1..4`)

*Bảng 5.6: Đối chiếu kiến trúc Deep LQR v6 của dự án với các nghiên cứu tham khảo chuẩn trong `tài liệu tham khảo\AI\bộ điều khiển\LQR\{1,2,4}`*

| Tiêu chí so sánh | Tham khảo 1 (`PBL6 v4.0`) | Tham khảo 2 (`6 khớp vận tốc`) | Tham khảo 4 (`v186-FINAL`) | **Deep LQR v6 (Dự án hiện tại)** |
|---|---|---|---|---|
| Mô hình đối tượng | 6 trục độc lập + khớp mềm $54.6\text{ Hz}$ (điện áp PWM $24\text{ V}$) | 6 khâu vận tốc bậc nhất giả định ($T_s = 10\text{ ms}$) | 6 trục độc lập + cần Carbon CFRP $14.285\text{ Hz}$ | **Đầy đủ 29 STL MuJoCo v2 + 5 hộp số 2 khối lượng + Bút lông + Bouc–Wen** |
| Luật điều khiển chính | CTC + TVLQR 5 vùng + LQG/LTR + ESO + ST-SMC | DARE LQR / LQI rời rạc | DARE LQR + DOB + Notch CFRP ($-24.94\text{ dB}$) | **5 tầng: $M_6/G_6$ + Residual MLP 30-In + DOB + Bù xoắn/khe hở + LQI 2 vùng** |
| Chứng minh ổn định hình thức | Riccati + Biquad Notch + Doyle–Stein LTR | Riccati residual $<10^{-15}$ + quét độ nhạy 600 điểm | **65,536/65,536 đỉnh đa diện LMI** ($\rho\le 0.977$) + 30k MC | Ràng buộc Routh–Nyquist trên 102 tham số + kiểm thử thực nghiệm 75 kịch bản *(chưa có chứng minh LMI cho MLP)* |
| Độ chính xác báo cáo | Theo góc khớp | $0.00063°$ (nominal) / $0.032°$ (tải) | $0.0706\text{ mm}$ (30k MC mô hình rút gọn) | **$0.3859\text{ mm}$ (75 bài Full) / $0.2777\text{ mm}$ (64 bài thư pháp thực tế)** |
| Chi phí STM32H723 | $\sim 18\text{ }\mu\text{s}$ (@168 MHz F407) | Chưa nhúng MCU | **$8.25\text{ }\mu\text{s}$** (`Q16.16`/F32, 160/160 HIL) | **$41.8\text{–}55.6\text{ }\mu\text{s}$** (`float32` + MLP, 53.6 KB DTCM) |
| Điểm cần kế thừa cho `lqr_enocder` | **ESO bậc 3 + Biquad Notch + Đo `DWT->CYCCNT`** | **Mô hình vận tốc bước đúng bản chất `STEP/DIR`** | **Cờ biên dịch nghiêm ngặt + HIL 160 test + Kiểm định LMI** | **Duy trì mô hình MuJoCo v2 giàu vật lý & bộ bù đàn hồi/khe hở** |

---

# CHƯƠNG 6: ĐÁNH GIÁ THẲNG THẮN ƯU ĐIỂM, NHƯỢC ĐIỂM VÀ CÁC LỖ HỔNG KỸ THUẬT HIỆN TẠI

Một thuyết minh kỹ thuật đạt chuẩn bảo vệ đồ án cần đánh giá khách quan cả những thành tựu thực chất lẫn những hạn chế còn tồn tại trong mã nguồn hiện tại.

## 6.1. Các ưu điểm nổi bật đã chứng minh

- **Mô hình hóa vật lý trung thực cao nhất trong hệ sinh thái đồ án:** Khác với các mô phỏng sách giáo khoa giả định khớp cứng hoặc 6 trục tách rời, Deep LQR v6 được xây dựng và kiểm chứng trực tiếp trên **29 chi tiết CAD 3D thật ($17.9933\text{ kg}$)** trong MuJoCo v2 với đầy đủ 5 hộp số đàn hồi 2 khối lượng, độ cứng phi tuyến bậc 3 của Harmonic Drive CSF-17, khe hở, ma sát Stribeck, sụt áp 45 VDC, tương tác giấy – mực và bó cáp Bouc–Wen.
- **Hiệu quả bù đàn hồi và chống dính – trượt xuất sắc trên toàn dải tốc độ:** Đạt RMSE **$0.1753\text{ mm}$** ở chế độ bò vi mô $2.5\text{ mm/s}$ (triệt tiêu stick-slip), **$0.2040\text{ mm}$** trên 15 bài dữ liệu kho chữ thật của đồ án, và **$0.2988\text{ mm}$** ở tốc độ cao $320\text{ mm/s}$, đồng thời giữ tải đỉnh J3 ở **$22.0\text{ N·m} < T_N = 24\text{ N·m}$**.
- **Tích hợp sẵn an toàn phần cứng và khả thi thời gian thực:** Cơ chế kẹp phanh giữ Preload $35\text{ ms}$ và dừng Stop Cat 1 giữ ENA $25\text{ ms}$ đạt độ sụt đầu bút **$0.0000\text{ mm}$**; toàn bộ trọng số nạp gọn trong $41.9\%$ DTCM và chạy dưới $6\%$ tải CPU @ 1 kHz trên STM32H723ZGT6.
- **Kiểm chứng chống học vẹt nghiêm túc:** Quá trình kiểm định gồm 75 kịch bản toàn thời lượng thực (có bài kéo dài tới $174.88\text{ s}$ không cắt xén) và 4 câu chữ tiếng Việt ngẫu nhiên sinh mới hoàn toàn đạt $0.236\text{–}0.383\text{ mm}$.

## 6.2. Phân tích thẳng thắn 7 nhược điểm và lỗ hổng kỹ thuật cốt lõi

> [!WARNING] Phát hiện kiểm toán quan trọng nhất cho nhánh lqr_enocder
> Hai lỗ hổng có tác động trực tiếp nhất khi triển khai lên robot thật là: (1) khoảng cách *Sim-to-Real* tại Tầng 5 do công thức kinh nghiệm `w_trim` tách rời đầu ra mô-men tối ưu $\tau_{\text{cmd}}$ khi lái Driver HBS57 bằng xung `PUL/DIR`; và (2) tệp `lqr_enocder\stm\ENCODER\Core\Src\main.c` hiện chưa kết nối tệp header V6 vào ngắt TIM6 1 kHz.

**1. Khoảng cách Sim-to-Real tại Tầng 5 (`tau_cmd` mô-men vs `w_trim` xung `PUL/DIR`):**
  - Trong toàn bộ 16.08 nghìn tỷ bước huấn luyện trên Colab/MuJoCo v2, đầu ra của Deep LQR v6 là **mô-men trực tiếp $\tau_{\text{cmd}}$ (N·m)** đặt thẳng lên trục rotor.
  - Tuy nhiên trên phần cứng thực tế, 6 driver **HBS57** nhận xung vị trí/vận tốc **`PUL/DIR`**, không nhận lệnh mô-men! Khi xuất sang file `.h`, Tầng 5 (dòng 656–680 của `stm32_deep_lqr_thuphap_6dof.h`) chuyển đổi sang tần số xung bằng một công thức **kinh nghiệm (*heuristic*)** $\omega_{\text{trim}} = 0.085\sqrt{K_p}e_p + 0.15\tilde{e}_v + 0.25 z_{\text{int}} + \hat{d}/(45M_{\text{fb}})$ chưa hề được tối ưu hóa hay kiểm chứng ổn định vòng kín trong môi trường có mô hình vòng kín nội bộ của HBS57. Nói cách khác, giá trị mô-men tối ưu $\tau_{\text{cmd}}$ từ Tầng 1–4 gần như **không điều khiển trực tiếp cơ cấu chấp hành** mà chỉ tác động gián tiếp qua `q_tors_lead` và điều kiện anti-windup.

**2. Bản Không Encoder (`lqr_ko_ecoder`) về bản chất là bù tiến vòng hở, không phải LQR vòng kín thực thụ:**
  - Trong `stm32_deep_lqr_thuphap_6dof_khong_encoder.h` (đang chạy trong `lqr_ko_ecoder\stm\ENCODER\Core\Src\main.c`), trạng thái $\hat{q}$ được tính ngược từ chính số xung đã phát `cmd_steps_accum` và DOB bị loại bỏ hoàn toàn. Do đó, bộ điều khiển **hoàn toàn mù** trước trượt bước, tải trọng lạ, lực đè bút bất thường hay rung đàn hồi thực tế; vai trò thực sự của nó chỉ là **bộ lọc bù xoắn – khe hở tĩnh/động vòng hở (*Feedforward Compensation*)**.
  - Ngoài ra, chi phí chạy mạng MLP $12{,}870$ tham số ($\sim 80\%$ WCET) trong chế độ không encoder chỉ để đóng góp thành phần $\tau_{\text{nn}}$ nhỏ vào góc bù xoắn `q_tors_lead` là **chưa tương xứng về hiệu quả tính toán/lợi ích** nếu không có vòng kín encoder.

**3. Hạn chế tính quan sát được (*Observability*) do Encoder đặt trước hộp số (Collocated):**
  - Cả 6 encoder $4000\text{ CPR}$ đều gắn ở đuôi động cơ, nằm trước hộp số $1:18\dots 1:100$. Khi xuất hiện tải ngoài hoặc dao động xoắn sau hộp số ($\phi = q_m - q_L$), encoder không đo được trực tiếp góc $q_L$; mọi ước lượng bù xoắn đều phụ thuộc vào độ chính xác của hằng số độ cứng $K_s$ (trong khi datasheet `SD64` có $K_s$ thực tế lớn gấp $2\text{–}2.8\times$ và `CSF-17` lớn gấp $1.4\text{–}2.3\times$ giá trị giả lập trong MuJoCo — xem Bảng 1.2).

**4. Chưa đồng bộ tham số DH thực tế (`DISC-01`) và biên hành trình J2 (`DISC-05`) trong header V6:**
  - Tệp `stm32_deep_lqr_thuphap_6dof.h` vẫn khóa cứng thông số CAD cũ ($d_1 = 131, d_4 = 365, d_6 = 258.615\text{ mm}$, $q_2 \in [0°, 150°]$) lệch $8.78\text{ mm}$ tại Home so với `thong_so_robot.py` hiệu chuẩn trên robot thật ($d_1 = 134, d_4 = 373, d_6 = 258.0\text{ mm}$, $q_2 \in [30°, 130°]$). Đồng thời hằng số `LQR_TAU_LIMIT_NM` ở J3 ($110\text{ N·m}$) vượt quá đỉnh chịu đựng tức thời $T_M = 108\text{ N·m}$ và gấp đôi đỉnh lặp $T_R = 54\text{ N·m}$ của hộp số `CSF-17-100-2UH` (`DISC-03`).

**5. Phép đối chứng `PD cố định = 43.760 mm` trong Colab V6 dễ gây hiểu lầm nếu không giải thích rõ:**
  - Trong `COLAB_V6` (dòng 2168–2178), bộ đối chứng PD thuần không hề có bù trọng lực $G(q)$ và dùng độ lợi thấp ($K_{p2} = 280\text{ N·m/rad}$), khiến cánh tay bị võng tĩnh ngay $\approx 40\text{ mm}$ dưới trọng lực $15\text{–}28\text{ N·m}$. Khi phản biện trước hội đồng, bắt buộc phải trình bày kèm **mốc đối chiếu công bằng** `PD + G(q)` ($4.32\text{–}11.42\text{ mm}$) và `LQI tuyến tính (DARE+CTC)` ($0.44\text{–}0.92\text{ mm}$) như đã kiểm chứng ở Mục 5.3.

**6. Thiếu bộ lọc triệt cộng hưởng chủ động (Notch Filter) và thiếu chứng minh ổn định giải tích cho MLP:**
  - Khác với tài liệu tham khảo `LQR/1` (Biquad Notch $54.6\text{ Hz}$) và `LQR/4` (Notch CFRP $14.285\text{ Hz}$ triệt $-24.94\text{ dB}$ + chứng minh đa diện LMI $65{,}536/65{,}536$ đỉnh), Deep LQR v6 chưa tích hợp khâu lọc Notch cho cộng hưởng Harmonic Drive J3 ($16.60\text{ Hz}$) hay mode 1 toàn cánh tay ($7.92\text{ Hz}$). Về mặt toán học, đầu ra MLP chỉ đảm bảo bị chặn BIBO nhờ $\tanh$ nhân $C_{\text{cap}}$, chưa có chứng minh ổn định toàn cục theo Lyapunov/LMI.

**7. Tình trạng hiện hành của nhánh mã nguồn `lqr_enocder`:**
  - Kiểm tra trực tiếp cây mã nguồn `E:\DATN\code\STM32\lqr_enocder\` xác nhận: mặc dù tệp `stm32_deep_lqr_thuphap_6dof.h` và `deep_lqr_v6_weights.npz` đã được chép vào dự án, tệp `lqr_enocder\stm\ENCODER\Core\Src\main.c` **chưa `#include` và chưa đấu nối vòng điều khiển LQR 1 kHz** vào ngắt `TIM6_DAC_IRQHandler`, và chưa đọc 6 thanh ghi encoder đưa vào bộ điều khiển.

## 6.3. So sánh định lượng: Không Encoder vs Deep LQR V6 Có Encoder vs Kiến trúc đề xuất `lqr_enocder v2`

Hình 6.1 tổng hợp đánh giá đa tiêu chí trên 7 phương diện kỹ thuật cốt lõi giữa ba phương án cùng biểu đồ phân rã WCET trên lõi ARM Cortex-M7 @ $550\text{ MHz}$.

![Hình 6.1: (a) Biểu đồ radar đánh giá đa tiêu chí (thang 10) giữa Không Encoder hiện tại, Header Deep LQR V6 Có Encoder và Kiến trúc đề xuất lqr_enocder v2; (b) Phân rã thời gian thực thi WCET từng tầng trên STM32H723ZGT6 @ 550 MHz.](hinh_anh/fig06_so_sanh_co_encoder_vs_khong_encoder_va_lo_trinh_cai_thien.png)

---

# CHƯƠNG 7: ĐỀ XUẤT LỘ TRÌNH CẢI THIỆN CỤ THỂ CHO PHÂN HỆ lqr_enocder (CÓ ENCODER + CHỐNG RUNG)

Để biến phân hệ `E:\DATN\code\STM32\lqr_enocder\` thành bộ điều khiển vòng kín thực chiến, an toàn tuyệt đối và nhất quán 100% giữa lý thuyết Riccati với phần cứng STM32H723 + HBS57, dưới đây là lộ trình cải thiện gồm **6 hạng mục kỹ thuật cụ thể** và **quy trình nghiệm thu thực nghiệm 4 giai đoạn**.

## 7.1. Nguyên tắc tái cấu trúc: Luật DARE-LQI khép kín Vận tốc — Vị trí tương thích 100% Driver HBS57

Thay vì dùng công thức `w_trim` kinh nghiệm (4.12) tách rời khỏi mô hình động lực học, vòng ngoài $1\text{ kHz}$ trên STM32H723 trong `lqr_enocder` cần mô hình hóa trực tiếp **đối tượng ghép nối Driver HBS57 + Động cơ bước vòng kín** ở chế độ nhận lệnh vận tốc xung $u_i[k] = \omega_{\text{cmd},i}[k]$ ($\text{rad/s}$):

$$\dot{q}_{m,i} = \omega_{m,i}, \qquad \dot{\omega}_{m,i} = -\frac{1}{\tau_{\text{drv},i}}\omega_{m,i} + \frac{g_{\text{drv},i}}{\tau_{\text{drv},i}}\,u_i + d_{\text{vel},i} \tag{7.1}$$

trong đó $\tau_{\text{drv},i} \in [4,\; 12]\text{ ms}$ và hệ số khuếch đại $g_{\text{drv},i} \approx 1.0$ được nhận dạng thực nghiệm nhanh trên từng trục bằng tín hiệu bậc thang hoặc PRBS thông qua chính 6 kênh encoder $4000\text{ CPR}$ trên STM32! Giải phương trình DARE (3.8) cho hệ tăng cường 3 trạng thái $[e_q, e_\omega, z]^T$ của (7.1) ở $T_s = 1\text{ ms}$ thu được độ lợi tối ưu $K_{\text{vel},i} = [K_{p,v,i},\; K_{d,v,i},\; K_{i,v,i}]$ gắn trực tiếp với lệnh vận tốc phát xung:

$$\omega_{\text{cmd},i}[k] = \omega_{\text{ff},i}[k] + K_{p,v,i}\,e_{p,i}[k] + K_{d,v,i}\,e_{v,i}[k] + K_{i,v,i}\,z_i[k] - \hat{d}_{\text{eso},i}[k] \tag{7.2}$$

trong đó thành phần dẫn trước (feedforward quỹ đạo và đàn hồi) là $\omega_{\text{ff},i}[k] = \dot{q}_{\text{ref},i}[k] + \dot{q}_{\text{tors},i}[k] + \dot{q}_{\text{bl},i}[k]$, ba số hạng tiếp theo là vòng kín tối ưu DARE-LQI, và $\hat{d}_{\text{eso},i}[k]$ là thành phần bù nhiễu từ bộ quan sát trạng thái mở rộng ESO bậc 3.

Cách tiếp cận (7.2) giải quyết triệt để **3 bài toán cùng lúc**: (1) khép kín hoàn toàn khe hở Sim-to-Real với HBS57 `PUL/DIR`, (2) bảo toàn nguyên lý tách băng thông (3.10) dưới vòng FOC $20\text{ kHz}$ của HBS57, và (3) vẫn giữ trọn vẹn khối bù xoắn hộp số $q_{\text{tors}}$ (tính từ $M_6, G_6$ + MLP) và bù khe hở $q_{\text{bl}}$ của Deep LQR v6.

## 7.2. 6 Hạng mục nâng cấp phần mềm nhúng và giao diện cho `lqr_enocder`

*Bảng 7.1: Kế hoạch 6 hạng mục nâng cấp kỹ thuật cụ thể cho phân hệ `E:\DATN\code\STM32\lqr_enocder\`*

| Hạng mục | Tệp đích tác động | Giải pháp kỹ thuật chi tiết | Tiêu chí nghiệm thu |
|---|---|---|---|
| **1. Đồng bộ SSOT & Giới hạn cơ khí** | `stm32_deep_lqr_thuphap_6dof.h`, `thong_so_robot.py` | Đồng bộ DH thực tế (`d1=134, a2=330, d4=373, d6=258.0`), biên khớp $q_2 \in [30°, 130°]$, sửa nhãn `file_default`; kẹp cứng trần mô-men phần mềm theo $T_R$ datasheet (`J3 ≤ 54 Nm`, `J4 ≤ 30 Nm`, `J5 ≤ 30 Nm`); hiệu chuẩn lại $K_s$ thực tế của `SD64`/`CSF-17` theo datasheet. | Sai lệch FK Home giữa PC và MCU $= 0.000\text{ mm}$; $0$ cảnh báo quá mô-men hộp số. |
| **2. Đấu nối vòng kín 6 Encoder vào TIM6 1 kHz** | `lqr_enocder\stm\ENCODER\Core\Src\main.c` | `#include` header V6 (đặt trọng số vào `.dtcm` và hàm bước vào `.itcm`); đọc 6 bộ đếm quadrature 32-bit chống tràn (`TIM1..4, TIM23, TIM24`); hỗ trợ 3 chế độ chọn qua lệnh giao thức: `0=BYPASS`, `1=LQR_NOENC`, `2=LQR_ENCODER` với chuyển mạch mượt (*Bumpless Transfer*: reset `z_int=0`, `q_hat=q_meas` tại thời điểm chuyển). | Chuyển đổi chế độ khi đang giữ tĩnh không gây giật xung (sai lệch bước $\le 1$); sai số bám vòng kín giảm so với vòng hở. |
| **3. Thay `w_trim` bằng DARE-Velocity LQI + ESO bậc 3** | `stm32_deep_lqr_thuphap_6dof.h`, `main.c` | Áp dụng luật (7.2) với bảng $K_{\text{vel}}$ giải từ DARE trên mô hình nhận dạng (7.1); thay DOB mô-men bằng **Linear ESO bậc 3** ($\omega_o = 120\text{–}160\text{ rad/s}$) ước lượng đồng thời vận tốc $\hat{\omega}_i$ và tổng nhiễu trượt/tải $\hat{d}_{\text{eso},i}$ trực tiếp từ `enc_counts` mà không cần đạo hàm số thô. | Triệt sai số tĩnh $\le 2$ counts ($\le 0.0018°$ ở J3); không vọt lố quá $5\%$ khi tăng tải $+25\%$. |
| **4. Khử rung cộng hưởng Biquad Notch + Input Shaping** | `main.c` (dùng FMAC hoặc FPU), `trajectory.py` | Chèn bộ lọc số **Biquad Notch bậc 2** (Direct Form II Transposed) trên nhánh phản hồi vận tốc/lệnh xung tại **$f_{n1} = 16.60\text{ Hz}$** ($Q = 4.0$, khớp J3 CSF-17) và **$f_{n2} = 7.92\text{ Hz}$** ($Q = 3.5$, khớp vai J2 toàn cánh tay), kết hợp **ZVD Input Shaping** trên PC (`trajectory.py`) cho quỹ đạo S-Curve. | Suy giảm đỉnh cộng hưởng $\ge 15\text{–}20\text{ dB}$ tại $16.60\text{ Hz}$ và $7.92\text{ Hz}$; biên dự trữ pha giữ $\text{PM} \ge 50°$. |
| **5. Tối ưu thời gian thực CORDIC/Fast-Math & Giám sát WCET** | `main.c`, `stm32_deep_lqr_thuphap_6dof.h` | Thay `expf` trong 192 nơ-ron SiLU bằng xấp xỉ đa thức minimax bậc 3 hoặc bảng tra 256 điểm nội suy tuyến tính (sai số $<10^{-4}$, giảm WCET xuống **$< 35\text{ }\mu\text{s}$**); tận dụng phần cứng **CORDIC** cho $\sin/\cos$; đo `DWT->CYCCNT` mỗi tick và tự động hạ cấp an toàn sang DARE tuyến tính (không MLP, $\sim 8\text{ }\mu\text{s}$) nếu WCET vượt ngưỡng cứng $100\text{ }\mu\text{s}$ hoặc phát hiện `NaN/Inf`. | `WCET_max < 38 µs` đo thật bằng `DWT->CYCCNT`; `0` lần tràn ngắt TIM6 sau $10^6$ chu kỳ liên tục. |
| **6. Bảo toàn Safety Interlock & Chuẩn hóa Telemetry** | `main.c`, `protocol.py`, `views.py` | Giữ nguyên hệ thống ngắt `EXTI0/E-STOP (Prio 0) > TIM6 (Prio 1) > USART1 DMA (Prio 5)`, chuỗi phanh PB14 Preload $35\text{ ms}$ / Stop Cat 1 giữ ENA $25\text{ ms}$, CRC16 `0x29B1`, và thêm gói Telemetry chẩn đoán (sai số bám $e_p$, nhiễu ESO $\hat{d}$, `WCET_us`, cờ quá ngưỡng theo dõi `Following Error > 2°` tự kích dừng an toàn). | $100\%$ bài test HIL an toàn (E-STOP, đứt dây encoder, mất COM $>200\text{ ms}$, sai CRC) đạt PASS. |

## 7.3. Quy trình nghiệm thu thực nghiệm 4 giai đoạn trên robot thật

Để loại bỏ rủi ro va chạm cơ khí khi nạp lần đầu lên cánh tay robot 18 kg:

- **Giai đoạn 1 — Kiểm chứng HIL & Đo `DWT->CYCCNT` không nguồn lực (24V Logic Only):** Tắt nguồn 45 VDC động cơ, cấp nguồn 5V/3.3V cho STM32H723, kiểm tra đọc đủ 6 kênh encoder quay tay đúng chiều quy ước DH, xác minh `WCET < 40 µs`, độ sụt bộ nhớ 0 byte leak, và kích thử `E-STOP` / `PB14` trên bàn mạch.
- **Giai đoạn 2 — Nhận dạng thực nghiệm $\tau_{\text{drv},i}, K_{s,i}$ từng khớp độc lập (J6 $\to$ J5 $\to$ J4 $\to$ J1 $\to$ J3 $\to$ J2):** Kích xung bước nhỏ ($\pm 3°\text{–}5°$, vận tốc giới hạn $20\%$) trong chế độ `BYPASS`, ghi log cặp `(commanded_steps, encoder_counts)` ở $1\text{ kHz}$ để nhận dạng chính xác hằng số trễ $\tau_{\text{drv},i}$ của từng driver HBS57 và phổ rung FFT thực tế (xác nhận lại vị trí chính xác của đỉnh $7.92\text{ Hz}$ và $16.60\text{ Hz}$ trên khung nhôm thật).
- **Giai đoạn 3 — Đóng vòng kín `LQR_ENCODER` tăng dần hệ số ($k_{\text{scale}}: 0.25 \to 0.50 \to 0.80 \to 1.00$):** Chạy các quỹ đạo chuẩn từ kho chữ thật (`chu_x`, `a, b, c, d, h`, nét ngang – dọc – vòng tròn) với bút dạ/bút lông trên giấy có lưới tọa độ $1\text{ mm}$, so sánh trực tiếp sai số bám encoder và chất lượng nét vẽ giữa 3 chế độ `BYPASS` vs `LQR_NOENC` vs `LQR_ENCODER + Notch`.
- **Giai đoạn 4 — Kiểm thử độ bền vững tải và tình huống khẩn cấp:** Treo thêm tải phụ $250\text{–}500\text{ g}$ tại cổ tay J5 (tăng tải $\sim 20\text{–}25\%$), kích hoạt mất kết nối USB/COM đột ngột và nhấn `E-STOP` giữa lúc tay máy đang hạ tốc độ cao để xác nhận phanh PB14 khóa cứng với độ sụt đầu bút thực đo $\approx 0\text{ mm}$.

---

# KẾT LUẬN VÀ KIẾN NGHỊ

Chuyên đề đã hoàn thành trọn vẹn chuỗi phân tích từ cơ sở lý thuyết động lực học phi tuyến 6-DOF, giải số phương trình đại số Riccati liên tục/rời rạc (CARE/DARE), giải mã toàn diện kiến trúc 5 tầng Deep LQR v6 trên nền tảng MuJoCo v2, đến kiểm toán chéo datasheet thực tế và đề xuất lộ trình nâng cấp cụ thể cho phân hệ `lqr_enocder`. Các kết luận trọng tâm gồm:

- **Tính đúng đắn toán học và độ bền vững:** Bộ điều khiển LQI rời rạc thiết kế theo quy tắc Bryson chuẩn hóa quán tính trên STM32H723 ($1\text{ kHz}, T_d = 1.2\text{ ms}$) đạt chuẩn ổn định công nghiệp chặt trên cả 6 khớp ($\text{GM} \ge 18.95\text{ dB}$, $\text{PM} \ge 57.60°$, $‖S‖_{(\infty)} \le 1.52\text{ dB}$, duy trì $\rho \le 0.9819 < 1$ khi tải thay đổi $\pm 30\%$).
- **Hiệu năng vượt trội của kiến trúc Deep LQR v6 trên mô hình 2 khối lượng:** Đạt RMSE trung bình **$0.3859\text{ mm}$** trên toàn bộ 75 kịch bản MuJoCo v2 (**$0.2777\text{ mm}$** trên 64 bài thư pháp thực tế, **$0.2040\text{ mm}$** trên kho chữ Excel thật), vượt trội cả `PD + G` ($10\text{–}13\times$) lẫn `LQI tuyến tính` ($24\text{–}36\%$ ở chế độ làm việc bình thường), đồng thời giữ đỉnh mô-men hộp số Harmonic Drive J3 ở $22.0\text{ N·m} < T_N = 24\text{ N·m}$ và khả thi thời gian thực trong $53.64\text{ KB}$ DTCM ($<6\%$ CPU @ $550\text{ MHz}$).
- **Kiến nghị hành động ưu tiên cho giai đoạn hoàn thiện `lqr_enocder`:** Cần ưu tiên thực hiện ngay 3 bước mang lại giá trị lớn nhất trên robot thật: *(i)* đồng bộ bảng DH hiệu chuẩn thực tế `134/330/373/258` và kẹp mô-men theo datasheet hộp số (`CSF-17`, `HPG-14A-33`); *(ii)* đóng vòng kín 6 encoder quadrature `TIM1..4, 23, 24` vào `main.c` theo luật **DARE-Velocity LQI + ESO bậc 3** tách băng thông dưới vòng FOC $20\text{ kHz}$ của HBS57; và *(iii)* tích hợp bộ lọc **Biquad Notch** tại $16.60\text{ Hz}$ và $7.92\text{ Hz}$ để dập rung dư khi viết nét tốc độ cao.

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
[12] Trường Đại học Bách khoa — Đại học Đà Nẵng, *Quy chuẩn trình bày Báo cáo Kỹ thuật và Đồ án Tốt nghiệp Đại học*, 2026.  
[13] Hồ sơ mã nguồn và dữ liệu thực nghiệm nội bộ dự án `E:\DATN`: `thong_so_robot_ctay_rb_new5.json`, `bang_dh_tu_3d.csv`, `thong_so_robot.py`, `00_chuan_thong_so_va_bo_cuc.json`, `COLAB_V6_1_FILE_CHAY_NHIEU_MAY_THUC_TE_100.ipynb`, `03_KET_QUA_CHOT_V6/*`, và `phan_tich_lqr_datn.py`.
