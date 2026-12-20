# BỘ TÍNH TOÁN, MÔ PHỎNG & KẾT QUẢ PHÂN TÍCH DAO ĐỘNG ROBOT 6-DOF STM32H723 (`E:\DATN`)

> **Nguồn chuẩn đồng bộ:**
> - CAD SolidWorks 2024 thực tế (`29 chi tiết`, `17.9933 kg`, Nhôm 6061-T6): `E:\DATN\LQR\mujoco\v2\thong_so_robot_ctay_rb_new5.json`
> - Hình học DH hiện hành (`a=(55,330,0,0,0,0) mm`, `d=(134,0,0,373,0,258) mm`, `Q_HOME=(0,90,0,0,-90,0)°`): `E:\DATN\code\STM32\ko_encoder\python\modules\thong_so_robot.py`
> - Datasheet phần cứng đã kiểm chứng (Motor `YK257EC80E1`, `60AM30ED`, `57J1880EC-1000`, `YK257EC56E1`; Hộp số `Li-Ming GT85C` 1:18, `ServoBox SD64` 1:70, `Harmonic Drive CSF-17-100-2UH` 1:100, `HPG-14A-33` 1:33, `HPG-14A-21` 1:21, Direct-Drive 1:1; Driver `HBS57` 4000 PPR = 1000 vạch × 4): đồng bộ 100% với `E:\DATN\phân tích dao động\thuyết minh phân tích giao động\00_chuan_thong_so_va_bo_cuc.json`
> - Quỹ đạo chữ thư pháp thật: `E:\DATN\code\tool_ghep_ki_tu\new\{A.xlsx, Đ.xlsx, X.xlsx}`

---

## 1. Cấu trúc 9 thư mục logic & Dòng dữ liệu (`01 → 09`)

```text
E:\DATN\phân tích dao động\tính toán, mô phỏng, kết quả\
├── 01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc\
│   ├── run_01_thong_so_va_mo_hinh.py                     # Mô hình Spong 2-khối (6-DOF & 12-DOF), M(q), C(q,qd), g(q), K_eff, C_j
│   ├── thong_so_vat_ly_dao_dong_6dof.json                # Nguồn tham số vật lý chuẩn cho các mục 02..06
│   ├── bang_thong_so_6khop.csv                           # Bảng thông số động cơ, hộp số, độ cứng, quán tính, ma sát 6 khớp
│   └── fig01_mo_hinh_2_khoi_spong_va_thong_so.png        # [300 DPI] Sơ đồ 2-khối Spong, khối lượng 29 chi tiết, K_eff & tỉ số lệch quán tính r_J
│
├── 02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng\
│   ├── run_02_modal_va_ban_do_tu_the.py                  # Giải (K - ω²M)φ = 0, quét 814 điểm lưới không gian & kiểm chứng Euler-Bernoulli
│   ├── ket_qua_modal_6dof.json                           # 6 tần số riêng, Mode Shape %, MAC/biến thiên Δf/fn, đa thức surrogate STM32
│   ├── ban_do_tan_so_rieng.csv                           # 814 điểm lưới (525 điểm toàn không gian q2-q3 + 289 điểm mặt phẳng viết z=0)
│   ├── fig02_tan_so_rieng_6_mode_va_mode_shape.png       # [300 DPI] Phổ 6 mode theo 4 tư thế, dầm Al 6061-T6 & Heatmap động năng Mode Shape
│   └── fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png # [300 DPI] Contour f1/f2 trên không gian (q2,q3) & mặt phẳng viết (chồng chữ A, Đ, X)
│
├── 03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3\
│   ├── run_03_cong_huong_k1_k2_k3.py                     # Biểu đồ Campbell K1/K2/K3, phân tích 5 mức vi bước, mô phỏng lắc K1 & "ặc ặc" K2/K3
│   ├── ket_qua_cong_huong_k1_k2_k3.json                  # Giao điểm Campbell, dải tốc độ tránh/khuyến nghị, bảng 5 mức vi bước
│   ├── fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png # [300 DPI] Campbell K1, K2, K3 & so sánh vi bước 400..6400 PPR
│   └── fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png        # [300 DPI] Đáp ứng lắc K1, đường cong Stribeck + rattle K2, quét KTE K3
│
├── 04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung\
│   ├── run_04_so_sanh_phuong_an_chong_rung.py            # Benchmark 7 phương án trên mô hình phi tuyến (Stribeck + Backlash + ±20% lệch tần)
│   ├── bang_so_sanh_7_phuong_an.csv                      # Bảng so sánh định lượng 7 phương án (Rung dư, Ts, Overshoot, BW 5%, WCET)
│   ├── ket_qua_so_sanh_chong_rung.json                   # Chi tiết tham số shaper, Biquad Notch & luận chứng chọn PA7
│   ├── fig06_duong_cong_do_nhay_zv_zvd_ei_2mode.png      # [300 DPI] Đường cong độ nhạy giải tích V(ω) & chuỗi xung ZV/ZVD/EI 5%/2-Mode ZVD
│   └── fig07_so_sanh_toan_dien_7_phuong_an.png           # [300 DPI] Đáp ứng +20%, cột rung dư 0%/±20%, Pareto Ts-Rung & WCET STM32H723
│
├── 05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te\
│   ├── run_05_mo_phong_thu_phap_thuc_te.py               # Mô phỏng động lực học 6-DOF trên A.xlsx, Đ.xlsx, X.xlsx (IK bằng dh_nghich.py)
│   ├── ket_qua_thu_phap_dao_dong.json                    # Rung TCP (RMS/Peak), sai số nét Contour XY & suy giảm phổ FFT 6 khớp (dB)
│   ├── fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png   # [300 DPI] Nét chữ A, Đ, X (kèm Zoom ±6 mm) & lịch sử rung TCP trước/sau PA7
│   └── fig09_pho_fft_dao_dong_6_khop.png                 # [300 DPI] Phổ FFT dao động xoắn 6 khớp J1..J6 (Trước vs Vòng hở vs PA7 + LQR)
│
├── 06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung\
│   ├── run_all_vibration_pipeline.py                     # Script chạy tuần tự 01→09 và kiểm chứng 0 NaN/Inf, 13/13 PNG 300 DPI, 0 __pycache__
│   ├── ket_qua_tong_hop_dao_dong.json                    # Tổng hợp toàn bộ chỉ số đồng bộ (01..09) cho viết thuyết minh
│   ├── bang_tong_hop_chi_so.csv                          # Bảng tổng hợp 22 chỉ số then chốt dạng CSV
│   ├── thong_so_nhung_stm32.json                         # Hệ số nhúng 1:1 cho `lqr_enocder` v502..v505 (fn/zeta, ZVD/EI/2M-EI Q31, Biquad Notch, LQR 6 trục, dải tốc độ & khóa `compliance_lugre_ekf_v505`)
│   └── README_CAU_TRUC_MUC.md                            # Tài liệu hướng dẫn cấu trúc & vận hành (file này)
│
├── 07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung\
│   ├── run_07_lyapunov_va_monte_carlo.py                 # Chứng minh Lyapunov liên tục/rời rạc/ISS (24-st Spong & 12-st LQR) & Monte Carlo 5.000 mẫu
│   ├── ket_qua_lyapunov_mc5000.json                      # Trị riêng P, sai số Frobenius < 1e-11, ρ(Ad) < 1, biên ISS, phân vị MC 5000 & Sobol/Spearman
│   ├── bang_phan_vi_monte_carlo.csv                      # Bảng phân vị Mean/Median/P95/P99/Max & 99% CI (Unshaped vs PA7)
│   ├── fig10_chung_minh_on_dinh_lyapunov_va_iss.png      # [300 DPI] Phổ trị riêng P, cực rời rạc 1 kHz, suy giảm V(z(t)) & biên ISS
│   └── fig11_chung_nhan_monte_carlo_5000_mau.png         # [300 DPI] Histogram/ECDF 5.000 mẫu Unshaped vs PA7 & độ nhạy Spearman/Sobol 6 tham số
│
├── 08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF\
│   ├── run_08_ban_do_225_tu_the_va_frf.py                # Quét 15×15=225 tư thế bàn viết (220..480 × ±220 mm), V(f,ζ) cố định & FRF Bode 1–300 Hz
│   ├── ket_qua_vung_viet_225_frf.json                    # Phân bố f1/f2/f3, r_J1, chứng minh V<5% trên 225/225 tư thế, FRF dB & Phase/Gain Margin
│   ├── ban_do_225_tu_the_vung_viet.csv                   # Bảng 225 điểm lưới đầy đủ (x, y, q1..q6, f1..f3, r_J1, V_ZV..V_PA7)
│   └── fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png # [300 DPI] 4 panel: Contour f1, Contour f2, Bản đồ V_PA7 vs ZV/ZVD/EI & FRF Bode + Phase Margin
│
└── 09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre\
    ├── run_09_bu_vong_backlash_lugre_iso9283.py          # Bản đồ độ võng tĩnh TCP 225 tư thế, Backlash + Stick-Slip LuGre 6 trục, EKF DARE & ISO 9283 (4 cấu hình)
    ├── ket_qua_vong_backlash_lugre_iso9283.json          # Kết quả 225 điểm bù võng, Hình thoi ISO 9283 (7' & 12'), 3 chữ A/Đ/X & khối `compliance_lugre_ekf_v505`
    ├── ban_do_vong_tcp_225_tu_the.csv                    # Bảng 225 điểm độ võng tĩnh δ_Z, δ_3D trước & sau bù trực tuyến α=0.985 (±0.35°)
    └── fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png # [300 DPI] 4 panel: Contour δ_Z trước/sau bù, Gai đổi chiều Backlash+LuGre & phổ 10–160 Hz, cột ISO 9283 AT/CO/RMS_Z/ST
```

---

## 2. Tóm tắt các phát hiện & kết quả định lượng chính

| Hạng mục | Kết quả định lượng đã kiểm chứng |
|---|---|
| **Mô hình vật lý (Mục 01)** | Tổng khối lượng `17.9933 kg` (`5.2213 kg` Al 6061-T6 + `12.7720 kg` phần mua ngoài); khớp CAD → DH sai số `0.00676 mm`; bảo toàn năng lượng Coriolis `1.32e-12 W`. Tỉ số lệch quán tính Khớp 1 đạt **`62.25:1`** (viết) tới **`147.6:1`** (vươn xa), vượt gấp **6.2–14.8 lần** ngưỡng công nghiệp `10:1`. |
| **Phân tích Modal (Mục 02)** | Tần số riêng vùng viết thư pháp: **`f1 = 12.252 Hz`** (99.7% J1), **`f2 = 14.539 Hz`** (66.9% J2 + 32.7% J3), **`f3 = 25.790 Hz`** (65.4% J3 + 32.7% J2), `f4 = 74.760 Hz`, `f5 = 101.821 Hz`, `f6 = 223.669 Hz`. Biến thiên Mode 1: **`±21.27%`** trên mặt phẳng viết và **`±45.86%`** trên toàn không gian. Tần số uốn dầm Al 6061-T6 Euler-Bernoulli: Khâu 2 = **`113.52 Hz`**, Khâu 3 = **`110.08 Hz`** (gấp 8–9× khớp → đàn hồi tập trung tại khớp hộp số). |
| **Cộng hưởng K1–K2–K3 (Mục 03)** | Tần số cộng hưởng bước mang tải: `J1 = 28.12 Hz` (`2.81°/s`), `J2 = 109.97 Hz` (`2.83°/s`), `J3 = 149.32 Hz` (`2.69°/s`). Kết hợp phân hài `f0/2`, ma sát cản âm Stribeck, khe hở backlash `7'` (SD64) và sóng hài KTE `2×/4×` (CSF-17-100) gây tiếng kêu **"ặc ặc"** ở K2/K3 vùng tốc độ thấp/trung. Chuyển từ `400 PPR` → **`4000 PPR`** giảm `-20.1 dB` gợn bước, khớp `1:1` Encoder `4000 CPR`; kết hợp LQR giảm dao động tốc độ Stick-Slip K2 từ `14.38%` xuống **`0.79%`** và đỉnh cộng hưởng K3 từ `0.822 mm` xuống **`0.063 mm` (-92.33%)**. |
| **So sánh 7 Phương án (Mục 04)** | **CHỌN PA7 (S-Curve + EI 5% + Biquad Notch + LQR Encoder 4000 CPR)**: rung dư tại danh định `0%` giảm từ `0.7217 mm` xuống **`0.0249 mm` (3.45%, giảm -96.55%)**, tại lệch tần xấu nhất `±20%` chỉ còn **`3.52%`** (trong khi ZV vỡ lên `44.67%`), thời gian xác lập nhanh nhất **`618.0 ms`** (so với `1600 ms` của hình thang/ZV/ZVD), chi phí tính toán STM32H723 **`WCET = 8.40 µs`** (`0.84%` tải ISR 1 kHz). |
| **Chữ thư pháp thật (Mục 05)** | Trên tốc độ gốc `1.0×` của 3 file Excel (`IK err < 4e-13 mm`): **Chữ A** rung TCP RMS `1.514 → 0.045 mm` (**-97.0%**, Peak `-98.8%`); **Chữ Đ** `1.057 → 0.038 mm` (**-96.4%**, Peak `-98.8%`); **Chữ X** `0.742 → 0.039 mm` (**-94.8%**, Peak `-97.9%`). Phổ FFT đỉnh trên chữ X giảm `-24.5 dB` (J1), `-18.0 dB` (J2), `-16.8 dB` (J3). |
| **Lyapunov & ISS (Mục 07)** | Chứng minh $A_{cl}^T P + P A_{cl} = -Q$ & rời rạc `1 kHz` đạt **100% trên 4/4 tư thế chuẩn + 8/8 góc bất định cực trị**: Spong 24 trạng thái tâm viết $\max\mathrm{Re}(\lambda) = -27.75\text{ s}^{-1}$, $\lambda_{\min}(P) = 3.084\times 10^{-5} > 0$, sai số Frobenius **`5.39e-13 < 1e-11`**, $\rho(A_{d,cl}) = 0.9726 < 1$ (rời rạc `3.91e-14`), biên ISS `1×` Stribeck+KTE = **`0.2305 mm`** (thu gọn **`7.07×`** so với không bù xoắn DOB; hệ rút gọn 12-st đạt `0.1016 mm`, `res = 2.40e-14`). |
| **Monte Carlo 5.000 mẫu (Mục 07)** | Bất định đồng thời 6 tham số (`±20%` khối lượng, `±20%` độ cứng $K_j$, `±30%` cản $\zeta$, `±25%` Stribeck, `±15%` backlash, nhiễu Encoder `4000 CPR`): **Unshaped** Mean `1.0626 mm`, P99 `1.8769 mm`, Max `2.0254 mm` (`0.00%` `< 0.15 mm`, `0.26%` `< 0.50 mm`); **PA7** Tổng đỉnh Mean **`0.0212 mm`** (`-97.98%`), Median **`0.0196 mm`**, P95 **`0.0392 mm`**, P99 **`0.0459 mm`** (`-97.52%`), Max **`0.0548 mm`** (Rung AC P99 `0.0271 mm`), đạt **`100.00%` (`5.000/5.000`)** cả `< 0.15 mm` & `< 0.50 mm`, **99% CI `[99.8941%, 100.0000%]`**. Độ nhạy độ cứng $K_j$ giảm từ Sobol `77.9% → 0.3%` (Spearman `-0.501 → +0.001`). |
| **Bản đồ 225 tư thế & FRF (Mục 08)** | Lưới `15×15 = 225/225` tư thế hợp lệ phủ kín bàn viết `x ∈ [220, 480] mm, y ∈ [-220, +220] mm` (`IK-FK err ≤ 2.47e-13 mm`): `f1 = 9.761–18.608 Hz` (`±31.15%`), `f2 = 12.432–21.771 Hz` (`±29.37%`), `f3 = 23.933–29.929 Hz` (`±11.89%`), `r_J1 = 19.77–98.17` (`100% > 10:1`). Với **PA7 2-Mode EI 5% cố định** (`12.252 × 18.500 Hz`, `T = 135.76 ms`), rung dư lý thuyết đạt **`225/225 (100.0%) < 5%`** cho cả Mode 1 & Mode 2 (**`Max V = 2.024% << 5%`**, gấp `2.47×` dưới ngưỡng; trong khi ZV vỡ `85.14%`, `0/225`). FRF Bode `1–300 Hz`: suy giảm đỉnh cộng hưởng MIMO TCP đạt **`-57.01 / -76.61 / -31.70 dB`** tại `f1 / f2 / f3` (đơn trục `-95.58 / -103.98 / -76.62 dB`); bảo toàn 100% **Phase Margin** `J1/J2/J3 = 40.70° / 41.60° / 48.92°` liên tục (**`38.40° / 38.57° / 45.49°`** rời rạc `1 kHz + 128 µs` WCET, `GM ≥ 13.39 dB`, so với vòng hở chỉ `3.36° / 4.88° / 8.29°`). |
| **Bù võng TCP, Backlash, LuGre & ISO 9283 (Mục 09)** | Trên `225` tư thế bàn viết, độ võng đàn hồi tĩnh trục Z trước bù `δ_Z = -1.5841..-0.4546 mm` (`RMS = 0.9280 mm`, chênh phẳng `ΔZ = 1.1295 mm`, `Max 3D = 1.8525 mm`). Áp dụng bù trực tuyến `q_cmd_comp = q_ref + clip(0.985 · K_j^{-1} τ_g(q_ref), ±0.35°)` giảm **`-98.44%`** RMS `δ_Z` xuống **`0.0145 mm`** (`Max |δ_Z| = 0.0278 mm`, `ΔZ = 0.0248 mm`, `0/225` chạm kẹp; bền vững trên đặc tuyến 3 đoạn `CSF-17` đạt `-99.28%`). Trên quỹ đạo Hình thoi đổi chiều ISO 9283 (Backlash `GT85C/SD64/CSF-17` + ma sát động học LuGre 6 trạng thái), **Full Hybrid v505** (`PA7 + Bù võng + Bù LuGre mềm + Anti-Backlash + EKF α-β DARE`) đưa `AT = 2.0124 → 0.2281 mm` (**-88.67%**), `CO_xy = 1.0862 → 0.0873 mm` (**-91.96%**), `RMS_Z = 1.2594 → 0.0455 mm` (**-96.39%**), `ST (±0.15/±0.10 mm) = >550 → 0 / 41 ms`, rung `10–160 Hz` giảm **`-78.6%`** (chữ thật `A/Đ/X`: `-96.7%..-97.9%`), chi phí tăng thêm chỉ **`+2.95 µs`** (`WCET = 11.35 µs = 1.14%` tải ISR 1 kHz). |

---

## 3. Hướng dẫn chạy lại toàn bộ pipeline (0 `__pycache__`)

Luôn chạy với cờ `-B` để bảo đảm không phát sinh tệp cache `.pyc`/`__pycache__`:

```powershell
# Chạy toàn chuỗi 01 -> 02 -> 03 -> 04 -> 05 -> 06 -> 07 -> 08 -> 09 và tự động kiểm định chất lượng (13/13 PNG 300 DPI)
python -B "E:\DATN\phân tích dao động\tính toán, mô phỏng, kết quả\06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung\run_all_vibration_pipeline.py"

# Hoặc chạy riêng Mục 09 (Bù độ võng TCP 225 tư thế, Backlash, Stick-Slip LuGre & ISO 9283):
python -B "E:\DATN\phân tích dao động\tính toán, mô phỏng, kết quả\09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre\run_09_bu_vong_backlash_lugre_iso9283.py"
```
