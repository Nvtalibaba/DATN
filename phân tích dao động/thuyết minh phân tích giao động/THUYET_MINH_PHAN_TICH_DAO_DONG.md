# LỜI NÓI ĐẦU

Trong lĩnh vực tự động hóa và robot công nghiệp, bài toán điều khiển cánh tay robot 6 bậc tự do (6-DOF Articulated Manipulator) ứng dụng viết thư pháp đòi hỏi đồng thời độ chính xác động học cao và độ ổn định cơ khí xuất sắc dọc theo toàn bộ quỹ đạo nét chữ. Khác với tác vụ gắp – đặt thông thường, quá trình viết thư pháp liên tục bằng ngòi bút lông mềm (chiều dài cổ tay tới đầu bút $d_6 = 258{,}0\text{ mm}$) khuếch đại trực tiếp mọi rung động xoắn của hộp giảm tốc và sai số bước động cơ thành vệt gợn sóng, nhòe mực hoặc vọt lố tại các góc chuyển hướng.

Trên mô hình vật lý thật của đồ án (tổng khối lượng $17{,}9933\text{ kg}$ gồm $29$ chi tiết CAD, truyền động bởi $6$ động cơ bước vòng kín `1000 PPR`, $6$ driver `HBS57` và $5$ hộp giảm tốc `GT85C / SD64 / CSF-17-100-2UH / HPG-14A-33 / HPG-14A-21`), thực nghiệm ban đầu ghi nhận rõ hiện tượng **rung lắc ngang mạnh ở khớp đế K1** và **tiếng gằn "ặc ặc" ở khớp vai K2, khớp khuỷu K3**. Chuyên đề này trình bày trọn vẹn quy trình nghiên cứu khoa học từ cơ sở lý thuyết động lực học đàn hồi khớp (Spong 2-mass, Euler–Lagrange 6-DOF/12-DOF, dầm Euler–Bernoulli nhôm 6061-T6), phân tích phổ tần số riêng và biểu đồ cộng hưởng Campbell, đối chiếu định lượng $7$ phương án chống rung (PA1–PA7), mô phỏng kiểm chứng trên $3$ chữ thư pháp thực tế (`A`, `Đ`, `X`), thiết lập bộ thông số nhúng trực tiếp cho vi điều khiển `STM32H723ZGT6`, đến đánh giá thẳng thắn ưu – nhược điểm và đề xuất hoàn thiện cho hệ thống tích hợp `lqr_enocder`.

---

# CHƯƠNG 1: TỔNG QUAN BÀI TOÁN DAO ĐỘNG TRÊN CÁNH TAY ROBOT 6 BẬC TỰ DO VIẾT THƯ PHÁP

## 1.1. Đặt vấn đề và tính cấp thiết của phân tích dao động

Cánh tay robot 6 bậc tự do viết thư pháp vận hành ở tầm với bàn viết $R_{\text{TCP}} \approx 320\text{–}480\text{ mm}$ (tầm với duỗi tối đa $713{,}8\text{ mm}$ trên cấu hình thực tế) với bề rộng nét mực tiêu chuẩn chỉ $0{,}5\text{–}2{,}0\text{ mm}$. Ở trạng thái vươn cần, độ đàn hồi tập trung tại hộp giảm tốc, mặt bích gá và khớp nối cơ khí tạo thành một hệ dao động đa bậc tự do có hệ số cản kết cấu rất nhỏ ($\zeta \approx 0{,}035$). Bất kỳ kích thích nào có thành phần tần số trùng với các mode dao động thấp ($7{,}9\text{–}26\text{ Hz}$) hoặc kích thích nội tại từ động cơ bước lai và sai số truyền động hộp số đều gây rung dư kéo dài gần $1\text{ s}$ sau khi dừng và làm sai lệch đường bao chữ viết tới nhiều milimét.

Do hệ thống truyền động của đồ án kết hợp đồng thời $3$ cơ cấu cơ khí khác bản chất (bàn xoay hành tinh 1 cấp `GT85C`, hành tinh 2 cấp `SD64`, hộp số sóng đàn hồi `CSF-17-100-2UH` và `HPG-14A`) điều khiển bởi driver bước vòng kín `HBS57` (vòng FOC nội $20\text{ kHz}$), bài toán triệt rung không thể giải quyết bằng phương pháp thử – sai kinh nghiệm. Nghiên cứu cần xây dựng mô hình động lực học chính xác từ dữ liệu CAD thực tế và datasheet chính hãng, lý giải tận gốc nguyên nhân vật lý của từng hiện tượng thực nghiệm, từ đó chọn giải pháp chống rung tối ưu vừa bền vững trước sai lệch tần số theo tư thế, vừa đủ gọn nhẹ để chạy thời gian thực ở $1\text{ kHz}$ trên `STM32H723ZGT6`.

---

## 1.2. Đặc tả kết cấu vật lý thật và thông số phần cứng chính hãng

### 1.2.1. Cấu trúc khối lượng, quán tính và độ cứng quy đổi 6 khớp

Mô hình cơ khí chuẩn của robot (`canh_tay_robot_6dof.SLDASM` / `thong_so_robot_ctay_rb_new5.json`) gồm đúng **$29$ chi tiết vật lý** với tổng khối lượng **$17{,}9933\text{ kg}$**: đế cố định Link 0 nặng $1{,}2641\text{ kg}$ và $6$ khâu chuyển động Link 1..6 nặng $16{,}7292\text{ kg}$ (gồm $15$ chi tiết gia công hợp kim nhôm **Al 6061-T6** có $\rho = 2700\text{ kg/m}^3$, $E = 68{,}9\text{ GPa}$, $\nu = 0{,}33$, $\sigma_y = 276\text{ MPa}$, nặng $5{,}2213\text{ kg}$; và $14$ thiết bị mua ngoài nặng $12{,}7720\text{ kg}$). Sai số khớp nối hình học giữa tọa độ TCP trên CAD và mô hình Denavit–Hartenberg hiệu chuẩn đạt $0{,}00676\text{ mm}$, và sai số bảo toàn tính thụ động ma trận Coriolis đạt $1{,}322 \times 10^{-12}\text{ W}$.

Tại mỗi khớp $i$, độ cứng xoắn tổng hiệu dụng $K_{\text{eff},i}$ được xác định từ $3$ phần tử đàn hồi mắc nối tiếp gồm hộp giảm tốc ($K_{\text{gb},i}$), cụm mặt bích – gá lắp cơ khí ($K_{\text{flange},i}$) và độ cứng điện từ quy đổi đầu ra của động cơ ($K_{\text{em},i} = N_i^2 N_r \tau_{h,i}$):

$$
\frac{1}{K_{\text{eff},i}} = \frac{1}{K_{\text{gb},i}} + \frac{1}{K_{\text{flange},i}} + \frac{1}{K_{\text{em},i}} \tag{1.1}
$$

Bảng 1.1 tổng hợp đầy đủ các thông số cơ lý, quán tính, độ cứng tổng và tỉ số lệch quán tính $r_{J,i} = M_{ii}(q) / J_{\text{arm},i}$ được trích xuất trực tiếp từ mô-đun động lực học 6-DOF (`01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc/bang_thong_so_6khop.csv`).

**Bảng 1.1: Thông số khối lượng, quán tính, độ cứng nối tiếp và tỉ số lệch quán tính 6 khớp robot 6-DOF**

| Khớp | Khối lượng khâu $m_i$ (kg) | Tỉ số $N_i$ | $J_{\text{arm},i}$ ($\text{kg}\cdot\text{m}^2$) | $M_{ii}$ Home / Viết / Duỗi ($\text{kg}\cdot\text{m}^2$) | Tỉ số lệch quán tính $r_{J,i}$ (Viết / Duỗi) | $K_{\text{gb}}$ / $K_{\text{eff}}$ ($\text{Nm/rad}$) | Cản $b_i$ ($\text{Nms/rad}$) / Ma sát $\tau_c$ ($\text{Nm}$) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** | 7,5042 | 18 | 0,018050 | 0,8026 / 1,1236 / 2,6636 | **62,25 / 147,57** | 12.000 / **6.673,2** | 1,85 / 0,48 |
| **J2** | 1,0470 | 70 | 0,346920 | 1,3877 / 1,1926 / 2,3113 | 3,44 / 6,66 | 48.129 / **12.871,0** | 4,20 / 1,85 |
| **J3** | 4,7463 | 100 | 0,597000 | 0,5202 / 0,5391 / 0,5202 | 0,90 / 0,87 | 11.500 / **8.388,8** | 3,10 / 1,42 |
| **J4** | 2,3141 | 33 | 0,056628 | 0,0214 / 0,0207 / 0,0214 | 0,37 / 0,38 | 4.700 / **3.881,0** | 0,68 / 0,36 |
| **J5** | 1,0767 | 21 | 0,022932 | 0,0106 / 0,0106 / 0,0106 | 0,46 / 0,46 | 4.700 / **3.560,0** | 0,32 / 0,24 |
| **J6** | 0,0409 | 1 | 0,000028 | 0,00003 / 0,00003 / 0,00003 | 0,07 / 0,07 | $\infty$ / **59,21** | 0,015 / 0,012 |

> [!IMPORTANT] Phát hiện vật lý cốt lõi về khớp đế K1 từ Bảng 1.1
> Tỉ số lệch quán tính $r_{J,1} = M_{11}/(N_1^2 J_{m,1})$ tại khớp đế K1 tăng vọt từ **$44{,}46$** (tư thế Home) lên **$62{,}25$** (tâm vùng viết) và chạm ngưỡng cực đoan **$147{,}57$** khi duỗi cần cực đại ($R = 714\text{ mm}$), vượt xa ngưỡng ổn định $5\text{–}10$ của hệ truyền động servo! Trong khi đó, phép kiểm chứng ngược $J_{\text{in},i} = J_{\text{arm},i}/N_i^2$ khớp chặt chẽ với datasheet rotor của cả $6$ động cơ (`520`, `690`, `480 + 79 wave generator`, `280 g·cm²`).

### 1.2.2. Bảng thông số phần cứng đối chiếu từ Datasheet nhà sản xuất

Toàn bộ thông số cơ – điện của hộp giảm tốc, động cơ bước vòng kín, driver `HBS57` và vi điều khiển `STM32H723ZGT6` đã được đối chiếu trực tiếp từ catalog nhà sản xuất (Harmonic Drive LLC/SE, Li-Ming, ServoBox, YAKO, Rtelligent, JMC, Leadshine, STMicroelectronics) tại Bảng 1.2 và Bảng 1.3.

**Bảng 1.2: Thông số kỹ thuật chính hãng của 5 hộp giảm tốc và trục truyền động trực tiếp J6**

| Khớp | Mã hiệu chuẩn (Hãng) | Kết cấu & Tỉ số | Độ cứng xoắn Datasheet ($\text{Nm/rad}$) | Khe hở / Lost Motion ($\text{arcmin}$) | Mô-men định mức / Đỉnh lặp / Tức thời ($\text{Nm}$) | Hiệu suất $\eta$ (%) |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: |
| J1 | Li-Ming **GT85C** | Bàn xoay hành tinh 1 cấp DIN 6 + bạc đạn chéo ($18:1$) | $\sim 1{,}2\times 10^4$ (kèm bích $K_{\text{eff}}=6{,}67\times 10^3$) | Backlash $\le 1$; Lost $\le 2$ | Tải cao, lặp lại $\pm 10\text{ arcsec}$ | $> 98\%$ |
| J2 | ServoBox **SD64** | Hành tinh răng nghiêng 2 cấp mặt bích ($70:1$) | $3{,}78\text{–}5{,}16\times 10^4$ ($11\text{–}15\text{ Nm/}'$) | P0 $\le 5$; P1 $\le 7\text{–}9$; P2 $\le 9\text{–}12$ | Theo khung 64 mm (mô phỏng $128\text{ Nm}$) | $\ge 94\%$ |
| J3 | Harmonic **CSF-17-100-2UH** (lõi `-2XH`) | Sóng biến dạng vỏ kín + bạc đạn chéo ($100:1$, $0{,}68\text{ kg}$) | $K_1=1{,}0\times 10^4$ ($T\le 3{,}9$); $K_2=1{,}4\times 10^4$ ($T\le 12$); $K_3=1{,}6\times 10^4$ | Backlash $0$; Lost $\le 1{,}5$ | $T_N=24$ / $T_A=39$ / $T_R=54$ / $T_M=108$ | $85\text{–}90\%$ |
| J4 | Harmonic **HPG-14A-33** | Hành tinh vòng đàn hồi ($33:1$, $0{,}8\text{ kg}$) | $K_1 = 0{,}47\times 10^4$; $K_m = 3{,}0\times 10^4$ | $< 3$ (BL3) / $< 1$ (BL1) | $T_N=10$ / $T_A=20$ / $T_R=30$ / $T_M=63$ | $\ge 90\%$ |
| J5 | Harmonic **HPG-14A-21** | Hành tinh vòng đàn hồi ($21:1$, $0{,}8\text{ kg}$) | $K_1 = 0{,}47\times 10^4$; $K_m = 3{,}0\times 10^4$ | $< 3$ (BL3) / $< 1$ (BL1) | $T_N=8{,}8$ / $T_A=17$ / $T_R=30$ / $T_M=63$ | $\ge 90\%$ |
| J6 | Direct Drive | Truyền thẳng trục $\varnothing 8\text{ mm}$ ($1:1$) | Điện từ $K_{\text{em}} = 60\text{ Nm/rad}$ | $0$ | Theo động cơ ($1{,}2\text{ Nm}$) | $100\%$ |

**Bảng 1.3: Thông số động cơ bước vòng kín, Driver HBS57, STM32H723ZGT6 và chuẩn an toàn**

| Thành phần | Mã hiệu / Cấu hình | Thông số điện – cơ chuẩn Datasheet | Đặc tính động lực học & An toàn |
| :--- | :--- | :--- | :--- |
| Động cơ J1 | YAKO **YK257EC80E1** | NEMA 23, $T_h = 2{,}2\text{ Nm}$, $I = 5\text{ A}$, $R = 0{,}40\ \Omega$, $L = 2{,}0\text{ mH}$, $J_r = 520\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1000\text{ PPR}$ ($4000\text{ CPR}$ quadrature ×4), bước $1{,}8^\circ$ |
| Động cơ J2 | Rtelligent **60AM30ED** | NEMA 24, $T_h = 3{,}0\text{ Nm}$, $I = 5\text{ A}$, $R = 0{,}50\ \Omega$, $L = 2{,}2\text{ mH}$, $J_r = 690\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1000\text{ PPR}$ ($4000\text{ CPR}$), chịu tải trọng lực vai |
| Động cơ J3..J5 | JMC **57J1880EC-1000** | NEMA 23, $T_h = 2{,}0\text{ Nm}$, $I = 5\text{ A}$, $R = 0{,}36\ \Omega$, $L = 0{,}7\text{–}1{,}4\text{ mH}$, $J_r = 480\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1000\text{ PPR}$ ($4000\text{ CPR}$), tương đương họ `57HSE2.2N/3N` |
| Động cơ J6 | YAKO **YK257EC56E1** | NEMA 23, $T_h = 1{,}2\text{ Nm}$, $I = 4\text{–}5\text{ A}$, $R = 0{,}43\ \Omega$, $L = 1{,}4\text{–}1{,}8\text{ mH}$, $J_r = 280\text{ g}\cdot\text{cm}^2$ | Đĩa quang $1000\text{ PPR}$ ($4000\text{ CPR}$), dẫn động trực tiếp $1:1$ |
| Driver 6 trục | Leadshine **HBS57** | DSP 32-bit, nguồn $16\text{–}70\text{ VDC}$ (chạy thực $45\text{–}54\text{ VDC}$), đỉnh $8\text{ A}$, xung max $200\text{ kHz}$ | Vòng FOC nội $50\ \mu\text{s}$ ($20\text{ kHz}$); DIP `4000 PPR`: `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`; mô-men phẳng tới $500\text{ RPM}$, định mức $1000\text{ RPM}$ |
| Vi điều khiển | **STM32H723ZGT6** | ARM Cortex-M7 $550\text{ MHz}$, DP-FPU, L1 Cache $32+32\text{ KB}$, $564\text{ KB}$ SRAM ECC ($64\text{ KB}$ ITCM / $128\text{ KB}$ DTCM) | Tăng tốc phần cứng **CORDIC** & **FMAC**; $6$ Timer Quadrature Encoder (`TIM1..4, 23, 24`); phát xung `TIM8 + DMA1 → BSRR` không jitter |
| An toàn & HMI | **ISA-101** & **ISO 13849 PL d** | HMI trung tính tương phản cao (`#f8fafc`/`#0f172a`), duy nhất `STOP` đỏ `#dc2626` | Phanh từ $24\text{ VDC}$ Fail-Safe `PB14` (kéo xuống $10\text{ k}\Omega$) + Watchdog `200 ms` độc lập phần mềm |

---

## 1.3. Chẩn đoán minh bạch 8 nhóm sai lệch thông số (DISC-01 đến DISC-08)

Kiểm toán chéo toàn dự án (`00_chuan_thong_so_va_bo_cuc.json`) phát hiện $8$ điểm sai khác giữa bản nháp cũ (`bản nháp.docx`), hồ sơ CAD (`new5.json`), mã nguồn Python (`thong_so_robot.py`) và datasheet hãng, được công khai chuẩn hóa tại Bảng 1.4.

**Bảng 1.4: Danh mục 8 nhóm sai lệch thông số đã kiểm toán và quy chuẩn thống nhất cho mô phỏng dao động**

| Mã | Mức độ | Sai lệch phát hiện qua kiểm toán chéo | Quy chuẩn thống nhất áp dụng trong chuyên đề |
| :---: | :---: | :--- | :--- |
| **DISC-01** | Cao | 3 bộ DH song song: bản nháp cũ (`130/320/360/136 mm`), CAD `new5` (`131/330/365/258,615 mm`), đo hiệu chuẩn thực tế (`134/330/373/258,0 mm`); docstring dòng 274 `thong_so_robot.py` ghi sót số CAD cũ. | Dùng bộ đo thực tế `d=(134, 0, 0, 373, 0, 258)`, `a=(55, 330, 0, 0, 0, 0) mm` (`cad_to_dh_err = 0,00676 mm`); bỏ bộ `136 mm` cũ. |
| **DISC-02** | Cao | Nhầm lẫn $1000\text{ PPR}$ quang vs $4000\text{ CPR}$ quadrature vs $400/4000$ vi bước STEP (Bảng 2.2 bản nháp tính theo $400\text{ PPR}$). | Chốt chuẩn **$4000\text{ STEP/vòng}$** khớp $1:1$ Encoder $4000\text{ CPR}$, đồng thời đối chiếu định lượng cả $5$ mức `400..6400 PPR` tại Chương 3. |
| **DISC-03** | Cao | `tau_limit_nm` trong JSON/code (J3 `110 Nm`, J4 `41,5 Nm`, J5 `26,5 Nm`) vượt ngưỡng $T_N / T_R$ datasheet (`CSF-17`: $T_N=24$, $T_R=54$, $T_M=108\text{ Nm}$). | Phân biệt rõ trần bão hòa động cơ quy đổi trong MuJoCo với ngưỡng bền cơ học $T_N / T_R$ bắt buộc tuân thủ khi vận hành thật. |
| **DISC-04** | Cao | Ở $4000\text{ PPR}$, trần DDA $50\text{ kHz}$ giới hạn tốc độ ở $12{,}5\text{ rps}$ ($750\text{ RPM}$, J3 $45^\circ/\text{s}$), thấp hơn J3 mặc định $13{,}9\text{ rps}$ ($55{,}6\text{ kHz}$); preset cũ `50/125 rps` (`7500 RPM`) phi vật lý. | Áp dụng đúng trần DDA $12{,}5\text{ rps}$ (`50 kHz`) hoặc PVT $50\text{ rps}$ (`200 kHz`) và vùng an toàn nguồn $45\text{–}54\text{ VDC}$. |
| **DISC-05** | Trung bình | Giới hạn khớp $q_2$: `[30°, 130°]` (robot thật), `[0°, 150°]` (bản nháp), `[-90°, 90°]` (MuJoCo tương đối quanh `theta_cad_offset`). | Chuẩn hóa trên hệ góc DH thực tế $q_2 \in [30^\circ, 130^\circ]$, $q_3 \in [-60^\circ, 90^\circ]$ kèm công thức quy đổi $q_{\text{DH}} = q_{\text{CAD}} + \theta_{\text{offset}}$. |
| **DISC-06** | Trung bình | Khác biệt giữa `HARMONIC_F_NOM_HZ = 16,60 Hz`, bản nháp (`6,56 / 7,92 Hz`) và mô hình 6-DOF đầy đủ có $K_{\text{eff}}$ nối tiếp (`7,96–13,56 Hz`). | Phân tách rõ: `16,60 Hz` là tần số cục bộ khớp J3 (`CSF-17` vùng $K_1\text{–}K_2$: `15,06–17,82 Hz`), còn `7,96–13,56 Hz` là Mode 1 toàn cánh tay 6-DOF theo tư thế. |
| **DISC-07** | Trung bình | `new5.json` ghi nhầm mã hộp số J4 là `HPG-14A-11 (1:33)`; K3 là bản `-2UH` ($0{,}68\text{ kg}$), một số chỗ ghi `-2XH`. | Chuẩn hóa tên đúng **HPG-14A-33** cho J4 và **CSF-17-100-2UH** (lõi chung `-2XH`) cho J3. |
| **DISC-08** | Thấp | CAD `new5` có $29$ chi tiết ($2$ cụm phanh $0{,}4\text{ kg}$, tổng $17{,}9933\text{ kg}$), bản nháp ghi $24$ chi tiết và PCB 4 lớp cũ $212\times 158\text{ mm}$. | Thống nhất $29$ chi tiết ($17{,}9933\text{ kg}$) theo CAD `new5.json` và đối chiếu trực tiếp nhánh firmware `lqr_enocder`. |

---

## 1.4. Hiện tượng dao động thực nghiệm trên mô hình thật (Rung lắc K1 & Kêu "ặc ặc" K2/K3)

Thực nghiệm vận hành ban đầu trên mô hình thật ghi nhận rõ hai nhóm biểu hiện cơ học:
- **Rung lắc ngang biên độ lớn ở khớp đế K1:** Khi cánh tay quay quanh trục đứng $Z_0$ ở trạng thái vươn ra bàn viết, thân máy lắc mạnh lúc khởi động và dao động dư kéo dài gần $1\text{ s}$ sau khi dừng. Nguyên nhân gốc đến từ độ lệch quán tính khổng lồ $r_{J,1} = 62{,}25\text{–}147{,}57$ đi cùng độ cứng nối tiếp thấp ($K_{\text{eff},1} = 6\,673{,}2\text{ Nm/rad}$), kéo tần số riêng xoay thân xuống còn $7{,}96\text{–}12{,}25\text{ Hz}$ và tần số cộng hưởng bước tụt xuống $18{,}35\text{–}28{,}12\text{ Hz}$.
- **Hiện tượng kêu "ặc ặc" và gằn cơ khí ở khớp vai K2 và khớp khuỷu K3:** Khi di chuyển chậm ở tốc độ viết thư pháp ($1\text{–}3{,}5^\circ/\text{s}$) hoặc tăng – giảm tốc đột ngột, K2 và K3 phát ra tiếng gằn nhịp lặp rất rõ. Bốn cơ chế cộng hưởng gây ra hiện tượng này gồm: (1) tần số cộng hưởng bước $f_0$ của K2 ($109{,}97\text{ Hz}$) và K3 ($149{,}32\text{ Hz}$) rơi trúng tâm dải cộng hưởng trung tần $80\text{–}200\text{ Hz}$ đúng tại tốc độ khớp $1{,}0\text{–}3{,}4^\circ/\text{s}$, khuếch đại cực mạnh khi chạy vi bước thô $400\text{ PPR}$ (gợn mô-men tới $38{,}27\%\,T_h$); (2) va đập khe hở $7\text{ arcmin}$ của hộp số 2 cấp `SD64` ở K2 kết hợp hiệu ứng trượt – dính (Stick-Slip) do ma sát tĩnh $\tau_s = 2{,}96\text{ Nm} > \tau_c = 1{,}85\text{ Nm}$; (3) sóng hài sai số truyền động động học KTE bậc $2\times$ và $4\times$ trên `CSF-17-100` (K3) đánh trúng Mode 2 ($14{,}54\text{ Hz}$) và Mode 3 ($25{,}79\text{ Hz}$); và (4) xung độ giật (jerk) từ quy luật hình thang hoặc truyền lệnh gián đoạn.

---

# CHƯƠNG 2: CƠ SỞ LÝ THUYẾT MÔ HÌNH HÓA DAO ĐỘNG VÀ PHƯƠNG PHÁP CHỐNG RUNG

## 2.1. Mô hình khớp đàn hồi 2 khối lượng (Spong) và độ cứng phi tuyến 3 đoạn hộp số sóng

Theo mô hình khớp đàn hồi kinh điển của **Spong (1987)**, mỗi khớp quay thứ $i$ được mô tả bằng hai tọa độ độc lập: góc quay phía khâu tải $q_i$ và góc quay trục động cơ quy đổi về đầu ra $\theta_i = \theta_{m,i}/N_i$, liên kết qua độ cứng xoắn tổng $K_{j,i}$ và giảm chấn kết cấu $D_{j,i}$:

$$
J_L \ddot{q} + D_L \dot{q} + K_j (q - \theta) + D_j (\dot{q} - \dot{\theta}) = -\tau_{\text{ext}} \tag{2.1}
$$

$$
J_{m,\text{ref}} \ddot{\theta} + B_{m,\text{ref}} \dot{\theta} - K_j (q - \theta) - D_j (\dot{q} - \dot{\theta}) = N \eta \tau_m \tag{2.2}
$$

Hệ (2.1)–(2.2) đặc trưng bởi hai tần số: tần số phản cộng hưởng khi trục động cơ bị giữ cứng ($f_{ar}$) và tần số cộng hưởng tự do 2 khối lượng ($f_r$):

$$
f_{ar} = \frac{1}{2\pi}\sqrt{\frac{K_j}{J_L}}, \qquad f_r = \frac{1}{2\pi}\sqrt{K_j\left(\frac{1}{J_L} + \frac{1}{J_{m,\text{ref}}}\right)} = f_{ar}\sqrt{1 + r_J} \tag{2.3}
$$

Trên khớp khuỷu K3 dùng hộp số sóng **Harmonic Drive `CSF-17-100-2UH`**, đặc tuyến mô-men xoắn đàn hồi $\tau_{\text{el}}(\Delta\varphi)$ với $\Delta\varphi = \theta - q$ tuân theo quy luật phi tuyến 3 đoạn đối xứng kèm trễ năng lượng (hysteresis):

$$
\tau_{\text{el}}(\Delta\varphi) = \begin{cases} K_1 \Delta\varphi, & |\Delta\varphi| \le \varphi_1 \\[4pt] \operatorname{sgn}(\Delta\varphi)\left[T_1 + K_2(|\Delta\varphi| - \varphi_1)\right], & \varphi_1 < |\Delta\varphi| \le \varphi_2 \\[4pt] \operatorname{sgn}(\Delta\varphi)\left[T_2 + K_3(|\Delta\varphi| - \varphi_2)\right], & |\Delta\varphi| > \varphi_2 \end{cases} \tag{2.4}
$$

trong đó theo datasheet chính hãng: $T_1 = 3{,}9\text{ Nm}$, $K_1 = 1{,}0\times 10^4\text{ Nm/rad}$ ($\varphi_1 = 0{,}39\text{ mrad}$), $T_2 = 12{,}0\text{ Nm}$, $K_2 = 1{,}4\times 10^4\text{ Nm/rad}$ ($\varphi_2 = 0{,}97\text{ mrad}$), và $K_3 = 1{,}6\times 10^4\text{ Nm/rad}$.

---

## 2.2. Phương trình Euler–Lagrange 6-DOF/12-DOF, bài toán trị riêng và chỉ số MAC

Mở rộng mô hình Spong cho toàn bộ tay máy 6 bậc tự do với véc-tơ tọa độ khâu $q \in \mathbb{R}^6$ và véc-tơ tọa độ rotor quy đổi $\theta \in \mathbb{R}^6$, áp dụng phương trình Euler–Lagrange thu được hệ động lực học ghép nối $12$ bậc tự do ($24$ trạng thái):

$$
M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + D_L \dot{q} + \tau_f(\dot{q}) + K_j (q - \theta) + D_j (\dot{q} - \dot{\theta}) = 0 \tag{2.5}
$$

$$
J_m \ddot{\theta} + B_m \dot{\theta} - K_j (q - \theta) - D_j (\dot{q} - \dot{\theta}) = \tau_m \tag{2.6}
$$

Tuyến tính hóa phương trình (2.5) quanh tư thế làm việc $q_0$ (với $\delta q = q - q_0$, $K_{\text{eff}}(q_0) = K_j + \left.\frac{\partial G}{\partial q}\right|_{q_0}$) và đặt $\delta q(t) = \phi e^{j\omega t}$ dẫn về **bài toán trị riêng tổng quát**:

$$
\left(K_{\text{eff}}(q_0) - \omega_k^2 M(q_0)\right)\phi_k = 0, \qquad f_k(q_0) = \frac{\omega_k(q_0)}{2\pi}, \qquad k = 1, \dots, 6 \tag{2.7}
$$

Tỉ trọng động năng modal của khớp $j$ trong dạng dao động riêng thứ $k$ (Modal Kinetic Energy – MKE) và mức độ tương quan dạng dao động giữa hai cấu hình khác nhau (Modal Assurance Criterion – MAC) được xác định bởi:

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
f_{0,i} = \frac{1}{2\pi}\sqrt{\frac{N_r \tau_{h,i}}{J_{r,i} + M_{ii}(q)/N_i^2}} \tag{2.11}
$$
Khi tần số xung bước trùng $f_0$ hoặc bán hài $f_0/2$ (đặc biệt trong dải trung tần $80\text{–}200\text{ Hz}$), độ gợn mô-men bước dạng răng cưa $\Delta\tau_{\text{step}} \approx T_h \sin(\pi / m_{\mu})$ (với $m_{\mu} = \text{PPR}/200$ là hệ số vi bước) kích thích rung động dữ dội. Tăng vi bước từ $400\text{ PPR}$ ($m_\mu = 2$) lên $4000\text{ PPR}$ ($m_\mu = 20$) làm giảm biên độ gợn mô-men đi $9{,}74$ lần ($\approx -19{,}78\text{ dB}$).

2. **Sóng hài sai số truyền động động học KTE** của hộp số sóng Harmonic Drive và hành tinh theo góc trục motor $\theta_m$:
$$
\theta_{\text{KTE}}(\theta_m) = A_1 \sin(2\theta_m + \varphi_1) + A_2 \sin(4\theta_m + \varphi_2) \tag{2.12}
$$
kích thích các bậc $2\times$ và $4\times$ tốc độ quay trục motor $f_m$ (cộng bậc từ trường $50\times$ và bước đủ $200\times$ trên biểu đồ Campbell).

3. **Vùng chết khe hở hộp số (`SD64`, `HPG-14A`, `GT85C`) và ma sát động học Stribeck/LuGre:**
$$
\tau_{\text{bl}}(\Delta\varphi, \Delta\dot{\varphi}) = \begin{cases} K_j(\Delta\varphi - \alpha_b) + D_j \Delta\dot{\varphi}, & \Delta\varphi > \alpha_b \\ 0, & |\Delta\varphi| \le \alpha_b \\ K_j(\Delta\varphi + \alpha_b) + D_j \Delta\dot{\varphi}, & \Delta\varphi < -\alpha_b \end{cases} \tag{2.13}
$$

$$
\dot{z}_i = \dot{q}_i - \frac{\sigma_{0,i}\,|\dot{q}_i|}{g_i(\dot{q}_i)} z_i, \qquad g_i(\dot{q}_i) = \tau_{c,i} + (\tau_{s,i} - \tau_{c,i})\exp\!\left[-\left(\frac{\dot{q}_i}{v_{s,i}}\right)^2\right], \qquad \tau_{f,i} = \sigma_{0,i} z_i + \sigma_{1,i}\dot{z}_i + b_i \dot{q}_i \tag{2.14}
$$

---

## 2.5. Lý thuyết tạo dạng xung khử rung dư (Input Shaping: ZV, ZVD, EI, 2-Mode)

Input Shaping (Singer & Seering, 1990) thực hiện tích chập lệnh gốc $r(t)$ với chuỗi xung chuẩn hóa $S(t) = \sum_{i=1}^{N_p} A_i\delta(t - t_i)$ ($\sum A_i = 1$, $A_i > 0$, $t_1 = 0$). Với hệ số tắt dần nửa chu kỳ $K = \exp\left(\frac{-\zeta\pi}{\sqrt{1-\zeta^2}}\right)$ và chu kỳ tắt dần $T_d = \frac{2\pi}{\omega_n\sqrt{1-\zeta^2}}$, **hàm độ nhạy rung dư** được định nghĩa bởi:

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
- **EI – Extra-Insensitive (3 xung, dung sai $V_{\text{tol}} = 5\%$, trễ $1{,}0\,T_d$, dải bền vững $\sim 41\%$):**
$$
A_1 \approx \frac{1+V_{\text{tol}}}{4} + 0{,}800\zeta + 1{,}233 V_{\text{tol}}\zeta, \quad A_3 \approx \frac{1+V_{\text{tol}}}{4} - 0{,}832\zeta + 1{,}415 V_{\text{tol}}\zeta, \quad A_2 = 1 - A_1 - A_3 \tag{2.18}
$$
- **2-Mode Convolved Shaper ($S_{12} = S_1 * S_2$):** Tích chập trực tiếp $2$ bộ tạo dạng thành phần tạo thành chuỗi $4$ xung (`ZV*ZV`) hoặc $9$ xung (`ZVD*ZVD`) triệt đồng thời hai tần số riêng $f_{n1}$ và $f_{n2}$.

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

Mô hình động lực học 6-DOF/12-DOF được xây dựng trực tiếp từ ma trận khối lượng và ten-xơ quán tính CAD `new5.json`, kiểm chứng qua $4$ tư thế chuẩn (`Home`, `Tâm vùng viết`, `Duỗi cực đại`, `Thu gọn`). Hình 3.1 trình bày sơ đồ khối lượng – độ cứng 2 khối Spong, phân rã tỉ trọng độ cứng nối tiếp giữa hộp số / mặt bích / điện từ và mức độ chênh lệch quán tính cực đoan tại khớp K1.

![Hình 3.1: Mô hình khớp đàn hồi 2 khối lượng Spong, phân bố độ cứng nối tiếp và tỉ số lệch quán tính 6 khớp](../tính toán, mô phỏng, kết quả/01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc/fig01_mo_hinh_2_khoi_spong_va_thong_so.png)

Giải phương trình siêu việt Euler–Bernoulli (2.10) cho hai khâu nhôm Al 6061-T6 chính thu được:
- **Khâu 2 (Cánh tay dưới, $L = 0{,}330\text{ m}$, $A = 11{,}751\text{ cm}^2$, $I = 74{,}523\text{ cm}^4$, $\mu = 7{,}811$):** Nghiệm $\lambda_1 = 0{,}7814$, tần số uốn riêng bậc 1 đạt **$f_{\text{beam},1} = 113{,}52\text{ Hz}$** (gấp $8{,}37$ lần Mode 1 tại Home), độ cứng góc tương đương $466\,785\text{ Nm/rad}$ $\Rightarrow$ thân nhôm chỉ đóng góp **$2{,}68\%$** tổng độ mềm đàn hồi.
- **Khâu 3 (Cẳng tay, $L = 0{,}373\text{ m}$, $A = 11{,}721\text{ cm}^2$, $I = 44{,}568\text{ cm}^4$, $\mu = 2{,}907$):** Nghiệm $\lambda_1 = 0{,}9884$, tần số uốn riêng bậc 1 đạt **$f_{\text{beam},1} = 110{,}08\text{ Hz}$**, độ cứng góc tương đương $246\,978\text{ Nm/rad}$ $\Rightarrow$ thân nhôm chỉ đóng góp **$3{,}29\%$** tổng độ mềm đàn hồi.

Như vậy, trên $96{,}7\%$ biến dạng đàn hồi của cánh tay tập trung tại hộp giảm tốc và bích gá khớp; sai lệch giữa mô hình 6-DOF và mô hình Spong đầy đủ 12-DOF (bao gồm $6$ mode rotor tần số cao $225{,}15\text{–}248{,}18\text{ Hz}$ và $7\,851\text{ Hz}$) nhỏ hơn **$0{,}974\%$** trên toàn bộ Mode 1–5.

---

## 3.2. Kết quả phân tích Modal 6 bậc tự do và hiện tượng hoán đổi dạng dao động (Mode Crossing)

Bảng 3.1 tổng hợp $6$ tần số dao động riêng, khớp chi phối chính (theo tỉ trọng động năng modal MKE) và sai lệch 12-DOF tại $4$ tư thế đại diện trong không gian làm việc (`02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/ket_qua_modal_6dof.json`).

**Bảng 3.1: Phổ 6 tần số dao động riêng (Hz) và khớp chi phối chính (MKE) tại 4 tư thế chuẩn**

| Tư thế (Góc khớp $q_1..q_6$ độ) | Tọa độ TCP (mm) | Mode 1 (Hz / MKE) | Mode 2 (Hz / MKE) | Mode 3 (Hz / MKE) | Mode 4 (Hz / J4) | Mode 5 (Hz / J5) | Mode 6 (Hz / J6) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Home** `(0, 90, 0, 0, -90, 0)` | `(428,0 ; 0 ; 206,0)` | **13,561** (J2: 70,9%, J3: 27,7%) | **14,489** (J1: 98,5%) | **27,608** (J3: 70,2%, J2: 27,9%) | 76,053 (97,4%) | 99,221 (97,4%) | 223,669 (100%) |
| **Tâm vùng viết** `(0, 70, -12, 0, -75, 0)` | `(408,8 ; 0 ; -0,3)` | **12,252** (J1: 99,7%) | **14,539** (J2: 66,9%, J3: 32,7%) | **25,790** (J3: 65,4%, J2: 32,7%) | 74,760 (95,5%) | 101,821 (94,9%) | 223,669 (100%) |
| **Duỗi cực đại** `(0, 30, 60, 0, -90, 0)` | `(713,8 ; 0 ; 41,0)` | **7,962** (J1: 99,9%) | **10,496** (J2: 76,9%, J3: 22,9%) | **44,646** (J3: 71,9%, J2: 22,1%) | 75,194 (96,5%) | 100,712 (93,4%) | 223,669 (100%) |
| **Thu gọn** `(0, 125, -55, 0, -70, 0)` | `(216,2 ; 0 ; 18,8)` | **19,095** (J3: 85,9%, J2: 12,9%) | **23,560** (J1: 98,4%) | **24,701** (J2: 86,0%, J3: 12,8%) | 74,825 (93,0%) | 99,469 (93,6%) | 223,669 (100%) |

![Hình 3.2: Phổ tần số dao động riêng 6 mode và véc-tơ dạng dao động riêng (Mode Shapes) tại 4 tư thế chuẩn](../tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig02_tan_so_rieng_6_mode_va_mode_shape.png)

Phân tích Bảng 3.1 và Hình 3.2 phát hiện ba quy luật động lực học trọng yếu:
1. **Hiện tượng hoán đổi mode (Mode Crossing):** Tại tư thế Home đứng cao, Mode 1 là dao động gật dọc trong mặt phẳng thẳng đứng (J2+J3 tại $13{,}561\text{ Hz}$), còn Mode 2 là dao động lắc ngang của khớp đế J1 ($14{,}489\text{ Hz}$). Khi cánh tay vươn xuống bàn viết, mô-men quán tính $M_{11}$ tăng vọt khiến **mode lắc ngang J1 tụt xuống trở thành Mode 1 thấp nhất ($12{,}252\text{ Hz}$, $99{,}74\%$ động năng tại J1)**, và tiếp tục giảm xuống **$7{,}962\text{ Hz}$** khi duỗi cực đại ($R = 713{,}8\text{ mm}$).
2. **Ghép cặp động lực học chặt J2–J3:** Mode 2 ($14{,}539\text{ Hz}$) là dao động đồng pha của cặp vai – khuỷu (J2 $66{,}89\%$ + J3 $32{,}72\%$), còn Mode 3 ($25{,}790\text{ Hz}$) là dao động ngược pha (J3 $65{,}39\%$ + J2 $32{,}71\%$). Các mode cổ tay Mode 4–6 ($74{,}8\text{–}223{,}7\text{ Hz}$) tách xa hoàn toàn khỏi băng thông nét chữ.
3. **Độ nhạy theo độ cứng phi tuyến `CSF-17-100` & Tải đầu bút:** Khi tải K3 tăng qua $3$ vùng độ cứng datasheet ($K_1 = 10\,000 \to K_2 = 14\,000 \to K_3 = 16\,000\text{ Nm/rad}$), Mode 1 (J1) hầu như bất biến ($12{,}251\text{–}12{,}252\text{ Hz}$), trong khi Mode 2 tăng từ $14{,}278 \to 14{,}846 \to 15{,}019\text{ Hz}$ và Mode 3 tăng từ $24{,}957 \to 27{,}044 \to 27{,}936\text{ Hz}$ ($+11{,}9\%$). Nếu lắp thêm tải phụ $0{,}5\text{ kg}$ tại cổ tay, Mode 1–3 giảm còn $11{,}77 / 13{,}64 / 23{,}56\text{ Hz}$ và Mode 4–6 tụt mạnh về $46{,}2\text{–}54{,}2\text{ Hz}$.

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

Kết quả Bảng 3.2 xác lập một tiêu chuẩn thiết kế cực kỳ quan trọng: trên mặt phẳng bàn viết thư pháp, tần số riêng Mode 1 biến thiên **$\pm 21{,}27\%$**. Do đó, mọi bộ lọc chống rung có dải bền vững hẹp như ZV ($\pm 3{,}5\%$) chắc chắn sẽ thất bại khi ngòi bút đi từ mép gần ra mép xa bàn giấy; hệ thống bắt buộc dùng bộ tạo dạng bền vững ít nhất $\pm 20\%$ (EI 5%) hoặc cập nhật tần số động qua **hàm đại diện 10 hàm cơ sở lượng giác** $\Phi(q_2, q_3) = [1, \cos q_2, \sin q_2, \cos q_3, \sin q_3, \cos(q_2+q_3), \sin(q_2+q_3), \cos^2 q_2, \cos^2 q_3, \cos q_2\cos q_3]$ (đạt độ chính xác ấn tượng $\text{RMSE}(f_1) = 0{,}3404\text{ Hz}$ để tính trực tiếp trên `STM32H723`).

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

| Vi bước (PPR) | Độ phân giải J1 / J2 / J3 (°/xung) | Lượng tử TCP tại J1 ($R=410\text{ mm}$) | Gợn mô-men bước (% $T_h$ / dB) | Trần tốc độ DDA 50 kHz / PVT 200 kHz (rps) | Tỉ lệ vs Encoder 4000 CPR | Đánh giá lựa chọn |
| :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 400 | 0,0500 / 0,0129 / 0,0090 | 357,79 µm | 38,27% / 0,00 dB | 125,0 / 500,0 | 0,10 : 1 | **KHÔNG DÙNG:** Bước thô $0{,}9^\circ$, kích mạnh tiếng "ặc ặc" |
| 800 | 0,0250 / 0,0064 / 0,0045 | 178,90 µm | 19,51% / −5,85 dB | 62,5 / 250,0 | 0,20 : 1 | Còn gợn bước lớn ở tốc độ viết chậm |
| 1600 | 0,0125 / 0,0032 / 0,0023 | 89,45 µm | 9,80% / −11,83 dB | 31,25 / 125,0 | 0,40 : 1 | Tốt vòng hở nhưng lệch tỉ lệ 0,4:1 với Encoder |
| **4000** | **0,0050 / 0,0013 / 0,0009** | **35,78 µm** | **3,93% / −19,78 dB** | **12,5 / 50,0** | **1,00 : 1** | **TỐI ƯU CHỌN:** Giảm ~20 dB gợn bước, khớp 1:1 Encoder |
| 6400 | 0,0031 / 0,0008 / 0,0006 | 22,36 µm | 2,45% / −23,86 dB | 7,81 / 31,25 | 1,60 : 1 | Dư độ phân giải, bóp trần tốc độ DDA xuống 469 RPM |

### 3.4.2. Giải thích định lượng 100% hiện tượng rung lắc K1 và kêu "ặc ặc" K2/K3

Mô phỏng động lực học phi tuyến tái hiện chính xác cả hai hiện tượng vật lý trên mô hình thật (Hình 3.5):

![Hình 3.5: Mô phỏng giải thích định lượng hiện tượng rung lắc K1 (khởi động/dừng), gằn stick-slip/backlash K2 và đỉnh cộng hưởng KTE K3](../tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png)

- **Lý giải rung lắc K1 (bước chuyển $25^\circ$, thời gian lệnh $458{,}5\text{ ms}$):** Tại tư thế tâm viết ($f_1 = 12{,}27\text{ Hz}$, $M_{11} = 1{,}124\text{ kg}\cdot\text{m}^2$, $r_{J,1} = 62{,}25$), biên độ lắc TCP trong chuyển động đạt **$1{,}406\text{ mm}$**, rung dư sau khi dừng đạt **$0{,}767\text{ mm}$** và mất tới **$786\text{ ms}$** mới tắt về dưới $0{,}05\text{ mm}$. Tại tư thế duỗi cực đại ($f_1 = 7{,}97\text{ Hz}$, $r_{J,1} = 147{,}57$, $R = 714\text{ mm}$), biên độ lắc trong chuyển động vọt lên **$5{,}783\text{ mm}$** và thời gian rung dư kéo dài **$1{,}004\text{ s}$**!
- **Lý giải tiếng kêu "ặc ặc" K2 ($v_{\text{ref}} = 2{,}6^\circ/\text{s}$ — nằm trọn trong dải cấm `1,06–3,39 °/s`):** Khi chạy ở $400\text{ PPR}$ vòng hở, sự cộng hưởng giữa gợn bước $38{,}27\%\,T_h$, tần số $f_0 = 109{,}97\text{ Hz}$, ma sát Stribeck và khe hở $7\text{ arcmin}$ của `SD64` tạo ra **gợn vận tốc tới $14{,}38\%$** và **xung va đập mô-men đỉnh – đỉnh lên tới $15{,}13\text{ Nm}$** (gây tiếng "ặc ặc" đanh gọn trong thân hộp số). Khi chuyển sang **$4000\text{ PPR} + \text{LQR-Encoder}$**, gợn vận tốc giảm xuống còn **$0{,}79\%$** (**$-94{,}5\%$**) và va đập mô-men giảm còn **$0{,}92\text{ Nm}$** (**$-93{,}9\%$**), triệt tiêu hoàn toàn tiếng kêu cơ khí!
- **Lý giải cộng hưởng KTE trên K3 (`CSF-17-100`, quét tốc độ):** Đỉnh cộng hưởng KTE $2\times$ kích Mode 2 ($14{,}54\text{ Hz}$) xuất hiện đúng tại tốc độ khớp **$26{,}1^\circ/\text{s}$** ($7{,}25\text{ rps}$), gây rung TCP đạt **$0{,}822\text{ mm}$** ở `400 PPR` và vẫn giữ nguyên **$0{,}820\text{ mm}$** ở `4000 PPR` vòng hở — chứng minh một kết luận kỹ thuật sắc bén: **chỉ tăng vi bước không thể khử được cộng hưởng KTE của Harmonic Drive**. Khi bổ sung **Biquad Notch + LQR-Encoder**, đỉnh cộng hưởng tại $26{,}1^\circ/\text{s}$ sụt từ $0{,}822\text{ mm}$ xuống chỉ còn **$0{,}063\text{ mm}$** (**$-92{,}33\%$**)!

---

# CHƯƠNG 4: SO SÁNH 7 PHƯƠNG ÁN CHỐNG RUNG, MÔ PHỎNG QUỸ ĐẠO THƯ PHÁP VÀ THÔNG SỐ NHÚNG STM32H723

## 4.1. Đường cong độ nhạy rung dư và đối chiếu toàn diện 7 phương án chống rung (PA1–PA7)

Để chọn cấu hình điều khiển tối ưu triển khai lên `STM32H723ZGT6`, $7$ phương án từ đơn giản đến kết hợp vòng kín (**PA1..PA7**) được đánh giá trên cùng một bài kiểm tra chuẩn: góc di chuyển $25^\circ$, $v_{\max} = 75^\circ/\text{s}$, $a_{\max} = 600^\circ/\text{s}^2$, $j_{\max} = 5200^\circ/\text{s}^3$, $R = 409\text{ mm}$, tần số danh định $f_{n1} = 12{,}252\text{ Hz}$, $f_{n2} = 14{,}539\text{ Hz}$, $\zeta = 0{,}035$, kiểm thử đồng thời ở điều kiện danh định ($0\%$) và lệch tần số khắc nghiệt **$-20\%$ và $+20\%$** (phủ sát biến thiên $\pm 21{,}27\%$ trên mặt phẳng bàn viết). Đường cong độ nhạy $V(\omega,\zeta)$ và đồ thị đối chiếu toàn diện được thể hiện tại Hình 4.1, Hình 4.2 và Bảng 4.1 (`04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/ket_qua_so_sanh_chong_rung.json`).

![Hình 4.1: Đường cong độ nhạy rung dư V(ω, ζ) của các bộ tạo dạng xung ZV, ZVD, EI (5%) và 2-Mode ZVD](../tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig06_duong_cong_do_nhay_zv_zvd_ei_2mode.png)

![Hình 4.2: Đối chiếu toàn diện 7 phương án chống rung (PA1–PA7) về biên độ rung dư, độ bền vững ±20%, thời gian xác lập và tải CPU STM32H723](../tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig07_so_sanh_toan_dien_7_phuong_an.png)

**Bảng 4.1: Bảng đối chiếu định lượng 7 phương án chống rung (PA1–PA7) dưới sai lệch tần số 0% và ±20%**

| Mã | Phương án chống rung | Thời gian lệnh (ms) | Rung dư danh định (mm / giảm %) | Rung dư xấu nhất ±20% (mm / giảm %) | Sai số tĩnh (mm) | Xác lập ±0,05 mm (0% / ±20%, ms) | Dải bền vững 5% (%) | WCET STM32H723 (µs / % CPU) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| PA1 | Hình thang (Không lọc) | 456,5 | 0,7217 (0,0%) | 1,0883 (0,0%) | 0,0013 | 972,0 / 1600,0 | 0,0 | 0,45 / 0,045% |
| PA2 | S-Curve 7 pha (Jerk) | 562,5 | 0,2579 (−64,3%) | 0,1761 (−75,6%) | 0,0056 | 1026,5 / 1026,5 | 0,0 | 1,15 / 0,115% |
| PA3 | ZV Shaper (2 xung) | 496,5 | 0,1238 (−82,9%) | 0,3224 (−55,3%) | 0,0048 | 1038,0 / 1600,0 | 7,0 | 0,85 / 0,085% |
| PA4 | ZVD Shaper (3 xung) | 536,0 | 0,2151 (−70,2%) | 0,1218 (−83,1%) | 0,0801 | 1600,0 / 1600,0 | 30,8 | 1,05 / 0,105% |
| PA5 | EI Shaper 5% (3 xung) | 536,0 | 0,1778 (−75,4%) | 0,0539 (−92,5%) | 0,0227 | 927,0 / 927,0 | 41,2 | 1,05 / 0,105% |
| PA6 | 2-Mode ZVD (9 xung) | 600,0 | 0,0641 (−91,1%) | 0,1246 (−82,7%) | 0,0229 | 608,0 / 734,0 | 76,0 | 1,72 / 0,172% |
| **PA7** | **S-Curve + EI + Notch + LQR** *(CHỌN)* | **638,0** | **0,0249 (−96,55%)** | **0,0254 (−96,48%)** | **0,0139** | **618,0 / 618,0** | **65,0** | **8,40 / 0,840%** |

> [!SUCCESS] Cơ sở khoa học lựa chọn Phương án PA7 (`S-Curve + EI 5% + Biquad Notch + LQR-Encoder`)
> 1. **Bền vững tuyệt đối dưới lệch tần ±20%:** Rung dư giữ gần như bất biến (`0,0249 mm` ở $0\%$ và `0,0254 mm` ở $\pm 20\%$, triệt rung $> 96{,}48\%$), phủ trọn miền biến thiên $\pm 21{,}27\%$ của mặt phẳng bàn viết, khắc phục triệt để điểm yếu chí mạng của ZV (`0,3224 mm` ở $-20\%$).
> 2. **Xác lập nhanh và ổn định không phụ thuộc sai lệch mô hình:** Thời gian xác lập đạt `618,0 ms` ở cả $0\%$ lẫn $\pm 20\%$ (nhanh hơn PA1/PA3 tới $2{,}59\times$ dưới lệch tần), quá điều chỉnh chỉ `0,0062%`.
> 3. **Khử đồng thời ma sát Stribeck, khe hở SD64 và cộng hưởng KTE:** Mọi phương án vòng hở (PA1–PA6) đều bó tay trước sai số tĩnh do ma sát (PA4 còn `0,0801 mm` không vào nổi dải $\pm 0,05\text{ mm}$) và cộng hưởng KTE nội sinh; PA7 kết hợp Biquad Notch triệt Mode 2/KTE và LQR-Encoder 4000 CPR khử sai số tĩnh về `0,0139 mm`.
> 4. **Hiệu năng nhúng siêu nhẹ:** Thời gian thực thi xấu nhất `WCET = 8,40 µs/chu kỳ` trên `STM32H723ZGT6 @ 550 MHz` (chỉ chiếm **`0,84%`** ngân sách ISR $1\text{ kHz}$), hoàn toàn phù hợp tích hợp song song với bộ Deep-LQR v6 5 tầng.

---

## 4.2. Kiểm chứng mô phỏng trên 3 quỹ đạo chữ thư pháp thực tế (`A.xlsx`, `Đ.xlsx`, `X.xlsx`)

Phương án được chọn (**PA7**) được kiểm chứng trực tiếp trên $3$ tệp quỹ đạo chữ thư pháp thực tế từ bộ công cụ ghép ký tự (`E:\DATN\code\tool_ghep_ki_tu\new`: `A.xlsx`, `Đ.xlsx`, `X.xlsx`) ở đúng **tốc độ viết thực tế $1{,}0\times$** ($\Delta t = 2\text{ ms}$, thời lượng thực $14{,}35\text{–}31{,}82\text{ s}$, vận tốc đầu bút đỉnh $93{,}1\text{–}112{,}9\text{ mm/s}$, sai số khép kín IK–FK $< 3{,}93 \times 10^{-13}\text{ mm}$). Ba chế độ được đối chiếu trực tiếp trên cùng mô hình 6-DOF đàn hồi phi tuyến (có backlash, Stribeck và KTE): *(1) Baseline `400 PPR` không lọc*, *(2) Vòng hở `4000 PPR + S-Curve + EI + Notch`*, và *(3) PA7 đầy đủ `4000 PPR + S-Curve + EI + Notch + LQR-Encoder`* (Hình 4.3, Hình 4.4 và Bảng 4.2).

![Hình 4.3: Đáp ứng quỹ đạo đầu bút TCP trên 3 chữ thư pháp thực tế (A, Đ, X) trước và sau khi áp dụng PA7](../tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png)

![Hình 4.4: Phổ tần số FFT dao động 6 khớp trước và sau chống rung PA7 (suy hao 15,6–34,9 dB trên K1–K3)](../tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig09_pho_fft_dao_dong_6_khop.png)

**Bảng 4.2: Tổng hợp kết quả mô phỏng chống rung trên 3 chữ thư pháp thực tế (`A`, `Đ`, `X`, tốc độ thực 1,0×, $\Delta t = 2\text{ ms}$)**

| Chữ mẫu (Điểm / Thời lượng / $v_{\text{TCP,max}}$) | Chế độ điều khiển | TCP Vib RMS (mm) | TCP Vib Peak (mm) | Rung sau dừng (mm) | Contour XY RMS / P95 (mm) | Suy hao đỉnh FFT J1 / J2 / J3 (dB) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Chữ A** (`120` điểm, `14,35 s`, `104,1 mm/s`) | Baseline (`400 PPR`) | 1,5140 | 12,8633 | 0,3722 | 0,9935 / 2,1549 | — |
| | Open Shaped (`4000 PPR`) | 0,4127 | 1,9425 | 0,3342 | 0,2542 / 0,3919 | — |
| | **PA7 Full** (`+ LQR-Enc`) | **0,0453 (−97,01%)** | **0,1547 (−98,80%)** | **0,0123** | **0,2084 (−79,02%) / 0,2336** | **34,85 / 22,93 / 15,64** |
| **Chữ Đ** (`127` điểm, `31,82 s`, `93,1 mm/s`) | Baseline (`400 PPR`) | 1,0565 | 11,0488 | 0,4199 | 0,6821 / 1,4827 | — |
| | Open Shaped (`4000 PPR`) | 0,4161 | 1,3193 | 0,3746 | 0,2422 / 0,5501 | — |
| | **PA7 Full** (`+ LQR-Enc`) | **0,0380 (−96,40%)** | **0,1304 (−98,82%)** | **0,0151** | **0,1630 (−76,10%) / 0,3960** | **33,89 / 17,57 / 22,95** |
| **Chữ X** (`131` điểm, `29,24 s`, `112,9 mm/s`) | Baseline (`400 PPR`) | 0,7416 | 7,4617 | 0,3937 | 0,4441 / 0,7822 | — |
| | Open Shaped (`4000 PPR`) | 0,4316 | 1,6191 | 0,4207 | 0,1980 / 0,4097 | — |
| | **PA7 Full** (`+ LQR-Enc`) | **0,0388 (−94,77%)** | **0,1582 (−97,88%)** | **0,0115** | **0,1300 (−70,73%) / 0,2749** | **24,49 / 18,01 / 16,82** |

Tính trung bình trên cả $3$ chữ thư pháp thực tế (`06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung/ket_qua_tong_hop_dao_dong.json`), **PA7** giảm biên độ rung đàn hồi RMS đầu bút tới **`96,06%`** (cực đại chỉ còn **`0,0453 mm`**), giảm đỉnh rung tới **`98,50%`** (cực đại **`0,1582 mm`**, nhỏ hơn $3\times$ bề rộng nét mực tối thiểu $0{,}5\text{ mm}$), giảm sai số đường bao XY P95 xuống **`0,23–0,40 mm`**, giảm rung dư sau dừng xuống **`0,0115–0,0151 mm`**, và triệt sâu đỉnh phổ FFT cộng hưởng trên $3$ trục chính K1, K2, K3 (chữ X: **`−24,49 / −18,01 / −16,82 dB`**; chữ A: **`−34,85 / −22,93 / −15,64 dB`**; chữ Đ: **`−33,89 / −17,57 / −22,95 dB`**).

---

## 4.3. Bảng bộ thông số nhúng chuẩn trực tiếp vào Firmware `STM32H723ZGT6` (`lqr_enocder`)

Toàn bộ kết quả tối ưu đã được đóng gói đồng bộ vào tệp `06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung/thong_so_nhung_stm32.json`, sẵn sàng nạp trực tiếp qua gói lệnh nhị phân `CMD_VIB_CONFIG (0x32)` (`20 B`) và `CMD_LQR_CONFIG (0x30)` (`18 B`) của nhánh `E:\DATN\code\STM32\lqr_enocder` (Bảng 4.3).

**Bảng 4.3: Bộ thông số cấu hình chống rung & LQR-Encoder chuẩn nhúng trực tiếp cho STM32H723ZGT6 (`thong_so_nhung_stm32.json`)**

| Khối thuật toán nhúng | Tham số cấu hình (`CMD 0x30 / 0x32`) | Giá trị chốt cuối (Module 06) | Chi tiết triển khai & Ngân sách WCET (ISR 1 kHz) |
| :--- | :--- | :--- | :--- |
| **Q31 Input Shaper (Mode 1)** | `shaper_mode = VIB_MODE_EI (3)` (hoặc `ZVD = 2`), `fn1_hz`, `zeta1` | **`fn1 = 12,252 Hz`**, **`zeta1 = 0,035`** (trễ tổng `81,669 ms`, trễ nhóm `38,479 ms`) | Hệ số Q31 EI 5%: `[627281403; 1016820437; 503381808]` (tổng chính xác `2147483648 = 1LL<<31`, `0` xung trôi); bước trễ 1 kHz `[0, 41, 82]` ticks; **WCET = `1,05 µs`**. |
| **Biquad Notch DF2T (K1–K3)** | `VIB_FLAG_NOTCH (0x01)`, `fn1 / fn2 / fn3`, `zeta`, `Q` | **`fn1 = 12,252 Hz`** ($Q=4{,}5$), **`fn2 = 14,539 Hz`** (`zeta2 = 0,035`, $Q=4{,}5$), **`fn3 = 25,790 Hz`** (`zeta3 = 0,040`, $Q=5{,}0$) | Tại `fs = 1000 Hz`: K1 `b0=0,99153, b1=-1,97718, a2=0,98305`; K2/K3 Mode 2 `b0=0,98997, b1=-1,97168, a2=0,97993`; K3 Mode 3 `b0=0,98412, b1=-1,94246, a2=0,96825`; **WCET = `1,35 µs`**. |
| **Campbell Speed Guard** | `VIB_FLAG_RES_GUARD (0x04)`, bậc $k \in \{2, 50\}$ | Kìm tỉ lệ `750..1000‰`; tránh vùng cấm K1 (`2,02–3,51°/s`), K2 (`1,06–3,39°/s`), K3 (`1,01–3,23°/s` & `19,73–30,10°/s`) | Giám sát RMS khử DC + đỉnh phổ Goertzel 8-bin (`250 ms`), gửi về PC qua `RESP_VIB_DIAG (0xB3)` (`56 B`). |
| **Surrogate thích nghi tư thế** | `VIB_FLAG_ADAPTIVE (0x08)`, 10-basis $\hat{f}_1(q_2, q_3)$ | `c_f1 = [20,918; -0,938; -6,040; 0,187; -5,995; -1,748; 1,100; -5,173; -3,047; -0,085]` | Sai số ước lượng `RMSE(f1) = 0,3404 Hz` trên toàn không gian khớp; chi phí chỉ $10$ phép MAC trên FPU Cortex-M7. |
| **LQR-Encoder 6 trục & HBS57** | `mode = LQR_MODE_LQR_ENC_VIB (4)`, `flags = 0xFF`, DIP HBS57 | **`4000 PPR`** (`SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`); kẹp mô-men an toàn datasheet `[22,5; 82,8; 54,0; 30,0; 26,5; 0,85] Nm` | **WCET tổng PA7 = `8,40 µs`** (`1,15` S-Curve + `1,05` Shaper + `1,35` Notch + `4,85` LQR 6 trục = **`0,84%` CPU**); phanh `PB14` pre-release `70 ms` / post-clamp `35 ms`. |

---

# CHƯƠNG 5: ĐÁNH GIÁ ƯU – NHƯỢC ĐIỂM THẲNG THẮN VÀ HƯỚNG CẢI THIỆN TÍCH HỢP HỆ THỐNG LQR-ENCODER

## 5.1. Đối chiếu khách quan với hồ sơ tham khảo `BAN_CUOI_PHAN_TICH_DAO_DONG_v160_FINAL`

Quá trình đánh giá đối chiếu giữa chuyên đề hiện tại và hồ sơ tham khảo trước đó (`E:\DATN\tài liệu tham khảo\AI\phân tích dao động\3\BAN_CUOI_PHAN_TICH_DAO_DONG_v160_FINAL`: $465$ tệp, $175$ chương, $318$ chế độ C99 Q31, $120\,000$ mẫu Monte Carlo) giúp nhận diện rõ những tinh hoa cần kế thừa và những sai lệch mô hình cần thẳng thắn loại bỏ (Bảng 5.1).

**Bảng 5.1: So sánh khách quan giữa chuyên đề hiện tại (bám phần cứng thật) và hồ sơ tham khảo `v160_FINAL`**

| Tiêu chí đánh giá | Hồ sơ tham khảo `v160_FINAL` (465 tệp, 175 chương) | Chuyên đề hiện tại (`01..05` tích hợp `lqr_enocder`) | Nhận xét kỹ thuật thẳng thắn |
| :--- | :--- | :--- | :--- |
| **Độ trung thực phần cứng thật** | Đưa nhiều giả định phần cứng **không có trên robot thật** (ngàm bút **Carbon CFRP `14,285 Hz`**, giảm chấn **TMD Den Hartog**, cảm biến **IMU**, mô phỏng gió HVAC, sóng sánh mực, địa chấn). | **100% bám sát phần cứng thật** (`17,9933 kg`, `29` chi tiết CAD `new5.json` nhôm 6061-T6, datasheet `GT85C / SD64 / CSF-17-100-2UH / HPG-14A / HBS57 / STM32H723`). | Bản hiện tại loại bỏ hoàn toàn các thành phần ảo ngoài thiết kế đồ án, bảo vệ vững chắc trước hội đồng chấm đồ án. |
| **Khả năng lý giải hiện tượng thật** | Tập trung vào rung ngàm bút CFRP $14{,}285\text{ Hz}$ và thử $318$ chế độ shaper rời rạc; không lý giải trực tiếp tiếng "ặc ặc" của hộp số `SD64` hay lệch quán tính K1. | Lý giải định lượng trọn vẹn cả $2$ hiện tượng thật: $r_{J,1}=62{,}25\text{–}147{,}57$ gây lắc K1; $f_0 = 110\text{–}149\text{ Hz}$ + backlash `SD64` + KTE `CSF-17` gây "ặc ặc" K2/K3. | Đi thẳng vào vấn đề vận hành thực tế mà sinh viên gặp trên robot. |
| **Kiểm chứng toán học & độ gọn nhúng** | Điểm mạnh nổi bật: lượng tử hóa **Q31 0 LSB**, chứng minh **Lyapunov $A^T P + PA = -Q$**, kiểm thử **Monte Carlo $120\,000$ mẫu**, nhưng cồng kềnh ($318$ mode C99, báo cáo $436$ trang dàn trải). | Kế thừa tinh hoa **Q31 0 trôi xung** và tính gọn gàng (**PA7** chỉ `8,40 µs` WCET, `0,84%` tải CPU 1 kHz), tích hợp trực tiếp lệnh `0x30..0xB3` trên `lqr_enocder`. | Cần bổ sung kiểm chứng thực nghiệm vật lý HIL COM5 và đo gia tốc thật (vẫn chưa có ở cả 2 bản). |

---

## 5.2. Đánh giá thẳng thắn Ưu điểm và Nhược điểm tồn tại của chuyên đề

### 5.2.1. Các ưu điểm nổi trội đã kiểm chứng
1. **Tính nhất quán vật lý – số liệu tuyệt đối (SSOT):** Toàn bộ thông số từ khối lượng CAD (`17,9933 kg`), kiểm chứng ngược quán tính rotor (`armature / N²`), sai số căn chỉnh CAD–DH (`0,00676 mm`), bảo toàn thụ động Coriolis (`1,322e-12 W`), đến kiểm chứng 12-DOF vs 6-DOF (`< 0,974%`) và Euler–Bernoulli (`> 96,7%` độ mềm tại khớp) đều khớp chặt chẽ và kiểm tra bằng mô phỏng định lượng.
2. **Hiệu quả triệt rung vượt trội và có tính hệ thống:** Bộ giải pháp kết hợp **PA7** (`4000 PPR + S-Curve + EI 5% + Biquad Notch + LQR-Encoder`) giảm rung dư tới **`96,55%`** (và **`96,48%`** khi lệch tần $\pm 20\%$), giảm rung RMS trên $3$ chữ thư pháp thật tới **`96,06%`** (`≤ 0,0453 mm`, đỉnh **`−98,50%`**, `≤ 0,1582 mm`), dập xung va đập mô-men K2 **`−93,9%`** (`15,13 → 0,92 Nm`) và dập đỉnh KTE K3 **`−92,33%`** (`0,822 → 0,063 mm`).
3. **Sẵn sàng nhúng ngay không sửa phần cứng:** Chỉ tiêu tốn `8,40 µs` WCET trên `STM32H723ZGT6` (`0,84%` ISR 1 kHz) và ánh xạ trực tiếp $1:1$ vào các trường tham số `CMD_LQR_CONFIG (0x30)` và `CMD_VIB_CONFIG (0x32)` của firmware `lqr_enocder` v500.

### 5.2.2. Bốn nhược điểm tồn tại cần nhìn nhận thẳng thắn
1. **Chưa có phép đo FRF thực nghiệm trực tiếp tại đầu bút TCP:** Hệ số cản kết cấu $\zeta = 0{,}035$ và độ cứng mặt bích $K_{\text{flange}}$ hiện lấy từ mô hình kỹ thuật và tài liệu hãng, chưa được nhận dạng thực nghiệm bằng búa gõ xung (Impact Hammer Test) hoặc cảm biến gia tốc MEMS gắn tạm tại đầu bút TCP trên khung máy thật.
2. **Trễ pha nhóm của bộ lọc EI tạo sai số bo góc cục bộ tại đỉnh nhọn:** Dù rung đàn hồi TCP của PA7 chỉ còn `0,038–0,045 mm` RMS và `Contour XY P95` đạt `0,23–0,40 mm`, sai số đường bao cực đại tại điểm rẽ gấp nhọn nhất (`Contour XY Max`) của chữ A, Đ, X vẫn ở mức `0,73–1,51 mm` do độ trễ nhóm $38{,}48\text{ ms}$ (tổng trễ $81{,}67\text{ ms}$) của bộ tạo dạng EI làm tròn góc khi tích chập trực tiếp trên từng trục không gian khớp.
3. **Sai lệch giữa tham số khởi động mặc định hiện tại trong `lqr_enc_vib.h` và kết quả Modal vùng viết mới:** Hiện tại hàm `lqr_enc_vib_init()` trong nhánh `lqr_enocder` đang khởi tạo mặc định `fn1 = 7,116 Hz`, `fn2 = 9,764 Hz` (phù hợp tư thế duỗi cực đại $7{,}96 / 10{,}50\text{ Hz}$), lệch đáng kể so với tâm vùng bàn viết thực tế (`12,252 / 14,539 Hz`). Nếu không gửi lệnh `CMD_VIB_CONFIG (0x32)` hoặc bật chế độ thích nghi tư thế, hiệu quả cắt rung trên mặt bàn viết sẽ giảm.
4. **Giới hạn quan sát phía tải của cảm biến đồng vị trí (`Collocated Encoder`):** Cả $6$ encoder `4000 CPR` đều gắn phía đuôi động cơ (trước hộp giảm tốc), nên vòng LQR-Encoder không đo trực tiếp được biến dạng xoắn tức thời sau hộp số `CSF-17-100` hay độ rơ sau hộp số `SD64`, mà phải dựa vào mô hình bù dự báo xoắn và bộ quan sát nhiễu DOB (nhạy cảm với sai số mô hình khi hộp số mòn hoặc nhiệt độ dầu mỡ thay đổi dài hạn).

---

## 5.3. Đề xuất lộ trình cải thiện tích hợp vào hệ thống `lqr_enocder`

Để nâng độ chính xác và độ tin cậy của cánh tay robot 6-DOF lên chuẩn công nghiệp trong bước hoàn thiện cuối cùng, đề xuất $4$ cải tiến cụ thể theo thứ tự ưu tiên:

1. **Đồng bộ ngay bộ tham số `CMD_VIB_CONFIG (0x32)` & kích hoạt chế độ thích nghi `VIB_FLAG_ADAPTIVE (0x08)`:** Cập nhật giá trị mặc định vùng bàn viết (`fn1 = 12,252 Hz`, `fn2 = 14,539 Hz`, `zeta1 = zeta2 = 0,035`, `Q = 4,5`, `shaper_mode = VIB_MODE_EI`) và nhúng hàm đại diện 10-basis $\hat{f}_1(q_2, q_3)$ (`RMSE = 0,3404 Hz`) vào firmware để tự động chỉnh tần số bộ tạo dạng xung và Biquad Notch theo từng vùng $X \in [320, 480]\text{ mm}$.
2. **Triệt tiêu sai số bo góc bằng định dạng xung theo tham số độ dài cung $s(t)$ kết hợp Corner Look-Ahead:** Thay vì tích chập EI độc lập trên $6$ tọa độ khớp $q_i(t)$, thực hiện tích chập EI lên tham số hóa độ dài cung $s(t)$ trước bước giải động học nghịch $q(s)$ kết hợp giảm tốc nhìn trước tại góc cua gấp, giữ sai số đường bao hình học XY cực đại dưới $0{,}20\text{ mm}$ ngay cả tại góc gãy nhọn $90^\circ$.
3. **Thực hiện đo kiểm FRF thực nghiệm & kiểm thử HIL khép kín trên cổng COM5:** Gắn tạm gia tốc kế MEMS 3 trục (ADXL345/MPU6050) tại đầu kẹp bút khi nghiệm thu để đo thực tế phổ tần $f_1, f_2, f_3$ và tỉ số cản $\zeta$, đồng thời ghi nhận liên tục `RESP_LQR_DIAG (0xB1)` và `RESP_VIB_DIAG (0xB3)` (ngân hàng lọc Goertzel 8-bin) trên cổng COM5 để tinh chỉnh lần cuối bảng trọng số LQR và ngưỡng Campbell Guard.
4. **Chẩn đoán bảo trì dự đoán (Predictive Maintenance) từ phổ Goertzel nhúng:** Khai thác trực tiếp dữ liệu `peak_freq_hz[6]` và `vib_rms_deg[6]` từ `RESP_VIB_DIAG (0xB3)` trên giao diện Python HMI để cảnh báo sớm khi tần số riêng dịch giảm $> 10\%$ hoặc biên độ hài KTE $2\times$ tăng bất thường — dấu hiệu lỏng bu-lông mặt bích nhôm 6061-T6 hoặc tăng khe hở hộp số `SD64` sau thời gian dài sử dụng.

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
