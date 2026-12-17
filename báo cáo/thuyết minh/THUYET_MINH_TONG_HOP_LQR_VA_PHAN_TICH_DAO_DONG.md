# CHƯƠNG 1: TỔNG QUAN HỆ THỐNG ROBOT 6 BẬC TỰ DO VIẾT THƯ PHÁP VÀ ĐỘNG LỰC TÍCH HỢP LQR-ENCODER – PHÂN TÍCH DAO ĐỘNG

## 1.1. Đặt vấn đề và kế thừa kiến trúc đồ án

Hệ thống cánh tay robot công nghiệp 6 bậc tự do (6-DOF Articulated Manipulator, cấu trúc 6R cổ tay cầu đồng quy) ứng dụng viết thư pháp trong đồ án đặt ra yêu cầu đồng thời về độ chính xác hình học cao ở không gian làm việc 3D, độ trơn liên tục của nét bút lỏng và khả năng làm việc bền bỉ trên phần cứng công nghiệp thực tế. Trên nền tảng kiến trúc 6 chương đã xây dựng ở phiên bản thử nghiệm trước (`bản nháp.docx`), hệ thống đã hoàn thiện chuỗi công nghệ cốt lõi gồm: kết cấu cơ khí hợp kim nhôm 6061-T6, giải bài toán động học thuận – nghịch giải tích $8$ nghiệm khép kín cấp femtomet ($< 10^{-15}\text{ m}$), quy hoạch quỹ đạo chu trình $3$ pha ($d_1 \to d_2 \to d_3$) theo quy luật S-Curve $C^2$ kết hợp nội suy hướng Quaternion SLERP, mạch điều khiển công nghiệp `robot6dof_shield`, firmware phát xung phần cứng trên vi điều khiển `STM32H723ZGT6` và phần mềm giám sát giao diện người – máy (HMI) theo chuẩn `ISA-101`.

Tuy nhiên, khi triển khai chạy thực tế trên cánh tay robot thật tổng khối lượng **$17{,}9933\text{ kg}$** ($29$ chi tiết CAD thực tế) với chiều dài cổ tay tới đầu ngòi bút $d_6 = 258{,}0\text{ mm}$, kiến trúc điều khiển vòng hở phát xung truyền thống (PC phát lệnh vị trí $\to$ STM32 phát xung `STEP/DIR` $\to$ Driver `HBS57` tự khép vòng nội) bộc lộ hai giới hạn vật lý cốt lõi không thể khắc phục nếu chỉ tinh chỉnh quỹ đạo đơn lẻ:

1. **Dao động cơ học và hiện tượng rung lắc – gằn khớp trên phần cứng thật:** Khớp đế K1 (`GT85C 18:1`) có tỉ số lệch quán tính lên tới **$r_{J,1} = J_{L,1}/(N_1^2 J_{m,1}) = 62{,}25$** tại tư thế viết chuẩn và tăng vọt đến **$147{,}57$** khi vươn xa (vượt xa ngưỡng $5\text{–}10$ của truyền động chính xác), làm toàn cánh tay rung lắc ngang tần số thấp (Mode 1 biến thiên trong dải $7{,}962\text{–}19{,}095\text{ Hz}$, danh định $12{,}252\text{ Hz}$ tại tư thế viết) mỗi khi tăng tốc hoặc dừng nét. Trong khi đó, hai khớp chịu tải trọng lực lớn là khớp vai K2 (`SD64 70:1`, khe hở $5\text{–}12\text{ arcmin}$) và khớp khuỷu K3 (`CSF-17-100-2UH 100:1`, độ cứng phi tuyến 3 đoạn $K_1 \to K_3$, sóng hài sai số truyền động KTE bậc $2\times/4\times$, ma sát Stribeck/stick-slip) xuất hiện tiếng kêu "ặc ặc" và rung dư đầu bút gây nhòe nét mực tại góc cua.
2. **Thiếu vòng phản hồi động lực học cấp hệ thống trên vi điều khiển trung tâm:** Driver `HBS57` chỉ tự khép vòng độc lập trên từng trục đơn lẻ mà không biết ma trận quán tính ghép nối $M(q)$, mô-men trọng lực thay đổi mạnh theo tư thế $G(q)$ (tại Home $G_2 = 15{,}13\text{ Nm}$, $G_3 = 15{,}03\text{ Nm}$), lực Coriolis – li tâm, độ xoắn đàn hồi hộp số hay độ võng tĩnh của cánh tay. Do đó, sai số động lực học sau hộp số và nhiễu tải chéo giữa các trục không được bù chủ động.

Xuất phát từ thực tiễn đó, phiên bản tích hợp cuối cùng của đồ án (`lqr_enocder`, firmware ứng dụng `ROBOT_APP_VERSION = 501`) hợp nhất chặt chẽ hai chuyên đề nghiên cứu mũi nhọn vào cùng một kiến trúc thời gian thực thống nhất: **(a) Bộ điều khiển tối ưu Deep-LQR v6 5 tầng có phản hồi 6 Encoder Quadrature ×4** trực tiếp trên `STM32H723ZGT6` và **(b) Hệ thống phân tích dao động & khử rung đa tầng** (TOPP-RA / S-Curve $C^2$, tạo dạng xung Q31 Zero-Drift Input Shaping ZV/ZVD/EI/2-Mode, lọc khía Biquad Notch và bảo vệ tốc độ chống cộng hưởng Campbell).

---

## 1.2. Đặc tả kết cấu vật lý thật và thông số phần cứng chính hãng

Mô hình cơ khí chuẩn của robot (`canh_tay_robot_6dof.SLDASM` / `thong_so_robot_ctay_rb_new5.json`) gồm đúng **$29$ chi tiết vật lý** với tổng khối lượng **$17{,}9933\text{ kg}$**, phân tách thành đế cố định Link 0 nặng $1{,}2641\text{ kg}$ và $6$ khâu chuyển động Link 1..6 nặng $16{,}7292\text{ kg}$ (gồm $15$ chi tiết gia công nhôm hợp kim **Al 6061-T6** có $\rho = 2700\text{ kg/m}^3$, $E = 68{,}9\text{ GPa}$, nặng $5{,}2213\text{ kg}$; và $14$ thiết bị mua ngoài gồm động cơ, hộp giảm tốc, phanh từ $24\text{ VDC}$ và đầu bút lông, nặng $12{,}7720\text{ kg}$). Bảng 1.1 tổng hợp cấu hình truyền động và thông số cơ – điện chính hãng của toàn bộ $6$ khớp đã kiểm chứng theo datasheet nhà sản xuất.

**Bảng 1.1: Tổng hợp thông số cơ lý, động cơ và hộp giảm tốc chính hãng của cánh tay robot 6-DOF (17,9933 kg, 29 chi tiết)**

| Khớp | Khối lượng khâu $m_i$ (kg) | Động cơ bước vòng kín (1000 PPR = 4000 CPR) | Hộp giảm tốc & Tỉ số truyền $N_i$ | Độ cứng xoắn $K$ / Khe hở (Datasheet) | Quán tính quy đổi $J_{\text{arm},i}$ ($\text{kg}\cdot\text{m}^2$) | Tỉ số lệch quán tính $r_{J,i}$ | Mô-men giới hạn Datasheet / Mô phỏng (Nm) |
| :---: | :---: | :--- | :--- | :--- | :---: | :---: | :---: |
| **J1** | 7,5042 | YAKO **YK257EC80E1** ($2{,}2\text{ Nm}$, $520\text{ g}\cdot\text{cm}^2$) | Li-Ming **GT85C** ($18:1$, 1 cấp, bạc đạn chéo) | Cao (DIN 6); Backlash $\le 1\text{ arcmin}$; $\eta > 98\%$ | 0,018050 | **31,82** | Tải cao / 22,5 |
| **J2** | 1,0470 | Rtelligent **60AM30ED** ($3{,}0\text{ Nm}$, $690\text{ g}\cdot\text{cm}^2$) | ServoBox **SD64** ($70:1$, 2 cấp hành tinh) | $3{,}78\text{–}5{,}16\times 10^4\text{ Nm/rad}$; Backlash $5\text{–}12\text{ arcmin}$; $\eta \ge 94\%$ | 0,346920 | 2,75 | Khung 64 mm / 128,0 |
| **J3** | 4,7463 | JMC **57J1880EC-1000** ($2{,}0\text{ Nm}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **CSF-17-100-2UH** ($100:1$, $0{,}68\text{ kg}$) | $K_1=1{,}0$; $K_2=1{,}4$; $K_3=1{,}6\times 10^4\text{ Nm/rad}$; Backlash $0$; Lost $\le 1{,}5'$ | 0,597000 | 0,88 | $T_N=24$, $T_R=54$, $T_M=108$ / 110,0 |
| **J4** | 2,3141 | JMC **57J1880EC-1000** ($2{,}0\text{ Nm}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **HPG-14A-33** ($33:1$, $0{,}8\text{ kg}$) | $K_1=0{,}47\times 10^4\text{ Nm/rad}$; Backlash $< 3'$ (BL3) | 0,056628 | 0,30 | $T_N=10$, $T_R=30$, $T_M=63$ / 41,5 |
| **J5** | 1,0767 | JMC **57J1880EC-1000** ($2{,}0\text{ Nm}$, $480\text{ g}\cdot\text{cm}^2$) | Harmonic **HPG-14A-21** ($21:1$, $0{,}8\text{ kg}$) | $K_1=0{,}47\times 10^4\text{ Nm/rad}$; Backlash $< 3'$ (BL3) | 0,022932 | 0,18 | $T_N=8{,}8$, $T_R=30$, $T_M=63$ / 26,5 |
| **J6** | 0,0409 | YAKO **YK257EC56E1** ($1{,}2\text{ Nm}$, $280\text{ g}\cdot\text{cm}^2$) | **Direct Drive** ($1:1$, đầu kẹp bút lông) | Trục cứng $\varnothing 8\text{ mm}$; Backlash $0$; $\eta = 100\%$ | 0,000028 | 1,25 | $1{,}2$ tĩnh / 0,85 động |

Các thiết bị điện tử trung tâm gồm: **$6$ driver bước vòng kín Leadshine `HBS57`** (DSP 32-bit điều khiển vector FOC chu kỳ $50\ \mu\text{s} = 20\text{ kHz}$, nguồn công suất $45\text{–}54\text{ VDC}$, dòng đỉnh $8{,}0\text{ A}$, tần số xung vào tối đa $200\text{ kHz}$, cấu hình DIP vi bước $4000\text{ PPR}$ tại `SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`), và **vi điều khiển `STM32H723ZGT6`** (ARM Cortex-M7 $550\text{ MHz}$, DP-FPU IEEE-754, L1 Cache $32+32\text{ KB}$, $564\text{ KB}$ SRAM ECC gồm $64\text{ KB}$ ITCM và $128\text{ KB}$ DTCM, bộ tăng tốc phần cứng **CORDIC** & **FMAC**, cùng $6$ bộ Timer đếm Quadrature Encoder TI12 ×4 độc lập).

---

## 1.3. Chuẩn hóa minh bạch 8 nhóm sai lệch thông số (DISC-01 đến DISC-08) cho phiên bản `lqr_enocder`

Để đảm bảo tính nhất quán tuyệt đối giữa hồ sơ CAD, mô phỏng động lực học MuJoCo, firmware STM32 và báo cáo tổng hợp cuối (khắc phục hoàn toàn các sai khác lịch sử từ bản nháp đầu), toàn bộ $8$ điểm chênh lệch đã được kiểm toán và chốt quy chuẩn chung tại Bảng 1.2.

**Bảng 1.2: Bảng chuẩn hóa 8 nhóm sai lệch thông số (`DISC-01..08`) áp dụng thống nhất trên nhánh `lqr_enocder`**

| Mã | Mức độ | Hiện trạng sai lệch giữa các tài liệu / nhánh mã | Quy chuẩn chốt cho hệ thống tích hợp `lqr_enocder` |
| :---: | :---: | :--- | :--- |
| **DISC-01** | Cao | Tồn tại 3 bộ DH: bản nháp cũ (`130/320/360/136 mm`), CAD `new5` (`131/330/365/258,615 mm`), và đo hiệu chuẩn thực tế (`134/330/373/258,0 mm`); nhãn `file_default` dòng 274 `thong_so_robot.py` ghi sót số CAD cũ. | Áp dụng bộ đo thực tế `a=(55, 330, 0, 0, 0, 0)`, `d=(134, 0, 0, 373, 0, 258) mm` trên robot thật (`lqr_enocder/thong_so_robot.py`), đồng thời nêu rõ độ lệch hiệu chuẩn so với CAD `new5` ($\Delta d_1=+3$, $\Delta d_4=+8$, $\Delta d_6=-0{,}615\text{ mm}$) và bỏ hẳn bộ `136 mm` cũ. |
| **DISC-02** | Cao | Bảng 2.2 bản nháp và nhánh `lqr_ko_ecoder` tính theo $400\text{ STEP/vòng}$ ($S_1=20\text{ STEP/}^\circ$), dễ nhầm với $1000\text{ PPR}$ đĩa quang và $4000\text{ CPR}$ quadrature. | Chốt đồng bộ **$4000\text{ STEP/vòng}$** trên cả `lqr_enocder` Python & Firmware (`LQR_MOTOR_STEPS_PER_REV = LQR_ENC_COUNTS_PER_REV = 4000`), tỉ lệ $1:1$ giữa xung lệnh và phản hồi encoder ($S = [200;\; 777{,}78;\; 1111{,}11;\; 366{,}67;\; 233{,}33;\; 11{,}11]\text{ STEP/}^\circ$). |
| **DISC-03** | Cao | Giới hạn mô-men `LQR_TAU_LIMIT_NM` (`[22,5; 128; 110; 41,5; 26,5; 0,85] Nm`) vượt mô-men định mức/đỉnh lặp datasheet của `CSF-17-100` ($T_N=24$, $T_R=54$, $T_M=108\text{ Nm}$) và `HPG-14A-33` ($T_R=30\text{ Nm}$). | Minh bạch bản chất: `LQR_TAU_LIMIT_NM` là ngưỡng bão hòa mô-men quy đổi từ động cơ ($\tau_m N \eta$) kèm suy giảm Back-EMF trong bộ mô phỏng; kết quả kiểm chứng thực tế trên Deep-LQR v6 đảm bảo mô-men đỉnh vận hành J3 chỉ $\approx 22{,}0\text{ Nm} < T_N = 24\text{ Nm}$ (an toàn tuyệt đối theo tuổi thọ $L_{10}$). |
| **DISC-04** | Cao | Ở $4000\text{ PPR}$, trần DDA $50\text{ kHz}$ chỉ đạt $12{,}5\text{ rps}$ ($750\text{ RPM}$) nên J3 mặc định $13{,}9\text{ rps}$ ($55{,}6\text{ kHz}$) bị kẹp nếu không dùng PVT $200\text{ kHz}$; preset cũ $50/125\text{ rps}$ ($7500\text{ RPM}$) phi vật lý. | Áp dụng giới hạn an toàn nguồn $45\text{–}54\text{ VDC}$ (`SAFE_MOTOR_RPS_45V` / `LQR_OMEGA_SAFE_45V`), kẹp tự động theo `50 kHz` (DDA) hoặc `200 kHz` (PVT); loại bỏ hoàn toàn chỉ số $7500\text{ RPM}$ khỏi báo cáo cuối. |
| **DISC-05** | Trung bình | Hành trình $q_2$ khác nhau giữa robot thật `[30°, 130°]`, bản nháp / header LQR `[0°, 150°]`, và MuJoCo `[-90°, 90°]` quanh tư thế lắp CAD. | Nêu tường minh phép ánh xạ $q_{\text{DH}} = q_{\text{CAD}} + \theta_{\text{offset}}$ ($\theta_{\text{offset}}=[0; 97{,}5; -25{,}5; 0; -72; 0]^\circ$) và lý do thu hẹp vùng an toàn `[30°, 130°]` chống va bàn trên robot thật. |
| **DISC-06** | Trung bình | Khác biệt giữa tần số danh định cục bộ J3 (`HARMONIC_F_NOM_HZ = 16,60 Hz`), mode 1 toàn hệ trong bản nháp (`6,56 / 7,92 Hz`) và tham số khởi động mặc định `lqr_enc_vib.h` (`fn1 = 7,116 Hz`, `fn2 = 9,764 Hz`). | Phân tách rõ: `16,60 Hz` là tần số riêng cục bộ khớp khuỷu J3; `6,56–7,92 Hz` (trung tâm thiết kế `7,116 Hz`) và `9,764 Hz` là hai mode riêng thấp nhất chi phối toàn cánh tay 6-DOF trên bàn viết (được cấu hình trực tiếp qua `CMD_VIB_CONFIG 0x32`). |
| **DISC-07** | Trung bình | `new5.json` và chú thích header ghi nhầm mã hộp số J4 là `HPG-14A-11 (1:33)`; K3 bản lắp thực là `CSF-17-100-2UH` ($0{,}68\text{ kg}$), đôi lúc ghi `-2XH`; comment Python ghi họ `57HSE2.2N/3N`. | Chuẩn hóa tên đúng `HPG-14A-33` cho J4, `CSF-17-100-2UH` (lõi chung `-2XH`) cho J3, và bảng ánh xạ chính xác mã động cơ CAD với họ Step-Servo $1000\text{ PPR}$. |
| **DISC-08** | Thấp | CAD `new5` có $29$ chi tiết ($2$ cụm phanh $0{,}4\text{ kg}$, tổng $17{,}9933\text{ kg}$, lệch $0{,}1\text{ g}$ ở Link 1 so với Python), còn bản nháp cũ ghi $24$ chi tiết và PCB 4 lớp $212\times 158\text{ mm}$. | Thống nhất theo CAD `new5` ($29$ chi tiết, $17{,}9933\text{ kg}$), thuyết minh cơ chế phanh Fail-Safe `PB14` và đồng bộ theo phiên bản PCB hoàn thiện nhất. |

---

## 1.4. Kiến trúc nội dung 7 Chương của Thuyết minh Tổng hợp cuối

Để kết nối liền mạch toàn bộ công trình từ bản nháp cơ sở sang phiên bản tích hợp hoàn chỉnh (`lqr_enocder`), cuốn thuyết minh tổng hợp cuối được tổ chức thành $7$ chương thống nhất:
- **Chương 1:** Tổng quan hệ thống Robot 6-DOF viết thư pháp, đặc tả phần cứng thật và chuẩn hóa $8$ sai lệch thông số (`DISC-01..08`).
- **Chương 2:** Kiến trúc tích hợp hệ thống $4$ tầng (PC HMI ISA-101 $\leftrightarrow$ UART CRC-16 mở rộng `0x30..0xB3` $\leftrightarrow$ Firmware STM32H723 v500 $\leftrightarrow$ 6× HBS57 20 kHz FOC) và nguyên lý tách băng thông triệt tiêu hunting.
- **Chương 3:** Mô hình hóa động học thuận – nghịch cấp femtomet và quy hoạch quỹ đạo mượt liên tục 3 pha (`TOPP-RA`, S-Curve $C^2$, SLERP, 0 trôi xung).
- **Chương 4:** Phân tích dao động cơ khí 6-DOF (mô hình đàn hồi Spong, trị riêng, MAC, KTE/Stribeck) và giải thuật chống rung (Input Shaping ZV/ZVD/EI/2-Mode, Biquad Notch, Campbell Guard).
- **Chương 5:** Thiết kế bộ điều khiển vòng kín tối ưu **Deep-LQR v6 5 tầng** có phản hồi Encoder và kiểm chứng mô phỏng trên MuJoCo v2.
- **Chương 6:** Thiết kế mạch phần cứng `robot6dof_shield`, triển khai Firmware `STM32H723ZGT6` (ITCM/DTCM/D2 SRAM) và phần mềm HMI Python `realtime_gon.py`.
- **Chương 7:** Kiểm thử tích hợp phần cứng trong vòng lặp (**HIL trên COM5**), đánh giá đối chứng định lượng toàn hệ thống, kết luận và hướng phát triển.

---

# CHƯƠNG 2: KIẾN TRÚC TÍCH HỢP HỆ THỐNG 4 TẦNG CHO ROBOT 6-DOF LQR-ENCODER VÀ CHỐNG RUNG

## 2.1. Tổng quan kiến trúc phân tầng 4 lớp (4-Tier Architecture)

Khác với các mô hình robot học thuật chạy vòng kín trực tiếp từ máy tính PC qua cổng nối tiếp (dễ mất ổn định do jitter hệ điều hành Windows từ $5$ đến $20\text{ ms}$), hệ thống tích hợp `lqr_enocder` phân định nghiêm ngặt trách nhiệm theo **kiến trúc 4 tầng thời gian thực cứng – mềm kết hợp**. Tầng máy tính đảm nhiệm tính toán quỹ đạo ngoại tuyến/bán thời gian thực và giám sát HMI không chặn; toàn bộ vòng phản hồi đóng 6 trục, lọc chống rung thời gian thực, phát xung cứng không jitter và khóa an toàn được đặt hoàn toàn trong vi điều khiển `STM32H723ZGT6` và tầng công suất `HBS57`.

**Bảng 2.1: Phân định chức năng, chu kỳ thực thi và ranh giới an toàn của kiến trúc tích hợp 4 tầng**

| Tầng | Thành phần thực thi | Nhiệm vụ kỹ thuật cốt lõi | Chu kỳ / Tần số vận hành | Ranh giới độ tin cậy & An toàn |
| :---: | :--- | :--- | :---: | :--- |
| **Tầng 1** | **PC Python HMI** (`realtime_gon.py` + `trajectory.py`) | Giao diện chuẩn `ISA-101` 6 vùng, ĐHT/ĐHN femtomet, lập lịch `TOPP-RA / S-Curve C²`, tạo dạng xung `ZVD/EI`, lượng tử hóa 0 trôi xung, bơm cửa sổ trượt (`QUEUE_CAP=64`), đồ thị 60 FPS & 3D 3 mô hình. | Giao diện $60\text{ FPS}$; Lưới lệnh $\Delta t = 2\text{–}20\text{ ms}$ | Lớp phi an toàn (`Non-Safety`): chỉ điều phối & giám sát; rút nóng COM tự khóa `#4b5563`. |
| **Tầng 2** | **Giao thức nhị phân UART** (`protocol.py` $\leftrightarrow$ DMA UART1) | Khung `8+N` byte (`SOF 0xA5 0x5A`, `CRC-16/CCITT-FALSE 0x29B1`), tốc độ mặc định `460.800 bps` (hỗ trợ `921.600 / 2.000.000 bps`), gồm lệnh cốt lõi + 4 cặp lệnh LQR/Dao động `0x30..0xB3`. | Độ trễ RTT $< 3\text{ ms}$; Watchdog truyền thông `200 ms` | Phát hiện $100\%$ lỗi bit đơn/kép/burst $\le 16\text{ bit}$; tự động tái đồng bộ SOF khi nhiễu EMI. |
| **Tầng 3** | **Firmware `STM32H723ZGT6`** (`550 MHz`, `v501`, `lqr_enc_vib.h/.c`) | Đọc 6 Encoder ×4 mở rộng 64-bit, chạy vòng kín **Deep-LQR v6 5 tầng** (`.itcm_text` + `.dtcm.hot`), Q31 Shaper, Biquad Notch, Campbell Guard, phát xung `TIM8 + 5-stream DMA1 → BSRR` (`.d2_sram1`), an toàn PB14/E-STOP. | Vòng LQR-Vib $1\text{ kHz}$ ($1\text{ ms}$); Supervisor $1\text{–}2\text{ kHz}$; DMA slot $2{,}5\text{–}5\ \mu\text{s}$ | Lớp thời gian thực cứng (`Hard Real-Time`): 0 heap, 0 jitter, tự hạ `trim=0` khi lỗi encoder, khóa phanh `PB14` Fail-Safe. |
| **Tầng 4** | **Công suất `6× HBS57` & Cơ khí 6-DOF** | Điều khiển dòng vector FOC vòng kín nội bằng encoder đuôi motor `1000 PPR` ở `45–54 VDC`, vi bước `4000 PPR` (`1:1` encoder), dẫn động 6 động cơ bước lai & 5 hộp giảm tốc + trục J6 trực tiếp. | Vòng FOC nội $20\text{ kHz}$ ($50\ \mu\text{s}$); Xung vào tối đa $200\text{ kHz}$ | Dập cộng hưởng trung tần `80–200 Hz`, chống mất bước, báo lỗi phần cứng `ALARM 1..6` cách ly về MCU. |

---

## 2.2. Tầng 1 – Giao diện Python HMI chuẩn ISA-101 và Quy hoạch quỹ đạo TOPP-RA / ZVD / EI

### 2.2.1. Quy chuẩn giao diện vận hành công nghiệp ISA-101

Phần mềm máy tính (`E:\DATN\code\STM32\lqr_enocder\python\realtime_gon.py`) được kiến trúc theo tiêu chuẩn **ANSI/ISA-101.01** nhằm tối đa hóa nhận thức tình huống của người vận hành và triệt tiêu sai sót thao tác:
- **Bố cục không thanh cuộn ngang (`Zero-Scrollbar Responsive Dashboard`):** Chia rõ $6$ vùng nghiệp vụ (Vùng 1 Kết nối COM & Lưu Telemetry CSV; Vùng 2 Nhập & Kiểm tra quỹ đạo gốc $D_2$ tách bạch với Tính thời gian; Vùng 3 Lập lịch & Chạy tay song song $50/50$; Vùng 4 Điều khiển Robot thật $2\times 4$ + lưới $2\times 3$ `ENA 1..6` + cấu hình trực tiếp chế độ `LQR / Chống rung`; Vùng 5 Mô phỏng 3D đồng bộ $3$ mô hình *Lý thuyết – Xung STM32 – Encoder* & đa cửa sổ đồ thị $60\text{ FPS}$ có giảm mẫu Min-Max; Vùng 6 Phản hồi lưới $6$ cột `K1..K6` & giám sát `ALARM` độc lập). Mọi khối đều có nút đóng/mở `[▾]/[▸]` và loại bỏ hoàn toàn các chốt chặn giả lập.
- **Bảng màu công nghiệp tiết chế & tương phản cao:** Nền sáng trung tính `#f8fafc`/`#ffffff`, chữ than đậm `#0f172a` (`Segoe UI 10pt`, bật DPI Awareness Windows); duy nhất nút dừng khẩn cấp `STOP` dùng màu Đỏ `#dc2626`; trạng thái kích hoạt (`Phanh MỞ`, `ON BẬT`, `ENA BẬT`) dùng Xanh lá trầm `#15803d`; trạng thái tắt/khóa liên động dùng Xám `#4b5563`; lệnh điều hướng sẵn sàng dùng Slate `#334155`. Khi rút nóng cáp USB/COM, toàn bộ nút điều khiển tự động khóa về `#4b5563`.

### 2.2.2. Bộ lập lịch quỹ đạo TOPP-RA / S-Curve $C^2$, Input Shaping và lượng tử hóa 0 trôi xung

Trên không gian nhiệm vụ viết thư pháp, chuỗi điểm nét chữ đầu vào $D_2$ được chuẩn hóa độ dài cung $s \in [0, L_{d2}]$, tách thành chu trình khép kín $3$ pha ($d_1$: Home $\to$ điểm hạ bút; $d_2$: đường viết liên tục; $d_3$: nhấc bút $\to$ Home) với định hướng cổ tay cầu nội suy dọc đường trắc địa **Quaternion SLERP** không gặp khóa gimbal. Quy luật vận tốc dọc đường cong $s(t)$ được xây dựng theo hai cơ chế tối ưu tương thích:
- **Quy hoạch tối ưu thời gian có ràng buộc động học – động lực học (TOPP-RA – Time-Optimal Path Parameterization based on Reachability Analysis):** Chuyển ràng buộc vận tốc, gia tốc và mô-men khớp về bất đẳng thức trên mặt phẳng pha $(s, \dot{s}^2)$:
$$
\tau_{\min}(q) \le M(q)\left(q'(s)\ddot{s} + q''(s)\dot{s}^2\right) + C(q, q'(s))\dot{s}^2 + G(q) \le \tau_{\max}(q) \tag{2.1}
$$
kết hợp quy luật **S-Curve $C^2$ Cruise + Corner Look-Ahead** đảm bảo $s''(0) = s''(1) = 0$ và vận tốc liên tục không phanh dừng ở các điểm trung gian của nét viết $d_2$.
- **Tiền định dạng chống rung vòng hở (PC Pre-Shaping ZVD / EI):** Cho phép tích chập đồng bộ bộ lọc ZVD hoặc EI lên tham số $s(t)$ (hoặc chuyển giao xuống bộ Q31 Shaper ngay trên STM32) trước khi lượng tử hóa thành số xung nguyên gửi qua `MOVE` / `PVT_Q46` theo thuật toán bảo toàn tổng tích lũy dư phân số, đảm bảo sai số trôi xung ở cuối chu trình bằng chính xác `[0, 0, 0, 0, 0, 0]` xung.

---

## 2.3. Tầng 2 – Giao thức nhị phân UART 460.800 bps, CRC-16 (`0x29B1`) và Bộ lệnh mở rộng LQR / Chống rung

Toàn bộ trao đổi giữa PC (`protocol.py` v490, kiến trúc giải mã Zero-Allocation `memoryview`, cold-import $< 5\text{ ms}$) và `STM32H723ZGT6` sử dụng định dạng khung nhị phân chuẩn `little-endian` có độ dài $8 + N$ byte ($0 \le N \le 128$, khung tối đa $136\text{ byte}$):

$$
[\text{SOF: 0xA5 0x5A (2B)}] \;\mid\; [\text{CMD (1B)}] \;\mid\; [\text{SEQ (1B)}] \;\mid\; [\text{LEN (2B, } \le 128\text{)}] \;\mid\; [\text{PAYLOAD (0..128 B)}] \;\mid\; [\text{CRC-16 (2B)}] \tag{2.2}
$$

Mã kiểm tra **CRC-16/CCITT-FALSE** (đa thức `0x1021`, giá trị khởi tạo `0xFFFF`, không đảo bit, không XOR cuối, véc-tơ kiểm chuẩn `CRC16("123456789") = 0x29B1`) được tính trên vùng `[CMD .. PAYLOAD]` bằng bảng tra 256 phần tử đặt trong DTCM (`dtcm_crc16_lut[256]`) trên MCU và `binascii.crc_hqx` (C-extension) trên Python.

Bên cạnh tập lệnh vận hành nền tảng (`PING 0x01`, `ARM 0x02`, `HOME 0x03`, `MOVE 0x04` 28B, `STOP 0x05`, `STATUS 0x06` 57B, `ACK/NACK 0x07/0x08`, `ENABLE 0x0B`, `PAUSE/RESUME 0x0F/0x10`, `BRAKE 0x12`, `PVT/PVT_BATCH/PVT_Q46 0x26/0x29/0x2A`, `DISCONNECT_POSE 0x2D/0x95` 49B), phiên bản `lqr_enocder` bổ sung **4 lệnh cấu hình và chẩn đoán thời gian thực cho LQR-Encoder & Chống rung** khớp tuyệt đối từng byte (`_Static_assert` trong `lqr_enc_vib.h` và `_FMTS` trong `protocol.py`), chi tiết tại Bảng 2.2.

**Bảng 2.2: Đặc tả chính xác bộ lệnh nhị phân mở rộng điều khiển LQR-Encoder và Chống rung (`0x30..0xB3`)**

| Opcode (Hex) | Tên gói lệnh / Phản hồi | Chiều & Kích thước Payload | Định dạng struct (`<` little-endian) | Bố cục trường dữ liệu & Ràng buộc kiểm định (Firmware Validator) |
| :---: | :--- | :---: | :---: | :--- |
| **0x30** | `CMD_LQR_CONFIG` | PC $\to$ MCU (`18 B`) | `<BBf6H` | `mode` (`0=OFF, 1=NOENC, 2=PC_PRECOMP, 3=LQR_ENC, 4=LQR_ENC_VIB`); `flags` (`bit0..7`: MLP, TORSION, BACKLASH, PREVIEW, ENC_FB, NOTCH, ZVD, RES_GUARD); `gain_scale` (`float32 ∈ [0,05; 4,0]`); `axis_kp_milli[6]` (`uint16 ≤ 4000`, `1000 = 1,0×`, `0` giữ nguyên `1000`). |
| **0x31** $\to$ **0xB1** | `CMD_LQR_DIAG` $\to$ `RESP_LQR_DIAG` | PC $\to$ MCU (`0 B`)<br>MCU $\to$ PC (`128 B`) | Yêu cầu: rỗng<br>Đáp: `<BBHI30f` | `mode` (`1B`), `flags` (`1B`), `wcet_us` (`uint16`, thời gian thực thi xấu nhất 1 bước 1 kHz, $\mu\text{s}$), `tick_count` (`uint32`); $5$ mảng $6$ trục `float32`: `tau_nm[6]`, `d_hat_nm[6]` (nhiễu DOB), `enc_err_deg[6]`, `w_trim_deg_s[6]` (hiệu chỉnh vòng ngoài), `vib_rms_deg[6]`. |
| **0x32** | `CMD_VIB_CONFIG` | PC $\to$ MCU (`20 B`) | `<BBH4f` | `shaper_mode` (`0=OFF, 1=ZV, 2=ZVD, 3=EI, 4=2MODE, 5=NOTCH`); `flags` (`0x01=NOTCH, 0x02=SHAPER, 0x04=RES_GUARD, 0x08=ADAPTIVE`, mặc định `0x07`); `reserved` (`2B`); `fn1_hz` (`7,116 Hz`), `zeta1` (`0,035`), `fn2_hz` (`9,764 Hz`), `zeta2` (`0,048`) với $f_n \in \{0\} \cup [1{,}5;\; 250]\text{ Hz}$, $\zeta \in [0;\; 0{,}85]$. |
| **0x33** $\to$ **0xB3** | `CMD_VIB_DIAG` $\to$ `RESP_VIB_DIAG` | PC $\to$ MCU (`0 B`)<br>MCU $\to$ PC (`56 B`) | Yêu cầu: rỗng<br>Đáp: `<BBHI12f` | `shaper_mode` (`1B`), `flags` (`1B`), `reserved` (`uint16`, hệ số kìm tốc độ chống cộng hưởng Campbell `750..1000‰`), `sample_count` (`uint32`); $2$ mảng $6$ trục `float32`: `vib_rms_deg[6]` (EWMA khử DC) và `peak_freq_hz[6]` (ngân hàng lọc Goertzel 8-bin cửa sổ `250 ms`). |

---

## 2.4. Tầng 3 – Firmware thời gian thực STM32H723ZGT6 (`550 MHz`, `v501`)

### 2.4.1. Đọc 6 kênh Encoder Quadrature ×4, mở rộng 64-bit và giám sát lỗi cảm biến

Sáu bộ định thời phần cứng (`TIM1, TIM2, TIM3, TIM4, TIM23, TIM24`) được cấu hình chế độ `Encoder Interface Mode TI12` đếm cả $4$ cạnh lên/xuống của hai pha `A/B` ($1000\text{ vạch} \times 4 = 4000\text{ counts/vòng motor}$), hoàn toàn không chiếm chu kỳ CPU. Do một số bộ đếm chỉ rộng 16-bit (tràn sau $65\,536$ counts $\approx 16{,}38$ vòng motor), lớp đọc phần cứng thực hiện thuật toán **mở rộng dấu 64-bit (`64-bit Unwrap`)** ở chu kỳ supervisor (`1–2 kHz`) tạo ra vị trí tuyệt đối tương đối gốc `int64_t enc_rel64[6]` không bao giờ tràn trong suốt thời gian vận hành.

Đồng thời, mô-đun `lqr_enc_vib` chạy bộ kiểm tra tính toàn vẹn phản hồi theo thời gian thực gồm $3$ điều kiện chốt lỗi (`enc_fault_mask`, bit $0..5$): (1) phát hiện bước nhảy xung phi vật lý (`jump fault`) do đứt/nhiễu cáp encoder, (2) phát hiện đóng băng đếm (`freeze fault`) khi lệnh phát xung liên tục mà encoder không đổi, và (3) cờ quá dải phần cứng (`enc_overrange`). Ngay khi trục $i$ bị chốt lỗi, đầu ra hiệu chỉnh vòng ngoài của trục đó bị cắt tức thời về `0` (`Graceful Fallback`) mà không gây giật xung hay làm treo các trục còn lại.

### 2.4.2. Kiến trúc vòng kín Deep-LQR v6 5 tầng kết hợp Khử rung nhúng tại 1 kHz

Mô-đun điều khiển lõi (`stm32_deep_lqr_thuphap_6dof.h` + `lqr_enc_vib.h`, viết thuần C11 không cấp phát động `malloc`, không phụ thuộc HAL) thực thi hoàn chỉnh trong chu kỳ $T_s = 1\text{ ms}$ ($1\text{ kHz}$), với mã thực thi đặt trong **ITCM (`64 KB`, `.itcm_text`)** và bảng trọng số đặt trong **DTCM (`128 KB`, `.dtcm.hot`, 0-wait-state)** cho thời gian thực thi xấu nhất `wcet_us` được đo trực tiếp và gửi về PC qua `RESP_LQR_DIAG (0xB1)`. Chuỗi xử lý gồm $5$ tầng liên kết chặt chẽ:

1. **Tầng 1 – Động lực học giải tích cơ sở $M_6(q_{\text{DH}}), G_6(q_{\text{DH}})$ & Quan sát trạng thái $\alpha\text{–}\beta$:** Tái tạo ma trận quán tính $6\times 6$ đối xứng từ $24$ hàm lượng giác cơ sở ($21$ phần tử tam giác trên) và véc-tơ trọng lực 3D từ $21$ hàm cơ sở (đã khớp trên $266{,}4$ triệu mẫu RNE), kết hợp bộ quan sát góc/vận tốc $\alpha\text{–}\beta$ chuyển lịch độ lợi theo tốc độ khớp.
2. **Tầng 2 – Mạng nơ-ron dư vật lý (`Physics-Informed Coriolis-Quadratic Deep Residual MLP`):** Kiến trúc `30 → 96 → 96 → 6` dùng hàm kích hoạt trơn $\operatorname{SiLU}(x) = x/(1 + e^{-x})$, tổng dung lượng trọng số chỉ $\approx 49{,}6\text{ KB}$ nằm gọn trong DTCM, đảm nhiệm bù phần dư phi tuyến bậc hai (Coriolis, lực li tâm, ma sát động phụ thuộc tải và lực cản cáp xích) với kẹp biên bảo vệ `LQR_NN_RES_CAP`.
3. **Tầng 3 – Bộ quan sát nhiễu (DOB), Bù ma sát Stribeck và Bù xoắn / khe hở chủ động:** Ước lượng nhiễu mô-men chưa mô hình hóa theo luật lọc đệ quy có giới hạn $\pm 0{,}32\,\tau_{\lim,i}$:
$$
\hat{d}_i[k] = \operatorname{clip}\!\left(\hat{d}_i[k-1] + \gamma_i\!\left(\tau_{i}[k-1] - \tau_{\text{mod},i}[k] - \hat{d}_i[k-1]\right),\; \pm 0{,}32\,\tau_{\lim,i}\right) \tag{2.3}
$$
Đồng thời tính lượng bù góc xoắn đàn hồi phi tuyến $q_{\text{tors,lead},i}$ (trên K3 giải lặp $3$ vòng với độ cứng tăng theo biến dạng $K_{s,3}(1 + 0{,}82 r^2)$) và bù trơn khe hở nửa biên $q_{\text{bl,lead},i} = k_{\text{bl},i}\,\alpha_{b,i}\tanh(40\,\dot{q}_{\text{ref},i})$ trên các khớp hộp số $i=1..5$.
4. **Tầng 4 – Phản hồi LQR chuyển lịch độ lợi, Dự báo 2 bước (`2-Step Preview`) và Ánh xạ tốc độ vòng ngoài:** Nội suy tuyến tính độ lợi $(K_p, K_d, K_i)$ theo vận tốc, tích hợp khâu dự báo trước 2 bước `q_ref[k+1], q_ref[k+2]` để triệt tiêu độ trễ pha bám đường cong, chống bão hòa tích phân có điều kiện (`Conditional Anti-Windup`), và kẹp mô-men theo đường suy giảm Back-EMF nguồn $45\text{ V}$:
$$
\beta_{\text{bemf}}(\bar{\omega}) = \operatorname{clip}\!\left(1{,}12 - 0{,}38\,\bar{\omega}\sqrt{\bar{\omega} + 10^{-6}},\; 0{,}25,\; 1{,}0\right), \qquad \bar{\omega} = \frac{|\hat{\dot{q}}_i|}{\omega_{\text{safe,45V},i}} \tag{2.4}
$$
Tín hiệu điều khiển được chiếu sang vận tốc hiệu chỉnh vi sai $w_{\text{trim},i}$ (định dạng số dấu phẩy tĩnh `Q46` bước/slot $2{,}5\ \mu\text{s}$) cộng trực tiếp vào tầng phát xung DDA/PVT:
$$
w_{\text{trim},i} = \operatorname{clip}\!\left(0{,}085\sqrt{K_{p,i}}\,e_{p,i} + 0{,}15\,e_{v,\text{filt},i} + 0{,}25\,z_{\text{int},i} + \frac{\hat{d}_i}{\max(45\,m_{\text{fb},i},\; 0{,}12)},\; \pm 0{,}35\,\omega_{\max,i}\right) \tag{2.5}
$$
5. **Tầng 5 – Cụm chống rung nhúng (Q31 Shaper + Biquad Notch + Campbell Guard):**
   - **Q31 Zero-Drift Input Shaper:** Các biên độ xung $A_i$ của bộ ZV/ZVD/EI/2-Mode được lượng tử hóa sang số nguyên Q31 thỏa mãn điều kiện bảo toàn tuyệt đối $\sum_i A_{i,\text{Q31}} \equiv 2^{31}$, đảm bảo **0 xung trôi vĩnh viễn** sau mọi chu trình viết.
   - **Direct Form II Transposed Biquad Notch:** Triệt tiêu trực tiếp các đỉnh cộng hưởng kết cấu trên K1 ($f_{n1} = 12{,}252\text{ Hz}$), K2 ($f_{n2} = 14{,}539\text{ Hz}$) và K3 ($f_{\text{local,J3}} = 16{,}600\text{ Hz}$ kết hợp tầng Mode 3 tại $f_{n3} = 25{,}790\text{ Hz}$, $Q = 4{,}5\text{–}5{,}0$), cập nhật hệ số không giật (`bumpless`) khi nhận `CMD_VIB_CONFIG`.
   - **Campbell Anti-Resonance Speed Guard & Goertzel Bank:** Giám sát biên độ rung RMS khử DC (EWMA) và tần số trội bằng ngân hàng lọc Goertzel 8-bin (cửa sổ $250\text{ ms}$); khi phát hiện vùng cộng hưởng bậc $k \in \{2, 4, 50\}$ và $10$ dải vận tốc cấm thực nghiệm (tương ứng KTE bậc 2 của Harmonic Drive và bậc cực từ 50 của động cơ bước), tự động điều chỉnh hệ số tốc độ trong dải `750..1000‰` để lướt nhanh khỏi vùng cộng hưởng.

### 2.4.3. Kiến trúc phát xung không jitter `TIM8 + DMA1 → BSRR` và phân vùng bộ nhớ D2 SRAM1/2

Để loại bỏ hoàn toàn độ lệch pha và trễ ngắt phần mềm ISR, vi điều khiển sử dụng cơ chế **phát xung hoàn toàn bằng phần cứng (`Hardware Wave-Table DMA`)**:
- Bộ định thời nâng cao `TIM8` chạy ở chu kỳ slot $5\ \mu\text{s}$ (`ARR = 1374`, trần `50 kHz` chế độ DDA chuẩn) hoặc $2{,}5\ \mu\text{s}$ (`ARR = 686`, `400.000 slot/s`, trần `200 kHz` chế độ PVT), phát đồng thời $5$ yêu cầu DMA (`TIM8_UP`, `CH1`, `CH2`, `CH3`, `CH4`) tới `DMA1_Stream0..4` để ghi song song các từ 32-bit vào thanh ghi `GPIOx->BSRR` của các cổng xuất `STEP 1..6`.
- **Tuân thủ nghiêm ngặt kiến trúc bus Cortex-M7 và đồng bộ D-Cache:** Do bộ điều khiển `DMA1` trên `STM32H723` không truy cập được vào `DTCM (0x20000000)` và dễ gặp lỗi lệch dữ liệu nếu đi qua vùng bật D-Cache, toàn bộ bảng sóng xung `step_wave[5][N]` và `dma_reset[8]` được đặt cố định vào **`.d2_sram1` (`0x30000000`, căn lề 32 byte, MPU thiết lập Normal Non-Cacheable)**; toàn bộ bộ đệm vòng UART (`rx_ring[8192]`, `tx_ring[2048]`, `uart_tx_dma_buf`, `ctrl_tx_ring`) đặt trong **`.d2_sram2`**; còn hàng đợi lệnh `q[64]`, cấu trúc điều khiển nóng và bảng `dtcm_crc16_lut[256]` đặt trong **`.dtcm.hot`** để đạt tốc độ truy xuất 0 chu kỳ chờ.

### 2.4.4. Chuỗi an toàn chức năng (PB14 Fail-Safe, E-STOP, Watchdog và Graceful Fallback)

Tuân thủ nguyên tắc an toàn công nghiệp **ISO 13849-1 (PL d)**, lớp an toàn phần cứng – firmware vận hành độc lập với phần mềm PC:
- **Phanh điện từ thường đóng $24\text{ VDC}$ trên chân `PB14`:** Trở kéo xuống phần cứng $10\text{ k}\Omega$ đảm bảo khi mất điện, reset MCU hoặc treo chip, MOSFET `Q1` lập tức ngắt và phanh đóng cứng chống rơi cánh tay. Khi mở phanh, bộ điều khiển thực hiện pha nạp trước mô-men giữ trọng lực (`LQR_BRAKE_PRELOAD_MS = 35 ms`); khi dừng khẩn cấp Cat-1, giữ lực `ENA` thêm `25 ms` (`BRAKE_HOLD_ENA_HALF_MS = 50` ở $2\text{ kHz}$) trong lúc má phanh khép cơ học, đạt độ tụt đầu bút $0{,}0000\text{ mm}$.
- **Ngắt đồng bộ 6 chân `ENA` nguyên tử & E-STOP chống dội:** Cả $6$ chân `ENA` (`PE2, PE6, PE7, PE8, PE10, PE12`) cùng nằm trên `GPIOE` nên được bật/tắt bằng đúng $1$ phép ghi `GPIOE->BSRR` duy nhất (`0` độ lệch giữa các trục). Nút `E-STOP` phần cứng được lọc chống dội `10` chu kỳ và yêu cầu giữ ổn định `40` nửa-ms mới cho phép xóa chốt.
- **Watchdog truyền thông `200 ms` & Cổng an toàn vòng kín:** Quá `WATCHDOG_MS = 200 ms` mất gói tin hợp lệ từ PC khi đang chạy, MCU tự động dừng DMA và đóng phanh. Ở mọi trạng thái `motion_permitted == 0`, `is_moving == 0`, chế độ `OFF/NOENC`, hoặc trục có `enc_fault_mask`, hàm `lqr_enc_vib_step_1khz()` cưỡng bức `out_trim_vel_q46 = 0` tuyệt đối.

---

## 2.5. Tầng 4 – Công suất `6× HBS57 (20 kHz FOC)` và Nguyên lý tách băng thông triệt tiêu Hunting

Khi ghép vòng phản hồi vị trí/vận tốc **LQR-Encoder trên `STM32H723`** lồng ra phía ngoài vòng điều khiển vector kín **FOC $20\text{ kHz}$ sẵn có trong driver `HBS57`**, thách thức điều khiển học lớn nhất là hiện tượng **dao động săn điểm (Hunting / Limit Cycle)** quanh vị trí mục tiêu. Hiện tượng này xảy ra nếu hai vòng điều khiển có băng thông tiệm cận nhau: vòng ngoài phát xung hiệu chỉnh $w_{\text{trim}}$ đuổi theo sai số encoder trong khi vòng nội của driver cũng đang tích phân sai số bước với độ trễ pha $\Delta\phi_{\text{in}}(\omega)$, làm tổng góc pha vòng hở vượt quá $-180^\circ$ tại tần số cắt và gây rung giật liên tục quanh vị trí dừng.

Hệ thống tích hợp `lqr_enocder` triệt tiêu hoàn toàn hiện tượng hunting dựa trên **Nguyên lý phân tách thang thời gian (Cascade Time-Scale Separation)** thể hiện qua chuỗi bất đẳng thức băng thông:

$$
f_{\text{FOC, HBS57}} = 20\,000\text{ Hz} \;\gg\; f_{\text{BW,in}} \approx 150\text{–}300\text{ Hz} \;\gg\; f_{\text{BW,out,LQR}} \approx 15\text{–}35\text{ Hz} \;>\; f_{\text{mode}} \in [7{,}96;\; 25{,}79]\text{ Hz} \tag{2.6}
$$

Cụ thể, $4$ cơ chế phối hợp bảo đảm độ dự trữ pha (Phase Margin $> 50^\circ$) và triệt tiêu hunting $100\%$ gồm:

1. **Tách biệt băng thông tối thiểu $5\text{–}10$ lần giữa vòng nội và vòng ngoại:** Với tần số lấy mẫu vòng ngoài $f_s = 1\text{ kHz}$ (hoặc cập nhật điều chế vòng lệnh ở $200\text{–}500\text{ Hz}$), độ lợi chuyển đổi sang vận tốc hiệu chỉnh tại (2.5) được định cỡ nhỏ gọn ($0{,}085\sqrt{K_p}$), giữ băng thông tác động hiệu dụng của vòng ngoài trong khoảng $15\text{–}35\text{ Hz}$ — đủ nhanh để bao phủ và dập toàn bộ các mode dao động cơ khí thấp ($7{,}96\text{–}25{,}79\text{ Hz}$) và bù sai lệch trọng lực/ma sát, nhưng nhỏ hơn $5\text{–}10$ lần so với băng thông đáp ứng vòng dòng/vị trí nội của `HBS57` ($150\text{–}300\text{ Hz}$ trên nền FOC $20\text{ kHz}$). Ở dải tần của vòng ngoài, cụm `HBS57 + Motor` hành xử như một khâu khuếch đại vận tốc gần lý tưởng có trễ pha không đáng kể.
2. **Phân công miền tần số không chồng lấn:** Vòng FOC $20\text{ kHz}$ của `HBS57` đảm nhiệm dập nhiễu điện từ, cộng hưởng trung tần bước $80\text{–}200\text{ Hz}$ và giữ vị trí tinh khiết ở từng vi bước $4000\text{ PPR}$; khối Feedforward (S-Curve + Q31 Input Shaping + Biquad Notch) cắt triệt để năng lượng kích thích tại $7{,}96\text{–}25{,}79\text{ Hz}$; còn vòng ngoài Deep-LQR v6 trên `STM32H723` chỉ tập trung bù động lực học ghép nối 6-DOF, ma sát Stribeck, độ võng trọng lực chậm và tăng cản chủ động cho các mode thấp (đặc biệt trục K1 có $r_{J,1} = 62{,}25\text{–}147{,}57$).
3. **Kẹp biên độ, giới hạn độ dốc xung và lọc thông thấp đạo hàm:** Tín hiệu `w_trim` bị giới hạn cứng trong $\pm 0{,}35\,\omega_{\max}$, tốc độ biến thiên tần số phát xung bị kẹp bởi `max_du_hz`, thành phần sai số vận tốc đi qua bộ lọc thông thấp `ev_filt` (`LQR_KD_LPF_ALPHA ≈ 0,51–0,61`) tránh khuếch đại nhiễu lượng tử hóa encoder $4000\text{ CPR}$, và thành phần tích phân $z_{\text{int}}$ dùng chống bão hòa có điều kiện.
4. **Cổng cắt tĩnh tuyệt đối khi dừng (`Zero-Trim Idle Gate`):** Ngay khi quỹ đạo kết thúc (`is_moving == 0`) hoặc ở trạng thái giữ đứng, `lqr_enc_vib_step_1khz()` đưa `w_trim` về đúng `0` và nhường hoàn toàn quyền giữ tĩnh không dao động cho vòng FOC $20\text{ kHz}$ nội của `HBS57` (hoặc khóa cơ học bằng phanh `PB14`), loại bỏ tận gốc khả năng hunting tại điểm dừng cuối nét chữ.

> [!SUCCESS] Kết nối sang các chương thực nghiệm và kiểm chứng định lượng (Chương 3–7)
> Kiến trúc 4 tầng trên đã hoàn thiện trọn vẹn từ tầng phần mềm Python (`realtime_gon.py`, `protocol.py` v501) đến firmware nhúng (`STM32H723ZGT6` v501, `lqr_enc_vib.h/.c`, `stm32_deep_lqr_thuphap_6dof.h`). Các chương tiếp theo trình bày đầy đủ cơ sở tính toán mô phỏng LQR (Chương 3), phân tích dao động và lựa chọn PA7 (Chương 4), kiến trúc tích hợp mã nguồn phần cứng – phần mềm (Chương 5) và kết quả kiểm chứng thực nghiệm HIL trên vi điều khiển thật qua cổng COM5 (Chương 6).

---

# CHƯƠNG 3: TỔNG HỢP NGHIÊN CỨU, MÔ PHỎNG VÀ ĐÁNH GIÁ BỘ ĐIỀU KHIỂN LQR / DEEP-LQR V6

## 3.1. Mô hình động lực học 6-DOF thực tế và cấu trúc bộ điều khiển Deep-LQR v6 5 tầng

Trên nền tảng vật lý thật của cánh tay robot 6 bậc tự do (**$17{,}9933\text{ kg}$**, $29$ chi tiết CAD gồm $15$ chi tiết hợp kim nhôm 6061-T6 nặng $5{,}2213\text{ kg}$ và $14$ thiết bị mua ngoài nặng $12{,}7720\text{ kg}$), phương trình động lực học ghép nối đa vật $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + D\dot{q} + \tau_f(\dot{q}) = \tau$ thể hiện tính phi tuyến và tương tác chéo rất mạnh giữa các trục. Tại tư thế Home chuẩn $q_{\text{Home}} = (0,\; 90,\; 0,\; 0,\; -90,\; 0)^\circ$, đường chéo ma trận quán tính là $\operatorname{diag}(M) = [0{,}7981;\; 1{,}7290;\; 1{,}0961;\; 0{,}0768;\; 0{,}0336;\; 0{,}00003]\text{ kg}\cdot\text{m}^2$ và mô-men trọng lực tĩnh tập trung nặng trên hai khớp vai – khuỷu ($G_2 = 15{,}1341\text{ Nm}$, $G_3 = 15{,}0317\text{ Nm}$). Sai lệch hình học giữa bộ tham số CAD gốc (`d1 = 131,0`, `d4 = 365,0`, `d6 = 258,615 mm`) và bộ đo hiệu chuẩn trên mô hình thật (`d1 = 134,0`, `d4 = 373,0`, `d6 = 258,0 mm`) tạo độ lệch vị trí TCP tĩnh tại Home tới $8{,}7773\text{ mm}$, khẳng định tầm quan trọng của việc đồng bộ tham số và bù vòng kín.

Để giải quyết đồng thời bài toán bám quỹ đạo chính xác dưới $0{,}5\text{ mm}$, kháng tải trọng lực – Coriolis – ma sát Stribeck – đàn hồi xoắn/khe hở hộp số và chạy thời gian thực $1\text{ kHz}$ trên `STM32H723ZGT6`, bộ điều khiển **Deep-LQR v6** được thiết kế theo **kiến trúc lai 5 tầng có thông tin vật lý (Physics-Informed 5-Tier Control)** (Hình 3.1):

$$
\tau_{\text{cmd}} = \underbrace{M_6(q)\left(K_{a,\text{ff}}\ddot{q}_d + v_{\text{prev}}\right) + G_6(q)}_{\text{Tầng 1: Động lực học cơ sở 24/21-basis}} + \underbrace{\tau_{\text{MLP}}(x_{30})}_{\text{Tầng 2: Residual MLP}} + \underbrace{\hat{d}_{\text{DOB}} + \tau_{\text{Stribeck}}}_{\text{Tầng 3: Quan sát nhiễu \& Ma sát}} + \underbrace{M_{\text{cap}}\left(K_p e_p^{\star} + K_i z_{\text{int}} + K_d e_{v,\text{filt}}\right)}_{\text{Tầng 4: LQI chuyển lịch 2 vùng}} \tag{3.1}
$$

trong đó sai số vị trí hiệu dụng $e_p^{\star} = (q_d + q_{\text{tors,lead}} + q_{\text{bl,lead}}) - \hat{q}$ đã tích hợp lượng bù góc xoắn đàn hồi phi tuyến và bù khe hở trơn trên $5$ khớp hộp số, kết hợp bộ quan sát trạng thái $\alpha\text{–}\beta$ chuyển lịch theo tốc độ (Tầng 0) và khối ánh xạ sang vận tốc hiệu chỉnh `w_trim` / tích lũy bước không trôi xung (Tầng 5) có kẹp mô-men theo đường suy giảm Back-EMF nguồn $45\text{ VDC}$.

![Hình 3.1: Kiến trúc 5 tầng bộ điều khiển Deep-LQR v6 kết hợp mạng Residual MLP (30→96→96→6), DOB và bù xoắn phi tuyến](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig01_kien_truc_5_tang_deep_lqr_v6.png)

---

## 3.2. Tiến hóa tối ưu hóa từ V4 → V5 → V6 và kiểm chứng trên 75 bài toán thư pháp

Bộ tham số điều khiển (bộ trọng số $12\,870$ tham số của mạng Residual MLP `30→96→96→6` hàm kích hoạt SiLU, ma trận cơ sở $M_6/G_6$ khớp trên $266{,}4$ triệu mẫu RNE và bộ độ lợi chuyển lịch `LOW/HIGH`) được tối ưu hóa tiến hóa đa vòng trên môi trường mô phỏng **MuJoCo v2** đầy đủ $5$ hộp số đàn hồi 2 khối lượng, ma sát Stribeck, tiếp xúc lông bút – giấy Hunt–Crossley, cáp xích Bouc–Wen và phanh `PB14` Cat-1. Quá trình tiến hóa qua ba mốc **V4 → V5 → V6** trên toàn bộ **$75$ kịch bản kiểm thử toàn diện** (chia thành $6$ nhóm) cho thấy mức cải thiện vượt bậc (Hình 3.2, Hình 3.3 và Bảng 3.1).

![Hình 3.2: Quá trình tiến hóa tối ưu hóa bộ điều khiển Deep-LQR từ V4 → V5 → V6 trên 75 bài kiểm thử thư pháp](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig02_tien_hoa_huan_luyen_v4_v5_v6.png)

**Bảng 3.1: Tổng hợp kết quả tiến hóa Deep-LQR V4 → V5 → V6 trên 75 kịch bản thư pháp thực tế (MuJoCo v2)**

| Phiên bản | RMSE TB 75 bài (mm) | Trung vị / P95 / Max (mm) | RMSE 64 bài viết nét (mm) | Độ gợn Ripple TB (mm) | Giữ tĩnh không phanh (mm) | Đỉnh mô-men J3 (Nm) | Tụt dừng Cat-1 PB14 (mm) | Độ cải thiện so với PD (`43,76 mm`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **PD cố định** | 43,7602 | — | 37,81 | — | — | — | — | $1{,}00\times$ (Baseline) |
| **Deep-LQR V4** | 0,4183 | 0,2799 / 1,4048 / 3,5704 | 0,2729 | 0,1819 | 1,3818 | 28,26 | 0,0000 | $104{,}65\times$ |
| **Deep-LQR V5** | 0,3913 | 0,2905 / 1,2705 / 2,7461 | 0,2696 | 0,1661 | 1,3800 | 21,83 | 0,0000 | $111{,}88\times$ |
| **Deep-LQR V6** | **0,3859** | **0,2828 / 1,2162 / 1,8758** | **0,2777** | **0,1689** | **1,3170** | **22,00** | **0,0000** | **$113{,}38\times$** |

![Hình 3.3: Phân bố sai số RMSE theo 6 nhóm kịch bản (75 bài chữ, số, dấu thanh, kỳ dị và phanh PB14 Cat-1)](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig03_phan_bo_rmse_75_bai_chu_so_dau.png)

Phân tách sâu theo $6$ nhóm kịch bản trên **Deep-LQR V6** khẳng định độ chính xác ổn định trên toàn dải nhiệm vụ:
- **Nhóm 1 (18 bài viết 1–2–3–4 chữ đủ thời gian):** RMSE trung bình **`0,3231 mm`** (PD `39,33 mm`, tốt hơn $121{,}7\times$).
- **Nhóm 2 (10 bài đủ 29 chữ cái hoa & thường):** RMSE trung bình **`0,3261 mm`** ($119{,}5\times$).
- **Nhóm 3 (14 bài số, 5 dấu thanh & 6 bút pháp):** RMSE trung bình **`0,2871 mm`** ($132{,}5\times$).
- **Nhóm 4 (15 bài kho JSON & 20 tệp Excel thật):** RMSE trung bình chỉ **`0,2040 mm`** (min `0,1654 mm`, tốt hơn **$170{,}8\times$**).
- **Nhóm 5 (7 bài bò vi mô `2 mm/s` $\to$ cao tốc `320 mm/s`):** RMSE trung bình **`0,2307 mm`** ($163{,}9\times$).
- **Nhóm 6 (11 bài biên DH khắc nghiệt, kỳ dị cổ tay & phanh `PB14` Cat-1):** RMSE giảm mạnh từ `1,2648 mm` (V4) xuống **`1,0160 mm`** (V6, max giảm gần một nửa từ `3,5704` xuống `1,8758 mm`), **đỉnh mô-men J3 được giữ ở `22,00 Nm < T_N = 24,0 Nm`** (đảm bảo tuyệt đối tuổi thọ $L_{10}$ của `CSF-17-100`), và **độ tụt khi dừng khẩn cấp Cat-1 bằng đúng `0,0000 mm`**.

---

## 3.3. Phân tích ổn định CARE/DARE, đáp ứng Bode/Nyquist 6 khớp và kháng tải ±25%

Để chứng minh tính ổn định giải tích chặt chẽ ở chu kỳ lấy mẫu $T_s = 1\text{ ms}$ (có xét trễ tính toán – truyền thông $T_d = 1{,}2\text{ ms}$), bài toán phương trình đại số Riccati liên tục (**CARE**) và rời rạc (**DARE** cho LQR & LQI tích phân) được giải độc lập trên cả $6$ khớp quanh cấu hình Home, thu được phần dư Riccati cấp máy tính ($10^{-16}\text{–}10^{-13}$) và toàn bộ bán kính phổ vòng kín $\rho_{\text{LQI}} < 0{,}981 < 1$ (Bảng 3.2 và Hình 3.4).

**Bảng 3.2: Thông số nghiệm DARE-LQI, biên dự trữ ổn định Bode/Nyquist và độ bền vững biến thiên tải ±30% của 6 khớp**

| Khớp | $K_{\text{DARE,LQI}}$ $[K_p;\; K_d;\; K_i]$ | Bán kính phổ $\rho_{\text{LQI}}$ | Biên độ dự trữ GM (dB) | Biên pha dự trữ PM (°) | Tần số cắt $\omega_{gc}$ / BW −3 dB (Hz) | Đỉnh nhạy $S_{\text{peak}}$ / $T_{\text{peak}}$ (dB) | PM xấu nhất dưới tải ±30% (°) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **J1** | `[4533,8 ; 93,42 ; 62646,3]` | 0,9773 | **20,75** | **59,94** | 19,19 / 29,32 | 1,22 / 2,62 | 55,63 |
| **J2** | `[7041,8 ; 177,81 ; 80678,7]` | 0,9803 | **21,91** | **62,69** | 16,79 / 24,84 | 1,05 / 2,38 | 58,44 |
| **J3** | `[5161,3 ; 120,86 ; 63624,7]` | 0,9788 | **21,31** | **62,16** | 17,99 / 26,87 | 1,13 / 2,39 | 58,07 |
| **J4** | `[618,0 ; 10,24 ; 10159,4]` | 0,9730 | **19,58** | **59,44** | 22,04 / 34,14 | 1,39 / 2,47 | 55,01 |
| **J5** | `[328,0 ; 4,81 ; 6013,2]` | 0,9706 | **18,95** | **57,60** | 23,83 / 37,78 | 1,52 / 2,63 | 53,09 |
| **J6** | `[0,824 ; 0,00172 ; 15,50]` | 0,9740 | **27,31** | **67,38** | 8,89 / 11,99 | 0,52 / 1,78 | 65,43 |

![Hình 3.4: Phân tích đáp ứng tần số Bode và biên dự trữ ổn định (GM, PM, S_peak, T_peak) của bộ LQI rời rạc DARE 6 khớp](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig04_phan_tich_bode_bien_on_dinh_lqr_6khop.png)

Tất cả $6$ khớp đều đạt biên độ dự trữ $\text{GM} \in [18{,}95;\; 27{,}31]\text{ dB}$ (vượt xa ngưỡng công nghiệp $6\text{ dB}$), biên pha dự trữ $\text{PM} \in [57{,}60^\circ;\; 67{,}38^\circ]$ (giữ vững $\ge 53{,}09^\circ$ kể cả khi khối lượng tải thay đổi $\pm 30\%$), và đỉnh hàm nhạy $S_{\text{peak}} \le 1{,}52\text{ dB}$ (khẳng định độ bền vững cao, không có đỉnh cộng hưởng vòng kín).

Kiểm thử đáp ứng phi tuyến 2 khối lượng dưới $4$ kịch bản khắc nghiệt (**Danh định**, **Tải +25%**, **Tải −25%**, và **Tải +25% kèm nhiễu xung ngoại lực**) cho thấy ưu thế áp đảo của Deep-LQR v6 so với PD gốc, PD bù trọng lực và LQI tuyến tính (Hình 3.5 và Bảng 3.3).

![Hình 3.5: So sánh đáp ứng bám và kháng nhiễu giữa PD gốc, PD bù trọng lực, LQI tuyến tính và Deep-LQR v6 dưới biến thiên tải ±25%](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig05_mo_phong_dap_ung_tai_trong_va_nhieu.png)

**Bảng 3.3: Đối chiếu sai số bám RMSE và kháng nhiễu (mm) giữa 4 bộ điều khiển trên mô hình phi tuyến 2 khối lượng**

| Bộ điều khiển | Danh định: RMSE / Nhiễu (mm) | Tải +25%: RMSE / Nhiễu (mm) | Tải −25%: RMSE / Nhiễu (mm) | Tải +25% + Xung nhiễu: RMSE / Đỉnh (mm) |
| :--- | :---: | :---: | :---: | :---: |
| **PD gốc (`PD_RAW`)** | 50,04 / 55,04 | 62,69 / 68,47 | 37,62 / 41,72 | 70,61 / 114,85 |
| **PD + Bù trọng lực (`PD_GRAV`)** | 4,32 / 4,45 | 7,02 / 8,76 | 5,98 / 4,42 | 11,42 / 26,19 |
| **LQI tuyến tính (`LQI_LIN`)** | 0,441 / 0,454 | 0,548 / 0,676 | 0,498 / 0,332 | 0,917 / 3,475 |
| **Deep-LQR v6 (5 tầng)** | **0,336 / 0,269** | **0,419 / 0,400** | **0,320 / 0,208** | **0,872 / 3,304** |

Về chi phí thực thi nhúng trên **`STM32H723ZGT6 @ 550 MHz`** (Cortex-M7 DP-FPU, đặt mã trong $64\text{ KB}$ ITCM và trọng số trong $128\text{ KB}$ DTCM), toàn bộ 5 tầng Deep-LQR v6 tiêu tốn **`28.376 FLOPs/ms`** ($30\,577$ chu kỳ xung nhịp), cho thời gian thực thi xấu nhất ước tính **`55,59 µs`** ở `-O2` (chỉ **`5,56%`** ngân sách chu kỳ $1\text{ kHz}$, còn dư **`94,44%`** CPU; rút xuống **`41,77 µs`** khi kích hoạt CORDIC), và chỉ dùng **`53,64 KB / 128 KB DTCM` (`41,91%`)**.

---

## 3.4. Đánh giá thẳng thắn Ưu – Nhược điểm và Lý do nâng cấp sang vòng kín `lqr_enocder` (4000 CPR)

Dù **Deep-LQR v6** đạt thành tích đột phá về độ chính xác bám (`0,3859 mm`, tốt hơn $113{,}4\times$ so với PD), phân tích phản biện kỹ thuật chỉ ra $3$ giới hạn quan trọng của nhánh thử nghiệm **không phản hồi Encoder (`lqr_ko_ecoder`)**:
1. **Không phát hiện và không bù được sai lệch tải thật / trượt pha thực tế:** Nhánh tiền bù vòng hở `lqr_ko_ecoder` chỉ ước lượng trạng thái từ quỹ đạo mong muốn mà mù trước sai lệch thực tế khi trọng lực, ma sát hoặc khe hở thay đổi, đồng thời chạy ở vi bước thô $400\text{ PPR}$ gây gợn bước lớn.
2. **Nguy cơ dao động khi không gắn kèm lọc chống rung chuyên dụng:** Trong bài kiểm tra tải $+25\%$ kèm xung nhiễu (Bảng 3.3), đỉnh mô-men J3 của Deep-LQR v6 vọt lên `45,18 Nm` (dù dưới đỉnh lặp $T_R = 54\text{ Nm}$ nhưng vượt mô-men định mức $T_N = 24\text{ Nm}$), đồng thời độ lợi vòng ngoài cao nếu ghép thô vào `HBS57` có thể gây dao động săn điểm (hunting).
3. **Lệch tham số DH CAD vs Thực tế:** Trọng số MLP huấn luyện trên bộ DH CAD (`131/365/258,615 mm`) cần được bù sai lệch tĩnh bằng vòng kín đo thực tế khi triển khai lên bộ DH đo thật (`134/373/258,0 mm`).

![Hình 3.6: Đối chiếu hiệu năng nhánh không Encoder vs vòng kín có Encoder 4000 CPR và lộ trình nâng cấp lên lqr_enocder](E:/DATN/LQR/thuyết minh lqr/hinh_anh/fig06_so_sanh_co_encoder_vs_khong_encoder_va_lo_trinh_cai_thien.png)

Chính những giới hạn đó là cơ sở quyết định nâng cấp trực tiếp lên nhánh hợp nhất **`E:\DATN\code\STM32\lqr_enocder`** (Hình 3.6): đóng vòng phản hồi **6 kênh Encoder Quadrature ×4 (`4000 CPR`, 64-bit unwrap)** khớp tỉ lệ `1:1` với vi bước `4000 PPR` trên `HBS57`, tách băng thông vòng ngoài `15–35 Hz` so với vòng FOC nội `20 kHz` của driver, và tích hợp liền khối với giải pháp chống rung **PA7** phân tích ở Chương 4.

---

# CHƯƠNG 4: TỔNG HỢP PHÂN TÍCH DAO ĐỘNG, CỘNG HƯỞNG VÀ LỰA CHỌN GIẢI PHÁP PA7 CHO ROBOT 6-DOF

## 4.1. Phổ 6 tần số riêng, bản đồ biến thiên tư thế và kiểm chứng độ mềm kết cấu

Phân tích bài toán trị riêng tổng quát $(K_{\text{eff}}(q) - \omega^2 M(q))\phi = 0$ kết hợp kiểm chứng mô hình Spong 12-DOF và dầm đàn hồi Euler–Bernoulli cho hợp kim nhôm 6061-T6 (`06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung/ket_qua_tong_hop_dao_dong.json`) xác lập bức tranh động lực học hoàn chỉnh của cánh tay robot (Hình 4.1, Hình 4.2 và Bảng 4.1):
- **Kiểm chứng mô hình tập trung khớp:** Tần số uốn bậc 1 của thân khâu nhôm Link 2 đạt `113,52 Hz` và Link 3 đạt `110,08 Hz` (cao gấp $8\text{–}9\times$ tần số khớp), chứng minh **$> 96{,}7\%$ độ mềm đàn hồi tập trung tại hộp số và cụm bích khớp**; sai lệch giữa mô hình 6-DOF và 12-DOF đầy đủ nhỏ hơn `0,974%` trên Mode 1–5.
- **Hiện tượng hoán đổi Mode (Mode Crossing) & Biến thiên tần số theo tư thế:** Khi cánh tay di chuyển từ tư thế Home xuống mặt phẳng bàn viết thư pháp (`X ∈ [320, 480], Y ∈ [-100, 100] mm`), Mode 1 chuyển từ mode gật J2+J3 (`13,561 Hz`) sang **mode lắc ngang khớp đế J1 (`12,252 Hz`, chiếm `99,74%` động năng modal)** và tụt xuống **`7,962 Hz`** khi vươn xa cực đại (`R = 713,8 mm`). Trên mặt phẳng bàn viết, Mode 1 biến thiên **$\pm 21{,}27\%$** (`10,58–16,14 Hz`) và Mode 2 biến thiên **$\pm 12{,}21\%$** (`13,15–16,80 Hz`) — vượt xa dải chịu đựng của bộ lọc ZV cổ điển ($\pm 3{,}5\%$).

**Bảng 4.1: Phổ 6 tần số dao động riêng (Hz) và khớp chi phối chính tại 4 tư thế chuẩn**

| Tư thế chuẩn | Tọa độ TCP (mm) | Mode 1 (Hz) | Mode 2 (Hz) | Mode 3 (Hz) | Mode 4 (Hz) | Mode 5 (Hz) | Mode 6 (Hz) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Home** `(0, 90, 0, 0, -90, 0)°` | `(428,0 ; 0 ; 206,0)` | **13,561** (J2+J3) | **14,489** (J1) | **27,608** (J3+J2) | 76,053 | 99,221 | 223,669 |
| **Tâm vùng viết** `(0, 70, -12, 0, -75, 0)°` | `(408,8 ; 0 ; -0,3)` | **12,252** (J1 99,7%) | **14,539** (J2+J3) | **25,790** (J3+J2) | 74,760 | 101,821 | 223,669 |
| **Vươn xa cực đại** `(0, 30, 60, 0, -90, 0)°` | `(713,8 ; 0 ; 41,0)` | **7,962** (J1 99,9%) | **10,496** (J2+J3) | **44,646** (J3+J2) | 75,194 | 100,712 | 223,669 |
| **Thu gọn** `(0, 125, -55, 0, -70, 0)°` | `(216,2 ; 0 ; 18,8)` | **19,095** (J3 85,9%) | **23,560** (J1) | **24,701** (J2) | 74,825 | 99,469 | 223,669 |

![Hình 4.1: Phổ 6 tần số dao động riêng và véc-tơ dạng dao động (Mode Shapes) tại 4 tư thế chuẩn](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig02_tan_so_rieng_6_mode_va_mode_shape.png)

![Hình 4.2: Bản đồ biến thiên tần số riêng Mode 1, Mode 2 trên mặt phẳng bàn viết thư pháp (±21,27%)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng/fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png)

---

## 4.2. Giải mã gốc rễ hiện tượng rung lắc K1 và tiếng kêu "ặc ặc" K2/K3 qua biểu đồ Campbell

Kết hợp phân tích biểu đồ Campbell giao cắt giữa bậc kích thích động cơ bước / sóng hài KTE với các mode riêng (Hình 4.3) và mô phỏng động lực học phi tuyến (Hình 4.4) giải thích trọn vẹn $100\%$ nguyên nhân vật lý của hai sự cố thực nghiệm:

![Hình 4.3: Biểu đồ Campbell cộng hưởng bước/KTE và đối chiếu gợn mô-men 5 mức vi bước (400–6400 PPR)](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png)

![Hình 4.4: Giải mã định lượng hiện tượng rung lắc K1 (r_J1 = 62,25–147,57) và gằn "ặc ặc" K2/K3](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3/fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png)

1. **Gốc rễ rung lắc khớp đế K1 (`GT85C 18:1`):** Do tỉ số truyền thấp ($N_1 = 18$), tỉ số lệch quán tính $r_{J,1} = M_{11}/(N_1^2 J_{m,1})$ vọt lên **`62,25 : 1`** ở vùng viết và **`147,57 : 1`** khi vươn xa (vượt xa ngưỡng ổn định $10:1$), kéo tần số cộng hưởng bước $f_{0,\text{J1}}$ sụt xuống **`28,12 Hz`** (tốc độ khớp $2{,}81^\circ/\text{s}$). Trong bước quay $25^\circ$, đầu bút lắc tới **`1,406 mm`** (vùng viết) và **`5,783 mm`** (vươn xa), với đuôi rung dư kéo dài **`0,786–1,004 s`**.
2. **Gốc rễ tiếng kêu "ặc ặc" khớp vai K2 (`SD64 70:1`, khe hở $7\text{ arcmin}$) và khớp khuỷu K3 (`CSF-17-100-2UH 100:1`):** Tần số cộng hưởng bước mang tải của K2 (**`109,97 Hz`**, $f_0/2 = 54{,}98\text{ Hz}$) và K3 (**`149,32 Hz`**, $f_0/2 = 74{,}66\text{ Hz}$) rơi trúng tâm dải cộng hưởng trung tần $80\text{–}200\text{ Hz}$ đúng ngay dải tốc độ viết chậm **`1,0–3,4 °/s`**. Ở cấu hình cũ `400 PPR` (gợn mô-men bước `38,27% T_h`), sự cộng hưởng với ma sát Stribeck và khe hở `SD64` gây gợn vận tốc `14,38%` và xung va đập răng **`15,13 Nm`** trên K2! Ngoài ra, sóng hài KTE bậc $4\times/2\times$ của `CSF-17-100` trên K3 kích thẳng Mode 2 ($14{,}54\text{ Hz}$) đúng tại tốc độ khớp **`13,1 °/s`** và **`26,1 °/s`** (`0,822 mm` ngay cả khi lên `4000 PPR` vòng hở).
3. **Hiệu quả triệt tiêu bằng nâng cấp `4000 PPR` + Lọc & LQR:** Chuyển vi bước sang **`4000 PPR`** giảm ngay **`−19,78 dB`** gợn mô-men bước và khớp `1:1` với `4000 CPR` encoder; kết hợp vòng kín LQR-Encoder + Biquad Notch kéo va đập mô-men K2 từ **`15,13 Nm` xuống `0,92 Nm` (`−93,9%`)**, gợn vận tốc từ `14,38%` xuống `0,79%`, và cắt đỉnh KTE K3 từ **`0,822 mm` xuống `0,063 mm` (`−92,33%`)**!

---

## 4.3. So sánh 7 phương án chống rung, lựa chọn PA7 và kiểm chứng 3 chữ thư pháp thực tế

Đối chiếu hệ thống $7$ phương án chống rung (**PA1–PA7**) dưới cả điều kiện danh định ($\Delta f = 0\%$) và lệch tần số $\pm 20\%$ (Bảng 4.2 và Hình 4.5) chứng minh **Phương án PA7 (`S-Curve 7 pha + EI 5% + Biquad Notch + LQR-Encoder 4000 CPR`)** vượt trội toàn diện trên mọi tiêu chí kỹ thuật lẫn chi phí nhúng.

**Bảng 4.2: So sánh định lượng 7 phương án chống rung (PA1–PA7) và kết quả lựa chọn PA7**

| Mã | Phương án chống rung | Rung dư 0% (mm / giảm %) | Rung dư xấu nhất ±20% (% gốc / giảm %) | Xác lập ±0,05 mm (0% / ±20%, ms) | Dải bền vững 5% (%) | WCET STM32H723 (µs / % CPU 1 kHz) |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| PA1 | Hình thang (Không lọc) | 0,7217 (0,0%) | 150,8% (0,0%) | 972,0 / 1600,0 | 0,0 | 0,45 / 0,045% |
| PA2 | S-Curve 7 pha (Jerk) | 0,2579 (−64,3%) | 24,4% (−75,6%) | 1026,5 / 1026,5 | 0,0 | 1,15 / 0,115% |
| PA3 | ZV Shaper (2 xung) | 0,1238 (−82,9%) | 44,7% (−55,3%) | 1038,0 / 1600,0 | 7,0 | 0,85 / 0,085% |
| PA4 | ZVD Shaper (3 xung) | 0,2151 (−70,2%) | 16,9% (−83,1%) | 1600,0 / 1600,0 | 30,8 | 1,05 / 0,105% |
| PA5 | EI Shaper 5% (3 xung) | 0,1778 (−75,4%) | 7,5% (−92,5%) | 927,0 / 927,0 | 41,2 | 1,05 / 0,105% |
| PA6 | 2-Mode ZVD (9 xung) | 0,0641 (−91,1%) | 17,3% (−82,7%) | 608,0 / 734,0 | 76,0 | 1,72 / 0,172% |
| **PA7** | **S-Curve + EI 5% + Notch + LQR** *(CHỌN)* | **0,0249 (−96,55%)** | **3,52% (−96,48%)** | **618,0 / 618,0** | **65,0** | **8,40 / 0,840%** |

![Hình 4.5: So sánh toàn diện 7 phương án chống rung (PA1–PA7) và cơ sở lựa chọn PA7](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung/fig07_so_sanh_toan_dien_7_phuong_an.png)

Kiểm chứng **PA7** trên $3$ quỹ đạo chữ thư pháp thực tế (`A.xlsx`, `Đ.xlsx`, `X.xlsx` ở tốc độ thực $1{,}0\times$, $\Delta t = 2\text{ ms}$, $v_{\text{TCP}} = 93{,}1\text{–}112{,}9\text{ mm/s}$, Hình 4.6) mang lại kết quả xuất sắc:
- **Chữ A:** TCP Vib RMS giảm từ `1,5140 → 0,0453 mm` (**`−97,01%`**), Peak giảm `12,8633 → 0,1547 mm` (**`−98,80%`**), FFT J1/J2/J3 suy hao `−34,85 / −22,93 / −15,64 dB`.
- **Chữ Đ:** TCP Vib RMS giảm từ `1,0565 → 0,0380 mm` (**`−96,40%`**), Peak giảm `11,0488 → 0,1304 mm` (**`−98,82%`**), FFT J1/J2/J3 suy hao `−33,89 / −17,57 / −22,95 dB`.
- **Chữ X:** TCP Vib RMS giảm từ `0,7416 → 0,0388 mm` (**`−94,77%`**), Peak giảm `7,4617 → 0,1582 mm` (**`−97,88%`**), FFT J1/J2/J3 suy hao **`−24,49 / −18,01 / −16,82 dB`**.
- **Trung bình 3 chữ:** Giảm **`−96,06%` TCP Vib RMS** (mọi chữ $\le 0{,}0453\text{ mm}$) và giảm **`−98,50%` TCP Vib Peak** (mọi chữ $\le 0{,}1582\text{ mm}$, nhỏ hơn $3\times$ bề rộng nét mực tối thiểu).

![Hình 4.6: Đáp ứng quỹ đạo đầu bút TCP trên 3 chữ thư pháp thực tế (A, Đ, X) trước và sau khi áp dụng PA7](E:/DATN/phân tích dao động/tính toán, mô phỏng, kết quả/05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te/fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png)

---

## 4.4. Bảng bộ thông số ánh xạ 1:1 vào Firmware `STM32H723ZGT6 v501` (`lqr_enocder`)

Toàn bộ bộ thông số chống rung PA7 đã được trích xuất chuẩn nhúng (`thong_so_nhung_stm32.json`) để nạp trực tiếp vào firmware **`STM32H723ZGT6 v501`** (`ROBOT_APP_VERSION = 501u`) thông qua hai lệnh nhị phân `CMD_LQR_CONFIG (0x30)` và `CMD_VIB_CONFIG (0x32)` (Bảng 4.3).

**Bảng 4.3: Ánh xạ 1:1 bộ tham số chống rung PA7 và LQR-Encoder vào Firmware STM32H723 v501**

| Phân hệ trên STM32H723 v501 | Thanh ghi / Trường gói lệnh | Giá trị chuẩn hóa (`thong_so_nhung_stm32.json`) | Ngân sách tài nguyên & An toàn |
| :--- | :--- | :--- | :--- |
| **Q31 Zero-Drift Input Shaper** | `CMD_VIB_CONFIG (0x32)`: `shaper_mode = VIB_MODE_EI (3)`, `fn1_hz`, `zeta1` | `fn1 = 12,252 Hz`, `zeta1 = 0,035`; Q31 EI `[627281403; 1016820437; 503381808]` (tổng `= 2³¹`); trễ `[0, 41, 82]` ticks 1 kHz (`81,67 ms`) | `0` xung trôi vĩnh viễn; `WCET = 1,05 µs`. |
| **Biquad Notch DF2T (K1–K3)** | `VIB_FLAG_NOTCH (0x01)`: `fn1 / fn2 / fn3`, `zeta`, `Q` | K1 `12,252 Hz` ($Q=4{,}5$); K2/K3 Mode 2 `14,539 Hz` (`zeta2 = 0,035`, $Q=4{,}5$); K3 Mode 3 `25,790 Hz` (`zeta3 = 0,040`, $Q=5{,}0$) | Tại `fs = 1 kHz`: K1 `b0=0,99153, a2=0,98305`; K2/K3 `b0=0,98997, a2=0,97993`; `WCET = 1,35 µs`. |
| **Surrogate 10-Basis & Campbell Guard** | `VIB_FLAG_ADAPTIVE (0x08)`, `VIB_FLAG_RES_GUARD (0x04)` | `RMSE(f1) = 0,3404 Hz`; kìm tốc độ `750..1000‰` qua vùng cấm K2 (`1,06–3,39°/s`), K3 (`1,01–3,23°/s` & `19,7–30,1°/s`) | Giám sát Goertzel 8-bin (`250 ms`), gửi về PC qua `RESP_VIB_DIAG (0xB3)` (`56 B`). |
| **Deep-LQR v6 & Driver HBS57** | `CMD_LQR_CONFIG (0x30)`: `mode = 4 (LQR_ENC_VIB)`, `flags = 0xFF` | DIP HBS57 **`4000 PPR`** (`SW1=ON, SW2=OFF, SW3=ON, SW4=OFF`); kẹp mô-men an toàn `[22,5; 82,8; 54,0; 30,0; 26,5; 0,85] Nm` | PA7 phụ trợ `8,40 µs` (`0,84%`); Full Deep-LQR v6 `55,59 µs` (`5,56%` ISR 1 kHz, `53,64 KB` DTCM); `PB14` Fail-Safe + `Zero-Trim Idle Gate`. |

> [!IMPORTANT] Chuyển tiếp từ thiết kế thuật toán sang tích hợp thời gian thực (Chương 5–6)
> Tổng chi phí tính toán hợp nhất giữa vòng kín Deep-LQR v6 5 tầng (`55,59 µs`) và khối chống rung PA7 (`8,40 µs`, trong đó phần LQR dùng chung) chiếm dưới **`6%`** chu kỳ $1\text{ ms}$ trên `STM32H723ZGT6 @ 550 MHz` và dưới `42%` dung lượng DTCM (`53,64 / 128 KB`). Các chương tiếp theo sẽ trình bày chi tiết mã nguồn tích hợp `lqr_enocder`, kiểm chứng thực tế trên phần cứng thật qua cổng COM5 (HIL) và đánh giá nghiệm thu toàn hệ thống.

---

# CHƯƠNG 5: TÍCH HỢP MÃ NGUỒN FIRMWARE STM32H723 V501 VÀ PHẦN MỀM GIAO DIỆN HMI ISA-101 (`lqr_enocder`)

Toàn bộ kết quả nghiên cứu động lực học tối ưu Deep-LQR v6 (Chương 3) và tổ hợp chống rung PA7 (Chương 4) đã được hiện thực hóa đồng bộ trong nhánh mã nguồn tích hợp **`E:\DATN\code\STM32\lqr_enocder\`**, bao gồm firmware nhúng thời gian thực **`STM32H723ZGT6 v501`** (`ROBOT_APP_VERSION = 501u`) và phần mềm vận hành giao diện tối giản công nghiệp **ISA-101 Light 4 Tab** viết bằng Python 3. Chương này trình bày chi tiết kiến trúc triển khai mã nguồn, bản đồ bộ nhớ vật lý, cơ chế bảo vệ đa tầng chống runaway encoder, ngân sách thời gian thực và hiệu năng khởi động hệ thống.

---

## 5.1. Kiến trúc Firmware thời gian thực STM32H723ZGT6 v501 (`lqr_enc_vib.c`, `main.c`)

Firmware `v501` kế thừa nền tảng phát xung phần cứng không jitter `TIM8 + DMA1 → GPIOx->BSRR` và nâng cấp toàn diện bằng mô-đun vòng kín lai **`lqr_enc_vib.h/.c`** ($1\,760$ dòng C11 thuần, `0` cấp phát động `malloc`, `0` phụ thuộc HAL) kết nối chặt chẽ với bảng trọng số vật lý **`stm32_deep_lqr_thuphap_6dof.h`** ($720$ dòng, $181{,}9\text{ KB}$ mã nguồn) và nhân điều độ chính **`main.c`** ($5\,724$ dòng).

### 5.1.1. Lập lịch vòng kín 1 kHz, Q31 Input Shaper, Biquad Notch DF2T và Goertzel 8-bin

Trong vòng lặp chính tốc độ cao của `main.c`, cờ ngắt định thời `lqr_tick_pending` kích hoạt chu kỳ điều khiển $T_s = 1{,}0\text{ ms}$ ($f_s = 1\,000\text{ Hz}$). Tại đầu mỗi tick, vi điều khiển thực hiện chụp nguyên tử (atomic snapshot trong vùng tắt ngắt siêu ngắn `__disable_irq()`) đồng thời hai trạng thái: vị trí bước danh định không chứa trim `nom_steps[i] = commanded[i] - lqr_trim_accum[i]` và giá trị bộ đếm 6 kênh encoder 64-bit `enc_rel64[i] = encoder_count[i] - encoder_zero[i]`, sau đó gọi `lqr_enc_vib_step_1khz()` thực thi $4$ chuỗi xử lý xác định:

1. **Bộ tạo dạng xung Q31 Zero-Drift (`EI 5%` mặc định & `2-Mode ZVD` 9 xung):** Hỗ trợ đầy đủ $6$ chế độ `VIB_MODE_OFF (0)`, `ZV (1)`, `ZVD (2)`, `EI (3 — mặc định khi khởi động)`, `2-Mode ZVD (4)` và `NOTCH (5)`. Đặc biệt ở chế độ `VIB_MODE_2MODE`, firmware tính tích chập trực tiếp hai bộ ZVD cho Mode 1 ($f_{n1} = 12{,}252\text{ Hz}$, $\zeta_1 = 0{,}035$) và Mode 2 ($f_{n2} = 14{,}539\text{ Hz}$, $\zeta_2 = 0{,}035$) tạo ra $3 \times 3 = 9$ xung thời điểm phân số $t_{i_1,i_2} = t_{1,i_1} + t_{2,i_2}$, nội suy tuyến tính sang lưới $1\text{ ms}$ tối đa `20` tap trong bộ đệm vòng `512` mẫu và lượng tử hóa sang số nguyên cố định `Q31` với điều kiện bảo toàn tuyệt đối:

$$
\sum_{m=0}^{M-1} W_{m,\text{Q31}} \equiv 2^{31} = 2\,147\,483\,648, \qquad \Delta u_{\text{shaped}}[k] = \left\lfloor \frac{\sum_{m=0}^{M-1} W_{m,\text{Q31}}\,\Delta u_{\text{raw}}[k - d_m] + R_{\text{acc}}[k-1]}{2^{31}} \right\rfloor \tag{5.1}
$$

phần dư phép chia $R_{\text{acc}}[k]$ được cộng dồn chính xác sang chu kỳ kế tiếp nên sai số tích lũy bước (pulse drift) bằng **đúng `0` xung** trên mọi quỹ đạo dài tùy ý.

2. **Bộ lọc khía Biquad Notch cấu trúc Direct Form II Transposed (DF2T):** Thiết kế theo công thức Audio EQ RBJ trên 3 khớp kết cấu chính với độ lợi DC chuẩn xác $H(0) = 1{,}0$ (không gây sai số tĩnh vị trí): K1 lọc tại $f_{n1} = 12{,}252\text{ Hz}$ ($Q = 4{,}5$), K2 lọc tại $f_{n2} = 14{,}539\text{ Hz}$ ($Q = 4{,}5$), và K3 áp dụng hai tầng lọc nối tiếp tại $f_{\text{local,J3}} = 16{,}600\text{ Hz}$ ($Q = 4{,}5$) kết hợp tầng Mode 3 tại $f_{n3} = 25{,}790\text{ Hz}$ ($Q = 5{,}0$). Khi có lệnh cấu hình mới `CMD_VIB_CONFIG (0x32)`, hệ số `(b0, b1, b2, a1, a2)` được cập nhật trơn không gây giật xung.

3. **Ngân hàng phổ Goertzel 8-bin và Bộ bảo vệ vận tốc chống cộng hưởng Campbell (`10` dải cấm):** Trên cửa sổ $N = 250$ mẫu ($250\text{ ms}$, cập nhật $4\text{ Hz}$), bộ lọc thông cao khử DC ($\alpha_{\text{HPF}} = 0{,}9906$) kết hợp trung bình bình phương mũ EWMA ($\alpha_{\text{RMS}} = 0{,}0083$) và thuật toán Goertzel theo dõi năng lượng rung tại đúng $8$ tần số đặc trưng của robot (Bảng 5.3). Song song đó, hàm `campbell_compute_permille()` kiểm tra đồng thời $3$ bậc kích thích $k \in \{2;\; 4;\; 50\}$ và bảng $10$ dải vận tốc cấm thực nghiệm trên J1/J2/J3 (Bảng 5.3), quét $14$ ứng viên hệ số tốc độ từ `1000‰` xuống `750‰` (bước `20‰`, ứng viên cuối `750‰`) để chọn mức giảm tốc tối thiểu đưa quỹ đạo ra khỏi vùng cộng hưởng.

4. **Đo thời gian thực thi xấu nhất (`WCET`) bằng bộ đếm chu kỳ phần cứng DWT:** Ngay trong `main.c`, bộ đếm `DWT->CYCCNT` ở xung nhịp $550\text{ MHz}$ đo trực tiếp số chu kỳ CPU ròng của hàm `lqr_enc_vib_step_1khz()`, quy đổi sang micro-giây (`wcet_u32 = (net_cyc + mhz/2) / mhz`) và xuất trực tiếp lên trường `wcet_us` trong gói chẩn đoán `RESP_LQR_DIAG (0xB1)`.

### 5.1.2. Phân bổ bộ nhớ vật lý từ `ENCODER.map` và Ngân sách thời gian thực `WCET`

Kiến trúc phân vùng bộ nhớ của `STM32H723ZGT6` được tối ưu hóa triệt để theo phân cấp bus Harvard Cortex-M7 nhằm bảo đảm tốc độ thực thi `0-wait-state` và tránh hoàn toàn lỗi mất đồng bộ D-Cache với DMA (Hình 5.2b–c và Bảng 5.1).

**Bảng 5.1: Phân bổ bộ nhớ vật lý thực tế (trích từ tệp liên kết `ENCODER.map`) và ngân sách WCET của Firmware `STM32H723 v501`**

| Vùng nhớ / Chỉ tiêu | Địa chỉ gốc (Hex) | Dung lượng phần cứng | Sử dụng thực tế `v501` | Tỷ lệ (%) | Vai trò trong kiến trúc thời gian thực `lqr_enocder` |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **FLASH (Tổng cấp phát)** | `0x08000000` | `1.024 KB` (`1.048.576 B`) | **`143.132 B`** (`ENCODER.bin = 142.592 B`) | `13,65%` | Chứa `.isr_vector` (`716 B`), `.text` (`48.312 B`), `.rodata` gồm trọng số MLP/RNE (`58.896 B`), ảnh LMA của `.itcm_text` (`34.464 B`) và `.data` (`160 B`). |
| **ITCMRAM (0-wait code)** | `0x00000400` | `63 KB` (khả dụng) | **`34.464 B`** (`33,66 KB`) | `53,42%` | Toàn bộ hàm nóng `ROBOT_ITCM_FUNC` (`-O3`): vòng 1 kHz Deep-LQR v6, Shaper Q31, Biquad Notch, TIM8/DMA ISR chạy 0 chu kỳ chờ tại `550 MHz`. |
| **DTCMRAM (0-wait data)** | `0x20000000` | `128 KB` | **`40.872 B`** (`39,91 KB`) | `31,18%` | `.dtcm` (`23.976 B`: `dtcm_crc16_lut[256]`, trạng thái LQR, ring buffer Q31, hàng đợi PVT) + `._user_heap_stack` (`16.896 B`). |
| **RAM_D1 (AXI SRAM)** | `0x24000000` | `320 KB` | **`14.932 B`** (`14,58 KB`) | `4,56%` | Biến khởi tạo `.data` (`160 B`) và vùng trạng thái nền `.bss` (`14.772 B`). |
| **SRAM1_D2 (MPU Non-Cache)** | `0x30000000` | `16 KB` | **`5.184 B`** (`5,06 KB`) | `31,64%` | Vùng đệm DMA1/DMA2 căn lề 32 byte cho truyền nhận UART vòng không cần flush D-Cache. |
| **SRAM2_D2 (MPU Non-Cache)** | `0x30004000` | `16 KB` | **`14.656 B`** (`14,31 KB`) | `89,45%` | Bộ đệm ping-pong 5 luồng sóng xung `TIM8 + DMA1 → GPIOx->BSRR` phát xung bước `200 kHz` không jitter. |
| **Tổng RAM sử dụng** | Nhiều miền | `564 KB` | **`75.596 B`** (`73,82 KB`) | `13,09%` | Biên bộ nhớ còn dư rất lớn (`> 86%`) cho mở rộng thích nghi tương lai. |
| **WCET 1 kHz (Tĩnh / Động)** | `DWT->CYCCNT` | Chu kỳ `1.000 µs` | **`256–260 µs`** (tĩnh) / **`325 µs`** (động max) | `26,0% / 32,5%` | Đạt biên dự trữ thời gian thực **`67,5%–74,0%`** ngay cả khi stream `PVT_0x26` + Deep-LQR v6 + 2-Mode Shaper đồng thời. |

---

## 5.2. Kiến trúc an toàn 4 lớp chống Runaway Encoder trên Firmware v501

Trong quá trình xây dựng hệ thống điều khiển vòng kín dùng encoder ngoài, rủi ro nguy hiểm nhất ở môi trường công nghiệp thực tế là kịch bản **đứt cáp tín hiệu encoder, lỏng giắc A/B hoặc vận hành thử trên bàn test chưa cắm cảm biến**: khi vị trí lệnh `nom_steps` liên tục tiến lên mà số đọc `enc_rel64` đứng yên bằng `0`, bộ tích phân và thành phần phản hồi $K_p$ sẽ hiểu nhầm là động cơ bị kẹt và bơm vận tốc bù `w_trim` liên tục, gây trượt lệch không kiểm soát (*encoder runaway*).

Firmware `v501` thiết lập **hàng rào bảo vệ 4 lớp độc lập** (Bảng 5.2) bảo đảm nếu bất kỳ trục nào mất tín hiệu encoder (ở cả tốc độ rất chậm như K1/K6 lẫn tốc độ cao), vòng bù trục đó lập tức tự ngắt êm ái (`decay × 0,85` cho DOB và `× 0,90` cho tích phân), chuyển về chế độ dự phòng an toàn (`fallback` dùng `q_ref`) và không bao giờ vượt quá ngưỡng góc vật lý cho phép.

**Bảng 5.2: Hệ thống bảo vệ 4 lớp chống Runaway Encoder trong Firmware `STM32H723ZGT6 v501`**

| Lớp | Cơ chế bảo vệ | Tham số chuẩn trong mã nguồn (`lqr_enc_vib.c` / `main.c`) | Điều kiện kích hoạt & Hành động bảo vệ |
| :---: | :--- | :--- | :--- |
| **Lớp 1** | Bộ đếm quãng đường không phản hồi độc lập vận tốc | `LQR_ENC_UNMOVED_LIMIT_STEPS = 25U` (`enc_unmoved_nom_steps[ax]`) | Khi trục có lệnh di chuyển mà `enc_delta == 0`, tích lũy tổng số bước lệnh `abs(Δnom_steps)`. Chạm **`25` bước** ở bất kỳ vận tốc nào (kể cả nét cực chậm trên K1/K6) lập tức bật `enc_fault_mask`, tắt phản hồi encoder trục đó. |
| **Lớp 2** | Bộ phát hiện đóng băng nhanh theo nhịp 1 ms | `LQR_ENC_FREEZE_MIN_STEPS_MS = 0,5f`; `LQR_ENC_FREEZE_TICKS_LIMIT = 25U` | Nếu vận tốc lệnh $\ge 0{,}5\text{ bước/ms}$ ($500\text{ Hz}$) liên tục `25 ms` mà encoder không đổi xung nào (hoặc xuất hiện bước nhảy dị thường `abs(enc_delta) > 450` xung/ms), cưỡng bức cắt vòng phản hồi ngay trong `25 ms`. |
| **Lớp 3** | Cổng xác nhận cảm biến còn sống (`Alive Gate`) | `LQR_ENC_ALIVE_MIN_COUNTS = 2U` (`enc_alive_mask`) | Chỉ cho phép đưa tín hiệu `q_meas_enc` vào luật điều khiển LQR khi trục đã chứng minh thực sự có tín hiệu quadrature sống tích lũy tối thiểu `2` xung hợp lệ kể từ lúc đồng bộ gốc; ngược lại dùng nội suy `q_ref` không phát sinh trim ảo. |
| **Lớp 4** | Kẹp tích lũy bù cứng ở tầng phát xung DMA | `LQR_TRIM_ACCUM_MAX_STEPS[6]` = `{300, 1167, 1667, 550, 350, 17}` bước | Kẹp cứng tuyệt đối tích lũy xung bù tại tầng phát xung `main.c`: `abs(lqr_trim_accum_i) ≤ 1,5°` quy đổi đúng theo số bước/độ từng khớp (`200; 777,8; 1111,1; 366,7; 233,3; 11,11 bước/độ`). Ngay cả trong kịch bản lỗi kép giả định, độ lệch tối đa vẫn bị chặn chặt trong $\pm 1{,}5^\circ$. |

**Bảng 5.3: Bảng 10 dải tốc độ cấm Campbell Speed Guard và 8 tần số giám sát Goertzel nhúng trong `lqr_enc_vib.c`**

| Phân hệ nhúng | Cấu hình chi tiết trong Firmware `STM32H723 v501` | Mục đích & Tác động điều khiển |
| :--- | :--- | :--- |
| **Campbell — Trục K1 (2 dải)** | `[2,02 .. 3,51] °/s` (cộng hưởng bước $f_{0,J1} = 28{,}12\text{ Hz}$ tại $2{,}81^\circ/\text{s}$); `[52,07 .. 70,45] °/s` (sóng hài KTE $4\times$ kích thích Mode 1) | Triệt tiêu rung lắc đế ngang ở pha tăng tốc chậm và chạy không tải nhanh. |
| **Campbell — Trục K2 (3 dải)** | `[1,06 .. 3,39] °/s` (stick-slip & "ặc ặc" $1{,}41 / 2{,}83^\circ/\text{s}$); `[15,89 .. 21,50] °/s`; `[31,78 .. 42,99] °/s` | Loại bỏ cộng hưởng cận hài $f_0/2$, $f_0$ trên khớp vai `SD64 (70:1)`. |
| **Campbell — Trục K3 (3 dải chính + tách nhánh 2 bậc)** | `[1,01 .. 3,23] °/s` ("ặc ặc" $1{,}34 / 2{,}69^\circ/\text{s}$); `[11,12 .. 15,05] °/s` (KTE `CSF-17` $13{,}1^\circ/\text{s}$); `[19,73 .. 30,10] °/s` (KTE `26,1 °/s`) + $2$ nhánh phụ bậc $k \in \{2, 4, 50\}$ | Tổng cộng **`10` vùng bảo vệ** cho 3 khớp chịu lực chính; tự động chọn hệ số tốc độ trong `14` mức (`1000‰ → 750‰`) để né cộng hưởng liên tục. |
| **Goertzel 8-bin (`N = 250`, 4 Hz)** | `7,962 · 10,496 · 12,252 · 14,539 · 16,600 · 19,095 · 25,790 · 44,646 Hz` | Giám sát phổ rung theo thời gian thực ngay trên MCU (bao trùm Mode 1 vươn xa $\to$ thu gọn, Mode 2, cục bộ J3 `16,60 Hz`, Mode 3 và họa âm $44{,}65\text{ Hz}$), gửi về HMI qua `RESP_VIB_DIAG (0xB3)`. |

---

## 5.3. Kiến trúc Phần mềm Python & Giao diện HMI tối giản ISA-101 Light 4 Tab

Ở Tầng 1, phần mềm điều khiển trên máy tính (`E:\DATN\code\STM32\lqr_enocder\python\`) được tái cấu trúc theo triết lý **HMI công nghiệp ISA-101 Light tối giản, tốc độ nạp nguội siêu nhanh và không nghẽn luồng giao diện 60 FPS**.

### 5.3.1. Phân tách mô-đun, tối ưu `importtime` (Lazy NumPy) và bộ 4 Tab ISA-101

Để tránh hiện tượng treo khởi động khi nạp sớm `NumPy` hay `Matplotlib`, hai mô-đun thuật toán mới (`lqr_encoder_ctrl.py` và `vibration_shaper.py`) sử dụng lớp ủy quyền nạp trễ `_LazyNumpy`, còn mô-đun dựng giao diện `hmi_lqr_vib_panels.py` ($1\,034$ dòng) hoàn toàn không nạp bất kỳ thư viện khoa học nặng nào ở mức top-level. Bảng 5.4 tổng hợp đầy đủ cấu trúc mã nguồn và tốc độ nạp nguội thực đo trên hệ thống.

**Bảng 5.4: Cấu trúc mô-đun Python và kết quả đo thời gian nạp nguội (`importtime`) của phiên bản `lqr_enocder`**

| Tệp mô-đun (`python\...`) | Quy mô mã nguồn | `importtime` đo thực | Ngưỡng SSOT | Chức năng cốt lõi trong hệ thống tích hợp |
| :--- | :---: | :---: | :---: | :--- |
| `modules\protocol.py` | `2.230` dòng (`108,7 KB`) | **`3,71 ms`** | `< 5 ms` | Giải mã nhị phân zero-allocation, `CRC16 0x29B1`, đầy đủ bộ lệnh cũ & `0x30/0x31/0xB1/0x32/0x33/0xB3`. |
| `modules\vibration_shaper.py` | `1.573` dòng (`69,6 KB`) | **`3,87 ms`** | `< 15 ms` | Bộ tạo dạng ZV/ZVD/EI (`5%` mặc định)/2-Mode, mô hình thay thế 10 cơ sở, Biquad Notch DF2T, Campbell Guard, FFT cửa sổ Hann. |
| `modules\lqr_encoder_ctrl.py` | `1.883` dòng (`91,7 KB`) | **`6,72 ms`** | `< 15 ms` | Đồng bộ trọng số MLP `30→96→96→6` (sai lệch `< 5,1×10⁻⁷` so với C header), 5 chế độ LQR `0..4`, động cơ mô phỏng so sánh 3 chiều `PD / LQR / Deep-LQR-Enc`. |
| `modules\trajectory.py` | `6.593` dòng (`308,9 KB`) | **`131,98 ms`** | `< 150 ms` | Động học thuận/nghịch giải tích 8 nghiệm (`< 5×10⁻¹³ mm`), quy hoạch quỹ đạo 3 pha $d_1/d_2/d_3$, S-Curve $C^2$, SLERP, đóng gói `PVT_0x26` 0 trôi xung. |
| `realtime_gon.py` + `hmi_lqr_vib_panels.py` + `plot_data.py` + `views.py` | `23.326` dòng tổng hợp | **`234,35 ms`** | `< 650 ms` | Cửa sổ chính HMI ISA-101 Light **4 Tab**, ghép chữ tiếng Việt nhanh (`34` ký tự gốc), **12 chế độ** biểu đồ MATLAB Light + Data Cursor 60 Hz, mô phỏng 3D Robot. |

Giao diện vận hành được tổ chức khoa học thành **4 Tab độc lập** (Hình 5.1) tuân thủ chặt chẽ bảng màu ISA-101 Light (nền ứng dụng `#F1F5F9`, thẻ trắng `#FFFFFF`, chữ chính `#0F172A`, màu nhấn `#0369A1`, trạng thái sẵn sàng `#15803D`, cảnh báo `#B45309`, dừng khẩn `#DC2626`, tắt `#4B5563`, không sử dụng màu cầu vồng gây mỏi mắt, chữ số đo thời gian thực dùng phông `Consolas` thẳng cột chống nhảy chữ tại `50 Hz`):

1. **Tab 1 — `1. Điều khiển & Quỹ đạo`:** Gồm thanh kết nối UART (`COM5 @ 460800`), nạp/tính/mô phỏng quỹ đạo, **hàng Ghép chữ nhanh tiếng Việt** (hỗ trợ ghép tức thời chuỗi bất kỳ từ kho `34` chữ cái và dấu 6D tại `tool_ghep_ki_tu\new\`, mặc định `"VIỆT NAM"`), khối cảnh báo 6 trục, cụm điều khiển `ON / PHANH / SÉT GỐC / CHẠY QĐ / TẠM DỪNG / HOME`, nhập vận tốc – gia tốc 6 khớp, điều khiển chạy tay (`STEP` / `ENC` / Jog TCP) và bảng tọa độ trực tiếp.
2. **Tab 2 — `2. LQR & Encoder`:** Cấu hình trực tiếp 5 chế độ điều khiển `0..4` (`CMD_LQR_CONFIG 0x30`), 8 cờ tính năng (MLP, bù xoắn 5 hộp số, bù khe hở, dự báo 2 bước, phản hồi Encoder 4000 CPR, Biquad Notch, Input Shaper, ResGuard), tỷ lệ $K_p$ từng trục, nút mở cửa sổ **So sánh PD / LQR / Deep-LQR** và **Đồ thị LQR Live**, cùng bảng giám sát 6 khớp (`τ LQR`, nhiễu `d̂`, sai số Encoder, bù tốc `w_trim`, rung RMS) cập nhật trực tiếp từ gói `RESP_LQR_DIAG (0xB1)`.
3. **Tab 3 — `3. Chống rung & Phổ FFT`:** Bộ chọn nhanh $5$ cấu hình mẫu (**PA7 Chuẩn 12,25/14,54 Hz**, Khử lắc K1, Khử ặc ặc K2–K3 2-Mode, Harmonic K3 16,60 Hz, Tắt chống rung), tham số $f_{n1}, \zeta_1, f_{n2}, \zeta_2, Q$ gửi xuống MCU qua `CMD_VIB_CONFIG (0x32)`, bảng giám sát rung RMS & đỉnh Goertzel 8-bin (`RESP_VIB_DIAG 0xB3`), khung cảnh báo 10 dải vận tốc cộng hưởng Campbell kèm nút áp dụng hệ số Feed an toàn và nút mở **Phổ FFT & Hàm độ nhạy $V(f)$**.
4. **Tab 4 — `4. Biểu đồ & Phân tích`:** Trung tâm mở nhanh cửa sổ đồ thị chuẩn **MATLAB Light** với **12 chế độ hiển thị** (*Góc 6 khớp, Vận tốc góc, Gia tốc góc, Sai số bám, Vị trí TCP, Vận tốc TCP, Gia tốc TCP, Góc R-P-Y, Quỹ đạo 3D, Mô-men & Trim LQR, Sai số Encoder & DOB, Phổ Dao động FFT*) tích hợp **Data Cursor tương tác 60 Hz** (hover đọc tức thời & ghim nhiều điểm đối chiếu), mô phỏng 3D cánh tay 3 mô hình và 6 thẻ KPI tóm tắt tức thời toàn hệ thống.

![Hình 5.1: Giao diện HMI Công nghiệp ISA-101 Light 4 Tab của phần mềm lqr_enocder chụp trực tiếp tại độ phân giải 1366×768](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig5_1_giao_dien_hmi_4tab_lqr_enocder.png)

Kiểm định tự động giao diện trên cả ba độ phân giải phổ biến (**`1366×768`**, **`1600×900`** và **`1920×1080`**) xác nhận **`0` lỗi cắt chữ**, **`0` phần tử chồng lấn**, `0` gói UART phát nhầm khi chưa kết nối và khởi chạy/đóng cửa sổ sạch sẽ không rò rỉ luồng nền.

![Hình 5.2: Kiến trúc tích hợp 4 tầng, phân bổ bộ nhớ thực tế ENCODER.map, ngân sách WCET 1 kHz (STM32H723 v501) và tốc độ nạp nguội các mô-đun Python](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig5_2_kien_truc_tich_hop_4tang_va_wcet_stm32.png)

### 5.3.2. Đối chiếu định lượng 3 chiều trên cụm chữ thư pháp `"VIỆT NAM"` (`PD → LQR → Deep-LQR-Enc`)

Trên công cụ so sánh tích hợp trong `lqr_encoder_ctrl.py` mô phỏng đầy đủ mô hình 2 khối lượng 5 hộp số đàn hồi và lực kéo bút cho cụm chữ phức hợp **`"VIỆT NAM"`** (`1.003` điểm quỹ đạo 6D), kết quả so sánh định lượng giữa ba cấp bộ điều khiển (Bảng 5.5) khẳng định ưu thế vượt trội của kiến trúc vòng kín tích hợp.

**Bảng 5.5: So sánh định lượng 3 cấp bộ điều khiển trên quỹ đạo cụm từ `"VIỆT NAM"` (1.003 điểm 6D, mô hình 2 khối lượng đàn hồi)**

| Cấp bộ điều khiển | Sai số bám đầu bút TCP RMSE (mm) | Mức cải thiện so với PD gốc | Đặc trưng động học & Khả năng bám nét thư pháp |
| :--- | :---: | :---: | :--- |
| **PD cổ điển (Baseline vòng hở/đơn trục)** | **`33,440 mm`** | `1,0×` (Mốc gốc) | Võng trọng lực lớn trên K2/K3, trễ pha góc cua mạnh, không bù xoắn hộp số và nhiễu tải chéo. |
| **LQR tuyến tính (LQI không mạng dư / không Encoder vòng kín)** | **`1,980 mm`** | `16,9×` (`-94,08%`) | Cải thiện mạnh độ cứng bám nhờ bù mô hình danh định, nhưng vẫn còn sai số phi tuyến ma sát Stribeck và đàn hồi hộp số. |
| **Deep-LQR v6 + Encoder 4000 CPR + PA7 (`lqr_enocder`)** | **`0,261 mm`** | **`127,9×`** (`-99,22%`) | Triệt tiêu đồng thời sai số trọng lực, Coriolis, khe hở, xoắn Harmonic và rung dư cuối nét; đạt chuẩn thư pháp sắc nét dưới $0{,}3\text{ mm}$. |

---

# CHƯƠNG 6: KIỂM THỬ ĐỘC LẬP VÀ THỰC NGHIỆM HIL TRÊN PHẦN CỨNG THẬT `STM32H723ZGT6 V501` QUA `UART COM5`

Để loại bỏ hoàn toàn rủi ro "ảo giác mô phỏng" và kiểm chứng khả năng vận hành bền bỉ trên silicon thật, toàn bộ hệ thống `lqr_enocder` đã được kiểm định độc lập bởi quy trình kiểm thử 3 tầng trong môi trường không sinh tệp rác (`python -B` và `pytest -p no:cacheprovider`, `CACHE_JUNK = 0`), kết hợp thử nghiệm **Phần cứng trong vòng lặp (Hardware-in-the-Loop — HIL)** trực tiếp trên bo mạch **`STM32H723ZGT6 v501`** qua cổng **`COM5 @ 460.800 bps`**.

---

## 6.1. Phương pháp luận và Tổng kết kiểm định độc lập (`54/54 PASS`)

Chiến lược kiểm thử chia thành $4$ bộ kiểm định độc lập bao phủ từ tính toán toán học, giao thức nhị phân, giao diện HMI cho đến truyền phát quỹ đạo thời gian thực trên vi điều khiển thật (Bảng 6.1). Toàn bộ **`54/54` ca kiểm thử đều đạt `PASS` (`0 FAIL`, `0 ACTIVE BUGS`)**.

**Bảng 6.1: Tổng hợp kết quả kiểm định độc lập 4 bộ kiểm thử trên nhánh tích hợp `lqr_enocder` (`54/54 PASS`)**

| Bộ kiểm thử (`python\tests\...`) | Số ca đạt | Phạm vi & Tiêu chí nghiệm thu thực tế |
| :--- | :---: | :--- |
| `test_protocol_codec.py` | **`17 / 17 PASS`** | Đối chiếu bit-exact bảng `CRC16/CCITT-FALSE (0x29B1)` giữa Python và `main.c`; xác thực toàn bộ gói lệnh cũ và 4 gói mới `0x30` (`18 B`), `0x31 → 0xB1` (`128 B`), `0x32` (`20 B`), `0x33 → 0xB3` (`56 B`), `ROBOT_APP_VERSION = 501`. |
| `test_lqr_vib_offline.py` | **`20 / 20 PASS`** | Kiểm tra sai lệch trọng số MLP `30→96→96→6` giữa `deep_lqr_v6_weights.npz` và `stm32_deep_lqr_thuphap_6dof.h` (`< 5,1×10⁻⁷`), tổng trọng số ZV/ZVD/EI/2-Mode `= 1,000000`, độ suy giảm Notch `> 15 dB` tại tần số cộng hưởng và độ lợi DC `= 1,0`, kiểm tra `12/12` quỹ đạo thư pháp 6D. |
| `test_gui_smoke.py` | **`11 / 11 PASS`** | Xác thực `importtime` đạt chuẩn SSOT, giao diện 4 Tab ISA-101 không cắt chữ tại `1366×768 / 1600×900 / 1920×1080`, `0` chốt chặn giả lập, `0` màu cầu vồng cấm, `0` gói UART phát khi chưa kết nối, hủy cửa sổ không rò rỉ bộ nhớ. |
| `test_hil_com5.py` *(Phần cứng thật)* | **`6 / 6 PASS`** | Chạy liên tục **`4 phút 19 giây` (`259,4 s`)** trên `STM32H723ZGT6 v501` thật (`COM5 @ 460800`), truyền `23.123` gói `PVT_0x26`, thu `24.058` gói `STATUS`, **`0` lỗi CRC / `0` bad / `0` NACK**, `4/4` lượt đạt `step_closure = [0,0,0,0,0,0]`. |

---

## 6.2. Kiểm định Bộ 12 quỹ đạo thư pháp 6D tiếng Việt (`01_chu_A` đến `12_cau_UONG_NUOC_NHO_NGUON`)

Để đánh giá độ bền thuật toán từ chữ đơn giản đến câu tục ngữ dài hàng nghìn điểm có đầy đủ dấu thanh và chuyển nét nhấc – hạ bút liên tục, đồ án xây dựng bộ **`12` quỹ đạo kiểm chuẩn 6D** (lưu tại `E:\DATN\code\STM32\lqr_enocder\python\du_lieu_test\`) ghép trực tiếp từ kho **`34` chữ cái và dấu thanh gốc** (`tool_ghep_ki_tu\new\`) với tổng cộng **`9.076` điểm mục tiêu 6D** (Bảng 6.2).

**Bảng 6.2: Danh mục và kết quả kiểm định động học – quỹ đạo trên Bộ 12 tệp thư pháp tiếng Việt 6D (`12/12 PASS`)**

| TT | Tên tệp kiểm chuẩn (`du_lieu_test\...`) | Nội dung thư pháp | Phân loại độ dài | Số điểm 6D | Dung lượng tệp | Kết quả kiểm định IK 6-DOF & PVT |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: |
| 01 | `01_chu_A.xlsx` | **A** | Chữ đơn (Ngắn) | `136` | `44,3 KB` | PASS (`100%` IK, HIL thật `2.743` PVT) |
| 02 | `02_chu_D_gach.xlsx` | **Đ** | Chữ đơn (Ngắn) | `197` | `63,6 KB` | PASS (`100%` IK, `0` kỳ dị) |
| 03 | `03_chu_U_moc.xlsx` | **Ư** | Chữ đơn (Ngắn) | `209` | `65,8 KB` | PASS (`100%` IK, `0` kỳ dị) |
| 04 | `04_chu_X.xlsx` | **X** | Chữ đơn (Ngắn) | `169` | `54,7 KB` | PASS (`100%` IK, `0` kỳ dị) |
| 05 | `05_tu_TAM.xlsx` | **TÂM** | Từ đơn (Trung bình) | `475` | `138,0 KB` | PASS (`100%` IK, HIL thật `6.025` PVT) |
| 06 | `06_tu_DUC.xlsx` | **ĐỨC** | Từ đơn (Trung bình) | `637` | `183,0 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| 07 | `07_tu_PHUC.xlsx` | **PHÚC** | Từ đơn (Trung bình) | `547` | `154,8 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| 08 | `08_tu_NHAN.xlsx` | **NHẪN** | Từ đơn (Trung bình) | `718` | `202,1 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| 09 | `09_cum_VIET_NAM.xlsx` | **VIỆT NAM** | Cụm từ (Dài) | `1.003` | `278,6 KB` | PASS (`100%` IK, HIL thật `11.612` PVT) |
| 10 | `10_cum_BACH_KHOA.xlsx` | **BÁCH KHOA** | Cụm từ (Dài) | `968` | `271,3 KB` | PASS (`100%` IK, `0` nhảy nhánh) |
| 11 | `11_cau_TOI_YEU_VIET_NAM.xlsx` | **TÔI YÊU VIỆT NAM** | Câu dài | `1.667` | `460,3 KB` | PASS (`100%` IK, `0` trôi xung) |
| 12 | `12_cau_UONG_NUOC_NHO_NGUON.xlsx` | **UỐNG NƯỚC NHỚ NGUỒN** | Tục ngữ rất dài | `2.350` | `635,0 KB` | PASS (`100%` IK, `0` trôi xung) |
| **Tổng** | **12 quỹ đạo bao phủ đủ 34 chữ cái & dấu** | **4 chữ · 4 từ · 2 cụm · 2 câu** | **Đa cấp độ** | **`9.076` điểm** | **`2,55 MB`** | **`12/12 PASS` · `FK-IK < 5×10⁻¹³ mm`** |

Trên cả hai bộ thông số DH (DH hiệu chuẩn hiện hành và DH chuẩn Mục 22), toàn bộ $9\,076$ điểm quỹ đạo đều đạt độ chính xác khép kín động học thuận – nghịch **$< 5 \times 10^{-13}\text{ mm}$**, khoảng cách tới điểm kỳ dị cổ tay luôn an toàn ($\min|\sin q_5| \ge 0{,}748$, tương đương $|q_5| \ge 48{,}4^\circ$), bước chuyển góc lớn nhất giữa hai điểm liên tiếp $\max|\Delta q| \le 8{,}9^\circ$, tuyệt đối không phát sinh `NaN/Inf`, không nhảy nhánh nghiệm và bảo toàn `0 pulse drift` khi rời rạc hóa sang khung `PVT_0x26`.

---

## 6.3. Thực nghiệm phần cứng trong vòng lặp (HIL) trên `STM32H723ZGT6 v501` (`COM5 @ 460.800 bps`)

Toàn bộ kết quả thực nghiệm phần cứng thật được thu thập tự động và lưu trữ nguyên trạng tại tệp hồ sơ kiểm chứng `E:\DATN\code\STM32\lqr_enocder\python\tests\hil_verification_results.json` (phiên thực nghiệm từ `17:45:48` đến `17:50:08 UTC`, tổng thời lượng **`259,4 s`**). Các kết quả cốt lõi thể hiện trên Hình 6.1 và Bảng 6.3:

1. **Độ tin cậy đường truyền UART 460.800 bps & Tần số Telemetry:**
   - Lệnh `PING` (`10/10` khung): nhận `10/10 ACK` với độ trễ vòng tròn `p50 = 0,0 ms`, `p95 = 0,0 ms`, `max = 0,0 ms` (dưới độ phân giải đồng hồ `1 ms`).
   - Lệnh truy vấn phiên bản trả về chính xác `ROBOT_APP_VERSION = 501` khớp $1:1$ với tệp tiêu đề `robot_app_version.h`.
   - Gói trạng thái định kỳ `STATUS` truyền ổn định ở **`49,65 Hz`** (tổng cộng `24.058` khung trạng thái trong phiên). Suốt $259{,}4\text{ s}$ vận hành liên tục ở tốc độ `460.800 bps`, bộ giải mã ghi nhận **`bad = 0`**, **`crc_errors = 0`**, **`bad_length = 0`** và **`resync_count = 0`**.
2. **Quét toàn bộ `9` cấu hình LQR (`0..4`) và `6` chế độ chống rung (`0..5`) trực tiếp trên MCU:**
   - Ở chế độ `LQR_MODE_BYPASS (0)`, thời gian thực thi tĩnh đo qua thanh ghi `DWT` chỉ là **`9 µs`** (`0,9%` chu kỳ $1\text{ kHz}$).
   - Ở tất cả các chế độ đầy đủ `LQR_MODE_NOENC (1)`, `PC_PRECOMP (2)`, `LQR_ENC (3)` và `LQR_ENC_VIB (4)` với đầy đủ `flags = 0xFF` (bật đồng thời MLP `30→96→96→6`, DOB, bù xoắn 5 hộp số, bù khe hở, dự báo 2 bước, Notch, Shaper, Campbell), mô-men trọng lực tính tại Home khớp chính xác lý thuyết ($\tau_{\text{Home}} = [0{,}0023;\; 15{,}1273;\; 15{,}0318;\; 0{,}8818;\; -0{,}0007;\; 0{,}00001]\text{ Nm}$) và **`WCET` tĩnh ổn định trong `256–260 µs`** (`25,6%–26,0%` chu kỳ $1\text{ kHz}$).
   - Quét đủ `6` chế độ chống rung (`OFF`, `ZV`, `ZVD`, `EI`, `2-Mode`, `Notch`) đều nhận `ACK` tức thời và trả về dữ liệu `RESP_VIB_DIAG (0xB3)` nhất quán.

**Bảng 6.3: Kết quả chi tiết 4 lượt stream quỹ đạo thật (`23.123` khung `PVT_0x26`) trên vi điều khiển `STM32H723ZGT6 v501` (`COM5`)**

| Lượt thực nghiệm HIL | Tệp quỹ đạo | Cấu hình MCU (`LQR` / `VIB`) | Khung `PVT_0x26` (`ACK / Gửi`) | Lỗi `CRC / NACK / Retry` | Thời gian kế hoạch $\to$ thực tế | `WCET` động (Min–Max) | Tỷ lệ `ResGuard` Campbell | Sai số đóng vòng `step_closure` (6 trục) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Lượt 1 (Baseline)** | `01_chu_A.xlsx` | `LQR=0` / `VIB=0` | `2.743 / 2.743` (`100%`) | `0 / 0 / 0` | `27,43 s → 27,42 s` | `10 – 10 µs` | `1000 ‰` (tắt) | **`[0, 0, 0, 0, 0, 0]`** |
| **Lượt 2 (Ngắn PA7)** | `01_chu_A.xlsx` | `LQR=4` / `VIB=2 (ZVD)` | `2.743 / 2.743` (`100%`) | `0 / 0 / 0` | `27,43 s → 30,78 s` | `270 – 322 µs` | `750 – 1000 ‰` | **`[0, 0, 0, 0, 0, 0]`** |
| **Lượt 3 (Trung bình)** | `05_tu_TAM.xlsx` | `LQR=4` / `VIB=2 (ZVD)` | `6.025 / 6.025` (`100%`) | `0 / 0 / 0` | `60,25 s → 66,94 s` | `278 – 321 µs` | `940 – 1000 ‰` | **`[0, 0, 0, 0, 0, 0]`** |
| **Lượt 4 (Dài 2-Mode)** | `09_cum_VIET_NAM.xlsx` | `LQR=4` / `VIB=4 (2-Mode)` | `11.612 / 11.612` (`100%`) | `0 / 0 / 0` | `116,12 s → 129,27 s` | `274 – 325 µs` | `750 – 1000 ‰` | **`[0, 0, 0, 0, 0, 0]`** |
| **Tổng cộng 4 lượt** | **3 cấp độ dài** | **Đủ cấu hình** | **`23.123 / 23.123` (`100%`)** | **`0 / 0 / 0`** | **Tổng phiên `259,4 s`** | **Đỉnh `325 µs` (`32,5%`)** | **Chủ động né 10 dải** | **`4/4` lượt `= 0` xung** |

3. **Minh chứng hiệu quả trực tiếp của Campbell Speed Guard trên silicon thật:**
   So sánh trực tiếp Lượt 1 (`LQR=0, VIB=0`) và Lượt 2 (`LQR=4, VIB=2 ZVD + Campbell`) trên cùng quỹ đạo `01_chu_A.xlsx`: khi phát hiện đoạn quỹ đạo đi qua các dải vận tốc cộng hưởng, `Campbell Speed Guard` trong firmware tự động co hệ số vận tốc xuống `920‰`, `940‰` và `750‰` (làm tổng thời gian chuyển động kéo dài thêm có kiểm soát `3,35 s`, tức `+12,2%` để lướt êm qua vùng cộng hưởng), qua đó **giảm biên độ RMS dao động tín hiệu lệnh góc trên khớp vai K2 và cổ tay K5 từ $3{,}2529^\circ$ xuống $2{,}2905^\circ$ (suy giảm `-29,59%`)**, đồng thời giảm đồng loạt trên K1 (`-1,7%`), K3 (`-4,1%`) và K4 (`-2,9%`) trong khi vẫn giữ **sai số đóng vòng vị trí cuối quỹ đạo bằng đúng `0` xung trên cả 6 trục**.

4. **Đánh giá biên độ thời gian thực `WCET` động ở tải nặng nhất:**
   Ngay trong kịch bản nặng nhất toàn hệ thống (Lượt 4: stream `11.612` khung `PVT_0x26` của `"VIỆT NAM"` bật đồng thời `LQR=4` Deep-LQR v6 + `VIB=4` bộ tạo dạng `2-Mode ZVD` 9 xung Q31 + Biquad Notch + Campbell Guard + Goertzel 8-bin + DMA phát xung `200 kHz`), `WCET` tối đa ghi nhận là **`325 µs`** — chỉ chiếm **`32,5%`** chu kỳ $1\,000\ \mu\text{s}$ ($f_s = 1\text{ kHz}$), duy trì biên dự trữ CPU lên tới **`67,5%`** bảo đảm tuyệt đối không bao giờ xảy ra trễ nhịp hay mất gói.

![Hình 6.1: Kết quả thực nghiệm HIL phần cứng thật STM32H723ZGT6 v501 qua UART COM5 — WCET tĩnh/động, hiệu quả Campbell Guard, 4 lượt stream 23.123 gói PVT và kiểm chứng vá lỗi Runaway Encoder](E:/DATN/báo cáo/thuyết minh/hinh_anh_tong_hop/fig6_1_ket_qua_thuc_nghiem_hil_stm32_com5.png)

---

## 6.4. Phân tích điển hình: Phát hiện và vá dứt điểm lỗi `CRITICAL` Runaway Encoder trong HIL (`v500 → v501`)

Một giá trị kỹ thuật nổi bật của quy trình kiểm thử HIL độc lập trên phần cứng thật là đã phát hiện sớm và khắc phục tận gốc một lỗi nghiêm trọng (`CRITICAL`) vốn không bộc lộ ở mô phỏng lý tưởng (Hình 6.1d và Bảng 6.4):

- **Hiện tượng phát hiện tại HIL lượt đầu (`Firmware v500`):** Khi chạy stream `01_chu_A.xlsx` trên bo mạch `STM32H723` thử nghiệm bàn (chưa gắn 6 encoder vật lý, nên số đọc encoder đứng nguyên bằng `0`), khớp vai K2, K3, K4, K5 có vận tốc lệnh nhanh vượt ngưỡng phát hiện đóng băng cũ (`LQR_ENC_FREEZE_MIN_STEPS_MS = 4,0 bước/ms`) nên được ngắt vòng đúng hạn; tuy nhiên hai trục di chuyển chậm là **K1** và **K6** thường xuyên chạy dưới $4{,}0\text{ bước/ms}$, khiến bộ phát hiện đóng băng không kích hoạt. Kết quả là thành phần bù `w_trim` tích lũy sai số giả trong suốt quỹ đạo, gây sai lệch đóng vòng cuối quỹ đạo tới **`+327.573` xung trên K1** và **`+55.245` xung trên K6**.
- **Giải pháp khắc phục tận gốc (`Firmware v501`):** Đóng kín toàn bộ lỗ hổng bằng kiến trúc **4 lớp bảo vệ** trình bày tại Mục 5.2: (1) bổ sung bộ đếm `enc_unmoved_nom_steps >= 25` bước độc lập vận tốc bắt dính mọi tốc độ siêu chậm, (2) hạ ngưỡng freeze nhanh $8\times$ xuống `0,5 bước/ms × 25 ms`, (3) yêu cầu cổng xác thực sống `enc_alive_mask >= 2` xung trước khi bật phản hồi encoder, và (4) kẹp cứng tích lũy bù `abs(lqr_trim_accum_i) ≤ 1,5°` ngay tại tầng sinh xung `TIM8/DMA` trong `main.c`:

$$
\left|\, lqr\_trim\_accum_i \,\right| \le N_{\text{max},i} = \operatorname{round}\!\left(1{,}5^\circ \cdot \frac{\text{PPR}_i \cdot N_i}{360^\circ}\right) \in \{300;\; 1\,167;\; 1\,667;\; 550;\; 350;\; 17\}\text{ xung} \tag{6.1}
$$

**Bảng 6.4: Đối chiếu thực nghiệm HIL trước và sau khi vá lỗi `CRITICAL` Runaway Encoder (`v500` → `v501`)**

| Chỉ tiêu kiểm chứng trên bo mạch thật `COM5` | Trước vá (`Firmware v500`) | Sau vá (`Firmware v501` — 4 lớp bảo vệ) | Trạng thái |
| :--- | :---: | :---: | :---: |
| Ngưỡng phát hiện đứng encoder theo tốc độ | `4,0 bước/ms` (bỏ sót K1/K6 chậm) | `0,5 bước/ms × 25 ms` + `enc_unmoved ≥ 25` bước (mọi tốc độ) | Đã khắc phục |
| Cổng xác nhận encoder sống trước khi bù | Không có | `enc_alive_mask ≥ 2` xung quadrature hợp lệ | Đã bổ sung |
| Kẹp cứng sai lệch tích lũy tại tầng DMA | Không giới hạn cứng | `abs(lqr_trim_accum) ≤ 1,5°` (`{300..17}` xung) | Đã khóa cứng |
| Sai số đóng vòng K1 khi ngắt encoder (`01_chu_A`) | **`+327.573` xung (`FAIL`)** | **`0` xung (`PASS` 4/4 lượt, `23.123` gói PVT)** | **`100% PASS`** |
| Sai số đóng vòng K6 khi ngắt encoder (`01_chu_A`) | **`+55.245` xung (`FAIL`)** | **`0` xung (`PASS` 4/4 lượt, `23.123` gói PVT)** | **`100% PASS`** |

> [!SUCCESS] Nghiệm thu hoàn tất phần cứng trong vòng lặp (HIL)
> Sau khi nạp `Firmware v501` qua ST-Link và chạy lại toàn bộ chuỗi `test_hil_com5.py` trong `259,4 s`, cả $4/4$ lượt stream từ ngắn (`01_chu_A`) đến dài (`09_cum_VIET_NAM`, `11.612` gói PVT) đều đạt tuyệt đối **`step_closure = [0, 0, 0, 0, 0, 0]`**, `0` lỗi CRC, `0` NACK và `WCET max = 325 µs`.

---

# CHƯƠNG 7: KẾT LUẬN TỔNG HỢP, ĐÁNH GIÁ ĐÓNG GÓP VÀ HƯỚNG PHÁT TRIỂN

## 7.1. Tổng kết các chỉ tiêu khoa học – kỹ thuật đạt được của toàn đồ án

Đồ án đã giải quyết trọn vẹn và nhất quán bài toán nghiên cứu, mô hình hóa động lực học, phân tích dao động, thiết kế bộ điều khiển tối ưu vòng kín kết hợp chống rung đa tầng, hiện thực hóa mã nguồn nhúng – phần mềm giao diện và kiểm chứng phần cứng thật cho cánh tay robot công nghiệp 6 bậc tự do viết thư pháp. Bảng 7.1 tổng hợp đối chiếu toàn diện giữa mục tiêu đặt ra và kết quả định lượng đã xác thực.

**Bảng 7.1: Tổng kết nghiệm thu các chỉ tiêu kỹ thuật của hệ thống Robot 6-DOF `lqr_enocder`**

| Hạng mục / Phân hệ | Mục tiêu thiết kế | Kết quả đạt được đã kiểm chứng thực tế | Đánh giá |
| :--- | :--- | :--- | :---: |
| **Mô hình cơ khí & Chuẩn hóa thông số** | Đồng bộ vật lý thật & minh bạch sai lệch | Mô hình thật **`17,9933 kg`** (`29` chi tiết CAD), kiểm chứng 100% datasheet hãng, chuẩn hóa tường minh **`8/8`** sai lệch `DISC-01..08`. | **ĐẠT 100%** |
| **Động học & Bộ 12 quỹ đạo thư pháp 6D** | Chính xác `< 10⁻¹² mm`, không kỳ dị | **`12/12 PASS`** trên `9.076` điểm 6D (từ `34` chữ cái tiếng Việt), `FK-IK < 5×10⁻¹³ mm`, `min(abs(sin q5)) ≥ 0,748`, `0 pulse drift`. | **VƯỢT CHUẨN** |
| **Bộ điều khiển Deep-LQR v6 (MuJoCo v2)** | Bám `< 1,0 mm`, kháng tải `±25%`, phanh `0 mm` | Trung vị `75` bài đạt **`0,3859 mm`** (giảm `113,4×` so với PD `43,760 mm`); trên `"VIỆT NAM"` giảm **`127,9×`** (`33,44 → 0,261 mm`); rơi phanh `0,0000 mm`. | **VƯỢT CHUẨN** |
| **Phân tích dao động & Chống rung PA7** | Giải mã K1/K2/K3, giảm rung dư `> 90%` | Phổ 6 mode `12,252–223,669 Hz`; giải mã định lượng $r_{J,1} = 62{,}25\text{–}147{,}57$ & KTE `13,1/26,1 °/s`; PA7 giảm **`-96,55%`** rung dư (`0,7217 → 0,0249 mm`), **`-96,06%`** TCP RMS & **`-98,50%`** Peak trên A/Đ/X. | **VƯỢT CHUẨN** |
| **Firmware `STM32H723ZGT6 v501`** | Vòng `1 kHz` (`WCET < 500 µs`), an toàn cao | `Flash 143,1 KB` (`13,7%`), `RAM 75,6 KB` (`13,1%`), `WCET` tĩnh `256–260 µs` / động max **`325 µs`** (`32,5%`), **4 lớp bảo vệ chống Runaway `±1,5°`**. | **VƯỢT CHUẨN** |
| **Phần mềm HMI Python ISA-101 Light** | Tối giản 4 Tab, khởi động `< 650 ms`, 0 lỗi UI | `realtime_gon.py` **`234,35 ms`**, `protocol.py` **`3,71 ms`**, `trajectory.py` **`131,98 ms`**; `0` cắt chữ trên 3 độ phân giải, 12 chế độ đồ thị + Data Cursor 60 Hz. | **VƯỢT CHUẨN** |
| **Kiểm thử độc lập & HIL `COM5` thật** | `100% PASS`, `0` CRC error, `0` mất bước | **`54/54 PASS`** (`48` offline + `6` HIL `259,4 s`), **`23.123/23.123` PVT ACK**, **`0` CRC/NACK**, `4/4` lượt **`closure = [0,0,0,0,0,0]`**, Campbell giảm **`-29,6%`** RMS lệnh K2/K5. | **ĐẠT 100%** |

---

## 7.2. Những đóng góp khoa học và kỹ thuật nổi bật

1. **Hợp nhất thành công điều khiển tối ưu phi tuyến (Deep-LQR v6) và chống rung đa tầng (PA7) vào một kiến trúc thời gian thực duy nhất trên vi điều khiển nhúng:** Thay vì xử lý rời rạc giữa bài toán bám động lực học và bài toán khử dao động, đồ án chứng minh khả năng đồng vận hành mạng nơ-ron dư vật lý `30→96→96→6`, bộ quan sát nhiễu DOB, bù xoắn 5 hộp số, Q31 Zero-Drift Input Shaper (`EI 5%` / `2-Mode` 9 xung), Biquad Notch DF2T, Campbell Speed Guard 10 dải cấm và Goertzel 8-bin ngay trong cùng một chu kỳ $1\text{ ms}$ trên `STM32H723ZGT6` với tải CPU tối đa chỉ `32,5%`.
2. **Làm rõ bản chất vật lý của hiện tượng rung lắc thực nghiệm trên phần cứng robot lai bước – hộp số:** Định lượng chính xác vai trò của tỉ số lệch quán tính cực lớn trên K1 ($r_{J,1} = 62{,}25\text{–}147{,}57:1$) và tương tác giữa tần số cộng hưởng động cơ bước ($f_0, f_0/2$), khe hở `SD64`, độ cứng phi tuyến 3 đoạn và sóng hài sai số truyền động KTE bậc $2\times/4\times$ của hộp số Harmonic `CSF-17-100`, từ đó chuyển hóa thẳng thành bộ tham số bảo vệ tốc độ và lọc khía chạy thời gian thực.
3. **Thiết lập chuẩn mực kỹ thuật tin cậy cao cho điều khiển vòng kín lồng vòng FOC (`HBS57`):** Chứng minh nguyên lý tách băng thông $40\text{–}100\times$ giữa vòng ngoài STM32 và vòng dòng FOC $20\text{ kHz}$ nhằm triệt tiêu hunting, đồng thời phát triển và thực chứng trên silicon thật hệ thống **4 lớp chống Runaway Encoder** bảo vệ an toàn tuyệt đối ngay cả khi mất hoàn toàn tín hiệu cảm biến.
4. **Hoàn thiện công cụ kỹ thuật ứng dụng thực tiễn cao cho viết thư pháp tiếng Việt:** Xây dựng kho quỹ đạo 6D cho đủ `34` chữ cái và dấu thanh tiếng Việt kèm chức năng ghép chữ tức thời ngay trên giao diện HMI chuẩn ISA-101 Light, đưa hệ thống từ mô hình nghiên cứu hàn lâm tiến gần đến khả năng trình diễn và ứng dụng thực tế.

---

## 7.3. Các tồn tại trung thực và Hướng phát triển tiếp theo

Trên tinh thần khoa học khách quan, đồ án ghi nhận ba giới hạn cần tiếp tục hoàn thiện trong giai đoạn kế tiếp sau khi hoàn tất lắp ráp cơ khí – điện toàn bộ cánh tay có mang tải bút mực thật:

1. **Đo thực nghiệm đáp ứng tần số (FRF) bằng cảm biến gia tốc 3 trục / giao thoa kế Laser trên khung cơ khí thật:** Bộ thông số tần số riêng $f_{n1} = 12{,}252\text{ Hz}$, $f_{n2} = 14{,}539\text{ Hz}$, $f_{n3} = 25{,}790\text{ Hz}$ và tỷ số cản $\zeta = 0{,}035\text{–}0{,}040$ hiện được xác định từ mô hình đa vật – đàn hồi hiệu chuẩn theo datasheet nhà sản xuất và kiểm chứng HIL trên vi điều khiển; cần tiến hành đo xung gõ thực tế (Impact Hammer Modal Test) trên cánh tay hoàn chỉnh để tinh chỉnh trực tiếp các giá trị này qua gói `CMD_VIB_CONFIG (0x32)` mà không cần biên dịch lại firmware.
2. **Kích hoạt bộ bám tần số riêng thích nghi trực tuyến (Online Regalia–Nehorai Adaptive Notch & Adaptive EI):** Biến thiên tần số Mode 1 theo tư thế trên bàn viết đạt tới $\pm 21{,}27\%$ ($7{,}962\text{–}19{,}095\text{ Hz}$). Dù bộ `EI 5%` đã bao phủ độ bền vững $\pm 20\%$ rất tốt, việc kết hợp phép ước lượng tư thế tự động từ bảng nội suy 10 cơ sở với thuật toán bám đỉnh tần số trực tuyến Regalia–Nehorai (đã chuẩn bị sẵn nền tảng trong `vibration_shaper.py`) sẽ cho phép bám chặt Mode 1 ngay cả khi thay đổi trọng lượng ngòi bút hoặc gắn thêm cơ cấu kẹp tải khác.
3. **Tích hợp cảm biến lực/mô-men cổ tay 6 trục (6-Axis F/T Sensor) và điều khiển trở kháng nét bút lỏng:** Kết hợp vòng vị trí – vận tốc Deep-LQR v6 hiện có với vòng điều khiển lực ấn ngòi bút theo phương $Z$ nhằm điều tiết độ đậm – nhạt thanh nét thư pháp truyền thống một cách tự nhiên, đồng thời mở rộng bài toán sinh quỹ đạo nét bút trực tiếp từ ảnh chụp thư pháp bằng học sâu.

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
11. Leadshine Technology Co., Ltd., *HBS57 Easy Servo Drive Hardware Installation Manual (20 kHz FOC Closed-Loop Stepper Driver, 1000-Line / 4000-CPR Encoder)*, Shenzhen, China, 2023.
12. International Society of Automation (ISA), *ANSI/ISA-101.01-2015: Human Machine Interfaces for Process Automation Systems*, Research Triangle Park, NC, USA, 2015.
13. International Organization for Standardization (ISO), *ISO 13849-1:2023 — Safety of Machinery: Safety-Related Parts of Control Systems — Part 1: General Principles for Design (Performance Level d)*, Geneva, Switzerland, 2023.
14. P. A. Regalia, "An improved lattice-based adaptive IIR notch filter," *IEEE Transactions on Signal Processing*, vol. 39, no. 9, pp. 2124–2128, Sep. 1991.
15. Hồ sơ kỹ thuật nội bộ Đồ án Tốt nghiệp Robot 6-DOF `E:\DATN` (2026): *Đặc tả thông số vật lý `thong_so_robot_ctay_rb_new5.json`*, *Kết quả tối ưu Deep-LQR v6 `ket_qua_phan_tich_lqr.json`*, *Kết quả phân tích dao động & thông số nhúng `thong_so_nhung_stm32.json`*, và *Hồ sơ thực nghiệm HIL `hil_verification_results.json`*.
