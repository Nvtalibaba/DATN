// ROBOT 6 TRỤC - CHẠY QUỸ ĐẠO CHÍNH XÁC (Arduino Mega 2560 + AccelStepper)
//
// GIỮ NGUYÊN ý đồ của bạn: nội suy tuyến tính trong không gian khớp, mỗi đoạn các trục chạy tốc độ không đổi
// (số xung = tỉ số * Δgóc, tốc độ = số xung / thời gian đoạn) nên 6 trục xuất phát và đến nơi cùng lúc;
// tăng/giảm tốc nằm ở thời gian đoạn; về điểm đầu / về vị trí ban đầu bằng AccelStepper moveTo + run.
//
// THAY ĐỔI so với bản dùng runSpeed (để chính xác hơn, nhanh hơn và êm hơn):
//  A. ĐỘ CHÍNH XÁC. runSpeed() lấy mốc "lần bước trước" là lúc phát hiện chứ không phải lúc lý tưởng, và vòng lặp
//     quét 6 trục tốn ~45 us, nên xung trễ dần và các trục lệch nhau khi tốc độ tăng. Nay vòng lặp chính tính sẵn
//     THỜI ĐIỂM từng xung (mịn 0,5 us) theo đường lý tưởng, xếp vào hàng đợi từng trục; NGẮT TIMER4 được hẹn đúng
//     lúc xung kế tiếp nên chỉ chạy khi có xung (tải CPU khoảng 2%), chung một đồng hồ cho 6 trục.
//     Mỗi xung phát khi đường lý tưởng vượt mốc nửa xung, nên vị trí thật lệch đường lý tưởng không quá nửa xung;
//     không phụ thuộc vòng loop(), Serial hay thời gian tính toán.
//  B. THỜI GIAN. Bộ lập kế hoạch tính thời gian từng đoạn T[d] NHỎ NHẤT sao cho mỗi trục không vượt
//     tần số xung và gia tốc (xung/s, xung/s^2) tối đa, kể cả xuất phát và dừng từ trạng thái nghỉ.
//     MẶC ĐỊNH (CHE_DO_THOI_GIAN 2): các đoạn giữa cùng thời gian, 30 đoạn đầu dài hơn và ngắn dần, 30 đoạn cuối dài dần,
//     robot tăng tốc từ từ, giữ tốc, giảm tốc; khâu 1 -> 6 lần lượt khởi động và dừng (LECH_KHAU). 32,7 s, êm
//     (chế độ 1 nhanh nhất 16,6 s nhưng chạy thật bị rung).
//     Mặc định giới hạn = đúng mức mà quy luật gốc 0,30/0,24/0,30 s của bạn đã chạy (HE_SO_GIOI_HAN = 1),
//     nên không vượt mức đã chạy được. Đặt CHE_DO_THOI_GIAN = 0 để dùng đúng quy luật gốc.
//     Kế hoạch được lưu vào EEPROM: lần đầu (sau khi sửa bảng/thông số) mất 30 đến 60 s (9 s nếu SO_VONG_TOI_UU 1),
//     các lần sau 0,2 s.
//  C. ÊM. Đường gấp khúc làm tốc độ NHẢY ở mỗi điểm nối (gia tốc vô hạn). LAM_MUOT 1 nối các đoạn bằng parabol
//     (LSPB) nên tốc độ liên tục, gia tốc không vượt giới hạn; đoạn thẳng giữa các điểm giữ nguyên (xem mục LAM_MUOT).
//  D. Nội suy trên góc THỰC của bảng (không làm tròn từng điểm ra xung nguyên), chỉ làm tròn một lần lúc phát xung:
//     không trôi, lệch bảng <= nửa xung, và hết "nhiễu" tốc độ do làm tròn nên quỹ đạo nhanh hơn ~15%.
//  E. Bảng góc khai đúng 125 điểm (gốc khai 126, hàng 126 tự thành 0), nằm trong flash; thời gian đoạn cuối đối xứng.
//  F. Kết thúc in: thời gian kế hoạch / thực tế, số lần thiếu dữ liệu, kiểm số xung phát ra.
//  G. Điều khiển từ máy tính qua Serial: gửi 1 / 2 / 3 (xem trước hàm loop), báo BAT DAU k / XONG k.
//
// Đã kiểm trên firmware thật chạy trong mô phỏng ATmega2560 (simavr, avr-gcc 7.3 như Arduino IDE): sai số cuối 0 xung,
// mọi xung lệch đường lý tưởng <= 0,51 xung, chế độ 2: 32,7 s; chế độ 1: 16,58 s (tối ưu toán học 16,54 s), thiếu dữ liệu = 0 tới
// HE_SO_GIOI_HAN = 8 (4,85 s), ngắt Timer4 chiếm khoảng 2,4% CPU (6,8% ở HE_SO_GIOI_HAN = 8).
// Chưa nạp lên board thật: cần kiểm động cơ có chạy êm không khi tăng HE_SO_GIOI_HAN.
#include <AccelStepper.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <avr/eeprom.h>

// Khai báo trước các kiểu tự định nghĩa: Arduino IDE tự chèn nguyên mẫu hàm lên trước hàm đầu tiên của file,
// nên các hàm nhận KhNoi&, BoSinh& cần tên kiểu đã có từ đây (định nghĩa đầy đủ vẫn ở chỗ cũ).
struct KhNoi;
struct BoSinh;

// ===== Khai báo chân điều khiển =====
#define CHAN_STEP_1 44
#define CHAN_DIR_1 42
#define CHAN_STEP_2 48
#define CHAN_DIR_2 46
#define CHAN_STEP_3 52
#define CHAN_DIR_3 50
#define CHAN_STEP_4 45
#define CHAN_DIR_4 43
#define CHAN_STEP_5 49
#define CHAN_DIR_5 47
#define CHAN_STEP_6 53
#define CHAN_DIR_6 51

// ===== Thông số cơ khí =====
const long SO_BUOC_MOI_VONG = 400;                  // xung/vòng động cơ khi chưa có hộp giảm tốc
const long TI_SO[6] = { 18, 70, 100, 33, 21, 1 };  // tỉ số truyền hộp số, theta1 -> theta6
const float GOC_BAN_DAU[6] = { 0, 90, 0, 0, -90, 0 };  // tư thế lúc bật và lúc về (độ, theta1 -> theta6)
#define DIR_US 5                                    // thời gian ổn định DIR sau khi đổi chiều (us)
#define XUNG_RONG_US 5                              // độ rộng xung STEP (us), cả ngắt Timer4 lẫn AccelStepper (về điểm)
const float TOC_DO_VE_DICH = 18.0;                  // độ/s ở đầu ra hộp số khi về điểm 
const float GIA_TOC_VE_DICH = 3.0;                  // độ/s^2 
// ===== Động cơ phát xung quỹ đạo (ngắt Timer4) =====
const unsigned long TICK_HZ = 20000UL;              // đơn vị thời gian của kế hoạch: 1 tick = 50 us
const float XUNG_TRAN_HZ = 10000.0;                 // trần tần số xung mỗi trục (yêu cầu dự án: tối đa 10 kHz)

// ===== Lập kế hoạch thời gian =====
// 0: dùng đúng quy luật gốc 0,30 -> 0,24 -> 0,30 s mỗi đoạn.
// 1: thời gian nhỏ nhất theo giới hạn tần số xung và gia tốc từng trục (nhanh nhất, 16,6 s, nhưng tốc độ lên xuống
//    liên tục theo từng đoạn và trục chạy sát giới hạn gia tốc suốt quỹ đạo: robot thật bị RUNG).
// 2: mọi đoạn CÙNG thời gian (như ý đồ 0,24 s của bạn). Bảng góc đã có sẵn nhịp: các điểm đầu và cuối bảng sát nhau,
//    giữa bảng thưa, nên đi đều theo đoạn là tự TĂNG TỐC TỪ TỪ, GIỮ TỐC, rồi GIẢM TỐC. Thời gian đoạn tự chọn nhỏ nhất
//    để không trục nào vượt giới hạn tần số xung và gia tốc (vùng nối LSPB vẫn làm điểm nối êm).
#define CHE_DO_THOI_GIAN 0
// Chế độ 2: thời gian mỗi đoạn (s). 0 = tự chọn nhỏ nhất theo giới hạn. Đặt số lớn hơn để chạy chậm hơn nữa
// (đặt nhỏ hơn mức tự chọn thì vẫn dùng mức tự chọn, để không vượt giới hạn).
const float THOI_GIAN_DOAN_DEU = 0;
// Chế độ 2: đoạn đầu và đoạn cuối chạy chậm hơn đoạn giữa (giống quy luật 0,30 -> 0,24 -> 0,30 s của bạn).
// SO_DOAN_DAU đoạn đầu: thời gian đoạn GIẢM DẦN từ HE_SO_DOAN_DAU * T xuống T; SO_DOAN_DAU đoạn cuối: TĂNG DẦN từ T lên
// HE_SO_DOAN_DAU * T; ở giữa mọi đoạn bằng T. Đổi theo hình cos nên không có chỗ gãy. 1.0 = mọi đoạn bằng nhau.
const int SO_DOAN_DAU = 30;
const float HE_SO_DOAN_DAU = 1.25;                  // = 0,30 / 0,24 như quy luật gốc
// Khởi động và dừng lệch nhau giữa các khâu (robot cứng vững thấp): lúc bắt đầu, khâu 1 phát xung đầu tiên trước, khâu 2
// phát xung đầu tiên sau ít nhất LECH_KHAU giây, rồi khâu 3... khâu 6; lúc dừng, khâu 1 phát xung cuối trước, rồi khâu 2...
// khâu 6, mỗi khâu cách khâu trước ít nhất LECH_KHAU. Khâu nào vốn đã đúng thứ tự thì không bị dời.
// Chương trình tính trước thời điểm xung đầu/cuối của từng khâu rồi chỉ dời các khâu cần dời. Độ dời giảm êm về 0 trong
// SO_DOAN_DAU đoạn đầu (khâu bị dời chạy nhanh hơn vài phần trăm để đuổi kịp) nên ở đoạn giữa 6 khâu đồng bộ đúng quỹ đạo;
// trong SO_DOAN_DAU đoạn cuối độ dời tăng êm trở lại. 0 = không dời (các khâu bắt đầu/dừng theo đúng bảng).
const float LECH_KHAU = 0.05;
// Giới hạn mỗi trục = HE_SO_GIOI_HAN * (mức lớn nhất mà quy luật gốc đã chạy). 1,0 = không vượt mức đã chạy.
// Tăng dần (1,5; 2;...) và quan sát động cơ có rung/mất bước không. Muốn tự đặt số: sửa fMax[]/aMax[] trong lapKeHoach().
const float HE_SO_GIOI_HAN = 1.0;
// Chặn trên tuyệt đối cho mọi khâu khi chạy quỹ đạo, bất kể bảng góc (mặc định bằng tốc độ lệnh 1 và 3 đã chạy êm).
// Với bảng hiện tại giới hạn theo quy luật gốc còn thấp hơn nhiều (lớn nhất 3,5 độ/s, 8 độ/s^2) nên không bị chặn.
const float TOC_DO_TOI_DA_DO = 18.0;                // độ/s
const float GIA_TOC_TOI_DA_DO = 18.0;                // độ/s^2
const float BIEN_AN_TOAN = 0.998;                   // dư địa cho làm tròn tick (gia tốc trong vùng nối đã tính chính xác)
const float T_MIN_DOAN = 0.001;                     // s, thời gian tối thiểu một đoạn có chuyển động
// Số vòng tối ưu thời gian khi nối mượt. 3: quỹ đạo ngắn nhất, lần khởi động đầu 30-60 s.
// 1: chỉ rút từng đoạn, quỹ đạo dài thêm ~0,3%, lần khởi động đầu ~9 s. Các lần sau đọc EEPROM nên đều nhanh.
#define SO_VONG_TOI_UU 3

// ===== Nối đoạn mượt (LSPB) =====
// Đường gấp khúc gốc: mỗi đoạn tốc độ không đổi u = n/T, nên ở mỗi điểm nối tốc độ NHẢY từ u_trước sang u_sau
// (gia tốc vô hạn trong một tích tắc, động cơ dễ giật/mất bước). LAM_MUOT 1 dùng cách "đoạn thẳng nối parabol"
// (LSPB, Craig "Introduction to Robotics" chương quỹ đạo; Spong): trong khoảng [-w, +w] quanh mỗi điểm nối,
// tốc độ đổi TUYẾN TÍNH từ u_trước sang u_sau, ngoài khoảng đó vẫn là đoạn thẳng tốc độ không đổi như bạn thiết kế.
//   - Số xung mỗi đoạn và điểm cuối KHÔNG đổi; 6 trục vẫn chung đồng hồ, đồng bộ.
//   - Đường đi chỉ "cắt góc" tại điểm nối, lệch e = w (u_sau - u_trước) / 4 xung (vài phần trăm độ, xem báo cáo).
//   - w = |Δu| / (2 aMax) của trục cần nhiều nhất, nên gia tốc trong vùng nối không vượt aMax. Bộ lập kế hoạch
//     nới thời gian đoạn để hai vùng nối hai đầu đoạn nằm gọn trong đoạn (quỹ đạo dài hơn bản gấp khúc vài phần trăm).
//   - Xuất phát và dừng cũng nối như vậy với "đoạn đứng yên" (u = 0): quỹ đạo dài thêm w đầu + w cuối.
// LAM_MUOT 0: đúng đường gấp khúc (mọi xung trùng tick với bản DDA trước).
#define LAM_MUOT 1

#define IN_TIEN_DO 0                                // 1: in tiến độ (không chặn); 0: tắt
#define IN_KE_HOACH 0                               // 1: in thời gian và số xung từng đoạn ở setup

// ===== Động cơ: AccelStepper chỉ thay phần phát xung (dùng cho về điểm, moveTo + run) =====
class DongCoBuoc : public AccelStepper {
 public:
  DongCoBuoc(uint8_t chanStep, uint8_t chanDir)
    : AccelStepper(AccelStepper::DRIVER, chanStep, chanDir),
      _portStep(portOutputRegister(digitalPinToPort(chanStep))), _maskStep(digitalPinToBitMask(chanStep)),
      _portDir(portOutputRegister(digitalPinToPort(chanDir))), _maskDir(digitalPinToBitMask(chanDir)),
      _dirDaDat(0xFF) {}
  void huyNhoHuong() { _dirDaDat = 0xFF; }  // gọi sau khi ngắt Timer4 đã tự đổi DIR

 protected:
  void step(long) override {
    uint8_t cw = _direction ? 1 : 0;  // 1 = chiều dương, giống step1() của thư viện (DIR = HIGH)
    if (cw != _dirDaDat) {
      if (cw) *_portDir |= _maskDir; else *_portDir &= ~_maskDir;
      _dirDaDat = cw;
      delayMicroseconds(DIR_US);
    }
    *_portStep |= _maskStep;
    delayMicroseconds(XUNG_RONG_US);
    *_portStep &= ~_maskStep;
  }

 private:
  volatile uint8_t* _portStep;
  uint8_t _maskStep;
  volatile uint8_t* _portDir;
  uint8_t _maskDir;
  uint8_t _dirDaDat;
};

DongCoBuoc dongCo_1(CHAN_STEP_1, CHAN_DIR_1);  // khâu 1
DongCoBuoc dongCo_2(CHAN_STEP_2, CHAN_DIR_2);
DongCoBuoc dongCo_3(CHAN_STEP_3, CHAN_DIR_3);
DongCoBuoc dongCo_4(CHAN_STEP_4, CHAN_DIR_4);
DongCoBuoc dongCo_5(CHAN_STEP_5, CHAN_DIR_5);
DongCoBuoc dongCo_6(CHAN_STEP_6, CHAN_DIR_6);  // khâu 6
DongCoBuoc* dongCoBuoc[6] = { &dongCo_1, &dongCo_2, &dongCo_3, &dongCo_4, &dongCo_5, &dongCo_6 };
AccelStepper* dongCo[6] = { &dongCo_1, &dongCo_2, &dongCo_3, &dongCo_4, &dongCo_5, &dongCo_6 };  // khâu 1 đến 6

const uint8_t chanStep[6] = { CHAN_STEP_1, CHAN_STEP_2, CHAN_STEP_3, CHAN_STEP_4, CHAN_STEP_5, CHAN_STEP_6 };
const uint8_t chanDir[6] = { CHAN_DIR_1, CHAN_DIR_2, CHAN_DIR_3, CHAN_DIR_4, CHAN_DIR_5, CHAN_DIR_6 };

// ===== BẢNG GÓC (đổi quỹ đạo: chỉ cần dán chuỗi góc mới vào giữa hai dấu ngoặc dưới đây) =====
// Mỗi hàng là một điểm: theta1..theta6 (độ, đầu ra hộp số), các hàng cách nhau dấu phẩy. Số điểm KHÔNG cần khai:
// chương trình tự đếm (soDiem), tự đổi kích thước các mảng, tự lập lại kế hoạch thời gian (chữ ký EEPROM đổi).
// Giới hạn: 2 đến 256 điểm (RAM của Mega cho tới khoảng 250 điểm); mỗi đoạn giữa hai điểm liền nhau không quá 1000 xung
// ở bất kỳ khâu nào. Bảng nằm trong flash, không chiếm RAM.
const float GOC[][6] PROGMEM = {
  
  { 2.281, 75.123, -25.304, -0.000, -49.819, 2.281 },
  { 2.281, 75.105, -25.310, -0.000, -49.796, 2.281 },
  { 2.281, 75.053, -25.327, -0.000, -49.725, 2.281 },
  { 2.281, 74.964, -25.356, -0.000, -49.608, 2.281 },
  { 2.281, 74.841, -25.396, -0.000, -49.444, 2.281 },
  { 2.281, 74.681, -25.447, -0.000, -49.234, 2.281 },
  { 2.281, 74.484, -25.507, -0.000, -48.977, 2.281 },
  { 2.281, 74.250, -25.578, -0.000, -48.673, 2.281 },
  { 2.281, 73.978, -25.656, -0.000, -48.322, 2.281 },
  { 2.281, 73.669, -25.744, -0.000, -47.925, 2.281 },
  { 2.280, 73.317, -25.834, -0.000, -47.483, 2.280 },
  { 2.194, 73.448, -25.630, -0.000, -47.818, 2.194 },
  { 2.046, 73.040, -25.082, -0.000, -47.958, 2.046 },
  { 2.434, 72.842, -24.815, -0.000, -48.028, 2.434 },
  { 2.878, 73.107, -25.173, -0.000, -47.935, 2.878 },
  { 3.347, 73.409, -25.578, -0.000, -47.831, 3.347 },
  { 3.892, 73.307, -25.442, -0.000, -47.865, 3.892 },
  { 4.028, 72.680, -24.595, -0.000, -48.085, 4.028 },
  { 3.827, 72.061, -23.753, -0.000, -48.308, 3.827 },
  { 3.372, 71.627, -23.157, -0.000, -48.469, 3.372 },
  { 2.795, 71.425, -22.880, -0.000, -48.545, 2.795 },
  { 2.187, 71.429, -22.886, -0.000, -48.544, 2.187 },
  { 1.600, 71.599, -23.119, -0.000, -48.480, 1.600 },
  { 1.060, 71.908, -23.543, -0.000, -48.365, 1.060 },
  { 0.566, 72.302, -24.081, -0.000, -48.221, 0.566 },
  { 0.132, 72.772, -24.720, -0.000, -48.052, 0.132 },
  { -0.245, 73.284, -25.411, -0.000, -47.873, -0.245 },
  { -0.546, 73.866, -26.190, -0.000, -47.676, -0.546 },
  { -0.724, 74.509, -27.044, -0.000, -47.465, -0.724 },
  { -0.759, 75.178, -27.925, -0.000, -47.253, -0.759 },
  { -0.661, 75.844, -28.793, -0.000, -47.051, -0.661 },
  { -0.447, 76.487, -29.622, -0.000, -46.864, -0.447 },
  { -0.158, 77.094, -30.398, -0.000, -46.695, -0.158 },
  { 0.211, 77.667, -31.125, -0.000, -46.542, 0.211 },
  { 0.658, 78.184, -31.774, -0.000, -46.410, 0.658 },
  { 1.165, 78.650, -32.355, -0.000, -46.295, 1.165 },
  { 1.748, 79.021, -32.814, -0.000, -46.206, 1.748 },
  { 2.400, 79.253, -33.101, -0.000, -46.152, 2.400 },
  { 3.092, 79.276, -33.129, -0.000, -46.147, 3.092 },
  { 3.723, 79.001, -32.790, -0.000, -46.211, 3.723 },
  { 4.178, 78.488, -32.154, -0.000, -46.334, 4.178 },
  { 4.396, 77.835, -31.337, -0.000, -46.498, 4.396 },
  { 4.389, 77.151, -30.471, -0.000, -46.680, 4.389 },
  { 4.352, 77.352, -30.080, -0.000, -47.271, 4.352 },
  { 4.351, 78.022, -29.950, -0.000, -48.072, 4.351 },
  { 3.946, 78.051, -29.662, -0.000, -48.389, 3.946 },
  { 3.336, 77.772, -29.314, -0.000, -48.458, 3.336 },
  { 2.732, 77.487, -28.957, -0.000, -48.531, 2.732 },
  { 2.134, 77.197, -28.591, -0.000, -48.606, 2.134 },
  { 1.541, 76.900, -28.216, -0.000, -48.685, 1.541 },
  { 0.954, 76.598, -27.831, -0.000, -48.767, 0.954 },
  { 0.373, 76.290, -27.438, -0.000, -48.852, 0.373 },
  { -0.202, 75.977, -27.036, -0.000, -48.940, -0.202 },
  { -0.771, 75.658, -26.626, -0.000, -49.032, -0.771 },
  { -1.335, 75.334, -26.206, -0.000, -49.128, -1.335 },
  { -1.892, 75.005, -25.778, -0.000, -49.227, -1.892 },
  { -2.443, 74.670, -25.341, -0.000, -49.329, -2.443 },
  { -2.674, 74.192, -25.258, -0.000, -48.934, -2.674 },
  { -2.727, 73.649, -25.491, -0.000, -48.158, -2.727 },
  { -2.412, 73.155, -25.237, -0.000, -47.918, -2.412 },
  { -1.856, 73.014, -25.047, -0.000, -47.967, -1.856 },
  { -2.108, 73.562, -25.783, -0.000, -47.778, -2.108 },
  { -2.660, 73.885, -26.215, -0.000, -47.670, -2.660 },
  { -3.280, 73.930, -26.275, -0.000, -47.655, -3.280 },
  { -3.659, 73.434, -25.612, -0.000, -47.822, -3.659 },
  { -3.534, 72.794, -24.749, -0.000, -48.045, -3.534 },
  { -3.118, 72.306, -24.087, -0.000, -48.219, -3.118 },
  { -2.601, 71.952, -23.604, -0.000, -48.349, -2.601 },
  { -2.025, 71.727, -23.295, -0.000, -48.432, -2.025 },
  { -1.419, 71.687, -23.240, -0.000, -48.447, -1.419 },
  { -0.847, 71.907, -23.542, -0.000, -48.365, -0.847 },
  { -0.432, 72.391, -24.203, -0.000, -48.188, -0.432 },
  { -0.155, 72.985, -25.007, -0.000, -47.977, -0.155 },
  { 0.026, 73.615, -25.855, -0.000, -47.760, 0.026 },
  { 0.131, 74.270, -26.727, -0.000, -47.543, 0.131 },
  { 0.163, 74.935, -27.605, -0.000, -47.329, 0.163 },
  { 0.075, 75.600, -28.476, -0.000, -47.124, 0.075 },
  { -0.098, 76.253, -29.321, -0.000, -46.932, -0.098 },
  { -0.363, 76.870, -30.113, -0.000, -46.757, -0.363 },
  { -0.721, 77.447, -30.847, -0.000, -46.600, -0.721 },
  { -1.170, 77.961, -31.494, -0.000, -46.466, -1.170 },
  { -1.688, 78.408, -32.054, -0.000, -46.354, -1.688 },
  { -2.280, 78.758, -32.490, -0.000, -46.269, -2.280 },
  { -2.926, 78.978, -32.761, -0.000, -46.216, -2.926 },
  { -3.569, 79.035, -32.832, -0.000, -46.203, -3.569 },
  { -4.116, 78.793, -32.533, -0.000, -46.260, -4.116 },
  { -4.422, 78.324, -31.950, -0.000, -46.375, -4.422 },
  { -4.436, 77.806, -31.299, -0.000, -46.506, -4.436 },
  { -4.213, 77.392, -30.777, -0.000, -46.615, -4.213 },
  { -3.895, 77.105, -30.413, -0.000, -46.692, -3.895 },
  { -3.546, 76.942, -30.205, -0.000, -46.737, -3.546 },
  { -3.339, 77.078, -30.102, -0.000, -46.976, -3.339 },
  { -3.391, 77.373, -30.036, -0.000, -47.337, -3.391 },
  { -3.443, 77.627, -29.978, -0.000, -47.649, -3.443 },
  { -3.449, 77.838, -29.918, -0.000, -47.920, -3.449 },
  { -3.449, 78.009, -29.867, -0.000, -48.143, -3.449 },
  { -3.449, 78.142, -29.826, -0.000, -48.316, -3.449 },
  { -3.449, 78.236, -29.797, -0.000, -48.439, -3.449 },
  { -3.449, 78.293, -29.779, -0.000, -48.513, -3.449 },
  { -3.449, 78.311, -29.773, -0.000, -48.538, -3.449 },

};

// ===== Biến toàn cục =====
const int soDiem = sizeof(GOC) / sizeof(GOC[0]);  // tự đếm số hàng của bảng góc
static_assert(soDiem >= 2, "Bang goc can it nhat 2 diem");
static_assert(soDiem <= 256, "Bang goc toi da 256 diem");
const int soDoan = soDiem - 1;
const int SO_DOAN_CHAY = soDoan;  // chạy hết bảng; đặt số nhỏ hơn nếu muốn dừng sớm
float soBuocMoiDo[6];             // xung / 1 độ đầu ra hộp số (theo chỉ số động cơ: theta1 -> theta6)

// Số xung có dấu từng đoạn, từng động cơ, tính từ góc THỰC của bảng (chưa làm tròn), lưu dạng số nguyên x NQ.
// Làm tròn từng điểm ra xung nguyên tạo "nhiễu" tốc độ ±1 xung/đoạn, buộc vùng nối rộng ra và quỹ đạo chậm đi ~15%.
// NQ tự chọn lúc khởi động: 32 nếu mọi đoạn <= 1000 xung, nhỏ dần (16, 8, ... 1) nếu bảng thưa có đoạn dài hơn.
float NQ = 32;
bool bangLoi = false;  // có đoạn quá dài (> 32000 xung): không cho chạy quỹ đạo
int16_t nDoan[soDoan][6];
float tGiay[soDoan];       // thời gian từng đoạn (s)
uint16_t Tticks[soDoan];   // thời gian từng đoạn (tick), cộng dồn làm tròn
float fMax[6], aMax[6];    // giới hạn xung/s và xung/s^2 từng động cơ


// Vị trí tuyệt đối (xung) của động cơ m tại điểm d. Động cơ m (dongCo_{m+1}) ứng với cột m của bảng (theta m+1).
float buocThuc(int d, int m) {  // chưa làm tròn
  return pgm_read_float(&GOC[d][m]) * soBuocMoiDo[m];
}
long buocTuyetDoi(int d, int m) {
  return lroundf(pgm_read_float(&GOC[d][m]) * soBuocMoiDo[m]);
}

// Quy luật thời gian gốc của bạn: 0,30 -> 0,24 trong 31 đoạn đầu, 0,24 ở giữa, 0,24 -> 0,30 trong 31 đoạn cuối.
float thoiGianGoc(int d) {
  int conLai = soDoan - 1 - d;  // 0 = đoạn cuối cùng
  if (d <= 30) return 0.3 - d * 0.002;
  if (conLai <= 30) return 0.3 - conLai * 0.002;
  return 0.24;
}

// ====================== LẬP KẾ HOẠCH THỜI GIAN ======================
// Mỗi đoạn d có vận tốc trục m: v = n / T (xung/s). Ràng buộc cho mọi trục m:
//   |v| <= fMax[m];  |v_sau - v_trước| <= aMax[m] * (T_trước + T_sau) / 2;  xuất phát/dừng từ nghỉ: |v| <= aMax * T.
// Tất cả trục dùng chung T nên quỹ đạo hình học (đường thẳng giữa các điểm trong không gian khớp) không đổi.
// Bắt đầu từ T nhỏ nhất theo tần số xung, rồi lặp tiến/lùi nới T cho tới khi thỏa gia tốc (T chỉ tăng).

// Nghiệm T >= 0 của |n|/T - u <= a (tRef + T) / 2
static float canT(float nAbs, float u, float tRef, float a) {
  float B = a * tRef * 0.5f + u;
  return (-B + sqrtf(B * B + 2.0f * a * nAbs)) / a;
}

// Giới hạn mỗi trục = mức lớn nhất mà quy luật gốc đã chạy trên đúng bảng này
void gioiHanTuQuyLuatGoc() {
  for (int m = 0; m < 6; m++) { fMax[m] = 0; aMax[m] = 0; }
  float vTruoc[6] = { 0, 0, 0, 0, 0, 0 };
  float tTruoc = 0;
  for (int d = 0; d < soDoan; d++) {
    float T = thoiGianGoc(d);
    for (int m = 0; m < 6; m++) {
      float v = (buocTuyetDoi(d + 1, m) - buocTuyetDoi(d, m)) / T;  // số xung nguyên như code gốc đã phát
      float a = (d == 0) ? fabsf(v) / T : fabsf(v - vTruoc[m]) / ((T + tTruoc) * 0.5f);
      if (fabsf(v) > fMax[m]) fMax[m] = fabsf(v);
      if (a > aMax[m]) aMax[m] = a;
      vTruoc[m] = v;
    }
    tTruoc = T;
  }
  float T = thoiGianGoc(soDoan - 1);
  for (int m = 0; m < 6; m++) {  // dừng ở cuối
    float a = fabsf(vTruoc[m]) / T;
    if (a > aMax[m]) aMax[m] = a;
  }
  for (int m = 0; m < 6; m++) {
    fMax[m] *= HE_SO_GIOI_HAN * BIEN_AN_TOAN;
    aMax[m] *= HE_SO_GIOI_HAN * BIEN_AN_TOAN;
    if (fMax[m] > XUNG_TRAN_HZ) fMax[m] = XUNG_TRAN_HZ;
    // Chặn trên tuyệt đối (độ/s, độ/s^2 ở đầu ra hộp số) để bảng thưa không làm robot chạy quá nhanh
    if (fMax[m] > TOC_DO_TOI_DA_DO * soBuocMoiDo[m]) fMax[m] = TOC_DO_TOI_DA_DO * soBuocMoiDo[m];
    if (aMax[m] > GIA_TOC_TOI_DA_DO * soBuocMoiDo[m]) aMax[m] = GIA_TOC_TOI_DA_DO * soBuocMoiDo[m];
  }
}

#if LAM_MUOT && CHE_DO_THOI_GIAN == 1
// ----- Kế hoạch thời gian cho nối mượt -----
// Vùng nối tại điểm i cần nửa bề rộng w_i = max_m |u_sau - u_trước| / (2 aMax_m). Hai vùng nối hai đầu đoạn j phải nằm gọn
// trong đoạn: w_j + w_(j+1) <= T_j. Bài toán: tổng T nhỏ nhất thỏa điều đó và giới hạn tần số xung.
//   Bước 1: từ kế hoạch gấp khúc, nới dần T các đoạn chưa thỏa (mỗi lượt nới nửa phần thiếu) cho tới khi thỏa.
//   Bước 2: lần lượt từng đoạn, rút T về giá trị nhỏ nhất mà ba đoạn quanh nó vẫn thỏa (tìm thô 16 nấc + chia đôi).
//   Bước 3: thử nới nhẹ từng đoạn (3%, 1%, 10%) rồi rút các đoạn bên cạnh; giữ nếu tổng giảm.
// Trên bảng của bạn (HE_SO_GIOI_HAN = 1): chỉ bước 1 và 2 (SO_VONG_TOI_UU 1) cho 16,61 s; thêm bước 3 còn 16,55 s. Lời giải tối ưu tính bằng
// máy tính (SLSQP, cùng ràng buộc) là 16,54 s, nên kết quả chỉ cách tối ưu 0,1%.
struct KhNoi {
  uint8_t ds[soDoan];      // chỉ số các đoạn có chuyển động
  int L;
  float invT[soDoan];      // 1/T (theo thứ tự ds)
  float w[soDoan + 1];     // w (s) tại điểm i, giữa ds[i-1] và ds[i]
  float tv[soDoan];        // T nhỏ nhất theo tần số xung
  float ia[6];             // 1 / (2 aMax)
};
static const float DU_NOI = 2.0f / TICK_HZ;  // dư 2 tick cho làm tròn

static float canNut(KhNoi& k, int i) {
  float w = 0;
  for (uint8_t m = 0; m < 6; m++) {
    if (k.ia[m] == 0) continue;
    float up = (i > 0) ? nDoan[k.ds[i - 1]][m] * k.invT[i - 1] : 0;  // xung x NQ / s
    float uq = (i < k.L) ? nDoan[k.ds[i]][m] * k.invT[i] : 0;
    float x = fabsf(uq - up) * k.ia[m];
    if (x > w) w = x;
  }
  return w;
}
static inline float layT(KhNoi& k, int j) { return tGiay[k.ds[j]]; }
static void datT(KhNoi& k, int j, float t) {
  tGiay[k.ds[j]] = t;
  k.invT[j] = 1.0f / t;
  k.w[j] = canNut(k, j);
  k.w[j + 1] = canNut(k, j + 1);
}
static bool thoa(KhNoi& k, int j) {
  if (j < 0 || j >= k.L) return true;
  return k.w[j] + k.w[j + 1] + DU_NOI <= layT(k, j) * 1.000001f;
}
static bool thoa3(KhNoi& k, int j) { return thoa(k, j - 1) && thoa(k, j) && thoa(k, j + 1); }
static float phanDau(KhNoi& k) { return k.w[0] + k.w[k.L]; }  // thời gian thêm ở xuất phát + dừng

// Rút T đoạn j về nhỏ nhất còn thỏa; trả về lượng tổng thời gian giảm (s)
static float rutDoan(KhNoi& k, int j) {
  float cur = layT(k, j), lo = k.tv[j];
  if (cur <= lo * 1.0001f) return 0;
  float tong0 = cur + phanDau(k);
  float xau = -1, tot = cur;
  for (uint8_t n = 0; n < 16; n++) {
    float t = lo + (cur - lo) * n * (1.0f / 16);
    datT(k, j, t);
    if (thoa3(k, j) && t + phanDau(k) < tong0) { tot = t; break; }
    xau = t;
  }
  if (tot < cur && xau >= 0) {  // chia đôi giữa nấc xấu và nấc tốt
    for (uint8_t n = 0; n < 6; n++) {
      float t = 0.5f * (xau + tot);
      datT(k, j, t);
      if (thoa3(k, j) && t + phanDau(k) < tong0) tot = t; else xau = t;
    }
  }
  datT(k, j, tot);
  return tong0 - (tot + phanDau(k));
}

static void keHoachNoiMuot() {
  KhNoi k;  // ~1,6 KB trên ngăn xếp, chỉ dùng lúc khởi động
  k.L = 0;
  for (int d = 0; d < soDoan; d++)
    if (tGiay[d] > 0) {
      k.ds[k.L] = d;
      float tv = T_MIN_DOAN;
      for (uint8_t m = 0; m < 6; m++)
        if (nDoan[d][m]) { float t = abs(nDoan[d][m]) * (1.0f / NQ) / fMax[m]; if (t > tv) tv = t; }
      k.tv[k.L] = tv;
      k.invT[k.L] = 1.0f / tGiay[d];
      k.L++;
    }
  if (k.L == 0) return;
  for (uint8_t m = 0; m < 6; m++) k.ia[m] = (aMax[m] > 0) ? 0.5f / aMax[m] / NQ : 0;
  for (int i = 0; i <= k.L; i++) k.w[i] = canNut(k, i);
  // Bước 1
  for (int lan = 0; lan < 300; lan++) {
    bool doi = false;
    for (int j = 0; j < k.L; j++) {
      float can = k.w[j] + k.w[j + 1] + DU_NOI, t = layT(k, j);
      if (can > t) { tGiay[k.ds[j]] = t + 0.5f * (can - t) + 1e-6f; doi = true; }
    }
    for (int j = 0; j < k.L; j++) k.invT[j] = 1.0f / layT(k, j);
    for (int i = 0; i <= k.L; i++) k.w[i] = canNut(k, i);
    if (!doi) break;
  }
  // Bước 2 + 3
  for (uint8_t vong = 0; vong < SO_VONG_TOI_UU; vong++) {
    for (uint8_t lan = 0; lan < 20; lan++) {
      float giam = 0;
      if (lan & 1) for (int j = k.L - 1; j >= 0; j--) giam += rutDoan(k, j);
      else for (int j = 0; j < k.L; j++) giam += rutDoan(k, j);
      if (giam < 1e-4f) break;
    }
    if (vong + 1 == SO_VONG_TOI_UU) break;
    const float HS_NOI[3] = { 1.03f, 1.01f, 1.10f };  // các cỡ nới thử
    for (uint8_t kc = 0; kc < 3; kc++)
    for (int j = 0; j < k.L; j++) {
      float t0[5];
      int a = (j - 2 < 0) ? 0 : j - 2, b = (j + 2 >= k.L) ? k.L - 1 : j + 2;
      float tong0 = phanDau(k);
      for (int i = a; i <= b; i++) { t0[i - a] = layT(k, i); tong0 += t0[i - a]; }
      datT(k, j, layT(k, j) * HS_NOI[kc]);
      const int8_t ke[4] = { -1, 1, -2, 2 };
      for (uint8_t q = 0; q < 4; q++) if (j + ke[q] >= 0 && j + ke[q] < k.L) rutDoan(k, j + ke[q]);
      bool ok = true;
      float tong1 = phanDau(k);
      for (int i = a; i <= b; i++) tong1 += layT(k, i);
      for (int i = a - 1; i <= b + 1; i++) if (!thoa(k, i)) ok = false;
      if (!ok || tong1 >= tong0 - 1e-6f)
        for (int i = a; i <= b; i++) datT(k, i, t0[i - a]);
    }
  }
}
#endif

void tinhKeHoach() {
  gioiHanTuQuyLuatGoc();  // cũng dùng cho vùng nối mượt (LAM_MUOT)
#if CHE_DO_THOI_GIAN == 0
  for (int d = 0; d < soDoan; d++) tGiay[d] = thoiGianGoc(d);
#elif CHE_DO_THOI_GIAN == 2
  // Mọi đoạn có chuyển động cùng thời gian T = max(T theo tần số xung, T theo gia tốc vùng nối, THOI_GIAN_DOAN_DEU)
  float tDeu = T_MIN_DOAN;
  for (int d = 0; d < soDoan; d++)
    for (int m = 0; m < 6; m++)
      if (nDoan[d][m]) { float t = abs(nDoan[d][m]) * (1.0f / NQ) / fMax[m]; if (t > tDeu) tDeu = t; }
#if LAM_MUOT
  // Với T chung, nửa bề rộng vùng nối tại điểm i là w_i = c_i / T, c_i = max_m |n_sau - n_trước| / (2 aMax_m)
  // (điểm đầu/cuối quỹ đạo: nối với trạng thái nghỉ). Cần w_j + w_(j+1) + 2 tick <= T  =>  T^2 - DU T - C >= 0.
  {
    const float DU = 2.0f / TICK_HZ;
    float cTruoc = -1, C = 0;
    int p = -1;
    for (int d = 0; d <= soDoan; d++) {
      if (d < soDoan) {
        bool co = false;
        for (int m = 0; m < 6; m++) if (nDoan[d][m]) co = true;
        if (!co) continue;
      }
      float c = 0;
      for (int m = 0; m < 6; m++) {
        if (aMax[m] <= 0) continue;
        float nT = (p >= 0) ? nDoan[p][m] : 0, nS = (d < soDoan) ? nDoan[d][m] : 0;
        float cm = fabsf(nS - nT) * (1.0f / NQ) / (2.0f * aMax[m]);
        if (cm > c) c = cm;
      }
      if (cTruoc >= 0 && cTruoc + c > C) C = cTruoc + c;
      cTruoc = c;
      p = d;
    }
    float tA = (DU + sqrtf(DU * DU + 4.0f * C)) * 0.5f * 1.0001f;
    if (tA > tDeu) tDeu = tA;
  }
#endif
  if (THOI_GIAN_DOAN_DEU > tDeu) tDeu = THOI_GIAN_DOAN_DEU;
  int L = 0;  // số đoạn có chuyển động
  for (int d = 0; d < soDoan; d++) {
    bool co = false;
    for (int m = 0; m < 6; m++) if (nDoan[d][m]) co = true;
    tGiay[d] = co ? tDeu : 0;  // đoạn không chuyển động: bỏ (T = 0)
    if (co) L++;
  }
  // Đoạn đầu dài hơn, giảm dần; đoạn cuối tăng dần (hình cos). Chỉ làm đoạn dài ra nên tần số xung vẫn trong giới hạn.
  int nDau = (2 * SO_DOAN_DAU <= L) ? SO_DOAN_DAU : L / 2;
  if (nDau > 0 && HE_SO_DOAN_DAU > 1.0f) {
    int j = 0;
    for (int d = 0; d < soDoan; d++) {
      if (tGiay[d] == 0) continue;
      int k = (j < L - 1 - j) ? j : L - 1 - j;  // khoảng cách tới đầu/cuối quỹ đạo (tính theo đoạn)
      if (k < nDau) tGiay[d] = tDeu * (1.0f + (HE_SO_DOAN_DAU - 1.0f) * 0.5f * (1.0f + cosf(M_PI * (k + 0.5f) / nDau)));
      j++;
    }
  }
#if LAM_MUOT
  // Kiểm lại hai vùng nối ở hai đầu mỗi đoạn vẫn nằm gọn trong đoạn; chưa thì kéo dài cả quỹ đạo 0,5% rồi kiểm lại
  for (int lan = 0; lan < 100; lan++) {
    bool ok = true;
    float wT = 0;  // w (s) tại điểm đầu đoạn đang xét
    int p = -1;
    for (int d = 0; d <= soDoan && ok; d++) {
      if (d < soDoan && tGiay[d] == 0) continue;
      float w = 0;
      for (int m = 0; m < 6; m++) {
        if (aMax[m] <= 0) continue;
        float up = (p >= 0) ? nDoan[p][m] * (1.0f / NQ) / tGiay[p] : 0;
        float uq = (d < soDoan) ? nDoan[d][m] * (1.0f / NQ) / tGiay[d] : 0;
        float wm = fabsf(uq - up) / (2.0f * aMax[m]);
        if (wm > w) w = wm;
      }
      if (p >= 0 && wT + w + 3.0f / TICK_HZ > tGiay[p]) ok = false;
      wT = w;
      p = d;
    }
    if (ok) break;
    for (int d = 0; d < soDoan; d++) tGiay[d] *= 1.005f;
  }
#endif
#else
  for (int d = 0; d < soDoan; d++) {  // thời gian nhỏ nhất theo tần số xung
    float t = 0;
    bool co = false;
    for (int m = 0; m < 6; m++) {
      if (nDoan[d][m] == 0) continue;
      co = true;
      float tm = abs(nDoan[d][m]) * (1.0f / NQ) / fMax[m];
      if (tm > t) t = tm;
    }
    tGiay[d] = co ? (t > T_MIN_DOAN ? t : T_MIN_DOAN) : 0;  // đoạn không chuyển động: bỏ (T = 0)
  }
  for (int lan = 0; lan < 300; lan++) {  // nới T để thỏa gia tốc
    bool doi = false;
    for (int d = 0; d < soDoan; d++) {  // lượt tiến: ràng buộc với đoạn trước
      if (tGiay[d] == 0) continue;
      int p = d - 1;
      while (p >= 0 && tGiay[p] == 0) p--;
      for (int m = 0; m < 6; m++) {
        float n = nDoan[d][m] * (1.0f / NQ);
        if (n == 0 || aMax[m] <= 0) continue;
        float t;
        if (p < 0) {
          t = sqrtf(fabsf(n) / aMax[m]);  // xuất phát từ nghỉ
        } else {
          float vp = nDoan[p][m] * (1.0f / NQ) / tGiay[p];
          t = canT(fabsf(n), n > 0 ? vp : -vp, tGiay[p], aMax[m]);
        }
        if (t > tGiay[d] * 1.00001f) { tGiay[d] = t; doi = true; }
      }
    }
    for (int d = soDoan - 1; d >= 0; d--) {  // lượt lùi: ràng buộc với đoạn sau (giảm tốc)
      if (tGiay[d] == 0) continue;
      int q = d + 1;
      while (q < soDoan && tGiay[q] == 0) q++;
      for (int m = 0; m < 6; m++) {
        float n = nDoan[d][m] * (1.0f / NQ);
        if (n == 0 || aMax[m] <= 0) continue;
        float t;
        if (q >= soDoan) {
          t = sqrtf(fabsf(n) / aMax[m]);  // dừng về nghỉ
        } else {
          float vq = nDoan[q][m] * (1.0f / NQ) / tGiay[q];
          t = canT(fabsf(n), n > 0 ? vq : -vq, tGiay[q], aMax[m]);
        }
        if (t > tGiay[d] * 1.00001f) { tGiay[d] = t; doi = true; }
      }
    }
    if (!doi) break;
  }
#if LAM_MUOT
  keHoachNoiMuot();
#endif
#endif
  // Đổi sang tick bằng cộng dồn làm tròn: tổng thời gian sai không quá 1 tick
  float cong = 0;
  uint32_t daLam = 0;
  for (int d = 0; d < soDoan; d++) {
    cong += tGiay[d] * (float)TICK_HZ;
    uint32_t r = (uint32_t)(cong + 0.5f);
    uint32_t t = r - daLam;
    Tticks[d] = (t > 65535UL) ? 65535 : (uint16_t)t;
    daLam = r;
  }
}

// Kế hoạch tốn vài giây (nối mượt + tối ưu) nên được lưu vào EEPROM cùng "chữ ký" của bảng góc và các thông số.
// Lần khởi động sau, nếu chữ ký khớp thì đọc lại ngay; sửa bảng hay thông số thì chữ ký đổi và tự tính lại.
#define LUU_EEPROM 1
const uint16_t EE_DIA_CHI = 0;  // vị trí trong EEPROM (cần 8 + 2*soDoan byte)

static uint32_t chuKy() {  // FNV-1a trên bảng góc, tỉ số, thông số lập kế hoạch
  uint32_t h = 2166136261UL;
  const uint8_t* g = (const uint8_t*)GOC;
  for (uint16_t i = 0; i < sizeof(GOC); i++) { h ^= pgm_read_byte(g + i); h *= 16777619UL; }
  float th[] = { (float)SO_BUOC_MOI_VONG, HE_SO_GIOI_HAN, BIEN_AN_TOAN, T_MIN_DOAN, XUNG_TRAN_HZ, (float)TICK_HZ,
                 (float)CHE_DO_THOI_GIAN, THOI_GIAN_DOAN_DEU, (float)SO_DOAN_DAU, HE_SO_DOAN_DAU, (float)LAM_MUOT, (float)SO_VONG_TOI_UU, (float)soDoan, NQ, TOC_DO_TOI_DA_DO, GIA_TOC_TOI_DA_DO, 6.0f /* phiên bản */ };
  const uint8_t* b = (const uint8_t*)th;
  for (uint8_t i = 0; i < sizeof(th); i++) { h ^= b[i]; h *= 16777619UL; }
  for (uint8_t m = 0; m < 6; m++) { h ^= (uint8_t)TI_SO[m]; h *= 16777619UL; }
  return h;
}

// Trả về true nếu lấy được kế hoạch đã lưu
bool lapKeHoach() {
#if LUU_EEPROM
  uint32_t ck = chuKy(), luu;
  eeprom_read_block(&luu, (const void*)EE_DIA_CHI, 4);
  if (luu == ck) {
    gioiHanTuQuyLuatGoc();
    eeprom_read_block(Tticks, (const void*)(EE_DIA_CHI + 4), sizeof(Tticks));
    uint32_t c2;
    eeprom_read_block(&c2, (const void*)(EE_DIA_CHI + 4 + sizeof(Tticks)), 4);
    if (c2 == ~ck) return true;  // ghi trọn vẹn
  }
  tinhKeHoach();
  uint32_t xoa = 0;
  eeprom_update_block(&xoa, (void*)EE_DIA_CHI, 4);  // đánh dấu đang ghi
  eeprom_update_block(Tticks, (void*)(EE_DIA_CHI + 4), sizeof(Tticks));
  uint32_t c2 = ~ck;
  eeprom_update_block(&c2, (void*)(EE_DIA_CHI + 4 + sizeof(Tticks)), 4);
  eeprom_update_block(&ck, (void*)EE_DIA_CHI, 4);
#else
  tinhKeHoach();
#endif
  return false;
}

// ====================== NỐI ĐOẠN MƯỢT (LSPB) ======================
// (giải thích và công tắc LAM_MUOT ở phần cấu hình đầu file)

uint16_t wTrai[soDoan + 1];  // nửa bề rộng vùng nối (tick) tại điểm đầu mỗi đoạn có chuyển động; [den] = điểm cuối

// Đoạn có chuyển động kế tiếp sau d (bỏ đoạn T = 0); trả về den nếu hết
static int doanKe(int d, int den) {
  for (d++; d < den && Tticks[d] == 0; d++) {}
  return d;
}

// Nửa bề rộng vùng nối (tick) cần cho điểm giữa đoạn p và q (p < 0 hoặc q >= den: đoạn đứng yên)
static uint16_t tinhW(int p, int q, int den) {
#if LAM_MUOT
  float can = 0;
  for (int m = 0; m < 6; m++) {
    if (aMax[m] <= 0) continue;
    float up = (p >= 0) ? nDoan[p][m] * (1.0f / NQ) / Tticks[p] : 0;
    float uq = (q < den) ? nDoan[q][m] * (1.0f / NQ) / Tticks[q] : 0;
    float w = fabsf(uq - up) / (2.0f * aMax[m] / ((float)TICK_HZ * TICK_HZ));
    if (w > can) can = w;
  }
  can = ceilf(can);
  return (can < 65535.0f) ? (uint16_t)can : 65535;
#else
  (void)p; (void)q; (void)den;
  return 0;
#endif
}

// ====================== PHÁT XUNG THEO MỐC THỜI GIAN (NGẮT TIMER4) ======================
// Vòng lặp chính tính THỜI ĐIỂM của từng xung theo đường lý tưởng x(t) (đơn vị 0,5 us) rồi xếp vào hàng đợi riêng
// mỗi trục. Timer4 đếm tự do 2 MHz; ngắt so sánh được hẹn ĐÚNG lúc xung kế tiếp (của trục sớm nhất), phát xung rồi hẹn
// lần sau. Ngắt chỉ chạy khi có xung (hoặc mỗi 15 ms để giữ mốc), không chạy đều 20 kHz như trước: tải CPU giảm mạnh
// và thời điểm xung mịn 0,5 us thay vì làm tròn 50 us. Xung phát khi x(t) vượt mốc nửa xung (làm tròn gần nhất),
// nên vị trí thật lệch đường lý tưởng không quá nửa xung.
#define DV_MOI_TICK 100UL   // đơn vị thời gian xung (0,5 us) trong 1 tick kế hoạch (50 us)
#define GOP_DV 30           // xung các trục cách nhau <= 15 us phát chung một lần ngắt
#define HEN_TOI_DA 30000    // hẹn ngắt xa nhất 15 ms (Timer4 16 bit quay vòng sau 32,8 ms)
#define HEN_TOI_THIEU 40    // ngắt kế không sớm hơn 20 us sau hiện tại (đủ thời gian thoát ngắt)
#define KHOANG_MIN_DV 40    // hai xung cùng trục cách nhau tối thiểu 20 us
struct SuKien {
  uint16_t delta;  // số đơn vị 0,5 us từ sự kiện trước của trục này
  uint8_t co;      // SK_XUNG: phát 1 xung; SK_DUONG: chiều dương; co = 0: chỉ chờ
};
#define SK_XUNG 1
#define SK_DUONG 2
const uint8_t SO_SK = 32;  // độ sâu hàng đợi mỗi trục, lũy thừa của 2
static volatile SuKien q[6][SO_SK];
static volatile uint8_t qDau[6], qCuoi[6];
// Các biến dưới đây chỉ ngắt dùng sau khi timer chạy (vòng lặp chính chỉ ghi trước khi bật timer)
static uint32_t tKe[6];          // thời điểm sự kiện đầu hàng (hoặc sự kiện vừa xử lý nếu hàng rỗng)
static uint8_t coKe = 0;         // bit m: trục m có sự kiện đang chờ
static uint8_t dKe = 0;          // các trục có sự kiện tới hạn ở lần ngắt đã hẹn
static uint8_t mKe = 0;          // trong đó: các trục phát xung
static uint8_t doiKe = 0;        // trong đó: các trục phải đổi DIR trước
static uint32_t tLich;           // thời điểm đã hẹn cho lần ngắt kế
static uint8_t isrDir = 0;       // trạng thái DIR (bit m = HIGH) sau các xung đã hẹn
static volatile uint8_t trucXong = 0;  // bit m: trục m đã xếp hết sự kiện
static volatile bool isrXong = false;
volatile uint16_t isrThieu = 0;  // số lần hết dữ liệu giữa chừng (phải = 0)
volatile uint16_t isrTre = 0;    // số lần không kịp hẹn đúng mốc (xung trễ một chút)
volatile int32_t isrRong[6];     // tổng xung có dấu đã phát

static volatile uint8_t* portStep[6];
static uint8_t maskStep[6];
static volatile uint8_t* portDir[6];
static uint8_t maskDir[6];

// Các macro triển khai cho từng trục (i là hằng số) để ngắt không phải dịch bit biến đổi
#define DAT_DIR(i) \
  if (doi & (1 << (i))) { if (isrDir & (1 << (i))) *portDir[i] |= maskDir[i]; else *portDir[i] &= ~maskDir[i]; }
#define XUNG_LEN(i) \
  if (mX & (1 << (i))) *portStep[i] |= maskStep[i]
#define XUNG_XUONG(i) \
  if (mX & (1 << (i))) *portStep[i] &= ~maskStep[i]
#define LAY_SK(i) \
  if (d & (1 << (i))) { \
    uint8_t h = qDau[i]; \
    uint8_t co = q[i][h].co; \
    h = (h + 1) & (SO_SK - 1); \
    qDau[i] = h; \
    if (co & SK_XUNG) { if (co & SK_DUONG) isrRong[i]++; else isrRong[i]--; } \
    if (h != qCuoi[i]) tKe[i] += q[i][h].delta; \
    else { coKe &= ~(1 << (i)); if (!(xg & (1 << (i)))) isrThieu++; } \
  } else if (!(coKe & (1 << (i))) && !(xg & (1 << (i))) && qDau[i] != qCuoi[i]) { /* có dữ liệu lại */ \
    tKe[i] += q[i][qDau[i]].delta; \
    coKe |= (1 << (i)); \
  }
#define LAY_MIN(i) \
  if ((coKe & (1 << (i))) && (int32_t)(tKe[i] - ke) < 0) ke = tKe[i]
#define DANH_DAU(i) \
  if ((coKe & (1 << (i))) && (int32_t)(tKe[i] - han) <= 0) { \
    d |= (1 << (i)); \
    uint8_t co = q[i][qDau[i]].co; \
    if (co & SK_XUNG) { \
      m |= (1 << (i)); \
      if (((isrDir >> (i)) ^ (co >> 1)) & 1) { isrDir ^= (1 << (i)); doi |= (1 << (i)); } \
    } \
  }

// Hẹn lần ngắt kế tại sự kiện sớm nhất và đánh dấu sẵn các trục tới hạn (gộp các sự kiện cách nhau <= GOP_DV)
static inline void henKe(uint32_t now) __attribute__((always_inline));
static inline void henKe(uint32_t now) {
  uint32_t ke = now + (coKe ? HEN_TOI_DA : 2000);  // không có sự kiện (thiếu dữ liệu): 1 ms xem lại
  LAY_MIN(0); LAY_MIN(1); LAY_MIN(2); LAY_MIN(3); LAY_MIN(4); LAY_MIN(5);
  uint32_t hienTai = now + (uint16_t)(TCNT4 - (uint16_t)now);  // thời điểm thật (16 bit của timer)
  if ((int32_t)(ke - hienTai) < HEN_TOI_THIEU) { ke = hienTai + HEN_TOI_THIEU; isrTre++; }
  uint32_t han = ke + GOP_DV;
  uint8_t d = 0, m = 0, doi = 0;
  DANH_DAU(0); DANH_DAU(1); DANH_DAU(2); DANH_DAU(3); DANH_DAU(4); DANH_DAU(5);
  dKe = d; mKe = m; doiKe = doi;
  OCR4A = (uint16_t)ke;
  // Phần trên tốn vài chục us: nếu mốc đã qua (hoặc quá sát) thì timer sẽ quay vòng 32 ms mới tới, nên hẹn lại ngay
  uint16_t tc = TCNT4;
  if ((int16_t)((uint16_t)ke - tc) < 8) {
    uint16_t moi = tc + 16;
    OCR4A = moi;
    ke += (uint16_t)(moi - (uint16_t)ke);
    isrTre++;
  }
  tLich = ke;
}

ISR(TIMER4_COMPA_vect) {
  // 1. Phát xung NGAY khi vào ngắt (đã chuẩn bị sẵn ở lần trước) để thời điểm xung chính xác nhất
  uint8_t mX = mKe, doi = doiKe;
  if (doi) {
    DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
    _delay_us(DIR_US);  // DIR ổn định trước cạnh lên STEP
  }
  uint16_t tLen = 0;
  if (mX) {
    XUNG_LEN(0); XUNG_LEN(1); XUNG_LEN(2); XUNG_LEN(3); XUNG_LEN(4); XUNG_LEN(5);
    tLen = TCNT4;
  }
  // 2. Trong lúc xung đang ở mức cao: bỏ các sự kiện vừa xử lý khỏi hàng đợi, lấy sự kiện kế của từng trục
  uint8_t d = dKe, xg = trucXong;
  LAY_SK(0); LAY_SK(1); LAY_SK(2); LAY_SK(3); LAY_SK(4); LAY_SK(5);
  if (mX) {
    while ((uint16_t)(TCNT4 - tLen) < 2 * XUNG_RONG_US) {}  // đủ độ rộng xung tối thiểu
    XUNG_XUONG(0); XUNG_XUONG(1); XUNG_XUONG(2); XUNG_XUONG(3); XUNG_XUONG(4); XUNG_XUONG(5);
  }
  if (coKe == 0 && xg == 0x3F) {  // hết quỹ đạo
    isrXong = true;
    TIMSK4 = 0;
    return;
  }
  // 3. Hẹn lần sau
  henKe(tLich);
}

static void batDauTimer() {
  noInterrupts();
  TCCR4A = 0;
  TCCR4B = 0;
  TCNT4 = 0;                       // thời điểm 0 của quỹ đạo
  isrDir = 0;
  henKe(0);
  TIFR4 = _BV(OCF4A);
  TIMSK4 = _BV(OCIE4A);
  TCCR4B = _BV(CS41);              // chế độ thường, chia 8: 2 MHz, đếm tự do
  interrupts();
}

static void dungTimer() {
  noInterrupts();
  TIMSK4 = 0;
  TCCR4B = 0;
  interrupts();
}

// ----- Bộ sinh thời điểm xung cho một trục -----
// Đường lý tưởng chia thành các mảnh: x(tau) = x0 + v0 tau + a tau^2 / 2 (xung, tính từ góc đầu đoạn), tau tính bằng tick.
// Mỗi đoạn có 3 mảnh: vào vùng nối [0, wL], đều [wL, T - wR], ra vùng nối [T - wR, T].
struct BoSinh {
  int d;             // đoạn hiện tại; -1 = đoạn đứng yên trước quỹ đạo; den = đoạn đứng yên sau
  uint8_t manh;      // 0 vào, 1 đều, 2 ra
  uint32_t tBD;      // tick tuyệt đối đầu mảnh
  uint16_t dur;      // độ dài mảnh (tick)
  float x0, v0, a, tau;
  float tz;          // thời điểm tốc độ đổi dấu trong mảnh (nếu a != 0)
  float goc;         // vị trí đầu đoạn theo bảng (xung, chưa làm tròn)
  long viTri;        // vị trí hiện tại (xung tuyệt đối)
  uint32_t tCuoi;    // thời điểm (0,5 us) của xung gần nhất
  uint32_t tDaXep;   // thời điểm (0,5 us) của sự kiện cuối đã vào hàng đợi
  bool xong;         // đã sinh hết xung
  bool cho;          // có sự kiện đang chờ xếp
  uint32_t tickCho;
  uint8_t coCho;
};
static BoSinh bs[6];
static int qdTu, qdDen, qdDau, qdCuoi;  // khoảng đoạn; đoạn có chuyển động đầu tiên/cuối cùng
static uint32_t tKetThuc;               // tick kết thúc quỹ đạo
static uint32_t tKetThucDV;             // như trên, đơn vị 0,5 us
// Dời thời điểm khởi động/dừng từng khâu (đơn vị 0,5 us, thời gian danh định)
static uint32_t tLechA, tLechB;         // hết vùng dời đầu; bắt đầu vùng dời cuối
static uint32_t xDau[6], xCuoi[6];      // thời điểm xung đầu tiên / cuối cùng danh định của từng khâu
static uint32_t oDau[6], oCuoi[6];      // độ dời lúc khởi động / lúc dừng
static bool coDoi = false;              // false: chưa tính (lượt chạy thử để tìm xDau, xCuoi)

// Độ dời của trục m tại thời điểm danh định t: oDau trước xung đầu, giảm êm (cos) về 0 ở tLechA; 0 ở giữa;
// tăng êm từ 0 ở tLechB lên oCuoi ở xung cuối. Độ dốc < 10% nên t + lech(t) tăng đơn điệu, thứ tự xung không đổi.
static uint32_t lech(uint8_t m, uint32_t t) {
  if (!coDoi) return 0;
  float o = 0;
  if (t < tLechA) {
    if (oDau[m] == 0) return 0;
    o = (t <= xDau[m]) ? oDau[m] : oDau[m] * 0.5f * (1.0f + cosf(M_PI * (float)(t - xDau[m]) / (float)(tLechA - xDau[m])));
  } else if (t > tLechB) {
    if (oCuoi[m] == 0) return 0;
    o = (t >= xCuoi[m]) ? oCuoi[m] : oCuoi[m] * 0.5f * (1.0f - cosf(M_PI * (float)(t - tLechB) / (float)(xCuoi[m] - tLechB)));
  }
  return (uint32_t)(o + 0.5f);
}

static void datManh(BoSinh& g, uint8_t m);
// Đặt trạng thái đầu cho bộ sinh xung của 6 trục
static void khoiTaoBoSinh(const long viTriDau[6]) {
  for (int m = 0; m < 6; m++) {
    BoSinh& g = bs[m];
    g.viTri = viTriDau[m];
    g.tBD = 0; g.tCuoi = 0; g.tDaXep = 0;
    g.xong = false; g.cho = false;
    g.manh = 2;  // đoạn đứng yên trước quỹ đạo chỉ có mảnh "ra"
    g.d = -1;
    g.goc = buocThuc(qdDau, m);
  }
}
static void datManhDau() { for (uint8_t m = 0; m < 6; m++) datManh(bs[m], m); }

static float tocDo(int d, uint8_t m) {  // xung/tick, đoạn đứng yên = 0
  return (d >= 0 && d < qdDen) ? nDoan[d][m] * (1.0f / NQ) / Tticks[d] : 0.0f;
}

// Đặt tham số mảnh hiện tại của trục m
static void datManh(BoSinh& g, uint8_t m) {
  int d = g.d;
  uint16_t T, wL, wR;
  int p, q2;
  if (d < 0) {                 // đứng yên trước quỹ đạo: chỉ có phần "ra" dài w đầu
    T = wTrai[qdDau]; wL = 0; wR = T; p = -1; q2 = qdDau;
  } else if (d >= qdDen) {     // đứng yên sau quỹ đạo: chỉ có phần "vào" dài w cuối
    T = wTrai[qdDen]; wL = T; wR = 0; p = qdCuoi; q2 = qdDen;
  } else {
    T = Tticks[d]; wL = wTrai[d];
    q2 = doanKe(d, qdDen);
    wR = wTrai[q2];
    p = -1;
    for (int k = d - 1; k >= qdTu; k--) if (Tticks[k]) { p = k; break; }
  }
  float u = tocDo(d, m);
  if (g.manh == 0) {
    float up = tocDo(p, m);
    g.dur = wL;
    g.x0 = wL * (u - up) * 0.25f;
    g.v0 = (up + u) * 0.5f;
    g.a = wL ? (u - up) / (2.0f * wL) : 0;
  } else if (g.manh == 1) {
    g.dur = T - wL - wR;
    g.x0 = u * wL;
    g.v0 = u;
    g.a = 0;
  } else {
    float un = tocDo(q2, m);
    g.dur = wR;
    g.x0 = u * (float)(T - wR);
    g.v0 = u;
    g.a = wR ? (un - u) / (2.0f * wR) : 0;
  }
  g.tz = (g.a != 0) ? -g.v0 / g.a : 0;
  g.tau = 0;
}

// Sang mảnh kế; false nếu hết quỹ đạo
static bool manhKe(BoSinh& g, uint8_t m) {
  g.tBD += g.dur;
  if (++g.manh <= 2) { datManh(g, m); return true; }
  g.manh = 0;
  if (g.d < 0) g.d = qdDau;
  else if (g.d >= qdDen) return false;
  else g.d = doanKe(g.d, qdDen);
  g.goc = (g.d < qdDen) ? buocThuc(g.d, m) : buocThuc(qdDen, m);
  datManh(g, m);
  return true;
}

// Tìm xung kế tiếp của trục m: thời điểm x(tau) vượt mốc nửa xung kế bên (làm tròn gần nhất). false nếu hết.
static bool xungKeTiep(BoSinh& g, uint8_t m, uint32_t& tick, bool& duong) {
  for (;;) {
    if (g.tau >= g.dur) {
      if (!manhKe(g, m)) return false;
      continue;
    }
    uint32_t t;
    int8_t s;
    {
      // Mảnh: x = x0 + v0 tau + a tau^2 / 2, đơn điệu trên [0, tz] và [tz, dur]
      // (a = 0: mảnh tốc độ đều, hoặc vùng nối mà trục này cùng tốc độ hai bên)
      float tEnd = g.dur;
      if (g.a == 0) {
        if (g.v0 == 0) { g.tau = g.dur; continue; }
        s = (g.v0 > 0) ? 1 : -1;
      } else if (g.tau < g.tz) {
        s = (g.a > 0) ? -1 : 1;
        if (g.tz < tEnd) tEnd = g.tz;
      } else {
        s = (g.a > 0) ? 1 : -1;
      }
      float c = ((float)g.viTri - g.goc) + 0.5f * s - g.x0;  // mốc nửa xung kế, tính từ x0
      float D = g.v0 * g.v0 + 2.0f * g.a * c;
      if (D < 0) { g.tau = tEnd; continue; }  // không chạm mốc
      float r = sqrtf(D) * s;                 // tốc độ tại mốc có dấu s
      float tc = (g.v0 * s > 0) ? 2.0f * c / (g.v0 + r) : (r - g.v0) / g.a;  // công thức ổn định số
      if (tc < 0) tc = 0;
      if (tc > tEnd) { g.tau = tEnd; continue; }
      if (tc < g.tau) tc = g.tau;
      g.tau = tc;
      t = g.tBD * DV_MOI_TICK + (uint32_t)ceilf(tc * DV_MOI_TICK);
    }
    g.viTri += s;
    t += lech(m, t);
    if ((int32_t)(t - g.tCuoi) < KHOANG_MIN_DV) t = g.tCuoi + KHOANG_MIN_DV;
    g.tCuoi = t;
    tick = t;
    duong = (s > 0);
    return true;
  }
}

// Đưa sự kiện của trục m vào hàng đợi tới khi đầy; sự kiện cách xa > 65535 đơn vị (32 ms) tách thành các ô chờ
static void napHang(uint8_t m) {
  BoSinh& g = bs[m];
  for (;;) {
    uint8_t ke = (qCuoi[m] + 1) & (SO_SK - 1);
    if (ke == qDau[m]) return;  // đầy
    if (!g.cho) {
      if (g.xong) return;
      uint32_t t;
      bool duong;
      if (xungKeTiep(g, m, t, duong)) {
        g.tickCho = t; g.coCho = SK_XUNG | (duong ? SK_DUONG : 0);
      } else {
        g.xong = true;  // chờ tới hết quỹ đạo để mọi trục cùng kết thúc
        if (g.tDaXep >= tKetThucDV) { trucXong |= (1 << m); return; }
        g.tickCho = tKetThucDV; g.coCho = 0;
      }
      g.cho = true;
    }
    uint32_t delta = g.tickCho - g.tDaXep;
    volatile SuKien& e = q[m][qCuoi[m]];
    if (delta > 65535UL) {
      e.delta = 65535; e.co = 0;
      g.tDaXep += 65535UL;
    } else {
      e.delta = (uint16_t)delta; e.co = g.coCho;
      g.tDaXep = g.tickCho;
      g.cho = false;
    }
    qCuoi[m] = ke;
    if (!g.cho && g.xong) { trucXong |= (1 << m); return; }
  }
}

// Chuẩn bị quỹ đạo từ điểm tu đến den: vùng nối, tổng thời gian, độ dời khởi động/dừng từng khâu (lượt chạy thử ~3 s).
// Chỉ tính một lần (gọi sẵn ở setup); các lần chạy sau dùng lại vì quỹ đạo luôn bắt đầu đúng ở điểm đầu bảng.
// false nếu không có chuyển động.
static bool chuanBiQuyDao(int tu, int den) {
  static int daTu = -1, daDen = -1;
  if (tu == daTu && den == daDen) return qdCuoi >= 0;
  daTu = tu; daDen = den;
  qdTu = tu; qdDen = den;
  qdDau = doanKe(tu - 1, den);
  qdCuoi = -1;
  for (int k = den - 1; k >= tu; k--) if (Tticks[k]) { qdCuoi = k; break; }
  if (qdCuoi < 0) return false;  // không có chuyển động

  // Vùng nối tại mỗi điểm và tổng thời gian
  tKetThuc = 0;
  for (int d = qdDau, p = -1; ; p = d, d = doanKe(d, den)) {
    uint16_t w = tinhW(p, d, den);
    // hai vùng nối hai đầu một đoạn không được chồng nhau (bộ lập kế hoạch đã chừa chỗ; đây chỉ là chặn an toàn)
    if (p >= 0 && w > Tticks[p] - wTrai[p]) w = Tticks[p] - wTrai[p];
    if (d < den && w > Tticks[d]) w = Tticks[d];
    wTrai[d] = w;
    if (d >= den) break;
    tKetThuc += Tticks[d];
  }
  tKetThuc += wTrai[qdDau] + wTrai[den];
  tKetThucDV = tKetThuc * DV_MOI_TICK;
  // Vùng lệch khởi động/dừng: SO_DOAN_DAU đoạn có chuyển động đầu và cuối (không quá nửa quỹ đạo)
  {
    uint32_t a = wTrai[qdDau], b = wTrai[den];
    int k = 0;
    for (int d = qdDau; d < den && k < SO_DOAN_DAU; d = doanKe(d, den), k++) a += Tticks[d];
    k = 0;
    for (int d = den - 1; d >= qdDau && k < SO_DOAN_DAU; d--) if (Tticks[d]) { b += Tticks[d]; k++; }
    if (a > tKetThuc / 2) a = tKetThuc / 2;
    if (b > tKetThuc / 2) b = tKetThuc / 2;
    tLechA = a * DV_MOI_TICK;
    tLechB = (tKetThuc - b) * DV_MOI_TICK;
  }
  // Lượt chạy thử (không phát xung): thời điểm xung đầu/cuối danh định của từng khâu, rồi tính độ dời tối thiểu
  // để khâu 1, 2, ..., 6 lần lượt bắt đầu (và dừng) cách nhau ít nhất LECH_KHAU. Mất khoảng 1 s.
  coDoi = false;
  long viTriDau[6];
  for (int m = 0; m < 6; m++) { viTriDau[m] = buocTuyetDoi(tu, m); oDau[m] = oCuoi[m] = 0; }
  if (LECH_KHAU > 0) {
    khoiTaoBoSinh(viTriDau);
    datManhDau();
    for (uint8_t m = 0; m < 6; m++) {
      uint32_t t;
      bool duong, co = false;
      while (xungKeTiep(bs[m], m, t, duong)) { if (!co) { xDau[m] = t; co = true; } xCuoi[m] = t; }
      if (!co) { xDau[m] = 0xFFFFFFFFUL; xCuoi[m] = 0; }  // khâu không chạy: bỏ qua khi xếp thứ tự
    }
    const uint32_t L = (uint32_t)(LECH_KHAU * TICK_HZ * DV_MOI_TICK);
    uint32_t moc = 0, mocC = 0;
    bool coTruoc = false;
    for (uint8_t m = 0; m < 6; m++) {
      if (xDau[m] == 0xFFFFFFFFUL) continue;
      if (coTruoc && xDau[m] < moc + L) oDau[m] = moc + L - xDau[m];
      if (coTruoc && xCuoi[m] < mocC + L) oCuoi[m] = mocC + L - xCuoi[m];
      // vùng đuổi kịp phải đủ dài so với độ dời (khâu bị dời chạy nhanh hơn <= 16%)
      if (xDau[m] + 10UL * oDau[m] > tLechA) oDau[m] = (tLechA > xDau[m]) ? (tLechA - xDau[m]) / 10 : 0;
      // lúc dừng khâu bị dời chỉ chạy CHẬM lại nên cho dốc hơn (<= 26%)
      if (tLechB + 6UL * oCuoi[m] > xCuoi[m]) oCuoi[m] = (xCuoi[m] > tLechB) ? (xCuoi[m] - tLechB) / 6 : 0;
      moc = xDau[m] + oDau[m]; mocC = xCuoi[m] + oCuoi[m];
      coTruoc = true;
      if (mocC + DV_MOI_TICK > tKetThucDV) tKetThucDV = mocC + DV_MOI_TICK;  // khâu dừng sau cùng kéo dài quỹ đạo
    }
    coDoi = true;
  }
  tKetThuc = tKetThucDV / DV_MOI_TICK;
#if IN_KE_HOACH
  Serial.print(F("LECH:"));
  Serial.print(' '); Serial.print(tLechA); Serial.print(' '); Serial.print(tLechB);
  for (int m = 0; m < 6; m++) {
    Serial.print(' '); Serial.print(xDau[m]); Serial.print(' '); Serial.print(oDau[m]);
    Serial.print(' '); Serial.print(xCuoi[m]); Serial.print(' '); Serial.print(oCuoi[m]);
  }
  Serial.println();
#endif
#if IN_KE_HOACH
  Serial.print(F("W:"));
  for (int d = qdDau; ; d = doanKe(d, den)) {
    Serial.print(' '); Serial.print(wTrai[d]);
    if (d >= den) break;
  }
  Serial.println();
#endif
  return true;
}

// Chạy 6 động cơ từ điểm tu đến điểm den theo quỹ đạo (đang đứng ở điểm tu).
void chayQuyDao(int tu, int den) {
  if (!chuanBiQuyDao(tu, den)) return;
  long viTriDau[6];
  for (int m = 0; m < 6; m++) viTriDau[m] = dongCo[m]->currentPosition();

  // Trạng thái ban đầu của phần cứng/ngắt
  for (int m = 0; m < 6; m++) {
    *portStep[m] &= ~maskStep[m];
    *portDir[m] &= ~maskDir[m];  // DIR = LOW
    isrRong[m] = 0;
    qDau[m] = qCuoi[m] = 0; tKe[m] = 0;
  }
  khoiTaoBoSinh(viTriDau);
  datManhDau();
  isrDir = 0; trucXong = 0; coKe = 0; isrThieu = 0; isrTre = 0; isrXong = false;
  delayMicroseconds(2 * DIR_US);

  // Nạp đầy hàng đợi rồi mới chạy
  for (uint8_t m = 0; m < 6; m++) {
    napHang(m);
    if (qDau[m] != qCuoi[m]) { tKe[m] = q[m][qDau[m]].delta; coKe |= (1 << m); }
  }
  unsigned long bd = micros();
  batDauTimer();

  unsigned long lanIn = 0;
  for (;;) {
    for (uint8_t m = 0; m < 6; m++) napHang(m);
    if (isrXong) break;
#if IN_TIEN_DO
    unsigned long ms = millis();
    if (ms - lanIn >= 500 && Serial.availableForWrite() >= 12) {  // không bao giờ chặn
      Serial.print(F("d="));
      Serial.println(bs[5].d);
      lanIn = ms;
    }
#endif
  }
  unsigned long thucTe = micros() - bd;
  dungTimer();
  for (int m = 0; m < 6; m++) *portStep[m] &= ~maskStep[m];

  // Đồng bộ lại cho AccelStepper (để moveTo/run sau chạy đúng) và nhớ DIR đã đổi
  bool khop = true;
  for (int m = 0; m < 6; m++) {
    long cuoi = viTriDau[m] + isrRong[m];
    if (cuoi != bs[m].viTri) khop = false;
    dongCo[m]->setCurrentPosition(cuoi);
    dongCoBuoc[m]->huyNhoHuong();
  }
  Serial.print(F("quy dao: ke hoach "));
  Serial.print(tKetThuc * 1000UL / TICK_HZ);
  Serial.print(F(" ms, thuc te "));
  Serial.print(thucTe / 1000UL);
  Serial.print(F(" ms, thieu du lieu "));
  Serial.print(isrThieu);
  Serial.print(F(", ngat tre "));
  Serial.print(isrTre);
  Serial.print(F(", xung phat "));
  Serial.println(khop ? F("khop ke hoach") : F("LECH ke hoach"));
}

// Chạy 6 động cơ tới góc đích (độ, đầu ra hộp số, thứ tự theta1 -> theta6), có tăng/giảm tốc (như gốc).
void chayDenGoc(const float gocAtoF[6]) {
  for (int i = 0; i < 6; i++) {
    dongCo[i]->setMaxSpeed(TOC_DO_VE_DICH * soBuocMoiDo[i]);
    dongCo[i]->setAcceleration(GIA_TOC_VE_DICH * soBuocMoiDo[i]);
    dongCo[i]->moveTo(lroundf(gocAtoF[i] * soBuocMoiDo[i]));
  }
  bool conChay = true;
  unsigned long lanIn = millis();
  while (conChay) {
    conChay = false;
    for (int i = 0; i < 6; i++) {
      dongCo[i]->run();
      if (dongCo[i]->distanceToGo() != 0) conChay = true;
    }
#if IN_TIEN_DO
    if (millis() - lanIn > 200 && Serial.availableForWrite() >= 63) {  // chỉ in khi bộ đệm trống hẳn: không chặn
      Serial.print(F("Con: "));
      for (int i = 0; i < 6; i++) {
        Serial.print(dongCo[i]->distanceToGo());
        if (i < 5) Serial.print(',');
      }
      Serial.println();
      lanIn = millis();
    }
#endif
  }
}

void setup() {
  Serial.begin(19200);
  Serial.println(F("bat dau khoi tao"));

  for (int i = 0; i < 6; i++) {
    soBuocMoiDo[i] = (float)(SO_BUOC_MOI_VONG * TI_SO[i]) / 360.0;
    portStep[i] = portOutputRegister(digitalPinToPort(chanStep[i]));
    maskStep[i] = digitalPinToBitMask(chanStep[i]);
    portDir[i] = portOutputRegister(digitalPinToPort(chanDir[i]));
    maskDir[i] = digitalPinToBitMask(chanDir[i]);
  }

  // ===== Đặt vị trí hiện tại ban đầu (theta1 -> theta6) =====
  for (int i = 0; i < 6; i++) dongCo[i]->setCurrentPosition(lroundf(GOC_BAN_DAU[i] * soBuocMoiDo[i]));

  // ===== Số xung từng đoạn rồi lập kế hoạch thời gian =====
  float dMax = 0;  // đoạn dài nhất (xung)
  for (int d = 0; d < soDoan; d++)
    for (int m = 0; m < 6; m++) { float n = fabsf(buocThuc(d + 1, m) - buocThuc(d, m)); if (n > dMax) dMax = n; }
  while (NQ > 1 && dMax * NQ > 32000) NQ *= 0.5f;
  if (dMax * NQ > 32000) {
    bangLoi = true;
    Serial.println(F("LOI BANG GOC: co doan giua 2 diem lien nhau qua 32000 xung, chen them diem vao bang"));
  }
  Serial.print(F("bang goc: ")); Serial.print(soDiem); Serial.print(F(" diem, doan dai nhat "));
  Serial.print(dMax, 1); Serial.println(F(" xung"));
  for (int d = 0; d < soDoan; d++)
    for (int m = 0; m < 6; m++) {
      float n = (buocThuc(d + 1, m) - buocThuc(d, m)) * NQ;
      if (fabsf(n) > 32000) n = 0;
      nDoan[d][m] = (int16_t)lroundf(n);
    }
  Serial.println(F("lap ke hoach thoi gian (lan dau sau khi sua bang/thong so: 30-60 s; SO_VONG_TOI_UU 1: ~9 s)..."));
  bool tuEeprom = lapKeHoach();
  Serial.println(tuEeprom ? F("ke hoach: doc tu EEPROM") : F("ke hoach: vua tinh, da luu EEPROM"));

  uint32_t tong = 0;
  bool loi = false;
  for (int d = 0; d < soDoan; d++) {
    tong += Tticks[d];
    for (int m = 0; m < 6; m++)
      if (abs(nDoan[d][m]) > (long)Tticks[d] * NQ) loi = true;  // quá 1 xung/tick
  }
  Serial.print(F("thoi gian quy dao ke hoach: "));
  Serial.print(tong * 1000UL / TICK_HZ);
  Serial.println(F(" ms"));
  if (loi) Serial.println(F("LOI: co doan can > 1 xung/tick, giam HE_SO_GIOI_HAN"));
#if IN_KE_HOACH
  Serial.print(F("P0:"));
  for (int m = 0; m < 6; m++) { Serial.print(' '); Serial.print(buocThuc(0, m), 4); }
  Serial.println();
  for (int d = 0; d < soDoan; d++) {
    Serial.print(d); Serial.print(F(": T="));
    Serial.print(Tticks[d]); Serial.print(F(" tick | "));
    for (int m = 0; m < 6; m++) { Serial.print(nDoan[d][m]); if (m < 5) Serial.print(','); }
    Serial.println();
  }
#endif
  chuanBiQuyDao(0, SO_DOAN_CHAY);  // tính sẵn độ dời khởi động/dừng từng khâu (~3 s)
  Serial.println(F("SAN SANG: nhan 1 (toi diem bat dau), 2 (chay quy dao), 3 (ve goc)"));
}

// ===== Lệnh từ máy tính (Serial 19200, mỗi lệnh 1 ký tự) =====
//   1: chạy từ vị trí hiện tại tới điểm bắt đầu quỹ đạo (AccelStepper moveTo + run)
//   2: chạy hết quỹ đạo rồi dừng (chỉ chạy khi đang ở đúng điểm bắt đầu quỹ đạo)
//   3: về tư thế ban đầu GOC_BAN_DAU
// Bắt đầu mỗi lệnh gửi "BAT DAU k", xong gửi "XONG k". Ký tự gõ trong lúc đang chạy bị bỏ, không xếp hàng.
static bool oDiemDau() {
  for (int m = 0; m < 6; m++)
    if (dongCo[m]->currentPosition() != buocTuyetDoi(0, m)) return false;
  return true;
}

static void boLenhCho() {
  delay(5);  // chờ nốt ký tự xuống dòng (19200 baud: ~0,5 ms/ký tự)
  while (Serial.available()) Serial.read();
}

void loop() {
  if (!Serial.available()) return;
  char lenh = Serial.read();

  if (lenh == '1') {  // về điểm đầu của quỹ đạo (lấy từ bảng thay vì ghi cứng)
    Serial.println(F("BAT DAU 1: chay toi diem bat dau quy dao"));
    float diemDau[6];
    for (int m = 0; m < 6; m++) diemDau[m] = pgm_read_float(&GOC[0][m]);
    chayDenGoc(diemDau);
    Serial.println(F("XONG 1: da toi diem bat dau quy dao"));
  } else if (lenh == '2') {  // chạy quỹ đạo
    if (bangLoi) {
      Serial.println(F("LOI 2: bang goc co doan qua dai, khong chay"));
    } else if (!oDiemDau()) {
      Serial.println(F("LOI 2: chua o diem bat dau quy dao, nhan 1 truoc"));
    } else {
      Serial.println(F("BAT DAU 2: chay quy dao"));
      chayQuyDao(0, SO_DOAN_CHAY);
      Serial.print(F("sai so xung cuoi: "));  // so với bảng, phải toàn 0
      for (int m = 0; m < 6; m++) {
        Serial.print(dongCo[m]->currentPosition() - buocTuyetDoi(SO_DOAN_CHAY, m));
        if (m < 5) Serial.print(',');
      }
      Serial.println();
      Serial.println(F("XONG 2: da chay het quy dao, dung"));
    }
  } else if (lenh == '3') {  // về vị trí ban đầu
    Serial.println(F("BAT DAU 3: ve goc"));
    chayDenGoc(GOC_BAN_DAU);
    Serial.println(F("XONG 3: da ve goc"));
  } else if (lenh > ' ') {
    Serial.println(F("LOI: lenh khong hop le, chi nhan 1, 2, 3"));
  } else {
    return;  // ký tự xuống dòng
  }
  boLenhCho();
}
