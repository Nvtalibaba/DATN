// v13.13 — Khóa race isrXong lúc nhận lệnh P tạm dừng trong chayQuyDao() & lenhR(), kiểm tra isrXong ngoài nhánh !tamDung, MAX_DOAN=128, napHang budget=8, lechKhau=0, Pause/Resume/Stop an toàn binary K/L, bảo vệ HEN_TOI_DA/HEN_TOI_THIEU + đồng bộ resumeRamp và bù đồng bộ tLich/tKe[0..5] khi Pause/Resume trong ISR Timer4 & khóa telemetry T khi đang tamDung/paused
// ROBOT 6 TRỤC - CHẠY QUỸ ĐẠO THỜI GIAN THỰC (Arduino Mega 2560 + AccelStepper)
//
// NẠP FILE NÀY XUỐNG ARDUINO MỘT LẦN DUY NHẤT. Từ đó mọi quỹ đạo (đường d gốc -> đầu quỹ đạo, quỹ đạo d1, đường d2 về gốc,
// chạy tay) do tinh_quy_dao.py (nút Realtime) gửi xuống qua cổng COM; không còn bảng góc nằm trong file này.
//
// Giữ nguyên động cơ phát xung đã có (xem mục A, C, D bên dưới): nội suy tuyến tính trong không gian khớp, mỗi đoạn các
// trục chạy tốc độ không đổi, 6 trục xuất phát và đến nơi cùng lúc, nối đoạn bằng parabol (LSPB) nên tốc độ liên tục.
//  A. ĐỘ CHÍNH XÁC. Vòng lặp chính tính sẵn THỜI ĐIỂM từng xung (mịn 0,5 us) theo đường lý tưởng, xếp vào hàng đợi từng
//     trục; NGẮT TIMER4 được hẹn đúng lúc xung kế tiếp, chung một đồng hồ cho 6 trục. Vị trí thật lệch đường lý tưởng
//     không quá nửa xung, không phụ thuộc loop(), Serial hay thời gian tính toán.
//  C. ÊM. LSPB nối các đoạn bằng parabol; khởi động và dừng từ trạng thái nghỉ cũng nối như vậy. Lúc bắt đầu, khâu 1 phát
//     xung đầu tiên trước, các khâu sau cách nhau ít nhất lechKhau giây; lúc dừng, ngược lại (robot cứng vững thấp).
//  D. Nội suy trên góc THỰC, chỉ làm tròn một lần lúc phát xung: không trôi, lệch bảng <= nửa xung.
//
// THAY ĐỔI so với bản nạp bảng góc: máy tính lập kế hoạch (thời gian từng đoạn, số xung, độ rộng vùng nối LSPB) và kiểm
// tra giới hạn tốc độ/gia tốc; Arduino chỉ nhận kế hoạch, kiểm lại một lần, rồi phát xung và báo vị trí về máy tính.
//
// ===== GIAO THỨC COM (250000 baud, 8N1, mỗi lệnh 1 dòng kết thúc \n; Arduino trả lời từng dòng) =====
//   ?                          -> INFO ...   thông số robot (xung/vòng, tỉ số, giới hạn, vị trí hiện tại, tư thế gốc)
//   P                          -> POS p1,...,p6     vị trí hiện tại (xung tuyệt đối)
//   B n NQ lech_ms p1 .. p6    mở nạp kế hoạch: n đoạn, hệ số mịn NQ, lệch khâu (ms), vị trí đầu (xung) -> OK B
//   S i T w n1 .. n6 *cs       đoạn i: T tick (1 tick = 50 us), w = nửa bề rộng vùng nối ở đầu đoạn (tick),
//                              n1..n6 = số xung có dấu x NQ; cs = (i+T+w+n1+..+n6) & 255 -> OK S i
//   Y n                        nạp nhanh n đoạn sau B: OK Y, tiếp theo đúng n*16 byte
//                              mỗi đoạn <T:u16,w:u16,n1..n6:i16> little endian + CRC16-CCITT little endian
//                              -> OK Y n; lỗi -> ERR Y. Có thể dùng S cũ nếu INFO không có fast=1.
//   U n ticks w p1..p6         mở kế hoạch truyền dần n đoạn; ticks=tổng T, w=vùng nối cuối -> OK U
//   K start count              xin ghi count đoạn liên tiếp vào vòng đệm: OK K start hoặc FULL K freed;
//                              sau OK gửi count*16 byte cùng CRC16 như Y -> OK K next. Có thể gửi K lúc G đang chạy.
//                              K chỉ ghi ô đã giải phóng; bộ sinh xung giữ tốc độ qua ranh giới gói.
//   E w cs                     kết thúc nạp: w = vùng nối cuối, cs = (n+w) & 255; kiểm kế hoạch, tính độ dời khởi động /
//                              dừng (vài giây, trả BUSY E trước) -> READY tong_ms
//   G                          chạy kế hoạch (chỉ khi đang đứng đúng vị trí đầu) -> BAT DAU G, T,ms,p1..p6 (25 Hz), DONE ...
//   M D p1..p6 w1..w6 *crc   d/d2: Python gửi đích xung, tổng tick và nửa thời gian tăng/giảm tốc từng khớp;
//                              chạy bằng Timer4 như G, trả BAT DAU G / T / DONE hoặc STOP.
//   J t1..t6 v1..v6 a1..a6     chạy tay tới vị trí tuyệt đối t (xung), tốc độ v (xung/s), gia tốc a (xung/s^2) -> BAT DAU J,
//                              J,ms,p1..p6 (25 Hz), XONG J thoi_gian_ms p1,..,p6 (STOP J cùng định dạng)
//   H                          xác nhận tư thế đang dừng là gốc (0,90,0,0,-90,0); chỉ dùng sau khi chỉnh tay -> OK H
//   X                          (gửi lúc đang chạy) dừng: kế hoạch dừng NGAY, chạy tay giảm tốc rồi dừng.
// Lỗi trả "ERR ..." và không đổi trạng thái.
#include <AccelStepper.h>
#include <limits.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <util/delay.h>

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
// Giới hạn tốc độ và gia tốc tại TRỤC ĐỘNG CƠ (trước hộp số), chung cho mọi động cơ và mọi chế độ (lệnh 1, 2, 3).
const float TOC_DO_DONG_CO_VONG_S = 10;           // vòng/s  (13 * 400 = 5200 xung/s)
const float GIA_TOC_DONG_CO_VONG_S2 = 3;         // vòng/s^2 (5200 xung/s^2)
const float XUNG_TOC_DO_MAX = TOC_DO_DONG_CO_VONG_S * SO_BUOC_MOI_VONG;      // xung/s
const float XUNG_GIA_TOC_MAX = GIA_TOC_DONG_CO_VONG_S2 * SO_BUOC_MOI_VONG;   // xung/s^2

// ===== Động cơ phát xung quỹ đạo (ngắt Timer4) =====
const unsigned long TICK_HZ = 20000UL;              // đơn vị thời gian của kế hoạch: 1 tick = 50 us
const float XUNG_TRAN_HZ = 10000.0;                 // trần tần số xung mỗi trục (yêu cầu dự án: tối đa 10 kHz)


// ===== Lập kế hoạch (do máy tính làm; các hằng số này phải khớp với INFO mà máy tính đọc về) =====
const float BIEN_AN_TOAN = 0.998;                   // dư địa cho làm tròn tick
#define MAX_DOAN 128                                // bộ đệm vòng 128 đoạn (~2 KiB); realtime nạp tiếp khi đang chạy
#define SO_DOAN_DAU 30                              // vùng dời khởi động/dừng: số đoạn đầu và đoạn cuối
#define IN_TIEN_DO 1                                // 1: gửi vị trí về máy tính khi đang chạy
#define IN_KE_HOACH 0                               // 1: in thời gian và độ dời từng khâu khi chuẩn bị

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

// ===== Kế hoạch nhận từ máy tính =====
float soBuocMoiDo[6];             // xung / 1 độ đầu ra hộp số (theo chỉ số động cơ: theta1 -> theta6)
static uint16_t soDoan = 0;       // số đoạn của kế hoạch hiện tại
float NQ = 32;                    // số xung của mỗi đoạn lưu dạng số nguyên x NQ
int16_t nDoan[MAX_DOAN][6];       // xung có dấu x NQ, từng đoạn, từng động cơ
uint16_t Tticks[MAX_DOAN];        // thời gian từng đoạn (tick)
uint16_t wTrai[MAX_DOAN + 1];     // nửa bề rộng vùng nối (tick) ở đầu mỗi đoạn; [soDoan] = điểm cuối
long viTriDauKH[6];               // vị trí tuyệt đối (xung) lúc bắt đầu kế hoạch
float lechKhau = 0.0;             // s, 0 = 6 khớp đồng bộ hoàn toàn không dời trễ giữa các điểm quỹ đạo
static bool khDangNap = false;    // đã nhận B, chưa nhận E
static bool khSanSang = false;    // nạp và kiểm xong, G chạy được
static bool khDaChuanBi = false;  // đã tính xong độ dời khởi động/dừng (chuanBiQuyDao)
static bool daSetGoc = false;     // sau mỗi lần bật/reset phải xác nhận gốc vật lý bằng lệnh H
static uint16_t khDaNhan = 0;     // số đoạn đã nhận
static bool khNapNhanh = false;
static uint16_t khNhanByte = 0, khCrc = 0xFFFF, khCrcNhan = 0;
static unsigned long khLastByteMs = 0;
static int16_t khLoiNhanh = -1;
static uint8_t khBlock[16];
static bool streamMode = false, streamRunning = false, streamWait = false;
static uint8_t streamLinkDetail = 0; // 1=CRC, 2=segment, 3=timeout, 4=header
static bool streamFault = false; // lỗi CRC/gói/timeout khi đang chạy: dừng thay vì cạn hàng đợi
static uint16_t streamQuantum = 1;
// Lệnh M: Python tính trước chuyển động nghỉ→nghỉ của d/d2 theo từng khớp.
// Mỗi khớp có thời gian tăng/giảm tốc riêng nhưng cùng mốc kết thúc.
static bool transferMode = false;
static uint32_t transferTotal, transferW[6], transferT[6];
static long transferN[6];
static uint16_t streamReceived = 0, streamBatch = 0, streamStart = 0;
static uint32_t streamTotalTicks = 0;
static uint32_t streamReceivedTicks = 0, streamBatchTicks = 0;
static uint16_t streamFinalW = 0;
static uint16_t segSlot(int d) { return (uint16_t)d % MAX_DOAN; }
static uint16_t segT(int d) { return Tticks[streamMode ? segSlot(d) : d]; }
static uint16_t segW(int d) {
  return streamMode && d == (int)soDoan ? streamFinalW : wTrai[streamMode ? segSlot(d) : d];
}
static int16_t segN(int d, uint8_t m) { return nDoan[streamMode ? segSlot(d) : d][m]; }
static void flushTelemetry();

// CRC16-CCITT giống Python, nhưng chỉ tra 2 nửa byte thay vì 8 vòng bit
// cho mỗi byte COM. Bảng ở flash, không chiếm SRAM quý giá của Mega.
static const uint16_t crcNuaByte[16] PROGMEM = {
  0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
  0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef
};
static uint16_t crcCapNhat(uint16_t crc, uint8_t byte) {
  uint8_t index = (uint8_t)((crc >> 12) ^ (byte >> 4)) & 0x0F;
  crc = (uint16_t)(crc << 4) ^ pgm_read_word(&crcNuaByte[index]);
  index = (uint8_t)((crc >> 12) ^ byte) & 0x0F;
  return (uint16_t)(crc << 4) ^ pgm_read_word(&crcNuaByte[index]);
}

static uint16_t docU16(const uint8_t* p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }

static void nhanByteNhanh(uint8_t byte) {
  khLastByteMs = millis();
  const uint16_t doDai = (streamMode ? streamBatch : soDoan) * 16U;
  if (khNhanByte < doDai) {
    khCrc = crcCapNhat(khCrc, byte);
    const uint8_t idx = khNhanByte & 15U;
    khBlock[idx] = byte;
    if (idx == 15U) {
      const uint16_t d = streamMode ? segSlot(streamStart + (khNhanByte >> 4)) : (khNhanByte >> 4);
      const uint16_t T = docU16(khBlock);
      const uint16_t w = docU16(khBlock + 2);
      if ((T == 0 || w > T) && khLoiNhanh < 0) khLoiNhanh = d;
      if (streamMode) streamBatchTicks += T;
      Tticks[d] = T; wTrai[d] = w;
      uint8_t offset = 4;
      for (uint8_t m = 0; m < 6; m++, offset += 2) {
        int16_t n = (int16_t)docU16(khBlock + offset);
        if ((n < -32000 || n > 32000) && khLoiNhanh < 0) khLoiNhanh = d;
        nDoan[d][m] = n;
      }
    }
  } else if (khNhanByte == doDai) khCrcNhan = byte;
  else khCrcNhan |= (uint16_t)byte << 8;
  khNhanByte++;
  if (khNhanByte == doDai + 2U) {
    khNapNhanh = false;
    if (streamMode && khCrcNhan == khCrc && khLoiNhanh < 0) {
      for (uint16_t k = 0; k < streamBatch; k++) {
        uint16_t d = streamStart + k;
        if (d > 0 && (uint32_t)segW(d - 1) + segW(d) > segT(d - 1)) khLoiNhanh = d;
        uint16_t segmentTicks = segT(d);
        uint64_t limitScaled = (uint64_t)(uint32_t)(XUNG_TOC_DO_MAX * 1.05f) * segmentTicks * streamQuantum;
        for (uint8_t m = 0; m < 6; m++) {
          int32_t pulse = segN(d, m);
          uint32_t magnitude = (uint32_t)(pulse < 0 ? -pulse : pulse);
          // n is int16, so magnitude * TICK_HZ fits in uint32; avoid six
          // 64-bit multiplications per segment during stream validation.
          if (segmentTicks > 0 && magnitude * (uint32_t)TICK_HZ > limitScaled) khLoiNhanh = d;
        }
      }
      if (streamStart + streamBatch == soDoan &&
          ((uint32_t)segW(soDoan - 1) + streamFinalW > segT(soDoan - 1) ||
           streamReceivedTicks + streamBatchTicks != streamTotalTicks)) khLoiNhanh = soDoan - 1;
    }
    if (streamMode) flushTelemetry();
    if (khCrcNhan != khCrc || khLoiNhanh >= 0) {
      if (!streamMode) khDangNap = khSanSang = false;
      if (streamRunning) { streamFault = true; streamLinkDetail = khCrcNhan != khCrc ? 1 : 2; }
      Serial.print(streamMode ? F("ERR K ") : F("ERR Y "));
      if (khCrcNhan != khCrc) Serial.println(F("CRC"));
      else Serial.println(khLoiNhanh);
    } else {
      if (streamMode) {
        streamReceivedTicks += streamBatchTicks;
        streamReceived += streamBatch;
        Serial.print(F("OK K ")); Serial.println(streamReceived);
      } else {
        khDaNhan = soDoan;
        Serial.print(F("OK Y ")); Serial.println(soDoan);
      }
    }
  }
}

static long gocXung(int i) { return lroundf(GOC_BAN_DAU[i] * soBuocMoiDo[i]); }  // tư thế gốc, xung tuyệt đối

// Đoạn có chuyển động kế tiếp sau d (bỏ đoạn T = 0); trả về den nếu hết
static int doanKe(int d, int den) {
  for (d++; d < den && segT(d) == 0; d++) {}
  return d;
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
const uint8_t SO_SK = 128;  // độ sâu hàng đợi mỗi trục, lũy thừa của 2
static volatile SuKien q[6][SO_SK];
static volatile uint8_t qDau[6], qCuoi[6];
// Các biến dưới đây chỉ ngắt dùng sau khi timer chạy (vòng lặp chính chỉ ghi trước khi bật timer)
static uint32_t tKe[6];          // thời điểm sự kiện đầu hàng (hoặc sự kiện vừa xử lý nếu hàng rỗng)
static uint8_t coKe = 0;         // bit m: trục m có sự kiện đang chờ
static uint8_t dKe = 0;          // các trục có sự kiện tới hạn ở lần ngắt đã hẹn
static uint8_t mKe = 0;          // trong đó: các trục phát xung
static uint8_t mXuong = 0;       // các trục đang ở mức STEP HIGH chờ TIMER4_COMPB hạ xung
static uint8_t doiKe = 0;        // trong đó: các trục phải đổi DIR trước
static uint32_t tLich;           // thời điểm đã hẹn cho lần ngắt kế
static uint8_t isrDir = 0;       // trạng thái DIR (bit m = HIGH) sau các xung đã hẹn
static volatile uint8_t trucXong = 0;  // bit m: trục m đã xếp hết sự kiện
static volatile bool isrXong = false;
volatile uint16_t isrThieu = 0;  // số lần hết dữ liệu giữa chừng (phải = 0)
volatile uint8_t isrThieuMask = 0; // bit khớp bị cạn hàng đợi, để chẩn đoán STOP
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
    else { coKe &= ~(1 << (i)); if (!(xg & (1 << (i)))) { isrThieu++; isrThieuMask |= (1 << (i)); } } \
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

static uint8_t savedTCCR4B = _BV(CS41);
static uint16_t pauseRampStep = 0;
static volatile uint8_t resumeRamp = 0;

// Hẹn lần ngắt kế tại sự kiện sớm nhất và đánh dấu sẵn các trục tới hạn (gộp các sự kiện cách nhau <= GOP_DV)
static inline void henKe(uint32_t now) __attribute__((always_inline));
static inline void henKe(uint32_t now) {
  uint32_t ke = now + (coKe ? HEN_TOI_DA : 2000);  // không có sự kiện (thiếu dữ liệu): 1 ms xem lại
  LAY_MIN(0); LAY_MIN(1); LAY_MIN(2); LAY_MIN(3); LAY_MIN(4); LAY_MIN(5);
  uint32_t hienTai = now + (uint16_t)(TCNT4 - (uint16_t)now);  // thời điểm thật (16 bit của timer)
  uint16_t minGap = HEN_TOI_THIEU;
  if (resumeRamp > 0) {
    minGap = (uint16_t)(HEN_TOI_THIEU * (uint16_t)(resumeRamp + 1U));
    resumeRamp--;
  }
  if ((int32_t)(ke - hienTai) < (int32_t)minGap) { ke = hienTai + minGap; isrTre++; }
  uint16_t tc = TCNT4;
  if ((int16_t)((uint16_t)ke - tc) < (int16_t)minGap) {
    uint16_t moi = (uint16_t)(tc + minGap);
    ke += (uint16_t)(moi - (uint16_t)ke);
    isrTre++;
  }
  uint32_t han = ke + GOP_DV;
  uint8_t d = 0, m = 0, doi = 0;
  DANH_DAU(0); DANH_DAU(1); DANH_DAU(2); DANH_DAU(3); DANH_DAU(4); DANH_DAU(5);
  if (doi && !mXuong) {
    DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
    doi = 0;
  }
  dKe = d; mKe = m; doiKe = doi;
  OCR4A = (uint16_t)ke;
  tLich = ke;
}

static inline void xoaCoSoSanhTimer4() __attribute__((always_inline));
static inline void xoaCoSoSanhTimer4() {
  (*(volatile uint8_t*)0x39) = _BV(OCF4A) | _BV(OCF4B);
}
static inline void xoaCoSoSanhTimer4B() __attribute__((always_inline));
static inline void xoaCoSoSanhTimer4B() {
  (*(volatile uint8_t*)0x39) = _BV(OCF4B);
}

ISR(TIMER4_COMPB_vect) {
  uint8_t mX = mXuong;
  if (mX) {
    XUNG_XUONG(0); XUNG_XUONG(1); XUNG_XUONG(2); XUNG_XUONG(3); XUNG_XUONG(4); XUNG_XUONG(5);
    mXuong = 0;
  }
  uint8_t doi = doiKe;
  if (doi) {
    DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
    doiKe = 0;
  }
  TIMSK4 &= ~_BV(OCIE4B);
}

ISR(TIMER4_COMPA_vect) {
  if (mXuong) {
    uint8_t mX = mXuong;
    XUNG_XUONG(0); XUNG_XUONG(1); XUNG_XUONG(2); XUNG_XUONG(3); XUNG_XUONG(4); XUNG_XUONG(5);
    mXuong = 0;
    TIMSK4 &= ~_BV(OCIE4B);
    xoaCoSoSanhTimer4B();
    uint8_t doi = doiKe;
    if (doi) {
      DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
      doiKe = 0;
    }
    uint16_t waitDv = doi ? (uint16_t)((2 * DIR_US > KHOANG_MIN_DV) ? (2 * DIR_US) : KHOANG_MIN_DV) : (uint16_t)KHOANG_MIN_DV;
    uint16_t newOcr = (uint16_t)(TCNT4 + waitDv);
    OCR4A = newOcr;
    tLich += (uint32_t)(uint16_t)(newOcr - (uint16_t)tLich);
    return;
  }
  // 1. Phát xung NGAY khi vào ngắt (DIR đã được đổi trước từ henKe hoặc sau XUNG_XUONG ở COMPB)
  uint8_t mX = mKe, doi = doiKe;
  if (doi) {
    DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
    doiKe = 0;
  }
  if (mX) {
    XUNG_LEN(0); XUNG_LEN(1); XUNG_LEN(2); XUNG_LEN(3); XUNG_LEN(4); XUNG_LEN(5);
    mXuong = mX;
    OCR4B = TCNT4 + (uint16_t)(2 * XUNG_RONG_US);
    xoaCoSoSanhTimer4B();
    TIMSK4 |= _BV(OCIE4B);
  }
  // 2. Trong lúc xung đang ở mức cao: bỏ các sự kiện vừa xử lý khỏi hàng đợi, lấy sự kiện kế của từng trục
  uint8_t d = dKe, xg = trucXong;
  LAY_SK(0); LAY_SK(1); LAY_SK(2); LAY_SK(3); LAY_SK(4); LAY_SK(5);
  if (coKe == 0 && xg == 0x3F) {  // hết quỹ đạo: để COMPB tự hạ xung cuối nếu còn mXuong
    isrXong = true;
    TIMSK4 &= ~_BV(OCIE4A);
    return;
  }
  // 3. Hẹn lần sau
  henKe(tLich);
}

static void thucHienTamDungTimer4() {
  // Dốc giảm tốc mềm Timer4 (pauseRampStep) trước khi đóng TCCR4B để tránh giật bước cơ khí
  for (uint8_t rStep = 1; rStep <= 4; rStep++) {
    pauseRampStep = (uint16_t)(rStep * 120U);
    noInterrupts();
    if (!isrXong && (TIMSK4 & _BV(OCIE4A))) {
      uint16_t curOcr = OCR4A;
      uint16_t nowCnt = TCNT4;
      int16_t curDiff = (int16_t)(curOcr - nowCnt);
      if (curDiff < (int16_t)HEN_TOI_THIEU) {
        curOcr = (uint16_t)(nowCnt + HEN_TOI_THIEU);
      }
      uint16_t rem = (uint16_t)(curOcr - nowCnt);
      uint16_t nextRem = (rem <= (uint16_t)(HEN_TOI_DA - pauseRampStep))
                           ? (uint16_t)(rem + pauseRampStep)
                           : (uint16_t)HEN_TOI_DA;
      if (nextRem < (uint16_t)HEN_TOI_THIEU) {
        nextRem = (uint16_t)HEN_TOI_THIEU;
      }
      uint16_t nextOcr = (uint16_t)(nowCnt + nextRem);
      OCR4A = nextOcr;
      uint32_t deltaTich = (uint32_t)(uint16_t)(nextOcr - (uint16_t)tLich);
      tLich += deltaTich;
      for (uint8_t m = 0; m < 6; m++) {
        tKe[m] += deltaTich;
      }
    }
    interrupts();
    delayMicroseconds(200);
  }
  noInterrupts();
  uint8_t mX = mXuong;
  if (mX) {
    XUNG_XUONG(0); XUNG_XUONG(1); XUNG_XUONG(2); XUNG_XUONG(3); XUNG_XUONG(4); XUNG_XUONG(5);
    mXuong = 0;
  }
  uint8_t doi = doiKe;
  if (doi) {
    DAT_DIR(0); DAT_DIR(1); DAT_DIR(2); DAT_DIR(3); DAT_DIR(4); DAT_DIR(5);
    doiKe = 0;
  }
  uint8_t cs = (uint8_t)(TCCR4B & (_BV(CS42) | _BV(CS41) | _BV(CS40)));
  if (cs != 0) savedTCCR4B = cs;
  TCCR4B &= (uint8_t)~(_BV(CS42) | _BV(CS41) | _BV(CS40));
  TIMSK4 &= (uint8_t)~(_BV(OCIE4A) | _BV(OCIE4B));
  xoaCoSoSanhTimer4();
  interrupts();
}

static void thucHienTiepTucTimer4() {
  noInterrupts();
  uint8_t cs = savedTCCR4B ? savedTCCR4B : (uint8_t)_BV(CS41);
  if (!isrXong) {
    resumeRamp = 3;
    uint16_t softLead = (uint16_t)(KHOANG_MIN_DV * 4U);
    uint16_t nowCnt = TCNT4;
    if ((int16_t)(OCR4A - nowCnt) < (int16_t)softLead) {
      uint16_t newOcr = (uint16_t)(nowCnt + softLead);
      OCR4A = newOcr;
      uint32_t deltaTich = (uint32_t)(uint16_t)(newOcr - (uint16_t)tLich);
      tLich += deltaTich;
      for (uint8_t m = 0; m < 6; m++) {
        tKe[m] += deltaTich;
      }
    }
    xoaCoSoSanhTimer4();
    TIMSK4 |= _BV(OCIE4A);
  }
  TCCR4B &= (uint8_t)~(_BV(CS42) | _BV(CS41) | _BV(CS40));
  TCCR4B |= cs;
  interrupts();
}

static void batDauTimer() {
  noInterrupts();
  TCCR4A = 0;
  TCCR4B = 0;
  savedTCCR4B = _BV(CS41);
  mXuong = 0;
  // The previous J/R move can leave DIR high. The software direction mask
  // is reset below, so reset the physical pins as well; otherwise the first
  // negative pulses are counted negative but can move the motor positive.
  for (uint8_t m = 0; m < 6; m++) {
    *portStep[m] &= ~maskStep[m];
    *portDir[m] &= ~maskDir[m];
  }
  delayMicroseconds(DIR_US);
  TCNT4 = 0;                       // thời điểm 0 của quỹ đạo
  isrDir = 0;
  henKe(0);
  xoaCoSoSanhTimer4();
  TIMSK4 = _BV(OCIE4A);
  TCCR4B = _BV(CS41);              // chế độ thường, chia 8: 2 MHz, đếm tự do
  interrupts();
}

static void dungTimer() {
  noInterrupts();
  TIMSK4 &= ~(_BV(OCIE4A) | _BV(OCIE4B));
  xoaCoSoSanhTimer4();
  if (mXuong) {
    uint8_t mX = mXuong;
    XUNG_XUONG(0); XUNG_XUONG(1); XUNG_XUONG(2); XUNG_XUONG(3); XUNG_XUONG(4); XUNG_XUONG(5);
    mXuong = 0;
  }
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
  uint32_t dur;      // độ dài mảnh (tick); M có thể dài hơn 65535 tick
  float x0, v0, a, tau, invV0, v0Sq, twoA, invA;
  float tz;          // thời điểm tốc độ đổi dấu trong mảnh (nếu a != 0)
  float goc;         // vị trí đầu đoạn (xung, chưa làm tròn) = viTri0 + cumQ / NQ
  long viTri0;       // vị trí đầu kế hoạch (xung)
  long cumQ;         // tổng xung x NQ của các đoạn đã qua
  long viTri;        // vị trí hiện tại (xung tuyệt đối)
  uint32_t tCuoi;    // thời điểm (0,5 us) của xung gần nhất
  uint32_t tDaXep;   // thời điểm (0,5 us) của sự kiện cuối đã vào hàng đợi
  bool xong;         // đã sinh hết xung
  bool cho;          // có sự kiện đang chờ xếp
  uint32_t tickCho;
  uint8_t coCho;
};
static BoSinh bs[6];
static unsigned long generatorStartUs = 0;
static uint32_t maxRefillUs[6], maxServiceGapUs[6], lastServiceUs[6];
static uint32_t maxLoopUs = 0;


static int qdTu, qdDen, qdDau, qdCuoi;  // khoảng đoạn; đoạn có chuyển động đầu tiên/cuối cùng
static uint32_t tKetThuc;               // tick kết thúc quỹ đạo
static uint32_t tKetThucDV;             // như trên, đơn vị 0,5 us
static unsigned long thoiGianKeHoachMs() {
  // Chia trước khi nhân để không tràn uint32_t khi kế hoạch dài hơn 214 s.
  return (tKetThuc / TICK_HZ) * 1000UL +
         ((tKetThuc % TICK_HZ) * 1000UL) / TICK_HZ;
}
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
    g.viTri0 = viTriDau[m]; g.cumQ = 0;
    g.tBD = 0; g.tCuoi = 0; g.tDaXep = 0;
    g.xong = false; g.cho = false;
    g.manh = 2;  // đoạn đứng yên trước quỹ đạo chỉ có mảnh "ra"
    g.d = -1;
    g.goc = (float)viTriDau[m];
  }
}
static void datManhDau() { for (uint8_t m = 0; m < 6; m++) datManh(bs[m], m); }

static float tocDo(int d, uint8_t m) {  // xung/tick, đoạn đứng yên = 0
  if (d < 0 || d >= qdDen) return 0.0f;
  if (transferMode) return (float)transferN[m] / (float)transferT[m];
  return segN(d, m) * (1.0f / NQ) / segT(d);
}

// Đặt tham số mảnh hiện tại của trục m
static void datManh(BoSinh& g, uint8_t m) {
  int d = g.d;
  uint32_t T, wL, wR;
  int p, q2;
  if (d < 0) {                 // đứng yên trước quỹ đạo: chỉ có phần "ra" dài w đầu
    T = transferMode ? transferW[m] : segW(qdDau); wL = 0; wR = T; p = -1; q2 = qdDau;
  } else if (d >= qdDen) {     // đứng yên sau quỹ đạo: chỉ có phần "vào" dài w cuối
    T = transferMode ? transferW[m] : segW(qdDen); wL = T; wR = 0; p = qdCuoi; q2 = qdDen;
  } else {
    T = transferMode ? transferT[m] : segT(d);
    wL = transferMode ? transferW[m] : segW(d);
    q2 = doanKe(d, qdDen);
    wR = transferMode ? transferW[m] : segW(q2);
    p = -1;
    for (int k = d - 1; k >= qdTu; k--) if (segT(k)) { p = k; break; }
  }
  // The C2 host planner fills every segment with two blend halves.
  // Its cruise piece has zero duration. No pulse can belong to that piece;
  // skip its velocity divisions and coefficient preparation entirely.
  if (g.manh == 1 && T == wL + wR) {
    g.dur = 0; g.tau = 0;
    return;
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
  g.invA = g.a != 0 ? 1.0f / g.a : 0;
  g.tz = -g.v0 * g.invA;
  g.invV0 = (g.a == 0 && g.v0 != 0) ? 1.0f / g.v0 : 0;
  g.v0Sq = g.v0 * g.v0;
  g.twoA = 2.0f * g.a;
  g.tau = 0;
}

// Sang mảnh kế; false nếu hết quỹ đạo
static bool manhKe(BoSinh& g, uint8_t m) {
  if (streamMode && g.manh == 2) {
    int next = g.d < 0 ? 0 : g.d + 1;
    // datManh của đoạn tiếp theo cần cả vùng nối ở đầu đoạn sau nó.
    if (next < qdDen - 1 && next + 1 >= (int)streamReceived) {
      streamWait = true;
      return false;
    }
  }
  g.tBD += g.dur;
  if (++g.manh <= 2) { datManh(g, m); return true; }
  g.manh = 0;
  if (g.d < 0) g.d = qdDau;
  else if (g.d >= qdDen) return false;
  else { g.cumQ += transferMode ? transferN[m] : segN(g.d, m); g.d = doanKe(g.d, qdDen); }
  g.goc = (float)g.viTri0 + (float)g.cumQ / NQ;
  datManh(g, m);
  return true;
}

// Tìm xung kế tiếp của trục m: thời điểm x(tau) vượt mốc nửa xung kế bên (làm tròn gần nhất). false nếu hết.
static bool xungKeTiep(BoSinh& g, uint8_t m, uint32_t& tick, bool& duong) {
  // A stationary/slow axis may cross hundreds of pieces before its next pulse.
  // Yield without marking the axis finished; napHang resumes this state next turn.
  uint8_t pieces = 0;
  for (;;) {
    if (g.tau >= g.dur) {
      if (streamRunning && pieces++ >= 8) {
        streamWait = true;
        return false;
      }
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
      float tc;
      if (g.a == 0) {
        // Mảnh đều: giải x = x0 + v*t bằng phép nhân, không gọi sqrtf cho từng xung.
        tc = c * g.invV0;
      } else {
        float D = g.v0Sq + g.twoA * c;
        if (D < 0) { g.tau = tEnd; continue; }  // không chạm mốc
        float r = sqrtf(D) * s;                 // tốc độ tại mốc có dấu s
        tc = (g.v0 * s > 0) ? 2.0f * c / (g.v0 + r) : (r - g.v0) * g.invA;
      }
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
  // Queue occupancy is not a time horizon: a slow axis can have very few
  // events covering seconds. Do not spend CPU generating that distant future.
  if (streamRunning) {
    uint32_t nowDV = (uint32_t)(micros() - generatorStartUs) * 2UL;
    if ((int32_t)(g.tDaXep - nowDV) > 160000L) return; // already >80 ms ahead
  }
  // Khi chạy, nạp tối đa 8 sự kiện mỗi lượt cho khớp đang gần cạn nhất để hàng đợi
  // 128 ô không bao giờ bị đói xung khi chuyển qua các đoạn ngắn liên tiếp của d1/d2.
  uint8_t budget = streamRunning ? 8 : 255;
  while (budget--) {
    uint8_t ke = (qCuoi[m] + 1) & (SO_SK - 1);
    if (ke == qDau[m]) return;  // đầy
    if (!g.cho) {
      if (g.xong) return;
      uint32_t t;
      bool duong;
      if (xungKeTiep(g, m, t, duong)) {
        g.tickCho = t; g.coCho = SK_XUNG | (duong ? SK_DUONG : 0);
      } else {
        if (streamWait) {
          streamWait = false;
          // All pieces traversed so far contain no further rounded pulse.
          // Publish a wait up to that proven boundary, not an empty queue.
          // stream U uses lechKhau=0, so this is the same clock as pulse events.
          uint32_t safeUntil = (g.tBD + g.dur) * DV_MOI_TICK;
          if (safeUntil <= g.tDaXep) return;
          g.tickCho = safeUntil; g.coCho = 0;
        } else {
        g.xong = true;  // chờ tới hết quỹ đạo để mọi trục cùng kết thúc
        if (g.tDaXep >= tKetThucDV) { trucXong |= (1 << m); return; }
        g.tickCho = tKetThucDV; g.coCho = 0;
        }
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
    // Publish the final event and completion flag together: the ISR must not
    // consume the final wait event before seeing that this axis is finished.
    bool finished = !g.cho && g.xong;
    noInterrupts();
    if (finished) trucXong |= (1 << m);
    qCuoi[m] = ke;
    interrupts();
    if (finished) return;
  }
}

static void napHangMeasured(uint8_t m) {
  unsigned long started = micros();
  uint32_t gap = started - lastServiceUs[m];
  if (gap > maxServiceGapUs[m]) maxServiceGapUs[m] = gap;
  lastServiceUs[m] = started;
  napHang(m);
  uint32_t elapsed = micros() - started;
  if (elapsed > maxRefillUs[m]) maxRefillUs[m] = elapsed;
}

static uint8_t nextServiceAxis = 0;
static void refillNextAxis() {
  uint8_t chosen = 255;
  uint32_t earliest = 0xFFFFFFFFUL;
  uint8_t m = nextServiceAxis;
  for (uint8_t j = 0; j < 6; j++) {
    if (!(trucXong & (1 << m)) &&
        ((qCuoi[m] + 1) & (SO_SK - 1)) != qDau[m] &&
        (chosen == 255 || bs[m].tDaXep < earliest)) {
      earliest = bs[m].tDaXep;
      chosen = m;
    }
    if (++m == 6) m = 0;
  }
  if (chosen != 255) {
    nextServiceAxis = chosen + 1;
    if (nextServiceAxis == 6) nextServiceAxis = 0;
    napHangMeasured(chosen);
  }
}

// Chuẩn bị quỹ đạo từ điểm tu đến den: vùng nối, tổng thời gian, độ dời khởi động/dừng từng khâu (lượt chạy thử ~3 s).
// Tính một lần cho mỗi kế hoạch (lệnh E); lệnh G dùng lại.
// false nếu không có chuyển động.
static bool chuanBiQuyDao(int tu, int den) {
  if (khDaChuanBi) return qdCuoi >= 0;
  if (transferMode) {
    qdTu = qdDau = qdCuoi = 0; qdDen = 1;
    tKetThuc = transferTotal;
    tKetThucDV = tKetThuc * DV_MOI_TICK;
    coDoi = false; khDaChuanBi = true;
    return true;
  }
  if (streamMode) {
    // Kế hoạch tổng và vùng nối cuối đã được PC kiểm trước; không quét các
    // đoạn chưa truyền. Realtime hiện dùng lechKhau=0.
    if (streamReceived < (soDoan > 1 ? 2 : 1)) return false;
    qdTu = tu; qdDen = den; qdDau = 0; qdCuoi = den - 1;
    tKetThuc = streamTotalTicks + segW(0) + streamFinalW;
    if (tKetThuc > 40000000UL) return false;
    tKetThucDV = tKetThuc * DV_MOI_TICK;
    coDoi = false; khDaChuanBi = true;
    return true;
  }
  khDaChuanBi = true;
  qdTu = tu; qdDen = den;
  qdDau = doanKe(tu - 1, den);
  qdCuoi = -1;
  for (int k = den - 1; k >= tu; k--) if (Tticks[k]) { qdCuoi = k; break; }
  if (qdCuoi < 0) return false;  // không có chuyển động

  // Vùng nối tại mỗi điểm và tổng thời gian
  tKetThuc = 0;
  for (int d = qdDau, p = -1; ; p = d, d = doanKe(d, den)) {
    uint16_t w = wTrai[d];  // do máy tính tính (cùng công thức tinhW của bản cũ); ở đây chỉ chặn an toàn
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
  for (int m = 0; m < 6; m++) { viTriDau[m] = viTriDauKH[m]; oDau[m] = oCuoi[m] = 0; }
  if (lechKhau > 0) {
    khoiTaoBoSinh(viTriDau);
    datManhDau();
    for (uint8_t m = 0; m < 6; m++) {
      uint32_t t;
      bool duong, co = false;
      while (xungKeTiep(bs[m], m, t, duong)) { if (!co) { xDau[m] = t; co = true; } xCuoi[m] = t; }
      if (!co) { xDau[m] = 0xFFFFFFFFUL; xCuoi[m] = 0; }  // khâu không chạy: bỏ qua khi xếp thứ tự
    }
    const uint32_t L = (uint32_t)(lechKhau * TICK_HZ * DV_MOI_TICK);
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

// ===== Gửi vị trí về máy tính khi đang chạy (không chặn) =====
// Dòng "T,ms,p1,..,p6" (kế hoạch) hoặc "J,ms,p1,..,p6" (chạy tay); p = vị trí tuyệt đối (xung). Dòng được dựng sẵn
// trong tb[] rồi đẩy dần vào bộ đệm TX khi còn chỗ, nên không bao giờ làm trễ vòng nạp hàng đợi xung.
static char tb[88];
static uint8_t tbLen = 0, tbPos = 0;
static unsigned long tbLan = 0;

static char* themSo(char* s, long v) {
  ltoa(v, s, 10);
  while (*s) s++;
  return s;
}

static void tbDay() {
  // Đẩy tối đa phần TX đang trống trong một lần; không chờ UART và nhường CPU
  // cho napHang()/bộ sinh thời điểm xung.
  int freeBytes = Serial.availableForWrite();
  if (freeBytes <= 0 || tbPos >= tbLen) return;
  uint8_t remain = tbLen - tbPos;
  uint8_t count = remain < freeBytes ? remain : (uint8_t)freeBytes;
  tbPos += Serial.write((const uint8_t*)tb + tbPos, count);
}
static bool denMocTuXa(unsigned long ms) {
  return tbPos >= tbLen && (tbLan == 0 || ms - tbLan >= 40);
}
static void flushTelemetry() {
  while (tbPos < tbLen) {
    // ACK K không được chen vào giữa dòng T đang gửi dở. Trong lúc UART
    // chờ chỗ trống, vẫn nuôi hàng đợi xung để không bỏ lỡ Timer4.
    // Drain TX first. ACK handling must not force six expensive refills
    // when the telemetry already fits in the UART transmit buffer.
    tbDay();
    if (tbPos < tbLen && streamRunning) refillNextAxis();
  }
}

static void doTuXa(char loai, const long p[6], unsigned long ms) {
  tbDay();
  if (tbPos < tbLen) return;                  // dòng trước chưa gửi hết
  if (ms - tbLan < 40 && tbLan != 0) return;  // 25 lần/s
  tbLan = ms ? ms : 1;
  char* s = tb;
  *s++ = loai; *s++ = ',';
  s = themSo(s, (long)ms);
  for (uint8_t i = 0; i < 6; i++) { *s++ = ','; s = themSo(s, p[i]); }
  *s++ = '\n';
  tbLen = (uint8_t)(s - tb);
  tbPos = 0;
  tbDay();
}

// Chạy 6 động cơ theo kế hoạch đã nạp (đang đứng ở viTriDauKH). Gửi vị trí về máy tính 25 lần/s.
// Trả về false nếu bị lệnh X dừng giữa chừng.
static void lenhK(char* s);
/*
static void chayQuyDao() {
#if IN_TIEN_DO
  if (!tamDung) { tbDay(); }
#endif
}
*/
static bool chayQuyDao(int tu, int den, unsigned long& thucTe, bool& khop) {
  chuanBiQuyDao(tu, den);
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
  streamWait = false;
  isrDir = 0; trucXong = 0; coKe = 0; isrThieu = 0; isrThieuMask = 0; isrTre = 0; isrXong = false;
  delayMicroseconds(2 * DIR_US);

  // Nạp đầy hàng đợi rồi mới chạy
  for (uint8_t m = 0; m < 6; m++) {
    napHang(m);
    if (qDau[m] != qCuoi[m]) { tKe[m] = q[m][qDau[m]].delta; coKe |= (1 << m); }
  }
  unsigned long bd = micros();
  generatorStartUs = bd;
  maxLoopUs = 0;
  for (uint8_t m = 0; m < 6; m++) {
    maxRefillUs[m] = maxServiceGapUs[m] = 0; lastServiceUs[m] = bd;
  }
  batDauTimer();

  bool huy = false, tamDung = false;
  unsigned long tBatDauTamDungUs = 0;
  char streamLine[48]; uint8_t streamLineLen = 0;
  streamRunning = streamMode;
  tbLen = tbPos = 0;
  tbLan = 0;
  nextServiceAxis = 0;
  unsigned long lastLoopUs = bd;
  for (;;) {
    unsigned long loopNow = micros();
    if (!tamDung) {
      uint32_t loopGap = loopNow - lastLoopUs;
      if (loopGap > maxLoopUs) maxLoopUs = loopGap;
      lastLoopUs = loopNow;
      // Re-evaluate urgency after EACH event; a fast axis can be selected
      // repeatedly instead of waiting for five other axes to finish a batch.
      refillNextAxis();
      if (isrThieu) huy = true;  // mất lịch xung: dừng, không nối tiếp bằng mốc đã trễ
    } else {
      lastLoopUs = loopNow;
    }
    if (isrXong) break;
    // Nạp tối đa 32 byte UART mỗi vòng để nhận trọn gói K nhanh hơn mà vẫn giữ hàng đợi xung đầy.
    uint8_t serialBudget = 32;
    while (serialBudget-- && Serial.available()) {
      char c = Serial.read();
      if (streamMode && khNapNhanh) {
        nhanByteNhanh((uint8_t)c);
        continue;
      }
      if (!streamMode) {
        if (c == 'X') huy = true;
        else if (c == 'P' && !tamDung && !isrXong) {
          thucHienTamDungTimer4(); /* TCCR4B = 0; */
          if (!isrXong) {
            tamDung = true; tBatDauTamDungUs = micros();
            Serial.println(F("OK PAUSE"));
          }
        } else if (c == 'C' && tamDung) {
          uint32_t dtPause = micros() - tBatDauTamDungUs;
          bd += dtPause; generatorStartUs += dtPause;
          for (uint8_t m = 0; m < 6; m++) lastServiceUs[m] += dtPause;
          tamDung = false;
          thucHienTiepTucTimer4();
          Serial.println(F("OK RESUME"));
        }
        continue;
      }
      if (c == '\n' || c == '\r') {
        if (streamLineLen) {
          streamLine[streamLineLen] = 0;
          if (streamLine[0] == 'X') huy = true;
          else if (streamLine[0] == 'P' && !tamDung && !isrXong) {
            thucHienTamDungTimer4(); /* TCCR4B = 0; */
            if (!isrXong) {
              tamDung = true; tBatDauTamDungUs = micros();
              Serial.println(F("OK PAUSE"));
            }
          } else if (streamLine[0] == 'C' && tamDung) {
            uint32_t dtPause = micros() - tBatDauTamDungUs;
            bd += dtPause; generatorStartUs += dtPause;
            if (khLastByteMs) khLastByteMs = millis();
            for (uint8_t m = 0; m < 6; m++) lastServiceUs[m] += dtPause;
            tamDung = false;
            thucHienTiepTucTimer4();
            Serial.println(F("OK RESUME"));
          }
          else if (streamLine[0] == 'K' && streamLine[1] == ' ') lenhK(streamLine + 2);
          streamLineLen = 0;
        }
      } else if (streamLineLen < sizeof(streamLine) - 1) streamLine[streamLineLen++] = c;
      else streamLineLen = 0;
    }
    if (streamMode && khNapNhanh && millis() - khLastByteMs > 500UL) {
      khNapNhanh = false;
      streamFault = true;
      streamLinkDetail = 3;
    }
    if (streamFault) huy = true;
    if (huy) break;
#if IN_TIEN_DO
    if (!tamDung) {
      unsigned long telemetryMs = (micros() - bd) / 1000UL;
      if (denMocTuXa(telemetryMs)) {
        long p[6];
        noInterrupts();
        for (uint8_t m = 0; m < 6; m++) p[m] = isrRong[m];
        interrupts();
        for (uint8_t m = 0; m < 6; m++) p[m] += viTriDau[m];
        doTuXa('T', p, telemetryMs);
      } else {
        tbDay();
      }
    } else {
      tbDay();
    }
#endif
  }
  thucTe = micros() - bd;
  streamRunning = false;
  dungTimer();
  for (int m = 0; m < 6; m++) *portStep[m] &= ~maskStep[m];
  while (tbPos < tbLen) tbDay();  // tránh cắt dở dòng T trước dòng DONE/STOP
  tbLen = tbPos = 0;

  // Đồng bộ lại cho AccelStepper (để moveTo/run sau chạy đúng) và nhớ DIR đã đổi
  khop = true;
  for (int m = 0; m < 6; m++) {
    long cuoi = viTriDau[m] + isrRong[m];
    if (cuoi != bs[m].viTri) khop = false;
    dongCo[m]->setCurrentPosition(cuoi);
    dongCoBuoc[m]->huyNhoHuong();
  }
  return !huy;
}

// Chạy tay: 6 động cơ tới vị trí tuyệt đối tgtIn (xung) với tốc độ/gia tốc riêng từng trục (AccelStepper moveTo + run).
// Lệnh X: giảm tốc rồi dừng; Lệnh P/C: tạm dừng / chạy tiếp giữ nguyên đích và bù thời gian. Trả về false nếu bị dừng.
static bool chayTay(const long tgtIn[6], const float v[6], const float a[6], unsigned long& thoiGianMs) {
  AccelStepper** st = dongCo;
  long tgt[6];
  for (uint8_t i = 0; i < 6; i++) {
    st[i]->setMaxSpeed(v[i]);
    st[i]->setAcceleration(a[i]);
    st[i]->moveTo(tgtIn[i]);
    tgt[i] = st[i]->targetPosition();
  }
  bool conChay = true, huy = false, tayTamDung = false, tamDung = false;
  unsigned long bd = millis(), tayPauseStartMs = 0;
  tbLen = tbPos = 0;
  tbLan = 0;
  while (conChay) {
    if (!tayTamDung) {
      conChay = false;
      for (int i = 0; i < 6; i++) {
        st[i]->run();
        if (st[i]->distanceToGo() != 0) conChay = true;
      }
    } else {
      conChay = true;
    }
    if (Serial.available()) {
      while (Serial.available()) {
        char c = Serial.read();
        if (c == 'X' && !huy) {
          huy = true;
          if (tayTamDung) {
            bd += (millis() - tayPauseStartMs);
            tayTamDung = false;
            tamDung = false;
          }
          for (int i = 0; i < 6; i++) st[i]->stop();
        } else if (c == 'P' && !tayTamDung && !huy) {
          for (uint8_t i = 0; i < 6; i++) {
            tgt[i] = tgtIn[i];
            st[i]->stop();
          }
          bool dangGiam = true;
          bool choTiepTuc = false;
          while (dangGiam) {
            if (huy) break;
            while (Serial.available() > 0) {
              char cx = (char)Serial.read();
              if (cx == 'X') {
                huy = true;
                choTiepTuc = false;
                tayTamDung = false;
                tamDung = false;
                for (int k = 0; k < 6; k++) {
                  st[k]->stop();
                  st[k]->setCurrentPosition(st[k]->currentPosition());
                }
                break;
              } else if (cx == 'C') {
                choTiepTuc = true;
              } else if (cx == 'P') {
                choTiepTuc = false;
              }
            }
            if (huy) break;
            dangGiam = false;
            for (int i = 0; i < 6; i++) {
              st[i]->run();
              if (st[i]->distanceToGo() != 0) dangGiam = true;
            }
          }
          if (huy) break;
          tayTamDung = true;
          tamDung = true;
          tayPauseStartMs = millis();
          for (int i = 0; i < 6; i++) *portStep[i] &= ~maskStep[i];
          Serial.println(F("OK PAUSE"));
          if (choTiepTuc) {
            bd += (millis() - tayPauseStartMs);
            tayTamDung = false;
            tamDung = false;
            choTiepTuc = false;
            for (uint8_t i = 0; i < 6; i++) {
              st[i]->setMaxSpeed(v[i]);
              st[i]->setAcceleration(a[i]);
              st[i]->moveTo(tgt[i]);
            }
            Serial.println(F("OK RESUME"));
          }
        } else if (c == 'C' && tayTamDung) {
          bd += (millis() - tayPauseStartMs);
          tayTamDung = false;
          tamDung = false;
          for (uint8_t i = 0; i < 6; i++) {
            st[i]->setMaxSpeed(v[i]);
            st[i]->setAcceleration(a[i]);
            st[i]->moveTo(tgt[i]);
          }
          Serial.println(F("OK RESUME"));
        }
      }
    }
#if IN_TIEN_DO
    if (!tayTamDung) {
      unsigned long telemetryMs = millis() - bd;
      if (denMocTuXa(telemetryMs)) {
        long p[6];
        for (int i = 0; i < 6; i++) p[i] = dongCo[i]->currentPosition();
        doTuXa('J', p, telemetryMs);
      } else {
        tbDay();
      }
    } else {
      tbDay();
    }
#endif
  }
  thoiGianMs = millis() - bd;
  while (tbPos < tbLen) tbDay();  // hoàn tất dòng telemetry trước phản hồi kết thúc
  tbLen = tbPos = 0;
  return !huy;
}

// ===== Xử lý lệnh =====
static void inMang(const long p[6]) {
  for (int i = 0; i < 6; i++) { Serial.print(p[i]); if (i < 5) Serial.print(','); }
}

static void inViTriHienTai() {
  long p[6];
  for (int i = 0; i < 6; i++) p[i] = dongCo[i]->currentPosition();
  inMang(p);
}

// Đọc các số nguyên cách nhau dấu cách từ s (dừng ở '*'); trả về số số đọc được (tối đa toiDa), -1 nếu có chữ lạ
static int docSo(char* s, long* ra, int toiDa) {
  int n = 0;
  char* kt;
  while (n < toiDa) {
    while (*s == ' ' || *s == ',') s++;
    if (*s == 0 || *s == '*') break;
    long v = strtol(s, &kt, 10);
    if (kt == s) return -1;
    ra[n++] = v;
    s = kt;
  }
  while (*s == ' ') s++;
  if (*s != 0 && *s != '*') return -1;  // còn thừa số hoặc chữ
  return n;
}

static void lenhInfo() {
  Serial.print(F("INFO 2 spr=")); Serial.print(SO_BUOC_MOI_VONG);
  Serial.print(F(" ti="));
  for (int i = 0; i < 6; i++) { Serial.print(TI_SO[i]); if (i < 5) Serial.print(','); }
  Serial.print(F(" vmax=")); Serial.print(XUNG_TOC_DO_MAX * BIEN_AN_TOAN, 3);
  Serial.print(F(" amax=")); Serial.print(XUNG_GIA_TOC_MAX * BIEN_AN_TOAN, 3);
  Serial.print(F(" fmax=")); Serial.print(XUNG_TRAN_HZ, 0);
  Serial.print(F(" maxseg=")); Serial.print(MAX_DOAN);
  Serial.print(F(" tick=")); Serial.print(TICK_HZ);
  Serial.print(F(" home="));
  for (int i = 0; i < 6; i++) { Serial.print(gocXung(i)); if (i < 5) Serial.print(','); }
  Serial.print(F(" pos="));
  inViTriHienTai();
  Serial.print(F(" homed=")); Serial.print(daSetGoc ? 1 : 0);
  Serial.print(F(" timing=1"));  // XONG/STOP J trả thời gian chuyển động do Arduino đo
  Serial.print(F(" eventstream=0 eventcapacity=127 eventbatch=32 dirsync=1")); // Ưu tiên U/K subpulse=256 nối đoạn LSPB liên tục
  Serial.print(F(" fast=1"));    // hỗ trợ Y n + dữ liệu nhị phân với CRC16
  Serial.print(F(" stream=1"));  // U/K: truyền kế hoạch theo vòng đệm khi G đang chạy
  Serial.print(F(" moveplan=1")); // M: d/d2 dùng kế hoạch xung Python, cùng Timer4 với d1
  Serial.print(F(" donefix=1")); // DONE vẫn hợp lệ khi chỉ có mốc hẹn ngắt bị dời
  Serial.print(F(" linkstop=1")); // lỗi CRC/timeout K khi chạy tự dừng với reason=LINK
  Serial.print(F(" subpulse=256")); // U nhận tùy chọn NQ=256; STEP thực vẫn là xung nguyên
  Serial.println();
}

static void lenhB(char* s) {
  long v[9];
  transferMode = false;
  streamMode = streamRunning = false;
  streamFault = false; streamLinkDetail = 0;
  khDangNap = khSanSang = khDaChuanBi = false;
  khNapNhanh = false;
  if (docSo(s, v, 9) != 9) { Serial.println(F("ERR B can 9 so: n NQ lech_ms p1..p6")); return; }
  if (v[0] < 1 || v[0] > MAX_DOAN) { Serial.println(F("ERR B so doan ngoai 1..MAX_DOAN")); return; }
  if (v[1] < 1 || v[1] > 64) { Serial.println(F("ERR B NQ ngoai 1..64")); return; }
  if (v[2] < 0 || v[2] > 1000) { Serial.println(F("ERR B lech_ms ngoai 0..1000")); return; }
  soDoan = (uint16_t)v[0];
  NQ = (float)v[1];
  lechKhau = v[2] * 0.001f;
  for (int m = 0; m < 6; m++) viTriDauKH[m] = v[3 + m];
  khDaNhan = 0;
  khDangNap = true;
  Serial.println(F("OK B"));
}

// U: mở kế hoạch truyền dần. Các đoạn nằm trong vòng RAM MAX_DOAN ô.
static void lenhU(char* s) {
  long v[10];
  int count = docSo(s, v, 10);
  if ((count != 9 && count != 10) || (count == 10 && v[9] != 1 && v[9] != 256) || v[0] < 1 || v[0] > 30000 ||
      v[1] < 1 || v[1] > 39000000L || v[2] < 0 || v[2] > 65535L) {
    Serial.println(F("ERR U n/ticks/w ngoai gioi han")); return;
  }
  soDoan = (uint16_t)v[0]; streamTotalTicks = (uint32_t)v[1];
  streamFinalW = (uint16_t)v[2];
  streamQuantum = count == 10 ? (uint16_t)v[9] : 1;
  NQ = streamQuantum; lechKhau = 0;
  for (uint8_t m = 0; m < 6; m++) viTriDauKH[m] = v[3 + m];
  streamReceived = 0; streamReceivedTicks = 0; streamMode = true; streamRunning = false;
  streamFault = false; streamLinkDetail = 0;
  transferMode = false;
  khDangNap = khSanSang = khDaChuanBi = khNapNhanh = false;
  Serial.println(F("OK U"));
}

// K start count + count*16 bytes + CRC16. Từ chối trước payload nếu vòng đầy.
static void lenhK(char* s) {
  long v[2];
  if (!streamMode || khNapNhanh || docSo(s, v, 2) != 2 ||
      v[0] != streamReceived || v[1] < 1 || v[1] > 64 ||
      v[0] + v[1] > soDoan) {
    if (streamRunning) { streamFault = true; streamLinkDetail = 4; }
    Serial.println(F("ERR K thu tu/so doan")); return;
  }
  int freed = 0;
  if (streamRunning) {
    freed = bs[0].d;
    for (uint8_t m = 1; m < 6; m++) if (bs[m].d < freed) freed = bs[m].d;
    // datManh còn đọc tốc độ đoạn ngay trước d: chỉ giải phóng tới d-2.
    freed = freed > 1 ? freed - 1 : 0;
  }
  if (v[0] + v[1] - freed > MAX_DOAN - 1) {
    if (streamRunning) flushTelemetry();
    Serial.print(F("FULL K ")); Serial.println(freed); return;
  }
  streamStart = (uint16_t)v[0]; streamBatch = (uint16_t)v[1];
  khNhanByte = 0; khCrc = 0xFFFF; khCrcNhan = 0; khLoiNhanh = -1; streamBatchTicks = 0;
  khLastByteMs = millis();
  khNapNhanh = true;
  if (streamRunning) flushTelemetry();
  Serial.print(F("OK K ")); Serial.println(streamStart);
}

static void lenhY(char* s) {
  long v[1];
  if (!khDangNap || khDaNhan != 0 || docSo(s, v, 1) != 1 || v[0] != soDoan) {
    Serial.println(F("ERR Y can B va dung so doan")); return;
  }
  khNhanByte = 0; khCrc = 0xFFFF; khCrcNhan = 0; khLoiNhanh = -1;
  khNapNhanh = true;
  Serial.println(F("OK Y"));
}

static void lenhS(char* s) {
  if (!khDangNap) { Serial.println(F("ERR S chua mo B")); return; }
  long v[9];
  char* sao = strchr(s, '*');
  if (!sao) { Serial.println(F("ERR S thieu *cs")); return; }
  long cs = atol(sao + 1);
  if (docSo(s, v, 9) != 9) { Serial.println(F("ERR S can 9 so: i T w n1..n6")); return; }
  long tong = 0;
  for (int k = 0; k < 9; k++) tong += v[k];
  if ((tong & 255) != cs) { Serial.print(F("ERR S checksum ")); Serial.println(v[0]); return; }
  if (v[0] != khDaNhan) { Serial.print(F("ERR S sai thu tu, can ")); Serial.println(khDaNhan); return; }
  if (v[1] < 1 || v[1] > 65535L || v[2] < 0 || v[2] > 65535L) { Serial.println(F("ERR S T hoac w ngoai 16 bit")); return; }
  for (int m = 0; m < 6; m++)
    if (v[3 + m] < -32000 || v[3 + m] > 32000) { Serial.println(F("ERR S so xung ngoai +-32000")); return; }
  int d = khDaNhan;
  Tticks[d] = (uint16_t)v[1];
  wTrai[d] = (uint16_t)v[2];
  for (int m = 0; m < 6; m++) nDoan[d][m] = (int16_t)v[3 + m];
  khDaNhan++;
  Serial.print(F("OK S ")); Serial.println(v[0]);
}

static void lenhE(char* s) {
  if (!khDangNap) { Serial.println(F("ERR E chua mo B")); return; }
  long v[2];
  char* sao = strchr(s, '*');
  if (!sao) { Serial.println(F("ERR E thieu *cs")); return; }
  long cs = atol(sao + 1);
  if (docSo(s, v, 2) != 1) { Serial.println(F("ERR E can 1 so: w")); return; }
  if (khDaNhan != soDoan) { Serial.print(F("ERR E moi nhan ")); Serial.print(khDaNhan); Serial.print('/'); Serial.println(soDoan); return; }
  if (v[0] < 0 || v[0] > 65535L || ((soDoan + v[0]) & 255) != cs) { Serial.println(F("ERR E checksum")); return; }
  wTrai[soDoan] = (uint16_t)v[0];
  khDangNap = false;
  // Kiểm tốc độ từng đoạn: không trục nào vượt giới hạn động cơ (và tuyệt đối không vượt 10 kHz)
  const float gioiHan = XUNG_TOC_DO_MAX * 1.05f;
  for (uint16_t d = 0; d < soDoan; d++)
    for (int m = 0; m < 6; m++) {
      float pps = fabsf((float)nDoan[d][m]) / NQ * (float)TICK_HZ / (float)Tticks[d];
      if (pps > gioiHan || pps > XUNG_TRAN_HZ) {
        Serial.print(F("ERR E doan ")); Serial.print(d); Serial.print(F(" khau ")); Serial.print(m + 1);
        Serial.print(F(" vuot toc do: ")); Serial.print(pps, 0); Serial.println(F(" xung/s"));
        return;
      }
    }
  Serial.println(F("BUSY E"));
  khDaChuanBi = false;
  if (!chuanBiQuyDao(0, soDoan)) {
    Serial.println(F("ERR E ke hoach khong co chuyen dong"));
    return;
  }
  khSanSang = true;
  Serial.print(F("READY ")); Serial.println(thoiGianKeHoachMs());
}

static void lenhG() {
  if (!daSetGoc) { Serial.println(F("ERR G chua set goc H")); return; }
  if (!streamMode && !khSanSang) { Serial.println(F("ERR G chua nap ke hoach (B, S, E)")); return; }
  if (streamMode && streamReceived < (soDoan > 1 ? 2 : 1)) {
    Serial.println(F("ERR G can nap truoc it nhat 2 doan")); return;
  }
  for (int m = 0; m < 6; m++)
    if (dongCo[m]->currentPosition() != viTriDauKH[m]) {
      Serial.print(F("ERR G dang o ")); inViTriHienTai(); Serial.println(F(", ke hoach bat dau o vi tri khac"));
      return;
    }
  Serial.println(F("BAT DAU G"));
  unsigned long thucTe;
  bool khop;
  bool ok = chayQuyDao(0, soDoan, thucTe, khop);
  // A STOP can occur between K header ACK and payload completion. Never leave
  // the binary receiver armed after changing streamMode back to false.
  khNapNhanh = false;
  khDangNap = false;
  if (!ok || !khop || isrThieu) {
    // Motors are stopped. Discard only the tail of the in-flight packet BEFORE
    // publishing STOP; the host cannot start recovery until it sees STOP.
    unsigned long quietSince = millis(), drainStart = quietSince;
    while (millis() - quietSince < 20UL && millis() - drainStart < 100UL) {
      while (Serial.available()) { Serial.read(); quietSince = millis(); }
    }
  }
  // Thiếu dữ liệu, trễ mốc ngắt hoặc vị trí cuối sai đều cần báo lượt chạy lỗi.
  // isrTre đếm lần dời mốc hẹn ngắt ngắn, không phải số xung bị mất.
  // Giữ số đếm trong DONE để PC cảnh báo; chỉ STOP khi thiếu sự kiện/xung sai.
  Serial.print(ok && khop && isrThieu == 0 ? F("DONE ") : F("STOP "));
  Serial.print(thoiGianKeHoachMs());
  Serial.print(' '); Serial.print(thucTe / 1000UL);
  Serial.print(' '); Serial.print(isrThieu);
  Serial.print(' '); Serial.print(isrTre);
  Serial.print(' '); Serial.print(khop ? F("khop") : F("LECH"));
  Serial.print(F(" reason="));
  Serial.print(streamFault ? F("LINK") : isrThieu ? F("QUEUE") : !khop ? F("POS") : !ok ? F("X") : F("OK"));
  if (streamFault) {
    Serial.print(F(" linkdetail=")); Serial.print(streamLinkDetail);
    Serial.print(F(" rxbytes=")); Serial.print(khNhanByte);
    Serial.print(F(" expected=")); Serial.print(streamBatch * 16U + 2U);
  }
  Serial.print(F(" loop_us=")); Serial.print(maxLoopUs);
  Serial.print(F(" refill_us="));
  for (uint8_t m = 0; m < 6; m++) { if (m) Serial.print(','); Serial.print(maxRefillUs[m]); }
  Serial.print(F(" gap_us="));
  for (uint8_t m = 0; m < 6; m++) { if (m) Serial.print(','); Serial.print(maxServiceGapUs[m]); }
  Serial.print(F(" qmask=")); Serial.print(isrThieuMask, HEX);
  if (streamMode) { Serial.print(F(" received=")); Serial.print(streamReceived); }
  if (isrThieu) {
    Serial.print(F(" gen="));
    for (uint8_t m = 0; m < 6; m++) {
      if (m) Serial.print(',');
      Serial.print(bs[m].d);
    }
  }
  Serial.print(' ');
  inViTriHienTai();
  Serial.println();
  khSanSang = false;  // nạp kế hoạch mới trước khi chạy lại
  streamMode = false;
  transferMode = false;
}

// M D p1..p6 w1..w6 *crc: kế hoạch nghỉ→nghỉ do Python tính sẵn, đơn vị D/w là tick,
// p là vị trí xung tuyệt đối. Mỗi trục tăng tốc 2*w tick, chạy đều, rồi giảm tốc 2*w tick.
// Cùng bộ phát xung Timer4 của d1, không chạy AccelStepper/J cho d và d2.
static void lenhM(char* s) {
  long v[13];
  if (!daSetGoc) { Serial.println(F("ERR M chua set goc H")); return; }
  char* body = s;
  while (*body == ' ') body++;
  char* star = strchr(body, '*');
  if (!star) { Serial.println(F("ERR M thieu CRC16")); return; }
  char* last = star;
  while (last > body && last[-1] == ' ') last--;
  uint16_t crc = 0xFFFF;
  for (char* p = body; p < last; p++) crc = crcCapNhat(crc, (uint8_t)*p);
  char* end;
  unsigned long got = strtoul(star + 1, &end, 10);
  while (*end == ' ') end++;
  if (end == star + 1 || *end || got > 65535UL || got != crc) {
    Serial.println(F("ERR M CRC16")); return;
  }
  if (docSo(s, v, 13) != 13 || v[0] < 1 || v[0] > 40000000L) {
    Serial.println(F("ERR M can D p1..p6 w1..w6")); return;
  }
  const uint32_t D = (uint32_t)v[0];
  long n[6]; uint32_t w[6], T[6];
  for (uint8_t m = 0; m < 6; m++) {
    int64_t diff = (int64_t)v[1 + m] - dongCo[m]->currentPosition();
    if (diff < LONG_MIN || diff > LONG_MAX || v[7 + m] < 0) {
      Serial.println(F("ERR M vi tri/thoigian ngoai gioi han")); return;
    }
    n[m] = (long)diff;
    w[m] = (uint32_t)v[7 + m];
    if ((n[m] != 0 && w[m] == 0) || w[m] > D / 4) {
      Serial.println(F("ERR M w khong hop le")); return;
    }
    T[m] = D - 2 * w[m];
    float speed = fabsf((float)n[m]) * TICK_HZ / T[m];
    float accel = w[m] ? speed * TICK_HZ / (2.0f * w[m]) : 0.0f;
    if (speed > XUNG_TOC_DO_MAX * 1.05f || accel > XUNG_GIA_TOC_MAX * 1.05f) {
      Serial.print(F("ERR M khop ")); Serial.print(m + 1); Serial.println(F(" vuot V/A")); return;
    }
  }
  streamMode = streamRunning = transferMode = false;
  streamFault = false; streamLinkDetail = 0;
  khDangNap = khNapNhanh = khDaChuanBi = false;
  soDoan = 1; NQ = 1; lechKhau = 0; transferTotal = D;
  for (uint8_t m = 0; m < 6; m++) {
    viTriDauKH[m] = dongCo[m]->currentPosition();
    transferN[m] = n[m]; transferW[m] = w[m]; transferT[m] = T[m];
  }
  transferMode = true; khSanSang = true;
  lenhG();
}

static void lenhJ(char* s) {
  long v[18];
  if (docSo(s, v, 18) != 18) { Serial.println(F("ERR J can 18 so: t1..t6 v1..v6 a1..a6")); return; }
  long tgt[6];
  float vm[6], am[6];
  for (int i = 0; i < 6; i++) {
    tgt[i] = v[i];
    vm[i] = (float)v[6 + i];
    am[i] = (float)v[12 + i];
    if (vm[i] < 1 || vm[i] > XUNG_TRAN_HZ || am[i] < 1) { Serial.println(F("ERR J toc do 1..10000 xung/s, gia toc >= 1")); return; }
  }
  Serial.println(F("BAT DAU J"));
  unsigned long thoiGianMs;
  bool ok = chayTay(tgt, vm, am, thoiGianMs);
  Serial.print(ok ? F("XONG J ") : F("STOP J "));
  Serial.print(thoiGianMs); Serial.print(' ');
  inViTriHienTai();
  Serial.println();
}

static void lenhH() {
  // Chỉ gọi ở trạng thái đứng yên: xuLyDong không chạy đồng thời với J/G.
  khDangNap = khSanSang = khDaChuanBi = false;
  for (int i = 0; i < 6; i++) dongCo[i]->setCurrentPosition(gocXung(i));
  daSetGoc = true;
  Serial.print(F("OK H "));
  inViTriHienTai();
  Serial.println();
}

// Host-computed pulse events. Each L packet has up to 16 entries of
// <delta:u16,flags:u8> plus CRC16. The ISR consumes the existing six rings.
static bool evMode = false, evRunning = false, evPending = false, evFault = false;
static uint32_t evTotal, evExpected[6], evReceived[6], evTickSums[6];
static long evStart[6], evFinal[6];
static uint8_t evAxis, evBatch, evBytes[98];
static uint8_t evByteCount;
static uint16_t evCrc;

static void evByte(uint8_t value) {
  const uint8_t payload = evBatch * 3;
  if (evByteCount < payload) evCrc = crcCapNhat(evCrc, value);
  evBytes[evByteCount++] = value;
  if (evByteCount != payload + 2) return;
  evPending = false;
  uint16_t receivedCrc = docU16(evBytes + payload);
  bool valid = receivedCrc == evCrc;
  uint32_t batchTicks = 0;
  for (uint8_t k = 0; valid && k < evBatch; k++) {
    batchTicks += docU16(evBytes+k*3);
    uint8_t flags = evBytes[k*3+2];
    if (flags > 3 || flags == 2 || (!docU16(evBytes+k*3) && flags)) valid = false;
  }
  if (batchTicks > evTotal-evTickSums[evAxis] ||
      (evReceived[evAxis]+evBatch == evExpected[evAxis] &&
       evTickSums[evAxis]+batchTicks != evTotal)) valid=false;
  if (!valid) {
    if (evRunning) evFault = true;
    Serial.println(F("ERR L CRC/data")); return;
  }
  for (uint8_t k = 0; k < evBatch; k++) {
    uint8_t slot = (qCuoi[evAxis] + k) & (SO_SK-1);
    q[evAxis][slot].delta = docU16(evBytes+k*3);
    q[evAxis][slot].co = evBytes[k*3+2];
  }
  noInterrupts();
  evReceived[evAxis] += evBatch;
  evTickSums[evAxis] += batchTicks;
  if (evReceived[evAxis] == evExpected[evAxis]) trucXong |= (1 << evAxis);
  qCuoi[evAxis] = (qCuoi[evAxis] + evBatch) & (SO_SK-1);
  interrupts();
  if (evRunning) flushTelemetry();
  Serial.print(F("OK L ")); Serial.print(evAxis); Serial.print(' '); Serial.println(evReceived[evAxis]);
}

static void lenhV(char* s) {
  long v[19];
  if (docSo(s,v,19) != 19 || v[0] < 1 || v[0] > 39000000L) {
    Serial.println(F("ERR V header")); return;
  }
  for (uint8_t m=0;m<6;m++) {
    if (v[13+m] < 1 || v[13+m] > 2000000L ||
        dongCo[m]->currentPosition() != v[1+m]) {
      Serial.println(F("ERR V position/count")); return;
    }
  }
  evTotal = (uint32_t)v[0] * DV_MOI_TICK;
  for (uint8_t m=0;m<6;m++) {
    evStart[m]=v[1+m]; evFinal[m]=v[7+m];
    evExpected[m]=(uint32_t)v[13+m]; evReceived[m]=0; evTickSums[m]=0;
    qDau[m]=qCuoi[m]=0; isrRong[m]=0; tKe[m]=0;
  }
  evMode=true; evRunning=false; evPending=false; evFault=false;
  Serial.println(F("OK V"));
}

static void lenhL(char* s) {
  long v[3];
  if (!evMode || evPending || docSo(s,v,3)!=3 || v[0]<0 || v[0]>5 ||
      v[1]!=evReceived[v[0]] || v[2]<1 || v[2]>32 ||
      v[1]+v[2]>evExpected[v[0]]) {
    if (evRunning) evFault=true;
    Serial.println(F("ERR L header")); return;
  }
  uint8_t m=(uint8_t)v[0], count=(uint8_t)v[2];
  uint8_t used=(qCuoi[m]-qDau[m]) & (SO_SK-1);
  if (used+count>SO_SK-1) {
    if (evRunning) flushTelemetry();
    Serial.print(F("FULL L ")); Serial.println(m); return;
  }
  evAxis=m; evBatch=count; evByteCount=0; evCrc=0xFFFF;
  khLastByteMs=millis(); evPending=true;
  if (evRunning) flushTelemetry();
  Serial.print(F("OK L ")); Serial.print(m); Serial.print(' '); Serial.println(evReceived[m]);
}

static void lenhR() {
  if (!evMode || !daSetGoc) { Serial.println(F("ERR R no plan/home")); return; }
  for (uint8_t m=0;m<6;m++) {
    if (evReceived[m]<min((uint32_t)32,evExpected[m])) {
      Serial.println(F("ERR R preload")); return;
    }
  }
  for (uint8_t m=0;m<6;m++) {
    isrRong[m]=0; tKe[m]=q[m][0].delta;
    if (dongCo[m]->currentPosition()!=evStart[m]) {
      Serial.println(F("ERR R position")); return;
    }
  }
  isrThieu=0; isrThieuMask=0; isrTre=0; isrXong=false;
  coKe=0x3F; trucXong=0;
  for (uint8_t m=0;m<6;m++) if (evReceived[m]==evExpected[m]) trucXong |= (1<<m);
  delayMicroseconds(2*DIR_US);
  tbLen=tbPos=0; tbLan=0;
  Serial.println(F("BAT DAU G"));
  unsigned long started=micros(); evRunning=true;
  batDauTimer();
  char line[48]; uint8_t lineLen=0;
  bool cancel=false, paused=false;
  unsigned long tPauseStartUs=0;
  for (;;) {
    if (isrXong || (!paused && (isrThieu || evFault))) break;
    uint8_t budget=64;
    while (budget-- && Serial.available()) {
      char c=Serial.read();
      if (evPending) {
        khLastByteMs=millis(); evByte((uint8_t)c);
        continue;
      }
      if (c=='\n' || c=='\r') {
        if (!lineLen) continue;
        line[lineLen]=0;
        if (line[0]=='X') cancel=true;
        else if (line[0]=='P' && !paused && !isrXong) {
          thucHienTamDungTimer4();
          if (!isrXong) {
            paused=true; tPauseStartUs=micros();
            Serial.println(F("OK PAUSE"));
          }
        } else if (line[0]=='C' && paused) {
          started += (micros() - tPauseStartUs);
          if (khLastByteMs) khLastByteMs = millis();
          paused=false;
          thucHienTiepTucTimer4();
          Serial.println(F("OK RESUME"));
        }
        else if (line[0]=='L' && line[1]==' ') lenhL(line+2);
        lineLen=0;
      } else if (lineLen<sizeof(line)-1) line[lineLen++]=c;
      else { lineLen=0; evFault=true; }
    }
    if (evPending && millis()-khLastByteMs>500UL) { evPending=false; evFault=true; }
    if (cancel || evFault) break;
#if IN_TIEN_DO
    if (!paused) {
      unsigned long telemetryMs = (micros() - started) / 1000UL;
      if (denMocTuXa(telemetryMs)) {
        long p[6];
        noInterrupts(); for (uint8_t m=0;m<6;m++) p[m]=isrRong[m]; interrupts();
        for (uint8_t m=0;m<6;m++) p[m]+=evStart[m];
        doTuXa('T',p,telemetryMs);
      } else {
        tbDay();
      }
    } else {
      tbDay();
    }
#endif
  }
  unsigned long actual=micros()-started;
  evRunning=false; evPending=false;
  dungTimer();
  for (uint8_t m=0;m<6;m++) *portStep[m] &= ~maskStep[m];
  while (tbPos<tbLen) tbDay();
  bool matched=true;
  for (uint8_t m=0;m<6;m++) {
    long position=evStart[m]+isrRong[m];
    if (position!=evFinal[m]) matched=false;
    dongCo[m]->setCurrentPosition(position); dongCoBuoc[m]->huyNhoHuong();
  }
  if (evFault || cancel || isrThieu || !matched) {
    unsigned long quiet=millis(), began=quiet;
    while (millis()-quiet<20UL && millis()-began<100UL)
      while (Serial.available()) { Serial.read(); quiet=millis(); }
  }
  Serial.print(!evFault && !cancel && !isrThieu && matched ? F("DONE ") : F("STOP "));
  Serial.print(evTotal/2000UL); Serial.print(' '); Serial.print(actual/1000UL);
  Serial.print(' '); Serial.print(isrThieu); Serial.print(' '); Serial.print(isrTre);
  Serial.print(' '); Serial.print(matched ? F("khop") : F("LECH"));
  Serial.print(F(" reason="));
  Serial.print(evFault ? F("LINK") : isrThieu ? F("QUEUE") : cancel ? F("X") : !matched ? F("POS") : F("OK"));
  Serial.print(F(" qmask=")); Serial.print(isrThieuMask,HEX);
  Serial.print(F(" received="));
  for (uint8_t m=0;m<6;m++) { if(m) Serial.print(','); Serial.print(evReceived[m]); }
  Serial.print(' '); inViTriHienTai(); Serial.println();
  evMode=false;
}

static void xuLyDong(char* s) {
  while (*s == ' ') s++;
  char lenh = *s;
  if (lenh == 0) return;
  s++;
  if (lenh == '?') lenhInfo();
  else if (lenh == 'P') { Serial.print(F("POS ")); inViTriHienTai(); Serial.println(); }
  else if (lenh == 'B') lenhB(s);
  else if (lenh == 'U') lenhU(s);
  else if (lenh == 'V') lenhV(s);
  else if (lenh == 'L') lenhL(s);
  else if (lenh == 'R') lenhR();
  else if (lenh == 'K') lenhK(s);
  else if (lenh == 'S') lenhS(s);
  else if (lenh == 'Y') lenhY(s);
  else if (lenh == 'E') lenhE(s);
  else if (lenh == 'G') lenhG();
  else if (lenh == 'M') lenhM(s);
  else if (lenh == 'J') lenhJ(s);
  else if (lenh == 'H') lenhH();
  else if (lenh == 'X') {}  // không có gì đang chạy
  else Serial.println(F("ERR lenh khong hop le"));
}

void setup() {
  Serial.begin(250000);
  for (int i = 0; i < 6; i++) {
    soBuocMoiDo[i] = (float)(SO_BUOC_MOI_VONG * TI_SO[i]) / 360.0;
    portStep[i] = portOutputRegister(digitalPinToPort(chanStep[i]));
    maskStep[i] = digitalPinToBitMask(chanStep[i]);
    portDir[i] = portOutputRegister(digitalPinToPort(chanDir[i]));
    maskDir[i] = digitalPinToBitMask(chanDir[i]);
  }
  // Mốc phần mềm tạm để chạy tay tương đối; KHÔNG coi là gốc vật lý đến khi nhận H.
  for (int i = 0; i < 6; i++) dongCo[i]->setCurrentPosition(gocXung(i));
  Serial.println(F("SAN SANG: nap ke hoach tu may tinh (nut Realtime cua tinh_quy_dao.py); lenh ? xem thong so"));
}

void loop() {
  static char dong[160];
  static uint8_t dongLen = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (evPending) { khLastByteMs=millis(); evByte((uint8_t)c); continue; }
    if (khNapNhanh) { nhanByteNhanh((uint8_t)c); continue; }
    if (c == '\n' || c == '\r') {
      if (dongLen) { dong[dongLen] = 0; dongLen = 0; xuLyDong(dong); }
    } else if (dongLen < sizeof(dong) - 1) {
      dong[dongLen++] = c;
    } else {
      dongLen = 0;
      Serial.println(F("ERR dong qua dai"));
    }
  }
  if (evPending && millis()-khLastByteMs>500UL) { evPending=false; evMode=false; Serial.println(F("ERR L TIMEOUT")); }
  if (khNapNhanh && millis() - khLastByteMs > 500UL) {
    khNapNhanh = false;
    if (!streamMode) khDangNap = khSanSang = false;
    Serial.print(streamMode ? F("ERR K TIMEOUT ") : F("ERR Y TIMEOUT "));
    Serial.print(khNhanByte); Serial.print('/');
    Serial.println((streamMode ? streamBatch : soDoan) * 16U + 2U);
  }
}
