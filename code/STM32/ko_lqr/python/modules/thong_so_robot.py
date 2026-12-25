# v345
"""Thông số robot dùng chung cho tinh_quy_dao.py, dh_nghich.py và dh_thuan.py.

Chỉ sửa bảng dưới đây: a, d tính bằng mm; alpha và giới hạn khớp tính bằng độ.
Khởi động lại chương trình sau khi sửa để các mô đun đọc giá trị mới.
"""

import math

DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi
HALF_PI_RAD = 0.5 * math.pi
TWO_PI_RAD = 2.0 * math.pi
INV_TWO_PI_RAD = 1.0 / TWO_PI_RAD
INV_DEG_TO_RAD = RAD_TO_DEG
INV_RAD_TO_DEG = DEG_TO_RAD

#                 Khớp 1  Khớp 2  Khớp 3  Khớp 4  Khớp 5  Khớp 6
A_MM =          (   55.0,  330.0,    0.0,    0.0,    0.0,    0.0)
D_MM =          (  134.0,    0.0,    0.0,  373.0,    0.0,  258)
_FILE_DEFAULT_A_MM = tuple(A_MM)
_FILE_DEFAULT_D_MM = tuple(D_MM)
ALPHA_DO =      (   90.0,    0.0,   90.0,  -90.0,   90.0,    0.0)
ALPHA_RAD =     tuple(math.radians(x) for x in ALPHA_DO)
Q_MIN_DO =      ( -170.0,   30,  -60.0, -180.0, -120.0, -360.0)
Q_MAX_DO =      (  170.0,  130.0,   90,  180.0,  120.0,  360.0)
Q_HOME_DO =     (    0.0,   90.0,    0.0,    0.0,  -90.0,    0.0)
Q_HOME_RAD =    tuple(math.radians(x) for x in Q_HOME_DO)
Q_MIN_RAD =     tuple(math.radians(x) for x in Q_MIN_DO)
Q_MAX_RAD =     tuple(math.radians(x) for x in Q_MAX_DO)
Q_SPAN_DO =     tuple(hi - lo for lo, hi in zip(Q_MIN_DO, Q_MAX_DO))
Q_SPAN_RAD =    tuple(hi - lo for lo, hi in zip(Q_MIN_RAD, Q_MAX_RAD))
Q_MID_DO =      tuple(0.5 * (lo + hi) for lo, hi in zip(Q_MIN_DO, Q_MAX_DO))
Q_MID_RAD =     tuple(0.5 * (lo + hi) for lo, hi in zip(Q_MIN_RAD, Q_MAX_RAD))
MICRO_JOG_MIN_DO = 0.001
MANUAL_GRID_DT_S = 0.02
MANUAL_GRID_US = round(MANUAL_GRID_DT_S * 1000000)
MANUAL_GRID_FREQ_HZ = 1.0 / MANUAL_GRID_DT_S
INV_MANUAL_GRID_DT_S = MANUAL_GRID_FREQ_HZ
FIRMWARE_MAX_STEP_HZ = 50000.0
STEP_LIMIT_HZ = FIRMWARE_MAX_STEP_HZ
FIRMWARE_MAX_ACCEL_HZ_S = 20000.0
MOTOR_PULSES_PER_REV = 4000.0
INV_MOTOR_PULSES_PER_REV = 1.0 / MOTOR_PULSES_PER_REV
FIRMWARE_MAX_MOTOR_RPS = FIRMWARE_MAX_STEP_HZ / MOTOR_PULSES_PER_REV
FIRMWARE_MAX_MOTOR_ACCEL_RPS2 = FIRMWARE_MAX_ACCEL_HZ_S / MOTOR_PULSES_PER_REV
GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
SUPPORTED_MOTOR_PPR = (400.0, 4000.0)
FINE_MICROSTEP_PPR = (400, 800, 1000, 1600, 3200, 4000, 6400)
# Phân biệt rạch ròi 3 khái niệm xung (CẤM nhầm lẫn 1000 vs 4000 vs 400):
# - Đĩa quang encoder gắn đuôi motor 57HSE2.2N/57HSE3N: 1,000 vạch/vòng -> mỗi pha EA+ hoặc EB+ xuất 1,000 xung vuông/vòng motor.
# - Timer Quadrature x4 (TI12) STM32H723: đếm 4 cạnh (A↑, B↑, A↓, B↓) -> 4,000 counts/vòng motor (cố định phần cứng).
# - Xung lệnh STEP từ STM32 cấp vào PUL+ Driver HBS57: mặc định 4000 STEP/vòng theo DIP SW1..SW4 (khớp 1:1 encoder 4000 counts/vòng).
MOTOR_ENCODER_OPTICAL_PPR = 1000.0
ENCODER_QUADRATURE_MULT = 4
ENCODER_COUNTS_PER_REV = MOTOR_ENCODER_OPTICAL_PPR * ENCODER_QUADRATURE_MULT
ENCODER_COUNTS_PER_DEG = tuple(ratio * (ENCODER_COUNTS_PER_REV / 360.0) for ratio in GEAR_RATIOS)
DEFAULT_MOTOR_RPS = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
DEFAULT_MOTOR_ACCEL_RPS2 = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
SAFE_MOTOR_RPS_45V = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
SAFE_MOTOR_ACCEL_RPS2_45V = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
ROBOT_TOTAL_MASS_KG = 17.9933
ROBOT_FIXED_BASE_MASS_KG = 1.2641
CAD_LINK_MASSES_KG = (7.5041, 1.0470, 4.7463, 2.3141, 1.0767, 0.0409)
JOINT_REF_INERTIA_KGM2 = (0.018050, 0.346920, 0.597000, 0.056628, 0.022932, 0.000028)
JOINT_DAMPING_NMS_RAD = (1.850, 4.200, 3.100, 0.680, 0.320, 0.015)
JOINT_FRICTIONLOSS_NM = (0.480, 1.850, 1.420, 0.360, 0.240, 0.012)
GEARBOX_TORQUE_LIMITS_NM = (22.5, 128.0, 110.0, 41.5, 26.5, 0.85)
HARMONIC_F_NOM_HZ = 16.60
HARMONIC_ZETA = 0.035
PVT_MAX_STEP_HZ = 200000.0
PVT_SLOT_US = 2.5
PVT_VEL_SCALE = 0.16
SUPPORTED_BAUDS = (460800, 921600, 2000000)
MCU_QUEUE_CAP = 64
PVT_MIN_DT_S = 0.002
PVT_FAST_DT_S = 0.005


def normalize_motor_ppr(motor_ppr=MOTOR_PULSES_PER_REV, *, name="motor_ppr"):
    """Chuẩn hóa motor_ppr dạng vô hướng hoặc chuỗi 6 phần tử thành tuple 6 float dương hữu hạn."""
    if motor_ppr is None:
        val = float(MOTOR_PULSES_PER_REV)
        return (val, val, val, val, val, val)
    if isinstance(motor_ppr, bool):
        raise ValueError(f"{name} phải là số dương hữu hạn hoặc chuỗi 6 phần tử, nhận được {motor_ppr!r}")
    if isinstance(motor_ppr, (int, float, str)):
        try:
            val = float(motor_ppr)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{name} phải là số dương hữu hạn hoặc chuỗi 6 phần tử, nhận được {motor_ppr!r}") from exc
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"{name} phải là số dương hữu hạn, nhận được {motor_ppr!r}")
        return (val, val, val, val, val, val)
    try:
        items = list(motor_ppr)
    except TypeError:
        try:
            val = float(motor_ppr)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{name} phải là số dương hữu hạn hoặc chuỗi 6 phần tử, nhận được {motor_ppr!r}") from exc
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"{name} phải là số dương hữu hạn, nhận được {motor_ppr!r}")
        return (val, val, val, val, val, val)
    if len(items) != 6:
        raise ValueError(f"{name} dạng chuỗi phải có đúng 6 phần tử cho 6 trục, nhận được {len(items)} phần tử")
    out = []
    for ax, item in enumerate(items, 1):
        if isinstance(item, bool):
            raise ValueError(f"{name} trục {ax} phải là số dương hữu hạn, nhận được {item!r}")
        try:
            val = float(item)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{name} trục {ax} phải là số dương hữu hạn, nhận được {item!r}") from exc
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"{name} trục {ax} phải là số dương hữu hạn, nhận được {item!r}")
        out.append(val)
    return tuple(out)


def steps_per_degree_for_ppr(ppr=MOTOR_PULSES_PER_REV):
    """Trả về bộ 6 hệ số STEP/độ theo vi bước Driver HBS57 (vô hướng hoặc 6 trục riêng biệt, vd. 400..6400 PPR)."""
    ppr_vec = normalize_motor_ppr(ppr, name="ppr")
    inv_360 = 1.0 / 360.0
    return tuple(float(ratio) * ppr_i * inv_360 for ratio, ppr_i in zip(GEAR_RATIOS, ppr_vec))


def step_scales(motor_ppr=MOTOR_PULSES_PER_REV, *, ppr=None):
    """Trả về bộ 6 hệ số STEP/độ cho motor_ppr vô hướng (int) hoặc bộ 6 trục riêng biệt."""
    return steps_per_degree_for_ppr(motor_ppr if ppr is None else ppr)


def clamp_motor_rps_for_ppr(v_max_rps, motor_ppr=MOTOR_PULSES_PER_REV, *, max_step_hz=STEP_LIMIT_HZ):
    """Kẹp trần vận tốc vòng/s theo trần phát xung từng trục: v_eff[i] = min(v_max[i], max_step_hz[i] / ppr_i)."""
    ppr_vec = normalize_motor_ppr(motor_ppr, name="motor_ppr")
    v_vec = normalize_motor_ppr(v_max_rps, name="v_max_rps")
    hz_vec = normalize_motor_ppr(max_step_hz, name="max_step_hz")
    return tuple(min(v_i, hz_i / ppr_i) for v_i, hz_i, ppr_i in zip(v_vec, hz_vec, ppr_vec))


def encoder_counts_per_degree(optical_ppr=MOTOR_ENCODER_OPTICAL_PPR, quadrature=ENCODER_QUADRATURE_MULT):
    """Trả về bộ 6 hệ số Encoder counts/độ trên STM32 Timer TI12 x4 (mặc định 1000 PPR * 4 = 4000 counts/vòng motor)."""
    ppr_val = float(optical_ppr)
    quad_val = float(quadrature)
    if not math.isfinite(ppr_val) or ppr_val <= 0.0 or not math.isfinite(quad_val) or quad_val <= 0.0:
        raise ValueError(f"optical_ppr ({optical_ppr!r}) và quadrature ({quadrature!r}) phải dương hữu hạn")
    factor = (ppr_val * quad_val) / 360.0
    return tuple(ratio * factor for ratio in GEAR_RATIOS)
E_SHOULDER_MM = D_MM[1] + D_MM[2]
E_SHOULDER_SQ_MM2 = E_SHOULDER_MM * E_SHOULDER_MM
ABS_E_SHOULDER_MM = abs(E_SHOULDER_MM)
L_FOREARM_MM =  math.hypot(A_MM[2], D_MM[3])
L_FOREARM_SQ_MM2 = A_MM[2] * A_MM[2] + D_MM[3] * D_MM[3]
A2_SQ_PLUS_L3_SQ_MM2 = A_MM[1] * A_MM[1] + L_FOREARM_SQ_MM2
DENOM_2A2L3_MM2 = 2.0 * A_MM[1] * L_FOREARM_MM
INV_2A2L3_MM2 = 1.0 / DENOM_2A2L3_MM2 if DENOM_2A2L3_MM2 > 1e-30 else 0.0
PHI_ELBOW_RAD = math.atan2(D_MM[3], A_MM[2])
R_WRIST_MAX_MM = A_MM[1] + L_FOREARM_MM
R_WRIST_MIN_MM = abs(A_MM[1] - L_FOREARM_MM)
R_WRIST_MAX_SQ_MM2 = R_WRIST_MAX_MM * R_WRIST_MAX_MM
R_WRIST_MIN_SQ_MM2 = R_WRIST_MIN_MM * R_WRIST_MIN_MM
A1_BASE_OFFSET_MM = A_MM[0]
A2_UPPER_ARM_MM = A_MM[1]
D1_BASE_HEIGHT_MM = D_MM[0]
D4_FOREARM_MM = D_MM[3]
D6_TCP_OFFSET_MM = D_MM[5]
R_TCP_MAX_MM = A1_BASE_OFFSET_MM + R_WRIST_MAX_MM + D6_TCP_OFFSET_MM
R_TCP_MAX_SQ_MM2 = R_TCP_MAX_MM * R_TCP_MAX_MM
Z_WRIST_MAX_MM = D1_BASE_HEIGHT_MM + R_WRIST_MAX_MM
Z_WRIST_MIN_MM = D1_BASE_HEIGHT_MM - R_WRIST_MAX_MM
Z_TCP_MAX_MM = Z_WRIST_MAX_MM + D6_TCP_OFFSET_MM
Z_TCP_MIN_MM = Z_WRIST_MIN_MM - D6_TCP_OFFSET_MM
A1_SQ_MM2 = A1_BASE_OFFSET_MM * A1_BASE_OFFSET_MM
A2_SQ_MM2 = A2_UPPER_ARM_MM * A2_UPPER_ARM_MM
D1_SQ_MM2 = D1_BASE_HEIGHT_MM * D1_BASE_HEIGHT_MM
D4_SQ_MM2 = D4_FOREARM_MM * D4_FOREARM_MM
D6_SQ_MM2 = D6_TCP_OFFSET_MM * D6_TCP_OFFSET_MM
Q_HALF_SPAN_DO = tuple(0.5 * sp for sp in Q_SPAN_DO)
Q_HALF_SPAN_RAD = tuple(0.5 * sp for sp in Q_SPAN_RAD)
INV_Q_SPAN_DO = tuple(1.0 / sp for sp in Q_SPAN_DO)
INV_Q_SPAN_RAD = tuple(1.0 / sp for sp in Q_SPAN_RAD)
Q_HOME_COS = tuple(math.cos(x) for x in Q_HOME_RAD)
Q_HOME_SIN = tuple(math.sin(x) for x in Q_HOME_RAD)
ALPHA_COS = tuple(0.0 if a % 360.0 in (90.0, 270.0) else 1.0 if a % 360.0 == 0.0 else -1.0 if a % 360.0 == 180.0 else math.cos(math.radians(a)) for a in ALPHA_DO)
ALPHA_SIN = tuple(0.0 if a % 360.0 in (0.0, 180.0) else 1.0 if a % 360.0 == 90.0 else -1.0 if a % 360.0 == 270.0 else math.sin(math.radians(a)) for a in ALPHA_DO)
DH_TABLE_MM_RAD = tuple(zip(A_MM, D_MM, ALPHA_RAD))
DH_STEP_PARAMS_STD = tuple(zip(ALPHA_COS, ALPHA_SIN, A_MM, D_MM))
Q_MIN_TOL_DO = tuple(x - 1e-12 for x in Q_MIN_DO)
Q_MAX_TOL_DO = tuple(x + 1e-12 for x in Q_MAX_DO)
Q_MIN_TOL_RAD = tuple(x - 1e-12 for x in Q_MIN_RAD)
Q_MAX_TOL_RAD = tuple(x + 1e-12 for x in Q_MAX_RAD)
HOME_WRIST_X_MM = A1_BASE_OFFSET_MM + D4_FOREARM_MM
HOME_WRIST_Y_MM = 0.0
HOME_WRIST_Z_MM = D1_BASE_HEIGHT_MM + A2_UPPER_ARM_MM
HOME_TCP_X_MM = HOME_WRIST_X_MM
HOME_TCP_Y_MM = 0.0
HOME_TCP_Z_MM = HOME_WRIST_Z_MM - D6_TCP_OFFSET_MM
HOME_WRIST_POS_MM = (HOME_WRIST_X_MM, HOME_WRIST_Y_MM, HOME_WRIST_Z_MM)
HOME_TCP_POS_MM = (HOME_TCP_X_MM, HOME_TCP_Y_MM, HOME_TCP_Z_MM)
HOME_WRIST_DIST_SQ_MM2 = HOME_WRIST_X_MM * HOME_WRIST_X_MM + HOME_WRIST_Y_MM * HOME_WRIST_Y_MM + HOME_WRIST_Z_MM * HOME_WRIST_Z_MM
HOME_TCP_DIST_SQ_MM2 = HOME_TCP_X_MM * HOME_TCP_X_MM + HOME_TCP_Y_MM * HOME_TCP_Y_MM + HOME_TCP_Z_MM * HOME_TCP_Z_MM
HOME_WRIST_DIST_MM = math.sqrt(HOME_WRIST_DIST_SQ_MM2)
HOME_TCP_DIST_MM = math.sqrt(HOME_TCP_DIST_SQ_MM2)


_STD_ALPHA_DO = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
_ZERO_A_INDICES = (2, 3, 4, 5)
_BANG_THONG_SO_STD = (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)
_INV_MANUAL_GRID_US = 1.0 / MANUAL_GRID_US
_INV_FIRMWARE_MAX_STEP_HZ = 1.0 / FIRMWARE_MAX_STEP_HZ
_INV_FIRMWARE_MAX_ACCEL_HZ_S = 1.0 / FIRMWARE_MAX_ACCEL_HZ_S
_INV_MICRO_JOG_MIN_DO = 1.0 / MICRO_JOG_MIN_DO
_INV_L_FOREARM_MM = 1.0 / L_FOREARM_MM if L_FOREARM_MM > 1e-30 else 0.0
_INV_A2_UPPER_ARM_MM = 1.0 / A2_UPPER_ARM_MM if A2_UPPER_ARM_MM > 1e-30 else 0.0
_INV_R_WRIST_MAX_MM = 1.0 / R_WRIST_MAX_MM if R_WRIST_MAX_MM > 1e-30 else 0.0
_INV_R_TCP_MAX_MM = 1.0 / R_TCP_MAX_MM if R_TCP_MAX_MM > 1e-30 else 0.0
_INV_HOME_WRIST_DIST_MM = 1.0 / HOME_WRIST_DIST_MM if HOME_WRIST_DIST_MM > 1e-30 else 0.0
_INV_HOME_TCP_DIST_MM = 1.0 / HOME_TCP_DIST_MM if HOME_TCP_DIST_MM > 1e-30 else 0.0
_INV_A1_BASE_OFFSET_MM = 1.0 / A1_BASE_OFFSET_MM if A1_BASE_OFFSET_MM > 1e-30 else 0.0
_INV_D1_BASE_HEIGHT_MM = 1.0 / D1_BASE_HEIGHT_MM if D1_BASE_HEIGHT_MM > 1e-30 else 0.0
_INV_D4_FOREARM_MM = 1.0 / D4_FOREARM_MM if D4_FOREARM_MM > 1e-30 else 0.0
_INV_D6_TCP_OFFSET_MM = 1.0 / D6_TCP_OFFSET_MM if D6_TCP_OFFSET_MM > 1e-30 else 0.0
_INV_FIRMWARE_MAX_MOTOR_RPS = 1.0 / FIRMWARE_MAX_MOTOR_RPS
_INV_FIRMWARE_MAX_MOTOR_ACCEL_RPS2 = 1.0 / FIRMWARE_MAX_MOTOR_ACCEL_RPS2
_INV_A1_SQ_MM2 = 1.0 / A1_SQ_MM2 if A1_SQ_MM2 > 1e-30 else 0.0
_INV_A2_SQ_MM2 = 1.0 / A2_SQ_MM2 if A2_SQ_MM2 > 1e-30 else 0.0
_INV_D1_SQ_MM2 = 1.0 / D1_SQ_MM2 if D1_SQ_MM2 > 1e-30 else 0.0
_INV_D4_SQ_MM2 = 1.0 / D4_SQ_MM2 if D4_SQ_MM2 > 1e-30 else 0.0
_INV_D6_SQ_MM2 = 1.0 / D6_SQ_MM2 if D6_SQ_MM2 > 1e-30 else 0.0
_INV_HOME_WRIST_DIST_SQ_MM2 = 1.0 / HOME_WRIST_DIST_SQ_MM2 if HOME_WRIST_DIST_SQ_MM2 > 1e-30 else 0.0
_INV_HOME_TCP_DIST_SQ_MM2 = 1.0 / HOME_TCP_DIST_SQ_MM2 if HOME_TCP_DIST_SQ_MM2 > 1e-30 else 0.0
_INV_R_WRIST_MAX_SQ_MM2 = 1.0 / R_WRIST_MAX_SQ_MM2 if R_WRIST_MAX_SQ_MM2 > 1e-30 else 0.0
_INV_R_TCP_MAX_SQ_MM2 = 1.0 / R_TCP_MAX_SQ_MM2 if R_TCP_MAX_SQ_MM2 > 1e-30 else 0.0


def kiem_tra(_isfinite=math.isfinite, _len=len, _any=any, _all=all, _zip=zip, _isinstance=isinstance, _tuple=tuple, _bool=bool, _std_alpha=_STD_ALPHA_DO, _zero_a_idx=_ZERO_A_INDICES, _bang_std=_BANG_THONG_SO_STD):
    """Kiểm tra dữ liệu và hình học mà công thức IK hiện tại hỗ trợ."""
    bang = _bang_std if (A_MM is _bang_std[0] and D_MM is _bang_std[1] and ALPHA_DO is _bang_std[2] and Q_MIN_DO is _bang_std[3] and Q_MAX_DO is _bang_std[4] and Q_HOME_DO is _bang_std[5]) else (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)
    if _any(_len(hang) != 6 or not _all((not _isinstance(x, _bool) and _isfinite(x)) for x in hang) for hang in bang):
        raise ValueError("Bảng thông số robot: mỗi hàng cần đúng 6 số hữu hạn")
    if _any(lo >= hi for lo, hi in _zip(Q_MIN_DO, Q_MAX_DO)) or _any(sp <= 0.0 for sp in Q_SPAN_DO):
        raise ValueError("Giới hạn khớp: Q_MIN_DO phải nhỏ hơn Q_MAX_DO ở mỗi khớp")
    if _any(not (lo <= qh <= hi) for qh, lo, hi in _zip(Q_HOME_DO, Q_MIN_DO, Q_MAX_DO)):
        raise ValueError("Tư thế Q_HOME_DO phải nằm trong giới hạn khớp [Q_MIN_DO, Q_MAX_DO]")
    if _tuple(ALPHA_DO) != _std_alpha or _any(A_MM[i] != 0 for i in _zero_a_idx) or D_MM[4] != 0:
        raise ValueError("Công thức IK trong dh_nghich.py chỉ hỗ trợ alpha=(90,0,90,-90,90,0), a3..a6=0 và d5=0; cần sửa công thức IK nếu đổi các thông số này")
    if A_MM[1] <= 0 or L_FOREARM_MM <= 0 or R_WRIST_MAX_MM <= R_WRIST_MIN_MM:
        raise ValueError("Công thức IK yêu cầu a2 > 0 và chiều dài cẳng tay > 0")
    if _tuple(Q_HOME_DO) == (0.0, 90.0, 0.0, 0.0, -90.0, 0.0):
        r00, r01, r02, p0 = (1.0, 0.0, 0.0, 0.0)
        r10, r11, r12, p1 = (0.0, 1.0, 0.0, 0.0)
        r20, r21, r22, p2 = (0.0, 0.0, 1.0, 0.0)
        p_w = None
        for idx, (ca, sa, a_v, d_v) in enumerate(DH_STEP_PARAMS_STD):
            c, s = (Q_HOME_COS[idx], Q_HOME_SIN[idx])
            m01, m02, m03 = (-s * ca, s * sa, a_v * c)
            m11, m12, m13 = (c * ca, -c * sa, a_v * s)
            p0 = r00 * m03 + r01 * m13 + r02 * d_v + p0
            p1 = r10 * m03 + r11 * m13 + r12 * d_v + p1
            p2 = r20 * m03 + r21 * m13 + r22 * d_v + p2
            r00, r01, r02 = (r00 * c + r01 * s, r00 * m01 + r01 * m11 + r02 * sa, r00 * m02 + r01 * m12 + r02 * ca)
            r10, r11, r12 = (r10 * c + r11 * s, r10 * m01 + r11 * m11 + r12 * sa, r10 * m02 + r11 * m12 + r12 * ca)
            r20, r21, r22 = (r20 * c + r21 * s, r20 * m01 + r21 * m11 + r22 * sa, r20 * m02 + r21 * m12 + r22 * ca)
            if idx == 3:
                p_w = (p0, p1, p2)
        if _any(abs(a - b) > 1e-9 for a, b in _zip(p_w, HOME_WRIST_POS_MM)) or _any(abs(a - b) > 1e-9 for a, b in _zip((p0, p1, p2), HOME_TCP_POS_MM)):
            raise ValueError("HOME_WRIST_POS_MM / HOME_TCP_POS_MM không khớp FK tại Q_HOME_RAD")


kiem_tra()

DH_PROFILES = {
    "file_default": {
        "label": "Mặc định trong thong_so_robot.py (a2=330, d1=131, d4=365, d6=258.6148 mm)",
        "A_MM": _FILE_DEFAULT_A_MM,
        "D_MM": _FILE_DEFAULT_D_MM,
    },
    "standard_136": {
        "label": "Chuẩn mặc định mặt bích/ngắn (a2=320, d1=130, d4=360, d6=136.0 mm)",
        "A_MM": (55.0, 320.0, 0.0, 0.0, 0.0, 0.0),
        "D_MM": (130.0, 0.0, 0.0, 360.0, 0.0, 136.0),
    },
    "solidworks_2024_brush_258": {
        "label": "CAD SolidWorks 2024 + Gá bút thư pháp đồng trục (a2=330, d1=131, d4=365, d6=258.6148 mm)",
        "A_MM": (55.0, 330.0, 0.0, 0.0, 0.0, 0.0),
        "D_MM": (131.0, 0.0, 0.0, 365.0, 0.0, 258.6148),
    },
}
_DH_PROFILE_ALIASES = {
    "thong_so_robot": "file_default",
    "default": "standard_136",
    "stm32_default_136": "standard_136",
    "flange_136": "standard_136",
    "calligraphy_cad_258": "solidworks_2024_brush_258",
    "cad_258": "solidworks_2024_brush_258",
}
ACTIVE_DH_PROFILE = "file_default"
_ACTIVE_DH_PROFILE_KEY = "file_default"
DEFAULT_BASE_PAD_MM = 0.0
_ACTIVE_BASE_PAD_MM = DEFAULT_BASE_PAD_MM


def get_file_default_d1_mm() -> float:
    """Trả về chiều cao đế gốc d1 (mm) mặc định lưu trong thong_so_robot.py."""
    return float(_FILE_DEFAULT_D_MM[0])


def get_file_default_d6_mm() -> float:
    """Trả về chiều dài đầu bút d6 (mm) mặc định lưu trong thong_so_robot.py."""
    return float(_FILE_DEFAULT_D_MM[5])


def get_active_base_pad_mm() -> float:
    """Trả về độ cao đệm đế đang áp dụng (mm) cộng thêm vào d1 gốc."""
    return float(_ACTIVE_BASE_PAD_MM)


def get_dh_profile(profile_name="file_default"):
    key_raw = str("file_default" if profile_name is None else (profile_name or "file_default")).strip()
    key = _DH_PROFILE_ALIASES.get(key_raw, key_raw)
    if key not in DH_PROFILES:
        raise ValueError(f"Hồ sơ DH không hợp lệ: {profile_name!r}; hỗ trợ {tuple(DH_PROFILES)}")
    return dict(DH_PROFILES[key])


def _apply_dh_geometry(a_new, d_new, prof_key, base_pad_mm=DEFAULT_BASE_PAD_MM):
    """Cập nhật nguyên tử toàn bộ hằng số dẫn xuất DH và làm mới cache FK/IK/quỹ đạo."""
    import sys as _sys
    global A_MM, D_MM, E_SHOULDER_MM, L_FOREARM_MM, L_FOREARM_SQ_MM2, PHI_ELBOW_RAD
    global D1_BASE_HEIGHT_MM, D4_FOREARM_MM, D6_TCP_OFFSET_MM, DH_TABLE_MM_RAD, DH_STEP_PARAMS_STD
    global _BANG_THONG_SO_STD, ACTIVE_DH_PROFILE, _ACTIVE_DH_PROFILE_KEY, _ACTIVE_BASE_PAD_MM
    global E_SHOULDER_SQ_MM2, ABS_E_SHOULDER_MM, A2_SQ_PLUS_L3_SQ_MM2, DENOM_2A2L3_MM2, INV_2A2L3_MM2
    global R_WRIST_MAX_MM, R_WRIST_MIN_MM, R_WRIST_MAX_SQ_MM2, R_WRIST_MIN_SQ_MM2
    global A1_BASE_OFFSET_MM, A2_UPPER_ARM_MM, R_TCP_MAX_MM, R_TCP_MAX_SQ_MM2
    global Z_WRIST_MAX_MM, Z_WRIST_MIN_MM, Z_TCP_MAX_MM, Z_TCP_MIN_MM
    global A1_SQ_MM2, A2_SQ_MM2, D1_SQ_MM2, D4_SQ_MM2, D6_SQ_MM2
    global HOME_WRIST_X_MM, HOME_WRIST_Y_MM, HOME_WRIST_Z_MM, HOME_TCP_X_MM, HOME_TCP_Y_MM, HOME_TCP_Z_MM
    global HOME_WRIST_POS_MM, HOME_TCP_POS_MM, HOME_WRIST_DIST_SQ_MM2, HOME_TCP_DIST_SQ_MM2, HOME_WRIST_DIST_MM, HOME_TCP_DIST_MM

    A_MM = tuple(float(x) for x in a_new)
    D_MM = tuple(float(x) for x in d_new)
    ACTIVE_DH_PROFILE = prof_key
    _ACTIVE_DH_PROFILE_KEY = prof_key
    _ACTIVE_BASE_PAD_MM = float(base_pad_mm)
    E_SHOULDER_MM = D_MM[1] + D_MM[2]
    E_SHOULDER_SQ_MM2 = E_SHOULDER_MM * E_SHOULDER_MM
    ABS_E_SHOULDER_MM = abs(E_SHOULDER_MM)
    L_FOREARM_MM = math.hypot(A_MM[2], D_MM[3])
    L_FOREARM_SQ_MM2 = A_MM[2] * A_MM[2] + D_MM[3] * D_MM[3]
    A2_SQ_PLUS_L3_SQ_MM2 = A_MM[1] * A_MM[1] + L_FOREARM_SQ_MM2
    DENOM_2A2L3_MM2 = 2.0 * A_MM[1] * L_FOREARM_MM
    INV_2A2L3_MM2 = 1.0 / DENOM_2A2L3_MM2 if DENOM_2A2L3_MM2 > 1e-30 else 0.0
    PHI_ELBOW_RAD = math.atan2(D_MM[3], A_MM[2])
    R_WRIST_MAX_MM = A_MM[1] + L_FOREARM_MM
    R_WRIST_MIN_MM = abs(A_MM[1] - L_FOREARM_MM)
    R_WRIST_MAX_SQ_MM2 = R_WRIST_MAX_MM * R_WRIST_MAX_MM
    R_WRIST_MIN_SQ_MM2 = R_WRIST_MIN_MM * R_WRIST_MIN_MM
    A1_BASE_OFFSET_MM = A_MM[0]
    A2_UPPER_ARM_MM = A_MM[1]
    D1_BASE_HEIGHT_MM = D_MM[0]
    D4_FOREARM_MM = D_MM[3]
    D6_TCP_OFFSET_MM = D_MM[5]
    R_TCP_MAX_MM = A1_BASE_OFFSET_MM + R_WRIST_MAX_MM + D6_TCP_OFFSET_MM
    R_TCP_MAX_SQ_MM2 = R_TCP_MAX_MM * R_TCP_MAX_MM
    Z_WRIST_MAX_MM = D1_BASE_HEIGHT_MM + R_WRIST_MAX_MM
    Z_WRIST_MIN_MM = D1_BASE_HEIGHT_MM - R_WRIST_MAX_MM
    Z_TCP_MAX_MM = Z_WRIST_MAX_MM + D6_TCP_OFFSET_MM
    Z_TCP_MIN_MM = Z_WRIST_MIN_MM - D6_TCP_OFFSET_MM
    A1_SQ_MM2 = A1_BASE_OFFSET_MM * A1_BASE_OFFSET_MM
    A2_SQ_MM2 = A2_UPPER_ARM_MM * A2_UPPER_ARM_MM
    D1_SQ_MM2 = D1_BASE_HEIGHT_MM * D1_BASE_HEIGHT_MM
    D4_SQ_MM2 = D4_FOREARM_MM * D4_FOREARM_MM
    D6_SQ_MM2 = D6_TCP_OFFSET_MM * D6_TCP_OFFSET_MM
    DH_TABLE_MM_RAD = tuple(zip(A_MM, D_MM, ALPHA_RAD))
    DH_STEP_PARAMS_STD = tuple(zip(ALPHA_COS, ALPHA_SIN, A_MM, D_MM))
    HOME_WRIST_X_MM = A1_BASE_OFFSET_MM + D4_FOREARM_MM
    HOME_WRIST_Y_MM = 0.0
    HOME_WRIST_Z_MM = D1_BASE_HEIGHT_MM + A2_UPPER_ARM_MM
    HOME_TCP_X_MM = HOME_WRIST_X_MM
    HOME_TCP_Y_MM = 0.0
    HOME_TCP_Z_MM = HOME_WRIST_Z_MM - D6_TCP_OFFSET_MM
    HOME_WRIST_POS_MM = (HOME_WRIST_X_MM, HOME_WRIST_Y_MM, HOME_WRIST_Z_MM)
    HOME_TCP_POS_MM = (HOME_TCP_X_MM, HOME_TCP_Y_MM, HOME_TCP_Z_MM)
    HOME_WRIST_DIST_SQ_MM2 = HOME_WRIST_X_MM * HOME_WRIST_X_MM + HOME_WRIST_Z_MM * HOME_WRIST_Z_MM
    HOME_TCP_DIST_SQ_MM2 = HOME_TCP_X_MM * HOME_TCP_X_MM + HOME_TCP_Z_MM * HOME_TCP_Z_MM
    HOME_WRIST_DIST_MM = math.sqrt(HOME_WRIST_DIST_SQ_MM2)
    HOME_TCP_DIST_MM = math.sqrt(HOME_TCP_DIST_SQ_MM2)
    _BANG_THONG_SO_STD = (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)
    kiem_tra.__defaults__ = kiem_tra.__defaults__[:-1] + (_BANG_THONG_SO_STD,)
    kiem_tra()

    pkg_prefix = __name__.rsplit(".", 1)[0] if "." in __name__ else ""
    dht_name = f"{pkg_prefix}.dh_thuan" if pkg_prefix else "dh_thuan"
    dhn_name = f"{pkg_prefix}.dh_nghich" if pkg_prefix else "dh_nghich"
    dht_mod = _sys.modules.get(dht_name)
    if dht_mod is not None and hasattr(dht_mod, "_refresh_dh_constants"):
        dht_mod._refresh_dh_constants()
    dhn_mod = _sys.modules.get(dhn_name)
    if dhn_mod is not None and hasattr(dhn_mod, "_refresh_dh_constants"):
        dhn_mod._refresh_dh_constants()
    trj_name = f"{pkg_prefix}.trajectory" if pkg_prefix else "trajectory"
    trj_mod = _sys.modules.get(trj_name)
    if trj_mod is not None and hasattr(trj_mod, "_clear_dh_dependent_caches"):
        trj_mod._clear_dh_dependent_caches()
    return {
        "profile": ACTIVE_DH_PROFILE,
        "A_MM": A_MM,
        "D_MM": D_MM,
        "d1_mm": D_MM[0],
        "d6_mm": D_MM[5],
        "base_pad_mm": _ACTIVE_BASE_PAD_MM,
    }


def set_base_pad_and_d6_mm(base_pad_mm=None, d6_mm=None):
    """Cập nhật đồng bộ độ cao đệm đế (cộng vào d1 gốc) và chiều dài đầu bút d6 (mm)."""
    if base_pad_mm is None:
        pad_val = float(_ACTIVE_BASE_PAD_MM)
    else:
        if isinstance(base_pad_mm, bool) or not isinstance(base_pad_mm, (int, float)):
            raise ValueError(f"Độ cao đệm đế base_pad_mm phải là số thực trong [-50, 200] mm, nhận {base_pad_mm!r}")
        pad_val = float(base_pad_mm)
        if not math.isfinite(pad_val) or pad_val < -50.0 or pad_val > 200.0:
            raise ValueError(f"Độ cao đệm đế base_pad_mm phải trong [-50, 200] mm, nhận {base_pad_mm!r}")

    if d6_mm is None:
        d6_val = float(D_MM[5])
    else:
        if isinstance(d6_mm, bool) or not isinstance(d6_mm, (int, float)):
            raise ValueError(f"Chiều dài đầu công tác d6_mm phải là số thực trong (0, 600] mm, nhận {d6_mm!r}")
        d6_val = float(d6_mm)
        if not math.isfinite(d6_val) or d6_val <= 0.0 or d6_val > 600.0:
            raise ValueError(f"Chiều dài đầu công tác d6_mm phải trong (0, 600] mm, nhận {d6_mm!r}")

    a_new = tuple(_FILE_DEFAULT_A_MM)
    d_new = (
        float(_FILE_DEFAULT_D_MM[0]) + pad_val,
        _FILE_DEFAULT_D_MM[1],
        _FILE_DEFAULT_D_MM[2],
        _FILE_DEFAULT_D_MM[3],
        _FILE_DEFAULT_D_MM[4],
        d6_val,
    )
    if abs(pad_val) < 1e-9 and abs(d6_val - float(_FILE_DEFAULT_D_MM[5])) < 1e-9:
        prof_key = "file_default"
    elif abs(pad_val) < 1e-9:
        prof_key = f"custom_d6_{d6_val:g}"
    else:
        prof_key = f"custom_pad_{pad_val:g}_d6_{d6_val:g}"
    return _apply_dh_geometry(a_new, d_new, prof_key, base_pad_mm=pad_val)


def set_active_dh_profile(profile_or_d6_mm="file_default"):
    """Đồng bộ nguyên tử thông số DH (A_MM, D_MM, d6_mm) xuyên suốt thong_so_robot, dh_thuan và dh_nghich."""
    if isinstance(profile_or_d6_mm, (int, float)) and not isinstance(profile_or_d6_mm, bool):
        d6_new = float(profile_or_d6_mm)
        if not math.isfinite(d6_new) or d6_new <= 0.0 or d6_new > 600.0:
            raise ValueError(f"Chiều dài đầu công tác d6_mm phải trong (0, 600] mm, nhận {profile_or_d6_mm!r}")
        pad_val = float(_ACTIVE_BASE_PAD_MM)
        a_new = _FILE_DEFAULT_A_MM
        d_new = (float(_FILE_DEFAULT_D_MM[0]) + pad_val, *_FILE_DEFAULT_D_MM[1:5], d6_new)
        if abs(pad_val) < 1e-9 and abs(d6_new - float(_FILE_DEFAULT_D_MM[5])) < 1e-9:
            prof_key = "file_default"
        elif abs(pad_val) < 1e-9:
            prof_key = f"custom_d6_{d6_new:g}"
        else:
            prof_key = f"custom_pad_{pad_val:g}_d6_{d6_new:g}"
        return _apply_dh_geometry(a_new, d_new, prof_key, base_pad_mm=pad_val)

    key_raw = str("file_default" if profile_or_d6_mm is None else (profile_or_d6_mm or "file_default")).strip()
    prof_key = _DH_PROFILE_ALIASES.get(key_raw, key_raw)
    if prof_key == "file_default":
        a_new = _FILE_DEFAULT_A_MM
        d_new = _FILE_DEFAULT_D_MM
    else:
        prof = get_dh_profile(prof_key)
        a_new = tuple(float(x) for x in prof["A_MM"])
        d_new = tuple(float(x) for x in prof["D_MM"])
    return _apply_dh_geometry(a_new, d_new, prof_key, base_pad_mm=DEFAULT_BASE_PAD_MM)


TRAJ_LIMIT_PRESETS = {
    "MẶC ĐỊNH": {"v_rps": DEFAULT_MOTOR_RPS, "a_rps2": DEFAULT_MOTOR_ACCEL_RPS2, "spacing_mm": 2.0},
    "AN TOÀN": {"v_rps": (25.0,) * 6, "a_rps2": (2.85,) * 6, "spacing_mm": None},
    "TIÊU CHUẨN": {"v_rps": (50.0,) * 6, "a_rps2": (5.0,) * 6, "spacing_mm": None},
    "NHANH": {"v_rps": (50.0,) * 6, "a_rps2": (10.0,) * 6, "spacing_mm": None},
    "CAO NHẤT": {"v_rps": (125.0,) * 6, "a_rps2": (50.0,) * 6, "spacing_mm": None},
    "TRẦN NEMA 23": {"v_rps": SAFE_MOTOR_RPS_45V, "a_rps2": SAFE_MOTOR_ACCEL_RPS2_45V, "spacing_mm": None},
}

_PRESET_KEY_NORM_MAP = {
    "MAC DINH": "MẶC ĐỊNH",
    "DEFAULT": "MẶC ĐỊNH",
    "AN TOAN": "AN TOÀN",
    "SAFE": "AN TOÀN",
    "TIEU CHUAN": "TIÊU CHUẨN",
    "STANDARD": "TIÊU CHUẨN",
    "NHANH": "NHANH",
    "TOI UU NHANH": "NHANH",
    "FAST": "NHANH",
    "CAO NHAT": "CAO NHẤT",
    "MAX": "CAO NHẤT",
    "TRAN NEMA 23": "TRẦN NEMA 23",
    "TRAN NEMA23": "TRẦN NEMA 23",
    "TRAN NEMA23 45V": "TRẦN NEMA 23",
    "TRAN NEMA 23 45V": "TRẦN NEMA 23",
    "NEMA23": "TRẦN NEMA 23",
    "NEMA 23": "TRẦN NEMA 23",
}


def get_limit_preset(name: str = "MẶC ĐỊNH") -> dict:
    """Trả về bộ preset giới hạn vận tốc (v/s) và gia tốc (v/s²) cho 6 trục theo tên preset UI."""
    import unicodedata

    raw = str(name or "MẶC ĐỊNH").strip()
    if raw.upper() in TRAJ_LIMIT_PRESETS:
        key = raw.upper()
    else:
        deacc = "".join(
            ch for ch in unicodedata.normalize("NFD", raw) if unicodedata.category(ch) != "Mn"
        ).replace("Đ", "D").replace("đ", "d")
        norm = " ".join(deacc.replace("_", " ").replace("-", " ").upper().split())
        key = _PRESET_KEY_NORM_MAP.get(norm)
        if key is None:
            raise ValueError(
                f"Preset giới hạn không hợp lệ: {name!r}; hỗ trợ {tuple(TRAJ_LIMIT_PRESETS)}"
            )
    entry = TRAJ_LIMIT_PRESETS[key]
    return {
        "preset": key,
        "v_rps": tuple(float(x) for x in entry["v_rps"]),
        "a_rps2": tuple(float(x) for x in entry["a_rps2"]),
        "spacing_mm": entry["spacing_mm"],
    }


def copy_k1_limits(v_rps, a_rps2) -> dict:
    """Sao chép giới hạn V (v/s) và A (v/s²) của trục K1 sang cả 6 trục (K1..K6)."""
    v_seq = normalize_motor_ppr(v_rps, name="v_rps")
    a_seq = normalize_motor_ppr(a_rps2, name="a_rps2")
    v1 = float(v_seq[0])
    a1 = float(a_seq[0])
    return {"v_rps": (v1,) * 6, "a_rps2": (a1,) * 6}
