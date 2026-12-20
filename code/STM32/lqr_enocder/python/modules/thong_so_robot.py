# v345
"""Thông số robot dùng chung cho tinh_quy_dao.py, dh_nghich.py và dh_thuan.py.

Chỉ sửa bảng dưới đây: a, d tính bằng mm; alpha và giới hạn khớp tính bằng độ.
Khởi động lại chương trình sau khi sửa để các mô đun đọc giá trị mới.
"""

import math
from _thread import RLock as _RLock

DH_GEOMETRY_LOCK = _RLock()

DEG_TO_RAD = math.pi / 180.0

#                 Khớp 1  Khớp 2  Khớp 3  Khớp 4  Khớp 5  Khớp 6
A_MM =          (   55.0,  330.0,    0.0,    0.0,    0.0,    0.0)
D_MM =          (  134.0,    0.0,    0.0,  373.0,    0.0,  258)
_FILE_DEFAULT_A_MM = tuple(A_MM)
_FILE_DEFAULT_D_MM = tuple(D_MM)
ALPHA_DO =      (   90.0,    0.0,   90.0,  -90.0,   90.0,    0.0)
Q_MIN_DO =      ( -170.0,   30,  -60.0, -180.0, -120.0, -360.0)
Q_MAX_DO =      (  170.0,  130.0,   90,  180.0,  120.0,  360.0)
Q_HOME_DO =     (    0.0,   90.0,    0.0,    0.0,  -90.0,    0.0)
Q_HOME_RAD =    tuple(math.radians(x) for x in Q_HOME_DO)
Q_SPAN_DO =     tuple(hi - lo for lo, hi in zip(Q_MIN_DO, Q_MAX_DO))
MICRO_JOG_MIN_DO = 0.001
MANUAL_GRID_DT_S = 0.02
MANUAL_GRID_US = round(MANUAL_GRID_DT_S * 1000000)
FIRMWARE_MAX_STEP_HZ = 50000.0
STEP_LIMIT_HZ = FIRMWARE_MAX_STEP_HZ
FIRMWARE_MAX_ACCEL_HZ_S = 20000.0
MOTOR_PULSES_PER_REV = 4000.0
GEAR_RATIOS = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
# Phân biệt rạch ròi 3 khái niệm xung (CẤM nhầm lẫn 1000 vs 4000 vs 400):
# - Đĩa quang encoder gắn đuôi motor 57HSE2.2N/57HSE3N: 1,000 vạch/vòng -> mỗi pha EA+ hoặc EB+ xuất 1,000 xung vuông/vòng motor.
# - Timer Quadrature x4 (TI12) STM32H723: đếm 4 cạnh (A↑, B↑, A↓, B↓) -> 4,000 counts/vòng motor (cố định phần cứng).
# - Xung lệnh STEP từ STM32 cấp vào PUL+ Driver HBS57: mặc định 4000 STEP/vòng theo DIP SW1..SW4 (khớp 1:1 encoder 4000 counts/vòng).
MOTOR_ENCODER_OPTICAL_PPR = 1000.0
ENCODER_QUADRATURE_MULT = 4
ENCODER_COUNTS_PER_REV = MOTOR_ENCODER_OPTICAL_PPR * ENCODER_QUADRATURE_MULT
DEFAULT_MOTOR_RPS = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
DEFAULT_MOTOR_ACCEL_RPS2 = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
SAFE_MOTOR_RPS_45V = (4.5, 11.7, 13.9, 11.9, 11.7, 1.5)
SAFE_MOTOR_ACCEL_RPS2_45V = (6.0, 25.0, 30.0, 30.0, 29.0, 4.0)
CAD_LINK_MASSES_KG = (7.5041, 1.0470, 4.7463, 2.3141, 1.0767, 0.0409)
JOINT_REF_INERTIA_KGM2 = (0.018050, 0.346920, 0.597000, 0.056628, 0.022932, 0.000028)
GEARBOX_TORQUE_LIMITS_NM = (22.5, 128.0, 110.0, 41.5, 26.5, 0.85)
GEARBOX_RATED_TR_NM = (22.5, 128.0, 54.0, 30.0, 30.0, 0.85)
HARMONIC_F_NOM_HZ = 16.60
HARMONIC_ZETA = 0.035
PVT_MAX_STEP_HZ = 200000.0
PVT_SLOT_US = 2.5
PVT_VEL_SCALE = 0.16
SUPPORTED_BAUDS = (460800, 921600, 2000000)

def _pos_float(val, msg):
    if isinstance(val, bool):
        raise ValueError(msg)
    try:
        fv = float(val)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(msg) from exc
    if not math.isfinite(fv) or fv <= 0.0:
        raise ValueError(msg)
    return fv

def normalize_motor_ppr(motor_ppr=MOTOR_PULSES_PER_REV, *, name="motor_ppr"):
    """Chuẩn hóa motor_ppr dạng vô hướng hoặc chuỗi 6 phần tử thành tuple 6 float dương hữu hạn."""
    if motor_ppr is None:
        return (float(MOTOR_PULSES_PER_REV),) * 6
    scalar_msg = f"{name} phải là số dương hữu hạn hoặc chuỗi 6 phần tử, nhận được {motor_ppr!r}"
    if isinstance(motor_ppr, (bool, int, float, str)):
        return (_pos_float(motor_ppr, scalar_msg),) * 6
    try:
        items = list(motor_ppr)
    except TypeError:
        return (_pos_float(motor_ppr, scalar_msg),) * 6
    if len(items) != 6:
        raise ValueError(f"{name} dạng chuỗi phải có đúng 6 phần tử cho 6 trục, nhận được {len(items)} phần tử")
    return tuple(
        _pos_float(item, f"{name} trục {ax} phải là số dương hữu hạn, nhận được {item!r}")
        for ax, item in enumerate(items, 1)
    )

def steps_per_degree_for_ppr(ppr=MOTOR_PULSES_PER_REV):
    """Trả về bộ 6 hệ số STEP/độ theo vi bước Driver HBS57 (vô hướng hoặc 6 trục riêng biệt, vd. 400..6400 PPR)."""
    ppr_vec = normalize_motor_ppr(ppr, name="ppr")
    inv_360 = 1.0 / 360.0
    return tuple(float(ratio) * ppr_i * inv_360 for ratio, ppr_i in zip(GEAR_RATIOS, ppr_vec))

def step_scales(motor_ppr=MOTOR_PULSES_PER_REV, *, ppr=None):
    """Trả về bộ 6 hệ số STEP/độ cho motor_ppr vô hướng (int) hoặc bộ 6 trục riêng biệt."""
    return steps_per_degree_for_ppr(motor_ppr if ppr is None else ppr)

def encoder_counts_per_degree(optical_ppr=MOTOR_ENCODER_OPTICAL_PPR, quadrature=ENCODER_QUADRATURE_MULT):
    """Trả về bộ 6 hệ số Encoder counts/độ trên STM32 Timer TI12 x4 (mặc định 1000 PPR * 4 = 4000 counts/vòng motor)."""
    ppr_val = float(optical_ppr)
    quad_val = float(quadrature)
    if not math.isfinite(ppr_val) or ppr_val <= 0.0 or not math.isfinite(quad_val) or quad_val <= 0.0:
        raise ValueError(f"optical_ppr ({optical_ppr!r}) và quadrature ({quadrature!r}) phải dương hữu hạn")
    factor = (ppr_val * quad_val) / 360.0
    return tuple(ratio * factor for ratio in GEAR_RATIOS)
Q_HOME_COS = tuple(math.cos(x) for x in Q_HOME_RAD)
Q_HOME_SIN = tuple(math.sin(x) for x in Q_HOME_RAD)
ALPHA_COS = tuple(0.0 if a % 360.0 in (90.0, 270.0) else 1.0 if a % 360.0 == 0.0 else -1.0 if a % 360.0 == 180.0 else math.cos(math.radians(a)) for a in ALPHA_DO)
ALPHA_SIN = tuple(0.0 if a % 360.0 in (0.0, 180.0) else 1.0 if a % 360.0 == 90.0 else -1.0 if a % 360.0 == 270.0 else math.sin(math.radians(a)) for a in ALPHA_DO)

def _sync_dh_derived():
    """Tính đồng bộ toàn bộ hằng dẫn xuất DH từ A_MM và D_MM hiện hành."""
    global E_SHOULDER_MM, L_FOREARM_MM, L_FOREARM_SQ_MM2, A2_SQ_PLUS_L3_SQ_MM2
    global DENOM_2A2L3_MM2, INV_2A2L3_MM2, PHI_ELBOW_RAD, R_WRIST_MAX_MM, R_WRIST_MIN_MM
    global DH_STEP_PARAMS_STD, HOME_WRIST_POS_MM, HOME_TCP_POS_MM, _BANG_THONG_SO_STD
    E_SHOULDER_MM = D_MM[1] + D_MM[2]
    L_FOREARM_MM = math.hypot(A_MM[2], D_MM[3])
    L_FOREARM_SQ_MM2 = A_MM[2] * A_MM[2] + D_MM[3] * D_MM[3]
    A2_SQ_PLUS_L3_SQ_MM2 = A_MM[1] * A_MM[1] + L_FOREARM_SQ_MM2
    DENOM_2A2L3_MM2 = 2.0 * A_MM[1] * L_FOREARM_MM
    INV_2A2L3_MM2 = 1.0 / DENOM_2A2L3_MM2 if DENOM_2A2L3_MM2 > 1e-30 else 0.0
    PHI_ELBOW_RAD = math.atan2(D_MM[3], A_MM[2])
    R_WRIST_MAX_MM = A_MM[1] + L_FOREARM_MM
    R_WRIST_MIN_MM = abs(A_MM[1] - L_FOREARM_MM)
    DH_STEP_PARAMS_STD = tuple(zip(ALPHA_COS, ALPHA_SIN, A_MM, D_MM))
    wx, wz = A_MM[0] + D_MM[3], D_MM[0] + A_MM[1]
    HOME_WRIST_POS_MM = (wx, 0.0, wz)
    HOME_TCP_POS_MM = (wx, 0.0, wz - D_MM[5])
    _BANG_THONG_SO_STD = (A_MM, D_MM, ALPHA_DO, Q_MIN_DO, Q_MAX_DO, Q_HOME_DO)

_sync_dh_derived()
_STD_ALPHA_DO = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)
_ZERO_A_INDICES = (2, 3, 4, 5)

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
    "file_default": {"label": "Mặc định trong thong_so_robot.py (a2=330, d1=134, d4=373, d6=258.0 mm)", "A_MM": _FILE_DEFAULT_A_MM, "D_MM": _FILE_DEFAULT_D_MM},
    "standard_136": {"label": "Chuẩn mặc định mặt bích/ngắn (a2=320, d1=130, d4=360, d6=136.0 mm)", "A_MM": (55.0, 320.0, 0.0, 0.0, 0.0, 0.0), "D_MM": (130.0, 0.0, 0.0, 360.0, 0.0, 136.0)},
    "solidworks_2024_brush_258": {"label": "CAD SolidWorks 2024 + Gá bút thư pháp đồng trục (a2=330, d1=131, d4=365, d6=258.6148 mm)", "A_MM": (55.0, 330.0, 0.0, 0.0, 0.0, 0.0), "D_MM": (131.0, 0.0, 0.0, 365.0, 0.0, 258.6148)},
}
_DH_PROFILE_ALIASES = {
    "thong_so_robot": "file_default", "default": "standard_136",
    "stm32_default_136": "standard_136", "flange_136": "standard_136",
    "calligraphy_cad_258": "solidworks_2024_brush_258", "cad_258": "solidworks_2024_brush_258",
}
ACTIVE_DH_PROFILE = "file_default"
DEFAULT_BASE_PAD_MM = 0.0
_ACTIVE_BASE_PAD_MM = DEFAULT_BASE_PAD_MM
_ACTIVE_BASE_PROFILE = "file_default"
_ACTIVE_BASE_A_MM = _FILE_DEFAULT_A_MM
_ACTIVE_BASE_D_MM = _FILE_DEFAULT_D_MM

def get_file_default_d6_mm() -> float:
    """Trả về chiều dài đầu bút d6 (mm) mặc định lưu trong thong_so_robot.py."""
    return float(_FILE_DEFAULT_D_MM[5])

def get_active_base_pad_mm() -> float:
    """Trả về độ cao đệm đế base_pad_mm hiện hành (mm) đang cộng vào d1."""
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
    global A_MM, D_MM, ACTIVE_DH_PROFILE, _ACTIVE_BASE_PAD_MM
    global _ACTIVE_BASE_PROFILE, _ACTIVE_BASE_A_MM, _ACTIVE_BASE_D_MM
    with DH_GEOMETRY_LOCK:
        A_MM, D_MM = tuple(float(x) for x in a_new), tuple(float(x) for x in d_new)
        ACTIVE_DH_PROFILE, _ACTIVE_BASE_PAD_MM = prof_key, float(base_pad_mm)
        if prof_key in DH_PROFILES:
            _ACTIVE_BASE_PROFILE = prof_key
            _ACTIVE_BASE_A_MM = tuple(float(x) for x in DH_PROFILES[prof_key]["A_MM"])
            _ACTIVE_BASE_D_MM = tuple(float(x) for x in DH_PROFILES[prof_key]["D_MM"])
        _sync_dh_derived()
        kiem_tra.__defaults__ = kiem_tra.__defaults__[:-1] + (_BANG_THONG_SO_STD,)
        kiem_tra()
        pkg_prefix = __name__.rsplit(".", 1)[0] if "." in __name__ else ""
        for sub, hook in (("dh_thuan", "_refresh_dh_constants"), ("dh_nghich", "_refresh_dh_constants"), ("trajectory", "_clear_dh_dependent_caches")):
            mod = _sys.modules.get(f"{pkg_prefix}.{sub}" if pkg_prefix else sub)
            fn = getattr(mod, hook, None) if mod is not None else None
            if fn is not None:
                fn()
        return {"profile": ACTIVE_DH_PROFILE, "A_MM": A_MM, "D_MM": D_MM, "d1_mm": D_MM[0], "d6_mm": D_MM[5], "base_pad_mm": _ACTIVE_BASE_PAD_MM}

def _checked_range_mm(val, lo, hi, strict_lo, label):
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{label} phải là số thực, nhận {val!r}")
    fv = float(val)
    if (not math.isfinite(fv)) or (fv <= lo if strict_lo else fv < lo) or (fv > hi):
        raise ValueError(f"{label} ngoài miền cho phép, nhận {val!r}")
    return fv

def set_base_pad_and_d6_mm(base_pad_mm=None, d6_mm=None):
    """Cập nhật đồng bộ độ cao đệm đế (cộng vào d1 gốc của hồ sơ nền) và chiều dài đầu bút d6 (mm)."""
    with DH_GEOMETRY_LOCK:
        pad_val = float(_ACTIVE_BASE_PAD_MM) if base_pad_mm is None else _checked_range_mm(base_pad_mm, -50.0, 200.0, False, "Độ cao đệm đế base_pad_mm [-50, 200] mm")
        d6_val = float(D_MM[5]) if d6_mm is None else _checked_range_mm(d6_mm, 0.0, 600.0, True, "Chiều dài đầu công tác d6_mm (0, 600] mm")
        base_a = tuple(float(x) for x in _ACTIVE_BASE_A_MM)
        base_d = tuple(float(x) for x in _ACTIVE_BASE_D_MM)
        d_new = (base_d[0] + pad_val, *base_d[1:5], d6_val)
        if abs(pad_val) < 1e-9 and abs(d6_val - base_d[5]) < 1e-9:
            prof_key = _ACTIVE_BASE_PROFILE
        elif abs(pad_val) < 1e-9:
            prof_key = f"custom_d6_{d6_val:g}"
        else:
            prof_key = f"custom_pad_{pad_val:g}_d6_{d6_val:g}"
        return _apply_dh_geometry(base_a, d_new, prof_key, base_pad_mm=pad_val)

def set_active_dh_profile(profile_or_d6_mm="file_default", preserve_base_pad=False):
    """Đồng bộ nguyên tử thông số DH (A_MM, D_MM, d6_mm) xuyên suốt thong_so_robot, dh_thuan và dh_nghich."""
    with DH_GEOMETRY_LOCK:
        if isinstance(profile_or_d6_mm, (int, float)) and not isinstance(profile_or_d6_mm, bool):
            return set_base_pad_and_d6_mm(d6_mm=profile_or_d6_mm)
        key_raw = str("file_default" if profile_or_d6_mm is None else (profile_or_d6_mm or "file_default")).strip()
        prof_key = _DH_PROFILE_ALIASES.get(key_raw, key_raw)
        if prof_key == "file_default":
            a_new, d_base = _FILE_DEFAULT_A_MM, _FILE_DEFAULT_D_MM
        else:
            prof = get_dh_profile(prof_key)
            a_new, d_base = tuple(float(x) for x in prof["A_MM"]), tuple(float(x) for x in prof["D_MM"])
        pad_val = float(_ACTIVE_BASE_PAD_MM) if preserve_base_pad else DEFAULT_BASE_PAD_MM
        d_new = (float(d_base[0]) + pad_val, *d_base[1:]) if abs(pad_val) >= 1e-9 else d_base
        return _apply_dh_geometry(a_new, d_new, prof_key, base_pad_mm=pad_val)

_PVT_RPS_CAP_4000 = (50.0, 50.0, 50.0, 12.5, 12.5, 12.5)
def _scaled_limit_preset(scale, cap=False):
    return {
        "v_rps": tuple(round(min(v * scale, c) if cap else v * scale, 2) for v, c in zip(SAFE_MOTOR_RPS_45V, _PVT_RPS_CAP_4000)),
        "a_rps2": tuple(round(min(a * scale, 50.0) if cap else a * scale, 2) for a in SAFE_MOTOR_ACCEL_RPS2_45V),
        "spacing_mm": None,
    }

TRAJ_LIMIT_PRESETS = {
    "MẶC ĐỊNH": {"v_rps": DEFAULT_MOTOR_RPS, "a_rps2": DEFAULT_MOTOR_ACCEL_RPS2, "spacing_mm": 2.0},
    "AN TOÀN": _scaled_limit_preset(0.55),
    "TIÊU CHUẨN": _scaled_limit_preset(0.80),
    "NHANH": _scaled_limit_preset(1.15, cap=True),
    "CAO NHẤT": _scaled_limit_preset(1.30, cap=True),
    "TRẦN NEMA 23": {"v_rps": SAFE_MOTOR_RPS_45V, "a_rps2": SAFE_MOTOR_ACCEL_RPS2_45V, "spacing_mm": None},
}
_PRESET_KEY_NORM_MAP = {
    "MAC DINH": "MẶC ĐỊNH", "DEFAULT": "MẶC ĐỊNH", "AN TOAN": "AN TOÀN", "SAFE": "AN TOÀN",
    "TIEU CHUAN": "TIÊU CHUẨN", "STANDARD": "TIÊU CHUẨN", "NHANH": "NHANH", "TOI UU NHANH": "NHANH",
    "FAST": "NHANH", "CAO NHAT": "CAO NHẤT", "MAX": "CAO NHẤT", "TRAN NEMA 23": "TRẦN NEMA 23",
    "TRAN NEMA23": "TRẦN NEMA 23", "TRAN NEMA23 45V": "TRẦN NEMA 23", "TRAN NEMA 23 45V": "TRẦN NEMA 23",
    "NEMA23": "TRẦN NEMA 23", "NEMA 23": "TRẦN NEMA 23",
}

def get_limit_preset(name: str = "MẶC ĐỊNH") -> dict:
    """Trả về bộ preset giới hạn vận tốc (v/s) và gia tốc (v/s²) cho 6 trục theo tên preset UI."""
    import unicodedata
    raw = str(name or "MẶC ĐỊNH").strip()
    if raw.upper() in TRAJ_LIMIT_PRESETS:
        key = raw.upper()
    else:
        deacc = "".join(ch for ch in unicodedata.normalize("NFD", raw) if unicodedata.category(ch) != "Mn").replace("Đ", "D").replace("đ", "d")
        norm = " ".join(deacc.replace("_", " ").replace("-", " ").upper().split())
        key = _PRESET_KEY_NORM_MAP.get(norm)
        if key is None:
            raise ValueError(f"Preset giới hạn không hợp lệ: {name!r}; hỗ trợ {tuple(TRAJ_LIMIT_PRESETS)}")
    entry = TRAJ_LIMIT_PRESETS[key]
    return {"preset": key, "v_rps": tuple(float(x) for x in entry["v_rps"]), "a_rps2": tuple(float(x) for x in entry["a_rps2"]), "spacing_mm": entry["spacing_mm"]}

def copy_k1_limits(v_rps, a_rps2) -> dict:
    """Sao chép giới hạn V (v/s) và A (v/s²) của trục K1 sang cả 6 trục (K1..K6)."""
    v_seq = normalize_motor_ppr(v_rps, name="v_rps")
    a_seq = normalize_motor_ppr(a_rps2, name="a_rps2")
    return {"v_rps": (float(v_seq[0]),) * 6, "a_rps2": (float(a_seq[0]),) * 6}

def infer_ppr_vec_from_scales(scales, fallback_ppr=MOTOR_PULSES_PER_REV):
    """Suy ra bộ 6 giá trị STEP/vòng của Driver từ mảng 6 hệ số STEP/độ."""
    fb_tup = normalize_motor_ppr(fallback_ppr, name="fallback_ppr")
    if scales is None:
        return fb_tup
    try:
        vals = [float(x) for x in scales]
    except (TypeError, ValueError):
        return fb_tup
    if len(vals) != 6 or any((not math.isfinite(x)) or x <= 0.0 for x in vals):
        return fb_tup
    return tuple(round(v * 360.0 / float(gr), 6) for v, gr in zip(vals, GEAR_RATIOS))

class _LazyNumpyProxy:
    __slots__ = ("_ns", "_on_load")

    def __init__(self, ns, on_load=None):
        self._ns, self._on_load = ns, on_load

    def __getattr__(self, item):
        if self._on_load is not None:
            return getattr(self._on_load(), item)
        import numpy as _np
        self._ns["np"] = _np
        return getattr(_np, item)

def make_lazy_np(ns, on_load=None):
    """Factory proxy nạp lười NumPy cho các module đã nhập sẵn thong_so_robot."""
    return _LazyNumpyProxy(ns, on_load)

class suppress:
    __slots__ = ("_excs",)
    def __init__(self, *excs): self._excs = excs
    def __enter__(self): pass
    def __exit__(self, exctype, _excinst, _exctb): return exctype is not None and issubclass(exctype, self._excs)

class LazyMod:
    __slots__ = ("_mod_name", "_mod")
    def __init__(self, mod_name): self._mod_name, self._mod = mod_name, None
    def __getattr__(self, name):
        if (mod := self._mod) is None: mod = self._mod = __import__(self._mod_name, fromlist=["*"])
        return getattr(mod, name)

def lru_get(cache, key):
    if (val := cache.get(key)) is not None:
        if hasattr(cache, "move_to_end"): cache.move_to_end(key)
        else: cache[key] = cache.pop(key)
    return val

def lru_put(cache, key, val, limit=64):
    if key in cache: del cache[key]
    cache[key] = val
    while len(cache) > limit: cache.pop(next(iter(cache)))

_Q_LIM_ARRAYS_CACHE = None

def get_q_limit_arrays(np_mod=None):
    global _Q_LIM_ARRAYS_CACHE
    if _Q_LIM_ARRAYS_CACHE is None:
        if np_mod is None: import numpy as np_mod
        _Q_LIM_ARRAYS_CACHE = (np_mod.asarray(Q_MIN_DO, dtype=np_mod.float64), np_mod.asarray(Q_MAX_DO, dtype=np_mod.float64))
    return _Q_LIM_ARRAYS_CACHE
