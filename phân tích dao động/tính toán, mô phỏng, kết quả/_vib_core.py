# -*- coding: utf-8 -*-
r"""_vib_core.py — Lõi SSOT v509/v510/v511, Động lực học 2-Mass Collocated (0 Skyhook,
đủ -1.0*tau_el ĐL III Newton), Shaper/Notch/Q31 và Kernel tăng tốc Numba (cache=False)
cho toàn bộ Pipeline Phân tích Dao động 01..09 (E:\DATN\phân tích dao động\tính toán, mô phỏng, kết quả)."""

from __future__ import annotations

import sys
sys.dont_write_bytecode = True

import copy, hashlib, json, math, os, re, shutil, subprocess, threading
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.linalg import eigvals, eigvalsh, expm, solve_continuous_lyapunov, solve_discrete_lyapunov
from scipy.signal import lfilter
from scipy.stats import beta as beta_dist

# ==============================================================================
# 1. ĐƯỜNG DẪN SSOT DUY NHẤT (CHỈ DÙNG NHÁNH lqr_enocder) & TIỆN ÍCH CHUNG
# ==============================================================================
ROOT_SIM_DIR = Path(__file__).resolve().parent
DATN_ROOT = Path(r"E:\DATN")
LQR_ENC_ROOT = DATN_ROOT / "code" / "STM32" / "lqr_enocder"
PY_MODULES_DIR = LQR_ENC_ROOT / "python"
FW_INC_DIR = LQR_ENC_ROOT / "stm" / "ENCODER" / "Core" / "Inc"
FW_SRC_DIR = LQR_ENC_ROOT / "stm" / "ENCODER" / "Core" / "Src"
CAD_JSON_PATH = DATN_ROOT / "LQR" / "mujoco" / "v2" / "thong_so_robot_ctay_rb_new5.json"
CHAR_DIR = DATN_ROOT / "code" / "tool_ghep_ki_tu" / "new"

MOD_DIRS: Dict[str, Path] = {
    "01": ROOT_SIM_DIR / "01_Thong_So_Vat_Ly_Va_Mo_Hinh_Dong_Luc_Hoc",
    "02": ROOT_SIM_DIR / "02_Phan_Tich_Modal_Va_Ban_Do_Tan_So_Rieng",
    "03": ROOT_SIM_DIR / "03_Cong_Huong_Dong_Co_Buoc_Hop_So_K1_K2_K3",
    "04": ROOT_SIM_DIR / "04_So_Sanh_Lua_Chon_Giai_Phap_Chong_Rung",
    "05": ROOT_SIM_DIR / "05_Mo_Phong_Quy_Dao_Thu_Phap_Thuc_Te",
    "06": ROOT_SIM_DIR / "06_Tong_Hop_Ket_Qua_Va_Thong_So_Nhung",
    "07": ROOT_SIM_DIR / "07_Chung_Minh_Lyapunov_Va_Monte_Carlo_Ben_Vung",
    "08": ROOT_SIM_DIR / "08_Ban_Do_Tan_So_Vung_Viet_225_Tu_The_Va_FRF",
    "09": ROOT_SIM_DIR / "09_Bu_Do_Vong_Dan_Hoi_TCP_Backlash_Va_StickSlip_LuGre",
}
EXPECTED_PNGS: List[Path] = [
    MOD_DIRS["01"] / "fig01_mo_hinh_2_khoi_spong_va_thong_so.png",
    MOD_DIRS["02"] / "fig02_tan_so_rieng_6_mode_va_mode_shape.png",
    MOD_DIRS["02"] / "fig03_ban_do_tan_so_rieng_khong_gian_lam_viec.png",
    MOD_DIRS["03"] / "fig04_bieu_do_campbell_cong_huong_buoc_va_vi_buoc.png",
    MOD_DIRS["03"] / "fig05_giai_thich_lac_k1_va_ac_ac_k2_k3.png",
    MOD_DIRS["04"] / "fig06_duong_cong_do_nhay_zv_zvd_ei_2mode.png",
    MOD_DIRS["04"] / "fig07_so_sanh_toan_dien_7_phuong_an.png",
    MOD_DIRS["05"] / "fig08_dap_ung_tcp_chu_thu_phap_truoc_va_sau.png",
    MOD_DIRS["05"] / "fig09_pho_fft_dao_dong_6_khop.png",
    MOD_DIRS["07"] / "fig10_chung_minh_on_dinh_lyapunov_va_iss.png",
    MOD_DIRS["07"] / "fig11_chung_nhan_monte_carlo_5000_mau.png",
    MOD_DIRS["08"] / "fig12_ban_do_tan_so_vung_viet_225_tu_the_va_frf.png",
    MOD_DIRS["09"] / "fig13_bu_do_vong_tcp_backlash_lugre_va_iso9283.png",
]

GRAVITY_M_S2 = 9.80665
LUGRE_SIGMA0_SSOT = np.array([1600.0, 4200.0, 3600.0, 950.0, 720.0, 120.0], dtype=np.float64)
LUGRE_SIGMA1_SSOT = np.array([14.0, 38.0, 29.0, 4.2, 2.5, 0.08], dtype=np.float64)
PALETTE: Dict[str, str] = {
    "navy": "#1E3A5F", "blue": "#2563EB", "teal": "#0F766E", "emerald": "#059669",
    "amber": "#D97706", "crimson": "#B91C1C", "purple": "#6D28D9", "slate": "#475569", "light_bg": "#F8FAFC",
}

if str(PY_MODULES_DIR) not in sys.path:
    sys.path.insert(0, str(PY_MODULES_DIR))
from modules import dh_nghich, dh_thuan, lqr_encoder_ctrl as lec, thong_so_robot as tsr, vibration_shaper as vs  # noqa: E402
_ = getattr(vs, "design_ei", None)  # Pre-warm lazy _EXT_SRC on main thread (tránh race ThreadPoolExecutor ở run_09)


def configure_matplotlib_style() -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["DejaVu Sans", "Segoe UI", "Arial"],
        "axes.unicode_minus": False, "font.size": 9.5, "axes.titlesize": 10.8,
        "axes.titleweight": "bold", "axes.labelsize": 9.5, "xtick.labelsize": 8.8,
        "ytick.labelsize": 8.8, "legend.fontsize": 8.4,
        "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white",
    })


def style_axis(ax: Any) -> None:
    ax.spines["top"].set_visible(False); ax.spines["right"].set_visible(False)
    ax.spines["left"].set_color("#334155"); ax.spines["bottom"].set_color("#334155")
    ax.grid(True, linestyle="--", linewidth=0.55, alpha=0.45, color="#94A3B8")


# Giữ nguyên dấu chấm ngăn cách hàng nghìn kiểu VN (vd "5.000 mẫu", "5.000 lần"), chuyển mọi dấu thập phân '.' -> ','
_VN_DEC_RE = re.compile(r"(?<=\d)\.(?=\d)(?!000(?:\s*(?:mẫu|lần|MẪU|LẦN)\b))")


def fmt_vn(val: float, decimals: int = 2, signed: bool = False) -> str:
    """Định dạng số thập phân chuẩn tiếng Việt dùng dấu phẩy ',' (VD: 12,25; +0,408)."""
    s = f"{float(val):+.{decimals}f}" if signed else f"{float(val):.{decimals}f}"
    return s.replace(".", ",")


def vn_text(text: str) -> str:
    """Chuyển dấu thập phân '.' -> ',' giữa 2 chữ số (dùng '{,}' trong $...$ mathtext; giữ nguyên A.xlsx, 10^{-2}, v515)."""
    s = str(text)
    if "." not in s:
        return s
    if "$" not in s:
        return _VN_DEC_RE.sub(",", s)
    parts = s.split("$")
    for idx in range(len(parts)):
        if idx % 2 == 0:
            parts[idx] = _VN_DEC_RE.sub(",", parts[idx])
        else:
            parts[idx] = _VN_DEC_RE.sub("{,}", parts[idx])
    return "$".join(parts)


def apply_vn_decimal_axes(fig_or_axes: Any, skip_log: bool = True) -> None:
    """Áp dụng dấu phẩy thập phân tiếng Việt cho mọi trục tuyến tính (kể cả colorbar), KHÔNG phá trục log 10^{-2}."""
    from matplotlib.ticker import ScalarFormatter

    class _VnScalarFormatter(ScalarFormatter):
        def __call__(self, x: float, pos: Optional[int] = None) -> str:
            return _VN_DEC_RE.sub(",", super().__call__(x, pos))

        def format_ticks(self, values: Sequence[float]) -> List[str]:
            return [_VN_DEC_RE.sub(",", s) for s in super().format_ticks(values)]

    if hasattr(fig_or_axes, "get_axes"):
        axes_list = list(fig_or_axes.get_axes())
    elif isinstance(fig_or_axes, (list, tuple, np.ndarray)):
        axes_list = list(np.ravel(fig_or_axes))
    else:
        axes_list = [fig_or_axes]

    for ax in axes_list:
        for axis_obj, scale in ((ax.xaxis, ax.get_xscale()), (ax.yaxis, ax.get_yscale())):
            if skip_log and scale == "log":
                continue
            orig = axis_obj.get_major_formatter()
            cls_name = orig.__class__.__name__ if orig is not None else ""
            if cls_name in ("FixedFormatter", "NullFormatter", "_VnScalarFormatter"):
                if cls_name == "FixedFormatter":
                    if hasattr(orig, "seq"):
                        orig.seq = [vn_text(t) for t in orig.seq]
                    for tl in axis_obj.get_ticklabels():
                        txt_tl = tl.get_text()
                        if txt_tl:
                            tl.set_text(vn_text(txt_tl))
                continue
            if cls_name == "ScalarFormatter" or orig is None:
                use_off = getattr(orig, "_useOffset", False) if orig is not None else False
                use_mt = getattr(orig, "_useMathText", False) if orig is not None else False
                axis_obj.set_major_formatter(_VnScalarFormatter(useOffset=use_off, useMathText=use_mt))


def localize_figure_vn(fig: Any, convert_texts: bool = True, convert_axes: bool = True) -> None:
    """Chuẩn hóa đồng bộ dấu phẩy thập phân tiếng Việt ',' trên toàn hình (trục tuyến tính, tiêu đề, chú thích, legend)."""
    if convert_axes:
        apply_vn_decimal_axes(fig, skip_log=True)
    if not convert_texts:
        return
    sup = getattr(fig, "_suptitle", None)
    if sup is not None:
        sup.set_text(vn_text(sup.get_text()))
    for txt in getattr(fig, "texts", []):
        txt.set_text(vn_text(txt.get_text()))
    for ax in fig.get_axes():
        for t_artist in (ax.title, getattr(ax, "_left_title", None), getattr(ax, "_right_title", None)):
            if t_artist is not None and t_artist.get_text():
                t_artist.set_text(vn_text(t_artist.get_text()))
        xl, yl = ax.get_xlabel(), ax.get_ylabel()
        if xl:
            ax.xaxis.label.set_text(vn_text(xl))
        if yl:
            ax.yaxis.label.set_text(vn_text(yl))
        for txt in ax.texts:
            if txt.get_text():
                txt.set_text(vn_text(txt.get_text()))
        leg = ax.get_legend()
        if leg is not None:
            for lt in leg.get_texts():
                lt.set_text(vn_text(lt.get_text()))
            ltitle = leg.get_title()
            if ltitle is not None and ltitle.get_text():
                ltitle.set_text(vn_text(ltitle.get_text()))


def strip_private(obj: Any) -> Any:
    if isinstance(obj, dict):
        return {k: strip_private(v) for k, v in obj.items() if not k.startswith("_")}
    return [strip_private(v) for v in obj] if isinstance(obj, list) else obj


def stats_summary(arr: np.ndarray) -> Dict[str, float]:
    v = arr[np.isfinite(arr)]
    fmin, fmax, fmean, fmed = float(np.min(v)), float(np.max(v)), float(np.mean(v)), float(np.median(v))
    return {
        "min": round(fmin, 3), "max": round(fmax, 3), "mean": round(fmean, 3), "median": round(fmed, 3),
        "delta_pm_pct": round((fmax - fmin) / (2.0 * fmean) * 100.0 if fmean > 0.0 else 0.0, 2),
        "valid_points": int(len(v)),
    }


def check_no_nan_inf(obj: Any, path: str = "root") -> List[str]:
    if isinstance(obj, float):
        return [] if math.isfinite(obj) else [f"{path}={obj}"]
    if isinstance(obj, dict):
        return [b for k, v in obj.items() for b in check_no_nan_inf(v, f"{path}.{k}")]
    if isinstance(obj, list):
        return [b for i, v in enumerate(obj) for b in check_no_nan_inf(v, f"{path}[{i}]")]
    return []


def write_json_atomic(path: Path | str, data: Any, indent: int = 2) -> None:
    """Ghi JSON nguyên tử qua tệp tạm cùng thư mục + os.replace() (tránh hỏng/rỗng tệp khi ngắt giữa chừng)."""
    dst = Path(path)
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(f"{dst.name}.{os.getpid()}.tmp")
    try:
        payload = json.dumps(data, ensure_ascii=False, indent=indent)
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(payload)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, dst)
    except BaseException:
        try:
            if tmp.exists():
                tmp.unlink()
        except OSError:
            pass
        raise


def scale_lpf_alpha_for_dt(alpha_1k: np.ndarray | float, dt: float, ts_ref: float = 0.001) -> np.ndarray | float:
    """Quy đổi hệ số lọc IIR bậc 1 từ chu kỳ tham chiếu 1 kHz sang chu kỳ thực `dt` (bảo toàn cực liên tục)."""
    r = float(dt) / float(ts_ref)
    if abs(r - 1.0) < 1e-12:
        return np.array(alpha_1k, dtype=np.float64, copy=True) if isinstance(alpha_1k, np.ndarray) else float(alpha_1k)
    if isinstance(alpha_1k, np.ndarray):
        a = np.clip(np.asarray(alpha_1k, dtype=np.float64), 1e-9, 1.0 - 1e-9)
        return np.ascontiguousarray(1.0 - np.power(1.0 - a, r), dtype=np.float64)
    a_f = min(max(float(alpha_1k), 1e-9), 1.0 - 1e-9)
    return float(1.0 - ((1.0 - a_f) ** r))


def scale_decay_for_dt(lam_1k: float, dt: float, ts_ref: float = 0.001) -> float:
    """Quy đổi hệ số suy giảm hàm mũ `lambda_d` từ 1 kHz sang chu kỳ thực `dt` (bảo toàn hằng số thời gian τ)."""
    r = float(dt) / float(ts_ref)
    if abs(r - 1.0) < 1e-12:
        return float(lam_1k)
    return float(min(max(float(lam_1k), 1e-9), 1.0) ** r)


def scale_ab_observer_for_dt(alpha_1k: np.ndarray, beta_1k: np.ndarray, dt: float, ts_ref: float = 0.001) -> Tuple[np.ndarray, np.ndarray]:
    """Quy đổi bộ quan sát Alpha-Beta 2 trạng thái từ 1 kHz sang `dt` theo ánh xạ cực chính xác z_dt = z_1k^(dt/Ts)."""
    a0 = np.asarray(alpha_1k, dtype=np.float64)
    b0 = np.asarray(beta_1k, dtype=np.float64)
    r = float(dt) / float(ts_ref)
    if abs(r - 1.0) < 1e-12:
        return np.ascontiguousarray(a0.copy()), np.ascontiguousarray(b0.copy())
    a_out = np.empty_like(a0)
    b_out = np.empty_like(b0)
    F2 = np.array([[1.0, ts_ref], [0.0, 1.0]], dtype=np.float64)
    H2 = np.array([[1.0, 0.0]], dtype=np.float64)
    for j in range(len(a0)):
        K2 = np.array([[float(a0[j])], [float(b0[j]) / ts_ref]], dtype=np.float64)
        ev = np.linalg.eigvals((np.eye(2) - K2 @ H2) @ F2)
        ev_r = np.exp(r * np.log(ev.astype(np.complex128)))
        a_j = float(np.real(1.0 - ev_r[0] * ev_r[1]))
        b_j = float(np.real(2.0 - a_j - (ev_r[0] + ev_r[1])))
        a_out[j] = min(max(a_j, 1e-6), 1.95)
        b_out[j] = min(max(b_j, 1e-6), max(1e-6, 3.90 - 2.0 * a_out[j]))
    return np.ascontiguousarray(a_out), np.ascontiguousarray(b_out)


def scale_ekf3_for_dt(
    alpha_1k: np.ndarray, beta_1k: np.ndarray, gamma_1k: np.ndarray, lam_1k: float,
    dt: float, ts_ref: float = 0.001,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """Quy đổi bộ quan sát EKF 3 trạng thái từ 1 kHz sang `dt` theo ánh xạ cực chính xác z_dt = z_1k^(dt/Ts)."""
    a0 = np.asarray(alpha_1k, dtype=np.float64)
    b0 = np.asarray(beta_1k, dtype=np.float64)
    g0 = np.asarray(gamma_1k, dtype=np.float64)
    r = float(dt) / float(ts_ref)
    if abs(r - 1.0) < 1e-12:
        return np.ascontiguousarray(a0.copy()), np.ascontiguousarray(b0.copy()), np.ascontiguousarray(g0.copy()), float(lam_1k)
    lam_dt = scale_decay_for_dt(lam_1k, dt, ts_ref=ts_ref)
    a_out, b_out, g_out = np.empty_like(a0), np.empty_like(b0), np.empty_like(g0)
    F3 = np.array([[1.0, ts_ref, 0.5 * ts_ref * ts_ref], [0.0, 1.0, ts_ref], [0.0, 0.0, float(lam_1k)]], dtype=np.float64)
    H3 = np.array([[1.0, 0.0, 0.0]], dtype=np.float64)
    for j in range(len(a0)):
        K3 = np.array([[float(a0[j])], [float(b0[j]) / ts_ref], [float(g0[j]) / (ts_ref * ts_ref)]], dtype=np.float64)
        ev = np.linalg.eigvals((np.eye(3) - K3 @ H3) @ F3)
        ev_r = np.exp(r * np.log(ev.astype(np.complex128)))
        poly = np.real(np.poly(ev_r))
        c1, c2, c3 = float(-poly[1]), float(poly[2]), float(-poly[3])
        a_j = 1.0 - c3 / max(lam_dt, 1e-9)
        b_j = ((2.0 + lam_dt - a_j) + (1.0 + lam_dt) * (1.0 - a_j) + lam_dt - (c1 + c2)) / (1.0 + lam_dt)
        g_j = 2.0 * ((2.0 + lam_dt) - a_j - b_j - c1)
        a_out[j], b_out[j], g_out[j] = float(a_j), float(b_j), float(g_j)
    return np.ascontiguousarray(a_out), np.ascontiguousarray(b_out), np.ascontiguousarray(g_out), lam_dt


def check_png_300dpi(png_path: Path) -> Dict[str, Any]:
    if not png_path.exists():
        return {"exists": False, "file": png_path.name}
    raw = png_path.read_bytes()
    if raw[:8] != b"\x89PNG\r\n\x1a\n":
        return {"exists": True, "valid_png": False, "file": png_path.name}
    w, h = int.from_bytes(raw[16:20], "big"), int.from_bytes(raw[20:24], "big")
    dpi_x = dpi_y = None
    pos = 8
    while pos + 8 <= len(raw):
        ln = int.from_bytes(raw[pos:pos + 4], "big")
        if raw[pos + 4:pos + 8] == b"pHYs" and ln == 9 and raw[pos + 16] == 1:
            dpi_x = round(int.from_bytes(raw[pos + 8:pos + 12], "big") * 0.0254, 1)
            dpi_y = round(int.from_bytes(raw[pos + 12:pos + 16], "big") * 0.0254, 1)
            break
        pos += 12 + ln
    return {"exists": True, "valid_png": True, "file": png_path.name,
            "size_kb": round(len(raw) / 1024.0, 1), "width_px": w, "height_px": h, "dpi_x": dpi_x, "dpi_y": dpi_y}


def save_fig_rgb_png(fig: Any, save_path: Path | str, dpi: int = 300, **savefig_kwargs: Any) -> Path:
    """Lưu hình Matplotlib dạng PNG RGB + optimize=True, bảo toàn đúng (dpi, dpi) không tạo file tạm."""
    import io
    from PIL import Image

    dst = Path(save_path)
    dst.parent.mkdir(parents=True, exist_ok=True)
    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=dpi, **savefig_kwargs)
    buf.seek(0)
    with Image.open(buf) as im:
        dpi_meta = im.info.get("dpi", (float(dpi), float(dpi)))
        if im.mode == "RGBA":
            bg = Image.new("RGB", im.size, (255, 255, 255))
            bg.paste(im, mask=im.split()[3])
            rgb = bg
        else:
            rgb = im.convert("RGB")
        rgb.save(dst, format="PNG", dpi=dpi_meta, optimize=True)
    return dst


# ==============================================================================
# 2. BỘ NẠP SSOT SỐNG TỪ FIRMWARE C + PYTHON (0 HARDCODE LỆCH PHA)
# ==============================================================================
def _parse_c_macro(txt: str, name: str) -> float:
    m = re.search(rf"#define\s+{name}\s+\(?([0-9eE.+\-]+)[uUfFlL]*\)?", txt)
    if not m:
        raise ValueError(f"Thiếu macro SSOT trong firmware C: {name}")
    return float(m.group(1))


def _parse_c_array(txt: str, name: str) -> np.ndarray:
    m = re.search(rf"{name}\s*\[[^\]]*\]\s*=\s*\{{([^}}]+)\}}", txt, flags=re.S)
    if not m:
        raise ValueError(f"Thiếu mảng SSOT trong firmware C: {name}")
    body = re.sub(r"//[^\n]*", "", re.sub(r"/\*.*?\*/", "", m.group(1), flags=re.S))
    return np.asarray([float(t.strip().rstrip("fFuUlL")) for t in body.split(",") if t.strip()], dtype=np.float64)


@dataclass(frozen=True)
class FirmwareSSOT:
    robot_app_version: int
    dh_runtime_a_mm: Tuple[float, ...]; dh_runtime_d_mm: Tuple[float, ...]; dh_cad_d_mm: Tuple[float, ...]
    q_min_op_deg: Tuple[float, ...]; q_max_op_deg: Tuple[float, ...]
    q_min_fw_deg: Tuple[float, ...]; q_max_fw_deg: Tuple[float, ...]
    gearbox_tr_nm: np.ndarray; tau_cap_eff_nm: np.ndarray
    gearbox_ks_fw_nm_rad: np.ndarray; backlash_half_fw_rad: np.ndarray
    m_kp_cap: np.ndarray; m_kd_cap: np.ndarray
    kp_low: np.ndarray; kd_low: np.ndarray; ki_low: np.ndarray
    kp_high: np.ndarray; kd_high: np.ndarray; ki_high: np.ndarray
    kd_lpf_alpha: np.ndarray; obs_alpha_low: np.ndarray; obs_beta_low: np.ndarray
    lugre_lpf_alpha: float; lugre_veps_scale: float; lugre_kep: float
    ekf_ev_blend: float; ekf_lambda_d: float; ekf_gamma_scale: float
    compliance_alpha: float; compliance_limit_deg: float; compliance_lpf_alpha: float
    kj_inv_rad_per_nm: np.ndarray; ekf_alpha: np.ndarray; ekf_beta: np.ndarray; ekf_gamma_base: np.ndarray
    lugre_tau_c: np.ndarray; lugre_tau_s: np.ndarray; lugre_vs: np.ndarray
    lugre_bv: np.ndarray; lugre_veps_base: np.ndarray; lugre_cap: np.ndarray
    fn1_default_hz: float; fn2_default_hz: float; fn3_default_hz: float; j3_local_hz: float
    notch_q_default: float; notch_q_m3: float
    pb14_preload_ms: float; pb14_release_dwell_ms: float; pb14_cat1_ena_hold_ms: float; pb14_hold_ena_half_ms: int
    dwt_v509_full_wcet_us: float; dwt_v509_historical_0x07_us: float; dwt_bypass_wcet_us: float; pa7_filter_only_wcet_us: float
    dwt_stream_max_wcet_us: float = 127.0
    j1_3flop_enable: int = 0
    j1_kd_mode: int = 0
    j1_kd_scale_low_vel: float = 1.0
    j1_kd_vel_k: float = 25.0
    j1_bl_gain: float = 0.80
    j1_lugre_veps_scale: float = 1.60
    v514_silicon_wcet_max_us: float = 62.0
    v514_silicon_wcet_last_us: float = 59.0
    hil_tested_app_version: Optional[int] = None
    hil_port: str = "COM8"
    fw_hil_status: str = "BUILT_VERIFIED_SIL_PENDING_HIL"

    @property
    def dwt_v504_wcet_us(self) -> float:
        """Bí danh tương thích ngược trỏ rõ về mốc lịch sử v509 0x07 (73.0 µs, pre-v513 ITCM)."""
        return self.dwt_v509_historical_0x07_us


_SSOT_CACHE: Optional[FirmwareSSOT] = None
_LIVE_ARTIFACTS_CACHE: Dict[Tuple[Any, ...], Dict[str, Any]] = {}
_IMPORTTIME_CACHE: Dict[str, Dict[str, Any]] = {}
_LIVE_PREFETCH_LOCK = threading.Lock()
_LIVE_PREFETCH_FUT: Optional[Tuple[Tuple[Any, ...], Future]] = None
_CACHE_LOCK = threading.Lock()
_JIT_LOCK = threading.Lock()


def _find_newest_firmware_binary(stm_dir: Path) -> Optional[Path]:
    cands = [
        stm_dir / "Release" / "ENCODER.bin",
        stm_dir / "Debug" / "ENCODER.bin",
        stm_dir / "build" / "ENCODER.bin",
        stm_dir / "ENCODER.bin",
    ]
    existing = [p for p in cands if p.is_file()]
    if not existing:
        return None
    return max(existing, key=lambda p: p.stat().st_mtime)


def _parse_memory_footprint_live(stm_dir: Path, bin_path: Optional[Path], bin_bytes: int) -> Dict[str, Any]:
    regions: Dict[str, int] = {
        "FLASH": 1048576,
        "ITCMRAM": 64512,
        "DTCMRAM": 131072,
        "RAM_D1": 327680,
        "SRAM1_D2": 16384,
        "SRAM2_D2": 16384,
    }
    sections: Dict[str, int] = {}
    map_cands: List[Path] = []
    if bin_path is not None:
        map_cands.append(bin_path.with_suffix(".map"))
    map_cands.extend([
        stm_dir / "Release" / "ENCODER.map",
        stm_dir / "Debug" / "ENCODER.map",
        stm_dir / "build" / "ENCODER.map",
        stm_dir / "ENCODER.map",
    ])
    map_path = next((p for p in map_cands if p.is_file()), None)
    source = "unknown"
    if map_path is not None:
        txt = map_path.read_text(encoding="utf-8", errors="replace")
        source = str(map_path.relative_to(stm_dir)).replace("\\", "/")
        m_cfg = re.search(r"Memory Configuration(.*?)Linker script and memory map", txt, re.S)
        if m_cfg:
            for rm in re.finditer(r"^([A-Za-z0-9_]+)\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)", m_cfg.group(1), re.M):
                regions[rm.group(1)] = int(rm.group(2), 16)
        for sm in re.finditer(r"^(\.[A-Za-z0-9_]+)\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)", txt, re.M):
            sec_name, sec_sz = sm.group(1), int(sm.group(2), 16)
            if sec_sz > 0 and sec_name not in sections:
                sections[sec_name] = sec_sz
    else:
        elf_cands: List[Path] = []
        if bin_path is not None:
            elf_cands.append(bin_path.with_suffix(".elf"))
        elf_cands.extend([
            stm_dir / "Release" / "ENCODER.elf",
            stm_dir / "Debug" / "ENCODER.elf",
            stm_dir / "build" / "ENCODER.elf",
        ])
        elf_path = next((p for p in elf_cands if p.is_file()), None)
        size_exe = shutil.which("arm-none-eabi-size")
        if elf_path is not None and size_exe:
            try:
                res = subprocess.run([size_exe, "-A", str(elf_path)], capture_output=True, text=True, timeout=10, check=False)
                if res.returncode == 0:
                    source = f"arm-none-eabi-size:{elf_path.relative_to(stm_dir).as_posix()}"
                    for line in res.stdout.splitlines():
                        parts = line.split()
                        if len(parts) >= 2 and parts[0].startswith(".") and parts[1].isdigit():
                            sections[parts[0]] = int(parts[1])
            except Exception:
                pass

    flash_tot = max(1, int(regions.get("FLASH", 1048576)))
    itcm_tot = max(1, int(regions.get("ITCMRAM", 64512)))
    dtcm_tot = max(1, int(regions.get("DTCMRAM", 131072)))
    ram_d1_tot = max(1, int(regions.get("RAM_D1", 327680)))
    sram1_tot = max(1, int(regions.get("SRAM1_D2", 16384)))
    sram2_tot = max(1, int(regions.get("SRAM2_D2", 16384)))

    itcm_used = int(sections.get(".itcm_text", 0))
    dtcm_used = int(sections.get(".dtcm", 0))
    dtcm_stack = int(sections.get("._user_heap_stack", 0))
    ram_d1_used = int(sections.get(".data", 0)) + int(sections.get(".bss", 0))
    sram1_used = int(sections.get(".d2_sram1", 0))
    sram2_used = int(sections.get(".d2_sram2", 0))
    return {
        "source": source,
        "flash_used": int(bin_bytes),
        "flash_total": flash_tot,
        "flash_pct": round(100.0 * bin_bytes / flash_tot, 2),
        "itcmram_used": itcm_used,
        "itcmram_total": itcm_tot,
        "itcmram_pct": round(100.0 * itcm_used / itcm_tot, 2),
        "dtcmram_used": dtcm_used,
        "dtcmram_heap_stack_used": dtcm_stack,
        "dtcmram_total_with_stack": dtcm_used + dtcm_stack,
        "dtcmram_total": dtcm_tot,
        "dtcmram_pct": round(100.0 * dtcm_used / dtcm_tot, 2),
        "dtcmram_with_stack_pct": round(100.0 * (dtcm_used + dtcm_stack) / dtcm_tot, 2),
        "ram_d1_used": ram_d1_used,
        "ram_d1_total": ram_d1_tot,
        "ram_d1_pct": round(100.0 * ram_d1_used / ram_d1_tot, 2),
        "sram1_d2_used": sram1_used,
        "sram1_d2_total": sram1_tot,
        "sram1_d2_pct": round(100.0 * sram1_used / sram1_tot, 2),
        "sram2_d2_used": sram2_used,
        "sram2_d2_total": sram2_tot,
        "sram2_d2_pct": round(100.0 * sram2_used / sram2_tot, 2),
    }


def _read_live_flash_scripts(stm_dir: Path, robot_app_version: int) -> List[str]:
    found = sorted(p.name for p in stm_dir.glob("nap_code_lqr*.bat") if p.is_file())
    ver_bat = f"nap_code_lqr_v{int(robot_app_version)}.bat"
    ordered: List[str] = []
    if ver_bat in found:
        ordered.append(ver_bat)
    else:
        ver_cands = [n for n in found if re.match(r"^nap_code_lqr_v\d+\.bat$", n)]
        if ver_cands:
            ver_cands.sort(key=lambda n: int(re.search(r"v(\d+)", n).group(1)), reverse=True)
            ordered.append(ver_cands[0])
    if "nap_code_lqr.bat" in found:
        ordered.append("nap_code_lqr.bat")
    return ordered or found


def _read_live_hil_verification(lqr_enc_root: Path) -> Dict[str, Any]:
    hil_path = lqr_enc_root / "python" / "tests" / "hil_verification_results.json"
    out: Dict[str, Any] = {
        "available": False,
        "source": str(hil_path),
        "port": "COM8",
        "hil_tested_app_version": None,
        "hil_passed": 0,
        "hil_total": 8,
        "hil_duration_s": None,
        "crc_errors": 0,
        "hil_pvt_frames_total": 0,
        "bypass_us": 10.0,
        "static_max_wcet_us": 71.0,
        "stream_live_max_wcet_us": 127.0,
        "qa_live_hil_6test_status": "HIL_RESULTS_NOT_FOUND",
    }
    if not hil_path.is_file():
        return out
    data = json.loads(hil_path.read_text(encoding="utf-8"))
    meta = data.get("meta", {}) if isinstance(data, dict) else {}
    tests = data.get("tests", {}) if isinstance(data, dict) else {}
    port = str(meta.get("port", "COM8"))
    crc_err = int(meta.get("decoder_summary", {}).get("crc_errors", 0))
    dur_s: Optional[float] = None
    try:
        t0_s, t1_s = meta.get("started_utc"), meta.get("finished_utc")
        if t0_s and t1_s:
            dur_s = round((datetime.fromisoformat(str(t1_s)) - datetime.fromisoformat(str(t0_s))).total_seconds(), 2)
    except Exception:
        dur_s = None

    def _find_test_by_prefix(prefix: str) -> Any:
        for k, v in tests.items():
            if isinstance(k, str) and k.startswith(prefix):
                return v
        return {}

    t1 = tests.get("test_hil_01_ping_and_rtt", {}) or _find_test_by_prefix("test_hil_01")
    t2 = tests.get("test_hil_02_app_version_500", {}) or _find_test_by_prefix("test_hil_02")
    t3 = tests.get("test_hil_03_live_status_and_real_encoders", {}) or _find_test_by_prefix("test_hil_03")
    t4 = tests.get("test_hil_04_lqr_modes_and_wcet", {}) or _find_test_by_prefix("test_hil_04")
    t5 = tests.get("test_hil_05_vibration_modes_and_diag", {}) or _find_test_by_prefix("test_hil_05")
    t6 = tests.get("test_hil_06_safe_trajectory_stream_short_med_long", {}) or _find_test_by_prefix("test_hil_06")
    t7 = _find_test_by_prefix("test_hil_07")
    t8 = _find_test_by_prefix("test_hil_08")

    t7_ppr = next(
        (v for k, v in t7.items() if isinstance(k, str) and k.startswith("dynamic_ppr") and isinstance(v, dict)),
        None,
    ) if isinstance(t7, dict) else None
    t7_sl = next(
        (v for k, v in t7.items() if isinstance(k, str) and k.startswith("soft_limits") and isinstance(v, dict)),
        None,
    ) if isinstance(t7, dict) else None
    t7_ok = (
        isinstance(t7_ppr, dict)
        and len(t7_ppr.get("custom_ppr_readback", [])) == 6
        and t7_ppr.get("restored_ppr") == t7_ppr.get("initial_ppr")
        and t7_ppr.get("restored_non_default_flag") is False
        and int(t7_ppr.get("invalid_ppr_nack_code", 0)) == 1
        and isinstance(t7_sl, dict)
        and t7_sl.get("restored_enabled") is False
        and t7_sl.get("restored_default_bounds") is True
        and int(t7_sl.get("invalid_bounds_nack_code", 0)) == 1
        and (t7_sl.get("nack_11_verified") is True or t7_sl.get("post_bench0_effective_active") is True)
    )
    t8_ok = (
        isinstance(t8, dict)
        and int(t8.get("cycles_tested", 0)) >= 3
        and int(t8.get("max_drift_steps_overall", 1)) == 0
        and int(t8.get("crc_errors_delta", 1)) == 0
        and int(t8.get("bad_length_delta", 1)) == 0
    )

    checks = [
        isinstance(t1, dict) and int(t1.get("sent", 0)) > 0 and int(t1.get("acked", 0)) == int(t1.get("sent", 0)),
        isinstance(t2, dict) and int(t2.get("app_version", 0)) >= 500
        and int(t2.get("app_version", 0)) == int(t2.get("expected_header_version", -1)),
        isinstance(t3, dict) and int(t3.get("captured_frames", 0)) > 0
        and int(t3.get("crc_errors_delta", 1)) == 0 and int(t3.get("bad_length_delta", 1)) == 0,
        isinstance(t4, dict) and int(t4.get("modes_tested", 0)) > 0
        and 0.0 < float(t4.get("max_wcet_us", 0.0)) < 1000.0,
        isinstance(t5, dict) and int(t5.get("modes_tested", 0)) > 0,
        isinstance(t6, dict) and len(t6) > 0 and all(
            isinstance(v, dict) and v.get("completed") is True
            and int(v.get("fatal_nacks", 1)) == 0
            and int(v.get("crc_errors_delta", 1)) == 0
            and int(v.get("max_step_closure_err_steps", 1)) == 0
            for v in t6.values()
        ),
        t7_ok,
        t8_ok,
    ]
    hil_passed = int(sum(1 for ok in checks if ok))
    hil_total = len(checks)

    bypass_us = 10.0
    if isinstance(t4, dict):
        for rec in t4.get("records", []):
            if isinstance(rec, dict) and int(rec.get("mode", -1)) == 0 and rec.get("wcet_us") is not None:
                bypass_us = float(rec["wcet_us"])
                break
    static_max = float(t4.get("max_wcet_us", 71.0)) if isinstance(t4, dict) else 71.0
    stream_vals = [
        float(v["live_lqr_wcet_max_us"])
        for v in (t6.values() if isinstance(t6, dict) else [])
        if isinstance(v, dict) and v.get("live_lqr_wcet_max_us") is not None
    ]
    stream_max = max(stream_vals) if stream_vals else 127.0
    pvt_frames_total = sum(
        int(v.get("acks_total", 0))
        for v in (t6.values() if isinstance(t6, dict) else [])
        if isinstance(v, dict)
    )
    status_str = f"{hil_passed}/{hil_total} PASS ({port})" if hil_passed == hil_total else f"{hil_passed}/{hil_total} PARTIAL ({port})"

    out.update({
        "available": True,
        "port": port,
        "hil_tested_app_version": int(t2["app_version"]) if isinstance(t2, dict) and "app_version" in t2 else None,
        "hil_passed": hil_passed,
        "hil_total": hil_total,
        "hil_duration_s": dur_s,
        "crc_errors": crc_err,
        "hil_pvt_frames_total": int(pvt_frames_total),
        "bypass_us": round(bypass_us, 2),
        "static_max_wcet_us": round(static_max, 2),
        "stream_live_max_wcet_us": round(stream_max, 2),
        "qa_live_hil_6test_status": status_str,
    })
    return out


def _collect_live_pytest_counts(tests_dir: Path) -> Dict[str, Any]:
    """Đếm tổng ca kiểm thử Pytest thực tế (gồm cả @pytest.mark.parametrize) không xả cache."""
    import os
    regex_offline = 0
    regex_hil = 0
    if tests_dir.is_dir():
        for tf in sorted(tests_dir.glob("test_*.py")):
            cnt = len(re.findall(r"^\s*def test_", tf.read_text(encoding="utf-8", errors="replace"), re.M))
            if "hil" in tf.name.lower():
                regex_hil += cnt
            else:
                regex_offline += cnt
    out: Dict[str, Any] = {
        "total": int(regex_offline + regex_hil),
        "offline": int(regex_offline),
        "hil": int(regex_hil),
        "def_functions_total": int(regex_offline + regex_hil),
        "method": "regex_fallback",
    }
    if not tests_dir.is_dir():
        return out
    try:
        env = dict(os.environ)
        env["PYTHONDONTWRITEBYTECODE"] = "1"
        res = subprocess.run(
            [sys.executable, "-B", "-m", "pytest", "-p", "no:cacheprovider", "--collect-only", "-q", str(tests_dir)],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            timeout=25, check=False, env=env,
        )
        if res.returncode == 0:
            items = [
                ln.strip() for ln in res.stdout.splitlines()
                if "::" in ln and not ln.lstrip().startswith(("=", "-"))
            ]
            if items:
                hil_c = sum(1 for it in items if "hil" in it.split("::", 1)[0].lower())
                off_c = len(items) - hil_c
                out.update({
                    "total": int(len(items)),
                    "offline": int(off_c),
                    "hil": int(hil_c),
                    "method": "pytest_collect_only",
                })
    except Exception:
        pass
    return out


def _compute_py_tree_sig(py_root: Path) -> str:
    py_files = [p for p in py_root.rglob("*.py") if "tests" not in p.parts] if py_root.is_dir() else []
    max_mtime = max((int(p.stat().st_mtime_ns) for p in py_files), default=0)
    return f"{len(py_files)}:{max_mtime}"


def _try_load_shared_importtime_snapshot(py_sig: str) -> Optional[Dict[str, Any]]:
    """Tái sử dụng snapshot importtime của S1 khi mtime mã Python không đổi (đồng nhất 100% S1↔S2)."""
    s1_json = MOD_DIRS["06"] / "thong_so_nhung_stm32.json"
    if not s1_json.is_file():
        return None
    try:
        data = json.loads(s1_json.read_text(encoding="utf-8"))
        sil = data.get("firmware_v509_unified_ssot", {}).get("sil_and_qa_verification", {})
        if not isinstance(sil, dict) or sil.get("importtime_py_sig") != py_sig:
            return None
        req_keys = ("protocol_import_ms", "trajectory_import_ms", "realtime_gon_import_ms")
        if not all(k in sil for k in req_keys):
            return None
        out: Dict[str, Any] = {
            "importtime_source": "shared_s1_live_python_X_importtime",
            "importtime_py_sig": py_sig,
        }
        for k in (
            "protocol_import_ms", "protocol_import_ms_range",
            "trajectory_import_ms", "trajectory_import_ms_range",
            "realtime_gon_import_ms", "realtime_gon_import_ms_range",
        ):
            if k in sil:
                out[k] = copy.deepcopy(sil[k])
        return out
    except Exception:
        return None


def _measure_live_importtime_ms(
    py_root: Path,
    trials: int = 3,
    reuse_s1_snapshot: bool = True,
    force_fresh: bool = False,
) -> Dict[str, Any]:
    """Đo trực tiếp thời gian nạp nguội (python -B -X importtime) 1 lần & chia sẻ cache RAM + snapshot S1↔S2."""
    if not py_root.is_dir():
        return {}
    py_sig = _compute_py_tree_sig(py_root)
    if not force_fresh:
        with _CACHE_LOCK:
            cached_imp = _IMPORTTIME_CACHE.get(py_sig)
        if cached_imp is not None:
            return copy.deepcopy(cached_imp)
        if reuse_s1_snapshot:
            snap = _try_load_shared_importtime_snapshot(py_sig)
            if snap is not None:
                with _CACHE_LOCK:
                    _IMPORTTIME_CACHE[py_sig] = copy.deepcopy(snap)
                return snap

    env = dict(os.environ)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    py_root_str = str(py_root)
    targets = (
        ("protocol", "modules.protocol"),
        ("trajectory", "modules.trajectory"),
        ("realtime_gon", "realtime_gon"),
    )
    n_trials = max(1, int(trials))

    def _run_one_target(item: Tuple[str, str]) -> Tuple[str, List[float]]:
        key, mod_name = item
        samples: List[float] = []
        code = f"import sys; sys.path.insert(0, {py_root_str!r}); import {mod_name}"
        for _ in range(n_trials):
            try:
                res = subprocess.run(
                    [sys.executable, "-B", "-X", "importtime", "-c", code],
                    capture_output=True, text=True, encoding="utf-8", errors="replace",
                    timeout=15, check=False, env=env,
                )
                if res.returncode != 0:
                    continue
                cum_us: Optional[int] = None
                for ln in reversed(res.stderr.splitlines()):
                    m = re.match(r"import time:\s+(\d+)\s+\|\s+(\d+)\s+\|\s+(\S+)", ln)
                    if m and m.group(3) == mod_name:
                        cum_us = int(m.group(2))
                        break
                if cum_us is not None:
                    samples.append(round(cum_us / 1000.0, 2))
            except Exception:
                continue
        return key, samples

    measured: Dict[str, List[float]] = {}
    with ThreadPoolExecutor(max_workers=len(targets)) as pool:
        for key, samples in pool.map(_run_one_target, targets):
            if samples:
                measured[key] = samples
    if not measured:
        return {}
    out: Dict[str, Any] = {
        "importtime_source": "live_python_X_importtime",
        "importtime_py_sig": py_sig,
    }
    if "protocol" in measured:
        s = measured["protocol"]
        out["protocol_import_ms"] = round(float(np.median(s)), 2)
        out["protocol_import_ms_range"] = [round(float(min(s)), 2), round(float(max(s)), 2)]
    if "trajectory" in measured:
        s = measured["trajectory"]
        out["trajectory_import_ms"] = round(float(np.median(s)), 2)
        out["trajectory_import_ms_range"] = [round(float(min(s)), 2), round(float(max(s)), 2)]
    if "realtime_gon" in measured:
        s = measured["realtime_gon"]
        out["realtime_gon_import_ms"] = round(float(np.median(s)), 2)
        out["realtime_gon_import_ms_range"] = [round(float(min(s)), 2), round(float(max(s)), 2)]
    with _CACHE_LOCK:
        _IMPORTTIME_CACHE[py_sig] = copy.deepcopy(out)
    return out


def _extract_kiem_thu_head(kt_txt: str) -> str:
    """Cắt phần đầu trước '## Section 2' để tránh đọc nhầm bản ghi lịch sử cũ."""
    return re.split(r"^##\s+Section\s+2\b", kt_txt, maxsplit=1, flags=re.M)[0]


def _parse_c99_sil_from_kiem_thu(kt_txt: str) -> Tuple[Optional[int], Optional[int]]:
    """Parse C99 SIL PASS trên phần đầu KIEM_THU.md; chọn max theo (total, passed) thay vì match đầu."""
    head_txt = _extract_kiem_thu_head(kt_txt)
    matches = [
        (int(m.group(1)), int(m.group(2)))
        for m in re.finditer(r"(\d+)\s*/\s*(\d+)[`*\s]*C99\s+SIL(?:\s*\+\s*[^.\n,;]{1,32})?\s+PASS", head_txt, re.I)
    ]
    if not matches:
        return None, None
    return max(matches, key=lambda x: (x[1], x[0]))


def _parse_pytest_suite_summary_ex(kt_txt: str) -> Tuple[Optional[int], Optional[int], Optional[int]]:
    """Parse dòng tổng kết toàn suite Pytest từ phần đầu KIEM_THU.md -> (raw_passed, xfailed, skipped).
    Chuẩn C23 S01: lọc dòng file lẻ (< 40 passed), bỏ thưởng has_failed/has_skipped,
    chọn max theo (passed, 1 if has_time else 0, -idx)."""
    head_txt = _extract_kiem_thu_head(kt_txt)
    pat = re.compile(
        r"(\d+)\s+passed"
        r"((?:,\s*\d+\s+(?:skipped|xfailed|xpassed|failed|errors?|warnings?))*)"
        r"(?:\s+in\s+[0-9.]+\s*s\b)?",
        re.I,
    )
    best_key: Optional[Tuple[int, int, int]] = None
    best_val: Optional[Tuple[int, int, int]] = None
    for idx, m in enumerate(pat.finditer(head_txt)):
        passed_v = int(m.group(1))
        if passed_v < 40:
            continue
        full = m.group(0)
        tail = m.group(2) or ""
        m_xf = re.search(r"(\d+)\s+xfailed", tail, re.I)
        xfailed_v = int(m_xf.group(1)) if m_xf else 0
        m_sk = re.search(r"(\d+)\s+skipped", tail, re.I)
        skipped_v = int(m_sk.group(1)) if m_sk else 0
        has_time = 1 if re.search(r"\bin\s+[0-9.]+\s*s\b", full, re.I) else 0
        cand_key = (passed_v, has_time, -idx)
        if best_key is None or cand_key > best_key:
            best_key = cand_key
            best_val = (passed_v, xfailed_v, skipped_v)
    if best_val is None:
        return None, None, None
    return best_val


def _parse_pytest_suite_summary(kt_txt: str) -> Tuple[Optional[int], Optional[int]]:
    """Parse dòng tổng kết toàn suite Pytest từ KIEM_THU.md -> (raw_passed, xfailed) đồng nhất S1/S2."""
    raw_passed, xfailed_v, _skipped_v = _parse_pytest_suite_summary_ex(kt_txt)
    return raw_passed, xfailed_v


def _split_pytest_passed_counts(
    raw_passed: Optional[int],
    skipped_v: Optional[int],
    offline_collected: int,
    hil_total: int,
) -> Tuple[Optional[int], Optional[int]]:
    """Tách (pytest_total_passed, pytest_offline_passed) theo đặc tả C23 S01 bước 4."""
    if raw_passed is None:
        return None, None
    total_passed = int(raw_passed)
    sk = int(skipped_v or 0)
    off_col = int(offline_collected)
    hil_tot = int(hil_total)
    if off_col > 0 and off_col < total_passed <= off_col + hil_tot and sk == 0:
        off_passed = total_passed - hil_tot
    else:
        off_passed = min(total_passed, off_col) if off_col > 0 else total_passed
    return total_passed, off_passed


def _parse_v514_silicon_wcet_from_kiem_thu(kt_txt: str) -> Tuple[float, float]:
    """Parse mốc WCET thực đo trên chip v514 từ Section 1 KIEM_THU.md -> (max_us, last_us)."""
    head_txt = _extract_kiem_thu_head(kt_txt)
    m = re.search(
        r"v514[`*\s]+(?:live\s+silicon\s+)?WCET[`*\s]+([0-9.]+)\s*(?:µs|us)\s*(?:max)?\s*\(\s*([0-9.]+)\s*(?:µs|us)\s*last\s*\)",
        head_txt,
        re.I,
    )
    if m:
        return float(m.group(1)), float(m.group(2))
    return 62.0, 59.0


def _read_live_codebase_and_qa_stats(
    lqr_enc_root: Path,
    datn_root: Path,
    hil_info: Dict[str, Any],
    reuse_s1_importtime: bool = True,
    force_fresh_importtime: bool = False,
) -> Dict[str, Any]:
    py_root = lqr_enc_root / "python"
    hmi_files = [p for p in sorted(py_root.rglob("*.py")) if "tests" not in p.parts] if py_root.is_dir() else []
    hmi_loc_total = sum(len(p.read_text(encoding="utf-8", errors="replace").splitlines()) for p in hmi_files)
    proto_path = py_root / "modules" / "protocol.py"
    protocol_loc = len(proto_path.read_text(encoding="utf-8", errors="replace").splitlines()) if proto_path.is_file() else 0

    tests_dir = py_root / "tests"
    # Chạy song song pytest --collect-only và đo importtime (giảm ~1.2s critical path)
    with ThreadPoolExecutor(max_workers=2) as pool:
        f_pt = pool.submit(_collect_live_pytest_counts, tests_dir)
        f_imp = pool.submit(
            _measure_live_importtime_ms, py_root, 1, reuse_s1_importtime, force_fresh_importtime
        )
        pt = f_pt.result()
        imp_live = f_imp.result()

    hil_passed = int(hil_info.get("hil_passed", 0))
    hil_total = int(hil_info.get("hil_total", pt["hil"] or 8))
    c99_sil_passed, c99_sil_total = 25, 25
    total_passed: Optional[int] = None
    offline_passed: Optional[int] = None
    offline_xfailed: Optional[int] = None
    skipped_from_summary: Optional[int] = None
    v514_wcet_max_us, v514_wcet_last_us = 62.0, 59.0
    kiem_thu = datn_root / "KIEM_THU.md"
    if kiem_thu.is_file():
        kt_txt = kiem_thu.read_text(encoding="utf-8", errors="replace")
        sil_p, sil_t = _parse_c99_sil_from_kiem_thu(kt_txt)
        if sil_p is not None and sil_t is not None:
            c99_sil_passed, c99_sil_total = sil_p, sil_t
        v514_wcet_max_us, v514_wcet_last_us = _parse_v514_silicon_wcet_from_kiem_thu(kt_txt)
        raw_passed, offline_xfailed, skipped_from_summary = _parse_pytest_suite_summary_ex(kt_txt)
        total_passed, offline_passed = _split_pytest_passed_counts(
            raw_passed, skipped_from_summary, int(pt["offline"]), hil_total
        )

    pytest_skipped = int(skipped_from_summary) if skipped_from_summary is not None else max(0, hil_total - hil_passed)
    stats: Dict[str, Any] = {
        "c99_sil_passed": c99_sil_passed,
        "c99_sil_total": c99_sil_total,
        "hmi_python_files": len(hmi_files),
        "hmi_loc_total": int(hmi_loc_total),
        "protocol_loc": int(protocol_loc),
        "pytest_test_functions_total": int(pt["total"]),
        "pytest_offline_functions": int(pt["offline"]),
        "pytest_collected_total": int(pt["total"]),
        "pytest_offline_collected": int(pt["offline"]),
        "pytest_def_functions_total": int(pt["def_functions_total"]),
        "pytest_collection_method": str(pt["method"]),
        "pytest_hil_passed": hil_passed,
        "pytest_hil_total": hil_total,
        "pytest_skipped": pytest_skipped,
        "qa_live_hil_6test_status": str(hil_info.get("qa_live_hil_6test_status", "HIL_RESULTS_NOT_FOUND")),
        "v514_silicon_wcet_max_us": round(v514_wcet_max_us, 2),
        "v514_silicon_wcet_last_us": round(v514_wcet_last_us, 2),
    }
    if total_passed is not None:
        stats["pytest_total_passed"] = total_passed
    if offline_passed is not None:
        stats["pytest_offline_passed"] = offline_passed
    if offline_xfailed is not None:
        stats["pytest_offline_xfailed"] = offline_xfailed
    stats.update(imp_live)
    return stats


def _live_artifacts_cache_key(lqr_enc_root: Path, datn_root: Path, robot_app_version: int) -> Tuple[Any, ...]:
    stm_dir = lqr_enc_root / "stm" / "ENCODER"
    bin_path = _find_newest_firmware_binary(stm_dir)
    map_path = bin_path.with_suffix(".map") if bin_path is not None else (stm_dir / "Release" / "ENCODER.map")
    hil_path = lqr_enc_root / "python" / "tests" / "hil_verification_results.json"
    kt_path = datn_root / "KIEM_THU.md"
    tests_dir = lqr_enc_root / "python" / "tests"
    py_root = lqr_enc_root / "python"

    def _sig(p: Optional[Path]) -> Tuple[int, int]:
        if p is None or not p.is_file():
            return (0, 0)
        st = p.stat()
        return (int(st.st_mtime_ns), int(st.st_size))

    t_files = sorted(tests_dir.glob("test_*.py")) if tests_dir.is_dir() else []
    tests_sig = (len(t_files), max((int(p.stat().st_mtime_ns) for p in t_files), default=0))
    py_files = [p for p in py_root.rglob("*.py") if "tests" not in p.parts] if py_root.is_dir() else []
    py_sig = (len(py_files), max((int(p.stat().st_mtime_ns) for p in py_files), default=0))
    return (
        str(lqr_enc_root), str(datn_root), int(robot_app_version),
        _sig(bin_path), _sig(map_path), _sig(hil_path), _sig(kt_path), tests_sig, py_sig,
    )


def read_live_firmware_artifacts(
    lqr_enc_root: Path = LQR_ENC_ROOT,
    datn_root: Path = DATN_ROOT,
    robot_app_version: Optional[int] = None,
    use_cache: bool = True,
    reuse_s1_importtime: bool = True,
    force_fresh_importtime: bool = False,
    _from_prefetch: bool = False,
) -> Dict[str, Any]:
    global _LIVE_PREFETCH_FUT
    ver = int(robot_app_version) if robot_app_version is not None else int(load_firmware_ssot(verify_c_python_parity=False).robot_app_version)
    ck = _live_artifacts_cache_key(lqr_enc_root, datn_root, ver)
    if use_cache and not force_fresh_importtime:
        with _CACHE_LOCK:
            cached = _LIVE_ARTIFACTS_CACHE.get(ck)
        if cached is not None:
            return copy.deepcopy(cached)
        if not _from_prefetch:
            with _LIVE_PREFETCH_LOCK:
                pf = _LIVE_PREFETCH_FUT
            if pf is not None and pf[0] == ck:
                return copy.deepcopy(pf[1].result())

    stm_dir = lqr_enc_root / "stm" / "ENCODER"
    bin_path = _find_newest_firmware_binary(stm_dir)
    if bin_path is not None:
        raw = bin_path.read_bytes()
        bin_bytes = len(raw)
        sha_full = hashlib.sha256(raw).hexdigest().upper()
        sha_short = f"{sha_full[:8]}...{sha_full[-8:]}"
        bin_rel = str(bin_path.relative_to(stm_dir)).replace("\\", "/")
    else:
        bin_bytes, sha_full, sha_short, bin_rel = 0, "", "", ""
    mem = _parse_memory_footprint_live(stm_dir, bin_path, bin_bytes)
    flash_scripts = _read_live_flash_scripts(stm_dir, ver)
    hil_info = _read_live_hil_verification(lqr_enc_root)
    qa_stats = _read_live_codebase_and_qa_stats(
        lqr_enc_root, datn_root, hil_info,
        reuse_s1_importtime=reuse_s1_importtime,
        force_fresh_importtime=force_fresh_importtime,
    )
    result = {
        "encoder_bin_bytes": int(bin_bytes),
        "encoder_bin_sha256": sha_full,
        "encoder_bin_sha256_short": sha_short,
        "encoder_bin_relpath": bin_rel,
        "flash_scripts": flash_scripts,
        "memory_footprint_bytes": mem,
        "hil": hil_info,
        "qa": qa_stats,
    }
    if use_cache:
        with _CACHE_LOCK:
            _LIVE_ARTIFACTS_CACHE[ck] = copy.deepcopy(result)
    return result


def prefetch_live_firmware_artifacts_async(
    lqr_enc_root: Path = LQR_ENC_ROOT,
    datn_root: Path = DATN_ROOT,
    robot_app_version: Optional[int] = None,
    force_fresh_importtime: bool = True,
) -> Future:
    """Khởi chạy nền read_live_firmware_artifacts ở t=0 (Thread nền, không chặn pipeline)."""
    global _LIVE_PREFETCH_FUT
    ver = int(robot_app_version) if robot_app_version is not None else int(load_firmware_ssot(verify_c_python_parity=False).robot_app_version)
    ck = _live_artifacts_cache_key(lqr_enc_root, datn_root, ver)
    fut: Future = Future()

    def _worker() -> None:
        global _LIVE_PREFETCH_FUT
        try:
            res = read_live_firmware_artifacts(
                lqr_enc_root, datn_root, ver,
                use_cache=True,
                reuse_s1_importtime=not force_fresh_importtime,
                force_fresh_importtime=force_fresh_importtime,
                _from_prefetch=True,
            )
            fut.set_result(res)
        except BaseException as exc:
            with _LIVE_PREFETCH_LOCK:
                if _LIVE_PREFETCH_FUT is not None and _LIVE_PREFETCH_FUT[1] is fut:
                    _LIVE_PREFETCH_FUT = None
            fut.set_exception(exc)

    with _LIVE_PREFETCH_LOCK:
        _LIVE_PREFETCH_FUT = (ck, fut)
    t = threading.Thread(target=_worker, name="s1-live-artifacts-prefetch", daemon=True)
    t.start()
    return fut


def load_firmware_ssot(verify_c_python_parity: bool = True) -> FirmwareSSOT:
    global _SSOT_CACHE
    if _SSOT_CACHE is not None:
        return _SSOT_CACHE
    v_txt = (FW_INC_DIR / "robot_app_version.h").read_text(encoding="utf-8", errors="replace")
    h_txt = (FW_INC_DIR / "stm32_deep_lqr_thuphap_6dof.h").read_text(encoding="utf-8", errors="replace")
    vh_path = FW_INC_DIR / "lqr_enc_vib.h"
    vh_txt = vh_path.read_text(encoding="utf-8", errors="replace") if vh_path.is_file() else ""
    c_txt = (FW_SRC_DIR / "lqr_enc_vib.c").read_text(encoding="utf-8", errors="replace")
    m_txt = (FW_SRC_DIR / "main.c").read_text(encoding="utf-8", errors="replace")
    app_ver = int(round(_parse_c_macro(v_txt, "ROBOT_APP_VERSION")))
    hil_live = _read_live_hil_verification(LQR_ENC_ROOT)
    tau_tr = _parse_c_array(c_txt, "LQR_TAU_DATASHEET_TR_NM")
    tau_cap = np.minimum(_parse_c_array(h_txt, "LQR_TAU_LIMIT_NM"), tau_tr)

    def _opt_macro(txt_a: str, txt_b: str, name: str, default: float) -> float:
        for src in (txt_a, txt_b):
            if src:
                m = re.search(rf"#define\s+{name}\s+\(?([0-9eE.+\-]+)[uUfFlL]*\)?", src)
                if m:
                    return float(m.group(1))
        return float(default)

    lugre_veps_sc = _parse_c_macro(c_txt, "LQR_V508_LUGRE_VEPS_SCALE")
    kt_path = DATN_ROOT / "KIEM_THU.md"
    v514_max_us, v514_last_us = _parse_v514_silicon_wcet_from_kiem_thu(
        kt_path.read_text(encoding="utf-8", errors="replace")
    ) if kt_path.is_file() else (62.0, 59.0)
    hil_ver_live = hil_live.get("hil_tested_app_version")
    hil_all_pass_live = (
        bool(hil_live.get("available"))
        and int(hil_live.get("hil_total", 0)) > 0
        and int(hil_live.get("hil_passed", 0)) == int(hil_live.get("hil_total", 0))
    )
    fw_hil_status_live = (
        "FLASHED_ON_STM32H723"
        if (hil_all_pass_live and hil_ver_live is not None and int(hil_ver_live) >= int(app_ver))
        else "BUILT_VERIFIED_SIL_PENDING_HIL"
    )
    ssot = FirmwareSSOT(
        robot_app_version=app_ver,
        dh_runtime_a_mm=tuple(float(x) for x in tsr.A_MM), dh_runtime_d_mm=tuple(float(x) for x in tsr.D_MM),
        dh_cad_d_mm=tuple(float(x) for x in _parse_c_array(h_txt, "LQR_DH_D_MM")),
        q_min_op_deg=tuple(float(x) for x in tsr.Q_MIN_DO), q_max_op_deg=tuple(float(x) for x in tsr.Q_MAX_DO),
        q_min_fw_deg=tuple(float(x) for x in _parse_c_array(h_txt, "LQR_Q_MIN_DH_DEG")),
        q_max_fw_deg=tuple(float(x) for x in _parse_c_array(h_txt, "LQR_Q_MAX_DH_DEG")),
        gearbox_tr_nm=tau_tr, tau_cap_eff_nm=tau_cap,
        gearbox_ks_fw_nm_rad=_parse_c_array(h_txt, "LQR_GEARBOX_KS_NM_RAD"),
        backlash_half_fw_rad=_parse_c_array(h_txt, "LQR_BACKLASH_HALF_RAD"),
        m_kp_cap=_parse_c_array(h_txt, "LQR_M_KP_CAP_KGM2"), m_kd_cap=_parse_c_array(h_txt, "LQR_M_KD_CAP_KGM2"),
        kp_low=_parse_c_array(h_txt, "LQR_KP_LOW"), kd_low=_parse_c_array(h_txt, "LQR_KD_LOW"), ki_low=_parse_c_array(h_txt, "LQR_KI_LOW"),
        kp_high=_parse_c_array(h_txt, "LQR_KP_HIGH"), kd_high=_parse_c_array(h_txt, "LQR_KD_HIGH"), ki_high=_parse_c_array(h_txt, "LQR_KI_HIGH"),
        kd_lpf_alpha=_parse_c_array(h_txt, "LQR_KD_LPF_ALPHA"),
        obs_alpha_low=_parse_c_array(h_txt, "LQR_OBS_ALPHA_LOW"), obs_beta_low=_parse_c_array(h_txt, "LQR_OBS_BETA_LOW"),
        lugre_lpf_alpha=_parse_c_macro(c_txt, "LQR_V505_LUGRE_LPF_ALPHA"),
        lugre_veps_scale=lugre_veps_sc,
        lugre_kep=_parse_c_macro(c_txt, "LQR_V509_LUGRE_KEP"),
        ekf_ev_blend=_parse_c_macro(c_txt, "LQR_V507_EKF_EV_BLEND"),
        ekf_lambda_d=_parse_c_macro(c_txt, "LQR_V505_EKF_LAMBDA_D"),
        ekf_gamma_scale=_parse_c_macro(c_txt, "LQR_V509_EKF_GAMMA_SCALE"),
        compliance_alpha=_parse_c_macro(c_txt, "LQR_V505_COMP_ALPHA"),
        compliance_limit_deg=float(lec.V505_GRAV_COMP_LIMIT_DEG[0]),
        compliance_lpf_alpha=_parse_c_macro(c_txt, "LQR_V505_COMP_LPF_ALPHA"),
        kj_inv_rad_per_nm=_parse_c_array(c_txt, "LQR_V505_KJ_INV_RAD_PER_NM"),
        ekf_alpha=_parse_c_array(c_txt, "LQR_V505_EKF_ALPHA"), ekf_beta=_parse_c_array(c_txt, "LQR_V505_EKF_BETA"),
        ekf_gamma_base=_parse_c_array(c_txt, "LQR_V505_EKF_GAMMA"),
        lugre_tau_c=_parse_c_array(c_txt, "LQR_V505_LUGRE_TAU_C"), lugre_tau_s=_parse_c_array(c_txt, "LQR_V505_LUGRE_TAU_S"),
        lugre_vs=_parse_c_array(c_txt, "LQR_V505_LUGRE_VS"), lugre_bv=_parse_c_array(c_txt, "LQR_V505_LUGRE_BV"),
        lugre_veps_base=_parse_c_array(c_txt, "LQR_V505_LUGRE_VEPS"), lugre_cap=_parse_c_array(c_txt, "LQR_V505_LUGRE_CAP"),
        fn1_default_hz=_parse_c_macro(c_txt, "LQR_VIB_FN1_DEFAULT_HZ"),
        fn2_default_hz=_parse_c_macro(c_txt, "LQR_VIB_FN2_DEFAULT_HZ"),
        fn3_default_hz=_parse_c_macro(c_txt, "LQR_VIB_FN3_DEFAULT_HZ"),
        j3_local_hz=_parse_c_macro(c_txt, "LQR_VIB_J3_LOCAL_HZ"),
        notch_q_default=_parse_c_macro(c_txt, "LQR_VIB_NOTCH_Q_DEFAULT"), notch_q_m3=5.0,
        pb14_preload_ms=_parse_c_macro(h_txt, "LQR_BRAKE_PRELOAD_MS"),
        pb14_release_dwell_ms=_parse_c_macro(m_txt, "BRAKE_RELEASE_DWELL_MS"),
        pb14_cat1_ena_hold_ms=_parse_c_macro(h_txt, "LQR_BRAKE_CAT1_ENA_HOLD_MS"),
        pb14_hold_ena_half_ms=int(round(_parse_c_macro(m_txt, "BRAKE_HOLD_ENA_HALF_MS"))),
        dwt_v509_full_wcet_us=float(hil_live["static_max_wcet_us"]),
        dwt_v509_historical_0x07_us=73.0,
        dwt_bypass_wcet_us=float(hil_live["bypass_us"]),
        pa7_filter_only_wcet_us=8.40,
        dwt_stream_max_wcet_us=float(hil_live["stream_live_max_wcet_us"]),
        j1_3flop_enable=int(round(_opt_macro(vh_txt, c_txt, "LQR_V512_J1_3FLOP_ENABLE", 0.0))),
        j1_kd_mode=int(round(_opt_macro(vh_txt, c_txt, "LQR_V512_J1_KD_MODE", 0.0))),
        j1_kd_scale_low_vel=_opt_macro(vh_txt, c_txt, "LQR_V512_J1_KD_SCALE", 1.0),
        j1_kd_vel_k=_opt_macro(vh_txt, c_txt, "LQR_V512_J1_KD_VEL_K", 25.0),
        j1_bl_gain=_opt_macro(vh_txt, c_txt, "LQR_V512_J1_BL_GAIN", 0.80),
        j1_lugre_veps_scale=_opt_macro(vh_txt, c_txt, "LQR_V514_J1_LUGRE_VEPS_SCALE", lugre_veps_sc),
        v514_silicon_wcet_max_us=v514_max_us,
        v514_silicon_wcet_last_us=v514_last_us,
        hil_tested_app_version=(int(hil_ver_live) if hil_ver_live is not None else None),
        hil_port=str(hil_live.get("port", "COM8")),
        fw_hil_status=fw_hil_status_live,
    )
    if verify_c_python_parity:
        for nm, vc_v, py_v in (
            ("LUGRE_LPF_ALPHA", ssot.lugre_lpf_alpha, float(lec.LQR_V505_LUGRE_LPF_ALPHA)),
            ("LUGRE_VEPS_SCALE", ssot.lugre_veps_scale, float(lec.LQR_V508_LUGRE_VEPS_SCALE)),
            ("LUGRE_KEP", ssot.lugre_kep, float(lec.LQR_V509_LUGRE_KEP)),
            ("EKF_EV_BLEND", ssot.ekf_ev_blend, float(lec.LQR_V507_EKF_EV_BLEND)),
            ("EKF_LAMBDA_D", ssot.ekf_lambda_d, float(lec.LQR_V505_EKF_LAMBDA_D)),
            ("EKF_GAMMA_SCALE", ssot.ekf_gamma_scale, float(lec.LQR_V509_EKF_GAMMA_SCALE)),
            ("BRAKE_PRELOAD_MS", ssot.pb14_preload_ms, float(lec.LQR_BRAKE_PRELOAD_MS)),
            ("BRAKE_CAT1_HOLD_MS", ssot.pb14_cat1_ena_hold_ms, float(lec.LQR_BRAKE_CAT1_ENA_HOLD_MS)),
        ):
            assert abs(vc_v - py_v) < 1e-6, f"Lệch parity C vs Python tại {nm}: C={vc_v}, Py={py_v}"
        assert ssot.pb14_hold_ena_half_ms == int(round(ssot.pb14_cat1_ena_hold_ms * 2.0)), "PB14 half-ms mismatch!"
    _SSOT_CACHE = ssot
    return ssot


def compute_stm32_ctrl_inertia_diag(
    M_link_diag: np.ndarray,
    params_or_j_arm: Dict[str, Any] | np.ndarray,
    j6_already_includes_rotor: bool = True,
) -> np.ndarray:
    """Quán tính điều khiển chuẩn STM32: M_ctrl = diag(M_link) + [J_arm[:5], 0.0].
    BẮT BUỘC đặt 0.0 ở J6 khi M_link xuất từ compute_dynamics_6dof(..., include_direct_drive_j6_rotor=True)
    để tránh cộng đúp J_arm[5] (+93.3%)."""
    m_d = np.maximum(np.asarray(M_link_diag, dtype=np.float64), 1e-6)
    if isinstance(params_or_j_arm, dict):
        j_arm = np.array([float(j["armature_reflected_kgm2"]) for j in params_or_j_arm["joints"]], dtype=np.float64)
    else:
        j_arm = np.asarray(params_or_j_arm, dtype=np.float64)
    add_vec = np.r_[j_arm[:5], 0.0] if j6_already_includes_rotor else j_arm[:6]
    return m_d + add_vec


def compute_stm32_v509_gains(
    M_diag: np.ndarray,
    ssot: FirmwareSSOT,
    schedule: str = "low",
    j_arm: Optional[np.ndarray] = None,
    j6_already_includes_rotor: bool = True,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    m_d = np.asarray(M_diag, dtype=np.float64)
    if j_arm is not None:
        m_d = compute_stm32_ctrl_inertia_diag(m_d, j_arm, j6_already_includes_rotor=j6_already_includes_rotor)
    m_kp, m_kd = np.minimum(m_d, ssot.m_kp_cap), np.minimum(m_d, ssot.m_kd_cap)
    if schedule == "high":
        return m_kp * ssot.kp_high, m_kd * ssot.kd_high, m_kp * ssot.ki_high
    return m_kp * ssot.kp_low, m_kd * ssot.kd_low, m_kp * ssot.ki_low


def _read_live_mlp_lut_simd_meta() -> Dict[str, Any]:
    """Đọc sống kiến trúc LUT kích hoạt & vi nhân SMLAD từ lqr_enc_vib.c (M41-12 SSOT)."""
    c_path = FW_SRC_DIR / "lqr_enc_vib.c"
    silu_n, tanh_n, blk4_en = 512, 256, 1
    legacy_sig = False
    if c_path.is_file():
        txt = c_path.read_text(encoding="utf-8", errors="ignore")
        m_s = re.search(r"#define\s+LQR_SILU_LUT_N\s+\(?(\d+)[uU]?\)?", txt)
        m_t = re.search(r"#define\s+LQR_TANH_LUT_N\s+\(?(\d+)[uU]?\)?", txt)
        m_b = re.search(r"#define\s+LQR_MLP_USE_BLK4_LDR\s+\(?(\d+)[uU]?\)?", txt)
        if m_s:
            silu_n = int(m_s.group(1))
        if m_t:
            tanh_n = int(m_t.group(1))
        if m_b:
            blk4_en = int(m_b.group(1))
        legacy_sig = bool(re.search(r"\bsig_lut\b|LQR_SIG_LUT_N", txt))
    silu_b = (silu_n + 1) * 2 * 4
    tanh_b = (tanh_n + 1) * 2 * 4
    tot_b = silu_b + tanh_b
    silu_kb = round(silu_b / 1024.0, 2)
    tanh_kb = round(tanh_b / 1024.0, 2)
    tot_kb = round(tot_b / 1024.0, 2)
    mk = "BLK4+blk3 (LQR_MLP_USE_BLK4_LDR=1)" if blk4_en else "LDRD blk2+tail1 (LQR_MLP_USE_BLK4_LDR=0)"
    return {
        "architecture": (
            f"silu_neg_lut[{silu_n + 1}][2] ({fmt_vn(silu_kb, 2)} KB) + "
            f"tanh_lut[{tanh_n + 1}][2] ({fmt_vn(tanh_kb, 2)} KB) = {fmt_vn(tot_kb, 2)} KB & {mk}"
        ),
        "silu_neg_lut_entries": [silu_n + 1, 2],
        "silu_neg_lut_bytes": silu_b,
        "silu_neg_lut_kb": silu_kb,
        "tanh_lut_entries": [tanh_n + 1, 2],
        "tanh_lut_bytes": tanh_b,
        "tanh_lut_kb": tanh_kb,
        "lut_total_bytes": tot_b,
        "lut_total_kb": tot_kb,
        "mlp_microkernel": mk,
        "blk4_ldr_enabled": bool(blk4_en),
        "legacy_sig_lut_removed": (not legacy_sig),
    }


def build_v509_unified_ssot_block(
    ssot: Optional[FirmwareSSOT] = None,
    existing_json: Optional[Dict[str, Any]] = None,
    live_artifacts: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    if ssot is None:
        ssot = load_firmware_ssot(verify_c_python_parity=True)
    prev = dict(existing_json.get("firmware_v509_unified_ssot", {})) if isinstance(existing_json, dict) else {}
    live = live_artifacts if live_artifacts is not None else read_live_firmware_artifacts(
        LQR_ENC_ROOT, DATN_ROOT, int(ssot.robot_app_version)
    )
    hil = live["hil"]
    qa_live = live["qa"]
    prev_sil = prev.get("sil_and_qa_verification", {}) if isinstance(prev.get("sil_and_qa_verification"), dict) else {}
    sil_qa: Dict[str, Any] = {
        "c99_sil_passed": int(qa_live["c99_sil_passed"]),
        "c99_sil_total": int(qa_live["c99_sil_total"]),
        "parity_c_vs_python_nm": float(prev_sil.get("parity_c_vs_python_nm", 0.00898)),
        "hmi_python_files": int(qa_live["hmi_python_files"]),
        "hmi_loc_total": int(qa_live["hmi_loc_total"]),
        "protocol_loc": int(qa_live["protocol_loc"]),
        "pytest_test_functions_total": int(qa_live["pytest_test_functions_total"]),
        "pytest_offline_functions": int(qa_live["pytest_offline_functions"]),
        "pytest_collected_total": int(qa_live.get("pytest_collected_total", qa_live["pytest_test_functions_total"])),
        "pytest_offline_collected": int(qa_live.get("pytest_offline_collected", qa_live["pytest_offline_functions"])),
        "pytest_def_functions_total": int(qa_live.get("pytest_def_functions_total", qa_live["pytest_test_functions_total"])),
        "pytest_collection_method": str(qa_live.get("pytest_collection_method", "pytest_collect_only")),
        "pytest_hil_passed": int(qa_live["pytest_hil_passed"]),
        "pytest_hil_total": int(qa_live["pytest_hil_total"]),
        "pytest_skipped": int(qa_live["pytest_skipped"]),
        "qa_live_hil_6test_status": str(qa_live["qa_live_hil_6test_status"]),
    }
    for opt_k in ("pytest_total_passed", "pytest_offline_passed", "pytest_offline_xfailed"):
        if opt_k in qa_live:
            sil_qa[opt_k] = int(qa_live[opt_k])
    # Ưu tiên tuyệt đối importtime đo live trực tiếp (chia sẻ 1 lần giữa S1 và S2 qua py_sig)
    for imp_k in (
        "realtime_gon_import_ms", "realtime_gon_import_ms_range",
        "protocol_import_ms", "protocol_import_ms_range",
        "trajectory_import_ms", "trajectory_import_ms_range",
        "importtime_source", "importtime_py_sig",
    ):
        if imp_k in qa_live:
            sil_qa[imp_k] = qa_live[imp_k]
        elif imp_k in prev_sil and imp_k not in ("importtime_source", "importtime_py_sig"):
            sil_qa[imp_k] = prev_sil[imp_k]
    for keep_k in (
        "tk_fonts_under_9pt", "window_geometry", "in_ram_stress_tests_passed",
    ):
        if keep_k in prev_sil:
            sil_qa[keep_k] = prev_sil[keep_k]

    v514_wcet_max = float(qa_live.get("v514_silicon_wcet_max_us", ssot.v514_silicon_wcet_max_us))
    v514_wcet_last = float(qa_live.get("v514_silicon_wcet_last_us", ssot.v514_silicon_wcet_last_us))
    hil_ver = hil.get("hil_tested_app_version")
    hil_tag = f"v{int(hil_ver)} {hil['port']}" if hil_ver is not None else f"v{int(ssot.robot_app_version)} {hil['port']}"
    hil_all_pass = bool(hil.get("available")) and int(hil.get("hil_total", 0)) > 0 and int(hil.get("hil_passed", 0)) == int(hil.get("hil_total", 0))
    fw_status = (
        "FLASHED_ON_STM32H723"
        if (hil_all_pass and hil_ver is not None and int(hil_ver) >= int(ssot.robot_app_version))
        else "BUILT_VERIFIED_SIL_PENDING_HIL"
    )

    dwt_block: Dict[str, Any] = {
        "port": str(hil["port"]),
        "cpu_mhz": 550,
        "hil_tested_app_version": hil_ver,
        "bypass_us": float(hil["bypass_us"]),
        "v509_full_hybrid_0x77_us": float(hil["static_max_wcet_us"]),
        "v509_cpu_load_1khz_pct": round(float(hil["static_max_wcet_us"]) / 10.0, 2),
        "static_max_wcet_us": float(hil["static_max_wcet_us"]),
        "stream_live_max_wcet_us": float(hil["stream_live_max_wcet_us"]),
        "v514_live_silicon_wcet_max_us": round(v514_wcet_max, 2),
        "v514_live_silicon_wcet_last_us": round(v514_wcet_last, 2),
        "v514_live_silicon_cpu_load_1khz_pct": round(v514_wcet_max / 10.0, 2),
        "hil_duration_s": hil["hil_duration_s"],
        "hil_crc_errors": int(hil["crc_errors"]),
        "hil_pvt_frames_total": int(hil.get("hil_pvt_frames_total", 0)),
        "qa_live_hil_6test_status": str(hil["qa_live_hil_6test_status"]),
        "hil_source": str(hil["source"]),
        "historical_wcet_reference": {
            "v514_live_silicon_wcet_max_us": round(v514_wcet_max, 2),
            "v514_live_silicon_wcet_last_us": round(v514_wcet_last, 2),
            "v514_live_silicon_cpu_load_1khz_pct": round(v514_wcet_max / 10.0, 2),
            "v509_historical_0x07_us": float(ssot.dwt_v509_historical_0x07_us),
            "v504_com5_historical_wcet_us": "81-86 (EI 5%: 81/84 us, 2-Mode: 83/86 us)",
            "note": (
                f"Mốc thực đo trên chip v514 = {v514_wcet_max:.0f} µs max / {v514_wcet_last:.0f} µs last "
                f"({v514_wcet_max / 10.0:.1f}% ISR 1 kHz); các mốc lịch sử v504/v509/v514 tách rạch ròi "
                f"khỏi bảng đo HIL live hiện hành ({hil_tag}, {hil['qa_live_hil_6test_status']})."
            ),
        },
    }
    r = lambda arr, d=4: [round(float(x), d) for x in arr]
    block: Dict[str, Any] = {
        "robot_app_version": int(ssot.robot_app_version),
        "status": fw_status,
        "hil_tested_fw_version": hil_ver,
        "encoder_bin_bytes": int(live["encoder_bin_bytes"]),
        "encoder_bin_sha256": str(live["encoder_bin_sha256"]),
        "encoder_bin_sha256_short": str(live["encoder_bin_sha256_short"]),
        "encoder_bin_relpath": str(live["encoder_bin_relpath"]),
        "flash_scripts": list(live["flash_scripts"]),
        "compiler_warnings_werror_c99_pedantic": 0,
        "canonical_source": f"lqr_enc_vib.c v{ssot.robot_app_version} Full Hybrid (0x77) — F12+F13+F14 unified 1:1 C <-> Python SSOT",
        "memory_footprint_bytes": dict(live["memory_footprint_bytes"]),
        "mlp_lut_and_simd": _read_live_mlp_lut_simd_meta(),
        "gearbox_tr_nm": r(ssot.gearbox_tr_nm), "effective_tau_cap_nm": r(ssot.tau_cap_eff_nm),
        "six_locked_constants_v509": {
            "LQR_V505_LUGRE_LPF_ALPHA": round(ssot.lugre_lpf_alpha, 4),
            "LQR_V508_LUGRE_VEPS_SCALE": round(ssot.lugre_veps_scale, 4),
            "LQR_V509_LUGRE_KEP": round(ssot.lugre_kep, 4),
            "LQR_V507_EKF_EV_BLEND": round(ssot.ekf_ev_blend, 4),
            "LQR_V505_EKF_LAMBDA_D": round(ssot.ekf_lambda_d, 4),
            "LQR_V509_EKF_GAMMA_SCALE": round(ssot.ekf_gamma_scale, 4),
        },
        "j1_d_tuning_constants_v514": {
            "LQR_V512_J1_3FLOP_ENABLE": int(ssot.j1_3flop_enable),
            "LQR_V512_J1_KD_MODE": int(ssot.j1_kd_mode),
            "LQR_V512_J1_KD_SCALE": round(float(ssot.j1_kd_scale_low_vel), 4),
            "LQR_V512_J1_KD_VEL_K": round(float(ssot.j1_kd_vel_k), 4),
            "LQR_V512_J1_BL_GAIN": round(float(ssot.j1_bl_gain), 4),
            "LQR_V514_J1_LUGRE_VEPS_SCALE": round(float(ssot.j1_lugre_veps_scale), 4),
        },
        "compliance_alpha": round(ssot.compliance_alpha, 4), "compliance_limit_deg": round(ssot.compliance_limit_deg, 4),
        "compliance_blend_lpf_alpha": round(ssot.compliance_lpf_alpha, 4),
        "ekf_architecture": "parallel_3state_alpha_beta_gamma_plus_ab_loop_v509",
        "ekf_3state_alpha": r(ssot.ekf_alpha, 6), "ekf_3state_beta": r(ssot.ekf_beta, 6),
        "ekf_3state_gamma_base": r(ssot.ekf_gamma_base, 7),
        "ekf_gamma_scale": round(ssot.ekf_gamma_scale, 4), "ekf_lambda_d": round(ssot.ekf_lambda_d, 4),
        "ekf_ev_blend": round(ssot.ekf_ev_blend, 4),
        "bode_33p3hz_cos_phi": prev.get("bode_33p3hz_cos_phi", {"J1": 0.921, "J2": 0.5975, "J3": 0.8192}),
        "lugre_tau_c_nm": r(ssot.lugre_tau_c), "lugre_tau_s_nm": r(ssot.lugre_tau_s),
        "lugre_v_s_rad_s": r(ssot.lugre_vs), "lugre_b_v_nms_rad": r(ssot.lugre_bv),
        "lugre_v_eps_base_rad_s": r(ssot.lugre_veps_base), "lugre_veps_scale": round(ssot.lugre_veps_scale, 4),
        "lugre_cap_25pct_tau_cap_nm": r(ssot.lugre_cap), "lugre_comp_gain": 1.0,
        "lugre_lpf_alpha": round(ssot.lugre_lpf_alpha, 4), "lugre_k_ep": round(ssot.lugre_kep, 4),
        "lugre_sigma0_ssot_nm_rad": r(LUGRE_SIGMA0_SSOT),
        "lugre_sigma1_ssot_nms_rad": r(LUGRE_SIGMA1_SSOT),
        "notch_stages_per_axis": [1, 1, 3, 0, 0, 0],
        "notch_k3_3stages_hz": [round(ssot.j3_local_hz, 3), round(ssot.fn3_default_hz, 3), round(ssot.fn2_default_hz, 3)],
        "notch_freqs_hz": {
            "K1_fn1": round(ssot.fn1_default_hz, 3),
            "K2_fn2": round(ssot.fn2_default_hz, 3),
            "K3_s1_j3_local": round(ssot.j3_local_hz, 3),
            "K3_s2_fn3": round(ssot.fn3_default_hz, 3),
            "K3_s3_fn2": round(ssot.fn2_default_hz, 3),
            "Q_default": round(ssot.notch_q_default, 3),
            "Q_m3": round(ssot.notch_q_m3, 3),
        },
        "safety_interlock_pl_d": {
            "estop_pc0_bypass_alarm_immune": True,
            "pb14_brake_hold_ena_half_ms": int(ssot.pb14_hold_ena_half_ms),
            "pb14_brake_hold_stator_ms": round(ssot.pb14_cat1_ena_hold_ms, 1),
            "pb14_brake_preload_ms": round(ssot.pb14_preload_ms, 1),
            "pb14_brake_dwell_ms": round(ssot.pb14_release_dwell_ms, 1),
            "pb14_gpiob_idr_readback": True,
        },
        "dwt_on_chip_com8_550mhz_us": dwt_block,
        "sil_and_qa_verification": sil_qa,
    }
    if "benchmark_20_phrases_iso9283_v509" in prev:
        block["benchmark_20_phrases_iso9283_v509"] = prev["benchmark_20_phrases_iso9283_v509"]
    return block


# Bí danh chuẩn chung để S2 (`phan_tich_lqr_datn.py`) import trực tiếp (xóa ~815 LOC trùng BC21-13)
build_firmware_v509_unified_ssot_block = build_v509_unified_ssot_block


# ==============================================================================
# 3. SHAPER / BIQUAD NOTCH / Q31 / FREQZ (ỦY QUYỀN TRỰC TIẾP vibration_shaper.py)
# ==============================================================================
def design_zv_shaper(fn_hz: float, zeta: float = 0.035) -> Tuple[np.ndarray, np.ndarray]:
    A, t = vs.design_zv(float(fn_hz), float(zeta))
    return np.asarray(A, dtype=np.float64), np.asarray(t, dtype=np.float64)


def design_zvd_shaper(fn_hz: float, zeta: float = 0.035) -> Tuple[np.ndarray, np.ndarray]:
    A, t = vs.design_zvd(float(fn_hz), float(zeta))
    return np.asarray(A, dtype=np.float64), np.asarray(t, dtype=np.float64)


def design_ei_shaper(fn_hz: float, zeta: float = 0.035, v_tol: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
    A, t = vs.design_ei(float(fn_hz), float(zeta), v_tol=float(v_tol))
    return np.asarray(A, dtype=np.float64), np.asarray(t, dtype=np.float64)


def convolve_shapers(A1: np.ndarray, t1: np.ndarray, A2: np.ndarray, t2: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    amps, times = np.outer(A1, A2).ravel(), np.add.outer(t1, t2).ravel()
    order = np.argsort(times)
    amps_s = amps[order]
    return amps_s / np.sum(amps_s), times[order]


def shaper_sensitivity_curve(A: np.ndarray, t_imp: np.ndarray, f_sweep_hz: np.ndarray, zeta: float) -> np.ndarray:
    wn = 2.0 * np.pi * np.asarray(f_sweep_hz, dtype=np.float64)[None, :]
    wd = wn * math.sqrt(max(1e-9, 1.0 - zeta * zeta))
    tk, ak = np.asarray(t_imp, dtype=np.float64)[:, None], np.asarray(A, dtype=np.float64)[:, None]
    ef = np.exp(zeta * wn * (tk - float(t_imp[-1])))
    return np.hypot(np.sum(ak * ef * np.cos(wd * tk), axis=0), np.sum(ak * ef * np.sin(wd * tk), axis=0))


def apply_shaper_discrete(signal: np.ndarray, dt: float, A: np.ndarray, t_imp: np.ndarray) -> np.ndarray:
    sig = np.asarray(signal, dtype=np.float64)
    N, u0 = len(sig), float(sig[0])
    out = np.zeros(N, dtype=np.float64)
    for ak, tk in zip(A, t_imp):
        sf = float(tk) / dt
        m = int(math.floor(sf)); frac = sf - m
        for k_s, w_s in ((m, 1.0 - frac), (m + 1, frac)):
            w = float(ak) * w_s
            if abs(w) < 1e-15:
                continue
            if k_s == 0:
                out += w * sig
            elif k_s < N:
                out[:k_s] += w * u0; out[k_s:] += w * sig[:-k_s]
            else:
                out += w * u0
    return out


def design_biquad_notch(f0_hz: float, Q: float, fs_hz: float) -> Dict[str, float]:
    bf = vs.BiquadNotchFilter(float(f0_hz), float(fs_hz), q=float(Q))
    return {"f0_hz": round(float(f0_hz), 3), "Q": round(float(Q), 3), "fs_hz": round(float(fs_hz), 1),
            "b0": float(bf.b0), "b1": float(bf.b1), "b2": float(bf.b2), "a1": float(bf.a1), "a2": float(bf.a2)}


def build_k123_notch_bank(fn1: float, fn2: float, fn3: float, f_j3_local: float = 16.600,
                          fs_hz: float = 1000.0, q_default: float = 4.5, q_m3: float = 5.0) -> Dict[str, Dict[str, float]]:
    return {
        "K1_notch_mode1": design_biquad_notch(fn1, Q=q_default, fs_hz=fs_hz),
        "K2_notch_mode2": design_biquad_notch(fn2, Q=q_default, fs_hz=fs_hz),
        "K3_notch_j3_local_16p60hz": design_biquad_notch(f_j3_local, Q=q_default, fs_hz=fs_hz),
        "K3_notch_mode2": design_biquad_notch(fn2, Q=q_default, fs_hz=fs_hz),
        "K3_notch_mode3": design_biquad_notch(fn3, Q=q_m3, fs_hz=fs_hz),
    }


def apply_biquad_df2t(signal: np.ndarray, coeffs: Dict[str, float]) -> np.ndarray:
    sig = np.asarray(signal, dtype=np.float64)
    b = np.array([coeffs["b0"], coeffs["b1"], coeffs["b2"]], dtype=np.float64)
    a = np.array([1.0, coeffs["a1"], coeffs["a2"]], dtype=np.float64)
    u0 = float(sig[0])
    s2 = (b[2] - a[2]) * u0
    y, _ = lfilter(b, a, sig, zi=np.array([(b[1] - a[1]) * u0 + s2, s2], dtype=np.float64))
    return y


def biquad_freqz(coeffs: Dict[str, float], f_hz: np.ndarray) -> np.ndarray:
    z1 = np.exp(-2j * np.pi * np.asarray(f_hz, dtype=np.float64) / float(coeffs["fs_hz"]))
    z2 = z1 * z1
    return (float(coeffs["b0"]) + float(coeffs["b1"]) * z1 + float(coeffs["b2"]) * z2) / (1.0 + float(coeffs["a1"]) * z1 + float(coeffs["a2"]) * z2)


def shaper_freqz(A: np.ndarray, t_imp: np.ndarray, f_hz: np.ndarray) -> np.ndarray:
    w = 2.0 * np.pi * np.asarray(f_hz, dtype=np.float64)
    return np.sum(np.asarray(A, dtype=np.float64)[:, None] * np.exp(-1j * np.asarray(t_imp, dtype=np.float64)[:, None] * w[None, :]), axis=0)


def to_q31_exact_sum(amps: np.ndarray) -> List[int]:
    q31 = 1 << 31
    an = np.asarray(amps, dtype=np.float64); an = an / np.sum(an)
    qv = [int(round(float(x) * q31)) for x in an]
    qv[int(np.argmax(qv))] += q31 - sum(qv)
    assert sum(qv) == q31
    return qv


# ==============================================================================
# 4. ĐỘNG HỌC, ĐỘNG LỰC HỌC 6-DOF / SPONG 12-DOF & CACHE IN-RAM (05↔09, 08↔09)
# ==============================================================================
_CHAR_XY_CACHE: Dict[str, np.ndarray] = {}
_LETTER_IK_CACHE: Dict[Tuple[str, float, float], Dict[str, Any]] = {}
_GRID225_IK_CACHE: Dict[Tuple[int, int], Dict[str, Any]] = {}
_DYN_PRECOMP_CACHE: Dict[Tuple[int, int, float], Dict[str, Any]] = {}


def load_robot_physical_params(json_path: Optional[Path] = None) -> Dict[str, Any]:
    with open((MOD_DIRS["01"] / "thong_so_vat_ly_dao_dong_6dof.json") if json_path is None else Path(json_path), "r", encoding="utf-8") as f:
        return json.load(f)


def fk_chain_dh(q_rad: np.ndarray, a_m: Sequence[float] | np.ndarray, d_m: Sequence[float] | np.ndarray,
                alpha_rad: Sequence[float] | np.ndarray) -> List[np.ndarray]:
    T = np.eye(4, dtype=np.float64); out = [T.copy()]
    for i in range(6):
        ct, st = math.cos(float(q_rad[i])), math.sin(float(q_rad[i]))
        ca, sa = math.cos(float(alpha_rad[i])), math.sin(float(alpha_rad[i]))
        ai, di = float(a_m[i]), float(d_m[i])
        T = T @ np.array([[ct, -st * ca, st * sa, ai * ct], [st, ct * ca, -ct * sa, ai * st],
                          [0.0, sa, ca, di], [0.0, 0.0, 0.0, 1.0]], dtype=np.float64)
        out.append(T.copy())
    return out


_DYN_TABLES_CACHE: Dict[int, Tuple[Any, ...]] = {}


def _get_dyn_tables(params: Dict[str, Any]) -> Tuple[Any, ...]:
    pid = id(params)
    tbl = _DYN_TABLES_CACHE.get(pid)
    if tbl is not None:
        return tbl
    dh = params["dh_active"]
    a_m = tuple(float(x) for x in dh["a_m"])
    d_m = tuple(float(x) for x in dh["d_m"])
    ca_t = tuple(math.cos(float(x)) for x in dh["alpha_rad"])
    sa_t = tuple(math.sin(float(x)) for x in dh["alpha_rad"])
    lks = params["moving_links_1_to_6"]
    masses = tuple(float(lk["mass_kg"]) for lk in lks)
    coms = tuple(np.asarray(lk["com_local_dh_m"], dtype=np.float64) for lk in lks)
    inertias = tuple(np.asarray(lk["inertia_local_dh_3x3_kgm2"], dtype=np.float64) for lk in lks)
    j6_arm = float(params["joints"][5]["armature_reflected_kgm2"])
    tbl = (a_m, d_m, ca_t, sa_t, masses, coms, inertias, j6_arm)
    with _CACHE_LOCK:
        if len(_DYN_TABLES_CACHE) > 32:
            _DYN_TABLES_CACHE.clear()
        _DYN_TABLES_CACHE[pid] = tbl
    return tbl


def compute_dynamics_6dof(q_rad: np.ndarray, params: Dict[str, Any], payload_kg: float = 0.0,
                          include_direct_drive_j6_rotor: bool = True) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    a_m, d_m, ca_t, sa_t, masses, coms, inertias, j6_arm = _get_dyn_tables(params)
    Rs = [np.eye(3, dtype=np.float64)]
    ps = [np.zeros(3, dtype=np.float64)]
    zs = [np.array([0.0, 0.0, 1.0], dtype=np.float64)]
    for i in range(6):
        ct, st = math.cos(float(q_rad[i])), math.sin(float(q_rad[i]))
        ca, sa, ai, di = ca_t[i], sa_t[i], a_m[i], d_m[i]
        Ri_loc = np.array([[ct, -st * ca, st * sa], [st, ct * ca, -ct * sa], [0.0, sa, ca]], dtype=np.float64)
        pi_loc = np.array([ai * ct, ai * st, di], dtype=np.float64)
        p_new = ps[-1] + Rs[-1] @ pi_loc
        R_new = Rs[-1] @ Ri_loc
        Rs.append(R_new); ps.append(p_new); zs.append(R_new[:, 2])

    M, g_vec = np.zeros((6, 6), dtype=np.float64), np.zeros(6, dtype=np.float64)
    Jv = np.zeros((3, 6), dtype=np.float64)
    Jw = np.zeros((3, 6), dtype=np.float64)
    for k in range(1, 7):
        mk = masses[k - 1]; Rk = Rs[k]
        pc = ps[k] + Rk @ coms[k - 1]
        pc0, pc1, pc2 = float(pc[0]), float(pc[1]), float(pc[2])
        for j in range(k):
            zj, pj = zs[j], ps[j]
            zx, zy, zz = float(zj[0]), float(zj[1]), float(zj[2])
            rx, ry, rz = pc0 - float(pj[0]), pc1 - float(pj[1]), pc2 - float(pj[2])
            Jv[0, j] = zy * rz - zz * ry
            Jv[1, j] = zz * rx - zx * rz
            Jv[2, j] = zx * ry - zy * rx
            Jw[0, j] = zx; Jw[1, j] = zy; Jw[2, j] = zz
            g_vec[j] += mk * GRAVITY_M_S2 * (zx * ry - zy * rx)
        Jvk, Jwk = Jv[:, :k], Jw[:, :k]
        Iw = Rk @ inertias[k - 1] @ Rk.T
        M[:k, :k] += mk * (Jvk.T @ Jvk) + (Jwk.T @ Iw @ Jwk)
    p_tcp = ps[6].copy()
    J_tcp = np.zeros((6, 6), dtype=np.float64)
    pt0, pt1, pt2 = float(p_tcp[0]), float(p_tcp[1]), float(p_tcp[2])
    for j in range(6):
        zj, pj = zs[j], ps[j]
        zx, zy, zz = float(zj[0]), float(zj[1]), float(zj[2])
        rx, ry, rz = pt0 - float(pj[0]), pt1 - float(pj[1]), pt2 - float(pj[2])
        J_tcp[0, j] = zy * rz - zz * ry
        J_tcp[1, j] = zz * rx - zx * rz
        J_tcp[2, j] = zx * ry - zy * rx
        J_tcp[3, j] = zx; J_tcp[4, j] = zy; J_tcp[5, j] = zz
    if payload_kg > 0.0:
        M += payload_kg * (J_tcp[:3, :].T @ J_tcp[:3, :]) + payload_kg * (0.035 ** 2) * (J_tcp[3:, :].T @ J_tcp[3:, :])
        g_vec += payload_kg * GRAVITY_M_S2 * J_tcp[2, :]
    if include_direct_drive_j6_rotor:
        M[5, 5] += j6_arm
    return 0.5 * (M + M.T), g_vec, J_tcp, p_tcp


def compute_dynamics_6dof_batch(
    Q_batch: np.ndarray,
    params: Dict[str, Any],
    payload_kg: float = 0.0,
    include_direct_drive_j6_rotor: bool = True,
    return_jacobian_tcp: bool = False,
) -> Tuple[Any, ...]:
    """Tính vector hóa lô B tư thế M(q), g(q) (và tùy chọn J_tcp, p_tcp), nhanh ~110x, bit-exact <= 1e-14."""
    Q = np.asarray(Q_batch, dtype=np.float64)
    B = Q.shape[0]
    a_m, d_m, ca_t, sa_t, masses, coms, inertias, j6_arm = _get_dyn_tables(params)
    Rs = [np.broadcast_to(np.eye(3, dtype=np.float64), (B, 3, 3)).copy()]
    ps = [np.zeros((B, 3), dtype=np.float64)]
    zs = [np.broadcast_to(np.array([0.0, 0.0, 1.0], dtype=np.float64), (B, 3)).copy()]
    for i in range(6):
        ct, st = np.cos(Q[:, i]), np.sin(Q[:, i])
        ca, sa, ai, di = ca_t[i], sa_t[i], a_m[i], d_m[i]
        Ri = np.zeros((B, 3, 3), dtype=np.float64)
        Ri[:, 0, 0] = ct;  Ri[:, 0, 1] = -st * ca; Ri[:, 0, 2] = st * sa
        Ri[:, 1, 0] = st;  Ri[:, 1, 1] = ct * ca;  Ri[:, 1, 2] = -ct * sa
        Ri[:, 2, 1] = sa;  Ri[:, 2, 2] = ca
        pi = np.empty((B, 3), dtype=np.float64)
        pi[:, 0] = ai * ct; pi[:, 1] = ai * st; pi[:, 2] = di
        p_new = ps[-1] + np.einsum("bij,bj->bi", Rs[-1], pi)
        R_new = Rs[-1] @ Ri
        Rs.append(R_new); ps.append(p_new); zs.append(R_new[:, :, 2])

    M = np.zeros((B, 6, 6), dtype=np.float64)
    g_vec = np.zeros((B, 6), dtype=np.float64)
    for k in range(1, 7):
        mk = masses[k - 1]; Rk = Rs[k]
        pc = ps[k] + np.einsum("bij,j->bi", Rk, coms[k - 1])
        Jv = np.zeros((B, 3, k), dtype=np.float64)
        Jw = np.zeros((B, 3, k), dtype=np.float64)
        for j in range(k):
            zj = zs[j]; r = pc - ps[j]
            Jv[:, 0, j] = zj[:, 1] * r[:, 2] - zj[:, 2] * r[:, 1]
            Jv[:, 1, j] = zj[:, 2] * r[:, 0] - zj[:, 0] * r[:, 2]
            Jv[:, 2, j] = zj[:, 0] * r[:, 1] - zj[:, 1] * r[:, 0]
            Jw[:, :, j] = zj
            g_vec[:, j] += mk * GRAVITY_M_S2 * Jv[:, 2, j]
        Iw = (Rk @ inertias[k - 1]) @ np.swapaxes(Rk, 1, 2)
        M[:, :k, :k] += mk * (np.swapaxes(Jv, 1, 2) @ Jv) + (np.swapaxes(Jw, 1, 2) @ Iw @ Jw)

    Jt = None
    if payload_kg > 0.0 or return_jacobian_tcp:
        pt = ps[6]
        Jt = np.zeros((B, 6, 6), dtype=np.float64)
        for j in range(6):
            zj = zs[j]; r = pt - ps[j]
            Jt[:, 0, j] = zj[:, 1] * r[:, 2] - zj[:, 2] * r[:, 1]
            Jt[:, 1, j] = zj[:, 2] * r[:, 0] - zj[:, 0] * r[:, 2]
            Jt[:, 2, j] = zj[:, 0] * r[:, 1] - zj[:, 1] * r[:, 0]
            Jt[:, 3:, j] = zj
        if payload_kg > 0.0:
            M += payload_kg * (np.swapaxes(Jt[:, :3, :], 1, 2) @ Jt[:, :3, :]) + payload_kg * (0.035 ** 2) * (np.swapaxes(Jt[:, 3:, :], 1, 2) @ Jt[:, 3:, :])
            g_vec += payload_kg * GRAVITY_M_S2 * Jt[:, 2, :]
    if include_direct_drive_j6_rotor:
        M[:, 5, 5] += j6_arm
    M = 0.5 * (M + np.swapaxes(M, 1, 2))
    if return_jacobian_tcp:
        return M, g_vec, Jt, ps[6]
    return M, g_vec


def compute_gravity_and_tcp_fast(q_rad: np.ndarray, params: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    dh = params["dh_active"]; Ts = fk_chain_dh(q_rad, dh["a_m"], dh["d_m"], dh["alpha_rad"])
    zs = [Ts[j][:3, 2] for j in range(6)]; ps = [Ts[j][:3, 3] for j in range(6)]
    g = np.zeros(6, dtype=np.float64)
    for k, lk in enumerate(params["moving_links_1_to_6"], start=1):
        mk = float(lk["mass_kg"]); pc = Ts[k][:3, 3] + Ts[k][:3, :3] @ np.asarray(lk["com_local_dh_m"], dtype=np.float64)
        for j in range(k):
            g[j] += mk * GRAVITY_M_S2 * (zs[j][0] * (pc[1] - ps[j][1]) - zs[j][1] * (pc[0] - ps[j][0]))
    return g, Ts[6][:3, 3].copy()


def compute_coriolis_6dof(q_rad: np.ndarray, qd_rad: np.ndarray, params: Dict[str, Any], payload_kg: float = 0.0) -> np.ndarray:
    spd = float(np.linalg.norm(qd_rad))
    if spd < 1e-9:
        return np.zeros(6, dtype=np.float64)
    eps = 1e-5; dt_d = eps / max(spd, 1.0)
    Mp = compute_dynamics_6dof(q_rad + dt_d * qd_rad, params, payload_kg=payload_kg)[0]
    Mm = compute_dynamics_6dof(q_rad - dt_d * qd_rad, params, payload_kg=payload_kg)[0]
    grad = np.zeros(6, dtype=np.float64)
    for k in range(1, 6):
        dq = np.zeros(6); dq[k] = eps
        grad[k] = float(qd_rad @ ((compute_dynamics_6dof(q_rad + dq, params, payload_kg=payload_kg)[0]
                                   - compute_dynamics_6dof(q_rad - dq, params, payload_kg=payload_kg)[0]) @ qd_rad)) / (2.0 * eps)
    return ((Mp - Mm) / (2.0 * dt_d)) @ qd_rad - 0.5 * grad


def build_spong_12dof_matrices(q_rad: np.ndarray, params: Dict[str, Any], payload_kg: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    M_l = compute_dynamics_6dof(q_rad, params, payload_kg=payload_kg, include_direct_drive_j6_rotor=False)[0]
    J_a = np.array([j["armature_reflected_kgm2"] for j in params["joints"]], dtype=np.float64)
    Km = np.diag([j["k_mech_series_nm_rad"] for j in params["joints"]])
    Ke = np.diag([j["k_em_output_nm_rad"] for j in params["joints"]])
    Z = np.zeros((6, 6))
    M12, K12 = np.block([[M_l, Z], [Z, np.diag(J_a)]]), np.block([[Km, -Km], [-Km, Km + Ke]])
    return 0.5 * (M12 + M12.T), 0.5 * (K12 + K12.T)


def _trajectory_q_fingerprint(Q: np.ndarray) -> Tuple[Any, ...]:
    n = len(Q)
    mid = n // 2
    return (
        Q.shape,
        round(float(Q[0, 0]), 8), round(float(Q[0, 1]), 8),
        round(float(Q[mid, 0]), 8), round(float(Q[mid, 1]), 8),
        round(float(Q[-1, 0]), 8), round(float(Q[-1, 1]), 8),
        round(float(np.sum(Q)), 6),
    )


def precompute_trajectory_dynamics(t_grid: np.ndarray, Q_ref: np.ndarray, params: Dict[str, Any],
                                   sample_dt: float = 0.050, cache_key: Optional[str] = None) -> Dict[str, Any]:
    fp = _trajectory_q_fingerprint(Q_ref)
    ck = (hash(cache_key) if cache_key is not None else hash(fp), len(t_grid), round(float(sample_dt), 4))
    with _CACHE_LOCK:
        cached = _DYN_PRECOMP_CACHE.get(ck)
    if cached is not None and cached.get("q_fingerprint") == fp:
        return cached
    dt, N = float(t_grid[1] - t_grid[0]), len(t_grid)
    idx_sub = np.unique(np.concatenate([np.arange(0, N, max(1, int(round(sample_dt / dt)))), [N - 1]]))
    nk = len(idx_sub)
    # M23B-01: Plant 2-mass Spong tách riêng rotor J_arm[5] -> dùng M_link thuần 6/6 trục
    # (include_direct_drive_j6_rotor=False) để không cộng đúp J_arm[5], khôi phục f_J6 plant = 206.87 Hz.
    M_list, TG_sub = compute_dynamics_6dof_batch(Q_ref[idx_sub], params, include_direct_drive_j6_rotor=False)
    Minv_list = np.linalg.inv(M_list)
    Mdiag_list = np.maximum(np.diagonal(M_list, axis1=1, axis2=2), 1e-6)
    TG_dense = np.column_stack([np.interp(t_grid, t_grid[idx_sub], TG_sub[:, j]) for j in range(6)])
    block_idx = np.clip(np.searchsorted(idx_sub, np.arange(N), side="right") - 1, 0, nk - 1).astype(np.int64)
    res: Dict[str, Any] = {k: np.ascontiguousarray(v) for k, v in (
        ("TG_dense", TG_dense), ("M_list", M_list), ("Minv_list", Minv_list), ("Mdiag_list", Mdiag_list), ("block_idx", block_idx)
    )}
    res["q_fingerprint"] = fp
    res["sample_dt"] = float(sample_dt)
    with _CACHE_LOCK:
        _DYN_PRECOMP_CACHE[ck] = res
    return res


def load_char_xy_mm(filename: str) -> np.ndarray:
    with _CACHE_LOCK:
        if filename in _CHAR_XY_CACHE:
            return _CHAR_XY_CACHE[filename]
    import openpyxl
    wb = openpyxl.load_workbook(CHAR_DIR / filename, data_only=True, read_only=True)
    pts = [r[:3] for r in wb.active.iter_rows(min_row=2, values_only=True) if r[0] is not None]
    wb.close()
    arr = np.asarray(pts, dtype=np.float64)
    with _CACHE_LOCK:
        _CHAR_XY_CACHE[filename] = arr
    return arr


def load_and_solve_ik_letter(filename: str, speed_scale: float = 1.0, dt: float = 0.002, use_cache: bool = True) -> Dict[str, Any]:
    key = (filename, round(float(speed_scale), 4), round(float(dt), 6))
    if use_cache:
        with _CACHE_LOCK:
            if key in _LETTER_IK_CACHE:
                return _LETTER_IK_CACHE[key]
    import openpyxl
    wb = openpyxl.load_workbook(CHAR_DIR / filename, data_only=True, read_only=True)
    arr = np.asarray([r for r in wb.active.iter_rows(min_row=2, values_only=True) if r[0] is not None], dtype=np.float64)
    wb.close()
    t_raw = arr[:, 6] - arr[0, 6]
    keep = [0]
    for i in range(1, len(t_raw)):
        if t_raw[i] > t_raw[keep[-1]] + 1e-5:
            keep.append(i)
    Ps_mm, rpys_rad, t_sc = arr[keep, :3], np.radians(arr[keep, 3:6]), t_raw[keep] / speed_scale
    res = dh_nghich.ik_lien_tuc(dh_nghich.rpy_sang_R_nhieu(rpys_rad), Ps_mm, np.radians(np.asarray(tsr.Q_HOME_DO, dtype=np.float64)))
    Q_wp = res[0] if isinstance(res, tuple) else res
    assert Q_wp is not None and len(Q_wp) == len(Ps_mm), f"Giải IK thất bại cho {filename}"
    ik_err = float(np.max(np.linalg.norm(dh_thuan.fk_tcp_batch(Q_wp) - Ps_mm, axis=1)))
    t_end = float(t_sc[-1]) + 0.35
    t_grid = np.arange(0.0, t_end + 0.5 * dt, dt); t_clip = np.minimum(t_grid, float(t_sc[-1]))
    Q_lin, Q_smooth = np.zeros((len(t_grid), 6)), np.zeros((len(t_grid), 6))
    win = max(3, int(round(0.028 / dt))); kern = np.ones(win) / float(win)
    for j in range(6):
        Q_lin[:, j] = np.interp(t_clip, t_sc, Q_wp[:, j])
        qp = PchipInterpolator(t_sc, Q_wp[:, j])(t_clip)
        for _ in range(2):
            qp = np.convolve(np.concatenate([np.full(win - 1, qp[0]), qp]), kern, mode="valid")
        Q_smooth[:, j] = qp
    P_ref = dh_thuan.fk_tcp_batch(Q_lin)
    out = {
        "filename": filename, "waypoints_count": int(len(Ps_mm)), "t_raw_s": round(float(t_raw[-1]), 3),
        "speed_scale": speed_scale, "t_write_s": round(float(t_sc[-1]), 3), "t_total_sim_s": round(t_end, 3),
        "ik_fk_max_err_mm": float(f"{ik_err:.3e}"),
        "v_tcp_peak_mm_s": round(float(np.max(np.linalg.norm(np.gradient(P_ref, dt, axis=0), axis=1))), 1),
        "t_grid": t_grid, "Q_lin": Q_lin, "Q_smooth": Q_smooth, "P_ref_dense_mm": P_ref, "Ps_wp_mm": Ps_mm,
    }
    if use_cache:
        with _CACHE_LOCK:
            _LETTER_IK_CACHE[key] = out
    return out


def solve_225_pose_ik_grid(params: Dict[str, Any], nx: int = 15, ny: int = 15, use_cache: bool = True) -> Dict[str, Any]:
    ck = (nx, ny)
    if use_cache:
        with _CACHE_LOCK:
            if ck in _GRID225_IK_CACHE:
                return _GRID225_IK_CACHE[ck]
    xg, yg = np.linspace(220.0, 480.0, nx), np.linspace(-220.0, 220.0, ny)
    Rw = dh_nghich.rpy_sang_R(math.radians(-170.0), math.radians(12.0), 0.0)
    q_seed = np.radians(np.array([0.0, 70.0, -12.0, 0.0, -75.0, 0.0]))
    qmin, qmax = np.array(params["dh_active"]["q_min_deg"]), np.array(params["dh_active"]["q_max_deg"])
    Qg = np.zeros((ny, nx, 6), dtype=np.float64)
    Rs = Rw[None, :, :]
    for iy, yv in enumerate(yg):
        qp = q_seed.copy()
        for ix, xv in enumerate(xg):
            Ps = np.array([[float(xv), float(yv), 0.0]])
            sol = dh_nghich.ik_lien_tuc(Rs, Ps, qp); Qs = sol[0] if isinstance(sol, tuple) else sol
            if Qs is None or len(Qs) == 0:
                sol = dh_nghich.ik_lien_tuc(Rs, Ps, q_seed); Qs = sol[0] if isinstance(sol, tuple) else sol
            assert Qs is not None and len(Qs) > 0, f"IK thất bại tại ({xv}, {yv})"
            qr = np.asarray(Qs[0], dtype=np.float64); qd = np.degrees(qr)
            assert np.all((qd >= qmin - 1e-6) & (qd <= qmax + 1e-6)), f"Vượt giới hạn tại ({xv},{yv})"
            qp = qr
            Qg[iy, ix] = qr
    # Tính vector hóa toàn bộ 225 ma trận M, g, J_tcp, p_tcp trong 1 lần (~2 ms thay vì ~130 ms)
    M_b, G_b, J_b, P_b = compute_dynamics_6dof_batch(Qg.reshape(-1, 6), params, return_jacobian_tcp=True)
    Mg = M_b.reshape(ny, nx, 6, 6)
    Gg = G_b.reshape(ny, nx, 6)
    Jg = J_b.reshape(ny, nx, 6, 6)
    Pg = P_b.reshape(ny, nx, 3)
    X_m, Y_m = np.meshgrid(xg, yg)
    P_tgt_mm = np.stack([X_m, Y_m, np.zeros_like(X_m)], axis=-1)
    Ie = np.linalg.norm(Pg * 1e3 - P_tgt_mm, axis=-1)
    assert float(np.max(Ie)) < 1e-6, f"IK-FK err max: {float(np.max(Ie))}"
    out = {"nx": nx, "ny": ny, "x_grid": xg, "y_grid": yg, "z_write_mm": 0.0,
           "Q_grid": Qg, "M_grid": Mg, "G_grid": Gg, "J_grid": Jg, "P_grid": Pg, "IK_ERR": Ie}
    if use_cache:
        with _CACHE_LOCK:
            _GRID225_IK_CACHE[ck] = out
    return out


def gen_trapezoidal_cmd(dist_rad: float, v_max: float, a_max: float, dt: float, t_total: float, return_vel: bool = False) -> Tuple[Any, ...]:
    t = np.arange(0.0, t_total + 0.5 * dt, dt)
    t_acc = v_max / a_max; ad = abs(dist_rad)
    if a_max * t_acc * t_acc >= ad:
        t_acc, t_cr, vp = math.sqrt(ad / a_max), 0.0, math.sqrt(ad * a_max)
    else:
        t_cr, vp = (ad - a_max * t_acc * t_acc) / v_max, v_max
    t_mv, sgn = 2.0 * t_acc + t_cr, (1.0 if dist_rad >= 0.0 else -1.0)
    m1, m2 = t <= t_acc, (t > t_acc) & (t <= t_acc + t_cr)
    m3 = (t > t_acc + t_cr) & (t <= t_mv); dt2 = t - (t_acc + t_cr)
    q = np.full_like(t, ad)
    q[m1] = 0.5 * a_max * t[m1] ** 2
    q[m2] = 0.5 * a_max * t_acc ** 2 + vp * (t[m2] - t_acc)
    q[m3] = 0.5 * a_max * t_acc ** 2 + vp * t_cr + vp * dt2[m3] - 0.5 * a_max * dt2[m3] ** 2
    if return_vel:
        qd = np.zeros_like(t); qd[m1] = a_max * t[m1]; qd[m2] = vp; qd[m3] = np.maximum(0.0, vp - a_max * dt2[m3])
        return t, sgn * q, sgn * qd
    return t, sgn * q, t_mv


def gen_scurve_7seg_cmd(dist_rad: float, v_max: float, a_max: float, j_max: float, dt: float, t_total: float) -> Tuple[np.ndarray, np.ndarray, float]:
    t, q_tr, t_mv = gen_trapezoidal_cmd(dist_rad, v_max, a_max, dt, t_total, return_vel=False)
    nw = max(2, int(round((a_max / j_max) / dt)))
    q_sc = np.convolve(np.concatenate([np.full(nw - 1, q_tr[0]), q_tr]), np.ones(nw) / float(nw), mode="valid")
    return t, q_sc, t_mv + (nw - 1) * dt


def build_iso9283_diamond_reversal_trajectory(dt: float = 0.001) -> Dict[str, Any]:
    Rw = dh_nghich.rpy_sang_R(math.radians(-170.0), math.radians(12.0), 0.0)
    corners = np.array([[450., 0., 0.], [375., 85., 0.], [300., 0., 0.], [375., -85., 0.], [450., 0., 0.]])
    t_seg, t_hold, n_segs = 1.60, 0.55, 4
    t_mv = n_segs * t_seg; t_grid = np.arange(0.0, t_mv + t_hold + 0.5 * dt, dt); N = len(t_grid)
    P_lin = np.broadcast_to(corners[-1], (N, 3)).copy(); P_sc = P_lin.copy()
    m = t_grid < t_mv; tm = t_grid[m]
    seg = np.minimum((tm / t_seg).astype(np.int64), n_segs - 1); u = (tm - seg * t_seg) / t_seg; a = 0.10
    s_lin = np.where(u < a, 0.5 * u * u / (a * (1.0 - a)), np.where(u <= 1.0 - a, (u - 0.5 * a) / (1.0 - a), 1.0 - 0.5 * (1.0 - u) ** 2 / (a * (1.0 - a))))
    s_sc = 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5
    p0, dp = corners[seg], corners[seg + 1] - corners[seg]
    P_lin[m], P_sc[m] = p0 + s_lin[:, None] * dp, p0 + s_sc[:, None] * dp
    idx = np.unique(np.concatenate([np.arange(0, N, max(1, int(round(0.010 / dt)))), [N - 1]]))
    q_seed = np.radians(np.array([0., 70., -12., 0., -75., 0.]))
    def _ik(P_d: np.ndarray) -> np.ndarray:
        res = dh_nghich.ik_lien_tuc(np.repeat(Rw[None], len(idx), axis=0), P_d[idx], q_seed)
        Qs = np.asarray(res[0] if isinstance(res, tuple) else res, dtype=np.float64)
        return np.column_stack([PchipInterpolator(t_grid[idx], Qs[:, j])(t_grid) for j in range(6)])
    Q_lin, Q_sc = _ik(P_lin), _ik(P_sc)
    P_ref_sc, P_ref_lin = dh_thuan.fk_tcp_batch(Q_sc), dh_thuan.fk_tcp_batch(Q_lin)
    return {
        "name": "ISO9283_Diamond_Reversal", "dt_s": dt, "t_grid": t_grid, "t_move_s": t_mv,
        "corner_times_s": [k * t_seg for k in range(1, n_segs + 1)], "corners_mm": corners,
        "Q_lin": Q_lin, "Q_scurve": Q_sc, "P_ref_lin_mm": P_ref_lin, "P_ref_sc_mm": P_ref_sc,
        "ik_interp_max_err_mm": round(float(np.max(np.linalg.norm(P_ref_sc - P_sc, axis=1))), 5),
    }


# ==============================================================================
# 5. KERNEL 6-DOF & 2-MODE COLLOCATED (LAZY NUMBA cache=False, 0 SKYHOOK, -1.0*tau_el)
# ==============================================================================
_JIT_CACHE: Optional[Tuple[Any, Any]] = None


def _sim_6dof_core_py(
    N_pts, dt, n_sub, dt_sub, use_pa7, use_lugre_bl_ekf,
    Q_step_motor, Q_motor_cmd, Qd_motor_cmd, Qdd_motor_cmd, TG_ref, M_list, Mdiag_list, block_idx,
    K_mech, K_eff, gears, bl_half_plant, kte2, kte4, tau_c, tau_s, v_s, b_v, sigma_0, sigma_1,
    J_arm, k_em_eff, b_rotor_eff, rip_scale, enc_res, m_kp_cap, m_kd_cap, kp_low, kd_low, ki_low,
    kd_lpf_alpha, tau_cap_eff, obs_alpha, obs_beta, ekf_alpha, ekf_beta, ekf_gamma,
    ekf_lambda_d, ekf_ev_blend, lugre_lpf_alpha_dt, lugre_veps_eff, lugre_kep, lugre_cap,
    zeta, q0, th0,
):
    q, qd, th, thd, z_lug = q0.copy(), np.zeros(6), th0.copy(), np.zeros(6), np.zeros(6)
    th_ep = np.round(th / enc_res) * enc_res
    th_ab, thd_ab, th_ek, thd_ek, acc_ek = th_ep.copy(), np.zeros(6), th_ep.copy(), np.zeros(6), np.zeros(6)
    ev_f, e_int, lg_fb_st = np.zeros(6), np.zeros(6), np.zeros(6)
    q_hist, qd_hist = np.zeros((N_pts, 6)), np.zeros((N_pts, 6))
    tau_el_hist, tau_f_hist = np.zeros((N_pts, 6)), np.zeros((N_pts, 6))
    Ds, t_ctrl, d_kte, t_rip = np.zeros(6), np.zeros(6), np.zeros(6), np.zeros(6)
    t_el, t_f, fz_old, cf_imp = np.zeros(6), np.zeros(6), np.zeros(6), np.zeros(6)
    ex_a, p1_a, a_gb, t_gb0 = np.zeros(6), np.zeros(6), np.zeros(6), np.zeros(6)
    Dm, Rm, a_eff, rhs_l = np.zeros(6), np.zeros(6), np.zeros(6), np.zeros(6)
    L_c, y_c, qd_n = np.zeros((6, 6)), np.zeros(6), np.zeros(6)
    Jc_m = J_arm + dt_sub * b_rotor_eff + (dt_sub * dt_sub) * k_em_eff

    for i in range(N_pts):
        for j in range(6):
            q_hist[i, j] = q[j]; qd_hist[i, j] = qd[j]
        if i == N_pts - 1:
            break
        bi = block_idx[i]
        for j in range(6):
            Ds[j] = 2.0 * zeta * math.sqrt(K_eff[j] * Mdiag_list[bi, j])
            th_e = round(th[j] / enc_res[j]) * enc_res[j]
            trc, tdr, ap = Q_motor_cmd[i, j], Qd_motor_cmd[i, j], Qdd_motor_cmd[i, j]
            ap = 25.0 if ap > 25.0 else (-25.0 if ap < -25.0 else ap)
            if use_lugre_bl_ekf:
                ab_p = th_ab[j] + thd_ab[j] * dt + 0.5 * ap * dt * dt
                inn = th_e - ab_p
                th_ab[j] = ab_p + obs_alpha[j] * inn
                thd_ab[j] = thd_ab[j] + ap * dt + (obs_beta[j] / dt) * inn
                ek_p = th_ek[j] + thd_ek[j] * dt + 0.5 * (acc_ek[j] + ap) * dt * dt
                iek = th_e - ek_p
                th_ek[j] = ek_p + ekf_alpha[j] * iek
                thd_ek[j] = thd_ek[j] + (acc_ek[j] + ap) * dt + (ekf_beta[j] / dt) * iek
                acc_ek[j] = ekf_lambda_d * acc_ek[j] + (ekf_gamma[j] / (dt * dt)) * iek
                v_est = (1.0 - ekf_ev_blend) * thd_ab[j] + ekf_ev_blend * thd_ek[j]
                p_est = th_ab[j]
            else:
                v_est, p_est = (th_e - th_ep[j]) / dt, th_e
            th_ep[j] = th_e
            if use_pa7:
                ep, ev = trc - p_est, tdr - v_est
                ev_f[j] += kd_lpf_alpha[j] * (ev - ev_f[j])
                en = e_int[j] + ep * dt
                e_int[j] = 0.015 if en > 0.015 else (-0.015 if en < -0.015 else en)
                # BC21-10 + M23B-01: M_list là M_link thuần 6/6 trục -> M_ctrl chuẩn STM32 = diag(M_link) + J_arm cả 6 trục (khớp FW v516!)
                md = Mdiag_list[bi, j] + J_arm[j]
                mkp = md if md < m_kp_cap[j] else m_kp_cap[j]
                mkd = md if md < m_kd_cap[j] else m_kd_cap[j]
                tc = (mkp * kp_low[j]) * ep + (mkd * kd_low[j]) * ev_f[j] + (mkp * ki_low[j]) * e_int[j]
                if use_lugre_bl_ekf:
                    # Đóng kín nhánh Soft-Stribeck LPF v509+ với đủ lugre_kep, lugre_veps_eff, lugre_lpf_alpha_dt
                    v_cmd = tdr + lugre_kep * ep
                    g_cmd = tau_c[j] + (tau_s[j] - tau_c[j]) * math.exp(-((v_cmd / v_s[j]) ** 2))
                    g_ref = tau_c[j] + (tau_s[j] - tau_c[j]) * math.exp(-((tdr / v_s[j]) ** 2))
                    td_diff = g_cmd * math.tanh(v_cmd / lugre_veps_eff[j]) - g_ref * math.tanh(tdr / lugre_veps_eff[j])
                    lf = lg_fb_st[j] + lugre_lpf_alpha_dt * (td_diff - lg_fb_st[j])
                    lc = lugre_cap[j]
                    lg_fb_st[j] = lc if lf > lc else (-lc if lf < -lc else lf)
                    tc += lg_fb_st[j]
                tl = tau_cap_eff[j]
                t_ctrl[j] = tl if tc > tl else (-tl if tc < -tl else tc)
            else:
                t_ctrl[j] = 0.0
            am = gears[j] * th[j]
            d_kte[j] = kte2[j] * math.sin(2.0 * am) + kte4[j] * math.sin(4.0 * am)
            t_rip[j] = rip_scale[j] * math.tanh(abs(tdr) / 0.008) * math.sin(200.0 * am)

        for _ in range(n_sub):
            for j in range(6):
                dr = (th[j] + d_kte[j]) - q[j]; ad = abs(dr); bl = bl_half_plant[j]
                if ad > bl:
                    deff = dr - (bl if dr >= 0.0 else -bl); ka, ca = K_mech[j], Ds[j]
                else:
                    deff, ka, ca = 0.0, 0.0, 0.08 * Ds[j]
                t_gb0[j] = ka * deff
                ag = dt_sub * ca + (dt_sub * dt_sub) * ka; a_gb[j] = ag
                dm = Jc_m[j] + ag; Dm[j] = dm; a_eff[j] = (ag * Jc_m[j]) / dm
                Rm[j] = J_arm[j] * thd[j] + dt_sub * (
                    k_em_eff[j] * (Q_step_motor[i, j] - th[j]) + b_rotor_eff[j] * Qd_motor_cmd[i, j]
                    + t_ctrl[j] + t_rip[j] - t_gb0[j]
                )
                vj = qd[j]; ev_s = math.exp(-((vj / v_s[j]) ** 2))
                gv = tau_c[j] + (tau_s[j] - tau_c[j]) * ev_s
                s0j, s1e = sigma_0[j], sigma_1[j] * ev_s
                lam = s0j * abs(vj) / (gv if gv > 1e-12 else 1e-12); x = lam * dt_sub
                ex = math.exp(-x); p1 = (-math.expm1(-x) / x) if x > 1e-7 else (1.0 - 0.5 * x + x * x / 6.0)
                ex_a[j], p1_a[j] = ex, p1
                fz_old[j] = (s0j * ex - s1e * lam * p1) * z_lug[j]
                cf_imp[j] = dt_sub * s0j * p1 + s1e * p1 + b_v[j]
            for j in range(6):
                mq = 0.0
                for k in range(6):
                    mq += M_list[bi, j, k] * qd[k]
                rhs_l[j] = mq + dt_sub * (t_gb0[j] - TG_ref[i, j] - fz_old[j]) + (a_gb[j] / Dm[j]) * Rm[j]
            for j in range(6):
                for k in range(j + 1):
                    sv = M_list[bi, j, k] + ((dt_sub * cf_imp[j] + a_eff[j]) if j == k else 0.0)
                    for mi in range(k):
                        sv -= L_c[j, mi] * L_c[k, mi]
                    L_c[j, k] = math.sqrt(sv if sv > 1e-15 else 1e-15) if j == k else (sv / L_c[k, k])
            for j in range(6):
                sv = rhs_l[j]
                for k in range(j):
                    sv -= L_c[j, k] * y_c[k]
                y_c[j] = sv / L_c[j, j]
            for j in range(5, -1, -1):
                sv = y_c[j]
                for k in range(j + 1, 6):
                    sv -= L_c[k, j] * qd_n[k]
                qd_n[j] = sv / L_c[j, j]
            for j in range(6):
                qdn = qd_n[j]; thdn = (Rm[j] + a_gb[j] * qdn) / Dm[j]
                t_el[j] = t_gb0[j] + (a_gb[j] / dt_sub) * (thdn - qdn); t_f[j] = fz_old[j] + cf_imp[j] * qdn
                qd[j] = qdn; q[j] += qdn * dt_sub; thd[j] = thdn; th[j] += thdn * dt_sub
                zm = tau_s[j] / sigma_0[j]; zn = ex_a[j] * z_lug[j] + p1_a[j] * dt_sub * qdn
                z_lug[j] = zm if zn > zm else (-zm if zn < -zm else zn)
        for j in range(6):
            tau_el_hist[i, j] = t_el[j]; tau_f_hist[i, j] = t_f[j]
    return q_hist, qd_hist, tau_el_hist, tau_f_hist


def _sim_2mode_mc_chunk_py(
    n_t, dt, idx_done, cmd_rad, cmd_d, cmd_dd, ud_mid,
    d_kte1_arr, d_kte2_arr, d_kte1_mid, d_kte2_mid,
    step_u1, step_u2, step_v1, step_v2,
    s_m, s_K, s_z, s_f, s_bl, s_enc, enc_phase,
    M1_n, M2_n, J1, J2, K1m_n, K2m_n, K1_em, K2_em, B1_f, B2_f,
    bl1_n, bl2_n, fc1_n, fs1_n, vs1, fc2_n, fs2_n, vs2,
    Kp1, Kd1, Ki1, Kp2, Kd2, Ki2, tcap1, tcap2, enc1, enc2, z_nom,
    kd_lpf1, kd_lpf2, R_arm_mm, target_mm, enable_lqr, scale_kem, record_trace,
):
    N_mc = len(s_m)
    res_osc, res_pk, st_err_a, ov_a, st_ms_a = np.empty(N_mc), np.empty(N_mc), np.empty(N_mc), np.empty(N_mc), np.empty(N_mc)
    trace = np.empty(n_t if record_trace else 1)
    ie1, ie2 = 1.0 / enc1, 1.0 / enc2
    iK1e, iK2e = 1.0 / K1m_n + 1.0 / K1_em, 1.0 / K2m_n + 1.0 / K2_em
    # Giữ đồng nhất đối tượng phần cứng động cơ/driver (K_em, B_foc) giữa PA1..PA6 và PA7 (không thiên vị -3.78%)
    b1r, b2r = B1_f, B2_f
    n_post = n_t - idx_done; pbuf = np.empty(n_post)

    for m in range(N_mc):
        M1, M2 = M1_n * s_m[m], M2_n * s_m[m]; iM1, iM2 = 1.0 / M1, 1.0 / M2
        K1m, K2m = K1m_n * s_K[m], K2m_n * s_K[m]
        k1e = (K1_em * s_K[m]) if scale_kem else K1_em
        k2e = (K2_em * s_K[m]) if scale_kem else K2_em
        rd1 = 1.0 + dt * (b1r / J1) + dt * dt * (k1e / J1)
        rd2 = 1.0 + dt * (b2r / J2) + dt * dt * (k2e / J2)
        D1 = 2.0 * (z_nom * s_z[m]) * math.sqrt(M1 / (1.0 / K1m + 1.0 / k1e))
        D2 = 2.0 * (z_nom * s_z[m]) * math.sqrt(M2 / (1.0 / K2m + 1.0 / k2e))
        bl1, bl2 = bl1_n * s_bl[m], bl2_n * s_bl[m]
        fc1, fs1, fc2, fs2 = fc1_n * s_f[m], fs1_n * s_f[m], fc2_n * s_f[m], fs2_n * s_f[m]
        se, ep = s_enc[m], enc_phase[m]
        q1 = th1 = q2 = th2 = cmd_rad[0]
        q1d = th1d = q2d = th2d = e1i = e2i = ev1 = ev2 = 0.0
        last_out, max_tcp = idx_done, -1.0e9

        for i in range(n_t):
            tcp = (0.78 * q1 + 0.22 * q2) * R_arm_mm
            if record_trace and m == 0:
                trace[i] = tcp
            if tcp > max_tcp:
                max_tcp = tcp
            err = tcp - target_mm
            if i >= idx_done:
                pbuf[i - idx_done] = err
            if abs(err) > 0.05:
                last_out = i
            if i == n_t - 1:
                break
            u, ud, udd, udm = cmd_rad[i], cmd_d[i], cmd_dd[i], ud_mid[i]
            if enable_lqr:
                th1m = (round(th1 * ie1 + ep) - ep + step_u1[i] * se) * enc1
                th2m = (round(th2 * ie2 + ep) - ep + step_u2[i] * se) * enc2
                vn1, vn2 = step_v1[i] * se * (enc1 / 0.004), step_v2[i] * se * (enc2 / 0.004)
                tf1f = 0.85 * (fc1_n + (fs1_n - fc1_n) * math.exp(-((ud / vs1) ** 2))) * math.tanh(ud / 0.018)
                tf2f = 0.85 * (fc2_n + (fs2_n - fc2_n) * math.exp(-((ud / vs2) ** 2))) * math.tanh(ud / 0.014)
                u1c = u + iK1e * (0.85 * M1_n * udd + tf1f) + 0.92 * bl1_n * math.tanh((M1_n * udd + tf1f) / 0.35)
                u2c = u + iK2e * (0.85 * M2_n * udd + tf2f) + 0.92 * bl2_n * math.tanh((M2_n * udd + tf2f) / 1.50)
                ev1 += kd_lpf1 * ((ud - (th1d + vn1)) - ev1); ev2 += kd_lpf2 * ((ud - (th2d + vn2)) - ev2)
                tc1 = Kp1 * (u1c - th1m) + Kd1 * ev1 + Ki1 * e1i
                tc1 = tcap1 if tc1 > tcap1 else (-tcap1 if tc1 < -tcap1 else tc1)
                tc2 = Kp2 * (u2c - th2m) + Kd2 * ev2 + Ki2 * e2i
                tc2 = tcap2 if tc2 > tcap2 else (-tcap2 if tc2 < -tcap2 else tc2)
                e1i += (u1c - th1m) * dt; e1i = 0.015 if e1i > 0.015 else (-0.015 if e1i < -0.015 else e1i)
                e2i += (u2c - th2m) * dt; e2i = 0.015 if e2i > 0.015 else (-0.015 if e2i < -0.015 else e2i)
            else:
                u1c = u2c = u; tc1 = tc2 = 0.0

            # Mode 1 & Mode 2: RK2 midpoint trên tải (0 skyhook, cản vùng chết 0.05*D) + rotor (-1.0*tau_el)
            d1 = (th1 + d_kte1_arr[i]) - q1
            if abs(d1) <= bl1:
                te1_1 = 0.05 * D1 * (th1d - q1d)
            else:
                te1_1 = K1m * (d1 - (bl1 if d1 >= 0.0 else -bl1)) + D1 * (th1d - q1d)
            tf1_1 = (fc1 + (fs1 - fc1) * math.exp(-((q1d / vs1) ** 2))) * math.tanh(q1d / 0.004)
            q1m, q1dm = q1 + 0.5 * dt * q1d, q1d + 0.5 * dt * (te1_1 - tf1_1) * iM1
            d1m = (th1 + 0.5 * dt * th1d + d_kte1_mid[i]) - q1m
            if abs(d1m) <= bl1:
                te1_2 = 0.05 * D1 * (th1d - q1dm)
            else:
                te1_2 = K1m * (d1m - (bl1 if d1m >= 0.0 else -bl1)) + D1 * (th1d - q1dm)
            tf1_2 = (fc1 + (fs1 - fc1) * math.exp(-((q1dm / vs1) ** 2))) * math.tanh(q1dm / 0.004)
            q1 += dt * q1dm; q1d += dt * (te1_2 - tf1_2) * iM1
            th1d = (th1d + dt * ((k1e * (u1c - th1) + b1r * udm + tc1 - te1_2) / J1)) / rd1; th1 += dt * th1d

            d2 = (th2 + d_kte2_arr[i]) - q2
            if abs(d2) <= bl2:
                te2_1 = 0.05 * D2 * (th2d - q2d)
            else:
                te2_1 = K2m * (d2 - (bl2 if d2 >= 0.0 else -bl2)) + D2 * (th2d - q2d)
            tf2_1 = (fc2 + (fs2 - fc2) * math.exp(-((q2d / vs2) ** 2))) * math.tanh(q2d / 0.004)
            q2m, q2dm = q2 + 0.5 * dt * q2d, q2d + 0.5 * dt * (te2_1 - tf2_1) * iM2
            d2m = (th2 + 0.5 * dt * th2d + d_kte2_mid[i]) - q2m
            if abs(d2m) <= bl2:
                te2_2 = 0.05 * D2 * (th2d - q2dm)
            else:
                te2_2 = K2m * (d2m - (bl2 if d2m >= 0.0 else -bl2)) + D2 * (th2d - q2dm)
            tf2_2 = (fc2 + (fs2 - fc2) * math.exp(-((q2dm / vs2) ** 2))) * math.tanh(q2dm / 0.004)
            q2 += dt * q2dm; q2d += dt * (te2_2 - tf2_2) * iM2
            th2d = (th2d + dt * ((k2e * (u2c - th2) + b2r * udm + tc2 - te2_2) / J2)) / rd2; th2 += dt * th2d

        tn = 200 if n_post >= 200 else n_post
        ss = 0.0
        for k in range(n_post - tn, n_post):
            ss += pbuf[k]
        se_v = ss / float(tn); pk_ac = pk_tot = 0.0
        for k in range(n_post):
            v = pbuf[k]; av = abs(v); ac = abs(v - se_v)
            if av > pk_tot: pk_tot = av
            if ac > pk_ac: pk_ac = ac
        res_osc[m], res_pk[m], st_err_a[m] = pk_ac, pk_tot, abs(se_v)
        ov = max_tcp - target_mm; ov_a[m] = (ov if ov > 0.0 else 0.0) / abs(target_mm) * 100.0
        st_ms_a[m] = float(last_out) * dt * 1000.0
    return res_osc, res_pk, st_err_a, ov_a, st_ms_a, trace


_JIT_6DOF_CACHE: Optional[Any] = None
_JIT_2MODE_CACHE: Optional[Any] = None
_JIT_6DOF_WARMED: bool = False
_JIT_2MODE_WARMED: bool = False


def _get_jit_6dof(use_numba: bool = True) -> Any:
    global _JIT_6DOF_CACHE
    if not use_numba:
        return _sim_6dof_core_py
    if _JIT_6DOF_CACHE is None:
        with _JIT_LOCK:
            if _JIT_6DOF_CACHE is None:
                try:
                    import numba as nb
                    _JIT_6DOF_CACHE = nb.njit(cache=False, fastmath=False, nogil=True)(_sim_6dof_core_py)
                except Exception:
                    _JIT_6DOF_CACHE = _sim_6dof_core_py
    return _JIT_6DOF_CACHE


def _get_jit_2mode(use_numba: bool = True) -> Any:
    global _JIT_2MODE_CACHE
    if not use_numba:
        return _sim_2mode_mc_chunk_py
    if _JIT_2MODE_CACHE is None:
        with _JIT_LOCK:
            if _JIT_2MODE_CACHE is None:
                try:
                    import numba as nb
                    _JIT_2MODE_CACHE = nb.njit(cache=False, fastmath=False, nogil=True)(_sim_2mode_mc_chunk_py)
                except Exception:
                    _JIT_2MODE_CACHE = _sim_2mode_mc_chunk_py
    return _JIT_2MODE_CACHE


def _get_jit_kernels(use_numba: bool = True) -> Tuple[Any, Any]:
    return _get_jit_6dof(use_numba), _get_jit_2mode(use_numba)


def simulate_6dof_2mass_collocated(
    t_grid: np.ndarray, Q_cmd: np.ndarray, params: Dict[str, Any], stm_cfg: Optional[Dict[str, Any]],
    ssot: FirmwareSSOT, config_mode: str, dyn_cache: Optional[Dict[str, Any]] = None,
    backlash_override_arcmin: Optional[np.ndarray] = None, backend: str = "auto",
) -> Dict[str, Any]:
    dt, N_pts, joints = float(t_grid[1] - t_grid[0]), len(t_grid), params["joints"]
    K_mech = np.array([float(j["k_mech_series_nm_rad"]) for j in joints])
    K_eff = np.array([float(j["k_eff_total_nm_rad"]) for j in joints]); K_inv = 1.0 / K_eff
    gears = np.array([float(j["gear_ratio"]) for j in joints])
    # S01: Tách rạch ròi backlash đối tượng (chịu mài mòn P2 12') khỏi backlash danh định bộ điều khiển (0 Oracle!)
    bl_arc_nom = np.array(
        [max(float(j["backlash_arcmin"]), 0.5 * float(j["lost_motion_arcmin"])) for j in joints],
        dtype=np.float64,
    )
    bl_arc_plant = np.asarray(backlash_override_arcmin, dtype=np.float64) if backlash_override_arcmin is not None else bl_arc_nom
    bl_half_plant = np.ascontiguousarray(0.5 * bl_arc_plant * (math.pi / (180.0 * 60.0)), dtype=np.float64)
    bl_half_ctrl = np.ascontiguousarray(0.5 * bl_arc_nom * (math.pi / (180.0 * 60.0)), dtype=np.float64)
    kte2 = np.array([float(j["kte_2x_arcsec"]) for j in joints]) * math.pi / (180.0 * 3600.0)
    kte4 = np.array([float(j["kte_4x_arcsec"]) for j in joints]) * math.pi / (180.0 * 3600.0)
    tau_rated = np.array([float(j["gearbox_tn_rated_nm"]) for j in joints])
    zeta = float(joints[0]["zeta_structural_nominal"])
    if stm_cfg and "modal_params" in stm_cfg:
        fn1, fn2, fn3 = float(stm_cfg["modal_params"]["fn1_hz"]), float(stm_cfg["modal_params"]["fn2_hz"]), float(stm_cfg["modal_params"]["fn3_hz"])
    else:
        fn1, fn2, fn3 = ssot.fn1_default_hz, ssot.fn2_default_hz, ssot.fn3_default_hz

    use_sn = config_mode in ("open_shaped", "pa7_v504", "pa7_grav_comp", "hybrid_v505", "pa7_full")
    use_pa7 = config_mode in ("pa7_v504", "pa7_grav_comp", "hybrid_v505", "pa7_full")
    use_grav = config_mode in ("pa7_grav_comp", "hybrid_v505", "pa7_full")
    use_hyb = config_mode in ("hybrid_v505", "pa7_full")

    Q_shaped = Q_cmd.copy(); gd_s = 0.0
    if use_sn:
        A_ei, t_ei = design_ei_shaper(fn1, zeta, v_tol=0.05)
        nbk = build_k123_notch_bank(fn1, fn2, fn3, ssot.j3_local_hz, fs_hz=1.0 / dt, q_default=ssot.notch_q_default, q_m3=ssot.notch_q_m3)
        for j in range(6):
            s = apply_shaper_discrete(Q_cmd[:, j], dt, A_ei, t_ei)
            if j == 0: s = apply_biquad_df2t(s, nbk["K1_notch_mode1"])
            elif j == 1: s = apply_biquad_df2t(s, nbk["K2_notch_mode2"])
            elif j == 2:
                for kn in ("K3_notch_j3_local_16p60hz", "K3_notch_mode3", "K3_notch_mode2"):
                    s = apply_biquad_df2t(s, nbk[kn])
            Q_shaped[:, j] = s
        gd_s = float(np.sum(A_ei * t_ei))

    Qd_sh = np.gradient(Q_shaped, dt, axis=0); Qdd_sh = np.gradient(Qd_sh, dt, axis=0)
    # S06: Tự động đồng bộ TG_ref/M(q) theo đúng Q_shaped (khử hoàn toàn trễ pha 40.8 ms do EI 5%)
    fp_sh = _trajectory_q_fingerprint(Q_shaped)
    if dyn_cache is None or dyn_cache.get("q_fingerprint") != fp_sh:
        s_dt = float(dyn_cache["sample_dt"]) if (isinstance(dyn_cache, dict) and "sample_dt" in dyn_cache) else (0.100 if dt >= 0.0015 else 0.050)
        dyn_cache = precompute_trajectory_dynamics(t_grid, Q_shaped, params, sample_dt=s_dt)
    TG_ref, M_list, Mdiag_list, b_idx = dyn_cache["TG_dense"], dyn_cache["M_list"], dyn_cache["Mdiag_list"], dyn_cache["block_idx"]

    # S06: Quy đổi chính xác toàn bộ bộ lọc rời rạc 1 kHz sang chu kỳ thực `dt` (500 Hz / 1 kHz / 2 kHz)
    kd_lpf_dt = np.ascontiguousarray(scale_lpf_alpha_for_dt(ssot.kd_lpf_alpha, dt), dtype=np.float64)
    lg_lpf_dt = float(scale_lpf_alpha_for_dt(ssot.lugre_lpf_alpha, dt))
    obs_a_dt, obs_b_dt = scale_ab_observer_for_dt(ssot.obs_alpha_low, ssot.obs_beta_low, dt)
    ekf_a_dt, ekf_b_dt, ekf_g_dt, ekf_lam_dt = scale_ekf3_for_dt(
        ssot.ekf_alpha, ssot.ekf_beta, ssot.ekf_gamma_base * ssot.ekf_gamma_scale, ssot.ekf_lambda_d, dt
    )
    veps_scales = np.full(6, float(ssot.lugre_veps_scale), dtype=np.float64)
    veps_scales[0] = float(ssot.j1_lugre_veps_scale) if ssot.j1_3flop_enable else float(ssot.lugre_veps_scale)
    lugre_veps_eff = np.ascontiguousarray(ssot.lugre_veps_base * veps_scales, dtype=np.float64)

    Q_mot = Q_shaped.copy(); clip_g = math.radians(ssot.compliance_limit_deg)
    if use_grav:
        Q_mot = Q_mot + np.clip(ssot.compliance_alpha * K_inv[None, :] * TG_ref, -clip_g, clip_g)
    if use_hyb:
        M_qdd = np.einsum("nij,nj->ni", M_list[b_idx], Qdd_sh)
        dq_in = np.clip(K_inv[None, :] * (0.85 * M_qdd), -0.5 * clip_g, 0.5 * clip_g)
        # S01: Đồng bộ Soft-Stribeck LPF 1:1 firmware v509+ (dùng đủ lugre_lpf_alpha, lugre_veps_scale, lugre_kep)
        cap_ff = np.minimum(0.30 * tau_rated, ssot.lugre_cap)
        g_sh = ssot.lugre_tau_c[None, :] + (ssot.lugre_tau_s - ssot.lugre_tau_c)[None, :] * np.exp(-((Qd_sh / ssot.lugre_vs[None, :]) ** 2))
        td_coul = g_sh * np.tanh(Qd_sh / lugre_veps_eff[None, :])
        b_lg, a_lg = np.array([lg_lpf_dt], dtype=np.float64), np.array([1.0, -(1.0 - lg_lpf_dt)], dtype=np.float64)
        td_filt = np.column_stack([
            lfilter(b_lg, a_lg, td_coul[:, j], zi=np.array([(1.0 - lg_lpf_dt) * td_coul[0, j]]))[0]
            for j in range(6)
        ])
        tf_hat = np.clip(td_filt + ssot.lugre_bv[None, :] * Qd_sh, -cap_ff[None, :], cap_ff[None, :])
        t_th = np.array([0.35, 1.50, 1.10, 0.30, 0.22, 0.03])
        # Dùng bl_half_ctrl (danh định SSOT) — TUYỆT ĐỐI KHÔNG đọc trộm bl_half_plant!
        dq_bl = 0.97 * bl_half_ctrl[None, :] * np.tanh((TG_ref + tf_hat + M_qdd) / t_th[None, :]) + K_inv[None, :] * tf_hat + dq_in
        a_lp = dt / (dt + 1.0 / (2.0 * math.pi * 45.0))
        b_lp, a_arr = np.array([a_lp]), np.array([1.0, -(1.0 - a_lp)])
        Q_mot = Q_mot + np.column_stack([lfilter(b_lp, a_arr, dq_bl[:, j], zi=np.array([(1.0 - a_lp) * dq_bl[0, j]]))[0] for j in range(6)])

    ppr = 400.0 if config_mode == "baseline" else 4000.0
    sr = (2.0 * math.pi) / (gears * ppr)
    Q_step = np.ascontiguousarray(np.round(Q_mot / sr[None, :]) * sr[None, :])
    Q_mot = np.ascontiguousarray(Q_mot)
    Qd_mot = np.ascontiguousarray(np.gradient(Q_mot, dt, axis=0))
    Qdd_mot = np.ascontiguousarray(np.gradient(Qd_mot, dt, axis=0))
    J_arm = np.array([float(j["armature_reflected_kgm2"]) for j in joints])
    K_em = np.array([float(j["k_em_output_nm_rad"]) for j in joints])
    B_foc = 2.0 * 0.58 * np.sqrt((K_em + K_mech) * J_arm)
    # C23 S04: Chỉ giảm K_em/B_foc cho nhánh baseline (400 PPR bước vòng hở); open_shaped chạy cùng HBS57 FOC 4000 PPR
    has_foc = config_mode != "baseline"
    b_rot = np.ascontiguousarray(B_foc if has_foc else 0.55 * B_foc)
    k_em_e = np.ascontiguousarray(K_em if has_foc else 0.65 * K_em)
    tg0 = TG_ref[0]; th0 = np.ascontiguousarray(Q_step[0] - tg0 / k_em_e)
    q0 = np.ascontiguousarray(th0 - tg0 / K_mech - bl_half_plant * np.sign(np.where(np.abs(tg0) > 1e-3, tg0, 0.0)))
    enc_res = np.ascontiguousarray((2.0 * math.pi) / (gears * 4000.0))
    rip = np.ascontiguousarray(np.array([0.85, 1.55, 1.30, 0.28, 0.20, 0.015]) * (400.0 / ppr))
    n_sub = max(2, int(round(dt / 0.0005))); dt_sub = dt / float(n_sub)
    global _JIT_6DOF_WARMED
    core6 = _get_jit_6dof(backend != "numpy")
    args6 = (
        N_pts, dt, n_sub, dt_sub, bool(use_pa7), bool(use_hyb),
        Q_step, Q_mot, Qd_mot, Qdd_mot, TG_ref, M_list, Mdiag_list, b_idx,
        K_mech, K_eff, gears, bl_half_plant, kte2, kte4,
        ssot.lugre_tau_c, ssot.lugre_tau_s, ssot.lugre_vs, ssot.lugre_bv, LUGRE_SIGMA0_SSOT, LUGRE_SIGMA1_SSOT,
        J_arm, k_em_e, b_rot, rip, enc_res, ssot.m_kp_cap, ssot.m_kd_cap, ssot.kp_low, ssot.kd_low, ssot.ki_low,
        kd_lpf_dt, ssot.tau_cap_eff_nm, obs_a_dt, obs_b_dt,
        ekf_a_dt, ekf_b_dt, ekf_g_dt,
        float(ekf_lam_dt), float(ssot.ekf_ev_blend), float(lg_lpf_dt), lugre_veps_eff, float(ssot.lugre_kep),
        np.ascontiguousarray(ssot.lugre_cap, dtype=np.float64), float(zeta), q0, th0,
    )
    if (core6 is not _sim_6dof_core_py) and (not _JIT_6DOF_WARMED):
        with _JIT_LOCK:
            if not _JIT_6DOF_WARMED:
                # Warmup 2 bước để Numba biên dịch 1 lần an toàn đa luồng rồi chạy song song không khóa!
                core6(2, *args6[1:])
                _JIT_6DOF_WARMED = True
    qh, qdh, teh, tfh = core6(*args6)
    P_act, P_sh = dh_thuan.fk_tcp_batch(qh), dh_thuan.fk_tcp_batch(Q_shaped)
    return {
        "config_mode": config_mode, "group_delay_ms": round(gd_s * 1e3, 2),
        "q_hist": qh, "qd_hist": qdh, "Q_ref_in": Q_shaped, "P_act_mm": P_act,
        "P_shaped_mm": P_sh, "P_cmd_in_mm": P_sh, "vib_norm_mm": np.linalg.norm(P_act - P_sh, axis=1),
        "dq_elast_mrad": (qh - Q_shaped) * 1000.0, "tau_el_hist": teh, "tau_f_hist": tfh,
    }


def _prep_2mode_args(t: np.ndarray, cmd_rad: np.ndarray, params: Dict[str, Any], ssot: FirmwareSSOT,
                     fn1: float, fn2: float, zeta_nom: float, enable_lqr: bool, noise_seed: int,
                     scale_kem: bool = False):
    dt, n_t, R_mm = float(t[1] - t[0]), len(t), 409.0
    j1, j2 = params["joints"][0], params["joints"][1]
    M1, M2 = float(j1["M_diag_writing_kgm2"]), float(j2["M_diag_writing_kgm2"])
    J1, J2 = float(j1["armature_reflected_kgm2"]), float(j2["armature_reflected_kgm2"])
    K1_em, K2_em = float(j1["k_em_output_nm_rad"]), float(j2["k_em_output_nm_rad"])
    K1m = 1.0 / max(1.0 / (M1 * (2.0 * math.pi * fn1) ** 2) - 1.0 / K1_em, 1e-9)
    K2m = 1.0 / max(1.0 / (M2 * (2.0 * math.pi * fn2) ** 2) - 1.0 / K2_em, 1e-9)
    B1_f, B2_f = 2.0 * 0.55 * math.sqrt((K1_em + K1m) * J1), 2.0 * 0.55 * math.sqrt((K2_em + K2m) * J2)
    bl1, bl2 = 0.5 * float(j1["backlash_rad"]), 0.5 * float(j2["backlash_rad"])
    # S08: Đồng bộ thống nhất ma sát Stribeck/LuGre (tau_c, tau_s, v_s) theo SSOT firmware v509+
    fc1, fs1, vs1 = float(ssot.lugre_tau_c[0]), float(ssot.lugre_tau_s[0]), float(ssot.lugre_vs[0])
    fc2, fs2, vs2 = float(ssot.lugre_tau_c[1]), float(ssot.lugre_tau_s[1]), float(ssot.lugre_vs[1])
    M_ctrl_wr = compute_stm32_ctrl_inertia_diag(
        np.array([float(j["M_diag_writing_kgm2"]) for j in params["joints"]], dtype=np.float64),
        params,
        j6_already_includes_rotor=True,
    )
    Kp_v, Kd_v, Ki_v = compute_stm32_v509_gains(M_ctrl_wr, ssot, "low")
    kd_lpf1 = float(scale_lpf_alpha_for_dt(float(ssot.kd_lpf_alpha[0]), dt))
    kd_lpf2 = float(scale_lpf_alpha_for_dt(float(ssot.kd_lpf_alpha[1]), dt))
    N1, N2 = float(j1["gear_ratio"]), float(j2["gear_ratio"])
    e1, e2 = (2.0 * math.pi) / (N1 * 4000.0), (2.0 * math.pi) / (N2 * 4000.0)
    k1_2x, k2_2x = float(j1["kte_2x_arcsec"]) * math.pi / 648000.0, float(j2["kte_2x_arcsec"]) * math.pi / 648000.0
    cc = np.ascontiguousarray(cmd_rad, dtype=np.float64)
    cd = np.ascontiguousarray(np.gradient(cc, dt)); cdd = np.ascontiguousarray(np.gradient(cd, dt))
    um = np.ascontiguousarray(0.5 * (cc[:-1] + cc[1:])); udm = np.ascontiguousarray(0.5 * (cd[:-1] + cd[1:]))
    dk1, dk2 = np.ascontiguousarray(k1_2x * np.sin(2.0 * N1 * cc)), np.ascontiguousarray(k2_2x * np.sin(2.0 * N2 * cc))
    dk1m, dk2m = np.ascontiguousarray(k1_2x * np.sin(2.0 * N1 * um)), np.ascontiguousarray(k2_2x * np.sin(2.0 * N2 * um))
    qf = float(cc[-1]); dm = np.abs(cc - qf) <= 5e-5 * abs(qf)
    idx_done = int(np.argmax(dm)) if np.any(dm) else (n_t - 1)
    rng = np.random.default_rng(noise_seed)
    su1, su2 = np.ascontiguousarray(rng.uniform(-0.5, 0.5, n_t)), np.ascontiguousarray(rng.uniform(-0.5, 0.5, n_t))
    sv1, sv2 = np.ascontiguousarray(rng.normal(0.0, 0.35, n_t)), np.ascontiguousarray(rng.normal(0.0, 0.35, n_t))
    head = (n_t, dt, idx_done, cc, cd, cdd, udm, dk1, dk2, dk1m, dk2m, su1, su2, sv1, sv2)
    tail = (M1, M2, J1, J2, K1m, K2m, K1_em, K2_em, B1_f, B2_f, bl1, bl2, fc1, fs1, vs1, fc2, fs2, vs2,
            float(Kp_v[0]), float(Kd_v[0]), float(Ki_v[0]), float(Kp_v[1]), float(Kd_v[1]), float(Ki_v[1]),
            float(ssot.tau_cap_eff_nm[0]), float(ssot.tau_cap_eff_nm[1]), e1, e2, float(zeta_nom),
            kd_lpf1, kd_lpf2, R_mm, qf * R_mm, bool(enable_lqr), bool(scale_kem))
    return head, tail


def simulate_2mode_mc_collocated(
    t: np.ndarray, cmd_rad: np.ndarray, params: Dict[str, Any], ssot: FirmwareSSOT,
    fn1: float, fn2: float, zeta_nom: float, s_m: np.ndarray, s_K: np.ndarray, s_z: np.ndarray,
    s_f: np.ndarray, s_bl: np.ndarray, s_enc: np.ndarray, enc_phase: np.ndarray,
    enable_lqr: bool, noise_seed: int = 20260707, max_workers: Optional[int] = None, backend: str = "auto",
) -> Dict[str, np.ndarray]:
    head, tail = _prep_2mode_args(t, cmd_rad, params, ssot, fn1, fn2, zeta_nom, enable_lqr, noise_seed, scale_kem=False)
    vecs = [np.ascontiguousarray(v, dtype=np.float64) for v in (s_m, s_K, s_z, s_f, s_bl, s_enc, enc_phase)]
    kern = _get_jit_2mode(backend != "numpy")
    mw = min(8, os.cpu_count() or 8) if max_workers is None else int(max_workers)
    N_mc = len(vecs[0]); nw = min(mw, max(1, N_mc // 128)) if (kern is not _sim_2mode_mc_chunk_py) else 1
    if nw <= 1:
        r0, r1, r2, r3, r4, _ = kern(*head, *vecs, *tail, False)
    else:
        global _JIT_2MODE_WARMED
        if not _JIT_2MODE_WARMED:
            with _JIT_LOCK:
                if not _JIT_2MODE_WARMED:
                    kern(*head, *[v[:1] for v in vecs], *tail, False)
                    _JIT_2MODE_WARMED = True
        splits = np.array_split(np.arange(N_mc), nw)
        with ThreadPoolExecutor(max_workers=nw) as pool:
            parts = [f.result() for f in [pool.submit(kern, *head, *[np.ascontiguousarray(v[sl]) for v in vecs], *tail, False) for sl in splits]]
        r0, r1, r2, r3, r4 = (np.concatenate([p[i] for p in parts]) for i in range(5))
    return {"res_osc_mm": r0, "res_peak_mm": r1, "steady_err_mm": r2, "overshoot_pct": r3, "settling_ms": r4}


def simulate_2mode_single_collocated(
    t: np.ndarray, cmd_rad: np.ndarray, fn1_nom: float, fn2_nom: float, zeta: float, freq_scale: float,
    params: Dict[str, Any], ssot: FirmwareSSOT, enable_lqr_encoder: bool = False,
) -> Dict[str, Any]:
    """Chạy 1 quỹ đạo 2-mode collocated dùng chung 100% kernel `_sim_2mode_mc_chunk_py` (0 lặp mã!)."""
    # S06: scale_kem=True để dịch chính xác ±20.00% trên cả K_m và K_em đồng nhất cho mọi PA1..PA7
    head, tail = _prep_2mode_args(t, cmd_rad, params, ssot, fn1_nom, fn2_nom, zeta, enable_lqr_encoder, noise_seed=0, scale_kem=True)
    # Tắt KTE và nhiễu để so sánh thuần phản ứng động lực 7 PA ở Mục 04; chỉnh độ cứng theo freq_scale^2
    z0 = np.zeros_like(head[7]); zm = np.zeros_like(head[9])
    head_clean = (*head[:7], z0, z0, zm, zm, z0, z0, z0, z0)
    one = np.ones(1, dtype=np.float64)
    sk = np.array([float(freq_scale) ** 2], dtype=np.float64)
    z1 = np.zeros(1, dtype=np.float64)
    global _JIT_2MODE_WARMED
    kern = _get_jit_2mode(True)
    if (kern is not _sim_2mode_mc_chunk_py) and (not _JIT_2MODE_WARMED):
        with _JIT_LOCK:
            if not _JIT_2MODE_WARMED:
                r0, r1, r2, r3, _, trace = kern(*head_clean, one, sk, one, one, one, z1, z1, *tail, True)
                _JIT_2MODE_WARMED = True
            else:
                r0, r1, r2, r3, _, trace = kern(*head_clean, one, sk, one, one, one, z1, z1, *tail, True)
    else:
        r0, r1, r2, r3, _, trace = kern(*head_clean, one, sk, one, one, one, z1, z1, *tail, True)
    dt, idx_done, target_mm = head[1], head[2], tail[32]
    err_mm = trace - target_mm
    st_signed = float(np.mean(err_mm[idx_done:][-200:])) if (len(err_mm) - idx_done) >= 200 else float(err_mm[-1])
    # S06: Tách rạch ròi thời gian xác lập tổng vào ±0.05 mm (KHÔNG trừ st_signed!) vs xác lập AC
    out_tot = np.where(np.abs(err_mm) > 0.05)[0]
    if len(out_tot) == 0:
        ts_tot_ms, settled_tot = float(idx_done * dt * 1000.0), True
    elif int(out_tot[-1]) < len(err_mm) - 1:
        ts_tot_ms, settled_tot = float((int(out_tot[-1]) + 1) * dt * 1000.0), True
    else:
        ts_tot_ms, settled_tot = float(t[-1] * 1000.0), False
    out_ac = np.where(np.abs(err_mm - st_signed) > 0.05)[0]
    if len(out_ac) == 0:
        ts_ac_ms = float(idx_done * dt * 1000.0)
    elif int(out_ac[-1]) < len(err_mm) - 1:
        ts_ac_ms = float((int(out_ac[-1]) + 1) * dt * 1000.0)
    else:
        ts_ac_ms = float(t[-1] * 1000.0)
    ov_mm = float(max(0.0, np.max(trace) - target_mm))
    return {
        "tcp_pos_mm": trace, "err_to_target_mm": err_mm, "t_cmd_done_ms": round(idx_done * dt * 1000.0, 1),
        "res_osc_mm": round(float(r0[0]), 4), "steady_err_mm": round(float(r2[0]), 4),
        "res_peak_mm": round(float(r1[0]), 4), "overshoot_mm": round(ov_mm, 4),
        "overshoot_pct": round(float(r3[0]), 4),
        "settling_time_ms": round(ts_tot_ms, 1),
        "settling_time_total_0p05_ms": round(ts_tot_ms, 1),
        "settled_within_0p05_mm": bool(settled_tot),
        "settling_time_ac_0p05_ms": round(ts_ac_ms, 1),
    }


def clopper_pearson_ci_pct(k_pass: int, n_total: int, alpha: float = 0.01) -> Tuple[float, float, float]:
    lo = 0.0 if k_pass == 0 else float(beta_dist.ppf(alpha / 2.0, k_pass, n_total - k_pass + 1)) * 100.0
    if k_pass == n_total:
        hi, lcb = 100.0, float((alpha ** (1.0 / n_total)) * 100.0)
    else:
        hi = float(beta_dist.ppf(1.0 - alpha / 2.0, k_pass + 1, n_total - k_pass)) * 100.0
        lcb = float(beta_dist.ppf(alpha, k_pass, n_total - k_pass + 1)) * 100.0 if k_pass > 0 else 0.0
    return round(lo, 4), round(hi, 4), round(lcb, 4)


def compute_mc_statistics_fast(arr: np.ndarray, rng_boot: np.random.Generator, n_boot: int = 2000) -> Dict[str, Any]:
    n = len(arr); mv, sv = float(np.mean(arr)), float(np.std(arr, ddof=1))
    med, p95, p99 = float(np.median(arr)), float(np.percentile(arr, 95.0)), float(np.percentile(arr, 99.0))
    hw = 2.5758293035489004 * sv / math.sqrt(n)
    samp = arr[rng_boot.integers(0, n, size=(n_boot, n))]
    qi = lambda q: (int(math.floor(q * (n - 1))), int(math.ceil(q * (n - 1))), q * (n - 1) - math.floor(q * (n - 1)))
    (l50, h50, f50), (l95, h95, f95), (l99, h99, f99) = qi(0.50), qi(0.95), qi(0.99)
    samp.partition(sorted({l50, h50, l95, h95, l99, h99}), axis=1)
    bm = samp[:, l50] + f50 * (samp[:, h50] - samp[:, l50])
    b95 = samp[:, l95] + f95 * (samp[:, h95] - samp[:, l95])
    b99 = samp[:, l99] + f99 * (samp[:, h99] - samp[:, l99])
    k15, k50 = int(np.sum(arr < 0.15)), int(np.sum(arr < 0.50))
    c15 = clopper_pearson_ci_pct(k15, n, 0.01); c50 = clopper_pearson_ci_pct(k50, n, 0.01)
    return {
        "n_samples": n, "min_mm": round(float(np.min(arr)), 4), "mean_mm": round(mv, 4), "std_mm": round(sv, 4),
        "mean_ci99_mm": [round(mv - hw, 4), round(mv + hw, 4)], "median_mm": round(med, 4),
        "median_ci99_mm": [round(float(np.percentile(bm, 0.5)), 4), round(float(np.percentile(bm, 99.5)), 4)],
        "p95_mm": round(p95, 4), "p95_ci99_mm": [round(float(np.percentile(b95, 0.5)), 4), round(float(np.percentile(b95, 99.5)), 4)],
        "p99_mm": round(p99, 4), "p99_ci99_mm": [round(float(np.percentile(b99, 0.5)), 4), round(float(np.percentile(b99, 99.5)), 4)],
        "max_mm": round(float(np.max(arr)), 4),
        "pass_lt_0p15mm_count": k15, "pass_lt_0p15mm_pct": round(k15 / n * 100.0, 2),
        "pass_lt_0p15mm_ci99_pct": [c15[0], c15[1]], "pass_lt_0p15mm_lcb99_pct": c15[2],
        "pass_lt_0p50mm_count": k50, "pass_lt_0p50mm_pct": round(k50 / n * 100.0, 2),
        "pass_lt_0p50mm_ci99_pct": [c50[0], c50[1]], "pass_lt_0p50mm_lcb99_pct": c50[2],
    }


# ==============================================================================
# 6. LYAPUNOV 24-STATE COLLOCATED & FRF BODE BATCHED (0 SKYHOOK!)
# ==============================================================================
def _sym_sqrt_inv(mat: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    w, V = np.linalg.eigh(0.5 * (mat + mat.T))
    assert float(np.min(w)) > 0.0, f"Ma trận không PD: min eig = {np.min(w)}"
    sp, si = V @ np.diag(np.sqrt(w)) @ V.T, V @ np.diag(1.0 / np.sqrt(w)) @ V.T
    return 0.5 * (sp + sp.T), 0.5 * (si + si.T)


def solve_lyapunov_spong24_collocated(
    pose_name: str, params: Dict[str, Any], ssot: FirmwareSSOT,
    mass_scale: float = 1.0, stiff_scale: float = 1.0, damp_scale: float = 1.0, ts_s: float = 0.001,
) -> Dict[str, Any]:
    joints = params["joints"]
    K_eff = np.array([float(j["k_eff_total_nm_rad"]) for j in joints]) * stiff_scale
    K_mech = np.array([float(j["k_mech_series_nm_rad"]) for j in joints]) * stiff_scale
    K_em = np.array([float(j["k_em_output_nm_rad"]) for j in joints])
    J_arm = np.array([float(j["armature_reflected_kgm2"]) for j in joints])
    D_L = np.array([float(j["damping_viscous_nms_rad"]) for j in joints]) * damp_scale
    zeta = float(joints[0]["zeta_structural_nominal"]) * damp_scale
    fc_v = np.array([float(j["friction_coulomb_nm"]) for j in joints])
    k2_r = np.array([float(j["kte_2x_arcsec"]) for j in joints]) * math.pi / 648000.0
    d_nom = 0.15 * 0.35 * fc_v + K_eff * k2_r * 0.25; W_d = np.diag(d_nom)

    pinfo = params["reference_poses_dynamics"][pose_name]
    q_rad = np.radians(np.asarray(pinfo["q_deg"], dtype=np.float64))
    M6, _, J_tcp, _ = compute_dynamics_6dof(q_rad, params); M6 = M6 * mass_scale; J_pos = J_tcp[:3, :]
    M_ctrl_nom = compute_stm32_ctrl_inertia_diag(np.diag(M6) / mass_scale, J_arm, j6_already_includes_rotor=True)
    Kp_v, Kd_v, _ = compute_stm32_v509_gains(M_ctrl_nom, ssot, "low")
    M12 = build_spong_12dof_matrices(q_rad, params)[0].copy(); M12[:6, :6] *= mass_scale
    Km_d, Ke_d = np.diag(K_mech), np.diag(K_em)
    D_s = np.asarray(pinfo["C_struct_nms_rad"], dtype=np.float64) * damp_scale
    B_foc = 2.0 * 0.55 * np.sqrt((K_em + K_mech) * J_arm)

    def _solve(Mm: np.ndarray, Km: np.ndarray, Dm: np.ndarray, is_24: bool, regime: str) -> Dict[str, Any]:
        nd = Mm.shape[0]; ns = 2 * nd
        _, Mmh = _sym_sqrt_inv(Mm); Kh, Kmh = _sym_sqrt_inv(Km)
        Om, Dt = Kh @ Mmh, Mmh @ Dm @ Mmh
        A_cl = np.block([[np.zeros((nd, nd)), Om], [-Om.T, -Dt]])
        evA = eigvals(A_cl); max_re, min_re = float(np.max(evA.real)), float(np.min(evA.real))
        Qc = np.eye(ns); Pc = solve_continuous_lyapunov(A_cl.T, -Qc); Pc = 0.5 * (Pc + Pc.T); evP = eigvalsh(Pc)
        rc = float(np.linalg.norm(A_cl.T @ Pc + Pc @ A_cl + Qc, "fro"))
        Ad = expm(A_cl * ts_s); evAd = eigvals(Ad); rho = float(np.max(np.abs(evAd)))
        Qd = np.eye(ns); Pd = solve_discrete_lyapunov(Ad.T, Qd); Pd = 0.5 * (Pd + Pd.T); evPd = eigvalsh(Pd)
        rd = float(np.linalg.norm(Ad.T @ Pd @ Ad - Pd + Qd, "fro"))
        Bd = np.vstack([np.zeros((12, 6)), Mmh[:, :6]]) if is_24 else np.vstack([np.zeros((6, 6)), Mmh])
        C_tcp = np.hstack([J_pos @ (Kmh[:6, :] if is_24 else Kmh), np.zeros((3, nd))])
        lmin, lmax = float(evP[0]), float(evP[-1])
        Vu = 4.0 * lmax * (float(np.linalg.norm(Pc @ (Bd @ W_d), 2)) ** 2)
        eg = math.sqrt(float(np.max(eigvalsh(C_tcp @ np.linalg.inv(Pc) @ C_tcp.T))))
        iss_mm = eg * math.sqrt(Vu) * 1000.0
        dc_mm = float(np.linalg.norm(-C_tcp @ np.linalg.solve(A_cl, Bd @ W_d), 2)) * 1000.0
        assert max_re < 0.0 and lmin > 0.0 and rc < 1e-11 and rho < 1.0 and float(evPd[0]) > 0.0 and rd < 1e-10
        return {
            "state_dim": ns, "skyhook_removed": True, "regime": regime, "is_hurwitz": True,
            "max_real_eig_s_inv": round(max_re, 4), "min_real_eig_s_inv": round(min_re, 4),
            "spectral_abscissa_margin_s_inv": round(-max_re, 4),
            "P_lambda_min": float(f"{lmin:.6e}"), "P_lambda_max": float(f"{lmax:.6e}"),
            "P_cond_number": round(lmax / lmin, 2), "P_is_positive_definite": True,
            "continuous_frobenius_residual": float(f"{rc:.4e}"),
            "continuous_relative_residual": float(f"{rc / np.linalg.norm(Qc, 'fro'):.4e}"),
            "discrete_ts_ms": round(ts_s * 1000.0, 3), "discrete_spectral_radius_rho": round(rho, 6),
            "discrete_stability_margin_1_minus_rho": round(1.0 - rho, 6),
            "Pd_lambda_min": float(f"{float(evPd[0]):.6e}"), "Pd_lambda_max": float(f"{float(evPd[-1]):.6e}"),
            "discrete_frobenius_residual": float(f"{rd:.4e}"),
            "discrete_relative_residual": float(f"{rd / np.linalg.norm(Qd, 'fro'):.4e}"),
            "iss_alpha_decay_s_inv": round(1.0 / (4.0 * lmax), 4), "free_lyap_decay_rate_s_inv": round(1.0 / (2.0 * lmax), 4),
            "iss_d_nom_l2_nm": round(float(np.linalg.norm(d_nom)), 4), "iss_V_ult_1x": float(f"{Vu:.5e}"),
            "iss_tcp_bound_1x_mm": round(iss_mm, 4), "iss_dc_steady_1x_mm": round(dc_mm, 4),
            "P_eigenvalues": [float(f"{x:.6e}") for x in evP],
            "Ad_eigs_real": [round(float(x.real), 6) for x in evAd], "Ad_eigs_imag": [round(float(x.imag), 6) for x in evAd],
            "_A_cl": A_cl, "_P_c": Pc, "_Q_c": Qc, "_Bd": Bd, "_W_d": W_d, "_C_tcp": C_tcp,
        }

    res_pure = _solve(M12, np.block([[Km_d, -Km_d], [-Km_d, Km_d + np.diag(Kp_v)]]),
                      np.block([[np.diag(D_L + D_s), -np.diag(D_s)], [-np.diag(D_s), np.diag(D_s + Kd_v)]]), True, "pure_torque_collocated_v509")
    res_stiff = _solve(M12, np.block([[Km_d, -Km_d], [-Km_d, Km_d + Ke_d + np.diag(Kp_v)]]),
                       np.block([[np.diag(D_L + D_s), -np.diag(D_s)], [-np.diag(D_s), np.diag(D_s + B_foc + Kd_v)]]), True, "stiff_stepper_collocated_v509")
    res_12 = _solve(M6, np.diag(K_eff + Kp_v), np.diag(2.0 * zeta * np.sqrt(K_eff * np.maximum(np.diag(M6), 1e-9)) + D_L + Kd_v), False, "reduced_12state_v509")
    return {
        "pose": pose_name, "q_deg": pinfo["q_deg"], "tcp_mm": pinfo["tcp_mm"],
        "spong_24state_lqr_torsion": res_pure, "spong_24state_collocated_only": res_stiff,
        "spong_24state_v509_pure_torque": res_pure, "spong_24state_v509_stiff_kem": res_stiff,
        "elastic_12state_lqr_reduced": res_12,
    }


def extract_loop_margins(L_arr: np.ndarray, f_vec: np.ndarray) -> Dict[str, float]:
    mdb = 20.0 * np.log10(np.maximum(np.abs(L_arr), 1e-12))
    ph = np.degrees(np.unwrap(np.angle(L_arr)))
    while ph[0] > 90.0: ph -= 360.0
    while ph[0] < -270.0: ph += 360.0
    gc = np.where((mdb[:-1] >= 0.0) & (mdb[1:] < 0.0))[0]
    if len(gc):
        fgc, ph_gc, pm = min(((float(f_vec[c] + (mdb[c] / (mdb[c] - mdb[c + 1])) * (f_vec[c + 1] - f_vec[c])),
                               float(ph[c] + (mdb[c] / (mdb[c] - mdb[c + 1])) * (ph[c + 1] - ph[c])),
                               180.0 + float(ph[c] + (mdb[c] / (mdb[c] - mdb[c + 1])) * (ph[c + 1] - ph[c]))) for c in gc), key=lambda x: x[2])
    else:
        fgc, ph_gc, pm = 0.0, float(ph[0]), 180.0 + float(ph[0])
    pc = np.where((ph[:-1] >= -180.0) & (ph[1:] < -180.0))[0]
    if len(pc):
        fpc, gm = min(((float(f_vec[p] + ((ph[p] + 180.0) / (ph[p] - ph[p + 1])) * (f_vec[p + 1] - f_vec[p])),
                        float(-(mdb[p] + ((ph[p] + 180.0) / (ph[p] - ph[p + 1])) * (mdb[p + 1] - mdb[p])))) for p in pc), key=lambda x: x[1])
    else:
        fpc, gm = float(f_vec[-1]), 60.0
    return {"f_gc_hz": round(fgc, 2), "phase_at_gc_deg": round(ph_gc, 2), "phase_margin_deg": round(pm, 2),
            "f_pc_hz": round(fpc, 2), "gain_margin_db": round(gm, 2)}


def compute_collocated_motor_margins(
    M12: np.ndarray, K_mech: np.ndarray, D_L: np.ndarray, D_s: np.ndarray,
    ssot: FirmwareSSOT, M_diag: np.ndarray, f_pm: np.ndarray, bm_vec: np.ndarray,
    kd_scale: Optional[np.ndarray] = None, use_observer: bool = True, td_s: float = 0.0012, ts_s: float = 0.001,
) -> Tuple[Dict[str, Dict[str, float]], np.ndarray]:
    Kp, Kd, Ki = compute_stm32_v509_gains(M_diag, ssot, "low")
    if kd_scale is not None:
        Kd = Kd * np.asarray(kd_scale, dtype=np.float64)
    w = 2.0 * np.pi * f_pm; z = np.exp(1j * w * ts_s); zi = 1.0 / z
    eg_e = ssot.ekf_gamma_base * ssot.ekf_gamma_scale
    Km = np.diag(K_mech)
    K12p = np.block([[Km, -Km], [-Km, Km]])
    D12p = np.block([[np.diag(D_L + D_s), -np.diag(D_s)], [-np.diag(D_s), np.diag(D_s + bm_vec)]])
    Ab = (-w * w)[:, None, None] * M12[None] + (1j * w)[:, None, None] * D12p[None] + K12p[None]
    Bu = np.broadcast_to(np.vstack([np.zeros((6, 6)), np.eye(6)]), (len(f_pm), 12, 6))
    G_mot = np.linalg.solve(Ab, Bu)[:, 6:, :]
    dl = np.exp(-1j * w * td_s); L_ax = np.zeros((3, len(f_pm)), dtype=np.complex128); margins: Dict[str, Dict[str, float]] = {}
    for j in range(3):
        alp = float(ssot.kd_lpf_alpha[j]); H_lpf = alp / (1.0 - (1.0 - alp) * zi)
        C_pi = float(Kp[j]) + float(Ki[j]) * ts_s / (1.0 - zi)
        if use_observer:
            a2, b2 = float(ssot.obs_alpha_low[j]), float(ssot.obs_beta_low[j])
            K2 = np.array([[a2], [b2 / ts_s]])
            A2 = (np.eye(2) - K2 @ np.array([[1.0, 0.0]])) @ np.array([[1.0, ts_s], [0.0, 1.0]])
            d00, d01, d10, d11 = z - A2[0, 0], -A2[0, 1], -A2[1, 0], z - A2[1, 1]; det2 = d00 * d11 - d01 * d10
            Hq = z * (d11 * K2[0, 0] - d01 * K2[1, 0]) / det2; Hv_ab = z * (-d10 * K2[0, 0] + d00 * K2[1, 0]) / det2
            K3 = np.array([[float(ssot.ekf_alpha[j])], [float(ssot.ekf_beta[j]) / ts_s], [float(eg_e[j]) / (ts_s * ts_s)]])
            F3 = np.array([[1.0, ts_s, 0.5 * ts_s * ts_s], [0.0, 1.0, ts_s], [0.0, 0.0, ssot.ekf_lambda_d]])
            A3 = (np.eye(3) - K3 @ np.array([[1.0, 0.0, 0.0]])) @ F3
            M3 = z[:, None, None] * np.eye(3)[None] - A3[None]
            Hv_ek = np.linalg.solve(M3, (np.broadcast_to(K3[:, 0][None], (len(f_pm), 3)) * z[:, None])[..., None])[..., 0][:, 1]
            Cj = C_pi * Hq + float(Kd[j]) * H_lpf * ((1.0 - ssot.ekf_ev_blend) * Hv_ab + ssot.ekf_ev_blend * Hv_ek)
        else:
            Cj = C_pi + float(Kd[j]) * H_lpf * (1j * w)
        Lj = Cj * G_mot[:, j, j] * dl; L_ax[j] = Lj; margins[f"J{j + 1}"] = extract_loop_margins(Lj, f_pm)
    return margins, L_ax
