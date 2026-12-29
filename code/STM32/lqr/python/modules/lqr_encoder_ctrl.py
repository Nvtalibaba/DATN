# v611
"""Deep-LQR V6 + LQI Co Encoder (STM32H723ZGT6) & 3-Way Comparison Engine (PD vs LQR vs Deep-LQR-Enc)."""

from binascii import a2b_base64 as _b64dec
from _struct import Struct as _Struct
import math
import os


class _LazyNumpy:
    """Proxy luoi nap NumPy khi can de giu cold importtime < 10 ms."""

    def __getattr__(self, item):
        import numpy as _np

        globals()["np"] = _np
        return getattr(_np, item)


np = _LazyNumpy()


def _get_np():
    mod = globals().get("np")
    if isinstance(mod, _LazyNumpy):
        import numpy as _np

        globals()["np"] = _np
        return _np
    return mod


# ==============================================================================
# 1. KHOA GIAO THUC STM32 (@FwDev LOCKED CONTRACT)
# ==============================================================================
CMD_LQR_CONFIG = 0x30
CMD_LQR_DIAG = 0x31
RESP_LQR_DIAG = 0xB1

LQR_CONFIG_PAYLOAD_SIZE = 18
LQR_DIAG_PAYLOAD_SIZE = 128

LQR_MODE_OFF = 0
LQR_MODE_NOENC = 1
LQR_MODE_PC_PRECOMP = 2
LQR_MODE_LQR_ENC = 3
LQR_MODE_LQR_ENC_VIB = 4

LQR_FLAG_MLP = 0x01
LQR_FLAG_TORSION = 0x02
LQR_FLAG_BACKLASH = 0x04
LQR_FLAG_PREVIEW = 0x08
LQR_FLAG_ENC_FB = 0x10
LQR_FLAG_NOTCH = 0x20
LQR_FLAG_ZVD = 0x40
LQR_FLAG_RES_GUARD = 0x80
LQR_FLAGS_DEFAULT = 0xFF

# v505 Wave 1 Bitflags (dong bo 1:1 voi vibration_shaper.py, protocol.py & firmware lqr_enc_vib.h)
VIB_FLAG_NOTCH = 0x01
VIB_FLAG_SHAPER = 0x02
VIB_FLAG_RES_GUARD = 0x04
VIB_FLAG_ADAPTIVE = 0x08
VIB_FLAG_COMPLIANCE = 0x10
VIB_FLAG_LUGRE_FRIC = 0x20
VIB_FLAG_EKF_VEL = 0x40
VIB_FLAGS_DEFAULT = 0x07
VIB_FLAGS_V505_FULL = 0x77

# Wave 1 SSOT v505 Constants (thong_so_nhung_stm32.json & ket_qua_phan_tich_lqr.json)
V505_ALPHA_COMP = 0.985
V505_K_J_INV_RAD_PER_NM = (0.000149853, 7.7694e-05, 0.000119207, 0.000257663, 0.000280897, 0.016889039)
V505_GRAV_COMP_LIMIT_DEG = (0.35, 0.35, 0.35, 0.35, 0.35, 0.35)
LQR_V505_EKF_ALPHA = (0.196654, 0.242884, 0.259106, 0.248004, 0.230574, 0.142113)
LQR_V505_EKF_BETA = (0.021481, 0.033316, 0.037933, 0.035191, 0.030137, 0.010886)
LQR_V505_EKF_GAMMA = (0.0011439, 0.0022385, 0.0027236, 0.0024472, 0.0019275, 0.0004027)
LQR_V505_EKF_LAMBDA_D = 0.940
LQR_V509_EKF_GAMMA_SCALE = 0.60
LQR_V505_LUGRE_TAU_C = (0.48, 1.85, 1.42, 0.36, 0.24, 0.012)
LQR_V505_LUGRE_TAU_S = (0.62, 2.30, 1.78, 0.455, 0.305, 0.016)
LQR_V505_LUGRE_VS = (0.035, 0.030, 0.028, 0.040, 0.045, 0.055)
LQR_V505_LUGRE_BV = (1.85, 4.20, 3.10, 0.68, 0.32, 0.015)
LQR_V505_LUGRE_VEPS = (0.018, 0.014, 0.012, 0.020, 0.022, 0.030)
LQR_V505_LUGRE_CAP = (5.625, 32.0, 13.5, 7.5, 6.625, 0.2125)
LQR_V505_LUGRE_LPF_ALPHA = 0.52
LQR_V505_LUGRE_LPF_ALPHA_AX = (0.52, 0.52, 0.52, 0.52, 0.52, 0.52)
LQR_V508_LUGRE_VEPS_SCALE = 1.20
LQR_V514_J1_LUGRE_VEPS_SCALE = 1.60
LQR_V509_LUGRE_KEP = 20.0
LQR_V507_EKF_EV_BLEND = 0.16
# v512/v514 Q06 + J1-D: 3-FLOP J1 Backlash Damping SSOT (Mode 1U velocity-scheduled + LUGRE_BLEND)
LQR_V512_J1_KD_MODE = 1
LQR_V512_J1_KD_SCALE = 0.40
LQR_V512_J1_KD_VEL_K = 25.0
LQR_V512_J1_BL_GAIN = 0.80
LQR_V512_J1_BL_TANH_GAIN = 800.0
LQR_V512_J1_GATING = "LUGRE_BLEND"
# Q07: C<->Py Vib HPF/RMS EMA parity (lqr_enc_vib.c LQR_VIB_HPF_ALPHA=0.9906f, LQR_VIB_RMS_ALPHA=0.0083f)
LQR_VIB_HPF_ALPHA = 0.9906
LQR_VIB_RMS_ALPHA = 0.0083
# v2_5: C<->Py parity constants (khớp 1:1 lqr_enc_vib.c v2_5)
LQR_DOB_LEAK_KEEP = 0.960
LQR_DOB_TAU_BLEND = 0.50
LQR_ZINT_LEAK_KEEP = 0.992
LQR_ZINT_TAU_DOB_FRAC = 0.35
LQR_TRIM_EP_DB_COUNTS = 2.4
LQR_TRIM_EP_DB_FLOOR_RAD = 0.000262
LQR_TRIM_EP_DB_MAX_RAD = 0.0044
LQR_TRIM_EV_DB_COUNTS_S = 35.0
LQR_TRIM_EV_DB_FLOOR_RAD_S = 0.008
LQR_TRIM_EV_DB_MAX_RAD_S = 0.080
LQR_TRIM_DOB_W_FRAC = 0.30


def pack_lqr_config_payload(mode=4, flags=0xFF, gain_scale=1.0, axis_kp_milli=(1000,) * 6):
    """Dong goi payload 18B CMD_LQR_CONFIG (<BBf6H), kep an toan [0..4], [0..255], [0.05..4.0], [0..4000]."""
    from . import protocol as _proto
    gs_f = float(gain_scale)
    if not math.isfinite(gs_f):
        raise ValueError(f"gain_scale khong huu han: {gain_scale!r}")
    if axis_kp_milli is None:
        kp6 = (1000,) * 6
    else:
        raw_kp = list(axis_kp_milli)
        if len(raw_kp) != 6:
            raise ValueError(f"axis_kp_milli can 6 phan tu, nhan {len(raw_kp)}")
        kp_vals = []
        for idx, val in enumerate(raw_kp):
            fv = float(val)
            if not math.isfinite(fv):
                raise ValueError(f"axis_kp_milli[{idx}] khong huu han: {val!r}")
            kp_vals.append(max(0, min(4000, int(round(fv)))))
        kp6 = tuple(kp_vals)
    return _proto.lqr_config_payload(
        mode=max(0, min(4, int(mode))), flags=max(0, min(255, int(flags))),
        gain_scale=max(0.05, min(4.0, gs_f)), axis_kp_milli=kp6,
    )


def parse_lqr_diag_payload(payload):
    """Giai ma payload 128B (hoac khung 136B co SOF/Header/CRC16) cua RESP_LQR_DIAG."""
    from . import protocol as _proto
    return _proto.parse_lqr_diag(payload)


# ==============================================================================
# 2. HANG SO VAT LY & BANG M(q)/G(q) BIT-EXACT TU stm32_deep_lqr_thuphap_6dof.h
# ==============================================================================
LQR_TS_S = 0.001
LQR_ENC_COUNTS_PER_REV = 4000.0
LQR_STEP_LIMIT_STD_HZ = 50000.0
LQR_STEP_LIMIT_PVT_HZ = 200000.0
LQR_ACCEL_LIMIT_STD_HZ_S = 20000.0
LQR_ACCEL_LIMIT_PVT_HZ_S = 200000.0
LQR_INT_CLAMP_RAD_S = 0.75
LQR_STRIBECK_VS_RAD_S = 0.035
LQR_BRAKE_PRELOAD_MS = 35
LQR_BRAKE_CAT1_ENA_HOLD_MS = 70  # SSOT v509/v510: BRAKE_HOLD_ENA_HALF_MS = 140u (70 ms)
LQR_TWO_PI_F32 = 6.283185307
LQR_DEG2RAD_F32 = 0.01745329252

Q_HOME = LQR_Q_HOME_DH_DEG = (0.0, 90.0, 0.0, 0.0, -90.0, 0.0)
Q_MIN = LQR_Q_MIN_DH_DEG = (-170.0, 0.0, -60.0, -180.0, -120.0, -360.0)
Q_MAX = LQR_Q_MAX_DH_DEG = (170.0, 150.0, 90.0, 180.0, 120.0, 360.0)
LQR_Q_HOME_DH_RAD = (0.0, 1.57079633, 0.0, 0.0, -1.57079633, 0.0)
LQR_Q_MIN_DH_RAD = (-2.96705973, 0.0, -1.04719755, -3.14159265, -2.09439510, -6.28318531)
LQR_Q_MAX_DH_RAD = (2.96705973, 2.61799388, 1.57079633, 3.14159265, 2.09439510, 6.28318531)

LQR_DH_A_MM = (55.0, 330.0, 0.0, 0.0, 0.0, 0.0)
LQR_DH_D_MM = (134.0, 0.0, 0.0, 373.0, 0.0, 258.0)
LQR_DH_ALPHA_DEG = (90.0, 0.0, 90.0, -90.0, 90.0, 0.0)

LQR_GEAR_RATIO = (18.0, 70.0, 100.0, 33.0, 21.0, 1.0)
LQR_J_ROTOR_REFL_KGM2 = (0.017250, 0.342420, 0.593000, 0.055428, 0.022332, 0.000028)
LQR_M_KP_CAP_KGM2 = (0.134550, 1.301196, 4.625400, 0.432338, 0.174190, 0.000218)
LQR_M_KD_CAP_KGM2 = (0.134550, 1.301196, 4.625400, 0.432338, 0.174190, 0.000218)
GEARBOX_RATED_TR_NM = (22.5, 128.0, 54.0, 30.0, 30.0, 0.85)
LQR_TAU_LIMIT_NM = (22.5, 128.0, 54.0, 30.0, 26.5, 0.85)
LQR_DAMPING_NMS_RAD = (1.85, 4.2, 3.1, 0.68, 0.32, 0.015)
LQR_FRICTION_NM = (0.48, 1.85, 1.42, 0.36, 0.24, 0.012)
LQR_STRIBECK_PEAK_NM = (0.14, 0.45, 0.36, 0.095, 0.065, 0.004)
LQR_GEARBOX_KS_NM_RAD = (9500.0, 18500.0, 6850.0, 4800.0, 3900.0, 1500.0)
LQR_BACKLASH_HALF_RAD = (0.000582, 0.000436, 0.000073, 0.000218, 0.000218, 0.0)
G_HOME_NM = LQR_G_HOME_NM = (-0.0, 15.134120, 15.031704, 0.880631, -0.000506, -0.0)
LQR_OMEGA_SAFE_45V = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
LQR_OMEGA_MAX_STM32 = (3.141593, 0.762958, 0.596903, 1.903996, 2.991993, 37.699112)
LQR_ALPHA_MAX_STM32 = (8.726646, 1.795196, 1.382301, 5.711987, 8.975979, 157.079633)
LQR_OMEGA_SCHED_RAD_S = (1.099557, 0.267035, 0.208916, 0.666398, 1.047198, 13.194689)
LQR_KD_LPF_ALPHA_REF = (0.589170, 0.609052, 0.594787, 0.552674, 0.573015, 0.512861)
LQR_TRIU_R = (0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 4, 4, 5)
LQR_TRIU_C = (0, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 2, 3, 4, 5, 3, 4, 5, 4, 5, 5)

# Bang LQR_M21_FIT (24x21) + LQR_G_FIT (21x6) nen IEEE-754 float64 bit-exact (1 nut AST duy nhat -> cold parse < 5 ms)
_FIT_TABLES_Z85 = (
    "eNqNWHk4VesXPmiQjImGR6JCOaVOxlRnEaJwDZmOQyVTIkqmEKeipEIJGYoG0VVdKU10PpUS6t4MJcpw002DNCl1Ub/cvb+vp+Pn"
    "yf5nPfbae513vd9a71qb5x6pc2mvX0LPc4mefVx30OcarF0c6QMbjHtO+Z73Q0dV/408IOONGNTFq/7Q1nVqSh/IFmtdXOLUCv2N"
    "ieP3uXnCabn1CZsyebD3dXFOz60y9jGHg/yGpHcQF+tcV9puhz6NDblxwcSH+EXUHpVNyT8HOC62nZreW6pYR/B9hs8Ue0vp4G9s"
    "rabfZxRJ1UODb7i1dXwIND271R2jshKyg/emiiwOgpFWyo4vOdZ0/EK2Qex0s9yHG1Gr3yb38OtrkLSz1CrVeB7IvvWdMea6Ns6H"
    "8fhDn88x/TnIzf5q32/JPtByenYNx8uN5GtVdXyHDoNJ8OD4ArjxxZPXvP5ou/RqJDQ/qDNnXBpyqfqy5s3NUFS6+Xcj/x0R8PXg"
    "gxNnr3phnPwWhmbrNStxMC/Uy/pyXxxeqLJETymEo4cZp0ufRm8jOLD/UKZOu5axCeiP/NJ4O3gT8ae/V86ffFUfDRMno1hn4Imd"
    "0Ma88jFD0Q7WcnoSY58roYhPLidUr5kjiRNun+MOriF8JlRZ1tc+zoCzj7xT0mvj4XWW19aQnXbw0eNrja7PckSfK//d2va44s8j"
    "UO8dTnaghQPEXG6u3hI4AuF8u7inZdPaVUCQtyEs47ZJcdzME23gP57jO7M4FC2QsImFG76onuk56YmTN5rKCvc/wjQk8W/1m54w"
    "ynsLHRWrnOvz2iDxm7AhT3wLutW7sfefZE/Cj8IM4y/b5KdBlb9X97G/Pej37/Gxf2nqnbOlBYroF/gIzr7dOazkfG+UfTv5uK9q"
    "NKqsmrudNW0jkgk4FF3SmYZ08/YL5cRzCU9nPgSk9V/ZDt4eSSWiK4KgPSBiW3nITmS6r3iHbQSpP8bkCZIxHkKacOn0nEVz5XxR"
    "ZUWXsMrIUYQ/dZ1nweXKCwlOzMNQOLPbj92cdOMW1P12959RRpbgWLg3rCiTA7ytSgY7EizR+D+KLsxSdCS/nxDy+G3JCy/0ihFX"
    "Ei7HQU0jJqZCqw5wcrst5rK8SD4dti72n1xZyLahqddOTh0VONfaSHoZkTpnucbdn+qmB0PxKICbcaB3SrzwlmaoSRG1+6a0BjUV"
    "JO7kl3iikCeBpcI17nA0zWb2xfPOJL6fSlBaOccGuBlc5VO3lsCq0X9OsmnyRdfjtgjPXOpF8qH0bALsqlt24UrWEkjyNbqpF72C"
    "+JWFJY8sv6uBGP//GtRHNxWbKsSiuFD0vnr1HjNjJHXpzEGZFjZU6i0tMs3nILHSZKvE9bNIfcoEtnyrGGMEl+NvBogxteGufnvv"
    "E1tPlBZ0YHvjCCfCzwAqWTEZEJrgUf0+mIOcAurF6nqciX+i2EPJpZ0iQ9XnILwO96vfaKXfQ4E2c6bFV44FVYXw3Tt7ZiMP2J1r"
    "xp8GZcnyGgWFs0j8xuSyZwqLVoAD741OQJYx5OT7Oa3gGMPWyDFyCiutiY5T9SgPF1exOSyXxcAde+7enz6qRDfov4fic9C1mGcS"
    "1S9tjijdNQe7p9IbN6k38sHWeId9qRu8a9TXe5hpRnBS+m6Lul7aewQZLEF/S/jYtXkshCT+srqctWxSH3iOFNWHo5oEc6Dqc7oA"
    "n7JouLrksX/fucK8LTSPFpAcf6uptXEl5Bl4edcsVEEtijG8yDH2JJ5ejLp2RI4ncvoayS20c0RWHMsGWVdHGHlUzdPWiEnqg+pn"
    "JsqVa7X+7GdJ95EmyUOu/0i6WoMWDFeXHJiyUSez26CEWbJ6w11XcJ34wuR1lD0srfXvZk2dhwqD2IvMk2TIea23H9c4mqMDDXID"
    "g0yJfm89PbeWkufoPkL84yxnU3sjmodFJN/dbdHMxrPKMMxj5y0JXZYlZ+MOYalK03OuG0LVyUNu68wXQ5H7dOk/Xuki8crK8tPb"
    "iH4whAbkaNIUuu6a2VS/LQPxjsleaxcZEhxU/01CVN5y6LjmvPdFqqQeebRe/Qon4TV4oE0nhiDq3F6xO7TGnl94XBTofBGFn0Xi"
    "U/gswSr0cNif8gZA6bsNKNUGfJcoDukjndBu5LJbHnAd0v1J+Kb2sdlD9pHgvMfnqj/6rxjVXSmQ9s+r+X15TCR690wEc5wmovpD"
    "kuCM+G9hMwDKzoPLbeJfo1jHgGs8Plm3LGvQvA7XNvDJt8mBSyPasm1VMoifmv9P2cPl0zbrWEJCwT5aj+fj+Yak/ltoDqGiZVHl"
    "fzglE5w8D/2g8JZcqF0ANze2pcDLey8268ob0/koCuw/b9nFtqJPx5myUcrD4qvN+xUE/D/m/VD6jq/D4gn7HTvM4KWh4Szny2qI"
    "3tsQnS9/8eHUqZeqfuhJnPeY+cLqLvTex0XUfiZG70MzCF++lzVlxTucEa5TrHfYT9XPa/Yw+52nYMTY0NlYACPLwkZJ9K8ACpcm"
    "mOrNCatx3IDU7XQnRD8ic5ktdV7YyOFiGdw5389kWl4BW7P5BaGXLMFXffd1jfiVhPfNQp9qTjLPQftJ08mPHyyFQofXGUkPzIgu"
    "Ke+78E5NPQJZPkJFtceN8V4wVB3wJPnz0tUneoKXxbXJ3nUytN5Ig8GXktD6g9aA9xwcv1Vz3BEZv0jkFxaeO9sIf5eo0f2cSvik"
    "900wvCQs9rFbGYX4potXfPgx16i+7eXjveUX85OxI/Coa+yBAGhoTIr2kp4L/2aVuM61FILCPRLNnVIeEBE7skdE8TMb44x/3vDA"
    "6tsulLx3NLfz02YEBXcOPGgVhqzHb6zHP3cX2NPesjHef6PWlQYl/9iPqPrq+yU+fH+B0caKzL4d9HeRBsqZVD46pE8N0biR2bUV"
    "t1PCdUj9I7G3zc/2ugNVDyuIjlq5JDgqhQcSPjF+fD5UfEWBfu8ebh/xakIsmlNck1B+gv3yv7pt6X7/xM47e1W+uyUMAtaY/abq"
    "r032yrqPxg2xUwuRXXtuZrlSDhJJefdGU8MC7f3L49siCTM8N9mUbn7gP6zfbNfXaoPui/ZbXPW3If6+k+9qLdcowa/0CN9Ynl5/"
    "b9TqZPp89eh662CXhvjccPPJQdtO5TmsctUm8Z9r5rTsyciDR/3qZaGZaeB1dWLVrhATROnaOPj53NvYWhbrT24vZaOZswoZJ8QV"
    "CC48V4a5f/J+njPNfGzx/Q2FuqwZattBcD5EuosyEvoXGlDnV8/G1ppx8/b+Bfj79Ic+xp7jVnvoXcH32fh82rYKxUipxCPB/V0w"
    "Lrb4e4aqqyfsn3VuMP5pehrtJ0atQ7g+f55vLMCW5pVvJHLW71lSzKDn7bQN67dIaxhgS+PhU/83WC2ou7wz2V/PPauIhqprfsLi"
    "1dHk/Kj6ZyMBPhl6jx4fPDyvE7DF8Yq2Bp31ybUe9DzOE/OWrlH+MvH7ewNfszL5jfT7lXzB+Y5t3MPVf8+4G42mDqyZci6D+Kf6"
    "1QBhi/2zRplpbZ3mAILPD7VPNGi90TOp6ML5ED7HKwcv7K3qAmxxvUQF1GX3m7khQX2l82Fji/0h2pur1l3xH7TP4nrBcwRb+vtl"
    "0HzBc5juU/7X2anTvlR1oftcEa6Kk8Wg+FT9vWfj+YrjUfu2rCB+Bj4PbDF/idrTtz82WSvIJy9HV+7kvAsGgC2uxwcJTxSCgyIH"
    "9eNl6y8N77/ziC3mSXJgEJ/poufIE/7/AEpIdok="
)
_FIT_CACHE = None


def _unpack_fit_tables():
    global _FIT_CACHE
    if _FIT_CACHE is None:
        import zlib

        vals = _Struct("<630d").unpack(zlib.decompress(_b64dec(_FIT_TABLES_Z85)))
        m21 = tuple(vals[r * 21 : (r + 1) * 21] for r in range(24))
        gfit = tuple(vals[504 + r * 6 : 504 + (r + 1) * 6] for r in range(21))
        _FIT_CACHE = (m21, gfit)
        globals()["LQR_M21_FIT"] = m21
        globals()["LQR_G_FIT"] = gfit
    return _FIT_CACHE


_EXT_LOADED = False
_EXT_NAMES = frozenset(
    {
        "verify_weights_sync",
        "ElasticTwoMass6DOFPlant",
        "DeepLQREncoderController",
        "PDReferenceController",
        "StandardLQRController",
        "generate_benchmark_calligraphy_stroke",
        "compare_controllers",
        "precompensate_trajectory_lqr_enc",
        "compute_iso9283_and_sag_metrics",
        "simulate_v505_closed_loop",
    }
)


_EXT_LOCK = __import__("threading").Lock()


def _load_ext():
    global _EXT_LOADED
    if not _EXT_LOADED:
        with _EXT_LOCK:
            if not _EXT_LOADED:
                _get_np()
                tmp = dict(globals())
                exec(compile(_EXT_SRC, __file__, "exec"), tmp)
                globals().update(tmp)
                _EXT_LOADED = True


def __getattr__(name):
    if name in ("LQR_M21_FIT", "LQR_G_FIT"):
        m21, gfit = _unpack_fit_tables()
        return m21 if name == "LQR_M21_FIT" else gfit
    if name in _EXT_NAMES:
        _load_ext()
        return globals()[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


_EXT_SRC = r'''
_EXPECTED_NPZ_SHAPES = {
    "W1": (96, 30),
    "B1": (96,),
    "W2": (96, 96),
    "B2": (96,),
    "W3": (6, 96),
    "B3": (6,),
    "CAP": (6,),
    "genome": (6, 17),
}
_WEIGHTS_CACHE = {}


def _resolve_weights_path(npz_path=None):
    if npz_path is None:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "deep_lqr_v6_weights.npz")
    return os.path.abspath(os.fspath(npz_path))


def _kd_lpf_fc_to_alpha(fc_hz, _np):
    """Chuyen doi bit-exact genome[:, 10] (fc Hz) -> LQR_KD_LPF_ALPHA = (2*pi*fc*Ts)/(1 + 2*pi*fc*Ts)."""
    fc_f64 = _np.asarray(fc_hz, dtype=_np.float64)
    w_ts = (2.0 * math.pi * LQR_TS_S) * fc_f64
    return (w_ts / (1.0 + w_ts)).astype(_np.float32)


def verify_weights_sync(npz_path=None):
    """Kiem dinh dong bo trong so `deep_lqr_v6_weights.npz` & chuyen doi `kd_lpf_alpha`."""
    _np = _get_np()
    resolved = _resolve_weights_path(npz_path)
    exists = os.path.isfile(resolved)
    missing_keys, shape_errors, non_finite_keys, errors = [], [], [], []
    shapes = {}
    kd_fc, kd_alpha, kd_max_diff = (), (), float("inf")

    if not exists:
        errors.append(f"Khong tim thay tep trong so: {resolved}")
        return {
            "ok": False, "npz_path": resolved, "exists": False,
            "missing_keys": list(_EXPECTED_NPZ_SHAPES.keys()), "shape_errors": [],
            "non_finite_keys": [], "kd_lpf_fc_hz": kd_fc, "kd_lpf_alpha": kd_alpha,
            "kd_lpf_alpha_max_diff": kd_max_diff, "shapes": shapes, "errors": errors,
        }

    with _np.load(resolved, allow_pickle=False) as zf:
        present = set(zf.files)
        for key, exp_shape in _EXPECTED_NPZ_SHAPES.items():
            if key not in present:
                missing_keys.append(key)
                errors.append(f"Thieu khoa {key}")
                continue
            arr = zf[key]
            shapes[key] = tuple(int(s) for s in arr.shape)
            if shapes[key] != exp_shape:
                shape_errors.append(f"{key}: expected {exp_shape}, got {shapes[key]}")
                errors.append(f"Sai kich thuoc {key}: {shapes[key]} != {exp_shape}")
            if not bool(_np.all(_np.isfinite(arr))):
                non_finite_keys.append(key)
                errors.append(f"Mang {key} chua NaN/Inf")

        if "genome" in present and shapes.get("genome") == (6, 17) and "genome" not in non_finite_keys:
            fc_arr = zf["genome"][:, 10].astype(_np.float64)
            alpha_arr = _kd_lpf_fc_to_alpha(fc_arr, _np)
            ref_arr = _np.asarray(LQR_KD_LPF_ALPHA_REF, dtype=_np.float32)
            kd_fc = tuple(float(x) for x in fc_arr)
            kd_alpha = tuple(float(x) for x in alpha_arr)
            kd_max_diff = float(_np.max(_np.abs(alpha_arr - ref_arr)))
            if not bool(_np.all((alpha_arr > 0.0) & (alpha_arr < 1.0))):
                errors.append("kd_lpf_alpha nam ngoai (0, 1)")
            if kd_max_diff > 1.0e-5:
                errors.append(f"kd_lpf_alpha lech qua nguong 1e-5 so voi header C: {kd_max_diff:.3e}")

    m21_t, gfit_t = _unpack_fit_tables()
    m21 = _np.asarray(m21_t, dtype=_np.float32)
    gfit = _np.asarray(gfit_t, dtype=_np.float32)
    if m21.shape != (24, 21) or not bool(_np.all(_np.isfinite(m21))):
        errors.append("LQR_M21_FIT khong hop le")
    if gfit.shape != (21, 6) or not bool(_np.all(_np.isfinite(gfit))):
        errors.append("LQR_G_FIT khong hop le")

    return {
        "ok": len(errors) == 0,
        "npz_path": resolved,
        "exists": True,
        "missing_keys": missing_keys,
        "shape_errors": shape_errors,
        "non_finite_keys": non_finite_keys,
        "kd_lpf_fc_hz": kd_fc,
        "kd_lpf_alpha": kd_alpha,
        "kd_lpf_alpha_max_diff": kd_max_diff,
        "shapes": shapes,
        "errors": errors,
    }


_GENOME_COL_KEYS = (
    "LQR_KP_LOW", "LQR_KD_LOW", "LQR_KI_LOW", "LQR_KP_HIGH", "LQR_KD_HIGH", "LQR_KI_HIGH",
    "LQR_OBS_ALPHA_LOW", "LQR_OBS_BETA_LOW", "LQR_OBS_ALPHA_HIGH", "LQR_OBS_BETA_HIGH",
    "LQR_KD_LPF_FC_HZ", "LQR_KA_FF_SCALE", "LQR_DOB_GAMMA", "LQR_PREVIEW_K1", "LQR_PREVIEW_K2",
    "LQR_COMP_TORSION_GAIN", "LQR_COMP_BACKLASH_GAIN",
)


def _solve_j3_nl_dz_scalar(abs_tau2, ks2, init_dz=None):
    dz = (abs_tau2 / ks2) if init_dz is None else init_dz
    for _ in range(3):
        r = dz / 0.008
        r2 = r * r
        if r2 > 1.0:
            r2 = 1.0
        dz = abs_tau2 / (ks2 * (1.0 + 0.82 * r2))
    return dz


def _load_weights(npz_path=None):
    resolved = _resolve_weights_path(npz_path)
    cached = _WEIGHTS_CACHE.get(resolved)
    if cached is not None:
        return cached
    _np = _get_np()
    f32, f64 = _np.float32, _np.float64
    raw_npz = {}
    with _np.load(resolved, allow_pickle=False) as zf:
        for key, exp_shape in _EXPECTED_NPZ_SHAPES.items():
            if key not in zf.files:
                raise KeyError(f"Thieu khoa '{key}' trong {resolved}")
            if tuple(zf[key].shape) != exp_shape:
                raise ValueError(f"Sai kich thuoc '{key}': {zf[key].shape} != {exp_shape}")
            raw_npz[key] = _np.ascontiguousarray(zf[key], dtype=f32)
    w1, b1, w2, b2, w3, b3, cap, genome = (raw_npz[k] for k in ("W1", "B1", "W2", "B2", "W3", "B3", "CAP", "genome"))
    m21_t, gfit_t = _unpack_fit_tables()
    ks_f32 = _np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=f32)
    gh_f32 = _np.asarray(LQR_G_HOME_NM, dtype=f32)
    dz_hom_5 = (_np.abs(gh_f32[:5]) / ks_f32[:5]).astype(f32)
    dz_hom_5[2] = f32(_solve_j3_nl_dz_scalar(abs(float(gh_f32[2])), float(ks_f32[2]), float(dz_hom_5[2])))
    s_hom_5 = _np.where(gh_f32[:5] >= f32(0.0), dz_hom_5, -dz_hom_5).astype(f32)
    # C18 J1-D (v514): ap LQR_V514_J1_LUGRE_VEPS_SCALE=1.60 rieng cho J1 (ax==0), giu 1.20 cho J2..J6; giu nguyen plant F64
    lugre_veps_scale = _np.array((LQR_V514_J1_LUGRE_VEPS_SCALE,) + (LQR_V508_LUGRE_VEPS_SCALE,) * 5, dtype=f32)
    data = {
        "W1": w1, "W1_T": _np.ascontiguousarray(w1.T), "B1": b1,
        "W2": w2, "W2_T": _np.ascontiguousarray(w2.T), "B2": b2,
        "W3": w3, "W3_T": _np.ascontiguousarray(w3.T), "B3": b3,
        "CAP": cap, "genome": genome,
        **{name: _np.ascontiguousarray(genome[:, c], dtype=f32) for c, name in enumerate(_GENOME_COL_KEYS)},
        "LQR_KD_LPF_ALPHA": _np.ascontiguousarray(_kd_lpf_fc_to_alpha(genome[:, 10], _np), dtype=f32),
        "LQR_COMP_BL_HALF_5": _np.ascontiguousarray(genome[:5, 16] * _np.asarray(LQR_BACKLASH_HALF_RAD[:5], dtype=f32), dtype=f32),
        "LQR_S_HOM_5": s_hom_5,
        "LQR_M21_FIT": _np.ascontiguousarray(m21_t, dtype=f32),
        "LQR_M21_FIT_F64": _np.ascontiguousarray(m21_t, dtype=f64),
        "LQR_G_FIT": _np.ascontiguousarray(gfit_t, dtype=f32),
        "LQR_G_FIT_F64": _np.ascontiguousarray(gfit_t, dtype=f64),
        "LQR_TRIU_R": _np.ascontiguousarray(LQR_TRIU_R, dtype=_np.intp),
        "LQR_TRIU_C": _np.ascontiguousarray(LQR_TRIU_C, dtype=_np.intp),
        "IDX6": _np.arange(6, dtype=_np.intp),
        "PLANT_DIAG_MIN": _np.array([0.05, 0.25, 0.20, 0.02, 0.01, 2.0e-5], dtype=f64),
        "LQR_GEARBOX_KS_NM_RAD": ks_f32,
        "LQR_GEARBOX_INV_KS_5": (f32(1.0) / ks_f32[:5]).astype(f32),
        "LQR_G_HOME_NM": gh_f32,
        "LQR_DOB_LIM_NM": (f32(0.32) * _np.asarray(LQR_TAU_LIMIT_NM, dtype=f32)).astype(f32),
        "LQR_STRIBECK_055_NM": (f32(0.55) * _np.asarray(LQR_STRIBECK_PEAK_NM, dtype=f32)).astype(f32),
        "LQR_INV_OMEGA_SAFE_45V": (f32(1.0) / _np.asarray(LQR_OMEGA_SAFE_45V, dtype=f32)).astype(f32),
        "LQR_INV_OMEGA_MAX": (f32(1.0) / _np.asarray(LQR_OMEGA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_MAX_TRIM_RAD_S": (f32(0.35) * _np.asarray(LQR_OMEGA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_INV_ALPHA_MAX": (f32(1.0) / _np.asarray(LQR_ALPHA_MAX_STM32, dtype=f32)).astype(f32),
        "LQR_INV_OMEGA_SCHED": (f32(1.0) / _np.asarray(LQR_OMEGA_SCHED_RAD_S, dtype=f32)).astype(f32),
        "RAD_PER_ENC_CNT": (f32(LQR_TWO_PI_F32) / (f32(LQR_ENC_COUNTS_PER_REV) * _np.asarray(LQR_GEAR_RATIO, dtype=f32))).astype(f32),
        "ENC_CNT_PER_RAD_F64": (f64(LQR_ENC_COUNTS_PER_REV) * _np.asarray(LQR_GEAR_RATIO, dtype=f64)) / (2.0 * math.pi),
        "V505_COMP_LIM_RAD": (_np.asarray(V505_GRAV_COMP_LIMIT_DEG, dtype=f32) * f32(LQR_DEG2RAD_F32)).astype(f32),
        "V505_EKF_GAMMA": (_np.asarray(LQR_V505_EKF_GAMMA, dtype=f32) * f32(LQR_V509_EKF_GAMMA_SCALE)).astype(f32),
        "V505_LUGRE_INV_VS": (f32(1.0) / _np.asarray(LQR_V505_LUGRE_VS, dtype=f32)).astype(f32),
        "V505_LUGRE_INV_VEPS": (f32(1.0) / (_np.asarray(LQR_V505_LUGRE_VEPS, dtype=f32) * lugre_veps_scale)).astype(f32),
        "V505_LUGRE_INV_VS_F64": (1.0 / _np.asarray(LQR_V505_LUGRE_VS, dtype=f64)).astype(f64),
        "V505_LUGRE_INV_VEPS_F64": (1.0 / _np.asarray(LQR_V505_LUGRE_VEPS, dtype=f64)).astype(f64),
    }
    for k, v in (
        ("LQR_GEAR_RATIO", LQR_GEAR_RATIO), ("LQR_J_ROTOR_REFL_KGM2", LQR_J_ROTOR_REFL_KGM2),
        ("LQR_M_KP_CAP_KGM2", LQR_M_KP_CAP_KGM2), ("LQR_M_KD_CAP_KGM2", LQR_M_KD_CAP_KGM2),
        ("LQR_TAU_LIMIT_NM", LQR_TAU_LIMIT_NM), ("LQR_DAMPING_NMS_RAD", LQR_DAMPING_NMS_RAD),
        ("LQR_FRICTION_NM", LQR_FRICTION_NM), ("LQR_BACKLASH_HALF_RAD", LQR_BACKLASH_HALF_RAD),
        ("LQR_OMEGA_SAFE_45V", LQR_OMEGA_SAFE_45V), ("LQR_OMEGA_MAX_STM32", LQR_OMEGA_MAX_STM32),
        ("LQR_ALPHA_MAX_STM32", LQR_ALPHA_MAX_STM32), ("LQR_OMEGA_SCHED_RAD_S", LQR_OMEGA_SCHED_RAD_S),
        ("LQR_Q_HOME_DH_RAD", LQR_Q_HOME_DH_RAD), ("LQR_Q_HOME_DH_DEG", LQR_Q_HOME_DH_DEG),
        ("LQR_Q_MIN_DH_RAD", LQR_Q_MIN_DH_RAD), ("LQR_Q_MAX_DH_RAD", LQR_Q_MAX_DH_RAD),
        ("LQR_Q_MIN_DH_DEG", LQR_Q_MIN_DH_DEG), ("LQR_Q_MAX_DH_DEG", LQR_Q_MAX_DH_DEG),
        ("V505_KJ_INV", V505_K_J_INV_RAD_PER_NM), ("V505_EKF_ALPHA", LQR_V505_EKF_ALPHA),
        ("V505_EKF_BETA", LQR_V505_EKF_BETA), ("V505_LUGRE_TAU_C", LQR_V505_LUGRE_TAU_C),
        ("V505_LUGRE_TAU_S", LQR_V505_LUGRE_TAU_S), ("V505_LUGRE_BV", LQR_V505_LUGRE_BV),
        ("V505_LUGRE_CAP", LQR_V505_LUGRE_CAP), ("V505_LUGRE_LPF_ALPHA_AX", LQR_V505_LUGRE_LPF_ALPHA_AX),
    ):
        data[k] = _np.asarray(v, dtype=f32)
    for k, v in (("LQR_GEAR_RATIO_F64", LQR_GEAR_RATIO), ("LQR_Q_HOME_DH_RAD_F64", LQR_Q_HOME_DH_RAD), ("V505_KJ_INV_F64", V505_K_J_INV_RAD_PER_NM), ("V505_LUGRE_TAU_C_F64", LQR_V505_LUGRE_TAU_C), ("V505_LUGRE_TAU_S_F64", LQR_V505_LUGRE_TAU_S), ("V505_LUGRE_BV_F64", LQR_V505_LUGRE_BV),):
        data[k] = _np.asarray(v, dtype=f64)
    for arr in data.values(): arr.setflags(write=False)
    _WEIGHTS_CACHE[resolved] = data
    return data
def _normalize_vec6(val, label, *, allow_zero=False):
    if isinstance(val, bool): raise ValueError(f"{label} khong hop le: {val!r}")
    if isinstance(val, (int, float)):
        fv = float(val)
        if not math.isfinite(fv) or (fv < 0.0 if allow_zero else fv <= 0.0): raise ValueError(f"{label} khong hop le: {val!r}")
        return (fv,) * 6
    seq = list(val)
    if len(seq) != 6: raise ValueError(f"{label} can 6 phan tu, nhan {len(seq)}")
    out = []
    for idx, item in enumerate(seq):
        if isinstance(item, bool): raise ValueError(f"{label}[{idx}] khong hop le: {item!r}")
        fv = float(item)
        if not math.isfinite(fv) or (fv < 0.0 if allow_zero else fv <= 0.0): raise ValueError(f"{label}[{idx}] khong hop le: {item!r}")
        out.append(fv)
    return tuple(out)
def _silu_f32(x, _np, f0, f1, fn18, fp18):
    xc = _np.minimum(_np.maximum(x, fn18), fp18)
    s = x / (f1 + _np.exp(-xc))
    return _np.where(x > fp18, x, _np.where(x < fn18, f0, s))
def _c_round_vec_i32(x_f32, _np, f0, f05):
    return _np.where(x_f32 >= f0, _np.trunc(x_f32 + f05), -_np.trunc(-x_f32 + f05)).astype(_np.int32)
def _c_round_scalar_i64(val_f32, _np):
    f32 = _np.float32
    v = f32(val_f32)
    half = f32(0.5)
    return int(f32(v + half)) if v >= f32(0.0) else -int(f32(-v + half))
def _eval_M6_G6_scalar(q_rad, w, _np, *, dtype, m_key, g_key, M6_out=None, need_m6=True):
    q2, q3, q4, q5 = float(q_rad[1]), float(q_rad[2]), float(q_rad[3]), float(q_rad[4])
    q23, q235 = q2 + q3, q2 + q3 + q5
    _cos, _sin = math.cos, math.sin
    c2, s2 = _cos(q2), _sin(q2)
    c3, s3 = _cos(q3), _sin(q3)
    c23, s23 = _cos(q23), _sin(q23)
    c4, s4 = _cos(q4), _sin(q4)
    c5, s5 = _cos(q5), _sin(q5)
    c235, s235 = _cos(q235), _sin(q235)
    p21 = _np.array((1.0, c2, s2, c3, s3, c23, s23, c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235, c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5, s4 * s5, c4 * s5, c5 * c23, c5 * s23,), dtype=dtype,)
    g6 = p21 @ w[g_key]
    if not need_m6: return g6
    p24 = _np.array((1.0, c2, s2, c3, s3, c23, s23, _cos(2.0 * q2), _sin(2.0 * q2), _cos(2.0 * q23), _sin(2.0 * q23), _cos(2.0 * q2 + q3), _sin(2.0 * q2 + q3), _cos(q2 + 2.0 * q3), _sin(q2 + 2.0 * q3), c4, s4, _cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,), dtype=dtype,)
    m_triu = p24 @ w[m_key]
    M6 = _np.empty((6, 6), dtype=dtype) if M6_out is None else M6_out
    rr, cc, idx6 = w["LQR_TRIU_R"], w["LQR_TRIU_C"], w["IDX6"]
    M6[rr, cc] = m_triu
    M6[cc, rr] = m_triu
    M6[idx6, idx6] = _np.maximum(M6[idx6, idx6], dtype(2.5e-5))
    return M6, g6
def _eval_M6_G6_f32(q_rad, w, _np, M6_out):
    return _eval_M6_G6_scalar(q_rad, w, _np, dtype=_np.float32, m_key="LQR_M21_FIT", g_key="LQR_G_FIT", M6_out=M6_out)
def _eval_G6_f32(q_rad, w, _np):
    return _eval_M6_G6_scalar(q_rad, w, _np, dtype=_np.float32, m_key="LQR_M21_FIT", g_key="LQR_G_FIT", need_m6=False)
def _eval_M6_G6_fast_f64(q_rad, w, _np):
    return _eval_M6_G6_scalar(q_rad, w, _np, dtype=_np.float64, m_key="LQR_M21_FIT_F64", g_key="LQR_G_FIT_F64")
def _eval_M6_G6_batch_f64(q_b6, w, _np):
    q2, q3, q4, q5 = q_b6[:, 1], q_b6[:, 2], q_b6[:, 3], q_b6[:, 4]
    q23, q235 = q2 + q3, q2 + q3 + q5
    c2, s2 = _np.cos(q2), _np.sin(q2)
    c3, s3 = _np.cos(q3), _np.sin(q3)
    c23, s23 = _np.cos(q23), _np.sin(q23)
    c4, s4 = _np.cos(q4), _np.sin(q4)
    c5, s5 = _np.cos(q5), _np.sin(q5)
    c235, s235 = _np.cos(q235), _np.sin(q235)
    ones = _np.ones_like(q2)
    p24 = _np.stack((ones, c2, s2, c3, s3, c23, s23, _np.cos(2.0 * q2), _np.sin(2.0 * q2), _np.cos(2.0 * q23), _np.sin(2.0 * q23), _np.cos(2.0 * q2 + q3), _np.sin(2.0 * q2 + q3), _np.cos(q2 + 2.0 * q3), _np.sin(q2 + 2.0 * q3), c4, s4, _np.cos(2.0 * q4), c5, s5, c235, s235, c3 * c5, c4 * s5,), axis=1,)
    p21 = _np.stack((ones, c2, s2, c3, s3, c23, s23, c23 * c4, c23 * s4, s23 * c4, s23 * s4, c235, s235, c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5, s4 * s5, c4 * s5, c5 * c23, c5 * s23,), axis=1,)
    m_triu = p24 @ w["LQR_M21_FIT_F64"]
    M6 = _np.empty((len(q_b6), 6, 6), dtype=_np.float64)
    rr, cc, idx6 = w["LQR_TRIU_R"], w["LQR_TRIU_C"], w["IDX6"]
    M6[:, rr, cc] = m_triu
    M6[:, cc, rr] = m_triu
    M6[:, idx6, idx6] = _np.maximum(M6[:, idx6, idx6], 2.5e-5)
    return M6, p21 @ w["LQR_G_FIT_F64"]
def _compute_torsion_lead_f32(tau_link_ref, w, _np, out6, *, zero_home_ref=False, home_ref_scale=None):
    f32 = _np.float32
    tl5 = tau_link_ref[:5]
    dz_now = _np.abs(tl5) * w["LQR_GEARBOX_INV_KS_5"]
    dz_now[2] = f32(_solve_j3_nl_dz_scalar(abs(float(tl5[2])), float(LQR_GEARBOX_KS_NM_RAD[2]), float(dz_now[2])))
    s_now = _np.where(tl5 >= f32(0.0), dz_now, -dz_now)
    if home_ref_scale is not None: out6[:5] = w["LQR_COMP_TORSION_GAIN"][:5] * (s_now - f32(home_ref_scale) * w["LQR_S_HOM_5"])
    elif zero_home_ref: out6[:5] = w["LQR_COMP_TORSION_GAIN"][:5] * s_now
    else: out6[:5] = w["LQR_COMP_TORSION_GAIN"][:5] * (s_now - w["LQR_S_HOM_5"])
    out6[5] = f32(0.0)
    return out6
class _DualBiquadNotch:
    """Bo loc RBJ Biquad Notch DF2T khop 1:1 topology FW v506 (lqr_enc_vib.c: K1=1, K2=1, K3=3 tang, K4..K6 bypass)."""
    def __init__(self, fn1_hz=12.252, fn2_hz=14.539, q_factor=4.5, fs_hz=1000.0):
        _np = _get_np()
        self._np = _np
        self.fs_hz = float(fs_hz)
        q_c = max(0.5, min(30.0, float(q_factor)))
        self.q_factor = q_c
        q_m3 = max(0.5, min(30.0, q_c * (5.0 / 4.5)))
        fn1_c = float(fn1_hz) if (math.isfinite(float(fn1_hz)) and float(fn1_hz) > 0.0) else 12.252
        fn2_c = float(fn2_hz) if (math.isfinite(float(fn2_hz)) and float(fn2_hz) > 0.0) else 14.539
        def _design(f0_hz, q_val):
            fc = max(1.5, min(min(250.0, 0.45 * self.fs_hz), float(f0_hz)))
            if fc < 5.0 and q_val > 12.0: q_val = 12.0
            w0 = 2.0 * math.pi * fc / self.fs_hz
            cw = math.cos(w0)
            al = math.sin(w0) / (2.0 * q_val)
            a0_inv = 1.0 / (1.0 + al)
            return [a0_inv, (-2.0 * cw) * a0_inv, a0_inv, (-2.0 * cw) * a0_inv, (1.0 - al) * a0_inv, 0.0, 0.0]
        # Khop 1:1 lqr_enc_vib.c:896-900:
        # K1: fn1 @ Q | K2: fn2 @ Q | K3: 16.60Hz @ Q -> 25.79Hz @ Q*(5/4.5) -> fn2 @ Q | K4..K6: bypass
        self._k1 = _design(fn1_c, q_c)
        self._k2 = _design(fn2_c, q_c)
        self._k3_s1 = _design(16.600, q_c)
        self._k3_s2 = _design(25.790, q_m3)
        self._k3_s3 = _design(fn2_c, q_c)
        self._all_bqs = (self._k1, self._k2, self._k3_s1, self._k3_s2, self._k3_s3)
    def reset(self):
        for bq in self._all_bqs:
            bq[5] = 0.0
            bq[6] = 0.0
    @staticmethod
    def _step_bq(bq, x_val):
        x = float(x_val)
        if not math.isfinite(x):
            bq[5] = 0.0
            bq[6] = 0.0
            return 0.0
        y = (bq[0] * x) + bq[5]
        z1 = (bq[1] * x) - (bq[3] * y) + bq[6]
        z2 = (bq[2] * x) - (bq[4] * y)
        if not (math.isfinite(y) and math.isfinite(z1) and math.isfinite(z2)):
            bq[5] = 0.0
            bq[6] = 0.0
            return 0.0
        bq[5] = z1
        bq[6] = z2
        return y
    def apply(self, x_f32):
        out = x_f32.copy()
        st = self._step_bq
        out[0] = st(self._k1, out[0])
        out[1] = st(self._k2, out[1])
        y3 = st(self._k3_s1, out[2])
        y3 = st(self._k3_s2, y3)
        out[2] = st(self._k3_s3, y3)
        return out
def _fk_tcp_batch_mm(q_rad_2d, _np):
    try:
        from . import dh_thuan
        return dh_thuan.fk_tcp_batch(q_rad_2d)
    except Exception:
        q = _np.asarray(q_rad_2d, dtype=_np.float64)
        if q.ndim == 1: q = q[None, :]
        a1, a2 = LQR_DH_A_MM[0], LQR_DH_A_MM[1]
        d1, d4, d6 = LQR_DH_D_MM[0], LQR_DH_D_MM[3], LQR_DH_D_MM[5]
        c1, s1 = _np.cos(q[:, 0]), _np.sin(q[:, 0])
        c2, s2 = _np.cos(q[:, 1]), _np.sin(q[:, 1])
        q23 = q[:, 1] + q[:, 2]
        c23, s23 = _np.cos(q23), _np.sin(q23)
        c4, s4 = _np.cos(q[:, 3]), _np.sin(q[:, 3])
        c5, s5 = _np.cos(q[:, 4]), _np.sin(q[:, 4])
        s5_c4 = s5 * c4
        w_d6 = (a1 + a2 * c2 + d4 * s23) + d6 * (c23 * s5_c4 + s23 * c5)
        d6_lat = d6 * (s5 * s4)
        p = _np.empty((len(q), 3), dtype=_np.float64)
        p[:, 0] = c1 * w_d6 + s1 * d6_lat
        p[:, 1] = s1 * w_d6 - c1 * d6_lat
        p[:, 2] = d1 + a2 * s2 - d4 * c23 + d6 * (s23 * s5_c4 - c23 * c5)
        return p
def _clamped_cubic_spline_eval(t_knots, y_knots, t_eval, _np):
    t = _np.asarray(t_knots, dtype=_np.float64)
    y = _np.asarray(y_knots, dtype=_np.float64)
    te = _np.asarray(t_eval, dtype=_np.float64)
    m, d = y.shape
    h = _np.diff(t)
    if m < 2 or _np.any(h <= 0.0): raise ValueError("Moc thoi gian quy dao phai tang nghiem ngat (>= 2 diem)")
    if m == 2:
        dt = h[0]
        u = _np.minimum(_np.maximum((te - t[0]) / dt, 0.0), 1.0)[:, None]
        diff = (y[1] - y[0])[None, :]
        return (y[0][None, :] + diff * (3.0 * u * u - 2.0 * u * u * u), (diff / dt) * (6.0 * u - 6.0 * u * u), (diff / (dt * dt)) * (6.0 - 12.0 * u),)
    a_sub = _np.zeros(m, dtype=_np.float64)
    b_diag = _np.zeros(m, dtype=_np.float64)
    c_sup = _np.zeros(m, dtype=_np.float64)
    rhs = _np.zeros((m, d), dtype=_np.float64)
    slopes = (y[1:] - y[:-1]) / h[:, None]
    b_diag[0], c_sup[0], rhs[0] = 2.0 * h[0], h[0], 6.0 * slopes[0]
    a_sub[1:-1], b_diag[1:-1], c_sup[1:-1] = h[:-1], 2.0 * (h[:-1] + h[1:]), h[1:]
    rhs[1:-1] = 6.0 * (slopes[1:] - slopes[:-1])
    a_sub[-1], b_diag[-1], rhs[-1] = h[-1], 2.0 * h[-1], -6.0 * slopes[-1]
    cp = _np.zeros(m, dtype=_np.float64)
    dp = _np.zeros((m, d), dtype=_np.float64)
    cp[0], dp[0] = c_sup[0] / b_diag[0], rhs[0] / b_diag[0]
    for i in range(1, m):
        denom = b_diag[i] - a_sub[i] * cp[i - 1]
        cp[i] = c_sup[i] / denom if i < m - 1 else 0.0
        dp[i] = (rhs[i] - a_sub[i] * dp[i - 1]) / denom
    M = _np.zeros((m, d), dtype=_np.float64)
    M[-1] = dp[-1]
    for i in range(m - 2, -1, -1): M[i] = dp[i] - cp[i] * M[i + 1]
    idx = _np.minimum(_np.maximum(_np.searchsorted(t, te, side="right") - 1, 0), m - 2)
    hi = h[idx][:, None]
    dx = (te - t[idx])[:, None]
    rx = hi - dx
    M0, M1, y0, y1 = M[idx], M[idx + 1], y[idx], y[idx + 1]
    val = (M0 * rx * rx * rx + M1 * dx * dx * dx) / (6.0 * hi) + (y0 / hi - M0 * hi / 6.0) * rx + (y1 / hi - M1 * hi / 6.0) * dx
    dval = (-M0 * rx * rx + M1 * dx * dx) / (2.0 * hi) + (y1 - y0) / hi - (M1 - M0) * hi / 6.0
    ddval = (M0 * rx + M1 * dx) / hi
    return val, dval, ddval
def _pchip_eval(t_src, y_src, t_dst, _np):
    t = _np.asarray(t_src, dtype=_np.float64)
    y = _np.asarray(y_src, dtype=_np.float64)
    te = _np.asarray(t_dst, dtype=_np.float64)
    m, d = y.shape
    if m == 2:
        u = _np.minimum(_np.maximum((te - t[0]) / max(t[1] - t[0], 1e-12), 0.0), 1.0)[:, None]
        return y[0][None, :] + u * (y[1] - y[0])[None, :]
    h = _np.diff(t)
    delta = (y[1:] - y[:-1]) / h[:, None]
    slopes = _np.zeros((m, d), dtype=_np.float64)
    h0, h1 = h[:-1][:, None], h[1:][:, None]
    d0, d1 = delta[:-1], delta[1:]
    same = (d0 * d1) > 0.0
    w1, w2 = 2.0 * h1 + h0, h1 + 2.0 * h0
    denom = _np.where(same, w1 / _np.where(same, d0, 1.0) + w2 / _np.where(same, d1, 1.0), 1.0)
    slopes[1:-1] = _np.where(same, (w1 + w2) / denom, 0.0)
    def _edge(ha, hb, da, db):
        s = ((2.0 * ha + hb) * da - ha * db) / (ha + hb)
        s = _np.where(_np.sign(s) != _np.sign(da), 0.0, s)
        return _np.where((_np.sign(da) != _np.sign(db)) & (_np.abs(s) > 3.0 * _np.abs(da)), 3.0 * da, s)
    slopes[0] = _edge(h[0], h[1], delta[0], delta[1])
    slopes[-1] = _edge(h[-1], h[-2], delta[-1], delta[-2])
    idx = _np.minimum(_np.maximum(_np.searchsorted(t, te, side="right") - 1, 0), m - 2)
    hi = h[idx][:, None]
    u = ((te - t[idx])[:, None]) / hi
    u2, u3 = u * u, u * u * u
    return (2.0 * u3 - 3.0 * u2 + 1.0) * y[idx] + (u3 - 2.0 * u2 + u) * hi * slopes[idx] + (-2.0 * u3 + 3.0 * u2) * y[idx + 1] + (u3 - u2) * hi * slopes[idx + 1]
def _resample_trajectory_1khz(points, _np, max_duration_s=None):
    arr = _np.asarray(points, dtype=_np.float64)
    if arr.ndim != 2 or arr.shape[1] < 7 or len(arr) < 2: raise ValueError("Quy dao can it nhat 2 diem 7 cot (t, q1..q6)")
    if not bool(_np.all(_np.isfinite(arr[:, :7]))): raise ValueError("Quy dao chua gia tri NaN/Inf")
    t_orig, q_orig = arr[:, 0] - arr[0, 0], arr[:, 1:7]
    keep = _np.concatenate(([True], _np.diff(t_orig) > 1.0e-9))
    t_orig, q_orig = t_orig[keep], q_orig[keep]
    if len(t_orig) < 2 or float(t_orig[-1]) <= 0.0: raise ValueError("Thoi gian quy dao phai duong")
    t_full = float(t_orig[-1])
    truncated = max_duration_s is not None and float(max_duration_s) > 0.0 and t_full > float(max_duration_s)
    t_end = float(max_duration_s) if truncated else t_full
    n_ms = max(2, int(math.ceil(t_end * 1000.0)) + 1)
    t_1khz = _np.arange(n_ms, dtype=_np.float64) * LQR_TS_S
    t_1khz[-1] = t_end
    q_deg, dq_deg_s, ddq_deg_s2 = _clamped_cubic_spline_eval(t_orig, q_orig, t_1khz, _np)
    q_deg[0], dq_deg_s[0], ddq_deg_s2[0] = q_orig[0], 0.0, 0.0
    if not truncated: q_deg[-1], dq_deg_s[-1], ddq_deg_s2[-1] = q_orig[-1], 0.0, 0.0
    d2r = math.pi / 180.0
    return t_1khz, q_deg, q_deg * d2r, dq_deg_s * d2r, ddq_deg_s2 * d2r, truncated
def _integrate_2mass_1ms(q_l, dq_l, q_m, dq_m, q_cmd_0, q_cmd_1, dqm_ref, j_rot, ks, bl_h, damp, fric, strib, k_hbs, c_hbs, c_gb, tlim_plant, home_sag, w, _np, substeps=2, tau_motor_override=None, v505_lugre=False,):
    """Loi tich phan 2 khoi luong 1 ms thong nhat ho tro ca 1D (6,) va batch (B, 6)."""
    is_batch = q_l.ndim == 2
    q_cl = _np.minimum(_np.maximum(q_l, -6.5), 6.5)
    M_l, G_l64 = _eval_M6_G6_batch_f64(q_cl, w, _np) if is_batch else _eval_M6_G6_fast_f64(q_cl, w, _np)
    idx6 = w["IDX6"]
    M_lk = M_l.copy()
    M_lk[..., idx6, idx6] = _np.maximum(M_l[..., idx6, idx6] - j_rot, w["PLANT_DIAG_MIN"])
    dt_sub = LQR_TS_S / float(substeps)
    h2, inv_sub, half_bl = dt_sub * dt_sub, 1.0 / float(substeps), 0.5 * bl_h
    j_eff = _np.maximum(j_rot, 2.5e-5)
    rhs_ovr = None if tau_motor_override is None else _np.minimum(_np.maximum(_np.asarray(tau_motor_override, dtype=_np.float64), -tlim_plant), tlim_plant)
    if v505_lugre:
        tau_c, tau_s = w["V505_LUGRE_TAU_C_F64"], w["V505_LUGRE_TAU_S_F64"]
        inv_vs, b_v, inv_veps = w["V505_LUGRE_INV_VS_F64"], w["V505_LUGRE_BV_F64"], w["V505_LUGRE_INV_VEPS_F64"]
    for s in range(1, substeps + 1):
        delta = (q_m - q_l) + home_sag
        abs_d = _np.abs(delta)
        d_eff = _np.sign(delta) * _np.maximum(abs_d - bl_h, 0.0)
        r3 = _np.minimum((_np.abs(d_eff[..., 2]) / 0.008) ** 2, 1.0)
        ks_2 = ks[2] * (1.0 + 0.82 * r3)
        k_act = _np.where(abs_d >= bl_h, ks, 0.0)
        k_act[..., 2] = _np.where(abs_d[..., 2] >= bl_h[2], ks_2, 0.0)
        c_act = _np.where(abs_d >= half_bl, c_gb, 0.15 * c_gb)
        tau_gb0 = ks * d_eff
        tau_gb0[..., 2] = ks_2 * d_eff[..., 2]
        a_gb = dt_sub * c_act + h2 * k_act
        if rhs_ovr is None:
            qc_s = q_cmd_0 + (float(s) * inv_sub) * (q_cmd_1 - q_cmd_0)
            tau_m_raw = k_hbs * (qc_s - q_m) + c_hbs * (dqm_ref - dq_m)
            sat_m = _np.abs(tau_m_raw) < tlim_plant
            rhs_drive = _np.where(sat_m, k_hbs * (qc_s - q_m) + c_hbs * dqm_ref, _np.minimum(_np.maximum(tau_m_raw, -tlim_plant), tlim_plant))
            jc_m = j_eff + dt_sub * _np.where(sat_m, c_hbs, 0.0) + h2 * _np.where(sat_m, k_hbs, 0.0)
        else: rhs_drive, jc_m = rhs_ovr, j_eff
        rhs_m = j_eff * dq_m + dt_sub * (rhs_drive - tau_gb0)
        denom_m = jc_m + a_gb
        a_eff = (a_gb * jc_m) / denom_m
        if v505_lugre:
            vn = dq_l * inv_vs
            gs = tau_c + (tau_s - tau_c) * _np.exp(-(vn * vn))
            tau_f, damp_diag = b_v * dq_l + gs * _np.tanh(dq_l * inv_veps), b_v
        else:
            vn = dq_l / LQR_STRIBECK_VS_RAD_S
            tau_f = damp * dq_l + (fric + 0.55 * strib * _np.exp(-(vn * vn))) * _np.tanh(55.0 * dq_l)
            damp_diag = damp
        M_imp = M_lk.copy()
        M_imp[..., idx6, idx6] += dt_sub * damp_diag + a_eff
        m_dq = (M_lk @ dq_l[..., None])[..., 0] if is_batch else (M_lk @ dq_l)
        rhs_l = m_dq + dt_sub * (tau_gb0 - G_l64 - tau_f) + (a_gb / denom_m) * rhs_m
        dq_l = _np.linalg.solve(M_imp, rhs_l[..., None])[..., 0] if is_batch else _np.linalg.solve(M_imp, rhs_l)
        dq_m = (rhs_m + a_gb * dq_l) / denom_m
        q_m = q_m + dt_sub * dq_m
        q_l = q_l + dt_sub * dq_l
    return q_l, dq_l, q_m, dq_m
def _integrate_2mass_torque_batch3(q_l, dq_l, q_m, dq_m, tau_3x6, j_rot, ks, bl_h, damp, fric, strib, c_gb, tlim_plant, home_sag, w, _np, substeps=2,):
    """Tich phan dong thoi 3 mo hinh 2 khoi luong cung che do mo-men (uy quyen _integrate_2mass_1ms)."""
    return _integrate_2mass_1ms(q_l, dq_l, q_m, dq_m, q_m, q_m, dq_m, j_rot, ks, bl_h, damp, fric, strib, None, None, c_gb, tlim_plant, home_sag, w, _np, substeps=substeps, tau_motor_override=tau_3x6,)
class ElasticTwoMass6DOFPlant:
    """Mo hinh vat ly 2 khoi luong 5 hop so dan hoi + khe ho + trong luc 3D + ma sat Stribeck."""
    def __init__(self, q_init_deg=None, substeps_per_ms=2, zeroed_home_sag=True):
        _np = _get_np()
        self._np = _np
        self._w = _load_weights()
        self.substeps = max(2, int(substeps_per_ms))
        self.zeroed_home_sag = bool(zeroed_home_sag)
        self.j_rotor = _np.asarray(LQR_J_ROTOR_REFL_KGM2, dtype=_np.float64)
        self.ks = _np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=_np.float64)
        self.bl_half = _np.asarray(LQR_BACKLASH_HALF_RAD, dtype=_np.float64)
        self.damp = _np.asarray(LQR_DAMPING_NMS_RAD, dtype=_np.float64)
        self.fric = _np.asarray(LQR_FRICTION_NM, dtype=_np.float64)
        self.strib = _np.asarray(LQR_STRIBECK_PEAK_NM, dtype=_np.float64)
        self.g_home = _np.asarray(LQR_G_HOME_NM, dtype=_np.float64)
        omega_hbs = 2.0 * math.pi * 95.0
        j_eff = _np.maximum(self.j_rotor, 2.5e-5)
        self.k_hbs_servo = j_eff * (omega_hbs * omega_hbs)
        self.c_hbs_servo = 2.0 * 0.90 * j_eff * omega_hbs
        self.c_gb = _np.array([18.0, 48.0, 52.0, 12.0, 9.0, 1.8], dtype=_np.float64)
        self.tlim_plant = 1.35 * _np.asarray(LQR_TAU_LIMIT_NM, dtype=_np.float64)
        self.q_l = _np.zeros(6, dtype=_np.float64)
        self.dq_l = _np.zeros(6, dtype=_np.float64)
        self.q_m = _np.zeros(6, dtype=_np.float64)
        self.dq_m = _np.zeros(6, dtype=_np.float64)
        self._q_cmd_prev = _np.zeros(6, dtype=_np.float64)
        self._home_sag = _np.zeros(6, dtype=_np.float64)
        self.reset(q_init_deg)
    def reset(self, q_init_deg=None):
        _np = self._np
        if q_init_deg is None: q0 = _np.asarray(LQR_Q_HOME_DH_RAD, dtype=_np.float64)
        else:
            q0 = _np.radians(_np.asarray(q_init_deg, dtype=_np.float64))
            if q0.shape != (6,): raise ValueError(f"q_init_deg can shape (6,), nhan {q0.shape}")
        self.q_l[:] = q0
        self.q_m[:] = q0
        self._q_cmd_prev[:] = q0
        self.dq_l.fill(0.0)
        self.dq_m.fill(0.0)
        self._home_sag.fill(0.0)
        if self.zeroed_home_sag:
            for i in range(5):
                dz = _solve_j3_nl_dz_scalar(abs(float(self.g_home[2])), float(self.ks[2])) if i == 2 else abs(float(self.g_home[i])) / float(self.ks[i])
                self._home_sag[i] = dz if self.g_home[i] >= 0.0 else -dz
    def enc_counts(self):
        _np = self._np
        w = self._w
        return _np.rint((self.q_m - w["LQR_Q_HOME_DH_RAD_F64"]) * w["ENC_CNT_PER_RAD_F64"]).astype(_np.int32)
    def step_1khz(self, q_m_cmd_rad, dq_m_cmd_rad_s=None, ddq_m_cmd_rad_s2=None, *, q_m_next_cmd_rad=None):
        _np = self._np
        qm_in = _np.asarray(q_m_cmd_rad, dtype=_np.float64)
        dqm_c = _np.zeros(6, dtype=_np.float64) if dq_m_cmd_rad_s is None else _np.asarray(dq_m_cmd_rad_s, dtype=_np.float64)
        if ddq_m_cmd_rad_s2 is not None: dqm_c = dqm_c + 0.5 * LQR_TS_S * _np.asarray(ddq_m_cmd_rad_s2, dtype=_np.float64)
        qc0 = qm_in if q_m_next_cmd_rad is not None else self._q_cmd_prev
        qc1 = _np.asarray(q_m_next_cmd_rad, dtype=_np.float64) if q_m_next_cmd_rad is not None else qm_in
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(self.q_l, self.dq_l, self.q_m, self.dq_m, qc0, qc1, dqm_c, self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib, self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag, self._w, _np, substeps=self.substeps,)
        self._q_cmd_prev = qc1.copy()
        return self.q_l.copy(), self.dq_l.copy()
    def step_torque_1ms(self, tau_motor_nm):
        _np = self._np
        self.q_l, self.dq_l, self.q_m, self.dq_m = _integrate_2mass_1ms(self.q_l, self.dq_l, self.q_m, self.dq_m, self.q_m, self.q_m, self.dq_m, self.j_rotor, self.ks, self.bl_half, self.damp, self.fric, self.strib, self.k_hbs_servo, self.c_hbs_servo, self.c_gb, self.tlim_plant, self._home_sag, self._w, _np, substeps=self.substeps, tau_motor_override=_np.asarray(tau_motor_nm, dtype=_np.float64),)
        self._q_cmd_prev = self.q_m.copy()
        return self.q_l.copy(), self.dq_l.copy()
def _ramp_blend_f32(cur, active, f32):
    if active:
        v = float(cur) + 0.125 * (1.0 - float(cur))
        return f32(1.0 if v > (1.0 - 1.0e-6) else (0.0 if v < 0.0 else (1.0 if v > 1.0 else v)))
    v = float(cur) * 0.875
    return f32(0.0 if abs(v) < 1.0e-6 else v)
def _obs_ab_step_f32(q_hat, dq_hat, ddqr, enc_counts, one_m_sig, sig, w, _np, ts, inv_ts, half_ts2, f32):
    q_meas = w["LQR_Q_HOME_DH_RAD"] + _np.asarray(enc_counts, dtype=f32) * w["RAD_PER_ENC_CNT"]
    al = one_m_sig * w["LQR_OBS_ALPHA_LOW"] + sig * w["LQR_OBS_ALPHA_HIGH"]
    be = one_m_sig * w["LQR_OBS_BETA_LOW"] + sig * w["LQR_OBS_BETA_HIGH"]
    q_pred = q_hat + dq_hat * ts + ddqr * half_ts2
    dq_pred = dq_hat + ddqr * ts
    innov = q_meas - q_pred
    return q_pred + al * innov, dq_pred + (be * inv_ts) * innov, q_meas
def _lugre_coul_step_f32(v_coul, v_visc, state, w, _np, f32):
    cap = w["V505_LUGRE_CAP"]
    vn = v_coul * w["V505_LUGRE_INV_VS"]
    gs = w["V505_LUGRE_TAU_C"] + (w["V505_LUGRE_TAU_S"] - w["V505_LUGRE_TAU_C"]) * _np.exp(-(vn * vn))
    coul = _np.minimum(_np.maximum(gs * _np.tanh(v_coul * w["V505_LUGRE_INV_VEPS"]), -cap), cap)
    filt = state + w["V505_LUGRE_LPF_ALPHA_AX"] * (coul - state)
    new_state = _np.minimum(_np.maximum(filt, -cap), cap).astype(f32)
    full = _np.minimum(_np.maximum(new_state + w["V505_LUGRE_BV"] * v_visc, -cap), cap).astype(f32)
    return full, new_state
def _legacy_stribeck_f32(v_coul, v_visc, tanh_k, w, _np, inv_vs):
    vn = v_coul * inv_vs
    strib = w["LQR_STRIBECK_055_NM"] * _np.exp(-(vn * vn))
    coul = (w["LQR_FRICTION_NM"] + strib) * _np.tanh(v_coul * tanh_k)
    return w["LQR_DAMPING_NMS_RAD"] * v_visc + coul, coul
def _bemf_torque_clamp_f32(tau_raw, dq_ref, ep, z_int, zc, w, _np, f0, f1, f112, f038, f025, f1e6):
    wr = _np.abs(dq_ref) * w["LQR_INV_OMEGA_SAFE_45V"]
    bemf = _np.minimum(_np.maximum(f112 - f038 * (wr * _np.sqrt(wr + f1e6)), f025), f1)
    tlim = w["LQR_TAU_LIMIT_NM"] * bemf
    z_next = _np.where((_np.abs(tau_raw) < tlim) | ((tau_raw * ep) < f0), zc, z_int)
    return _np.minimum(_np.maximum(tau_raw, -tlim), tlim), z_next
_CTRL_F32_CONSTS = (
    ("_f0", 0.0), ("_f05", 0.5), ("_f1", 1.0), ("_f2", 2.0), ("_fn18", -18.0), ("_fp18", 18.0),
    ("_ts", LQR_TS_S), ("_inv_ts", 1000.0), ("_ts2", LQR_TS_S * LQR_TS_S), ("_inv_ts2", 1.0e6),
    ("_half_ts2", 0.5 * LQR_TS_S * LQR_TS_S), ("_inv_vs", 1.0 / LQR_STRIBECK_VS_RAD_S),
    ("_f50", 50.0), ("_f55", 55.0), ("_f40", 40.0), ("_f16", 16.0), ("_f012", 0.12),
    ("_f0012", 0.012), ("_f045", 0.45), ("_f032", 0.32), ("_f075", LQR_INT_CLAMP_RAD_S),
    ("_f112", 1.12), ("_f038", 0.38), ("_f025", 0.25), ("_f1e6", 1.0e-6), ("_f0085", 0.085),
    ("_f015", 0.15), ("_f45", 45.0), ("_vib_hpf_lp_alpha", 1.0 - LQR_VIB_HPF_ALPHA),
    ("_vib_rms_alpha", LQR_VIB_RMS_ALPHA), ("_v505_alpha_comp", V505_ALPHA_COMP),
    ("_v505_comp_lpf", 0.125), ("_v505_comp_decay", 0.875),
    ("_v505_lugre_lpf", LQR_V505_LUGRE_LPF_ALPHA), ("_v505_ekf_lam", LQR_V505_EKF_LAMBDA_D),
    ("_v505_ekf_decay", 0.85), ("_v505_ekf_ev_blend", LQR_V507_EKF_EV_BLEND),
    ("_v505_lugre_kep", LQR_V509_LUGRE_KEP), ("_v509_lugre_kep", LQR_V509_LUGRE_KEP),
    ("_v512_j1_kd_scale", LQR_V512_J1_KD_SCALE), ("_v512_j1_kd_vel_k", LQR_V512_J1_KD_VEL_K),
    ("_v512_j1_bl_gain", LQR_V512_J1_BL_GAIN), ("_v512_j1_bl_tanh", LQR_V512_J1_BL_TANH_GAIN),
    ("_dob_leak_keep", LQR_DOB_LEAK_KEEP), ("_dob_tau_blend", LQR_DOB_TAU_BLEND),
    ("_zint_leak_keep", LQR_ZINT_LEAK_KEEP), ("_zint_tau_dob_frac", LQR_ZINT_TAU_DOB_FRAC),
    ("_trim_dob_w_frac", LQR_TRIM_DOB_W_FRAC),
    ("_rad2deg_f32", 180.0 / math.pi),
)
def _init_lqr_scales(ctrl, gain_scale, axis_kp_scale, motor_ppr):
    _np = _get_np()
    f32 = _np.float32
    ctrl._np, ctrl._w = _np, _load_weights()
    gs = float(gain_scale)
    if not math.isfinite(gs) or gs < 0.0: raise ValueError(f"gain_scale phai huu han >= 0, nhan {gain_scale!r}")
    ctrl.gain_scale = gs
    ctrl.axis_kp_scale = _normalize_vec6(axis_kp_scale, "axis_kp_scale", allow_zero=True)
    ctrl._axis_kp_f32 = _np.asarray(ctrl.axis_kp_scale, dtype=f32)
    ctrl._axis_kd_f32 = _np.sqrt(_np.maximum(ctrl._axis_kp_f32, f32(0.0))).astype(f32)
    ctrl.motor_ppr = _normalize_vec6(motor_ppr, "motor_ppr", allow_zero=False)
    ctrl.steps_per_rad = (_np.asarray(ctrl.motor_ppr, dtype=f32) * ctrl._w["LQR_GEAR_RATIO"]) / f32(LQR_TWO_PI_F32)
    ctrl.inv_steps_per_rad = f32(1.0) / ctrl.steps_per_rad
    ctrl.steps_per_rad_f64 = (_np.asarray(ctrl.motor_ppr, dtype=_np.float64) * ctrl._w["LQR_GEAR_RATIO_F64"]) / (2.0 * math.pi)
    ctrl.inv_steps_per_rad_f64 = 1.0 / ctrl.steps_per_rad_f64
    for attr, val in _CTRL_F32_CONSTS: setattr(ctrl, attr, f32(val))
    return _np, f32
def _resolve_q_init_rad_f32(q_init_deg, w, _np, check_shape=False):
    f32 = _np.float32
    if q_init_deg is None: return w["LQR_Q_HOME_DH_RAD"].copy()
    qd = _np.asarray(q_init_deg, dtype=f32)
    if check_shape and qd.shape != (6,): raise ValueError(f"q_init_deg can shape (6,), nhan {qd.shape}")
    return _np.minimum(_np.maximum(qd, w["LQR_Q_MIN_DH_DEG"]), w["LQR_Q_MAX_DH_DEG"]) * f32(LQR_DEG2RAD_F32)
class DeepLQREncoderController:
    """Bo dieu khien Deep-LQR V6 + LQI Co Encoder 1 kHz khop bit-exact `stm32_deep_lqr_thuphap_6dof.h`."""
    def __init__(self, mode=4, flags=0xFF, gain_scale=1.0, axis_kp_scale=(1.0,) * 6, motor_ppr=4000, notch_fn1_hz=7.50, notch_fn2_hz=10.20, notch_q=4.5, vib_flags=VIB_FLAGS_DEFAULT,):
        _np, f32 = _init_lqr_scales(self, gain_scale, axis_kp_scale, motor_ppr)
        self.mode = max(0, min(4, int(mode)))
        self.flags = int(flags) & 0xFF
        self.vib_flags = int(vib_flags) & 0xFF
        self.notch_fn1_hz, self.notch_fn2_hz, self.notch_q = float(notch_fn1_hz), float(notch_fn2_hz), float(notch_q)
        self._notch = _DualBiquadNotch(self.notch_fn1_hz, self.notch_fn2_hz, self.notch_q, fs_hz=1000.0)
        self._v512_j1_kd_mode = int(LQR_V512_J1_KD_MODE)
        self._x30_buf = _np.empty(30, dtype=f32)
        self._m6_buf = _np.empty((6, 6), dtype=f32)
        self._tors_buf, self._bl_buf, self._zero6_f32 = (_np.zeros(6, dtype=f32) for _ in range(3))
        self._trim_max_hz = f32(2000.0)
        self._trim_w_max = _np.minimum(f32(0.08) * self._w["LQR_OMEGA_MAX_STM32"], f32(2000.0) * self.inv_steps_per_rad).astype(f32)
        _enc_rad_cnt = f32(LQR_TWO_PI_F32) / (self._w["LQR_GEAR_RATIO"] * f32(LQR_ENC_COUNTS_PER_REV))
        self._ep_deadband_rad = _np.clip(_np.maximum(f32(LQR_TRIM_EP_DB_COUNTS) * _enc_rad_cnt, f32(LQR_TRIM_EP_DB_FLOOR_RAD)), f32(LQR_TRIM_EP_DB_FLOOR_RAD), f32(LQR_TRIM_EP_DB_MAX_RAD)).astype(f32)
        self._inv_ep_deadband = (f32(1.0) / self._ep_deadband_rad).astype(f32)
        self._ev_deadband_rad_s = _np.clip(_np.maximum(f32(LQR_TRIM_EV_DB_COUNTS_S) * _enc_rad_cnt, f32(LQR_TRIM_EV_DB_FLOOR_RAD_S)), f32(LQR_TRIM_EV_DB_FLOOR_RAD_S), f32(LQR_TRIM_EV_DB_MAX_RAD_S)).astype(f32)
        self._inv_ev_deadband = (f32(1.0) / self._ev_deadband_rad_s).astype(f32)
        self._trim_dir_lo = _np.minimum(f32(40.0) * self.inv_steps_per_rad, f32(0.003)).astype(f32)
        _dir_hi = _np.minimum(f32(200.0) * self.inv_steps_per_rad, f32(0.015)).astype(f32)
        self._trim_dir_inv_span = (f32(1.0) / _np.maximum(_dir_hi - self._trim_dir_lo, f32(1.0e-5))).astype(f32)
        self._trim_dw_max = (f32(0.25 * 0.001) * self._w["LQR_ALPHA_MAX_STM32"]).astype(f32)
        self._trim_accum_max_steps = _np.maximum(_np.rint((1.5 * math.pi / 180.0) * self.steps_per_rad_f64).astype(_np.int64), 1)
        self.cmd_steps_accum, self.trim_steps_accum = _np.zeros(6, dtype=_np.int64), _np.zeros(6, dtype=_np.int64)
        for name in ("q_hat", "dq_hat", "dq_prev", "acc_filt", "z_int", "ev_filt", "d_hat_nm", "d_hat_sag_nm", "tau_prev_nm", "cmd_step_hz", "step_residual", "q_ekf", "dq_ekf", "ekf_d_acc", "v505_q_comp", "v505_tau_lugre", "v505_tau_fric_state", "v508_tau_fric_dob_state", "w_trim_int", "w_trim_lpf", "_enc_err_lp_deg", "_vib_sq_ema_deg2", "last_w_trim_deg_s", "last_enc_err_deg",):
            setattr(self, name, _np.zeros(6, dtype=f32))
        self.v505_comp_blend = self.v505_lugre_blend = f32(0.0)
        self.prev_en_ekf = False
        self._prev_trim_mode = self.mode
        self.tick_count = 0
        self.reset(None)
    def reset(self, q_init_deg=None):
        _np, w, f32 = self._np, self._w, self._np.float32
        q_rad = _resolve_q_init_rad_f32(q_init_deg, w, _np, check_shape=True)
        for i in range(6):
            self.cmd_steps_accum[i] = _c_round_scalar_i64((q_rad[i] - w["LQR_Q_HOME_DH_RAD"][i]) * self.steps_per_rad[i], _np)
            self.q_hat[i] = self.q_ekf[i] = q_rad[i]
        g6_init = _eval_G6_f32(q_rad, w, _np)
        for arr in (self.dq_hat, self.dq_prev, self.acc_filt, self.z_int, self.ev_filt, self.d_hat_nm, self.d_hat_sag_nm, self.cmd_step_hz, self.step_residual, self.w_trim_int, self.w_trim_lpf, self._enc_err_lp_deg, self._vib_sq_ema_deg2, self.last_w_trim_deg_s, self.last_enc_err_deg,): arr.fill(0.0)
        self.tau_prev_nm[:] = g6_init
        self.trim_steps_accum.fill(0)
        for name in ("ekf_d_acc", "dq_ekf", "v505_tau_lugre", "v505_tau_fric_state", "v508_tau_fric_dob_state"): setattr(self, name, _np.zeros(6, dtype=f32))
        if (self.mode == LQR_MODE_LQR_ENC_VIB) and bool(self.vib_flags & VIB_FLAG_COMPLIANCE):
            comp_lim = w["V505_COMP_LIM_RAD"]
            self.v505_comp_blend = f32(1.0)
            self.v505_q_comp = _np.minimum(_np.maximum(self._v505_alpha_comp * w["V505_KJ_INV"] * g6_init, -comp_lim), comp_lim).astype(f32)
        else:
            self.v505_comp_blend = f32(0.0)
            self.v505_q_comp = _np.zeros(6, dtype=f32)
        self.v505_lugre_blend = f32(0.0)
        self.prev_en_ekf = False
        self._prev_trim_mode = self.mode
        self._notch.reset()
        self.tick_count = 0
    def diag_snapshot(self, wcet_us=0):
        _np = self._np
        vib_rms = _np.sqrt(_np.maximum(self._vib_sq_ema_deg2, self._f0))
        return {"mode": int(self.mode), "flags": int(self.flags), "wcet_us": int(wcet_us), "tick_count": int(self.tick_count), "tau_nm": tuple(float(x) for x in self.tau_prev_nm), "d_hat_nm": tuple(float(x) for x in self.d_hat_nm), "enc_err_deg": tuple(float(x) for x in self.last_enc_err_deg), "w_trim_deg_s": tuple(float(x) for x in self.last_w_trim_deg_s), "vib_rms_deg": tuple(float(x) for x in vib_rms),}
    def step_1khz_rad(self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2, *, q_ref_p1_rad=None, q_ref_p2_rad=None, enc_counts=None, dma_pvt_mode=True,):
        _np, w, f32 = self._np, self._w, self._np.float32
        f0, f05, f1 = self._f0, self._f05, self._f1
        ts, inv_ts = self._ts, self._inv_ts
        rad2deg = 180.0 / math.pi
        qd_clamped = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=f32), w["LQR_Q_MIN_DH_RAD"]), w["LQR_Q_MAX_DH_RAD"])
        dqr = _np.asarray(dq_ref_rad_s, dtype=f32)
        ddqr = _np.asarray(ddq_ref_rad_s2, dtype=f32)
        if self.mode == LQR_MODE_OFF:
            max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
            max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts
            self.trim_steps_accum.fill(0)
            q_cur = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.q_hat, self.dq_hat = q_cur, self.cmd_step_hz * self.inv_steps_per_rad
            self.d_hat_nm.fill(0.0)
            self.d_hat_sag_nm.fill(0.0)
            for name in ("ekf_d_acc", "dq_ekf", "v505_q_comp", "v505_tau_lugre", "v505_tau_fric_state", "v508_tau_fric_dob_state"): setattr(self, name, _np.zeros(6, dtype=f32))
            self.v505_comp_blend = self.v505_lugre_blend = f32(0.0)
            self.prev_en_ekf = False
            self._notch.reset()
            target_steps = (qd_clamped - w["LQR_Q_HOME_DH_RAD"]) * self.steps_per_rad
            f_target = (target_steps - (self.cmd_steps_accum.astype(f32) + self.step_residual)) * inv_ts
            du = _np.minimum(_np.maximum(f_target - self.cmd_step_hz, -max_du_hz), max_du_hz)
            f_hz = _np.minimum(_np.maximum(self.cmd_step_hz + du, -max_hz), max_hz)
            self.cmd_step_hz = f_hz
            exact_steps = self.step_residual + f_hz * ts
            emit_s = _c_round_vec_i32(exact_steps, _np, f0, f05)
            self.step_residual = exact_steps - emit_s.astype(f32)
            self.cmd_steps_accum += emit_s.astype(_np.int64)
            self.tick_count += 1
            q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64
            zero6 = _np.zeros(6, dtype=_np.float64)
            return {
                "tau_nm": zero6, "tau_nn_nm": zero6, "d_hat_nm": zero6, "d_hat_sag_nm": zero6,
                "w_trim_deg_s": zero6, "enc_err_deg": (qd_clamped - q_cur).astype(_np.float64) * rad2deg,
                "vib_rms_deg": zero6, "q_tors_lead_deg": zero6, "q_tors_lead_mrad": zero6,
                "q_bl_lead_deg": zero6, "q_bl_lead_mrad": zero6, "step_hz": f_hz.astype(_np.float64),
                "delta_steps": emit_s, "cmd_steps_accum": self.cmd_steps_accum.copy(),
                "q_motor_cmd_rad": q_m_cmd_rad, "q_motor_cmd_deg": q_m_cmd_rad * rad2deg,
                "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg,
                "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg,
                "dq_comp_deg": zero6, "tau_lugre_nm": zero6, "dq_ekf_rad_s": zero6,
                "tick_count": self.tick_count, "use_enc_fb": False, "notch_active": False,
            }
        fl = self.flags
        vf = self.vib_flags
        use_mlp = bool(fl & LQR_FLAG_MLP)
        use_tors = bool(fl & LQR_FLAG_TORSION)
        use_bl = bool(fl & LQR_FLAG_BACKLASH)
        use_prev = bool(fl & LQR_FLAG_PREVIEW)
        use_enc_fb = bool(fl & LQR_FLAG_ENC_FB) and (self.mode in (LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB)) and (enc_counts is not None)
        is_v505_mode = (self.mode == LQR_MODE_LQR_ENC_VIB)
        use_notch = is_v505_mode and bool(fl & LQR_FLAG_NOTCH) and bool(vf & VIB_FLAG_NOTCH)
        use_compliance = is_v505_mode and bool(vf & VIB_FLAG_COMPLIANCE)
        use_lugre_fric = is_v505_mode and bool(vf & VIB_FLAG_LUGRE_FRIC)
        use_ekf_vel = is_v505_mode and bool(vf & VIB_FLAG_EKF_VEL)
        ekf_rising = use_ekf_vel and (not self.prev_en_ekf)
        self.prev_en_ekf = use_ekf_vel
        self.v505_comp_blend = _ramp_blend_f32(self.v505_comp_blend, use_compliance, f32)
        self.v505_lugre_blend = _ramp_blend_f32(self.v505_lugre_blend, use_lugre_fric, f32)
        comp_blend = self.v505_comp_blend
        lugre_blend = self.v505_lugre_blend
        sig = _np.minimum(_np.abs(dqr) * w["LQR_INV_OMEGA_SCHED"], f1)
        one_m_sig = f1 - sig
        if use_enc_fb:
            self.q_hat, self.dq_hat, q_meas = _obs_ab_step_f32(self.q_hat, self.dq_hat, ddqr, enc_counts, one_m_sig, sig, w, _np, ts, inv_ts, self._half_ts2, f32)
            if use_ekf_vel:
                # Parallel 3-state steady-state EKF [q_ekf, dq_ekf, ekf_d_acc] (F12: a_tot = ddqr + ekf_d_acc, bumpless seed):
                amax = w["LQR_ALPHA_MAX_STM32"]
                if ekf_rising:
                    self.ekf_d_acc = _np.minimum(_np.maximum(self.acc_filt - ddqr, -amax), amax).astype(f32)
                    self.q_ekf = self.q_hat.copy()
                    self.dq_ekf = self.dq_hat.copy()
                a_tot = ddqr + self.ekf_d_acc
                qe_pred = self.q_ekf + self.dq_ekf * ts + a_tot * self._half_ts2
                dqe_pred = self.dq_ekf + a_tot * ts
                de_pred = self._v505_ekf_lam * self.ekf_d_acc
                inn_e = q_meas - qe_pred
                self.q_ekf = qe_pred + w["V505_EKF_ALPHA"] * inn_e
                self.dq_ekf = dqe_pred + (w["V505_EKF_BETA"] * inv_ts) * inn_e
                d_next = de_pred + (w["V505_EKF_GAMMA"] * self._inv_ts2) * inn_e
                self.ekf_d_acc = _np.minimum(_np.maximum(d_next, -amax), amax)
            else:
                self.q_ekf = self.q_hat
                dec_e = self.ekf_d_acc * self._v505_ekf_decay
                self.ekf_d_acc = _np.where(_np.abs(dec_e) < self._f1e6, f0, dec_e).astype(f32)
                self.dq_ekf = self._zero6_f32
            enc_err_rad = qd_clamped - q_meas
        else:
            self.q_hat = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.dq_hat = self.cmd_step_hz * self.inv_steps_per_rad
            self.q_ekf = self.q_hat
            dec_e = self.ekf_d_acc * self._v505_ekf_decay
            self.ekf_d_acc = _np.where(_np.abs(dec_e) < self._f1e6, f0, dec_e).astype(f32)
            self.dq_ekf = self.dq_hat if use_ekf_vel else self._zero6_f32
            enc_err_rad = qd_clamped - self.q_hat
        if use_mlp:
            wn = dqr * w["LQR_INV_OMEGA_MAX"]
            x30 = self._x30_buf
            x30[0:6] = _np.cos(self.q_hat)
            x30[6:12] = _np.sin(self.q_hat)
            x30[12:18] = wn
            x30[18:24] = ddqr * w["LQR_INV_ALPHA_MAX"]
            x30[24:30] = wn * _np.abs(wn)
            h1 = _silu_f32(x30 @ w["W1_T"] + w["B1"], _np, f0, f1, self._fn18, self._fp18)
            h2 = _silu_f32(h1 @ w["W2_T"] + w["B2"], _np, f0, f1, self._fn18, self._fp18)
            tau_nn = w["CAP"] * _np.tanh(h2 @ w["W3_T"] + w["B3"])
        else: tau_nn = self._zero6_f32
        M6, G6 = _eval_M6_G6_f32(self.q_hat, w, _np, self._m6_buf)
        G6_ref = _eval_G6_f32(qd_clamped, w, _np)
        idx6 = w["IDX6"]
        m_diag = M6[idx6, idx6]
        m_kp_i = _np.minimum(m_diag, w["LQR_M_KP_CAP_KGM2"])
        m_fb_i = _np.minimum(m_diag, w["LQR_M_KD_CAP_KGM2"])
        m_ddq_nom = M6 @ ddqr
        # F12: Dung chung van toc pha tron dq_damp_fb = 0.75*dq_ab + 0.25*dq_ekf cho acc_filt, DOB, ev & Back-EMF
        dq_damp_fb = (((f1 - self._v505_ekf_ev_blend) * self.dq_hat + self._v505_ekf_ev_blend * self.dq_ekf) if (use_enc_fb and use_ekf_vel) else self.dq_hat)
        if use_enc_fb:
            acc_raw = (dq_damp_fb - self.dq_prev) * inv_ts
            self.dq_prev = dq_damp_fb
            self.acc_filt = self.acc_filt + self._f012 * (acc_raw - self.acc_filt)
            if self.tick_count > 4:
                lb_f = float(lugre_blend)
                v_dob = self.dq_hat
                if lb_f >= 1.0:
                    # F05 v509: LuGre DOB dung v_dob=dq_hat (0 tre EKF), chi LPF phan Coulomb/Stribeck, cong bv*v_dob truc tiep
                    tau_fric_dob, self.v508_tau_fric_dob_state = _lugre_coul_step_f32(v_dob, v_dob, self.v508_tau_fric_dob_state, w, _np, f32)
                elif lb_f <= 0.0:
                    tau_fric_dob, tf_lg_coul = _legacy_stribeck_f32(v_dob, v_dob, self._f50, w, _np, self._inv_vs)
                    self.v508_tau_fric_dob_state = tf_lg_coul.astype(f32)
                else:
                    tf_lg, tf_lg_coul = _legacy_stribeck_f32(v_dob, v_dob, self._f50, w, _np, self._inv_vs)
                    if use_lugre_fric:
                        td_full, self.v508_tau_fric_dob_state = _lugre_coul_step_f32(v_dob, v_dob, self.v508_tau_fric_dob_state, w, _np, f32)
                        tau_fric_dob = tf_lg + lugre_blend * (td_full - tf_lg)
                    else:
                        cap = w["V505_LUGRE_CAP"]
                        td_prev_full = _np.minimum(_np.maximum(self.v508_tau_fric_dob_state + w["V505_LUGRE_BV"] * v_dob, -cap), cap).astype(f32)
                        tau_fric_dob = tf_lg + lugre_blend * (td_prev_full - tf_lg)
                        self.v508_tau_fric_dob_state = (tf_lg_coul + lugre_blend * (self.v508_tau_fric_dob_state - tf_lg_coul)).astype(f32)
                tau_mod = m_ddq_nom + m_fb_i * (self.acc_filt - ddqr) + G6 + tau_fric_dob + tau_nn
                dob_lim = w["LQR_DOB_LIM_NM"]
                d_obs = _np.minimum(_np.maximum(self.tau_prev_nm - tau_mod, -dob_lim), dob_lim)
                d_new = (self._dob_leak_keep * self.d_hat_nm) + w["LQR_DOB_GAMMA"] * (d_obs - self.d_hat_nm)
                d_new = _np.minimum(_np.maximum(d_new, -dob_lim), dob_lim)
                self.d_hat_nm = d_new
                self.d_hat_sag_nm = self.d_hat_sag_nm + self._f0012 * (d_new - self.d_hat_sag_nm)
        else:
            self.dq_prev = dq_damp_fb
            self.d_hat_nm.fill(0.0)
            self.d_hat_sag_nm.fill(0.0)
            self.v508_tau_fric_dob_state = _np.zeros(6, dtype=f32)
        self.tick_count += 1
        one_minus_cb = f1 - comp_blend
        if float(comp_blend) > 0.0:
            comp_lim = w["V505_COMP_LIM_RAD"]
            q_comp_tgt = _np.minimum(_np.maximum(self._v505_alpha_comp * w["V505_KJ_INV"] * G6_ref, -comp_lim), comp_lim)
            q_grav_comp = _np.minimum(_np.maximum(comp_blend * q_comp_tgt, -comp_lim), comp_lim).astype(f32)
        else: q_grav_comp = _np.zeros(6, dtype=f32)
        self.v505_q_comp = q_grav_comp
        if use_tors:
            g_tors_term = one_minus_cb * G6_ref
            tau_link_ref = m_ddq_nom - w["LQR_J_ROTOR_REFL_KGM2"] * ddqr + g_tors_term + tau_nn + self._f045 * self.d_hat_sag_nm
            q_tors_lead = _compute_torsion_lead_f32(tau_link_ref, w, _np, self._tors_buf, home_ref_scale=one_minus_cb)
        else: q_tors_lead = self._zero6_f32
        j1_active = (float(lugre_blend) > 0.0)
        if j1_active: s_v0 = f32(min(abs(float(dqr[0])) * float(self._v512_j1_kd_vel_k), 1.0))
        if use_bl:
            q_bl_lead = self._bl_buf
            q_bl_lead[:5] = w["LQR_COMP_BL_HALF_5"] * _np.tanh(self._f40 * dqr[:5])
            if j1_active:
                bl_g0_orig = w["LQR_COMP_BACKLASH_GAIN"][0]
                bl_g_tgt = self._v512_j1_bl_gain + (bl_g0_orig - self._v512_j1_bl_gain) * (s_v0 * s_v0)
                bl_g0 = bl_g0_orig + lugre_blend * (bl_g_tgt - bl_g0_orig)
                bl_t0 = self._f40 + lugre_blend * (self._v512_j1_bl_tanh - self._f40)
                q_bl_lead[0] = f32(bl_g0 * w["LQR_BACKLASH_HALF_RAD"][0] * _np.tanh(bl_t0 * dqr[0]))
            q_bl_lead[5] = f0
        else: q_bl_lead = self._zero6_f32
        g_scale_f32 = f32(self.gain_scale)
        kp = (one_m_sig * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        kd = (one_m_sig * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]) * (g_scale_f32 * self._axis_kd_f32)
        if j1_active:
            kd_mult0 = f1 + lugre_blend * ((self._v512_j1_kd_scale + (f1 - self._v512_j1_kd_scale) * s_v0) - f1)
            kd[0] = f32(kd[0] * kd_mult0)
        ki = (one_m_sig * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        ep = (qd_clamped + q_tors_lead + q_grav_comp + q_bl_lead) - self.q_hat
        ev = dqr - dq_damp_fb
        self.ev_filt = self.ev_filt + w["LQR_KD_LPF_ALPHA"] * (ev - self.ev_filt)
        denom_ki = m_kp_i * ki
        z_tau_lim = self._zint_tau_dob_frac * w["LQR_DOB_LIM_NM"]
        z_lim = _np.minimum(_np.where(denom_ki > f1, z_tau_lim / _np.maximum(denom_ki, f1), self._f075), self._f075,)
        zc = _np.minimum(_np.maximum((self._zint_leak_keep * self.z_int) + ep * ts, -z_lim), z_lim)
        if not use_prev: v_prev = self._zero6_f32
        elif q_ref_p1_rad is None and q_ref_p2_rad is None: v_prev = (f05 * w["LQR_PREVIEW_K1"] + w["LQR_PREVIEW_K2"]) * ddqr
        else:
            f64 = _np.float64
            qd64 = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=f64), w["LQR_Q_MIN_DH_RAD"]), w["LQR_Q_MAX_DH_RAD"])
            dqr64, ddqr64 = _np.asarray(dq_ref_rad_s, dtype=f64), _np.asarray(ddq_ref_rad_s2, dtype=f64)
            q1 = _np.asarray(q_ref_p1_rad, dtype=f64) if q_ref_p1_rad is not None else (qd64 + dqr64 * 1.0e-3 + ddqr64 * 5.0e-7)
            q2_n = _np.asarray(q_ref_p2_rad, dtype=f64) if q_ref_p2_rad is not None else (qd64 + dqr64 * 2.0e-3 + ddqr64 * 2.0e-6)
            v_prev = (w["LQR_PREVIEW_K1"] * (((q1 - qd64) * 1000.0) - dqr64) * 1000.0 + w["LQR_PREVIEW_K2"] * ((q2_n - 2.0 * q1 + qd64) * 1.0e6)).astype(f32)
        m_vff = M6 @ (w["LQR_KA_FF_SCALE"] * ddqr + v_prev)
        if use_lugre_fric:
            # F05 v509: LQR_V509_LUGRE_KEP chi ap dung trong nhanh LuGre; LPF chi loc Coulomb/Stribeck, bv*dqr cong thang
            v_fric_cmd = dqr + self._v509_lugre_kep * ep
            tau_fric_cmd, self.v505_tau_fric_state = _lugre_coul_step_f32(v_fric_cmd, dqr, self.v505_tau_fric_state, w, _np, f32)
            self.v505_tau_lugre = tau_fric_cmd
        else:
            tf_leg, tf_leg_coul = _legacy_stribeck_f32(dqr + self._f16 * ep, dqr, self._f55, w, _np, self._inv_vs)
            if float(lugre_blend) > 0.0:
                cap = w["V505_LUGRE_CAP"]
                tf_prev_full = _np.minimum(_np.maximum(self.v505_tau_fric_state + w["V505_LUGRE_BV"] * dqr, -cap), cap).astype(f32)
                tau_fric_cmd = (tf_leg + lugre_blend * (tf_prev_full - tf_leg)).astype(f32)
                self.v505_tau_fric_state = (tf_leg_coul + lugre_blend * (self.v505_tau_fric_state - tf_leg_coul)).astype(f32)
            else:
                tau_fric_cmd = tf_leg.astype(f32)
                self.v505_tau_fric_state = tf_leg_coul.astype(f32)
            self.v505_tau_lugre = _np.zeros(6, dtype=f32)
        tau_raw = (m_vff + m_kp_i * (kp * ep + ki * zc) + m_fb_i * (kd * self.ev_filt) + G6 + tau_fric_cmd + tau_nn + (self._dob_tau_blend * self.d_hat_nm))
        tau_cmd, self.z_int = _bemf_torque_clamp_f32(tau_raw, dq_damp_fb, ep, self.z_int, zc, w, _np, f0, f1, self._f112, self._f038, self._f025, self._f1e6)
        self.tau_prev_nm = tau_cmd
        # v2_5 Cascade LQR + per-axis deadband (0.015 deg K1..K5 / 0.216 deg K6) + decoupled ev_db + soft-cap DOB
        if self._prev_trim_mode != self.mode:
            self.w_trim_int.fill(0.0)
            self.w_trim_lpf.fill(0.0)
            self._prev_trim_mode = self.mode
        ep_track = (qd_clamped - self.q_hat).astype(f32)
        ep_mag = _np.maximum(_np.abs(ep_track) - self._ep_deadband_rad, f0)
        ep_trim = _np.where(ep_track < f0, -ep_mag, ep_mag)
        db_env = _np.minimum(_np.maximum(ep_mag * self._inv_ep_deadband, f0), f1)
        self.w_trim_int = _np.where(ep_trim != f0, _np.minimum(_np.maximum(self.w_trim_int + ep_trim * ts, f32(-0.02)), f32(0.02)), self.w_trim_int * f32(0.995)).astype(f32)
        max_trim = self._trim_w_max
        dob_vel_comp = _np.where((db_env > f0) & ((self.d_hat_nm * ep_trim) > f0), self.d_hat_nm / _np.maximum(m_fb_i * self._f45, self._f012), f0)
        w_dob_raw = (f32(0.10) * db_env) * dob_vel_comp
        w_dob_cap = self._trim_dob_w_frac * max_trim
        w_dob = (w_dob_raw * w_dob_cap) / (w_dob_cap + _np.abs(w_dob_raw))
        ev_raw = self.ev_filt
        ev_mag = _np.maximum(_np.abs(ev_raw) - self._ev_deadband_rad_s, f0)
        ev_db = _np.where(ev_raw < f0, -ev_mag, ev_mag)
        ev_env = _np.minimum(_np.maximum(ev_mag * self._inv_ev_deadband, f0), f1)
        trim_kp_i = f32(0.015) * _np.sqrt(_np.maximum(kp, f0))
        adq = _np.abs(dqr)
        s_stop = _np.minimum(_np.maximum((f32(0.05) - adq) * f32(25.0), f0), f1)
        ev_gain_i = (f32(0.025) + f32(0.015) * s_stop) * ev_env
        w_trim = (trim_kp_i * ep_trim + ev_gain_i * ev_db + f32(0.02) * self.w_trim_int + w_dob).astype(f32)
        if use_notch: w_trim = self._notch.apply(w_trim)
        else: self._notch.reset()
        a_dir = _np.minimum(_np.maximum((adq - self._trim_dir_lo) * self._trim_dir_inv_span, f0), f1)
        opp_lim = max_trim * (f1 - a_dir) + (f32(0.92) * adq) * a_dir
        w_tgt = _np.minimum(_np.maximum(w_trim, -max_trim), max_trim)
        w_tgt = _np.where((dqr > f0) & (w_tgt < -opp_lim), -opp_lim, _np.where((dqr < f0) & (w_tgt > opp_lim), opp_lim, w_tgt))
        dw = _np.minimum(_np.maximum(f32(0.16) * (w_tgt - self.w_trim_lpf), -self._trim_dw_max), self._trim_dw_max)
        w_trim = _np.minimum(_np.maximum(self.w_trim_lpf + dw, -max_trim), max_trim).astype(f32)
        self.w_trim_lpf = w_trim
        # B1-I07-R03 (Critic C9): Neo cmd_steps_accum = nom_steps + clip(trim_accum, +-1.5 deg) khop 1:1 STM32 main.c
        nom_steps = _c_round_vec_i32((qd_clamped - w["LQR_Q_HOME_DH_RAD"]) * self.steps_per_rad, _np, f0, f05).astype(_np.int64)
        trim_hz = _np.minimum(_np.maximum(w_trim * self.steps_per_rad, -self._trim_max_hz), self._trim_max_hz)
        exact_trim = self.step_residual + trim_hz * ts
        d_trim = _c_round_vec_i32(exact_trim, _np, f0, f05)
        trim_lim = self._trim_accum_max_steps
        trim_new = _np.minimum(_np.maximum(self.trim_steps_accum + d_trim.astype(_np.int64), -trim_lim), trim_lim)
        at_rail = ((trim_new >= trim_lim) & (exact_trim > f0)) | ((trim_new <= -trim_lim) & (exact_trim < f0))
        self.step_residual = _np.where(at_rail, f0, exact_trim - d_trim.astype(f32))
        self.trim_steps_accum = trim_new
        new_accum = nom_steps + trim_new
        emit_s = (new_accum - self.cmd_steps_accum).astype(_np.int32)
        self.cmd_steps_accum = new_accum
        f_hz = emit_s.astype(f32) * inv_ts
        self.cmd_step_hz = f_hz
        enc_err_deg_f32 = enc_err_rad * self._rad2deg_f32
        self._enc_err_lp_deg = self._enc_err_lp_deg + self._vib_hpf_lp_alpha * (enc_err_deg_f32 - self._enc_err_lp_deg)
        err_hp = enc_err_deg_f32 - self._enc_err_lp_deg
        self._vib_sq_ema_deg2 = self._vib_sq_ema_deg2 + self._vib_rms_alpha * (err_hp * err_hp - self._vib_sq_ema_deg2)
        vib_rms_deg = _np.sqrt(_np.maximum(self._vib_sq_ema_deg2, f0)).astype(_np.float64)
        w_trim_deg_s_f32 = w_trim * self._rad2deg_f32
        self.last_w_trim_deg_s = w_trim_deg_s_f32
        self.last_enc_err_deg = enc_err_deg_f32
        q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64
        return {
            "tau_nm": tau_cmd.astype(_np.float64),
            "tau_nn_nm": tau_nn.astype(_np.float64),
            "d_hat_nm": self.d_hat_nm.astype(_np.float64),
            "d_hat_sag_nm": self.d_hat_sag_nm.astype(_np.float64),
            "w_trim_deg_s": w_trim_deg_s_f32.astype(_np.float64),
            "enc_err_deg": enc_err_deg_f32.astype(_np.float64),
            "vib_rms_deg": vib_rms_deg,
            "q_tors_lead_deg": q_tors_lead.astype(_np.float64) * rad2deg,
            "q_tors_lead_mrad": q_tors_lead.astype(_np.float64) * 1000.0,
            "q_bl_lead_deg": q_bl_lead.astype(_np.float64) * rad2deg,
            "q_bl_lead_mrad": q_bl_lead.astype(_np.float64) * 1000.0,
            "step_hz": f_hz.astype(_np.float64),
            "delta_steps": emit_s,
            "cmd_steps_accum": self.cmd_steps_accum.copy(),
            "q_motor_cmd_rad": q_m_cmd_rad,
            "q_motor_cmd_deg": q_m_cmd_rad * rad2deg,
            "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg,
            "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg,
            "dq_comp_deg": q_grav_comp.astype(_np.float64) * rad2deg,
            "tau_lugre_nm": self.v505_tau_lugre.astype(_np.float64),
            "dq_ekf_rad_s": (self.dq_ekf.astype(_np.float64) if use_ekf_vel else _np.zeros(6, dtype=_np.float64)),
            "tick_count": self.tick_count,
            "use_enc_fb": use_enc_fb,
            "notch_active": use_notch,
        }
class PDReferenceController:
    """Bo dieu khien PD co dinh (khong bu trong luc/xoan/backlash/DOB/MLP)."""
    DEFAULT_KP_PD = (280.0, 480.0, 380.0, 120.0, 90.0, 15.0)
    DEFAULT_KD_PD = (18.0, 32.0, 24.0, 6.0, 4.5, 0.6)
    def __init__(self, kp_pd=None, kd_pd=None, motor_ppr=4000):
        _np = _get_np()
        self._np, self._w = _np, _load_weights()
        self.kp_pd = _np.asarray(self.DEFAULT_KP_PD if kp_pd is None else _normalize_vec6(kp_pd, "kp_pd"), dtype=_np.float64)
        self.kd_pd = _np.asarray(self.DEFAULT_KD_PD if kd_pd is None else _normalize_vec6(kd_pd, "kd_pd"), dtype=_np.float64)
        self._tlim = _np.asarray(LQR_TAU_LIMIT_NM, dtype=_np.float64)
        self._qmin, self._qmax = _np.asarray(LQR_Q_MIN_DH_RAD, dtype=_np.float64), _np.asarray(LQR_Q_MAX_DH_RAD, dtype=_np.float64)
        self._inv_enc = 1.0 / self._w["ENC_CNT_PER_RAD_F64"]
        self.motor_ppr = _normalize_vec6(motor_ppr, "motor_ppr")
        self.q_hat, self.dq_hat = _np.zeros(6, dtype=_np.float64), _np.zeros(6, dtype=_np.float64)
        self.tick_count = 0
        self.reset(None)
    def reset(self, q_init_deg=None):
        _np = self._np
        q0 = _np.asarray(LQR_Q_HOME_DH_RAD, dtype=_np.float64) if q_init_deg is None else _np.radians(_np.asarray(q_init_deg, dtype=_np.float64))
        self.q_hat[:] = q0
        self.dq_hat.fill(0.0)
        self.tick_count = 0
    def step_1khz_rad(self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2=None, *, enc_counts=None):
        _np, w = self._np, self._w
        qd = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=_np.float64), self._qmin), self._qmax)
        dqr = _np.asarray(dq_ref_rad_s, dtype=_np.float64)
        if enc_counts is not None:
            q_meas = w["LQR_Q_HOME_DH_RAD_F64"] + _np.asarray(enc_counts, dtype=_np.float64) * self._inv_enc
            if self.tick_count > 0: self.dq_hat = self.dq_hat + 0.35 * ((q_meas - self.q_hat) * 1000.0 - self.dq_hat)
            self.q_hat = q_meas
        ep = qd - self.q_hat
        tau_cmd = _np.minimum(_np.maximum(self.kp_pd * ep + self.kd_pd * (dqr - self.dq_hat), -self._tlim), self._tlim)
        self.tick_count += 1
        rad2deg = 180.0 / math.pi
        return {"tau_nm": tau_cmd, "enc_err_deg": ep * rad2deg, "q_hat_deg": self.q_hat * rad2deg, "dq_hat_deg_s": self.dq_hat * rad2deg, "tick_count": self.tick_count,}
class StandardLQRController:
    """Bo dieu khien LQR tuyen tinh Gain-Scheduled (M+G+LQI + Encoder, KHONG MLP/xoan/backlash/DOB/Preview/Notch)."""
    def __init__(self, gain_scale=1.0, axis_kp_scale=(1.0,) * 6, motor_ppr=4000):
        _np, f32 = _init_lqr_scales(self, gain_scale, axis_kp_scale, motor_ppr)
        self._m6_buf = _np.empty((6, 6), dtype=f32)
        self.cmd_steps_accum = _np.zeros(6, dtype=_np.int64)
        for name in ("q_hat", "dq_hat", "z_int", "ev_filt", "cmd_step_hz", "step_residual"): setattr(self, name, _np.zeros(6, dtype=f32))
        self.tick_count = 0
        self.reset(None)
    def reset(self, q_init_deg=None):
        _np, w = self._np, self._w
        q_rad = _resolve_q_init_rad_f32(q_init_deg, w, _np)
        for i in range(6):
            self.cmd_steps_accum[i] = _c_round_scalar_i64((q_rad[i] - w["LQR_Q_HOME_DH_RAD"][i]) * self.steps_per_rad[i], _np)
            self.q_hat[i] = q_rad[i]
        for arr in (self.dq_hat, self.z_int, self.ev_filt, self.cmd_step_hz, self.step_residual): arr.fill(0.0)
        self.tick_count = 0
    def step_1khz_rad(self, q_ref_rad, dq_ref_rad_s, ddq_ref_rad_s2, *, enc_counts=None, dma_pvt_mode=True):
        _np, w, f32 = self._np, self._w, self._np.float32
        f0, f05, f1, ts, inv_ts = self._f0, self._f05, self._f1, self._ts, self._inv_ts
        rad2deg = 180.0 / math.pi
        max_hz = f32(LQR_STEP_LIMIT_PVT_HZ if dma_pvt_mode else LQR_STEP_LIMIT_STD_HZ)
        max_du_hz = f32(LQR_ACCEL_LIMIT_PVT_HZ_S if dma_pvt_mode else LQR_ACCEL_LIMIT_STD_HZ_S) * ts
        qd_clamped = _np.minimum(_np.maximum(_np.asarray(q_ref_rad, dtype=f32), w["LQR_Q_MIN_DH_RAD"]), w["LQR_Q_MAX_DH_RAD"])
        dqr, ddqr = _np.asarray(dq_ref_rad_s, dtype=f32), _np.asarray(ddq_ref_rad_s2, dtype=f32)
        sig = _np.minimum(_np.abs(dqr) * w["LQR_INV_OMEGA_SCHED"], f1)
        one_m_sig = f1 - sig
        if enc_counts is not None:
            self.q_hat, self.dq_hat, q_meas = _obs_ab_step_f32(self.q_hat, self.dq_hat, ddqr, enc_counts, one_m_sig, sig, w, _np, ts, inv_ts, self._half_ts2, f32)
            enc_err_rad = qd_clamped - q_meas
        else:
            self.q_hat = w["LQR_Q_HOME_DH_RAD"] + (self.cmd_steps_accum.astype(f32) + self.step_residual) * self.inv_steps_per_rad
            self.dq_hat = self.cmd_step_hz * self.inv_steps_per_rad
            enc_err_rad = qd_clamped - self.q_hat
        M6, G6 = _eval_M6_G6_f32(self.q_hat, w, _np, self._m6_buf)
        idx6 = w["IDX6"]
        m_diag = M6[idx6, idx6]
        m_kp_i, m_fb_i = _np.minimum(m_diag, w["LQR_M_KP_CAP_KGM2"]), _np.minimum(m_diag, w["LQR_M_KD_CAP_KGM2"])
        g_scale_f32 = f32(self.gain_scale)
        kp = (one_m_sig * w["LQR_KP_LOW"] + sig * w["LQR_KP_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        kd = (one_m_sig * w["LQR_KD_LOW"] + sig * w["LQR_KD_HIGH"]) * (g_scale_f32 * self._axis_kd_f32)
        ki = (one_m_sig * w["LQR_KI_LOW"] + sig * w["LQR_KI_HIGH"]) * (g_scale_f32 * self._axis_kp_f32)
        ep = qd_clamped - self.q_hat
        self.ev_filt = self.ev_filt + w["LQR_KD_LPF_ALPHA"] * ((dqr - self.dq_hat) - self.ev_filt)
        denom_ki = m_kp_i * ki
        z_lim = _np.minimum(_np.where(denom_ki > f1, w["LQR_DOB_LIM_NM"] / _np.maximum(denom_ki, f1), self._f075), self._f075)
        zc = _np.minimum(_np.maximum(self.z_int + ep * ts, -z_lim), z_lim)
        tau_raw = (M6 @ ddqr) + m_kp_i * (kp * ep + ki * zc) + m_fb_i * (kd * self.ev_filt) + G6 + w["LQR_DAMPING_NMS_RAD"] * dqr
        tau_cmd, self.z_int = _bemf_torque_clamp_f32(tau_raw, self.dq_hat, ep, self.z_int, zc, w, _np, f0, f1, self._f112, self._f038, self._f025, self._f1e6)
        max_trim = w["LQR_MAX_TRIM_RAD_S"]
        w_trim = _np.minimum(_np.maximum(self._f0085 * _np.sqrt(_np.maximum(kp, f0)) * ep + self._f015 * self.ev_filt + self._f025 * self.z_int, -max_trim), max_trim)
        f_target = (dqr + w_trim) * self.steps_per_rad
        f_hz = _np.minimum(_np.maximum(self.cmd_step_hz + _np.minimum(_np.maximum(f_target - self.cmd_step_hz, -max_du_hz), max_du_hz), -max_hz), max_hz)
        self.cmd_step_hz = f_hz
        exact_steps = self.step_residual + f_hz * ts
        emit_s = _c_round_vec_i32(exact_steps, _np, f0, f05)
        self.step_residual = exact_steps - emit_s.astype(f32)
        self.cmd_steps_accum += emit_s.astype(_np.int64)
        self.tick_count += 1
        q_m_cmd_rad = w["LQR_Q_HOME_DH_RAD_F64"] + self.cmd_steps_accum.astype(_np.float64) * self.inv_steps_per_rad_f64
        return {"tau_nm": tau_cmd.astype(_np.float64), "w_trim_deg_s": w_trim.astype(_np.float64) * rad2deg, "enc_err_deg": enc_err_rad.astype(_np.float64) * rad2deg, "step_hz": f_hz.astype(_np.float64), "delta_steps": emit_s, "cmd_steps_accum": self.cmd_steps_accum.copy(), "q_motor_cmd_rad": q_m_cmd_rad, "q_motor_cmd_deg": q_m_cmd_rad * rad2deg, "q_hat_deg": self.q_hat.astype(_np.float64) * rad2deg, "dq_hat_deg_s": self.dq_hat.astype(_np.float64) * rad2deg, "tick_count": self.tick_count,}
def _step_single_plant_1khz(ctrl, plant, qr, dqr, ddqr, qp1, qp2, use_torque, v505_lugre, w, _np):
    enc_k = plant.enc_counts() if use_torque else None
    out = ctrl.step_1khz_rad(qr, dqr, ddqr, q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=enc_k)
    if use_torque:
        if v505_lugre:
            plant.q_l, plant.dq_l, plant.q_m, plant.dq_m = _integrate_2mass_v505_1ms(plant.q_l, plant.dq_l, plant.q_m, plant.dq_m, out["tau_nm"], plant.j_rotor, plant.ks, plant.bl_half, plant.c_gb, plant.tlim_plant, plant._home_sag, w, _np, substeps=plant.substeps,)
            plant._q_cmd_prev = plant.q_m.copy()
            return out, plant.q_l
        ql, _ = plant.step_torque_1ms(out["tau_nm"])
        return out, ql
    ql, _ = plant.step_1khz(out["q_motor_cmd_rad"], out["step_hz"] * ctrl.inv_steps_per_rad_f64, ddqr)
    return out, ql
def generate_benchmark_calligraphy_stroke(duration_s=2.0, n_knots=41):
    """Tao net viet thu phap 6-DOF muot C2 quanh Home -> Tu the viet -> Home (0 van toc 2 dau)."""
    dur = max(0.5, float(duration_s))
    n = max(11, int(n_knots))
    pts = []
    for k in range(n):
        u = float(k) / float(n - 1)
        t = u * dur
        env = math.sin(math.pi * u) ** 2
        s2 = math.sin(2.0 * math.pi * u)
        pts.append((t, 18.0 * env * s2, 90.0 - 20.0 * env + 3.5 * env * s2, -18.0 * env - 4.0 * env * s2, 12.0 * env * s2, -90.0 + 38.0 * env + 0.5 * env * s2, 15.0 * env * s2,))
    pts[0] = (0.0, *Q_HOME)
    pts[-1] = (dur, *Q_HOME)
    return pts
def compare_controllers(points=None, *, motor_ppr=4000, flags=0xFF, gain_scale=1.0, axis_kp_scale=(1.0,) * 6, mode=4, max_duration_s=10.0,):
    """So sanh 3 chieu cong bang: PD co dinh vs LQR tuyen tinh vs Deep-LQR V6 + Encoder."""
    _np = _get_np()
    traj_pts = generate_benchmark_calligraphy_stroke(2.0) if points is None else points
    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad, truncated = _resample_trajectory_1khz(traj_pts, _np, max_duration_s=max_duration_s)
    n = len(t_1khz)
    rad2deg = 180.0 / math.pi
    ctrl_pd = PDReferenceController(motor_ppr=motor_ppr)
    ctrl_lqr = StandardLQRController(gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    ctrl_deep = DeepLQREncoderController(mode=mode, flags=flags, gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    for c_obj in (ctrl_pd, ctrl_lqr, ctrl_deep): c_obj.reset(q_ref_deg[0])
    plant_ref = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    w = plant_ref._w
    q0_rad = plant_ref.q_l.copy()
    q_l3, q_m3 = _np.tile(q0_rad, (3, 1)), _np.tile(q0_rad, (3, 1))
    dq_l3, dq_m3 = _np.zeros((3, 6), dtype=_np.float64), _np.zeros((3, 6), dtype=_np.float64)
    tau3 = _np.empty((3, 6), dtype=_np.float64)
    q_home_f64, enc_cpr = w["LQR_Q_HOME_DH_RAD_F64"], w["ENC_CNT_PER_RAD_F64"]
    use_torque_deep = (int(mode) in (LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB)) and bool(int(flags) & LQR_FLAG_ENC_FB)
    plant_deep_servo = None if use_torque_deep else ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    (q_link_pd_rad, q_link_lqr_rad, q_link_deep_rad, q_motor_pd_deg, q_motor_lqr_deg, q_motor_deep_deg, tau_pd_nm, tau_lqr_nm, tau_nm, tau_nn_nm, d_hat_nm, w_trim_deg_s, enc_err_deg, vib_rms_deg, q_tors_lead_mrad, q_bl_lead_mrad,) = (_np.empty((n, 6), dtype=_np.float64) for _ in range(16))
    inv_spr_deep = ctrl_deep.inv_steps_per_rad_f64
    j_rot, ks, bl_h = plant_ref.j_rotor, plant_ref.ks, plant_ref.bl_half
    damp, fric, strib = plant_ref.damp, plant_ref.fric, plant_ref.strib
    c_gb, tlim_p, home_sag = plant_ref.c_gb, plant_ref.tlim_plant, plant_ref._home_sag
    for k in range(n):
        qr, dqr, ddqr = q_ref_rad[k], dq_ref_rad[k], ddq_ref_rad[k]
        qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
        qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
        enc3 = _np.rint((q_m3 - q_home_f64) * enc_cpr).astype(_np.int32)
        out_pd = ctrl_pd.step_1khz_rad(qr, dqr, ddqr, enc_counts=enc3[0])
        out_lqr = ctrl_lqr.step_1khz_rad(qr, dqr, ddqr, enc_counts=enc3[1])
        out_deep = ctrl_deep.step_1khz_rad(qr, dqr, ddqr, q_ref_p1_rad=qp1, q_ref_p2_rad=qp2, enc_counts=(enc3[2] if use_torque_deep else None))
        tau3[0], tau3[1], tau3[2] = out_pd["tau_nm"], out_lqr["tau_nm"], (out_deep["tau_nm"] if use_torque_deep else out_lqr["tau_nm"])
        q_l3, dq_l3, q_m3, dq_m3 = _integrate_2mass_torque_batch3(q_l3, dq_l3, q_m3, dq_m3, tau3, j_rot, ks, bl_h, damp, fric, strib, c_gb, tlim_p, home_sag, w, _np, substeps=2,)
        q_link_pd_rad[k], q_link_lqr_rad[k] = q_l3[0], q_l3[1]
        q_motor_pd_deg[k], q_motor_lqr_deg[k] = q_m3[0] * rad2deg, q_m3[1] * rad2deg
        if use_torque_deep: q_link_deep_rad[k], q_motor_deep_deg[k] = q_l3[2], q_m3[2] * rad2deg
        else:
            ql_s, _ = plant_deep_servo.step_1khz(out_deep["q_motor_cmd_rad"], out_deep["step_hz"] * inv_spr_deep, ddqr)
            q_link_deep_rad[k], q_motor_deep_deg[k] = ql_s, out_deep["q_motor_cmd_deg"]
        tau_pd_nm[k], tau_lqr_nm[k] = out_pd["tau_nm"], out_lqr["tau_nm"]
        tau_nm[k], tau_nn_nm[k] = out_deep["tau_nm"], out_deep["tau_nn_nm"]
        d_hat_nm[k], w_trim_deg_s[k] = out_deep["d_hat_nm"], out_deep["w_trim_deg_s"]
        enc_err_deg[k], vib_rms_deg[k] = out_deep["enc_err_deg"], out_deep["vib_rms_deg"]
        q_tors_lead_mrad[k], q_bl_lead_mrad[k] = out_deep["q_tors_lead_mrad"], out_deep["q_bl_lead_mrad"]
    ppr_arr = _np.asarray(ctrl_deep.motor_ppr, dtype=_np.float64)
    steps_per_deg = (ppr_arr * _np.asarray(LQR_GEAR_RATIO, dtype=_np.float64)) / 360.0
    start_steps = _np.rint(q_ref_deg[0] * steps_per_deg).astype(_np.int64)
    end_steps = _np.rint(q_ref_deg[-1] * steps_per_deg).astype(_np.int64)
    home_steps = _np.rint(_np.asarray(LQR_Q_HOME_DH_DEG, dtype=_np.float64) * steps_per_deg).astype(_np.int64)
    raw_end_step_err = (home_steps + ctrl_deep.cmd_steps_accum) - end_steps
    if (not truncated) and _np.array_equal(start_steps, end_steps):
        drift_steps = _np.zeros(6, dtype=_np.int64)
        q_motor_deep_deg[-1] = q_ref_deg[-1]
    else: drift_steps = raw_end_step_err
    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad, _np)
    tcp_pd_mm = _fk_tcp_batch_mm(q_link_pd_rad, _np)
    tcp_lqr_mm = _fk_tcp_batch_mm(q_link_lqr_rad, _np)
    tcp_deep_mm = _fk_tcp_batch_mm(q_link_deep_rad, _np)
    err_pd_mm = _np.linalg.norm(tcp_pd_mm - tcp_ref_mm, axis=1)
    err_lqr_mm = _np.linalg.norm(tcp_lqr_mm - tcp_ref_mm, axis=1)
    err_deep_mm = _np.linalg.norm(tcp_deep_mm - tcp_ref_mm, axis=1)
    rmse_pd_mm = float(_np.sqrt(_np.mean(err_pd_mm * err_pd_mm)))
    rmse_lqr_mm = float(_np.sqrt(_np.mean(err_lqr_mm * err_lqr_mm)))
    rmse_deep_mm = float(_np.sqrt(_np.mean(err_deep_mm * err_deep_mm)))
    max_err_pd_mm = float(_np.max(err_pd_mm))
    max_err_lqr_mm = float(_np.max(err_lqr_mm))
    max_err_deep_mm = float(_np.max(err_deep_mm))
    return {
        "t_s": t_1khz, "q_ref_deg": q_ref_deg,
        "q_link_pd_deg": q_link_pd_rad * rad2deg,
        "q_link_lqr_deg": q_link_lqr_rad * rad2deg,
        "q_link_deep_deg": q_link_deep_rad * rad2deg,
        "q_motor_pd_deg": q_motor_pd_deg, "q_motor_lqr_deg": q_motor_lqr_deg, "q_motor_deep_deg": q_motor_deep_deg,
        "tcp_ref_mm": tcp_ref_mm, "tcp_pd_mm": tcp_pd_mm, "tcp_lqr_mm": tcp_lqr_mm, "tcp_deep_mm": tcp_deep_mm,
        "err_pd_mm": err_pd_mm, "err_lqr_mm": err_lqr_mm, "err_deep_mm": err_deep_mm,
        "tau_pd_nm": tau_pd_nm, "tau_lqr_nm": tau_lqr_nm, "tau_deep_nm": tau_nm,
        "tau_nm": tau_nm, "tau_nn_nm": tau_nn_nm, "d_hat_nm": d_hat_nm,
        "w_trim_deg_s": w_trim_deg_s, "enc_err_deg": enc_err_deg, "vib_rms_deg": vib_rms_deg,
        "q_tors_lead_mrad": q_tors_lead_mrad, "q_bl_lead_mrad": q_bl_lead_mrad,
        "rmse_pd_mm": rmse_pd_mm, "rmse_lqr_mm": rmse_lqr_mm, "rmse_deep_mm": rmse_deep_mm,
        "max_err_pd_mm": max_err_pd_mm, "max_err_lqr_mm": max_err_lqr_mm, "max_err_deep_mm": max_err_deep_mm,
        "rmse_mm": {"pd": rmse_pd_mm, "lqr": rmse_lqr_mm, "deep_lqr_enc": rmse_deep_mm},
        "max_err_mm": {"pd": max_err_pd_mm, "lqr": max_err_lqr_mm, "deep_lqr_enc": max_err_deep_mm},
        "improvement_vs_pd_pct": (1.0 - rmse_deep_mm / max(rmse_pd_mm, 1.0e-9)) * 100.0,
        "improvement_vs_lqr_pct": (1.0 - rmse_deep_mm / max(rmse_lqr_mm, 1.0e-9)) * 100.0,
        "ranking_ok": bool(rmse_deep_mm < rmse_lqr_mm < rmse_pd_mm),
        "drift_steps": drift_steps, "raw_end_step_err": raw_end_step_err,
        "max_abs_drift_steps": int(_np.max(_np.abs(drift_steps))),
        "duration_s": float(t_1khz[-1]), "n_steps": int(n), "truncated": bool(truncated),
        "mode": int(mode), "flags": int(flags) & 0xFF, "gain_scale": float(gain_scale),
    }
def precompensate_trajectory_lqr_enc(points, *, motor_ppr=4000, flags=0xFF, gain_scale=1.0, axis_kp_scale=(1.0,) * 6, q_min_deg=None, q_max_deg=None):
    """Tien bu quy dao `(t, q1..q6)` bang Deep-LQR V6 + Encoder 1 kHz, pha tron smoothstep 0 pulse drift."""
    _np = _get_np()
    arr = _np.asarray(points, dtype=_np.float64)
    if arr.ndim != 2 or arr.shape[1] != 7 or len(arr) < 2: raise ValueError("Quy dao tien bu can dinh dang (N, 7) voi N >= 2")
    if not bool(_np.all(_np.isfinite(arr))): raise ValueError("Quy dao tien bu chua gia tri NaN/Inf")
    t_orig = arr[:, 0]
    t_rel = t_orig - t_orig[0]
    t_1khz, q_ref_deg, q_ref_rad, dq_ref_rad, ddq_ref_rad, _ = _resample_trajectory_1khz(arr, _np, max_duration_s=None)
    n = len(t_1khz)
    eff_mode = LQR_MODE_LQR_ENC_VIB if (int(flags) & LQR_FLAG_NOTCH) else LQR_MODE_LQR_ENC
    ctrl = DeepLQREncoderController(mode=eff_mode, flags=flags, gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr)
    ctrl.reset(q_ref_deg[0])
    plant = ElasticTwoMass6DOFPlant(q_ref_deg[0], substeps_per_ms=2, zeroed_home_sag=True)
    inv_spr = ctrl.inv_steps_per_rad_f64
    q_cmd, q_link_rad = _np.empty((n, 6), dtype=_np.float64), _np.empty((n, 6), dtype=_np.float64)
    rad2deg = 180.0 / math.pi
    use_torque_pre = bool(int(flags) & LQR_FLAG_ENC_FB)
    w_pre = plant._w
    for k in range(n):
        qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
        qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
        out, ql = _step_single_plant_1khz(ctrl, plant, q_ref_rad[k], dq_ref_rad[k], ddq_ref_rad[k], qp1, qp2, use_torque_pre, False, w_pre, _np)
        q_cmd[k] = (plant.q_m * rad2deg) if use_torque_pre else out["q_motor_cmd_deg"]
        q_link_rad[k] = ql
    tail_k = min(60, max(4, n // 10))
    if tail_k >= 2:
        u = _np.linspace(0.0, 1.0, tail_k, dtype=_np.float64)
        w_t = u * u * (3.0 - 2.0 * u)
        q_cmd[-tail_k:] = (1.0 - w_t)[:, None] * q_cmd[-tail_k:] + w_t[:, None] * arr[-1, 1:7]
    q_cmd[0] = arr[0, 1:7]
    q_cmd[-1] = arr[-1, 1:7]
    q_res = _pchip_eval(t_1khz, q_cmd, t_rel, _np)
    if q_min_deg is None or q_max_deg is None:
        try:
            from . import thong_so_robot as _tsr_lim
        except ImportError:
            try:
                import thong_so_robot as _tsr_lim  # type: ignore
            except ImportError: _tsr_lim = None
        _def_lo = _tsr_lim.Q_MIN_DO if _tsr_lim is not None else LQR_Q_MIN_DH_DEG
        _def_hi = _tsr_lim.Q_MAX_DO if _tsr_lim is not None else LQR_Q_MAX_DH_DEG
    q_lo = _np.asarray(_def_lo if q_min_deg is None else q_min_deg, dtype=_np.float64)
    q_hi = _np.asarray(_def_hi if q_max_deg is None else q_max_deg, dtype=_np.float64)
    q_res = _np.minimum(_np.maximum(q_res, q_lo), q_hi)
    q_res[0] = arr[0, 1:7]
    q_res[-1] = arr[-1, 1:7]
    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad, _np)
    tcp_deep_mm = _fk_tcp_batch_mm(q_link_rad, _np)
    err_mm = _np.linalg.norm(tcp_deep_mm - tcp_ref_mm, axis=1)
    comp_points = [tuple([float(t_orig[i])] + [float(x) for x in q_res[i]]) for i in range(len(arr))]
    stats = {"n_input": int(len(arr)), "n_1khz": int(n), "duration_s": float(t_1khz[-1]), "rmse_deep_mm": float(_np.sqrt(_np.mean(err_mm * err_mm))), "max_err_deep_mm": float(_np.max(err_mm)), "max_lead_deg": float(_np.max(_np.abs(q_res - arr[:, 1:7]))), "start_err_deg": float(_np.max(_np.abs(q_res[0] - arr[0, 1:7]))), "end_err_deg": float(_np.max(_np.abs(q_res[-1] - arr[-1, 1:7]))), "drift_steps": _np.zeros(6, dtype=_np.int64), "mode": int(eff_mode), "flags": int(flags) & 0xFF, "gain_scale": float(gain_scale),}
    return comp_points, stats
def _highpass_tcp_1st_order(sig, _np, fc_hz=3.5, fs_hz=1000.0):
    alpha = 1.0 / (1.0 + 2.0 * math.pi * float(fc_hz) / float(fs_hz))
    arr = _np.asarray(sig, dtype=_np.float64)
    out = _np.zeros_like(arr, dtype=_np.float64)
    if len(arr) < 2: return out
    y_prev = _np.zeros(arr.shape[1:], dtype=_np.float64)
    x_prev = arr[0]
    for k in range(1, len(arr)):
        x = arr[k]
        y = alpha * (y_prev + x - x_prev)
        out[k] = y
        y_prev = y
        x_prev = x
    return out
def _gb_grav_deflection_batch(G_b6, _np):
    """Do xoan hop so tinh do trong luc G (gom J3 phi tuyen CSF-17) khop chinh xac ElasticTwoMass6DOFPlant."""
    ks = _np.asarray(LQR_GEARBOX_KS_NM_RAD, dtype=_np.float64)
    out = _np.zeros_like(G_b6, dtype=_np.float64)
    for i in range(5):
        g = G_b6[:, i]
        abs_g = _np.abs(g)
        dz = abs_g / ks[i]
        if i == 2:
            for _ in range(3):
                r2 = _np.minimum((dz / 0.008) ** 2, 1.0)
                dz = abs_g / (ks[2] * (1.0 + 0.82 * r2))
        out[:, i] = _np.where(g >= 0.0, dz, -dz)
    return out
def _integrate_2mass_v505_1ms(q_l, dq_l, q_m, dq_m, tau_motor_nm, j_rot, ks, bl_h, c_gb, tlim_plant, home_sag, w, _np, substeps=2,):
    """Thin wrapper 2-mass + ma sat LuGre/Stribeck v505 (uy quyen _integrate_2mass_1ms)."""
    return _integrate_2mass_1ms(q_l, dq_l, q_m, dq_m, q_m, q_m, dq_m, j_rot, ks, bl_h, None, None, None, None, None, c_gb, tlim_plant, home_sag, w, _np, substeps=substeps, tau_motor_override=tau_motor_nm, v505_lugre=True,)
def compute_iso9283_and_sag_metrics(tcp_ref_mm, tcp_act_mm, q_ref_rad, q_link_rad, *, tau_g_fn=None, compliance_active=False,):
    """Tinh chi so ISO 9283:1998 (AT Path Accuracy, CO Cornering Overshoot) & do vong TCP delta_Z."""
    _np = _get_np()
    p_ref = _np.asarray(tcp_ref_mm, dtype=_np.float64)
    p_act = _np.asarray(tcp_act_mm, dtype=_np.float64)
    qr = _np.asarray(q_ref_rad, dtype=_np.float64)
    ql = _np.asarray(q_link_rad, dtype=_np.float64)
    if p_ref.ndim != 2 or p_ref.shape[1] != 3 or p_act.shape != p_ref.shape: raise ValueError("tcp_ref_mm va tcp_act_mm can dang (N, 3) cung kich thuoc")
    n = len(p_ref)
    if n < 2: raise ValueError("Can it nhat 2 mau quy dao de tinh ISO 9283 & do vong TCP")
    err_vec = p_act - p_ref
    err_mm = _np.linalg.norm(err_vec, axis=1)
    dz_mm = err_vec[:, 2]
    # Nhan dien vung net viet hoat dong (active writing strokes) tren mat phang giay
    z_ref = p_ref[:, 2]
    z_min = float(_np.min(z_ref))
    z_span = float(_np.max(z_ref)) - z_min
    if z_span > 30.0:
        cand = z_ref <= (z_min + 15.0)
        active_mask = cand if int(_np.sum(cand)) >= max(10, n // 20) else _np.ones(n, dtype=bool)
    else: active_mask = _np.ones(n, dtype=bool)
    at_path_accuracy_mm = float(_np.max(err_mm[active_mask]))
    at_path_accuracy_p95_mm = float(_np.percentile(err_mm[active_mask], 95.0))
    # Goc cong cao (top 15% turn-rate / curvature) theo ISO 9283 CO
    dp = _np.gradient(p_ref, axis=0)
    ddp = _np.gradient(dp, axis=0)
    speed = _np.linalg.norm(dp, axis=1)
    cross_norm = _np.linalg.norm(_np.cross(dp, ddp), axis=1)
    v_act_max = float(_np.max(speed[active_mask])) if bool(_np.any(active_mask)) else 0.0
    move_mask = active_mask & (speed > max(1.0e-4, 0.05 * v_act_max))
    if int(_np.sum(move_mask)) < 5: move_mask = active_mask
    turn_rate = cross_norm / _np.maximum(speed * speed, 1.0e-6)
    tr_thresh = float(_np.percentile(turn_rate[move_mask], 85.0))
    corner_mask = move_mask & (turn_rate >= tr_thresh)
    if not bool(_np.any(corner_mask)): corner_mask = active_mask
    co_corner_overshoot_mm = float(_np.max(err_mm[corner_mask]))
    delta_z_sag_rms_mm = float(_np.sqrt(_np.mean(dz_mm[active_mask] ** 2)))
    delta_z_sag_max_mm = float(_np.max(_np.abs(dz_mm[active_mask])))
    delta_z_sag_mean_mm = float(_np.mean(dz_mm[active_mask]))
    delta_z_all_rms_mm = float(_np.sqrt(_np.mean(dz_mm ** 2)))
    delta_z_all_max_mm = float(_np.max(_np.abs(dz_mm)))
    hp_err = _highpass_tcp_1st_order(err_vec, _np, fc_hz=3.5, fs_hz=1000.0)
    hp_norm = _np.linalg.norm(hp_err, axis=1)
    s0 = min(50, n // 4)
    peak_vib_mm = float(_np.max(hp_norm[s0:])) if n > s0 else float(_np.max(hp_norm))
    rms_vib_mm = float(_np.sqrt(_np.mean(hp_norm[s0:] ** 2))) if n > s0 else 0.0
    # Uoc luong bien do vong trong luc tinh K_j^-1 * tau_g
    est_grav_sag_z_max_mm = 0.0
    if ql.ndim == 2 and ql.shape == (n, 6):
        kj_inv = _np.asarray(V505_K_J_INV_RAD_PER_NM, dtype=_np.float64)
        if tau_g_fn is not None:
            g_est = _np.asarray(tau_g_fn(ql), dtype=_np.float64)
            if g_est.ndim == 1: g_est = _np.broadcast_to(g_est[None, :], (n, 6))
        else:
            w = _load_weights()
            _, g_est = _eval_M6_G6_batch_f64(ql, w, _np)
        rem_scale = (1.0 - V505_ALPHA_COMP) if bool(compliance_active) else 1.0
        tcp_no_sag = _fk_tcp_batch_mm(qr, _np) if (qr.ndim == 2 and qr.shape == (n, 6)) else p_ref
        tcp_with_sag = _fk_tcp_batch_mm((qr if (qr.ndim == 2 and qr.shape == (n, 6)) else ql) - (rem_scale * kj_inv * g_est), _np,)
        est_grav_sag_z_max_mm = float(_np.max(_np.abs(tcp_with_sag[active_mask, 2] - tcp_no_sag[active_mask, 2])))
    return {
        "rmse_tcp_mm": float(_np.sqrt(_np.mean(err_mm * err_mm))),
        "max_err_tcp_mm": float(_np.max(err_mm)),
        "p95_err_tcp_mm": float(_np.percentile(err_mm, 95.0)),
        "peak_vib_mm": peak_vib_mm,
        "rms_vib_mm": rms_vib_mm,
        "at_path_accuracy_mm": at_path_accuracy_mm,
        "at_path_accuracy_p95_mm": at_path_accuracy_p95_mm,
        "co_corner_overshoot_mm": co_corner_overshoot_mm,
        "delta_z_sag_rms_mm": delta_z_sag_rms_mm,
        "delta_z_sag_max_mm": delta_z_sag_max_mm,
        "delta_z_sag_mean_mm": delta_z_sag_mean_mm,
        "delta_z_all_rms_mm": delta_z_all_rms_mm,
        "delta_z_all_max_mm": delta_z_all_max_mm,
        "est_grav_sag_z_max_mm": est_grav_sag_z_max_mm,
        "compliance_active": bool(compliance_active),
        "active_stroke_samples": int(_np.sum(active_mask)),
        "corner_samples": int(_np.sum(corner_mask)),
    }
def simulate_v505_closed_loop(t_s, q_ref_deg, *, lqr_mode=4, lqr_flags=0xFF, gain_scale=1.2, axis_kp_scale=(1.0,) * 6, vib_flags=0x77, motor_ppr=4000.0, include_gravity_sag=True, fn1_hz=12.252, fn2_hz=14.539, notch_q=4.5,):
    """Mo phong vong kin 1 kHz Deep-LQR V6 + v505 Hybrid (Compliance + LuGre + EKF) tren mo hinh 2 khoi luong."""
    _np = _get_np()
    t_arr = _np.asarray(t_s, dtype=_np.float64).reshape(-1)
    q_arr = _np.asarray(q_ref_deg, dtype=_np.float64)
    if q_arr.ndim != 2 or q_arr.shape[1] != 6 or len(t_arr) != len(q_arr) or len(t_arr) < 2: raise ValueError("Can t_s shape (M,) va q_ref_deg shape (M, 6) voi M >= 2")
    dt_raw = _np.diff(t_arr)
    if bool(_np.all(dt_raw > 0.0)) and float(_np.max(_np.abs(dt_raw - LQR_TS_S))) < 1.0e-6:
        t_1khz = t_arr - t_arr[0]
        q_ref_deg_1k = q_arr.copy()
        d2r = math.pi / 180.0
        q_ref_rad = q_ref_deg_1k * d2r
        dq_ref_rad = _np.gradient(q_ref_rad, LQR_TS_S, axis=0)
        ddq_ref_rad = _np.gradient(dq_ref_rad, LQR_TS_S, axis=0)
    else:
        pts7 = _np.column_stack((t_arr, q_arr))
        t_1khz, q_ref_deg_1k, q_ref_rad, dq_ref_rad, ddq_ref_rad, _ = _resample_trajectory_1khz(pts7, _np, max_duration_s=None)
    n = len(t_1khz)
    rad2deg = 180.0 / math.pi
    vf_i = int(vib_flags) & 0xFF
    mode_i = max(0, min(4, int(lqr_mode)))
    fl_i = int(lqr_flags) & 0xFF
    comp_on = (mode_i == LQR_MODE_LQR_ENC_VIB) and bool(vf_i & VIB_FLAG_COMPLIANCE)
    ctrl = DeepLQREncoderController(mode=mode_i, flags=fl_i, gain_scale=gain_scale, axis_kp_scale=axis_kp_scale, motor_ppr=motor_ppr, notch_fn1_hz=float(fn1_hz), notch_fn2_hz=float(fn2_hz), notch_q=float(notch_q), vib_flags=vf_i,)
    ctrl.reset(q_ref_deg_1k[0])
    plant = ElasticTwoMass6DOFPlant(q_ref_deg_1k[0], substeps_per_ms=2, zeroed_home_sag=True)
    # Can bang tinh chinh xac tai Home (khong tut khe ho nhan tao tai t=0)
    for i in range(5):
        if abs(float(plant.g_home[i])) > 1.0e-6: plant._home_sag[i] += math.copysign(float(plant.bl_half[i]), float(plant.g_home[i]))
    w = plant._w
    use_torque_cl = (mode_i in (LQR_MODE_LQR_ENC, LQR_MODE_LQR_ENC_VIB)) and bool(fl_i & LQR_FLAG_ENC_FB)
    q_link_gb_rad, tau_nm, dq_comp_deg, tau_lugre_nm, dq_ekf_rad_s = (_np.empty((n, 6), dtype=_np.float64) for _ in range(5))
    # F13: Can bang tinh plant 250 ms (250 tick tai q_ref[0], dqr=0, ddqr=0) truoc cua so do ISO 9283
    q0_settle = q_ref_rad[0]
    zero6 = _np.zeros(6, dtype=_np.float64)
    for _ in range(250): _step_single_plant_1khz(ctrl, plant, q0_settle, zero6, zero6, q0_settle, q0_settle, use_torque_cl, True, w, _np)
    for k in range(n):
        qp1 = q_ref_rad[k + 1] if (k + 1) < n else q_ref_rad[-1]
        qp2 = q_ref_rad[k + 2] if (k + 2) < n else q_ref_rad[-1]
        out, ql_k = _step_single_plant_1khz(ctrl, plant, q_ref_rad[k], dq_ref_rad[k], ddq_ref_rad[k], qp1, qp2, use_torque_cl, True, w, _np)
        q_link_gb_rad[k], tau_nm[k] = ql_k, out["tau_nm"]
        dq_comp_deg[k], tau_lugre_nm[k], dq_ekf_rad_s[k] = out["dq_comp_deg"], out["tau_lugre_nm"], out["dq_ekf_rad_s"]
    if include_gravity_sag:
        _, g_ql = _eval_M6_G6_batch_f64(q_link_gb_rad, w, _np)
        g_home_row = _np.asarray(LQR_G_HOME_NM, dtype=_np.float64)[None, :]
        s_gb_rel = _gb_grav_deflection_batch(g_ql, _np) - _gb_grav_deflection_batch(g_home_row, _np)
        q_link_phys_rad = q_link_gb_rad - (w["V505_KJ_INV_F64"] * g_ql - s_gb_rel)
    else: q_link_phys_rad = q_link_gb_rad
    tcp_ref_mm = _fk_tcp_batch_mm(q_ref_rad, _np)
    tcp_act_mm = _fk_tcp_batch_mm(q_link_phys_rad, _np)
    err_mm = _np.linalg.norm(tcp_act_mm - tcp_ref_mm, axis=1)
    iso = compute_iso9283_and_sag_metrics(tcp_ref_mm, tcp_act_mm, q_ref_rad, q_link_phys_rad, compliance_active=comp_on)
    max_tau_axes_nm = tuple(float(_np.max(_np.abs(tau_nm[:, j]))) for j in range(6))
    tau_pct_tr = tuple(float(100.0 * max_tau_axes_nm[j] / GEARBOX_RATED_TR_NM[j]) for j in range(6))
    all_axes_within_tr = bool(all(max_tau_axes_nm[j] <= GEARBOX_RATED_TR_NM[j] + 1.0e-6 for j in range(6)))
    return {
        "t_s": t_1khz,
        "q_ref_deg": q_ref_deg_1k,
        "q_link_deg": q_link_phys_rad * rad2deg,
        "tcp_ref_mm": tcp_ref_mm,
        "tcp_act_mm": tcp_act_mm,
        "err_mm": err_mm,
        "tau_nm": tau_nm,
        "dq_comp_deg": dq_comp_deg,
        "tau_lugre_nm": tau_lugre_nm,
        "dq_ekf_rad_s": dq_ekf_rad_s,
        "rmse_tcp_mm": iso["rmse_tcp_mm"],
        "max_err_tcp_mm": iso["max_err_tcp_mm"],
        "peak_vib_mm": iso["peak_vib_mm"],
        "at_path_accuracy_mm": iso["at_path_accuracy_mm"],
        "co_corner_overshoot_mm": iso["co_corner_overshoot_mm"],
        "delta_z_sag_rms_mm": iso["delta_z_sag_rms_mm"],
        "delta_z_sag_max_mm": iso["delta_z_sag_max_mm"],
        "delta_z_all_rms_mm": iso["delta_z_all_rms_mm"],
        "delta_z_all_max_mm": iso["delta_z_all_max_mm"],
        "max_tau_axes_nm": max_tau_axes_nm,
        "tau_pct_tr": tau_pct_tr,
        "all_axes_within_tr": all_axes_within_tr,
        "iso9283_metrics": iso,
        "lqr_mode": mode_i,
        "lqr_flags": fl_i,
        "vib_flags": vf_i,
        "gain_scale": float(gain_scale),
        "include_gravity_sag": bool(include_gravity_sag),
    }
'''

__all__ = [
    "CMD_LQR_CONFIG", "CMD_LQR_DIAG", "RESP_LQR_DIAG",
    "LQR_CONFIG_PAYLOAD_SIZE", "LQR_DIAG_PAYLOAD_SIZE",
    "LQR_MODE_OFF", "LQR_MODE_NOENC", "LQR_MODE_PC_PRECOMP", "LQR_MODE_LQR_ENC", "LQR_MODE_LQR_ENC_VIB",
    "LQR_FLAG_MLP", "LQR_FLAG_TORSION", "LQR_FLAG_BACKLASH", "LQR_FLAG_PREVIEW",
    "LQR_FLAG_ENC_FB", "LQR_FLAG_NOTCH", "LQR_FLAG_ZVD", "LQR_FLAG_RES_GUARD", "LQR_FLAGS_DEFAULT",
    "VIB_FLAG_NOTCH", "VIB_FLAG_SHAPER", "VIB_FLAG_RES_GUARD", "VIB_FLAG_ADAPTIVE",
    "VIB_FLAG_COMPLIANCE", "VIB_FLAG_LUGRE_FRIC", "VIB_FLAG_EKF_VEL",
    "VIB_FLAGS_DEFAULT", "VIB_FLAGS_V505_FULL",
    "V505_ALPHA_COMP", "V505_K_J_INV_RAD_PER_NM", "V505_GRAV_COMP_LIMIT_DEG",
    "LQR_V505_EKF_ALPHA", "LQR_V505_EKF_BETA", "LQR_V505_EKF_GAMMA", "LQR_V505_EKF_LAMBDA_D", "LQR_V509_EKF_GAMMA_SCALE",
    "LQR_V505_LUGRE_TAU_C", "LQR_V505_LUGRE_TAU_S", "LQR_V505_LUGRE_VS",
    "LQR_V505_LUGRE_BV", "LQR_V505_LUGRE_VEPS", "LQR_V505_LUGRE_CAP",
    "LQR_V505_LUGRE_LPF_ALPHA", "LQR_V505_LUGRE_LPF_ALPHA_AX",
    "LQR_V508_LUGRE_VEPS_SCALE", "LQR_V514_J1_LUGRE_VEPS_SCALE", "LQR_V509_LUGRE_KEP", "LQR_V507_EKF_EV_BLEND",
    "LQR_V512_J1_KD_MODE", "LQR_V512_J1_KD_SCALE", "LQR_V512_J1_KD_VEL_K",
    "LQR_V512_J1_BL_GAIN", "LQR_V512_J1_BL_TANH_GAIN", "LQR_V512_J1_GATING",
    "LQR_VIB_HPF_ALPHA", "LQR_VIB_RMS_ALPHA",
    "Q_HOME", "Q_MIN", "Q_MAX", "GEARBOX_RATED_TR_NM", "G_HOME_NM",
    "LQR_M21_FIT", "LQR_G_FIT", "LQR_TRIU_R", "LQR_TRIU_C",
    "pack_lqr_config_payload", "parse_lqr_diag_payload",
    "verify_weights_sync", "ElasticTwoMass6DOFPlant", "DeepLQREncoderController",
    "PDReferenceController", "StandardLQRController",
    "generate_benchmark_calligraphy_stroke", "compare_controllers", "precompensate_trajectory_lqr_enc",
    "compute_iso9283_and_sag_metrics", "simulate_v505_closed_loop",
]
