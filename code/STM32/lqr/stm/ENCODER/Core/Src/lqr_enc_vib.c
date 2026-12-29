/**
 * @file lqr_enc_vib.c
 * @brief Modular 1 kHz Deep-LQR v6 Encoder Closed-Loop & Vibration Suppression Implementation
 *
 * Implements the complete 6-DOF closed-loop LQR v6 controller, Q31 input shaper,
 * K1/K2/K3 Biquad Notch filters, Campbell Anti-Resonance Speed Guard, encoder
 * fault detection/fallback, and vibration RMS/Goertzel diagnostics.
 *
 * Memory placement:
 *  - ROBOT_LQR_DTCM_CONST is deliberately left empty so the 50.3 KB MLP weight
 *    tables in stm32_deep_lqr_thuphap_6dof.h reside in cached Flash (.rodata),
 *    never in NOLOAD .dtcm.
 *  - All mutable module state resides in a single static .bss struct initialized
 *    cleanly by lqr_enc_vib_init().
 */

#include "lqr_enc_vib.h"
#include "stm32_deep_lqr_thuphap_6dof.h"

#include <limits.h>
#include <math.h>
#include <string.h>

/* === Mathematical & Physical Constants (Pure Float32 — Zero double in Hot Path) === */
#define LQR_FS_HZ_F                   (1000.0f)
#define LQR_PI_F                      (3.14159265358979323846f)
#define LQR_TWO_PI_F                  (6.28318530717958647692f)
#define LQR_RAD_TO_DEG_F              (57.2957795130823208768f)
#define LQR_INV_TS_F                  (1000.0f)
#define LQR_INV_TS2_F                 (1000000.0f)

/* v505 Hybrid Compliance + Soft LuGre/Stribeck + 3-State EKF Constants (Wave 1 SSOT) */
#define LQR_V505_COMP_ALPHA           (0.985f)
#define LQR_V505_COMP_LIM_RAD         (0.00610865238f) /* +-0.35 deg = 0.35 * pi / 180 */
#define LQR_V505_COMP_LPF_ALPHA       (0.125f)         /* 8-ms bumpless LPF on compliance toggle */
#define LQR_V505_COMP_DECAY           (0.875f)
#define LQR_V505_LUGRE_LPF_ALPHA      (0.52f)          /* v509 LPF on Coulomb/Stribeck component (1-1 C/Python parity) */
#define LQR_V508_LUGRE_VEPS_SCALE     (1.20f)          /* v509 1.20x softer LuGre tanh slope across zero-crossing */
#define LQR_V509_LUGRE_KEP            (20.0f)          /* v509 LuGre FF ep-feed gain (isolated to en_lugre_fric branch) */
#define LQR_V505_LUGRE_BLEND_ALPHA    (0.125f)         /* 8-ms bumpless blend for DOB friction transition */
#define LQR_V505_EKF_LAMBDA_D         (0.940f)         /* v509 EKF accel decay (1-1 C/Python parity) */
#define LQR_V507_EKF_EV_BLEND         (0.16f)          /* v509 Parallel EKF damping blend: 0.84*dq_AB + 0.16*dq_EKF */
#define LQR_V509_EKF_GAMMA_SCALE      (0.60f)          /* v509 EKF gamma scale applied once at DTCM init (0 hot-path FLOP) */
#if (LQR_V512_J1_KD_MODE != 1U)
#error "LQR_V512_J1_KD_MODE must be 1U (VEL_SCHED_KD_AND_BL_SQ)"
#endif
#define LQR_BEMF_WR_SKIP_THRESH       (0.4637f)        /* wr <= 0.4637 -> 1.12 - 0.38*wr^1.5 >= 1.0 (skip vsqrt) */
#define LQR_VIB_PEAK_VAR_THRESH_DEG2  (4.0e-6f)        /* 0.002^2 deg^2 (eliminates 6x 1kHz vsqrt.f32) */

#if defined(__GNUC__) && !defined(LQR_HOST_TEST)
#define LQR_HOT_ITCM                  __attribute__((section(".itcm_text"), optimize("O3", "no-tree-loop-distribute-patterns")))
#define LQR_HOT_ITCM_O2               __attribute__((section(".itcm_text"), optimize("O2", "no-tree-loop-distribute-patterns")))
#define LQR_ITCM_OS                   __attribute__((section(".itcm_text"), optimize("Os", "no-tree-loop-distribute-patterns")))
#define LQR_HOT_DTCM                  __attribute__((section(".dtcm"), aligned(32)))
#define LQR_HOT_DTCM_CTX              __attribute__((section(".dtcm.hot"), aligned(32)))
#define LQR_SEC_DTCM                  __attribute__((section(".dtcm.hot")))
#define LQR_NOINLINE                  __attribute__((noinline))
#define LQR_ALWAYS_INLINE             __attribute__((always_inline))
#define LQR_ALIGN8                    __attribute__((aligned(8)))
#if !defined(__clang__)
#define LQR_NOIPA                     __attribute__((noipa))
#else
#define LQR_NOIPA                     LQR_NOINLINE
#endif
#else
#define LQR_HOT_ITCM
#define LQR_HOT_ITCM_O2
#define LQR_ITCM_OS
#define LQR_HOT_DTCM
#define LQR_HOT_DTCM_CTX
#define LQR_SEC_DTCM
#define LQR_NOINLINE
#define LQR_ALWAYS_INLINE
#define LQR_ALIGN8
#define LQR_NOIPA                     LQR_NOINLINE
#endif
#if defined(__GNUC__) && !defined(__clang__)
#define LQR_NO_UNROLL                 _Pragma("GCC unroll 1")
#else
#define LQR_NO_UNROLL
#endif

#define LQR_CTX_INIT_MAGIC            (0x4C515236UL)

/* === Configuration Defaults, Encoder Guard, Shaper, LQR v6, Campbell & Vib Diagnostics === */
#define LQR_DEFAULT_GAIN_SCALE        (1.0f)
#define LQR_GAIN_SCALE_MIN            (0.05f)
#define LQR_GAIN_SCALE_MAX            (4.0f)
#define LQR_AXIS_KP_MILLI_DEF         (1000U)
#define LQR_AXIS_KP_MILLI_MAX         (4000U)
#define LQR_MILLI_TO_SCALE            (0.001f)
#define LQR_VIB_FN1_DEFAULT_HZ        (12.252f)
#define LQR_VIB_ZETA1_DEFAULT         (0.035f)
#define LQR_VIB_FN2_DEFAULT_HZ        (14.539f)
#define LQR_VIB_ZETA2_DEFAULT         (0.035f)
#define LQR_VIB_FN3_DEFAULT_HZ        (25.790f)
#define LQR_VIB_ZETA3_DEFAULT         (0.040f)
#define LQR_VIB_J3_LOCAL_HZ           (16.600f)
#define LQR_VIB_NOTCH_Q_DEFAULT       (4.5f)
#define LQR_VIB_NOTCH_Q_M3_RATIO      (5.0f / 4.5f)
#define LQR_VIB_NOTCH_Q_MIN           (0.5f)
#define LQR_VIB_NOTCH_Q_MAX           (30.0f)
#define LQR_VIB_NOTCH_Q_SCALE         (0.01f)
#define LQR_VIB_FN_MIN_HZ             (1.5f)
#define LQR_VIB_FN_MAX_HZ             (250.0f)
#define LQR_VIB_ZETA_MIN              (0.0f)
#define LQR_VIB_ZETA_MAX              (0.85f)
#define LQR_ENC_ANCHOR_MOVE_COUNTS    (4LL)
#define LQR_ENC_DT_TICKS_MAX          (8U)
#define LQR_ENC_FREEZE_TICKS_LIMIT    (300U)      /* v525: 300ms (>2x 150.5ms 2-Mode ZVD Shaper + HBS57 startup lag) */
#define LQR_ENC_UNMOVED_LIMIT_STEPS   (320U)      /* v525: 320st (~0.41deg K2 / ~0.29deg K3 > 120st Shaper + HBS57 lag) */
#define LQR_ENC_ALIVE_MIN_COUNTS      (2U)
#define LQR_ENC_FAULT_DECAY           (0.85f)
#define LQR_IDLE_INT_DECAY            (0.90f)
#define LQR_ZERO_SNAP_EPS             (1.0e-6f)
#define LQR_ALL_AXES_MASK             (0x3FU)
#define LQR_SHAPER_RING_LEN           (512U)
#define LQR_SHAPER_RING_MASK          (LQR_SHAPER_RING_LEN - 1U)
#define LQR_SHAPER_MAX_DELAY          (LQR_SHAPER_RING_LEN - 1U)
#define LQR_SHAPER_MAX_TAPS           (20U)
#define LQR_SHAPER_Q31_ONE            (2147483648LL)
#define LQR_SHAPER_INV_Q31_F          (4.656612873077392578125e-10f)
#define LQR_SHAPER_XFADE_TICKS        (32U)
#define LQR_SHAPER_XFADE_INV_F        (0.03125f)
#define LQR_REF_DQ_LPF_ALPHA          (0.50f)
#define LQR_REF_DDQ_LPF_ALPHA         (0.20f)
#define LQR_M_DIAG_FLOOR_KGM2         (2.5e-5f)
#define LQR_ACC_FILT_ALPHA            (0.12f)
#define LQR_DOB_START_TICK            (4U)
#define LQR_DOB_TAU_LIMIT_FRAC        (0.32f)
#define LQR_DOB_LEAK_KEEP             (0.960f)    /* v2_5: 4%/ms leaky DOB anti-windup (tracks dynamic dist, never pins 100%) */
#define LQR_DOB_TAU_BLEND             (0.50f)     /* v2_5: soft DOB contribution into tau_raw (kills positive-feedback runaway) */
#define LQR_ZINT_LEAK_KEEP            (0.992f)    /* v2_5: 125 ms leaky z_int anti-windup inside tau_raw */
#define LQR_ZINT_TAU_DOB_FRAC         (0.35f)     /* v2_5: cap z_int torque to 35% dob_lim (no double-stacking with DOB) */
#define LQR_DOB_SAG_ALPHA             (0.012f)
#define LQR_DOB_SAG_TORSION_WEIGHT    (0.45f)
#define LQR_DOB_VEL_K                 (45.0f)
#define LQR_DOB_VEL_MIN_DENOM         (0.12f)
#define LQR_STRIBECK_SCALE            (0.55f)
#define LQR_FRIC_TANH_DOB_GAIN        (50.0f)
#define LQR_FRIC_TANH_CMD_GAIN        (55.0f)
#define LQR_FRIC_EP_FEED_GAIN         (16.0f)
#define LQR_J3_TORSION_ITERS          (3U)
#define LQR_J3_TORSION_REF_RAD        (0.008f)
#define LQR_INV_J3_TORSION_REF_F      (125.0f)
#define LQR_J3_TORSION_STIFF_K        (0.82f)
#define LQR_BACKLASH_TANH_GAIN        (40.0f)
#define LQR_GEARED_AXES_COUNT         (5U)
#define LQR_BEMF_OFFSET               (1.12f)
#define LQR_BEMF_SLOPE                (0.38f)
#define LQR_BEMF_MIN                  (0.25f)
#define LQR_BEMF_MAX                  (1.0f)
#define LQR_BEMF_EPS                  (1.0e-6f)
#define LQR_TRIM_EP_DB_COUNTS         (2.4f)      /* v2_5: ~2.4 encoder counts per axis -> K6 ~0.216 deg @ 4000 CPR */
#define LQR_TRIM_EP_DB_FLOOR_RAD      (0.000262f) /* v2_5: 0.015 deg anti-noise floor for K1..K5 (replaces 0.252 deg global lock) */
#define LQR_TRIM_EP_DB_MAX_RAD        (0.0044f)   /* v2_5: 0.252 deg upper cap for coarse encoder CPR */
#define LQR_TRIM_EV_DB_COUNTS_S       (35.0f)     /* v2_5: per-axis velocity deadband scaling -> K6 ~0.055 rad/s */
#define LQR_TRIM_EV_DB_FLOOR_RAD_S    (0.008f)    /* v2_5: ~0.46 deg/s floor for K1..K5 (decoupled from ep deadband) */
#define LQR_TRIM_EV_DB_MAX_RAD_S      (0.080f)    /* v2_5: ~4.58 deg/s upper cap for coarse K6 1:1 quantization */
#define LQR_TRIM_KP_GAIN              (0.015f)
#define LQR_TRIM_EV_GAIN              (0.025f)
#define LQR_TRIM_EV_STOP_BOOST        (0.015f)
#define LQR_TRIM_ZINT_GAIN            (0.02f)
#define LQR_TRIM_INT_LIMIT            (0.02f)
#define LQR_TRIM_INT_DECAY            (0.995f)
#define LQR_TRIM_DOB_GAIN             (0.10f)
#define LQR_TRIM_DOB_W_FRAC           (0.30f)     /* v2_5: soft-cap DOB velocity contribution to 30% of trim_w_max */
#define LQR_TRIM_OMEGA_FRAC           (0.04f)
#define LQR_TRIM_AXIS_CAP_FRAC        (0.25f)
#define LQR_TRIM_MAX_STEP_HZ          (400.0f)
#define LQR_TRIM_LPF_ALPHA            (0.03f)     /* v523: fc ~4.8 Hz (>10x below driver loop) */
#define LQR_TRIM_SLEW_ALPHA_FRAC      (0.08f)
#define LQR_TRIM_DIR_CLAMP_FRAC       (0.35f)     /* v523: never brake >35% nominal speed or flip DIR */
#define LQR_TRIM_IDLE_DECAY           (0.85f)
#define LQR_AXIS_ACTIVE_TAIL_TICKS    (80U)       /* v523: 80 ms per-axis smooth damping window */
#define LQR_AXIS_ACTIVE_INV_RAMP_F    (0.025f)    /* 1 / 40.0f C0 fade-out over final 40 ms */
#define LQR_NOM_DQ_LPF_ALPHA          (0.05f)     /* v524: 20 ms nominal vel LPF (0 DIR flip down to ~40 Hz) */
#define LQR_NOM_QUIET_TICKS           (35U)       /* v524: quiet nom ticks before softening Anti-DIR for stop damping */
#define LQR_NOM_QUIET_RAMP_INV_F      (0.05f)     /* 1 / 20.0f smooth Anti-DIR release after quiet */
#define LQR_SHAPER_OMEGA_FRAC         (0.25f)     /* v2_5: 25% omega_max -> full unclipped ZVD tracking & <170ms drain */
#define LQR_SHAPER_MAX_STEP_HZ        (8000.0f)   /* v2_5: up to 8 kHz shaper trim (eliminates 2 kHz K2/K3 choke) */
#define LQR_SHAPER_DIR_CLAMP_FRAC     (0.45f)
#define LQR_SHAPER_JOINT_DIR_FRAC     (0.60f)
#define LQR_SHAPER_OFF_CAP_REV_DIV    (300.0f)    /* v2_5: 1.20 deg/axis (<1.50 deg hard cap) + 6-axis common-ratio rho sync */
#define LQR_PVT_PRIMARY_AXES          (3U)
#define LQR_Q46_SHIFT_BITS            (12U)
#define LQR_Q46_PER_STEP_S_SHIFTED_F  (42949.67296f)
#define LQR_INV_STRIBECK_VS_F         (1.0f / LQR_STRIBECK_VS_RAD_S)
#define LQR_CAMPBELL_BAND_SIGMA       (3.2f)
#define LQR_CAMPBELL_ZETA_MIN         (0.020f)
#define LQR_CAMPBELL_ZETA_MAX         (0.250f)
#define LQR_CAMPBELL_MIN_FMECH_HZ     (0.020f)
#define LQR_CAMPBELL_PERMILLE_MAX     (1000U)
#define LQR_CAMPBELL_PERMILLE_MIN     (750U)
#define LQR_CAMPBELL_STRUCT_AXES      (3U)
#define LQR_CAMPBELL_ORDER_COUNT      (3U)
#define LQR_CAMPBELL_MODE_COUNT       (3U)
#define LQR_CAMPBELL_CAND_COUNT       (14U)
#define LQR_CAMPBELL_BAND_MAX_PER_AX  (3U)
#define LQR_CAMPBELL_MIN_DEG_S        (0.20f)
#define LQR_RES_GUARD_DWELL_TICKS     (120U)    /* v526: >=120 ms steady in resonance band before drop */
#define LQR_RES_GUARD_CLEAR_TICKS     (80U)     /* v526: >=80 ms outside band hysteresis before release */
#define LQR_RES_GUARD_SLEW_DIV_TICKS  (2U)      /* v526: max +-1 permille / 2 ms (+-5 permille / 10 ms) */
#define LQR_RES_GUARD_SUB_TICKS       (5U)      /* v526: 5 ms decimated position ring for zero-bias acc */
#define LQR_RES_GUARD_HALF_K          (4U)      /* v526: H = 4 * 5 ms = 20 ms half-window */
#define LQR_RES_GUARD_AVG_M           (4U)      /* v526: 4 shifted 2nd differences (55 ms total span) */
#define LQR_RES_GUARD_RING_LEN        ((2U * LQR_RES_GUARD_HALF_K) + LQR_RES_GUARD_AVG_M)
#define LQR_RES_GUARD_ACC_MAX_RAD_S2  (0.12f)   /* v526: skip ResGuard while ramping |ddq| > 0.12 rad/s^2 */
#define LQR_RES_GUARD_INV_H_F         (50.0f)   /* 1 / 0.020 s */
#define LQR_RES_GUARD_INV_H2_F        (2500.0f) /* 1 / (0.020 s)^2 */
#define LQR_RES_GUARD_INV_M_F         (0.25f)   /* 1 / 4.0f */
#define LQR_RES_GUARD_RAMP_DECAY      (4U)      /* dwell decay per tick while ramping in band */
#define LQR_VIB_HPF_ALPHA             (0.9906f)
#define LQR_VIB_RMS_ALPHA             (0.0083f)
#define LQR_VIB_PEAK_RMS_THRESH_DEG   (0.002f)
#define LQR_GOERTZEL_BINS             (8U)
#define LQR_GOERTZEL_WINDOW_N         (250U)
#define LQR_GOERTZEL_POWER_FLOOR      (1.0e-12f)

/* === Immutable Lookup Tables (Flash .rodata) === */
/* Explicit forbidden joint speed bands [deg/s] from thong_so_nhung_stm32.json:
 *  - J1: [2.02..3.51] (2.81 deg/s stepper f0_J1), [52.07..70.45] (KTE 4x Mode 1)
 *  - J2: [1.06..3.39] (1.41 & 2.83 deg/s stick-slip/'ac ac'), [15.89..21.50], [31.78..42.99]
 *  - J3: [1.01..3.23] (1.34 & 2.69 deg/s 'ac ac'), [11.12..15.05] (13.1 deg/s), [19.73..30.10] (26.1 deg/s)
 */
static const float LQR_AVOID_BAND_LO_DEG_S[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 2.02f, 52.07f,  0.00f }, { 1.06f, 15.89f, 31.78f }, { 1.01f, 11.12f, 19.73f }
};
static const float LQR_AVOID_BAND_HI_DEG_S[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 3.51f, 70.45f,  0.00f }, { 3.39f, 21.50f, 42.99f }, { 3.23f, 15.05f, 30.10f }
};
static const float LQR_AVOID_BAND_MID_DEG_S[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 2.765f, 61.260f,  0.000f }, { 2.225f, 18.695f, 37.385f }, { 2.120f, 13.085f, 24.915f }
};
static const float LQR_AVOID_BAND_INV_HALF_W[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 1.0f / 0.745f, 1.0f / 9.190f, 0.000f },
    { 1.0f / 1.165f, 1.0f / 2.805f, 1.0f / 5.605f },
    { 1.0f / 1.110f, 1.0f / 1.965f, 1.0f / 5.185f }
};
static const float LQR_GEAR_OVER_2PI_F[LQR_CAMPBELL_STRUCT_AXES] = {
    18.0f / LQR_TWO_PI_F, 70.0f / LQR_TWO_PI_F, 100.0f / LQR_TWO_PI_F
};
static const uint16_t LQR_CAMPBELL_CANDIDATES[LQR_CAMPBELL_CAND_COUNT] = {
    1000U, 980U, 960U, 940U, 920U, 900U, 880U, 860U, 840U, 820U, 800U, 780U, 760U, 750U
};
static const float LQR_CAMPBELL_ALPHA_F[LQR_CAMPBELL_CAND_COUNT] = {
    1.00f, 0.98f, 0.96f, 0.94f, 0.92f, 0.90f, 0.88f, 0.86f, 0.84f, 0.82f, 0.80f, 0.78f, 0.76f, 0.75f
};
static const float LQR_GOERTZEL_FREQS_HZ[LQR_GOERTZEL_BINS] = {
    7.962f, 10.496f, 12.252f, 14.539f, 16.600f, 19.095f, 25.790f, 44.646f
};

/* DISC-03 Datasheet Gearbox Momentary Peak Torque Limit T_R [Nm]
 * (CSF-17-100-2UH = 54.0 Nm on J3, HPG-14A-33/-21 = 30.0 Nm on J4/J5) */
static const float LQR_TAU_DATASHEET_TR_NM[LQR_ENC_VIB_AXES] = { 22.5f, 128.0f, 54.0f, 30.0f, 30.0f, 0.85f };
/* SSOT exact integer gear ratios (J6 Direct Drive 1:1; used for Dynamic PPR scaling) */
static const uint32_t LQR_GEAR_RATIO_U32[LQR_ENC_VIB_AXES] = { 18U, 70U, 100U, 33U, 21U, 1U };
/* B1-I07-R05: Per-axis 1-ms encoder jump thresholds @ 4000 CPR (scaled dynamically by enc_cpr) */
static const int32_t LQR_ENC_MAX_JUMP_AXIS[LQR_ENC_VIB_AXES] = { 125, 115, 130, 135, 135, 85 };

/* Wave 1 SSOT v505 Tables (thong_so_nhung_stm32.json & ket_qua_phan_tich_lqr.json) */
static const float LQR_V505_KJ_INV_RAD_PER_NM[LQR_ENC_VIB_AXES] = { 1.49853e-4f, 7.7694e-5f, 1.19207e-4f, 2.57663e-4f, 2.80897e-4f, 1.6889039e-2f };
static const float LQR_V505_LUGRE_TAU_C[LQR_ENC_VIB_AXES]       = { 0.48f, 1.85f, 1.42f, 0.36f, 0.24f, 0.012f };
static const float LQR_V505_LUGRE_TAU_S[LQR_ENC_VIB_AXES]       = { 0.62f, 2.30f, 1.78f, 0.455f, 0.305f, 0.016f };
static const float LQR_V505_LUGRE_VS[LQR_ENC_VIB_AXES]          = { 0.035f, 0.030f, 0.028f, 0.040f, 0.045f, 0.055f };
static const float LQR_V505_LUGRE_BV[LQR_ENC_VIB_AXES]          = { 1.85f, 4.20f, 3.10f, 0.68f, 0.32f, 0.015f };
static const float LQR_V505_LUGRE_VEPS[LQR_ENC_VIB_AXES]        = { 0.018f, 0.014f, 0.012f, 0.020f, 0.022f, 0.030f };
static const float LQR_V505_LUGRE_CAP[LQR_ENC_VIB_AXES]         = { 5.625f, 32.0f, 13.5f, 7.5f, 6.625f, 0.2125f };
static const float LQR_V505_EKF_ALPHA[LQR_ENC_VIB_AXES]         = { 0.196654f, 0.242884f, 0.259106f, 0.248004f, 0.230574f, 0.142113f };
static const float LQR_V505_EKF_BETA[LQR_ENC_VIB_AXES]          = { 0.021481f, 0.033316f, 0.037933f, 0.035191f, 0.030137f, 0.010886f };
static const float LQR_V505_EKF_GAMMA[LQR_ENC_VIB_AXES]         = { 0.0011439f, 0.0022385f, 0.0027236f, 0.0024472f, 0.0019275f, 0.0004027f };

/* -------------------------------------------------------------------------- */
/* Internal Filter & Module State Types                                       */
/* -------------------------------------------------------------------------- */
typedef struct {
    float b0, b1, b2, a1, a2, z1, z2;
} lqr_biquad_t;

typedef struct {
    uint16_t delay_samples[LQR_SHAPER_MAX_TAPS];
    int64_t  weight_q31[LQR_SHAPER_MAX_TAPS];
    uint32_t tap_count;
    uint16_t max_delay; /* Fits in existing 4B struct tail padding (0 B DTCM delta) */
} lqr_shaper_taps_t;

typedef struct {
    lqr_shaper_taps_t active, prev, bank_ei, bank_2mode;
    float             xfade_bias[LQR_ENC_VIB_AXES]; /* F41B-04: C0 continuity bias across rapid switches */
    uint32_t          head;
    uint16_t          const_ticks;                  /* F41A-06: constant-ring bypass counter [0..512] */
    uint8_t           xfade_rem;
} lqr_shaper_q31_t;

typedef struct {
    uint32_t               init_magic;
    bool                   initialized, ref_primed, enc_prev_valid, vib_hpf_primed;
    bool                   last_is_moving, prev_trim_enabled, bench_active, prev_en_ekf;
    uint8_t                step_dt_ticks, catchup_hold_mask, goertzel_active_mask;

    /* LQR configuration (C30A F41A-05: axis_kp/kd_scale removed from DTCM -> computed in cold config) */
    uint8_t                mode, lqr_flags;
    float                  gain_scale;
    uint16_t               axis_kp_milli[LQR_ENC_VIB_AXES];

    /* Vibration configuration & cached Campbell mode reciprocals (campbell_mode_bw removed from DTCM) */
    uint8_t                shaper_mode, vib_flags;
    float                  fn1_hz, zeta1, fn2_hz, zeta2, notch_q;
    float                  campbell_mode_f[LQR_CAMPBELL_MODE_COUNT];
    float                  campbell_mode_inv_bw[LQR_CAMPBELL_MODE_COUNT];
    float                  campbell_mode_lo[LQR_CAMPBELL_MODE_COUNT];
    float                  campbell_mode_hi[LQR_CAMPBELL_MODE_COUNT];
    float                  campbell_min_mode_lo, campbell_max_mode_hi;

    /* Core Deep-LQR v6 state */
    stm32_deep_lqr_state_t lqr_st;

    /* Tracking & reference differentiation state (split int32 base + float frac for exact +-100 rev) */
    int32_t                enc_origin_steps[LQR_ENC_VIB_AXES], dh_origin_steps[LQR_ENC_VIB_AXES];
    int32_t                prev_nom_steps[LQR_ENC_VIB_AXES], prev_ref_base[LQR_ENC_VIB_AXES];
    float                  prev_ref_frac[LQR_ENC_VIB_AXES];
    int32_t                prev_wrapped_base[LQR_ENC_VIB_AXES];
    float                  prev_q_ref[LQR_ENC_VIB_AXES], dq_ref_filt[LQR_ENC_VIB_AXES], ddq_ref_filt[LQR_ENC_VIB_AXES];

    /* Encoder health, liveness proof & fault latch */
    int64_t                prev_enc_rel64[LQR_ENC_VIB_AXES], enc_anchor[LQR_ENC_VIB_AXES];
    int32_t                signed_unmoved_nom_steps[LQR_ENC_VIB_AXES];
    uint32_t               enc_total_abs_delta[LQR_ENC_VIB_AXES];
    uint16_t               enc_freeze_ticks[LQR_ENC_VIB_AXES];
    uint8_t                enc_glitch_hold[LQR_ENC_VIB_AXES], enc_glitch_score[LQR_ENC_VIB_AXES];
    uint8_t                catchup_held_ticks[LQR_ENC_VIB_AXES];
    uint8_t                enc_alive_mask, enc_ever_alive_mask, enc_fault_mask;

    /* Direct Form II Transposed Biquad Notch filters (K1: fn1, K2: fn2, K3: 16.60/25.79/fn2 Hz) */
    lqr_biquad_t           notch_k1, notch_k2_s1, notch_k3_s1, notch_k3_s2, notch_k3_s3;

    /* Vibration diagnostics (DC-blocking HPF, EWMA RMS, 8-bin Goertzel) */
    float                  vib_hp_prev_x[LQR_ENC_VIB_AXES], vib_hp_prev_y[LQR_ENC_VIB_AXES];
    float                  vib_var_deg2[LQR_ENC_VIB_AXES];
    float                  goertzel_coeff[LQR_GOERTZEL_BINS] LQR_ALIGN8;
    float                  goertzel_q1[LQR_ENC_VIB_AXES][LQR_GOERTZEL_BINS] LQR_ALIGN8;
    float                  goertzel_q2[LQR_ENC_VIB_AXES][LQR_GOERTZEL_BINS] LQR_ALIGN8;
    uint16_t               goertzel_n[LQR_ENC_VIB_AXES];
    bool                   vib_goertzel_ready;
    uint32_t               vib_sample_count;

    /* v505/v507 Hybrid Compliance + Soft LuGre + Parallel 3-State EKF + F41A-05 J3 torsion cache */
    float                  ekf_q_hat[LQR_ENC_VIB_AXES], ekf_dq_hat[LQR_ENC_VIB_AXES], ekf_d_acc[LQR_ENC_VIB_AXES];
    float                  v505_q_comp[LQR_ENC_VIB_AXES], v505_tau_lugre[LQR_ENC_VIB_AXES];
    float                  v505_tau_fric_state[LQR_ENC_VIB_AXES], v508_tau_fric_dob_state[LQR_ENC_VIB_AXES];
    float                  v505_comp_blend, v505_lugre_blend;
    float                  prev_j3_dz_lin, prev_j3_dz_out;

    /* Telemetry snapshots (DWT latest & worst-case execution time in us) */
    uint16_t               wcet_last_us, wcet_max_us, res_guard_permille;
    /* v526: ResGuard dwell, steady-speed ring & smooth slew-rate state (Flash .text cold, +0 B ITCM) */
    int32_t                res_nom_ring[LQR_CAMPBELL_STRUCT_AXES][LQR_RES_GUARD_RING_LEN];
    float                  res_dq_smooth[LQR_ENC_VIB_AXES];
    float                  res_acc_max_rad_s2;
    uint16_t               res_dwell_ticks, res_clear_ticks, res_raw_tgt_pm;
    uint8_t                res_ring_idx, res_ring_cnt, res_ring_sub, res_slew_div;
    float                  diag_tau_nm[LQR_ENC_VIB_AXES], diag_enc_err_deg[LQR_ENC_VIB_AXES];
    float                  diag_w_trim_deg_s[LQR_ENC_VIB_AXES];
    float                  w_trim_lpf[LQR_ENC_VIB_AXES];
    float                  w_trim_int[LQR_ENC_VIB_AXES];
    float                  shaper_w_lpf[LQR_ENC_VIB_AXES];
    float                  shaper_trim_int_steps[LQR_ENC_VIB_AXES];
    float                  shaper_prev_rf_tgt[LQR_ENC_VIB_AXES];
    float                  shaper_drf_lpf[LQR_ENC_VIB_AXES];
    float                  dq_nom_filt[LQR_ENC_VIB_AXES];
    int32_t                trim_consumed_ext[LQR_ENC_VIB_AXES];
    int32_t                shaper_base_trim[LQR_ENC_VIB_AXES];
    uint16_t               axis_active_ticks[LQR_ENC_VIB_AXES];
    uint8_t                axis_nom_quiet_ticks[LQR_ENC_VIB_AXES];
    bool                   trim_consumed_ext_valid;
    bool                   shaper_base_valid;
    bool                   shaper_draining;
    float                  diag_peak_freq_hz[LQR_ENC_VIB_AXES];

    /* Q31 Input Shaper metadata (ring hoisted to g_shaper_ring -> g_ctx stays compact < 2.7 KB) */
    float                  max_abs_ref_frac;
    bool                   shaper_tail_active;
    lqr_shaper_q31_t       shaper;
} lqr_enc_vib_ctx_t;

/* F31B-03 / Q31-03: Sentinel resides in NOLOAD .dtcm.hot (no static initializer);
 * main() clears it via lqr_enc_vib_preinit_dtcm() before lqr_enc_vib_init(). */
static uint8_t g_lqr_ctx_inited LQR_SEC_DTCM;

/* F41A-03: Compact hot controller context (< 2.7 KB) & hoisted 12 KB shaper ring in 0-wait DTCM */
static lqr_enc_vib_ctx_t g_ctx LQR_HOT_DTCM_CTX;
static int32_t g_shaper_ring[LQR_ENC_VIB_AXES][LQR_SHAPER_RING_LEN] LQR_HOT_DTCM_CTX;

static inline bool lqr_ctx_is_ready(void) {
    return (g_lqr_ctx_inited == 1U) && g_ctx.initialized && (g_ctx.init_magic == LQR_CTX_INIT_MAGIC);
}

static inline LQR_ALWAYS_INLINE void lqr_ensure_ready(void) {
    if (!lqr_ctx_is_ready()) {
        lqr_enc_vib_init();
    }
}

/* Zero-wait-state DTCM packed adaptive int16 MLP + transposed M21/G21/W3 + precomputed reciprocals + LUTs:
 * - silu_neg_lut[513][2] at offset 0 (pre-shifted 40*g(|u|/40) linear coeffs for 192x fast_silu_u40_f32/tick).
 * - tanh_lut[257][2] pre-shifted direct tanh(|x|) on [0, 6.4] for 23x fast_tanh_f32/tick (0 B extra DTCM).
 * - Per-row adaptive int16 quantization + per-column W1_q-derived h1_col_bound[96]
 *   (Qx0=16383, Qx1=16383, ssat #15 on BOTH xp0 & xp1, 0.97*INT32_MAX budget w/ q_x_cap=16384)
 *   guaranteeing 0 int32 SMLAD overflow even under arbitrary corrupted inputs & SIL-17 < 0.01 Nm. */
#define LQR_SILU_LUT_N                (512U)
#define LQR_SILU_LUT_STEP_F           (0.025f)
#define LQR_SILU_LUT_INV_STEP_F       (40.0f)
#define LQR_TANH_LUT_N                (256U)
#define LQR_TANH_LUT_STEP_F           (0.025f)
#define LQR_TANH_LUT_INV_STEP_F       (40.0f)
#define LQR_Q15_MAX_F                 (32766.0f)
#define LQR_Q_X0_F                    (16383.0f)
#define LQR_Q_X1_F                    (16383.0f)
#define LQR_SMLAD_ACC_SAFE_F          (2083059138.0f) /* 0.97 * INT32_MAX (64.4M margin, pure float32, 0 .f64) */

typedef struct {
    float inv_vs, inv_veps, tau_c, delta_s, bv, cap, damping, friction, strib_eff;
} lqr_fric_axis_t;

/* F41A-01: 32-byte aligned fused L2 meta + transposed L3 row (8 floats = 64-bit VLDM burst) */
typedef struct {
    float wb[2];                  /* {b2, w2_s} at offset +0 (8B-aligned for 1-cyc VLDM) */
    float w3[LQR_ENC_VIB_AXES];   /* w3_t[row][0..5] at offset +8 (8B-aligned for 3-cyc VLDM) */
} lqr_mlp_l23_row_t;

/* F41A-01 + F41A-03: Dedicated 0-wait DTCM MLP weights & LUTs (isolated from hot control scalars) */
typedef struct {
    /* Offset 0: pre-shifted 40*g linear coeffs (4,104 B, 8-byte aligned for 1-cyc VLDM) */
    float             silu_neg_lut[LQR_SILU_LUT_N + 1U][2] LQR_ALIGN8;
    /* Offset 4,104: pre-shifted direct tanh(|x|) on [0, 6.4] (2,056 B, 8-byte aligned) */
    float             tanh_lut[LQR_TANH_LUT_N + 1U][2] LQR_ALIGN8;
    float             b3[LQR_ENC_VIB_AXES] LQR_ALIGN8;
    float             nn_res_cap[LQR_ENC_VIB_AXES];
    /* F41A-01: 6-row packed adaptive int16 weights: 16 groups x {16, 48} col-pairs x 6 rows */
    uint32_t          w1_p[16][16][6] LQR_ALIGN8;
    float             w1_bs[96][2] LQR_ALIGN8;    /* {b1, w1_s} (u40 domain, every row 8B-aligned) */
    float             h1_inv_scale[96];           /* (LQR_Q_X1_F * 0.025f) / h1_col_bound[k] */
    uint32_t          w2_p[16][48][6] LQR_ALIGN8;
    lqr_mlp_l23_row_t l23[96] LQR_ALIGN8;         /* 32 B/row: {b2, w2_s, w3[0..5]} */
} lqr_dtcm_mlp_t;

/* F41A-03 + F41A-05: Compact 0-wait DTCM control/dynamics/encoder tables (< 3.5 KB).
 * Hot fric_ax[6] + effective gain tables sit at offset 0 (within +-1020 B Thumb-2 VLDR range);
 * bulk m21_t / g21_col sit at the tail (accessed via row pointers).
 * C30A DTCM reclaim: kp/kd/ki_low/high, obs_al/be_high, m_kd_cap & tau_tr_nm removed (-264 B). */
typedef struct {
    lqr_fric_axis_t fric_ax[LQR_ENC_VIB_AXES];
    float           kp_lo_eff[LQR_ENC_VIB_AXES], kp_d_eff[LQR_ENC_VIB_AXES];
    float           kd_lo_eff[LQR_ENC_VIB_AXES], kd_d_eff[LQR_ENC_VIB_AXES];
    float           ki_lo_eff[LQR_ENC_VIB_AXES], ki_d_eff[LQR_ENC_VIB_AXES];
    float           obs_al_lo[LQR_ENC_VIB_AXES], obs_al_d[LQR_ENC_VIB_AXES];
    float           obs_be_lo[LQR_ENC_VIB_AXES], obs_be_d[LQR_ENC_VIB_AXES];
    float           trim_kp_lo[LQR_ENC_VIB_AXES], trim_kp_hi[LQR_ENC_VIB_AXES];
    float           trim_w_max[LQR_ENC_VIB_AXES], trim_dw_max[LQR_ENC_VIB_AXES];
    float           ep_deadband_rad[LQR_ENC_VIB_AXES], inv_ep_deadband[LQR_ENC_VIB_AXES];
    float           ev_deadband_rad_s[LQR_ENC_VIB_AXES], inv_ev_deadband[LQR_ENC_VIB_AXES];
    float           shaper_w_max[LQR_ENC_VIB_AXES], shaper_off_cap_steps[LQR_ENC_VIB_AXES];
    float           trim_q46_scale[LQR_ENC_VIB_AXES];
    float           inv_omega_sched[LQR_ENC_VIB_AXES], inv_omega_max[LQR_ENC_VIB_AXES];
    float           inv_alpha_max[LQR_ENC_VIB_AXES], inv_omega_safe[LQR_ENC_VIB_AXES];
    float           inv_gearbox_ks[LQR_ENC_VIB_AXES], torsion_s_hom[LQR_ENC_VIB_AXES];
    float           preview_k_eff[LQR_ENC_VIB_AXES], tau_cap_nm[LQR_ENC_VIB_AXES];
    float           dob_lim_nm[LQR_ENC_VIB_AXES], inv_dob_denom_cap[LQR_ENC_VIB_AXES];
    float           comp_alpha_kj_inv[LQR_ENC_VIB_AXES];
    float           ekf_alpha[LQR_ENC_VIB_AXES], ekf_beta_inv_ts[LQR_ENC_VIB_AXES], ekf_gamma_inv_ts2[LQR_ENC_VIB_AXES];
    float           rad_per_step[LQR_ENC_VIB_AXES], steps_per_rad[LQR_ENC_VIB_AXES], rad_per_common[LQR_ENC_VIB_AXES];
    float           omega_max[LQR_ENC_VIB_AXES], alpha_max[LQR_ENC_VIB_AXES];
    float           q_home_dh_rad[LQR_ENC_VIB_AXES], q_min_dh_rad[LQR_ENC_VIB_AXES], q_max_dh_rad[LQR_ENC_VIB_AXES];
    float           m_kp_cap[LQR_ENC_VIB_AXES], j_rotor_refl[LQR_ENC_VIB_AXES];
    float           comp_torsion_gain[LQR_ENC_VIB_AXES], comp_backlash_gain[LQR_ENC_VIB_AXES], backlash_half_rad[LQR_ENC_VIB_AXES];
    float           kd_lpf_alpha[LQR_ENC_VIB_AXES], ka_ff_scale[LQR_ENC_VIB_AXES], dob_gamma[LQR_ENC_VIB_AXES];
    float           gear_over_2pi[LQR_CAMPBELL_STRUCT_AXES];
    float           avoid_band_lo[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX];
    float           avoid_band_hi[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX];
    float           avoid_band_mid[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX];
    float           avoid_band_inv_hw[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX];
    float           campbell_alpha_f[LQR_CAMPBELL_CAND_COUNT], goertzel_freqs_hz[LQR_GOERTZEL_BINS];
    /* Dynamic PPR / Encoder CPR state & scaled thresholds in 0-wait DTCM */
    int64_t         enc_max_follow_err_common[LQR_ENC_VIB_AXES];
    int32_t         steps_per_rev_i32[LQR_ENC_VIB_AXES], enc_unmoved_limit_steps[LQR_ENC_VIB_AXES];
    int32_t         enc_freeze_min_steps[LQR_ENC_VIB_AXES], enc_max_jump[LQR_ENC_VIB_AXES];
    int32_t         enc_max_follow_err_steps[LQR_ENC_VIB_AXES];
    uint16_t        enc_freeze_ticks_lim[LQR_ENC_VIB_AXES], campbell_candidates[LQR_CAMPBELL_CAND_COUNT];
    uint16_t        motor_ppr[LQR_ENC_VIB_AXES], enc_cpr[LQR_ENC_VIB_AXES];
    uint8_t         triu_r[16], triu_c[16], ppr_eq_enc[LQR_ENC_VIB_AXES];
    /* Tail pointer-addressed dynamics tables (F41A-04 column-major g21_col[21][5]) */
    float           g21_col[21][5] LQR_ALIGN8;
    float           m21_sp[10] LQR_ALIGN8;
    float           m21_t[16][24] LQR_ALIGN8;
} lqr_dtcm_ctrl_t;

static lqr_dtcm_mlp_t  g_dtcm_mlp  LQR_HOT_DTCM;
static lqr_dtcm_ctrl_t g_dtcm_ctrl LQR_HOT_DTCM;

/* -------------------------------------------------------------------------- */
/* Fast Float32 Math, 4-Row SMLAD Primitives & DTCM Sigmoid LUT               */
/* -------------------------------------------------------------------------- */

static inline uint32_t pack_i16x2(int16_t lo, int16_t hi) {
    return ((uint32_t)(uint16_t)lo) | (((uint32_t)(uint16_t)hi) << 16U);
}

/* F21A-03 (C25A): Hard-saturate both xp0 & xp1 lanes to signed 15-bit [-16384, +16383] (0 extra cycles)
 * guaranteeing 0 int32 SMLAD overflow even on +-1e6/NaN/Inf inputs. */
static inline LQR_ALWAYS_INLINE uint32_t pack_i32_to_i15x2(int32_t lo, int32_t hi) {
#if defined(__ARM_ARCH_7EM__) && !defined(LQR_HOST_TEST)
    int32_t slo;
    int32_t shi;
    uint32_t res;
    __asm__ ("ssat %0, #15, %1" : "=r" (slo) : "r" (lo));
    __asm__ ("ssat %0, #15, %1" : "=r" (shi) : "r" (hi));
    __asm__ ("pkhbt %0, %1, %2, lsl #16"
             : "=r" (res)
             : "r" (slo), "r" (shi));
    return res;
#else
    if (lo > 16383) { lo = 16383; } else if (lo < -16384) { lo = -16384; }
    if (hi > 16383) { hi = 16383; } else if (hi < -16384) { hi = -16384; }
    return pack_i16x2((int16_t)lo, (int16_t)hi);
#endif
}

static inline int32_t round_f32_to_i32(float x) {
#if defined(__ARM_FP) && !defined(LQR_HOST_TEST)
    float tmp;
    int32_t res;
    __asm__ ("vcvtn.s32.f32 %0, %2\n\t"
             "vmov %1, %0"
             : "=t" (tmp), "=r" (res)
             : "t" (x));
    return res;
#else
    if (!isfinite(x)) {
        return (x > 0.0f) ? INT32_MAX : ((x < 0.0f) ? INT32_MIN : 0);
    }
    if (x >= 2147483520.0f) { return INT32_MAX; }
    if (x <= -2147483648.0f) { return INT32_MIN; }
    return (int32_t)(x + ((x >= 0.0f) ? 0.5f : -0.5f));
#endif
}

/* Overflow-safe int64 -> float32 (always_inline -> 0 Flash veneers from ITCM-Os) */
static inline LQR_ALWAYS_INLINE float i64_parts_to_f32(uint32_t lo, uint32_t hi) {
    const float hi_adj = (float)(int32_t)hi + (float)(lo >> 31U);
    return (hi_adj * 4294967296.0f) + (float)(int32_t)lo;
}

static inline LQR_ALWAYS_INLINE float i64_to_f32(int64_t val) {
    const int32_t lo32 = (int32_t)val;
    if (val == (int64_t)lo32) { return (float)lo32; }
    const uint64_t u = (uint64_t)val;
    return i64_parts_to_f32((uint32_t)(u & 0xFFFFFFFFULL), (uint32_t)(u >> 32U));
}

/* Pure C FMA helpers (allow GCC -O3 Cortex-M7 scheduler to interleave FPU+INT pipelines across 2 neurons!) */
static inline LQR_ALWAYS_INLINE float lut2_fma_f32(const float pair[2], float t) {
    return pair[0] + (t * pair[1]);
}

static inline LQR_ALWAYS_INLINE float lut2_fma_add_f32(const float pair[2], float t, float base) {
    return base + (pair[0] + (t * pair[1]));
}

/* F41A-01 (C30A): Standalone 14-GPR 6-rowx16 (96-neuron) SMLAD layer kernel in .itcm_text.
 * 1 call per layer (eliminates 30x push/pop/BL overhead), 12x dual-issued LDR+SMLAD, 0 OOB. */
#if !defined(LQR_HOST_TEST) && (defined(__ARM_ARCH_7EM__) || defined(__ARM_FEATURE_DSP))
#define LQR_DOT6_COLPAIR(xv, o2, o3, o4, o5, o6, o7) \
    "ldr.w lr,  [r0, #" #o2 "]\n\t" \
    "smlad r3,  r11, " #xv ", r3\n\t" \
    "ldr.w r11, [r0, #" #o3 "]\n\t" \
    "smlad r4,  r12, " #xv ", r4\n\t" \
    "ldr.w r12, [r0, #" #o4 "]\n\t" \
    "smlad r5,  lr,  " #xv ", r5\n\t" \
    "ldr.w lr,  [r0, #" #o5 "]\n\t" \
    "smlad r6,  r11, " #xv ", r6\n\t" \
    "ldr.w r11, [r0, #" #o6 "]\n\t" \
    "smlad r7,  r12, " #xv ", r7\n\t" \
    "ldr.w r12, [r0, #" #o7 "]\n\t" \
    "smlad r8,  lr,  " #xv ", r8\n\t"

#define LQR_DOT6_COLPAIR3_HEAD \
    "ldr.w lr,  [r0, #80]\n\t" "smlad r3,  r11, r10, r3\n\t" \
    "ldr.w r11, [r0, #84]\n\t" "smlad r4,  r12, r10, r4\n\t" \
    "ldr.w r12, [r0, #88]\n\t" "smlad r5,  lr,  r10, r5\n\t" \
    "ldr.w lr,  [r0, #92]\n\t" "smlad r6,  r11, r10, r6\n\t" \
    "add   r0,  r0,  #96\n\t"  "smlad r7,  r12, r10, r7\n\t"

static LQR_HOT_ITCM LQR_NOIPA __attribute__((naked))
void lqr_dot6_layer96_itcm(
    const uint32_t *wp __attribute__((unused)),
    const uint32_t *xp __attribute__((unused)),
    uint32_t blk4_cnt __attribute__((unused)),
    int32_t out96[96] __attribute__((unused))) {
    __asm__ volatile (
        "push  {r4-r11, lr}\n\t"
        "add   r12, r3, #384\n\t"
        "sub   sp,  sp, #20\n\t"
        "stmia sp,  {r1, r2, r3, r12}\n\t"
        ".p2align 3\n\t"
        "0:\n\t"
        "movs  r3, #0\n\t" "movs  r4, #0\n\t" "movs  r5, #0\n\t"
        "movs  r6, #0\n\t" "movs  r7, #0\n\t" "movs  r8, #0\n\t"
        "ldrd  r9, r10, [r1, #0]\n\t"
        "ldr.w r11, [r0, #0]\n\t" "ldr.w r12, [r0, #4]\n\t"
        "subs  r2, r2, #1\n\t" "beq   2f\n\t"
        ".p2align 3\n\t"
        "1:\n\t"
        LQR_DOT6_COLPAIR(r9,   8, 12, 16, 20, 24, 28)
        "ldr.w r9,  [r1, #8]\n\t"
        LQR_DOT6_COLPAIR(r10, 32, 36, 40, 44, 48, 52)
        "ldr.w r10, [r1, #12]\n\t"
        LQR_DOT6_COLPAIR(r9,  56, 60, 64, 68, 72, 76)
        "ldr.w r9,  [r1, #16]!\n\t"
        LQR_DOT6_COLPAIR3_HEAD
        "ldr.w r11, [r0, #0]\n\t" "smlad r8,  lr,  r10, r8\n\t"
        "ldr.w r10, [r1, #4]\n\t" "subs  r2,  r2,  #1\n\t"
        "ldr.w r12, [r0, #4]\n\t" "bne   1b\n\t"
        "2:\n\t"
        LQR_DOT6_COLPAIR(r9,   8, 12, 16, 20, 24, 28)
        "ldr.w r9,  [r1, #8]\n\t"
        LQR_DOT6_COLPAIR(r10, 32, 36, 40, 44, 48, 52)
        "ldr.w r10, [r1, #12]\n\t"
        LQR_DOT6_COLPAIR(r9,  56, 60, 64, 68, 72, 76)
        LQR_DOT6_COLPAIR3_HEAD
        "ldrd  r1, r2, [sp, #8]\n\t"
        "smlad r8, lr, r10, r8\n\t"
        "stmia r1!, {r3-r8}\n\t"
        "cmp   r1, r2\n\t"
        "str.w r1, [sp, #8]\n\t"
        "ldrd  r1, r2, [sp, #0]\n\t"
        "bne   0b\n\t"
        "add   sp, sp, #20\n\t"
        "pop   {r4-r11, pc}\n\t"
    );
}
#undef LQR_DOT6_COLPAIR3_HEAD
#undef LQR_DOT6_COLPAIR
#else
static inline LQR_ALWAYS_INLINE int32_t lqr_smlad_step_host(int32_t acc, uint32_t w, uint32_t x) {
    const int32_t a0 = (int32_t)(int16_t)(w & 0xFFFFU);
    const int32_t a1 = (int32_t)(int16_t)(w >> 16U);
    const int32_t b0 = (int32_t)(int16_t)(x & 0xFFFFU);
    const int32_t b1 = (int32_t)(int16_t)(x >> 16U);
    return acc + ((a0 * b0) + (a1 * b1));
}

static LQR_NOINLINE void lqr_dot6_layer96_itcm(
    const uint32_t *wp, const uint32_t *xp, uint32_t blk4_cnt, int32_t out96[96]) {
    const uint32_t n_words = blk4_cnt << 2U;
    for (uint32_t rg = 0U; rg < 16U; ++rg) {
        int32_t a0 = 0, a1 = 0, a2 = 0, a3 = 0, a4 = 0, a5 = 0;
        for (uint32_t k = 0U; k < n_words; ++k) {
            const uint32_t xv = xp[k];
            a0 = lqr_smlad_step_host(a0, wp[0], xv);
            a1 = lqr_smlad_step_host(a1, wp[1], xv);
            a2 = lqr_smlad_step_host(a2, wp[2], xv);
            a3 = lqr_smlad_step_host(a3, wp[3], xv);
            a4 = lqr_smlad_step_host(a4, wp[4], xv);
            a5 = lqr_smlad_step_host(a5, wp[5], xv);
            wp += 6;
        }
        int32_t *const dst = &out96[rg * 6U];
        dst[0] = a0; dst[1] = a1; dst[2] = a2;
        dst[3] = a3; dst[4] = a4; dst[5] = a5;
    }
}
#endif

/* Fixed unit-range x30 quantization with ssat #15 (|xq0| <= 16384 -> 0 overflow, xp0[15]=0 pad) */
static inline void quantize_x30_unit_to_i15x2(const float x30[30], uint32_t dst_p[16]) {
    LQR_NO_UNROLL
    for (uint32_t k = 0U; k < 15U; ++k) {
        const int32_t q0 = round_f32_to_i32(x30[2U * k] * LQR_Q_X0_F);
        const int32_t q1 = round_f32_to_i32(x30[(2U * k) + 1U] * LQR_Q_X0_F);
        dst_p[k] = pack_i32_to_i15x2(q0, q1);
    }
    dst_p[15] = 0U;
}

/* Per-row adaptive int16 quantization into 6-row packed layout (sum(|W_q|)*q_x <= 0.900*INT32_MAX). */
static float quantize_row_adaptive_hex(
    const float *src, uint32_t n_even, float q_x_f,
    uint32_t (*dst_hex)[6], uint32_t lane, uint32_t *out_sum_abs_q) {
    float row_max = 1.0e-12f, row_l1 = 0.0f;
    for (uint32_t i = 0U; i < n_even; ++i) { row_max = fmaxf(row_max, fabsf(src[i])); }
    const float inv_row_max = 1.0f / row_max;
    for (uint32_t i = 0U; i < n_even; ++i) { row_l1 += fabsf(src[i]) * inv_row_max; }
    if (row_l1 < 1.0f) { row_l1 = 1.0f; }
    const float q_x_cap = q_x_f + 1.0f; /* Covers negative two's-complement rail (-16384 / -8192) */
    const float safe_budget = LQR_SMLAD_ACC_SAFE_F - (0.5f * (float)n_even * q_x_cap);
    const float q_lim = fminf(safe_budget / (row_l1 * q_x_cap), LQR_Q15_MAX_F);
    const float q_w_row = (q_lim >= 1.0f) ? (float)(int32_t)q_lim : 1.0f;
    const float inv_s = q_w_row * inv_row_max;
    uint32_t sum_abs_q = 0U;
    for (uint32_t k = 0U; k < (n_even >> 1U); ++k) {
        const float f0 = src[2U * k] * inv_s, f1 = src[(2U * k) + 1U] * inv_s;
        const int32_t q0 = (int32_t)(f0 + ((f0 >= 0.0f) ? 0.5f : -0.5f));
        const int32_t q1 = (int32_t)(f1 + ((f1 >= 0.0f) ? 0.5f : -0.5f));
        sum_abs_q += (uint32_t)((q0 < 0) ? -q0 : q0) + (uint32_t)((q1 < 0) ? -q1 : q1);
        dst_hex[k][lane] = pack_i16x2((int16_t)q0, (int16_t)q1);
    }
    if (out_sum_abs_q != NULL) { *out_sum_abs_q = sum_abs_q; }
    return row_max / (q_w_row * q_x_f);
}

static inline LQR_ITCM_OS float fast_exp_neg_f32(float x) {
    if (!(x > 0.0f)) { return 1.0f; } /* Returns 1.0f for x <= 0 AND NaN (guarantees finite gs) */
    if (x >= 14.0f) { return 0.0f; }
    const float u = x * 0.0625f;
    float t = 1.0f - (u * (1.0f - (u * (0.5f - (u * (0.16666667f - (u * 0.04166667f)))))));
    t *= t; t *= t; t *= t; t *= t;
    return t;
}

static inline LQR_ITCM_OS float fast_tanh_f32(float x) {
    if (!(x == x)) { return 0.0f; } /* Explicit NaN guard -> never returns -1.0f full torque */
    const float t = fminf(fabsf(x) * LQR_TANH_LUT_INV_STEP_F, (float)LQR_TANH_LUT_N);
    const float v = lut2_fma_f32(g_dtcm_mlp.tanh_lut[(uint32_t)t], t);
    return (x >= 0.0f) ? v : -v;
}

static inline __attribute__((unused)) float fast_silu_u40_f32(float u) {
    const float t = fminf(fabsf(u), (float)LQR_SILU_LUT_N);
    return lut2_fma_add_f32(g_dtcm_mlp.silu_neg_lut[(uint32_t)t], t, fmaxf(u, 0.0f));
}

static inline void fast_sincos_f32(float x, float *out_s, float *out_c) {
    const float TWO_OVER_PI = 0.63661977236758134308f;
    const float PI_OVER_2   = 1.57079632679489661923f;
    const int32_t q = round_f32_to_i32(x * TWO_OVER_PI);
    const float r = x - ((float)q * PI_OVER_2);
    const float r2 = r * r;
    const float s = r * (1.0f + (r2 * (-0.16666667f + (r2 * (0.0083333338f - (r2 * 0.0001984127f))))));
    const float c = 1.0f + (r2 * (-0.5f + (r2 * (0.041666668f - (r2 * 0.0013888889f)))));
    switch ((uint32_t)q & 3U) {
        case 0U: *out_s =  s; *out_c =  c; break;
        case 1U: *out_s =  c; *out_c = -s; break;
        case 2U: *out_s = -s; *out_c = -c; break;
        default: *out_s = -c; *out_c =  s; break;
    }
}

static LQR_NOINLINE LQR_HOT_ITCM void lqr_mlp_infer_itcm(
    const float x30[30],
    float tau_nn[LQR_ENC_VIB_AXES]) {
    /* Layer 1 (30->96, padded xp0[16] with xp0[15]=0 -> exact 4 blk4, 0.000000 Nm diff) */
    uint32_t xp0[16] LQR_ALIGN8;
    quantize_x30_unit_to_i15x2(x30, xp0);

    int32_t acc96[96] LQR_ALIGN8;
    uint32_t xp1[48] LQR_ALIGN8;
    lqr_dot6_layer96_itcm(&g_dtcm_mlp.w1_p[0][0][0], xp0, 4U, acc96);

    const lqr_dtcm_mlp_t *const mlp = &g_dtcm_mlp;
    const float (*const lut)[2] = mlp->silu_neg_lut;
    const float (*w1_bs)[2] = mlp->w1_bs;
    const float *h1_inv = mlp->h1_inv_scale;
    const int32_t *ap = acc96;
    uint32_t *xp1_out = xp1;
    LQR_NO_UNROLL
    for (uint32_t k = 0U; k < 24U; ++k) {
        const float u0 = w1_bs[0][0] + ((float)ap[0] * w1_bs[0][1]);
        const float u1 = w1_bs[1][0] + ((float)ap[1] * w1_bs[1][1]);
        const float u2 = w1_bs[2][0] + ((float)ap[2] * w1_bs[2][1]);
        const float u3 = w1_bs[3][0] + ((float)ap[3] * w1_bs[3][1]);
        const float t0 = fminf(fabsf(u0), (float)LQR_SILU_LUT_N);
        const float t1 = fminf(fabsf(u1), (float)LQR_SILU_LUT_N);
        const float t2 = fminf(fabsf(u2), (float)LQR_SILU_LUT_N);
        const float t3 = fminf(fabsf(u3), (float)LQR_SILU_LUT_N);
        const uint32_t i0 = (uint32_t)t0, i1 = (uint32_t)t1;
        const uint32_t i2 = (uint32_t)t2, i3 = (uint32_t)t3;
        const float p0 = fmaxf(u0, 0.0f), p1 = fmaxf(u1, 0.0f);
        const float p2 = fmaxf(u2, 0.0f), p3 = fmaxf(u3, 0.0f);
        const float a0 = lut[i0][0], b0 = lut[i0][1];
        const float a1 = lut[i1][0], b1 = lut[i1][1];
        const float a2 = lut[i2][0], b2 = lut[i2][1];
        const float a3 = lut[i3][0], b3 = lut[i3][1];
        const float h0 = p0 + (a0 + (t0 * b0));
        const float h1 = p1 + (a1 + (t1 * b1));
        const float h2 = p2 + (a2 + (t2 * b2));
        const float h3 = p3 + (a3 + (t3 * b3));
        const int32_t q0 = round_f32_to_i32(h0 * h1_inv[0]);
        const int32_t q1 = round_f32_to_i32(h1 * h1_inv[1]);
        const int32_t q2 = round_f32_to_i32(h2 * h1_inv[2]);
        const int32_t q3 = round_f32_to_i32(h3 * h1_inv[3]);
        xp1_out[0] = pack_i32_to_i15x2(q0, q1);
        xp1_out[1] = pack_i32_to_i15x2(q2, q3);
        ap += 4;
        w1_bs += 4;
        h1_inv += 4;
        xp1_out += 2;
    }

    /* Layer 2 (96->96, 12 blk4) + Layer 3 (96->6, 4-wide pipelined SiLU -> 0-stall L3 FMAs) */
    lqr_dot6_layer96_itcm(&g_dtcm_mlp.w2_p[0][0][0], xp1, 12U, acc96);

    float o0 = g_dtcm_mlp.b3[0], o1 = g_dtcm_mlp.b3[1], o2 = g_dtcm_mlp.b3[2];
    float o3 = g_dtcm_mlp.b3[3], o4 = g_dtcm_mlp.b3[4], o5 = g_dtcm_mlp.b3[5];
    const lqr_mlp_l23_row_t *l23 = g_dtcm_mlp.l23;
    ap = acc96;
    LQR_NO_UNROLL
    for (uint32_t k = 0U; k < 24U; ++k) {
        const float u0 = l23[0].wb[0] + ((float)ap[0] * l23[0].wb[1]);
        const float u1 = l23[1].wb[0] + ((float)ap[1] * l23[1].wb[1]);
        const float u2 = l23[2].wb[0] + ((float)ap[2] * l23[2].wb[1]);
        const float u3 = l23[3].wb[0] + ((float)ap[3] * l23[3].wb[1]);
        const float t0 = fminf(fabsf(u0), (float)LQR_SILU_LUT_N);
        const float t1 = fminf(fabsf(u1), (float)LQR_SILU_LUT_N);
        const float t2 = fminf(fabsf(u2), (float)LQR_SILU_LUT_N);
        const float t3 = fminf(fabsf(u3), (float)LQR_SILU_LUT_N);
        const uint32_t i0 = (uint32_t)t0, i1 = (uint32_t)t1;
        const uint32_t i2 = (uint32_t)t2, i3 = (uint32_t)t3;
        const float p0 = fmaxf(u0, 0.0f), p1 = fmaxf(u1, 0.0f);
        const float p2 = fmaxf(u2, 0.0f), p3 = fmaxf(u3, 0.0f);
        const float a0 = lut[i0][0], b0 = lut[i0][1];
        const float a1 = lut[i1][0], b1 = lut[i1][1];
        const float a2 = lut[i2][0], b2 = lut[i2][1];
        const float a3 = lut[i3][0], b3 = lut[i3][1];
        const float y0 = p0 + (a0 + (t0 * b0));
        const float y1 = p1 + (a1 + (t1 * b1));
        const float y2 = p2 + (a2 + (t2 * b2));
        const float y3 = p3 + (a3 + (t3 * b3));
        const float *const w0 = l23[0].w3;
        const float *const w1 = l23[1].w3;
        const float *const w2 = l23[2].w3;
        const float *const w3 = l23[3].w3;
        o0 += w0[0] * y0; o1 += w0[1] * y0; o2 += w0[2] * y0;
        o3 += w0[3] * y0; o4 += w0[4] * y0; o5 += w0[5] * y0;
        o0 += w1[0] * y1; o1 += w1[1] * y1; o2 += w1[2] * y1;
        o3 += w1[3] * y1; o4 += w1[4] * y1; o5 += w1[5] * y1;
        o0 += w2[0] * y2; o1 += w2[1] * y2; o2 += w2[2] * y2;
        o3 += w2[3] * y2; o4 += w2[4] * y2; o5 += w2[5] * y2;
        o0 += w3[0] * y3; o1 += w3[1] * y3; o2 += w3[2] * y3;
        o3 += w3[3] * y3; o4 += w3[4] * y3; o5 += w3[5] * y3;
        ap += 4;
        l23 += 4;
    }

    const float accs[LQR_ENC_VIB_AXES] = { o0, o1, o2, o3, o4, o5 };
    LQR_NO_UNROLL
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const float o = g_dtcm_mlp.nn_res_cap[i] * fast_tanh_f32(accs[i]);
        tau_nn[i] = isfinite(o) ? o : 0.0f;
    }
}

/* === Private Helper Functions === */
static inline LQR_ALWAYS_INLINE float clamp_f32(float val, float lo, float hi) { return fminf(fmaxf(val, lo), hi); }
static inline LQR_ALWAYS_INLINE float sanitize_f32(float val) { return isfinite(val) ? val : 0.0f; }

static LQR_ITCM_OS LQR_NOINLINE float decay_to_zero_slow_f32(float val, float factor) {
    const float next_val = val * factor;
    return (!isfinite(next_val) || (fabsf(next_val) < LQR_ZERO_SNAP_EPS)) ? 0.0f : next_val;
}
static inline LQR_ALWAYS_INLINE float decay_to_zero_f32(float val, float factor) {
    return (val != 0.0f) ? decay_to_zero_slow_f32(val, factor) : 0.0f;
}
static inline int32_t clamp_i64_to_i32(int64_t val) {
    return (val > (int64_t)INT32_MAX) ? INT32_MAX : ((val < (int64_t)INT32_MIN) ? INT32_MIN : (int32_t)val);
}
static inline void lqr_clear_shaper_tail_state(void) {
    g_ctx.max_abs_ref_frac = 0.0f;
    g_ctx.shaper_tail_active = false;
    g_ctx.shaper_draining = false;
    g_ctx.shaper_base_valid = false;
    (void)memset(g_ctx.shaper_base_trim, 0, sizeof(g_ctx.shaper_base_trim));
}
static inline LQR_ALWAYS_INLINE bool i64_sub_safe(int64_t a, int64_t b, int64_t *out) {
#if defined(__GNUC__) || defined(__clang__)
    return !__builtin_sub_overflow(a, b, out);
#else
    const uint64_t ua = (uint64_t)a, ub = (uint64_t)b, ud = ua - ub;
    if ((((ua ^ ub) & (ua ^ ud)) >> 63U) != 0ULL) { return false; }
    *out = (int64_t)ud;
    return true;
#endif
}
static inline bool i64_mul_u16_safe(int64_t a, uint16_t b, int64_t *out) {
    const int64_t lim = (int64_t)(INT64_MAX >> 16U);
    if ((a > lim) || (a < -lim)) { return false; }
    *out = a * (int64_t)b;
    return true;
}
static inline int32_t wrap_steps_turn(int32_t rel_steps, uint32_t axis, bool *out_is_multiturn) {
    const int32_t spr = g_dtcm_ctrl.steps_per_rev_i32[axis];
    if ((rel_steps < spr) && (rel_steps > -spr)) { *out_is_multiturn = false; return rel_steps; }
    *out_is_multiturn = true;
    return rel_steps % spr;
}
static inline float steps_split_to_dh_rad(int32_t wrapped_base, float ref_frac, uint32_t axis) {
    return g_dtcm_ctrl.q_home_dh_rad[axis] + (((float)wrapped_base + ref_frac) * g_dtcm_ctrl.rad_per_step[axis]);
}

/* SLIM-L01 + F41A-05: Shared J3 nonlinear torsion solver with saturation fast-path (2.98e-8 rad) */
static inline LQR_ALWAYS_INLINE float j3_torsion_solve_f32(float dz_lin) {
    if (dz_lin >= (LQR_J3_TORSION_REF_RAD * (1.0f + LQR_J3_TORSION_STIFF_K))) {
        return dz_lin * (1.0f / (1.0f + LQR_J3_TORSION_STIFF_K));
    }
    float dz = dz_lin;
    for (uint32_t it = 0U; it < LQR_J3_TORSION_ITERS; ++it) {
        const float r = dz * LQR_INV_J3_TORSION_REF_F;
        const float r2 = ((r * r) < 1.0f) ? (r * r) : 1.0f;
        dz = dz_lin / (1.0f + (LQR_J3_TORSION_STIFF_K * r2));
    }
    return dz;
}

/* SLIM-L04: Shared bumpless blend scalar ramp (always_inline -> 0 hot Flash veneer from ITCM) */
static inline LQR_ALWAYS_INLINE float blend_ramp_f32(float cur, bool enable, float alpha) {
    if (enable) {
        const float next_v = cur + (alpha * (1.0f - cur));
        return (next_v > (1.0f - LQR_ZERO_SNAP_EPS)) ? 1.0f : clamp_f32(sanitize_f32(next_v), 0.0f, 1.0f);
    }
    return decay_to_zero_f32(cur, 1.0f - alpha);
}

/* F41A-04: Zero-stack column-major g21_col[21][5] evaluation using 5-float DTCM VLDM (-126 stack ops) */
static inline LQR_ALWAYS_INLINE void g6_mac5_vldm(
    const float **wp, float p,
    float *a1, float *a2, float *a3, float *a4, float *a5) {
#if defined(__ARM_FP) && !defined(LQR_HOST_TEST)
    const float *ptr = *wp;
    float r1 = *a1, r2 = *a2, r3 = *a3, r4 = *a4, r5 = *a5;
    __asm__ (
        "vldmia %[w]!, {s9-s13}\n\t"
        "vfma.f32 %[r1], s9,  %[p]\n\t"
        "vfma.f32 %[r2], s10, %[p]\n\t"
        "vfma.f32 %[r3], s11, %[p]\n\t"
        "vfma.f32 %[r4], s12, %[p]\n\t"
        "vfma.f32 %[r5], s13, %[p]\n\t"
        : [w] "+r" (ptr), [r1] "+t" (r1), [r2] "+t" (r2),
          [r3] "+t" (r3), [r4] "+t" (r4), [r5] "+t" (r5)
        : [p] "t" (p)
        : "s9", "s10", "s11", "s12", "s13"
    );
    *wp = ptr;
    *a1 = r1; *a2 = r2; *a3 = r3; *a4 = r4; *a5 = r5;
#else
    const float *const w = *wp;
    *a1 += p * w[0]; *a2 += p * w[1]; *a3 += p * w[2]; *a4 += p * w[3]; *a5 += p * w[4];
    *wp = w + 5;
#endif
}

static LQR_HOT_ITCM_O2 LQR_NOINLINE void eval_g6_from_sc_f32(
    float s2, float c2, float s3, float c3, float s4, float c4,
    float s5, float c5, float s23, float c23, float s235, float c235,
    float g6_out[LQR_ENC_VIB_AXES]) {
    const float *gw = &g_dtcm_ctrl.g21_col[1][0];
    float a1 = g_dtcm_ctrl.g21_col[0][0], a2 = g_dtcm_ctrl.g21_col[0][1];
    float a3 = g_dtcm_ctrl.g21_col[0][2], a4 = g_dtcm_ctrl.g21_col[0][3], a5 = g_dtcm_ctrl.g21_col[0][4];
    const float c23_c4 = c23 * c4, c23_s4 = c23 * s4, s23_c4 = s23 * c4, s23_s4 = s23 * s4;
#define LQR_G6M(v) g6_mac5_vldm(&gw, (v), &a1, &a2, &a3, &a4, &a5)
    LQR_G6M(c2);          LQR_G6M(s2);          LQR_G6M(c3);          LQR_G6M(s3);
    LQR_G6M(c23);         LQR_G6M(s23);         LQR_G6M(c23_c4);      LQR_G6M(c23_s4);
    LQR_G6M(s23_c4);      LQR_G6M(s23_s4);      LQR_G6M(c235);        LQR_G6M(s235);
    LQR_G6M(c23_c4 * s5); LQR_G6M(s23_c4 * s5); LQR_G6M(c23_s4 * s5); LQR_G6M(s23_s4 * s5);
    LQR_G6M(s4 * s5);     LQR_G6M(c4 * s5);     LQR_G6M(c5 * c23);    LQR_G6M(c5 * s23);
#undef LQR_G6M
    g6_out[0] = 0.0f;
    g6_out[1] = a1; g6_out[2] = a2; g6_out[3] = a3; g6_out[4] = a4; g6_out[5] = a5;
}

/* C30A LOCK: Keep eval_g6_f32 in .itcm_text (0 new Flash veneers). */
static LQR_ITCM_OS LQR_NOINLINE void eval_g6_f32(const float q_rad[LQR_ENC_VIB_AXES],
                        float g6_out[LQR_ENC_VIB_AXES]) {
    float s[4], c[4];
    for (uint32_t k = 0U; k < 4U; ++k) {
        fast_sincos_f32(q_rad[k + 1U], &s[k], &c[k]);
    }
    const float c23  = (c[0] * c[1]) - (s[0] * s[1]);
    const float s23  = (s[0] * c[1]) + (c[0] * s[1]);
    const float c235 = (c23 * c[3]) - (s23 * s[3]);
    const float s235 = (s23 * c[3]) + (c23 * s[3]);
    eval_g6_from_sc_f32(s[0], c[0], s[1], c[1], s[2], c[2], s[3], c[3], s23, c23, s235, c235, g6_out);
}

/* Steady-state LuGre inline fast-path (en_lugre_fric && lugre_blend >= 1.0f): 0 ULP exact, 0 BL/stack-arg overhead */
static inline LQR_ALWAYS_INLINE float eval_fric_lugre_fast_f32(
    const lqr_fric_axis_t *fp, float v_lugre, float v_visc, float *state_ptr) {
    const float cap = fp->cap;
    float td_coul = 0.0f;
    if (v_lugre != 0.0f) {
        const float vnl = v_lugre * fp->inv_vs;
        const float gs = fp->tau_c + (fp->delta_s * fast_exp_neg_f32(vnl * vnl));
        td_coul = clamp_f32(gs * fast_tanh_f32(v_lugre * fp->inv_veps), -cap, cap);
    }
    const float td_filt = *state_ptr + (LQR_V505_LUGRE_LPF_ALPHA * (td_coul - *state_ptr));
    *state_ptr = td_filt;
    return clamp_f32(sanitize_f32(td_filt + (fp->bv * v_visc)), -cap, cap);
}

/* F41A-03 (C30A): Direct fric_ax ptr (0 offset calc), redundant sanitize_f32 removed,
 * exact zero-velocity shortcuts strictly preserving *state_ptr LPF decay (0 ULP parity). */
static LQR_ITCM_OS LQR_NOINLINE float eval_fric_blended_f32(
    const lqr_fric_axis_t *fp,
    float v_lugre,
    float v_leg_tanh,
    float v_visc,
    float leg_tanh_gain,
    float *state_ptr,
    bool en_lugre_fric,
    float lugre_blend,
    bool blend_on_ramp) {
    const float cap = fp->cap;
    float td_full = 0.0f;

    if (en_lugre_fric) {
        td_full = eval_fric_lugre_fast_f32(fp, v_lugre, v_visc, state_ptr);
        if (!blend_on_ramp || (lugre_blend >= 1.0f)) {
            return td_full;
        }
    }

    float tf_leg_coul = 0.0f;
    if (v_leg_tanh != 0.0f) {
        const float vn = v_leg_tanh * LQR_INV_STRIBECK_VS_F;
        const float strib = fp->strib_eff * fast_exp_neg_f32(vn * vn);
        tf_leg_coul = (fp->friction + strib) * fast_tanh_f32(v_leg_tanh * leg_tanh_gain);
    }
    const float tf_leg = (fp->damping * v_visc) + tf_leg_coul;

    if (en_lugre_fric) {
        return tf_leg + (lugre_blend * (td_full - tf_leg));
    }
    if (lugre_blend > 0.0f) {
        const float td_prev = clamp_f32(sanitize_f32(*state_ptr + (fp->bv * v_visc)), -cap, cap);
        *state_ptr = sanitize_f32(tf_leg_coul + (lugre_blend * (*state_ptr - tf_leg_coul)));
        return tf_leg + (lugre_blend * (td_prev - tf_leg));
    }
    *state_ptr = sanitize_f32(tf_leg_coul);
    return tf_leg;
}

/* === Biquad Notch & Q31 Input Shaper Helpers (Cold Double Build, Exact Unity Sum) === */
static inline void biquad_reset(lqr_biquad_t *bq) { bq->z1 = 0.0f; bq->z2 = 0.0f; }

static void biquad_design_notch(lqr_biquad_t *bq, float f0_hz, float q_val) {
    const float fc = clamp_f32(f0_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
    float q_eff = clamp_f32(q_val, LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX);
    if ((fc < 5.0f) && (q_eff > 12.0f)) { q_eff = 12.0f; }
    const float w0 = (LQR_TWO_PI_F * fc) / LQR_FS_HZ_F;
    const float alpha = sinf(w0) / (2.0f * q_eff), a0_inv = 1.0f / (1.0f + alpha);
    const float a1 = (-2.0f * cosf(w0)) * a0_inv, a2 = (1.0f - alpha) * a0_inv, b0 = 0.5f * (1.0f + a2);
    bq->b0 = b0; bq->b1 = a1; bq->b2 = b0; bq->a1 = a1; bq->a2 = a2;
    biquad_reset(bq);
}

static LQR_NOINLINE float biquad_step(lqr_biquad_t *bq, float x) {
    if (!isfinite(x)) { biquad_reset(bq); return 0.0f; }
    const float y = (bq->b0 * x) + bq->z1;
    const float z1_next = (bq->b1 * x) - (bq->a1 * y) + bq->z2;
    const float z2_next = (bq->b2 * x) - (bq->a2 * y);
    if (!isfinite(y + z1_next + z2_next)) { biquad_reset(bq); return 0.0f; }
    bq->z1 = z1_next; bq->z2 = z2_next;
    return y;
}

static inline void notch_reset_all_states(void) {
    biquad_reset(&g_ctx.notch_k1);    biquad_reset(&g_ctx.notch_k2_s1);
    biquad_reset(&g_ctx.notch_k3_s1); biquad_reset(&g_ctx.notch_k3_s2);
    biquad_reset(&g_ctx.notch_k3_s3);
}

static void notch_recompute_all(void) {
    const float q_m3 = clamp_f32(g_ctx.notch_q * LQR_VIB_NOTCH_Q_M3_RATIO, LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX);
    biquad_design_notch(&g_ctx.notch_k1, g_ctx.fn1_hz, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k2_s1, g_ctx.fn2_hz, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k3_s1, LQR_VIB_J3_LOCAL_HZ, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k3_s2, LQR_VIB_FN3_DEFAULT_HZ, q_m3);
    biquad_design_notch(&g_ctx.notch_k3_s3, g_ctx.fn2_hz, g_ctx.notch_q);
}

#define LQR_PI_D                      (3.14159265358979323846)
#define LQR_FS_HZ_D                   (1000.0)
#define LQR_SHAPER_Q31_ONE_D          (2147483648.0)
#define LQR_SHAPER_EI_VTOL_D          (0.05)

static void shaper_add_tap(uint16_t delays[LQR_SHAPER_MAX_TAPS], double weights[LQR_SHAPER_MAX_TAPS],
                           uint32_t *tap_count, uint16_t delay_idx, double weight) {
    if (weight <= 0.0) { return; }
    const uint16_t cd = (delay_idx > LQR_SHAPER_MAX_DELAY) ? (uint16_t)LQR_SHAPER_MAX_DELAY : delay_idx;
    for (uint32_t i = 0U; i < *tap_count; ++i) {
        if (delays[i] == cd) { weights[i] += weight; return; }
    }
    if (*tap_count < LQR_SHAPER_MAX_TAPS) {
        delays[*tap_count] = cd; weights[*tap_count] = weight; (*tap_count)++;
    }
}

static void shaper_add_fractional_impulse(uint16_t delays[LQR_SHAPER_MAX_TAPS], double weights[LQR_SHAPER_MAX_TAPS],
                                          uint32_t *tap_count, double delay_samples, double amp) {
    if (amp <= 0.0) { return; }
    const double d = (delay_samples < 0.0) ? 0.0 : delay_samples;
    if (d >= (double)LQR_SHAPER_MAX_DELAY) {
        shaper_add_tap(delays, weights, tap_count, (uint16_t)LQR_SHAPER_MAX_DELAY, amp);
        return;
    }
    const uint16_t d0 = (uint16_t)d;
    const double frac = d - (double)d0;
    shaper_add_tap(delays, weights, tap_count, d0, amp * (1.0 - frac));
    if (frac > 1.0e-6) { shaper_add_tap(delays, weights, tap_count, (uint16_t)(d0 + 1U), amp * frac); }
}

static void shaper_set_identity(lqr_shaper_taps_t *dst) {
    dst->delay_samples[0] = 0U; dst->weight_q31[0] = LQR_SHAPER_Q31_ONE;
    dst->tap_count = 1U; dst->max_delay = 0U;
}

static void shaper_finalize_taps(lqr_shaper_taps_t *dst, const uint16_t delays[LQR_SHAPER_MAX_TAPS],
                                 const double weights[LQR_SHAPER_MAX_TAPS], uint32_t count) {
    if (count == 0U) { shaper_set_identity(dst); return; }
    double w_sum = 0.0;
    for (uint32_t i = 0U; i < count; ++i) { w_sum += weights[i]; }
    if (w_sum <= 0.0) { shaper_set_identity(dst); return; }
    int64_t q31_sum = 0LL, max_q31 = -1LL;
    uint32_t max_idx = 0U;
    uint16_t max_d = 0U;
    for (uint32_t i = 0U; i < count; ++i) {
        const int64_t qv = (int64_t)(((weights[i] / w_sum) * LQR_SHAPER_Q31_ONE_D) + 0.5);
        dst->delay_samples[i] = delays[i]; dst->weight_q31[i] = qv; q31_sum += qv;
        if (qv > max_q31) { max_q31 = qv; max_idx = i; }
        if (delays[i] > max_d) { max_d = delays[i]; }
    }
    dst->weight_q31[max_idx] += (LQR_SHAPER_Q31_ONE - q31_sum);
    dst->tap_count = count; dst->max_delay = max_d;
}

static void shaper_zvd_coeffs(float fn_hz, float zeta, double a_out[3], double t_out[3]) {
    const double fn = (double)clamp_f32(fn_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
    const double z  = (double)clamp_f32(zeta, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX);
    const double sq = sqrt(1.0 - (z * z)), k = exp((-z * LQR_PI_D) / sq), td = LQR_FS_HZ_D / (fn * sq);
    const double inv_den = 1.0 / ((1.0 + k) * (1.0 + k));
    a_out[0] = inv_den; a_out[1] = (2.0 * k) * inv_den; a_out[2] = (k * k) * inv_den;
    t_out[0] = 0.0;     t_out[1] = 0.5 * td;            t_out[2] = td;
}

static LQR_NOINLINE void shaper_build_mode_taps(lqr_shaper_taps_t *dst, uint8_t mode) {
    uint16_t delays[LQR_SHAPER_MAX_TAPS];
    double weights[LQR_SHAPER_MAX_TAPS];
    uint32_t count = 0U;
    if ((mode == VIB_MODE_ZV) || (mode == VIB_MODE_EI)) {
        const double fn1 = (double)clamp_f32(g_ctx.fn1_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
        const double z1  = (double)clamp_f32(g_ctx.zeta1, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX);
        const double sq1 = sqrt(1.0 - (z1 * z1)), k1 = exp((-z1 * LQR_PI_D) / sq1), td1 = LQR_FS_HZ_D / (fn1 * sq1);
        if (mode == VIB_MODE_ZV) {
            const double inv_den = 1.0 / (1.0 + k1);
            shaper_add_fractional_impulse(delays, weights, &count, 0.0, inv_den);
            shaper_add_fractional_impulse(delays, weights, &count, 0.5 * td1, k1 * inv_den);
        } else {
            /* M41-13: Analytical damped EI 5% matching vibration_shaper.py:L215-218 (0 LSB Q31 parity) */
            const double k1_sq = k1 * k1, v_cap = (0.95 * (2.0 * k1_sq)) / (1.0 + k1_sq);
            const double v_nom = 0.96 * LQR_SHAPER_EI_VTOL_D, v_eff = (v_nom < v_cap) ? v_nom : v_cap;
            const double denom = k1 * (1.0 + k1) * (1.0 + k1);
            const double a1 = (k1 + v_eff) / denom, a3 = k1_sq * a1, a2 = (1.0 - a1) - a3;
            shaper_add_fractional_impulse(delays, weights, &count, 0.0, a1);
            shaper_add_fractional_impulse(delays, weights, &count, 0.5 * td1, a2);
            shaper_add_fractional_impulse(delays, weights, &count, td1, a3);
        }
    } else if (mode == VIB_MODE_ZVD) {
        double a1[3], t1[3];
        shaper_zvd_coeffs(g_ctx.fn1_hz, g_ctx.zeta1, a1, t1);
        for (uint32_t i = 0U; i < 3U; ++i) { shaper_add_fractional_impulse(delays, weights, &count, t1[i], a1[i]); }
    } else if (mode == VIB_MODE_2MODE) {
        double a1[3], t1[3], a2[3], t2[3];
        shaper_zvd_coeffs(g_ctx.fn1_hz, g_ctx.zeta1, a1, t1);
        shaper_zvd_coeffs(g_ctx.fn2_hz, g_ctx.zeta2, a2, t2);
        for (uint32_t i1 = 0U; i1 < 3U; ++i1) {
            for (uint32_t i2 = 0U; i2 < 3U; ++i2) {
                shaper_add_fractional_impulse(delays, weights, &count, t1[i1] + t2[i2], a1[i1] * a2[i2]);
            }
        }
    } else {
        shaper_set_identity(dst);
        return;
    }
    shaper_finalize_taps(dst, delays, weights, count);
}

#define LQR_SHAPER_ONLY_KP_F       (35.0f)
#define LQR_SHAPER_ONLY_LPF_ALPHA  (0.35f)

static inline LQR_ALWAYS_INLINE bool shaper_is_enabled_now(void) {
    /* v522: Shaper runs 100% independently of LQR mode (works in both (0,1) and (1,1)). */
    return ((g_ctx.vib_flags & VIB_FLAG_SHAPER) != 0U) &&
           (g_ctx.shaper_mode >= VIB_MODE_ZV) &&
           (g_ctx.shaper_mode <= VIB_MODE_2MODE);
}

static void shaper_rebuild_banks(void) {
    /* Maintain parallel precomputed EI 5% & 2-Mode PA7 Q31 banks in .dtcm.hot */
    shaper_build_mode_taps(&g_ctx.shaper.bank_ei, VIB_MODE_EI);
    shaper_build_mode_taps(&g_ctx.shaper.bank_2mode, VIB_MODE_2MODE);
}

static void shaper_select_active_taps(lqr_shaper_taps_t *dst) {
    if (!shaper_is_enabled_now()) { shaper_set_identity(dst); return; }
    if (g_ctx.shaper_mode == VIB_MODE_EI) { *dst = g_ctx.shaper.bank_ei; }
    else if (g_ctx.shaper_mode == VIB_MODE_2MODE) { *dst = g_ctx.shaper.bank_2mode; }
    else { shaper_build_mode_taps(dst, g_ctx.shaper_mode); }
}

/* F41A-06 + Q41-08 (C30A): 6-axis shaper evaluator with precomputed ring indices (40 B stack, 0 GPR spills)
 * and overflow-free int64 diff_s = (int64_t)ring_ax[idx] - (int64_t)base_step (zero signed int32 UB). */
static LQR_NOINLINE LQR_HOT_ITCM void shaper_eval_taps_delta_6ax(
    const lqr_shaper_taps_t *taps,
    uint32_t head,
    const int32_t base_steps[LQR_ENC_VIB_AXES],
    float out_delta[LQR_ENC_VIB_AXES]) {
    const uint32_t n = taps->tap_count;
    if (n <= 1U) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { out_delta[ax] = 0.0f; }
        return;
    }
    uint16_t idx_buf[LQR_SHAPER_MAX_TAPS];
    uint32_t w32_buf[LQR_SHAPER_MAX_TAPS];
    const uint16_t *const dly = taps->delay_samples;
    const int64_t *const wq = taps->weight_q31;
    for (uint32_t k = 0U; k < n; ++k) {
        idx_buf[k] = (uint16_t)((head - (uint32_t)dly[k]) & LQR_SHAPER_RING_MASK);
        w32_buf[k] = (uint32_t)wq[k];
    }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t *const ring_ax = g_shaper_ring[ax];
        const int64_t base64 = (int64_t)base_steps[ax];
        int64_t acc_q31 = 0LL;
        for (uint32_t k = 0U; k < n; ++k) {
            const int64_t diff_s = (int64_t)ring_ax[idx_buf[k]] - base64;
            acc_q31 += diff_s * (int64_t)w32_buf[k];
        }
        out_delta[ax] = i64_to_f32(acc_q31) * LQR_SHAPER_INV_Q31_F;
    }
}

/* F41B-04 + F41B-07 (C30A): C0-continuous crossfade across mid-xfade, rapid <1ms, & mid-PAUSE switches. */
static void shaper_update_active_bumpless(bool trigger_xfade, bool is_stationary) {
    if (trigger_xfade && (!is_stationary || g_ctx.last_is_moving)) {
        const bool mid_xfade = (g_ctx.shaper.xfade_rem > 0U);
        g_ctx.shaper.prev = g_ctx.shaper.active;
        shaper_select_active_taps(&g_ctx.shaper.active);
        if (mid_xfade && g_ctx.ref_primed) {
            float f_new_prev[LQR_ENC_VIB_AXES];
            shaper_eval_taps_delta_6ax(&g_ctx.shaper.prev, g_ctx.shaper.head, g_ctx.prev_ref_base, f_new_prev);
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
                g_ctx.shaper.xfade_bias[ax] = sanitize_f32(g_ctx.prev_ref_frac[ax] - f_new_prev[ax]);
            }
        } else {
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.shaper.xfade_bias[ax] = 0.0f; }
        }
        g_ctx.shaper.xfade_rem = LQR_SHAPER_XFADE_TICKS;
    } else {
        shaper_select_active_taps(&g_ctx.shaper.active);
        g_ctx.shaper.xfade_rem = 0U;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.shaper.xfade_bias[ax] = 0.0f; }
    }
}

static void shaper_prefill_ring(const int32_t rel_steps[LQR_ENC_VIB_AXES]) {
    g_ctx.shaper.head = 0U; g_ctx.shaper.xfade_rem = 0U;
    g_ctx.shaper.const_ticks = (uint16_t)LQR_SHAPER_RING_LEN;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.shaper.xfade_bias[ax] = 0.0f;
        const int32_t fill_val = (rel_steps != NULL) ? rel_steps[ax] : 0;
        for (uint32_t k = 0U; k < LQR_SHAPER_RING_LEN; ++k) { g_shaper_ring[ax][k] = fill_val; }
    }
}

static LQR_HOT_ITCM_O2 void shaper_push_sample(const int32_t rel_steps[LQR_ENC_VIB_AXES]) {
    const uint32_t next_head = (g_ctx.shaper.head + 1U) & LQR_SHAPER_RING_MASK;
    g_ctx.shaper.head = next_head;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_shaper_ring[ax][next_head] = rel_steps[ax]; }
}

/* === Vibration Diagnostics (DC-Blocking HPF, EWMA RMS, 8-Bin Goertzel) === */
static void vib_diag_reset(void) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.vib_hp_prev_x[ax] = 0.0f; g_ctx.vib_hp_prev_y[ax] = 0.0f;
        g_ctx.vib_var_deg2[ax] = 0.0f;  g_ctx.diag_peak_freq_hz[ax] = 0.0f;
        g_ctx.goertzel_n[ax] = (uint16_t)((ax * 42U) % LQR_GOERTZEL_WINDOW_N);
        for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
            g_ctx.goertzel_q1[ax][b] = 0.0f; g_ctx.goertzel_q2[ax][b] = 0.0f;
        }
    }
    g_ctx.goertzel_active_mask = 0U;
    g_ctx.vib_hpf_primed = false; g_ctx.vib_goertzel_ready = false; g_ctx.vib_sample_count = 0U;
}

static LQR_NOINLINE void vib_goertzel_finalize_itcm_os(uint32_t ax, bool full_window_ready) {
    float *const q1r = g_ctx.goertzel_q1[ax];
    float *const q2r = g_ctx.goertzel_q2[ax];
    const float *const gc = g_ctx.goertzel_coeff;
    float best_power = 0.0f;
    uint32_t best_bin = 0U;
    for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
        if (full_window_ready) {
            const float q1 = q1r[b], q2 = q2r[b];
            const float p = (q1 * q1) + (q2 * q2) - (gc[b] * q1 * q2);
            if (isfinite(p) && (p > best_power)) { best_power = p; best_bin = b; }
        }
        q1r[b] = 0.0f;
        q2r[b] = 0.0f;
    }
    g_ctx.goertzel_active_mask &= (uint8_t)(~(1U << ax));
    g_ctx.diag_peak_freq_hz[ax] = (full_window_ready &&
        (g_ctx.vib_var_deg2[ax] > LQR_VIB_PEAK_VAR_THRESH_DEG2) &&
        (best_power > LQR_GOERTZEL_POWER_FLOOR))
        ? g_dtcm_ctrl.goertzel_freqs_hz[best_bin] : 0.0f;
    g_ctx.goertzel_n[ax] = 0U;
}

static LQR_NOINLINE void vib_diag_update(const float enc_err_deg[LQR_ENC_VIB_AXES]) {
    float y_hp_arr[LQR_ENC_VIB_AXES];
    uint8_t nz_mask = 0U;

    if (!g_ctx.vib_hpf_primed) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.vib_hp_prev_x[ax] = sanitize_f32(enc_err_deg[ax]);
            g_ctx.vib_hp_prev_y[ax] = 0.0f;
            y_hp_arr[ax] = 0.0f;
        }
        g_ctx.vib_hpf_primed = true;
    } else {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            const float x = sanitize_f32(enc_err_deg[ax]);
            float y_hp = LQR_VIB_HPF_ALPHA * (g_ctx.vib_hp_prev_y[ax] + x - g_ctx.vib_hp_prev_x[ax]);
            if (!isfinite(y_hp)) { y_hp = 0.0f; }
            g_ctx.vib_hp_prev_x[ax] = x;
            g_ctx.vib_hp_prev_y[ax] = y_hp;
            y_hp_arr[ax] = y_hp;
            if (y_hp != 0.0f) { nz_mask |= (uint8_t)(1U << ax); }

            const float var_next = g_ctx.vib_var_deg2[ax] + (LQR_VIB_RMS_ALPHA * ((y_hp * y_hp) - g_ctx.vib_var_deg2[ax]));
            g_ctx.vib_var_deg2[ax] = (isfinite(var_next) && (var_next > 0.0f)) ? var_next : 0.0f;
        }
    }

    g_ctx.vib_sample_count++;
    const bool full_window_ready = (g_ctx.vib_sample_count >= LQR_GOERTZEL_WINDOW_N) || g_ctx.vib_goertzel_ready;
    if (full_window_ready) { g_ctx.vib_goertzel_ready = true; }

    /* F41A-06 (C30A): Zero-state Goertzel gate (0 ULP exact) while ALWAYS advancing window & finalizing at 250 */
    g_ctx.goertzel_active_mask |= nz_mask;
    const uint8_t active_mask = g_ctx.goertzel_active_mask;
    if (active_mask != 0U) {
        const float *const gc = g_ctx.goertzel_coeff;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            if ((active_mask & (uint8_t)(1U << ax)) == 0U) { continue; }
            const float sample = y_hp_arr[ax];
            float *const q1r = g_ctx.goertzel_q1[ax];
            float *const q2r = g_ctx.goertzel_q2[ax];
            LQR_NO_UNROLL
            for (uint32_t h = 0U; h < LQR_GOERTZEL_BINS; h += 4U) {
                const float a0 = q1r[h], a1 = q1r[h + 1U], a2 = q1r[h + 2U], a3 = q1r[h + 3U];
                const float b0 = q2r[h], b1 = q2r[h + 1U], b2 = q2r[h + 2U], b3 = q2r[h + 3U];
                q2r[h] = a0; q2r[h + 1U] = a1; q2r[h + 2U] = a2; q2r[h + 3U] = a3;
                q1r[h]      = (gc[h]      * a0) - b0 + sample;
                q1r[h + 1U] = (gc[h + 1U] * a1) - b1 + sample;
                q1r[h + 2U] = (gc[h + 2U] * a2) - b2 + sample;
                q1r[h + 3U] = (gc[h + 3U] * a3) - b3 + sample;
            }
        }
    }

    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.goertzel_n[ax]++;
        if (g_ctx.goertzel_n[ax] >= LQR_GOERTZEL_WINDOW_N) {
            if ((active_mask & (uint8_t)(1U << ax)) != 0U) {
                vib_goertzel_finalize_itcm_os(ax, full_window_ready);
            } else {
                g_ctx.diag_peak_freq_hz[ax] = 0.0f;
                g_ctx.goertzel_n[ax] = 0U;
            }
        } else if (g_ctx.vib_var_deg2[ax] <= LQR_VIB_PEAK_VAR_THRESH_DEG2) {
            g_ctx.diag_peak_freq_hz[ax] = 0.0f;
        }
    }
}

/* === Campbell Anti-Resonance Speed Guard === */
static void campbell_recompute_cache(void) {
    g_ctx.campbell_mode_f[0] = g_ctx.fn1_hz;
    g_ctx.campbell_mode_f[1] = g_ctx.fn2_hz;
    g_ctx.campbell_mode_f[2] = LQR_VIB_FN3_DEFAULT_HZ;
    const float mode_bw[LQR_CAMPBELL_MODE_COUNT] = {
        LQR_CAMPBELL_BAND_SIGMA * clamp_f32(g_ctx.zeta1, LQR_CAMPBELL_ZETA_MIN, LQR_CAMPBELL_ZETA_MAX) * g_ctx.fn1_hz,
        LQR_CAMPBELL_BAND_SIGMA * clamp_f32(g_ctx.zeta2, LQR_CAMPBELL_ZETA_MIN, LQR_CAMPBELL_ZETA_MAX) * g_ctx.fn2_hz,
        LQR_CAMPBELL_BAND_SIGMA * LQR_VIB_ZETA3_DEFAULT * LQR_VIB_FN3_DEFAULT_HZ
    };
    float min_lo = 1.0e30f, max_hi = -1.0e30f;
    for (uint32_t mi = 0U; mi < LQR_CAMPBELL_MODE_COUNT; ++mi) {
        const float bw = mode_bw[mi], inv_bw = (bw > 0.0f) ? (1.0f / bw) : 0.0f;
        const float lo = g_ctx.campbell_mode_f[mi] - bw, hi = g_ctx.campbell_mode_f[mi] + bw;
        g_ctx.campbell_mode_inv_bw[mi] = inv_bw; g_ctx.campbell_mode_lo[mi] = lo; g_ctx.campbell_mode_hi[mi] = hi;
        if (inv_bw > 0.0f) {
            if (lo < min_lo) { min_lo = lo; }
            if (hi > max_hi) { max_hi = hi; }
        }
    }
    g_ctx.campbell_min_mode_lo = min_lo; g_ctx.campbell_max_mode_hi = max_hi;
}

static inline uint32_t lqr_ctz32(uint32_t x) {
#if defined(__GNUC__) || defined(__clang__)
    return (uint32_t)__builtin_ctz(x);
#else
    uint32_t n = 0U;
    while ((x & 1U) == 0U) { x >>= 1U; ++n; }
    return n;
#endif
}

static inline LQR_ALWAYS_INLINE uint16_t campbell_band_mask(float base, float lo, float hi) {
    if (((0.75f * base) >= lo) && (base <= hi)) { return 0x3FFFU; }
    const float *const af = g_dtcm_ctrl.campbell_alpha_f;
    uint16_t m = 0U;
    for (uint32_t c = 0U; c < LQR_CAMPBELL_CAND_COUNT; ++c) {
        const float x = af[c] * base;
        if (x < lo) { break; }
        if (x <= hi) { m |= (uint16_t)(1U << c); }
    }
    return m;
}

static inline void campbell_accum_margin(float base, float mid, float inv_hw, float *min_margin) {
    const float *const af = g_dtcm_ctrl.campbell_alpha_f;
    for (uint32_t c = 0U; c < LQR_CAMPBELL_CAND_COUNT; ++c) {
        const float m = fabsf((af[c] * base) - mid) * inv_hw;
        min_margin[c] = fminf(min_margin[c], m);
    }
}

/* F51B-01/06 (C31A Option B): Flash .text (I-Cache warm, 0 ITCM veneers) + shared margin helper */
static LQR_NOINLINE uint16_t campbell_scan_itcm_os(
    const float dq_ref[LQR_ENC_VIB_AXES], float *min_margin) {
    uint16_t blocked_mask = 0U;
    const float min_mlo = g_ctx.campbell_min_mode_lo, max_mhi = g_ctx.campbell_max_mode_hi;
    const float *const mode_f  = g_ctx.campbell_mode_f,  *const mode_ib = g_ctx.campbell_mode_inv_bw;
    const float *const mode_lo = g_ctx.campbell_mode_lo, *const mode_hi = g_ctx.campbell_mode_hi;

    for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
        const float w_abs = fabsf(dq_ref[ax]);
        if (w_abs == 0.0f) { continue; }
        const float fm_raw = w_abs * g_dtcm_ctrl.gear_over_2pi[ax];
        const float vd_raw = w_abs * LQR_RAD_TO_DEG_F;
        const float fm = isfinite(fm_raw) ? fm_raw : 0.0f;
        const float vd = isfinite(vd_raw) ? vd_raw : 0.0f;
        if (vd >= LQR_CAMPBELL_MIN_DEG_S) {
            const float v75 = 0.75f * vd;
            for (uint32_t bi = 0U; bi < LQR_CAMPBELL_BAND_MAX_PER_AX; ++bi) {
                const float ih = g_dtcm_ctrl.avoid_band_inv_hw[ax][bi];
                const float lo = g_dtcm_ctrl.avoid_band_lo[ax][bi];
                const float hi = g_dtcm_ctrl.avoid_band_hi[ax][bi];
                if ((ih <= 0.0f) || (vd < lo) || (v75 > hi)) { continue; }
                if (min_margin == NULL) {
                    blocked_mask |= campbell_band_mask(vd, lo, hi);
                    if (blocked_mask == 0x3FFFU) { return 0x3FFFU; }
                } else {
                    campbell_accum_margin(vd, g_dtcm_ctrl.avoid_band_mid[ax][bi], ih, min_margin);
                }
            }
        }
        if (fm >= LQR_CAMPBELL_MIN_FMECH_HZ) {
            const float fb_arr[LQR_CAMPBELL_ORDER_COUNT] = { 2.0f * fm, 4.0f * fm, 50.0f * fm };
            for (uint32_t oi = 0U; oi < LQR_CAMPBELL_ORDER_COUNT; ++oi) {
                const float fb = fb_arr[oi], fb75 = 0.75f * fb;
                if ((fb < min_mlo) || (fb75 > max_mhi)) { continue; }
                for (uint32_t mi = 0U; mi < LQR_CAMPBELL_MODE_COUNT; ++mi) {
                    const float ib = mode_ib[mi], lo = mode_lo[mi], hi = mode_hi[mi];
                    if ((ib <= 0.0f) || (fb < lo) || (fb75 > hi)) { continue; }
                    if (min_margin == NULL) {
                        blocked_mask |= campbell_band_mask(fb, lo, hi);
                        if (blocked_mask == 0x3FFFU) { return 0x3FFFU; }
                    } else {
                        campbell_accum_margin(fb, mode_f[mi], ib, min_margin);
                    }
                }
            }
        }
    }
    return blocked_mask;
}

static LQR_NOINLINE uint16_t campbell_fallback_itcm_os(const float dq_ref[LQR_ENC_VIB_AXES]) {
    float min_margin[LQR_CAMPBELL_CAND_COUNT];
    for (uint32_t c = 0U; c < LQR_CAMPBELL_CAND_COUNT; ++c) { min_margin[c] = 1.0e6f; }
    (void)campbell_scan_itcm_os(dq_ref, min_margin);
    uint16_t best_fallback = LQR_CAMPBELL_PERMILLE_MIN;
    float best_min = -1.0f;
    for (uint32_t c = 0U; c < LQR_CAMPBELL_CAND_COUNT; ++c) {
        if (min_margin[c] > best_min) {
            best_min = min_margin[c];
            best_fallback = g_dtcm_ctrl.campbell_candidates[c];
        }
    }
    return best_fallback;
}

static LQR_NOINLINE uint16_t campbell_compute_permille(const float dq_ref[LQR_ENC_VIB_AXES]) {
    const uint16_t blocked_mask = campbell_scan_itcm_os(dq_ref, NULL);
    const uint32_t free_mask = (~(uint32_t)blocked_mask) & 0x3FFFU;
    if (free_mask != 0U) {
        return g_dtcm_ctrl.campbell_candidates[lqr_ctz32(free_mask)];
    }
    return campbell_fallback_itcm_os(dq_ref);
}

static void res_guard_reset_cold(void) {
    g_ctx.res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
    g_ctx.res_raw_tgt_pm     = LQR_CAMPBELL_PERMILLE_MAX;
    g_ctx.res_dwell_ticks    = 0U;
    g_ctx.res_clear_ticks    = 0U;
    g_ctx.res_ring_idx       = 0U;
    g_ctx.res_ring_cnt       = 0U;
    g_ctx.res_ring_sub       = 0U;
    g_ctx.res_slew_div       = 0U;
    g_ctx.res_acc_max_rad_s2 = 99.0f;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.res_dq_smooth[ax] = 0.0f;
    }
}

/* v526: Smooth Campbell ResGuard with >=120 ms steady-speed dwell, 80 ms exit hysteresis & +-1 pm/2 ms slew
 * (Flash .text cold, +0 B ITCM, 0 veneers). Eliminates ramp-chatter shocks to PA7 Input Shaper. */
static LQR_NOINLINE uint16_t res_guard_step_cold(const int32_t nom_steps[LQR_ENC_VIB_AXES], bool active) {
    if (!active) {
        res_guard_reset_cold();
        return LQR_CAMPBELL_PERMILLE_MAX;
    }
    if (g_ctx.res_ring_cnt == 0U) {
        for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
            g_ctx.res_nom_ring[ax][0] = nom_steps[ax];
            g_ctx.res_dq_smooth[ax] = 0.0f;
        }
        g_ctx.res_ring_idx = 0U;
        g_ctx.res_ring_cnt = 1U;
        g_ctx.res_ring_sub = 0U;
        g_ctx.res_acc_max_rad_s2 = 99.0f;
        g_ctx.res_raw_tgt_pm = LQR_CAMPBELL_PERMILLE_MAX;
    } else {
        g_ctx.res_ring_sub++;
        if (g_ctx.res_ring_sub >= LQR_RES_GUARD_SUB_TICKS) {
            g_ctx.res_ring_sub = 0U;
            uint32_t idx = (uint32_t)g_ctx.res_ring_idx + 1U;
            if (idx >= LQR_RES_GUARD_RING_LEN) { idx = 0U; }
            g_ctx.res_ring_idx = (uint8_t)idx;
            for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
                g_ctx.res_nom_ring[ax][idx] = nom_steps[ax];
            }
            if (g_ctx.res_ring_cnt < LQR_RES_GUARD_RING_LEN) {
                g_ctx.res_ring_cnt++;
            }
            if (g_ctx.res_ring_cnt >= LQR_RES_GUARD_RING_LEN) {
                float acc_max = 0.0f;
                for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
                    int64_t s_d1 = 0LL;
                    int64_t s_d2 = 0LL;
                    const int32_t *const r = g_ctx.res_nom_ring[ax];
                    for (uint32_t m = 0U; m < LQR_RES_GUARD_AVG_M; ++m) {
                        const uint32_t i0 = (idx + LQR_RES_GUARD_RING_LEN - m) % LQR_RES_GUARD_RING_LEN;
                        const uint32_t i1 = (idx + LQR_RES_GUARD_RING_LEN - m - LQR_RES_GUARD_HALF_K) % LQR_RES_GUARD_RING_LEN;
                        const uint32_t i2 = (idx + LQR_RES_GUARD_RING_LEN - m - (2U * LQR_RES_GUARD_HALF_K)) % LQR_RES_GUARD_RING_LEN;
                        const int64_t d1_a = (int64_t)r[i0] - (int64_t)r[i1];
                        const int64_t d1_b = (int64_t)r[i1] - (int64_t)r[i2];
                        s_d1 += d1_a;
                        s_d2 += (d1_a - d1_b);
                    }
                    const float rps = g_dtcm_ctrl.rad_per_step[ax];
                    g_ctx.res_dq_smooth[ax] = ((i64_to_f32(s_d1) * LQR_RES_GUARD_INV_M_F) * rps) * LQR_RES_GUARD_INV_H_F;
                    const float acc_ax = fabsf((i64_to_f32(s_d2) * LQR_RES_GUARD_INV_M_F) * rps) * LQR_RES_GUARD_INV_H2_F;
                    if (acc_ax > acc_max) { acc_max = acc_ax; }
                }
                g_ctx.res_acc_max_rad_s2 = acc_max;
                g_ctx.res_raw_tgt_pm = campbell_compute_permille(g_ctx.res_dq_smooth);
            }
        }
    }

    const bool steady = (g_ctx.res_ring_cnt >= LQR_RES_GUARD_RING_LEN) &&
                        (g_ctx.res_acc_max_rad_s2 <= LQR_RES_GUARD_ACC_MAX_RAD_S2);
    const uint16_t raw_tgt = g_ctx.res_raw_tgt_pm;
    if ((raw_tgt < LQR_CAMPBELL_PERMILLE_MAX) && steady) {
        g_ctx.res_clear_ticks = 0U;
        if (g_ctx.res_dwell_ticks < 1000U) { g_ctx.res_dwell_ticks++; }
    } else if (raw_tgt >= LQR_CAMPBELL_PERMILLE_MAX) {
        if (g_ctx.res_clear_ticks < 1000U) { g_ctx.res_clear_ticks++; }
        if (g_ctx.res_clear_ticks >= LQR_RES_GUARD_CLEAR_TICKS) {
            g_ctx.res_dwell_ticks = 0U;
        }
    } else {
        g_ctx.res_dwell_ticks = (g_ctx.res_dwell_ticks > LQR_RES_GUARD_RAMP_DECAY)
            ? (uint16_t)(g_ctx.res_dwell_ticks - LQR_RES_GUARD_RAMP_DECAY) : 0U;
    }

    uint16_t pm_cur = g_ctx.res_guard_permille;
    uint16_t eff_tgt;
    if ((raw_tgt < LQR_CAMPBELL_PERMILLE_MAX) && (g_ctx.res_dwell_ticks >= LQR_RES_GUARD_DWELL_TICKS)) {
        eff_tgt = raw_tgt;
    } else if ((g_ctx.res_clear_ticks >= LQR_RES_GUARD_CLEAR_TICKS) || (pm_cur >= LQR_CAMPBELL_PERMILLE_MAX)) {
        eff_tgt = LQR_CAMPBELL_PERMILLE_MAX;
    } else {
        eff_tgt = pm_cur;
    }

    g_ctx.res_slew_div++;
    if (g_ctx.res_slew_div >= LQR_RES_GUARD_SLEW_DIV_TICKS) {
        g_ctx.res_slew_div = 0U;
        if (eff_tgt < pm_cur) {
            pm_cur = (uint16_t)(pm_cur - 1U);
        } else if (eff_tgt > pm_cur) {
            pm_cur = (uint16_t)(pm_cur + 1U);
        }
    }
    g_ctx.res_guard_permille = pm_cur;
    return pm_cur;
}

/* === Tracking State Alignment & Cold Config Helpers === */
static bool valid_f32_range(float v, float lo, float hi, bool allow_zero) {
    return isfinite(v) && ((allow_zero && (v == 0.0f)) || ((v >= lo) && (v <= hi)));
}
static float vib_rms_from_var(float v2) { return (isfinite(v2) && (v2 > 0.0f)) ? sqrtf(v2) : 0.0f; }

static LQR_NOINLINE float prime_ref_axis_cold(uint32_t ax, int32_t rel_step, bool set_nom, int32_t nom_step) {
    bool is_mt = false;
    const int32_t wb = wrap_steps_turn(rel_step, ax, &is_mt);
    float qr = steps_split_to_dh_rad(wb, 0.0f, ax);
    if (!is_mt) { qr = clamp_f32(qr, LQR_Q_MIN_DH_RAD[ax], LQR_Q_MAX_DH_RAD[ax]); }
    if (set_nom) { g_ctx.prev_nom_steps[ax] = nom_step; g_ctx.prev_ref_base[ax] = rel_step; g_ctx.prev_ref_frac[ax] = 0.0f; }
    g_ctx.prev_wrapped_base[ax] = wb; g_ctx.prev_q_ref[ax] = qr;
    g_ctx.dq_ref_filt[ax] = 0.0f; g_ctx.ddq_ref_filt[ax] = 0.0f;
    g_ctx.dq_nom_filt[ax] = 0.0f; g_ctx.axis_nom_quiet_ticks[ax] = 0U;
    return qr;
}

static LQR_NOINLINE void seed_gravity_comp_cold(const float q_src[LQR_ENC_VIB_AXES],
                                                bool write_tau_prev, bool allow_comp, bool clear_when_off) {
    const bool en_comp = (g_ctx.mode == LQR_MODE_LQR_ENC_VIB) && ((g_ctx.vib_flags & VIB_FLAG_COMPLIANCE) != 0U);
    if (write_tau_prev || (allow_comp && en_comp)) {
        float g6_cur[LQR_ENC_VIB_AXES];
        eval_g6_f32(q_src, g6_cur);
        if (write_tau_prev) {
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.lqr_st.tau_prev_nm[ax] = g6_cur[ax]; }
        }
        if (allow_comp && en_comp) {
            g_ctx.v505_comp_blend = 1.0f;
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
                g_ctx.v505_q_comp[ax] = clamp_f32(sanitize_f32(g_dtcm_ctrl.comp_alpha_kj_inv[ax] * g6_cur[ax]),
                                                  -LQR_V505_COMP_LIM_RAD, LQR_V505_COMP_LIM_RAD);
            }
            return;
        }
    }
    if (clear_when_off) {
        g_ctx.v505_comp_blend = 0.0f;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.v505_q_comp[ax] = 0.0f; }
    }
}

static void copy_sanitized_6(float *dst, const float src[LQR_ENC_VIB_AXES]) {
    if (dst == NULL) { return; }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { dst[ax] = sanitize_f32(src[ax]); }
}

static void reset_enc_health_cold(bool clear_alive) {
    g_ctx.enc_fault_mask = 0U;
    g_ctx.catchup_hold_mask = 0U;
    if (clear_alive) { g_ctx.enc_alive_mask = 0U; }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.enc_freeze_ticks[ax] = 0U; g_ctx.signed_unmoved_nom_steps[ax] = 0;
        g_ctx.enc_glitch_hold[ax] = 0U;  g_ctx.enc_glitch_score[ax] = 0U;
        g_ctx.catchup_held_ticks[ax] = 0U;
        if (clear_alive) { g_ctx.enc_total_abs_delta[ax] = 0U; }
    }
}

static void reset_v505_blend_states_cold(void) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.v505_q_comp[ax] = 0.0f;         g_ctx.v505_tau_lugre[ax] = 0.0f;
        g_ctx.v505_tau_fric_state[ax] = 0.0f; g_ctx.v508_tau_fric_dob_state[ax] = 0.0f;
    }
    g_ctx.v505_comp_blend = 0.0f; g_ctx.v505_lugre_blend = 0.0f;
    g_ctx.prev_en_ekf = false;    g_ctx.prev_trim_enabled = false;
}

static LQR_NOINLINE void update_axis_scale_dtcm_cold(const uint16_t motor_ppr[LQR_ENC_VIB_AXES],
                                                     const uint16_t enc_cpr[LQR_ENC_VIB_AXES]) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint32_t ppr = (uint32_t)motor_ppr[ax];
        const uint32_t cpr = (uint32_t)enc_cpr[ax];
        const uint32_t spr_u32 = LQR_GEAR_RATIO_U32[ax] * ppr;
        const float spr_f = (float)spr_u32;

        g_dtcm_ctrl.motor_ppr[ax] = motor_ppr[ax];
        g_dtcm_ctrl.enc_cpr[ax] = enc_cpr[ax];
        g_dtcm_ctrl.ppr_eq_enc[ax] = (ppr == cpr) ? 1U : 0U;
        g_dtcm_ctrl.steps_per_rev_i32[ax] = (int32_t)spr_u32;
        g_dtcm_ctrl.rad_per_step[ax] = LQR_TWO_PI_F / spr_f;
        g_dtcm_ctrl.steps_per_rad[ax] = spr_f / LQR_TWO_PI_F;
        g_dtcm_ctrl.rad_per_common[ax] = LQR_TWO_PI_F / (spr_f * (float)cpr);
        const float enc_rad_cnt = LQR_TWO_PI_F / ((float)LQR_GEAR_RATIO_U32[ax] * (float)cpr);
        const float ep_db = clamp_f32(
            fmaxf(LQR_TRIM_EP_DB_COUNTS * enc_rad_cnt, LQR_TRIM_EP_DB_FLOOR_RAD),
            LQR_TRIM_EP_DB_FLOOR_RAD, LQR_TRIM_EP_DB_MAX_RAD);
        const float ev_db = clamp_f32(
            fmaxf(LQR_TRIM_EV_DB_COUNTS_S * enc_rad_cnt, LQR_TRIM_EV_DB_FLOOR_RAD_S),
            LQR_TRIM_EV_DB_FLOOR_RAD_S, LQR_TRIM_EV_DB_MAX_RAD_S);
        g_dtcm_ctrl.ep_deadband_rad[ax] = ep_db;
        g_dtcm_ctrl.inv_ep_deadband[ax] = 1.0f / ep_db;
        g_dtcm_ctrl.ev_deadband_rad_s[ax] = ev_db;
        g_dtcm_ctrl.inv_ev_deadband[ax] = 1.0f / ev_db;
        g_dtcm_ctrl.trim_w_max[ax] = fminf(
            LQR_TRIM_OMEGA_FRAC * LQR_OMEGA_MAX_STM32[ax],
            fminf(LQR_TRIM_MAX_STEP_HZ, LQR_TRIM_AXIS_CAP_FRAC * LQR_STEP_LIMIT_STD_HZ) *
                g_dtcm_ctrl.rad_per_step[ax]);
        g_dtcm_ctrl.shaper_w_max[ax] = fminf(
            LQR_SHAPER_OMEGA_FRAC * LQR_OMEGA_MAX_STM32[ax],
            fminf(LQR_SHAPER_MAX_STEP_HZ, LQR_TRIM_AXIS_CAP_FRAC * LQR_STEP_LIMIT_STD_HZ) *
                g_dtcm_ctrl.rad_per_step[ax]);
        g_dtcm_ctrl.shaper_off_cap_steps[ax] = fmaxf(spr_f / LQR_SHAPER_OFF_CAP_REV_DIV, 12.0f);
        g_dtcm_ctrl.trim_q46_scale[ax] = g_dtcm_ctrl.steps_per_rad[ax] * LQR_Q46_PER_STEP_S_SHIFTED_F;

        const uint32_t frz_u32 = (((uint32_t)LQR_ENC_ANCHOR_MOVE_COUNTS * ppr) + (cpr >> 1U)) / cpr;
        const uint32_t frz_eff = (frz_u32 < 1U) ? 1U : frz_u32;
        g_dtcm_ctrl.enc_freeze_min_steps[ax] = (int32_t)frz_eff;

        /* F21B-01 (C25A): Scale freeze tick limit to >= ceil(2*ppr/cpr) -> 0 false-trips on 51200/400 & 51200/1000 */
        const uint32_t frz_lim_cpr = ((2U * ppr) + cpr - 1U) / cpr;
        const uint32_t frz_lim = (frz_lim_cpr > LQR_ENC_FREEZE_TICKS_LIMIT) ? frz_lim_cpr : LQR_ENC_FREEZE_TICKS_LIMIT;
        g_dtcm_ctrl.enc_freeze_ticks_lim[ax] = (uint16_t)((frz_lim > UINT16_MAX) ? UINT16_MAX : frz_lim);

        const uint32_t unm_base = ((LQR_ENC_UNMOVED_LIMIT_STEPS * ppr) + 2000U) / 4000U;
        const uint32_t unm_cpr_floor = (frz_eff * 2U) + 4U;
        const uint32_t unm_eff = (unm_base > unm_cpr_floor) ? unm_base : unm_cpr_floor;
        g_dtcm_ctrl.enc_unmoved_limit_steps[ax] = (int32_t)((unm_eff < 4U) ? 4U : unm_eff);

        const uint32_t jmp_u32 = (((uint32_t)LQR_ENC_MAX_JUMP_AXIS[ax] * cpr) + 2000U) / 4000U;
        g_dtcm_ctrl.enc_max_jump[ax] = (int32_t)((jmp_u32 < 20U) ? 20U : jmp_u32);

        const uint32_t fe_u32 = (spr_u32 + 36U) / 72U;
        g_dtcm_ctrl.enc_max_follow_err_steps[ax] = (int32_t)((fe_u32 < 1U) ? 1U : fe_u32);
        const int64_t fe_c = (((int64_t)spr_u32 * (int64_t)cpr) + 36LL) / 72LL;
        g_dtcm_ctrl.enc_max_follow_err_common[ax] = (fe_c < 1LL) ? 1LL : fe_c;
    }
}

static LQR_NOINLINE void lqr_recompute_eff_gains_cold(void) {
    const float gs = g_ctx.gain_scale;
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const float kp_scale = (float)g_ctx.axis_kp_milli[i] * LQR_MILLI_TO_SCALE;
        const float k_p = gs * kp_scale, k_d = gs * sqrtf(kp_scale);
        const float kp_lo = LQR_KP_LOW[i] * k_p, kp_hi = LQR_KP_HIGH[i] * k_p;
        const float kd_lo = LQR_KD_LOW[i] * k_d, kd_hi = LQR_KD_HIGH[i] * k_d;
        const float ki_lo = LQR_KI_LOW[i] * k_p, ki_hi = LQR_KI_HIGH[i] * k_p;
        g_dtcm_ctrl.kp_lo_eff[i] = kp_lo; g_dtcm_ctrl.kp_d_eff[i] = kp_hi - kp_lo;
        g_dtcm_ctrl.kd_lo_eff[i] = kd_lo; g_dtcm_ctrl.kd_d_eff[i] = kd_hi - kd_lo;
        g_dtcm_ctrl.ki_lo_eff[i] = ki_lo; g_dtcm_ctrl.ki_d_eff[i] = ki_hi - ki_lo;
        g_dtcm_ctrl.trim_kp_lo[i] = LQR_TRIM_KP_GAIN * sqrtf(fmaxf(kp_lo, 0.0f));
        g_dtcm_ctrl.trim_kp_hi[i] = LQR_TRIM_KP_GAIN * sqrtf(fmaxf(kp_hi, 0.0f));
    }
}

static void prime_all_ref_axes_cold(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                    int32_t rel_out[LQR_ENC_VIB_AXES], float q_out[LQR_ENC_VIB_AXES]) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t rel = (nom_steps != NULL)
            ? clamp_i64_to_i32((int64_t)nom_steps[ax] - (int64_t)g_ctx.dh_origin_steps[ax]) : 0;
        rel_out[ax] = rel;
        const float qr = prime_ref_axis_cold(ax, rel, nom_steps != NULL, (nom_steps != NULL) ? nom_steps[ax] : 0);
        if (q_out != NULL) { q_out[ax] = qr; }
    }
}

static void align_observer_bumpless(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                    const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    float q_init[LQR_ENC_VIB_AXES];
    int32_t rel_steps[LQR_ENC_VIB_AXES];
    prime_all_ref_axes_cold(nom_steps, rel_steps, q_init);
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const float q_ref_ax = q_init[ax];
        float q_rad = q_ref_ax;
        if ((enc_rel64 != NULL) && ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) &&
            ((g_ctx.enc_alive_mask & (uint8_t)(1U << ax)) != 0U) &&
            ((g_ctx.enc_fault_mask & (uint8_t)(1U << ax)) == 0U)) {
            const int64_t rel_enc = (nom_steps != NULL)
                ? ((int64_t)nom_steps[ax] - (int64_t)g_ctx.enc_origin_steps[ax]) : 0LL;
            if (g_dtcm_ctrl.ppr_eq_enc[ax] != 0U) {
                int64_t err_base = 0LL;
                if (i64_sub_safe(rel_enc, enc_rel64[ax], &err_base)) {
                    const float err_rad = i64_to_f32(err_base) * g_dtcm_ctrl.rad_per_step[ax];
                    q_rad = isfinite(err_rad) ? (q_ref_ax - err_rad) : q_ref_ax;
                }
            } else {
                int64_t lhs = 0LL, rhs = 0LL, d_common = 0LL;
                if (i64_mul_u16_safe(rel_enc, g_dtcm_ctrl.enc_cpr[ax], &lhs) &&
                    i64_mul_u16_safe(enc_rel64[ax], g_dtcm_ctrl.motor_ppr[ax], &rhs) &&
                    i64_sub_safe(lhs, rhs, &d_common)) {
                    const float err_rad = i64_to_f32(d_common) * g_dtcm_ctrl.rad_per_common[ax];
                    q_rad = isfinite(err_rad) ? (q_ref_ax - err_rad) : q_ref_ax;
                }
            }
        }
        q_init[ax] = q_rad; g_ctx.ekf_q_hat[ax] = q_rad; g_ctx.ekf_dq_hat[ax] = 0.0f; g_ctx.ekf_d_acc[ax] = 0.0f;
        g_ctx.enc_glitch_hold[ax] = 0U; g_ctx.enc_glitch_score[ax] = 0U;
        g_ctx.catchup_held_ticks[ax] = 0U; g_ctx.signed_unmoved_nom_steps[ax] = 0;
    }
    reset_v505_blend_states_cold();
    STM32_DeepLQR_Init(&g_ctx.lqr_st, q_init);
    seed_gravity_comp_cold(q_init, true, !g_ctx.last_is_moving, true);
    notch_reset_all_states();
    shaper_prefill_ring((nom_steps != NULL) ? rel_steps : NULL);
    if (nom_steps == NULL) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.prev_ref_base[ax] = 0; g_ctx.prev_ref_frac[ax] = 0.0f;
            g_ctx.prev_wrapped_base[ax] = 0; g_ctx.prev_q_ref[ax] = LQR_Q_HOME_DH_RAD[ax];
        }
    }
    g_ctx.ref_primed = (nom_steps != NULL);
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int64_t ev = (enc_rel64 != NULL) ? enc_rel64[ax] : 0LL;
        if (enc_rel64 != NULL) { g_ctx.prev_enc_rel64[ax] = ev; }
        g_ctx.enc_anchor[ax] = ev;
    }
    g_ctx.enc_prev_valid = (enc_rel64 != NULL);
}

static LQR_NOINLINE void lqr_mlp_pack_weights_cold(void) {
    /* Pass 1 (F41A-01): 6-row packed W1[16][16][6] (col-pair 15 zero-padded), u40 scale baked into w1_bs */
    float h1_col_bound[96];
    for (uint32_t rg = 0U; rg < 16U; ++rg) {
        const uint32_t r = rg * 6U;
        for (uint32_t lane = 0U; lane < 6U; ++lane) {
            const uint32_t k = r + lane;
            uint32_t sum_abs_w1q = 0U;
            const float w1s = quantize_row_adaptive_hex(
                LQR_NN_W1[k], 30U, LQR_Q_X0_F, g_dtcm_mlp.w1_p[rg], lane, &sum_abs_w1q);
            g_dtcm_mlp.w1_p[rg][15][lane] = 0U;
            g_dtcm_mlp.w1_bs[k][0] = LQR_NN_B1[k] * LQR_SILU_LUT_INV_STEP_F;
            g_dtcm_mlp.w1_bs[k][1] = w1s * LQR_SILU_LUT_INV_STEP_F;
            const float z1_hi_q = LQR_NN_B1[k] + ((16384.0f * w1s) * (float)sum_abs_w1q);
            const float silu_hi = (z1_hi_q > 0.0f) ? (z1_hi_q / (1.0f + expf(-z1_hi_q))) : 0.0f;
            const float hb = fmaxf(0.28f, silu_hi) * 1.005f;
            h1_col_bound[k] = hb;
            g_dtcm_mlp.h1_inv_scale[k] = (LQR_Q_X1_F * LQR_SILU_LUT_STEP_F) / hb;
        }
    }
    /* Pass 2+3: 6-row packed W2[16][48][6] + fused 32B-aligned l23[96] ({b2, w2_s, w3[0..5]}) */
    float w2_row_eff[96];
    for (uint32_t rg = 0U; rg < 16U; ++rg) {
        const uint32_t r = rg * 6U;
        for (uint32_t lane = 0U; lane < 6U; ++lane) {
            const uint32_t row = r + lane;
            for (uint32_t col = 0U; col < 96U; ++col) {
                w2_row_eff[col] = LQR_NN_W2[row][col] * h1_col_bound[col];
            }
            const float w2s = quantize_row_adaptive_hex(
                w2_row_eff, 96U, LQR_Q_X1_F, g_dtcm_mlp.w2_p[rg], lane, NULL);
            g_dtcm_mlp.l23[row].wb[0] = LQR_NN_B2[row] * LQR_SILU_LUT_INV_STEP_F;
            g_dtcm_mlp.l23[row].wb[1] = w2s * LQR_SILU_LUT_INV_STEP_F;
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
                g_dtcm_mlp.l23[row].w3[ax] = LQR_NN_W3[ax][row] * LQR_SILU_LUT_STEP_F;
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Public API Implementation                                                  */
/* -------------------------------------------------------------------------- */

void lqr_enc_vib_preinit_dtcm(void) {
    g_lqr_ctx_inited = 0U;
    g_ctx.initialized = false;
    g_ctx.init_magic = 0U;
}

void lqr_enc_vib_init(void) {
    (void)memset(&g_ctx, 0, sizeof(g_ctx));
    (void)memset(g_shaper_ring, 0, sizeof(g_shaper_ring));
    (void)memset(&g_dtcm_mlp, 0, sizeof(g_dtcm_mlp));
    (void)memset(&g_dtcm_ctrl, 0, sizeof(g_dtcm_ctrl));

    lqr_mlp_pack_weights_cold();

    /* F41A-08: Table-driven DTCM mirror of hot .rodata tables (0 Flash D-Cache miss in 1 kHz) */
    typedef struct { void *dst; const void *src; uint32_t bytes; } dtcm_copy_t;
#define LQR_MIR(d, s) { (d), (s), (uint32_t)sizeof(d) }
    static const dtcm_copy_t k_mirrors[] = {
        LQR_MIR(g_dtcm_mlp.b3, LQR_NN_B3),                           LQR_MIR(g_dtcm_mlp.nn_res_cap, LQR_NN_RES_CAP),
        LQR_MIR(g_dtcm_ctrl.ekf_alpha, LQR_V505_EKF_ALPHA),          LQR_MIR(g_dtcm_ctrl.omega_max, LQR_OMEGA_MAX_STM32),
        LQR_MIR(g_dtcm_ctrl.alpha_max, LQR_ALPHA_MAX_STM32),         LQR_MIR(g_dtcm_ctrl.q_home_dh_rad, LQR_Q_HOME_DH_RAD),
        LQR_MIR(g_dtcm_ctrl.q_min_dh_rad, LQR_Q_MIN_DH_RAD),         LQR_MIR(g_dtcm_ctrl.q_max_dh_rad, LQR_Q_MAX_DH_RAD),
        LQR_MIR(g_dtcm_ctrl.m_kp_cap, LQR_M_KP_CAP_KGM2),            LQR_MIR(g_dtcm_ctrl.j_rotor_refl, LQR_J_ROTOR_REFL_KGM2),
        LQR_MIR(g_dtcm_ctrl.comp_torsion_gain, LQR_COMP_TORSION_GAIN), LQR_MIR(g_dtcm_ctrl.comp_backlash_gain, LQR_COMP_BACKLASH_GAIN),
        LQR_MIR(g_dtcm_ctrl.backlash_half_rad, LQR_BACKLASH_HALF_RAD), LQR_MIR(g_dtcm_ctrl.kd_lpf_alpha, LQR_KD_LPF_ALPHA),
        LQR_MIR(g_dtcm_ctrl.ka_ff_scale, LQR_KA_FF_SCALE),           LQR_MIR(g_dtcm_ctrl.dob_gamma, LQR_DOB_GAMMA),
        LQR_MIR(g_dtcm_ctrl.gear_over_2pi, LQR_GEAR_OVER_2PI_F),     LQR_MIR(g_dtcm_ctrl.avoid_band_lo, LQR_AVOID_BAND_LO_DEG_S),
        LQR_MIR(g_dtcm_ctrl.avoid_band_hi, LQR_AVOID_BAND_HI_DEG_S), LQR_MIR(g_dtcm_ctrl.avoid_band_mid, LQR_AVOID_BAND_MID_DEG_S),
        LQR_MIR(g_dtcm_ctrl.avoid_band_inv_hw, LQR_AVOID_BAND_INV_HALF_W), LQR_MIR(g_dtcm_ctrl.campbell_alpha_f, LQR_CAMPBELL_ALPHA_F),
        LQR_MIR(g_dtcm_ctrl.campbell_candidates, LQR_CAMPBELL_CANDIDATES), LQR_MIR(g_dtcm_ctrl.goertzel_freqs_hz, LQR_GOERTZEL_FREQS_HZ),
        LQR_MIR(g_dtcm_ctrl.triu_r, LQR_TRIU_R),                     LQR_MIR(g_dtcm_ctrl.triu_c, LQR_TRIU_C)
    };
#undef LQR_MIR
    for (uint32_t k = 0U; k < (uint32_t)(sizeof(k_mirrors) / sizeof(k_mirrors[0])); ++k) {
        (void)memcpy(k_mirrors[k].dst, k_mirrors[k].src, (size_t)k_mirrors[k].bytes);
    }

    for (uint32_t u = 0U; u < 16U; ++u) {
        for (uint32_t b = 0U; b < 24U; ++b) { g_dtcm_ctrl.m21_t[u][b] = LQR_M21_FIT[b][u]; }
    }
    g_dtcm_ctrl.m21_sp[0] = LQR_M21_FIT[18][16]; g_dtcm_ctrl.m21_sp[1] = LQR_M21_FIT[19][16];
    g_dtcm_ctrl.m21_sp[2] = LQR_M21_FIT[1][17];  g_dtcm_ctrl.m21_sp[3] = LQR_M21_FIT[5][17];
    g_dtcm_ctrl.m21_sp[4] = LQR_M21_FIT[2][17];  g_dtcm_ctrl.m21_sp[5] = LQR_M21_FIT[18][17];
    g_dtcm_ctrl.m21_sp[6] = LQR_M21_FIT[0][18];  g_dtcm_ctrl.m21_sp[7] = LQR_M21_FIT[6][19];
    g_dtcm_ctrl.m21_sp[8] = LQR_M21_FIT[14][19]; g_dtcm_ctrl.m21_sp[9] = LQR_M21_FIT[0][20];
    for (uint32_t b = 0U; b < 21U; ++b) {
        for (uint32_t i = 0U; i < 5U; ++i) { g_dtcm_ctrl.g21_col[b][i] = LQR_G_FIT[b][i + 1U]; }
    }

    /* F31A-03: Pre-shifted silu_neg_lut[513][2] (40*g linear coeffs) & direct tanh_lut[257][2] */
    for (uint32_t i = 0U; i < LQR_SILU_LUT_N; ++i) {
        const float x0 = (float)i * LQR_SILU_LUT_STEP_F, x1 = (float)(i + 1U) * LQR_SILU_LUT_STEP_F;
        const float g0 = (i == 0U) ? 0.0f : ((-x0 * LQR_SILU_LUT_INV_STEP_F) / (1.0f + expf(x0)));
        const float g1 = ((i + 1U) == LQR_SILU_LUT_N) ? 0.0f : ((-x1 * LQR_SILU_LUT_INV_STEP_F) / (1.0f + expf(x1)));
        const float dg = g1 - g0;
        g_dtcm_mlp.silu_neg_lut[i][0] = g0 - ((float)i * dg);
        g_dtcm_mlp.silu_neg_lut[i][1] = dg;
    }
    for (uint32_t i = 0U; i < LQR_TANH_LUT_N; ++i) {
        const float y0 = tanhf((float)i * LQR_TANH_LUT_STEP_F);
        const float y1 = ((i + 1U) == LQR_TANH_LUT_N) ? 1.0f : tanhf((float)(i + 1U) * LQR_TANH_LUT_STEP_F);
        const float dy = y1 - y0;
        g_dtcm_mlp.tanh_lut[i][0] = y0 - ((float)i * dy);
        g_dtcm_mlp.tanh_lut[i][1] = dy;
    }
    g_dtcm_mlp.tanh_lut[LQR_TANH_LUT_N][0] = 1.0f;

    /* Precompute hot-path reciprocals, observer deltas, compact fric_ax[6] & J1-D inv_veps */
    uint16_t def_ppr[LQR_ENC_VIB_AXES];
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        def_ppr[ax] = (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT;
        g_dtcm_ctrl.obs_al_lo[ax] = LQR_OBS_ALPHA_LOW[ax];
        g_dtcm_ctrl.obs_al_d[ax]  = LQR_OBS_ALPHA_HIGH[ax] - LQR_OBS_ALPHA_LOW[ax];
        g_dtcm_ctrl.obs_be_lo[ax] = LQR_OBS_BETA_LOW[ax];
        g_dtcm_ctrl.obs_be_d[ax]  = LQR_OBS_BETA_HIGH[ax] - LQR_OBS_BETA_LOW[ax];
        g_dtcm_ctrl.inv_omega_sched[ax] = 1.0f / LQR_OMEGA_SCHED_RAD_S[ax];
        g_dtcm_ctrl.inv_omega_max[ax]   = 1.0f / LQR_OMEGA_MAX_STM32[ax];
        g_dtcm_ctrl.inv_alpha_max[ax]   = 1.0f / LQR_ALPHA_MAX_STM32[ax];
        g_dtcm_ctrl.inv_omega_safe[ax]  = 1.0f / LQR_OMEGA_SAFE_45V[ax];
        g_dtcm_ctrl.inv_gearbox_ks[ax]  = 1.0f / LQR_GEARBOX_KS_NM_RAD[ax];
        g_dtcm_ctrl.preview_k_eff[ax]   = (0.5f * LQR_PREVIEW_K1[ax]) + LQR_PREVIEW_K2[ax];
        g_dtcm_ctrl.tau_cap_nm[ax]      = fminf(LQR_TAU_LIMIT_NM[ax], LQR_TAU_DATASHEET_TR_NM[ax]);
        g_dtcm_ctrl.dob_lim_nm[ax]      = LQR_DOB_TAU_LIMIT_FRAC * g_dtcm_ctrl.tau_cap_nm[ax];
        g_dtcm_ctrl.inv_dob_denom_cap[ax] = 1.0f / fmaxf(LQR_M_KD_CAP_KGM2[ax] * LQR_DOB_VEL_K, LQR_DOB_VEL_MIN_DENOM);
        g_dtcm_ctrl.trim_dw_max[ax]     = (LQR_TRIM_SLEW_ALPHA_FRAC * LQR_TS_S) * LQR_ALPHA_MAX_STM32[ax];
        const float veps_scale = (ax == 0U) ? LQR_V514_J1_LUGRE_VEPS_SCALE : LQR_V508_LUGRE_VEPS_SCALE;
        lqr_fric_axis_t *const fp = &g_dtcm_ctrl.fric_ax[ax];
        fp->inv_vs = 1.0f / LQR_V505_LUGRE_VS[ax]; fp->inv_veps = 1.0f / (LQR_V505_LUGRE_VEPS[ax] * veps_scale);
        fp->tau_c = LQR_V505_LUGRE_TAU_C[ax];      fp->delta_s = LQR_V505_LUGRE_TAU_S[ax] - LQR_V505_LUGRE_TAU_C[ax];
        fp->bv = LQR_V505_LUGRE_BV[ax];            fp->cap = LQR_V505_LUGRE_CAP[ax];
        fp->damping = LQR_DAMPING_NMS_RAD[ax];     fp->friction = LQR_FRICTION_NM[ax];
        fp->strib_eff = LQR_STRIBECK_SCALE * LQR_STRIBECK_PEAK_NM[ax];
        g_dtcm_ctrl.comp_alpha_kj_inv[ax] = LQR_V505_COMP_ALPHA * LQR_V505_KJ_INV_RAD_PER_NM[ax];
        g_dtcm_ctrl.ekf_beta_inv_ts[ax]   = LQR_V505_EKF_BETA[ax] * LQR_INV_TS_F;
        g_dtcm_ctrl.ekf_gamma_inv_ts2[ax] = (LQR_V505_EKF_GAMMA[ax] * LQR_V509_EKF_GAMMA_SCALE) * LQR_INV_TS2_F;
        float dz_hom = fabsf(LQR_G_HOME_NM[ax]) * g_dtcm_ctrl.inv_gearbox_ks[ax];
        if (ax == 2U) { dz_hom = j3_torsion_solve_f32(dz_hom); }
        g_dtcm_ctrl.torsion_s_hom[ax] = ((LQR_G_HOME_NM[ax] >= 0.0f) ? 1.0f : -1.0f) * dz_hom;
        g_ctx.axis_kp_milli[ax] = LQR_AXIS_KP_MILLI_DEF;
        g_ctx.prev_q_ref[ax] = LQR_Q_HOME_DH_RAD[ax];
        g_ctx.ekf_q_hat[ax]  = LQR_Q_HOME_DH_RAD[ax];
    }
    update_axis_scale_dtcm_cold(def_ppr, def_ppr);
    g_ctx.mode = LQR_MODE_LQR_ENC_VIB; g_ctx.lqr_flags = LQR_FLAGS_ALL; g_ctx.gain_scale = LQR_DEFAULT_GAIN_SCALE;
    lqr_recompute_eff_gains_cold();
    g_ctx.shaper_mode = VIB_MODE_EI; g_ctx.vib_flags = VIB_FLAGS_DEFAULT;
    g_ctx.fn1_hz = LQR_VIB_FN1_DEFAULT_HZ; g_ctx.zeta1 = LQR_VIB_ZETA1_DEFAULT;
    g_ctx.fn2_hz = LQR_VIB_FN2_DEFAULT_HZ; g_ctx.zeta2 = LQR_VIB_ZETA2_DEFAULT;
    g_ctx.notch_q = LQR_VIB_NOTCH_Q_DEFAULT; res_guard_reset_cold();
    for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
        g_ctx.goertzel_coeff[b] = 2.0f * cosf((LQR_TWO_PI_F * LQR_GOERTZEL_FREQS_HZ[b]) / LQR_FS_HZ_F);
    }
    STM32_DeepLQR_Init(&g_ctx.lqr_st, LQR_Q_HOME_DH_RAD);
    eval_g6_f32(LQR_Q_HOME_DH_RAD, g_ctx.lqr_st.tau_prev_nm);
    shaper_rebuild_banks();
    shaper_select_active_taps(&g_ctx.shaper.active);
    shaper_set_identity(&g_ctx.shaper.prev);
    shaper_prefill_ring(NULL);
    notch_recompute_all(); campbell_recompute_cache(); vib_diag_reset();
    g_ctx.step_dt_ticks = 1U; g_ctx.initialized = true; g_ctx.init_magic = LQR_CTX_INIT_MAGIC;
    g_lqr_ctx_inited = 1U;
}

void lqr_enc_vib_reset_tracking(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    lqr_ensure_ready();
    /* Preserve g_ctx.enc_origin_steps, dh_origin_steps & enc_ever_alive_mask on STOP / CLEAR_HELD */
    reset_enc_health_cold(true);
    g_ctx.step_dt_ticks = 1U;
    res_guard_reset_cold();
    g_ctx.wcet_max_us = 0U;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.diag_tau_nm[ax] = 0.0f; g_ctx.diag_enc_err_deg[ax] = 0.0f;
        g_ctx.diag_w_trim_deg_s[ax] = 0.0f; g_ctx.w_trim_lpf[ax] = 0.0f; g_ctx.w_trim_int[ax] = 0.0f;
        g_ctx.shaper_w_lpf[ax] = 0.0f; g_ctx.shaper_trim_int_steps[ax] = 0.0f; g_ctx.shaper_prev_rf_tgt[ax] = 0.0f; g_ctx.shaper_drf_lpf[ax] = 0.0f; g_ctx.trim_consumed_ext[ax] = 0;
        g_ctx.dq_nom_filt[ax] = 0.0f; g_ctx.axis_nom_quiet_ticks[ax] = 0U;
        g_ctx.axis_active_ticks[ax] = 0U;
    }
    g_ctx.trim_consumed_ext_valid = false;
    g_ctx.last_is_moving = false;
    g_ctx.prev_trim_enabled = false;
    lqr_clear_shaper_tail_state();
    align_observer_bumpless(origin_steps, enc_rel64);
    vib_diag_reset();
}

void lqr_enc_vib_soft_stop_hold(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    lqr_ensure_ready();
    /* v521 F51A-06: Preserve enc_alive_mask on healthy axes, enc_fault_mask, enc_ever_alive_mask & diag_enc_err_deg */
    g_ctx.enc_alive_mask &= (uint8_t)(~g_ctx.enc_fault_mask);
    g_ctx.catchup_hold_mask = 0U;
    g_ctx.step_dt_ticks = 1U;
    res_guard_reset_cold();
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.diag_w_trim_deg_s[ax] = 0.0f; g_ctx.w_trim_lpf[ax] = 0.0f; g_ctx.w_trim_int[ax] = 0.0f;
        g_ctx.shaper_w_lpf[ax] = 0.0f; g_ctx.shaper_trim_int_steps[ax] = 0.0f; g_ctx.shaper_prev_rf_tgt[ax] = 0.0f; g_ctx.shaper_drf_lpf[ax] = 0.0f; g_ctx.trim_consumed_ext[ax] = 0;
        g_ctx.dq_nom_filt[ax] = 0.0f; g_ctx.axis_nom_quiet_ticks[ax] = 0U;
        g_ctx.axis_active_ticks[ax] = 0U;
    }
    g_ctx.trim_consumed_ext_valid = false;
    g_ctx.last_is_moving = false;
    g_ctx.prev_trim_enabled = false;
    lqr_clear_shaper_tail_state();
    align_observer_bumpless(origin_steps, enc_rel64);
}

void lqr_enc_vib_sync_origin_ex(const int32_t enc_origin_steps[LQR_ENC_VIB_AXES],
                                const int32_t dh_origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    lqr_ensure_ready();
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        if (enc_origin_steps != NULL) { g_ctx.enc_origin_steps[ax] = enc_origin_steps[ax]; }
        if (dh_origin_steps != NULL)  { g_ctx.dh_origin_steps[ax] = dh_origin_steps[ax]; }
    }
    lqr_enc_vib_reset_tracking(enc_origin_steps, enc_rel64);
}

void lqr_enc_vib_sync_origin(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                             const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    lqr_enc_vib_sync_origin_ex(origin_steps, origin_steps, enc_rel64);
}

bool lqr_enc_vib_apply_lqr_config_ex(const lqr_config_wire_t *cfg,
                                     const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                     const int64_t enc_rel64[LQR_ENC_VIB_AXES],
                                     bool is_stationary) {
    if (cfg == NULL) { return false; }
    lqr_ensure_ready();

    /* Copy packed payload safely to avoid unaligned Cortex-M7 VFP access. */
    lqr_config_wire_t local_cfg;
    (void)memcpy(&local_cfg, cfg, sizeof(local_cfg));

    if ((local_cfg.mode > LQR_MODE_LQR_ENC_VIB) ||
        !valid_f32_range(local_cfg.gain_scale, LQR_GAIN_SCALE_MIN, LQR_GAIN_SCALE_MAX, false)) {
        return false;
    }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        if (local_cfg.axis_kp_milli[ax] > LQR_AXIS_KP_MILLI_MAX) { return false; }
    }

    const bool was_shaper_en = shaper_is_enabled_now();
    const uint8_t prev_mode  = g_ctx.mode;
    g_ctx.mode = local_cfg.mode;
    g_ctx.lqr_flags = local_cfg.flags;
    g_ctx.gain_scale = local_cfg.gain_scale;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.axis_kp_milli[ax] = (local_cfg.axis_kp_milli[ax] == 0U)
            ? LQR_AXIS_KP_MILLI_DEF : local_cfg.axis_kp_milli[ax];
    }
    lqr_recompute_eff_gains_cold();
    if (prev_mode != g_ctx.mode) { g_ctx.wcet_max_us = 0U; }
    if ((prev_mode != g_ctx.mode) || ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) == 0U)) {
        (void)memset(g_ctx.w_trim_lpf, 0, sizeof(g_ctx.w_trim_lpf));
        (void)memset(g_ctx.w_trim_int, 0, sizeof(g_ctx.w_trim_int));
    }
    if ((prev_mode >= LQR_MODE_LQR_ENC) && (g_ctx.mode < LQR_MODE_LQR_ENC)) {
        /* v524 HIGH-03: Re-anchor shaper_base_trim when switching (1,0)/(1,1) -> (0,1) so old LQR trim never kicks back */
        g_ctx.shaper_base_valid = false;
    }
    if (was_shaper_en != shaper_is_enabled_now()) { shaper_update_active_bumpless(true, is_stationary); }
    if ((g_ctx.mode < LQR_MODE_LQR_ENC) && !shaper_is_enabled_now() &&
        (g_ctx.shaper.xfade_rem == 0U) && !g_ctx.shaper_draining) {
        lqr_clear_shaper_tail_state();
    }

    /* F41B-07 / Q41-05 / M51-02 / Q51-02: Cold wipe ONLY when stationary; NEVER silently clear enc_fault_mask */
    if (is_stationary && !g_ctx.last_is_moving) {
        const uint8_t prev_flt = g_ctx.enc_fault_mask;
        lqr_clear_shaper_tail_state();
        const bool cl_enc = (g_ctx.mode >= LQR_MODE_LQR_ENC) && ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U);
        reset_enc_health_cold(cl_enc);
        g_ctx.enc_fault_mask = prev_flt;
        g_ctx.enc_alive_mask &= (uint8_t)(~prev_flt);
        align_observer_bumpless(nom_steps, enc_rel64);
    }
    return true;
}

bool lqr_enc_vib_apply_lqr_config(const lqr_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                  const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    if (cfg == NULL) { return false; }
    lqr_ensure_ready();
    return lqr_enc_vib_apply_lqr_config_ex(cfg, nom_steps, enc_rel64, !g_ctx.last_is_moving);
}

bool lqr_enc_vib_apply_vib_config_ex(const vib_config_wire_t *cfg,
                                     const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                     bool is_stationary) {
    if (cfg == NULL) { return false; }
    lqr_ensure_ready();

    vib_config_wire_t local_cfg;
    (void)memcpy(&local_cfg, cfg, sizeof(local_cfg));

    if ((local_cfg.shaper_mode > VIB_MODE_NOTCH) ||
        !valid_f32_range(local_cfg.fn1_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ, true) ||
        !valid_f32_range(local_cfg.fn2_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ, true) ||
        !valid_f32_range(local_cfg.zeta1, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX, false) ||
        !valid_f32_range(local_cfg.zeta2, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX, false)) {
        return false;
    }
    /* F08-C + Q41-09: Reject 2-Mode fn2 <= fn1 and shaper configs whose max delay exceeds 511 ms. */
    const float next_fn1 = (local_cfg.fn1_hz > 0.0f) ? local_cfg.fn1_hz : g_ctx.fn1_hz;
    const float next_fn2 = (local_cfg.fn2_hz > 0.0f) ? local_cfg.fn2_hz : g_ctx.fn2_hz;
    if ((local_cfg.shaper_mode >= VIB_MODE_ZV) && (local_cfg.shaper_mode <= VIB_MODE_2MODE)) {
        const float td1 = LQR_FS_HZ_F / (next_fn1 * sqrtf(1.0f - (local_cfg.zeta1 * local_cfg.zeta1)));
        float max_dly = td1;
        if (local_cfg.shaper_mode == VIB_MODE_ZV) { max_dly = 0.5f * td1; }
        else if (local_cfg.shaper_mode == VIB_MODE_2MODE) {
            if (next_fn2 <= next_fn1) { return false; }
            max_dly = td1 + (LQR_FS_HZ_F / (next_fn2 * sqrtf(1.0f - (local_cfg.zeta2 * local_cfg.zeta2))));
        }
        if ((!isfinite(max_dly)) || (max_dly > (float)LQR_SHAPER_MAX_DELAY)) { return false; }
    }

    const bool was_shaper_en = shaper_is_enabled_now();
    const uint8_t prev_sm = g_ctx.shaper_mode, prev_vf = g_ctx.vib_flags;
    const float prev_fn1 = g_ctx.fn1_hz, prev_zeta1 = g_ctx.zeta1;
    const float prev_fn2 = g_ctx.fn2_hz, prev_zeta2 = g_ctx.zeta2, prev_notch_q = g_ctx.notch_q;

    g_ctx.shaper_mode = local_cfg.shaper_mode;
    g_ctx.vib_flags = local_cfg.flags;
    if (local_cfg.fn1_hz > 0.0f) { g_ctx.fn1_hz = local_cfg.fn1_hz; }
    if (local_cfg.fn2_hz > 0.0f) { g_ctx.fn2_hz = local_cfg.fn2_hz; }
    g_ctx.zeta1 = local_cfg.zeta1;
    g_ctx.zeta2 = local_cfg.zeta2;
    g_ctx.notch_q = (local_cfg.reserved > 0U)
        ? clamp_f32((float)local_cfg.reserved * LQR_VIB_NOTCH_Q_SCALE, LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX)
        : LQR_VIB_NOTCH_Q_DEFAULT;

    const bool modal_params_changed =
        (fabsf(g_ctx.fn1_hz - prev_fn1) > 1.0e-5f) || (fabsf(g_ctx.zeta1 - prev_zeta1) > 1.0e-5f) ||
        (fabsf(g_ctx.fn2_hz - prev_fn2) > 1.0e-5f) || (fabsf(g_ctx.zeta2 - prev_zeta2) > 1.0e-5f);
    if (modal_params_changed) { shaper_rebuild_banks(); }

    const bool now_shaper_en = shaper_is_enabled_now();
    const bool shaper_changed =
        (was_shaper_en != now_shaper_en) ||
        (now_shaper_en && ((prev_sm != g_ctx.shaper_mode) || modal_params_changed));
    if (shaper_changed) {
        bool has_res = (g_ctx.shaper.xfade_rem > 0U);
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            if ((fabsf(g_ctx.prev_ref_frac[ax]) >= 0.5f) ||
                (fabsf(g_ctx.shaper_trim_int_steps[ax]) >= 0.5f)) {
                has_res = true;
            }
        }
        const bool snap_shaper = is_stationary || (was_shaper_en && !now_shaper_en && !has_res);
        shaper_update_active_bumpless(true, snap_shaper);
        if (was_shaper_en && !now_shaper_en && (!is_stationary || g_ctx.last_is_moving) && has_res) {
            /* v524 HIGH-01: Drain residual PA7 offset smoothly to 0 instead of chopping mid-move! */
            g_ctx.shaper_draining = true;
        } else {
            g_ctx.shaper_draining = false;
        }
        g_ctx.wcet_max_us = 0U;
    } else if (prev_vf != g_ctx.vib_flags) {
        g_ctx.wcet_max_us = 0U;
    }

    campbell_recompute_cache();

    /* Only recompute & zero Biquad notch states if modal frequencies or Q actually changed */
    if ((fabsf(g_ctx.fn1_hz - prev_fn1) > 1.0e-5f) ||
        (fabsf(g_ctx.fn2_hz - prev_fn2) > 1.0e-5f) ||
        (fabsf(g_ctx.notch_q - prev_notch_q) > 1.0e-5f)) {
        notch_recompute_all();
    }

    /* F41B-07 / Q41-05: Only prefill/reset shaper ring when genuinely stationary (never mid-PAUSE) */
    if (is_stationary && !g_ctx.last_is_moving) {
        lqr_clear_shaper_tail_state();
        if (nom_steps != NULL) {
            int32_t rel_steps[LQR_ENC_VIB_AXES];
            prime_all_ref_axes_cold(nom_steps, rel_steps, NULL);
            shaper_prefill_ring(rel_steps);
            g_ctx.ref_primed = true;
        } else {
            g_ctx.ref_primed = false;
        }
        seed_gravity_comp_cold(g_ctx.lqr_st.q_hat, false, true, true);
    }
    return true;
}

bool lqr_enc_vib_apply_vib_config(const vib_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES]) {
    if (cfg == NULL) { return false; }
    lqr_ensure_ready();
    return lqr_enc_vib_apply_vib_config_ex(cfg, nom_steps, !g_ctx.last_is_moving);
}

typedef struct {
    float   q_ref[LQR_ENC_VIB_AXES], dq_ref[LQR_ENC_VIB_AXES], ddq_ref[LQR_ENC_VIB_AXES];
    float   q_meas[LQR_ENC_VIB_AXES], sig[LQR_ENC_VIB_AXES], dq_damp_fb[LQR_ENC_VIB_AXES];
    float   tau_nn[LQR_ENC_VIB_AXES], m6[LQR_ENC_VIB_AXES][LQR_ENC_VIB_AXES];
    float   g6[LQR_ENC_VIB_AXES], g6_ref[LQR_ENC_VIB_AXES], m_ddq_arr[LQR_ENC_VIB_AXES];
    float   w_trim_rad_s[LQR_ENC_VIB_AXES], ref_frac[LQR_ENC_VIB_AXES], d_ref_frac[LQR_ENC_VIB_AXES];
    int32_t nom_step_delta[LQR_ENC_VIB_AXES];
    bool    axis_enc_alive[LQR_ENC_VIB_AXES];
    bool    ddq_any_nz;
} lqr_step_work_t;

static LQR_NOINLINE void lqr_step_mode_off_cold(const float q_ref[LQR_ENC_VIB_AXES],
                                                const float dq_ref[LQR_ENC_VIB_AXES],
                                                bool keep_shaper) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.lqr_st.q_hat[ax] = q_ref[ax];  g_ctx.lqr_st.dq_hat[ax] = dq_ref[ax];
        g_ctx.lqr_st.dq_prev[ax] = dq_ref[ax]; g_ctx.lqr_st.acc_filt[ax] = 0.0f; g_ctx.lqr_st.ev_filt[ax] = 0.0f;
        g_ctx.lqr_st.z_int[ax] = decay_to_zero_f32(g_ctx.lqr_st.z_int[ax], LQR_IDLE_INT_DECAY);
        g_ctx.lqr_st.d_hat_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_nm[ax], LQR_ENC_FAULT_DECAY);
        g_ctx.lqr_st.d_hat_sag_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_sag_nm[ax], LQR_ENC_FAULT_DECAY);
        g_ctx.lqr_st.tau_prev_nm[ax] = LQR_G_HOME_NM[ax];
        g_ctx.ekf_q_hat[ax] = q_ref[ax]; g_ctx.ekf_dq_hat[ax] = dq_ref[ax]; g_ctx.ekf_d_acc[ax] = 0.0f;
        g_ctx.diag_tau_nm[ax] = 0.0f;
        g_ctx.w_trim_lpf[ax] = 0.0f; g_ctx.w_trim_int[ax] = 0.0f;
        if (!keep_shaper) {
            g_ctx.diag_w_trim_deg_s[ax] = 0.0f;
            g_ctx.shaper_w_lpf[ax] = 0.0f;
            g_ctx.shaper_trim_int_steps[ax] = 0.0f;
            g_ctx.shaper_prev_rf_tgt[ax] = 0.0f;
            g_ctx.shaper_drf_lpf[ax] = 0.0f;
        }
    }
    reset_v505_blend_states_cold();
    g_ctx.lqr_st.tick_count++;
    notch_reset_all_states();
    if (!keep_shaper) {
        g_ctx.trim_consumed_ext_valid = false;
        lqr_clear_shaper_tail_state();
    }
}

/* v524: Per-axis motion gate + filtered nominal velocity dq_nom_filt[6] (CRITICAL-02: 0 DIR flips down to ~40 Hz) */
static void lqr_update_axis_active_ticks_cold(const lqr_step_work_t *w, bool permitted, bool moving) {
    if (!moving || !permitted) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.axis_active_ticks[ax] = 0U;
            g_ctx.dq_nom_filt[ax] = 0.0f;
            g_ctx.axis_nom_quiet_ticks[ax] = 0U;
        }
        return;
    }
    const bool sh_on_or_drain = shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t dn = w->nom_step_delta[ax];
        if (dn != 0) {
            g_ctx.axis_nom_quiet_ticks[ax] = 0U;
            const float dqn_raw = ((float)dn * LQR_INV_TS_F) * g_dtcm_ctrl.rad_per_step[ax];
            float prev_dqn = g_ctx.dq_nom_filt[ax];
            if ((dqn_raw * prev_dqn) < 0.0f) { prev_dqn = 0.0f; }
            g_ctx.dq_nom_filt[ax] = clamp_f32(
                sanitize_f32(prev_dqn + (LQR_NOM_DQ_LPF_ALPHA * (dqn_raw - prev_dqn))),
                -g_dtcm_ctrl.omega_max[ax], g_dtcm_ctrl.omega_max[ax]);
        } else {
            if (g_ctx.axis_nom_quiet_ticks[ax] < 255U) { g_ctx.axis_nom_quiet_ticks[ax]++; }
            const float dec_a = (g_ctx.axis_nom_quiet_ticks[ax] >= LQR_NOM_QUIET_TICKS) ? 0.15f : LQR_NOM_DQ_LPF_ALPHA;
            float dqn_next = g_ctx.dq_nom_filt[ax] * (1.0f - dec_a);
            if (fabsf(dqn_next) < LQR_ZERO_SNAP_EPS) { dqn_next = 0.0f; }
            g_ctx.dq_nom_filt[ax] = dqn_next;
        }
        const bool sh_res_ax = sh_on_or_drain && (fabsf(g_ctx.shaper_trim_int_steps[ax]) >= 0.5f);
        if ((dn != 0) || (fabsf(w->ref_frac[ax]) >= 0.5f) || sh_res_ax) {
            g_ctx.axis_active_ticks[ax] = LQR_AXIS_ACTIVE_TAIL_TICKS;
        } else if (g_ctx.axis_active_ticks[ax] > 0U) {
            g_ctx.axis_active_ticks[ax]--;
        }
    }
}

/* v2_5: Common-ratio 6-axis shaper synchronization scale rho in (0, 1].
 * Guarantees all 6 axes share the EXACT same time lag (0 inter-axis phase skew) even if 1 axis nears cap. */
static float lqr_compute_shaper_sync_rho_cold(const lqr_step_work_t *w) {
    float rho = 1.0f;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const float arf = fabsf(w->ref_frac[ax]);
        const float cap = g_dtcm_ctrl.shaper_off_cap_steps[ax];
        if (arf > cap) {
            const float r_ax = cap / arf;
            if (r_ax < rho) { rho = r_ax; }
        }
    }
    return rho;
}

/* v524 + v2_5: Shared open-loop PA7/shaper velocity generator (Flash .text, +0 B ITCM).
 * Uses synchronized common-ratio rf_tgt = rho_sync * ref_frac across all 6 axes (0 phase skew). */
static float lqr_compute_shaper_axis_vel_cold(
    uint32_t i,
    const lqr_step_work_t *w,
    float rho_sync,
    bool active_ax,
    float trim_sh_i,
    bool integrate_state,
    float *out_abs_err_steps) {
    const float rps = g_dtcm_ctrl.rad_per_step[i];
    const float max_sh = g_dtcm_ctrl.shaper_w_max[i];
    const float rf_raw = w->ref_frac[i];
    const float rf_tgt = rho_sync * rf_raw;
    const float d_rf_sync = (rho_sync >= 0.9999f)
        ? w->d_ref_frac[i]
        : (rf_tgt - g_ctx.shaper_prev_rf_tgt[i]);
    g_ctx.shaper_prev_rf_tgt[i] = rf_tgt;
    const float d_rf_f = sanitize_f32(
        g_ctx.shaper_drf_lpf[i] + (0.08f * (d_rf_sync - g_ctx.shaper_drf_lpf[i])));
    g_ctx.shaper_drf_lpf[i] = d_rf_f;
    const bool recovering = ((rf_raw * d_rf_f) < 0.0f) ||
                            ((g_ctx.axis_nom_quiet_ticks[i] > 0U) && (fabsf(rf_raw) < 1.0f));
    const bool sat_recover = (rho_sync < 0.999f) && recovering &&
                             ((trim_sh_i * rf_raw) >= 0.0f) &&
                             (fabsf(trim_sh_i) < fabsf(rf_raw)) &&
                             (fabsf(rf_raw) > 1.0e-3f);
    const float e_sh_steps = sat_recover ? (-trim_sh_i) : (rf_tgt - trim_sh_i);
    if (out_abs_err_steps != NULL) { *out_abs_err_steps = fabsf(e_sh_steps); }
    if (!active_ax) {
        g_ctx.shaper_w_lpf[i] = 0.0f;
        g_ctx.shaper_prev_rf_tgt[i] = 0.0f;
        g_ctx.shaper_drf_lpf[i] = 0.0f;
        if (integrate_state) { g_ctx.shaper_trim_int_steps[i] = trim_sh_i; }
        else { g_ctx.shaper_trim_int_steps[i] = 0.0f; }
        return 0.0f;
    }
    float w_tgt;
    if (sat_recover) {
        /* v524: Smooth proportional recovery across full shaper tail (0 dead plateau, 0 quantization chatter) */
        const float d_prop = ((rf_raw * d_rf_f) < 0.0f)
            ? (trim_sh_i * (d_rf_f / rf_raw)) : 0.0f;
        w_tgt = clamp_f32(sanitize_f32((d_prop * LQR_INV_TS_F) * rps), -max_sh, max_sh);
    } else {
        const float dq_sh_minus_nom = (d_rf_f * LQR_INV_TS_F) * rps;
        const float q_err_sh = e_sh_steps * rps;
        w_tgt = clamp_f32(
            sanitize_f32(dq_sh_minus_nom + (LQR_SHAPER_ONLY_KP_F * q_err_sh)),
            -max_sh, max_sh);
    }
    const float dq_nom_i = g_ctx.dq_nom_filt[i];
    const float adq = fabsf(dq_nom_i);
    float opp_lim = max_sh;
    if (adq > LQR_ZERO_SNAP_EPS) {
        const uint8_t qt = g_ctx.axis_nom_quiet_ticks[i];
        const float s_q = (qt >= LQR_NOM_QUIET_TICKS)
            ? clamp_f32((float)(qt - LQR_NOM_QUIET_TICKS) * LQR_NOM_QUIET_RAMP_INV_F, 0.0f, 1.0f) : 0.0f;
        opp_lim = ((LQR_SHAPER_DIR_CLAMP_FRAC * adq) * (1.0f - s_q)) + (max_sh * s_q);
        if ((dq_nom_i > 0.0f) && (w_tgt < -opp_lim))     { w_tgt = -opp_lim; }
        else if ((dq_nom_i < 0.0f) && (w_tgt > opp_lim)) { w_tgt = opp_lim; }
    }
    const float w_prev = g_ctx.shaper_w_lpf[i];
    float w_out = clamp_f32(
        sanitize_f32(w_prev + (LQR_SHAPER_ONLY_LPF_ALPHA * (w_tgt - w_prev))),
        -max_sh, max_sh);
    if (adq > LQR_ZERO_SNAP_EPS) {
        if ((dq_nom_i > 0.0f) && (w_out < -opp_lim))     { w_out = -opp_lim; }
        else if ((dq_nom_i < 0.0f) && (w_out > opp_lim)) { w_out = opp_lim; }
    }
    /* v524: Monotonic zero-overshoot tail landing & zero quantization chatter at 0 (0 tail DIR flips!) */
    if ((rf_tgt <= 0.0f) && (trim_sh_i <= 0.0f)) {
        if (w_out > 0.0f) {
            const float w_cap_land = ((-trim_sh_i) * 500.0f) * rps;
            if (w_out > w_cap_land) { w_out = w_cap_land; }
        } else if (recovering && (trim_sh_i == 0.0f)) {
            w_out = 0.0f;
        }
    } else if ((rf_tgt >= 0.0f) && (trim_sh_i >= 0.0f)) {
        if (w_out < 0.0f) {
            const float w_cap_land = (trim_sh_i * 500.0f) * rps;
            if (w_out < -w_cap_land) { w_out = -w_cap_land; }
        } else if (recovering && (trim_sh_i == 0.0f)) {
            w_out = 0.0f;
        }
    }
    if ((fabsf(w_out) < LQR_ZERO_SNAP_EPS) &&
        (fabsf(rf_tgt) < 0.05f) && (fabsf(e_sh_steps) < 0.05f)) {
        w_out = 0.0f;
    }
    g_ctx.shaper_w_lpf[i] = w_out;
    if (integrate_state) {
        g_ctx.shaper_trim_int_steps[i] = sanitize_f32(
            trim_sh_i + ((w_out * g_dtcm_ctrl.steps_per_rad[i]) * LQR_TS_S));
    }
    return w_out;
}

/* v524: Open-loop Input-Shaper-Only tracker (mode=OFF + shaper/drain ON, Flash .text +0 B ITCM).
 * Anchors shaper_base_trim[6] on entry so prior LQR trim never kicks back (HIGH-03). */
static LQR_NOINLINE void lqr_step_shaper_only_cold(
    const lqr_step_work_t *w,
    bool permitted,
    bool moving,
    int64_t out_trim_vel_q46[LQR_ENC_VIB_AXES]) {
    const bool active_global = permitted && (moving || g_ctx.shaper_tail_active);
    if (!active_global) {
        g_ctx.shaper_base_valid = false;
    } else if (g_ctx.trim_consumed_ext_valid && !g_ctx.shaper_base_valid) {
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            const float st_f = g_ctx.shaper_trim_int_steps[i];
            const int32_t st_i = (int32_t)(st_f + ((st_f >= 0.0f) ? 0.5f : -0.5f));
            g_ctx.shaper_base_trim[i] = g_ctx.trim_consumed_ext[i] - st_i;
        }
        g_ctx.shaper_base_valid = true;
    }
    const float rho_sync = lqr_compute_shaper_sync_rho_cold(w);
    float max_abs_err = 0.0f;
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const bool ax_on = active_global && (g_ctx.axis_active_ticks[i] > 0U);
        const float trim_sh_i = (g_ctx.trim_consumed_ext_valid && g_ctx.shaper_base_valid)
            ? (float)(g_ctx.trim_consumed_ext[i] - g_ctx.shaper_base_trim[i])
            : g_ctx.shaper_trim_int_steps[i];
        float err_i = 0.0f;
        const float w_out = lqr_compute_shaper_axis_vel_cold(i, w, rho_sync, ax_on, trim_sh_i, true, &err_i);
        if (ax_on) { max_abs_err = fmaxf(max_abs_err, err_i); }
        g_ctx.diag_w_trim_deg_s[i] = ax_on ? (w_out * LQR_RAD_TO_DEG_F) : 0.0f;
        if (out_trim_vel_q46 != NULL) {
            out_trim_vel_q46[i] = ax_on
                ? ((int64_t)(int32_t)(w_out * g_dtcm_ctrl.trim_q46_scale[i]) * (1LL << LQR_Q46_SHIFT_BITS))
                : 0LL;
        }
    }
    g_ctx.trim_consumed_ext_valid = false;
    if (active_global && (max_abs_err >= 0.5f)) {
        g_ctx.shaper_tail_active = true;
    }
    if (!shaper_is_enabled_now() && (g_ctx.shaper.xfade_rem == 0U) &&
        g_ctx.shaper_draining && (max_abs_err < 0.5f)) {
        g_ctx.shaper_draining = false;
        g_ctx.shaper_tail_active = false;
        g_ctx.shaper_base_valid = false;
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            g_ctx.shaper_w_lpf[i] = 0.0f;
            g_ctx.shaper_trim_int_steps[i] = 0.0f;
            g_ctx.shaper_prev_rf_tgt[i] = 0.0f;
            g_ctx.shaper_drf_lpf[i] = 0.0f;
        }
    }
}

/* v524 + v2_5: Smooth Outer-Loop Cascade LQR + Synchronized 6-Axis PA7 Shaper (Flash .text, 0 ITCM cost).
 * - Per-axis ep_deadband_rad[6] & decoupled ev velocity damping ev_deadband_rad_s[6].
 * - Soft-clamped DOB velocity contribution & common-ratio rho_sync shaper across all 6 axes. */
static LQR_NOINLINE void lqr_step_trim_cascade_cold(
    lqr_step_work_t *w,
    bool permitted,
    bool moving,
    int64_t out_trim_vel_q46[LQR_ENC_VIB_AXES]) {
    const stm32_deep_lqr_state_t *const st = &g_ctx.lqr_st;
    const bool trim_enabled_global = permitted && moving;
    const bool enc_fb_on = ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U);
    const bool shaper_on = shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining;
    const bool notch_active = ((g_ctx.vib_flags & VIB_FLAG_NOTCH) != 0U);
    const float rho_sync = shaper_on ? lqr_compute_shaper_sync_rho_cold(w) : 1.0f;
    float w_sh_arr[LQR_ENC_VIB_AXES];
    float trim_sh_pre_arr[LQR_ENC_VIB_AXES];

    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const uint16_t act_ticks = g_ctx.axis_active_ticks[i];
        const bool ax_active = trim_enabled_global && (act_ticks > 0U);
        const float trim_sh_pre = shaper_on ? g_ctx.shaper_trim_int_steps[i] : 0.0f;
        trim_sh_pre_arr[i] = trim_sh_pre;
        if (shaper_on) {
            w_sh_arr[i] = lqr_compute_shaper_axis_vel_cold(i, w, rho_sync, ax_active, trim_sh_pre, false, NULL);
        } else {
            w_sh_arr[i] = 0.0f;
            g_ctx.shaper_w_lpf[i] = 0.0f;
            g_ctx.shaper_trim_int_steps[i] = 0.0f;
            g_ctx.shaper_prev_rf_tgt[i] = 0.0f;
            g_ctx.shaper_drf_lpf[i] = 0.0f;
        }
        if (!ax_active || !w->axis_enc_alive[i] || !enc_fb_on) {
            w->w_trim_rad_s[i] = 0.0f;
            g_ctx.w_trim_int[i] = decay_to_zero_f32(g_ctx.w_trim_int[i], LQR_IDLE_INT_DECAY);
            continue;
        }
        const float ax_env = fminf((float)act_ticks * LQR_AXIS_ACTIVE_INV_RAMP_F, 1.0f);
        const float sh_lag_rad = shaper_on
            ? ((w->ref_frac[i] - trim_sh_pre) * g_dtcm_ctrl.rad_per_step[i]) : 0.0f;
        const float ep_phys = (w->q_ref[i] - st->q_hat[i]) - sh_lag_rad;
        const float ep_db_rad = g_dtcm_ctrl.ep_deadband_rad[i];
        const float ep_mag = fmaxf(fabsf(ep_phys) - ep_db_rad, 0.0f);
        const float ep_trim = (ep_phys < 0.0f) ? -ep_mag : ep_mag;
        const float db_env = clamp_f32(ep_mag * g_dtcm_ctrl.inv_ep_deadband[i], 0.0f, 1.0f);
        if (ep_trim != 0.0f) {
            g_ctx.w_trim_int[i] = clamp_f32(
                sanitize_f32(g_ctx.w_trim_int[i] + (ep_trim * LQR_TS_S)),
                -LQR_TRIM_INT_LIMIT, LQR_TRIM_INT_LIMIT);
        } else {
            g_ctx.w_trim_int[i] = decay_to_zero_f32(g_ctx.w_trim_int[i], LQR_TRIM_INT_DECAY);
        }
        const float max_trim = g_dtcm_ctrl.trim_w_max[i];
        float w_dob = 0.0f;
        const float d_hat_i = st->d_hat_nm[i];
        if ((db_env > 0.0f) && ((d_hat_i * ep_trim) > 0.0f) &&
            (!shaper_on || (fabsf(sh_lag_rad) < ep_db_rad))) {
            const float m_cap_i = fminf(w->m6[i][i], g_dtcm_ctrl.m_kp_cap[i]);
            const float dob_vel_comp = (w->m6[i][i] >= g_dtcm_ctrl.m_kp_cap[i])
                ? (d_hat_i * g_dtcm_ctrl.inv_dob_denom_cap[i])
                : (d_hat_i / fmaxf(m_cap_i * LQR_DOB_VEL_K, LQR_DOB_VEL_MIN_DENOM));
            const float w_dob_raw = (LQR_TRIM_DOB_GAIN * db_env) * dob_vel_comp;
            const float w_dob_cap = LQR_TRIM_DOB_W_FRAC * max_trim;
            w_dob = (w_dob_raw * w_dob_cap) / (w_dob_cap + fabsf(w_dob_raw));
        }
        const float ev_raw = st->ev_filt[i];
        const float ev_mag = fmaxf(fabsf(ev_raw) - g_dtcm_ctrl.ev_deadband_rad_s[i], 0.0f);
        const float ev_db = (ev_raw < 0.0f) ? -ev_mag : ev_mag;
        const float ev_env = clamp_f32(ev_mag * g_dtcm_ctrl.inv_ev_deadband[i], 0.0f, 1.0f);
        const float s_stop = clamp_f32((0.05f - fabsf(w->dq_ref[i])) * 25.0f, 0.0f, 1.0f);
        const float ev_gain_i = (LQR_TRIM_EV_GAIN + (LQR_TRIM_EV_STOP_BOOST * s_stop)) * ev_env;
        const float trim_kp_i = g_dtcm_ctrl.trim_kp_lo[i] +
                                (w->sig[i] * (g_dtcm_ctrl.trim_kp_hi[i] - g_dtcm_ctrl.trim_kp_lo[i]));
        const float w_lqr = ax_env * (
            (trim_kp_i * ep_trim) + (ev_gain_i * ev_db) +
            (LQR_TRIM_ZINT_GAIN * g_ctx.w_trim_int[i]) + w_dob);
        w->w_trim_rad_s[i] = clamp_f32(sanitize_f32(w_lqr), -max_trim, max_trim);
    }

    if (notch_active && trim_enabled_global) {
        if (g_ctx.axis_active_ticks[0] > 0U) {
            w->w_trim_rad_s[0] = sanitize_f32(biquad_step(&g_ctx.notch_k1, w->w_trim_rad_s[0]));
        } else { biquad_reset(&g_ctx.notch_k1); }
        if (g_ctx.axis_active_ticks[1] > 0U) {
            w->w_trim_rad_s[1] = sanitize_f32(biquad_step(&g_ctx.notch_k2_s1, w->w_trim_rad_s[1]));
        } else { biquad_reset(&g_ctx.notch_k2_s1); }
        if (g_ctx.axis_active_ticks[2] > 0U) {
            w->w_trim_rad_s[2] = sanitize_f32(biquad_step(&g_ctx.notch_k3_s3,
                                              biquad_step(&g_ctx.notch_k3_s2, biquad_step(&g_ctx.notch_k3_s1, w->w_trim_rad_s[2]))));
        } else {
            biquad_reset(&g_ctx.notch_k3_s1); biquad_reset(&g_ctx.notch_k3_s2); biquad_reset(&g_ctx.notch_k3_s3);
        }
    } else {
        notch_reset_all_states();
    }

    float max_sh_err = 0.0f;
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const uint16_t act_ticks = g_ctx.axis_active_ticks[i];
        const bool ax_active = trim_enabled_global && (act_ticks > 0U);
        const float dq_nom_i = g_ctx.dq_nom_filt[i];
        const float adq_n = fabsf(dq_nom_i);
        const bool sh_tail_i = shaper_on &&
            ((fabsf(w->ref_frac[i]) >= 0.5f) || (fabsf(trim_sh_pre_arr[i]) >= 0.5f));
        const uint8_t qt_i = g_ctx.axis_nom_quiet_ticks[i];
        const float s_q = (qt_i >= LQR_NOM_QUIET_TICKS)
            ? clamp_f32((float)(qt_i - LQR_NOM_QUIET_TICKS) * LQR_NOM_QUIET_RAMP_INV_F, 0.0f, 1.0f) : 0.0f;
        const float dq_lqr_dir = sh_tail_i ? (((qt_i >= 4U) ? 0.0f : dq_nom_i) + w_sh_arr[i]) : dq_nom_i;
        const float adq_lqr = fabsf(dq_lqr_dir);
        const float s_q_lqr = sh_tail_i ? 0.0f : s_q;
        float w_lqr_out = 0.0f;
        if (ax_active && w->axis_enc_alive[i] && enc_fb_on && isfinite(w->w_trim_rad_s[i])) {
            const float ax_env = fminf((float)act_ticks * LQR_AXIS_ACTIVE_INV_RAMP_F, 1.0f);
            const float w_prev = g_ctx.w_trim_lpf[i];
            const float max_trim = g_dtcm_ctrl.trim_w_max[i];
            float w_tgt = clamp_f32(w->w_trim_rad_s[i], -max_trim, max_trim);
            const float opp_stop = max_trim * (0.5f * ax_env);
            const float opp_lim = ((LQR_TRIM_DIR_CLAMP_FRAC * adq_lqr) * (1.0f - s_q_lqr)) + (opp_stop * s_q_lqr);
            const bool has_dir = (adq_lqr > LQR_ZERO_SNAP_EPS);
            const float dir_sgn = has_dir ? dq_lqr_dir : (sh_tail_i ? -trim_sh_pre_arr[i] : 0.0f);
            if (has_dir || sh_tail_i) {
                if ((dir_sgn > 0.0f) && (w_tgt < -opp_lim))     { w_tgt = -opp_lim; }
                else if ((dir_sgn < 0.0f) && (w_tgt > opp_lim)) { w_tgt = opp_lim; }
            }
            const float dw_max_i = g_dtcm_ctrl.trim_dw_max[i];
            const float dw = clamp_f32(LQR_TRIM_LPF_ALPHA * (w_tgt - w_prev), -dw_max_i, dw_max_i);
            w_lqr_out = clamp_f32(sanitize_f32(w_prev + dw), -max_trim, max_trim);
            if (sh_tail_i || (has_dir && (s_q_lqr <= 0.0f))) {
                if ((dir_sgn > 0.0f) && (w_lqr_out < -opp_lim))     { w_lqr_out = -opp_lim; }
                else if ((dir_sgn < 0.0f) && (w_lqr_out > opp_lim)) { w_lqr_out = opp_lim; }
            }
            g_ctx.w_trim_lpf[i] = w_lqr_out;
        } else if (trim_enabled_global && w->axis_enc_alive[i] && enc_fb_on) {
            const float w_prev = g_ctx.w_trim_lpf[i];
            const float dw_max_i = g_dtcm_ctrl.trim_dw_max[i];
            if (fabsf(w_prev) <= dw_max_i) { g_ctx.w_trim_lpf[i] = 0.0f; }
            else { g_ctx.w_trim_lpf[i] = w_prev - ((w_prev > 0.0f) ? dw_max_i : -dw_max_i); }
        } else {
            g_ctx.w_trim_lpf[i] = 0.0f;
        }

        float w_total = ax_active ? sanitize_f32(w_lqr_out + w_sh_arr[i]) : 0.0f;
        if (ax_active && shaper_on) {
            const float max_sh = g_dtcm_ctrl.shaper_w_max[i];
            w_total = clamp_f32(w_total, -max_sh, max_sh);
            if (adq_n > LQR_ZERO_SNAP_EPS) {
                const float joint_opp = ((LQR_SHAPER_JOINT_DIR_FRAC * adq_n) * (1.0f - s_q)) + (max_sh * s_q);
                if ((dq_nom_i > 0.0f) && (w_total < -joint_opp))     { w_total = -joint_opp; }
                else if ((dq_nom_i < 0.0f) && (w_total > joint_opp)) { w_total = joint_opp; }
            }
            const float w_sh_applied = w_total - w_lqr_out;
            const float next_sh = sanitize_f32(
                trim_sh_pre_arr[i] + ((w_sh_applied * g_dtcm_ctrl.steps_per_rad[i]) * LQR_TS_S));
            g_ctx.shaper_trim_int_steps[i] = next_sh;
            const float rf_raw_i = w->ref_frac[i];
            const float rf_tgt_i = rho_sync * rf_raw_i;
            const bool rec_i = ((rf_raw_i * w->d_ref_frac[i]) < 0.0f) ||
                               ((g_ctx.axis_nom_quiet_ticks[i] > 0U) && (fabsf(rf_raw_i) < 1.0f));
            const bool sat_rec_i = (rho_sync < 0.999f) && rec_i && ((next_sh * rf_raw_i) >= 0.0f) &&
                                   (fabsf(next_sh) < fabsf(rf_raw_i)) && (fabsf(rf_raw_i) > 1.0e-3f);
            max_sh_err = fmaxf(max_sh_err, sat_rec_i ? fabsf(next_sh) : fabsf(rf_tgt_i - next_sh));
        }
        g_ctx.diag_w_trim_deg_s[i] = w_total * LQR_RAD_TO_DEG_F;
        if (out_trim_vel_q46 != NULL) {
            out_trim_vel_q46[i] = ax_active
                ? ((int64_t)(int32_t)(w_total * g_dtcm_ctrl.trim_q46_scale[i]) * (1LL << LQR_Q46_SHIFT_BITS))
                : 0LL;
        }
    }
    if (shaper_on) {
        if (trim_enabled_global && (max_sh_err >= 0.5f)) {
            g_ctx.shaper_tail_active = true;
        }
        if (!shaper_is_enabled_now() && (g_ctx.shaper.xfade_rem == 0U) &&
            g_ctx.shaper_draining && (max_sh_err < 0.5f)) {
            g_ctx.shaper_draining = false;
            g_ctx.shaper_tail_active = false;
            for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
                g_ctx.shaper_w_lpf[i] = 0.0f;
                g_ctx.shaper_trim_int_steps[i] = 0.0f;
                g_ctx.shaper_prev_rf_tgt[i] = 0.0f;
            }
        }
    }
    g_ctx.trim_consumed_ext_valid = false;
}

static LQR_NOINLINE void lqr_prime_ref_cold(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                            const int32_t rel_steps[LQR_ENC_VIB_AXES], bool moving) {
    shaper_prefill_ring(rel_steps);
    const bool zero_tick = (g_ctx.lqr_st.tick_count == 0U);
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const float qr0 = prime_ref_axis_cold(ax, rel_steps[ax], true, nom_steps[ax]);
        if (zero_tick) {
            g_ctx.lqr_st.q_hat[ax] = qr0; g_ctx.lqr_st.dq_hat[ax] = 0.0f;
            g_ctx.ekf_q_hat[ax] = qr0;    g_ctx.ekf_dq_hat[ax] = 0.0f; g_ctx.ekf_d_acc[ax] = 0.0f;
        }
    }
    if (zero_tick) { seed_gravity_comp_cold(g_ctx.lqr_st.q_hat, true, !moving, false); }
    g_ctx.ref_primed = true;
}

/* F31A-06/08: Outlined cold ITCM-Os helpers (0 Flash veneers) keeping hot ref/enc phases compact */
static LQR_ITCM_OS LQR_NOINLINE bool lqr_eval_enc_err_scaled_itcm_os(
    uint32_t ax,
    int64_t rb64,
    int64_t eff_enc,
    float ref_frac,
    bool check_fe,
    bool *fault_now,
    float *out_enc_err_rad) {
    int64_t lhs = 0LL, rhs = 0LL, d_common = 0LL;
    if (i64_mul_u16_safe(rb64, g_dtcm_ctrl.enc_cpr[ax], &lhs) &&
        i64_mul_u16_safe(eff_enc, g_dtcm_ctrl.motor_ppr[ax], &rhs) &&
        i64_sub_safe(lhs, rhs, &d_common)) {
        if (check_fe) {
            const int64_t max_fe_c = g_dtcm_ctrl.enc_max_follow_err_common[ax];
            if ((d_common > max_fe_c) || (d_common < -max_fe_c)) {
                *fault_now = true;
            }
        }
        *out_enc_err_rad = (i64_to_f32(d_common) * g_dtcm_ctrl.rad_per_common[ax]) +
            (ref_frac * g_dtcm_ctrl.rad_per_step[ax]);
        return true;
    }
    return false;
}

static LQR_ITCM_OS LQR_NOINLINE void lqr_handle_enc_fault_itcm_os(uint32_t ax, uint8_t ax_bit) {
    g_ctx.enc_fault_mask |= ax_bit;
    g_ctx.enc_alive_mask &= (uint8_t)(~ax_bit);
    g_ctx.lqr_st.d_hat_nm[ax] = decay_to_zero_slow_f32(g_ctx.lqr_st.d_hat_nm[ax], LQR_ENC_FAULT_DECAY);
    g_ctx.lqr_st.d_hat_sag_nm[ax] = decay_to_zero_slow_f32(g_ctx.lqr_st.d_hat_sag_nm[ax], LQR_ENC_FAULT_DECAY);
    g_ctx.lqr_st.z_int[ax] = decay_to_zero_slow_f32(g_ctx.lqr_st.z_int[ax], LQR_IDLE_INT_DECAY);
    g_ctx.ekf_q_hat[ax] = g_ctx.lqr_st.q_hat[ax];
    g_ctx.ekf_dq_hat[ax] = 0.0f;
    g_ctx.ekf_d_acc[ax] = decay_to_zero_slow_f32(g_ctx.ekf_d_acc[ax], LQR_ENC_FAULT_DECAY);
}

static LQR_ITCM_OS LQR_NOINLINE bool lqr_enc_handle_jump_itcm_os(
    uint32_t ax, int64_t raw_enc, uint32_t eff_dt, bool *glitch_held) {
    const uint8_t cur_sc = g_ctx.enc_glitch_score[ax];
    const uint8_t sc = (uint8_t)((cur_sc <= 253U) ? (cur_sc + 2U) : 255U);
    g_ctx.enc_glitch_score[ax] = sc;
    if ((g_ctx.enc_glitch_hold[ax] != 0U) || (sc >= 6U)) {
        g_ctx.enc_glitch_hold[ax] = 0U;
        g_ctx.prev_enc_rel64[ax] = raw_enc;
        return true;
    }
    g_ctx.enc_glitch_hold[ax] = (uint8_t)((eff_dt > LQR_ENC_DT_TICKS_MAX) ? LQR_ENC_DT_TICKS_MAX : eff_dt);
    *glitch_held = true;
    return false;
}

static LQR_ITCM_OS LQR_NOINLINE bool lqr_enc_check_stall_itcm_os(
    uint32_t ax, int32_t nom_delta, float ref_frac, int64_t enc_delta) {
    const int32_t sunm32 = clamp_i64_to_i32(
        (int64_t)g_ctx.signed_unmoved_nom_steps[ax] + (int64_t)nom_delta);
    g_ctx.signed_unmoved_nom_steps[ax] = sunm32;
    if (g_ctx.bench_active) { return false; }
    /* v525: Subtract intentional PA7 Input Shaper holdback (ref_frac opposing nom) so 2-Mode ZVD never false-trips */
    int32_t eff_sunm = sunm32;
    if (shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining) {
        const float sh_cap = g_dtcm_ctrl.shaper_off_cap_steps[ax];
        const int32_t sh_off = (int32_t)clamp_f32(sanitize_f32(ref_frac), -sh_cap, sh_cap);
        if ((sunm32 > 0) && (sh_off < 0)) {
            eff_sunm = ((sunm32 + sh_off) > 0) ? (sunm32 + sh_off) : 0;
        } else if ((sunm32 < 0) && (sh_off > 0)) {
            eff_sunm = ((sunm32 + sh_off) < 0) ? (sunm32 + sh_off) : 0;
        }
    }
    const int32_t unm_lim = g_dtcm_ctrl.enc_unmoved_limit_steps[ax];
    if ((eff_sunm >= unm_lim) || (eff_sunm <= -unm_lim)) { return true; }
    const int32_t frz_min = g_dtcm_ctrl.enc_freeze_min_steps[ax];
    if ((enc_delta != 0LL) || ((eff_sunm < frz_min) && (eff_sunm > -frz_min))) {
        g_ctx.enc_freeze_ticks[ax] = 0U;
    } else if (nom_delta != 0) {
        if (g_ctx.enc_freeze_ticks[ax] < UINT16_MAX) { g_ctx.enc_freeze_ticks[ax]++; }
        if (g_ctx.enc_freeze_ticks[ax] >= g_dtcm_ctrl.enc_freeze_ticks_lim[ax]) { return true; }
    }
    return false;
}

/* F41A-06 + F41B-04: Phase 1 — Reference shaper (constant-ring bypass, C0 xfade_bias) & kinematics */
static LQR_ITCM_OS LQR_NOINLINE void lqr_step_ref_itcm(
    const int32_t nom_steps[LQR_ENC_VIB_AXES], bool moving, lqr_step_work_t *w) {
    int32_t rel_steps[LQR_ENC_VIB_AXES];
    bool ref_changed = false;
    LQR_NO_UNROLL
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t rel = clamp_i64_to_i32((int64_t)nom_steps[ax] - (int64_t)g_ctx.dh_origin_steps[ax]);
        rel_steps[ax] = rel;
        if (rel != g_ctx.prev_ref_base[ax]) { ref_changed = true; }
    }

    const bool shaper_active = shaper_is_enabled_now();
    const bool xfade_active  = (g_ctx.shaper.xfade_rem > 0U);
    const float xfade_alpha  = xfade_active
        ? ((float)((LQR_SHAPER_XFADE_TICKS + 1U) - (uint32_t)g_ctx.shaper.xfade_rem) * LQR_SHAPER_XFADE_INV_F)
        : 1.0f;

    if (!g_ctx.ref_primed) {
        lqr_prime_ref_cold(nom_steps, rel_steps, moving);
    } else {
        shaper_push_sample(rel_steps);
        if (ref_changed) { g_ctx.shaper.const_ticks = 0U; }
        else if (g_ctx.shaper.const_ticks < (uint16_t)LQR_SHAPER_RING_LEN) { g_ctx.shaper.const_ticks++; }
    }

    const bool shaper_or_xfade = shaper_active || xfade_active;
    const uint32_t ring_head = g_ctx.shaper.head;
    if (xfade_active) {
        /* C30A lock: NEVER bypass constant-ring when xfade_active; apply C0 xfade_bias decay (F41B-04) */
        float f_prev[LQR_ENC_VIB_AXES], f_cur[LQR_ENC_VIB_AXES];
        shaper_eval_taps_delta_6ax(&g_ctx.shaper.prev, ring_head, rel_steps, f_prev);
        if (shaper_active) { shaper_eval_taps_delta_6ax(&g_ctx.shaper.active, ring_head, rel_steps, f_cur); }
        else { for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { f_cur[ax] = 0.0f; } }
        const float one_m_alpha = 1.0f - xfade_alpha;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            w->ref_frac[ax] = f_prev[ax] + (xfade_alpha * (f_cur[ax] - f_prev[ax])) +
                              (one_m_alpha * g_ctx.shaper.xfade_bias[ax]);
        }
    } else if (shaper_active && (g_ctx.shaper.const_ticks <= g_ctx.shaper.active.max_delay)) {
        shaper_eval_taps_delta_6ax(&g_ctx.shaper.active, ring_head, rel_steps, w->ref_frac);
    } else {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { w->ref_frac[ax] = 0.0f; }
    }

    float max_abs_rf = 0.0f;
    LQR_NO_UNROLL
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t ref_base = rel_steps[ax];
        const float ref_frac = w->ref_frac[ax];
        max_abs_rf = fmaxf(max_abs_rf, fabsf(ref_frac));

        const int64_t d_base = (int64_t)ref_base - (int64_t)g_ctx.prev_ref_base[ax];
        const float d_rf = ref_frac - g_ctx.prev_ref_frac[ax];
        w->d_ref_frac[ax] = d_rf;
        const float d_ref_steps = i64_to_f32(d_base) + d_rf;

        w->nom_step_delta[ax] = clamp_i64_to_i32((int64_t)nom_steps[ax] - (int64_t)g_ctx.prev_nom_steps[ax]);
        g_ctx.prev_nom_steps[ax] = nom_steps[ax];
        g_ctx.prev_ref_base[ax] = ref_base;
        g_ctx.prev_ref_frac[ax] = ref_frac;

        bool is_mt = false;
        const int32_t wrapped_base = wrap_steps_turn(ref_base, ax, &is_mt);
        float q_ax = steps_split_to_dh_rad(wrapped_base, ref_frac, ax);
        if (!is_mt) { q_ax = clamp_f32(q_ax, g_dtcm_ctrl.q_min_dh_rad[ax], g_dtcm_ctrl.q_max_dh_rad[ax]); }
        w->q_ref[ax] = q_ax;

        const int64_t wrap_steps = ((int64_t)wrapped_base - (int64_t)g_ctx.prev_wrapped_base[ax]) - d_base;
        if (wrap_steps != 0LL) {
            const float q_shift = (q_ax - g_ctx.prev_q_ref[ax]) - (d_ref_steps * g_dtcm_ctrl.rad_per_step[ax]);
            if (isfinite(q_shift)) { g_ctx.lqr_st.q_hat[ax] += q_shift; g_ctx.ekf_q_hat[ax] += q_shift; }
        }
        g_ctx.prev_wrapped_base[ax] = wrapped_base;
        g_ctx.prev_q_ref[ax] = q_ax;

        const float dq_raw = (shaper_or_xfade || g_ctx.shaper_draining)
            ? (((i64_to_f32(d_base) * g_dtcm_ctrl.rad_per_step[ax]) * LQR_INV_TS_F) + g_ctx.shaper_w_lpf[ax])
            : ((d_ref_steps * g_dtcm_ctrl.rad_per_step[ax]) * LQR_INV_TS_F);
        const float prev_dq = g_ctx.dq_ref_filt[ax];
        const float dq_next = clamp_f32(sanitize_f32(prev_dq + (LQR_REF_DQ_LPF_ALPHA * (dq_raw - prev_dq))),
                                        -g_dtcm_ctrl.omega_max[ax], g_dtcm_ctrl.omega_max[ax]);
        g_ctx.dq_ref_filt[ax] = dq_next;
        w->dq_ref[ax] = dq_next;

        const float ddq_raw = (dq_next - prev_dq) * LQR_INV_TS_F;
        const float ddq_next = clamp_f32(
            sanitize_f32(g_ctx.ddq_ref_filt[ax] + (LQR_REF_DDQ_LPF_ALPHA * (ddq_raw - g_ctx.ddq_ref_filt[ax]))),
            -g_dtcm_ctrl.alpha_max[ax], g_dtcm_ctrl.alpha_max[ax]);
        g_ctx.ddq_ref_filt[ax] = ddq_next;
        w->ddq_ref[ax] = ddq_next;
    }

    g_ctx.max_abs_ref_frac = max_abs_rf;
    g_ctx.shaper_tail_active = shaper_or_xfade && (max_abs_rf >= 0.5f);

    if (xfade_active) {
        g_ctx.shaper.xfade_rem--;
        if (g_ctx.shaper.xfade_rem == 0U) {
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.shaper.xfade_bias[ax] = 0.0f; }
        }
    }
}

/* F41A-06 + v525: Phase 2a — Encoder jump/glitch filter, shaper-aware stall guard & non-strict auto-recover (3 reg args) */
static LQR_ITCM_OS LQR_NOINLINE uint32_t lqr_step_enc_health_itcm(
    const int64_t enc_rel64[LQR_ENC_VIB_AXES],
    uint32_t enc_move_flags,
    const lqr_step_work_t *w) {
    const uint32_t dt_ticks = ((g_ctx.step_dt_ticks >= 1U) && (g_ctx.step_dt_ticks <= LQR_ENC_DT_TICKS_MAX))
        ? (uint32_t)g_ctx.step_dt_ticks : 1U;
    g_ctx.step_dt_ticks = 1U;
    const uint8_t catchup_hold_mask = g_ctx.catchup_hold_mask;
    g_ctx.catchup_hold_mask = 0U;
    const bool enc_ovf = ((enc_move_flags & 1U) != 0U);
    if (enc_ovf) { g_ctx.enc_fault_mask |= LQR_ALL_AXES_MASK; }

    const bool moving = ((enc_move_flags & 2U) != 0U);
    const bool strict_enc = ((g_ctx.vib_flags & VIB_FLAG_ENC_STRICT) != 0U);
    const bool prev_valid = g_ctx.enc_prev_valid;
    uint8_t fault_mask = g_ctx.enc_fault_mask;
    uint8_t glitch_mask = 0U;
    uint8_t recover_mask = 0U;

    /* Invariant across all 6 branches: eff_enc == g_ctx.prev_enc_rel64[ax] */
    LQR_NO_UNROLL
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint8_t ax_bit = (uint8_t)(1U << ax);
        bool fault_now = ((fault_mask & ax_bit) != 0U);
        bool fresh_fault = enc_ovf;
        const int64_t raw_enc = enc_rel64[ax];
        int64_t eff_enc = raw_enc;
        int64_t enc_delta = 0LL;
        bool glitch_held = false;

        if (prev_valid) {
            const int64_t prev_enc = g_ctx.prev_enc_rel64[ax];
            if ((catchup_hold_mask & ax_bit) != 0U) {
                if (g_ctx.catchup_held_ticks[ax] < LQR_ENC_DT_TICKS_MAX) { g_ctx.catchup_held_ticks[ax]++; }
                glitch_held = true;
                eff_enc = prev_enc;
            } else {
                const uint32_t cu_h = (uint32_t)g_ctx.catchup_held_ticks[ax];
                g_ctx.catchup_held_ticks[ax] = 0U;
                int64_t raw_delta = 0LL;
                if (!i64_sub_safe(raw_enc, prev_enc, &raw_delta)) {
                    fresh_fault = true; g_ctx.enc_glitch_hold[ax] = 0U; g_ctx.enc_glitch_score[ax] = 0U;
                    g_ctx.prev_enc_rel64[ax] = raw_enc;
                } else {
                    const uint32_t eff_dt = dt_ticks + cu_h;
                    const int64_t max_jump = (int64_t)((uint64_t)g_dtcm_ctrl.enc_max_jump[ax] *
                        (uint64_t)(eff_dt + (uint32_t)g_ctx.enc_glitch_hold[ax]));
                    if ((raw_delta > max_jump) || (raw_delta < -max_jump)) {
                        bool g_tmp = false;
                        if (lqr_enc_handle_jump_itcm_os(ax, raw_enc, eff_dt, &g_tmp)) { fresh_fault = true; }
                        glitch_held = g_tmp;
                        eff_enc = g_ctx.prev_enc_rel64[ax];
                    } else {
                        g_ctx.enc_glitch_hold[ax] = 0U;
                        if (g_ctx.enc_glitch_score[ax] > 0U) { g_ctx.enc_glitch_score[ax]--; }
                        enc_delta = raw_delta; g_ctx.prev_enc_rel64[ax] = raw_enc;
                    }
                }
            }
        } else {
            g_ctx.enc_glitch_hold[ax] = 0U; g_ctx.enc_glitch_score[ax] = 0U;
            g_ctx.catchup_held_ticks[ax] = 0U; g_ctx.signed_unmoved_nom_steps[ax] = 0;
            g_ctx.prev_enc_rel64[ax] = raw_enc; g_ctx.enc_anchor[ax] = raw_enc;
        }

        if ((!fault_now || (!strict_enc && !fresh_fault)) && !glitch_held && prev_valid && (enc_delta != 0LL)) {
            const uint32_t abs_ed32 = (enc_delta < 0LL) ? (uint32_t)(-enc_delta) : (uint32_t)enc_delta;
            const uint32_t cur_tot = g_ctx.enc_total_abs_delta[ax];
            g_ctx.enc_total_abs_delta[ax] = (abs_ed32 > (UINT32_MAX - cur_tot)) ? UINT32_MAX : (cur_tot + abs_ed32);
            if (!fault_now && (g_ctx.enc_total_abs_delta[ax] >= LQR_ENC_ALIVE_MIN_COUNTS)) {
                g_ctx.enc_alive_mask |= ax_bit; g_ctx.enc_ever_alive_mask |= ax_bit;
            }
        }

        int64_t ad = 0LL;
        const bool anchor_moved = !i64_sub_safe(eff_enc, g_ctx.enc_anchor[ax], &ad) ||
            (ad >= LQR_ENC_ANCHOR_MOVE_COUNTS) || (ad <= -LQR_ENC_ANCHOR_MOVE_COUNTS);
        if (!moving || anchor_moved) {
            g_ctx.enc_freeze_ticks[ax] = 0U;
            if (anchor_moved || (!strict_enc && ((g_ctx.enc_ever_alive_mask & ax_bit) == 0U))) {
                g_ctx.enc_anchor[ax] = eff_enc; g_ctx.signed_unmoved_nom_steps[ax] = 0;
            }
        } else if (!glitch_held) {
            if (lqr_enc_check_stall_itcm_os(ax, w->nom_step_delta[ax], w->ref_frac[ax], enc_delta)) {
                fresh_fault = true;
            }
        }

        if (fresh_fault) {
            fault_now = true;
        } else if (fault_now && !strict_enc && !glitch_held && prev_valid && (enc_delta != 0LL) &&
                   ((g_ctx.enc_total_abs_delta[ax] >= LQR_ENC_ALIVE_MIN_COUNTS) ||
                    ((g_ctx.enc_ever_alive_mask & ax_bit) != 0U))) {
            recover_mask |= ax_bit;
        }

        if (fault_now) { fault_mask |= ax_bit; }
        if (glitch_held) { glitch_mask |= ax_bit; }
    }
    g_ctx.enc_prev_valid = true;
    return ((uint32_t)recover_mask << 16U) | ((uint32_t)glitch_mask << 8U) | (uint32_t)fault_mask;
}

/* F41A-06 + v525: Phase 2b — Following-error check, non-strict auto-recover, q_meas & fault latch (4 reg args) */
static LQR_ITCM_OS LQR_NOINLINE void lqr_step_enc_fe_itcm(
    const int32_t nom_steps[LQR_ENC_VIB_AXES],
    uint32_t enc_move_flags,
    uint32_t masks,
    lqr_step_work_t *w) {
    const uint8_t fault_mask   = (uint8_t)(masks & LQR_ALL_AXES_MASK);
    const uint8_t glitch_mask  = (uint8_t)((masks >> 8U) & LQR_ALL_AXES_MASK);
    const uint8_t recover_mask = (uint8_t)((masks >> 16U) & LQR_ALL_AXES_MASK);
    const bool enc_fb_cfg = ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) && (g_ctx.mode >= LQR_MODE_LQR_ENC);
    const bool fe_global  = ((enc_move_flags & 2U) != 0U) && !g_ctx.bench_active;
    LQR_NO_UNROLL
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint8_t ax_bit = (uint8_t)(1U << ax);
        bool fault_now = ((fault_mask & ax_bit) != 0U);
        const bool recover_cand = ((recover_mask & ax_bit) != 0U);
        const bool check_fe = fe_global && ((glitch_mask & ax_bit) == 0U);
        const int64_t rb64 = (int64_t)nom_steps[ax] - (int64_t)g_ctx.enc_origin_steps[ax];
        const int64_t eff_enc = g_ctx.prev_enc_rel64[ax];
        float enc_err_rad = 0.0f;
        bool err_ok = false;
        bool fe_ok = true;

        if (g_dtcm_ctrl.ppr_eq_enc[ax] != 0U) {
            int64_t err_base = 0LL;
            if (i64_sub_safe(rb64, eff_enc, &err_base)) {
                const int64_t max_fe = (int64_t)g_dtcm_ctrl.enc_max_follow_err_steps[ax];
                if ((err_base > max_fe) || (err_base < -max_fe)) {
                    fe_ok = false;
                    if (check_fe) { fault_now = true; }
                }
                enc_err_rad = (i64_to_f32(err_base) + w->ref_frac[ax]) * g_dtcm_ctrl.rad_per_step[ax];
                err_ok = true;
            }
        } else {
            bool f_tmp = false;
            float e_rad_tmp = 0.0f;
            err_ok = lqr_eval_enc_err_scaled_itcm_os(ax, rb64, eff_enc, w->ref_frac[ax], true, &f_tmp, &e_rad_tmp);
            if (f_tmp) {
                fe_ok = false;
                if (check_fe) { fault_now = true; }
            }
            enc_err_rad = e_rad_tmp;
        }

        float q_meas_enc_ax = w->q_ref[ax] - enc_err_rad;
        if (!err_ok || !isfinite(q_meas_enc_ax) || !isfinite(enc_err_rad)) {
            q_meas_enc_ax = w->q_ref[ax]; enc_err_rad = 0.0f; fault_now = true; fe_ok = false;
        }
        if (fault_now && recover_cand && fe_ok) {
            /* v525: Auto-recover temporary axis fault when Khóa Enc=OFF, encoder ticks alive & |err|<=max_fe */
            fault_now = false;
            g_ctx.enc_fault_mask &= (uint8_t)(~ax_bit);
            g_ctx.enc_alive_mask |= ax_bit;
            g_ctx.enc_ever_alive_mask |= ax_bit;
            g_ctx.enc_freeze_ticks[ax] = 0U;
            g_ctx.signed_unmoved_nom_steps[ax] = 0;
            g_ctx.enc_anchor[ax] = eff_enc;
            g_ctx.lqr_st.q_hat[ax] = q_meas_enc_ax;
            g_ctx.ekf_q_hat[ax] = q_meas_enc_ax;
        }
        if (fault_now) { lqr_handle_enc_fault_itcm_os(ax, ax_bit); }
        const bool alive = (!fault_now) && ((g_ctx.enc_alive_mask & ax_bit) != 0U);
        w->axis_enc_alive[ax] = alive;
        w->q_meas[ax] = (alive && enc_fb_cfg) ? q_meas_enc_ax : w->q_ref[ax];
        if (alive || (fault_now && err_ok && ((g_ctx.enc_ever_alive_mask & ax_bit) != 0U))) {
            g_ctx.diag_enc_err_deg[ax] = sanitize_f32(enc_err_rad * LQR_RAD_TO_DEG_F);
        } else if (!fault_now) {
            g_ctx.diag_enc_err_deg[ax] = 0.0f;
        }
    }
}

static LQR_HOT_ITCM_O2 LQR_NOINLINE void lqr_step_dyn_model_itcm(
    lqr_step_work_t *w,
    bool enc_rel64_valid,
    bool en_ekf_vel,
    bool ekf_rising) {
    stm32_deep_lqr_state_t *const st = &g_ctx.lqr_st;
    float c2, s2, c3, s3, c4, s4, c5, s5;

    {
        float x30[30];
        const bool enc_fb_en = enc_rel64_valid && ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) &&
                               (g_ctx.mode >= LQR_MODE_LQR_ENC);
        LQR_NO_UNROLL
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            float s_sched = fabsf(w->dq_ref[i]) * g_dtcm_ctrl.inv_omega_sched[i];
            if (s_sched > 1.0f) { s_sched = 1.0f; }
            w->sig[i] = s_sched;

            const float al = g_dtcm_ctrl.obs_al_lo[i] + (s_sched * g_dtcm_ctrl.obs_al_d[i]);
            const float be = g_dtcm_ctrl.obs_be_lo[i] + (s_sched * g_dtcm_ctrl.obs_be_d[i]);
            const float q_pred = st->q_hat[i] + (st->dq_hat[i] * LQR_TS_S) +
                (0.5f * w->ddq_ref[i] * (LQR_TS_S * LQR_TS_S));
            const float dq_pred = st->dq_hat[i] + (w->ddq_ref[i] * LQR_TS_S);
            const float innov = w->q_meas[i] - q_pred;
            st->q_hat[i] = q_pred + (al * innov);
            st->dq_hat[i] = dq_pred + ((be * LQR_INV_TS_F) * innov);
            if (!isfinite(st->q_hat[i]) || !isfinite(st->dq_hat[i])) {
                st->q_hat[i] = w->q_ref[i]; st->dq_hat[i] = 0.0f;
            }

            const bool ekf_active_i = en_ekf_vel && w->axis_enc_alive[i] && enc_fb_en;
            if (ekf_active_i) {
                if (ekf_rising) {
                    g_ctx.ekf_d_acc[i] = clamp_f32(sanitize_f32(st->acc_filt[i] - w->ddq_ref[i]),
                                                   -g_dtcm_ctrl.alpha_max[i], g_dtcm_ctrl.alpha_max[i]);
                    g_ctx.ekf_q_hat[i] = st->q_hat[i]; g_ctx.ekf_dq_hat[i] = st->dq_hat[i];
                }
                const float d_acc = g_ctx.ekf_d_acc[i], a_tot = w->ddq_ref[i] + d_acc;
                const float qe_pred  = g_ctx.ekf_q_hat[i] + (g_ctx.ekf_dq_hat[i] * LQR_TS_S) +
                    (0.5f * a_tot * (LQR_TS_S * LQR_TS_S));
                const float dqe_pred = g_ctx.ekf_dq_hat[i] + (a_tot * LQR_TS_S);
                const float inn_e = w->q_meas[i] - qe_pred;
                g_ctx.ekf_q_hat[i]  = qe_pred  + (g_dtcm_ctrl.ekf_alpha[i] * inn_e);
                g_ctx.ekf_dq_hat[i] = dqe_pred + (g_dtcm_ctrl.ekf_beta_inv_ts[i] * inn_e);
                g_ctx.ekf_d_acc[i]  = clamp_f32(
                    sanitize_f32((LQR_V505_EKF_LAMBDA_D * d_acc) + (g_dtcm_ctrl.ekf_gamma_inv_ts2[i] * inn_e)),
                    -g_dtcm_ctrl.alpha_max[i], g_dtcm_ctrl.alpha_max[i]);
                if (!isfinite(g_ctx.ekf_q_hat[i]) || !isfinite(g_ctx.ekf_dq_hat[i])) {
                    g_ctx.ekf_q_hat[i] = st->q_hat[i]; g_ctx.ekf_dq_hat[i] = st->dq_hat[i]; g_ctx.ekf_d_acc[i] = 0.0f;
                }
            } else {
                g_ctx.ekf_q_hat[i]  = st->q_hat[i];
                g_ctx.ekf_dq_hat[i] = en_ekf_vel ? st->dq_hat[i] : 0.0f;
                g_ctx.ekf_d_acc[i]  = decay_to_zero_f32(g_ctx.ekf_d_acc[i], LQR_ENC_FAULT_DECAY);
            }
            w->dq_damp_fb[i] = ekf_active_i
                ? (((1.0f - LQR_V507_EKF_EV_BLEND) * st->dq_hat[i]) + (LQR_V507_EKF_EV_BLEND * g_ctx.ekf_dq_hat[i]))
                : st->dq_hat[i];

            const float wn_i = w->dq_ref[i] * g_dtcm_ctrl.inv_omega_max[i];
            float s_qi, c_qi;
            fast_sincos_f32(st->q_hat[i], &s_qi, &c_qi);
            x30[i] = c_qi; x30[6U + i] = s_qi; x30[12U + i] = wn_i;
            x30[18U + i] = w->ddq_ref[i] * g_dtcm_ctrl.inv_alpha_max[i];
            x30[24U + i] = wn_i * fabsf(wn_i);
        }

        if ((g_ctx.lqr_flags & LQR_FLAG_MLP) != 0U) { lqr_mlp_infer_itcm(x30, w->tau_nn); }
        else { for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) { w->tau_nn[i] = 0.0f; } }

        c2 = x30[1]; s2 = x30[7]; c3 = x30[2]; s3 = x30[8];
        c4 = x30[3]; s4 = x30[9]; c5 = x30[4]; s5 = x30[10];
    }

    const float c23  = (c2 * c3) - (s2 * s3);
    const float s23  = (s2 * c3) + (c2 * s3);
    const float c235 = (c23 * c5) - (s23 * s5);
    const float s235 = (s23 * c5) + (c23 * s5);
    {
        const float p24[24] = {
            1.0f, c2, s2, c3, s3, c23, s23,
            (2.0f * c2 * c2) - 1.0f, 2.0f * s2 * c2,
            (2.0f * c23 * c23) - 1.0f, 2.0f * s23 * c23,
            (c2 * c23) - (s2 * s23), (s2 * c23) + (c2 * s23),
            (c3 * c23) - (s3 * s23), (s3 * c23) + (c3 * s23),
            c4, s4, (2.0f * c4 * c4) - 1.0f, c5, s5, c235, s235, c3 * c5, c4 * s5
        };

        /* F41A-04: 4-row M6 blocking (192->96 p24 loads, LQR_NO_UNROLL keeps ITCM compact) */
        LQR_NO_UNROLL
        for (uint32_t u = 0U; u < 16U; u += 4U) {
            const float *const mw0 = g_dtcm_ctrl.m21_t[u],      *const mw1 = g_dtcm_ctrl.m21_t[u + 1U];
            const float *const mw2 = g_dtcm_ctrl.m21_t[u + 2U], *const mw3 = g_dtcm_ctrl.m21_t[u + 3U];
            float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
            LQR_NO_UNROLL
            for (uint32_t b = 0U; b < 24U; b += 2U) {
                const float p0 = p24[b], p1 = p24[b + 1U];
                a0 += p0 * mw0[b]; a1 += p0 * mw1[b]; a2 += p0 * mw2[b]; a3 += p0 * mw3[b];
                a0 += p1 * mw0[b + 1U]; a1 += p1 * mw1[b + 1U]; a2 += p1 * mw2[b + 1U]; a3 += p1 * mw3[b + 1U];
            }
            const float vs[4] = { a0, a1, a2, a3 };
            LQR_NO_UNROLL
            for (uint32_t k = 0U; k < 4U; ++k) {
                const uint8_t rk = g_dtcm_ctrl.triu_r[u + k], ck = g_dtcm_ctrl.triu_c[u + k];
                w->m6[rk][ck] = vs[k]; w->m6[ck][rk] = vs[k];
            }
        }
        const float *const sp = g_dtcm_ctrl.m21_sp;
        const float m34 = (p24[18] * sp[0]) + (p24[19] * sp[1]);
        const float m35 = ((p24[1] * sp[2]) + (p24[5] * sp[3])) + ((p24[2] * sp[4]) + (p24[18] * sp[5]));
        const float m45 = (p24[6] * sp[7]) + (p24[14] * sp[8]);
        w->m6[3][4] = m34; w->m6[4][3] = m34; w->m6[3][5] = m35; w->m6[5][3] = m35;
        w->m6[4][4] = sp[6]; w->m6[4][5] = m45; w->m6[5][4] = m45; w->m6[5][5] = sp[9];
    }
    for (uint32_t d = 0U; d < LQR_ENC_VIB_AXES; ++d) {
        if (w->m6[d][d] < LQR_M_DIAG_FLOOR_KGM2) { w->m6[d][d] = LQR_M_DIAG_FLOOR_KGM2; }
    }

    eval_g6_from_sc_f32(s2, c2, s3, c3, s4, c4, s5, c5, s23, c23, s235, c235, w->g6);
    const float dq[4] = {
        w->q_ref[1] - st->q_hat[1], w->q_ref[2] - st->q_hat[2],
        w->q_ref[3] - st->q_hat[3], w->q_ref[4] - st->q_hat[4]
    };
    const float ad0 = fabsf(dq[0]), ad1 = fabsf(dq[1]), ad2 = fabsf(dq[2]), ad3 = fabsf(dq[3]);
    if ((ad0 < 1.0e-6f) && (ad1 < 1.0e-6f) && (ad2 < 1.0e-6f) && (ad3 < 1.0e-6f)) {
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) { w->g6_ref[i] = w->g6[i]; }
    } else if ((ad0 <= 0.10f) && (ad1 <= 0.10f) && (ad2 <= 0.10f) && (ad3 <= 0.10f)) {
        /* C30A F41A-04: Small-angle deg-4 Taylor cos + deg-3 sin for |dq| <= 0.10 rad (max|dG| = 9.5 uNm) */
        const float sh[4] = { s2, s3, s4, s5 }, ch[4] = { c2, c3, c4, c5 };
        float sr[4], cr[4];
        LQR_NO_UNROLL
        for (uint32_t k = 0U; k < 4U; ++k) {
            const float d = dq[k], d2 = d * d;
            const float cd = 1.0f + (d2 * (-0.5f + (d2 * 0.041666668f)));
            const float sd = d * (1.0f - (d2 * 0.16666667f));
            sr[k] = (sh[k] * cd) + (ch[k] * sd);
            cr[k] = (ch[k] * cd) - (sh[k] * sd);
        }
        const float cr23 = (cr[0] * cr[1]) - (sr[0] * sr[1]), sr23 = (sr[0] * cr[1]) + (cr[0] * sr[1]);
        const float cr235 = (cr23 * cr[3]) - (sr23 * sr[3]), sr235 = (sr23 * cr[3]) + (cr23 * sr[3]);
        eval_g6_from_sc_f32(sr[0], cr[0], sr[1], cr[1], sr[2], cr[2], sr[3], cr[3],
                            sr23, cr23, sr235, cr235, w->g6_ref);
    } else {
        eval_g6_f32(w->q_ref, w->g6_ref);
    }

    /* F41A-04: Zero-ddq gate + 6x unrolled M6 * ddq_ref */
    const float dd0 = w->ddq_ref[0], dd1 = w->ddq_ref[1], dd2 = w->ddq_ref[2];
    const float dd3 = w->ddq_ref[3], dd4 = w->ddq_ref[4], dd5 = w->ddq_ref[5];
    if ((dd0 == 0.0f) && (dd1 == 0.0f) && (dd2 == 0.0f) &&
        (dd3 == 0.0f) && (dd4 == 0.0f) && (dd5 == 0.0f)) {
        w->ddq_any_nz = false;
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) { w->m_ddq_arr[i] = 0.0f; }
    } else {
        w->ddq_any_nz = true;
        LQR_NO_UNROLL
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            const float *const mr = w->m6[i];
            w->m_ddq_arr[i] = (mr[0] * dd0) + (mr[1] * dd1) + (mr[2] * dd2) +
                              (mr[3] * dd3) + (mr[4] * dd4) + (mr[5] * dd5);
        }
    }
}

static LQR_ITCM_OS LQR_NOINLINE void lqr_step_dob_ctrl_itcm(
    lqr_step_work_t *w,
    bool en_lugre_fric,
    bool permitted,
    bool trim_enabled_global) {
    const bool dob_run_now = trim_enabled_global && g_ctx.prev_trim_enabled;
    const bool dob_mode_ok = permitted && (g_ctx.mode >= LQR_MODE_LQR_ENC) &&
                             ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U);
    const bool shaper_on = shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining;
    g_ctx.prev_trim_enabled = trim_enabled_global;

    stm32_deep_lqr_state_t *const st = &g_ctx.lqr_st;
    const float comp_blend  = g_ctx.v505_comp_blend;
    const float lugre_blend = g_ctx.v505_lugre_blend;

    const bool en_torsion  = ((g_ctx.lqr_flags & LQR_FLAG_TORSION) != 0U);
    const bool en_backlash = ((g_ctx.lqr_flags & LQR_FLAG_BACKLASH) != 0U);
    const bool en_preview  = ((g_ctx.lqr_flags & LQR_FLAG_PREVIEW) != 0U);
    const bool enc_fb_flag = ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U);
    const bool ddq_nz      = w->ddq_any_nz;
    const float one_minus_cb = 1.0f - comp_blend;

    /* Precompute v_ff[6] when ddq_any_nz -> enables single fused 6-axis DOB+control+torque+trim loop */
    float vf0 = 0.0f, vf1 = 0.0f, vf2 = 0.0f, vf3 = 0.0f, vf4 = 0.0f, vf5 = 0.0f;
    if (ddq_nz) {
        float v_ff[LQR_ENC_VIB_AXES];
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            const float v_prev = en_preview ? (g_dtcm_ctrl.preview_k_eff[i] * w->ddq_ref[i]) : 0.0f;
            v_ff[i] = (g_dtcm_ctrl.ka_ff_scale[i] * w->ddq_ref[i]) + v_prev;
        }
        vf0 = v_ff[0]; vf1 = v_ff[1]; vf2 = v_ff[2]; vf3 = v_ff[3]; vf4 = v_ff[4]; vf5 = v_ff[5];
    }

    LQR_NO_UNROLL
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const float dq_fb_i = w->dq_damp_fb[i];
        const float acc_raw = (dq_fb_i - st->dq_prev[i]) * LQR_INV_TS_F;
        st->dq_prev[i] = dq_fb_i;
        st->acc_filt[i] += LQR_ACC_FILT_ALPHA * (acc_raw - st->acc_filt[i]);
        if (!isfinite(st->acc_filt[i])) { st->acc_filt[i] = 0.0f; }

        const bool alive_i = w->axis_enc_alive[i];
        const float m_cap_i = fminf(w->m6[i][i], g_dtcm_ctrl.m_kp_cap[i]);
        const float dob_lim = g_dtcm_ctrl.dob_lim_nm[i];
        const float g6_i = w->g6[i];
        const float tau_nn_i = w->tau_nn[i];

        float d_hat_i = st->d_hat_nm[i];
        if (!(dob_mode_ok && alive_i && dob_run_now)) {
            d_hat_i = decay_to_zero_f32(d_hat_i, LQR_ENC_FAULT_DECAY);
            st->d_hat_nm[i] = d_hat_i;
            st->d_hat_sag_nm[i] = decay_to_zero_f32(st->d_hat_sag_nm[i], LQR_ENC_FAULT_DECAY);
            g_ctx.v508_tau_fric_dob_state[i] = decay_to_zero_f32(g_ctx.v508_tau_fric_dob_state[i], LQR_ENC_FAULT_DECAY);
        } else if (st->tick_count > LQR_DOB_START_TICK) {
            const float v_dob = st->dq_hat[i];
            const float tau_fric_dob = eval_fric_blended_f32(
                &g_dtcm_ctrl.fric_ax[i], v_dob, v_dob, v_dob, LQR_FRIC_TANH_DOB_GAIN,
                &g_ctx.v508_tau_fric_dob_state[i], en_lugre_fric, lugre_blend, true);
            const float tau_mod = w->m_ddq_arr[i] + (m_cap_i * (st->acc_filt[i] - w->ddq_ref[i])) +
                g6_i + tau_fric_dob + tau_nn_i;
            const float d_obs = clamp_f32(sanitize_f32(st->tau_prev_nm[i] - tau_mod), -dob_lim, dob_lim);
            d_hat_i = clamp_f32(
                sanitize_f32((LQR_DOB_LEAK_KEEP * d_hat_i) + (g_dtcm_ctrl.dob_gamma[i] * (d_obs - d_hat_i))),
                -dob_lim, dob_lim);
            st->d_hat_nm[i] = d_hat_i;
            st->d_hat_sag_nm[i] += LQR_DOB_SAG_ALPHA * (d_hat_i - st->d_hat_sag_nm[i]);
            if (!isfinite(st->d_hat_sag_nm[i])) { st->d_hat_sag_nm[i] = 0.0f; }
        }

        float q_grav_comp = 0.0f;
        if (comp_blend > 0.0f) {
            q_grav_comp = comp_blend * clamp_f32(
                sanitize_f32(g_dtcm_ctrl.comp_alpha_kj_inv[i] * w->g6_ref[i]),
                -LQR_V505_COMP_LIM_RAD, LQR_V505_COMP_LIM_RAD);
        }
        g_ctx.v505_q_comp[i] = q_grav_comp;

        float q_tors_lead = 0.0f;
        if (en_torsion && (i < LQR_GEARED_AXES_COUNT)) {
            const float tau_link_ref = w->m_ddq_arr[i] -
                (g_dtcm_ctrl.j_rotor_refl[i] * w->ddq_ref[i]) +
                (one_minus_cb * w->g6_ref[i]) + tau_nn_i +
                (LQR_DOB_SAG_TORSION_WEIGHT * st->d_hat_sag_nm[i]);
            const float dz_lin = fabsf(tau_link_ref) * g_dtcm_ctrl.inv_gearbox_ks[i];
            float dz_now = dz_lin;
            if (i == 2U) {
                if (dz_lin == g_ctx.prev_j3_dz_lin) {
                    dz_now = g_ctx.prev_j3_dz_out;
                } else {
                    dz_now = j3_torsion_solve_f32(dz_lin);
                    g_ctx.prev_j3_dz_lin = dz_lin;
                    g_ctx.prev_j3_dz_out = dz_now;
                }
            }
            const float s_now = ((tau_link_ref >= 0.0f) ? 1.0f : -1.0f) * dz_now;
            q_tors_lead = g_dtcm_ctrl.comp_torsion_gain[i] * (s_now - (one_minus_cb * g_dtcm_ctrl.torsion_s_hom[i]));
        }

        const float s_sched = w->sig[i];
        const float kp_eff  = g_dtcm_ctrl.kp_lo_eff[i] + (s_sched * g_dtcm_ctrl.kp_d_eff[i]);
        float kd_eff        = g_dtcm_ctrl.kd_lo_eff[i] + (s_sched * g_dtcm_ctrl.kd_d_eff[i]);
        const float ki_eff  = g_dtcm_ctrl.ki_lo_eff[i] + (s_sched * g_dtcm_ctrl.ki_d_eff[i]);
        const float dq_ref_i = w->dq_ref[i];
#if LQR_V512_J1_3FLOP_ENABLE
        float bl_gain_i = g_dtcm_ctrl.comp_backlash_gain[i];
        float bl_tanh_i = LQR_BACKLASH_TANH_GAIN;
        if ((i == 0U) && (lugre_blend > 0.0f)) {
            const float av0 = fabsf(dq_ref_i) * LQR_V512_J1_KD_VEL_K;
            const float s_v0 = (av0 < 1.0f) ? av0 : 1.0f;
            bl_gain_i += (lugre_blend * (LQR_V512_J1_BL_GAIN - LQR_COMP_BACKLASH_GAIN[0])) *
                         (1.0f - (s_v0 * s_v0));
            bl_tanh_i += lugre_blend * (LQR_V512_J1_BL_TANH_GAIN - LQR_BACKLASH_TANH_GAIN);
            kd_eff    *= 1.0f + ((lugre_blend * (LQR_V512_J1_KD_SCALE - 1.0f)) * (1.0f - s_v0));
        }
        const float q_bl_lead = (en_backlash && (i < LQR_GEARED_AXES_COUNT) && (dq_ref_i != 0.0f))
            ? (bl_gain_i * g_dtcm_ctrl.backlash_half_rad[i] * fast_tanh_f32(bl_tanh_i * dq_ref_i))
            : 0.0f;
#else
        const float q_bl_lead = (en_backlash && (i < LQR_GEARED_AXES_COUNT) && (dq_ref_i != 0.0f))
            ? (g_dtcm_ctrl.comp_backlash_gain[i] * g_dtcm_ctrl.backlash_half_rad[i] *
               fast_tanh_f32(LQR_BACKLASH_TANH_GAIN * dq_ref_i))
            : 0.0f;
#endif

        const float sh_lag_i = shaper_on
            ? ((w->ref_frac[i] - g_ctx.shaper_trim_int_steps[i]) * g_dtcm_ctrl.rad_per_step[i]) : 0.0f;
        const float ep = ((w->q_ref[i] - sh_lag_i) + q_tors_lead + q_grav_comp + q_bl_lead) - st->q_hat[i];
        const float ev = dq_ref_i - dq_fb_i;
        st->ev_filt[i] += g_dtcm_ctrl.kd_lpf_alpha[i] * (ev - st->ev_filt[i]);
        if (!isfinite(st->ev_filt[i])) { st->ev_filt[i] = 0.0f; }

        const float denom_ki_i = m_cap_i * ki_eff;
        float zc = clamp_f32(sanitize_f32((LQR_ZINT_LEAK_KEEP * st->z_int[i]) + (ep * LQR_TS_S)),
                             -LQR_INT_CLAMP_RAD_S, LQR_INT_CLAMP_RAD_S);
        const float z_tau_lim = LQR_ZINT_TAU_DOB_FRAC * dob_lim;
        if ((denom_ki_i > 1.0f) && ((fabsf(zc) * denom_ki_i) > z_tau_lim)) {
            const float z_lim_i = z_tau_lim / denom_ki_i;
            zc = clamp_f32(zc, -z_lim_i, z_lim_i);
        }

        float m_vff = 0.0f;
        if (ddq_nz) {
            const float *const mr = w->m6[i];
            m_vff = (mr[0] * vf0) + (mr[1] * vf1) + (mr[2] * vf2) +
                    (mr[3] * vf3) + (mr[4] * vf4) + (mr[5] * vf5);
        }
        const float v_fric_cmd = dq_ref_i +
            ((en_lugre_fric ? LQR_V509_LUGRE_KEP : LQR_FRIC_EP_FEED_GAIN) * ep);
        const float tau_fric_cmd = eval_fric_blended_f32(
            &g_dtcm_ctrl.fric_ax[i], v_fric_cmd, v_fric_cmd, dq_ref_i, LQR_FRIC_TANH_CMD_GAIN,
            &g_ctx.v505_tau_fric_state[i], en_lugre_fric, lugre_blend, false);
        g_ctx.v505_tau_lugre[i] = en_lugre_fric ? tau_fric_cmd : 0.0f;

        const float tau_raw = m_vff +
            (m_cap_i * ((kp_eff * ep) + (ki_eff * zc))) +
            (m_cap_i * (kd_eff * st->ev_filt[i])) +
            g6_i + tau_fric_cmd + tau_nn_i + (LQR_DOB_TAU_BLEND * d_hat_i);

        const float wr = fabsf(dq_fb_i) * g_dtcm_ctrl.inv_omega_safe[i];
        float bemf = LQR_BEMF_MAX;
        if (wr > LQR_BEMF_WR_SKIP_THRESH) {
            bemf = clamp_f32(LQR_BEMF_OFFSET - (LQR_BEMF_SLOPE * (wr * sqrtf(wr + LQR_BEMF_EPS))),
                             LQR_BEMF_MIN, LQR_BEMF_MAX);
        }
        const float tlim = g_dtcm_ctrl.tau_cap_nm[i] * bemf;

        if (trim_enabled_global && alive_i && enc_fb_flag) {
            if ((fabsf(tau_raw) < tlim) || ((tau_raw * ep) < 0.0f)) { st->z_int[i] = zc; }
        } else {
            st->z_int[i] = decay_to_zero_f32(st->z_int[i], LQR_IDLE_INT_DECAY);
        }

        const float tau_cmd = clamp_f32(sanitize_f32(tau_raw), -tlim, tlim);
        st->tau_prev_nm[i] = tau_cmd;
        g_ctx.diag_tau_nm[i] = tau_cmd;
    }
    st->tick_count++;
}

/* F51B-01 (C31A Option B) + v523: Single Flash->ITCM hot core per 1 ms tick (0 hot veneers, ITCM <= 44%) */
static LQR_ITCM_OS LQR_NOINLINE bool lqr_enc_vib_step_hot_itcm(
    const int32_t nom_steps[LQR_ENC_VIB_AXES],
    const int64_t enc_rel64[LQR_ENC_VIB_AXES],
    uint32_t enc_move_flags,
    bool permitted,
    bool moving,
    lqr_step_work_t *w) {
    lqr_step_ref_itcm(nom_steps, moving, w);
    if (enc_rel64 != NULL) {
        const uint32_t enc_masks = lqr_step_enc_health_itcm(enc_rel64, enc_move_flags, w);
        lqr_step_enc_fe_itcm(nom_steps, enc_move_flags, enc_masks, w);
    } else {
        g_ctx.step_dt_ticks = 1U; g_ctx.catchup_hold_mask = 0U;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            lqr_handle_enc_fault_itcm_os(ax, (uint8_t)(1U << ax));
            w->axis_enc_alive[ax] = false; w->q_meas[ax] = w->q_ref[ax]; g_ctx.diag_enc_err_deg[ax] = 0.0f;
        }
    }

    if (g_ctx.mode < LQR_MODE_LQR_ENC) { return false; }

    /* Deep-LQR v6 Control Law (Observer, MLP, M6/G6, DOB, Torsion, LQR — tau_cmd 100% invariant) */
    const bool is_vib_mode   = (g_ctx.mode == LQR_MODE_LQR_ENC_VIB);
    const bool en_ekf_vel    = is_vib_mode && ((g_ctx.vib_flags & VIB_FLAG_EKF_VEL) != 0U);
    const bool en_compliance = is_vib_mode && ((g_ctx.vib_flags & VIB_FLAG_COMPLIANCE) != 0U);
    const bool en_lugre_fric = is_vib_mode && ((g_ctx.vib_flags & VIB_FLAG_LUGRE_FRIC) != 0U);
    const bool ekf_rising    = en_ekf_vel && (!g_ctx.prev_en_ekf);
    g_ctx.prev_en_ekf = en_ekf_vel;
    g_ctx.v505_comp_blend  = blend_ramp_f32(g_ctx.v505_comp_blend,  en_compliance, LQR_V505_COMP_LPF_ALPHA);
    g_ctx.v505_lugre_blend = blend_ramp_f32(g_ctx.v505_lugre_blend, en_lugre_fric, LQR_V505_LUGRE_BLEND_ALPHA);

    lqr_step_dyn_model_itcm(w, (enc_rel64 != NULL), en_ekf_vel, ekf_rising);
    const bool trim_enabled_global = permitted && moving;
    lqr_step_dob_ctrl_itcm(w, en_lugre_fric, permitted, trim_enabled_global);
    return true;
}

void lqr_enc_vib_step_1khz(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                           const int64_t enc_rel64[LQR_ENC_VIB_AXES],
                           uint8_t enc_overrange, uint8_t motion_permitted,
                           uint8_t is_moving, uint8_t dma_pvt_mode,
                           int64_t out_trim_vel_q46[LQR_ENC_VIB_AXES],
                           uint16_t *out_res_guard_permille) {
    (void)dma_pvt_mode;
    lqr_ensure_ready();
    if (out_trim_vel_q46 != NULL) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { out_trim_vel_q46[ax] = 0LL; }
    }
    if (out_res_guard_permille != NULL) { *out_res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX; }
    if (nom_steps == NULL) {
        g_ctx.step_dt_ticks = 1U; g_ctx.catchup_hold_mask = 0U;
        lqr_clear_shaper_tail_state();
        res_guard_reset_cold();
        return;
    }

    const bool permitted = (motion_permitted != 0U), moving = (is_moving != 0U);
    g_ctx.last_is_moving = moving;

    lqr_step_work_t w;
    const uint32_t enc_move_flags = ((enc_overrange != 0U) ? 1U : 0U) | (moving ? 2U : 0U);
    const bool cl_ran = lqr_enc_vib_step_hot_itcm(
        nom_steps, enc_rel64, enc_move_flags, permitted, moving, &w);

    if (shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            if (w.axis_enc_alive[ax] || (g_ctx.diag_enc_err_deg[ax] != 0.0f)) {
                const float sh_unapp_deg = (w.ref_frac[ax] - g_ctx.shaper_trim_int_steps[ax]) *
                                           (g_dtcm_ctrl.rad_per_step[ax] * LQR_RAD_TO_DEG_F);
                g_ctx.diag_enc_err_deg[ax] = sanitize_f32(g_ctx.diag_enc_err_deg[ax] - sh_unapp_deg);
            }
        }
    }
    vib_diag_update(g_ctx.diag_enc_err_deg);
    lqr_update_axis_active_ticks_cold(&w, permitted, moving);
    if (!cl_ran) {
        const bool shaper_only_en = shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining;
        lqr_step_mode_off_cold(w.q_ref, w.dq_ref, shaper_only_en);
        if (shaper_only_en) {
            lqr_step_shaper_only_cold(&w, permitted, moving, out_trim_vel_q46);
        }
    } else {
        lqr_step_trim_cascade_cold(&w, permitted, moving, out_trim_vel_q46);
    }

    /* Campbell Anti-Resonance Speed Guard (v526: steady-speed dwell>=120ms, 80ms hysteresis, +-1pm/2ms slew) */
    const bool res_guard_active = ((g_ctx.vib_flags & VIB_FLAG_RES_GUARD) != 0U) && moving && permitted;
    const uint16_t res_permille = res_guard_step_cold(nom_steps, res_guard_active);
    if (out_res_guard_permille != NULL) { *out_res_guard_permille = res_permille; }
}

void lqr_enc_vib_set_wcet_us(uint16_t wcet_us) {
    g_ctx.wcet_last_us = wcet_us;
    if (wcet_us > g_ctx.wcet_max_us) { g_ctx.wcet_max_us = wcet_us; }
}
void lqr_enc_vib_set_dt_ticks(uint8_t dt_ticks) {
    lqr_ensure_ready();
    g_ctx.step_dt_ticks = (dt_ticks < 1U) ? 1U : ((dt_ticks > LQR_ENC_DT_TICKS_MAX) ? (uint8_t)LQR_ENC_DT_TICKS_MAX : dt_ticks);
}
void lqr_enc_vib_set_bench_active(uint8_t active) { lqr_ensure_ready(); g_ctx.bench_active = (active != 0U); }
void lqr_enc_vib_get_wcet_stats(uint16_t *out_last_us, uint16_t *out_max_us) {
    lqr_ensure_ready();
    if (out_last_us != NULL) { *out_last_us = g_ctx.wcet_last_us; }
    if (out_max_us != NULL)  { *out_max_us  = g_ctx.wcet_max_us; }
}
void lqr_enc_vib_reset_wcet_max(void) { lqr_ensure_ready(); g_ctx.wcet_max_us = g_ctx.wcet_last_us; }
void lqr_enc_vib_get_shaper_state(uint32_t *out_active_taps, uint8_t *out_xfade_rem) {
    lqr_ensure_ready();
    if (out_active_taps != NULL) { *out_active_taps = g_ctx.shaper.active.tap_count; }
    if (out_xfade_rem != NULL)   { *out_xfade_rem   = g_ctx.shaper.xfade_rem; }
}
void lqr_enc_vib_get_v505_state(float out_q_comp_rad[LQR_ENC_VIB_AXES], float out_tau_lugre_nm[LQR_ENC_VIB_AXES],
                                float out_dq_hat_rad_s[LQR_ENC_VIB_AXES], float out_ekf_d_acc[LQR_ENC_VIB_AXES]) {
    lqr_ensure_ready();
    copy_sanitized_6(out_q_comp_rad, g_ctx.v505_q_comp);   copy_sanitized_6(out_tau_lugre_nm, g_ctx.v505_tau_lugre);
    copy_sanitized_6(out_dq_hat_rad_s, g_ctx.lqr_st.dq_hat); copy_sanitized_6(out_ekf_d_acc, g_ctx.ekf_d_acc);
}

void lqr_enc_vib_get_lqr_diag(lqr_diag_wire_t *out) {
    if (out == NULL) { return; }
    lqr_ensure_ready();
    lqr_diag_wire_t tmp;
    tmp.mode = g_ctx.mode; tmp.flags = g_ctx.lqr_flags;
    tmp.wcet_us = (g_ctx.wcet_max_us > 0U) ? g_ctx.wcet_max_us : g_ctx.wcet_last_us;
    tmp.tick_count = g_ctx.lqr_st.tick_count;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        tmp.tau_nm[ax] = sanitize_f32(g_ctx.diag_tau_nm[ax]); tmp.d_hat_nm[ax] = sanitize_f32(g_ctx.lqr_st.d_hat_nm[ax]);
        tmp.enc_err_deg[ax] = sanitize_f32(g_ctx.diag_enc_err_deg[ax]);
        tmp.w_trim_deg_s[ax] = sanitize_f32(g_ctx.diag_w_trim_deg_s[ax]);
        tmp.vib_rms_deg[ax] = vib_rms_from_var(g_ctx.vib_var_deg2[ax]);
    }
    (void)memcpy(out, &tmp, sizeof(tmp));
}

void lqr_enc_vib_get_vib_diag(vib_diag_wire_t *out) {
    if (out == NULL) { return; }
    lqr_ensure_ready();
    vib_diag_wire_t tmp;
    tmp.shaper_mode = g_ctx.shaper_mode; tmp.flags = g_ctx.vib_flags;
    tmp.reserved = g_ctx.res_guard_permille; tmp.sample_count = g_ctx.vib_sample_count;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        tmp.vib_rms_deg[ax] = vib_rms_from_var(g_ctx.vib_var_deg2[ax]);
        tmp.peak_freq_hz[ax] = sanitize_f32(g_ctx.diag_peak_freq_hz[ax]);
    }
    (void)memcpy(out, &tmp, sizeof(tmp));
}

uint8_t lqr_enc_vib_get_mode(void) { lqr_ensure_ready(); return g_ctx.mode; }
uint8_t lqr_enc_vib_get_flags(void) { lqr_ensure_ready(); return g_ctx.lqr_flags; }
uint8_t lqr_enc_vib_get_vib_flags(void) { lqr_ensure_ready(); return g_ctx.vib_flags; }
uint8_t lqr_enc_vib_get_enc_fault_mask(void) { lqr_ensure_ready(); return g_ctx.enc_fault_mask; }
uint8_t lqr_enc_vib_get_enc_ever_alive_mask(void) { lqr_ensure_ready(); return g_ctx.enc_ever_alive_mask; }
void lqr_enc_vib_sync_idle(void) {
    lqr_ensure_ready();
    g_ctx.last_is_moving = false;
    (void)memset(g_ctx.w_trim_lpf, 0, sizeof(g_ctx.w_trim_lpf));
    (void)memset(g_ctx.w_trim_int, 0, sizeof(g_ctx.w_trim_int));
    (void)memset(g_ctx.shaper_w_lpf, 0, sizeof(g_ctx.shaper_w_lpf));
    (void)memset(g_ctx.shaper_trim_int_steps, 0, sizeof(g_ctx.shaper_trim_int_steps));
    (void)memset(g_ctx.shaper_prev_rf_tgt, 0, sizeof(g_ctx.shaper_prev_rf_tgt));
    (void)memset(g_ctx.shaper_drf_lpf, 0, sizeof(g_ctx.shaper_drf_lpf));
    (void)memset(g_ctx.dq_nom_filt, 0, sizeof(g_ctx.dq_nom_filt));
    (void)memset(g_ctx.axis_nom_quiet_ticks, 0, sizeof(g_ctx.axis_nom_quiet_ticks));
    (void)memset(g_ctx.axis_active_ticks, 0, sizeof(g_ctx.axis_active_ticks));
    g_ctx.trim_consumed_ext_valid = false;
    lqr_clear_shaper_tail_state();
}
void lqr_enc_vib_clear_enc_fault_idle(void) {
    if (lqr_ctx_is_ready() && !g_ctx.last_is_moving) { reset_enc_health_cold(false); }
}
bool lqr_enc_vib_shaper_tail_active(void) { lqr_ensure_ready(); return g_ctx.shaper_tail_active; }
bool lqr_enc_vib_is_shaper_enabled(void) { lqr_ensure_ready(); return shaper_is_enabled_now(); }
bool lqr_enc_vib_is_shaper_active_or_draining(void) {
    lqr_ensure_ready();
    return shaper_is_enabled_now() || (g_ctx.shaper.xfade_rem > 0U) || g_ctx.shaper_draining;
}
void lqr_enc_vib_set_trim_consumed(const int32_t trim_consumed[LQR_ENC_VIB_AXES]) {
    lqr_ensure_ready();
    if (trim_consumed == NULL) {
        g_ctx.trim_consumed_ext_valid = false;
        return;
    }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) { g_ctx.trim_consumed_ext[ax] = trim_consumed[ax]; }
    g_ctx.trim_consumed_ext_valid = true;
}
float lqr_enc_vib_get_max_abs_ref_frac(void) { lqr_ensure_ready(); return g_ctx.max_abs_ref_frac; }
void lqr_enc_vib_set_catchup_hold_mask(uint8_t mask) {
    lqr_ensure_ready(); g_ctx.catchup_hold_mask = (uint8_t)(mask & LQR_ALL_AXES_MASK);
}
void lqr_enc_vib_get_glitch_hold(uint8_t out[LQR_ENC_VIB_AXES]) {
    if (out == NULL) { return; }
    lqr_ensure_ready(); (void)memcpy(out, g_ctx.enc_glitch_hold, sizeof(g_ctx.enc_glitch_hold));
}
void lqr_enc_vib_get_accepted_enc(int64_t out[LQR_ENC_VIB_AXES]) {
    if (out == NULL) { return; }
    lqr_ensure_ready();
    if (g_ctx.enc_prev_valid) { (void)memcpy(out, g_ctx.prev_enc_rel64, sizeof(g_ctx.prev_enc_rel64)); }
}

static int32_t rescale_origin_steps_i32(int32_t val, uint16_t num, uint16_t den) {
    if ((val == 0) || (num == den) || (den == 0U)) { return val; }
    const int64_t prod = (int64_t)val * (int64_t)num, half = (int64_t)den / 2LL;
    return clamp_i64_to_i32((prod >= 0LL) ? ((prod + half) / (int64_t)den) : ((prod - half) / (int64_t)den));
}

bool lqr_enc_vib_apply_axis_scale(const axis_scale_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                  const int64_t enc_rel_counts[LQR_ENC_VIB_AXES], bool *changed_out) {
    if (changed_out != NULL) { *changed_out = false; }
    if (cfg == NULL) { return false; }
    lqr_ensure_ready();
    if (g_ctx.last_is_moving) { return false; }
    axis_scale_config_wire_t local_cfg;
    (void)memcpy(&local_cfg, cfg, sizeof(local_cfg));
    if ((local_cfg.version != AXIS_SCALE_WIRE_VERSION) ||
        ((local_cfg.flags & (uint8_t)(~AXIS_SCALE_FLAG_RESET_DEF)) != 0U) || (local_cfg.reserved != 0U)) { return false; }
    uint16_t next_ppr[LQR_ENC_VIB_AXES], next_cpr[LQR_ENC_VIB_AXES], old_ppr[LQR_ENC_VIB_AXES];
    const bool reset_def = ((local_cfg.flags & AXIS_SCALE_FLAG_RESET_DEF) != 0U);
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        if (reset_def) {
            next_ppr[ax] = (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT; next_cpr[ax] = (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT;
        } else {
            const uint16_t ppr = local_cfg.motor_ppr[ax], raw_cpr = local_cfg.enc_cpr[ax];
            if ((ppr < AXIS_SCALE_PPR_MIN) || (ppr > AXIS_SCALE_PPR_MAX)) { return false; }
            if ((raw_cpr != 0U) && ((raw_cpr < AXIS_SCALE_ENC_CPR_MIN) || (raw_cpr > AXIS_SCALE_ENC_CPR_MAX))) { return false; }
            next_ppr[ax] = ppr;
            next_cpr[ax] = (raw_cpr == 0U) ? (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT : raw_cpr;
        }
    }
    bool changed = false, ppr_changed = false;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        old_ppr[ax] = g_dtcm_ctrl.motor_ppr[ax];
        if (next_ppr[ax] != old_ppr[ax]) { ppr_changed = true; changed = true; }
        else if (next_cpr[ax] != g_dtcm_ctrl.enc_cpr[ax]) { changed = true; }
    }
    if (changed_out != NULL) { *changed_out = changed; }
    if (!changed) { return true; }
    update_axis_scale_dtcm_cold(next_ppr, next_cpr);
    if (ppr_changed) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            if (next_ppr[ax] != old_ppr[ax]) {
                g_ctx.enc_origin_steps[ax] = rescale_origin_steps_i32(g_ctx.enc_origin_steps[ax], next_ppr[ax], old_ppr[ax]);
                g_ctx.dh_origin_steps[ax]  = rescale_origin_steps_i32(g_ctx.dh_origin_steps[ax], next_ppr[ax], old_ppr[ax]);
            }
        }
    }
    g_ctx.enc_ever_alive_mask = 0U;
    shaper_set_identity(&g_ctx.shaper.prev);
    lqr_enc_vib_reset_tracking(nom_steps, enc_rel_counts);
    return true;
}

void lqr_enc_vib_get_axis_scale(axis_scale_resp_wire_t *resp_out) {
    if (resp_out == NULL) { return; }
    lqr_ensure_ready();
    axis_scale_resp_wire_t tmp;
    tmp.version = AXIS_SCALE_WIRE_VERSION; tmp.flags = 0U; tmp.reserved = 0U;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint16_t ppr = g_dtcm_ctrl.motor_ppr[ax], cpr = g_dtcm_ctrl.enc_cpr[ax];
        tmp.motor_ppr[ax] = ppr; tmp.enc_cpr[ax] = cpr;
        tmp.joint_steps_per_rev[ax] = (uint32_t)g_dtcm_ctrl.steps_per_rev_i32[ax];
        if ((ppr != (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT) || (cpr != (uint16_t)AXIS_SCALE_ENC_CPR_DEFAULT)) { tmp.flags |= 0x01U; }
    }
    (void)memcpy(resp_out, &tmp, sizeof(tmp));
}

uint8_t lqr_enc_vib_check_catchup_jump(const int64_t enc_rel_counts[LQR_ENC_VIB_AXES], uint8_t dt_ticks) {
    lqr_ensure_ready();
    if ((enc_rel_counts == NULL) || (!g_ctx.enc_prev_valid)) { return 0U; }
    uint32_t dt_clamped = (dt_ticks < 1U) ? 1U : (uint32_t)dt_ticks;
    if (dt_clamped > LQR_ENC_DT_TICKS_MAX) { dt_clamped = LQR_ENC_DT_TICKS_MAX; }
    uint8_t mask = 0U;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        int64_t raw_delta = 0LL;
        if (!i64_sub_safe(enc_rel_counts[ax], g_ctx.prev_enc_rel64[ax], &raw_delta)) { mask |= (uint8_t)(1U << ax); continue; }
        const int64_t max_jump = (int64_t)g_dtcm_ctrl.enc_max_jump[ax] *
            (int64_t)(dt_clamped + (uint32_t)g_ctx.enc_glitch_hold[ax]);
        if ((raw_delta > max_jump) || (raw_delta < -max_jump)) { mask |= (uint8_t)(1U << ax); }
    }
    return mask;
}
