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

/* -------------------------------------------------------------------------- */
/* Mathematical & Physical Constants                                          */
/* -------------------------------------------------------------------------- */
#define LQR_FS_HZ_F                   (1000.0f)
#define LQR_FS_HZ_D                   (1000.0)
#define LQR_PI_F                      (3.14159265358979323846f)
#define LQR_PI_D                      (3.14159265358979323846)
#define LQR_TWO_PI_F                  (6.28318530717958647692f)
#define LQR_TWO_PI_D                  (6.28318530717958647692)
#define LQR_RAD_TO_DEG_F              (57.2957795130823208768f)

/* -------------------------------------------------------------------------- */
/* Configuration Defaults & Bounds                                            */
/* -------------------------------------------------------------------------- */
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

/* -------------------------------------------------------------------------- */
/* Encoder Fault & Safe Fallback Constants                                    */
/* -------------------------------------------------------------------------- */
#define LQR_ENC_MAX_JUMP_COUNTS       (450LL)
#define LQR_ENC_FREEZE_MIN_STEPS_MS   (0.5f)
#define LQR_ENC_FREEZE_TICKS_LIMIT    (25U)
#define LQR_ENC_UNMOVED_LIMIT_STEPS   (25U)
#define LQR_ENC_ALIVE_MIN_COUNTS      (2U)
#define LQR_ENC_FAULT_DECAY           (0.85f)
#define LQR_IDLE_INT_DECAY            (0.90f)
#define LQR_ZERO_SNAP_EPS             (1.0e-6f)
#define LQR_ALL_AXES_MASK             (0x3FU)

/* -------------------------------------------------------------------------- */
/* Q31 Input Shaper Constants                                                 */
/* -------------------------------------------------------------------------- */
#define LQR_SHAPER_RING_LEN           (512U)
#define LQR_SHAPER_RING_MASK          (LQR_SHAPER_RING_LEN - 1U)
#define LQR_SHAPER_MAX_DELAY          (LQR_SHAPER_RING_LEN - 1U)
#define LQR_SHAPER_MAX_TAPS           (20U)
#define LQR_SHAPER_Q31_ONE            (2147483648LL)
#define LQR_SHAPER_INV_Q31_D          (1.0 / 2147483648.0)
#define LQR_SHAPER_EI_VTOL            (0.05)

/* -------------------------------------------------------------------------- */
/* Deep-LQR v6 Control Law Constants                                          */
/* -------------------------------------------------------------------------- */
#define LQR_REF_DQ_LPF_ALPHA          (0.50f)
#define LQR_REF_DDQ_LPF_ALPHA         (0.20f)
#define LQR_M_DIAG_FLOOR_KGM2         (2.5e-5f)
#define LQR_ACC_FILT_ALPHA            (0.12f)
#define LQR_DOB_START_TICK            (4U)
#define LQR_DOB_TAU_LIMIT_FRAC        (0.32f)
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
#define LQR_J3_TORSION_STIFF_K        (0.82f)
#define LQR_BACKLASH_TANH_GAIN        (40.0f)
#define LQR_GEARED_AXES_COUNT         (5U)
#define LQR_BEMF_OFFSET               (1.12f)
#define LQR_BEMF_SLOPE                (0.38f)
#define LQR_BEMF_MIN                  (0.25f)
#define LQR_BEMF_MAX                  (1.0f)
#define LQR_BEMF_EPS                  (1.0e-6f)
#define LQR_TRIM_KP_GAIN              (0.085f)
#define LQR_TRIM_EV_GAIN              (0.15f)
#define LQR_TRIM_ZINT_GAIN            (0.25f)
#define LQR_TRIM_OMEGA_FRAC           (0.35f)
#define LQR_TRIM_AXIS_CAP_FRAC        (0.25f)
#define LQR_TRIM_MAX_STEP_HZ          (12000.0f)
#define LQR_PVT_PRIMARY_AXES          (3U)
#define LQR_Q46_PER_STEP_S            ((double)(1ULL << 46U) / 400000.0)

/* -------------------------------------------------------------------------- */
/* Campbell Anti-Resonance Speed Guard Constants                              */
/* -------------------------------------------------------------------------- */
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

/* -------------------------------------------------------------------------- */
/* Vibration Diagnostics Constants (HPF + EWMA RMS + 8-bin Goertzel)          */
/* -------------------------------------------------------------------------- */
#define LQR_VIB_HPF_ALPHA             (0.9906f)
#define LQR_VIB_RMS_ALPHA             (0.0083f)
#define LQR_VIB_PEAK_RMS_THRESH_DEG   (0.002f)
#define LQR_GOERTZEL_BINS             (8U)
#define LQR_GOERTZEL_WINDOW_N         (250U)
#define LQR_GOERTZEL_POWER_FLOOR      (1.0e-12f)

/* -------------------------------------------------------------------------- */
/* Immutable Lookup Tables                                                    */
/* -------------------------------------------------------------------------- */
static const float LQR_CAMPBELL_ORDERS[LQR_CAMPBELL_ORDER_COUNT] = {
    2.0f, 4.0f, 50.0f
};

/* Explicit forbidden joint speed bands [deg/s] from thong_so_nhung_stm32.json:
 *  - J1: [2.02..3.51] (2.81 deg/s stepper f0_J1), [52.07..70.45] (KTE 4x Mode 1)
 *  - J2: [1.06..3.39] (1.41 & 2.83 deg/s stick-slip/'ac ac'), [15.89..21.50], [31.78..42.99]
 *  - J3: [1.01..3.23] (1.34 & 2.69 deg/s 'ac ac'), [11.12..15.05] (13.1 deg/s), [19.73..30.10] (26.1 deg/s)
 */
static const float LQR_AVOID_BAND_LO_DEG_S[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 2.02f, 52.07f,  0.00f },
    { 1.06f, 15.89f, 31.78f },
    { 1.01f, 11.12f, 19.73f }
};

static const float LQR_AVOID_BAND_HI_DEG_S[LQR_CAMPBELL_STRUCT_AXES][LQR_CAMPBELL_BAND_MAX_PER_AX] = {
    { 3.51f, 70.45f,  0.00f },
    { 3.39f, 21.50f, 42.99f },
    { 3.23f, 15.05f, 30.10f }
};

static const uint16_t LQR_CAMPBELL_CANDIDATES[LQR_CAMPBELL_CAND_COUNT] = {
    1000U, 980U, 960U, 940U, 920U, 900U, 880U,
    860U,  840U, 820U, 800U, 780U, 760U, 750U
};

static const float LQR_GOERTZEL_FREQS_HZ[LQR_GOERTZEL_BINS] = {
    7.962f, 10.496f, 12.252f, 14.539f, 16.600f, 19.095f, 25.790f, 44.646f
};

/* -------------------------------------------------------------------------- */
/* Internal Filter & Module State Types                                       */
/* -------------------------------------------------------------------------- */
typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float z1;
    float z2;
} lqr_biquad_t;

typedef struct {
    uint16_t delay_samples[LQR_SHAPER_MAX_TAPS];
    int64_t  weight_q31[LQR_SHAPER_MAX_TAPS];
    uint32_t tap_count;
    uint32_t head;
    int32_t  ring[LQR_ENC_VIB_AXES][LQR_SHAPER_RING_LEN];
} lqr_shaper_q31_t;

typedef struct {
    bool                   initialized;
    bool                   ref_primed;
    bool                   enc_prev_valid;
    bool                   vib_hpf_primed;
    bool                   last_is_moving;

    /* LQR configuration */
    uint8_t                mode;
    uint8_t                lqr_flags;
    float                  gain_scale;
    uint16_t               axis_kp_milli[LQR_ENC_VIB_AXES];
    float                  axis_kp_scale[LQR_ENC_VIB_AXES];

    /* Vibration configuration */
    uint8_t                shaper_mode;
    uint8_t                vib_flags;
    float                  fn1_hz;
    float                  zeta1;
    float                  fn2_hz;
    float                  zeta2;
    float                  notch_q;

    /* Core Deep-LQR v6 state */
    stm32_deep_lqr_state_t lqr_st;

    /* Tracking & reference differentiation state */
    int32_t                origin_steps[LQR_ENC_VIB_AXES];
    int32_t                prev_nom_steps[LQR_ENC_VIB_AXES];
    double                 prev_ref_steps[LQR_ENC_VIB_AXES];
    float                  dq_ref_filt[LQR_ENC_VIB_AXES];
    float                  ddq_ref_filt[LQR_ENC_VIB_AXES];

    /* Encoder health, liveness proof & fault latch */
    int64_t                prev_enc_rel64[LQR_ENC_VIB_AXES];
    uint32_t               enc_unmoved_nom_steps[LQR_ENC_VIB_AXES];
    uint32_t               enc_total_abs_delta[LQR_ENC_VIB_AXES];
    uint16_t               enc_freeze_ticks[LQR_ENC_VIB_AXES];
    uint8_t                enc_alive_mask;
    uint8_t                enc_fault_mask;

    /* Q31 Input Shaper */
    lqr_shaper_q31_t       shaper;

    /* Direct Form II Transposed Biquad Notch filters:
     *  - K1: fn1 (12.252 Hz, Q=4.5)
     *  - K2: fn2 (14.539 Hz, Q=4.5)
     *  - K3: local harmonic 16.60 Hz (Q=4.5) + Mode 3 25.790 Hz (Q=5.0) + Mode 2 fn2 14.539 Hz (Q=4.5)
     */
    lqr_biquad_t           notch_k1;
    lqr_biquad_t           notch_k2_s1;
    lqr_biquad_t           notch_k3_s1;
    lqr_biquad_t           notch_k3_s2;
    lqr_biquad_t           notch_k3_s3;

    /* Vibration diagnostics (DC-blocking HPF, EWMA RMS, 8-bin Goertzel) */
    float                  vib_hp_prev_x[LQR_ENC_VIB_AXES];
    float                  vib_hp_prev_y[LQR_ENC_VIB_AXES];
    float                  vib_var_deg2[LQR_ENC_VIB_AXES];
    float                  goertzel_coeff[LQR_GOERTZEL_BINS];
    float                  goertzel_q1[LQR_ENC_VIB_AXES][LQR_GOERTZEL_BINS];
    float                  goertzel_q2[LQR_ENC_VIB_AXES][LQR_GOERTZEL_BINS];
    uint16_t               goertzel_n;
    uint32_t               vib_sample_count;

    /* Telemetry snapshots */
    uint16_t               wcet_us;
    uint16_t               res_guard_permille;
    float                  diag_tau_nm[LQR_ENC_VIB_AXES];
    float                  diag_enc_err_deg[LQR_ENC_VIB_AXES];
    float                  diag_w_trim_deg_s[LQR_ENC_VIB_AXES];
    float                  diag_vib_rms_deg[LQR_ENC_VIB_AXES];
    float                  diag_peak_freq_hz[LQR_ENC_VIB_AXES];
} lqr_enc_vib_ctx_t;

/* Single file-private static context in .bss (zero heap allocation). */
static lqr_enc_vib_ctx_t g_ctx;

/* -------------------------------------------------------------------------- */
/* Private Helper Functions                                                   */
/* -------------------------------------------------------------------------- */

static float clamp_f32(float val, float lo, float hi) {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

static float sanitize_f32(float val) {
    return isfinite(val) ? val : 0.0f;
}

static float decay_to_zero_f32(float val, float factor) {
    const float next_val = val * factor;
    if (!isfinite(next_val) || (fabsf(next_val) < LQR_ZERO_SNAP_EPS)) {
        return 0.0f;
    }
    return next_val;
}

static int32_t clamp_i64_to_i32(int64_t val) {
    if (val > (int64_t)INT32_MAX) {
        return INT32_MAX;
    }
    if (val < (int64_t)INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)val;
}

static float enc_counts_to_dh_rad(int64_t enc_cnt, uint32_t axis) {
    const double rad_per_cnt = LQR_TWO_PI_D /
        ((double)LQR_ENC_COUNTS_PER_REV * (double)LQR_GEAR_RATIO[axis]);
    return LQR_Q_HOME_DH_RAD[axis] + (float)((double)enc_cnt * rad_per_cnt);
}

static float steps_to_dh_rad(double rel_steps, uint32_t axis) {
    const double rad_per_step = LQR_TWO_PI_D /
        ((double)LQR_MOTOR_STEPS_PER_REV * (double)LQR_GEAR_RATIO[axis]);
    return LQR_Q_HOME_DH_RAD[axis] + (float)(rel_steps * rad_per_step);
}

/* -------------------------------------------------------------------------- */
/* Biquad Notch Filter Helpers                                                */
/* -------------------------------------------------------------------------- */

static void biquad_reset(lqr_biquad_t *bq) {
    bq->z1 = 0.0f;
    bq->z2 = 0.0f;
}

static void biquad_design_notch(lqr_biquad_t *bq, float f0_hz, float q_val) {
    const float f_clamped = clamp_f32(f0_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
    const float q_clamped = clamp_f32(q_val, LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX);
    const float w0 = (LQR_TWO_PI_F * f_clamped) / LQR_FS_HZ_F;
    const float c0 = cosf(w0);
    const float s0 = sinf(w0);
    const float alpha = s0 / (2.0f * q_clamped);
    const float a0_inv = 1.0f / (1.0f + alpha);

    bq->b0 = a0_inv;
    bq->b1 = (-2.0f * c0) * a0_inv;
    bq->b2 = a0_inv;
    bq->a1 = (-2.0f * c0) * a0_inv;
    bq->a2 = (1.0f - alpha) * a0_inv;
    bq->z1 = 0.0f;
    bq->z2 = 0.0f;
}

static float biquad_step(lqr_biquad_t *bq, float x) {
    if (!isfinite(x)) {
        biquad_reset(bq);
        return 0.0f;
    }
    const float y = (bq->b0 * x) + bq->z1;
    const float z1_next = (bq->b1 * x) - (bq->a1 * y) + bq->z2;
    const float z2_next = (bq->b2 * x) - (bq->a2 * y);
    if (!isfinite(y) || !isfinite(z1_next) || !isfinite(z2_next)) {
        biquad_reset(bq);
        return 0.0f;
    }
    bq->z1 = z1_next;
    bq->z2 = z2_next;
    return y;
}

static void notch_reset_all_states(void) {
    biquad_reset(&g_ctx.notch_k1);
    biquad_reset(&g_ctx.notch_k2_s1);
    biquad_reset(&g_ctx.notch_k3_s1);
    biquad_reset(&g_ctx.notch_k3_s2);
    biquad_reset(&g_ctx.notch_k3_s3);
}

static void notch_recompute_all(void) {
    const float q_m3 = clamp_f32(g_ctx.notch_q * LQR_VIB_NOTCH_Q_M3_RATIO,
                                 LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX);
    biquad_design_notch(&g_ctx.notch_k1, g_ctx.fn1_hz, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k2_s1, g_ctx.fn2_hz, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k3_s1, LQR_VIB_J3_LOCAL_HZ, g_ctx.notch_q);
    biquad_design_notch(&g_ctx.notch_k3_s2, LQR_VIB_FN3_DEFAULT_HZ, q_m3);
    biquad_design_notch(&g_ctx.notch_k3_s3, g_ctx.fn2_hz, g_ctx.notch_q);
}

/* -------------------------------------------------------------------------- */
/* Q31 Input Shaper Helpers (Exact Unity Sum == 1LL << 31)                    */
/* -------------------------------------------------------------------------- */

static void shaper_add_tap(uint16_t delays[LQR_SHAPER_MAX_TAPS],
                           double weights[LQR_SHAPER_MAX_TAPS],
                           uint32_t *tap_count,
                           uint16_t delay_idx,
                           double weight) {
    if (weight <= 0.0) {
        return;
    }
    const uint16_t clamped_delay = (delay_idx > LQR_SHAPER_MAX_DELAY)
        ? (uint16_t)LQR_SHAPER_MAX_DELAY : delay_idx;

    for (uint32_t i = 0U; i < *tap_count; ++i) {
        if (delays[i] == clamped_delay) {
            weights[i] += weight;
            return;
        }
    }
    if (*tap_count < LQR_SHAPER_MAX_TAPS) {
        delays[*tap_count] = clamped_delay;
        weights[*tap_count] = weight;
        (*tap_count)++;
    }
}

static void shaper_add_fractional_impulse(uint16_t delays[LQR_SHAPER_MAX_TAPS],
                                          double weights[LQR_SHAPER_MAX_TAPS],
                                          uint32_t *tap_count,
                                          double delay_samples,
                                          double amp) {
    if (amp <= 0.0) {
        return;
    }
    double d = delay_samples;
    if (d < 0.0) {
        d = 0.0;
    }
    if (d >= (double)LQR_SHAPER_MAX_DELAY) {
        shaper_add_tap(delays, weights, tap_count, (uint16_t)LQR_SHAPER_MAX_DELAY, amp);
        return;
    }
    const uint16_t d0 = (uint16_t)d;
    const double frac = d - (double)d0;
    shaper_add_tap(delays, weights, tap_count, d0, amp * (1.0 - frac));
    if (frac > 1.0e-9) {
        shaper_add_tap(delays, weights, tap_count, (uint16_t)(d0 + 1U), amp * frac);
    }
}

static void shaper_recompute(void) {
    uint16_t delays[LQR_SHAPER_MAX_TAPS];
    double weights[LQR_SHAPER_MAX_TAPS];
    uint32_t count = 0U;

    const double fn1 = (double)clamp_f32(g_ctx.fn1_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
    const double z1  = (double)clamp_f32(g_ctx.zeta1, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX);
    const double sq1 = sqrt(1.0 - (z1 * z1));
    const double k1  = exp((-z1 * LQR_PI_D) / sq1);
    const double td1_samples = LQR_FS_HZ_D / (fn1 * sq1);

    if (g_ctx.shaper_mode == VIB_MODE_ZV) {
        const double inv_den = 1.0 / (1.0 + k1);
        shaper_add_fractional_impulse(delays, weights, &count, 0.0, inv_den);
        shaper_add_fractional_impulse(delays, weights, &count, 0.5 * td1_samples, k1 * inv_den);
    } else if (g_ctx.shaper_mode == VIB_MODE_ZVD) {
        const double den = (1.0 + k1) * (1.0 + k1);
        const double inv_den = 1.0 / den;
        shaper_add_fractional_impulse(delays, weights, &count, 0.0, inv_den);
        shaper_add_fractional_impulse(delays, weights, &count, 0.5 * td1_samples, (2.0 * k1) * inv_den);
        shaper_add_fractional_impulse(delays, weights, &count, td1_samples, (k1 * k1) * inv_den);
    } else if (g_ctx.shaper_mode == VIB_MODE_EI) {
        const double den = (1.0 + k1) * (1.0 + k1);
        const double k1_sq = k1 * k1;
        const double v_cap = k1 / (1.0 + k1_sq);
        const double v_eff = (LQR_SHAPER_EI_VTOL < v_cap) ? LQR_SHAPER_EI_VTOL : v_cap;
        const double a1 = (1.0 + v_eff) / den;
        const double a2 = ((2.0 * k1) - (v_eff * (1.0 + k1_sq))) / den;
        const double a3 = (k1_sq * (1.0 + v_eff)) / den;
        shaper_add_fractional_impulse(delays, weights, &count, 0.0, a1);
        shaper_add_fractional_impulse(delays, weights, &count, 0.5 * td1_samples, a2);
        shaper_add_fractional_impulse(delays, weights, &count, td1_samples, a3);
    } else if (g_ctx.shaper_mode == VIB_MODE_2MODE) {
        /* Exact 2-Mode ZVD(fn1, zeta1) * ZVD(fn2, zeta2) convolution (9 impulses -> Q31) */
        const double fn2 = (double)clamp_f32(g_ctx.fn2_hz, LQR_VIB_FN_MIN_HZ, LQR_VIB_FN_MAX_HZ);
        const double z2  = (double)clamp_f32(g_ctx.zeta2, LQR_VIB_ZETA_MIN, LQR_VIB_ZETA_MAX);
        const double sq2 = sqrt(1.0 - (z2 * z2));
        const double k2  = exp((-z2 * LQR_PI_D) / sq2);
        const double td2_samples = LQR_FS_HZ_D / (fn2 * sq2);

        const double d1_inv = 1.0 / ((1.0 + k1) * (1.0 + k1));
        const double d2_inv = 1.0 / ((1.0 + k2) * (1.0 + k2));
        const double a1_arr[3] = { d1_inv, (2.0 * k1) * d1_inv, (k1 * k1) * d1_inv };
        const double t1_arr[3] = { 0.0, 0.5 * td1_samples, td1_samples };
        const double a2_arr[3] = { d2_inv, (2.0 * k2) * d2_inv, (k2 * k2) * d2_inv };
        const double t2_arr[3] = { 0.0, 0.5 * td2_samples, td2_samples };

        for (uint32_t i1 = 0U; i1 < 3U; ++i1) {
            for (uint32_t i2 = 0U; i2 < 3U; ++i2) {
                shaper_add_fractional_impulse(
                    delays, weights, &count,
                    t1_arr[i1] + t2_arr[i2],
                    a1_arr[i1] * a2_arr[i2]);
            }
        }
    } else {
        /* VIB_MODE_OFF or VIB_MODE_NOTCH -> single zero-delay unity tap */
        delays[0] = 0U;
        weights[0] = 1.0;
        count = 1U;
    }

    if (count == 0U) {
        delays[0] = 0U;
        weights[0] = 1.0;
        count = 1U;
    }

    double w_sum = 0.0;
    for (uint32_t i = 0U; i < count; ++i) {
        w_sum += weights[i];
    }
    if (w_sum <= 0.0) {
        delays[0] = 0U;
        weights[0] = 1.0;
        w_sum = 1.0;
        count = 1U;
    }

    int64_t q31_sum = 0LL;
    uint32_t max_idx = 0U;
    int64_t max_q31 = -1LL;
    for (uint32_t i = 0U; i < count; ++i) {
        const double w_norm = weights[i] / w_sum;
        const int64_t qv = (int64_t)((w_norm * (double)LQR_SHAPER_Q31_ONE) + 0.5);
        g_ctx.shaper.delay_samples[i] = delays[i];
        g_ctx.shaper.weight_q31[i] = qv;
        q31_sum += qv;
        if (qv > max_q31) {
            max_q31 = qv;
            max_idx = i;
        }
    }
    /* Enforce bit-exact Q31 unity sum: sum(weight_q31) == (1LL << 31). */
    g_ctx.shaper.weight_q31[max_idx] += (LQR_SHAPER_Q31_ONE - q31_sum);
    g_ctx.shaper.tap_count = count;
}

static void shaper_prefill_ring(const int32_t rel_steps[LQR_ENC_VIB_AXES]) {
    g_ctx.shaper.head = 0U;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const int32_t fill_val = (rel_steps != NULL) ? rel_steps[ax] : 0;
        for (uint32_t k = 0U; k < LQR_SHAPER_RING_LEN; ++k) {
            g_ctx.shaper.ring[ax][k] = fill_val;
        }
    }
}

static void shaper_push_sample(const int32_t rel_steps[LQR_ENC_VIB_AXES]) {
    const uint32_t next_head = (g_ctx.shaper.head + 1U) & LQR_SHAPER_RING_MASK;
    g_ctx.shaper.head = next_head;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.shaper.ring[ax][next_head] = rel_steps[ax];
    }
}

static double shaper_eval_axis(uint32_t axis) {
    const uint32_t head = g_ctx.shaper.head;
    const uint32_t taps = g_ctx.shaper.tap_count;
    int64_t acc_q31 = 0LL;
    for (uint32_t k = 0U; k < taps; ++k) {
        const uint32_t idx = (head - (uint32_t)g_ctx.shaper.delay_samples[k]) & LQR_SHAPER_RING_MASK;
        acc_q31 += (int64_t)g_ctx.shaper.ring[axis][idx] * g_ctx.shaper.weight_q31[k];
    }
    return (double)acc_q31 * LQR_SHAPER_INV_Q31_D;
}

/* -------------------------------------------------------------------------- */
/* Vibration Diagnostics (DC-Blocking HPF, EWMA RMS, 8-Bin Goertzel)          */
/* -------------------------------------------------------------------------- */

static void vib_diag_reset(void) {
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.vib_hp_prev_x[ax] = 0.0f;
        g_ctx.vib_hp_prev_y[ax] = 0.0f;
        g_ctx.vib_var_deg2[ax] = 0.0f;
        g_ctx.diag_vib_rms_deg[ax] = 0.0f;
        g_ctx.diag_peak_freq_hz[ax] = 0.0f;
        for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
            g_ctx.goertzel_q1[ax][b] = 0.0f;
            g_ctx.goertzel_q2[ax][b] = 0.0f;
        }
    }
    g_ctx.vib_hpf_primed = false;
    g_ctx.goertzel_n = 0U;
    g_ctx.vib_sample_count = 0U;
}

static void vib_diag_update(const float enc_err_deg[LQR_ENC_VIB_AXES]) {
    float y_hp_arr[LQR_ENC_VIB_AXES];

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
            float y_hp = LQR_VIB_HPF_ALPHA *
                (g_ctx.vib_hp_prev_y[ax] + x - g_ctx.vib_hp_prev_x[ax]);
            if (!isfinite(y_hp)) {
                y_hp = 0.0f;
            }
            g_ctx.vib_hp_prev_x[ax] = x;
            g_ctx.vib_hp_prev_y[ax] = y_hp;
            y_hp_arr[ax] = y_hp;

            float var_next = g_ctx.vib_var_deg2[ax] +
                (LQR_VIB_RMS_ALPHA * ((y_hp * y_hp) - g_ctx.vib_var_deg2[ax]));
            if (!isfinite(var_next) || (var_next < 0.0f)) {
                var_next = 0.0f;
            }
            g_ctx.vib_var_deg2[ax] = var_next;
            g_ctx.diag_vib_rms_deg[ax] = sqrtf(var_next);
        }
    }

    g_ctx.vib_sample_count++;

    /* Update 6-axis 8-frequency Goertzel accumulators */
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const float sample = y_hp_arr[ax];
        for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
            const float q1 = g_ctx.goertzel_q1[ax][b];
            const float q2 = g_ctx.goertzel_q2[ax][b];
            float q0 = (g_ctx.goertzel_coeff[b] * q1) - q2 + sample;
            if (!isfinite(q0)) {
                q0 = 0.0f;
            }
            g_ctx.goertzel_q2[ax][b] = q1;
            g_ctx.goertzel_q1[ax][b] = q0;
        }
    }

    g_ctx.goertzel_n++;
    if (g_ctx.goertzel_n >= LQR_GOERTZEL_WINDOW_N) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            float best_power = 0.0f;
            uint32_t best_bin = 0U;
            for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
                const float q1 = g_ctx.goertzel_q1[ax][b];
                const float q2 = g_ctx.goertzel_q2[ax][b];
                const float p = (q1 * q1) + (q2 * q2) - (g_ctx.goertzel_coeff[b] * q1 * q2);
                if (isfinite(p) && (p > best_power)) {
                    best_power = p;
                    best_bin = b;
                }
                g_ctx.goertzel_q1[ax][b] = 0.0f;
                g_ctx.goertzel_q2[ax][b] = 0.0f;
            }
            if ((g_ctx.diag_vib_rms_deg[ax] > LQR_VIB_PEAK_RMS_THRESH_DEG) &&
                (best_power > LQR_GOERTZEL_POWER_FLOOR)) {
                g_ctx.diag_peak_freq_hz[ax] = LQR_GOERTZEL_FREQS_HZ[best_bin];
            } else {
                g_ctx.diag_peak_freq_hz[ax] = 0.0f;
            }
        }
        g_ctx.goertzel_n = 0U;
    } else {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            if (g_ctx.diag_vib_rms_deg[ax] <= LQR_VIB_PEAK_RMS_THRESH_DEG) {
                g_ctx.diag_peak_freq_hz[ax] = 0.0f;
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Campbell Anti-Resonance Speed Guard                                        */
/* -------------------------------------------------------------------------- */

static uint16_t campbell_compute_permille(const float dq_ref[LQR_ENC_VIB_AXES]) {
    float f_mech[LQR_CAMPBELL_STRUCT_AXES];
    float v_deg_s[LQR_CAMPBELL_STRUCT_AXES];
    bool any_active = false;

    for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
        const float w_abs = fabsf(dq_ref[ax]);
        const float fm = (w_abs * LQR_GEAR_RATIO[ax]) / LQR_TWO_PI_F;
        const float vd = w_abs * LQR_RAD_TO_DEG_F;
        f_mech[ax] = isfinite(fm) ? fm : 0.0f;
        v_deg_s[ax] = isfinite(vd) ? vd : 0.0f;
        if ((f_mech[ax] >= LQR_CAMPBELL_MIN_FMECH_HZ) || (v_deg_s[ax] >= LQR_CAMPBELL_MIN_DEG_S)) {
            any_active = true;
        }
    }
    if (!any_active) {
        return LQR_CAMPBELL_PERMILLE_MAX;
    }

    const float mode_f[LQR_CAMPBELL_MODE_COUNT] = {
        g_ctx.fn1_hz,
        g_ctx.fn2_hz,
        LQR_VIB_FN3_DEFAULT_HZ
    };
    const float mode_bw[LQR_CAMPBELL_MODE_COUNT] = {
        LQR_CAMPBELL_BAND_SIGMA *
            clamp_f32(g_ctx.zeta1, LQR_CAMPBELL_ZETA_MIN, LQR_CAMPBELL_ZETA_MAX) * g_ctx.fn1_hz,
        LQR_CAMPBELL_BAND_SIGMA *
            clamp_f32(g_ctx.zeta2, LQR_CAMPBELL_ZETA_MIN, LQR_CAMPBELL_ZETA_MAX) * g_ctx.fn2_hz,
        LQR_CAMPBELL_BAND_SIGMA * LQR_VIB_ZETA3_DEFAULT * LQR_VIB_FN3_DEFAULT_HZ
    };

    uint16_t best_fallback = LQR_CAMPBELL_PERMILLE_MIN;
    float best_min_margin = -1.0f;

    for (uint32_t c = 0U; c < LQR_CAMPBELL_CAND_COUNT; ++c) {
        const uint16_t permille = LQR_CAMPBELL_CANDIDATES[c];
        const float alpha = (float)permille * LQR_MILLI_TO_SCALE;
        bool in_forbidden = false;
        float min_margin = 1.0e6f;

        for (uint32_t ax = 0U; ax < LQR_CAMPBELL_STRUCT_AXES; ++ax) {
            /* 1. Explicit J1/J2/J3 forbidden resonance speed bands (thong_so_nhung_stm32.json) */
            const float v_cand = alpha * v_deg_s[ax];
            if (v_cand >= LQR_CAMPBELL_MIN_DEG_S) {
                for (uint32_t bi = 0U; bi < LQR_CAMPBELL_BAND_MAX_PER_AX; ++bi) {
                    const float lo = LQR_AVOID_BAND_LO_DEG_S[ax][bi];
                    const float hi = LQR_AVOID_BAND_HI_DEG_S[ax][bi];
                    if (hi <= lo) {
                        continue;
                    }
                    const float mid = 0.5f * (lo + hi);
                    const float half_w = 0.5f * (hi - lo);
                    const float dist = fabsf(v_cand - mid);
                    const float margin = dist / half_w;
                    if (margin < min_margin) {
                        min_margin = margin;
                    }
                    if ((v_cand >= lo) && (v_cand <= hi)) {
                        in_forbidden = true;
                    }
                }
            }
            /* 2. Dynamic Campbell order tracking (2x, 4x KTE & 50x stepper vs fn1/fn2/fn3) */
            if (f_mech[ax] < LQR_CAMPBELL_MIN_FMECH_HZ) {
                continue;
            }
            for (uint32_t oi = 0U; oi < LQR_CAMPBELL_ORDER_COUNT; ++oi) {
                const float f_exc = alpha * LQR_CAMPBELL_ORDERS[oi] * f_mech[ax];
                for (uint32_t mi = 0U; mi < LQR_CAMPBELL_MODE_COUNT; ++mi) {
                    const float bw = mode_bw[mi];
                    if (bw <= 0.0f) {
                        continue;
                    }
                    const float dist = fabsf(f_exc - mode_f[mi]);
                    const float margin = dist / bw;
                    if (margin < min_margin) {
                        min_margin = margin;
                    }
                    if (dist <= bw) {
                        in_forbidden = true;
                    }
                }
            }
        }

        if (!in_forbidden) {
            return permille;
        }
        if (min_margin > best_min_margin) {
            best_min_margin = min_margin;
            best_fallback = permille;
        }
    }

    return best_fallback;
}

/* -------------------------------------------------------------------------- */
/* Tracking State Alignment Helper                                            */
/* -------------------------------------------------------------------------- */

static void align_observer_bumpless(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                    const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    float q_init[LQR_ENC_VIB_AXES];
    int32_t rel_steps[LQR_ENC_VIB_AXES];

    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        float q_rad = LQR_Q_HOME_DH_RAD[ax];
        if (nom_steps != NULL) {
            const int64_t diff = (int64_t)nom_steps[ax] - (int64_t)g_ctx.origin_steps[ax];
            rel_steps[ax] = clamp_i64_to_i32(diff);
            q_rad = steps_to_dh_rad((double)rel_steps[ax], ax);
        } else {
            rel_steps[ax] = 0;
        }
        if ((enc_rel64 != NULL) &&
            ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) &&
            ((g_ctx.enc_alive_mask & (uint8_t)(1U << ax)) != 0U) &&
            ((g_ctx.enc_fault_mask & (uint8_t)(1U << ax)) == 0U)) {
            q_rad = enc_counts_to_dh_rad(enc_rel64[ax], ax);
        }
        q_init[ax] = clamp_f32(q_rad, LQR_Q_MIN_DH_RAD[ax], LQR_Q_MAX_DH_RAD[ax]);
        g_ctx.dq_ref_filt[ax] = 0.0f;
        g_ctx.ddq_ref_filt[ax] = 0.0f;
    }

    STM32_DeepLQR_Init(&g_ctx.lqr_st, q_init);
    notch_reset_all_states();

    if (nom_steps != NULL) {
        shaper_prefill_ring(rel_steps);
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.prev_nom_steps[ax] = nom_steps[ax];
            g_ctx.prev_ref_steps[ax] = (double)rel_steps[ax];
        }
        g_ctx.ref_primed = true;
    } else {
        shaper_prefill_ring(NULL);
        g_ctx.ref_primed = false;
    }

    if (enc_rel64 != NULL) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.prev_enc_rel64[ax] = enc_rel64[ax];
        }
        g_ctx.enc_prev_valid = true;
    } else {
        g_ctx.enc_prev_valid = false;
    }
}

/* -------------------------------------------------------------------------- */
/* Public API Implementation                                                  */
/* -------------------------------------------------------------------------- */

void lqr_enc_vib_init(void) {
    (void)memset(&g_ctx, 0, sizeof(g_ctx));

    g_ctx.mode = LQR_MODE_LQR_ENC_VIB;
    g_ctx.lqr_flags = LQR_FLAGS_ALL;
    g_ctx.gain_scale = LQR_DEFAULT_GAIN_SCALE;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.axis_kp_milli[ax] = LQR_AXIS_KP_MILLI_DEF;
        g_ctx.axis_kp_scale[ax] = 1.0f;
    }

    g_ctx.shaper_mode = VIB_MODE_EI;
    g_ctx.vib_flags = VIB_FLAGS_DEFAULT;
    g_ctx.fn1_hz = LQR_VIB_FN1_DEFAULT_HZ;
    g_ctx.zeta1 = LQR_VIB_ZETA1_DEFAULT;
    g_ctx.fn2_hz = LQR_VIB_FN2_DEFAULT_HZ;
    g_ctx.zeta2 = LQR_VIB_ZETA2_DEFAULT;
    g_ctx.notch_q = LQR_VIB_NOTCH_Q_DEFAULT;
    g_ctx.res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
    g_ctx.wcet_us = 0U;

    for (uint32_t b = 0U; b < LQR_GOERTZEL_BINS; ++b) {
        const float w = (LQR_TWO_PI_F * LQR_GOERTZEL_FREQS_HZ[b]) / LQR_FS_HZ_F;
        g_ctx.goertzel_coeff[b] = 2.0f * cosf(w);
    }

    STM32_DeepLQR_Init(&g_ctx.lqr_st, LQR_Q_HOME_DH_RAD);
    shaper_recompute();
    shaper_prefill_ring(NULL);
    notch_recompute_all();
    vib_diag_reset();

    g_ctx.ref_primed = false;
    g_ctx.enc_prev_valid = false;
    g_ctx.last_is_moving = false;
    g_ctx.initialized = true;
}

void lqr_enc_vib_reset_tracking(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    if (origin_steps != NULL) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.origin_steps[ax] = origin_steps[ax];
            g_ctx.prev_nom_steps[ax] = origin_steps[ax];
            g_ctx.prev_ref_steps[ax] = 0.0;
        }
    }

    g_ctx.enc_fault_mask = 0U;
    g_ctx.enc_alive_mask = 0U;
    g_ctx.res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        g_ctx.enc_freeze_ticks[ax] = 0U;
        g_ctx.enc_unmoved_nom_steps[ax] = 0U;
        g_ctx.enc_total_abs_delta[ax] = 0U;
        g_ctx.diag_tau_nm[ax] = 0.0f;
        g_ctx.diag_enc_err_deg[ax] = 0.0f;
        g_ctx.diag_w_trim_deg_s[ax] = 0.0f;
    }

    align_observer_bumpless(NULL, enc_rel64);
    vib_diag_reset();
    g_ctx.last_is_moving = false;
}

void lqr_enc_vib_sync_origin(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                             const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    lqr_enc_vib_reset_tracking(origin_steps, enc_rel64);
}

bool lqr_enc_vib_apply_lqr_config(const lqr_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                  const int64_t enc_rel64[LQR_ENC_VIB_AXES]) {
    if (cfg == NULL) {
        return false;
    }
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    /* Copy packed payload safely to avoid unaligned Cortex-M7 VFP access. */
    lqr_config_wire_t local_cfg;
    (void)memcpy(&local_cfg, cfg, sizeof(local_cfg));

    if (local_cfg.mode > LQR_MODE_LQR_ENC_VIB) {
        return false;
    }
    if (!isfinite(local_cfg.gain_scale) ||
        (local_cfg.gain_scale < LQR_GAIN_SCALE_MIN) ||
        (local_cfg.gain_scale > LQR_GAIN_SCALE_MAX)) {
        return false;
    }
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        if (local_cfg.axis_kp_milli[ax] > LQR_AXIS_KP_MILLI_MAX) {
            return false;
        }
    }

    g_ctx.mode = local_cfg.mode;
    g_ctx.lqr_flags = local_cfg.flags;
    g_ctx.gain_scale = local_cfg.gain_scale;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint16_t kp_m = (local_cfg.axis_kp_milli[ax] == 0U)
            ? LQR_AXIS_KP_MILLI_DEF : local_cfg.axis_kp_milli[ax];
        g_ctx.axis_kp_milli[ax] = kp_m;
        g_ctx.axis_kp_scale[ax] = (float)kp_m * LQR_MILLI_TO_SCALE;
    }

    /* Clear encoder fault latches when closed-loop encoder feedback is enabled. */
    if ((g_ctx.mode >= LQR_MODE_LQR_ENC) && ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U)) {
        g_ctx.enc_fault_mask = 0U;
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.enc_freeze_ticks[ax] = 0U;
            g_ctx.enc_unmoved_nom_steps[ax] = 0U;
        }
        if (!g_ctx.last_is_moving) {
            g_ctx.enc_alive_mask = 0U;
            for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
                g_ctx.enc_total_abs_delta[ax] = 0U;
            }
        }
    }

    if (!g_ctx.last_is_moving) {
        align_observer_bumpless(nom_steps, enc_rel64);
    }

    return true;
}

bool lqr_enc_vib_apply_vib_config(const vib_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES]) {
    if (cfg == NULL) {
        return false;
    }
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    vib_config_wire_t local_cfg;
    (void)memcpy(&local_cfg, cfg, sizeof(local_cfg));

    if (local_cfg.shaper_mode > VIB_MODE_NOTCH) {
        return false;
    }
    if (!isfinite(local_cfg.fn1_hz) ||
        ((local_cfg.fn1_hz != 0.0f) &&
         ((local_cfg.fn1_hz < LQR_VIB_FN_MIN_HZ) || (local_cfg.fn1_hz > LQR_VIB_FN_MAX_HZ)))) {
        return false;
    }
    if (!isfinite(local_cfg.fn2_hz) ||
        ((local_cfg.fn2_hz != 0.0f) &&
         ((local_cfg.fn2_hz < LQR_VIB_FN_MIN_HZ) || (local_cfg.fn2_hz > LQR_VIB_FN_MAX_HZ)))) {
        return false;
    }
    if (!isfinite(local_cfg.zeta1) ||
        (local_cfg.zeta1 < LQR_VIB_ZETA_MIN) ||
        (local_cfg.zeta1 > LQR_VIB_ZETA_MAX)) {
        return false;
    }
    if (!isfinite(local_cfg.zeta2) ||
        (local_cfg.zeta2 < LQR_VIB_ZETA_MIN) ||
        (local_cfg.zeta2 > LQR_VIB_ZETA_MAX)) {
        return false;
    }

    g_ctx.shaper_mode = local_cfg.shaper_mode;
    g_ctx.vib_flags = local_cfg.flags;
    if (local_cfg.fn1_hz > 0.0f) {
        g_ctx.fn1_hz = local_cfg.fn1_hz;
    }
    if (local_cfg.fn2_hz > 0.0f) {
        g_ctx.fn2_hz = local_cfg.fn2_hz;
    }
    g_ctx.zeta1 = local_cfg.zeta1;
    g_ctx.zeta2 = local_cfg.zeta2;

    if (local_cfg.reserved > 0U) {
        g_ctx.notch_q = clamp_f32((float)local_cfg.reserved * LQR_VIB_NOTCH_Q_SCALE,
                                  LQR_VIB_NOTCH_Q_MIN, LQR_VIB_NOTCH_Q_MAX);
    } else {
        g_ctx.notch_q = LQR_VIB_NOTCH_Q_DEFAULT;
    }

    shaper_recompute();
    notch_recompute_all();

    if (nom_steps != NULL) {
        int32_t rel_steps[LQR_ENC_VIB_AXES];
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            rel_steps[ax] = clamp_i64_to_i32((int64_t)nom_steps[ax] - (int64_t)g_ctx.origin_steps[ax]);
            g_ctx.prev_nom_steps[ax] = nom_steps[ax];
            g_ctx.prev_ref_steps[ax] = (double)rel_steps[ax];
            g_ctx.dq_ref_filt[ax] = 0.0f;
            g_ctx.ddq_ref_filt[ax] = 0.0f;
        }
        shaper_prefill_ring(rel_steps);
        g_ctx.ref_primed = true;
    } else {
        g_ctx.ref_primed = false;
    }

    return true;
}

void lqr_enc_vib_step_1khz(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                           const int64_t enc_rel64[LQR_ENC_VIB_AXES],
                           uint8_t enc_overrange,
                           uint8_t motion_permitted,
                           uint8_t is_moving,
                           uint8_t dma_pvt_mode,
                           int64_t out_trim_vel_q46[LQR_ENC_VIB_AXES],
                           uint16_t *out_res_guard_permille) {
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    if (out_trim_vel_q46 != NULL) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            out_trim_vel_q46[ax] = 0LL;
        }
    }
    if (out_res_guard_permille != NULL) {
        *out_res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
    }
    if (nom_steps == NULL) {
        g_ctx.res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
        return;
    }

    const bool permitted = (motion_permitted != 0U);
    const bool moving = (is_moving != 0U);
    g_ctx.last_is_moving = moving;

    /* ---------------------------------------------------------------------- */
    /* 1. Relative Step Reference & Optional Q31 Input Shaper                 */
    /* ---------------------------------------------------------------------- */
    int32_t rel_steps[LQR_ENC_VIB_AXES];
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        rel_steps[ax] = clamp_i64_to_i32((int64_t)nom_steps[ax] - (int64_t)g_ctx.origin_steps[ax]);
    }

    const bool shaper_active =
        (g_ctx.mode == LQR_MODE_LQR_ENC_VIB) &&
        ((g_ctx.lqr_flags & LQR_FLAG_ZVD) != 0U) &&
        ((g_ctx.vib_flags & VIB_FLAG_SHAPER) != 0U) &&
        (g_ctx.shaper_mode >= VIB_MODE_ZV) &&
        (g_ctx.shaper_mode <= VIB_MODE_2MODE);

    if (!g_ctx.ref_primed) {
        shaper_prefill_ring(rel_steps);
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.prev_nom_steps[ax] = nom_steps[ax];
            g_ctx.prev_ref_steps[ax] = (double)rel_steps[ax];
            g_ctx.dq_ref_filt[ax] = 0.0f;
            g_ctx.ddq_ref_filt[ax] = 0.0f;
        }
        g_ctx.ref_primed = true;
    } else {
        shaper_push_sample(rel_steps);
    }

    float q_ref[LQR_ENC_VIB_AXES];
    float dq_ref[LQR_ENC_VIB_AXES];
    float ddq_ref[LQR_ENC_VIB_AXES];
    float dq_nom_steps_ms[LQR_ENC_VIB_AXES];
    uint32_t abs_nom_step_delta[LQR_ENC_VIB_AXES];

    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const double ref_steps = shaper_active ? shaper_eval_axis(ax) : (double)rel_steps[ax];
        const double d_ref_steps = ref_steps - g_ctx.prev_ref_steps[ax];
        const double rad_per_step = LQR_TWO_PI_D /
            ((double)LQR_MOTOR_STEPS_PER_REV * (double)LQR_GEAR_RATIO[ax]);

        const int64_t nom_diff = (int64_t)nom_steps[ax] - (int64_t)g_ctx.prev_nom_steps[ax];
        const uint64_t abs_nom_diff = (nom_diff < 0LL)
            ? (uint64_t)(-(nom_diff + 1LL)) + 1ULL
            : (uint64_t)nom_diff;
        abs_nom_step_delta[ax] = (abs_nom_diff > (uint64_t)UINT32_MAX)
            ? UINT32_MAX : (uint32_t)abs_nom_diff;
        dq_nom_steps_ms[ax] = (float)abs_nom_step_delta[ax];
        g_ctx.prev_nom_steps[ax] = nom_steps[ax];
        g_ctx.prev_ref_steps[ax] = ref_steps;

        const float q_raw = steps_to_dh_rad(ref_steps, ax);
        q_ref[ax] = clamp_f32(q_raw, LQR_Q_MIN_DH_RAD[ax], LQR_Q_MAX_DH_RAD[ax]);

        const float dq_raw = (float)(d_ref_steps * rad_per_step) / LQR_TS_S;
        const float prev_dq = g_ctx.dq_ref_filt[ax];
        float dq_next = prev_dq + (LQR_REF_DQ_LPF_ALPHA * (dq_raw - prev_dq));
        dq_next = clamp_f32(sanitize_f32(dq_next), -LQR_OMEGA_MAX_STM32[ax], LQR_OMEGA_MAX_STM32[ax]);
        g_ctx.dq_ref_filt[ax] = dq_next;
        dq_ref[ax] = dq_next;

        const float ddq_raw = (dq_next - prev_dq) / LQR_TS_S;
        float ddq_next = g_ctx.ddq_ref_filt[ax] +
            (LQR_REF_DDQ_LPF_ALPHA * (ddq_raw - g_ctx.ddq_ref_filt[ax]));
        ddq_next = clamp_f32(sanitize_f32(ddq_next), -LQR_ALPHA_MAX_STM32[ax], LQR_ALPHA_MAX_STM32[ax]);
        g_ctx.ddq_ref_filt[ax] = ddq_next;
        ddq_ref[ax] = ddq_next;
    }

    /* ---------------------------------------------------------------------- */
    /* 2. 64-Bit Unwrapped Encoder Conversion & Fault Detection / Fallback    */
    /* ---------------------------------------------------------------------- */
    float q_meas_enc[LQR_ENC_VIB_AXES];
    float q_meas[LQR_ENC_VIB_AXES];
    bool axis_enc_alive[LQR_ENC_VIB_AXES];

    if (enc_overrange != 0U) {
        g_ctx.enc_fault_mask |= LQR_ALL_AXES_MASK;
    }

    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        const uint8_t ax_bit = (uint8_t)(1U << ax);
        bool fault_now = ((g_ctx.enc_fault_mask & ax_bit) != 0U);

        if (enc_rel64 == NULL) {
            q_meas_enc[ax] = q_ref[ax];
            fault_now = true;
        } else {
            const int64_t cur_enc = enc_rel64[ax];
            int64_t enc_delta = 0LL;

            if (g_ctx.enc_prev_valid) {
                const int64_t prev_enc = g_ctx.prev_enc_rel64[ax];
                if (((prev_enc < 0LL) && (cur_enc > (INT64_MAX + prev_enc))) ||
                    ((prev_enc > 0LL) && (cur_enc < (INT64_MIN + prev_enc)))) {
                    fault_now = true;
                } else {
                    enc_delta = cur_enc - prev_enc;
                    if ((enc_delta > LQR_ENC_MAX_JUMP_COUNTS) ||
                        (enc_delta < -LQR_ENC_MAX_JUMP_COUNTS)) {
                        fault_now = true;
                    }
                }
            }
            g_ctx.prev_enc_rel64[ax] = cur_enc;

            /* Track live encoder proof (requires >= 2 quadrature counts since HOME/reset) */
            if (!fault_now && g_ctx.enc_prev_valid && (enc_delta != 0LL)) {
                const uint64_t abs_ed = (enc_delta < 0LL)
                    ? (uint64_t)(-(enc_delta + 1LL)) + 1ULL
                    : (uint64_t)enc_delta;
                const uint64_t total_ed = (uint64_t)g_ctx.enc_total_abs_delta[ax] + abs_ed;
                g_ctx.enc_total_abs_delta[ax] = (total_ed > (uint64_t)UINT32_MAX)
                    ? UINT32_MAX : (uint32_t)total_ed;
                if (g_ctx.enc_total_abs_delta[ax] >= LQR_ENC_ALIVE_MIN_COUNTS) {
                    g_ctx.enc_alive_mask |= ax_bit;
                }
            }

            /* Dual-layer stall/disconnect detector:
             *  (1) Speed-independent distance accumulator (enc_unmoved_nom_steps >= 25 steps)
             *      catches disconnected encoders even on very slow K1/K6 strokes.
             *  (2) Fast tick-based freeze detector (>= 0.5 steps/ms for 25 ms).
             */
            if (enc_delta != 0LL) {
                g_ctx.enc_unmoved_nom_steps[ax] = 0U;
                g_ctx.enc_freeze_ticks[ax] = 0U;
            } else if (moving) {
                if (abs_nom_step_delta[ax] > 0U) {
                    const uint64_t unm = (uint64_t)g_ctx.enc_unmoved_nom_steps[ax] +
                                         (uint64_t)abs_nom_step_delta[ax];
                    g_ctx.enc_unmoved_nom_steps[ax] = (unm > (uint64_t)UINT32_MAX)
                        ? UINT32_MAX : (uint32_t)unm;
                    if (g_ctx.enc_unmoved_nom_steps[ax] >= LQR_ENC_UNMOVED_LIMIT_STEPS) {
                        fault_now = true;
                    }
                }
                if (dq_nom_steps_ms[ax] >= LQR_ENC_FREEZE_MIN_STEPS_MS) {
                    if (g_ctx.enc_freeze_ticks[ax] < UINT16_MAX) {
                        g_ctx.enc_freeze_ticks[ax]++;
                    }
                    if (g_ctx.enc_freeze_ticks[ax] >= LQR_ENC_FREEZE_TICKS_LIMIT) {
                        fault_now = true;
                    }
                }
            } else {
                g_ctx.enc_freeze_ticks[ax] = 0U;
            }

            q_meas_enc[ax] = enc_counts_to_dh_rad(cur_enc, ax);
            if (!isfinite(q_meas_enc[ax])) {
                q_meas_enc[ax] = q_ref[ax];
                fault_now = true;
            }
        }

        if (fault_now) {
            g_ctx.enc_fault_mask |= ax_bit;
            g_ctx.enc_alive_mask &= (uint8_t)(~ax_bit);
            g_ctx.lqr_st.d_hat_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_nm[ax], LQR_ENC_FAULT_DECAY);
            g_ctx.lqr_st.d_hat_sag_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_sag_nm[ax], LQR_ENC_FAULT_DECAY);
            g_ctx.lqr_st.z_int[ax] = decay_to_zero_f32(g_ctx.lqr_st.z_int[ax], LQR_IDLE_INT_DECAY);
        }
        axis_enc_alive[ax] = (!fault_now) && ((g_ctx.enc_alive_mask & ax_bit) != 0U);

        const bool use_enc_fb =
            axis_enc_alive[ax] &&
            (enc_rel64 != NULL) &&
            ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) &&
            (g_ctx.mode >= LQR_MODE_LQR_ENC);

        q_meas[ax] = use_enc_fb ? q_meas_enc[ax] : q_ref[ax];

        g_ctx.diag_enc_err_deg[ax] = (axis_enc_alive[ax] && (enc_rel64 != NULL))
            ? sanitize_f32((q_ref[ax] - q_meas_enc[ax]) * LQR_RAD_TO_DEG_F)
            : 0.0f;
    }

    if (enc_rel64 != NULL) {
        g_ctx.enc_prev_valid = true;
    }

    /* Update vibration RMS & Goertzel peak frequency every 1 kHz tick */
    vib_diag_update(g_ctx.diag_enc_err_deg);

    /* ---------------------------------------------------------------------- */
    /* 3. Mode OFF Fast Bypass (Keep Diagnostics Live, Output Exact Zero)     */
    /* ---------------------------------------------------------------------- */
    if (g_ctx.mode == LQR_MODE_OFF) {
        for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
            g_ctx.lqr_st.q_hat[ax] = q_ref[ax];
            g_ctx.lqr_st.dq_hat[ax] = dq_ref[ax];
            g_ctx.lqr_st.dq_prev[ax] = dq_ref[ax];
            g_ctx.lqr_st.acc_filt[ax] = 0.0f;
            g_ctx.lqr_st.ev_filt[ax] = 0.0f;
            g_ctx.lqr_st.z_int[ax] = decay_to_zero_f32(g_ctx.lqr_st.z_int[ax], LQR_IDLE_INT_DECAY);
            g_ctx.lqr_st.d_hat_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_nm[ax], LQR_ENC_FAULT_DECAY);
            g_ctx.lqr_st.d_hat_sag_nm[ax] = decay_to_zero_f32(g_ctx.lqr_st.d_hat_sag_nm[ax], LQR_ENC_FAULT_DECAY);
            g_ctx.lqr_st.tau_prev_nm[ax] = LQR_G_HOME_NM[ax];
            g_ctx.diag_tau_nm[ax] = 0.0f;
            g_ctx.diag_w_trim_deg_s[ax] = 0.0f;
        }
        g_ctx.lqr_st.tick_count++;
        notch_reset_all_states();
        g_ctx.res_guard_permille = LQR_CAMPBELL_PERMILLE_MAX;
        return;
    }

    /* ---------------------------------------------------------------------- */
    /* 4. Deep-LQR v6 Control Law (Observer, MLP, M6/G6, DOB, Torsion, LQR)   */
    /* ---------------------------------------------------------------------- */
    stm32_deep_lqr_state_t *const st = &g_ctx.lqr_st;
    float sig[LQR_ENC_VIB_AXES];
    float x30[30];

    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        float s_sched = fabsf(dq_ref[i]) / LQR_OMEGA_SCHED_RAD_S[i];
        if (s_sched > 1.0f) {
            s_sched = 1.0f;
        }
        sig[i] = s_sched;

        const float al = ((1.0f - s_sched) * LQR_OBS_ALPHA_LOW[i]) + (s_sched * LQR_OBS_ALPHA_HIGH[i]);
        const float be = ((1.0f - s_sched) * LQR_OBS_BETA_LOW[i]) + (s_sched * LQR_OBS_BETA_HIGH[i]);

        const float q_pred = st->q_hat[i] + (st->dq_hat[i] * LQR_TS_S) +
            (0.5f * ddq_ref[i] * (LQR_TS_S * LQR_TS_S));
        const float dq_pred = st->dq_hat[i] + (ddq_ref[i] * LQR_TS_S);
        const float innov = q_meas[i] - q_pred;

        st->q_hat[i] = q_pred + (al * innov);
        st->dq_hat[i] = dq_pred + ((be / LQR_TS_S) * innov);
        if (!isfinite(st->q_hat[i]) || !isfinite(st->dq_hat[i])) {
            st->q_hat[i] = q_ref[i];
            st->dq_hat[i] = 0.0f;
        }

        const float wn_i = dq_ref[i] / LQR_OMEGA_MAX_STM32[i];
        x30[i]        = cosf(st->q_hat[i]);
        x30[6U + i]   = sinf(st->q_hat[i]);
        x30[12U + i]  = wn_i;
        x30[18U + i]  = ddq_ref[i] / LQR_ALPHA_MAX_STM32[i];
        x30[24U + i]  = wn_i * fabsf(wn_i);
    }

    /* Tier 2: 30->96->96->6 SiLU Residual MLP (gated by LQR_FLAG_MLP) */
    float tau_nn[LQR_ENC_VIB_AXES];
    if ((g_ctx.lqr_flags & LQR_FLAG_MLP) != 0U) {
        float h1[96];
        for (uint32_t r = 0U; r < 96U; ++r) {
            float acc = LQR_NN_B1[r];
            for (uint32_t c = 0U; c < 30U; ++c) {
                acc += LQR_NN_W1[r][c] * x30[c];
            }
            h1[r] = lqr_silu_f(acc);
        }
        float h2[96];
        for (uint32_t r = 0U; r < 96U; ++r) {
            float acc = LQR_NN_B2[r];
            for (uint32_t c = 0U; c < 96U; ++c) {
                acc += LQR_NN_W2[r][c] * h1[c];
            }
            h2[r] = lqr_silu_f(acc);
        }
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            float acc = LQR_NN_B3[i];
            for (uint32_t c = 0U; c < 96U; ++c) {
                acc += LQR_NN_W3[i][c] * h2[c];
            }
            tau_nn[i] = sanitize_f32(LQR_NN_RES_CAP[i] * tanhf(acc));
        }
    } else {
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            tau_nn[i] = 0.0f;
        }
    }

    /* Tier 1: 24-basis M6(q_hat) and 21-basis G6(q_hat) / G6_ref(q_ref) */
    const float q2 = st->q_hat[1];
    const float q3 = st->q_hat[2];
    const float q4 = st->q_hat[3];
    const float q5 = st->q_hat[4];
    const float q23 = q2 + q3;
    const float q235 = q23 + q5;
    const float c2 = cosf(q2);
    const float s2 = sinf(q2);
    const float c3 = cosf(q3);
    const float s3 = sinf(q3);
    const float c23 = cosf(q23);
    const float s23 = sinf(q23);
    const float c4 = cosf(q4);
    const float s4 = sinf(q4);
    const float c5 = cosf(q5);
    const float s5 = sinf(q5);
    const float c235 = cosf(q235);
    const float s235 = sinf(q235);

    const float p24[24] = {
        1.0f, c2, s2, c3, s3, c23, s23,
        cosf(2.0f * q2), sinf(2.0f * q2), cosf(2.0f * q23), sinf(2.0f * q23),
        cosf((2.0f * q2) + q3), sinf((2.0f * q2) + q3),
        cosf(q2 + (2.0f * q3)), sinf(q2 + (2.0f * q3)),
        c4, s4, cosf(2.0f * q4), c5, s5, c235, s235, c3 * c5, c4 * s5
    };
    const float p21_hat[21] = {
        1.0f, c2, s2, c3, s3, c23, s23,
        c23 * c4, c23 * s4, s23 * c4, s23 * s4,
        c235, s235,
        c23 * c4 * s5, s23 * c4 * s5, c23 * s4 * s5, s23 * s4 * s5,
        s4 * s5, c4 * s5, c5 * c23, c5 * s23
    };

    float m6[LQR_ENC_VIB_AXES][LQR_ENC_VIB_AXES];
    for (uint32_t u = 0U; u < 21U; ++u) {
        float val = 0.0f;
        for (uint32_t b = 0U; b < 24U; ++b) {
            val += p24[b] * LQR_M21_FIT[b][u];
        }
        const uint8_t r = LQR_TRIU_R[u];
        const uint8_t c = LQR_TRIU_C[u];
        m6[r][c] = val;
        m6[c][r] = val;
    }
    for (uint32_t d = 0U; d < LQR_ENC_VIB_AXES; ++d) {
        if (m6[d][d] < LQR_M_DIAG_FLOOR_KGM2) {
            m6[d][d] = LQR_M_DIAG_FLOOR_KGM2;
        }
    }

    float g6[LQR_ENC_VIB_AXES];
    float g6_ref[LQR_ENC_VIB_AXES];
    {
        const float qr2 = q_ref[1];
        const float qr3 = q_ref[2];
        const float qr4 = q_ref[3];
        const float qr5 = q_ref[4];
        const float qr23 = qr2 + qr3;
        const float qr235 = qr23 + qr5;
        const float cr2 = cosf(qr2);
        const float sr2 = sinf(qr2);
        const float cr3 = cosf(qr3);
        const float sr3 = sinf(qr3);
        const float cr23 = cosf(qr23);
        const float sr23 = sinf(qr23);
        const float cr4 = cosf(qr4);
        const float sr4 = sinf(qr4);
        const float cr5 = cosf(qr5);
        const float sr5 = sinf(qr5);
        const float cr235 = cosf(qr235);
        const float sr235 = sinf(qr235);
        const float p21_ref[21] = {
            1.0f, cr2, sr2, cr3, sr3, cr23, sr23,
            cr23 * cr4, cr23 * sr4, sr23 * cr4, sr23 * sr4,
            cr235, sr235,
            cr23 * cr4 * sr5, sr23 * cr4 * sr5, cr23 * sr4 * sr5, sr23 * sr4 * sr5,
            sr4 * sr5, cr4 * sr5, cr5 * cr23, cr5 * sr23
        };
        for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
            float g_i = 0.0f;
            float gr_i = 0.0f;
            for (uint32_t b = 0U; b < 21U; ++b) {
                g_i  += p21_hat[b] * LQR_G_FIT[b][i];
                gr_i += p21_ref[b] * LQR_G_FIT[b][i];
            }
            g6[i] = g_i;
            g6_ref[i] = gr_i;
        }
    }

    /* Acceleration filter & Disturbance Observer (DOB) */
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        const float acc_raw = (st->dq_hat[i] - st->dq_prev[i]) / LQR_TS_S;
        st->dq_prev[i] = st->dq_hat[i];
        st->acc_filt[i] += LQR_ACC_FILT_ALPHA * (acc_raw - st->acc_filt[i]);
        if (!isfinite(st->acc_filt[i])) {
            st->acc_filt[i] = 0.0f;
        }
    }

    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        if ((st->tick_count > LQR_DOB_START_TICK) && axis_enc_alive[i] &&
            ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) && permitted) {
            float m_ddq_nom = 0.0f;
            for (uint32_t j = 0U; j < LQR_ENC_VIB_AXES; ++j) {
                m_ddq_nom += m6[i][j] * ddq_ref[j];
            }
            const float m_fb_i = fminf(m6[i][i], LQR_M_KD_CAP_KGM2[i]);
            const float v_norm = st->dq_hat[i] / LQR_STRIBECK_VS_RAD_S;
            const float strib_e = LQR_STRIBECK_SCALE * LQR_STRIBECK_PEAK_NM[i] *
                expf(-(v_norm * v_norm));
            const float tau_mod = m_ddq_nom +
                (m_fb_i * (st->acc_filt[i] - ddq_ref[i])) +
                g6[i] +
                (LQR_DAMPING_NMS_RAD[i] * st->dq_hat[i]) +
                ((LQR_FRICTION_NM[i] + strib_e) * tanhf(st->dq_hat[i] * LQR_FRIC_TANH_DOB_GAIN)) +
                tau_nn[i];
            const float dob_lim = LQR_DOB_TAU_LIMIT_FRAC * LQR_TAU_LIMIT_NM[i];
            float d_new = st->d_hat_nm[i] +
                (LQR_DOB_GAMMA[i] * ((st->tau_prev_nm[i] - tau_mod) - st->d_hat_nm[i]));
            d_new = clamp_f32(sanitize_f32(d_new), -dob_lim, dob_lim);
            st->d_hat_nm[i] = d_new;
            st->d_hat_sag_nm[i] += LQR_DOB_SAG_ALPHA * (d_new - st->d_hat_sag_nm[i]);
            if (!isfinite(st->d_hat_sag_nm[i])) {
                st->d_hat_sag_nm[i] = 0.0f;
            }
        } else {
            st->d_hat_nm[i] = decay_to_zero_f32(st->d_hat_nm[i], LQR_ENC_FAULT_DECAY);
            st->d_hat_sag_nm[i] = decay_to_zero_f32(st->d_hat_sag_nm[i], LQR_ENC_FAULT_DECAY);
        }
    }
    st->tick_count++;

    /* Torsion Lead, Backlash Lead, Preview & Gain-Scheduled LQR terms */
    float v_ff[LQR_ENC_VIB_AXES];
    float v_kp[LQR_ENC_VIB_AXES];
    float v_ki[LQR_ENC_VIB_AXES];
    float v_kd[LQR_ENC_VIB_AXES];
    float ep_arr[LQR_ENC_VIB_AXES];
    float zc_arr[LQR_ENC_VIB_AXES];
    float kp_eff_arr[LQR_ENC_VIB_AXES];

    const bool en_torsion  = ((g_ctx.lqr_flags & LQR_FLAG_TORSION) != 0U);
    const bool en_backlash = ((g_ctx.lqr_flags & LQR_FLAG_BACKLASH) != 0U);
    const bool en_preview  = ((g_ctx.lqr_flags & LQR_FLAG_PREVIEW) != 0U);

    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        float m_ddq = 0.0f;
        for (uint32_t j = 0U; j < LQR_ENC_VIB_AXES; ++j) {
            m_ddq += m6[i][j] * ddq_ref[j];
        }

        float q_tors_lead = 0.0f;
        if (en_torsion && (i < LQR_GEARED_AXES_COUNT)) {
            const float tau_link_ref = m_ddq -
                (LQR_J_ROTOR_REFL_KGM2[i] * ddq_ref[i]) +
                g6_ref[i] + tau_nn[i] +
                (LQR_DOB_SAG_TORSION_WEIGHT * st->d_hat_sag_nm[i]);
            float dz_now = fabsf(tau_link_ref) / LQR_GEARBOX_KS_NM_RAD[i];
            float dz_hom = fabsf(LQR_G_HOME_NM[i]) / LQR_GEARBOX_KS_NM_RAD[i];
            if (i == 2U) {
                for (uint32_t it = 0U; it < LQR_J3_TORSION_ITERS; ++it) {
                    const float r1 = dz_now / LQR_J3_TORSION_REF_RAD;
                    const float r1_2 = ((r1 * r1) < 1.0f) ? (r1 * r1) : 1.0f;
                    dz_now = fabsf(tau_link_ref) /
                        (LQR_GEARBOX_KS_NM_RAD[2] * (1.0f + (LQR_J3_TORSION_STIFF_K * r1_2)));

                    const float r0 = dz_hom / LQR_J3_TORSION_REF_RAD;
                    const float r0_2 = ((r0 * r0) < 1.0f) ? (r0 * r0) : 1.0f;
                    dz_hom = fabsf(LQR_G_HOME_NM[2]) /
                        (LQR_GEARBOX_KS_NM_RAD[2] * (1.0f + (LQR_J3_TORSION_STIFF_K * r0_2)));
                }
            }
            const float s_now = ((tau_link_ref >= 0.0f) ? 1.0f : -1.0f) * dz_now;
            const float s_hom = ((LQR_G_HOME_NM[i] >= 0.0f) ? 1.0f : -1.0f) * dz_hom;
            q_tors_lead = LQR_COMP_TORSION_GAIN[i] * (s_now - s_hom);
        }

        const float q_bl_lead = (en_backlash && (i < LQR_GEARED_AXES_COUNT))
            ? (LQR_COMP_BACKLASH_GAIN[i] * LQR_BACKLASH_HALF_RAD[i] *
               tanhf(LQR_BACKLASH_TANH_GAIN * dq_ref[i]))
            : 0.0f;

        const float s_sched = sig[i];
        const float axis_scale = g_ctx.axis_kp_scale[i];
        const float kp_base = ((1.0f - s_sched) * LQR_KP_LOW[i]) + (s_sched * LQR_KP_HIGH[i]);
        const float kd_base = ((1.0f - s_sched) * LQR_KD_LOW[i]) + (s_sched * LQR_KD_HIGH[i]);
        const float ki_base = ((1.0f - s_sched) * LQR_KI_LOW[i]) + (s_sched * LQR_KI_HIGH[i]);

        const float kp_eff = kp_base * g_ctx.gain_scale * axis_scale;
        const float kd_eff = kd_base * g_ctx.gain_scale * sqrtf(axis_scale);
        const float ki_eff = ki_base * g_ctx.gain_scale * axis_scale;
        kp_eff_arr[i] = kp_eff;

        const float ep = (q_ref[i] + q_tors_lead + q_bl_lead) - st->q_hat[i];
        const float ev = dq_ref[i] - st->dq_hat[i];
        st->ev_filt[i] += LQR_KD_LPF_ALPHA[i] * (ev - st->ev_filt[i]);
        if (!isfinite(st->ev_filt[i])) {
            st->ev_filt[i] = 0.0f;
        }

        const float m_kp_cap_i = fminf(m6[i][i], LQR_M_KP_CAP_KGM2[i]);
        const float denom_ki_i = m_kp_cap_i * ki_eff;
        float z_lim_i = (denom_ki_i > 1.0f)
            ? ((LQR_DOB_TAU_LIMIT_FRAC * LQR_TAU_LIMIT_NM[i]) / denom_ki_i)
            : LQR_INT_CLAMP_RAD_S;
        if (z_lim_i > LQR_INT_CLAMP_RAD_S) {
            z_lim_i = LQR_INT_CLAMP_RAD_S;
        }
        float zc = st->z_int[i] + (ep * LQR_TS_S);
        zc = clamp_f32(sanitize_f32(zc), -z_lim_i, z_lim_i);

        float v_prev = 0.0f;
        if (en_preview) {
            const float ts2 = LQR_TS_S * LQR_TS_S;
            const float q1 = q_ref[i] + (dq_ref[i] * LQR_TS_S) + (0.5f * ddq_ref[i] * ts2);
            const float q2_n = q_ref[i] + (2.0f * dq_ref[i] * LQR_TS_S) + (2.0f * ddq_ref[i] * ts2);
            v_prev = (LQR_PREVIEW_K1[i] * ((((q1 - q_ref[i]) / LQR_TS_S) - dq_ref[i]) / LQR_TS_S)) +
                     (LQR_PREVIEW_K2[i] * ((q2_n - (2.0f * q1) + q_ref[i]) / ts2));
        }

        ep_arr[i] = ep;
        zc_arr[i] = zc;
        v_ff[i]   = (LQR_KA_FF_SCALE[i] * ddq_ref[i]) + v_prev;
        v_kp[i]   = kp_eff * ep;
        v_ki[i]   = ki_eff * zc;
        v_kd[i]   = kd_eff * st->ev_filt[i];
    }

    /* Torque command, Back-EMF clamp, conditional anti-windup, and velocity trim */
    const bool closed_loop_mode =
        (g_ctx.mode == LQR_MODE_LQR_ENC) || (g_ctx.mode == LQR_MODE_LQR_ENC_VIB);
    const bool trim_enabled_global = permitted && moving && closed_loop_mode;

    float w_trim_rad_s[LQR_ENC_VIB_AXES];
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        float m_vff = 0.0f;
        for (uint32_t j = 0U; j < LQR_ENC_VIB_AXES; ++j) {
            m_vff += m6[i][j] * v_ff[j];
        }
        const float m_kp_i = fminf(m6[i][i], LQR_M_KP_CAP_KGM2[i]);
        const float m_fb_i = fminf(m6[i][i], LQR_M_KD_CAP_KGM2[i]);

        const float v_fric_cmd = dq_ref[i] + (LQR_FRIC_EP_FEED_GAIN * ep_arr[i]);
        const float vf_norm = v_fric_cmd / LQR_STRIBECK_VS_RAD_S;
        const float strib_ff = LQR_STRIBECK_SCALE * LQR_STRIBECK_PEAK_NM[i] *
            expf(-(vf_norm * vf_norm));

        const float tau_raw = m_vff +
            (m_kp_i * (v_kp[i] + v_ki[i])) +
            (m_fb_i * v_kd[i]) +
            g6[i] +
            (LQR_DAMPING_NMS_RAD[i] * dq_ref[i]) +
            ((LQR_FRICTION_NM[i] + strib_ff) * tanhf(v_fric_cmd * LQR_FRIC_TANH_CMD_GAIN)) +
            tau_nn[i] +
            st->d_hat_nm[i];

        const float wr = fabsf(st->dq_hat[i]) / LQR_OMEGA_SAFE_45V[i];
        float bemf = LQR_BEMF_OFFSET - (LQR_BEMF_SLOPE * (wr * sqrtf(wr + LQR_BEMF_EPS)));
        bemf = clamp_f32(bemf, LQR_BEMF_MIN, LQR_BEMF_MAX);
        const float tlim = LQR_TAU_LIMIT_NM[i] * bemf;

        if (trim_enabled_global && axis_enc_alive[i] && ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U)) {
            if ((fabsf(tau_raw) < tlim) || ((tau_raw * ep_arr[i]) < 0.0f)) {
                st->z_int[i] = zc_arr[i];
            }
        } else {
            st->z_int[i] = decay_to_zero_f32(st->z_int[i], LQR_IDLE_INT_DECAY);
        }

        const float tau_cmd = clamp_f32(sanitize_f32(tau_raw), -tlim, tlim);
        st->tau_prev_nm[i] = tau_cmd;
        g_ctx.diag_tau_nm[i] = tau_cmd;

        if (!axis_enc_alive[i] || ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) == 0U)) {
            w_trim_rad_s[i] = 0.0f;
        } else {
            const float dob_vel_comp = st->d_hat_nm[i] / fmaxf(m_fb_i * LQR_DOB_VEL_K, LQR_DOB_VEL_MIN_DENOM);
            float w_trim = (LQR_TRIM_KP_GAIN * sqrtf(fmaxf(kp_eff_arr[i], 0.0f)) * ep_arr[i]) +
                           (LQR_TRIM_EV_GAIN * st->ev_filt[i]) +
                           (LQR_TRIM_ZINT_GAIN * st->z_int[i]) +
                           dob_vel_comp;
            const float max_trim = LQR_TRIM_OMEGA_FRAC * LQR_OMEGA_MAX_STM32[i];
            w_trim_rad_s[i] = clamp_f32(sanitize_f32(w_trim), -max_trim, max_trim);
        }
    }

    /* ---------------------------------------------------------------------- */
    /* 5. Biquad Notch Filters on K1 / K2 / K3                                */
    /* ---------------------------------------------------------------------- */
    const bool notch_active =
        (g_ctx.mode == LQR_MODE_LQR_ENC_VIB) &&
        (((g_ctx.lqr_flags & LQR_FLAG_NOTCH) != 0U) || (g_ctx.shaper_mode == VIB_MODE_NOTCH)) &&
        ((g_ctx.vib_flags & VIB_FLAG_NOTCH) != 0U);

    if (notch_active && trim_enabled_global) {
        w_trim_rad_s[0] = biquad_step(&g_ctx.notch_k1, w_trim_rad_s[0]);
        w_trim_rad_s[1] = biquad_step(&g_ctx.notch_k2_s1, w_trim_rad_s[1]);
        w_trim_rad_s[2] = biquad_step(&g_ctx.notch_k3_s3,
                                      biquad_step(&g_ctx.notch_k3_s2,
                                                  biquad_step(&g_ctx.notch_k3_s1, w_trim_rad_s[2])));
        for (uint32_t i = 0U; i < LQR_CAMPBELL_STRUCT_AXES; ++i) {
            const float max_trim = LQR_TRIM_OMEGA_FRAC * LQR_OMEGA_MAX_STM32[i];
            w_trim_rad_s[i] = clamp_f32(sanitize_f32(w_trim_rad_s[i]), -max_trim, max_trim);
        }
    } else {
        notch_reset_all_states();
    }

    /* ---------------------------------------------------------------------- */
    /* 6. Campbell Anti-Resonance Speed Guard                                 */
    /* ---------------------------------------------------------------------- */
    const bool res_guard_active =
        (g_ctx.mode == LQR_MODE_LQR_ENC_VIB) &&
        ((g_ctx.lqr_flags & LQR_FLAG_RES_GUARD) != 0U) &&
        ((g_ctx.vib_flags & VIB_FLAG_RES_GUARD) != 0U) &&
        moving && permitted;

    const uint16_t res_permille = res_guard_active
        ? campbell_compute_permille(dq_ref)
        : LQR_CAMPBELL_PERMILLE_MAX;
    g_ctx.res_guard_permille = res_permille;
    if (out_res_guard_permille != NULL) {
        *out_res_guard_permille = res_permille;
    }

    /* ---------------------------------------------------------------------- */
    /* 7. Safe Q46 Velocity Trim Output & Telemetry Update                    */
    /* ---------------------------------------------------------------------- */
    for (uint32_t i = 0U; i < LQR_ENC_VIB_AXES; ++i) {
        if (trim_enabled_global && axis_enc_alive[i] &&
            ((g_ctx.lqr_flags & LQR_FLAG_ENC_FB) != 0U) && isfinite(w_trim_rad_s[i])) {
            const float steps_per_rad = (LQR_MOTOR_STEPS_PER_REV * LQR_GEAR_RATIO[i]) / LQR_TWO_PI_F;
            const float axis_cap_hz = ((dma_pvt_mode != 0U) && (i < LQR_PVT_PRIMARY_AXES))
                ? LQR_STEP_LIMIT_PVT_HZ : LQR_STEP_LIMIT_STD_HZ;
            const float trim_cap_hz = fminf(LQR_TRIM_AXIS_CAP_FRAC * axis_cap_hz, LQR_TRIM_MAX_STEP_HZ);

            float w_steps_s = w_trim_rad_s[i] * steps_per_rad;
            w_steps_s = clamp_f32(sanitize_f32(w_steps_s), -trim_cap_hz, trim_cap_hz);

            g_ctx.diag_w_trim_deg_s[i] = sanitize_f32((w_steps_s / steps_per_rad) * LQR_RAD_TO_DEG_F);
            if (out_trim_vel_q46 != NULL) {
                out_trim_vel_q46[i] = (int64_t)((double)w_steps_s * LQR_Q46_PER_STEP_S);
            }
        } else {
            g_ctx.diag_w_trim_deg_s[i] = 0.0f;
            if (out_trim_vel_q46 != NULL) {
                out_trim_vel_q46[i] = 0LL;
            }
        }
    }
}

void lqr_enc_vib_set_wcet_us(uint16_t wcet_us) {
    g_ctx.wcet_us = wcet_us;
}

void lqr_enc_vib_get_lqr_diag(lqr_diag_wire_t *out) {
    if (out == NULL) {
        return;
    }
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    lqr_diag_wire_t tmp;
    tmp.mode = g_ctx.mode;
    tmp.flags = g_ctx.lqr_flags;
    tmp.wcet_us = g_ctx.wcet_us;
    tmp.tick_count = g_ctx.lqr_st.tick_count;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        tmp.tau_nm[ax]       = sanitize_f32(g_ctx.diag_tau_nm[ax]);
        tmp.d_hat_nm[ax]     = sanitize_f32(g_ctx.lqr_st.d_hat_nm[ax]);
        tmp.enc_err_deg[ax]  = sanitize_f32(g_ctx.diag_enc_err_deg[ax]);
        tmp.w_trim_deg_s[ax] = sanitize_f32(g_ctx.diag_w_trim_deg_s[ax]);
        tmp.vib_rms_deg[ax]  = sanitize_f32(g_ctx.diag_vib_rms_deg[ax]);
    }
    (void)memcpy(out, &tmp, sizeof(tmp));
}

void lqr_enc_vib_get_vib_diag(vib_diag_wire_t *out) {
    if (out == NULL) {
        return;
    }
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }

    vib_diag_wire_t tmp;
    tmp.shaper_mode = g_ctx.shaper_mode;
    tmp.flags = g_ctx.vib_flags;
    tmp.reserved = g_ctx.res_guard_permille;
    tmp.sample_count = g_ctx.vib_sample_count;
    for (uint32_t ax = 0U; ax < LQR_ENC_VIB_AXES; ++ax) {
        tmp.vib_rms_deg[ax]  = sanitize_f32(g_ctx.diag_vib_rms_deg[ax]);
        tmp.peak_freq_hz[ax] = sanitize_f32(g_ctx.diag_peak_freq_hz[ax]);
    }
    (void)memcpy(out, &tmp, sizeof(tmp));
}

uint8_t lqr_enc_vib_get_mode(void) {
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }
    return g_ctx.mode;
}

uint8_t lqr_enc_vib_get_enc_fault_mask(void) {
    if (!g_ctx.initialized) {
        lqr_enc_vib_init();
    }
    return g_ctx.enc_fault_mask;
}
