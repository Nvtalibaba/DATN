/**
 * @file lqr_enc_vib.h
 * @brief Modular 1 kHz Deep-LQR v6 Encoder Closed-Loop & Vibration Suppression Module
 *
 * Pure hardware-independent C11 control module for the 6-DOF STM32H723ZGT6
 * calligraphy robot controller:
 *  - 64-bit unwrapped encoder feedback with jump/freeze/overrange fault latching
 *  - Physics-informed 5-tier Deep-LQR v6 (Alpha-Beta observer, 30->96->96->6 SiLU MLP,
 *    24-basis M6(q), 21-basis G6(q), Disturbance Observer, nonlinear torsion & backlash
 *    lead, 2-step preview, Back-EMF derated clamp, conditional anti-windup)
 *  - Zero-drift Q31 Input Shaper (ZV / ZVD / EI / 2-Mode, exact unity sum == 1LL << 31)
 *  - Direct Form II Transposed Biquad Notch filters on K1 (12.252 Hz), K2 (14.539 Hz),
 *    and K3 (14.539 Hz, 16.60 Hz & 25.790 Hz) synced 1:1 with thong_so_nhung_stm32.json
 *  - Campbell Anti-Resonance Speed Guard (avoiding J1/J2/J3 resonance bands, 750..1000 permille)
 *  - 6-axis DC-blocked EWMA vibration RMS and 8-bin 250 ms Goertzel peak frequency bank
 *
 * Wire structs are packed little-endian and match protocol.py bit-for-bit.
 * Zero heap allocation, zero stdio, zero HAL dependencies.
 */

#ifndef LQR_ENC_VIB_H
#define LQR_ENC_VIB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Number of robot joint axes supported by this module. */
#define LQR_ENC_VIB_AXES              (6U)

/* -------------------------------------------------------------------------- */
/* LQR Operating Modes (protocol.py: LQR_MODE_*)                              */
/* -------------------------------------------------------------------------- */
#define LQR_MODE_OFF                  (0U)
#define LQR_MODE_NOENC                (1U)
#define LQR_MODE_PC_PRECOMP           (2U)
#define LQR_MODE_LQR_ENC              (3U)
#define LQR_MODE_LQR_ENC_VIB          (4U)

/* -------------------------------------------------------------------------- */
/* LQR Feature Bitflags (protocol.py: LQR_FLAG_*)                             */
/* -------------------------------------------------------------------------- */
#define LQR_FLAG_MLP                  (0x01U)
#define LQR_FLAG_TORSION              (0x02U)
#define LQR_FLAG_BACKLASH             (0x04U)
#define LQR_FLAG_PREVIEW              (0x08U)
#define LQR_FLAG_ENC_FB               (0x10U)
#define LQR_FLAG_NOTCH                (0x20U)
#define LQR_FLAG_ZVD                  (0x40U)
#define LQR_FLAG_RES_GUARD            (0x80U)
#define LQR_FLAGS_ALL                 (0xFFU)

/* -------------------------------------------------------------------------- */
/* Vibration Suppression Shaper Modes (protocol.py: VIB_MODE_*)               */
/* -------------------------------------------------------------------------- */
#define VIB_MODE_OFF                  (0U)
#define VIB_MODE_ZV                   (1U)
#define VIB_MODE_ZVD                  (2U)
#define VIB_MODE_EI                   (3U)
#define VIB_MODE_2MODE                (4U)
#define VIB_MODE_NOTCH                (5U)

/* -------------------------------------------------------------------------- */
/* Vibration Suppression Feature Bitflags (protocol.py: VIB_FLAG_*)           */
/* -------------------------------------------------------------------------- */
#define VIB_FLAG_NOTCH                (0x01U)
#define VIB_FLAG_SHAPER               (0x02U)
#define VIB_FLAG_RES_GUARD            (0x04U)
#define VIB_FLAG_ADAPTIVE             (0x08U)
#define VIB_FLAG_COMPLIANCE           (0x10U)
#define VIB_FLAG_LUGRE_FRIC           (0x20U)
#define VIB_FLAG_EKF_VEL              (0x40U)
#define VIB_FLAG_ENC_STRICT           (0x80U)
#define VIB_FLAGS_DEFAULT             (0x07U)
#define VIB_FLAGS_V505_FULL           (0x77U)

/* -------------------------------------------------------------------------- */
/* v514 J1-D: 3-FLOP J1 Backlash Damping SSOT (Mode 1U + LUGRE_BLEND Gating)  */
/* -------------------------------------------------------------------------- */
#ifndef LQR_V512_J1_3FLOP_ENABLE
#define LQR_V512_J1_3FLOP_ENABLE      (1U)
#endif
#ifndef LQR_V512_J1_KD_MODE
#define LQR_V512_J1_KD_MODE           (1U)       /* VEL_SCHED_KD_AND_BL_SQ */
#endif
#ifndef LQR_V512_J1_KD_SCALE
#define LQR_V512_J1_KD_SCALE          (0.40f)    /* IEEE-754 0x3ECCCCCD -> kd_lo_eff=41.87 Nm.s/rad */
#endif
#ifndef LQR_V512_J1_KD_VEL_K
#define LQR_V512_J1_KD_VEL_K          (25.0f)    /* IEEE-754 0x41C80000 -> s_v = min(|dq_ref[0]|*25.0f, 1.0f) */
#endif
#ifndef LQR_V512_J1_BL_GAIN
#define LQR_V512_J1_BL_GAIN           (0.80f)    /* IEEE-754 0x3F4CCCCD -> bl_gain ramp theo s_v*s_v ve 0.872395f */
#endif
#ifndef LQR_V512_J1_BL_TANH_GAIN
#define LQR_V512_J1_BL_TANH_GAIN      (800.0f)   /* IEEE-754 0x44480000 */
#endif
#ifndef LQR_V514_J1_LUGRE_VEPS_SCALE
#define LQR_V514_J1_LUGRE_VEPS_SCALE  (1.60f)    /* IEEE-754 0x3FCCCCCD -> J1 inv_lugre_veps[0] = 34.722221f (0x420AE38E) */
#endif

/* -------------------------------------------------------------------------- */
/* Packed Little-Endian Wire Protocol Structures                              */
/* -------------------------------------------------------------------------- */
#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#define LQR_STATIC_ASSERT(cond, name) _Static_assert((cond), #name)
#else
#define LQR_STATIC_ASSERT(cond, name) typedef char lqr_static_assert_##name[(cond) ? 1 : -1]
#endif

/**
 * @brief LQR runtime configuration wire payload (CMD 0x30, 18 bytes, <BBf6H).
 */
typedef struct __attribute__((packed)) {
    uint8_t  mode;
    uint8_t  flags;
    float    gain_scale;
    uint16_t axis_kp_milli[LQR_ENC_VIB_AXES];
} lqr_config_wire_t;

LQR_STATIC_ASSERT(sizeof(lqr_config_wire_t) == 18U, lqr_config_wire_t_must_be_18_bytes);

/**
 * @brief LQR real-time diagnostics wire payload (RESP 0xB1, 128 bytes, <BBHI30f).
 */
typedef struct __attribute__((packed)) {
    uint8_t  mode;
    uint8_t  flags;
    uint16_t wcet_us;
    uint32_t tick_count;
    float    tau_nm[LQR_ENC_VIB_AXES];
    float    d_hat_nm[LQR_ENC_VIB_AXES];
    float    enc_err_deg[LQR_ENC_VIB_AXES];
    float    w_trim_deg_s[LQR_ENC_VIB_AXES];
    float    vib_rms_deg[LQR_ENC_VIB_AXES];
} lqr_diag_wire_t;

LQR_STATIC_ASSERT(sizeof(lqr_diag_wire_t) == 128U, lqr_diag_wire_t_must_be_128_bytes);

/**
 * @brief Vibration suppression configuration wire payload (CMD 0x32, 20 bytes, <BBH4f).
 */
typedef struct __attribute__((packed)) {
    uint8_t  shaper_mode;
    uint8_t  flags;
    uint16_t reserved;
    float    fn1_hz;
    float    zeta1;
    float    fn2_hz;
    float    zeta2;
} vib_config_wire_t;

LQR_STATIC_ASSERT(sizeof(vib_config_wire_t) == 20U, vib_config_wire_t_must_be_20_bytes);

/**
 * @brief Vibration suppression diagnostics wire payload (RESP 0xB3, 56 bytes, <BBHI12f).
 *
 * The `reserved` field carries the active Campbell anti-resonance speed guard
 * scale in permille (750..1000; 1000 when inactive or clear).
 */
typedef struct __attribute__((packed)) {
    uint8_t  shaper_mode;
    uint8_t  flags;
    uint16_t reserved;
    uint32_t sample_count;
    float    vib_rms_deg[LQR_ENC_VIB_AXES];
    float    peak_freq_hz[LQR_ENC_VIB_AXES];
} vib_diag_wire_t;

LQR_STATIC_ASSERT(sizeof(vib_diag_wire_t) == 56U, vib_diag_wire_t_must_be_56_bytes);

/* -------------------------------------------------------------------------- */
/* Dynamic Axis Scale (CMD 0x34/0x35/0xB5) & Opt-in Soft Limits (0x36/0x37/0xB7) */
/* -------------------------------------------------------------------------- */
#define AXIS_SCALE_WIRE_VERSION      (1U)
#define AXIS_SCALE_PPR_MIN           (200U)
#define AXIS_SCALE_PPR_MAX           (51200U)
#define AXIS_SCALE_ENC_CPR_DEFAULT   (4000U)
#define AXIS_SCALE_ENC_CPR_MIN       (400U)
#define AXIS_SCALE_ENC_CPR_MAX       (51200U)
#define AXIS_SCALE_FLAG_RESET_DEF    (0x01U)

typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  flags;
    uint16_t reserved;
    uint16_t motor_ppr[LQR_ENC_VIB_AXES];
    uint16_t enc_cpr[LQR_ENC_VIB_AXES];
} axis_scale_config_wire_t; /* sizeof == 28U */

typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  flags;
    uint16_t reserved;
    uint16_t motor_ppr[LQR_ENC_VIB_AXES];
    uint16_t enc_cpr[LQR_ENC_VIB_AXES];
    uint32_t joint_steps_per_rev[LQR_ENC_VIB_AXES];
} axis_scale_resp_wire_t; /* sizeof == 52U */

#define SOFT_LIMITS_WIRE_VERSION      (1U)
#define SOFT_LIMITS_MARGIN_DEF_MDEG   (500U)
#define SOFT_LIMITS_MARGIN_MIN_MDEG   (100U)
#define SOFT_LIMITS_MARGIN_MAX_MDEG   (10000U)
#define SOFT_LIMITS_ABS_MAX_MDEG      (3600000)
#define SOFT_LIMIT_FLAG_CLEAR_TRIP    (0x01U)
#define SOFT_LIMIT_FLAG_RESET_DEF     (0x02U)

typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  enable;
    uint8_t  axis_mask;
    uint8_t  flags;
    uint16_t margin_mdeg;
    uint16_t reserved;
    int32_t  min_mdeg[LQR_ENC_VIB_AXES];
    int32_t  max_mdeg[LQR_ENC_VIB_AXES];
} soft_limits_config_wire_t; /* sizeof == 56U */

typedef struct __attribute__((packed)) {
    uint8_t  version;
    uint8_t  enabled;
    uint8_t  axis_mask;
    uint8_t  effective_active;
    uint16_t margin_mdeg;
    uint16_t reserved;
    uint8_t  dh_homed_valid;
    uint8_t  tripped_mask;
    uint8_t  last_reject_axis;
    uint8_t  bypass_reason;
    int32_t  min_mdeg[LQR_ENC_VIB_AXES];
    int32_t  max_mdeg[LQR_ENC_VIB_AXES];
} soft_limits_resp_wire_t; /* sizeof == 60U */

LQR_STATIC_ASSERT(sizeof(axis_scale_config_wire_t) == 28U, axis_scale_config_wire_t_28B);
LQR_STATIC_ASSERT(sizeof(axis_scale_resp_wire_t) == 52U, axis_scale_resp_wire_t_52B);
LQR_STATIC_ASSERT(sizeof(soft_limits_config_wire_t) == 56U, soft_limits_config_wire_t_56B);
LQR_STATIC_ASSERT(sizeof(soft_limits_resp_wire_t) == 60U, soft_limits_resp_wire_t_60B);

/* -------------------------------------------------------------------------- */
/* Public Control & Diagnostic API                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief Clear DTCM initialization sentinel before lqr_enc_vib_init() on cold boot.
 *
 * Explicitly clears g_lqr_ctx_inited, g_ctx.initialized, and g_ctx.init_magic in
 * NOLOAD .dtcm.hot before any module API is invoked.
 */
void lqr_enc_vib_preinit_dtcm(void);

/**
 * @brief Initialize module configuration, LQR state, Q31 shaper, and notch filters.
 *
 * Sets default boot configuration (LQR_MODE_LQR_ENC_VIB, flags=0xFF, gain_scale=1.0,
 * axis_kp_milli=1000, VIB_MODE_EI 5% (mode=3), vib_flags=0x07, fn1=12.252 Hz, zeta1=0.035,
 * fn2=14.539 Hz, zeta2=0.035, fn3=25.790 Hz, K3_local=16.60 Hz, notch_q=4.5). Safe while
 * idle/braked because trim velocity output is strictly gated to zero unless motion_permitted && is_moving.
 */
void lqr_enc_vib_init(void);

/**
 * @brief Bumplessly reset LQR observer, integrators, DOB, shaper, notch, and vib state.
 *
 * Intended to be called on ROBOT_HOME, stop_now(), and ROBOT_CLEAR_HELD.
 *
 * @param origin_steps Home step origin for each of the 6 axes (may be NULL to keep current).
 * @param enc_rel64    Current 64-bit unwrapped encoder counts relative to home (may be NULL).
 */
void lqr_enc_vib_reset_tracking(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]);

/**
 * @brief Update home step origin and reset closed-loop tracking cleanly.
 *
 * @param origin_steps New home step origin for each of the 6 axes (may be NULL to keep current).
 * @param enc_rel64    Current 64-bit unwrapped encoder counts relative to home (may be NULL).
 */
void lqr_enc_vib_sync_origin(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                             const int64_t enc_rel64[LQR_ENC_VIB_AXES]);

/**
 * @brief Update encoder origin and DH home origin independently, then reset closed-loop tracking.
 *
 * Separates the commanded step origin where enc_rel64 == 0 (enc_origin_steps) from the
 * absolute DH HOME step origin (dh_origin_steps, e.g. LQR_HOME_ABS_STEPS for ROBOT_HOME 24B)
 * so G6(q)/M6(q) evaluate at the true physical DH joint pose without injecting a fake
 * encoder offset into the observer.
 *
 * @param enc_origin_steps Commanded step origin where enc_rel64 == 0 (may be NULL to keep current).
 * @param dh_origin_steps  Commanded step origin of DH HOME pose (may be NULL to keep current).
 * @param enc_rel64        Current 64-bit unwrapped encoder counts relative to home (may be NULL).
 */
void lqr_enc_vib_sync_origin_ex(const int32_t enc_origin_steps[LQR_ENC_VIB_AXES],
                                const int32_t dh_origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]);

/**
 * @brief Validate and apply LQR configuration from wire payload.
 *
 * Rejects NULL pointers, mode > 4, non-finite or out-of-range gain_scale [0.05..4.0],
 * or any axis_kp_milli > 4000 without altering active parameters. An axis_kp_milli
 * entry of 0 preserves 1000 (1.0x). Clears encoder fault latches when re-enabled
 * and bumplessly aligns observer state when idle.
 *
 * @param cfg       Pointer to packed wire configuration.
 * @param nom_steps Current nominal step positions (may be NULL).
 * @param enc_rel64 Current 64-bit encoder counts (may be NULL).
 * @return true if valid and applied, false otherwise.
 */
bool lqr_enc_vib_apply_lqr_config(const lqr_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                  const int64_t enc_rel64[LQR_ENC_VIB_AXES]);

/**
 * @brief Validate and apply LQR configuration with explicit caller stationarity proof.
 *
 * Cold observer, encoder-health, and shaper wipes execute ONLY when
 * (is_stationary && !last_is_moving), preserving live tracking/fault/DOB state mid-PAUSE.
 *
 * @param cfg           Pointer to packed wire configuration.
 * @param nom_steps     Current nominal step positions (may be NULL).
 * @param enc_rel64     Current 64-bit encoder counts (may be NULL).
 * @param is_stationary True iff motion pipeline is completely idle (not paused/draining).
 * @return true if valid and applied, false otherwise.
 */
bool lqr_enc_vib_apply_lqr_config_ex(const lqr_config_wire_t *cfg,
                                     const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                     const int64_t enc_rel64[LQR_ENC_VIB_AXES],
                                     bool is_stationary);

/**
 * @brief Validate and apply vibration suppression configuration from wire payload.
 *
 * Rejects NULL pointers, shaper_mode > 5, invalid fn1_hz/fn2_hz (must be 0.0 or
 * [1.5..250.0] Hz), invalid zeta1/zeta2 ([0.0..0.85]), or 2-Mode fn2 <= fn1.
 * Recomputes Q31 shaper impulses (exact sum == 1LL << 31) and K1/K2/K3 Biquad Notch coefficients.
 *
 * @param cfg       Pointer to packed wire configuration.
 * @param nom_steps Current nominal step positions for bumpless shaper priming (may be NULL).
 * @return true if valid and applied, false otherwise.
 */
bool lqr_enc_vib_apply_vib_config(const vib_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES]);

/**
 * @brief Validate and apply vibration suppression configuration with explicit stationarity proof.
 *
 * Cold shaper prefill and compliance seeding execute ONLY when (is_stationary && !last_is_moving);
 * mid-motion or mid-PAUSE switches perform C0-continuous crossfade without wiping the shaper ring.
 *
 * @param cfg           Pointer to packed wire configuration.
 * @param nom_steps     Current nominal step positions (may be NULL).
 * @param is_stationary True iff motion pipeline is completely idle (not paused/draining).
 * @return true if valid and applied, false otherwise.
 */
bool lqr_enc_vib_apply_vib_config_ex(const vib_config_wire_t *cfg,
                                     const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                     bool is_stationary);

/**
 * @brief Execute one 1 kHz closed-loop LQR, anti-vibration, and diagnostics step.
 *
 * Outputs exact zero trim velocity whenever motion_permitted == 0, is_moving == 0,
 * mode is not LQR_ENC / LQR_ENC_VIB, or an axis has an active encoder fault.
 *
 * @param nom_steps              Current nominal command step positions (6 axes).
 * @param enc_rel64              Current 64-bit unwrapped encoder counts relative to home (6 axes).
 * @param enc_overrange          Non-zero if hardware/driver encoder overrange fault is active.
 * @param motion_permitted       Non-zero if servo enabled, brake released, and safety interlock OK.
 * @param is_moving              Non-zero if step generator has active trajectory motion.
 * @param dma_pvt_mode           Non-zero if running in high-speed DMA PVT step mode (200 kHz cap).
 * @param out_trim_vel_q46       Output velocity trim in Q46 steps per 2.5 us slot (may be NULL).
 * @param out_res_guard_permille Output Campbell speed guard scale 750..1000 (may be NULL).
 */
void lqr_enc_vib_step_1khz(const int32_t nom_steps[LQR_ENC_VIB_AXES],
                           const int64_t enc_rel64[LQR_ENC_VIB_AXES],
                           uint8_t enc_overrange,
                           uint8_t motion_permitted,
                           uint8_t is_moving,
                           uint8_t dma_pvt_mode,
                           int64_t out_trim_vel_q46[LQR_ENC_VIB_AXES],
                           uint16_t *out_res_guard_permille);

/**
 * @brief Record measured 1 kHz control step execution time in microseconds.
 *
 * Updates both wcet_last_us and the peak watermark wcet_max_us.
 *
 * @param wcet_us Execution time in microseconds for the latest 1 kHz tick.
 */
void lqr_enc_vib_set_wcet_us(uint16_t wcet_us);

/**
 * @brief Inform the next 1 kHz control step of accumulated elapsed millisecond ticks.
 *
 * Scales per-axis encoder jump thresholds by dt_ticks (clamped to [1..8]) to prevent false
 * jump faults when main() is delayed >= 2 ms; automatically resets to 1 after each step.
 *
 * @param dt_ticks Accumulated 1 ms tick count (clamped to [1..8]).
 */
void lqr_enc_vib_set_dt_ticks(uint8_t dt_ticks);

/**
 * @brief Inform encoder stall/following-error guards whether HIL bench mode is active.
 *
 * When active != 0, stall and following-error fault latches are suppressed to protect
 * bare-board HIL bench mode without physical encoders.
 *
 * @param active Non-zero in ROBOT_BENCH mode, 0 for normal robot operation.
 */
void lqr_enc_vib_set_bench_active(uint8_t active);

/**
 * @brief Read both latest and peak (worst-case) 1 kHz step execution times [us].
 *
 * @param out_last_us Destination for latest 1 kHz step duration in us (may be NULL).
 * @param out_max_us  Destination for peak 1 kHz step duration in us since init/reset/config (may be NULL).
 */
void lqr_enc_vib_get_wcet_stats(uint16_t *out_last_us, uint16_t *out_max_us);

/**
 * @brief Reset peak WCET watermark to the latest measured step duration.
 */
void lqr_enc_vib_reset_wcet_max(void);

/**
 * @brief Query active Q31 shaper bank tap count and remaining bumpless crossfade ticks.
 *
 * @param out_active_taps Destination for active shaper tap count (may be NULL).
 * @param out_xfade_rem   Destination for remaining 1 ms crossfade ticks [0..32] (may be NULL).
 */
void lqr_enc_vib_get_shaper_state(uint32_t *out_active_taps, uint8_t *out_xfade_rem);

/**
 * @brief Read latest v505 hybrid compensation & 3-state EKF observer states (read-only).
 *
 * @param out_q_comp_rad   Gravity compliance offset [rad] per axis (may be NULL).
 * @param out_tau_lugre_nm Soft Stribeck/LuGre friction feedforward [Nm] per axis (may be NULL).
 * @param out_dq_hat_rad_s Estimated joint velocity [rad/s] per axis (may be NULL).
 * @param out_ekf_d_acc    3-state EKF acceleration disturbance [rad/s^2] per axis (may be NULL).
 */
void lqr_enc_vib_get_v505_state(float out_q_comp_rad[LQR_ENC_VIB_AXES],
                                float out_tau_lugre_nm[LQR_ENC_VIB_AXES],
                                float out_dq_hat_rad_s[LQR_ENC_VIB_AXES],
                                float out_ekf_d_acc[LQR_ENC_VIB_AXES]);

/**
 * @brief Copy latest LQR diagnostics into a packed wire structure.
 *
 * @param out Destination diagnostics structure (no-op if NULL).
 */
void lqr_enc_vib_get_lqr_diag(lqr_diag_wire_t *out);

/**
 * @brief Copy latest vibration diagnostics into a packed wire structure.
 *
 * @param out Destination diagnostics structure (no-op if NULL).
 */
void lqr_enc_vib_get_vib_diag(vib_diag_wire_t *out);

/**
 * @brief Get currently active LQR operating mode (0..4).
 *
 * @return uint8_t Current mode value (LQR_MODE_*).
 */
uint8_t lqr_enc_vib_get_mode(void);

/**
 * @brief Get currently active LQR feature bitflags (LQR_FLAG_*).
 *
 * @return uint8_t Current feature bitmask in [0x00..0xFF].
 */
uint8_t lqr_enc_vib_get_flags(void);

/**
 * @brief Get currently active vibration suppression bitflags (VIB_FLAG_*).
 *
 * @return uint8_t Current vibration bitmask in [0x00..0xFF].
 */
uint8_t lqr_enc_vib_get_vib_flags(void);

/**
 * @brief Get latched 6-axis encoder fault bitmask (bit i = axis i faulted).
 *
 * @return uint8_t Bitmask in [0x00..0x3F].
 */
uint8_t lqr_enc_vib_get_enc_fault_mask(void);

/**
 * @brief Get persistent 6-axis encoder ever-alive proof bitmask (survives STOP/HOME/LQR_CONFIG).
 *
 * Cleared only on lqr_enc_vib_init() or axis-scale change (CMD 0x34).
 *
 * @return uint8_t Bitmask in [0x00..0x3F].
 */
uint8_t lqr_enc_vib_get_enc_ever_alive_mask(void);

/**
 * @brief Synchronize stationary idle state (clears last_is_moving) before cold config/origin updates.
 */
void lqr_enc_vib_sync_idle(void);

/**
 * @brief Clear latched encoder faults and glitch/stall counters while stationary.
 *
 * No-op if the module is uninitialized or currently moving (last_is_moving == true).
 * Preserves healthy enc_alive_mask and enc_ever_alive_mask.
 */
void lqr_enc_vib_clear_enc_fault_idle(void);

/**
 * @brief Copy last glitch-accepted 64-bit encoder counts for all 6 axes.
 *
 * Copies accepted prev_enc_rel64[0..5] into @p out when @p out is non-NULL and a
 * valid prior encoder sample exists; otherwise leaves @p out untouched.
 *
 * @param out Destination array of 6 accepted encoder counts (no-op if NULL).
 */
void lqr_enc_vib_get_accepted_enc(int64_t out[LQR_ENC_VIB_AXES]);

/**
 * @brief Query whether the Q31 input shaper has residual tail error >= 0.5 steps.
 *
 * @return true while shaper or crossfade is active and max |ref_frac| >= 0.5 steps.
 */
bool lqr_enc_vib_shaper_tail_active(void);

/**
 * @brief Read latest peak |ref_frac| across all 6 axes from the Q31 input shaper [steps].
 *
 * @return float Maximum |ref_frac| [steps] (0.0f when shaper/crossfade inactive or mode OFF).
 */
float lqr_enc_vib_get_max_abs_ref_frac(void);

/**
 * @brief Validate and apply per-axis dynamic motor PPR & encoder CPR scaling (CMD 0x34).
 *
 * Rejects NULL pointers, active motion (last_is_moving), bad version/flags/reserved, or
 * out-of-range motor_ppr [200..51200] / enc_cpr (0 or [400..51200]). Idempotent if unchanged.
 *
 * @param cfg            Packed axis scale wire config.
 * @param nom_steps      Current nominal step positions for bumpless alignment (may be NULL).
 * @param enc_rel_counts Current 64-bit encoder counts relative to home (may be NULL).
 * @param changed_out    Set true iff active motor_ppr or enc_cpr changed (may be NULL).
 * @return true if valid and applied (or unchanged), false otherwise.
 */
bool lqr_enc_vib_apply_axis_scale(const axis_scale_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES],
                                  const int64_t enc_rel_counts[LQR_ENC_VIB_AXES],
                                  bool *changed_out);

/**
 * @brief Read current per-axis dynamic motor PPR, encoder CPR, and joint steps/rev (RESP 0xB5).
 *
 * @param resp_out Destination packed wire structure (no-op if NULL).
 */
void lqr_enc_vib_get_axis_scale(axis_scale_resp_wire_t *resp_out);

/**
 * @brief Cold-path per-axis encoder jump envelope pre-check before multi-tick (dt_ticks > 1) catch-up.
 *
 * Evaluates |enc_rel_counts[ax] - prev_enc_rel64[ax]| > enc_max_jump[ax] * (dt + glitch_hold)
 * independently for each axis and returns a 6-bit bitmask.
 *
 * @param enc_rel_counts Current 64-bit unwrapped encoder counts relative to home.
 * @param dt_ticks       Elapsed 1 ms tick count (clamped to [1..8]).
 * @return uint8_t 6-bit bitmask in [0x00..0x3F] (bit ax set iff axis ax exceeds its jump envelope),
 *                 or 0U if @p enc_rel_counts is NULL or no prior encoder sample is valid.
 */
uint8_t lqr_enc_vib_check_catchup_jump(const int64_t enc_rel_counts[LQR_ENC_VIB_AXES], uint8_t dt_ticks);

/**
 * @brief Cold-path auto-clearing mask to hold glitched axes during dt>1 catch-up sub-ticks.
 *
 * For any axis bit set in @p mask (0x00..0x3F), the next lqr_enc_vib_step_1khz() call holds
 * accepted prev_enc_rel64 without modifying enc_glitch_hold, enc_glitch_score, or stall accumulators.
 * Auto-clears to 0U inside lqr_enc_vib_step_1khz().
 *
 * @param mask 6-bit axis bitmask in [0x00..0x3F].
 */
void lqr_enc_vib_set_catchup_hold_mask(uint8_t mask);

/**
 * @brief Cold-path read of per-axis encoder glitch hold span ticks [0..8] before dt>1 catch-up.
 *
 * @param out Destination 6-element array (no-op if NULL).
 */
void lqr_enc_vib_get_glitch_hold(uint8_t out[LQR_ENC_VIB_AXES]);

/**
 * @brief Soft-stop tracking reset for stop_motion_hold_power() (v521 F51A-06).
 *
 * Aligns observer/shaper bumplessly and zeros w_trim_lpf/w_trim_int while preserving
 * enc_alive_mask on healthy axes (enc_alive_mask &= ~enc_fault_mask), enc_fault_mask,
 * enc_ever_alive_mask, and diagnostic error snapshot while drivers remain energized.
 */
void lqr_enc_vib_soft_stop_hold(const int32_t origin_steps[LQR_ENC_VIB_AXES],
                                const int64_t enc_rel64[LQR_ENC_VIB_AXES]);

/**
 * @brief Query whether the Q31 input shaper is currently enabled (v522 independent of LQR mode).
 *
 * @return true iff VIB_FLAG_SHAPER is set and shaper_mode is in [VIB_MODE_ZV..VIB_MODE_2MODE].
 */
bool lqr_enc_vib_is_shaper_enabled(void);

/**
 * @brief Query whether the Q31 input shaper is enabled OR actively crossfading/draining
 *        residual PA7 offset back to zero after a mid-move 0x32 OFF command (v524).
 */
bool lqr_enc_vib_is_shaper_active_or_draining(void);

/**
 * @brief Supply current hardware-accumulated trim steps (q_cmd_total - q_nom) for open-loop
 *        shaper-only tracking (v522 mode=OFF + shaper=ON, 0 encoder dependency).
 *
 * Auto-clears internal validity flag after the next lqr_enc_vib_step_1khz() tick.
 */
void lqr_enc_vib_set_trim_consumed(const int32_t trim_consumed[LQR_ENC_VIB_AXES]);

#ifdef __cplusplus
}
#endif

#endif /* LQR_ENC_VIB_H */
