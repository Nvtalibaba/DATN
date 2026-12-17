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
#define VIB_FLAGS_DEFAULT             (0x07U)

/* -------------------------------------------------------------------------- */
/* Packed Little-Endian Wire Protocol Structures                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief LQR runtime configuration wire payload (CMD 0x30, 18 bytes, <BBf6H).
 */
typedef struct __attribute__((packed)) {
    uint8_t  mode;
    uint8_t  flags;
    float    gain_scale;
    uint16_t axis_kp_milli[LQR_ENC_VIB_AXES];
} lqr_config_wire_t;

_Static_assert(sizeof(lqr_config_wire_t) == 18U, "lqr_config_wire_t must be 18 bytes");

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

_Static_assert(sizeof(lqr_diag_wire_t) == 128U, "lqr_diag_wire_t must be 128 bytes");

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

_Static_assert(sizeof(vib_config_wire_t) == 20U, "vib_config_wire_t must be 20 bytes");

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

_Static_assert(sizeof(vib_diag_wire_t) == 56U, "vib_diag_wire_t must be 56 bytes");

/* -------------------------------------------------------------------------- */
/* Public Control & Diagnostic API                                            */
/* -------------------------------------------------------------------------- */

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
 * @brief Validate and apply vibration suppression configuration from wire payload.
 *
 * Rejects NULL pointers, shaper_mode > 5, invalid fn1_hz/fn2_hz (must be 0.0 or
 * [1.5..250.0] Hz), or invalid zeta1/zeta2 ([0.0..0.85]). Recomputes Q31 shaper
 * impulses (exact sum == 1LL << 31) and K1/K2/K3 Biquad Notch coefficients.
 *
 * @param cfg       Pointer to packed wire configuration.
 * @param nom_steps Current nominal step positions for bumpless shaper priming (may be NULL).
 * @return true if valid and applied, false otherwise.
 */
bool lqr_enc_vib_apply_vib_config(const vib_config_wire_t *cfg,
                                  const int32_t nom_steps[LQR_ENC_VIB_AXES]);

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
 * @brief Record measured 1 kHz control step worst-case execution time in microseconds.
 *
 * @param wcet_us Execution time in microseconds to report in LQR diagnostics.
 */
void lqr_enc_vib_set_wcet_us(uint16_t wcet_us);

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
 * @brief Get latched 6-axis encoder fault bitmask (bit i = axis i faulted).
 *
 * @return uint8_t Bitmask in [0x00..0x3F].
 */
uint8_t lqr_enc_vib_get_enc_fault_mask(void);

#ifdef __cplusplus
}
#endif

#endif /* LQR_ENC_VIB_H */
