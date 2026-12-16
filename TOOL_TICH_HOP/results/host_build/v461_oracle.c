#include <stdint.h>
#include <string.h>

#define AXES 6u
#define TICK_US 10u
#define STEP_LIMIT_HZ 50000u
#define ACCEL_LIMIT_HZ_S 20000u

#define PVT_DT_SLOTS_MIN 800u
#define PVT_DT_SLOTS_MAX 24000u
#define PVT_MAX_STEP_HZ 200000u
#define PVT_WRIST_MAX_STEP_HZ 50000u
#define PVT_Q46_ONE ((int64_t)(1ULL << 46))

#define FEED_ONE (1u << 24)
#define FEED_ONE_Q24 FEED_ONE
#define FEED_MIN_PERMILLE 50u
#define FEED_MAX_PERMILLE 1500u
#define FEED_MIN_Q24 ((uint32_t)(((uint64_t)FEED_MIN_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))
#define FEED_MAX_Q24 ((uint32_t)(((uint64_t)FEED_MAX_PERMILLE * (uint64_t)FEED_ONE_Q24 + 500ULL) / 1000ULL))

#define ROBOT_UNLIKELY(x) (x)

static inline uint32_t get32_le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8u)
         | ((uint32_t)p[2] << 16u)
         | ((uint32_t)p[3] << 24u);
}

static inline int16_t u16_to_i16_wrap(uint16_t u) {
    return (u <= 32767u) ? (int16_t)u : (int16_t)((int32_t)u - 65536);
}

/* Trinh kiem MOVE dung logic nguon_v461/firmware/Core/Src/main.c:4834-4888 */
__declspec(dllexport) int v461_move_oracle(
    uint32_t us,
    const int32_t *base_in,
    const int32_t *planned_rate,
    const int32_t *target,
    int has_prev,
    int32_t *out_rate
) {
    if (us < 2000u || us > 60000u || (us % TICK_US) != 0u) return 3;
    const uint32_t max_d = (uint32_t)(((uint64_t)STEP_LIMIT_HZ * (uint64_t)us) / 1000000ULL);
    const uint32_t allowance = (uint32_t)(((uint64_t)ACCEL_LIMIT_HZ_S * (uint64_t)us) / 1000000ULL + 1000000u / us);
    int reason = 0;
    int32_t new_rate[AXES] = {0};
    for (unsigned i = 0u; i < AXES; i++) {
        const int64_t base = (int64_t)base_in[i];
        const int32_t prev_rate = has_prev ? planned_rate[i] : 0;
        const int64_t signed_d = (int64_t)target[i] - base;
        const uint64_t d = (uint64_t)(signed_d < 0 ? -signed_d : signed_d);
        if (ROBOT_UNLIKELY(d > (uint64_t)max_d)) {
            reason = 5;
            break;
        }
        const uint32_t rate_mag = d ? (uint32_t)((d * 1000000ULL) / (uint64_t)us) : 0u;
        new_rate[i] = (signed_d < 0) ? -(int32_t)rate_mag : (int32_t)rate_mag;
        int64_t change = (int64_t)new_rate[i] - (int64_t)prev_rate;
        if (change < 0) change = -change;
        if (ROBOT_UNLIKELY((uint64_t)change > (uint64_t)allowance)) {
            reason = 7;
            break;
        }
    }
    if (!reason && out_rate) memcpy(out_rate, new_rate, sizeof(new_rate));
    return reason;
}

__declspec(dllexport) int v461_move_oracle_batch(
    int n_segs,
    const uint32_t *us_arr,
    const int32_t *init_target,
    const int32_t *targets_nx6,
    int32_t *out_first_bad_idx,
    int32_t *out_first_reason
) {
    int32_t prev_t[AXES];
    int32_t prev_r[AXES] = {0};
    int32_t cur_r[AXES] = {0};
    memcpy(prev_t, init_target, sizeof(prev_t));
    int err_cnt = 0;
    int32_t first_idx = -1;
    int32_t first_reason = 0;
    for (int k = 0; k < n_segs; k++) {
        const int32_t *tgt = targets_nx6 + (size_t)k * AXES;
        const int r = v461_move_oracle(us_arr[k], prev_t, prev_r, tgt, (k > 0) ? 1 : 0, cur_r);
        if (r != 0) {
            err_cnt++;
            if (first_idx < 0) {
                first_idx = k;
                first_reason = r;
            }
        } else {
            memcpy(prev_r, cur_r, sizeof(prev_r));
        }
        memcpy(prev_t, tgt, sizeof(prev_t));
    }
    if (out_first_bad_idx) *out_first_bad_idx = first_idx;
    if (out_first_reason) *out_first_reason = first_reason;
    return err_cnt;
}

/* Kiem dung logic pvt_prepare_q46_segment trong nguon_v461/firmware/Core/Src/main.c:4160-4276 */
__declspec(dllexport) int v461_pvt_prepare_q46_segment(
    const uint8_t *p,
    uint32_t *out_dt_slots,
    uint32_t *out_safe_feed_q24,
    int32_t *out_dp6,
    int32_t *out_end_rate6
) {
    const uint32_t dt_slots = (uint32_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8u));
    if (ROBOT_UNLIKELY(dt_slots < PVT_DT_SLOTS_MIN || dt_slots > PVT_DT_SLOTS_MAX)) return 3;
    uint32_t safe_pm = (uint32_t)((uint16_t)p[2] | ((uint16_t)p[3] << 8u));
    if (safe_pm < FEED_MIN_PERMILLE) safe_pm = FEED_MIN_PERMILLE;
    else if (safe_pm > FEED_MAX_PERMILLE) safe_pm = FEED_MAX_PERMILLE;
    uint32_t safe_q24 = (safe_pm * 2097152u + 62u) / 125u;
    if (safe_q24 < FEED_MIN_Q24) safe_q24 = FEED_MIN_Q24;
    else if (safe_q24 > FEED_MAX_Q24) safe_q24 = FEED_MAX_Q24;

    const uint64_t n_u64 = (uint64_t)dt_slots;
    const uint64_t m1 = (uint64_t)(dt_slots - 1u);
    const uint64_t c2_sig = (n_u64 * m1) >> 1u;
    uint32_t m0s = dt_slots, m1s = dt_slots - 1u, m2s = dt_slots - 2u;
    if ((m0s & 1u) == 0u) m0s >>= 1u; else m1s >>= 1u;
    if ((m0s % 3u) == 0u) m0s /= 3u; else if ((m1s % 3u) == 0u) m1s /= 3u; else m2s /= 3u;
    const uint64_t c3_sig = ((uint64_t)m0s * (uint64_t)m1s) * (uint64_t)m2s;

    int32_t dp_arr[AXES] = {0};
    int32_t end_rate[AXES] = {0};

    for (unsigned i = 0u; i < AXES; i++) {
        const int16_t dp16 = u16_to_i16_wrap((uint16_t)p[4u + 2u * i] | ((uint16_t)p[5u + 2u * i] << 8u));
        const int32_t dp_i = (int32_t)dp16;
        const int16_t v1_i = u16_to_i16_wrap((uint16_t)p[16u + 2u * i] | ((uint16_t)p[17u + 2u * i] << 8u));
        const uint32_t vel_lo = get32_le(p + 28u + 4u * i);
        const int16_t vel_hi = u16_to_i16_wrap((uint16_t)p[52u + 2u * i] | ((uint16_t)p[53u + 2u * i] << 8u));
        const uint32_t acc_lo = get32_le(p + 64u + 4u * i);
        const int16_t acc_hi = u16_to_i16_wrap((uint16_t)p[88u + 2u * i] | ((uint16_t)p[89u + 2u * i] << 8u));
        const int32_t jrk32 = (int32_t)get32_le(p + 100u + 4u * i);

        const int64_t vel_q46 = (int64_t)((uint64_t)vel_lo | ((uint64_t)(uint32_t)(int32_t)vel_hi << 32u));
        const int64_t acc_q46 = (int64_t)((uint64_t)acc_lo | ((uint64_t)(uint32_t)(int32_t)acc_hi << 32u));
        const int64_t jrk_q46 = (int64_t)jrk32;

        if (dp_i == 0 && v1_i == 0 && vel_q46 == 0 && acc_q46 == 0 && jrk_q46 == 0) {
            dp_arr[i] = 0;
            end_rate[i] = 0;
            continue;
        }
        const uint32_t axis_cap_hz = (i < 3u) ? PVT_MAX_STEP_HZ : PVT_WRIST_MAX_STEP_HZ;
        const int16_t max_v_axis_raw = (i < 3u) ? 32160 : 8040;
        const uint64_t max_vq46_axis = (i < 3u)
            ? (((uint64_t)PVT_Q46_ONE * 201ULL) / 400ULL)
            : (((uint64_t)PVT_Q46_ONE * 202ULL) / 1600ULL);
        const uint64_t abs_dp = (dp_i < 0) ? (uint64_t)(-(int64_t)dp_i) : (uint64_t)dp_i;
        const uint64_t abs_acc = (acc_q46 < 0) ? (~(uint64_t)acc_q46 + 1ULL) : (uint64_t)acc_q46;

        const int64_t sig_err = (int64_t)(
            n_u64 * (uint64_t)vel_q46 + c2_sig * (uint64_t)acc_q46 + c3_sig * (uint64_t)jrk_q46
            - ((uint64_t)(int64_t)dp_i << 46u)
        );
        const uint64_t abs_sig_err = (sig_err < 0) ? (~(uint64_t)sig_err + 1ULL) : (uint64_t)sig_err;

        if (ROBOT_UNLIKELY((abs_dp * 400000ULL) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots) ||
                           v1_i > max_v_axis_raw || v1_i < -max_v_axis_raw ||
                           abs_acc > (1ULL << 44u) ||
                           abs_sig_err > n_u64)) {
            return 5;
        }
        uint64_t max_abs_v = 0ULL;
        int64_t vk_end = 0;
        for (unsigned oct = 0u; oct <= 8u; oct++) {
            const uint64_t ks = (oct == 8u) ? m1 : (((uint64_t)dt_slots * (uint64_t)oct) >> 3u);
            const uint64_t c2k = (ks * (ks >= 1u ? (ks - 1u) : 0ULL)) >> 1u;
            const int64_t vk = (int64_t)((uint64_t)vel_q46 + ks * (uint64_t)acc_q46 + c2k * (uint64_t)jrk_q46);
            const uint64_t avk = (vk < 0) ? (~(uint64_t)vk + 1ULL) : (uint64_t)vk;
            if (ROBOT_UNLIKELY(avk > max_vq46_axis)) return 5;
            if (oct == 8u) vk_end = vk;
            if (avk > max_abs_v) max_abs_v = avk;
        }
        const int64_t end_step_corr = (int64_t)((uint64_t)acc_q46 + m1 * (uint64_t)jrk_q46) >> 1;
        const int64_t v1_est_q46 = vk_end + end_step_corr;
        const int64_t v1_err_scaled = 125LL * v1_est_q46 - ((int64_t)v1_i << 37u);
        const uint64_t abs_v1_err = (v1_err_scaled < 0) ? (~(uint64_t)v1_err_scaled + 1ULL) : (uint64_t)v1_err_scaled;
        if (ROBOT_UNLIKELY(abs_v1_err > (250ULL << 37u))) return 5;

        const uint64_t cap_q32 = (i < 3u) ? (1ULL << 31u) : (1ULL << 29u);
        const uint64_t pk_q32 = max_abs_v >> 14u;
        if (safe_q24 > FEED_ONE_Q24 && (
            (abs_dp * 400000ULL * (uint64_t)safe_q24) > ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24) ||
            (pk_q32 * (uint64_t)safe_q24) > (cap_q32 * (uint64_t)FEED_ONE_Q24))) {
            uint32_t lo = FEED_ONE_Q24, hi = safe_q24;
            for (unsigned b = 0u; b < 10u; b++) {
                const uint32_t mid = (lo + hi) >> 1u;
                if ((abs_dp * 400000ULL * (uint64_t)mid) <= ((uint64_t)axis_cap_hz * (uint64_t)dt_slots * (uint64_t)FEED_ONE_Q24) &&
                    (pk_q32 * (uint64_t)mid) <= (cap_q32 * (uint64_t)FEED_ONE_Q24)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            safe_q24 = lo;
        }
        dp_arr[i] = dp_i;
        end_rate[i] = ((int32_t)v1_i * 25 + (v1_i >= 0 ? 2 : -2)) / 4;
    }

    if (out_dt_slots) *out_dt_slots = dt_slots;
    if (out_safe_feed_q24) *out_safe_feed_q24 = safe_q24;
    if (out_dp6) memcpy(out_dp6, dp_arr, sizeof(dp_arr));
    if (out_end_rate6) memcpy(out_end_rate6, end_rate, sizeof(end_rate));
    return 0;
}

__declspec(dllexport) int v461_pvt_q46_oracle_batch(
    int n_segs,
    const uint8_t *payloads_nx124,
    int32_t *out_first_bad_idx,
    int32_t *out_first_reason,
    uint32_t *out_min_safe_feed_q24
) {
    int err_cnt = 0;
    int32_t first_idx = -1;
    int32_t first_reason = 0;
    uint32_t min_sf = FEED_MAX_Q24;
    uint32_t dt_s = 0u, sf_q24 = 0u;
    int32_t dp6[AXES], er6[AXES];
    for (int k = 0; k < n_segs; k++) {
        const uint8_t *p = payloads_nx124 + (size_t)k * 124u;
        const int r = v461_pvt_prepare_q46_segment(p, &dt_s, &sf_q24, dp6, er6);
        if (r != 0) {
            err_cnt++;
            if (first_idx < 0) {
                first_idx = k;
                first_reason = r;
            }
        } else if (sf_q24 < min_sf) {
            min_sf = sf_q24;
        }
    }
    if (out_first_bad_idx) *out_first_bad_idx = first_idx;
    if (out_first_reason) *out_first_reason = first_reason;
    if (out_min_safe_feed_q24) *out_min_safe_feed_q24 = (n_segs > 0 && err_cnt < n_segs) ? min_sf : 0u;
    return err_cnt;
}
