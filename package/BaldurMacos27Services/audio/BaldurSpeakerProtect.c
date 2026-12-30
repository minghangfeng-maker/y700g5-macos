/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure integer fixed-point speaker protection DSP (48 kHz stereo).
 * Strictly zero floating-point types or FPU instructions so it is safe to run
 * directly inside the XNU kernel audio submission thread.
 */
#include "BaldurSpeakerProtect.h"

/* Q30 2nd-order Butterworth HPF @ 120 Hz, fs = 48000 Hz, Q = 1/sqrt(2) */
#define HPF_B0  1061881538LL   /*  0.988954248067 * 2^30 */
#define HPF_B1 (-2123763076LL) /* -1.977908496134 * 2^30 */
#define HPF_B2  1061881538LL   /*  0.988954248067 * 2^30 */
#define HPF_A1 (-2123632067LL) /* -1.977786483777 * 2^30 */
#define HPF_A2  1050152262LL   /*  0.978030508492 * 2^30 */

/* Q24 one-pole envelope coefficients at 48 kHz: round((1 - exp(-1/(tau*48000))) * 2^24) */
#define RMS_WIN_Q24   34916u   /* 10 ms symmetric RMS power averaging window */
#define PEAK_REL_Q24  17469u   /* 20 ms peak detector hold/decay */
#define COMP_ATK_Q24  34916u   /* 10 ms compressor attack */
#define COMP_REL_Q24   1748u   /* 200 ms compressor release */
#define RMS_ATK_Q24    2330u   /* 150 ms RMS cap attack */
#define RMS_REL_Q24     350u   /* 1000 ms RMS cap release */
#define LIM_REL_Q24    6989u   /* 50 ms limiter release */

/* Q16 dB parameters (1 dB = 65536) */
#define DB_FLOOR_Q16    (-120 * 65536)
#define COMP_THRESH_Q16 (-24 * 65536)
#define COMP_KNEE_Q16   (8 * 65536)
#define COMP_SLOPE_Q16  39322LL   /* (1 - 1/2.5) * 65536 = 0.6 * 65536 */
#define COMP_MAKEUP_Q16 (8 * 65536)

#define CAP_THRESH_Q16  (-14 * 65536)
#define CAP_KNEE_Q16    (3 * 65536)
#define CAP_SLOPE_Q16   58982LL   /* (1 - 1/10.0) * 65536 = 0.9 * 65536 */

/* Q23 linear limit @ -1.0 dBFS: round(10^(-1/20) * 2^23) */
#define LIMIT_Q23       7476355u
#define UNITY_Q24       (1u << 24)
#define MAX_Q23_CLAMP   (1LL << 28)

/* Conversion constants */
#define LOG2_TO_DB20_Q16 394566LL /* round(20 * log10(2) * 65536) */
#define LOG2_TO_DB10_Q16 197283LL /* round(10 * log10(2) * 65536) */
#define DB20_TO_LOG2_Q16  10885LL /* round((1 / (20 * log10(2))) * 65536) */

/* Q16 integer exponential decay factors for stream-boundary thermal memory retention */
#define CAP_DECAY_100MS_Q16  59300u /* round(exp(-0.1) * 65536), tau = 1000 ms */
#define CAP_DECAY_10MS_Q16   64884u /* round(exp(-0.01) * 65536), tau = 1000 ms */
#define COMP_DECAY_100MS_Q16 39747u /* round(exp(-0.5) * 65536), tau = 200 ms */
#define COMP_DECAY_10MS_Q16  62340u /* round(exp(-0.05) * 65536), tau = 200 ms */
#define PEAK_DECAY_100MS_Q16   442u /* round(exp(-5.0) * 65536), tau = 20 ms */
#define PEAK_DECAY_10MS_Q16  39747u /* round(exp(-0.5) * 65536), tau = 20 ms */
#define STREAM_DECAY_FULL_MS 5000ULL

/* 65-entry log2(1 + i/64) table in Q16 */
static const uint32_t kLog2Lut[65] = {
        0u,  1466u,  2909u,  4331u,  5732u,  7112u,  8473u,  9814u,
    11136u, 12440u, 13727u, 14996u, 16248u, 17484u, 18704u, 19909u,
    21098u, 22272u, 23433u, 24579u, 25711u, 26830u, 27936u, 29029u,
    30109u, 31178u, 32234u, 33279u, 34312u, 35334u, 36346u, 37346u,
    38336u, 39316u, 40286u, 41246u, 42196u, 43137u, 44068u, 44990u,
    45904u, 46809u, 47705u, 48593u, 49472u, 50344u, 51207u, 52063u,
    52911u, 53751u, 54584u, 55410u, 56229u, 57040u, 57845u, 58643u,
    59434u, 60219u, 60997u, 61769u, 62534u, 63294u, 64047u, 64794u,
    65536u
};

/* 65-entry 2^(i/64) table in Q24 */
static const uint32_t kExp2Lut[65] = {
    16777216u, 16959908u, 17144589u, 17331282u, 17520007u, 17710787u, 17903645u, 18098603u,
    18295684u, 18494911u, 18696307u, 18899897u, 19105703u, 19313750u, 19524063u, 19736666u,
    19951585u, 20168843u, 20388467u, 20610483u, 20834917u, 21061794u, 21291142u, 21522987u,
    21757357u, 21994279u, 22233781u, 22475891u, 22720638u, 22968049u, 23218155u, 23470984u,
    23726566u, 23984932u, 24246111u, 24510133u, 24777031u, 25046835u, 25319578u, 25595290u,
    25874004u, 26155754u, 26440571u, 26728490u, 27019544u, 27313768u, 27611195u, 27911861u,
    28215802u, 28523052u, 28833647u, 29147625u, 29465022u, 29785875u, 30110222u, 30438101u,
    30769550u, 31104608u, 31443315u, 31785710u, 32131834u, 32481727u, 32835430u, 33192984u,
    33554432u
};

static inline int64_t
clamp_i64(int64_t v, int64_t lo, int64_t hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint64_t
abs_i64(int64_t v)
{
    return v < 0 ? (uint64_t)(-(v + 1)) + 1ULL : (uint64_t)v;
}

/* Compute log2(x) in Q16 for any x > 0. */
static int32_t
fx_log2_u64_q16(uint64_t x)
{
    if (x == 0ULL) {
        return DB_FLOOR_Q16;
    }
    const unsigned bit = 63u - (unsigned)__builtin_clzll(x);
    /* Shift so MSB is at bit 16, yielding 16 fractional bits below it. */
    uint32_t frac;
    if (bit >= 16u) {
        frac = (uint32_t)((x >> (bit - 16u)) & 0xffffu);
    } else {
        frac = (uint32_t)((x << (16u - bit)) & 0xffffu);
    }
    const uint32_t idx = frac >> 10;       /* 0..63 */
    const uint32_t sub = frac & 0x3ffu;    /* 0..1023 */
    const uint32_t y0 = kLog2Lut[idx];
    const uint32_t y1 = kLog2Lut[idx + 1u];
    const uint32_t interp = y0 + (((y1 - y0) * sub) >> 10);
    return ((int32_t)bit << 16) + (int32_t)interp;
}

/* Convert Q30 power (1.0 full-scale = 1ULL << 30) to dBFS in Q16. */
static int32_t
pwr_q30_to_db_q16(uint64_t pwr_q30)
{
    if (pwr_q30 == 0ULL) {
        return DB_FLOOR_Q16;
    }
    const int64_t log2_rel = (int64_t)fx_log2_u64_q16(pwr_q30) - (30LL << 16);
    const int64_t db = (log2_rel * LOG2_TO_DB10_Q16) >> 16;
    return (int32_t)clamp_i64(db, DB_FLOOR_Q16, 24 * 65536);
}

/* Convert Q23 amplitude (1.0 full-scale = 1u << 23) to dBFS in Q16. */
static int32_t
amp_q23_to_db_q16(uint32_t amp_q23)
{
    if (amp_q23 == 0u) {
        return DB_FLOOR_Q16;
    }
    const int64_t log2_rel = (int64_t)fx_log2_u64_q16((uint64_t)amp_q23) - (23LL << 16);
    const int64_t db = (log2_rel * LOG2_TO_DB20_Q16) >> 16;
    return (int32_t)clamp_i64(db, DB_FLOOR_Q16, 24 * 65536);
}

/* Convert dB in Q16 (clamped to [-96, +18] dB) to Q24 linear gain. */
static uint32_t
db_q16_to_gain_q24(int32_t db_q16)
{
    if (db_q16 == 0) {
        return UNITY_Q24;
    }
    const int64_t clamped = clamp_i64((int64_t)db_q16, -96LL * 65536LL, 18LL * 65536LL);
    const int64_t log2_q16 = (clamped * DB20_TO_LOG2_Q16) >> 16;
    /* Floor integer part and fractional part in [0, 65535]. */
    int32_t ipart = (int32_t)(log2_q16 >> 16);
    uint32_t frac = (uint32_t)(log2_q16 & 0xffffLL);
    const uint32_t idx = frac >> 10;       /* 0..63 */
    const uint32_t sub = frac & 0x3ffu;    /* 0..1023 */
    const uint32_t e0 = kExp2Lut[idx];
    const uint32_t e1 = kExp2Lut[idx + 1u];
    uint64_t val = (uint64_t)e0 + ((((uint64_t)(e1 - e0)) * sub) >> 10);
    if (ipart >= 0) {
        if (ipart > 6) {
            ipart = 6;
        }
        val <<= (unsigned)ipart;
        if (val > 0x7fffffffULL) {
            val = 0x7fffffffULL;
        }
    } else {
        const unsigned rsh = (unsigned)(-ipart);
        val = (rsh >= 32u) ? 0ULL : (val >> rsh);
    }
    return (uint32_t)val;
}

/* Soft-knee gain reduction in Q16 dB (returns <= 0). */
static int32_t
soft_knee_gr_q16(int32_t det_db_q16, int32_t thresh_q16, int32_t knee_q16, int64_t slope_q16)
{
    const int64_t over = (int64_t)det_db_q16 - (int64_t)thresh_q16;
    const int64_t half_knee = (int64_t)knee_q16 / 2;
    if (over <= -half_knee) {
        return 0;
    }
    if (over < half_knee && knee_q16 > 0) {
        const int64_t t = over + half_knee;
        /* (t^2 / (2 * knee)) in Q16: t is Q16, 2*knee is Q16 -> t*t / (2*knee) is Q16. */
        const int64_t quad_q16 = (t * t) / (2LL * (int64_t)knee_q16);
        return (int32_t)(-((slope_q16 * quad_q16) >> 16));
    }
    return (int32_t)(-((slope_q16 * over) >> 16));
}

/* One-pole asymmetric smoother for uint64_t envelopes (alpha in Q24). */
static inline uint64_t
smooth_u64(uint64_t cur, uint64_t target, uint32_t atk_q24, uint32_t rel_q24)
{
    if (target >= cur) {
        const uint64_t diff = target - cur;
        const uint64_t step = (diff * (uint64_t)atk_q24) >> 24;
        return cur + ((step == 0ULL && diff > 0ULL) ? 1ULL : step);
    }
    const uint64_t diff = cur - target;
    const uint64_t step = (diff * (uint64_t)rel_q24) >> 24;
    return cur - ((step == 0ULL && diff > 0ULL) ? 1ULL : step);
}

/* One-pole asymmetric smoother for negative Q16 gain reduction (more negative = attack). */
static inline int32_t
smooth_gr_q16(int32_t cur, int32_t target, uint32_t atk_q24, uint32_t rel_q24)
{
    if (target < cur) {
        const uint64_t diff = (uint64_t)((int64_t)cur - (int64_t)target);
        const uint64_t step = (diff * (uint64_t)atk_q24) >> 24;
        const uint64_t delta = (step == 0ULL && diff > 0ULL) ? 1ULL : step;
        return (int32_t)((int64_t)cur - (int64_t)delta);
    }
    if (target > cur) {
        const uint64_t diff = (uint64_t)((int64_t)target - (int64_t)cur);
        const uint64_t step = (diff * (uint64_t)rel_q24) >> 24;
        const uint64_t delta = (step == 0ULL && diff > 0ULL) ? 1ULL : step;
        return (int32_t)((int64_t)cur + (int64_t)delta);
    }
    return cur;
}

static inline uint64_t
decay_u64_q16(uint64_t v, uint32_t factor_q16)
{
    return (v * (uint64_t)factor_q16) >> 16;
}

static inline int32_t
decay_neg_i32_q16(int32_t gr, uint32_t factor_q16)
{
    if (gr >= 0) {
        return 0;
    }
    const uint64_t mag = (uint64_t)(-(int64_t)gr);
    const uint64_t next = (mag * (uint64_t)factor_q16) >> 16;
    return -(int32_t)next;
}

void
baldur_spk_prot_stream_reset(BaldurSpkProt *p, uint64_t elapsed_ms)
{
    if (!p) {
        return;
    }
    /* Always flush audio-domain filter history and look-ahead queue across streams. */
    p->hpf[0].z1 = 0;
    p->hpf[0].z2 = 0;
    p->hpf[1].z1 = 0;
    p->hpf[1].z2 = 0;
    for (unsigned i = 0; i < BALDUR_SPK_PROT_LOOKAHEAD; ++i) {
        p->delay_l[i] = 0;
        p->delay_r[i] = 0;
        p->delay_pk[i] = 0u;
    }
    p->delay_pos = 0u;
    p->lim_gain = UNITY_Q24;

    if (elapsed_ms >= STREAM_DECAY_FULL_MS) {
        p->comp_rms_pwr[0] = 0ULL;
        p->comp_rms_pwr[1] = 0ULL;
        p->comp_peak_env = 0u;
        p->comp_gr_q16 = 0;
        p->cap_rms_pwr[0] = 0ULL;
        p->cap_rms_pwr[1] = 0ULL;
        p->cap_gr_q16 = 0;
        return;
    }
    if (elapsed_ms == 0ULL) {
        return;
    }

    const unsigned steps_100 = (unsigned)(elapsed_ms / 100ULL);
    const unsigned steps_10 = (unsigned)((elapsed_ms % 100ULL) / 10ULL);
    for (unsigned i = 0; i < steps_100; ++i) {
        p->cap_rms_pwr[0] = decay_u64_q16(p->cap_rms_pwr[0], CAP_DECAY_100MS_Q16);
        p->cap_rms_pwr[1] = decay_u64_q16(p->cap_rms_pwr[1], CAP_DECAY_100MS_Q16);
        p->cap_gr_q16 = decay_neg_i32_q16(p->cap_gr_q16, CAP_DECAY_100MS_Q16);
        p->comp_rms_pwr[0] = decay_u64_q16(p->comp_rms_pwr[0], COMP_DECAY_100MS_Q16);
        p->comp_rms_pwr[1] = decay_u64_q16(p->comp_rms_pwr[1], COMP_DECAY_100MS_Q16);
        p->comp_gr_q16 = decay_neg_i32_q16(p->comp_gr_q16, COMP_DECAY_100MS_Q16);
        p->comp_peak_env = (uint32_t)decay_u64_q16((uint64_t)p->comp_peak_env, PEAK_DECAY_100MS_Q16);
    }
    for (unsigned i = 0; i < steps_10; ++i) {
        p->cap_rms_pwr[0] = decay_u64_q16(p->cap_rms_pwr[0], CAP_DECAY_10MS_Q16);
        p->cap_rms_pwr[1] = decay_u64_q16(p->cap_rms_pwr[1], CAP_DECAY_10MS_Q16);
        p->cap_gr_q16 = decay_neg_i32_q16(p->cap_gr_q16, CAP_DECAY_10MS_Q16);
        p->comp_rms_pwr[0] = decay_u64_q16(p->comp_rms_pwr[0], COMP_DECAY_10MS_Q16);
        p->comp_rms_pwr[1] = decay_u64_q16(p->comp_rms_pwr[1], COMP_DECAY_10MS_Q16);
        p->comp_gr_q16 = decay_neg_i32_q16(p->comp_gr_q16, COMP_DECAY_10MS_Q16);
        p->comp_peak_env = (uint32_t)decay_u64_q16((uint64_t)p->comp_peak_env, PEAK_DECAY_10MS_Q16);
    }
}

void
baldur_spk_prot_reset(BaldurSpkProt *p)
{
    baldur_spk_prot_stream_reset(p, STREAM_DECAY_FULL_MS);
}

void
baldur_spk_prot_init(BaldurSpkProt *p)
{
    if (!p) {
        return;
    }
    baldur_spk_prot_reset(p);
    __atomic_store_n(&p->comp_hits, 0ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&p->rms_hits, 0ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&p->lim_hits, 0ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&p->peak_in, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&p->peak_out, 0u, __ATOMIC_RELAXED);
}

int64_t
baldur_spk_hpf_step(BaldurSpkHpfCh *ch, int64_t x_q23)
{
    /* Transposed Direct Form II with Q53 internal state and 1st-order error
     * feedback (rem = y_q53 - y * 2^30): puts a zero at DC on quantization
     * error, eliminating low-fc TDF-II deadband while keeping silence bit-exact 0. */
    const int64_t y_q53 = HPF_B0 * x_q23 + ch->z1;
    const int64_t y = (y_q53 + (1LL << 29)) >> 30;
    const int64_t rem = y_q53 - y * (1LL << 30);
    ch->z1 = HPF_B1 * x_q23 - HPF_A1 * y + ch->z2 + rem;
    ch->z2 = HPF_B2 * x_q23 - HPF_A2 * y;
    return clamp_i64(y, -MAX_Q23_CLAMP, MAX_Q23_CLAMP);
}

void
baldur_spk_prot_process_frame(BaldurSpkProt *p, int32_t *l, int32_t *r)
{
    if (!p || !l || !r) {
        return;
    }

    /* Clamp arbitrary int32_t safely into int16_t domain without UB on INT32_MIN. */
    const int64_t in_l = clamp_i64((int64_t)*l, -32768LL, 32767LL);
    const int64_t in_r = clamp_i64((int64_t)*r, -32768LL, 32767LL);

    const uint32_t abs_in_l = (uint32_t)abs_i64(in_l);
    const uint32_t abs_in_r = (uint32_t)abs_i64(in_r);
    const uint32_t in_pk = abs_in_l > abs_in_r ? abs_in_l : abs_in_r;
    if (in_pk > __atomic_load_n(&p->peak_in, __ATOMIC_RELAXED)) {
        __atomic_store_n(&p->peak_in, in_pk, __ATOMIC_RELAXED);
    }

    /* Scale int16 to Q23 (32768 -> 2^23) using signed multiply (no negative left-shift UB). */
    int64_t yl = baldur_spk_hpf_step(&p->hpf[0], in_l * 256LL);
    int64_t yr = baldur_spk_hpf_step(&p->hpf[1], in_r * 256LL);

    /* Stage 2: Gentle stereo-linked compressor (2.5:1 @ -24 dBFS, knee 8 dB, +8 dB makeup).
     * Track L and R RMS power independently and drive stereo-linked GR from max(L, R) so a
     * mono full-scale channel gets the same thermal limiting as stereo without crosstalk. */
    {
        const uint64_t al = abs_i64(yl);
        const uint64_t ar = abs_i64(yr);
        const uint64_t pk64 = al > ar ? al : ar;
        const uint32_t pk = pk64 > 0x7fffffffULL ? 0x7fffffffu : (uint32_t)pk64;
        const uint64_t pwr_l = (al * al) >> 16;
        const uint64_t pwr_r = (ar * ar) >> 16;

        p->comp_rms_pwr[0] = smooth_u64(p->comp_rms_pwr[0], pwr_l, RMS_WIN_Q24, RMS_WIN_Q24);
        p->comp_rms_pwr[1] = smooth_u64(p->comp_rms_pwr[1], pwr_r, RMS_WIN_Q24, RMS_WIN_Q24);
        const uint64_t comp_pwr_max = p->comp_rms_pwr[0] > p->comp_rms_pwr[1]
            ? p->comp_rms_pwr[0] : p->comp_rms_pwr[1];
        if (pk >= p->comp_peak_env) {
            p->comp_peak_env = pk;
        } else {
            p->comp_peak_env = (uint32_t)smooth_u64((uint64_t)p->comp_peak_env, (uint64_t)pk,
                                                    UNITY_Q24, PEAK_REL_Q24);
        }

        const int32_t rms_db = pwr_q30_to_db_q16(comp_pwr_max);
        const int32_t peak_db = amp_q23_to_db_q16(p->comp_peak_env);
        const int32_t det_db = (rms_db + peak_db) / 2; /* RMS/peak = 0.5 */

        const int32_t target_gr = soft_knee_gr_q16(det_db, COMP_THRESH_Q16, COMP_KNEE_Q16, COMP_SLOPE_Q16);
        p->comp_gr_q16 = smooth_gr_q16(p->comp_gr_q16, target_gr, COMP_ATK_Q24, COMP_REL_Q24);
        if (p->comp_gr_q16 < 0) {
            __atomic_store_n(&p->comp_hits,
                             __atomic_load_n(&p->comp_hits, __ATOMIC_RELAXED) + 1ULL,
                             __ATOMIC_RELAXED);
        }
        const uint32_t g_comp = db_q16_to_gain_q24(p->comp_gr_q16 + COMP_MAKEUP_Q16);
        yl = clamp_i64((yl * (int64_t)g_comp) >> 24, -MAX_Q23_CLAMP, MAX_Q23_CLAMP);
        yr = clamp_i64((yr * (int64_t)g_comp) >> 24, -MAX_Q23_CLAMP, MAX_Q23_CLAMP);
    }

    /* Stage 3: Slow thermal RMS cap (10:1 @ -14 dBFS, knee 3 dB, 0 dB makeup).
     * Per-channel RMS power with max(L, R) linkage keeps single-speaker thermal load bounded. */
    {
        const uint64_t al = abs_i64(yl);
        const uint64_t ar = abs_i64(yr);
        const uint64_t pwr_l = (al * al) >> 16;
        const uint64_t pwr_r = (ar * ar) >> 16;

        p->cap_rms_pwr[0] = smooth_u64(p->cap_rms_pwr[0], pwr_l, RMS_WIN_Q24, RMS_WIN_Q24);
        p->cap_rms_pwr[1] = smooth_u64(p->cap_rms_pwr[1], pwr_r, RMS_WIN_Q24, RMS_WIN_Q24);
        const uint64_t cap_pwr_max = p->cap_rms_pwr[0] > p->cap_rms_pwr[1]
            ? p->cap_rms_pwr[0] : p->cap_rms_pwr[1];
        const int32_t rms_db = pwr_q30_to_db_q16(cap_pwr_max);
        const int32_t target_gr = soft_knee_gr_q16(rms_db, CAP_THRESH_Q16, CAP_KNEE_Q16, CAP_SLOPE_Q16);
        p->cap_gr_q16 = smooth_gr_q16(p->cap_gr_q16, target_gr, RMS_ATK_Q24, RMS_REL_Q24);
        if (p->cap_gr_q16 < 0) {
            __atomic_store_n(&p->rms_hits,
                             __atomic_load_n(&p->rms_hits, __ATOMIC_RELAXED) + 1ULL,
                             __ATOMIC_RELAXED);
        }
        const uint32_t g_cap = db_q16_to_gain_q24(p->cap_gr_q16);
        yl = clamp_i64((yl * (int64_t)g_cap) >> 24, -MAX_Q23_CLAMP, MAX_Q23_CLAMP);
        yr = clamp_i64((yr * (int64_t)g_cap) >> 24, -MAX_Q23_CLAMP, MAX_Q23_CLAMP);
    }

    /* Stage 4: Look-ahead peak limiter @ -1.0 dBFS (64 samples = 1.33 ms, 50 ms release). */
    {
        const uint32_t pos = p->delay_pos;
        const int64_t dl = (int64_t)p->delay_l[pos];
        const int64_t dr = (int64_t)p->delay_r[pos];

        const uint64_t al = abs_i64(yl);
        const uint64_t ar = abs_i64(yr);
        const uint64_t pk64 = al > ar ? al : ar;
        const uint32_t cur_pk = pk64 > 0x7fffffffULL ? 0x7fffffffu : (uint32_t)pk64;

        p->delay_l[pos] = (int32_t)yl;
        p->delay_r[pos] = (int32_t)yr;
        p->delay_pk[pos] = cur_pk;
        p->delay_pos = (pos + 1u) & (BALDUR_SPK_PROT_LOOKAHEAD - 1u);

        uint32_t win_pk = 0u;
        for (unsigned i = 0; i < BALDUR_SPK_PROT_LOOKAHEAD; ++i) {
            if (p->delay_pk[i] > win_pk) {
                win_pk = p->delay_pk[i];
            }
        }

        const uint32_t target_g = (win_pk > LIMIT_Q23)
            ? (uint32_t)(((uint64_t)LIMIT_Q23 << 24) / (uint64_t)win_pk)
            : UNITY_Q24;

        if (target_g < p->lim_gain) {
            const uint32_t diff = p->lim_gain - target_g;
            const uint32_t step = (diff + 7u) >> 3;
            p->lim_gain = (step >= diff) ? target_g : (p->lim_gain - step);
        } else if (target_g > p->lim_gain) {
            const uint32_t diff = target_g - p->lim_gain;
            const uint32_t step = (uint32_t)(((uint64_t)diff * (uint64_t)LIM_REL_Q24) >> 24);
            p->lim_gain += (step == 0u) ? 1u : step;
            if (p->lim_gain > target_g) {
                p->lim_gain = target_g;
            }
        }

        const int64_t out_l_q23 = (dl * (int64_t)p->lim_gain) >> 24;
        const int64_t out_r_q23 = (dr * (int64_t)p->lim_gain) >> 24;

        /* Round Q23 back to int16_t; 0 maps bit-exactly to 0. */
        int64_t out_l = (out_l_q23 >= 0) ? ((out_l_q23 + 128LL) >> 8) : -(((-out_l_q23) + 128LL) >> 8);
        int64_t out_r = (out_r_q23 >= 0) ? ((out_r_q23 + 128LL) >> 8) : -(((-out_r_q23) + 128LL) >> 8);

        const int clamped = (out_l > BALDUR_SPK_PROT_LIMIT_S16 || out_l < -BALDUR_SPK_PROT_LIMIT_S16 ||
                             out_r > BALDUR_SPK_PROT_LIMIT_S16 || out_r < -BALDUR_SPK_PROT_LIMIT_S16);
        if (p->lim_gain < UNITY_Q24 || clamped) {
            __atomic_store_n(&p->lim_hits,
                             __atomic_load_n(&p->lim_hits, __ATOMIC_RELAXED) + 1ULL,
                             __ATOMIC_RELAXED);
        }
        out_l = clamp_i64(out_l, -BALDUR_SPK_PROT_LIMIT_S16, BALDUR_SPK_PROT_LIMIT_S16);
        out_r = clamp_i64(out_r, -BALDUR_SPK_PROT_LIMIT_S16, BALDUR_SPK_PROT_LIMIT_S16);

        const uint32_t abs_out_l = (uint32_t)abs_i64(out_l);
        const uint32_t abs_out_r = (uint32_t)abs_i64(out_r);
        const uint32_t out_pk = abs_out_l > abs_out_r ? abs_out_l : abs_out_r;
        if (out_pk > __atomic_load_n(&p->peak_out, __ATOMIC_RELAXED)) {
            __atomic_store_n(&p->peak_out, out_pk, __ATOMIC_RELAXED);
        }

        *l = (int32_t)out_l;
        *r = (int32_t)out_r;
    }
}
