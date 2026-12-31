// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 unit test for BaldurSpeakerProtect (integer fixed-point speaker protection chain).
#include "../BaldurSpeakerProtect.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFs = static_cast<double>(BALDUR_SPK_PROT_SAMPLE_RATE);

void fail(const char *msg) {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    std::exit(1);
}

#define CHECK(cond, msg) do { if (!(cond)) fail(msg); } while (0)

double toDbfs(double rms) {
    return (rms <= 0.0) ? -140.0 : 20.0 * std::log10(rms / 32768.0);
}

// 1. Standalone HPF @ 120 Hz: strong 50 Hz / 20 Hz attenuation, DC blocked, 1 kHz flat.
void testHpfResponse() {
    auto measureHpfDb = [](double freqHz) {
        BaldurSpkHpfCh ch = {0, 0};
        const int settle = 24000;
        const int measure = 24000;
        double inSq = 0.0, outSq = 0.0;
        for (int n = 0; n < settle + measure; ++n) {
            const double s = std::sin(2.0 * kPi * freqHz * n / kFs);
            const int64_t x = static_cast<int64_t>(std::llround(s * 20000.0)) * 256LL;
            const int64_t y = baldur_spk_hpf_step(&ch, x);
            if (n >= settle) {
                const double xd = static_cast<double>(x);
                const double yd = static_cast<double>(y);
                inSq += xd * xd;
                outSq += yd * yd;
            }
        }
        return 10.0 * std::log10(outSq / inSq);
    };

    const double g20 = measureHpfDb(20.0);
    const double g50 = measureHpfDb(50.0);
    const double g120 = measureHpfDb(120.0);
    const double g1000 = measureHpfDb(1000.0);
    std::printf("HPF: 20Hz=%.2f dB, 50Hz=%.2f dB, 120Hz=%.2f dB, 1kHz=%.3f dB\n",
                g20, g50, g120, g1000);
    CHECK(g20 < -29.0 && g20 > -33.0, "HPF 20 Hz should be ~-31.1 dB");
    CHECK(g50 < -14.5 && g50 > -16.5, "HPF 50 Hz should be ~-15.3 dB");
    CHECK(g120 < -2.5 && g120 > -3.5, "HPF 120 Hz should be ~-3.0 dB");
    CHECK(std::fabs(g1000) < 0.1, "HPF 1 kHz should be flat (~0 dB)");

    // DC rejection check
    BaldurSpkHpfCh dc = {0, 0};
    int64_t last = 0;
    for (int n = 0; n < 48000; ++n) {
        last = baldur_spk_hpf_step(&dc, 16384LL * 256LL);
    }
    CHECK(std::llabs(last) < 256LL, "HPF must block DC offset");
}

// 2. Full chain 50 Hz vs 1 kHz attenuation at low/mid level (-30 dBFS, linear region of compressor).
void testFullChain50HzAttenuation() {
    auto runChainRmsDb = [](double freqHz, double amp) {
        BaldurSpkProt p;
        baldur_spk_prot_init(&p);
        const int settle = 24000;
        const int measure = 24000;
        double outSq = 0.0;
        for (int n = 0; n < settle + measure; ++n) {
            const int32_t s = static_cast<int32_t>(std::llround(amp * std::sin(2.0 * kPi * freqHz * n / kFs)));
            int32_t l = s, r = s;
            baldur_spk_prot_process_frame(&p, &l, &r);
            if (n >= settle) {
                outSq += static_cast<double>(l) * l;
            }
        }
        return toDbfs(std::sqrt(outSq / measure));
    };

    const double ampMinus30 = 32768.0 * std::pow(10.0, -30.0 / 20.0);
    const double out50 = runChainRmsDb(50.0, ampMinus30);
    const double out1k = runChainRmsDb(1000.0, ampMinus30);
    const double diff = out50 - out1k;
    std::printf("Full chain @ -30 dBFS peak: 50Hz=%.2f dBFS, 1kHz=%.2f dBFS, diff=%.2f dB\n",
                out50, out1k, diff);
    CHECK(diff < -14.0, "50 Hz must be strongly attenuated (>=14 dB below 1 kHz) through full chain");
    // Quiet 1 kHz (-30 dBFS peak = -33 dBFS RMS) must stay transparent (unity gain, 0 dB makeup)
    // so low macOS volume steps remain gentle and linear.
    CHECK(out1k > -34.0 && out1k < -32.0, "Quiet 1 kHz should stay near unity gain (~-33 dBFS RMS, 0 dB makeup)");
}

// 3. Sustained 1 kHz full-scale sine: steady-state RMS capped (~-13.3 dBFS) and peak <= -1 dBFS.
void testSustained1kHzFullScale() {
    BaldurSpkProt p;
    baldur_spk_prot_init(&p);

    const int settle = 96000;   // 2.0 s to let 150 ms RMS cap fully converge
    const int measure = 48000;  // 1.0 s steady state
    int32_t maxPeakAll = 0;
    int32_t maxPeakSteady = 0;
    double sumSq = 0.0;

    for (int n = 0; n < settle + measure; ++n) {
        const int32_t s = static_cast<int32_t>(std::llround(32767.0 * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
        int32_t l = s, r = s;
        baldur_spk_prot_process_frame(&p, &l, &r);
        const int32_t pk = std::max(std::abs(l), std::abs(r));
        if (pk > maxPeakAll) maxPeakAll = pk;
        if (n >= settle) {
            if (pk > maxPeakSteady) maxPeakSteady = pk;
            sumSq += 0.5 * (static_cast<double>(l) * l + static_cast<double>(r) * r);
        }
    }
    const double steadyRmsDb = toDbfs(std::sqrt(sumSq / measure));
    const double maxPeakDb = toDbfs(static_cast<double>(maxPeakAll));
    std::printf("1kHz 0dBFS sustained: steady_rms=%.2f dBFS, max_peak=%d (%.2f dBFS), steady_peak=%d, rms_hits=%llu, lim_hits=%llu\n",
                steadyRmsDb, maxPeakAll, maxPeakDb, maxPeakSteady,
                static_cast<unsigned long long>(p.rms_hits),
                static_cast<unsigned long long>(p.lim_hits));
    CHECK(maxPeakAll <= BALDUR_SPK_PROT_LIMIT_S16, "Peak must NEVER exceed -1 dBFS (29204)");
    CHECK(steadyRmsDb <= -12.5 && steadyRmsDb >= -15.0, "Sustained 0 dBFS RMS must be capped around -13.3 dBFS");
    CHECK(p.rms_hits > 0 && p.comp_hits > 0, "Both compressor and RMS cap must engage on 0 dBFS sine");
}

// 4. Silence pass-through: exact zero output, zero noise floor, zero hits.
void testSilencePassthrough() {
    BaldurSpkProt p;
    baldur_spk_prot_init(&p);
    for (int n = 0; n < 48000; ++n) {
        int32_t l = 0, r = 0;
        baldur_spk_prot_process_frame(&p, &l, &r);
        CHECK(l == 0 && r == 0, "Silence input must produce bit-exact zero output");
    }
    CHECK(p.comp_hits == 0 && p.rms_hits == 0 && p.lim_hits == 0, "Silence must not trigger dynamics");
    CHECK(p.peak_in == 0 && p.peak_out == 0, "Silence peaks must stay 0");
    std::printf("Silence passthrough: OK (bit-exact 0, 0 hits)\n");
}

// 5. Stereo L/R HPF independence: 50 Hz on L, 1 kHz on R.
void testStereoIndependence() {
    BaldurSpkProt p;
    baldur_spk_prot_init(&p);
    const int settle = 24000;
    const int measure = 24000;
    const double amp = 32768.0 * std::pow(10.0, -28.0 / 20.0);
    double lSq = 0.0, rSq = 0.0;
    for (int n = 0; n < settle + measure; ++n) {
        int32_t l = static_cast<int32_t>(std::llround(amp * std::sin(2.0 * kPi * 50.0 * n / kFs)));
        int32_t r = static_cast<int32_t>(std::llround(amp * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
        baldur_spk_prot_process_frame(&p, &l, &r);
        if (n >= settle) {
            lSq += static_cast<double>(l) * l;
            rSq += static_cast<double>(r) * r;
        }
    }
    const double lDb = toDbfs(std::sqrt(lSq / measure));
    const double rDb = toDbfs(std::sqrt(rSq / measure));
    std::printf("Stereo independence (L=50Hz, R=1kHz): L=%.2f dBFS, R=%.2f dBFS, delta=%.2f dB\n",
                lDb, rDb, lDb - rDb);
    CHECK(lDb - rDb < -14.0, "L (50 Hz) must stay >=14 dB below R (1 kHz) with independent HPF state");

    // Also test R silent while L has 1 kHz: R must remain bit-exact zero!
    baldur_spk_prot_reset(&p);
    for (int n = 0; n < 4800; ++n) {
        int32_t l = static_cast<int32_t>(std::llround(10000.0 * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
        int32_t r = 0;
        baldur_spk_prot_process_frame(&p, &l, &r);
        CHECK(r == 0, "Silent right channel must remain bit-exact zero when left channel plays");
    }
    std::printf("Stereo crosstalk check (L active, R=0): OK (R bit-exact 0)\n");
}

// 6. Boundary inputs: INT16_MIN, INT16_MAX, INT32_MIN, INT32_MAX, alternating extremes, burst impulses.
void testBoundaryAndTransients() {
    BaldurSpkProt p;
    baldur_spk_prot_init(&p);

    const int32_t extremes[][2] = {
        { INT16_MIN, INT16_MAX },
        { INT16_MAX, INT16_MIN },
        { INT32_MIN, INT32_MAX },
        { INT32_MAX, INT32_MIN },
        { INT32_MIN, INT32_MIN },
        { INT32_MAX, INT32_MAX },
        { -32768, -32768 },
        { 32767, 32767 },
    };
    for (int rep = 0; rep < 200; ++rep) {
        for (const auto &pair : extremes) {
            int32_t l = pair[0], r = pair[1];
            baldur_spk_prot_process_frame(&p, &l, &r);
            CHECK(l >= -BALDUR_SPK_PROT_LIMIT_S16 && l <= BALDUR_SPK_PROT_LIMIT_S16, "L extreme exceeded -1 dBFS");
            CHECK(r >= -BALDUR_SPK_PROT_LIMIT_S16 && r <= BALDUR_SPK_PROT_LIMIT_S16, "R extreme exceeded -1 dBFS");
        }
    }
    CHECK(p.lim_hits > 0, "Limiter must engage on full-scale transient bursts");

    // Reset must completely clear state so subsequent silence is immediately 0.
    baldur_spk_prot_reset(&p);
    for (int n = 0; n < 256; ++n) {
        int32_t l = 0, r = 0;
        baldur_spk_prot_process_frame(&p, &l, &r);
        CHECK(l == 0 && r == 0, "Reset must clear all filter and look-ahead delay state");
    }
    std::printf("Boundaries (INT16_MIN/INT32_MIN/transients/reset): OK (lim_hits=%llu)\n",
                static_cast<unsigned long long>(p.lim_hits));
}

// 7. Mono full-scale 1 kHz (L active, R=0 and R active, L=0): active channel must match stereo thermal cap.
void testMono1kHzMatchesStereo() {
    auto measureSteadyRms = [](bool leftActive, bool rightActive) {
        BaldurSpkProt p;
        baldur_spk_prot_init(&p);
        const int settle = 96000;
        const int measure = 48000;
        double sumSq = 0.0;
        for (int n = 0; n < settle + measure; ++n) {
            const int32_t s = static_cast<int32_t>(std::llround(32767.0 * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
            int32_t l = leftActive ? s : 0;
            int32_t r = rightActive ? s : 0;
            baldur_spk_prot_process_frame(&p, &l, &r);
            CHECK(std::abs(l) <= BALDUR_SPK_PROT_LIMIT_S16 && std::abs(r) <= BALDUR_SPK_PROT_LIMIT_S16,
                  "Mono/stereo peak must never exceed -1 dBFS");
            if (!leftActive) CHECK(l == 0, "Silent left channel must stay bit-exact 0");
            if (!rightActive) CHECK(r == 0, "Silent right channel must stay bit-exact 0");
            if (n >= settle) {
                if (leftActive && rightActive) {
                    sumSq += 0.5 * (static_cast<double>(l) * l + static_cast<double>(r) * r);
                } else if (leftActive) {
                    sumSq += static_cast<double>(l) * l;
                } else {
                    sumSq += static_cast<double>(r) * r;
                }
            }
        }
        return toDbfs(std::sqrt(sumSq / measure));
    };

    const double stereoDb = measureSteadyRms(true, true);
    const double monoLDb = measureSteadyRms(true, false);
    const double monoRDb = measureSteadyRms(false, true);
    std::printf("Mono vs Stereo 1kHz 0dBFS: stereo=%.3f dBFS, monoL=%.3f dBFS, monoR=%.3f dBFS\n",
                stereoDb, monoLDb, monoRDb);
    CHECK(monoLDb <= -12.5 && monoLDb >= -15.0, "Mono L steady RMS must stay in [-15.0, -12.5] dBFS");
    CHECK(monoRDb <= -12.5 && monoRDb >= -15.0, "Mono R steady RMS must stay in [-15.0, -12.5] dBFS");
    CHECK(std::fabs(monoLDb - stereoDb) < 0.3, "Mono L RMS must match stereo within 0.3 dB");
    CHECK(std::fabs(monoRDb - stereoDb) < 0.3, "Mono R RMS must match stereo within 0.3 dB");
}

// 8. Stream-boundary reset: preserves thermal memory on short gaps, clears HPF/delay line, decays to 0 on long idle.
void testStreamResetThermalMemory() {
    BaldurSpkProt p;
    baldur_spk_prot_init(&p);

    // Heat up thermal envelopes with 1.5 s of full-scale 1 kHz sine.
    for (int n = 0; n < 72000; ++n) {
        const int32_t s = static_cast<int32_t>(std::llround(32767.0 * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
        int32_t l = s, r = s;
        baldur_spk_prot_process_frame(&p, &l, &r);
    }
    const int32_t capGrHot = p.cap_gr_q16;
    const uint64_t capPwrHot = p.cap_rms_pwr[0];
    CHECK(capGrHot < -65536, "Expected substantial thermal GR after 1.5 s 0 dBFS sine");
    CHECK(capPwrHot > 0ULL, "Expected nonzero thermal RMS power after 1.5 s 0 dBFS sine");

    // Short 50 ms stop/start gap: delay line & HPF must be flushed, thermal memory must remain engaged.
    baldur_spk_prot_stream_reset(&p, 50ULL);
    CHECK(p.hpf[0].z1 == 0 && p.hpf[0].z2 == 0 && p.hpf[1].z1 == 0 && p.hpf[1].z2 == 0,
          "stream_reset must zero HPF state");
    CHECK(p.lim_gain == (1u << 24), "stream_reset must reset limiter gain");
    CHECK(p.cap_gr_q16 < capGrHot / 2, "50 ms stream_reset must retain majority of thermal GR");
    CHECK(p.cap_rms_pwr[0] > capPwrHot / 2, "50 ms stream_reset must retain majority of thermal RMS power");

    // Snapshot immediately after the single 50 ms reset to compare first 10 ms output vs cold start.
    BaldurSpkProt hotCopy = p;
    BaldurSpkProt cold;
    baldur_spk_prot_init(&cold);
    double hotSq = 0.0, coldSq = 0.0;
    const int burstMeasure = 480; // 10 ms after 64-frame look-ahead latency
    for (int n = 0; n < static_cast<int>(BALDUR_SPK_PROT_LOOKAHEAD) + burstMeasure; ++n) {
        const int32_t s = static_cast<int32_t>(std::llround(32767.0 * std::sin(2.0 * kPi * 1000.0 * n / kFs)));
        int32_t hl = s, hr = s, cl = s, cr = s;
        baldur_spk_prot_process_frame(&hotCopy, &hl, &hr);
        baldur_spk_prot_process_frame(&cold, &cl, &cr);
        if (n >= static_cast<int>(BALDUR_SPK_PROT_LOOKAHEAD)) {
            hotSq += static_cast<double>(hl) * hl;
            coldSq += static_cast<double>(cl) * cl;
        }
    }
    const double hotBurstDb = toDbfs(std::sqrt(hotSq / burstMeasure));
    const double coldBurstDb = toDbfs(std::sqrt(coldSq / burstMeasure));
    std::printf("Stream reset 50ms burst (first 10ms): hot=%.2f dBFS vs cold=%.2f dBFS (cap_gr_hot=%d -> %d)\n",
                hotBurstDb, coldBurstDb, capGrHot, p.cap_gr_q16);
    CHECK(hotBurstDb < coldBurstDb - 3.0, "Rapid restart after 50 ms must keep burst attenuated (>=3 dB) vs cold start");

    // Verify zero click/residual audio on immediate silence after stream_reset.
    for (int n = 0; n < 128; ++n) {
        int32_t l = 0, r = 0;
        baldur_spk_prot_process_frame(&p, &l, &r);
        CHECK(l == 0 && r == 0, "stream_reset must flush look-ahead queue so silence is bit-exact 0");
    }

    // Long 6000 ms idle: full thermal decay to 0.
    baldur_spk_prot_stream_reset(&p, 6000ULL);
    CHECK(p.cap_rms_pwr[0] == 0ULL && p.cap_rms_pwr[1] == 0ULL && p.cap_gr_q16 == 0,
          "6000 ms stream_reset must fully clear thermal cap state");
    CHECK(p.comp_rms_pwr[0] == 0ULL && p.comp_rms_pwr[1] == 0ULL && p.comp_gr_q16 == 0 && p.comp_peak_env == 0u,
          "6000 ms stream_reset must fully clear compressor state");
    for (int n = 0; n < 128; ++n) {
        int32_t l = 0, r = 0;
        baldur_spk_prot_process_frame(&p, &l, &r);
        CHECK(l == 0 && r == 0, "6000 ms stream_reset silence must be bit-exact 0");
    }
    std::printf("Stream reset thermal memory (50ms retain / 6000ms clear): OK\n");
}

}  // namespace

int main() {
    testHpfResponse();
    testFullChain50HzAttenuation();
    testSustained1kHzFullScale();
    testSilencePassthrough();
    testStereoIndependence();
    testBoundaryAndTransients();
    testMono1kHzMatchesStereo();
    testStreamResetThermalMemory();
    std::printf("ALL SPEAKER PROTECT TESTS PASSED!\n");
    return 0;
}
