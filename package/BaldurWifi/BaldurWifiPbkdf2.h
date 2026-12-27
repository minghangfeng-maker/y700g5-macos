// SPDX-License-Identifier: BSD-2-Clause-Patent
// WPA2-PSK PMK derivation in kernel: PMK = PBKDF2-HMAC-SHA1(passphrase, SSID, 4096, 32 bytes)
// per IEEE 802.11i-2004 H.4 / RFC 2898 / RFC 2104 / FIPS 180-1. Wipes all stack secrets before return.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

struct baldur_sha1 {
    uint32_t h[5];
    uint64_t n;
    uint8_t b[64];
};

static inline uint32_t baldur_rol32(uint32_t x, unsigned s) {
    return (x << s) | (x >> (32u - s));
}

static inline void baldur_sha1_block(uint32_t h[5], const uint8_t *p) {
    uint32_t w[80], a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) |
               ((uint32_t)p[4 * i + 2] << 8) | p[4 * i + 3];
    }
    for (int i = 16; i < 80; i++) {
        w[i] = baldur_rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1u);
    }
    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20) {
            f = (b & c) | (~b & d); k = 0x5a827999u;
        } else if (i < 40) {
            f = b ^ c ^ d; k = 0x6ed9eba1u;
        } else if (i < 60) {
            f = (b & c) | (b & d) | (c & d); k = 0x8f1bbcdcu;
        } else {
            f = b ^ c ^ d; k = 0xca62c1d6u;
        }
        const uint32_t t = baldur_rol32(a, 5u) + f + e + k + w[i];
        e = d; d = c; c = baldur_rol32(b, 30u); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    volatile uint8_t *vw = reinterpret_cast<volatile uint8_t *>(w);
    for (size_t i = 0; i < sizeof(w); i++) vw[i] = 0;
}

static inline void baldur_sha1_init(struct baldur_sha1 *s) {
    s->h[0] = 0x67452301u; s->h[1] = 0xefcdab89u; s->h[2] = 0x98badcfeu;
    s->h[3] = 0x10325476u; s->h[4] = 0xc3d2e1f0u;
    s->n = 0;
}

static inline void baldur_sha1_update(struct baldur_sha1 *s, const uint8_t *p, size_t len) {
    while (len > 0) {
        const size_t at = (size_t)(s->n & 63u);
        const size_t take = (64u - at) < len ? (64u - at) : len;
        memcpy(s->b + at, p, take);
        s->n += take; p += take; len -= take;
        if ((s->n & 63u) == 0u) baldur_sha1_block(s->h, s->b);
    }
}

static inline void baldur_sha1_final(struct baldur_sha1 *s, uint8_t out[20]) {
    const uint64_t bits = s->n * 8u;
    const uint8_t pad = 0x80u, z = 0u;
    uint8_t len[8];
    baldur_sha1_update(s, &pad, 1u);
    while ((s->n & 63u) != 56u) baldur_sha1_update(s, &z, 1u);
    for (int i = 0; i < 8; i++) len[i] = (uint8_t)(bits >> (56 - 8 * i));
    baldur_sha1_update(s, len, 8u);
    for (int i = 0; i < 20; i++) out[i] = (uint8_t)(s->h[i / 4] >> (24 - 8 * (i % 4)));
    volatile uint8_t *vs = reinterpret_cast<volatile uint8_t *>(s);
    for (size_t i = 0; i < sizeof(*s); i++) vs[i] = 0;
}

static inline void baldur_hmac_sha1_keys(const uint8_t *key, size_t klen,
                                         struct baldur_sha1 *in, struct baldur_sha1 *out) {
    uint8_t k[64], t[20];
    memset(k, 0, sizeof(k));
    if (klen > 64u) {
        baldur_sha1_init(in);
        baldur_sha1_update(in, key, klen);
        baldur_sha1_final(in, t);
        memcpy(k, t, 20u);
    } else {
        memcpy(k, key, klen);
    }
    for (int i = 0; i < 64; i++) k[i] ^= 0x36u;
    baldur_sha1_init(in);
    baldur_sha1_update(in, k, 64u);
    for (int i = 0; i < 64; i++) k[i] ^= (0x36u ^ 0x5cu);
    baldur_sha1_init(out);
    baldur_sha1_update(out, k, 64u);
    volatile uint8_t *vk = k, *vt = t;
    for (size_t i = 0; i < sizeof(k); i++) vk[i] = 0;
    for (size_t i = 0; i < sizeof(t); i++) vt[i] = 0;
}

static inline void baldur_hmac_sha1_run(const struct baldur_sha1 *in, const struct baldur_sha1 *out,
                                        const uint8_t *a, size_t alen,
                                        const uint8_t *b, size_t blen, uint8_t mac[20]) {
    struct baldur_sha1 s = *in;
    baldur_sha1_update(&s, a, alen);
    if (blen) baldur_sha1_update(&s, b, blen);
    baldur_sha1_final(&s, mac);
    s = *out;
    baldur_sha1_update(&s, mac, 20u);
    baldur_sha1_final(&s, mac);
}

static inline void baldur_pbkdf2_sha1(const uint8_t *pw, size_t pwlen,
                                      const uint8_t *salt, size_t slen,
                                      uint32_t iterations, uint8_t *out, size_t outlen) {
    struct baldur_sha1 in, outer;
    uint8_t u[20], t[20], idx[4];
    baldur_hmac_sha1_keys(pw, pwlen, &in, &outer);
    for (uint32_t block = 1u; outlen > 0u; block++) {
        const size_t take = outlen < 20u ? outlen : 20u;
        idx[0] = (uint8_t)(block >> 24); idx[1] = (uint8_t)(block >> 16);
        idx[2] = (uint8_t)(block >> 8);  idx[3] = (uint8_t)block;
        baldur_hmac_sha1_run(&in, &outer, salt, slen, idx, 4u, u);
        memcpy(t, u, 20u);
        for (uint32_t i = 1u; i < iterations; i++) {
            baldur_hmac_sha1_run(&in, &outer, u, 20u, nullptr, 0u, u);
            for (int j = 0; j < 20; j++) t[j] ^= u[j];
        }
        memcpy(out, t, take);
        out += take; outlen -= take;
    }
    volatile uint8_t *p1 = reinterpret_cast<volatile uint8_t *>(&in);
    volatile uint8_t *p2 = reinterpret_cast<volatile uint8_t *>(&outer);
    volatile uint8_t *p3 = u, *p4 = t;
    for (size_t i = 0; i < sizeof(in); i++) p1[i] = 0;
    for (size_t i = 0; i < sizeof(outer); i++) p2[i] = 0;
    for (size_t i = 0; i < sizeof(u); i++) p3[i] = 0;
    for (size_t i = 0; i < sizeof(t); i++) p4[i] = 0;
}

static inline void baldur_wpa2_pmk(const char *pass, size_t plen,
                                   const uint8_t *ssid, size_t slen, uint8_t pmk[32]) {
    baldur_pbkdf2_sha1(reinterpret_cast<const uint8_t *>(pass), plen, ssid, slen, 4096u, pmk, 32u);
}
