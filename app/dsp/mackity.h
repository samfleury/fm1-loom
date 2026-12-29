/* SPDX-License-Identifier: MIT
 * Based on Airwindows MackityProc.cpp, Copyright (c) 2016 airwindows.
 * https://github.com/airwindows/airwindows/blob/e718c9bcfcdd736deeddb08bffe6bce2aa8e0eea/plugins/WinVST/Mackity/MackityProc.cpp
 * Also based on Airwindows MackEQProc.cpp, Copyright (c) 2016 airwindows.
 * https://github.com/airwindows/airwindows/blob/d22a25b7f7c0c8c05e9f3ae480e7f1da9769f49d/plugins/LinuxVST/src/MackEQ/MackEQProc.cpp
 * Adaptation: float, 44.1 kHz, transposed direct-form II, no dither.
 *
 * MIT License
 * Copyright (c) 2018 Chris Johnson
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#pragma once
#include <stdint.h>

#define MACKEQ_STATE 14
#define MACKEQ_BASS_POLE 0.159f
#define MACKEQ_HIGH_POLE 0.236f
static inline float mackity_clip(float x)
{
    x = fm_clampf(x, -1.0f, 1.0f);
    const float x2 = x * x;
    return x - 0.1768f * (x2 * x2 * x);
}

static inline float mackeq_lp(float x, float *s1, float *s2, float b0, float b1, float a1, float a2)
{
    const float f = b0 * x, y = f + *s1;
    *s1 = b1 * x + *s2 - a1 * y;
    *s2 = f - a2 * y;
    return y;
}

typedef struct { float gain, pad, mix, bg, bo, hg, ho; } mackeq_kn_t;

/* Each side: Mackity input -> nonlinear three-way split -> 4x into the
 * second filtered clip -> output pad. States live in locals through the loop. */
static __attribute__((noinline)) void mackeq_channel(float *x, uint32_t n, float *z,
                                                     mackeq_kn_t v, const mackeq_kn_t *d, float power[2])
{
    float hp_a = z[0], a1 = z[1], a2 = z[2], b1 = z[3], b2 = z[4], hp_b = z[5];
    float bass = z[6], bass2 = z[7], mid = z[8], high = z[9];
    float c1 = z[10], c2 = z[11], d1 = z[12], d2 = z[13];
    float in2 = 0.0f, wet2 = 0.0f;
    for (uint32_t i = 0; i < n; i++) {
        const float dry = x[i];
        v.gain += d->gain, v.pad += d->pad, v.mix += d->mix;
        v.bg += d->bg, v.bo += d->bo, v.hg += d->hg, v.ho += d->ho;
        hp_a += 0.001860867f * (dry - hp_a);
        float y = mackeq_lp((dry - hp_a) * v.gain, &a1, &a2,
                            0.6547144687f, 1.309428937f, 1.252321206f, 0.3665366686f);
        y = mackeq_lp(mackity_clip(y), &b1, &b2, 0.817047298f, 1.634094596f, 1.562827319f, 0.705361873f);
        hp_b += 0.000287496f * (y - hp_b);
        y -= hp_b;

        bass += MACKEQ_BASS_POLE * (y - bass);
        const float upper = y - bass;
        bass2 += MACKEQ_BASS_POLE * (mackity_clip(bass * v.bg) - bass2);
        mid += MACKEQ_HIGH_POLE * (upper - mid);
        const float top = upper - mid;
        high += MACKEQ_HIGH_POLE * (top - high);
        const float sum = 4.0f * (bass2 * v.bo + mid + mackity_clip((top - high) * v.hg) * v.ho);

        y = mackeq_lp(sum, &c1, &c2, 0.7345038318f, 1.469007664f, 1.404940273f, 0.5330750537f);
        y = mackeq_lp(mackity_clip(y), &d1, &d2, 0.8079759009f, 1.615951802f, 1.545475781f, 0.6864278226f);
        in2 += dry * dry;
        wet2 += y * y;
        x[i] = dry + v.mix * (y * v.pad - dry);
    }
    z[0] = fm_flush(hp_a), z[1] = fm_flush(a1), z[2] = fm_flush(a2);
    z[3] = fm_flush(b1), z[4] = fm_flush(b2), z[5] = fm_flush(hp_b);
    z[6] = fm_flush(bass), z[7] = fm_flush(bass2), z[8] = fm_flush(mid), z[9] = fm_flush(high);
    z[10] = fm_flush(c1), z[11] = fm_flush(c2), z[12] = fm_flush(d1), z[13] = fm_flush(d2);
    power[0] += in2;
    power[1] += wet2;
}
