/* SPDX-License-Identifier: MIT
 * Based on Airwindows MackityProc.cpp, Copyright (c) 2016 airwindows.
 * https://github.com/airwindows/airwindows/blob/master/plugins/WinVST/Mackity/MackityProc.cpp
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

static inline float mackity_flush(float x)
{
    return x > -1e-30f && x < 1e-30f ? 0.0f : x;
}

/* HP -> gain -> 19.16 kHz LP (Q .43168) -> clip/shape -> 19.16 kHz LP
 * (Q 1.15823) -> HP -> output trim. All six z entries start at zero. */
static inline void mackity_channel(float *x, uint32_t n, float *z, float in, float out, float step)
{
    float hp_a = z[0], a1 = z[1], a2 = z[2], b1 = z[3], b2 = z[4], hp_b = z[5];
    for (uint32_t i = 0; i < n; i++) {
        float v = x[i], y, v2;
        hp_a += 0.001860867f * (v - hp_a);
        v = (v - hp_a) * in;
        y = 0.6547144687f * v + a1;
        a1 = 1.309428937f * v + a2 - 1.252321206f * y;
        a2 = 0.6547144687f * v - 0.3665366686f * y;
        v = y > 1.0f ? 1.0f : y < -1.0f ? -1.0f : y;
        v2 = v * v;
        v -= 0.1768f * (v2 * v2 * v);
        y = 0.817047298f * v + b1;
        b1 = 1.634094596f * v + b2 - 1.562827319f * y;
        b2 = 0.817047298f * v - 0.705361873f * y;
        hp_b += 0.000287496f * (y - hp_b);
        out += step;
        x[i] = (y - hp_b) * out;
    }
    z[0] = mackity_flush(hp_a);
    z[1] = mackity_flush(a1);
    z[2] = mackity_flush(a2);
    z[3] = mackity_flush(b1);
    z[4] = mackity_flush(b2);
    z[5] = mackity_flush(hp_b);
}
