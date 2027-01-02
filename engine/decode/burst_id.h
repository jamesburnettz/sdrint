// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// What a short transmission that no decoder read is: a digital system by its
// sync word (DMR, P25, NXDN, dPMR), data of a kind not known by its symbol
// clock, or a call tone. Works on the complex channel itself, so a format with
// no decoder (a maker's own) is still told apart from speech and noise.
#pragma once
#include "dsp/fft.h"
#include <QString>
#include <vector>

namespace sdrint::decode {

struct BurstId {
    QString system;              // "DMR", "P25 Phase 1", "NXDN", "dPMR": its sync word is there
    bool partial = false;        // the sync word matched only in part: weak, or distorted
    int baud = 0;                // a symbol clock was found (data of some kind)
    bool noSync = false;         // 4800 baud like the digital systems, but none of their sync words
    std::vector<int> toneHz;     // one steady tone, or a few in turn: a call tone
    double widthHz = 0;          // 99% of the power
    double ms = 0;               // the signal itself, without what came before it
    bool digital() const { return !system.isEmpty() || baud > 0; }
    QString text() const;        // for the Transmissions table; empty: nothing found
};

// x: the channel at rate (about 64 kS/s), the squelch's pre-roll included
BurstId identifyBurst(const std::vector<dsp::cf>& x, double rate);

} // namespace sdrint::decode
