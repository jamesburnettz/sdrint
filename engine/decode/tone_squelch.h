// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// Which CTCSS tone or DCS code one transmission carries. Fed the FM
// discriminator output of one channel from the start of a transmission
// (reset() at each start); what is below 270 Hz is looked at:
//  - CTCSS: every quarter second the whole transmission so far (its last
//    4 s) is tested at the 42 standard tones; a tone that takes most of the
//    sub-audible power in two tests running is the transmission's. Taking the
//    whole transmission instead of fixed windows tells it in under a second.
//  - DCS: the 134.4 baud code word, the same word three times running
//    (about half a second). Each standard code sent inverted is, on the air,
//    another standard code sent as is (023I is 047N): they cannot be told
//    apart, so the code is given as is, with its inverted twin if wanted.
// The first 0.2 s of a transmission are left out (the squelch opening).
#pragma once

#include "decode/native_decoders.h"
#include "dsp/primitives.h"

#include <QString>
#include <vector>

namespace sdrint::decode {

class ToneSquelch {
public:
    struct Options {
        bool ctcss = true;
        bool dcs = true;
        bool inverted = true;      // name a DCS code's inverted twin too
        double minShare = 0.6;     // of the power below 270 Hz the tone must have
    };
    struct Result {
        double toneHz = 0;         // CTCSS; 0: none
        int dcsCode = -1;          // DCS (an octal value) as is; -1: none
        int twin = -1;             // the code that sent inverted is the same on air (with Options::inverted)
        double share = 0;          // CTCSS: the tone's share
        bool any() const { return toneHz > 0 || dcsCode >= 0; }
        QString text() const;      // "CTCSS 141.3 Hz", "DCS 023N (047I)"; empty: none
        QString dcsName() const;   // "023N (047I)"
        QString kind() const;      // "CTCSS", "DCS" or empty
    };

    void configure(double rate, const Options& o);
    void setOptions(const Options& o) { m_opt = o; }
    void reset();
    void process(const float* x, size_t n);
    Result result() const;

    static QString dcsText(int code, bool inverted);
    static int invertedTwin(int code);   // -1: none

private:
    void test();
    void bit(int b);

    Options m_opt;
    dsp::FirDecimator m_lp;
    std::vector<dsp::cf> m_in, m_out;
    std::vector<float> m_buf;       // the transmission so far at about 1 kHz (its last 4 s)
    double m_rate = 1000;
    float m_dc = 0;
    size_t m_sinceTest = 0;
    int m_lastBest = -1;
    double m_tone = 0, m_share = 0;
    Slicer m_slice;
    uint32_t m_reg = 0;
    quint64 m_bits = 0;
    struct Run {
        int code = -1, hits = 0;
        quint64 at = 0;
    };
    Run m_run;
    int m_dcs = -1;
    size_t m_skip = 0;
};

} // namespace sdrint::decode
