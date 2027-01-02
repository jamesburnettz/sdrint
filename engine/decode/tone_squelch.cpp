// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
#include "decode/tone_squelch.h"

#include <cmath>
#include <unordered_map>

namespace sdrint::decode {

namespace {
constexpr double kKeepSec = 4.0;
constexpr double kTestSec = 0.25;
constexpr double kMinSec = 0.5;    // the shortest stretch a tone is told from
constexpr int kDcsRuns = 3;
constexpr double kSkipSec = 0.2;   // a transmission's start: noise from before it, the transmitter settling

double goertzel(const float* x, size_t n, double f, double rate)
{
    const double w = 2 * M_PI * f / rate, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0;
    for (size_t i = 0; i < n; ++i) {
        const double s = x[i] + c * s1 - s2;
        s2 = s1;
        s1 = s;
    }
    return s1 * s1 + s2 * s2 - c * s1 * s2;
}

// every DCS word, and the code it stands for
const std::unordered_map<uint32_t, int>& words()
{
    static const std::unordered_map<uint32_t, int> w = [] {
        std::unordered_map<uint32_t, int> m;
        for (int c : dcsCodes())
            m.emplace(dcsWord(c), c);
        return m;
    }();
    return w;
}
} // namespace

QString ToneSquelch::dcsText(int code, bool inverted)
{
    return QStringLiteral("%1%2").arg(code, 3, 8, QLatin1Char('0')).arg(inverted ? QLatin1Char('I') : QLatin1Char('N'));
}

QString ToneSquelch::Result::dcsName() const
{
    if (dcsCode < 0)
        return {};
    QString s = dcsText(dcsCode, false);
    if (twin >= 0)
        s += QStringLiteral(" (%1)").arg(dcsText(twin, true));
    return s;
}

QString ToneSquelch::Result::text() const
{
    if (dcsCode >= 0)
        return QStringLiteral("DCS ") + dcsName();
    if (toneHz > 0)
        return QStringLiteral("CTCSS %1 Hz").arg(toneHz, 0, 'f', 1);
    return {};
}

QString ToneSquelch::Result::kind() const
{
    return dcsCode >= 0 ? QStringLiteral("DCS") : toneHz > 0 ? QStringLiteral("CTCSS") : QString();
}

void ToneSquelch::configure(double rate, const Options& o)
{
    m_opt = o;
    const int dec = std::max(1, int(rate / 1000));
    m_rate = rate / dec;
    m_lp.configure(dsp::designLowpass(dec * 10 + 1, 270, rate), dec);
    m_slice.configure(m_rate, 134.4, [this](int b) { bit(b); });
    reset();
}

void ToneSquelch::reset()
{
    m_buf.clear();
    m_dc = 0;
    m_sinceTest = 0;
    m_lastBest = -1;
    m_tone = m_share = 0;
    m_reg = 0;
    m_bits = 0;
    m_run = Run();
    m_dcs = -1;
    m_skip = size_t(kSkipSec * m_rate);
}

void ToneSquelch::process(const float* x, size_t n)
{
    m_in.resize(n);
    m_out.resize(n);
    for (size_t i = 0; i < n; ++i)
        m_in[i] = dsp::cf(x[i], 0);
    const size_t k = m_lp.process(m_in.data(), n, m_out.data());
    const size_t keep = size_t(kKeepSec * m_rate);
    for (size_t i = 0; i < k; ++i) {
        if (m_skip) {   // the squelch opening
            --m_skip;
            continue;
        }
        const float v = m_out[i].real();
        m_dc += 0.01f * (v - m_dc);   // the transmitter's frequency error
        if (m_opt.dcs)
            m_slice.push(v - m_dc);
        m_buf.push_back(v);
        if (++m_sinceTest >= size_t(kTestSec * m_rate)) {
            m_sinceTest = 0;
            if (m_buf.size() > keep)
                m_buf.erase(m_buf.begin(), m_buf.end() - long(keep));
            if (m_opt.ctcss)
                test();
        }
    }
}

void ToneSquelch::test()
{
    if (m_buf.size() < size_t(kMinSec * m_rate))
        return;
    const size_t n = m_buf.size();
    double mean = 0;
    for (float v : m_buf)
        mean += v;
    mean /= double(n);
    std::vector<float> x(n);
    double total = 1e-12;
    for (size_t i = 0; i < n; ++i) {
        x[i] = float(m_buf[i] - mean);
        total += double(x[i]) * x[i];
    }
    const std::vector<double>& tones = ctcssTones();
    int best = -1;
    double bp = 0;
    for (int i = 0; i < int(tones.size()); ++i) {
        const double p = goertzel(x.data(), n, tones[size_t(i)], m_rate);
        if (p > bp) {
            bp = p;
            best = i;
        }
    }
    const double share = bp * 2 / double(n) / total;
    if (share < m_opt.minShare)
        best = -1;
    if (best >= 0 && best == m_lastBest) {
        m_tone = tones[size_t(best)];
        m_share = share;
    }
    m_lastBest = best;
}

void ToneSquelch::bit(int b)
{
    ++m_bits;
    m_reg = ((m_reg >> 1) | (uint32_t(b) << 22)) & 0x7FFFFF;
    const auto it = words().find(m_reg);
    if (it == words().end())
        return;
    const bool next = it->second == m_run.code && m_bits - m_run.at == 23;
    m_run.hits = next ? m_run.hits + 1 : 1;
    m_run.code = it->second;
    m_run.at = m_bits;
    if (m_run.hits >= kDcsRuns)
        m_dcs = m_run.code;
}

int ToneSquelch::invertedTwin(int code)
{
    // the code whose inverted words are, shifted, this one's
    static const std::unordered_map<int, int> twins = [] {
        std::unordered_map<int, int> m;
        for (int d : dcsCodes()) {
            const uint32_t inv = ~dcsWord(d) & 0x7FFFFF;
            for (int r = 0; r < 23; ++r) {
                const uint32_t rot = ((inv >> r) | (inv << (23 - r))) & 0x7FFFFF;
                const auto it = words().find(rot);
                if (it != words().end())
                    m.emplace(it->second, d);
            }
        }
        return m;
    }();
    const auto it = twins.find(code);
    return it == twins.end() ? -1 : it->second;
}

ToneSquelch::Result ToneSquelch::result() const
{
    Result r;
    if (m_opt.dcs && m_dcs >= 0) {
        r.dcsCode = m_dcs;
        r.twin = m_opt.inverted ? invertedTwin(m_dcs) : -1;
        return r;   // a code that checks is surer than a tone
    }
    if (m_opt.ctcss && m_tone > 0) {
        r.toneHz = m_tone;
        r.share = m_share;
    }
    return r;
}

} // namespace sdrint::decode
