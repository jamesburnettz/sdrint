// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
#include "decode/burst_id.h"
#include "dsp/primitives.h"
#include <QByteArray>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace sdrint::decode {
namespace {

using dsp::cf;

int pow2Above(size_t n, int most)
{
    int m = 256;
    while (m < most && size_t(m) < n)
        m *= 2;
    return m;
}

// the sync words, in dibits (01 +3, 00 +1, 10 -1, 11 -3), of the 4800 baud systems
// and how far apart they come again (ms)
struct Sync {
    const char* system;
    const char* hex;
    int bits;
    double frameMs;
};
// (DMR's voice words are its data words turned over, and sign is not looked at)
const Sync kSyncs[] = {{"DMR", "DFF57D75DF5D", 48, 30},   // base station
                       {"DMR", "D5D7F77FD757", 48, 30},   // radio
                       {"DMR", "5D577F7757FF", 48, 30},   // direct mode, slot 1
                       {"DMR", "7DFFD5F55D5F", 48, 30},   // direct mode, slot 2
                       {"P25 Phase 1", "5575F5FF77FF", 48, 180},
                       {"dPMR", "57FF5F75D57", 44, 80},
                       {"NXDN", "CDF59", 20, 80}};

std::vector<double> symbols(const Sync& s)
{
    std::vector<double> p;
    const QByteArray h(s.hex);
    for (int b = 0; b + 1 < s.bits; b += 2) {
        const int nib = QByteArray(1, h[b / 4]).toInt(nullptr, 16);
        const int dib = (nib >> (2 - b % 4)) & 3;
        p.push_back(dib == 1 ? 3 : dib == 0 ? 1 : dib == 2 ? -1 : -3);
    }
    const double m = std::accumulate(p.begin(), p.end(), 0.0) / double(p.size());
    for (double& v : p)
        v -= m;
    return p;
}

// a stretch of the same tone, in 20 ms windows of the audio
std::vector<int> callTones(const std::vector<double>& f, double rate)
{
    const int N = 2048;   // 32 ms
    const size_t hop = size_t(rate * 0.016);
    if (f.size() < size_t(N) + hop * 5)
        return {};
    dsp::Fft fft(N);
    std::vector<cf> w(N);
    std::vector<int> top;
    int windows = 0;
    const int lo = int(250 / (rate / N)), hi = int(3500 / (rate / N));
    std::vector<double> band(size_t(hi - lo + 1));
    for (size_t at = 0; at + N <= f.size(); at += hop) {
        double m = 0;
        for (int i = 0; i < N; ++i)
            m += f[at + size_t(i)];
        m /= N;
        for (int i = 0; i < N; ++i)
            w[size_t(i)] = cf(float((f[at + size_t(i)] - m) * (0.5 - 0.5 * std::cos(2 * M_PI * i / N))), 0);
        fft.forward(w.data());
        double best = 0;
        int bk = 0;
        for (int k = lo; k <= hi; ++k) {
            const double p = std::norm(w[size_t(k)]);
            band[size_t(k - lo)] = p;
            if (p > best)
                best = p, bk = k;
        }
        ++windows;
        std::nth_element(band.begin(), band.begin() + long(band.size() / 2), band.end());
        const double median = band[band.size() / 2];
        // a tone stands far above the rest; speech and data spread over the band
        const bool tone = median > 0 && best / median > 2000;
        if (tone)
            top.push_back(int(std::lround(bk * rate / N)));
    }
    if (windows < 5 || top.size() < size_t(windows) * 4 / 10)   // a call tone may pause
        return {};
    // the tones, in the order heard; each must last at least 60 ms
    std::vector<int> tones;
    int run = 0;
    for (size_t i = 0; i < top.size(); ++i) {
        const bool same = i > 0 && std::abs(top[i] - top[i - 1]) <= 40;
        run = same ? run + 1 : 1;
        if (run == 3 && std::none_of(tones.begin(), tones.end(), [&](int t) { return std::abs(t - top[i]) <= 40; }))
            tones.push_back(top[i]);
    }
    if (tones.empty() || tones.size() > 6)
        return {};
    // to the nearest 10 Hz
    for (int& t : tones)
        t = int(std::lround(t / 10.0) * 10);
    return tones;
}

// how well values fall in four levels, evenly spaced: the spread within them
// over the whole spread (small: four levels; 1/16 for values spread evenly).
// Two levels, each split in two, are not four.
double fourLevels(std::vector<double> v)
{
    if (v.size() < 32)
        return 1;
    std::vector<double> s = v;
    std::sort(s.begin(), s.end());
    double c[4];
    for (int k = 0; k < 4; ++k)
        c[k] = s[s.size() * size_t(2 * k + 1) / 8];
    double within = 0;
    for (int it = 0; it < 12; ++it) {
        double sum[4] = {}, n[4] = {};
        within = 0;
        for (double x : v) {
            int b = 0;
            for (int k = 1; k < 4; ++k)
                if (std::abs(x - c[k]) < std::abs(x - c[b]))
                    b = k;
            sum[b] += x;
            n[b] += 1;
            within += (x - c[b]) * (x - c[b]);
        }
        for (int k = 0; k < 4; ++k)
            if (n[k] > 0)
                c[k] = sum[k] / n[k];
    }
    std::sort(c, c + 4);
    const double g0 = c[1] - c[0], g1 = c[2] - c[1], g2 = c[3] - c[2];
    if (std::min({g0, g1, g2}) < 0.5 * std::max({g0, g1, g2}))
        return 1;
    // symbols of their own change level about three times in four; a slower
    // signal looked at this often mostly stays
    int changes = 0, last = -1;
    for (double x : v) {
        int b = 0;
        for (int k = 1; k < 4; ++k)
            if (std::abs(x - c[k]) < std::abs(x - c[b]))
                b = k;
        changes += last >= 0 && b != last;
        last = b;
    }
    if (changes < int(v.size()) / 2)
        return 1;
    const double m = std::accumulate(v.begin(), v.end(), 0.0) / double(v.size());
    double all = 0;
    for (double x : v)
        all += (x - m) * (x - m);
    return all > 0 ? within / all : 1;
}

} // namespace

BurstId identifyBurst(const std::vector<cf>& x, double rate)
{
    BurstId r;
    if (x.size() < size_t(rate * 0.05))
        return r;

    // the signal itself: 1 ms blocks well above the quiet before it
    const size_t blk = size_t(rate / 1000);
    std::vector<double> pw;
    for (size_t at = 0; at + blk <= x.size(); at += blk) {
        double p = 0;
        for (size_t i = at; i < at + blk; ++i)
            p += std::norm(x[i]);
        pw.push_back(p / double(blk));
    }
    std::vector<double> sorted = pw;
    std::sort(sorted.begin(), sorted.end());
    const double strong = sorted[sorted.size() * 8 / 10];
    size_t first = pw.size(), last = 0;
    for (size_t k = 0; k < pw.size(); ++k)
        if (pw[k] > strong * 0.25) {
            first = std::min(first, k);
            last = k;
        }
    if (first >= last)
        return r;
    const size_t b = first * blk, e = std::min(x.size(), (last + 1) * blk);
    r.ms = double(e - b) / rate * 1000;
    if (r.ms < 40)
        return r;

    // the instantaneous frequency (Hz), the channel filtered first: noise from
    // outside it would hide a quiet tone
    std::vector<cf> y(e - b);
    {
        dsp::FirDecimator lp;
        lp.configure(dsp::designLowpass(63, 6000, rate), 1);
        lp.process(x.data() + b, e - b, y.data());
    }
    std::vector<double> f(y.size() - 1);
    for (size_t i = 1; i < y.size(); ++i)
        f[i - 1] = std::arg(y[i] * std::conj(y[i - 1])) * rate / (2 * M_PI);

    // the width: 99% of the power
    {
        const int M = 1024;
        dsp::Fft fft(M);
        std::vector<cf> w(M);
        std::vector<double> acc(size_t(M), 0);
        for (size_t at = b; at + M <= e; at += M / 2) {
            for (int i = 0; i < M; ++i)
                w[size_t(i)] = x[at + size_t(i)] * float(0.5 - 0.5 * std::cos(2 * M_PI * i / M));
            fft.forward(w.data());
            for (int k = 0; k < M; ++k)
                acc[size_t((k + M / 2) % M)] += std::norm(w[size_t(k)]);
        }
        const double tot = std::accumulate(acc.begin(), acc.end(), 0.0);
        double run = 0;
        int lo = -1, hi = -1;
        for (int k = 0; k < M && tot > 0; ++k) {
            run += acc[size_t(k)];
            if (lo < 0 && run >= 0.005 * tot)
                lo = k;
            if (hi < 0 && run >= 0.995 * tot)
                hi = k;
        }
        if (lo >= 0 && hi >= 0)
            r.widthHz = (hi - lo) * rate / M;
    }

    r.toneHz = callTones(f, rate);
    if (!r.toneHz.empty())
        return r;

    // the sync words, at 4800 baud: the frequency in the middle of each symbol
    const double sps = rate / 4800;
    std::vector<double> mid(f.size(), 0);
    for (size_t i = 3; i + 3 < f.size(); ++i) {
        double a = 0;
        for (size_t d = i - 3; d <= i + 3; ++d)
            a += f[d];
        mid[i] = a / 7;
    }
    for (const Sync& s : kSyncs) {
        const std::vector<double> p = symbols(s);
        const size_t L = p.size();
        double pp = 0;
        for (double v : p)
            pp += v * v;
        const double span = double(L) * sps;
        std::vector<double> hits;   // where it matched well (samples)
        double best = 0;
        std::vector<double> v(L);
        for (double t = 4; t + span + 4 < double(f.size()); t += 1) {
            double m = 0;
            for (size_t k = 0; k < L; ++k)
                m += v[k] = mid[size_t(std::lround(t + double(k) * sps))];
            m /= double(L);
            double xy = 0, xx = 0;
            for (size_t k = 0; k < L; ++k) {
                xy += (v[k] - m) * p[k];
                xx += (v[k] - m) * (v[k] - m);
            }
            const double c = std::abs(xy) / std::sqrt(xx * pp + 1e-12);
            best = std::max(best, c);
            if (c > (L >= 20 ? 0.88 : 0.95) && hits.size() < 3000)
                hits.push_back(t);
        }
        // a clear match; or, weaker or short (chance matches a short word
        // often), three on the grid of its frames
        bool found = L >= 20 && best >= 0.96;
        const double frame = rate * s.frameMs / 1000;
        for (size_t i = 0; i < hits.size() && !found; ++i) {
            int on = 0;
            double lastN = 0;
            for (size_t j = i + 1; j < hits.size(); ++j) {
                const double n = (hits[j] - hits[i]) / frame;
                if (n > lastN + 0.5 && n < 40 && std::abs(n - std::round(n)) * frame < sps / 3)
                    ++on, lastN = std::round(n);
            }
            found = on >= 2;
        }
        if (found) {
            r.system = QString::fromLatin1(s.system);
            r.partial = best < 0.96;
            r.baud = 4800;
            return r;
        }
    }

    // four levels at 4800 baud, at one timing of the symbols and not at others
    {
        double best = 1, worst = 0;
        for (int off = 0; off < int(sps); ++off) {
            std::vector<double> v;
            for (double t = 4 + off; t + 4 < double(mid.size()); t += sps)
                v.push_back(mid[size_t(std::lround(t))]);
            const double q = fourLevels(v);
            best = std::min(best, q);
            worst = std::max(worst, q);
        }
        if (best < 0.04 && worst > best * 2) {
            r.baud = 4800;
            r.noSync = true;
            return r;
        }
    }

    // a symbol clock: a line in the spectrum of the squared change of
    // frequency, or (sturdier with two levels) of where it crosses its middle
    const int M = pow2Above(f.size(), 65536);
    dsp::Fft fft(M);
    const double bin = rate / M;
    const int klo = int(500 / bin), khi = std::min(M / 2 - 2, int(20000 / bin));
    const size_t n = std::min(f.size() - 1, size_t(M));
    double fmean = 0;
    for (size_t i = 0; i < n; ++i)
        fmean += mid[i];
    fmean /= double(n);
    double clock = 0, strength = 0;
    // where the frequency crosses its middle, to a fraction of a sample
    std::vector<double> cross;
    for (size_t i = 1; i < n; ++i) {
        const double p0 = mid[i - 1] - fmean, p1 = mid[i] - fmean;
        if ((p0 > 0) != (p1 > 0) && p0 != p1 && cross.size() < 1500)   // enough, and the time it takes stays small
            cross.push_back(double(i - 1) + p0 / (p0 - p1));
    }
    for (int way = 0; way < 2; ++way) {
        // the line's power over the mean power, at each frequency
        std::vector<double> spec;
        double step = bin;
        if (way == 0) {
            std::vector<cf> g(size_t(M), cf(0, 0));
            double gm = 0;
            for (size_t i = 0; i < n; ++i) {
                const double d = f[i + 1] - f[i];
                g[i] = cf(float(d * d), 0);
                gm += d * d;
            }
            gm /= double(n);
            for (size_t i = 0; i < n; ++i)
                g[i] -= cf(float(gm), 0);
            fft.forward(g.data());
            for (int k = klo; k <= khi; ++k)
                spec.push_back(std::norm(g[size_t(k)]));
        } else {
            if (cross.size() < 40)
                continue;
            step = std::max(bin, 2.0);
            const size_t K = size_t((khi * bin - klo * bin) / step) + 1;
            std::vector<std::complex<double>> acc(K);
            for (double t : cross) {   // each crossing turns at its own rate across the frequencies
                std::complex<double> z = std::polar(1.0, 2 * M_PI * klo * bin * t / rate);
                const std::complex<double> turn = std::polar(1.0, 2 * M_PI * step * t / rate);
                for (size_t k = 0; k < K; ++k, z *= turn)
                    acc[k] += z;
            }
            for (const auto& a2 : acc)
                spec.push_back(std::norm(a2));
        }
        const double floor = std::accumulate(spec.begin(), spec.end(), 0.0) / double(spec.size());
        const auto top = std::max_element(spec.begin(), spec.end());
        if (floor <= 0)
            continue;
        const double ratio = *top / floor;
        const double at = klo * bin + double(top - spec.begin()) * step;
        if (ratio < 60 || ratio < strength)
            continue;
        strength = ratio;
        // the strongest line may be a harmonic: the lowest one that is strong too
        clock = at;
        for (int div = 10; div >= 2; --div) {
            const double k = (at / div - klo * bin) / step;
            if (k < 2)
                continue;
            double p = 0;
            for (int d = -2; d <= 2; ++d)
                if (size_t(std::lround(k) + d) < spec.size())
                    p = std::max(p, spec[size_t(std::lround(k) + d)]);
            if (p / floor >= 15) {
                clock = at / div;
                break;
            }
        }
    }
    if (clock <= 0)
        return r;
    static const int kRates[] = {600, 1200, 2400, 3600, 4800, 6000, 7200, 9600, 19200};
    int baud = int(std::lround(clock / 10) * 10);
    for (int k : kRates)
        if (std::abs(clock - k) <= k * 0.015)
            baud = k;
    r.baud = baud;
    r.noSync = baud == 4800;   // none of the sync words above
    return r;
}

QString BurstId::text() const
{
    QString s;
    // DMR, P25 and NXDN take about 9 kHz; much wider is a copy made by mixing
    const bool wide = widthHz > 12000;
    if (!system.isEmpty()) {
        s = partial ? QStringLiteral("%1-like: its sync word, but only in part (weak, or a distorted copy)").arg(system)
                    : QStringLiteral("%1 (its sync word): tune it on the Tuner tab to decode it").arg(system);
        if (wide)
            s += QStringLiteral(", but %1 kHz wide: perhaps a mixing product of a %2 site nearby").arg(widthHz / 1000, 0, 'f', 1).arg(system);
    } else if (noSync)
        s = QStringLiteral("Digital at 4800 baud with no DMR, P25, NXDN or dPMR sync word found: too weak to read, a maker's own data, or a mixing product of digital sites nearby");
    else if (baud > 0)
        s = QStringLiteral("Data of a kind not known: %1 baud").arg(baud);
    else if (!toneHz.empty()) {
        QStringList t;
        for (int v : toneHz)
            t << QString::number(v);
        return QStringLiteral("Call tone%1 %2 Hz").arg(toneHz.size() > 1 ? QStringLiteral("s") : QString(), t.join(QStringLiteral(", ")));
    } else
        return {};
    s += QStringLiteral(", %1 ms").arg(std::lround(ms));
    if (wide && system.isEmpty())
        s += QStringLiteral(", %1 kHz wide").arg(widthHz / 1000, 0, 'f', 1);
    return s;
}

} // namespace sdrint::decode
