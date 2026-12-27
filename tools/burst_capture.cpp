// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// burst-capture: records the transmissions on narrow FM channels of a dongle
// on a remote-sdr, each as raw IQ (complex float, 64 kS/s) and FM audio (WAV),
// with a survey of the whole window (survey.txt), and tells what they are.
//   burst-capture --remote HOST --serial SERIAL --freq 462.5625,462.5875 --seconds 300 --out dir
//   burst-capture --analyze dir/462.5875-0001.cf32 [--bits N]   (what it looks like)
//   burst-capture --identify dir/*.cf32                         (as the GMRS tab tells it)
//   burst-capture --decode 462.5875 dir/462.5875-*.cf32         (dsd-fme's log of each system)
#include "decode/burst_id.h"
#include "decode/decoder.h"
#include "decode/voice.h"
#include "decode/native_decoders.h"
#include "device/remote_backend.h"
#include "dsp/fft.h"
#include "dsp/primitives.h"

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QThread>
#include <QFileInfo>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <random>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>
#include <map>
#include <thread>

using namespace sdrint;
using cf = std::complex<float>;

namespace {
constexpr double kRate = 1.024e6, kOffset = 250e3, kChan = 64000;

void writeWav(const QString& path, const std::vector<float>& x, int rate)
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly))
        return;
    auto u32 = [&](quint32 v) { f.write(reinterpret_cast<const char*>(&v), 4); };
    auto u16 = [&](quint16 v) { f.write(reinterpret_cast<const char*>(&v), 2); };
    f.write("RIFF");
    u32(36 + quint32(x.size() * 2));
    f.write("WAVEfmt ");
    u32(16), u16(1), u16(1), u32(quint32(rate)), u32(quint32(rate * 2)), u16(2), u16(16);
    f.write("data");
    u32(quint32(x.size() * 2));
    for (float v : x) {
        const qint16 s = qint16(std::clamp(v * 32767.0f, -32767.0f, 32767.0f));
        f.write(reinterpret_cast<const char*>(&s), 2);
    }
}

std::vector<float> fm(const std::vector<cf>& iq)   // Hz
{
    std::vector<float> f(iq.size());
    cf prev(1, 0);
    for (size_t i = 0; i < iq.size(); ++i) {
        const cf d = iq[i] * std::conj(prev);
        f[i] = float(std::atan2(d.imag(), d.real()) * kChan / (2 * M_PI));
        prev = iq[i];
    }
    return f;
}

int g_baud = 0;   // --bits: slice at this rate and print the bits

int analyze(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        return 1;
    const QByteArray raw = file.readAll();
    std::vector<cf> iq(size_t(raw.size()) / sizeof(cf));
    std::memcpy(iq.data(), raw.data(), iq.size() * sizeof(cf));
    // only where the signal is up: power in 1 ms steps against the quietest
    const size_t step = size_t(kChan / 1000);
    std::vector<double> pw;
    for (size_t at = 0; at + step <= iq.size(); at += step) {
        double s = 0;
        for (size_t i = 0; i < step; ++i)
            s += std::norm(iq[at + i]);
        pw.push_back(s / double(step));
    }
    // the noise: the 0.3 s recorded before the squelch opened
    std::vector<double> sorted(pw.begin(), pw.begin() + long(std::min<size_t>(pw.size(), 200)));
    std::sort(sorted.begin(), sorted.end());
    const double floorP = sorted[sorted.size() / 2];
    size_t first = pw.size(), last = 0;
    for (size_t k = 0; k < pw.size(); ++k)
        if (pw[k] > floorP * 4) {
            first = std::min(first, k);
            last = k;
        }
    if (first >= last) {   // signal in the pre-roll too: the whole of it
        first = 0;
        last = pw.size() - 1;
    }
    std::printf("signal up %.3f s to %.3f s (%.0f ms)\n", first / 1000.0, last / 1000.0, double(last - first));
    if (g_baud == 4) {   // the RF over time: 10 ms rows, 1 kHz columns, -16 .. +16 kHz
        const int M = 512;
        dsp::Fft fx(M);
        std::vector<cf> w(M);
        const char* shade = " .:-=+*#%@";
        std::printf("            -16k      -8k       0        +8k      +16k\n");
        for (size_t at = (first > 50 ? first - 50 : 0) * step; at + M <= iq.size() && at < (last + 50) * step && at < 64000 * 3; at += size_t(0.010 * kChan)) {
            for (int i = 0; i < M; ++i)
                w[size_t(i)] = iq[at + size_t(i)] * float(0.5 - 0.5 * std::cos(2 * M_PI * i / M));
            fx.forward(w.data());
            std::vector<double> col(33, 0);
            for (int k = 0; k < M; ++k) {
                const int fk = k < M / 2 ? k : k - M;
                const double hz = fk * kChan / M;
                const int c = int(std::lround(hz / 1000)) + 16;
                if (c >= 0 && c < 33)
                    col[size_t(c)] += std::norm(w[size_t(k)]);
            }
            const double mx = std::max(1e-9, *std::max_element(col.begin(), col.end()));
            std::string line;
            for (double v : col)
                line += shade[std::clamp(int(10 * std::log10(v / mx + 1e-9) / 3 + 10), 0, 9)];
            std::printf("  %5.0f ms |%s|\n", double(at) / kChan * 1000, line.c_str());
        }
        return 0;
    }
    if (g_baud == 3) {   // the power over time, 1 ms a character: TDMA shows as gaps
        const char* shade = " .:-=+*#%@";
        const double top = *std::max_element(pw.begin() + long(first), pw.begin() + long(last));
        for (size_t k = first; k <= last; k += 60) {
            std::string line;
            for (size_t j = k; j < k + 60 && j <= last; ++j)
                line += shade[std::clamp(int(10 * pw[j] / top), 0, 9)];
            std::printf("  %6.0f ms |%s|\n", double(k - first), line.c_str());
        }
        // gaps: how long the power stays low, and how far apart they start
        std::vector<size_t> starts;
        bool low = false;
        for (size_t k = first; k <= last; ++k) {
            const bool l = pw[k] < top * 0.1;
            if (l && !low)
                starts.push_back(k);
            low = l;
        }
        std::printf("  %zu gaps; first ones start at:", starts.size());
        for (size_t i = 0; i < std::min<size_t>(starts.size(), 16); ++i)
            std::printf(" %zu", starts[i] - first);
        std::printf(" ms\n");
        return 0;
    }
    std::vector<cf> core(iq.begin() + long((first + 3) * step), iq.begin() + long((last - 2) * step));
    std::vector<float> f = fm(core);
    // smooth a little (the discriminator's noise)
    dsp::FirReal lp;
    lp.configure(dsp::designLowpass(31, 7000, kChan));
    for (float& v : f)
        v = lp.step(v);
    double mean = 0;
    for (float v : f)
        mean += v;
    mean /= double(f.size());
    std::printf("%s: %.2f s, carrier %+.0f Hz off\n", qPrintable(QFileInfo(path).fileName()), double(iq.size()) / kChan, mean);

    // the frequency over time, 0.25 ms a column, the first 40 ms
    {
        std::printf("  frequency over the first 40 ms (one row = 0.25 ms):\n");
        const size_t q = size_t(kChan / 4000);
        for (size_t at = 0; at + q <= f.size() && at < size_t(0.040 * kChan); at += q) {
            double s = 0;
            for (size_t i = 0; i < q; ++i)
                s += f[at + i];
            const double hz = s / double(q) - mean;
            const int col = std::clamp(int(std::lround(hz / 200)) + 30, 0, 60);
            std::string line(61, ' ');
            line[30] = '|';
            line[size_t(col)] = '*';
            std::printf("  %5.2f ms %+6.0f %s\n", double(at) / kChan * 1000, hz, line.c_str());
        }
    }
    if (g_baud == 5) {
        // the best match of each system's sync word in the 4800 baud symbols
        // (Pearson correlation, either polarity; 1.0 is a perfect match)
        struct Sync { const char* name; const char* hex; int bits; };
        const Sync syncs[] = {{"DMR BS data", "DFF57D75DF5D", 48}, {"DMR BS voice", "755FD7DF75F7", 48},
                              {"DMR MS data", "D5D7F77FD757", 48}, {"DMR MS voice", "7F7D5DD57DFD", 48},
                              {"DMR direct TS1 voice", "5D577F7757FF", 48}, {"DMR direct TS1 data", "F7FDD5DDFD55", 48},
                              {"DMR direct TS2 voice", "7DFFD5F55D5F", 48}, {"DMR direct TS2 data", "D7557F5FF7F5", 48},
                              {"P25 Phase 1", "5575F5FF77FF", 48}, {"NXDN FSW", "CDF59", 20}, {"dPMR FS1", "57FF5F75D57", 44}};
        const double sps = kChan / 4800.0;
        // the frequency, averaged over the middle of each symbol
        auto sym = [&](double t) {
            double a = 0;
            int c = 0;
            for (int d = -3; d <= 3; ++d) {
                const long i = long(std::lround(t)) + d;
                if (i >= 0 && size_t(i) < f.size())
                    a += f[size_t(i)] - mean, ++c;
            }
            return c ? a / c : 0.0;
        };
        for (const Sync& sy : syncs) {
            std::vector<double> pat;
            const QByteArray h(sy.hex);
            for (int b = 0; b + 1 < sy.bits; b += 2) {
                const int nib = QByteArray(1, h[b / 4]).toInt(nullptr, 16);
                const int sh = 2 - (b % 4);
                const int dib = (nib >> sh) & 3;
                pat.push_back(dib == 1 ? 3 : dib == 0 ? 1 : dib == 2 ? -1 : -3);
            }
            const size_t L = pat.size();
            double pm = 0;
            for (double v : pat) pm += v;
            pm /= L;
            double best = 0, bestAt = 0;
            for (double t = 0; t + L * sps < f.size(); t += 1) {
                double m = 0;
                std::vector<double> x(L);
                for (size_t k = 0; k < L; ++k)
                    m += x[k] = sym(t + k * sps);
                m /= L;
                double sxy = 0, sxx = 0, syy = 0;
                for (size_t k = 0; k < L; ++k) {
                    sxy += (x[k] - m) * (pat[k] - pm);
                    sxx += (x[k] - m) * (x[k] - m);
                    syy += (pat[k] - pm) * (pat[k] - pm);
                }
                const double r = sxy / std::sqrt(sxx * syy + 1e-12);
                if (std::abs(r) > std::abs(best))
                    best = r, bestAt = t;
            }
            std::printf("  %-22s %+.2f at %.1f ms\n", sy.name, best, bestAt / kChan * 1000);
        }
        return 0;
    }
    if (g_baud == 2) {
        // time between zero crossings of the frequency (samples at 64 kHz, with a fraction)
        std::vector<int> h(120, 0);
        double last = -1;
        for (size_t i = 1; i < f.size(); ++i) {
            const double a = f[i - 1] - mean, b = f[i] - mean;
            if ((a < 0) != (b < 0)) {
                const double t = double(i - 1) + a / (a - b);
                if (last >= 0) {
                    const int k = int(std::lround((t - last) * 2));   // half samples
                    if (k < 120)
                        ++h[size_t(k)];
                }
                last = t;
            }
        }
        const int mx = *std::max_element(h.begin(), h.end());
        for (int k = 2; k < 120; ++k)
            std::printf("  %5.1f samples (%4.0f us) %s\n", k / 2.0, k / 2.0 / kChan * 1e6, std::string(size_t(h[size_t(k)] * 60 / std::max(1, mx)), '#').c_str());
        return 0;
    }
    if (g_baud == 1) {
        // the audio over time: 5 ms rows, 150 Hz columns 0 .. 4800 Hz
        const int N = 512;   // 8 ms window at 64 kHz
        dsp::Fft fft(N);
        std::vector<cf> w(N);
        const char* shade = " .:-=+*#%@";
        std::printf("  audio over time (rows 4 ms; columns 125 Hz, 0 .. 4 kHz):\n          0   500  1000 1500 2000 2500 3000 3500\n");
        for (size_t at = 0; at + N <= f.size() && at < size_t(0.24 * kChan); at += size_t(0.004 * kChan)) {
            for (int i = 0; i < N; ++i)
                w[size_t(i)] = cf(float((f[at + size_t(i)] - mean) * (0.5 - 0.5 * std::cos(2 * M_PI * i / N))), 0);
            fft.forward(w.data());
            std::vector<double> col(32, 0);
            for (int k = 0; k < N / 2; ++k) {
                const int c = int(k * kChan / N / 125);
                if (c < 32)
                    col[size_t(c)] += std::norm(w[size_t(k)]);
            }
            const double mx = *std::max_element(col.begin(), col.end());
            std::string line;
            for (double v : col)
                line += shade[std::min(9, int(10 * v / (mx + 1e-12)))];
            std::printf("  %4.0f ms |%s|\n", double(at) / kChan * 1000, line.c_str());
        }
        return 0;
    }
    if (g_baud >= 100000) {
        // an eye: the frequency folded over two symbols (rate = g_baud - 100000)
        const double rate = g_baud - 100000, period = 2 * kChan / rate;
        const int cols = 24, rows = 25;   // rows: -6..+6 kHz
        std::vector<int> d(size_t(cols * rows), 0);
        for (size_t i = 0; i < f.size(); ++i) {
            const int c = int(std::fmod(double(i), period) / period * cols);
            const int r = int(std::lround((f[i] - mean) / 500.0)) + 12;
            if (r >= 0 && r < rows)
                ++d[size_t(r * cols + c)];
        }
        const int mx = *std::max_element(d.begin(), d.end());
        const char* shade = " .:-=+*#%@";
        std::printf("  eye at %.0f baud (two symbols across, -6 .. +6 kHz down):\n", rate);
        for (int r = rows - 1; r >= 0; --r) {
            std::string line;
            for (int c = 0; c < cols; ++c)
                line += shade[std::min(9, d[size_t(r * cols + c)] * 10 / std::max(1, mx + 1))];
            std::printf("  %+6d |%s|\n", (r - 12) * 500, line.c_str());
        }
        return 0;
    }
    if (g_baud < 0) {
        // the phase turned through over one symbol, at every timing offset
        const double sps = kChan / double(-g_baud);
        int bestOff = 0;
        double bestScore = -1;
        std::vector<std::vector<int>> hs;
        for (int off = 0; off < int(std::ceil(sps)); ++off) {
            std::vector<int> h(72, 0);
            for (double t = off; t + sps + 1 < core.size(); t += sps) {
                const size_t a0 = size_t(t), a1 = size_t(t + sps);
                const double ph = std::arg(core[a1] * std::conj(core[a0])) * 180 / M_PI;
                ++h[size_t(std::clamp(int((ph + 180) / 5), 0, 71))];
            }
            double sc = 0;   // how peaked
            int tot = 0;
            for (int v : h) {
                sc += double(v) * v;
                tot += v;
            }
            sc /= double(tot) * tot;
            if (sc > bestScore) {
                bestScore = sc;
                bestOff = off;
            }
            hs.push_back(h);
        }
        const std::vector<int>& h = hs[size_t(bestOff)];
        const int mx = *std::max_element(h.begin(), h.end());
        std::printf("  phase turned over one symbol at %d baud (best timing %d):\n", -g_baud, bestOff);
        for (int k = 0; k < 72; ++k)
            std::printf("  %+5d deg %s\n", k * 5 - 180 + 2, std::string(size_t(h[size_t(k)] * 60 / std::max(1, mx)), '#').c_str());
        return 0;
    }
    if (g_baud > 0) {
        // the bits: two levels, the clock recovered
        std::vector<int> bits;
        decode::Slicer sl;
        sl.configure(kChan, g_baud, [&bits](int b) { bits.push_back(b); });
        for (float v : f)
            sl.push(float((v - mean) / 3000));
        std::string t;
        for (int b : bits)
            t += char('0' + b);
        std::printf("BITS %zu %s\n", bits.size(), t.c_str());
        return 0;
    }
    // the spread of the instantaneous frequency: two or four levels (FSK), or a spread (tones, voice)
    std::map<int, int> hist;
    for (float v : f)
        ++hist[int(std::floor((v - mean) / 250))];
    int peak = 0;
    for (auto& [k, n] : hist)
        peak = std::max(peak, n);
    std::printf("  frequency, around the carrier (each # = %d samples):\n", std::max(1, peak / 60));
    for (auto& [k, n] : hist)
        if (n > peak / 100 && k >= -24 && k < 24)
            std::printf("  %+6d Hz %s\n", k * 250, std::string(size_t(n * 60 / std::max(1, peak)), '#').c_str());

    // the audio's spectrum: tones (AFSK) show as peaks
    const int N = 8192;
    dsp::Fft fft(N);
    std::vector<double> acc(N / 2, 0);
    std::vector<cf> w(N);
    int frames = 0;
    for (size_t at = 0; at + N <= f.size(); at += N / 2, ++frames) {
        for (int i = 0; i < N; ++i)
            w[size_t(i)] = cf(float((f[at + size_t(i)] - mean) * (0.5 - 0.5 * std::cos(2 * M_PI * i / N))), 0);
        fft.forward(w.data());
        for (int k = 0; k < N / 2; ++k)
            acc[size_t(k)] += std::norm(w[size_t(k)]);
    }
    const double binHz = kChan / N;
    std::vector<std::pair<double, double>> peaks;
    for (int k = 3; k < N / 2 - 3; ++k) {
        const double hz = k * binHz;
        if (hz < 40 || hz > 12000)
            continue;
        bool top = true;
        for (int d = -3; d <= 3; ++d)
            top &= d == 0 || acc[size_t(k)] >= acc[size_t(k + d)];
        if (top)
            peaks.emplace_back(acc[size_t(k)], hz);
    }
    std::sort(peaks.rbegin(), peaks.rend());
    std::printf("  audio peaks:");
    for (size_t i = 0; i < std::min<size_t>(10, peaks.size()); ++i)
        std::printf(" %.0f Hz (%.0f dB)", peaks[i].second, 10 * std::log10(peaks[i].first / peaks[0].first));
    std::printf("\n");
    // energy by band
    auto band = [&](double lo, double hi) {
        double s = 0;
        for (int k = int(lo / binHz); k < int(hi / binHz) && k < N / 2; ++k)
            s += acc[size_t(k)];
        return s;
    };
    const double all = band(0, 16000);
    std::printf("  audio power: <300 Hz %.0f%%, 300-3000 %.0f%%, 3-6 kHz %.0f%%, above %.0f%%\n", 100 * band(0, 300) / all,
                100 * band(300, 3000) / all, 100 * band(3000, 6000) / all, 100 * band(6000, 16000) / all);

    // the envelope: steady for FM/FSK, varying for AM, PSK, QAM, OFDM
    {
        double m = 0, m2 = 0;
        for (const cf& v : core) {
            const double a = std::abs(v);
            m += a;
            m2 += a * a;
        }
        m /= double(core.size());
        const double sd = std::sqrt(std::max(0.0, m2 / double(core.size()) - m * m));
        std::printf("  envelope: varies %.0f%% (steady FM/FSK is a few %%; with this SNR, about %.0f%%)\n", 100 * sd / m, 100 * std::sqrt(0.5 / std::pow(10, 2.0)));
    }
    // the RF spectrum: how wide, and its shape
    {
        const int M = 2048;
        dsp::Fft f2(M);
        std::vector<double> ps(M, 0);
        std::vector<cf> w2(M);
        for (size_t at = 0; at + M <= core.size(); at += M / 2) {
            for (int i = 0; i < M; ++i)
                w2[size_t(i)] = core[at + size_t(i)] * float(0.5 - 0.5 * std::cos(2 * M_PI * i / M));
            f2.forward(w2.data());
            for (int k = 0; k < M; ++k)
                ps[size_t(k)] += std::norm(w2[size_t(k)]);
        }
        // in frequency order, -32..+32 kHz
        std::vector<double> o(M);
        for (int k = 0; k < M; ++k)
            o[size_t(k)] = ps[size_t((k + M / 2) % M)];
        double tot = 0;
        for (double v : o)
            tot += v;
        double run = 0;
        double lo = 0, hi = 0;
        for (int k = 0; k < M; ++k) {
            run += o[size_t(k)];
            if (lo == 0 && run >= 0.005 * tot)
                lo = (k - M / 2) * kChan / M;
            if (hi == 0 && run >= 0.995 * tot)
                hi = (k - M / 2) * kChan / M;
        }
        std::printf("  RF: 99%% of the power within %+.1f .. %+.1f kHz (%.1f kHz wide)\n", lo / 1e3, hi / 1e3, (hi - lo) / 1e3);
        const double mx = *std::max_element(o.begin(), o.end());
        for (int k = M / 2 - 512; k < M / 2 + 512; k += 32) {
            double s2 = 0;
            for (int d = 0; d < 32; ++d)
                s2 = std::max(s2, o[size_t(k + d)]);
            const double db = 10 * std::log10(s2 / mx + 1e-12);
            std::printf("  %+6.1f kHz %6.1f dB %s\n", (k + 16 - M / 2) * kChan / M / 1e3, db, std::string(size_t(std::max(0.0, 50 + db)), '#').c_str());
        }
    }
    // a symbol clock: a line in the spectrum of the squared change of frequency
    {
        const int M = 16384;
        dsp::Fft f3(M);
        std::vector<cf> g(M);
        for (int i = 0; i < M; ++i) {
            const size_t k = size_t(i) + 1;
            const double d = k < f.size() ? double(f[k] - f[k - 1]) : 0;
            g[size_t(i)] = cf(float(d * d), 0);
        }
        double gm = 0;
        for (const cf& v : g)
            gm += v.real();
        gm /= M;
        for (cf& v : g)
            v -= gm;
        f3.forward(g.data());
        std::vector<std::pair<double, double>> lines;
        double floor3 = 0;
        int nb = 0;
        for (int k = int(250 / (kChan / M)); k < int(20000 / (kChan / M)); ++k) {
            floor3 += std::norm(g[size_t(k)]);
            ++nb;
            lines.emplace_back(std::norm(g[size_t(k)]), k * kChan / M);
        }
        floor3 /= nb;
        std::sort(lines.rbegin(), lines.rend());
        std::printf("  clock lines:");
        for (size_t i = 0; i < 6 && i < lines.size(); ++i)
            std::printf(" %.0f Hz (x%.0f)", lines[i].second, lines[i].first / floor3);
        std::printf("\n");
    }
    // symbol rate (on the audio at 48 kHz)
    decode::Resampler rs;
    rs.configure(kChan, 48000, 9000);
    std::vector<float> a48;
    std::vector<float> centred(f.size());
    for (size_t i = 0; i < f.size(); ++i)
        centred[i] = float((f[i] - mean) / 6000);
    rs.process(centred.data(), centred.size(), a48);
    if (a48.size() > 48000)
        a48.resize(48000);
    std::printf("  symbol rate: %d baud\n", decode::estimateBaud(a48, 48000));
    std::fflush(stdout);
    return 0;
}

} // namespace

// every digital voice and data decoder of a Tuner signal, over recorded bursts
int decodeFiles(const QStringList& files, double hz)
{
    // dsd-fme's own log, one decoder for each family of systems
    decode::Dsp dsp;
    std::vector<std::unique_ptr<decode::Voice>> voices;
    const QByteArray modes = qEnvironmentVariable("MODES", QStringLiteral("1sainm")).toLatin1();
    for (char m : modes) {
        decode::Voice::Options o;
        o.mode = m;
        auto v = std::make_unique<decode::Voice>(o);
        QObject::connect(v.get(), &decode::Voice::text, [m](quint64, const QByteArray& d) {
            for (const QByteArray& line : d.split('\n'))
                if (!line.trimmed().isEmpty())
                    std::printf("  [%c] %s\n", m, line.constData());
            std::fflush(stdout);
        });
        const bool narrow = m == '1' || m == 's';
        QObject::connect(&dsp, narrow ? &decode::Dsp::narrow48 : &decode::Dsp::discriminator48, v.get(), [p = v.get()](const QByteArray& d) { p->write(d); }, Qt::DirectConnection);
        voices.push_back(std::move(v));
    }
    std::vector<cf> all;
    std::mt19937 g(1);
    std::normal_distribution<float> nd(0.f, 0.003f);
    for (const QString& path : files) {
        QFile file(path);
        if (!file.open(QIODevice::ReadOnly))
            continue;
        const QByteArray raw = file.readAll();
        const size_t n = size_t(raw.size()) / sizeof(cf);
        const size_t at = all.size();
        all.resize(at + n);
        std::memcpy(all.data() + at, raw.data(), n * sizeof(cf));
        // DIVIDE=k: the frequency (deviation) divided by k, as for a mixing product
        if (const double k = qEnvironmentVariable("DIVIDE").toDouble(); k > 1) {
            double ph = 0;
            for (size_t i = at; i < all.size(); ++i) {
                const double d = i > at ? std::arg(all[i] * std::conj(cf(raw.constData() ? reinterpret_cast<const cf*>(raw.constData())[i - at - 1] : cf()))) : 0;
                ph += d / k;
                all[i] = std::polar(std::abs(reinterpret_cast<const cf*>(raw.constData())[i - at]), float(ph));
            }
        }
    }
    std::printf("%zu files, %.1f s\n", size_t(files.size()), double(all.size()) / kChan);
    const size_t block = size_t(kChan / 50);
    QElapsedTimer t;
    t.start();
    for (size_t at = 0; at + block <= all.size(); at += block) {
        auto b = std::make_shared<decode::TapBlock>();
        b->freqHz = hz;
        b->open = true;
        b->narrow.assign(all.begin() + long(at), all.begin() + long(at + block));
        dsp.process(b);
        // real time: the decoders run on their own threads
        const qint64 due = qint64(double(at + block) / kChan * 1000);
        while (t.elapsed() < due)
            QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
    }
    const qint64 end = t.elapsed() + 3000;
    while (t.elapsed() < end)
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    for (auto& v : voices)
        v->stop();
    return 0;
}

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QCommandLineParser p;
    p.addOptions({{QStringLiteral("remote"), QStringLiteral("remote-sdr address"), QStringLiteral("ip")},
                  {QStringLiteral("serial"), QStringLiteral("dongle serial"), QStringLiteral("sn")},
                  {QStringLiteral("freq"), QStringLiteral("MHz"), QStringLiteral("mhz")},
                  {QStringLiteral("seconds"), QStringLiteral("how long"), QStringLiteral("s"), QStringLiteral("120")},
                  {QStringLiteral("squelch"), QStringLiteral("dB over the noise"), QStringLiteral("db"), QStringLiteral("10")},
                  {QStringLiteral("ppm"), QStringLiteral("correction"), QStringLiteral("ppm"), QStringLiteral("0")},
                  {QStringLiteral("out"), QStringLiteral("folder"), QStringLiteral("dir"), QStringLiteral(".")},
                  {QStringLiteral("analyze"), QStringLiteral("a .cf32 file"), QStringLiteral("file")},
                  {QStringLiteral("gain"), QStringLiteral("the dongle's gain in dB (default: auto)"), QStringLiteral("db")},
                  {QStringLiteral("identify"), QStringLiteral("say what each file (arguments) is, as the GMRS tab will")},
                  {QStringLiteral("decode"), QStringLiteral("run the files (arguments) through every decoder; the channel in MHz"), QStringLiteral("mhz")},
                  {QStringLiteral("bits"), QStringLiteral("with --analyze: the bits at this baud rate"), QStringLiteral("baud")}});
    p.process(app);
    g_baud = p.value(QStringLiteral("bits")).toInt();
    if (p.isSet(QStringLiteral("identify"))) {
        for (const QString& path : p.positionalArguments()) {
            QFile file(path);
            if (!file.open(QIODevice::ReadOnly))
                continue;
            const QByteArray raw = file.readAll();
            std::vector<cf> x(size_t(raw.size()) / sizeof(cf));
            std::memcpy(x.data(), raw.data(), x.size() * sizeof(cf));
            if (x.size() > size_t(1.5 * kChan))
                x.resize(size_t(1.5 * kChan));
            QElapsedTimer t;
            t.start();
            const decode::BurstId id = decode::identifyBurst(x, kChan);
            std::printf("%-28s %4lld ms cpu | %s\n", qPrintable(QFileInfo(path).fileName()), t.elapsed(), qPrintable(id.text().isEmpty() ? QStringLiteral("-") : id.text()));
        }
        return 0;
    }
    if (p.isSet(QStringLiteral("decode"))) {
        QStringList files = p.positionalArguments();
        return decodeFiles(files, p.value(QStringLiteral("decode")).toDouble() * 1e6);
    }
    if (p.isSet(QStringLiteral("analyze")))
        return analyze(p.value(QStringLiteral("analyze")));

    device::RemoteBackend be;
    be.setRemotes({{p.value(QStringLiteral("remote")), QString()}});
    QString id;
    for (int i = 0; i < 100 && id.isEmpty(); ++i) {
        QThread::msleep(100);
        QCoreApplication::processEvents();
        for (const device::DongleInfo& d : be.enumerate())
            if (d.serial == p.value(QStringLiteral("serial")) && d.openable)
                id = d.id;
    }
    if (id.isEmpty()) {
        std::fprintf(stderr, "dongle not found or in use\n");
        return 1;
    }
    QString err;
    auto h = be.open(id, &err);
    if (!h) {
        std::fprintf(stderr, "open: %s\n", qPrintable(err));
        return 1;
    }
    QList<double> freqs;
    for (const QString& v : p.value(QStringLiteral("freq")).split(u','))
        freqs << v.toDouble() * 1e6;
    double lo = freqs[0], hi = freqs[0];
    for (double f0 : freqs)
        lo = std::min(lo, f0), hi = std::max(hi, f0);
    const double center = (lo + hi) / 2 + kOffset;   // the channels clear of the spike
    device::TuneConfig cfg;
    cfg.sampleRate = uint32_t(kRate);
    cfg.centerHz = uint32_t(std::llround(center));
    cfg.gainTenthsDb = p.isSet(QStringLiteral("gain")) ? int(std::lround(p.value(QStringLiteral("gain")).toDouble() * 10)) : -1;
    cfg.ppm = p.value(QStringLiteral("ppm")).toInt();
    if (!h->configure(cfg, &err)) {
        std::fprintf(stderr, "configure: %s\n", qPrintable(err));
        return 1;
    }
    const QString out = p.value(QStringLiteral("out"));
    QDir().mkpath(out);
    const double squelch = std::pow(10.0, p.value(QStringLiteral("squelch")).toDouble() / 10);
    std::printf("recording");
    for (double f0 : freqs)
        std::printf(" %.4f", f0 / 1e6);
    std::printf(" MHz on %s for %s s\n", qPrintable(id), qPrintable(p.value(QStringLiteral("seconds"))));
    std::fflush(stdout);

    struct Ch {
        double hz = 0;
        QString name;
        dsp::Nco nco;
        dsp::FirDecimator fir;
        std::vector<cf> mixed, low, burst;
        std::deque<cf> pre;
        double noise = -1, blockP = 0, peakSnr = 0;
        int blockN = 0, quiet = 0, count = 0;
        bool open = false;
        qint64 startMs = 0;
    };
    std::vector<std::unique_ptr<Ch>> chans;
    // 9 kHz each side, steep: nothing from outside folds in at 64 kS/s
    const std::vector<float> taps = dsp::designLowpass(16 * 48 + 1, 9000, kRate);
    for (double f0 : freqs) {
        auto c = std::make_unique<Ch>();
        c->hz = f0;
        c->name = QString::number(f0 / 1e6, 'f', 4);
        c->nco.setFrequency(center - f0, kRate);
        c->fir.configure(taps, 16);
        chans.push_back(std::move(c));
    }
    dsp::U8ToComplex u8;
    std::vector<cf> buf;
    std::mutex logMutex;
    auto save = [&](Ch& c) {
        ++c.count;
        const QString base = QStringLiteral("%1/%2-%3").arg(out, c.name).arg(c.count, 4, 10, QLatin1Char('0'));
        QFile f(base + QStringLiteral(".cf32"));
        if (f.open(QIODevice::WriteOnly))
            f.write(reinterpret_cast<const char*>(c.burst.data()), qint64(c.burst.size() * sizeof(cf)));
        std::vector<float> a = fm(c.burst);
        for (float& v : a)
            v /= 6000;
        writeWav(base + QStringLiteral(".wav"), a, int(kChan));
        std::printf("%s  %s MHz  #%d: %.2f s, %.0f dB over the noise\n",
                    qPrintable(QDateTime::fromMSecsSinceEpoch(c.startMs).toString(QStringLiteral("HH:mm:ss"))), qPrintable(c.name), c.count,
                    double(c.burst.size()) / kChan, 10 * std::log10(c.peakSnr));
        std::fflush(stdout);
    };
    // the whole window: each 6.25 kHz step's power every 20 ms; a step that
    // comes on or goes off is written to survey.txt (time, MHz, dB)
    const int SN = 1024;
    dsp::Fft sfft(SN);
    std::vector<cf> sw(SN);
    std::vector<double> sacc(size_t(SN), 0), snoise;
    std::vector<int> son;
    int sframes = 0;
    QFile survey(out + QStringLiteral("/survey.txt"));
    survey.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text);
    const double stepHz = 6250;
    const int steps = int(kRate * 0.9 / stepHz);
    auto surveyBlock = [&](const cf* x, size_t n) {
        for (size_t at = 0; at + SN <= n; at += SN) {
            for (int i = 0; i < SN; ++i)
                sw[size_t(i)] = x[at + size_t(i)] * float(0.5 - 0.5 * std::cos(2 * M_PI * i / SN));
            sfft.forward(sw.data());
            for (int i = 0; i < SN; ++i)
                sacc[size_t(i)] += std::norm(sw[size_t(i)]);
            ++sframes;
        }
        if (sframes < int(kRate / SN / 50))
            return;
        std::vector<double> st(size_t(steps), 0);
        for (int i = 0; i < SN; ++i) {
            const int fk = i < SN / 2 ? i : i - SN;
            const double hz = fk * kRate / SN;
            const int k = int(std::floor((hz + steps * stepHz / 2) / stepHz));
            if (k >= 0 && k < steps)
                st[size_t(k)] += sacc[size_t(i)];
        }
        std::fill(sacc.begin(), sacc.end(), 0);
        sframes = 0;
        if (snoise.empty()) {
            snoise = st;
            son.assign(size_t(steps), 0);
        }
        std::vector<double> sorted = st;
        std::sort(sorted.begin(), sorted.end());
        const double med = sorted[sorted.size() / 3];
        const QString now = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss.zzz"));
        for (int k = 0; k < steps; ++k) {
            const double db = 10 * std::log10(st[size_t(k)] / med);
            const double mhz = (center - steps * stepHz / 2 + (k + 0.5) * stepHz) / 1e6;
            if (std::abs(mhz - center / 1e6) < 0.02)
                continue;   // the dongle's own spike
            const int was = son[size_t(k)];
            if (!was && db > 12)
                son[size_t(k)] = 1, survey.write(QStringLiteral("%1 %2 on %3\n").arg(now).arg(mhz, 0, 'f', 5).arg(db, 0, 'f', 0).toLatin1());
            else if (was && db < 6)
                son[size_t(k)] = 0, survey.write(QStringLiteral("%1 %2 off\n").arg(now).arg(mhz, 0, 'f', 5).toLatin1());
        }
        survey.flush();
    };
    std::thread reader([&] {
        h->readAsync([&](const uint8_t* iq, size_t bytes) {
            const size_t n = bytes / 2;
            buf.resize(n);
            u8.convert(iq, n, buf.data());
            surveyBlock(buf.data(), n);
            for (auto& cp : chans) {
                Ch& c = *cp;
                c.mixed.resize(n);
                c.nco.mix(buf.data(), c.mixed.data(), n);
                c.low.resize(n / 16 + 2);
                const size_t m = c.fir.process(c.mixed.data(), n, c.low.data());
                for (size_t i = 0; i < m; ++i) {
                    const cf v = c.low[i];
                    c.blockP += std::norm(v);
                    if (c.open)
                        c.burst.push_back(v);
                    else {
                        c.pre.push_back(v);
                        if (c.pre.size() > size_t(0.3 * kChan))
                            c.pre.pop_front();
                    }
                    if (++c.blockN == int(kChan / 50)) {   // 20 ms
                        const double pw = c.blockP / c.blockN;
                        c.blockP = 0;
                        c.blockN = 0;
                        if (c.noise < 0)
                            c.noise = pw;
                        if (!c.open && pw < c.noise * 3)
                            c.noise += 0.02 * (pw - c.noise);
                        const double snr = pw / c.noise;
                        if (!c.open && snr > squelch) {
                            c.open = true;
                            c.startMs = QDateTime::currentMSecsSinceEpoch();
                            c.burst.assign(c.pre.begin(), c.pre.end());
                            c.pre.clear();
                            c.quiet = 0;
                            c.peakSnr = snr;
                        } else if (c.open) {
                            c.peakSnr = std::max(c.peakSnr, snr);
                            c.quiet = snr < squelch / 2 ? c.quiet + 1 : 0;
                            if (c.quiet >= 15 || c.burst.size() > size_t(60 * kChan)) {
                                c.open = false;
                                save(c);
                                c.burst.clear();
                            }
                        }
                    }
                }
            }
        });
    });
    QThread::sleep(p.value(QStringLiteral("seconds")).toULong());
    h->cancel();
    reader.join();
    for (auto& c : chans)
        std::printf("done: %s MHz, %d bursts\n", qPrintable(c->name), c->count);
    return 0;
}
