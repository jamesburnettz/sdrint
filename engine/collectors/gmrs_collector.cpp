// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
#include "collectors/gmrs_collector.h"

#include "aprs/ax25.h"
#include "decode/packet_kind.h"

#include <QJsonArray>
#include <algorithm>
#include <cmath>

namespace sdrint {

namespace {
constexpr int kFft = 4096, kTaps = 1025, kDecim = 16;      // 64 kS/s a channel
constexpr double kChanRate = GmrsCollector::kRate / kDecim;
constexpr double kDevScale = 6000;                          // the discriminator's unit, Hz (as the decoders take it)
constexpr double kCutoffHz = 6500;
constexpr double kPowerHalfHz = 4000;                       // the squelch looks at this much each side
constexpr int kDecideBlocks = 16;                           // 48 ms
constexpr double kHangMs = 300;
constexpr double kPrerollSec = 0.15;
constexpr double kMinMs = 250;                              // shorter, and nothing in it: a noise burst
constexpr double kSplashDb = 12;                            // this much weaker than a neighbour: its splash
constexpr double kMaxHoldMs = 20000;                        // watching both sides: the longest stay on a busy one
constexpr double kSettleMs = 20;
constexpr int kAudioRate = 32000;
constexpr double kLoraRate = 1.0e6;                         // a whole number of samples a chip, 125 and 250 kHz

// 2nd order high-pass (Butterworth sections), for the sound: no CTCSS tones
struct Hp {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void design(double fc, double fs, double q)
    {
        const double w = 2 * M_PI * fc / fs, c = std::cos(w), al = std::sin(w) / (2 * q), a0 = 1 + al;
        b0 = float((1 + c) / 2 / a0), b1 = float(-(1 + c) / a0), b2 = b0;
        a1 = float(-2 * c / a0), a2 = float((1 - al) / a0);
        z1 = z2 = 0;
    }
    float step(float x)
    {
        const float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};
Hp g_hp1, g_hp2;   // only the one channel heard uses them (device thread)

int binOf(double offsetHz, double binHz)
{
    const int k = int(std::lround(offsetHz / binHz));
    return (k % kFft + kFft) % kFft;
}
} // namespace

const QVector<GmrsChannel>& gmrsChannels()
{
    static const QVector<GmrsChannel> list = [] {
        QVector<GmrsChannel> l;
        for (int i = 0; i < 8; ++i)
            l.append({15 + i, 462.550e6 + i * 25e3, false, false, 0, QStringLiteral("GMRS %1").arg(15 + i)});
        for (int i = 0; i < 8; ++i)
            l.append({15 + i, 467.550e6 + i * 25e3, true, false, 1, QStringLiteral("GMRS %1 in").arg(15 + i)});
        for (int i = 0; i < 7; ++i)
            l.append({1 + i, 462.5625e6 + i * 25e3, false, true, 0, QStringLiteral("FRS %1").arg(1 + i)});
        for (int i = 0; i < 7; ++i)
            l.append({8 + i, 467.5625e6 + i * 25e3, false, true, 1, QStringLiteral("FRS %1").arg(8 + i)});
        return l;
    }();
    return list;
}

int gmrsChannelAt(double hz)
{
    const QVector<GmrsChannel>& l = gmrsChannels();
    for (int i = 0; i < l.size(); ++i)
        if (std::fabs(l[i].hz - hz) < 3000)
            return i;
    return -1;
}

double GmrsCollector::centerOf(int side)
{
    return (side ? 467.6375e6 : 462.6375e6) - kBelowHz;
}

GmrsCollector::GmrsCollector(QObject* parent) : RadioCollector(QStringLiteral("gmrs"), QStringLiteral("GMRS"), parent)
{
    const int n = int(gmrsChannels().size());
    m_live.resize(n);
    m_counts.resize(n);
    for (int i = 0; i < n; ++i) {
        auto c = std::make_unique<Chan>();
        c->index = i;
        c->ch = gmrsChannels()[i];
        m_chans.push_back(std::move(c));
    }
    // with data on: rtl_433 and LoRa over the side, their events as this tab's
    m_ism = std::make_unique<IsmCollector>();
    m_lora = std::make_unique<LoraCollector>();
    for (Collector* c : std::initializer_list<Collector*>{m_ism.get(), m_lora.get()})
        connect(c, &Collector::eventDecoded, [this](Event e) {   // on the device thread, directly
            e.payload.insert(QStringLiteral("receiver"), QStringLiteral("gmrs"));
            e.payload.insert(QStringLiteral("via"), QStringLiteral("GMRS tab"));
            noteDetected();
            emitEvent(e);
        });
    m_rtThread = std::thread([this] { retuneLoop(); });
}

GmrsCollector::~GmrsCollector()
{
    {
        std::lock_guard<std::mutex> l(m_rtMutex);
        m_rtQuit = true;
    }
    m_rtCv.notify_all();
    m_rtThread.join();
}

void GmrsCollector::setOptions(const Options& o)
{
    QMutexLocker l(&m_optMutex);
    m_reqOpt = o;
    ++m_reqSerial;
    if (o.watch != All) {   // a side of its own: the next start is there
        const bool in = o.watch == Inputs || (o.watch >= 0 && o.watch < gmrsChannels().size() && gmrsChannels()[o.watch].side == 1);
        if (o.watch == Channels || o.watch >= 0 || o.watch == Inputs)
            m_side.store(in ? 1 : 0);
    }
}

GmrsCollector::Options GmrsCollector::options() const
{
    QMutexLocker l(&m_optMutex);
    return m_reqOpt;
}

double GmrsCollector::centerHz() const
{
    return centerOf(m_side.load());
}

bool GmrsCollector::watchedBy(const Options& o, int i)
{
    const GmrsChannel& c = gmrsChannels()[i];
    if ((c.frs && !o.frs) || o.ignored.contains(i))
        return false;
    if (o.watch >= 0)
        return o.watch == i;
    return o.watch == All || (o.watch == Inputs) == (c.side == 1);
}

bool GmrsCollector::watches(int index) const
{
    return index >= 0 && index < gmrsChannels().size() && watchedBy(options(), index);
}

bool GmrsCollector::watched(int index) const
{
    return watchedBy(m_opt, index);
}

QVector<GmrsLive> GmrsCollector::live() const
{
    QMutexLocker l(&m_liveMutex);
    return m_live;
}

// ------------------------------------------------------------ retuning

void GmrsCollector::attachRetuner(std::function<bool(uint32_t)> fn)
{
    std::lock_guard<std::mutex> l(m_rtFnMutex);
    m_retuner = std::move(fn);
}

void GmrsCollector::retuneLoop()
{
    quint64 done = 0;
    for (;;) {
        uint32_t hz = 0;
        quint64 gen = 0;
        {
            std::unique_lock<std::mutex> l(m_rtMutex);
            m_rtCv.wait(l, [&] { return m_rtQuit || m_rtGen != done; });
            if (m_rtQuit)
                return;
            hz = m_rtHz;
            gen = m_rtGen;
        }
        {
            std::lock_guard<std::mutex> l(m_rtFnMutex);
            if (m_retuner)
                m_retuner(hz);
        }
        done = gen;
        m_rtDone.store(gen);
    }
}

void GmrsCollector::switchSide()
{
    {
        std::lock_guard<std::mutex> l(m_rtFnMutex);
        if (!m_retuner)
            return;   // offline: stays
    }
    for (auto& c : m_chans)
        if (c->open)
            finish(*c);
    const int side = 1 - m_side.load();
    m_side.store(side);
    {
        std::lock_guard<std::mutex> l(m_rtMutex);
        m_rtHz = uint32_t(std::llround(centerOf(side)));
        m_wantGen = ++m_rtGen;
    }
    m_rtCv.notify_all();
    m_tuning = true;
}

// ------------------------------------------------------------ the stream

void GmrsCollector::configureChain(double rate, double center)
{
    {
        QMutexLocker l(&m_optMutex);
        m_opt = m_reqOpt;
        m_optSerial = m_reqSerial;
    }
    m_rateNow = rate;
    m_center = center;
    m_side.store(std::fabs(center - centerOf(1)) < std::fabs(center - centerOf(0)) ? 1 : 0);
    m_ch.configure(rate, kFft, kTaps);
    m_binPower.assign(kFft, 0);
    m_blocksSince = 0;
    m_ms = m_sideSince = 0;
    m_tuning = false;
    m_settle = 0;
    m_playing = -1;
    m_audioLp.configure(dsp::designLowpass(63, 3400, kChanRate));
    g_hp1.design(300, kChanRate, 0.5412);
    g_hp2.design(300, kChanRate, 1.3066);
    m_pcm.clear();
    m_audioPhase = 0;
    for (auto& c : m_chans) {
        Chan& ch = *c;
        ch.open = false;
        ch.preroll.clear();
        ch.disc.configure(kChanRate, kDevScale);
        ch.rs48.configure(kChanRate, 48000, 9000);
        decode::ToneSquelch::Options to;
        to.ctcss = m_opt.ctcss, to.dcs = m_opt.dcs, to.inverted = m_opt.inverted, to.minShare = m_opt.minShare;
        ch.tones.configure(kChanRate, to);
        if (!ch.dsp) {
            ch.dsp = std::make_unique<decode::Dsp>();
            QObject::connect(ch.dsp.get(), &decode::Dsp::report, [this, &ch](double, const QString& p, const QString& t) { onReport(ch, p, t); });
            QObject::connect(ch.dsp.get(), &decode::Dsp::packet, [this, &ch](double, const QByteArray& raw) { onFrame(ch, raw); });
        }
    }
    m_wideOn = false;
    if (m_opt.data)
        startWide();
    reconfigure();
    publish();
}

// The channels on the side the dongle is on.
void GmrsCollector::reconfigure()
{
    for (auto& c : m_chans) {
        const double off = c->ch.hz - m_center;
        c->here = std::fabs(off) < m_rateNow / 2 - 50e3 && c->och.configure(m_ch, off, kCutoffHz, kDecim);
        c->preroll.clear();
        c->power = 0;
        c->snr = -99;
    }
}

void GmrsCollector::processBlock(const dsp::cf* x, size_t n)
{
    {
        QMutexLocker l(&m_optMutex);
        if (m_reqSerial != m_optSerial) {
            const Options was = m_opt;
            m_opt = m_reqOpt;
            m_optSerial = m_reqSerial;
            for (auto& c : m_chans) {
                if (c->open && !watched(c->index))
                    finish(*c);
                decode::ToneSquelch::Options to;
                to.ctcss = m_opt.ctcss, to.dcs = m_opt.dcs, to.inverted = m_opt.inverted, to.minShare = m_opt.minShare;
                c->tones.setOptions(to);
            }
            if (!m_opt.sound)
                m_playing = -1;
            if (m_opt.data && !m_wideOn)
                startWide();
            m_wideOn = m_wideOn && m_opt.data;
            // another side wanted
            const int want = m_side.load();
            if (m_opt.watch != was.watch && std::fabs(centerOf(want) - m_center) > 1) {
                m_side.store(1 - want);   // switchSide() turns it round
                l.unlock();
                switchSide();
            }
        }
    }
    const double msPer = 1000.0 / m_rateNow;
    if (m_tuning) {
        if (m_rtDone.load() != m_wantGen) {
            m_ms += double(n) * msPer;
            return;
        }
        m_tuning = false;
        m_center = centerOf(m_side.load());
        setTapCenter(m_center);
        m_ch.reset();
        m_binPower.assign(kFft, 0);
        m_blocksSince = 0;
        reconfigure();
        m_settle = size_t(kSettleMs / msPer);
        m_sideSince = m_ms;
        m_wideOn = false;
        if (m_opt.data)
            startWide();
        publish();
    }
    if (m_settle) {
        const size_t drop = std::min(n, m_settle);
        m_settle -= drop;
        m_ms += double(drop) * msPer;
        x += drop;
        n -= drop;
    }
    m_ch.push(x, n, [this] { onBlock(); });
    if (m_opt.data && m_wideOn)
        wide(x, n);
}

// rtl_433 and LoRa over the side, from its start or a retune
void GmrsCollector::startWide()
{
    const double mid = m_center + kBelowHz;
    const qint64 now = sampleTimeMs();
    m_ism->setFrequencies({mid});
    m_ism->startOffline(m_rateNow, m_center, now);
    m_lora->setFrequencies({m_center});
    m_lora->startOffline(kLoraRate, m_center, now);
    m_rsI.configure(m_rateNow, kLoraRate, 0.45 * kLoraRate);
    m_rsQ.configure(m_rateNow, kLoraRate, 0.45 * kLoraRate);
    m_wideOn = true;
}

void GmrsCollector::wide(const dsp::cf* x, size_t n)
{
    m_ism->processComplex(x, n);
    m_i.resize(n);
    m_q.resize(n);
    for (size_t k = 0; k < n; ++k) {
        m_i[k] = x[k].real();
        m_q[k] = x[k].imag();
    }
    m_oi.clear();
    m_oq.clear();
    m_rsI.process(m_i.data(), n, m_oi);
    m_rsQ.process(m_q.data(), n, m_oq);
    const size_t m = std::min(m_oi.size(), m_oq.size());
    m_loraIn.resize(m);
    for (size_t k = 0; k < m; ++k)
        m_loraIn[k] = dsp::cf(m_oi[k], m_oq[k]);
    m_lora->processComplex(m_loraIn.data(), m);
}

void GmrsCollector::onBlock()
{
    m_ms += double(m_ch.hop()) * 1000.0 / m_rateNow;
    // Hann window as a convolution of the bins: X[k]/2 - (X[k-1] + X[k+1])/4
    const std::vector<dsp::cf>& s = m_ch.spectrum();
    for (int k = 0; k < kFft; ++k) {
        const dsp::cf v = 0.5f * s[size_t(k)] - 0.25f * (s[size_t((k + kFft - 1) % kFft)] + s[size_t((k + 1) % kFft)]);
        m_binPower[size_t(k)] += std::norm(v);
    }
    for (auto& cp : m_chans) {
        Chan& c = *cp;
        if (!c.here || !watched(c.index))
            continue;
        c.iq.resize(size_t(c.och.samplesPerBlock()));
        c.och.extract(m_ch, c.iq.data());
        if (c.open) {
            feed(c, c.iq.data(), c.iq.size());
        } else {
            c.preroll.insert(c.preroll.end(), c.iq.begin(), c.iq.end());
            const size_t keep = size_t(kPrerollSec * kChanRate);
            if (c.preroll.size() > keep)
                c.preroll.erase(c.preroll.begin(), c.preroll.end() - long(keep));
        }
    }
    if (++m_blocksSince >= kDecideBlocks) {
        decide();
        m_blocksSince = 0;
        m_binPower.assign(kFft, 0);
    }
}

// The squelch: each channel's power against the band's noise (the median bin).
void GmrsCollector::decide()
{
    const double binHz = m_rateNow / kFft;
    std::vector<float> noise;
    noise.reserve(kFft);
    const int dcBins = int(10e3 / binHz), edge = kFft / 10;
    for (int k = 0; k < kFft; ++k) {
        const int f = k < kFft / 2 ? k : k - kFft;
        if (std::abs(f) > dcBins && std::abs(f) < kFft / 2 - edge)
            noise.push_back(m_binPower[size_t(k)]);
    }
    std::nth_element(noise.begin(), noise.begin() + long(noise.size() / 2), noise.end());
    const double floor = std::max(1e-20, double(noise[noise.size() / 2]));
    const int half = int(kPowerHalfHz / binHz);
    for (auto& c : m_chans) {
        if (!c->here)
            continue;
        const int k0 = binOf(c->ch.hz - m_center, binHz);
        double p = 0;
        for (int d = -half; d <= half; ++d)
            p += m_binPower[size_t((k0 + d + kFft) % kFft)];
        c->snr = 10 * std::log10(p / (2 * half + 1) / floor);
    }
    for (auto& cp : m_chans) {
        Chan& c = *cp;
        if (!c.here || !watched(c.index))
            continue;
        bool busy = c.snr >= m_opt.squelchDb || (c.open && c.snr >= m_opt.squelchDb - 2);
        // a far stronger neighbour 12.5 kHz away: what is here is its splash
        for (auto& o : m_chans)
            if (o.get() != &c && o->here && std::fabs(o->ch.hz - c.ch.hz) < 13e3 && o->snr > c.snr + kSplashDb)
                busy = false;
        if (busy) {
            c.peakSnr = std::max(c.peakSnr, c.snr);
            c.closeAt = m_ms + kHangMs;
            if (!c.open)
                begin(c);
        } else if (c.open && m_ms >= c.closeAt) {
            finish(c);
        }
    }
    if (m_opt.watch == All && m_ms - m_sideSince >= m_opt.dwellSec * 1000) {
        const bool busy = std::any_of(m_chans.begin(), m_chans.end(), [](const auto& c) { return c->open; });
        if (!busy || m_ms - m_sideSince >= kMaxHoldMs)
            switchSide();
    }
    publish();
}

// ------------------------------------------------------------ transmissions

void GmrsCollector::begin(Chan& c)
{
    c.open = true;
    c.openedAt = m_ms;
    c.late = m_ms - m_sideSince < kSettleMs + 120;
    c.startMs = sampleTimeMs() - qint64(kPrerollSec * 1000);
    c.peakSnr = c.snr;
    c.offsetSum = 0;
    c.offsetN = 0;
    c.data.clear();
    c.shownTone.clear();
    c.tones.reset();
    c.speech.reset();
    c.baudBuf.clear();
    c.head.clear();
    if (m_opt.sound && m_playing < 0)
        m_playing = c.index;
    const std::vector<dsp::cf> pre(c.preroll.begin(), c.preroll.end());
    c.preroll.clear();
    if (!pre.empty())
        feed(c, pre.data(), pre.size());
}

void GmrsCollector::feed(Chan& c, const dsp::cf* x, size_t n)
{
    c.fm.resize(n);
    c.disc.process(x, n, c.fm.data());
    for (size_t i = 0; i < n; ++i)
        c.offsetSum += c.fm[i];
    c.offsetN += n;
    c.tones.process(c.fm.data(), n);
    auto tb = std::make_shared<decode::TapBlock>();
    tb->freqHz = c.ch.hz;
    tb->open = true;
    tb->narrow.assign(x, x + n);
    c.speech.feed(*tb, false);
    if (m_opt.data) {
        if (const size_t most = size_t(kChanRate * 1.5); c.head.size() < most)
            c.head.insert(c.head.end(), x, x + std::min(n, most - c.head.size()));
        c.dsp->process(tb);   // every data format of a Tuner signal
        if (c.baudBuf.size() < 48000) {
            c.a48.clear();
            c.rs48.process(c.fm.data(), n, c.a48);
            c.baudBuf.insert(c.baudBuf.end(), c.a48.begin(), c.a48.begin() + long(std::min(c.a48.size(), 48000 - c.baudBuf.size())));
        }
    }
    if (m_opt.sound && m_playing == c.index)
        sound(c, c.fm.data(), n);
}

void GmrsCollector::sound(Chan&, const float* fm, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        const float v = g_hp2.step(g_hp1.step(m_audioLp.step(fm[i])));
        if (++m_audioPhase < 2)
            continue;
        m_audioPhase = 0;
        m_pcm.push_back(int16_t(std::clamp(v * 2.2f * 32767.0f, -32767.0f, 32767.0f)));
    }
    if (m_pcm.size() >= size_t(kAudioRate / 50)) {
        emit audio(QByteArray(reinterpret_cast<const char*>(m_pcm.data()), qsizetype(m_pcm.size() * 2)));
        m_pcm.clear();
    }
}

void GmrsCollector::onReport(Chan& c, const QString& proto, const QString& text)
{
    if (proto == QLatin1String("CTCSS") || proto == QLatin1String("DCS"))
        return;
    const QString line = (proto == QLatin1String("FMSFSK") ? QStringLiteral("FMS") : proto) + QStringLiteral(": ") + text;
    if (!c.data.contains(line))
        c.data << line;
}

void GmrsCollector::onFrame(Chan& c, const QByteArray& ax25)
{
    const auto f = aprs::parseAx25(ax25);
    if (!f || f->src.call.isEmpty())
        return;
    decode::PacketKind k = decode::packetKind(*f, sampleTimeMs(), c.ch.hz / 1e6);
    QString line = k.protocol + QStringLiteral(": ") + f->source() + QStringLiteral(" to ") + f->destination();
    if (!k.text.isEmpty())
        line += QStringLiteral(" · ") + k.text;
    if (!c.data.contains(line))
        c.data << line;
    if (k.event) {   // a position, for the map
        Event e = *k.event;
        e.payload.insert(QStringLiteral("receiver"), QStringLiteral("gmrs"));
        e.payload.insert(QStringLiteral("channel"), c.ch.name);
        emitEvent(e);
    }
}

void GmrsCollector::finish(Chan& c)
{
    c.open = false;
    if (m_playing == c.index)
        m_playing = -1;
    const double ms = std::max(0.0, m_ms - c.openedAt - kHangMs) + kPrerollSec * 1000;
    const decode::ToneSquelch::Result tone = c.tones.result();
    const radio::SpeechMeter::Result sp = c.speech.result();
    bool callTone = false;
    if (m_opt.data && c.data.isEmpty() && !(sp.known && sp.speech)) {
        // nothing read it: a digital system by its sync word, data of a kind
        // not known (a maker's own) by its symbol clock, or a call tone
        const decode::BurstId id = decode::identifyBurst(c.head, kChanRate);
        if (QString t = id.text(); !t.isEmpty()) {
            if (id.baud > 0 && id.system.isEmpty() && !id.noSync) {
                // FRS and GMRS data: at most a second, once in 30 s
                if (ms > 1000)
                    t += QStringLiteral(" · longer than the 1 s Part 95 allows a data burst");
                if (c.lastDataMs && c.startMs - c.lastDataMs < 30000)
                    t += QStringLiteral(" · again after %1 s (Part 95: one each 30 s)").arg((c.startMs - c.lastDataMs) / 1000);
                c.lastDataMs = c.startMs;
            }
            callTone = !id.toneHz.empty();
            c.data << t;
        } else if (c.baudBuf.size() >= 48000 * 3 / 10) {
            const int baud = decode::estimateBaud(c.baudBuf, 48000);
            // digital voice: a steady symbol rate for longer than a data burst
            const bool voice = ms >= 1000 && (std::abs(baud - 4800) <= 100 || std::abs(baud - 2400) <= 50);
            if (voice)
                c.data << QStringLiteral("Digital voice? %1 baud (%2): tune it on the Tuner tab to decode it")
                              .arg(baud)
                              .arg(std::abs(baud - 4800) <= 100 ? QStringLiteral("P25, DMR or NXDN") : QStringLiteral("dPMR or NXDN"));
            else if (baud > 0)
                c.data << QStringLiteral("Data: a burst at about %1 baud").arg(baud);
        }
    }
    noteDetected();
    if (ms < kMinMs && c.data.isEmpty() && !tone.any())
        return;   // a noise burst

    // too little of it to tell a tone: not the same as no tone
    const bool unknown = !tone.any() && (m_opt.ctcss || m_opt.dcs) && (ms < 1200 || c.late);
    const QString toneText = tone.text();
    const QString noTone = unknown ? QStringLiteral("tone not caught") : QStringLiteral("no tone");
    const double offsetHz = c.offsetN ? c.offsetSum / double(c.offsetN) * kDevScale : 0;
    Event e;
    e.tsMs = c.startMs;
    e.source = kSourceVoice;
    e.sourceId = toneText.isEmpty() ? c.ch.name : QStringLiteral("%1 · %2").arg(c.ch.name, toneText);
    e.name = e.sourceId;
    e.freqMhz = c.ch.hz / 1e6;
    const bool speech = sp.known ? sp.speech : true;
    const QString what = callTone                                     ? QStringLiteral("Tone %1 s")
                         : !c.data.isEmpty() && !(sp.known && sp.speech) ? QStringLiteral("Data %1 s")
                         : speech                                     ? QStringLiteral("Talked %1 s")
                                                                      : QStringLiteral("Carrier only %1 s");
    QStringList s{what.arg(ms / 1000, 0, 'f', 1) + (c.late ? QStringLiteral(" (joined late)") : QString()), toneText.isEmpty() ? noTone : toneText,
                  QStringLiteral("%1 dB").arg(c.peakSnr, 0, 'f', 0), QStringLiteral("%1%2 Hz off").arg(offsetHz >= 0 ? "+" : "").arg(std::lround(offsetHz))};
    s << c.data;
    e.summary = s.join(QStringLiteral(" · "));
    QJsonObject p{{QStringLiteral("kind"), QStringLiteral("voice")},
                  {QStringLiteral("receiver"), QStringLiteral("gmrs")},
                  {QStringLiteral("channel"), c.ch.name},
                  {QStringLiteral("service"), c.ch.frs ? QStringLiteral("FRS") : QStringLiteral("GMRS")},
                  {QStringLiteral("repeater_input"), c.ch.input},
                  {QStringLiteral("duration_s"), std::round(ms / 100) / 10},
                  {QStringLiteral("snr_db"), std::round(c.peakSnr)},
                  {QStringLiteral("offset_hz"), double(std::lround(offsetHz))},
                  {QStringLiteral("mode"), QStringLiteral("NFM")},
                  {QStringLiteral("via"), QStringLiteral("GMRS tab")}};
    if (tone.any()) {
        p.insert(QStringLiteral("tone"), toneText);
        p.insert(QStringLiteral("tone_kind"), tone.kind());
        if (tone.toneHz > 0)
            p.insert(QStringLiteral("ctcss_hz"), tone.toneHz);
        else {
            p.insert(QStringLiteral("dcs_code"), decode::ToneSquelch::dcsText(tone.dcsCode, false));
            if (tone.twin >= 0)
                p.insert(QStringLiteral("dcs_inverted_twin"), decode::ToneSquelch::dcsText(tone.twin, true));
        }
    }
    else if (unknown)
        p.insert(QStringLiteral("tone_unknown"), true);
    if (c.late)
        p.insert(QStringLiteral("joined_late"), true);
    if (sp.known)
        p.insert(QStringLiteral("speech"), sp.speech);
    if (!c.data.isEmpty())
        p.insert(QStringLiteral("data"), QJsonArray::fromStringList(c.data));
    e.payload = p;
    {
        QMutexLocker l(&m_liveMutex);
        ++m_counts[c.index];
        GmrsLive& L = m_live[c.index];
        L.lastMs = c.startMs + qint64(ms);
        L.lastTone = toneText.isEmpty() ? noTone : toneText;
    }
    emitEvent(e);
    emit heard(c.index, toneText);
}

void GmrsCollector::publish()
{
    QMutexLocker l(&m_liveMutex);
    for (auto& c : m_chans) {
        GmrsLive& L = m_live[c->index];
        L.watched = watched(c->index);
        L.listening = c->here && !m_tuning;
        L.open = c->open;
        L.snrDb = c->here ? c->snr : -99;
        L.sinceMs = c->open ? c->startMs : 0;
        L.tone = c->open ? c->tones.result().text() : QString();
        L.data = c->open ? c->data.join(QStringLiteral(" · ")) : QString();
        L.count = m_counts[c->index];
    }
}

} // namespace sdrint
