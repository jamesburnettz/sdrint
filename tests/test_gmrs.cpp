// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// The GMRS tab's receiver: CTCSS tones and DCS codes told within a second,
// the channels watched, FRS on or off, data in a transmission, a strong
// neighbour's splash not taken for a transmission.
#include "collectors/gmrs_collector.h"
#include "aprs/ax25.h"
#include "decode/burst_id.h"
#include "decode/tone_squelch.h"
#include "lora/lora_codec.h"
#include "sim/lora_synth.h"
#include "sim/signal_synth.h"

#include <QtTest>
#include <random>

using namespace sdrint;
using namespace sdrint::decode;
using cf = std::complex<float>;

namespace {

constexpr double kAudio = 64000;

// FM discriminator output (in units of 6 kHz) of a transmission: voice-like
// audio and its tone or code
std::vector<float> subAudio(double seconds, double tone, int dcs, bool invert, unsigned seed)
{
    std::mt19937 g(seed);
    std::normal_distribution<float> n(0.f, 0.05f);
    std::vector<float> x(size_t(seconds * kAudio));
    const uint32_t w = dcs >= 0 ? dcsWord(dcs) : 0;
    for (size_t i = 0; i < x.size(); ++i) {
        const double t = double(i) / kAudio;
        double sub = 0;
        if (tone > 0)
            sub = std::sin(2 * M_PI * tone * t);
        else if (dcs >= 0)
            sub = ((w >> (int(t * 134.4) % 23) & 1) != invert) ? 1 : -1;
        const double voice = 0.35 * std::sin(2 * M_PI * 520 * t) * std::max(0.0, std::sin(2 * M_PI * 4 * t));
        x[i] = float(voice + 500.0 / 6000 * sub) + n(g);
    }
    return x;
}

ToneSquelch::Result tell(const std::vector<float>& x, double upToSec, ToneSquelch::Options o = {})
{
    ToneSquelch s;
    s.configure(kAudio, o);
    s.process(x.data(), std::min(x.size(), size_t(upToSec * kAudio)));
    return s.result();
}

// one GMRS transmission on the air
struct Tx {
    double hz;
    double at, len;         // s
    double tone = 0;
    int dcs = -1;
    bool dtmf = false;
    double amp = 0.1;       // the noise is 0.01 a sample
    int fsk4 = 0;           // digital voice: four levels at this many symbols a second
    QByteArray ax25;        // a packet, 1200 baud AFSK
};

// a channel at 64 kS/s: FM by the frequency (Hz) of each sample, with noise
std::vector<cf> channel(const std::vector<double>& hz, unsigned seed, double quiet = 0.15)
{
    const double rate = 64000;
    std::mt19937 g(seed);
    std::normal_distribution<float> n(0, 0.05f);
    std::vector<cf> x;
    for (size_t i = 0; i < size_t(quiet * rate); ++i)
        x.emplace_back(n(g), n(g));
    double ph = 0;
    for (double f : hz) {
        ph += 2 * M_PI * f / rate;
        x.push_back(cf(float(std::cos(ph)), float(std::sin(ph))) + cf(n(g), n(g)));
    }
    for (size_t i = 0; i < size_t(0.1 * rate); ++i)
        x.emplace_back(n(g), n(g));
    return x;
}

// four levels at 4800 baud (600 Hz a step), smoothed a little; the sync word (hex) first if any
std::vector<double> fsk4(double ms, const char* sync, unsigned seed)
{
    std::vector<int> sym;
    for (const char* c = sync; c && *c; ++c) {
        const int nib = QByteArray(1, *c).toInt(nullptr, 16);
        for (int sh = 2; sh >= 0; sh -= 2) {
            const int d = (nib >> sh) & 3;
            sym.push_back(d == 1 ? 3 : d == 0 ? 1 : d == 2 ? -1 : -3);
        }
    }
    std::mt19937 g(seed);
    const double rate = 64000, sps = rate / 4800;
    while (sym.size() < size_t(ms / 1000 * 4800))
        sym.push_back(int(g() % 4) * 2 - 3);
    std::vector<double> hz;
    double y = 0;
    for (size_t i = 0; i < size_t(double(sym.size()) * sps); ++i) {
        y += 0.35 * (sym[size_t(double(i) / sps)] * 600.0 - y);
        hz.push_back(y);
    }
    return hz;
}

std::vector<cf> air(const QList<Tx>& txs, double centerHz, double seconds)
{
    const double fs = GmrsCollector::kRate;
    std::mt19937 g(7);
    std::normal_distribution<float> d(0.f, 0.01f);
    std::vector<cf> x(size_t(seconds * fs));
    for (cf& v : x)
        v = cf(d(g), d(g));
    static const double rows[] = {697, 770, 852, 941}, cols[] = {1209, 1336, 1477};
    for (const Tx& t : txs) {
        const uint32_t w = t.dcs >= 0 ? dcsWord(t.dcs) : 0;
        const std::vector<float> afsk = t.ax25.isEmpty() ? std::vector<float>() : sim::aprsFrameAudio(t.ax25, fs, 1.0);
        std::mt19937 sym(3);
        double ph = 0;
        const size_t a = size_t(t.at * fs), b = std::min(x.size(), size_t((t.at + t.len) * fs));
        for (size_t i = a; i < b; ++i) {
            const double u = double(i - a) / fs, s = double(i) / fs;
            double audio = 0;
            if (t.fsk4) {
                static int level = 0;
                static long at = -1;
                const long k = long(u * t.fsk4);
                if (k != at) {
                    at = k;
                    level = int(sym() % 4) * 2 - 3;
                }
                audio = 600.0 * level;
            } else if (!afsk.empty()) {
                const size_t k = i - a;
                audio = k < afsk.size() ? 3000 * afsk[k] : 0;
            } else if (t.dtmf) {
                const int k = int(u / 0.14);
                if (k < 4 && std::fmod(u, 0.14) < 0.08) {
                    const int digit = "7351"[k] - '0', r = (digit - 1) / 3, c = (digit - 1) % 3;
                    audio = 1100 * (std::sin(2 * M_PI * rows[r] * s) + std::sin(2 * M_PI * cols[c] * s));
                }
            } else {
                audio = 2300 * std::sin(2 * M_PI * 520 * s) * std::max(0.0, std::sin(2 * M_PI * 4 * s));
            }
            if (t.tone > 0)
                audio += 500 * std::sin(2 * M_PI * t.tone * s);
            else if (t.dcs >= 0)
                audio += (w >> (int(u * 134.4) % 23) & 1) ? 500 : -500;
            ph += 2 * M_PI * (t.hz - centerHz + audio) / fs;
            x[i] += float(t.amp) * cf(float(std::cos(ph)), float(std::sin(ph)));
        }
    }
    return x;
}

struct Run {
    QList<Event> events;
    explicit Run(const GmrsCollector::Options& o, const QList<Tx>& txs, int side = 0, double seconds = 12,
                 const QList<QPair<double, std::vector<cf>>>& extra = {})
    {
        GmrsCollector c;
        c.setSynchronous(true);
        c.setOptions(o);
        QObject::connect(&c, &Collector::eventDecoded, [this](const Event& e) { events << e; });
        const double center = GmrsCollector::centerOf(side);
        c.startOffline(GmrsCollector::kRate, center, 1700000000000LL);
        std::vector<cf> x = air(txs, center, seconds);
        for (const auto& [at, burst] : extra)
            for (size_t i = 0; i < burst.size() && size_t(at * GmrsCollector::kRate) + i < x.size(); ++i)
                x[size_t(at * GmrsCollector::kRate) + i] += burst[i];
        for (size_t at = 0; at < x.size(); at += 16384)
            c.processComplex(x.data() + at, std::min<size_t>(16384, x.size() - at));
    }
    QStringList heard() const
    {
        QStringList l;
        for (const Event& e : events)
            l << e.sourceId;
        return l;
    }
};

} // namespace

class TestGmrs : public QObject {
    Q_OBJECT
private slots:
    void channels()
    {
        const QVector<GmrsChannel>& l = gmrsChannels();
        QCOMPARE(l.size(), 30);
        QCOMPARE(l[0].hz, 462.550e6);
        QCOMPARE(l[7].hz, 462.725e6);
        QCOMPARE(l[8].hz, 467.550e6);
        QVERIFY(l[8].input);
        QCOMPARE(l[16].name, QStringLiteral("FRS 1"));
        QCOMPARE(l[16].hz, 462.5625e6);
        QCOMPARE(l[29].hz, 467.7125e6);
        QCOMPARE(gmrsChannelAt(462.6125e6), 18);
        // the eight are within reach of the centre, and clear of its spike
        for (const GmrsChannel& c : l) {
            const double off = c.hz - GmrsCollector::centerOf(c.side);
            QVERIFY(off > 200e3 && off < 400e3);
        }
    }

    void everyTone()
    {
        int n = 0;
        for (double f : ctcssTones()) {
            const ToneSquelch::Result r = tell(subAudio(1.2, f, -1, false, unsigned(n++)), 1.2);
            QVERIFY2(r.toneHz == f, qPrintable(QStringLiteral("%1: %2").arg(f).arg(r.text())));
        }
    }

    void dcs()
    {
        ToneSquelch::Options plain;
        plain.inverted = false;
        for (int code : {023, 0265, 0411, 0754}) {
            const ToneSquelch::Result r = tell(subAudio(1.5, 0, code, false, 3), 1.5, plain);
            QCOMPARE(r.text(), QStringLiteral("DCS ") + ToneSquelch::dcsText(code, false));
            QCOMPARE(r.toneHz, 0.0);
        }
        // every standard code sent inverted is another sent as is: 047I is 023N
        for (int code : dcsCodes())
            QVERIFY2(ToneSquelch::invertedTwin(code) >= 0, qPrintable(QString::number(code, 8)));
        QCOMPARE(ToneSquelch::invertedTwin(023), 047);
        QCOMPARE(tell(subAudio(1.5, 0, 047, true, 4), 1.5).text(), QStringLiteral("DCS 023N (047I)"));
        QCOMPARE(tell(subAudio(1.5, 0, 023, true, 4), 1.5, plain).text(), QStringLiteral("DCS 047N"));
    }

    void options()
    {
        ToneSquelch::Options o;
        o.ctcss = false;
        QVERIFY(!tell(subAudio(2, 141.3, -1, false, 1), 2, o).any());
        o = {};
        o.dcs = false;
        QVERIFY(!tell(subAudio(2, 0, 023, false, 1), 2, o).any());
        // voice alone: no tone
        QVERIFY(!tell(subAudio(3, 0, -1, false, 2), 3).any());
    }

    void transmissions()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        const Run r(o, {{462.650e6, 1.0, 3.0, 141.3}, {462.600e6, 2.0, 3.0, 0, 023}, {462.700e6, 6.0, 1.5, 100.0, -1, true}, {462.6125e6, 8.5, 2.5}});
        const QStringList h = r.heard();
        QVERIFY2(h.contains(QStringLiteral("GMRS 19 · CTCSS 141.3 Hz")), qPrintable(h.join(u'\n')));
        QVERIFY2(h.contains(QStringLiteral("GMRS 17 · DCS 023N (047I)")), qPrintable(h.join(u'\n')));
        QVERIFY2(h.contains(QStringLiteral("GMRS 21 · CTCSS 100.0 Hz")), qPrintable(h.join(u'\n')));
        QCOMPARE(h.size(), 3);   // FRS 3 is not watched
        for (const Event& e : r.events) {
            QCOMPARE(e.source, kSourceVoice);
            QCOMPARE(receiverOf(e), QStringLiteral("gmrs"));
            if (e.name.startsWith(QLatin1String("GMRS 19"))) {
                QCOMPARE(e.payload.value(QStringLiteral("ctcss_hz")).toDouble(), 141.3);
                QVERIFY(std::fabs(e.payload.value(QStringLiteral("duration_s")).toDouble() - 3.0) < 0.5);
            }
            if (e.name.startsWith(QLatin1String("GMRS 21")))
                QVERIFY2(e.summary.contains(QLatin1String("DTMF: 7351")), qPrintable(e.summary));
        }
    }

    void dataOff()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        o.data = false;
        const Run r(o, {{462.700e6, 1.0, 1.5, 100.0, -1, true}}, 0, 4);
        QCOMPARE(r.events.size(), 1);
        QVERIFY(!r.events[0].summary.contains(QLatin1String("DTMF")));
    }

    void frsAndOneChannel()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        o.frs = true;
        const Run frs(o, {{462.6125e6, 1.0, 2.5}}, 0, 5);
        QCOMPARE(frs.heard(), QStringList{QStringLiteral("FRS 3")});
        o.watch = gmrsChannelAt(462.650e6);
        const Run one(o, {{462.650e6, 1.0, 2.0, 141.3}, {462.600e6, 1.0, 2.0, 0, 023}}, 0, 5);
        QCOMPARE(one.heard(), QStringList{QStringLiteral("GMRS 19 · CTCSS 141.3 Hz")});
    }

    void ignored()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        o.ignored = {gmrsChannelAt(462.650e6)};
        const Run r(o, {{462.650e6, 1.0, 2.0, 141.3}, {462.600e6, 1.0, 2.0, 0, 023}}, 0, 5);
        QCOMPARE(r.heard(), QStringList{QStringLiteral("GMRS 17 · DCS 023N (047I)")});
    }

    void inputs()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Inputs;
        const Run r(o, {{467.700e6, 1.0, 2.5, 0, 0411}}, 1, 5);
        ToneSquelch::Result want;
        want.dcsCode = 0411;
        want.twin = ToneSquelch::invertedTwin(0411);
        QCOMPARE(r.heard(), QStringList{QStringLiteral("GMRS 21 in · ") + want.text()});
        QVERIFY(r.events[0].payload.value(QStringLiteral("repeater_input")).toBool());
    }

    void noSplash()
    {
        // very strong on GMRS 19: its FRS neighbours 12.5 kHz away stay quiet
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        o.frs = true;
        const Run r(o, {{462.650e6, 1.0, 3.0, 141.3, -1, false, 1.0}}, 0, 5);
        QCOMPARE(r.heard(), QStringList{QStringLiteral("GMRS 19 · CTCSS 141.3 Hz")});
    }

    void weak()
    {
        // about 14 dB above the noise in the channel
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        const Run r(o, {{462.650e6, 1.0, 3.0, 141.3, -1, false, 0.008}, {462.575e6, 1.0, 3.0, 0, 0265, false, 0.008}}, 0, 5);
        QStringList h = r.heard();
        h.sort();
        QCOMPARE(h, (QStringList{QStringLiteral("GMRS 16 · DCS 265N (") + ToneSquelch::dcsText(ToneSquelch::invertedTwin(0265), true) + u')',
                                 QStringLiteral("GMRS 19 · CTCSS 141.3 Hz")}));
    }

    void tooShort()
    {
        // under a second with a tone: too little to tell it, which is not "no tone"
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        const Run r(o, {{462.650e6, 1.0, 0.6, 141.3}, {462.700e6, 2.0, 2.5}}, 0, 6);
        QCOMPARE(r.events.size(), 2);
        for (const Event& e : r.events)
            QVERIFY2(e.summary.contains(e.name.startsWith(QLatin1String("GMRS 19")) ? QLatin1String("tone not caught") : QLatin1String("no tone")), qPrintable(e.summary));
    }

    void moreData()
    {
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        const QByteArray frame = aprs::buildAx25Ui(QStringLiteral("KD4ABC-7"), QStringLiteral("APRS"), {}, QByteArray("!3854.00N/07702.00W>on GMRS"));
        Tx dv{462.575e6, 1.0, 3.0};
        dv.fsk4 = 4800;
        Tx pk{462.675e6, 5.0, 1.6};
        pk.ax25 = frame;
        const Run r(o, {dv, pk}, 0, 8);
        bool voice = false, packet = false, position = false;
        for (const Event& e : r.events) {
            voice |= e.name == QLatin1String("GMRS 16") && e.summary.contains(QLatin1String("Digital at 4800 baud"));
            packet |= e.name.startsWith(QLatin1String("GMRS 20")) && e.summary.contains(QLatin1String("KD4ABC-7"));
            position |= e.source == kSourceAprs && e.hasPosition() && receiverOf(e) == QLatin1String("gmrs");
        }
        QStringList all;
        for (const Event& e : r.events)
            all << e.name + QStringLiteral(": ") + e.summary;
        QVERIFY2(voice && packet && position, qPrintable(all.join(u'\n')));
    }

    void lora()
    {
        // a LoRa packet at 462.600 MHz, found and read with data on
        lora::LoraParams lp;
        lp.sf = 7;
        lp.cr = 1;
        lp.crc = true;
        sim::LoraSynthParams sp;
        sp.sf = 7;
        sp.bandwidth = 125e3;
        sp.sampleRate = GmrsCollector::kRate;
        sp.preamble = 16;
        sp.syncWord = 0x56;
        sp.carrierHz = 462.600e6;
        sp.extraOffsetHz = 462.600e6 - GmrsCollector::centerOf(0);
        sp.amplitude = 0.05f;
        const std::vector<cf> burst = sim::loraFrameIq(lora::encodeFrame(QByteArray("HELLO FROM GMRS"), lp), sp);
        GmrsCollector::Options o;
        o.watch = GmrsCollector::Channels;
        const Run r(o, {}, 0, 4, {{1.0, burst}});
        bool found = false;
        for (const Event& e : r.events)
            found |= e.summary.contains(QLatin1String("HELLO FROM GMRS")) && receiverOf(e) == QLatin1String("gmrs");
        QVERIFY2(found, qPrintable(r.heard().join(u'\n')));
        o.data = false;
        const Run off(o, {}, 0, 4, {{1.0, burst}});
        for (const Event& e : off.events)
            QVERIFY(!e.summary.contains(QLatin1String("HELLO")));
    }

    // what a burst no decoder read is
    void identify()
    {
        const double rate = 64000;
        // DMR: a base station's data sync word, then the rest of the burst
        BurstId d = identifyBurst(channel(fsk4(180, "DFF57D75DF5D", 1), 2), rate);
        QCOMPARE(d.system, QStringLiteral("DMR"));
        QVERIFY(!d.partial);
        QVERIFY2(d.text().startsWith(QStringLiteral("DMR (its sync word)")), qPrintable(d.text()));
        QCOMPARE(identifyBurst(channel(fsk4(240, "5575F5FF77FF", 3), 4), rate).system, QStringLiteral("P25 Phase 1"));
        // 4800 baud with no sync word of any system
        const BurstId none = identifyBurst(channel(fsk4(240, nullptr, 5), 6), rate);
        QVERIFY(none.system.isEmpty());
        QVERIFY2(none.noSync, qPrintable(none.text()));
        QVERIFY(none.text().contains(QStringLiteral("no DMR, P25, NXDN or dPMR sync word")));
        // a maker's own: two levels at 1200 baud
        std::vector<double> two;
        std::mt19937 g(7);
        double y = 0;
        double v = 0;
        for (int i = 0; i < 32000; ++i) {
            if (i * 1200 % 64000 < 1200)   // a new bit
                v = (g() & 1) ? 2500 : -2500;
            y += 0.3 * (v - y);
            two.push_back(y);
        }
        const BurstId own = identifyBurst(channel(two, 8), rate);
        QCOMPARE(own.baud, 1200);
        QVERIFY2(own.text().startsWith(QStringLiteral("Data of a kind not known: 1200 baud")), qPrintable(own.text()));
        // a call tone: two notes in turn
        std::vector<double> notes;
        for (int i = 0; i < int(rate * 1.2); ++i)
            notes.push_back(2500 * std::sin(2 * M_PI * ((i / 9600) % 2 ? 1500 : 1000) * i / rate));
        const BurstId call = identifyBurst(channel(notes, 9), rate);
        QCOMPARE(call.toneHz, (std::vector<int>{1000, 1500}));
        QCOMPARE(call.text(), QStringLiteral("Call tones 1000, 1500 Hz"));
        // noise: nothing
        std::normal_distribution<double> n(0, 1500);
        std::vector<double> hiss;
        for (int i = 0; i < int(rate * 0.8); ++i)
            hiss.push_back(n(g));
        QCOMPARE(identifyBurst(channel(hiss, 10), rate).text(), QString());
    }

    void quiet()
    {
        GmrsCollector::Options o;
        o.frs = true;
        const Run r(o, {}, 0, 10);
        QVERIFY2(r.events.isEmpty(), qPrintable(r.heard().join(u'\n')));
    }
};

QTEST_MAIN(TestGmrs)
#include "test_gmrs.moc"
