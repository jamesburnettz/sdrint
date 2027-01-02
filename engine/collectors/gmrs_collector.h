// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// The GMRS tab's receiver: the eight GMRS repeater channels (15-22,
// 462.550 - 462.725 MHz) and their repeater inputs (467.550 - 467.725 MHz),
// all at once on one side; with FRS on, FRS 1-14 too (the interstitial
// channels between them, on both sides). A channel whose neighbour 12.5 kHz
// away is far stronger is not taken as busy: that is the neighbour's splash. One stream of 1.024 MS/s, its centre 300 kHz
// below the eight (out of the way of the dongle's spike and of their mirror
// images), is cut into the channels by one FFT (dsp/channelizer.h).
// The two sides are 5 MHz apart, more than a dongle takes in: to watch all
// sixteen, it changes sides every few seconds, and stays while a channel on
// the side is busy.
// Each transmission is measured: how long, how strong, how far off frequency,
// its CTCSS tone or DCS code (decode/tone_squelch.h), voice or not. Each is
// stored as an event. With data on, also:
//  - in each transmission, every data format a Tuner signal looks for
//    (decode::Dsp): DTMF, MDC-1200, FMS, POCSAG, FLEX, EAS, M17 packets,
//    AX.25 at 1200 and 9600 baud; what none of them reads is told by its
//    symbol rate, and digital voice (P25, DMR, NXDN, dPMR) by its rate and
//    its even level;
//  - over the whole side at once, all the time: the sensors and remotes of
//    rtl_433 (as the 433 MHz receiver) and LoRa at any setting (as the LoRa
//    tab: Meshtastic, MeshCore, LoRaWAN, others), taken in at 1 MS/s.
#pragma once

#include "collectors/lora_collector.h"
#include "collectors/radio_collector.h"
#include "collectors/radio_collectors.h"
#include "decode/burst_id.h"
#include "decode/decoder.h"
#include "decode/tone_squelch.h"
#include "dsp/channelizer.h"
#include "radio/speech.h"

#include <QMutex>
#include <QVector>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace sdrint {

struct GmrsChannel {
    int number = 0;      // 15..22; FRS 1..14
    double hz = 0;
    bool input = false;  // a repeater input, 5 MHz up
    bool frs = false;    // an FRS channel (1-7 and 8-14, between the others)
    int side = 0;        // 0: 462 MHz, 1: 467 MHz
    QString name;        // "GMRS 15", "GMRS 15 in", "FRS 3"
};
// The GMRS channels 15-22, their inputs, then FRS 1-7 and 8-14 (the
// interstitial channels, 12.5 kHz between the others: on with Options::frs).
const QVector<GmrsChannel>& gmrsChannels();
int gmrsChannelAt(double hz);   // its index, -1: none

// What is going on on one channel, for the tab.
struct GmrsLive {
    bool watched = false;   // in what is watched
    bool listening = false; // the dongle is on its side now
    bool open = false;      // somebody is on it
    double snrDb = -99;
    qint64 sinceMs = 0;     // this transmission's start
    QString tone;           // this transmission's tone or code, so far
    QString data;           // and the data it sent
    qint64 lastMs = 0;      // the last one's end
    QString lastTone;
    int count = 0;          // transmissions since the start
};

class GmrsCollector : public RadioCollector {
    Q_OBJECT
public:
    static constexpr double kRate = 1.024e6;
    static constexpr double kBelowHz = 300e3;   // the centre, below the eight
    // What is watched: both sides, one side, or one channel (its index).
    enum Watch { All = -3, Channels = -2, Inputs = -1 };

    struct Options {
        int watch = All;
        double squelchDb = 8;
        bool ctcss = true, dcs = true, inverted = true;
        double minShare = 0.6;
        bool data = true;
        bool frs = false;          // FRS 1-14 as well
        QList<int> ignored;        // channels (indices) left out
        bool sound = false;
        double dwellSec = 3;       // on a side, when watching all
    };

    explicit GmrsCollector(QObject* parent = nullptr);
    ~GmrsCollector() override;

    double centerHz() const override;
    double streamRate() const override { return kRate; }
    void setOptions(const Options& o);   // any thread; taken over at the next block
    Options options() const;
    QVector<GmrsLive> live() const;
    bool onInputs() const { return m_side.load() == 1; }
    static double centerOf(int side);   // 0: 462 MHz, 1: 467 MHz
    bool watches(int index) const;      // with these options (any thread)
    static bool watchedBy(const Options& o, int index);

    void attachRetuner(std::function<bool(uint32_t)> fn) override;
    void setSynchronous(bool on) { m_lora->setSynchronous(on); }   // tests: LoRa searched in order
    // Meshtastic keys for the LoRa looked for with data on (thread-safe)
    void setLoraChannels(const QList<lora::MeshChannelKey>& keys) { m_lora->setChannels(keys); }

signals:
    // 16-bit mono at 32 kHz, the channel heard (with Options::sound); device thread
    void audio(const QByteArray& pcm);
    // a transmission ended (also stored as an event); device thread
    void heard(int channel, const QString& tone);

protected:
    void configureChain(double rate, double centerHz) override;
    void processBlock(const dsp::cf* x, size_t n) override;

private:
    struct Chan {
        int index = 0;
        GmrsChannel ch;
        bool here = false;                  // on the side the dongle is on
        dsp::OlsChannel och;
        std::vector<dsp::cf> iq;
        std::deque<dsp::cf> preroll;        // the last 150 ms, for what came before the squelch opened
        dsp::FmDiscriminator disc;
        std::vector<float> fm;
        decode::ToneSquelch tones;
        radio::SpeechMeter speech;
        std::unique_ptr<decode::Dsp> dsp;   // the data formats
        decode::Resampler rs48;
        std::vector<float> a48;
        std::vector<float> baudBuf;         // the first second, at 48 kHz
        std::vector<dsp::cf> head;          // the first 1.5 s of the channel itself: what it is, if nothing read it
        qint64 lastDataMs = 0;              // the last burst of data not known (Part 95: one each 30 s)
        double power = 0;                   // the channel's bins, summed between decisions
        bool open = false;
        double closeAt = 0;                 // the squelch hangs on until then (ms)
        double openedAt = 0;
        bool late = false;                  // already on the air when the dongle came to its side
        qint64 startMs = 0;
        double peakSnr = -99, snr = -99;
        double offsetSum = 0;
        quint64 offsetN = 0;
        QStringList data;
        QString shownTone;
    };

    void reconfigure();
    void onBlock();
    void decide();
    void begin(Chan& c);
    void feed(Chan& c, const dsp::cf* x, size_t n);
    void finish(Chan& c);
    void sound(Chan& c, const float* fm, size_t n);
    void onReport(Chan& c, const QString& proto, const QString& text);
    void onFrame(Chan& c, const QByteArray& ax25);
    bool watched(int index) const;
    void switchSide();
    void publish();
    void retuneLoop();
    void startWide();                        // rtl_433 and LoRa, over the side
    void wide(const dsp::cf* x, size_t n);

    // device thread
    Options m_opt;
    double m_rateNow = kRate, m_center = 0;
    dsp::OlsChannelizer m_ch;
    std::vector<std::unique_ptr<Chan>> m_chans;   // one for each of gmrsChannels()
    std::vector<float> m_binPower;
    int m_blocksSince = 0;
    double m_ms = 0, m_sideSince = 0;
    size_t m_settle = 0;
    bool m_tuning = false;
    quint64 m_wantGen = 0;
    int m_playing = -1;
    dsp::FirReal m_audioLp;
    std::vector<int16_t> m_pcm;
    int m_audioPhase = 0;
    float m_hpPrev = 0, m_hpOut = 0;

    // with data on, over the whole side
    std::unique_ptr<IsmCollector> m_ism;
    std::unique_ptr<LoraCollector> m_lora;
    decode::Resampler m_rsI, m_rsQ;          // to 1 MS/s, a whole number of samples a LoRa chip
    std::vector<float> m_i, m_q, m_oi, m_oq;
    std::vector<dsp::cf> m_loraIn;
    bool m_wideOn = false;

    mutable QMutex m_optMutex;
    Options m_reqOpt;
    quint64 m_reqSerial = 0, m_optSerial = 0;
    std::atomic<int> m_side{0};
    mutable QMutex m_liveMutex;
    QVector<GmrsLive> m_live;
    QVector<int> m_counts;

    // retuning, on a thread of its own (the device thread runs libusb's events)
    std::mutex m_rtMutex, m_rtFnMutex;
    std::condition_variable m_rtCv;
    std::function<bool(uint32_t)> m_retuner;
    uint32_t m_rtHz = 0;
    quint64 m_rtGen = 0;
    std::atomic<quint64> m_rtDone{0};
    bool m_rtQuit = false;
    std::thread m_rtThread;
};

} // namespace sdrint
