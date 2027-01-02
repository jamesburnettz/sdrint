// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
#include "engine.h"

#include "adsb/aircraft_db.h"
#include "adsb/learned_db.h"
#include "adsb/world_db.h"
#include "core/app_paths.h"
#include "device/rtlsdr_backend.h"
#include "device/sim_backend.h"
#include "lora/meshtastic_crypto.h"
#include "sim/sim_generator.h"

#include <QDir>
#include <QTimer>

namespace sdrint {

Engine::Engine(const EngineOptions& opts, QObject* parent) : QObject(parent), options(opts)
{
    registerMetaTypes();
    {
        auto s = AppPaths::settings();
        settings.load(*s);
    }
    if (opts.simulate) {
        world = std::make_shared<sim::SimWorld>(settings.homeLat.value_or(38.8895), settings.homeLon.value_or(-77.0353),
                                                settings.aprsFreqHz);
        auto w = world;
        backend = std::make_unique<device::SimBackend>(std::max(1, opts.simulatedDongles), [w](int idx) {
            return std::unique_ptr<device::SampleGenerator>(new sim::SimGenerator(w, idx));
        });
    } else {
        auto remote = std::make_unique<device::RemoteBackend>();
        remotes = remote.get();
        backend = std::make_unique<device::AllDongles>(std::make_unique<device::RtlSdrBackend>(), std::move(remote));
    }
    arbiter = new device::DeviceArbiter(backend.get(), this);
    deviceMonitor = new device::DeviceMonitor(backend.get(), 2000, this);
    bus = new dsp::SpectrumBus(this);
    db = new DatabaseService(this);

    aprs = std::make_shared<AprsCollector>();
    adsb = std::make_shared<AdsbCollector>();
    mesh = std::make_shared<MeshCollector>();
    meshcore = std::make_shared<MeshcoreCollector>();
    ism = std::make_shared<IsmCollector>();
    uat = std::make_shared<UatCollector>();
    vdl2 = std::make_shared<Vdl2Collector>();
    lora = std::make_shared<LoraCollector>();
    gmrs = std::make_shared<GmrsCollector>();
    controller = new MonitorController(arbiter, this);
    for (Collector* c : collectors())
        c->setSpectrumBus(bus);
    controller->addCollector(aprs.get(), aprs);
    controller->addCollector(adsb.get(), adsb);
    controller->addCollector(mesh.get(), mesh);
    controller->addCollector(meshcore.get(), meshcore);
    controller->addCollector(ism.get(), ism);
    controller->addCollector(uat.get(), uat);
    controller->addCollector(vdl2.get(), vdl2);
    controller->addCollector(lora.get(), lora);
    controller->addCollector(gmrs.get(), gmrs);

    for (Collector* c : collectors()) {
        connect(c, &Collector::eventDecoded, db, [this](const Event& e) { db->submit(e); });
        connect(c, &Collector::eventDecoded, this, &Engine::eventDecoded);
    }
    connect(deviceMonitor, &device::DeviceMonitor::devicesChanged, controller, &MonitorController::setDevices);
    codecs = new codec::Codecs(this);
    codecs->loadInstalled();   // before any voice is decoded
    radio = new radio::RadioManager(arbiter, controller, bus, this);
    radio->load(AppPaths::dataDir());
    adoptReceiverPpm();
    controller->setDevicePpm(radio->config().ppm);
    connect(radio, &radio::RadioManager::configChanged, controller, [this] { controller->setDevicePpm(radio->config().ppm); });
    connect(radio, &radio::RadioManager::event, this, [this](const Event& e) {
        db->submit(e);
        emit eventDecoded(e);
    });
    adsb::AircraftDb::loadDefault(AppPaths::dataDir());   // offline FAA registry (built in)
    adsb::WorldAircraftDb::loadDefault(AppPaths::dataDir());   // worldwide, if the user downloaded it
    const QString learnedPath = QDir(AppPaths::dataDir()).filePath(QStringLiteral("learned_aircraft.json"));
    adsb::LearnedAircraftDb::instance().load(learnedPath);
    applySettings();
}

Engine::~Engine()
{
    shutdown();
    // These use the backend from their own threads: delete them before the
    // backend member goes (Qt would delete them as children only afterwards).
    delete radio;
    radio = nullptr;
    delete controller;
    controller = nullptr;
    delete deviceMonitor;
    deviceMonitor = nullptr;
    delete arbiter;
    arbiter = nullptr;
    remotes = nullptr;
    backend.reset();
}

QList<Collector*> Engine::collectors() const
{
    return {aprs.get(), adsb.get(), mesh.get(), meshcore.get(), ism.get(), uat.get(), vdl2.get(), lora.get(), gmrs.get()};
}

void Engine::start()
{
    db->open(AppPaths::databaseFile());
    deviceMonitor->start();
    if (settings.resumeLastMode && !settings.lastMode.isEmpty()) {
        const QStringList last = settings.lastMode;
        // give the device monitor a moment to find the dongles
        QTimer::singleShot(3000, this, [this, last] {
            for (const QString& s : last)
                controller->start(s);
        });
    }
}

GmrsCollector::Options gmrsOptions(const AppSettings& s)
{
    GmrsCollector::Options o;
    o.watch = s.gmrsWatch;
    o.squelchDb = s.gmrsSquelchDb;
    o.ctcss = s.gmrsCtcss;
    o.dcs = s.gmrsDcs;
    o.inverted = s.gmrsDcsInverted;
    static const double share[] = {0.75, 0.6, 0.45};
    o.minShare = share[std::clamp(s.gmrsSensitivity, 0, 2)];
    o.data = s.gmrsData;
    o.frs = s.gmrsFrs;
    o.sound = s.gmrsSound;
    for (int i = 0; i < gmrsChannels().size(); ++i)
        if (s.gmrsIgnored.contains(gmrsChannels()[i].name))
            o.ignored << i;
    return o;
}

double Engine::targetHz(const QString& source) const
{
    if (source == kSourceAprs)
        return settings.aprsFreqHz;
    if (source == kSourceAdsb)
        return 1090e6;
    if (source == kSourceMesh)
        return settings.meshFreqHz;
    if (source == QLatin1String("lora"))
        return settings.loraCenterHz;
    if (source == QLatin1String("gmrs"))
        return gmrs->centerHz() + GmrsCollector::kBelowHz;
    if (AppSettings::radioSources().contains(source)) {
        const QList<double> f = settings.radio(source).freqsHz;
        return f.isEmpty() ? 0 : f.first();
    }
    return 0;
}

void Engine::applySettings()
{
    if (remotes) {
        QList<device::RemoteSdr> l;
        for (const AppSettings::Remote& r : std::as_const(settings.remotes))
            l.append({r.address, r.password});
        remotes->setRemotes(l);
    }
    aprs->setFrequency(settings.aprsFreqHz);
    aprs->setOffset(settings.aprsOffsetHz);
    aprs->setGain(settings.aprsGainTenths);
    adsb->setGain(settings.adsbGainTenths);
    adsb->setHome(settings.homeLat, settings.homeLon);
    mesh->setFrequency(settings.meshFreqHz);
    mesh->setPreset(settings.meshPreset);
    mesh->setGain(settings.meshGainTenths);
    mesh->setChannels(lora::meshChannelList(settings.meshDecodePublic, settings.meshChannels));
    lora->setFrequencies({settings.loraCenterHz});
    lora->setGain(settings.loraGainTenths);
    lora->setChannels(lora::meshChannelList(settings.meshDecodePublic, settings.meshChannels));
    controller->setPreferredDevice(QStringLiteral("lora"), settings.loraDeviceId);
    gmrs->setOptions(gmrsOptions(settings));
    gmrs->setGain(settings.gmrsGainTenths);
    gmrs->setLoraChannels(lora::meshChannelList(settings.meshDecodePublic, settings.meshChannels));
    controller->setPreferredDevice(QStringLiteral("gmrs"), settings.gmrsDeviceId);
    meshcore->setModem(settings.meshcoreSf, settings.meshcoreBwHz);
    for (RadioCollector* c : std::initializer_list<RadioCollector*>{meshcore.get(), ism.get(), uat.get(), vdl2.get()}) {
        const AppSettings::Radio r = settings.radio(c->source());
        c->setFrequencies(r.freqsHz);
        c->setGain(r.gainTenths);
        controller->setPreferredDevice(c->source(), r.deviceId);
    }
    for (Collector* c : collectors())
        c->setSpectrumOptions(settings.fftSize, settings.rowsPerSecond);
    for (const QString& src : allSourceIds())
        radio->hits()->setServiceFrequency(src, targetHz(src));
    controller->setAlternateSeconds(settings.alternateSec);
    radio->setTurnSeconds(settings.alternateSec);   // the same turns for the signals and the sweep
    controller->setPreferredDevice(kSourceAprs, settings.aprsDeviceId);
    controller->setPreferredDevice(kSourceAdsb, settings.adsbDeviceId);
    controller->setPreferredDevice(kSourceMesh, settings.meshDeviceId);
    if (world) {
        world->setAprsFrequency(settings.aprsFreqHz);
        world->setMesh(settings.meshFreqHz, settings.meshPreset);
        world->setMeshcore(settings.radio(kSourceMeshcore).freqsHz.value(0, 910.525e6), settings.meshcoreSf,
                           settings.meshcoreBwHz);
        if (settings.homeLat && settings.homeLon)
            world->setHome(*settings.homeLat, *settings.homeLon);
    }
}

void Engine::adoptReceiverPpm()
{
    radio::RadioManager::Config cfg = radio->config();
    bool moved = false, cleared = false;
    auto adopt = [&](int& ppm, const QString& device) {
        if (ppm == 0)
            return;
        if (!device.isEmpty() && !cfg.ppm.contains(device)) {
            cfg.ppm[device] = ppm;
            moved = true;
        }
        ppm = 0;
        cleared = true;
    };
    adopt(settings.aprsPpm, settings.aprsDeviceId);
    adopt(settings.adsbPpm, settings.adsbDeviceId);
    adopt(settings.meshPpm, settings.meshDeviceId);
    adopt(settings.loraPpm, settings.loraDeviceId);
    for (const QString& src : AppSettings::radioSources())
        adopt(settings.radio(src).ppm, settings.radio(src).deviceId);
    if (moved)
        radio->setConfig(cfg);
    if (cleared)
        saveSettings();
}

void Engine::saveSettings()
{
    auto s = AppPaths::settings();
    settings.save(*s);
}

void Engine::shutdown()
{
    if (m_shutDown)
        return;
    m_shutDown = true;
    deviceMonitor->stop();   // no dongle probe may run while the receivers close
    settings.lastMode = controller->selectedSources();
    for (const QString& s : radio->pausedSources())   // lent to a signal or sweep: back on air next time
        if (!settings.lastMode.contains(s))
            settings.lastMode.append(s);
    radio->shutdown();
    if (adsb::LearnedAircraftDb::instance().isDirty())
        adsb::LearnedAircraftDb::instance().save(QDir(AppPaths::dataDir()).filePath(QStringLiteral("learned_aircraft.json")));
    saveSettings();
    controller->setRetryEnabled(false);
    arbiter->stopAll();
    arbiter->waitIdle(4000);
    db->stop();
}

} // namespace sdrint
