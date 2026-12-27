// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
#include "pages/gmrs_page.h"

#include "app_context.h"
#include "collectors/gmrs_collector.h"
#include "helpers.h"
#include "models/event_model.h"
#include "theme.h"
#include "widgets/dongle_picker.h"
#include "widgets/meter.h"
#include "widgets/spectrum_view.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QLabel>
#include <QPushButton>
#include <QSplitter>
#include <QStandardItemModel>
#include <QTabWidget>
#include <QTableView>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>

namespace sdrint::ui {

namespace {

const QString kGmrs = QStringLiteral("gmrs");

QTableWidget* table(const QStringList& headers, int stretch)
{
    auto* t = new QTableWidget(0, int(headers.size()));
    t->setHorizontalHeaderLabels(headers);
    t->setSelectionBehavior(QAbstractItemView::SelectRows);
    t->setSelectionMode(QAbstractItemView::SingleSelection);
    t->setEditTriggers(QAbstractItemView::NoEditTriggers);
    t->setAlternatingRowColors(true);
    t->setShowGrid(false);
    t->setWordWrap(false);
    t->verticalHeader()->hide();
    t->verticalHeader()->setDefaultSectionSize(t->fontMetrics().height() + 8);
    t->horizontalHeader()->setHighlightSections(false);
    t->horizontalHeader()->setSectionResizeMode(stretch, QHeaderView::Stretch);
    return t;
}

enum ChanCol { CName, CFreq, CUse, CNow, CTone, CLast, CLastTone, CCount, CCount_ };
enum ToneCol { TChan, TFreq, TTone, TCount, TTime, TLast, TData, TCount_ };

} // namespace

GmrsPage::GmrsPage(AppContext* ctx, QWidget* parent) : QWidget(parent), m_ctx(ctx)
{
    Engine* e = ctx->engine();
    MonitorController* c = e->controller;
    const AppSettings& s = ctx->settings();
    auto* v = new QVBoxLayout(this);
    v->setContentsMargins(14, 10, 14, 8);
    v->setSpacing(8);

    // the title, where, the dongle and Start
    auto* head = new QHBoxLayout;
    head->setSpacing(10);
    auto* name = new QLabel(tr("GMRS"), this);
    QFont big = name->font();
    big.setPointSizeF(big.pointSizeF() * 1.6);
    big.setBold(true);
    name->setFont(big);
    name->setStyleSheet(QStringLiteral("color: %1").arg(theme().source(kGmrs).name()));
    head->addWidget(name);
    m_window = new QLabel(this);
    QFont mid = m_window->font();
    mid.setPointSizeF(mid.pointSizeF() * 1.2);
    m_window->setFont(mid);
    head->addWidget(m_window);
    head->addStretch();
    m_dongle = new DonglePicker(ctx, this);
    connect(m_dongle, &DonglePicker::picked, this, [this](const QString& id) {
        AppSettings& st = m_ctx->settings();
        if (st.gmrsDeviceId == id)
            return;
        st.gmrsDeviceId = id;
        MonitorController* mc = m_ctx->engine()->controller;
        const bool on = mc->isSelected(kGmrs);
        if (on)
            mc->stop(kGmrs);
        m_ctx->settingsChanged();
        if (on)
            QTimer::singleShot(300, mc, [mc] { mc->start(kGmrs); });
    });
    head->addWidget(m_dongle);
    m_main = new QPushButton(this);
    head->addWidget(m_main);
    v->addLayout(head);

    // what to watch, and how
    auto* opts = new QHBoxLayout;
    opts->setSpacing(8);
    m_watch = new QComboBox(this);
    m_watch->setToolTip(tr("All channels and inputs (the dongle takes turns between 462 and 467 MHz and stays while one is busy), "
                           "one side only (all of it at once), or a single channel"));
    m_watch->setMinimumContentsLength(30);
    opts->addWidget(m_watch);
    m_frs = new QPushButton(tr("FRS"), this);
    m_frs->setCheckable(true);
    m_frs->setToolTip(tr("Also watch FRS 1-14, including the interstitial channels 462.5625-462.7125 MHz (FRS / GMRS 1-7) "
                         "and 467.5625-467.7125 MHz (FRS 8-14)"));
    opts->addWidget(m_frs);
    opts->addSpacing(10);
    m_ctcss = new QCheckBox(tr("CTCSS"), this);
    m_ctcss->setToolTip(tr("Find the CTCSS tone (PL, 67.0-254.1 Hz) of each transmission"));
    m_dcs = new QCheckBox(tr("DCS"), this);
    m_dcs->setToolTip(tr("Find the DCS code (DPL, 023-754) of each transmission"));
    m_inv = new QCheckBox(tr("Inverted"), this);
    m_inv->setToolTip(tr("DCS codes sent inverted (I) too. An inverted code that is the same on air as another code sent as is "
                         "is shown as that one (023N for 047I)"));
    opts->addWidget(m_ctcss);
    opts->addWidget(m_dcs);
    opts->addWidget(m_inv);
    m_sens = new QComboBox(this);
    m_sens->addItems({tr("Strict"), tr("Normal"), tr("Weak signals")});
    m_sens->setToolTip(tr("How clearly a tone has to stand out: Strict for few mistakes, Weak signals to tell tones on noisy transmissions"));
    opts->addWidget(m_sens);
    opts->addSpacing(10);
    m_data = new QPushButton(tr("Data"), this);
    m_data->setCheckable(true);
    m_data->setToolTip(tr("Look for data. In each transmission: DTMF, MDC-1200, FMS, POCSAG, FLEX, EAS, M17 packets, AX.25 packets "
                          "(1200 and 9600 baud; positions go on the map), digital voice (P25, DMR, NXDN, dPMR) by its symbol rate, "
                          "and any other burst by its symbol rate. Over the whole band at once: the sensors and remotes of rtl_433 "
                          "and LoRa at any setting (Meshtastic, MeshCore, LoRaWAN and others). Uses more of the computer"));
    opts->addWidget(m_data);
    opts->addSpacing(10);
    opts->addWidget(new QLabel(tr("Squelch"), this));
    m_squelch = new QDoubleSpinBox(this);
    m_squelch->setRange(3, 40);
    m_squelch->setDecimals(0);
    m_squelch->setSuffix(tr(" dB"));
    m_squelch->setKeyboardTracking(false);
    m_squelch->setToolTip(tr("A channel is busy when it is this far above the noise"));
    opts->addWidget(m_squelch);
    m_sound = new QCheckBox(tr("Sound"), this);
    m_sound->setToolTip(tr("Play the channel that is busy (the first one, while there are several)"));
    opts->addWidget(m_sound);
    opts->addStretch();
    v->addLayout(opts);

    auto* stat = new QHBoxLayout;
    m_state = new QLabel(this);
    stat->addWidget(m_state);
    m_meter = new Meter(this);
    m_meter->setFixedWidth(120);
    stat->addWidget(m_meter);
    m_stats = mutedLabel(QString(), this);
    stat->addWidget(m_stats, 1);
    v->addLayout(stat);

    m_error = new QLabel(this);
    m_error->setWordWrap(true);
    m_error->hide();
    v->addWidget(m_error);

    auto* split = new QSplitter(Qt::Vertical, this);
    split->setChildrenCollapsible(false);
    m_spec = new SpectrumView(kGmrs, split);
    m_spec->setWaterfall(true);
    m_spec->setToolTip(tr("Every channel is marked; a busy one is lit, with its tone or code. Click a channel to watch it alone"));
    connect(m_spec, &SpectrumView::clicked, this, [this](double hz, double) {
        const int i = gmrsChannelAt(std::round(hz / 12.5e3) * 12.5e3);
        if (i >= 0 && (!gmrsChannels()[i].frs || m_ctx->settings().gmrsFrs))
            setWatch(i);
    });
    split->addWidget(m_spec);
    auto* views = new QTabWidget(split);
    split->addWidget(views);
    split->setStretchFactor(0, 2);
    split->setStretchFactor(1, 3);
    v->addWidget(split, 1);

    m_chans = table({tr("Channel"), tr("Frequency"), tr("Use"), tr("Now"), tr("Tone / code"), tr("Last heard"), tr("Last tone"), tr("Transmissions")}, CNow);
    m_chans->setToolTip(tr("The channels watched. Untick one to ignore it; double-click one to watch it alone. "
                           "Output: a repeater's output, or simplex; Input: where radios talk to a repeater"));
    connect(m_chans, &QTableWidget::itemChanged, this, [this](QTableWidgetItem* it) {
        if (it->column() != CName)
            return;
        AppSettings& st = m_ctx->settings();
        const QString name = it->data(Qt::UserRole).toString();
        const bool ignore = it->checkState() != Qt::Checked;
        if (ignore == st.gmrsIgnored.contains(name))
            return;
        if (ignore)
            st.gmrsIgnored << name;
        else
            st.gmrsIgnored.removeAll(name);
        m_ctx->settingsChanged();
    });
    connect(m_chans, &QTableWidget::cellDoubleClicked, this, [this](int r, int) {
        const int i = gmrsChannelAt(m_chans->item(r, CFreq)->data(Qt::UserRole).toDouble());
        if (i >= 0)
            setWatch(i);
    });
    m_tones = table({tr("Channel"), tr("Frequency"), tr("Tone / code"), tr("Transmissions"), tr("On air"), tr("Last heard"), tr("Data")}, TData);
    m_tones->setSortingEnabled(true);
    m_tones->setToolTip(tr("Each tone or code heard on each channel: who uses which, how much (transmissions without one are under Transmissions)"));
    m_heard = new EventTableModel(this);
    auto* heard = new QTableView;
    heard->setModel(m_heard);
    heard->setSelectionBehavior(QAbstractItemView::SelectRows);
    heard->setEditTriggers(QAbstractItemView::NoEditTriggers);
    heard->setAlternatingRowColors(true);
    heard->setShowGrid(false);
    heard->setWordWrap(false);
    heard->verticalHeader()->hide();
    heard->verticalHeader()->setDefaultSectionSize(heard->fontMetrics().height() + 8);
    heard->horizontalHeader()->setSectionResizeMode(EventTableModel::Summary, QHeaderView::Stretch);
    heard->hideColumn(EventTableModel::Altitude);
    heard->hideColumn(EventTableModel::Speed);
    heard->setColumnWidth(EventTableModel::Time, heard->fontMetrics().averageCharWidth() * 24);
    heard->setColumnWidth(EventTableModel::Station, heard->fontMetrics().averageCharWidth() * 26);
    views->addTab(m_chans, tr("Channels"));
    views->addTab(m_tones, tr("Tones heard"));
    views->addTab(heard, tr("Transmissions"));
    connect(heard, &QTableView::activated, this, [this](const QModelIndex& i) { emit eventActivated(m_heard->eventAt(i.row())); });
    if (qEnvironmentVariableIsSet("SDRINT_GMRS_TAB"))   // screenshots
        views->setCurrentIndex(qEnvironmentVariableIntValue("SDRINT_GMRS_TAB"));

    // the options
    m_frs->setChecked(s.gmrsFrs);
    m_data->setChecked(s.gmrsData);
    m_ctcss->setChecked(s.gmrsCtcss);
    m_dcs->setChecked(s.gmrsDcs);
    m_inv->setChecked(s.gmrsDcsInverted);
    m_sens->setCurrentIndex(s.gmrsSensitivity);
    m_squelch->setValue(s.gmrsSquelchDb);
    m_sound->setChecked(s.gmrsSound);
    fillWatch();
    styleToggles();
    connect(ThemeManager::instance(), &ThemeManager::changed, this, &GmrsPage::styleToggles);
    connect(m_watch, &QComboBox::activated, this, [this](int) { setWatch(m_watch->currentData().toInt()); });
    connect(m_frs, &QPushButton::toggled, this, [this](bool on) {
        AppSettings& st = m_ctx->settings();
        if (!on && st.gmrsWatch >= 0 && gmrsChannels()[st.gmrsWatch].frs)
            st.gmrsWatch = GmrsCollector::All;
        saveOptions();
        fillWatch();
    });
    for (QAbstractButton* b : std::initializer_list<QAbstractButton*>{m_data, m_ctcss, m_dcs, m_inv, m_sound})
        connect(b, &QAbstractButton::toggled, this, &GmrsPage::saveOptions);
    connect(m_sens, &QComboBox::activated, this, &GmrsPage::saveOptions);
    connect(m_squelch, &QDoubleSpinBox::valueChanged, this, &GmrsPage::saveOptions);

    connect(m_main, &QPushButton::clicked, this, [c] {
        if (c->isSelected(kGmrs))
            c->stop(kGmrs);
        else
            c->start(kGmrs);
    });
    connect(c, &MonitorController::changed, this, &GmrsPage::refresh);
    connect(e->bus, &dsp::SpectrumBus::rowReady, this, [this](const dsp::SpectrumRow& row) {
        if (row.source == kGmrs && isVisible())
            m_spec->push(row);
    });
    connect(e, &Engine::eventDecoded, this, &GmrsPage::onEvent);
    connect(ctx, &AppContext::settingsApplied, this, &GmrsPage::showOptions);
    connect(e->db, &DatabaseService::eventsResult, this, [this](int id, const QList<Event>& l) {
        if (id == m_eventsRequest)
            loadHistory(l);
    });
    auto* t = new QTimer(this);
    connect(t, &QTimer::timeout, this, &GmrsPage::refresh);
    t->start(250);

    EventFilter f;
    f.sources = EventFilter::Voice | EventFilter::Aprs | EventFilter::Ism | EventFilter::Mesh | EventFilter::Meshcore | EventFilter::Radio;
    f.windowMs = 24LL * 3600 * 1000;
    f.limit = 3000;
    m_eventsRequest = e->db->requestEvents(f);
    showOptions();
    refresh();
}

void GmrsPage::styleToggles()
{
    const ThemeColors& t = theme();
    const QColor on = t.source(kGmrs);
    const QString sheet = QStringLiteral("QPushButton { padding: 3px 12px; border: 1px solid %1; border-radius: 5px; color: %2; background: transparent; }"
                                         "QPushButton:hover { background: %3; }"
                                         "QPushButton:checked { color: %4; background: %5; border-color: %5; font-weight: 600; }")
                              .arg(t.border.name(), t.muted.name(), t.panel2.name(), t.dark ? QStringLiteral("#0b121c") : QStringLiteral("#ffffff"), on.name());
    for (QPushButton* b : {m_frs, m_data}) {
        setStyleSheetIfChanged(b, sheet);
        const QString what = b == m_frs ? tr("FRS") : tr("Data");
        b->setText(b->isChecked() ? tr("✓ %1 on").arg(what) : tr("%1 off").arg(what));
    }
}

void GmrsPage::fillWatch()
{
    const AppSettings& s = m_ctx->settings();
    const QSignalBlocker b(m_watch);
    m_watch->clear();
    m_watch->addItem(s.gmrsFrs ? tr("All: GMRS 15-22, their inputs and FRS 1-14") : tr("All: GMRS 15-22 and their inputs"), int(GmrsCollector::All));
    m_watch->addItem(s.gmrsFrs ? tr("462 MHz: GMRS 15-22 and FRS 1-7") : tr("Repeater outputs: GMRS 15-22 (462 MHz)"), int(GmrsCollector::Channels));
    m_watch->addItem(s.gmrsFrs ? tr("467 MHz: the inputs and FRS 8-14") : tr("Repeater inputs: GMRS 15-22 (467 MHz)"), int(GmrsCollector::Inputs));
    m_watch->insertSeparator(m_watch->count());
    const QVector<GmrsChannel>& list = gmrsChannels();
    for (int i = 0; i < list.size(); ++i)
        if (!list[i].frs || s.gmrsFrs)
            m_watch->addItem(QStringLiteral("%1  ·  %2 MHz").arg(list[i].name).arg(list[i].hz / 1e6, 0, 'f', 4), i);
    const int at = m_watch->findData(s.gmrsWatch);
    m_watch->setCurrentIndex(at >= 0 ? at : 0);
}

void GmrsPage::setWatch(int watch)
{
    AppSettings& s = m_ctx->settings();
    if (s.gmrsWatch == watch)
        return;
    s.gmrsWatch = watch;
    const int at = m_watch->findData(watch);
    if (at >= 0) {
        const QSignalBlocker b(m_watch);
        m_watch->setCurrentIndex(at);
    }
    m_ctx->settingsChanged();
}

void GmrsPage::saveOptions()
{
    AppSettings& s = m_ctx->settings();
    s.gmrsFrs = m_frs->isChecked();
    s.gmrsData = m_data->isChecked();
    s.gmrsCtcss = m_ctcss->isChecked();
    s.gmrsDcs = m_dcs->isChecked();
    s.gmrsDcsInverted = m_inv->isChecked();
    s.gmrsSensitivity = m_sens->currentIndex();
    s.gmrsSquelchDb = m_squelch->value();
    s.gmrsSound = m_sound->isChecked();
    m_inv->setEnabled(m_dcs->isChecked());
    m_sens->setEnabled(m_ctcss->isChecked());
    styleToggles();
    m_ctx->settingsChanged();
}

void GmrsPage::showOptions()
{
    const AppSettings& s = m_ctx->settings();
    const QSignalBlocker b1(m_frs), b2(m_data), b3(m_ctcss), b4(m_dcs), b5(m_inv), b6(m_sens), b7(m_squelch), b8(m_sound);
    m_frs->setChecked(s.gmrsFrs);
    m_data->setChecked(s.gmrsData);
    m_ctcss->setChecked(s.gmrsCtcss);
    m_dcs->setChecked(s.gmrsDcs);
    m_inv->setChecked(s.gmrsDcsInverted);
    m_inv->setEnabled(s.gmrsDcs);
    m_sens->setCurrentIndex(s.gmrsSensitivity);
    m_sens->setEnabled(s.gmrsCtcss);
    m_squelch->setValue(s.gmrsSquelchDb);
    m_sound->setChecked(s.gmrsSound);
    styleToggles();
    const int at = m_watch->findData(s.gmrsWatch);
    if (at >= 0 && at != m_watch->currentIndex()) {
        const QSignalBlocker b(m_watch);
        m_watch->setCurrentIndex(at);
    }
    m_shownSide = -1;   // the spectrum's view, again
    fillChannels();
}

void GmrsPage::fillChannels()
{
    const AppSettings& s = m_ctx->settings();
    GmrsCollector::Options o = gmrsOptions(s);
    o.ignored.clear();   // listed all the same, unticked
    QString set = QString::number(o.watch) + (o.frs ? u'f' : u'-') + s.gmrsIgnored.join(u',');
    if (set == m_chanSet)
        return;
    m_chanSet = set;
    const QSignalBlocker b(m_chans);
    m_chans->setRowCount(0);
    const QVector<GmrsChannel>& list = gmrsChannels();
    for (int i = 0; i < list.size(); ++i) {
        if (!GmrsCollector::watchedBy(o, i))
            continue;
        const GmrsChannel& ch = list[i];
        const int r = m_chans->rowCount();
        m_chans->insertRow(r);
        for (int c = 0; c < CCount_; ++c)
            m_chans->setItem(r, c, new QTableWidgetItem);
        QTableWidgetItem* n = m_chans->item(r, CName);
        n->setText(ch.name);
        n->setData(Qt::UserRole, ch.name);
        n->setData(Qt::UserRole + 1, i);
        n->setFlags(n->flags() | Qt::ItemIsUserCheckable);
        n->setCheckState(s.gmrsIgnored.contains(ch.name) ? Qt::Unchecked : Qt::Checked);
        m_chans->item(r, CFreq)->setText(QString::number(ch.hz / 1e6, 'f', 4));
        m_chans->item(r, CFreq)->setData(Qt::UserRole, ch.hz);
        m_chans->item(r, CUse)->setText(ch.frs ? (ch.number <= 7 ? tr("FRS / GMRS %1").arg(ch.number) : tr("FRS")) : ch.input ? tr("Input") : tr("Output"));
    }
}

void GmrsPage::refresh()
{
    if (!isVisible())
        return;
    Engine* e = m_ctx->engine();
    MonitorController* c = e->controller;
    const SourceStatus st = c->status(kGmrs);
    const CollectorStats cs = c->collector(kGmrs)->stats();
    const bool selected = c->isSelected(kGmrs), active = c->isActive(kGmrs), paused = e->radio->pausedSources().contains(kGmrs);
    m_dongle->refresh(m_ctx->settings().gmrsDeviceId, active ? st.deviceId : QString());
    const ThemeColors& t = theme();
    using device::OwnerState;
    const QColor dot = st.state == OwnerState::Running ? t.ok
                       : st.state == OwnerState::Error ? t.bad
                       : st.state == OwnerState::Stopped ? (c->isWaiting(kGmrs) ? t.info : t.muted)
                                                         : t.warn;
    const QString text = st.state == OwnerState::Running ? tr("On air")
                         : st.state == OwnerState::Error ? tr("Error")
                         : paused                        ? tr("Paused: the dongle is used for a signal or sweep")
                         : c->isWaiting(kGmrs)           ? tr("Waiting for its turn")
                         : st.state == OwnerState::Stopped ? tr("Stopped")
                                                           : tr("Starting…");
    m_state->setText(QStringLiteral("<span style='color:%1'>●</span> %2").arg(dot.name(), text));
    const bool running = st.state == OwnerState::Running;
    const int side = e->gmrs->onInputs() ? 1 : 0;
    const double mid = GmrsCollector::centerOf(side) + GmrsCollector::kBelowHz;
    m_window->setText(running ? tr("%1 – %2 MHz · %3").arg((mid - 87.5e3) / 1e6, 0, 'f', 3).arg((mid + 87.5e3) / 1e6, 0, 'f', 3)
                                    .arg(side ? tr("repeater inputs") : tr("repeater outputs"))
                              : QString());
    if (side != m_shownSide) {
        m_shownSide = side;
        m_spec->setView(mid, 260e3);
        // the channel watched alone, or the last one heard
        const int w = m_ctx->settings().gmrsWatch;
        m_spec->setTargetHz(w >= 0 ? gmrsChannels()[w].hz : 0);
        m_spec->setBandwidth(12.5e3);
    }
    m_stats->setText(tr("%1 transmissions stored · %2 heard%3")
                         .arg(fmtCount(qint64(cs.validPackets)), fmtCount(qint64(cs.framesDetected)))
                         .arg(cs.lastEventMs ? tr(" · last %1").arg(fmtAgo(cs.lastEventMs, nowUtcMs())) : QString()));
    m_meter->set(active && std::isfinite(cs.levelDbfs) ? (cs.levelDbfs + 60) / 60 : 0, -1, t.source(kGmrs));
    showStartStop(m_main, selected, tr("Watch GMRS"), tr("Stop watching"));
    m_main->setEnabled(selected || c->dongleCount() > 0);
    const bool err = st.state == OwnerState::Error && !st.message.isEmpty();
    m_error->setVisible(err);
    if (err) {
        m_error->setText(st.message);
        setStyleSheetIfChanged(m_error, QStringLiteral("color: %1").arg(t.bad.name()));
    }

    // the channels listed
    const QVector<GmrsLive> live = e->gmrs->live();
    const qint64 now = nowUtcMs();
    const QSignalBlocker blk(m_chans);
    for (int r = 0; r < m_chans->rowCount(); ++r) {
        const int i = m_chans->item(r, CName)->data(Qt::UserRole + 1).toInt();
        if (i < 0 || i >= live.size())
            continue;
        const GmrsLive& L = live[i];
        const bool ignored = m_chans->item(r, CName)->checkState() != Qt::Checked;
        QString nowText;
        QColor col = palette().color(QPalette::Text);
        if (ignored) {
            nowText = tr("ignored");
            col = t.muted;
        } else if (!running) {
        } else if (L.open) {
            nowText = tr("● On air %1 s").arg(double(now - L.sinceMs) / 1000, 0, 'f', 0);
            if (!L.data.isEmpty())
                nowText += QStringLiteral(" · ") + L.data;
            col = t.ok;
        } else {
            nowText = L.listening ? tr("quiet") : tr("other side, in turn");
            col = t.muted;
        }
        m_chans->item(r, CNow)->setText(nowText);
        m_chans->item(r, CNow)->setForeground(col);
        m_chans->item(r, CTone)->setText(L.open && !ignored ? (L.tone.isEmpty() ? tr("…") : L.tone) : QString());
        m_chans->item(r, CTone)->setForeground(col);
        m_chans->item(r, CLast)->setText(L.lastMs ? fmtAgo(L.lastMs, now) : QString());
        m_chans->item(r, CLastTone)->setText(L.lastTone);
        m_chans->item(r, CCount)->setText(L.count ? QString::number(L.count) : QString());
    }

    // the channels on the spectrum: busy ones lit, with their tone so far
    const bool frs = m_ctx->settings().gmrsFrs;
    QList<SpectrumView::Mark> marks;
    for (int i = 0; i < live.size(); ++i) {
        const GmrsChannel& ch = gmrsChannels()[i];
        if (ch.side != side || (ch.frs && !frs))
            continue;
        SpectrumView::Mark m;
        m.hz = ch.hz;
        m.label = ch.name;
        m.minor = ch.frs || !e->gmrs->watches(i);
        m.busy = running && live[i].open;
        QString tone = live[i].tone;
        tone.remove(QStringLiteral("CTCSS "));
        m.detail = tone.isEmpty() ? QStringLiteral("…") : tone.section(QStringLiteral(" ("), 0, 0);
        marks << m;
    }
    m_spec->setMarks(marks);
}

// one more transmission on a channel with a tone
void GmrsPage::addTone(const Event& e)
{
    const QJsonObject& p = e.payload;
    const QString chan = p.value(QStringLiteral("channel")).toString();
    const QString tone = p.value(QStringLiteral("tone")).toString();
    if (tone.isEmpty())
        return;   // only transmissions whose tone or code was told
    const QString key = chan + u'|' + tone;
    int r = -1;
    for (int i = 0; i < m_tones->rowCount(); ++i)
        if (m_tones->item(i, 0)->data(Qt::UserRole).toString() == key)
            r = i;
    if (r < 0) {
        r = m_tones->rowCount();
        m_tones->insertRow(r);
        for (int col = 0; col < TCount_; ++col)
            m_tones->setItem(r, col, new QTableWidgetItem);
        m_tones->item(r, 0)->setData(Qt::UserRole, key);
        m_tones->item(r, TChan)->setText(chan);
        m_tones->item(r, TFreq)->setText(QString::number(e.freqMhz, 'f', 4));
        m_tones->item(r, TTone)->setText(tone);
    }
    QTableWidgetItem* n = m_tones->item(r, TCount);
    n->setData(Qt::DisplayRole, n->data(Qt::DisplayRole).toInt() + 1);
    QTableWidgetItem* secs = m_tones->item(r, TTime);
    const double total = secs->data(Qt::UserRole).toDouble() + p.value(QStringLiteral("duration_s")).toDouble();
    secs->setData(Qt::UserRole, total);
    secs->setText(total >= 60 ? tr("%1 min").arg(total / 60, 0, 'f', 1) : tr("%1 s").arg(total, 0, 'f', 0));
    m_tones->item(r, TLast)->setText(fmtTime(e.tsMs));
    const QJsonArray data = p.value(QStringLiteral("data")).toArray();
    if (!data.isEmpty())
        m_tones->item(r, TData)->setText(data.last().toString());
}

void GmrsPage::onEvent(const Event& e)
{
    if (receiverOf(e) != kGmrs)
        return;
    if (std::fabs(e.freqMhz * 1e6 - (GmrsCollector::centerOf(m_shownSide == 1) + GmrsCollector::kBelowHz)) < 130e3) {
        m_spec->setTargetHz(e.freqMhz * 1e6);
        m_spec->pulse();
    }
    m_heard->prependEvents({e});
    if (e.source != kSourceVoice)
        return;
    const bool sorting = m_tones->isSortingEnabled();
    m_tones->setSortingEnabled(false);
    addTone(e);
    m_tones->setSortingEnabled(sorting);
}

void GmrsPage::loadHistory(const QList<Event>& list)
{
    QList<Event> mine;
    for (const Event& e : list)
        if (receiverOf(e) == kGmrs)
            mine << e;
    m_heard->setEvents(mine);
    const bool sorting = m_tones->isSortingEnabled();
    m_tones->setSortingEnabled(false);
    m_tones->setRowCount(0);
    for (auto it = mine.crbegin(); it != mine.crend(); ++it)
        if (it->source == kSourceVoice)
            addTone(*it);
    m_tones->setSortingEnabled(sorting);
}

} // namespace sdrint::ui
