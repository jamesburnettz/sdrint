// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 SDRInt contributors
//
// The GMRS tab: the eight GMRS repeater channels and their inputs, one of
// them or all (and FRS 1-14 at the press of a button), each transmission's
// CTCSS tone or DCS code, and any data sent; live spectrum and waterfall.
#pragma once

#include "core/event.h"

#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTableWidget;

namespace sdrint::ui {

class AppContext;
class DonglePicker;
class EventTableModel;
class Meter;
class SpectrumView;

class GmrsPage : public QWidget {
    Q_OBJECT
public:
    explicit GmrsPage(AppContext* ctx, QWidget* parent = nullptr);

signals:
    void eventActivated(const sdrint::Event& e);

private:
    void fillWatch();
    void setWatch(int watch);
    void saveOptions();
    void styleToggles();   // FRS and Data: plainly on or off
    void fillChannels();   // the channels in what is watched
    void refresh();
    void showOptions();
    void onEvent(const Event& e);
    void addTone(const Event& e);
    void loadHistory(const QList<Event>& list);

    AppContext* m_ctx;
    QComboBox *m_watch, *m_sens;
    QPushButton *m_main, *m_frs, *m_data;
    QCheckBox *m_ctcss, *m_dcs, *m_inv, *m_sound;
    QDoubleSpinBox* m_squelch;
    QLabel *m_window, *m_state, *m_stats, *m_error;
    DonglePicker* m_dongle;
    Meter* m_meter;
    SpectrumView* m_spec;
    QTableWidget *m_chans, *m_tones;
    QString m_chanSet;     // what fillChannels() listed
    EventTableModel* m_heard;
    int m_eventsRequest = 0;
    int m_shownSide = -1;
};

} // namespace sdrint::ui
