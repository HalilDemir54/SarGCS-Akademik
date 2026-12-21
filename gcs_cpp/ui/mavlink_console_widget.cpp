#include "ui/mavlink_console_widget.hpp"

#include <algorithm>
#include <utility>

#include <QAbstractItemView>
#include <QColor>
#include <QDateTime>
#include <QFont>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextCharFormat>
#include <QTextCursor>
#include <QVBoxLayout>

#include "ui/theme.hpp"

namespace sar::gcs {

namespace {

constexpr int kMaxLogBlocks = 1000;

std::pair<QString, QColor> severityStyle(std::uint8_t severity) {
    if (severity <= 3U) {
        return {QStringLiteral("[CRIT]"), QColor(QString::fromLatin1(kBadgeRed))};
    }
    if (severity == 4U) {
        return {QStringLiteral("[WARN]"), QColor(QString::fromLatin1(kBadgeAmber))};
    }
    return {QStringLiteral("[INFO]"), QColor(QString::fromLatin1(kTextPrimary))};
}

QString messageNameForId(quint32 msgid) {
    switch (msgid) {
        case 0U:   return QStringLiteral("HEARTBEAT");
        case 1U:   return QStringLiteral("SYS_STATUS");
        case 20U:  return QStringLiteral("PARAM_REQUEST_READ");
        case 21U:  return QStringLiteral("PARAM_REQUEST_LIST");
        case 22U:  return QStringLiteral("PARAM_VALUE");
        case 23U:  return QStringLiteral("PARAM_SET");
        case 24U:  return QStringLiteral("GPS_RAW_INT");
        case 30U:  return QStringLiteral("ATTITUDE");
        case 33U:  return QStringLiteral("GLOBAL_POSITION_INT");
        case 40U:  return QStringLiteral("MISSION_REQUEST");
        case 43U:  return QStringLiteral("MISSION_REQUEST_LIST");
        case 44U:  return QStringLiteral("MISSION_COUNT");
        case 45U:  return QStringLiteral("MISSION_CLEAR_ALL");
        case 47U:  return QStringLiteral("MISSION_ACK");
        case 51U:  return QStringLiteral("MISSION_REQUEST_INT");
        case 65U:  return QStringLiteral("RC_CHANNELS");
        case 66U:  return QStringLiteral("REQUEST_DATA_STREAM");
        case 73U:  return QStringLiteral("MISSION_ITEM_INT");
        case 74U:  return QStringLiteral("VFR_HUD");
        case 76U:  return QStringLiteral("COMMAND_LONG");
        case 77U:  return QStringLiteral("COMMAND_ACK");
        case 86U:  return QStringLiteral("SET_POS_TARGET");
        case 253U: return QStringLiteral("STATUSTEXT");
        default:   return QStringLiteral("MSG_%1").arg(msgid);
    }
}

} // namespace

MavlinkConsoleWidget::MavlinkConsoleWidget(QWidget* parent)
    : QWidget(parent) {
    auto* root = new QHBoxLayout(this);
    root->setContentsMargins(6, 6, 6, 6);
    root->setSpacing(8);

    // Left: STATUSTEXT log + Clear button
    auto* left_col = new QVBoxLayout();
    left_col->setSpacing(4);

    auto* header_row = new QHBoxLayout();
    auto* title_lbl = new QLabel(QStringLiteral("MAVLink Durum Günlüğü (STATUSTEXT)"), this);
    title_lbl->setProperty("muted", true);
    clear_button_ = new QPushButton(QStringLiteral("Temizle"), this);
    clear_button_->setObjectName(QStringLiteral("clearConsoleButton"));
    header_row->addWidget(title_lbl, 1);
    header_row->addWidget(clear_button_);
    left_col->addLayout(header_row);

    log_edit_ = new QPlainTextEdit(this);
    log_edit_->setObjectName(QStringLiteral("statusLogEdit"));
    log_edit_->setReadOnly(true);
    log_edit_->setMaximumBlockCount(kMaxLogBlocks);
    QFont mono(QStringLiteral("Cascadia Mono"));
    mono.setStyleHint(QFont::Monospace);
    mono.setPointSize(9);
    log_edit_->setFont(mono);
    left_col->addWidget(log_edit_, 1);
    root->addLayout(left_col, 2);

    // Right: Message Hz inspector
    auto* right_col = new QVBoxLayout();
    right_col->setSpacing(4);

    auto* rates_lbl = new QLabel(QStringLiteral("Mesaj Akış Hızları (Hz)"), this);
    rates_lbl->setProperty("muted", true);
    right_col->addWidget(rates_lbl);

    rates_table_ = new QTableWidget(0, 3, this);
    rates_table_->setObjectName(QStringLiteral("ratesTable"));
    rates_table_->setHorizontalHeaderLabels({
        QStringLiteral("ID"),
        QStringLiteral("Mesaj"),
        QStringLiteral("Hız (Hz)"),
    });
    rates_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    rates_table_->setSelectionMode(QAbstractItemView::NoSelection);
    rates_table_->verticalHeader()->setVisible(false);
    rates_table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    rates_table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    rates_table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    rates_table_->setMinimumWidth(250);
    rates_table_->setMaximumWidth(340);
    right_col->addWidget(rates_table_, 1);
    root->addLayout(right_col, 1);

    connect(clear_button_, &QPushButton::clicked, this, &MavlinkConsoleWidget::resetLogWithWaitingLine);
    resetLogWithWaitingLine();
}

void MavlinkConsoleWidget::appendStatusText(const StatusLogEntry& entry) {
    const qint64 ts_ms = (entry.ts_ms > 0) ? entry.ts_ms : QDateTime::currentMSecsSinceEpoch();
    const QString time_str = QDateTime::fromMSecsSinceEpoch(ts_ms).toString(QStringLiteral("HH:mm:ss"));
    const auto [prefix, color] = severityStyle(entry.severity);
    const QString line = QStringLiteral("[%1] %2 %3").arg(time_str, prefix, entry.text.trimmed());

    QTextCursor cursor(log_edit_->document());
    cursor.movePosition(QTextCursor::End);
    if (!log_edit_->document()->isEmpty() && log_edit_->document()->characterCount() > 1) {
        cursor.insertBlock();
    }

    QTextCharFormat fmt;
    fmt.setForeground(color);
    if (entry.severity <= 4U) {
        fmt.setFontWeight(QFont::Bold);
    }
    cursor.setCharFormat(fmt);
    cursor.insertText(line);

    log_edit_->setTextCursor(cursor);
    log_edit_->ensureCursorVisible();
}

void MavlinkConsoleWidget::updateMessageRates(const QHash<quint32, double>& rates_hz) {
    if (rates_hz == last_rates_hz_) {
        return;
    }
    last_rates_hz_ = rates_hz;

    QList<quint32> ids = rates_hz.keys();
    std::sort(ids.begin(), ids.end());

    rates_table_->setRowCount(ids.size());
    for (int row = 0; row < ids.size(); ++row) {
        const quint32 msgid = ids[row];
        const double hz = rates_hz.value(msgid, 0.0);

        auto* id_item = new QTableWidgetItem(QString::number(msgid));
        id_item->setTextAlignment(Qt::AlignCenter);

        auto* name_item = new QTableWidgetItem(messageNameForId(msgid));

        auto* hz_item = new QTableWidgetItem(QString::number(hz, 'f', 1));
        hz_item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);

        rates_table_->setItem(row, 0, id_item);
        rates_table_->setItem(row, 1, name_item);
        rates_table_->setItem(row, 2, hz_item);
    }
}

void MavlinkConsoleWidget::resetLogWithWaitingLine() {
    log_edit_->clear();
    QTextCursor cursor(log_edit_->document());
    QTextCharFormat fmt;
    fmt.setForeground(QColor(QString::fromLatin1(kTextMuted)));
    cursor.setCharFormat(fmt);
    cursor.insertText(QStringLiteral("MAVLink STATUSTEXT akışı bekleniyor..."));
}

} // namespace sar::gcs
