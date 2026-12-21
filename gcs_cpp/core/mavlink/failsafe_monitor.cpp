#include "core/mavlink/failsafe_monitor.hpp"

#include <algorithm>
#include <cmath>

#include <QDateTime>
#include <QStringList>

namespace sar::gcs {

namespace {

bool containsAnyInsensitive(const QString& text, const QStringList& needles) {
    for (const QString& n : needles) {
        if (text.contains(n, Qt::CaseInsensitive)) {
            return true;
        }
    }
    return false;
}

QString translateArduCopterHint(const QString& raw) {
    const QString low = raw.toLower();
    if (low.contains(QStringLiteral("compass"))) {
        return QStringLiteral("Pusula kalibrasyonu veya manyetik parazit kontrolü gerekli.");
    }
    if (low.contains(QStringLiteral("ekf")) || low.contains(QStringLiteral("ahrs"))) {
        return QStringLiteral("EKF/AHRS henüz yakınsamadı — İHA'yı düz zeminde 15-30 sn sabit tutun.");
    }
    if (low.contains(QStringLiteral("gps")) || low.contains(QStringLiteral("hdop"))) {
        return QStringLiteral("Açık gökyüzünde 3D GPS kilidi (≥6 uydu, HDOP < 2.0) bekleniyor.");
    }
    if (low.contains(QStringLiteral("battery")) || low.contains(QStringLiteral("volt"))) {
        return QStringLiteral("Batarya gerilimi düşük — pili kontrol edin veya iniş/RTL uygulayın.");
    }
    if (low.contains(QStringLiteral("rc")) || low.contains(QStringLiteral("radio")) ||
        low.contains(QStringLiteral("throttle"))) {
        return QStringLiteral("Flysky i6 kumanda sinyali / gaz kolu en altta mı kontrol edin.");
    }
    if (low.contains(QStringLiteral("accel")) || low.contains(QStringLiteral("ins")) ||
        low.contains(QStringLiteral("gyro"))) {
        return QStringLiteral("İvmeölçer/jiroskop kalibrasyonu veya aşırı titreşim uyarısı.");
    }
    if (low.contains(QStringLiteral("fence"))) {
        return QStringLiteral("Geofence uçuş sınırı ihlali veya sınır devre dışı.");
    }
    if (low.contains(QStringLiteral("safety"))) {
        return QStringLiteral("Pixhawk üzerindeki fiziksel Safety Switch butonuna 2 sn basılı tutun.");
    }
    return raw;
}

} // namespace

FailsafeMonitor::FailsafeMonitor(QObject* parent) : QObject(parent) {
    qRegisterMetaType<FailsafeSeverity>("sar::gcs::FailsafeSeverity");
    qRegisterMetaType<FailsafeAlert>("sar::gcs::FailsafeAlert");
}

void FailsafeMonitor::setBatteryThresholds(double warn_v, double crit_v, int warn_pct) {
    batt_warn_v_ = warn_v;
    batt_crit_v_ = crit_v;
    batt_warn_pct_ = warn_pct;
}

void FailsafeMonitor::setGpsThresholds(int min_sats, double warn_hdop, double crit_hdop) {
    min_sats_ = min_sats;
    hdop_warn_ = warn_hdop;
    hdop_crit_ = crit_hdop;
}

void FailsafeMonitor::evaluateState(const VehicleState& state, LinkState link_state, qint64 now_ms) {
    last_state_ = state;
    last_link_state_ = link_state;
    has_state_ = true;
    rebuildAlerts(now_ms > 0 ? now_ms : QDateTime::currentMSecsSinceEpoch());
}

void FailsafeMonitor::ingestStatusText(const StatusLogEntry& entry, qint64 now_ms) {
    const QString text = entry.text.trimmed();
    if (text.isEmpty()) {
        return;
    }

    const bool is_prearm = text.startsWith(QStringLiteral("PreArm:"), Qt::CaseInsensitive);
    const bool is_failsafe = containsAnyInsensitive(
        text,
        {QStringLiteral("failsafe"), QStringLiteral("crash"), QStringLiteral("bad "),
         QStringLiteral("ekf"), QStringLiteral("compass"), QStringLiteral("gps glitch"),
         QStringLiteral("low battery"), QStringLiteral("radio"), QStringLiteral("fence")});

    if (!is_prearm && !is_failsafe && entry.severity > 4) {
        return; // Ignore routine info/notice messages
    }

    FailsafeAlert alert;
    alert.timestamp_ms = now_ms > 0 ? now_ms : QDateTime::currentMSecsSinceEpoch();
    if (is_prearm) {
        alert.code = QStringLiteral("PREARM");
        alert.severity = FailsafeSeverity::Critical;
        alert.title = text;
        alert.detail = translateArduCopterHint(text);
    } else if (entry.severity <= 3 || text.contains(QStringLiteral("failsafe"), Qt::CaseInsensitive)) {
        alert.code = QStringLiteral("FC_CRIT");
        alert.severity = FailsafeSeverity::Critical;
        alert.title = text;
        alert.detail = translateArduCopterHint(text);
    } else {
        alert.code = QStringLiteral("FC_WARN");
        alert.severity = FailsafeSeverity::Warning;
        alert.title = text;
        alert.detail = translateArduCopterHint(text);
    }

    // Deduplicate identical titles and keep at most 6 recent latched FC messages
    for (int i = latched_statustext_alerts_.size() - 1; i >= 0; --i) {
        if (latched_statustext_alerts_[i].title == alert.title) {
            latched_statustext_alerts_.removeAt(i);
        }
    }
    latched_statustext_alerts_.prepend(alert);
    while (latched_statustext_alerts_.size() > 6) {
        latched_statustext_alerts_.removeLast();
    }

    rebuildAlerts(alert.timestamp_ms);
}

void FailsafeMonitor::clearLatchedMessages() {
    latched_statustext_alerts_.clear();
    rebuildAlerts(QDateTime::currentMSecsSinceEpoch());
}

QList<FailsafeAlert> FailsafeMonitor::activeAlerts() const {
    return active_alerts_;
}

FailsafeSeverity FailsafeMonitor::highestSeverity() const noexcept {
    return highest_severity_;
}

bool FailsafeMonitor::isReadyToArm() const noexcept {
    return last_link_state_ == LinkState::Connected &&
           highest_severity_ != FailsafeSeverity::Critical;
}

void FailsafeMonitor::rebuildAlerts(qint64 now_ms) {
    QList<FailsafeAlert> alerts;

    if (last_link_state_ == LinkState::LinkLost) {
        alerts.append(FailsafeAlert{
            QStringLiteral("LINK_LOST"),
            FailsafeSeverity::Critical,
            QStringLiteral("TELEMETRİ BAĞLANTISI KOPTU"),
            QStringLiteral("Otomatik yeniden bağlanma aktif — 2.4 GHz RF çakışması / Wi-Fi menzilini kontrol edin."),
            now_ms,
        });
    } else if (last_link_state_ == LinkState::Connected && has_state_) {
        // 1. Battery Failsafe
        if (std::isfinite(last_state_.battery_v) && last_state_.battery_v > 1.0) {
            if (last_state_.battery_v <= batt_crit_v_) {
                alerts.append(FailsafeAlert{
                    QStringLiteral("BATT_CRIT"),
                    FailsafeSeverity::Critical,
                    QStringLiteral("BATARYA KRİTİK (%1 V)").arg(last_state_.battery_v, 0, 'f', 2),
                    QStringLiteral("Derhal RTL veya LAND uygulayın."),
                    now_ms,
                });
            } else if (last_state_.battery_v <= batt_warn_v_) {
                alerts.append(FailsafeAlert{
                    QStringLiteral("BATT_WARN"),
                    FailsafeSeverity::Warning,
                    QStringLiteral("BATARYA DÜŞÜK (%1 V)").arg(last_state_.battery_v, 0, 'f', 2),
                    QStringLiteral("Dönüşe hazırlanın."),
                    now_ms,
                });
            }
        }
        if (last_state_.failsafe_active) {
            alerts.append(FailsafeAlert{
                QStringLiteral("FC_FAILSAFE"),
                FailsafeSeverity::Critical,
                QStringLiteral("ARDUCOPTER FAILSAFE AKTİF"),
                QStringLiteral("Otopilot failsafe modunda — MAVLink Konsol ve modu (RTL/LAND) kontrol edin."),
                now_ms,
            });
        }
        if (last_state_.battery_pct >= 0 && last_state_.battery_pct <= batt_warn_pct_) {
            alerts.append(FailsafeAlert{
                QStringLiteral("BATT_PCT"),
                last_state_.battery_pct <= 15 ? FailsafeSeverity::Critical
                                              : FailsafeSeverity::Warning,
                QStringLiteral("BATARYA %%%1 KALDI").arg(last_state_.battery_pct),
                QStringLiteral("Uçuş süresini sınırlayın."),
                now_ms,
            });
        }

        // 2. GPS Fix & HDOP Failsafe
        if (static_cast<int>(last_state_.gps_fix) < static_cast<int>(GpsFixType::Fix3D)) {
            alerts.append(FailsafeAlert{
                QStringLiteral("GPS_NO_FIX"),
                FailsafeSeverity::Critical,
                QStringLiteral("GPS 3D FIX YOK (Uydu: %1)").arg(last_state_.satellites_visible),
                QStringLiteral("LOITER / AUTO / RTL modları için 3D GPS kilidi gerekir."),
                now_ms,
            });
        } else if (last_state_.satellites_visible < min_sats_) {
            alerts.append(FailsafeAlert{
                QStringLiteral("GPS_LOW_SATS"),
                FailsafeSeverity::Warning,
                QStringLiteral("DÜŞÜK UYDU SAYISI (%1)").arg(last_state_.satellites_visible),
                QStringLiteral("En az %1 uydu önerilir.").arg(min_sats_),
                now_ms,
            });
        }

        if (std::isfinite(last_state_.gps_hdop) && last_state_.gps_hdop > 0.0 &&
            last_state_.gps_hdop < 50.0) {
            if (last_state_.gps_hdop >= hdop_crit_) {
                alerts.append(FailsafeAlert{
                    QStringLiteral("GPS_HDOP_CRIT"),
                    FailsafeSeverity::Critical,
                    QStringLiteral("GPS HDOP ÇOK YÜKSEK (%1)").arg(last_state_.gps_hdop, 0, 'f', 2),
                    QStringLiteral("Konum sapması yüksek — açık alanda bekleyin."),
                    now_ms,
                });
            } else if (last_state_.gps_hdop >= hdop_warn_) {
                alerts.append(FailsafeAlert{
                    QStringLiteral("GPS_HDOP_WARN"),
                    FailsafeSeverity::Warning,
                    QStringLiteral("GPS HDOP YÜKSEK (%1)").arg(last_state_.gps_hdop, 0, 'f', 2),
                    QStringLiteral("GPS hassasiyeti zayıf."),
                    now_ms,
                });
            }
        }

        // 3. Telemetry Packet Loss Warning
        if (std::isfinite(last_state_.packet_loss_pct) && last_state_.packet_loss_pct >= 15.0) {
            alerts.append(FailsafeAlert{
                QStringLiteral("PKT_LOSS"),
                last_state_.packet_loss_pct >= 35.0 ? FailsafeSeverity::Critical
                                                    : FailsafeSeverity::Warning,
                QStringLiteral("YÜKSEK PAKET KAYBI (%%%1)")
                    .arg(last_state_.packet_loss_pct, 0, 'f', 0),
                QStringLiteral("RF parazit (Flysky 2.4 GHz <-> Wi-Fi) veya menzil sınırı."),
                now_ms,
            });
        }
    }

    // Expire latched STATUSTEXT alerts older than 60 s
    for (int i = latched_statustext_alerts_.size() - 1; i >= 0; --i) {
        if ((now_ms - latched_statustext_alerts_[i].timestamp_ms) > 60000) {
            latched_statustext_alerts_.removeAt(i);
        }
    }
    alerts.append(latched_statustext_alerts_);

    FailsafeSeverity highest = FailsafeSeverity::Ok;
    for (const auto& a : alerts) {
        if (static_cast<int>(a.severity) > static_cast<int>(highest)) {
            highest = a.severity;
        }
    }

    active_alerts_ = alerts;
    highest_severity_ = highest;
    emit alertsChanged(active_alerts_, highest_severity_);
}

} // namespace sar::gcs
