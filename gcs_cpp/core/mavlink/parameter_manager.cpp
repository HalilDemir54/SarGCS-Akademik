#include "core/mavlink/parameter_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <utility>

#include <QByteArray>
#include <QFile>
#include <QIODevice>
#include <QLocale>
#include <QRegularExpression>
#include <QStringConverter>
#include <QTextStream>

namespace sar::gcs {

namespace {

constexpr int kMaxRetries = 3;
constexpr int kMaxMissingRequestBatch = 64;
constexpr float kDiffEpsilon = 1e-5f;

[[nodiscard]] bool isValidParamName(const QString& name) {
    if (name.isEmpty() || name.size() > 16) {
        return false;
    }
    for (const QChar ch : name) {
        const ushort code = ch.unicode();
        if (code < 0x21U || code > 0x7EU) {
            return false;
        }
    }
    return true;
}

} // namespace

ParameterManager::ParameterManager(MavlinkSession* session, QObject* parent)
    : QObject(parent)
    , session_(session) {
    qRegisterMetaType<sar::gcs::ParamEntry>("ParamEntry");
    qRegisterMetaType<sar::gcs::ParamEntry>("sar::gcs::ParamEntry");
    qRegisterMetaType<sar::gcs::ParamDiff>("ParamDiff");
    qRegisterMetaType<sar::gcs::ParamDiff>("sar::gcs::ParamDiff");

    sync_timer_.setSingleShot(true);
    sync_timer_.setTimerType(Qt::PreciseTimer);
    write_timer_.setSingleShot(true);
    write_timer_.setTimerType(Qt::PreciseTimer);

    connect(&sync_timer_, &QTimer::timeout, this, &ParameterManager::onSyncTimeout);
    connect(&write_timer_, &QTimer::timeout, this, &ParameterManager::onWriteTimeout);

    if (!session_.isNull()) {
        connect(session_,
                &MavlinkSession::paramValueReceived,
                this,
                &ParameterManager::onParamValueReceived);
    }
}

void ParameterManager::setRetryIntervalMs(int ms) {
    retry_interval_ms_ = std::max(ms, 10);
}

int ParameterManager::retryIntervalMs() const noexcept {
    return retry_interval_ms_;
}

void ParameterManager::requestAllParameters() {
    sync_timer_.stop();
    syncing_ = false;
    total_count_ = 0U;
    received_indices_.clear();
    sync_retry_rounds_ = 0;

    if (session_.isNull() || session_->targetSystemId() == 0U) {
        emit parameterSyncTimedOut({}, QStringLiteral("No active MAVLink target system"));
        return;
    }

    if (!sendParamRequestList()) {
        emit parameterSyncTimedOut({}, QStringLiteral("Failed to send PARAM_REQUEST_LIST"));
        return;
    }

    params_.clear();
    syncing_ = true;
    sync_timer_.start(retry_interval_ms_);
}

void ParameterManager::setParameter(const QString& name, float value, quint8 type) {
    const QByteArray utf8 = name.toUtf8();
    if (name.trimmed().isEmpty() || utf8.isEmpty() || utf8.size() > 16) {
        emit parameterWriteFailed(name, QStringLiteral("Parameter name must be 1..16 bytes"));
        return;
    }
    if (!std::isfinite(value)) {
        emit parameterWriteFailed(name, QStringLiteral("Parameter value must be finite"));
        return;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        emit parameterWriteFailed(name, QStringLiteral("No active MAVLink target system"));
        return;
    }

    PendingWrite req;
    req.name = name;
    req.value = value;
    req.type = type;
    req.retries_sent = 0;
    write_queue_.push_back(std::move(req));

    if (!write_in_flight_) {
        dispatchNextWrite();
    }
}

QList<ParamEntry> ParameterManager::parameters() const {
    QList<ParamEntry> out;
    out.reserve(params_.size());
    for (auto it = params_.cbegin(); it != params_.cend(); ++it) {
        out.push_back(it.value());
    }
    std::sort(out.begin(), out.end(), [](const ParamEntry& a, const ParamEntry& b) {
        if (a.index != b.index) {
            return a.index < b.index;
        }
        return a.name < b.name;
    });
    return out;
}

std::optional<ParamEntry> ParameterManager::findParameter(const QString& name) const {
    const auto it = params_.constFind(name);
    if (it == params_.cend()) {
        return std::nullopt;
    }
    return it.value();
}

bool ParameterManager::isSyncing() const noexcept {
    return syncing_;
}

QList<ParamEntry> ParameterManager::parseParamFile(const QString& path, QString* error_out) {
    if (error_out != nullptr) {
        error_out->clear();
    }

    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (error_out != nullptr) {
            *error_out = QStringLiteral("Cannot open parameter file '%1': %2")
                             .arg(path, file.errorString());
        }
        return {};
    }

    QTextStream in(&file);
    in.setEncoding(QStringConverter::Utf8);

    static const QRegularExpression kWhitespaceRe(QStringLiteral("\\s+"));
    QList<ParamEntry> entries;
    QHash<QString, qsizetype> index_by_name;
    int line_num = 0;

    while (!in.atEnd()) {
        ++line_num;
        const QString trimmed = in.readLine().trimmed();
        if (trimmed.isEmpty() ||
            trimmed.startsWith(QLatin1Char('#')) ||
            trimmed.startsWith(QLatin1Char(';'))) {
            continue;
        }

        QStringList parts;
        if (trimmed.contains(QLatin1Char(','))) {
            parts = trimmed.split(QLatin1Char(','));
        } else {
            parts = trimmed.split(kWhitespaceRe, Qt::SkipEmptyParts);
        }

        if (parts.size() != 2) {
            if (error_out != nullptr) {
                *error_out = QStringLiteral("Line %1: expected 'NAME,VALUE'").arg(line_num);
            }
            return {};
        }

        const QString param_name = parts[0].trimmed();
        const QString val_str = parts[1].trimmed();
        if (!isValidParamName(param_name)) {
            if (error_out != nullptr) {
                *error_out = QStringLiteral("Line %1: invalid parameter name '%2'")
                                 .arg(line_num)
                                 .arg(param_name);
            }
            return {};
        }

        bool ok = false;
        const float value = QLocale::c().toFloat(val_str, &ok);
        if (!ok || !std::isfinite(value)) {
            if (error_out != nullptr) {
                *error_out = QStringLiteral("Line %1: invalid float value '%2'")
                                 .arg(line_num)
                                 .arg(val_str);
            }
            return {};
        }

        ParamEntry entry;
        entry.name = param_name;
        entry.value = value;

        const auto existing_it = index_by_name.constFind(param_name);
        if (existing_it != index_by_name.cend()) {
            entries[existing_it.value()].value = value;
        } else {
            index_by_name.insert(param_name, entries.size());
            entries.push_back(std::move(entry));
        }
    }

    return entries;
}

bool ParameterManager::exportParamFile(const QString& path, QString* error_out) const {
    if (error_out != nullptr) {
        error_out->clear();
    }

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (error_out != nullptr) {
            *error_out = QStringLiteral("Cannot write parameter file '%1': %2")
                             .arg(path, file.errorString());
        }
        return false;
    }

    QList<ParamEntry> sorted = parameters();
    std::sort(sorted.begin(), sorted.end(), [](const ParamEntry& a, const ParamEntry& b) {
        return a.name < b.name;
    });

    QTextStream out(&file);
    out.setEncoding(QStringConverter::Utf8);
    out << QStringLiteral("# SAR-GCS ArduCopter Parameters\n");
    for (const ParamEntry& entry : sorted) {
        out << entry.name << QLatin1Char(',')
            << QString::number(static_cast<double>(entry.value), 'g', 9)
            << QLatin1Char('\n');
    }
    out.flush();
    if (file.error() != QFile::NoError) {
        if (error_out != nullptr) {
            *error_out = QStringLiteral("Write error on '%1': %2")
                             .arg(path, file.errorString());
        }
        return false;
    }
    return true;
}

QList<ParamDiff> ParameterManager::diffAgainstFile(const QString& path, QString* error_out) const {
    QString parse_err;
    const QList<ParamEntry> file_entries = parseParamFile(path, &parse_err);
    if (!parse_err.isEmpty()) {
        if (error_out != nullptr) {
            *error_out = parse_err;
        }
        return {};
    }
    if (error_out != nullptr) {
        error_out->clear();
    }

    QList<ParamDiff> diffs;
    for (const ParamEntry& file_entry : file_entries) {
        const auto current = findParameter(file_entry.name);
        if (!current.has_value()) {
            ParamDiff diff;
            diff.name = file_entry.name;
            diff.current_value = 0.0f;
            diff.file_value = file_entry.value;
            diff.exists_on_vehicle = false;
            diffs.push_back(std::move(diff));
        } else if (std::fabs(current->value - file_entry.value) > kDiffEpsilon) {
            ParamDiff diff;
            diff.name = file_entry.name;
            diff.current_value = current->value;
            diff.file_value = file_entry.value;
            diff.exists_on_vehicle = true;
            diffs.push_back(std::move(diff));
        }
    }

    std::sort(diffs.begin(), diffs.end(), [](const ParamDiff& a, const ParamDiff& b) {
        return a.name < b.name;
    });
    return diffs;
}

bool ParameterManager::importParamFile(const QString& path, QString* error_out) {
    QString diff_err;
    const QList<ParamDiff> diffs = diffAgainstFile(path, &diff_err);
    if (!diff_err.isEmpty()) {
        if (error_out != nullptr) {
            *error_out = diff_err;
        }
        return false;
    }
    if (error_out != nullptr) {
        error_out->clear();
    }

    if (diffs.isEmpty()) {
        return true;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        if (error_out != nullptr) {
            *error_out = QStringLiteral("No active MAVLink target system");
        }
        return false;
    }

    for (const ParamDiff& diff : diffs) {
        const auto cached = findParameter(diff.name);
        const quint8 type = (cached.has_value() && cached->type != 0U)
            ? cached->type
            : static_cast<quint8>(MAV_PARAM_TYPE_REAL32);
        setParameter(diff.name, diff.file_value, type);
    }
    return true;
}

void ParameterManager::onParamValueReceived(const QString& name,
                                            float value,
                                            quint8 type,
                                            quint16 count,
                                            quint16 index) {
    const QByteArray utf8 = name.toUtf8();
    if (name.trimmed().isEmpty() || utf8.isEmpty() || utf8.size() > 16) {
        return;
    }

    const ParamEntry entry{name, value, type, index};
    params_.insert(name, entry);

    if (write_in_flight_ && !write_queue_.empty() && write_queue_.front().name == name) {
        write_timer_.stop();
        write_queue_.pop_front();
        write_in_flight_ = false;
        emit parameterUpdated(entry);
        if (!write_in_flight_) {
            dispatchNextWrite();
        }
    }

    if (syncing_ && count > 0U) {
        if (total_count_ == 0U) {
            total_count_ = count;
        }
        if (index < total_count_) {
            const bool is_new_index = !received_indices_.contains(index);
            if (is_new_index) {
                received_indices_.insert(index);
                sync_retry_rounds_ = 0;
                emit progressChanged(static_cast<int>(received_indices_.size()),
                                     static_cast<int>(total_count_));

                if (received_indices_.size() >= static_cast<qsizetype>(total_count_)) {
                    sync_timer_.stop();
                    syncing_ = false;
                    emit parametersSynced(parameters());
                    return;
                }
                sync_timer_.start(retry_interval_ms_);
            }
        }
    }
}

void ParameterManager::onSyncTimeout() {
    if (!syncing_) {
        return;
    }

    if (session_.isNull() || session_->targetSystemId() == 0U) {
        syncing_ = false;
        emit parameterSyncTimedOut(
            missingIndices(),
            QStringLiteral("MAVLink target unavailable during parameter sync"));
        return;
    }

    if (total_count_ == 0U) {
        if (sync_retry_rounds_ < kMaxRetries) {
            ++sync_retry_rounds_;
            if (!sendParamRequestList()) {
                syncing_ = false;
                emit parameterSyncTimedOut(
                    {}, QStringLiteral("Failed to resend PARAM_REQUEST_LIST"));
                return;
            }
            sync_timer_.start(retry_interval_ms_);
        } else {
            syncing_ = false;
            emit parameterSyncTimedOut(
                {}, QStringLiteral("Timed out waiting for parameter list"));
        }
        return;
    }

    const QList<quint16> missing = missingIndices();
    if (missing.isEmpty()) {
        syncing_ = false;
        emit parametersSynced(parameters());
        return;
    }

    if (sync_retry_rounds_ < kMaxRetries) {
        ++sync_retry_rounds_;
        const int batch_count = std::min<int>(static_cast<int>(missing.size()), kMaxMissingRequestBatch);
        for (int i = 0; i < batch_count; ++i) {
            if (!sendParamRequestRead(missing[i])) {
                syncing_ = false;
                emit parameterSyncTimedOut(
                    missing, QStringLiteral("Failed to send PARAM_REQUEST_READ"));
                return;
            }
        }
        sync_timer_.start(retry_interval_ms_);
    } else {
        syncing_ = false;
        emit parameterSyncTimedOut(
            missing, QStringLiteral("Timed out recovering missing parameters"));
    }
}

void ParameterManager::onWriteTimeout() {
    if (!write_in_flight_ || write_queue_.empty()) {
        write_in_flight_ = false;
        return;
    }

    PendingWrite& front = write_queue_.front();
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        const QString failed_name = front.name;
        write_queue_.pop_front();
        write_in_flight_ = false;
        emit parameterWriteFailed(failed_name, QStringLiteral("MAVLink target unavailable"));
        if (!write_in_flight_) {
            dispatchNextWrite();
        }
        return;
    }

    if (front.retries_sent < kMaxRetries) {
        ++front.retries_sent;
        if (!sendParamSet(front)) {
            const QString failed_name = front.name;
            write_queue_.pop_front();
            write_in_flight_ = false;
            emit parameterWriteFailed(failed_name, QStringLiteral("Failed to resend PARAM_SET"));
            if (!write_in_flight_) {
                dispatchNextWrite();
            }
            return;
        }
        write_timer_.start(retry_interval_ms_);
    } else {
        const QString failed_name = front.name;
        write_queue_.pop_front();
        write_in_flight_ = false;
        emit parameterWriteFailed(
            failed_name, QStringLiteral("Timed out waiting for PARAM_VALUE confirmation"));
        if (!write_in_flight_) {
            dispatchNextWrite();
        }
    }
}

bool ParameterManager::sendParamRequestList() {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_param_request_list_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId());
    return session_->sendMessage(msg);
}

bool ParameterManager::sendParamRequestRead(quint16 index) {
    if (session_.isNull() || index > 32767U) {
        return false;
    }
    char param_id[16]{};
    mavlink_message_t msg{};
    mavlink_msg_param_request_read_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        param_id,
        static_cast<std::int16_t>(index));
    return session_->sendMessage(msg);
}

bool ParameterManager::sendParamSet(const PendingWrite& write) {
    if (session_.isNull()) {
        return false;
    }
    const QByteArray utf8 = write.name.toUtf8();
    if (utf8.isEmpty() || utf8.size() > 16) {
        return false;
    }

    char param_id[16]{};
    std::memset(param_id, 0, sizeof(param_id));
    std::memcpy(param_id, utf8.constData(), static_cast<std::size_t>(utf8.size()));

    mavlink_message_t msg{};
    mavlink_msg_param_set_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        param_id,
        write.value,
        write.type);
    return session_->sendMessage(msg);
}

QList<quint16> ParameterManager::missingIndices() const {
    QList<quint16> missing;
    if (total_count_ == 0U) {
        return missing;
    }
    for (quint16 idx = 0U; idx < total_count_; ++idx) {
        if (!received_indices_.contains(idx)) {
            missing.push_back(idx);
        }
    }
    return missing;
}

void ParameterManager::dispatchNextWrite() {
    while (!write_queue_.empty() && !write_in_flight_) {
        const PendingWrite& front = write_queue_.front();
        if (session_.isNull() || session_->targetSystemId() == 0U || !sendParamSet(front)) {
            const QString failed_name = front.name;
            write_queue_.pop_front();
            emit parameterWriteFailed(failed_name, QStringLiteral("Failed to send PARAM_SET"));
            continue;
        }
        write_in_flight_ = true;
        write_timer_.start(retry_interval_ms_);
    }
}

} // namespace sar::gcs
