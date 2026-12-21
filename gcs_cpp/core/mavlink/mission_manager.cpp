#include "core/mavlink/mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>

namespace sar::gcs {

namespace {

constexpr int kMaxStepRetries = 3;

[[nodiscard]] bool isValidMissionTarget(std::uint8_t target_sys) noexcept {
    return target_sys == MavlinkSession::kGcsSystemId || target_sys == 0U;
}

[[nodiscard]] bool isValidCoordinateItem(const MissionItem& item) noexcept {
    if (!std::isfinite(item.lat) || !std::isfinite(item.lon) || !std::isfinite(item.alt_m)) {
        return false;
    }
    if (item.lat < -90.0 || item.lat > 90.0 || item.lon < -180.0 || item.lon > 180.0) {
        return false;
    }
    return true;
}

void setOrKeepParam(ParameterManager& param_mgr, const QString& name, float value) {
    const auto existing = param_mgr.findParameter(name);
    const quint8 type = (existing.has_value() && existing->type != 0U)
        ? existing->type
        : static_cast<quint8>(MAV_PARAM_TYPE_REAL32);
    param_mgr.setParameter(name, value, type);
}

} // namespace

MissionManager::MissionManager(MavlinkSession* session, QObject* parent)
    : QObject(parent)
    , session_(session) {
    qRegisterMetaType<sar::gcs::MissionItem>("MissionItem");
    qRegisterMetaType<sar::gcs::MissionItem>("sar::gcs::MissionItem");
    qRegisterMetaType<sar::gcs::GeofenceConfig>("GeofenceConfig");
    qRegisterMetaType<sar::gcs::GeofenceConfig>("sar::gcs::GeofenceConfig");

    step_timer_.setSingleShot(true);
    step_timer_.setTimerType(Qt::PreciseTimer);
    connect(&step_timer_, &QTimer::timeout, this, &MissionManager::onStepTimeout);

    if (!session_.isNull()) {
        connect(session_,
                &MavlinkSession::missionRawMessageReceived,
                this,
                &MissionManager::onMissionRawMessageReceived);
    }
}

void MissionManager::setStepTimeoutMs(int ms) {
    step_timeout_ms_ = std::max(ms, 10);
}

int MissionManager::stepTimeoutMs() const noexcept {
    return step_timeout_ms_;
}

void MissionManager::uploadMission(const QList<MissionItem>& items) {
    if (state_ != State::Idle) {
        const QString reason = QStringLiteral("Mission operation already in progress");
        emit missionUploaded(false, reason);
        emit missionFailed(reason);
        return;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        const QString reason = QStringLiteral("No active MAVLink target system");
        emit missionUploaded(false, reason);
        emit missionFailed(reason);
        return;
    }
    if (items.size() > (std::numeric_limits<quint16>::max)()) {
        const QString reason = QStringLiteral("Mission item count exceeds MAVLink limit");
        emit missionUploaded(false, reason);
        emit missionFailed(reason);
        return;
    }
    for (int i = 0; i < items.size(); ++i) {
        if (!isValidCoordinateItem(items[i])) {
            const QString reason = QStringLiteral("Invalid coordinates at waypoint %1").arg(i);
            emit missionUploaded(false, reason);
            emit missionFailed(reason);
            return;
        }
    }

    pending_upload_ = items;
    for (int i = 0; i < pending_upload_.size(); ++i) {
        pending_upload_[i].seq = static_cast<quint16>(i);
    }
    last_requested_seq_ = 0U;
    retry_count_ = 0;
    state_ = State::UploadingWaitingRequest;

    if (!sendMissionCount(static_cast<quint16>(pending_upload_.size()))) {
        failCurrentOperation(QStringLiteral("Failed to send MISSION_COUNT"));
        return;
    }

    step_timer_.start(step_timeout_ms_);
}

void MissionManager::downloadMission() {
    if (state_ != State::Idle) {
        emit missionFailed(QStringLiteral("Mission operation already in progress"));
        return;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        emit missionFailed(QStringLiteral("No active MAVLink target system"));
        return;
    }

    pending_download_.clear();
    expected_download_count_ = 0U;
    expected_download_seq_ = 0U;
    retry_count_ = 0;
    state_ = State::DownloadingWaitingCount;

    if (!sendMissionRequestList()) {
        failCurrentOperation(QStringLiteral("Failed to send MISSION_REQUEST_LIST"));
        return;
    }

    step_timer_.start(step_timeout_ms_);
}

void MissionManager::clearMission() {
    if (state_ != State::Idle) {
        const QString reason = QStringLiteral("Mission operation already in progress");
        emit missionCleared(false, reason);
        emit missionFailed(reason);
        return;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        const QString reason = QStringLiteral("No active MAVLink target system");
        emit missionCleared(false, reason);
        emit missionFailed(reason);
        return;
    }

    retry_count_ = 0;
    state_ = State::Clearing;

    if (!sendMissionClearAll()) {
        failCurrentOperation(QStringLiteral("Failed to send MISSION_CLEAR_ALL"));
        return;
    }

    step_timer_.start(step_timeout_ms_);
}

QList<MissionItem> MissionManager::items() const {
    return items_;
}

GeofenceConfig MissionManager::geofenceFromParameters(const QList<ParamEntry>& params) {
    GeofenceConfig config;
    for (const ParamEntry& entry : params) {
        if (entry.name == QLatin1String("FENCE_ENABLE")) {
            config.enabled = static_cast<double>(entry.value) > 0.5;
        } else if (entry.name == QLatin1String("FENCE_ALT_MAX")) {
            config.max_alt_m = static_cast<double>(entry.value);
        } else if (entry.name == QLatin1String("FENCE_RADIUS")) {
            config.max_radius_m = static_cast<double>(entry.value);
        } else if (entry.name == QLatin1String("FENCE_TYPE")) {
            config.type = static_cast<int>(std::lround(entry.value));
        } else if (entry.name == QLatin1String("FENCE_ACTION")) {
            config.action = static_cast<int>(std::lround(entry.value));
        }
    }
    return config;
}

void MissionManager::applyGeofenceToParameters(ParameterManager& param_mgr, const GeofenceConfig& config) {
    if (!config.enabled) {
        setOrKeepParam(param_mgr, QStringLiteral("FENCE_ENABLE"), 0.0f);
    }
    setOrKeepParam(param_mgr, QStringLiteral("FENCE_TYPE"), static_cast<float>(config.type));
    setOrKeepParam(param_mgr, QStringLiteral("FENCE_ACTION"), static_cast<float>(config.action));
    setOrKeepParam(param_mgr, QStringLiteral("FENCE_ALT_MAX"), static_cast<float>(config.max_alt_m));
    setOrKeepParam(param_mgr, QStringLiteral("FENCE_RADIUS"), static_cast<float>(config.max_radius_m));
    if (config.enabled) {
        setOrKeepParam(param_mgr, QStringLiteral("FENCE_ENABLE"), 1.0f);
    }
}

void MissionManager::onMissionRawMessageReceived(const mavlink_message_t& msg) {
    if (session_.isNull() || state_ == State::Idle) {
        return;
    }
    const std::uint8_t target_sys = session_->targetSystemId();
    if (target_sys != 0U && msg.sysid != target_sys) {
        return;
    }

    switch (msg.msgid) {
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
            mavlink_mission_request_int_t req{};
            mavlink_msg_mission_request_int_decode(&msg, &req);
            if (!isValidMissionTarget(req.target_system) ||
                req.mission_type != MAV_MISSION_TYPE_MISSION) {
                return;
            }
            handleMissionRequestSeq(req.seq);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_REQUEST: {
            mavlink_mission_request_t req{};
            mavlink_msg_mission_request_decode(&msg, &req);
            if (!isValidMissionTarget(req.target_system) ||
                req.mission_type != MAV_MISSION_TYPE_MISSION) {
                return;
            }
            handleMissionRequestSeq(req.seq);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_ACK: {
            mavlink_mission_ack_t ack{};
            mavlink_msg_mission_ack_decode(&msg, &ack);
            if (!isValidMissionTarget(ack.target_system) ||
                ack.mission_type != MAV_MISSION_TYPE_MISSION) {
                return;
            }
            handleMissionAck(ack.type);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_COUNT: {
            mavlink_mission_count_t mc{};
            mavlink_msg_mission_count_decode(&msg, &mc);
            if (!isValidMissionTarget(mc.target_system) ||
                mc.mission_type != MAV_MISSION_TYPE_MISSION) {
                return;
            }
            handleMissionCount(mc.count);
            break;
        }
        case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
            mavlink_mission_item_int_t item{};
            mavlink_msg_mission_item_int_decode(&msg, &item);
            if (!isValidMissionTarget(item.target_system) ||
                item.mission_type != MAV_MISSION_TYPE_MISSION) {
                return;
            }
            handleMissionItemInt(item);
            break;
        }
        default:
            break;
    }
}

void MissionManager::handleMissionRequestSeq(quint16 seq) {
    if (state_ != State::UploadingWaitingRequest && state_ != State::UploadingSendingItems) {
        return;
    }
    if (seq >= static_cast<quint16>(pending_upload_.size())) {
        return;
    }

    const MissionItem& item = pending_upload_[static_cast<qsizetype>(seq)];
    if (!sendMissionItemInt(item, seq)) {
        failCurrentOperation(QStringLiteral("Failed to send MISSION_ITEM_INT (%1)").arg(seq));
        return;
    }

    last_requested_seq_ = seq;
    state_ = State::UploadingSendingItems;
    retry_count_ = 0;
    step_timer_.start(step_timeout_ms_);

    emit progressChanged(static_cast<int>(seq) + 1, static_cast<int>(pending_upload_.size()));
}

void MissionManager::handleMissionAck(std::uint8_t type) {
    switch (state_) {
        case State::UploadingWaitingRequest:
        case State::UploadingSendingItems: {
            step_timer_.stop();
            QList<MissionItem> uploaded = std::move(pending_upload_);
            pending_upload_.clear();
            state_ = State::Idle;
            retry_count_ = 0;

            if (type == MAV_MISSION_ACCEPTED) {
                items_ = std::move(uploaded);
                emit missionUploaded(
                    true, QStringLiteral("Mission uploaded (%1 items)").arg(items_.size()));
            } else {
                const QString reason =
                    QStringLiteral("Mission upload rejected (MAV_MISSION_RESULT=%1)").arg(type);
                emit missionUploaded(false, reason);
                emit missionFailed(reason);
            }
            break;
        }
        case State::DownloadingWaitingCount:
        case State::DownloadingReceivingItems: {
            if (type != MAV_MISSION_ACCEPTED) {
                failCurrentOperation(
                    QStringLiteral("Mission download rejected (MAV_MISSION_RESULT=%1)").arg(type));
            }
            break;
        }
        case State::Clearing: {
            step_timer_.stop();
            state_ = State::Idle;
            retry_count_ = 0;
            if (type == MAV_MISSION_ACCEPTED) {
                items_.clear();
                emit missionCleared(true, QStringLiteral("Mission cleared"));
            } else {
                const QString reason =
                    QStringLiteral("Mission clear rejected (MAV_MISSION_RESULT=%1)").arg(type);
                emit missionCleared(false, reason);
                emit missionFailed(reason);
            }
            break;
        }
        case State::Idle:
            break;
    }
}

void MissionManager::handleMissionCount(quint16 count) {
    if (state_ != State::DownloadingWaitingCount) {
        return;
    }

    if (count == 0U) {
        step_timer_.stop();
        items_.clear();
        pending_download_.clear();
        state_ = State::Idle;
        retry_count_ = 0;
        (void)sendMissionAck(MAV_MISSION_ACCEPTED);
        emit missionDownloaded(items_);
        return;
    }

    expected_download_count_ = count;
    expected_download_seq_ = 0U;
    pending_download_.clear();
    pending_download_.reserve(static_cast<qsizetype>(count));
    state_ = State::DownloadingReceivingItems;
    retry_count_ = 0;

    if (!sendMissionRequestInt(0U)) {
        failCurrentOperation(QStringLiteral("Failed to send MISSION_REQUEST_INT (0)"));
        return;
    }
    step_timer_.start(step_timeout_ms_);
}

void MissionManager::handleMissionItemInt(const mavlink_mission_item_int_t& item) {
    if (state_ != State::DownloadingReceivingItems) {
        return;
    }
    if (item.seq != expected_download_seq_) {
        return;
    }

    MissionItem mi;
    mi.seq = item.seq;
    mi.command = item.command;
    mi.lat = static_cast<double>(item.x) / 1e7;
    mi.lon = static_cast<double>(item.y) / 1e7;
    mi.alt_m = item.z;
    mi.param1 = item.param1;
    mi.param2 = item.param2;
    mi.param3 = item.param3;
    mi.param4 = item.param4;
    mi.frame = item.frame;
    mi.current = (item.current != 0U);
    mi.autocontinue = (item.autocontinue != 0U);
    pending_download_.push_back(mi);

    ++expected_download_seq_;
    emit progressChanged(
        static_cast<int>(expected_download_seq_), static_cast<int>(expected_download_count_));

    if (expected_download_seq_ < expected_download_count_) {
        retry_count_ = 0;
        if (!sendMissionRequestInt(expected_download_seq_)) {
            failCurrentOperation(
                QStringLiteral("Failed to send MISSION_REQUEST_INT (%1)").arg(expected_download_seq_));
            return;
        }
        step_timer_.start(step_timeout_ms_);
    } else {
        step_timer_.stop();
        (void)sendMissionAck(MAV_MISSION_ACCEPTED);
        items_ = std::move(pending_download_);
        pending_download_.clear();
        state_ = State::Idle;
        retry_count_ = 0;
        emit missionDownloaded(items_);
    }
}

void MissionManager::onStepTimeout() {
    if (state_ == State::Idle) {
        return;
    }
    if (session_.isNull() || session_->targetSystemId() == 0U) {
        failCurrentOperation(QStringLiteral("MAVLink target unavailable during mission protocol"));
        return;
    }
    if (retry_count_ >= kMaxStepRetries) {
        failCurrentOperation(QStringLiteral("Mission protocol step timed out"));
        return;
    }

    ++retry_count_;
    bool sent_ok = false;
    switch (state_) {
        case State::UploadingWaitingRequest:
            sent_ok = sendMissionCount(static_cast<quint16>(pending_upload_.size()));
            break;
        case State::UploadingSendingItems:
            if (last_requested_seq_ < static_cast<quint16>(pending_upload_.size())) {
                sent_ok = sendMissionItemInt(
                    pending_upload_[static_cast<qsizetype>(last_requested_seq_)],
                    last_requested_seq_);
            }
            break;
        case State::DownloadingWaitingCount:
            sent_ok = sendMissionRequestList();
            break;
        case State::DownloadingReceivingItems:
            sent_ok = sendMissionRequestInt(expected_download_seq_);
            break;
        case State::Clearing:
            sent_ok = sendMissionClearAll();
            break;
        case State::Idle:
            return;
    }

    if (!sent_ok) {
        failCurrentOperation(QStringLiteral("Failed to resend mission protocol packet"));
        return;
    }

    step_timer_.start(step_timeout_ms_);
}

bool MissionManager::sendMissionCount(quint16 count) {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_mission_count_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        count,
        MAV_MISSION_TYPE_MISSION,
        0U);
    return session_->sendMessage(msg);
}

bool MissionManager::sendMissionItemInt(const MissionItem& item, quint16 seq) {
    if (session_.isNull()) {
        return false;
    }
    const auto x_int = static_cast<std::int32_t>(std::llround(item.lat * 1e7));
    const auto y_int = static_cast<std::int32_t>(std::llround(item.lon * 1e7));

    mavlink_message_t msg{};
    mavlink_msg_mission_item_int_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        seq,
        item.frame,
        item.command,
        item.current ? 1U : 0U,
        item.autocontinue ? 1U : 0U,
        item.param1,
        item.param2,
        item.param3,
        item.param4,
        x_int,
        y_int,
        item.alt_m,
        MAV_MISSION_TYPE_MISSION);
    return session_->sendMessage(msg);
}

bool MissionManager::sendMissionRequestList() {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_mission_request_list_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        MAV_MISSION_TYPE_MISSION);
    return session_->sendMessage(msg);
}

bool MissionManager::sendMissionRequestInt(quint16 seq) {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_mission_request_int_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        seq,
        MAV_MISSION_TYPE_MISSION);
    return session_->sendMessage(msg);
}

bool MissionManager::sendMissionAck(std::uint8_t type) {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_mission_ack_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        type,
        MAV_MISSION_TYPE_MISSION,
        0U);
    return session_->sendMessage(msg);
}

bool MissionManager::sendMissionClearAll() {
    if (session_.isNull()) {
        return false;
    }
    mavlink_message_t msg{};
    mavlink_msg_mission_clear_all_pack_status(
        MavlinkSession::kGcsSystemId,
        MavlinkSession::kGcsComponentId,
        &tx_status_,
        &msg,
        session_->targetSystemId(),
        session_->targetComponentId(),
        MAV_MISSION_TYPE_MISSION);
    return session_->sendMessage(msg);
}

void MissionManager::failCurrentOperation(const QString& reason) {
    step_timer_.stop();
    const State prev_state = state_;
    state_ = State::Idle;
    retry_count_ = 0;
    pending_upload_.clear();
    pending_download_.clear();

    if (prev_state == State::UploadingWaitingRequest || prev_state == State::UploadingSendingItems) {
        emit missionUploaded(false, reason);
    } else if (prev_state == State::Clearing) {
        emit missionCleared(false, reason);
    }
    emit missionFailed(reason);
}

} // namespace sar::gcs
