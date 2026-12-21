#include "core/mavlink/mavlink_session.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <utility>

#include <QDateTime>

namespace sar::gcs {

namespace {

constexpr int kHeartbeatIntervalMs = 1000;
constexpr int kRateWindowIntervalMs = 1000;
constexpr std::uint8_t kMaxCommandRetries = 2;
constexpr std::uint16_t kPositionOnlyTypeMask = 0x0FF8U;

[[nodiscard]] bool isValidVehicleHeartbeat(const mavlink_heartbeat_t& hb) noexcept {
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) {
        return false;
    }
    switch (hb.type) {
        case MAV_TYPE_GENERIC:
        case MAV_TYPE_ANTENNA_TRACKER:
        case MAV_TYPE_GCS:
        case MAV_TYPE_ONBOARD_CONTROLLER:
        case MAV_TYPE_GIMBAL:
        case MAV_TYPE_ADSB:
        case MAV_TYPE_CAMERA:
        case MAV_TYPE_CHARGING_STATION:
        case MAV_TYPE_FLARM:
        case MAV_TYPE_SERVO:
        case MAV_TYPE_ODID:
        case MAV_TYPE_BATTERY:
        case MAV_TYPE_PARACHUTE:
        case MAV_TYPE_LOG:
        case MAV_TYPE_OSD:
        case MAV_TYPE_IMU:
        case MAV_TYPE_GPS:
        case MAV_TYPE_WINCH:
        case MAV_TYPE_ILLUMINATOR:
        case MAV_TYPE_GRIPPER:
        case MAV_TYPE_RADIO:
            return false;
        default:
            return true;
    }
}

[[nodiscard]] double normalizeDeg360(double deg) noexcept {
    if (!std::isfinite(deg)) {
        return 0.0;
    }
    double wrapped = std::fmod(deg, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    if (wrapped >= 360.0) {
        wrapped = 0.0;
    }
    return wrapped;
}

template <std::size_t N>
[[nodiscard]] QString extractFixedString(const char (&buf)[N]) {
    const auto end_it = std::find(std::begin(buf), std::end(buf), '\0');
    const auto len = static_cast<qsizetype>(std::distance(std::begin(buf), end_it));
    return QString::fromUtf8(buf, len);
}

[[nodiscard]] std::uint64_t makeSourceKey(std::uint32_t sysid, std::uint8_t compid) noexcept {
    return (static_cast<std::uint64_t>(sysid) << 8U) | static_cast<std::uint64_t>(compid);
}

[[nodiscard]] bool isAutopilotOwnedTelemetry(std::uint32_t msgid) noexcept {
    switch (msgid) {
        case MAVLINK_MSG_ID_ATTITUDE:
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
        case MAVLINK_MSG_ID_VFR_HUD:
        case MAVLINK_MSG_ID_GPS_RAW_INT:
        case MAVLINK_MSG_ID_SYS_STATUS:
            return true;
        default:
            return false;
    }
}

} // namespace

MavlinkSession::MavlinkSession(QObject* parent)
    : QObject(parent) {
    qRegisterMetaType<mavlink_message_t>("mavlink_message_t");
    mavlink_reset_channel_status(MAVLINK_COMM_0);

    gcs_heartbeat_timer_.setInterval(kHeartbeatIntervalMs);
    rate_timer_.setInterval(kRateWindowIntervalMs);
    watchdog_timer_.setTimerType(Qt::PreciseTimer);
    ack_retry_timer_.setTimerType(Qt::PreciseTimer);
    rate_timer_.setTimerType(Qt::PreciseTimer);
    updateTimerIntervals();

    connect(&gcs_heartbeat_timer_, &QTimer::timeout, this, &MavlinkSession::onHeartbeatTimer);
    connect(&watchdog_timer_, &QTimer::timeout, this, &MavlinkSession::onWatchdogTimer);
    connect(&ack_retry_timer_, &QTimer::timeout, this, &MavlinkSession::onAckRetryTimer);
    connect(&rate_timer_, &QTimer::timeout, this, &MavlinkSession::onRateTimer);
}

MavlinkSession::~MavlinkSession() {
    disconnectTransport();
    stopActiveTimers();
}

void MavlinkSession::attachTransport(IMavlinkTransport* transport) {
    disconnectTransport();

    transport_ = transport;
    const LinkState next_state =
        (transport_ != nullptr && transport_->isOpen()) ? LinkState::Connecting : LinkState::Disconnected;
    const LinkState prev_state = state_.link_state;

    resetSessionState(next_state);

    if (transport_ != nullptr) {
        transport_connections_.push_back(
            connect(transport_, &IMavlinkTransport::bytesReceived, this, &MavlinkSession::onBytesReceived));
        transport_connections_.push_back(connect(
            transport_, &IMavlinkTransport::connectionStateChanged, this, &MavlinkSession::onTransportConnectionChanged));
        transport_connections_.push_back(connect(transport_, &QObject::destroyed, this, [this]() {
            transport_connections_.clear();
            transport_.clear();
            const LinkState prev = state_.link_state;
            resetSessionState(LinkState::Disconnected);
            stopActiveTimers();
            if (prev != state_.link_state) {
                emit linkStateChanged(state_.link_state);
            }
            emit vehicleStateChanged(state_);
        }));

        if (transport_->isOpen()) {
            startActiveTimers();
        } else {
            stopActiveTimers();
        }
    } else {
        stopActiveTimers();
    }

    if (prev_state != state_.link_state) {
        emit linkStateChanged(state_.link_state);
    }
    emit vehicleStateChanged(state_);
}

void MavlinkSession::setWatchdogTimeoutMs(int ms) {
    watchdog_timeout_ms_ = std::max(ms, 10);
    updateTimerIntervals();
}

void MavlinkSession::setAckTimeoutMs(int ms) {
    ack_timeout_ms_ = std::max(ms, 10);
    updateTimerIntervals();
}

void MavlinkSession::requestFlightMode(ArduCopterMode mode) {
    if (mode == ArduCopterMode::Unknown) {
        return;
    }
    enqueueCommandLong(
        MAV_CMD_DO_SET_MODE,
        {static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
         static_cast<float>(static_cast<std::uint32_t>(mode)),
         0.0f,
         0.0f,
         0.0f,
         0.0f,
         0.0f});
}

void MavlinkSession::requestArmDisarm(bool arm, bool force) {
    enqueueCommandLong(
        MAV_CMD_COMPONENT_ARM_DISARM,
        {arm ? 1.0f : 0.0f,
         force ? 21196.0f : 0.0f,
         0.0f,
         0.0f,
         0.0f,
         0.0f,
         0.0f});
}

void MavlinkSession::requestSetHomeCurrent() {
    enqueueCommandLong(
        MAV_CMD_DO_SET_HOME,
        {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f});
}

void MavlinkSession::requestGuidedGoTo(double lat_deg, double lon_deg, float rel_alt_m) {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(rel_alt_m)) {
        return;
    }

    mavlink_message_t msg{};
    const auto lat_int = static_cast<std::int32_t>(std::llround(lat_deg * 1e7));
    const auto lon_int = static_cast<std::int32_t>(std::llround(lon_deg * 1e7));

    mavlink_msg_set_position_target_global_int_pack_status(
        kGcsSystemId,
        kGcsComponentId,
        &tx_status_,
        &msg,
        0U,
        target_sysid_,
        target_compid_,
        static_cast<std::uint8_t>(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT),
        kPositionOnlyTypeMask,
        lat_int,
        lon_int,
        rel_alt_m,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f);
    sendMessage(msg);
}

bool MavlinkSession::sendMessage(const mavlink_message_t& msg) {
    if (transport_ == nullptr || !transport_->isOpen()) {
        return false;
    }

    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buf{};
    const std::uint16_t len = mavlink_msg_to_send_buffer(buf.data(), &msg);
    if (len == 0U) {
        return false;
    }

    return transport_->sendBytes(
        QByteArray(reinterpret_cast<const char*>(buf.data()), static_cast<qsizetype>(len)));
}

const VehicleState& MavlinkSession::vehicleState() const noexcept {
    return state_;
}

LinkState MavlinkSession::linkState() const noexcept {
    return state_.link_state;
}

std::uint8_t MavlinkSession::targetSystemId() const noexcept {
    return target_sysid_;
}

std::uint8_t MavlinkSession::targetComponentId() const noexcept {
    return target_compid_;
}

void MavlinkSession::onBytesReceived(const QByteArray& data) {
    mavlink_message_t msg{};
    mavlink_status_t status{};

    for (const char ch : data) {
        const auto byte = static_cast<std::uint8_t>(ch);
        if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &status) != 0) {
            handleMessage(msg);
        }
    }
}

void MavlinkSession::onTransportConnectionChanged(bool connected, const QString&) {
    const LinkState prev_state = state_.link_state;
    if (connected) {
        resetSessionState(LinkState::Connecting);
        startActiveTimers();
    } else {
        resetSessionState(LinkState::Disconnected);
        stopActiveTimers();
    }

    if (prev_state != state_.link_state) {
        emit linkStateChanged(state_.link_state);
    }
    emit vehicleStateChanged(state_);
}

void MavlinkSession::onHeartbeatTimer() {
    if (transport_ != nullptr && transport_->isOpen()) {
        sendGcsHeartbeat();
    }
}

void MavlinkSession::onWatchdogTimer() {
    if (state_.link_state == LinkState::Connected &&
        has_vehicle_hb_time_ &&
        last_vehicle_hb_timer_.elapsed() > watchdog_timeout_ms_) {
        state_.link_state = LinkState::LinkLost;
        emit linkStateChanged(LinkState::LinkLost);
        emit vehicleStateChanged(state_);
    }
}

void MavlinkSession::onAckRetryTimer() {
    if (pending_commands_.empty()) {
        ack_retry_timer_.stop();
        return;
    }

    if (transport_ == nullptr || !transport_->isOpen()) {
        pending_commands_.clear();
        ack_retry_timer_.stop();
        return;
    }

    for (auto it = pending_commands_.begin(); it != pending_commands_.end();) {
        if (it->sent_timer.elapsed() >= ack_timeout_ms_) {
            if (it->retries_sent < kMaxCommandRetries) {
                ++it->retries_sent;
                sendMessage(packCommandLong(it->command, it->retries_sent, it->params));
                it->sent_timer.restart();
                ++it;
            } else {
                it = pending_commands_.erase(it);
            }
        } else {
            ++it;
        }
    }

    if (pending_commands_.empty()) {
        ack_retry_timer_.stop();
    }
}

void MavlinkSession::onRateTimer() {
    const qint64 elapsed_ms = rate_window_timer_.isValid() ? rate_window_timer_.restart() : kRateWindowIntervalMs;
    const double window_s = std::max(0.1, static_cast<double>(elapsed_ms) / 1000.0);

    QHash<quint32, double> new_rates;
    new_rates.reserve(msg_counts_1s_.size());
    for (auto it = msg_counts_1s_.cbegin(); it != msg_counts_1s_.cend(); ++it) {
        new_rates.insert(it.key(), static_cast<double>(it.value()) / window_s);
    }
    msg_counts_1s_.clear();

    if (new_rates != state_.msg_rates_hz) {
        state_.msg_rates_hz = std::move(new_rates);
        emit vehicleStateChanged(state_);
    }
}

void MavlinkSession::disconnectTransport() {
    for (const auto& conn : transport_connections_) {
        disconnect(conn);
    }
    transport_connections_.clear();
    transport_.clear();
}

void MavlinkSession::resetSessionState(LinkState next_link_state) {
    has_target_ = false;
    target_sysid_ = 0;
    target_compid_ = 0;
    has_attitude_yaw_ = false;
    has_vehicle_hb_time_ = false;
    last_vehicle_hb_timer_.invalidate();
    rate_window_timer_.invalidate();

    seq_trackers_.clear();
    total_received_ = 0;
    total_lost_ = 0;
    msg_counts_1s_.clear();
    pending_commands_.clear();
    tx_status_ = mavlink_status_t{};
    mavlink_reset_channel_status(MAVLINK_COMM_0);

    state_ = VehicleState{};
    state_.link_state = next_link_state;
}

void MavlinkSession::startActiveTimers() {
    rate_window_timer_.restart();
    if (!gcs_heartbeat_timer_.isActive()) {
        gcs_heartbeat_timer_.start();
    }
    if (!rate_timer_.isActive()) {
        rate_timer_.start();
    }
    if (!watchdog_timer_.isActive()) {
        watchdog_timer_.start();
    }
}

void MavlinkSession::stopActiveTimers() {
    gcs_heartbeat_timer_.stop();
    watchdog_timer_.stop();
    ack_retry_timer_.stop();
    rate_timer_.stop();
}

void MavlinkSession::updateTimerIntervals() {
    watchdog_timer_.setInterval(std::clamp(watchdog_timeout_ms_ / 8, 5, 250));
    ack_retry_timer_.setInterval(std::clamp(ack_timeout_ms_ / 4, 5, 200));
}

void MavlinkSession::handleMessage(const mavlink_message_t& msg) {
    if (msg.sysid == kGcsSystemId && msg.compid == kGcsComponentId) {
        return;
    }

    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        handleHeartbeat(msg);
        return;
    }

    if (!has_target_ || msg.sysid != target_sysid_) {
        return;
    }

    if (isAutopilotOwnedTelemetry(msg.msgid) && msg.compid != target_compid_) {
        return;
    }

    updateLinkStats(msg);

    switch (msg.msgid) {
        case MAVLINK_MSG_ID_ATTITUDE:
            handleAttitude(msg);
            break;
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            handleGlobalPositionInt(msg);
            break;
        case MAVLINK_MSG_ID_VFR_HUD:
            handleVfrHud(msg);
            break;
        case MAVLINK_MSG_ID_GPS_RAW_INT:
            handleGpsRawInt(msg);
            break;
        case MAVLINK_MSG_ID_SYS_STATUS:
            handleSysStatus(msg);
            break;
        case MAVLINK_MSG_ID_STATUSTEXT:
            handleStatusText(msg);
            break;
        case MAVLINK_MSG_ID_COMMAND_ACK:
            handleCommandAck(msg);
            break;
        case MAVLINK_MSG_ID_PARAM_VALUE:
            handleParamValue(msg);
            break;
        case MAVLINK_MSG_ID_MISSION_COUNT:
        case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        case MAVLINK_MSG_ID_MISSION_REQUEST:
        case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        case MAVLINK_MSG_ID_MISSION_ACK:
            emit missionRawMessageReceived(msg);
            break;
        default:
            break;
    }
}

void MavlinkSession::handleHeartbeat(const mavlink_message_t& msg) {
    mavlink_heartbeat_t hb{};
    mavlink_msg_heartbeat_decode(&msg, &hb);

    if (!isValidVehicleHeartbeat(hb) || msg.sysid == 0U || msg.sysid > 255U) {
        return;
    }

    if (has_target_ && (msg.sysid != target_sysid_ || msg.compid != target_compid_)) {
        return;
    }

    bool first_vehicle_lock = false;
    if (!has_target_) {
        has_target_ = true;
        target_sysid_ = static_cast<std::uint8_t>(msg.sysid);
        target_compid_ = msg.compid;
        first_vehicle_lock = true;
    }

    updateLinkStats(msg);

    last_vehicle_hb_timer_.restart();
    has_vehicle_hb_time_ = true;
    if (!watchdog_timer_.isActive() && transport_ != nullptr && transport_->isOpen()) {
        watchdog_timer_.start();
    }

    state_.armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0U;
    state_.failsafe_active =
        (hb.system_status == MAV_STATE_CRITICAL || hb.system_status == MAV_STATE_EMERGENCY);
    state_.custom_mode = hb.custom_mode;
    state_.flight_mode = modeFromCustomMode(hb.custom_mode);

    const bool transitioned_to_connected = (state_.link_state != LinkState::Connected);
    state_.link_state = LinkState::Connected;

    if (transitioned_to_connected) {
        emit linkStateChanged(LinkState::Connected);
    }
    emit vehicleStateChanged(state_);

    if (first_vehicle_lock) {
        sendStreamRequests();
    }
}

void MavlinkSession::handleAttitude(const mavlink_message_t& msg) {
    mavlink_attitude_t att{};
    mavlink_msg_attitude_decode(&msg, &att);

    constexpr double kRadToDeg = 180.0 / std::numbers::pi;
    state_.roll_deg = static_cast<double>(att.roll) * kRadToDeg;
    state_.pitch_deg = static_cast<double>(att.pitch) * kRadToDeg;
    state_.yaw_deg = normalizeDeg360(static_cast<double>(att.yaw) * kRadToDeg);
    has_attitude_yaw_ = true;

    emit vehicleStateChanged(state_);
}

void MavlinkSession::handleGlobalPositionInt(const mavlink_message_t& msg) {
    mavlink_global_position_int_t gpos{};
    mavlink_msg_global_position_int_decode(&msg, &gpos);

    state_.position.lat_deg = static_cast<double>(gpos.lat) / 1e7;
    state_.position.lon_deg = static_cast<double>(gpos.lon) / 1e7;
    state_.amsl_alt_m = static_cast<double>(gpos.alt) / 1000.0;
    state_.rel_alt_m = static_cast<double>(gpos.relative_alt) / 1000.0;
    if (gpos.vz != 0) {
        state_.climbrate_mps = -static_cast<double>(gpos.vz) / 100.0;
    }

    emit vehicleStateChanged(state_);
    emit telemetrySampleReady(state_);
}

void MavlinkSession::handleVfrHud(const mavlink_message_t& msg) {
    mavlink_vfr_hud_t hud{};
    mavlink_msg_vfr_hud_decode(&msg, &hud);

    state_.airspeed_mps = static_cast<double>(hud.airspeed);
    state_.groundspeed_mps = static_cast<double>(hud.groundspeed);
    state_.climbrate_mps = static_cast<double>(hud.climb);
    if (!has_attitude_yaw_ && hud.heading >= 0) {
        state_.yaw_deg = normalizeDeg360(static_cast<double>(hud.heading));
    }

    emit vehicleStateChanged(state_);
}

void MavlinkSession::handleGpsRawInt(const mavlink_message_t& msg) {
    mavlink_gps_raw_int_t gps{};
    mavlink_msg_gps_raw_int_decode(&msg, &gps);

    const auto clamped_fix =
        std::min<std::uint8_t>(gps.fix_type, static_cast<std::uint8_t>(GpsFixType::RtkFixed));
    state_.gps_fix = static_cast<GpsFixType>(clamped_fix);
    state_.satellites_visible =
        (gps.satellites_visible == (std::numeric_limits<std::uint8_t>::max)())
            ? 0U
            : gps.satellites_visible;
    state_.gps_hdop =
        (gps.eph == (std::numeric_limits<std::uint16_t>::max)())
            ? 99.9
            : (static_cast<double>(gps.eph) / 100.0);

    emit vehicleStateChanged(state_);
}

void MavlinkSession::handleSysStatus(const mavlink_message_t& msg) {
    mavlink_sys_status_t sys{};
    mavlink_msg_sys_status_decode(&msg, &sys);

    state_.battery_v =
        (sys.voltage_battery == (std::numeric_limits<std::uint16_t>::max)())
            ? 0.0
            : (static_cast<double>(sys.voltage_battery) / 1000.0);
    state_.battery_a =
        (sys.current_battery < 0) ? 0.0 : (static_cast<double>(sys.current_battery) / 100.0);
    state_.battery_pct = static_cast<int>(sys.battery_remaining);

    emit vehicleStateChanged(state_);
}

void MavlinkSession::handleStatusText(const mavlink_message_t& msg) {
    mavlink_statustext_t st{};
    mavlink_msg_statustext_decode(&msg, &st);

    StatusLogEntry entry;
    entry.ts_ms = QDateTime::currentMSecsSinceEpoch();
    entry.severity = st.severity;
    entry.text = extractFixedString(st.text);

    emit statusTextReceived(entry);
}

void MavlinkSession::handleCommandAck(const mavlink_message_t& msg) {
    mavlink_command_ack_t ack{};
    mavlink_msg_command_ack_decode(&msg, &ack);

    emit commandAckReceived(static_cast<quint16>(ack.command), static_cast<quint8>(ack.result));

    const auto it = std::find_if(
        pending_commands_.begin(),
        pending_commands_.end(),
        [&ack](const PendingCommand& pending) { return pending.command == ack.command; });

    if (it != pending_commands_.end()) {
        if (ack.result == MAV_RESULT_IN_PROGRESS) {
            it->sent_timer.restart();
        } else {
            pending_commands_.erase(it);
        }
    }

    if (pending_commands_.empty()) {
        ack_retry_timer_.stop();
    }
}

void MavlinkSession::handleParamValue(const mavlink_message_t& msg) {
    mavlink_param_value_t pv{};
    mavlink_msg_param_value_decode(&msg, &pv);

    emit paramValueReceived(
        extractFixedString(pv.param_id),
        pv.param_value,
        static_cast<quint8>(pv.param_type),
        static_cast<quint16>(pv.param_count),
        static_cast<quint16>(pv.param_index));
}

void MavlinkSession::updateLinkStats(const mavlink_message_t& msg) {
    const std::uint64_t key = makeSourceKey(msg.sysid, msg.compid);
    const auto it = seq_trackers_.find(key);
    if (it == seq_trackers_.end()) {
        seq_trackers_.insert(key, msg.seq);
    } else {
        if (msg.seq != it.value()) {
            const auto dropped =
                static_cast<std::uint8_t>((256U + msg.seq - it.value() - 1U) & 0xFFU);
            total_lost_ += dropped;
            it.value() = msg.seq;
        }
    }
    ++total_received_;

    const std::uint64_t total_expected = total_received_ + total_lost_;
    state_.packet_loss_pct = total_expected > 0U
        ? (100.0 * static_cast<double>(total_lost_) / static_cast<double>(total_expected))
        : 0.0;

    ++msg_counts_1s_[static_cast<quint32>(msg.msgid)];
}

void MavlinkSession::sendGcsHeartbeat() {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack_status(
        kGcsSystemId,
        kGcsComponentId,
        &tx_status_,
        &msg,
        MAV_TYPE_GCS,
        MAV_AUTOPILOT_INVALID,
        0U,
        0U,
        MAV_STATE_ACTIVE);
    sendMessage(msg);
}

void MavlinkSession::sendStreamRequests() {
    constexpr std::array<std::pair<std::uint32_t, int>, 6> kStreamIntervalsMs{{
        {MAVLINK_MSG_ID_ATTITUDE, 100},
        {MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200},
        {MAVLINK_MSG_ID_VFR_HUD, 200},
        {MAVLINK_MSG_ID_SYS_STATUS, 500},
        {MAVLINK_MSG_ID_GPS_RAW_INT, 500},
        {MAVLINK_MSG_ID_RC_CHANNELS, 500},
    }};

    for (const auto& [msgid, interval_ms] : kStreamIntervalsMs) {
        sendMessage(packCommandLong(
            MAV_CMD_SET_MESSAGE_INTERVAL,
            0U,
            {static_cast<float>(msgid),
             static_cast<float>(interval_ms) * 1000.0f,
             0.0f,
             0.0f,
             0.0f,
             0.0f,
             0.0f}));
    }

    mavlink_message_t ds_msg{};
    mavlink_msg_request_data_stream_pack_status(
        kGcsSystemId,
        kGcsComponentId,
        &tx_status_,
        &ds_msg,
        target_sysid_,
        target_compid_,
        static_cast<std::uint8_t>(MAV_DATA_STREAM_ALL),
        5U,
        1U);
    sendMessage(ds_msg);
}

void MavlinkSession::enqueueCommandLong(std::uint16_t command, const std::array<float, 7>& params) {
    if (transport_ == nullptr || !transport_->isOpen()) {
        return;
    }

    sendMessage(packCommandLong(command, 0U, params));

    PendingCommand pending;
    pending.command = command;
    pending.params = params;
    pending.retries_sent = 0U;
    pending.sent_timer.start();
    pending_commands_.push_back(pending);

    if (!ack_retry_timer_.isActive()) {
        ack_retry_timer_.start();
    }
}

mavlink_message_t MavlinkSession::packCommandLong(std::uint16_t command,
                                                  std::uint8_t confirmation,
                                                  const std::array<float, 7>& params) {
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack_status(
        kGcsSystemId,
        kGcsComponentId,
        &tx_status_,
        &msg,
        target_sysid_,
        target_compid_,
        command,
        confirmation,
        params[0],
        params[1],
        params[2],
        params[3],
        params[4],
        params[5],
        params[6]);
    return msg;
}

} // namespace sar::gcs
