#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <QByteArray>
#include <QElapsedTimer>
#include <QHash>
#include <QList>
#include <QMetaObject>
#include <QMetaType>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QTimer>

#include "core/comms/transport.hpp"
#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/vehicle_state.hpp"

Q_DECLARE_METATYPE(mavlink_message_t)

namespace sar::gcs {

/// MAVLink v2 protocol session handling parsing, vehicle filtering,
/// link-loss watchdog, stream requests, and reliable ArduCopter commands.
class MavlinkSession final : public QObject {
    Q_OBJECT

public:
    static constexpr std::uint8_t kGcsSystemId = 255;
    static constexpr std::uint8_t kGcsComponentId = static_cast<std::uint8_t>(MAV_COMP_ID_MISSIONPLANNER);

    explicit MavlinkSession(QObject* parent = nullptr);
    ~MavlinkSession() override;

    void attachTransport(IMavlinkTransport* transport);
    void setWatchdogTimeoutMs(int ms);
    void setAckTimeoutMs(int ms);

    void requestFlightMode(ArduCopterMode mode);
    void requestArmDisarm(bool arm, bool force = false);
    void requestSetHomeCurrent();
    void requestGuidedGoTo(double lat_deg, double lon_deg, float rel_alt_m);
    bool sendMessage(const mavlink_message_t& msg);

    [[nodiscard]] const VehicleState& vehicleState() const noexcept;
    [[nodiscard]] LinkState linkState() const noexcept;
    [[nodiscard]] std::uint8_t targetSystemId() const noexcept;
    [[nodiscard]] std::uint8_t targetComponentId() const noexcept;

signals:
    void vehicleStateChanged(const VehicleState& state);
    void linkStateChanged(LinkState state);
    void statusTextReceived(const StatusLogEntry& entry);
    void commandAckReceived(quint16 command_id, quint8 result);
    void paramValueReceived(const QString& name, float value, quint8 type, quint16 count, quint16 index);
    void missionRawMessageReceived(const mavlink_message_t& msg);
    void telemetrySampleReady(const VehicleState& state);

private slots:
    void onBytesReceived(const QByteArray& data);
    void onTransportConnectionChanged(bool connected, const QString& detail);
    void onHeartbeatTimer();
    void onWatchdogTimer();
    void onAckRetryTimer();
    void onRateTimer();

private:
    struct PendingCommand {
        std::uint16_t command{0};
        std::array<float, 7> params{};
        std::uint8_t retries_sent{0};
        QElapsedTimer sent_timer;
    };

    void disconnectTransport();
    void resetSessionState(LinkState next_link_state);
    void startActiveTimers();
    void stopActiveTimers();
    void updateTimerIntervals();

    void handleMessage(const mavlink_message_t& msg);
    void handleHeartbeat(const mavlink_message_t& msg);
    void handleAttitude(const mavlink_message_t& msg);
    void handleGlobalPositionInt(const mavlink_message_t& msg);
    void handleVfrHud(const mavlink_message_t& msg);
    void handleGpsRawInt(const mavlink_message_t& msg);
    void handleSysStatus(const mavlink_message_t& msg);
    void handleStatusText(const mavlink_message_t& msg);
    void handleCommandAck(const mavlink_message_t& msg);
    void handleParamValue(const mavlink_message_t& msg);

    void updateLinkStats(const mavlink_message_t& msg);
    void sendGcsHeartbeat();
    void sendStreamRequests();
    void enqueueCommandLong(std::uint16_t command, const std::array<float, 7>& params);
    [[nodiscard]] mavlink_message_t packCommandLong(std::uint16_t command,
                                                    std::uint8_t confirmation,
                                                    const std::array<float, 7>& params);

    QPointer<IMavlinkTransport> transport_;
    QList<QMetaObject::Connection> transport_connections_;

    VehicleState state_{};
    bool has_target_{false};
    std::uint8_t target_sysid_{0};
    std::uint8_t target_compid_{0};
    bool has_attitude_yaw_{false};

    int watchdog_timeout_ms_{4500};
    int ack_timeout_ms_{2000};
    bool has_vehicle_hb_time_{false};
    QElapsedTimer last_vehicle_hb_timer_;
    QElapsedTimer rate_window_timer_;

    QHash<std::uint64_t, std::uint8_t> seq_trackers_;
    std::uint64_t total_received_{0};
    std::uint64_t total_lost_{0};
    QHash<quint32, quint32> msg_counts_1s_;

    std::vector<PendingCommand> pending_commands_;
    mavlink_status_t tx_status_{};

    QTimer gcs_heartbeat_timer_;
    QTimer watchdog_timer_;
    QTimer ack_retry_timer_;
    QTimer rate_timer_;
};

} // namespace sar::gcs
