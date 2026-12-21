#pragma once

#include <cstdint>

#include <QList>
#include <QMetaType>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QTimer>

#include "core/mavlink/mavlink_headers.hpp"
#include "core/mavlink/mavlink_session.hpp"
#include "core/mavlink/parameter_manager.hpp"

namespace sar::gcs {

struct MissionItem {
    quint16 seq{0};
    quint16 command{16}; // MAV_CMD_NAV_WAYPOINT
    double lat{0.0};
    double lon{0.0};
    float alt_m{20.0f};
    float param1{0.0f};
    float param2{2.0f};
    float param3{0.0f};
    float param4{0.0f};
    quint8 frame{6};     // MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    bool current{false};
    bool autocontinue{true};
};

struct GeofenceConfig {
    bool enabled{false};
    double max_alt_m{100.0};
    double max_radius_m{200.0};
    int type{3};    // FENCE_TYPE (bitmask: alt + circle = 3)
    int action{1};  // FENCE_ACTION (1 = RTL or Land)
};

/// Implements MAVLink Mission Protocol (INT) upload/download/clear with bounded
/// step retries/timeout, plus ArduCopter Geofence parameter helpers.
class MissionManager final : public QObject {
    Q_OBJECT

public:
    explicit MissionManager(MavlinkSession* session, QObject* parent = nullptr);

    void setStepTimeoutMs(int ms); // default 1500; clamp >= 10
    [[nodiscard]] int stepTimeoutMs() const noexcept;

    void uploadMission(const QList<MissionItem>& items);
    void downloadMission();
    void clearMission();
    [[nodiscard]] QList<MissionItem> items() const;

    [[nodiscard]] static GeofenceConfig geofenceFromParameters(const QList<ParamEntry>& params);
    static void applyGeofenceToParameters(ParameterManager& param_mgr, const GeofenceConfig& config);

signals:
    void missionUploaded(bool success, const QString& message);
    void missionDownloaded(const QList<MissionItem>& items);
    void missionCleared(bool success, const QString& message);
    void missionFailed(const QString& error);
    void progressChanged(int completed, int total);

private slots:
    void onMissionRawMessageReceived(const mavlink_message_t& msg);
    void onStepTimeout();

private:
    enum class State : std::uint8_t {
        Idle,
        UploadingWaitingRequest,
        UploadingSendingItems,
        DownloadingWaitingCount,
        DownloadingReceivingItems,
        Clearing
    };

    void handleMissionRequestSeq(quint16 seq);
    void handleMissionAck(std::uint8_t type);
    void handleMissionCount(quint16 count);
    void handleMissionItemInt(const mavlink_mission_item_int_t& item);

    [[nodiscard]] bool sendMissionCount(quint16 count);
    [[nodiscard]] bool sendMissionItemInt(const MissionItem& item, quint16 seq);
    [[nodiscard]] bool sendMissionRequestList();
    [[nodiscard]] bool sendMissionRequestInt(quint16 seq);
    [[nodiscard]] bool sendMissionAck(std::uint8_t type);
    [[nodiscard]] bool sendMissionClearAll();

    void failCurrentOperation(const QString& reason);

    QPointer<MavlinkSession> session_;
    mavlink_status_t tx_status_{};

    int step_timeout_ms_{1500};
    State state_{State::Idle};
    int retry_count_{0};
    QTimer step_timer_;

    QList<MissionItem> items_;
    QList<MissionItem> pending_upload_;
    quint16 last_requested_seq_{0};

    QList<MissionItem> pending_download_;
    quint16 expected_download_count_{0};
    quint16 expected_download_seq_{0};
};

} // namespace sar::gcs

Q_DECLARE_METATYPE(sar::gcs::MissionItem)
Q_DECLARE_METATYPE(sar::gcs::GeofenceConfig)
