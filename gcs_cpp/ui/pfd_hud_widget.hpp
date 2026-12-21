#pragma once

#include <QSize>
#include <QWidget>

#include "core/mavlink/vehicle_state.hpp"

class QPaintEvent;

namespace sar::gcs {

class PfdHudWidget final : public QWidget {
    Q_OBJECT
public:
    explicit PfdHudWidget(QWidget* parent = nullptr);

    void setVehicleState(const VehicleState& state);
    void setLinkState(LinkState link_state);

    [[nodiscard]] const VehicleState& vehicleState() const noexcept;
    [[nodiscard]] LinkState linkState() const noexcept;
    [[nodiscard]] QSize minimumSizeHint() const override;
    [[nodiscard]] QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    VehicleState state_{};
    LinkState link_state_{LinkState::Disconnected};
};

} // namespace sar::gcs
