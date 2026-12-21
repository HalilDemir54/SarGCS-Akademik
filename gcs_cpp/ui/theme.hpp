#pragma once

class QApplication;

namespace sar::gcs {

// Industrial Avionics Dark Steel palette (Mission Planner / QGC precision style)
inline constexpr char kBgCanvas[]     = "#1B1D21";
inline constexpr char kBgPanel[]      = "#23262B";
inline constexpr char kBorder[]       = "#3E434C";
inline constexpr char kTextPrimary[]  = "#E6E8EC";
inline constexpr char kTextMuted[]    = "#949BA6";
inline constexpr char kBadgeGreen[]   = "#3FB950";
inline constexpr char kBadgeAmber[]   = "#D29922";
inline constexpr char kBadgeRed[]     = "#F85149";
inline constexpr char kBadgeBlue[]    = "#58A6FF";

void applyCockpitTheme(QApplication& app);

} // namespace sar::gcs
