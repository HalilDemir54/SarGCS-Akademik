#include "ui/theme.hpp"

#include <QApplication>
#include <QColor>
#include <QPalette>
#include <QString>
#include <QStyleFactory>

namespace sar::gcs {

void applyCockpitTheme(QApplication& app) {
    if (auto* fusion = QStyleFactory::create(QStringLiteral("Fusion"))) {
        app.setStyle(fusion);
    }

    const QColor canvas(QString::fromLatin1(kBgCanvas));
    const QColor panel(QString::fromLatin1(kBgPanel));
    const QColor border(QString::fromLatin1(kBorder));
    const QColor text_primary(QString::fromLatin1(kTextPrimary));
    const QColor text_muted(QString::fromLatin1(kTextMuted));

    QPalette palette;
    palette.setColor(QPalette::Window, canvas);
    palette.setColor(QPalette::WindowText, text_primary);
    palette.setColor(QPalette::Base, QColor(QStringLiteral("#1E2025")));
    palette.setColor(QPalette::AlternateBase, panel);
    palette.setColor(QPalette::ToolTipBase, panel);
    palette.setColor(QPalette::ToolTipText, text_primary);
    palette.setColor(QPalette::Text, text_primary);
    palette.setColor(QPalette::PlaceholderText, text_muted);
    palette.setColor(QPalette::Button, QColor(QStringLiteral("#2C3036")));
    palette.setColor(QPalette::ButtonText, text_primary);
    palette.setColor(QPalette::BrightText, QColor(QStringLiteral("#FFFFFF")));
    palette.setColor(QPalette::Link, QColor(QStringLiteral("#58A6FF")));
    palette.setColor(QPalette::Highlight, QColor(QStringLiteral("#2F4560")));
    palette.setColor(QPalette::HighlightedText, QColor(QStringLiteral("#FFFFFF")));
    palette.setColor(QPalette::Mid, border);
    palette.setColor(QPalette::Dark, canvas);
    palette.setColor(QPalette::Light, QColor(QStringLiteral("#4C525E")));
    palette.setColor(QPalette::Disabled, QPalette::Text, QColor(QStringLiteral("#6E7681")));
    palette.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(QStringLiteral("#6E7681")));
    palette.setColor(QPalette::Disabled, QPalette::WindowText, QColor(QStringLiteral("#6E7681")));
    app.setPalette(palette);

    const QString qss = QStringLiteral(R"QSS(
QMainWindow, QDialog, QWidget {
    background-color: #1B1D21;
    color: #E6E8EC;
    font-family: "Segoe UI", Tahoma, sans-serif;
    font-size: 12px;
}

QDockWidget {
    color: #E6E8EC;
}

QDockWidget::title {
    background-color: #23262B;
    border: 1px solid #3E434C;
    padding: 4px 8px;
    font-weight: 600;
    color: #CFD4DC;
}

QToolBar {
    background-color: #202328;
    border-bottom: 1px solid #3E434C;
    spacing: 4px;
    padding: 3px 6px;
}

QToolBar::separator {
    background-color: #3E434C;
    width: 1px;
    margin: 3px 4px;
}

QStatusBar {
    background-color: #202328;
    border-top: 1px solid #3E434C;
    color: #949BA6;
}

QWidget#failsafeBanner {
    background-color: #202328;
    border-bottom: 1px solid #3E434C;
}

QFrame[card="true"] {
    background-color: #23262B;
    border: 1px solid #3E434C;
    border-radius: 1px;
}

QLabel {
    background-color: transparent;
    color: #E6E8EC;
}

QLabel[muted="true"] {
    color: #949BA6;
    font-size: 11px;
}

QLabel[tabular="true"] {
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-weight: 600;
}

QLabel[badge="success"] {
    background-color: #1A3324;
    border: 1px solid #3FB950;
    border-radius: 1px;
    color: #C6F6D5;
    padding: 2px 6px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 11px;
    font-weight: 700;
}

QLabel[badge="warning"] {
    background-color: #382B12;
    border: 1px solid #D29922;
    border-radius: 1px;
    color: #FDE68A;
    padding: 2px 6px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 11px;
    font-weight: 700;
}

QLabel[badge="danger"] {
    background-color: #3D1A1A;
    border: 1px solid #F85149;
    border-radius: 1px;
    color: #FECACA;
    padding: 2px 6px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 11px;
    font-weight: 700;
}

QLabel[badge="info"] {
    background-color: #1B2A3B;
    border: 1px solid #58A6FF;
    border-radius: 1px;
    color: #DBEAFE;
    padding: 2px 6px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 11px;
    font-weight: 700;
}

QLabel[badge="muted"] {
    background-color: #23262B;
    border: 1px solid #3E434C;
    border-radius: 1px;
    color: #949BA6;
    padding: 2px 6px;
    font-family: "Cascadia Mono", "Consolas", monospace;
    font-size: 11px;
    font-weight: 600;
}

QPushButton {
    background-color: #2C3036;
    color: #E6E8EC;
    border: 1px solid #4A505B;
    border-radius: 1px;
    padding: 3px 9px;
    font-weight: 600;
}

QPushButton:hover {
    background-color: #373C44;
    border-color: #6B7380;
}

QPushButton:pressed {
    background-color: #22252A;
}

QPushButton:checked {
    background-color: #264F78;
    border-color: #58A6FF;
    color: #FFFFFF;
}

QPushButton:disabled {
    color: #6E7681;
    border-color: #31353D;
    background-color: #202328;
}

QPushButton[role="primary"] {
    background-color: #264F78;
    border: 1px solid #4D8AC8;
    color: #FFFFFF;
    font-weight: 700;
}

QPushButton[role="primary"]:hover {
    background-color: #2E5F8F;
    border-color: #58A6FF;
}

QPushButton[role="warning"] {
    background-color: #2C3036;
    border: 1px solid #4A505B;
    color: #E6E8EC;
}

QPushButton[role="warning"]:hover {
    background-color: #373C44;
    border-color: #6B7380;
}

QPushButton[role="danger"] {
    background-color: #2C3036;
    border: 1px solid #4A505B;
    color: #E6E8EC;
}

QPushButton[role="danger"]:hover {
    background-color: #373C44;
    border-color: #6B7380;
}

QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {
    background-color: #1A1C20;
    color: #E6E8EC;
    border: 1px solid #3E434C;
    border-radius: 1px;
    padding: 3px 6px;
}

QComboBox:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {
    border-color: #58A6FF;
}

QComboBox::drop-down {
    border-left: 1px solid #3E434C;
    width: 18px;
}

QComboBox QAbstractItemView {
    background-color: #23262B;
    color: #E6E8EC;
    border: 1px solid #4A505B;
    selection-background-color: #2F4560;
    selection-color: #FFFFFF;
}

QGroupBox {
    background-color: #23262B;
    border: 1px solid #3E434C;
    border-radius: 1px;
    margin-top: 8px;
    padding-top: 8px;
    font-weight: 600;
    color: #CFD4DC;
}

QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 8px;
    padding: 0 4px;
    color: #B4BAC4;
}

QTabWidget::pane {
    border: 1px solid #3E434C;
    background-color: #1B1D21;
}

QTabBar::tab {
    background-color: #23262B;
    color: #949BA6;
    border: 1px solid #3E434C;
    border-radius: 0px;
    padding: 4px 10px;
    margin-right: 1px;
}

QTabBar::tab:hover {
    color: #E6E8EC;
}

QTabBar::tab:selected {
    background-color: #1B1D21;
    color: #FFFFFF;
    border-top: 2px solid #58A6FF;
    font-weight: 600;
}

QTableView, QPlainTextEdit {
    background-color: #1E2025;
    alternate-background-color: #23262B;
    color: #E6E8EC;
    border: 1px solid #3E434C;
    gridline-color: #32363E;
    selection-background-color: #2F4560;
    selection-color: #FFFFFF;
}

QHeaderView::section {
    background-color: #262930;
    color: #B4BAC4;
    border: 1px solid #3E434C;
    padding: 3px 6px;
    font-weight: 600;
}

QProgressBar {
    background-color: #1A1C20;
    border: 1px solid #3E434C;
    border-radius: 1px;
    color: #E6E8EC;
    text-align: center;
}

QProgressBar::chunk {
    background-color: #3FB950;
}

QCheckBox, QRadioButton {
    color: #E6E8EC;
    spacing: 5px;
}

QCheckBox::indicator, QRadioButton::indicator {
    width: 13px;
    height: 13px;
    border: 1px solid #565D6A;
    background-color: #1A1C20;
}

QCheckBox::indicator {
    border-radius: 1px;
}

QRadioButton::indicator {
    border-radius: 7px;
}

QCheckBox::indicator:checked, QRadioButton::indicator:checked {
    background-color: #264F78;
    border-color: #58A6FF;
}

QScrollBar:vertical, QScrollBar:horizontal {
    background: #1B1D21;
    border: none;
    width: 7px;
    height: 7px;
}

QScrollBar::handle:vertical, QScrollBar::handle:horizontal {
    background: #424852;
    border-radius: 0px;
    min-height: 20px;
    min-width: 20px;
}

QScrollBar::handle:vertical:hover, QScrollBar::handle:horizontal:hover {
    background: #6B7380;
}

QScrollBar::add-line, QScrollBar::sub-line {
    width: 0px;
    height: 0px;
}
)QSS");

    app.setStyleSheet(qss);
}

} // namespace sar::gcs
