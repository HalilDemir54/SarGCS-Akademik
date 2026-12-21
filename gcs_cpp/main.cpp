#include <QApplication>
#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QTimer>

#include "ui/main_window.hpp"
#include "ui/theme.hpp"

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    QApplication::setApplicationVersion(QStringLiteral("0.1.0"));

    sar::gcs::applyCockpitTheme(app);

    QCommandLineParser parser;
    parser.setApplicationDescription(QStringLiteral("SAR İHA Yer Kontrol İstasyonu"));
    parser.addHelpOption();
    parser.addVersionOption();

    QCommandLineOption data_dir_opt(
        QStringLiteral("data-dir"),
        QStringLiteral("Harita önbelleği ve oturum veritabanı için kök veri dizini."),
        QStringLiteral("dir"));
    QCommandLineOption smoke_exit_opt(
        QStringLiteral("smoke-exit"),
        QStringLiteral("Pencereyi başlatıp ilk olay döngüsü turunda temiz çıkış yap."));
    QCommandLineOption screenshot_opt(
        QStringLiteral("screenshot"),
        QStringLiteral("Başlatılan ana pencerenin ekran görüntüsünü PNG olarak kaydet."),
        QStringLiteral("path"));

    parser.addOption(data_dir_opt);
    parser.addOption(smoke_exit_opt);
    parser.addOption(screenshot_opt);
    parser.process(app);

    const QString screenshot_path = parser.value(screenshot_opt).trimmed();
    const bool ephemeral_run = parser.isSet(smoke_exit_opt) || !screenshot_path.isEmpty();
    if (!ephemeral_run) {
        QApplication::setOrganizationName(QStringLiteral("SarGcsProject"));
        QApplication::setApplicationName(QStringLiteral("SarGcs"));
    }

    sar::gcs::MainWindow window(parser.value(data_dir_opt));
    if (!screenshot_path.isEmpty()) {
        window.resize(1280, 720);
    }
    window.show();

    if (!screenshot_path.isEmpty()) {
        QTimer::singleShot(30, &app, [&window, &app, screenshot_path, smoke = parser.isSet(smoke_exit_opt)]() {
            window.resize(1280, 720);
            window.grab().save(screenshot_path);
            if (smoke) {
                app.quit();
            }
        });
    } else if (parser.isSet(smoke_exit_opt)) {
        QTimer::singleShot(0, &app, &QCoreApplication::quit);
    }

    return app.exec();
}
