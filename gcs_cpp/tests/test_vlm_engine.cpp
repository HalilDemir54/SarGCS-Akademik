#include <gtest/gtest.h>

#include <QBuffer>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QImage>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSignalSpy>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QTest>

#include "vlm/vlm_supervisor.hpp"
#include "vlm/vlm_utils.hpp"
#include "vlm/vlm_worker.hpp"

using namespace sar::gcs;

namespace {

QByteArray makeTestJpeg(int w = 640, int h = 360) {
    QImage img(w, h, QImage::Format_RGB888);
    img.fill(Qt::darkGray);
    QByteArray bytes;
    QBuffer buf(&bytes);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "JPG", 85);
    return bytes;
}

class MockLlamaHttpServer final : public QObject {
public:
    explicit MockLlamaHttpServer(QObject* parent = nullptr)
        : QObject(parent), server_(new QTcpServer(this)) {
        connect(server_, &QTcpServer::newConnection, this, [this]() {
            while (server_->hasPendingConnections()) {
                QTcpSocket* sock = server_->nextPendingConnection();
                connect(sock, &QTcpSocket::readyRead, this, [this, sock]() {
                    buffers_[sock].append(sock->readAll());
                    const QByteArray& buf = buffers_[sock];
                    const int hdr_end = buf.indexOf("\r\n\r\n");
                    if (hdr_end < 0) {
                        return;
                    }
                    // Parse Content-Length to wait for full POST body
                    int content_len = 0;
                    const QList<QByteArray> lines = buf.left(hdr_end).split('\n');
                    for (const QByteArray& ln : lines) {
                        if (ln.toLower().startsWith("content-length:")) {
                            content_len = ln.mid(15).trimmed().toInt();
                        }
                    }
                    if (buf.size() < hdr_end + 4 + content_len) {
                        return;
                    }
                    ++request_count_;
                    last_body_ = buf.mid(hdr_end + 4, content_len);
                    buffers_.remove(sock);

                    const QByteArray resp =
                        QStringLiteral("HTTP/1.1 %1 OK\r\nContent-Type: application/json\r\nContent-Length: %2\r\nConnection: close\r\n\r\n")
                            .arg(status_code_)
                            .arg(response_body_.size())
                            .toUtf8() +
                        response_body_;
                    sock->write(resp);
                    sock->flush();
                    sock->disconnectFromHost();
                });
            }
        });
    }

    bool start() { return server_->listen(QHostAddress::LocalHost, 0); }
    QUrl chatUrl() const {
        return QUrl(QStringLiteral("http://127.0.0.1:%1/v1/chat/completions")
                        .arg(server_->serverPort()));
    }
    void setResponse(int code, const QByteArray& body) {
        status_code_ = code;
        response_body_ = body;
    }
    int requestCount() const { return request_count_; }
    QByteArray lastBody() const { return last_body_; }

private:
    QTcpServer* server_{nullptr};
    QHash<QTcpSocket*, QByteArray> buffers_;
    int status_code_{200};
    QByteArray response_body_;
    int request_count_{0};
    QByteArray last_body_;
};

} // namespace

TEST(VlmEngineTest, CropRoiScalesAndClampsBounds) {
    const QByteArray full = makeTestJpeg(1280, 720);
    const sar::geo::NormalizedBbox bbox{0.40, 0.30, 0.20, 0.30};
    const auto roi = cropRoiToJpeg(full, bbox, 0.40, 384);
    ASSERT_TRUE(roi.has_value());

    QImage out;
    ASSERT_TRUE(out.loadFromData(*roi));
    EXPECT_LE(out.width(), 384);
    EXPECT_LE(out.height(), 384);
    EXPECT_GT(out.width(), 32);
    EXPECT_GT(out.height(), 32);
}

TEST(VlmEngineTest, CropRoiRejectsInvalidBytesSafely) {
    const auto roi = cropRoiToJpeg(QByteArray("not-a-jpeg"), {0.1, 0.1, 0.2, 0.2});
    EXPECT_FALSE(roi.has_value());
}

TEST(VlmEngineTest, ParseVlmResponseHandlesMarkdownFenceAndEnforcesDisclaimer) {
    const QByteArray raw = R"({
        "choices": [{
            "message": {
                "content": "```json\n{\"pozisyon\":\"yatiyor\",\"hareket_ipucu\":\"yok\",\"gorunur_yaralanma\":\"belirsiz\",\"yaralanma_notu\":\"net degil\",\"cevre_enkaz\":\"beton moloz\",\"ozet\":\"Kisi yerde hareketsiz gorunuyor.\"}\n```"
            }
        }]
    })";
    QString err;
    const auto parsed = parseVlmChatResponse(raw, &err);
    ASSERT_TRUE(parsed.has_value()) << err.toStdString();
    EXPECT_EQ(parsed->pozisyon, "yatıyor");
    EXPECT_EQ(parsed->hareket_ipucu, "yok");
    EXPECT_EQ(parsed->gorunur_yaralanma, "belirsiz");
    EXPECT_EQ(parsed->cevre_enkaz, "beton moloz");
    EXPECT_TRUE(parsed->tibbi_tani_degildir);
}

TEST(VlmEngineTest, ParseVlmResponseNormalizesUnknownEnumToBelirsiz) {
    const QByteArray raw = R"({
        "pozisyon": "ucuyor",
        "hareket_ipucu": "bilinmiyor",
        "gorunur_yaralanma": "hayir",
        "cevre_enkaz": "acik alan",
        "ozet": "Test"
    })";
    const auto parsed = parseVlmChatResponse(raw);
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed->pozisyon, "belirsiz");
    EXPECT_EQ(parsed->hareket_ipucu, "belirsiz");
    EXPECT_EQ(parsed->gorunur_yaralanma, "belirsiz");
    EXPECT_TRUE(parsed->tibbi_tani_degildir);
}

TEST(VlmEngineTest, SupervisorEntersUnavailableCleanlyWhenModelMissing) {
    QTemporaryDir tmp;
    ASSERT_TRUE(tmp.isValid());
    const VlmConfig cfg = discoverVlmConfig({tmp.path()});
    EXPECT_TRUE(cfg.server_binary_path.isEmpty());
    EXPECT_TRUE(cfg.model_path.isEmpty());

    VlmSupervisor sup;
    sup.setConfig(cfg);
    sup.start();
    EXPECT_EQ(sup.state(), VlmServerState::Unavailable);
    EXPECT_FALSE(sup.isReady());
}

TEST(VlmEngineTest, WorkerCompletesAsyncJobAgainstMockLlamaServer) {
    MockLlamaHttpServer mock;
    ASSERT_TRUE(mock.start());
    mock.setResponse(200, R"({
        "choices": [{
            "message": {
                "content": "{\"pozisyon\":\"oturuyor\",\"hareket_ipucu\":\"var\",\"gorunur_yaralanma\":\"yok\",\"yaralanma_notu\":\"\",\"cevre_enkaz\":\"yol kenari\",\"ozet\":\"Kisi oturur pozisyonda kolunu kaldiriyor.\"}"
            }
        }]
    })");

    VlmWorker worker;
    worker.setEndpoint(mock.chatUrl());
    worker.setEnabled(true);
    worker.setTimeoutMs(5000);

    QSignalSpy finished_spy(&worker, &VlmWorker::jobFinished);
    VlmRequest req;
    req.target_id = 7;
    req.event_uuid = QStringLiteral("uuid-vlm-1");
    req.full_jpeg_bytes = makeTestJpeg(640, 360);
    req.bbox_norm = {0.25, 0.25, 0.30, 0.40};
    worker.enqueue(req);

    ASSERT_TRUE(finished_spy.wait(4000));
    ASSERT_EQ(finished_spy.count(), 1);
    const auto res = finished_spy.at(0).at(0).value<VlmJobResult>();
    EXPECT_TRUE(res.success) << res.error_message.toStdString();
    EXPECT_EQ(res.target_id, 7u);
    EXPECT_EQ(res.assessment.pozisyon, "oturuyor");
    EXPECT_EQ(res.assessment.hareket_ipucu, "var");
    EXPECT_EQ(res.assessment.gorunur_yaralanma, "yok");
    EXPECT_TRUE(res.assessment.tibbi_tani_degildir);
    EXPECT_EQ(mock.requestCount(), 1);
}

TEST(VlmEngineTest, WorkerHandlesHttp500GracefullyPlanB) {
    MockLlamaHttpServer mock;
    ASSERT_TRUE(mock.start());
    mock.setResponse(500, R"({"error":"out of memory"})");

    VlmWorker worker;
    worker.setEndpoint(mock.chatUrl());
    worker.setEnabled(true);

    QSignalSpy finished_spy(&worker, &VlmWorker::jobFinished);
    VlmRequest req;
    req.target_id = 9;
    req.event_uuid = QStringLiteral("uuid-vlm-err");
    req.full_jpeg_bytes = makeTestJpeg(320, 240);
    req.bbox_norm = {0.1, 0.1, 0.5, 0.5};
    worker.enqueue(req);

    ASSERT_TRUE(finished_spy.wait(4000));
    ASSERT_EQ(finished_spy.count(), 1);
    const auto res = finished_spy.at(0).at(0).value<VlmJobResult>();
    EXPECT_FALSE(res.success);
    EXPECT_FALSE(res.error_message.isEmpty());
}

TEST(VlmEngineTest, ParseVlmResponseHandlesThreeColorTriageAndFallback) {
    // 1. Explicit Turkish diacritics triage + risk_analizi
    const QByteArray raw_red = R"({
        "pozisyon": "yatiyor",
        "hareket_ipucu": "yok",
        "gorunur_yaralanma": "var",
        "yaralanma_notu": "bacak cevresinde iz",
        "cevre_enkaz": "beton moloz",
        "triyaj": "Kırmızı",
        "risk_analizi": "Enkaz altinda hareketsiz, yuksek oncelik.",
        "ozet": "Acil ekip yonlendirilmeli."
    })";
    const auto red = parseVlmChatResponse(raw_red);
    ASSERT_TRUE(red.has_value());
    EXPECT_EQ(red->triyaj, "kirmizi");
    EXPECT_EQ(red->risk_analizi, "Enkaz altinda hareketsiz, yuksek oncelik.");

    // 2. Missing triage -> deterministic fallback from posture/movement/injury
    const QByteArray raw_yellow_fb = R"({
        "pozisyon": "oturuyor",
        "hareket_ipucu": "var",
        "gorunur_yaralanma": "belirsiz",
        "cevre_enkaz": "acik alan",
        "ozet": "Oturuyor."
    })";
    const auto yellow = parseVlmChatResponse(raw_yellow_fb);
    ASSERT_TRUE(yellow.has_value());
    EXPECT_EQ(yellow->triyaj, "sari");

    const QByteArray raw_green_fb = R"({
        "pozisyon": "ayakta",
        "hareket_ipucu": "var",
        "gorunur_yaralanma": "yok",
        "cevre_enkaz": "yol kenari",
        "ozet": "Ayakta yuruyor."
    })";
    const auto green = parseVlmChatResponse(raw_green_fb);
    ASSERT_TRUE(green.has_value());
    EXPECT_EQ(green->triyaj, "yesil");

    const QByteArray raw_red_fb = R"({
        "pozisyon": "yatiyor",
        "hareket_ipucu": "yok",
        "gorunur_yaralanma": "belirsiz",
        "cevre_enkaz": "moloz",
        "ozet": "Hareketsiz."
    })";
    const auto red_fb = parseVlmChatResponse(raw_red_fb);
    ASSERT_TRUE(red_fb.has_value());
    EXPECT_EQ(red_fb->triyaj, "kirmizi");
}
