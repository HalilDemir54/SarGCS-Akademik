#include "vlm/vlm_utils.hpp"

#include <algorithm>
#include <cmath>

#include <QBuffer>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRect>

namespace sar::gcs {

namespace {

QString normalizeChoice(const QString& raw, const QStringList& allowed) {
    const QString lowered = raw.trimmed().toLower();
    for (const QString& item : allowed) {
        if (lowered == item) {
            return item;
        }
    }
    return QStringLiteral("belirsiz");
}

QString normalizeTriage(const QString& raw) {
    QString lowered = raw.trimmed().toLower();
    lowered.replace(QStringLiteral("ı"), QStringLiteral("i"));
    lowered.replace(QStringLiteral("ş"), QStringLiteral("s"));
    lowered.replace(QStringLiteral("İ"), QStringLiteral("i"));
    if (lowered == QStringLiteral("kirmizi") || lowered == QStringLiteral("acil") ||
        lowered == QStringLiteral("red")) {
        return QStringLiteral("kirmizi");
    }
    if (lowered == QStringLiteral("sari") || lowered == QStringLiteral("geciktirilebilir") ||
        lowered == QStringLiteral("yellow")) {
        return QStringLiteral("sari");
    }
    if (lowered == QStringLiteral("yesil") || lowered == QStringLiteral("bekleyebilir") ||
        lowered == QStringLiteral("green")) {
        return QStringLiteral("yesil");
    }
    return QStringLiteral("belirsiz");
}

QString deriveFallbackTriage(const sar::msg::VlmAssessment& a) {
    if (a.gorunur_yaralanma == "var" ||
        ((a.pozisyon == "yat\xC4\xB1yor" || a.pozisyon == "yatiyor") &&
         a.hareket_ipucu == "yok")) {
        return QStringLiteral("kirmizi");
    }
    if (a.pozisyon == "ayakta" && a.gorunur_yaralanma == "yok" &&
        a.hareket_ipucu != "yok") {
        return QStringLiteral("yesil");
    }
    return QStringLiteral("sari");
}

QString stripMarkdownCodeFence(QString text) {
    text = text.trimmed();
    if (text.startsWith(QStringLiteral("```"))) {
        const int first_nl = text.indexOf(QLatin1Char('\n'));
        if (first_nl >= 0) {
            text = text.mid(first_nl + 1);
        }
        if (text.endsWith(QStringLiteral("```"))) {
            text.chop(3);
        }
        text = text.trimmed();
    }
    // Extract first {...} block if extra prose surrounds JSON
    const int first_brace = text.indexOf(QLatin1Char('{'));
    const int last_brace = text.lastIndexOf(QLatin1Char('}'));
    if (first_brace >= 0 && last_brace > first_brace) {
        text = text.mid(first_brace, last_brace - first_brace + 1);
    }
    return text.trimmed();
}

} // namespace

VlmConfig discoverVlmConfig(const QStringList& search_roots) {
    VlmConfig cfg;

    const QStringList server_rel_paths = {
        QStringLiteral("runtime/llama/llama-server.exe"),
        QStringLiteral("runtime/llama/llama-server"),
        QStringLiteral("gcs_cpp/third_party/llama/llama-server.exe"),
        QStringLiteral("third_party/llama/llama-server.exe"),
    };

    const QStringList model_dir_rel_paths = {
        QStringLiteral("models/gemma4-e4b"),
        QStringLiteral("models/gemma-4-e4b"),
    };

    for (const QString& root : search_roots) {
        if (root.isEmpty()) {
            continue;
        }
        const QDir root_dir(root);
        if (!root_dir.exists()) {
            continue;
        }

        if (cfg.server_binary_path.isEmpty()) {
            for (const QString& rel : server_rel_paths) {
                const QFileInfo fi(root_dir.filePath(rel));
                if (fi.exists() && fi.isFile()) {
                    cfg.server_binary_path = fi.canonicalFilePath();
                    break;
                }
            }
        }

        if (cfg.model_path.isEmpty() || cfg.mmproj_path.isEmpty()) {
            for (const QString& rel_dir : model_dir_rel_paths) {
                const QDir mdir(root_dir.filePath(rel_dir));
                if (!mdir.exists()) {
                    continue;
                }
                const QFileInfoList ggufs =
                    mdir.entryInfoList({QStringLiteral("*.gguf")}, QDir::Files, QDir::Name);
                for (const QFileInfo& fi : ggufs) {
                    const QString lower = fi.fileName().toLower();
                    if (lower.contains(QStringLiteral("mmproj"))) {
                        if (cfg.mmproj_path.isEmpty()) {
                            cfg.mmproj_path = fi.canonicalFilePath();
                        }
                    } else if (cfg.model_path.isEmpty()) {
                        cfg.model_path = fi.canonicalFilePath();
                    }
                }
            }
        }
    }

    return cfg;
}

std::optional<QByteArray> cropRoiToJpeg(
    const QByteArray& full_jpeg_bytes,
    const sar::geo::NormalizedBbox& bbox_norm,
    double margin_ratio,
    int max_dim_px,
    int jpeg_quality) {
    if (full_jpeg_bytes.isEmpty()) {
        return std::nullopt;
    }

    QImage img;
    if (!img.loadFromData(full_jpeg_bytes)) {
        return std::nullopt;
    }

    const int img_w = img.width();
    const int img_h = img.height();
    if (img_w <= 0 || img_h <= 0) {
        return std::nullopt;
    }

    QImage cropped = img;
    if (bbox_norm.w > 0.0 && bbox_norm.h > 0.0) {
        const double pad_w = bbox_norm.w * std::max(0.0, margin_ratio);
        const double pad_h = bbox_norm.h * std::max(0.0, margin_ratio);
        const double x0 = std::clamp(bbox_norm.x - pad_w, 0.0, 1.0);
        const double y0 = std::clamp(bbox_norm.y - pad_h, 0.0, 1.0);
        const double x1 = std::clamp(bbox_norm.x + bbox_norm.w + pad_w, 0.0, 1.0);
        const double y1 = std::clamp(bbox_norm.y + bbox_norm.h + pad_h, 0.0, 1.0);

        const int rx = static_cast<int>(std::floor(x0 * img_w));
        const int ry = static_cast<int>(std::floor(y0 * img_h));
        const int rw = std::max(1, static_cast<int>(std::ceil((x1 - x0) * img_w)));
        const int rh = std::max(1, static_cast<int>(std::ceil((y1 - y0) * img_h)));
        const QRect rect = QRect(rx, ry, rw, rh).intersected(QRect(0, 0, img_w, img_h));
        if (rect.width() >= 8 && rect.height() >= 8) {
            cropped = img.copy(rect);
        }
    }

    if (max_dim_px > 0 && (cropped.width() > max_dim_px || cropped.height() > max_dim_px)) {
        cropped = cropped.scaled(max_dim_px, max_dim_px, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    }

    QByteArray out;
    QBuffer buf(&out);
    if (!buf.open(QIODevice::WriteOnly)) {
        return std::nullopt;
    }
    const int clamped_q = std::clamp(jpeg_quality, 50, 95);
    if (!cropped.save(&buf, "JPG", clamped_q)) {
        return std::nullopt;
    }
    return out;
}

QByteArray buildVlmChatRequestJson(
    const QByteArray& roi_jpeg_bytes,
    const QString& model_alias) {
    const QString data_uri = QStringLiteral("data:image/jpeg;base64,") +
                             QString::fromLatin1(roi_jpeg_bytes.toBase64());

    const QString system_prompt = QStringLiteral(
        "Sen bir arama-kurtarma (SAR) IHA karar destek asistanisin. "
        "Tibbi tani KOYMA. Yalnizca goruntude gozlemlenebilen nesnel durum betimlemesi, "
        "risk analizi ve 3 renkli on triyaj sinifini asagidaki kesin JSON formatinda dondur, baska aciklama yazma.\n"
        "Triyaj kurallari: kirmizi=ACIL (gorunur ciddi yaralanma veya tehlikeli/enkaz ortamda hareketsiz yatiyor), "
        "sari=GECIKTIRILEBILIR (oturuyor/yerde ama hareket ipucu var, orta riskli cevre veya yaralanma belirsiz), "
        "yesil=BEKLEYEBILIR (ayakta, hareketli, gorunur yaralanma yok ve cevre guvenli).\n"
        "{"
        "\"pozisyon\":\"yatiyor|oturuyor|ayakta|belirsiz\","
        "\"hareket_ipucu\":\"var|yok|belirsiz\","
        "\"gorunur_yaralanma\":\"var|yok|belirsiz\","
        "\"yaralanma_notu\":\"kisa gozlem veya bos\","
        "\"cevre_enkaz\":\"kisa cevre betimlemesi (moloz, su, bitki, yol vb.)\","
        "\"triyaj\":\"kirmizi|sari|yesil\","
        "\"risk_analizi\":\"kisa risk analizi ve oncelik gerekcesi\","
        "\"ozet\":\"tek cumlelik nesnel durum ozeti\""
        "}");

    QJsonObject sys_msg;
    sys_msg[QStringLiteral("role")] = QStringLiteral("system");
    sys_msg[QStringLiteral("content")] = system_prompt;

    QJsonObject text_part;
    text_part[QStringLiteral("type")] = QStringLiteral("text");
    text_part[QStringLiteral("text")] =
        QStringLiteral("Bu IHA goruntusundeki kisinin durumunu istenen JSON semasiyla betimle.");

    QJsonObject img_url_obj;
    img_url_obj[QStringLiteral("url")] = data_uri;

    QJsonObject img_part;
    img_part[QStringLiteral("type")] = QStringLiteral("image_url");
    img_part[QStringLiteral("image_url")] = img_url_obj;

    QJsonArray user_content;
    user_content.append(text_part);
    user_content.append(img_part);

    QJsonObject user_msg;
    user_msg[QStringLiteral("role")] = QStringLiteral("user");
    user_msg[QStringLiteral("content")] = user_content;

    QJsonArray messages;
    messages.append(sys_msg);
    messages.append(user_msg);

    QJsonObject response_format;
    response_format[QStringLiteral("type")] = QStringLiteral("json_object");

    QJsonObject root;
    root[QStringLiteral("model")] = model_alias;
    root[QStringLiteral("messages")] = messages;
    root[QStringLiteral("temperature")] = 0.1;
    root[QStringLiteral("max_tokens")] = 320;
    root[QStringLiteral("response_format")] = response_format;

    return QJsonDocument(root).toJson(QJsonDocument::Compact);
}

std::optional<sar::msg::VlmAssessment> parseVlmChatResponse(
    const QByteArray& http_body,
    QString* error_out) {
    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(http_body, &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        if (error_out) {
            *error_out = QStringLiteral("VLM HTTP yanıtı geçerli JSON değil: ") + err.errorString();
        }
        return std::nullopt;
    }

    const QJsonObject root = doc.object();
    QJsonObject payload_obj;

    if (root.contains(QStringLiteral("choices")) && root.value(QStringLiteral("choices")).isArray()) {
        const QJsonArray choices = root.value(QStringLiteral("choices")).toArray();
        if (choices.isEmpty() || !choices.first().isObject()) {
            if (error_out) {
                *error_out = QStringLiteral("VLM choices dizisi boş");
            }
            return std::nullopt;
        }
        const QJsonObject msg = choices.first().toObject().value(QStringLiteral("message")).toObject();
        const QString content = stripMarkdownCodeFence(msg.value(QStringLiteral("content")).toString());
        QJsonParseError inner_err{};
        const QJsonDocument inner_doc = QJsonDocument::fromJson(content.toUtf8(), &inner_err);
        if (inner_err.error != QJsonParseError::NoError || !inner_doc.isObject()) {
            if (error_out) {
                *error_out = QStringLiteral("VLM içerik JSON ayrıştırılamadı: ") + inner_err.errorString();
            }
            return std::nullopt;
        }
        payload_obj = inner_doc.object();
    } else if (root.contains(QStringLiteral("pozisyon")) || root.contains(QStringLiteral("ozet"))) {
        payload_obj = root;
    } else {
        if (error_out) {
            *error_out = QStringLiteral("VLM yanıtında beklenen choices/assessment alanı yok");
        }
        return std::nullopt;
    }

    sar::msg::VlmAssessment out;
    out.pozisyon = normalizeChoice(
                       payload_obj.value(QStringLiteral("pozisyon")).toString(),
                       {QStringLiteral("yatıyor"), QStringLiteral("yatiyor"),
                        QStringLiteral("oturuyor"), QStringLiteral("ayakta"),
                        QStringLiteral("belirsiz")})
                       .toStdString();
    if (out.pozisyon == "yatiyor") {
        out.pozisyon = "yatıyor";
    }
    out.hareket_ipucu = normalizeChoice(
                            payload_obj.value(QStringLiteral("hareket_ipucu")).toString(),
                            {QStringLiteral("var"), QStringLiteral("yok"), QStringLiteral("belirsiz")})
                            .toStdString();
    out.gorunur_yaralanma = normalizeChoice(
                                payload_obj.value(QStringLiteral("gorunur_yaralanma")).toString(),
                                {QStringLiteral("var"), QStringLiteral("yok"), QStringLiteral("belirsiz")})
                                .toStdString();
    out.yaralanma_notu = payload_obj.value(QStringLiteral("yaralanma_notu")).toString().trimmed().toStdString();
    out.cevre_enkaz = payload_obj.value(QStringLiteral("cevre_enkaz")).toString().trimmed().toStdString();
    out.ozet = payload_obj.value(QStringLiteral("ozet")).toString().trimmed().toStdString();
    const QString norm_triage = normalizeTriage(payload_obj.value(QStringLiteral("triyaj")).toString());
    if (norm_triage == QStringLiteral("belirsiz")) {
        out.triyaj = deriveFallbackTriage(out).toStdString();
    } else {
        out.triyaj = norm_triage.toStdString();
    }
    out.risk_analizi = payload_obj.value(QStringLiteral("risk_analizi")).toString().trimmed().toStdString();
    out.tibbi_tani_degildir = true;
    return out;
}

} // namespace sar::gcs
