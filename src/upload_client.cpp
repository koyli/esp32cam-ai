#include "upload_client.h"
#include "wifi_setup.h"
#include "camera_name.h"
#include "config.h"
#include "ca_certs.h"
#include "clip_source.h"

#include <WiFiClientSecure.h>
#include <SD_MMC.h>

UploadResult uploadFile(const char* sd_path, const char* kind) {
    FileClipSource f(SD_MMC.open(sd_path, FILE_READ));
    if (!f.ok()) {
        Serial.printf("upload: cannot open %s\n", sd_path);
        return UploadResult::Failed;
    }
    const char* filename = strrchr(sd_path, '/');
    return uploadClip(f, filename ? filename + 1 : sd_path, kind);
}

UploadResult uploadClip(ClipSource& f, const char* filename, const char* kind) {
    const size_t file_size = f.size();

    Serial.printf("upload: %s (%u bytes)\n", filename, (unsigned)file_size);

    WiFiClientSecure tls;
    configureTls(tls, UPLOAD_CA_CERT);
    tls.setTimeout(20000);
    tls.setHandshakeTimeout(20);  // seconds; the 120 s default would stop motion detection for too long
    if (!tls.connect(UPLOAD_HOST, UPLOAD_PORT)) {
        Serial.println("upload: TLS connect failed");
        return UploadResult::Failed;
    }

    tls.printf("POST /upload HTTP/1.0\r\n");
    tls.printf("Host: %s\r\n", UPLOAD_HOST);
    tls.printf("Content-Type: application/octet-stream\r\n");
    tls.printf("Content-Length: %u\r\n", (unsigned)file_size);
    tls.printf("X-Upload-Token: %s\r\n", UPLOAD_TOKEN);
    if (kind) tls.printf("X-Upload-Kind: %s\r\n", kind);
    if (cameraName().length()) tls.printf("X-Camera-Name: %s\r\n", cameraName().c_str());
    tls.printf("X-Filename: %s\r\n\r\n", filename);

    auto* buf = (uint8_t*)malloc(2048);
    if (!buf) { tls.stop(); return UploadResult::Failed; }

    size_t sent = 0;
    // 60 s plus 50 ms per KB (20 KB/s): the old fixed 90 s was sized for clips.
    uint32_t deadline = millis() + 60000 + file_size / 20;
    while (sent < file_size && millis() < deadline) {
        size_t n = f.readAt(sent, buf, min((size_t)2048, file_size - sent));
        if (!n) break;
        size_t w = tls.write(buf, n);
        sent += w;
        webPoll();  // pages answer during an upload (they're 3 KB at most)
        if (w != n) {
            Serial.printf("upload: write stalled at %u/%u\n", (unsigned)sent, (unsigned)file_size);
            break;
        }
    }
    free(buf);
    Serial.printf("upload: sent %u/%u bytes\n", (unsigned)sent, (unsigned)file_size);
    if (sent != file_size) {
        tls.stop();  // no reply is coming for a partial body
        return UploadResult::Failed;
    }

    uint32_t t0 = millis();
    while (!tls.available() && millis() - t0 < 15000) {
        webPoll();
        delay(10);
    }
    String status = tls.readStringUntil('\n');
    tls.stop();
    status.trim();
    Serial.printf("upload: response: %s\n", status.c_str());

    int code = status.length() >= 12 ? status.substring(9, 12).toInt() : 0;
    if (code == 200 || code == 201) return UploadResult::Ok;
    if (code == 400 || code == 413) return UploadResult::Rejected;  // bad name, too big
    return UploadResult::Failed;
}
