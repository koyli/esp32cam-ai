#include "web_auth.h"

#include <Preferences.h>
#include <esp_random.h>
#include <mbedtls/base64.h>
#include <mbedtls/pkcs5.h>

namespace {
const char*        kNvsSpace = "webauth";
constexpr size_t   kSaltLen  = 16;
constexpr size_t   kHashLen  = 32;
constexpr unsigned kRounds   = 2000;  // a few hundred ms on the ESP32: slows guessing a copied hash

bool hash(const String& pass, const uint8_t* salt, uint8_t* out) {
    return mbedtls_pkcs5_pbkdf2_hmac_ext(MBEDTLS_MD_SHA256, (const unsigned char*)pass.c_str(), pass.length(),
                                         salt, kSaltLen, kRounds, kHashLen, out) == 0;
}

bool load(uint8_t* salt, uint8_t* stored) {
    Preferences p;
    if (!p.begin(kNvsSpace, true)) return false;
    bool ok = p.getBytes("salt", salt, kSaltLen) == kSaltLen && p.getBytes("hash", stored, kHashLen) == kHashLen;
    p.end();
    return ok;
}
}  // namespace

bool webAuthSet() {
    uint8_t salt[kSaltLen], stored[kHashLen];
    return load(salt, stored);
}

bool webAuthCheck(const String& pass) {
    uint8_t salt[kSaltLen], stored[kHashLen], got[kHashLen];
    bool ok = load(salt, stored) && pass.length() && hash(pass, salt, got);
    uint8_t diff = 0;  // compared in constant time
    if (ok)
        for (size_t i = 0; i < kHashLen; i++) diff |= got[i] ^ stored[i];
    if (!ok || diff) {
        Serial.println("web: wrong password");
        delay(1000);  // slows guessing
        return false;
    }
    return true;
}

bool webAuthCheckBasic(const String& header_value) {
    String v = header_value;
    v.trim();
    if (!v.substring(0, 6).equalsIgnoreCase("Basic ")) return false;
    String b64 = v.substring(6);
    b64.trim();
    unsigned char dec[160];
    size_t n = 0;
    if (mbedtls_base64_decode(dec, sizeof(dec) - 1, &n, (const unsigned char*)b64.c_str(), b64.length()) != 0)
        return false;
    dec[n] = 0;
    const char* colon = strchr((const char*)dec, ':');
    return colon && webAuthCheck(String(colon + 1));
}

bool webAuthSetPassword(const String& pass) {
    if (pass.length() < kWebPassMin || pass.length() > kWebPassMax) return false;
    uint8_t salt[kSaltLen], h[kHashLen];
    esp_fill_random(salt, sizeof(salt));
    if (!hash(pass, salt, h)) return false;
    Preferences p;
    if (!p.begin(kNvsSpace, false)) return false;
    bool ok = p.putBytes("salt", salt, kSaltLen) == kSaltLen && p.putBytes("hash", h, kHashLen) == kHashLen;
    p.end();
    Serial.println(ok ? "web: password set" : "web: couldn't save the password");
    return ok;
}

void webAuthClear() {
    Preferences p;
    if (p.begin(kNvsSpace, false)) {
        p.clear();
        p.end();
    }
    Serial.println("web: password cleared");
}
