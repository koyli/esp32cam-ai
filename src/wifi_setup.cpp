#include "wifi_setup.h"
#include "config.h"
#include "ota.h"
#include "web_auth.h"
#include "camera_name.h"

#include <WiFi.h>
#include <esp_wifi.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <vector>
#include <utility>

#ifdef SETUP_AP_PASSWORD
static_assert(sizeof(SETUP_AP_PASSWORD) - 1 >= 8, "SETUP_AP_PASSWORD must be at least 8 characters (WPA2)");
#endif

static char        g_host[32];
static WiFiServer  g_server(80);
static bool        g_serverUp = false;
static bool        g_portal   = false;  // running the setup access point
static DNSServer   g_dns;
static String      g_wifiError;          // why the last connect failed
static String    (*g_statusJson)() = nullptr;
static bool      (*g_snap)(WiFiClient&) = nullptr;
static void      (*g_restart)() = nullptr;

// Networks heard in the last scan, strongest first, for the /wifi page.
struct SeenNet { char ssid[33]; int8_t rssi; uint8_t channel; bool ours; };
static constexpr int kMaxSeen = 12;
static SeenNet g_seen[kMaxSeen];
static int     g_nSeen = 0;

// ---------- saved networks ----------
struct Net { String ssid, pass; };
static std::vector<Net> g_nets;
static constexpr int   kMaxSaved = 5;
static const char*     kNvsSpace = "wifinets";

static void writeSaved(const std::vector<Net>& nets) {
    Preferences p;
    p.begin(kNvsSpace, false);
    p.clear();
    int n = 0;
    for (const Net& net : nets) {
        if (n >= kMaxSaved) break;
        char ks[4], kp[4];
        snprintf(ks, sizeof(ks), "s%d", n);
        snprintf(kp, sizeof(kp), "p%d", n);
        p.putString(ks, net.ssid);
        p.putString(kp, net.pass);
        n++;
    }
    p.putUChar("n", n);
    p.end();
}

// False if nothing has ever been saved (the namespace doesn't exist yet).
static bool readSaved(std::vector<Net>& out) {
    out.clear();
    Preferences p;
    if (!p.begin(kNvsSpace, true)) return false;
    int n = p.getUChar("n", 0);
    for (int i = 0; i < n && i < kMaxSaved; i++) {
        char ks[4], kp[4];
        snprintf(ks, sizeof(ks), "s%d", i);
        snprintf(kp, sizeof(kp), "p%d", i);
        String ssid = p.getString(ks, "");
        if (ssid.length()) out.push_back({ssid, p.getString(kp, "")});
    }
    p.end();
    return true;
}

static void saveNet(const String& ssid, const String& pass) {  // newest first; replaces an older entry
    std::vector<Net> nets;
    readSaved(nets);
    for (size_t i = 0; i < nets.size(); i++)
        if (nets[i].ssid == ssid) { nets.erase(nets.begin() + i); break; }
    nets.insert(nets.begin(), {ssid, pass});
    writeSaved(nets);
}

static void forgetNet(const String& ssid) {
    std::vector<Net> nets;
    readSaved(nets);
    for (size_t i = 0; i < nets.size(); i++)
        if (nets[i].ssid == ssid) { nets.erase(nets.begin() + i); break; }
    writeSaved(nets);
}

void wifiSetupBegin(const char* hostname) {
    strlcpy(g_host, hostname, sizeof(g_host));
    WiFi.setHostname(g_host);  // must precede the first WiFi.mode()

    if (!readSaved(g_nets)) {
        // First boot with saved networks: start from config.h's list. After this,
        // networks are managed on the board, and config.h's list is ignored.
        for (const WifiCred& c : WIFI_CREDS)
            if (c.ssid && c.ssid[0] && g_nets.size() < kMaxSaved) g_nets.push_back({c.ssid, c.pass ? c.pass : ""});
        writeSaved(g_nets);
        Serial.printf("wifi: imported %u network(s) from config.h into flash\n", (unsigned)g_nets.size());
    }
    Serial.printf("wifi: %u known network(s)\n", (unsigned)g_nets.size());
}

bool wifiKnown() { return !g_nets.empty(); }

// ---------- connecting ----------
// Keeps the strongest kMaxSeen networks; our own are always kept.
static void rememberSeen(const String& ssid, int32_t rssi, int32_t channel, bool ours) {
    for (int i = 0; i < g_nSeen; i++) {  // one row per network name: its strongest access point
        if (ssid != g_seen[i].ssid) continue;
        if (rssi <= g_seen[i].rssi) return;
        for (int j = i; j + 1 < g_nSeen; j++) g_seen[j] = g_seen[j + 1];
        g_nSeen--;
        break;
    }
    int slot = g_nSeen < kMaxSeen ? g_nSeen++ : -1;
    if (slot < 0) {  // full: replace the weakest network that isn't ours
        for (int i = 0; i < kMaxSeen; i++)
            if (!g_seen[i].ours && (slot < 0 || g_seen[i].rssi < g_seen[slot].rssi)) slot = i;
        if (slot < 0 || (!ours && rssi <= g_seen[slot].rssi)) return;
    }
    SeenNet& e = g_seen[slot];
    strlcpy(e.ssid, ssid.c_str(), sizeof(e.ssid));
    e.rssi = (int8_t)rssi;
    e.channel = (uint8_t)channel;
    e.ours = ours;
    for (int i = slot; i > 0 && g_seen[i].rssi > g_seen[i - 1].rssi; i--) std::swap(g_seen[i], g_seen[i - 1]);
    for (int i = slot; i + 1 < g_nSeen && g_seen[i].rssi < g_seen[i + 1].rssi; i++) std::swap(g_seen[i], g_seen[i + 1]);
}

bool wifiConnect(bool apSta) {
    WiFi.persistent(false);       // networks live in our own NVS namespace, not the driver's
    WiFi.disconnect(true, true);  // disconnect and erase any stored AP
    WiFi.mode(apSta ? WIFI_AP_STA : WIFI_STA);
    WiFi.setAutoReconnect(false);
    esp_wifi_set_ps(WIFI_PS_NONE);  // power saving hurts association reliability

    // Every access point of a known network, strongest first. Scanning first and
    // passing BSSID+channel lets the driver associate without a second internal
    // scan, which is what was producing NO_AP_FOUND.
    struct Cand { int net; int32_t rssi; uint8_t channel; uint8_t bssid[6]; };
    static constexpr int kMaxCand = 6;
    Cand cand[kMaxCand];
    int nCand = 0;

    int found = WiFi.scanNetworks();
    g_nSeen = 0;
    for (int i = 0; i < found; i++) {
        String ssid = WiFi.SSID(i);
        int net = -1;
        for (size_t k = 0; k < g_nets.size(); k++)
            if (ssid == g_nets[k].ssid) net = k;
        if (ssid.length()) rememberSeen(ssid, WiFi.RSSI(i), WiFi.channel(i), net >= 0);
        if (net < 0) continue;
        Cand c = {net, WiFi.RSSI(i), (uint8_t)WiFi.channel(i), {}};
        memcpy(c.bssid, WiFi.BSSID(i), 6);
        if (nCand < kMaxCand) cand[nCand++] = c;
        else if (c.rssi > cand[kMaxCand - 1].rssi) cand[kMaxCand - 1] = c;  // keep the strongest
        for (int j = nCand - 1; j > 0 && cand[j].rssi > cand[j - 1].rssi; j--) std::swap(cand[j], cand[j - 1]);
    }
    WiFi.scanDelete();
    Serial.printf("wifi: %d networks visible, %d access point(s) of %u known network(s)\n", found, nCand,
                  (unsigned)g_nets.size());

    if (g_nets.empty()) { g_wifiError = "No networks saved yet."; return false; }
    if (nCand == 0) { g_wifiError = "None of the saved networks was seen in the scan."; return false; }

    delay(200);  // give the radio a moment to exit scan mode

    // Three tries in all (more if there are more access points), cycling through
    // the candidates strongest first: with one network, three tries at it.
    g_wifiError = "";
    const int attempts = nCand > 3 ? nCand : 3;
    for (int a = 0; a < attempts; a++) {
        const Cand& c = cand[a % nCand];
        const Net&  net = g_nets[c.net];
        Serial.printf("wifi: connecting to %s ch%d (%ld dBm)\n", net.ssid.c_str(), c.channel, (long)c.rssi);

        wifi_config_t cfg = {};
        strlcpy((char*)cfg.sta.ssid, net.ssid.c_str(), sizeof(cfg.sta.ssid));
        strlcpy((char*)cfg.sta.password, net.pass.c_str(), sizeof(cfg.sta.password));
        cfg.sta.channel   = c.channel;
        cfg.sta.bssid_set = 1;
        memcpy(cfg.sta.bssid, c.bssid, 6);

        // Full stack reset before each attempt flushes the PMKSA cache and clears
        // any stale 802.11 auth state that causes AUTH_EXPIRE on the AP side.
        esp_wifi_stop();
        delay(300);
        esp_wifi_start();
        delay(300);

        esp_wifi_set_config(WIFI_IF_STA, &cfg);
        esp_wifi_connect();
        uint32_t start = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) delay(250);
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("wifi: connected to %s, IP %s, %d dBm\n", net.ssid.c_str(),
                          WiFi.localIP().toString().c_str(), WiFi.RSSI());
            g_wifiError = "";
            return true;
        }
        Serial.printf("wifi: attempt %d failed (status %d)\n", a + 1, WiFi.status());
        g_wifiError = "Couldn't join " + net.ssid + " (status " + String((int)WiFi.status()) +
                      (WiFi.status() == WL_CONNECT_FAILED ? ", wrong password?" : "") + ").";
        esp_wifi_disconnect();
        delay(1000);
    }
    return false;
}

// ---------- HTTP ----------
static const char* reasonPhrase(int code) {
    switch (code) {
        case 200: return "OK";
        case 302: return "Found";
        case 303: return "See Other";
        case 400: return "Bad Request";
        case 401: return "Unauthorized";
        case 403: return "Forbidden";
        case 503: return "Service Unavailable";
        default:  return "Not Found";
    }
}

static void sendText(WiFiClient& c, int code, const char* type, const String& body) {
    c.printf("HTTP/1.1 %d %s\r\nContent-Type: %s\r\nCache-Control: no-cache\r\nConnection: close\r\n"
             "Content-Length: %u\r\n\r\n",
             code, reasonPhrase(code), type, body.length());
    c.print(body);
}

// Makes the browser ask for the camera password (any user name).
static void sendAuthRequest(WiFiClient& c) {
    const char body[] = "This needs the camera password.\n";
    c.printf("HTTP/1.1 401 Unauthorized\r\nWWW-Authenticate: Basic realm=\"%s\", charset=\"UTF-8\"\r\n"
             "Content-Type: text/plain\r\nCache-Control: no-cache\r\nConnection: close\r\nContent-Length: %u\r\n\r\n%s",
             g_host, (unsigned)(sizeof(body) - 1), body);
}

static void sendRedirect(WiFiClient& c, int code, const String& location) {
    c.printf("HTTP/1.1 %d %s\r\nLocation: %s\r\nCache-Control: no-cache\r\nConnection: close\r\n"
             "Content-Length: 0\r\n\r\n",
             code, reasonPhrase(code), location.c_str());
}

static String htmlEscape(const String& in) {
    String out;
    out.reserve(in.length() + 8);
    for (size_t i = 0; i < in.length(); i++) {
        char ch = in[i];
        switch (ch) {
            case '&':  out += "&amp;";  break;
            case '<':  out += "&lt;";   break;
            case '>':  out += "&gt;";   break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&#39;";  break;
            default:   out += ch;
        }
    }
    return out;
}

// Value of `key` in an application/x-www-form-urlencoded body, decoded.
static String formValue(const String& body, const char* key) {
    String want = String(key) + "=";
    int pos = 0;
    while (pos <= (int)body.length()) {
        int amp = body.indexOf('&', pos);
        if (amp < 0) amp = body.length();
        if (body.substring(pos, pos + want.length()) == want) {
            String out;
            for (int i = pos + want.length(); i < amp; i++) {
                char ch = body[i];
                if (ch == '+') ch = ' ';
                else if (ch == '%' && i + 2 < amp) {
                    ch = (char)strtol(body.substring(i + 1, i + 3).c_str(), nullptr, 16);
                    i += 2;
                }
                out += ch;
            }
            return out;
        }
        pos = amp + 1;
    }
    return String();
}

static const char kHead[] =
    "<!DOCTYPE html><html><head><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
    "<style>body{font:16px system-ui;margin:1.5em;max-width:34em}input,button{font:inherit;padding:.4em;margin:.2em 0}"
    "input{width:100%;box-sizing:border-box}td,th{padding:3px 10px;text-align:left}.err{background:#fdd;padding:.6em}"
    "pre{background:#eee;padding:1em;white-space:pre-wrap;word-break:break-all}"
    "a.n{cursor:pointer;text-decoration:underline}</style>";

static String wifiPage() {
    String h = kHead;
    h += "<title>" + htmlEscape(g_host) + " Wi-Fi</title></head><body><h2>" + htmlEscape(g_host) + " Wi-Fi</h2>";
    if (g_portal) {
        h += "<p>The camera couldn't join a known network, so it's running this setup access point "
             "(it isn't recording meanwhile). Choose a network; the camera saves it and restarts.</p>";
    } else {
        h += "<p>Connected to <b>" + htmlEscape(WiFi.SSID()) + "</b> (" + String(WiFi.RSSI()) +
             " dBm). <a href='/'>Status</a></p>";
    }
    if (g_wifiError.length()) h += "<p class=err>" + htmlEscape(g_wifiError) + "</p>";

    const String passLimits = "minlength=" + String(kWebPassMin) + " maxlength=" + String(kWebPassMax);
    const String newPassFields =
        "<label>New camera password (" + String(kWebPassMin) + "-" + String(kWebPassMax) +
        " characters)<input name=newpass type=password " + passLimits + " required></label>"
        "<label>Camera password again<input name=newpass2 type=password " + passLimits + " required></label>";
    const String nameField = "<label>Camera name (optional, e.g. back garden)<input name=camname maxlength=" +
                             String(kCameraNameMax) + " value=\"" + htmlEscape(cameraName()) + "\"></label>";
    // Online with no password yet: setting one comes first, on its own, and networks can't be added
    // until it's done (the add form would otherwise demand a network just to set the password).
    const bool needPass = !g_portal && !webAuthSet();
    if (needPass)
        h += "<h3>Camera password</h3><p class=err>None yet, so the snapshot page is off and anyone on this "
             "network can change these settings. Set one first; your browser then asks for it (any user "
             "name).</p><form method=post action='/auth/set'>" + newPassFields +
             "<button>Set password</button></form>";

    h += "<h3>Add a network</h3>";
    if (needPass) {
        h += "<p>Set the camera password above first.</p>";
    } else {
        h += "<form method=post action='/wifi/save'>"
             "<label>Network<input id=ssid name=ssid maxlength=32 required autocapitalize=off autocorrect=off></label>"
             "<label>Password<input name=pass type=password maxlength=63></label>";
        if (g_portal) h += nameField;
        if (!webAuthSet())
            h += "<p>Choose a camera password too. It protects these settings and the snapshot page; "
                 "your browser asks for it (any user name).</p>" + newPassFields;
        else if (g_portal)
            h += "<label>Camera password<input name=webpass type=password required></label>";
        h += "<button>Save and restart</button></form>";
    }

    if (g_nSeen) {
        h += "<h3>Networks the camera could hear</h3><p>At its last connection attempt. Tap one to fill in its "
             "name.</p><table><tr><th>Network</th><th>dBm</th><th>Ch</th><th></th></tr>";
        for (int i = 0; i < g_nSeen; i++)
            h += "<tr><td><a class=n onclick=\"ssid.value=this.textContent\">" + htmlEscape(g_seen[i].ssid) +
                 "</a></td><td>" + String(g_seen[i].rssi) + "</td><td>" + String(g_seen[i].channel) + "</td><td>" +
                 (g_seen[i].ours ? "saved" : "") + "</td></tr>";
        h += "</table>";
    }

    h += "<h3>Saved networks</h3>";
    if (g_nets.empty()) {
        h += "<p>None.</p>";
    } else {
        h += "<table>";
        const bool last = g_nets.size() == 1;
        for (const Net& n : g_nets) {
            h += "<tr><td>" + htmlEscape(n.ssid) + "</td><td><form method=post action='/wifi/forget' style=margin:0>"
                 "<input type=hidden name=ssid value=\"" + htmlEscape(n.ssid) + "\">";
            if (g_portal && webAuthSet())
                h += "<input name=webpass type=password placeholder='Camera password' required>";
            if (last && webAuthSet())
                h += "<label><input type=checkbox name=clearpass value=1 style=width:auto> "
                     "Also clear the camera password</label>";
            h += "<button>Forget</button></form></td></tr>";
        }
        h += "</table><p>The camera joins the strongest saved network it can hear. Forgetting takes effect at the "
             "next reconnect.</p>";
    }
    if (!g_portal) {
        h += "<h3>Camera name</h3><p>Shown in trailcam-review's reports and alerts instead of the camera's id (" +
             htmlEscape(g_host) + ").</p><form method=post action='/name'>" + nameField +
             "<button>Save name</button></form>";
        if (!needPass)
            h += "<h3>Camera password</h3><p>Set. To change it:</p><form method=post action='/auth/set'>" +
                 newPassFields + "<button>Set password</button></form>";
    }
    h += "</body></html>";
    return h;
}

static String savedPage(const String& ssid) {
    String h = kHead;
    h += "<title>" + htmlEscape(g_host) + "</title></head><body><h2>Saved</h2><p>Restarting to join <b>" +
         htmlEscape(ssid) + "</b>.</p><p>If it can't connect, the <b>" + htmlEscape(g_host) +
         "-setup</b> access point comes back within a minute or so.</p></body></html>";
    return h;
}

static String statusPage() {
    String h = kHead;
    const String title = cameraName().length() ? cameraName() + " (" + g_host + ")" : String(g_host);
    h += "<meta http-equiv=refresh content=10><title>" + htmlEscape(title) + "</title></head><body><h2>" +
         htmlEscape(title) + "</h2><p><a href='/wifi'>Wi-Fi settings</a> &middot; <a href='/status'>JSON</a> &middot; <a href='/log'>Log</a> &middot; <a href='/snap'>Snapshot</a></p>"
         "<form method=post action='/ota/check'><button>Check for update now</button></form>"
         "<form method=post action='/restart'><button>Restart camera</button>";
    if (otaOnTrial()) h += " <b>A new build is on trial: restarting now goes back to the previous one.</b>";
    h += "</form><pre>";
    if (g_statusJson) h += htmlEscape(g_statusJson());
    h += "</pre></body></html>";
    return h;
}

static void handleClient(WiFiClient c) {
    c.setTimeout(1000);  // ms (Arduino core 3.x), for readStringUntil
    String line = c.readStringUntil('\n');  // "GET /path HTTP/1.1"
    if (line.length() <= 1) {
        // Nothing asked: a browser's spare connection, opened ahead of the next
        // click. Answering it (with the status page, as before) meant the click
        // sent on it later got that page instead of what was asked for. Closing
        // it unanswered makes the browser send the click on a new connection.
        c.stop();
        return;
    }
    int contentLength = 0;
    String auth;
    while (c.connected()) {  // headers: only Content-Length and Authorization matter
        String h = c.readStringUntil('\n');
        if (h.length() <= 1) break;
        if (h.substring(0, 15).equalsIgnoreCase("Content-Length:")) contentLength = h.substring(15).toInt();
        else if (h.substring(0, 14).equalsIgnoreCase("Authorization:")) auth = h.substring(14);
    }
    int s1 = line.indexOf(' '), s2 = line.indexOf(' ', s1 + 1);
    String method = s1 > 0 ? line.substring(0, s1) : "GET";
    String path = (s1 > 0 && s2 > s1) ? line.substring(s1 + 1, s2) : "/";
    int q = path.indexOf('?');
    if (q >= 0) path = path.substring(0, q);
    String body;
    if (method == "POST" && contentLength > 0 && contentLength <= 1024) {
        body.reserve(contentLength);
        uint32_t start = millis();
        while ((int)body.length() < contentLength && c.connected() && millis() - start < 2000) {
            int ch = c.read();
            if (ch < 0) { delay(1); continue; }
            body += (char)ch;
        }
    }

    // With a password set, changes need it: from the browser's login prompt
    // online, or the form's field in the setup portal (phones' sign-in windows
    // handle login prompts badly). Without one, they're open as before, and
    // saving a network sets one. Returns true if it refused the request.
    auto locked = [&]() -> bool {
        if (!webAuthSet()) return false;
        if (auth.length() && webAuthCheckBasic(auth)) return false;
        String p = formValue(body, "webpass");
        if (p.length() && webAuthCheck(p)) return false;
        if (g_portal) sendText(c, 403, "text/plain", "Wrong camera password. Go back and try again.\n");
        else sendAuthRequest(c);
        c.stop();
        return true;
    };
    // The new password from a form, or "" with a 400 sent if it won't do.
    auto newPassword = [&]() -> String {
        String p = formValue(body, "newpass");
        const char* err = nullptr;
        if (p != formValue(body, "newpass2")) err = "The two camera passwords don't match.";
        else if (p.length() < kWebPassMin || p.length() > kWebPassMax) err = "The camera password needs 8-63 characters.";
        if (!err) return p;
        sendText(c, 400, "text/plain", String(err) + " Go back and try again.\n");
        c.stop();
        return String();
    };

    if (method == "POST" && path == "/wifi/save") {
        if (locked()) return;
        String ssid = formValue(body, "ssid"), pass = formValue(body, "pass");
        ssid.trim();
        if (ssid.isEmpty() || ssid.length() > 32 || pass.length() > 63 || (pass.length() > 0 && pass.length() < 8)) {
            sendText(c, 400, "text/plain",
                     "Network name needs 1-32 characters; password must be empty or 8-63 characters.\n");
            c.stop();
            return;
        }
        String camname = formValue(body, "camname");
        if (camname.length() && !setCameraName(camname)) {
            sendText(c, 400, "text/plain",
                     "The camera name may have up to 32 letters, digits, spaces, '.', '-' or '_'. Go back and try again.\n");
            c.stop();
            return;
        }
        if (!webAuthSet()) {
            String np = newPassword();
            if (np.isEmpty()) return;
            if (!webAuthSetPassword(np)) {
                sendText(c, 400, "text/plain", "Couldn't save the camera password.\n");
                c.stop();
                return;
            }
        }
        saveNet(ssid, pass);
        Serial.printf("wifi: saved %s, restarting\n", ssid.c_str());
        sendText(c, 200, "text/html", savedPage(ssid));
        c.flush();
        delay(500);
        c.stop();
        delay(1000);
        ESP.restart();
    }
    if (method == "POST" && path == "/wifi/forget") {
        if (locked()) return;
        String ssid = formValue(body, "ssid");
        forgetNet(ssid);
        readSaved(g_nets);
        Serial.printf("wifi: forgot %s\n", ssid.c_str());
        // With no networks left the camera is back to new: the setup page asks
        // for a network and a new password.
        if (g_nets.empty() && formValue(body, "clearpass") == "1") webAuthClear();
        sendRedirect(c, 303, g_portal ? "/" : "/wifi");
        c.stop();
        return;
    }

    if (method == "POST" && path == "/name" && !g_portal) {
        if (locked()) return;
        if (!setCameraName(formValue(body, "camname")))
            sendText(c, 400, "text/plain",
                     "The camera name may have up to 32 letters, digits, spaces, '.', '-' or '_'. Go back and try again.\n");
        else sendRedirect(c, 303, "/wifi");
        c.stop();
        return;
    }

    if (method == "POST" && path == "/auth/set" && !g_portal) {
        if (locked()) return;
        String np = newPassword();
        if (np.isEmpty()) return;
        if (!webAuthSetPassword(np)) sendText(c, 400, "text/plain", "Couldn't save the camera password.\n");
        else sendRedirect(c, 303, "/wifi");
        c.stop();
        return;
    }

    if (method == "POST" && path == "/restart" && !g_portal && g_restart) {
        if (locked()) return;
        String h = kHead;
        h += "<meta http-equiv=refresh content='25;url=/'><title>" + htmlEscape(g_host) +
             "</title></head><body><h2>Restarting</h2><p>Back in about 20 seconds.</p></body></html>";
        sendText(c, 200, "text/html", h);
        c.flush();
        delay(300);
        c.stop();
        g_restart();
    }

    if (method == "POST" && path == "/ota/check" && !g_portal) {
        if (locked()) return;
        otaCheckSoon();  // runs from the main loop once this request is done
        Serial.println("ota: update check requested");
        sendRedirect(c, 303, "/");
        c.stop();
        return;
    }

    if (g_portal) {
        // Captive portal: the setup page at /, and every other URL (phones'
        // connectivity checks) redirected there.
        if (path == "/") sendText(c, 200, "text/html", wifiPage());
        else sendRedirect(c, 302, "http://" + WiFi.softAPIP().toString() + "/");
        c.stop();
        return;
    }

    if (path == "/snap") {
        if (!webAuthSet()) {
            sendText(c, 403, "text/plain", "Set a camera password first, at /wifi.\n");
            c.stop();
            return;
        }
        if (locked()) return;
        if (!g_snap || !g_snap(c)) sendText(c, 503, "text/plain", "The camera gave no frame. Try again.\n");
        c.stop();
        return;
    }
    if (path == "/wifi" && locked()) return;

    if (path == "/log") {  // streamed: the log is too big to copy into internal RAM
        c.printf("HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\nCache-Control: no-cache\r\n"
                 "Connection: close\r\nContent-Length: %u\r\n\r\n", (unsigned)logTeeSize());
        logTeeWriteTo(c);
        c.stop();
        return;
    }
    if (path == "/") sendText(c, 200, "text/html", statusPage());
    else if (path == "/status") sendText(c, 200, "application/json", g_statusJson ? g_statusJson() : String("{}"));
    else if (path == "/wifi") sendText(c, 200, "text/html", wifiPage());
    else sendText(c, 404, "text/plain", "Not found\n");
    c.stop();
}

static void serverBegin() {
    if (g_serverUp) return;
    g_server.begin();
    g_serverUp = true;
}

void webBegin(String (*status_json)(), bool (*snap)(WiFiClient&), void (*restart)()) {
    g_statusJson = status_json;
    g_snap = snap;
    g_restart = restart;
    serverBegin();
}

void webPoll() {
    // Also called from inside recording and uploading, so pages answer while the
    // camera is busy; a request handled here never starts another.
    static bool busy = false;
    if (!g_serverUp || busy) return;
    WiFiClient c = g_server.accept();
    if (!c) return;
    busy = true;
    handleClient(c);
    busy = false;
}

// ---------- setup portal ----------
void wifiRunPortal(uint32_t idle_ms) {
    char ssid[40];
    snprintf(ssid, sizeof(ssid), "%s-setup", g_host);

    g_portal = true;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
#ifdef SETUP_AP_PASSWORD
    WiFi.softAP(ssid, SETUP_AP_PASSWORD);
#else
    WiFi.softAP(ssid);
#endif
    // Lessons from the bird mic's portal, where Android showed "No internet" and
    // never offered the sign-in page:
    // - The access point uses a public-range address. Android treats a
    //   connectivity check that resolves to a private address (192.168.x.x) as
    //   "no internet" and never fetches it.
    // - DHCP must hand out our own address as the DNS server; core 3.x doesn't
    //   unless asked (the 5th argument), and then nothing resolves at all.
    // - No DHCP option 114 (captive-portal URL): Android 11+ then expects an
    //   https JSON API there and gives up instead of probing.
    IPAddress ip(4, 3, 2, 1);
    WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0), IPAddress((uint32_t)0), ip);
    g_dns.setErrorReplyCode(DNSReplyCode::NoError);
    g_dns.start(53, "*", ip);  // every name resolves to us
    serverBegin();
    Serial.printf("portal: join Wi-Fi \"%s\" and open http://%s/\n", ssid, ip.toString().c_str());

    uint32_t idleSince = millis();
    for (;;) {
        g_dns.processNextRequest();
        webPoll();
        if (WiFi.softAPgetStationNum() > 0) idleSince = millis();
        if (!g_nets.empty() && millis() - idleSince > idle_ms) break;
        delay(2);
    }

    Serial.println("portal: nobody connected, closing it");
    g_dns.stop();
    WiFi.softAPdisconnect(true);
    g_portal = false;
}
