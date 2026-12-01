#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <M5StickCPlus2.h>
#include <TinyGPS++.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_wifi.h>
#include <time.h>
#include <vector>
#include "config.h"

namespace {
constexpr char kWiglePath[] = "/wardrive.csv";
constexpr char kGpsPath[] = "/gps.jsonl";
constexpr char kWigleHost[] = "api.wigle.net";
constexpr char kWigleUploadPath[] = "/api/v2/file/upload";
constexpr uint8_t kMenuItemCount = 5;
constexpr uint32_t kDisplayIdleTimeoutMs = DISPLAY_IDLE_TIMEOUT_SECONDS * 1000UL;

#if UI_THEME < 0 || UI_THEME > 2
#error UI_THEME must be 0 (Cyber), 1 (Amber), or 2 (Matrix)
#endif

struct UiTheme {
    const char *name;
    uint16_t background;
    uint16_t panel;
    uint16_t accent;
    uint16_t text;
    uint16_t muted;
    uint16_t good;
    uint16_t warning;
};

constexpr UiTheme kUiThemes[] = {
    {"CYBER", 0x0841, 0x10A2, 0x07FF, 0xFFFF, 0x7BEF, 0x07E0, 0xFD20},
    {"AMBER", 0x18C3, 0x2945, 0xFEA0, 0xFFFF, 0xBDF7, 0xFFE0, 0xF800},
    {"MATRIX", 0x0102, 0x0264, 0x07E0, 0xEFFD, 0x86F0, 0x7FE0, 0xFD20},
};
constexpr size_t kUiThemeCount = sizeof(kUiThemes) / sizeof(kUiThemes[0]);

HardwareSerial gpsSerial(2);
TinyGPSPlus gps;
uint32_t lastGpsLog = 0;
uint32_t lastWifiScan = 0;
uint32_t lastUploadAttempt = 0;
uint32_t gpsRecords = 0;
uint32_t wifiRecords = 0;
bool homeAvailable = false;
bool homeConnected = false;
bool loggingEnabled = true;
bool menuOpen = false;
bool screenAwake = true;
bool gpsNoFixTiming = false;
bool ntpSyncStarted = false;
uint8_t displayBrightness = 0;
uint8_t currentTheme = UI_THEME;
uint8_t menuSelection = 0;
uint32_t lastWifiRecordMs = 0;
uint32_t gpsNoFixSince = 0;
uint32_t screenAwakeSince = 0;
String lastStatus = "Starting";
String lastWifiName;
String renderedUiText[7];
uint16_t renderedUiForeground[7] = {};
uint16_t renderedUiBackground[7] = {};
uint8_t renderedUiTextSize[7] = {};
bool renderedUiValid[7] = {};
int8_t renderedUiTheme = -1;
int8_t renderedScreen = -1;
String renderedMenuText[kMenuItemCount];
bool renderedMenuSelected[kMenuItemCount] = {};
bool renderedMenuValid[kMenuItemCount] = {};

bool readUtcTime(struct tm &utc) {
    if (gps.date.isValid() && gps.time.isValid() &&
        gps.date.age() < 10000 && gps.time.age() < 10000) {
        utc.tm_year = gps.date.year() - 1900;
        utc.tm_mon = gps.date.month() - 1;
        utc.tm_mday = gps.date.day();
        utc.tm_hour = gps.time.hour();
        utc.tm_min = gps.time.minute();
        utc.tm_sec = gps.time.second();
        utc.tm_isdst = 0;
        return true;
    }

    const time_t now = time(nullptr);
    if (now < 1577836800) return false;
    return gmtime_r(&now, &utc) != nullptr;
}

uint32_t unixTime() {
    struct tm utc;
    if (!readUtcTime(utc)) return millis() / 1000;
    int year = utc.tm_year + 1900;
    int month = utc.tm_mon + 1;
    if (month <= 2) {
        --year;
        month += 12;
    }
    const int64_t days = 365LL * year + year / 4 - year / 100 + year / 400
                       + (153LL * (month - 3) + 2) / 5 + utc.tm_mday - 719469;
    return (uint32_t)(days * 86400LL + utc.tm_hour * 3600
                      + utc.tm_min * 60 + utc.tm_sec);
}

String jsonEscape(const String &value) {
    String result;
    result.reserve(value.length() + 8);
    for (size_t i = 0; i < value.length(); ++i) {
        const char c = value[i];
        if (c == '"' || c == '\\') result += '\\';
        result += c;
    }
    return result;
}

bool hasValidFix() {
    return gps.location.isValid() && gps.location.age() < 10000;
}

void updateGpsIdleTimer(uint32_t now) {
    if (hasValidFix()) {
        gpsNoFixTiming = false;
    } else if (!gpsNoFixTiming) {
        gpsNoFixSince = now;
        gpsNoFixTiming = true;
    }
}

bool displayIdleTimedOut(uint32_t now) {
    const bool wifiIdle = now - lastWifiRecordMs >= kDisplayIdleTimeoutMs;
    const bool gpsUnavailable = gpsNoFixTiming &&
        now - gpsNoFixSince >= kDisplayIdleTimeoutMs;
    return wifiIdle || gpsUnavailable;
}

void setDisplayAwake(bool awake, uint32_t now) {
    if (screenAwake == awake) return;
    screenAwake = awake;
    if (awake) {
        M5.Lcd.wakeup();
        M5.Lcd.setBrightness(displayBrightness);
        screenAwakeSince = now;
        renderedUiTheme = -1;
        renderedScreen = -1;
    } else {
        M5.Lcd.setBrightness(0);
    }
}

String isoTime() {
    struct tm utc;
    if (!readUtcTime(utc)) return String(millis());
    char buffer[32];
    strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return String(buffer);
}

String displayClock() {
    struct tm utc;
    if (!readUtcTime(utc)) return "--:--";
    char buffer[6];
    snprintf(buffer, sizeof(buffer), "%02d:%02d", utc.tm_hour, utc.tm_min);
    return String(buffer);
}

String wigleAuthHeader() {
    return String("Basic ") + WIGLE_BASIC_TOKEN;
}

String authMode(wifi_auth_mode_t mode) {
    switch (mode) {
        case WIFI_AUTH_OPEN: return "OPEN";
        case WIFI_AUTH_WEP: return "WEP";
        case WIFI_AUTH_WPA_PSK: return "WPA_PSK";
        case WIFI_AUTH_WPA2_PSK: return "WPA2_PSK";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA_WPA2_PSK";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2_ENTERPRISE";
        case WIFI_AUTH_WPA3_PSK: return "WPA3_PSK";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2_WPA3_PSK";
        default: return "UNKNOWN";
    }
}

bool isHomeNetwork(int index) {
    if (WiFi.SSID(index) != HOME_AP_SSID) return false;
    if (String(HOME_AP_BSSID).length() == 0) return true;
    return WiFi.BSSIDstr(index).equalsIgnoreCase(HOME_AP_BSSID);
}

void appendGpsRecord() {
    if (!loggingEnabled || !hasValidFix()) return;
    File file = LittleFS.open(kGpsPath, FILE_APPEND);
    if (!file) {
        lastStatus = "GPS file open failed";
        return;
    }

    JsonDocument doc;
    doc["_type"] = "location";
    doc["tid"] = "M5";
    doc["tst"] = unixTime();
    doc["lat"] = gps.location.lat();
    doc["lon"] = gps.location.lng();
    doc["alt"] = gps.altitude.isValid() ? gps.altitude.meters() : 0;
    doc["acc"] = gps.hdop.isValid() ? gps.hdop.hdop() : 0;
    doc["vac"] = gps.speed.isValid() ? gps.speed.kmph() : 0;
    doc["sat"] = gps.satellites.isValid() ? gps.satellites.value() : 0;
    doc["ts"] = isoTime();
    serializeJson(doc, file);
    file.println();
    file.close();
    ++gpsRecords;
}

void writeWigleHeader(File &file) {
    file.println("WigleWifi-1.6,appRelease=GPS-Wigle-M5,model=M5StickC Plus2,release=1.0,device=ESP32,display=SPI TFT,board=M5StickC Plus2,brand=M5Stack");
    file.println("MAC,SSID,AuthMode,FirstSeen,Channel,Frequency,RSSI,CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,RCOIs,MfgrId,Type");
}

void appendWifiRecords(int count) {
    if (!hasValidFix()) return;
    File file = LittleFS.open(kWiglePath, FILE_APPEND);
    if (!file) {
        lastStatus = "Wigle file open failed";
        return;
    }
    if (file.size() == 0) writeWigleHeader(file);

    const uint32_t recordsBefore = wifiRecords;
    for (int i = 0; i < count; ++i) {
        // The home SSID/BSSID is explicitly excluded from the Wigle dataset.
        if (isHomeNetwork(i)) continue;
        const int channel = WiFi.channel(i);
        const int frequency = channel == 14 ? 2484 : 2407 + channel * 5;
        file.printf("%s,\"%s\",[%s],%s,%d,%d,%ld,%.6f,%.6f,%.2f,%.2f,,,WIFI\n",
                    WiFi.BSSIDstr(i).c_str(), jsonEscape(WiFi.SSID(i)).c_str(),
                    authMode(WiFi.encryptionType(i)).c_str(), isoTime().c_str(),
                    channel, frequency, (long)WiFi.RSSI(i), gps.location.lat(),
                    gps.location.lng(), gps.altitude.isValid() ? gps.altitude.meters() : 0.0,
                    gps.hdop.isValid() ? gps.hdop.hdop() : 0.0);
        ++wifiRecords;
    }
    file.close();
    if (wifiRecords != recordsBefore) lastWifiRecordMs = millis();
}

void scanNetworks() {
    const int count = WiFi.scanNetworks(false, true);
    const bool fixAvailable = hasValidFix();
    homeAvailable = false;
    for (int i = 0; i < count; ++i) {
        if (isHomeNetwork(i)) homeAvailable = true;
        const String ssid = WiFi.SSID(i);
        if (ssid.length() > 0) lastWifiName = ssid;
    }
    if (count > 0 && fixAvailable) appendWifiRecords(count);
    WiFi.scanDelete();
    lastStatus = count > 0 && !fixAvailable
        ? "GPS unavailable; APs skipped"
        : String("Scanned ") + count + " APs";
}

bool connectHome() {
    if (String(HOME_AP_SSID).length() == 0) return false;
    WiFi.mode(WIFI_STA);
    WiFi.begin(HOME_AP_SSID, HOME_AP_PASSWORD);
    const uint32_t deadline = millis() + HOME_CONNECT_TIMEOUT_SECONDS * 1000UL;
    while (WiFi.status() != WL_CONNECTED && millis() < deadline) delay(100);
    homeConnected = WiFi.status() == WL_CONNECTED;
    if (homeConnected && !ntpSyncStarted) {
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        ntpSyncStarted = true;
    }
    return homeConnected;
}

bool uploadWigle() {
    if (String(WIGLE_BASIC_TOKEN).length() == 0 || !LittleFS.exists(kWiglePath)) return true;
    File file = LittleFS.open(kWiglePath, FILE_READ);
    if (!file) return false;

    WiFiClientSecure client;
    client.setInsecure();
    if (!client.connect(kWigleHost, 443)) {
        file.close();
        return false;
    }
    const String boundary = String("GPSM5") + String(esp_random(), HEX);
    const String prefix = "--" + boundary + "\r\nContent-Disposition: form-data; name=\"file\"; filename=\"wardrive.csv\"\r\nContent-Type: text/csv\r\n\r\n";
    const String suffix = "\r\n--" + boundary + "--\r\n";
    client.printf("POST %s HTTP/1.1\r\nHost: %s\r\nAuthorization: %s\r\nUser-Agent: GPS-Wigle-M5/1.0\r\nContent-Type: multipart/form-data; boundary=%s\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
                  kWigleUploadPath, kWigleHost, wigleAuthHeader().c_str(), boundary.c_str(),
                  (unsigned)(prefix.length() + file.size() + suffix.length()));
    client.print(prefix);
    uint8_t buffer[512];
    while (file.available()) {
        const size_t read = file.read(buffer, sizeof(buffer));
        if (read) client.write(buffer, read);
    }
    client.print(suffix);
    file.close();
    const String response = client.readString();
    client.stop();
    if (response.indexOf("\"success\":true") < 0 && response.indexOf(" 200 ") < 0) return false;
    LittleFS.remove(kWiglePath);
    return true;
}

bool uploadGps() {
    if (String(GPS_API_URL).length() == 0 || !LittleFS.exists(kGpsPath)) return true;
    File file = LittleFS.open(kGpsPath, FILE_READ);
    if (!file) return false;

    String body;
    body.reserve(file.size() + 2);
    if (String(GPS_API_FORMAT) == "json") {
        body = "[";
        bool first = true;
        while (file.available()) {
            String line = file.readStringUntil('\n');
            line.trim();
            if (line.length() == 0) continue;
            if (!first) body += ",";
            body += line;
            first = false;
        }
        body += "]";
    } else {
        body = file.readString();
    }
    file.close();

    WiFiClientSecure secure;
    secure.setInsecure();
    HTTPClient http;
    if (!http.begin(secure, GPS_API_URL)) return false;
    http.addHeader("Content-Type", String(GPS_API_FORMAT) == "json" ? "application/json" : "application/jsonl");
    if (String(GPS_API_BEARER_TOKEN).length() > 0)
        http.addHeader("Authorization", String("Bearer ") + GPS_API_BEARER_TOKEN);
    const int code = http.POST(body);
    http.end();
    if (code < 200 || code >= 300) return false;
    LittleFS.remove(kGpsPath);
    return true;
}

void uploadPending() {
    if (!homeConnected || millis() - lastUploadAttempt < UPLOAD_RETRY_SECONDS * 1000UL) return;
    lastUploadAttempt = millis();
    const bool wigleOk = uploadWigle();
    const bool gpsOk = uploadGps();
    lastStatus = wigleOk && gpsOk ? "Uploads complete" : "Upload retry pending";
}

void drawUiText(uint8_t slot, int16_t x, int16_t y, int16_t width, int16_t height,
                uint8_t textSize, const String &text, uint16_t foreground,
                uint16_t background, bool rightAligned = false) {
    if (renderedUiValid[slot] && renderedUiText[slot] == text &&
        renderedUiForeground[slot] == foreground &&
        renderedUiBackground[slot] == background &&
        renderedUiTextSize[slot] == textSize) return;

    M5.Lcd.fillRect(x, y, width, height, background);
    M5.Lcd.setTextSize(textSize);
    M5.Lcd.setTextColor(foreground, background);
    const int16_t textWidth = static_cast<int16_t>(text.length() * 6 * textSize);
    M5.Lcd.setCursor(rightAligned ? x + width - textWidth : x, y);
    M5.Lcd.print(text);
    renderedUiText[slot] = text;
    renderedUiForeground[slot] = foreground;
    renderedUiBackground[slot] = background;
    renderedUiTextSize[slot] = textSize;
    renderedUiValid[slot] = true;
}

void invalidateUiText() {
    for (bool &valid : renderedUiValid) valid = false;
    for (bool &valid : renderedMenuValid) valid = false;
}

void drawUiHeader(const UiTheme &theme) {
    M5.Lcd.fillScreen(theme.background);
    M5.Lcd.fillRect(0, 0, M5.Lcd.width(), 24, theme.panel);
    M5.Lcd.fillRect(0, 22, M5.Lcd.width(), 2, theme.accent);
}

void drawMainFrame(const UiTheme &theme) {
    drawUiHeader(theme);
    const int16_t cardWidth = (M5.Lcd.width() - 24) / 2;
    const int16_t rightX = M5.Lcd.width() - cardWidth - 8;

    M5.Lcd.setTextColor(theme.muted, theme.background);
    M5.Lcd.setTextSize(1);
    M5.Lcd.setCursor(15, 33);
    M5.Lcd.print("GPS");
    M5.Lcd.setCursor(rightX + 8, 33);
    M5.Lcd.print("NETWORK");
    M5.Lcd.setCursor(15, 69);
    M5.Lcd.print("GPS LOGS");
    M5.Lcd.setCursor(rightX + 8, 69);
    M5.Lcd.print("AP LOGS");

    M5.Lcd.fillRoundRect(7, 102, M5.Lcd.width() - 14, 18, 4, theme.panel);
    M5.Lcd.drawRoundRect(7, 102, M5.Lcd.width() - 14, 18, 4, theme.muted);

    invalidateUiText();
    renderedScreen = 0;
    renderedUiTheme = currentTheme;
}

void drawMenuFrame(const UiTheme &theme) {
    drawUiHeader(theme);
    M5.Lcd.setTextColor(theme.muted, theme.background);
    M5.Lcd.setTextSize(1);
    M5.Lcd.setCursor(10, 30);
    M5.Lcd.print("MENU");

    invalidateUiText();
    renderedScreen = 1;
    renderedUiTheme = currentTheme;
}

void drawMenuItem(uint8_t index, int16_t y, const String &text, bool selected,
                  const UiTheme &theme) {
    if (renderedMenuValid[index] && renderedMenuText[index] == text &&
        renderedMenuSelected[index] == selected) return;

    const uint16_t background = selected ? theme.accent : theme.panel;
    const uint16_t foreground = selected ? theme.background : theme.text;
    M5.Lcd.fillRoundRect(7, y, M5.Lcd.width() - 14, 15, 3, background);
    M5.Lcd.drawRoundRect(7, y, M5.Lcd.width() - 14, 15, 3,
                         selected ? theme.accent : theme.muted);
    M5.Lcd.setTextSize(1);
    M5.Lcd.setTextColor(foreground, background);
    M5.Lcd.setCursor(14, y + 3);
    M5.Lcd.print(text);
    renderedMenuText[index] = text;
    renderedMenuSelected[index] = selected;
    renderedMenuValid[index] = true;
}

void drawMenu(const UiTheme &theme) {
    const String items[kMenuItemCount] = {
        String("LOGGING: ") + (loggingEnabled ? "ON" : "OFF"),
        String("THEME: ") + kUiThemes[currentTheme].name,
        "SCAN WIFI",
        "UPLOAD NOW",
        "BACK",
    };
    for (uint8_t i = 0; i < kMenuItemCount; ++i) {
        drawMenuItem(i, 43 + i * 17, items[i], i == menuSelection, theme);
    }
}

void updateDisplay() {
    const UiTheme &theme = kUiThemes[currentTheme];
    if (renderedUiTheme != currentTheme || renderedScreen != (menuOpen ? 1 : 0)) {
        if (menuOpen) drawMenuFrame(theme);
        else drawMainFrame(theme);
    }
    const bool fix = hasValidFix();
    const uint32_t satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;
    const String satelliteLabel = String("SAT ") +
        (fix ? String((unsigned long)satellites) : "--");
    drawUiText(0, 8, 4, 150, 16, 2, displayClock() + " MCMD",
               theme.accent, theme.panel);
    drawUiText(1, M5.Lcd.width() - 58, 7, 50, 10, 1, satelliteLabel,
               theme.muted, theme.panel, true);

    if (menuOpen) {
        drawMenu(theme);
        return;
    }

    const int16_t rightX = M5.Lcd.width() - (M5.Lcd.width() - 24) / 2 - 8;
    const uint16_t fixColor = fix ? theme.good : theme.muted;
    drawUiText(2, 15, 45, 54, 12, 1, fix ? "FIX" : "WAIT GPS",
               fixColor, theme.background);
    drawUiText(3, rightX + 8, 45, 94, 14, 2,
               homeConnected ? "HOME" : "SEARCH",
               homeConnected ? theme.good : theme.accent, theme.background);
    drawUiText(4, 15, 81, 92, 15, 2,
               String((unsigned long)gpsRecords), theme.text, theme.background);
    drawUiText(5, rightX + 8, 81, 92, 15, 2,
               String((unsigned long)wifiRecords), theme.text, theme.background);

    drawUiText(6, 13, 107, M5.Lcd.width() - 26, 10, 1, lastWifiName,
               theme.text, theme.panel);
}
}

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Lcd.wakeup();
    M5.Lcd.setRotation(3);
    displayBrightness = M5.Lcd.getBrightness();
    if (displayBrightness == 0) displayBrightness = 128;
    M5.Lcd.setBrightness(displayBrightness);
    Serial.begin(115200);
    gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    if (!LittleFS.begin(true)) lastStatus = "LittleFS failed";
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false);
    delay(100);
    const uint32_t now = millis();
    lastWifiRecordMs = now;
    screenAwakeSince = now;
    updateGpsIdleTimer(now);
    updateDisplay();
}

void loop() {
    M5.update();
    while (gpsSerial.available()) gps.encode(gpsSerial.read());

    const bool buttonAPressed = M5.BtnA.wasPressed();
    const bool buttonBPressed = M5.BtnB.wasPressed();
    const bool buttonAHeld = M5.BtnA.isPressed();
    const bool buttonBHeld = M5.BtnB.isPressed();
    const uint32_t now = millis();
    updateGpsIdleTimer(now);
    if (!screenAwake) {
        if (buttonAPressed || buttonBPressed || buttonAHeld || buttonBHeld)
            setDisplayAwake(true, now);
    } else if (buttonAPressed || buttonBPressed) {
        screenAwakeSince = now;
        if (menuOpen) {
            if (buttonAPressed) menuSelection = (menuSelection + 1) % kMenuItemCount;
            if (buttonBPressed) {
                switch (menuSelection) {
                    case 0:
                        loggingEnabled = !loggingEnabled;
                        break;
                    case 1:
                        currentTheme = (currentTheme + 1) % kUiThemeCount;
                        break;
                    case 2:
                        lastWifiScan = millis();
                        scanNetworks();
                        menuOpen = false;
                        break;
                    case 3:
                        lastUploadAttempt = 0;
                        lastStatus = "Upload requested";
                        menuOpen = false;
                        break;
                    default:
                        menuOpen = false;
                        break;
                }
            }
        } else {
            if (buttonAPressed) {
                menuOpen = true;
                menuSelection = 0;
            }
            if (buttonBPressed) {
                lastUploadAttempt = 0;
                lastStatus = "Upload requested";
            }
        }
    }

    if (hasValidFix() &&
        (lastGpsLog == 0 || millis() - lastGpsLog >= GPS_LOG_INTERVAL_SECONDS * 1000UL)) {
        lastGpsLog = millis();
        appendGpsRecord();
    }
    if (lastWifiScan == 0 || millis() - lastWifiScan >= WIFI_SCAN_INTERVAL_SECONDS * 1000UL) {
        lastWifiScan = millis();
        scanNetworks();
    }

    if (homeAvailable && WiFi.status() != WL_CONNECTED && connectHome()) {
        lastStatus = "Home network found";
    }
    if (WiFi.status() == WL_CONNECTED) {
        homeConnected = true;
        uploadPending();
    } else {
        homeConnected = false;
        homeAvailable = false;
    }

    const uint32_t displayNow = millis();
    updateGpsIdleTimer(displayNow);
    if (screenAwake && displayNow - screenAwakeSince >= kDisplayIdleTimeoutMs &&
        displayIdleTimedOut(displayNow)) {
        setDisplayAwake(false, displayNow);
    }
    if (screenAwake) updateDisplay();
    delay(10);
}
