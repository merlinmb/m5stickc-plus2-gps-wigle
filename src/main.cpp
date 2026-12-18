#include <Arduino.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <M5StickCPlus2.h>
#include <TinyGPS++.h>
#include <ArduinoOTA.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiClient.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <PubSubClient.h>
#include <esp_wifi.h>
#include <esp_sntp.h>
#include <sys/time.h>
#include <time.h>
#include <algorithm>
#include <vector>
#include "config.h"
#include "FindMyBeacon.h"

#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif

#ifndef GPS_API_BEARER_TOKEN
#define GPS_API_BEARER_TOKEN ""
#endif

#ifndef GPS_INGEST_TOKEN
#define GPS_INGEST_TOKEN GPS_API_BEARER_TOKEN
#endif

namespace {
constexpr char kWiglePath[] = "/wardrive.csv";
constexpr char kGpsPath[] = "/gps.jsonl";
// AP sightings for the GPS server; deduplicated by BSSID until uploaded.
constexpr char kServerWifiPath[] = "/wifi.jsonl";
constexpr size_t kMaxServerWifiLogBytes = 192 * 1024;
constexpr size_t kUploadBatchRecords = 100;
constexpr size_t kUploadBatchBytes = 24 * 1024;
// Stop logging when less than this much LittleFS space remains.
constexpr size_t kMinFreeStorageBytes = 32 * 1024;
constexpr double kMinGpsMovementMeters = 50.0;
constexpr char kWigleHost[] = "api.wigle.net";
constexpr char kWigleUploadPath[] = "/api/v2/file/upload";
// WiGLE queues every file as a job, so send at most one per hour.
constexpr uint32_t kWigleUploadIntervalMs = 60UL * 60UL * 1000UL;
// Uploaded BSSIDs stay remembered so a parked device does not resend its
// neighbours; past this count they are dropped after an upload to bound RAM.
constexpr size_t kMaxRememberedBssids = 4000;
constexpr char kLegacyGpsApiUrl[] = "https://gps.mgbeets.com";
constexpr char kGpsApiUrl[] = "https://gps.mgbeets.com/ingest/gps";
constexpr char kGpsBearerMigrationKey[] = "gps_bearer_v1";
constexpr uint8_t kMenuItemCount = 5;
constexpr uint8_t kMaxExcludedSsids = 32;
constexpr uint32_t kMaxSettingSeconds = 3600;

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

const char *defaultGpsApiBearerToken() {
    return GPS_INGEST_TOKEN[0] != '\0' ? GPS_INGEST_TOKEN : GPS_API_BEARER_TOKEN;
}

struct RuntimeSettings {
    String homeSsid = HOME_AP_SSID;
    String homePassword = HOME_AP_PASSWORD;
    String homeBssid = HOME_AP_BSSID;
    String wigleToken = WIGLE_BASIC_TOKEN;
    String gpsApiUrl = GPS_API_URL;
    String gpsApiFormat = GPS_API_FORMAT;
    String gpsApiBearerToken = defaultGpsApiBearerToken();
    String mqttServer = MQTT_SERVER;
    uint16_t mqttPort = MQTT_PORT;
    String mqttUsername = MQTT_USERNAME;
    String mqttPassword = MQTT_PASSWORD;
    String mqttDeviceName = MQTT_DEVICE_NAME;
    uint32_t gpsLogIntervalSeconds = GPS_LOG_INTERVAL_SECONDS;
    uint32_t wifiScanIntervalSeconds = WIFI_SCAN_INTERVAL_SECONDS;
    uint32_t homeConnectTimeoutSeconds = HOME_CONNECT_TIMEOUT_SECONDS;
    uint32_t uploadRetrySeconds = UPLOAD_RETRY_SECONDS;
    uint32_t displayIdleTimeoutSeconds = DISPLAY_IDLE_TIMEOUT_SECONDS;
    uint8_t theme = UI_THEME;
    std::vector<String> excludedSsids;
};

struct ScannedAccessPoint {
    String ssid;
    double latitude;
    double longitude;
    bool hasLocation;
};

RuntimeSettings settings;
std::vector<ScannedAccessPoint> latestAccessPoints;
// Sorted BSSIDs already logged for WiGLE and in the pending server AP log.
std::vector<uint64_t> wigleBssids;
std::vector<uint64_t> serverBssids;
Preferences preferences;
WebServer webServer(80);
bool preferencesReady = false;
bool webServerRunning = false;
bool otaServiceRunning = false;
bool otaPasswordWarningShown = false;
String webCsrfToken;

WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);
bool mqttConnected = false;

HardwareSerial gpsSerial(2);
TinyGPSPlus gps;
uint32_t lastGpsLog = 0;
uint32_t lastGpsClockSyncMs = 0;
uint32_t lastWifiScan = 0;
uint32_t lastUploadAttempt = 0;
uint32_t lastWigleUpload = 0;  // 0 = none since boot
uint32_t gpsRecords = 0;
uint32_t wifiRecords = 0;
double lastGpsLogLatitude = 0.0;
double lastGpsLogLongitude = 0.0;
bool hasLastGpsLogLocation = false;
bool homeAvailable = false;
bool homeConnected = false;
bool loggingEnabled = true;
bool menuOpen = false;
bool screenAwake = true;
bool gpsNoFixTiming = false;
bool ntpSyncStarted = false;
bool gpsClockSyncAttempted = false;
bool gpsClockTrusted = false;
bool ntpClockTrusted = false;
bool rtcVoltageLowAtBoot = false;
volatile bool ntpSyncPending = false;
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
String renderedMenuHeader;

void onNtpTimeSync(struct timeval *timeValue) {
    (void)timeValue;
    ntpSyncPending = true;
}

bool isValidCalendarDate(int year, int month, int day) {
    if (year < 2020 || year > 2099 || month < 1 || month > 12) return false;
    const bool leapYear = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    const int daysInMonth[] = {
        31, leapYear ? 29 : 28, 31, 30, 31, 30,
        31, 31, 30, 31, 30, 31
    };
    return day >= 1 && day <= daysInMonth[month - 1];
}

bool readGpsUtcTime(struct tm &utc) {
    if (gps.date.isValid() && gps.time.isValid() &&
        gps.date.age() < 10000 && gps.time.age() < 10000 &&
        isValidCalendarDate(gps.date.year(), gps.date.month(), gps.date.day())) {
        utc = {};
        utc.tm_year = gps.date.year() - 1900;
        utc.tm_mon = gps.date.month() - 1;
        utc.tm_mday = gps.date.day();
        utc.tm_hour = gps.time.hour();
        utc.tm_min = gps.time.minute();
        utc.tm_sec = gps.time.second();
        utc.tm_wday = -1;
        utc.tm_isdst = 0;
        return true;
    }
    return false;
}

bool readRtcUtcTime(struct tm &utc) {
    if (!M5.Rtc.isEnabled() || M5.Rtc.getVoltLow()) return false;
    const m5::rtc_datetime_t dateTime = M5.Rtc.getDateTime();
    const int year = dateTime.date.year;
    const int month = dateTime.date.month;
    const int day = dateTime.date.date;
    if (!dateTime.isValid() || !isValidCalendarDate(year, month, day)) return false;

    utc = {};
    utc.tm_year = year - 1900;
    utc.tm_mon = month - 1;
    utc.tm_mday = day;
    utc.tm_wday = dateTime.date.weekDay;
    utc.tm_hour = dateTime.time.hours;
    utc.tm_min = dateTime.time.minutes;
    utc.tm_sec = dateTime.time.seconds;
    utc.tm_isdst = 0;
    return true;
}

bool readUtcTime(struct tm &utc) {
    if (readGpsUtcTime(utc)) return true;
    const time_t now = time(nullptr);
    if (now >= 1577836800 &&
        (!rtcVoltageLowAtBoot || gpsClockTrusted || ntpClockTrusted) &&
        gmtime_r(&now, &utc) != nullptr) return true;
    return readRtcUtcTime(utc);
}

uint32_t unixTimeFromUtc(const struct tm &utc) {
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

void syncClockFromGps() {
    struct tm utc = {};
    if (!readGpsUtcTime(utc)) return;

    const uint32_t now = millis();
    if (gpsClockSyncAttempted && now - lastGpsClockSyncMs < 60000) return;
    gpsClockSyncAttempted = true;
    lastGpsClockSyncMs = now;

    struct timeval gpsTime = {};
    gpsTime.tv_sec = (time_t)unixTimeFromUtc(utc);
    if (settimeofday(&gpsTime, nullptr) != 0) {
        Serial.println("GPS system clock sync failed");
    } else {
        gpsClockTrusted = true;
    }
    if (M5.Rtc.isEnabled() && !M5.Rtc.setDateTime(&utc)) {
        Serial.println("GPS RTC sync failed");
    }
}

void processNtpTimeSync() {
    if (!ntpSyncPending) return;
    ntpSyncPending = false;

    const time_t now = time(nullptr);
    struct tm utc = {};
    if (now < 1577836800 || gmtime_r(&now, &utc) == nullptr ||
        !isValidCalendarDate(utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday)) {
        Serial.println("NTP system clock sync invalid");
        return;
    }

    ntpClockTrusted = true;
    if (M5.Rtc.isEnabled() && !M5.Rtc.setDateTime(&utc)) {
        Serial.println("NTP RTC sync failed");
    }
}

uint32_t unixTime() {
    struct tm utc;
    if (!readUtcTime(utc)) return millis() / 1000;
    return unixTimeFromUtc(utc);
}

// RFC 4180: double embedded quotes; drop line breaks.
String csvEscape(const String &value) {
    String result;
    result.reserve(value.length() + 4);
    for (size_t i = 0; i < value.length(); ++i) {
        const char c = value[i];
        if (c == '"') result += '"';
        if (c == '\r' || c == '\n') continue;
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
    const uint32_t idleTimeoutMs = settings.displayIdleTimeoutSeconds * 1000UL;
    const bool wifiIdle = now - lastWifiRecordMs >= idleTimeoutMs;
    const bool gpsUnavailable = gpsNoFixTiming &&
        now - gpsNoFixSince >= idleTimeoutMs;
    return wifiIdle || gpsUnavailable;
}

void setDisplayAwake(bool awake, uint32_t now) {
    if (screenAwake == awake) return;
    screenAwake = awake;
    if (awake) {
        M5.Lcd.wakeup();
        M5.Lcd.setBrightness(displayBrightness);
        Serial.println("Display awake");
        screenAwakeSince = now;
        renderedUiTheme = -1;
        renderedScreen = -1;
    } else {
        M5.Lcd.setBrightness(0);
        Serial.println("Display idle");
    }
}

String isoTime() {
    struct tm utc;
    if (!readUtcTime(utc)) return String(millis());
    char buffer[32];
    strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return String(buffer);
}

// WiGLE CSV FirstSeen: "YYYY-MM-DD hh:mm:ss", UTC.
String wigleTime() {
    struct tm utc;
    if (!readUtcTime(utc)) return String(millis());
    char buffer[20];
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &utc);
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
    return String("Basic ") + settings.wigleToken;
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
    if (WiFi.SSID(index) != settings.homeSsid) return false;
    if (settings.homeBssid.length() == 0) return true;
    return WiFi.BSSIDstr(index).equalsIgnoreCase(settings.homeBssid);
}

bool isExcludedSsid(const String &ssid) {
    for (const String &excluded : settings.excludedSsids) {
        if (ssid == excluded) return true;
    }
    return false;
}

uint64_t bssidKey(const uint8_t *b) {
    uint64_t key = 0;
    for (int i = 0; i < 6; ++i) key = (key << 8) | b[i];
    return key;
}

// Parses "aa:bb:cc:dd:ee:ff" starting at offset.
bool parseBssidKey(const String &text, int offset, uint64_t &key) {
    if (offset < 0 || text.length() < static_cast<size_t>(offset) + 17) return false;
    uint8_t bytes[6];
    for (int i = 0; i < 6; ++i) {
        const int position = offset + i * 3;
        if (!isxdigit((unsigned char)text[position]) ||
            !isxdigit((unsigned char)text[position + 1]) ||
            (i < 5 && text[position + 2] != ':')) return false;
        const char hex[3] = {text[position], text[position + 1], '\0'};
        bytes[i] = (uint8_t)strtoul(hex, nullptr, 16);
    }
    key = bssidKey(bytes);
    return true;
}

bool bssidSeen(const std::vector<uint64_t> &seen, uint64_t key) {
    return std::binary_search(seen.begin(), seen.end(), key);
}

void rememberBssid(std::vector<uint64_t> &seen, uint64_t key) {
    const auto position = std::lower_bound(seen.begin(), seen.end(), key);
    if (position == seen.end() || *position != key) seen.insert(position, key);
}

// Rebuilds a dedup set from a pending log so reboots do not re-log APs.
// marker is the text that precedes the BSSID on each line ("" = line start).
void loadLoggedBssids(const char *path, const char *marker,
                      std::vector<uint64_t> &seen) {
    seen.clear();
    if (!LittleFS.exists(path)) return;
    File file = LittleFS.open(path, FILE_READ);
    if (!file) {
        lastStatus = "AP log read failed";
        Serial.printf("Could not read %s for AP deduplication\n", path);
        return;
    }
    const size_t markerLength = strlen(marker);
    while (file.available()) {
        const String line = file.readStringUntil('\n');
        const int found = markerLength == 0 ? 0 : line.indexOf(marker);
        uint64_t key;
        if (found >= 0 && parseBssidKey(line, found + markerLength, key))
            rememberBssid(seen, key);
    }
    file.close();
    Serial.printf("Loaded %u logged BSSIDs from %s\n", (unsigned)seen.size(), path);
}

bool storageHasRoom() {
    return LittleFS.totalBytes() - LittleFS.usedBytes() >= kMinFreeStorageBytes;
}

// Skip fixes while stationary so a parked device does not fill its storage.
bool shouldLogGpsRecord() {
    if (!hasLastGpsLogLocation) return true;
    const double latitude = gps.location.lat();
    const double longitude = gps.location.lng();
    if (latitude == lastGpsLogLatitude && longitude == lastGpsLogLongitude)
        return false;
    const double distanceMeters = TinyGPSPlus::distanceBetween(
        lastGpsLogLatitude, lastGpsLogLongitude, latitude, longitude);
    return distanceMeters >= kMinGpsMovementMeters;
}

void appendGpsRecord() {
    if (!loggingEnabled || !hasValidFix()) return;
    if (!storageHasRoom()) {
        lastStatus = "Storage full; GPS skipped";
        return;
    }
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
    const size_t serializedBytes = serializeJson(doc, file);
    const size_t lineEndingBytes = file.println();
    file.close();
    if (serializedBytes == 0 || lineEndingBytes == 0) {
        lastStatus = "GPS record write failed";
        return;
    }
    lastGpsLogLatitude = gps.location.lat();
    lastGpsLogLongitude = gps.location.lng();
    hasLastGpsLogLocation = true;
    ++gpsRecords;
}

void writeWigleHeader(File &file) {
    file.println("WigleWifi-1.6,appRelease=GPS-Wigle-M5,model=M5StickC Plus2,release=1.0,device=ESP32,display=SPI TFT,board=M5StickC Plus2,brand=M5Stack,star=Sol,body=3,subBody=0");
    file.println("MAC,SSID,AuthMode,FirstSeen,Channel,Frequency,RSSI,CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,RCOIs,MfgrId,Type");
}

// Returns a closed File when server AP logging is disabled or the log is full,
// so a server that rejects AP records cannot exhaust storage.
File openServerWifiLog() {
    if (settings.gpsApiUrl.length() == 0) return File();
    File file = LittleFS.open(kServerWifiPath, FILE_APPEND);
    if (!file) {
        Serial.println("Could not open wifi.jsonl; AP records for the server skipped");
        return File();
    }
    if (file.size() >= kMaxServerWifiLogBytes) {
        file.close();
        Serial.println("wifi.jsonl is full; AP records for the server paused until upload");
        return File();
    }
    return file;
}

bool appendServerWifiRecord(File &file, int index, const String &ssid,
                            const String &mac, const String &timestamp,
                            uint32_t tst, double alt, double acc) {
    JsonDocument doc;
    doc["_type"] = "wifi";
    doc["tid"] = "M5";
    doc["tst"] = tst;
    doc["ts"] = timestamp;
    doc["bssid"] = mac;
    doc["ssid"] = ssid;
    doc["rssi"] = WiFi.RSSI(index);
    doc["ch"] = WiFi.channel(index);
    doc["auth"] = authMode(WiFi.encryptionType(index));
    doc["lat"] = gps.location.lat();
    doc["lon"] = gps.location.lng();
    doc["alt"] = alt;
    doc["acc"] = acc;
    const size_t serializedBytes = serializeJson(doc, file);
    return serializedBytes > 0 && file.println() > 0;
}

void appendWifiRecords(int count) {
    if (!hasValidFix()) return;
    if (!storageHasRoom()) {
        lastStatus = "Storage full; APs skipped";
        return;
    }
    File file;
    File server = openServerWifiLog();

    const String timestamp = isoTime();
    const String wigleTimestamp = wigleTime();
    const uint32_t tst = unixTime();
    const double alt = gps.altitude.isValid() ? gps.altitude.meters() : 0.0;
    const double acc = gps.hdop.isValid() ? gps.hdop.hdop() : 0.0;
    const uint32_t recordsBefore = wifiRecords;
    uint32_t serverAdded = 0;
    for (int i = 0; i < count; ++i) {
        const String ssid = WiFi.SSID(i);
        if (isHomeNetwork(i) || isExcludedSsid(ssid)) continue;
        // Deduplicate by BSSID: one SSID is often broadcast by many APs.
        const uint8_t *bssid = WiFi.BSSID(i);
        if (bssid == nullptr) continue;
        const uint64_t key = bssidKey(bssid);
        const String mac = WiFi.BSSIDstr(i);
        if (!bssidSeen(wigleBssids, key)) {
            // Open only for a new AP so no header-only file is created.
            if (!file) {
                file = LittleFS.open(kWiglePath, FILE_APPEND);
                if (!file) {
                    lastStatus = "Wigle file open failed";
                    return;
                }
                if (file.size() == 0) writeWigleHeader(file);
            }
            const int channel = WiFi.channel(i);
            const int frequency = channel == 14 ? 2484 : 2407 + channel * 5;
            const int written = file.printf(
                "%s,\"%s\",[%s],%s,%d,%d,%ld,%.6f,%.6f,%.2f,%.2f,,,WIFI\n",
                mac.c_str(), csvEscape(ssid).c_str(),
                authMode(WiFi.encryptionType(i)).c_str(), wigleTimestamp.c_str(),
                channel, frequency, (long)WiFi.RSSI(i), gps.location.lat(),
                gps.location.lng(), alt, acc);
            if (written <= 0) {
                lastStatus = "Wigle record write failed";
            } else {
                rememberBssid(wigleBssids, key);
                ++wifiRecords;
            }
        }
        if (server && !bssidSeen(serverBssids, key)) {
            if (appendServerWifiRecord(server, i, ssid, mac, timestamp, tst, alt, acc)) {
                rememberBssid(serverBssids, key);
                ++serverAdded;
            } else {
                lastStatus = "Server AP record write failed";
            }
        }
    }
    if (file) file.close();
    if (server) server.close();
    if (wifiRecords != recordsBefore || serverAdded > 0) {
        lastWifiRecordMs = millis();
        Serial.printf("Logged %lu new APs to WiGLE CSV, %lu to wifi.jsonl\n",
                      (unsigned long)(wifiRecords - recordsBefore),
                      (unsigned long)serverAdded);
    }
}

void scanNetworks() {
    const int count = WiFi.scanNetworks(false, true);
    const bool fixAvailable = hasValidFix();
    latestAccessPoints.clear();
    homeAvailable = false;
    for (int i = 0; i < count; ++i) {
        if (isHomeNetwork(i)) homeAvailable = true;
        const String ssid = WiFi.SSID(i);
        if (ssid.length() > 0) lastWifiName = ssid;
        latestAccessPoints.push_back({
            ssid,
            fixAvailable ? gps.location.lat() : 0,
            fixAvailable ? gps.location.lng() : 0,
            fixAvailable
        });
    }
    if (count > 0 && fixAvailable) appendWifiRecords(count);
    WiFi.scanDelete();
    lastStatus = count > 0 && !fixAvailable
        ? "GPS unavailable; APs skipped"
        : String("Scanned ") + count + " APs";
}

void mqttPublishStat(String deviceName, String topicPostFix, String value, bool retain) {
    if (!mqttClient.connected()) return;
    const String fullTopic = "stat/" + deviceName + "/" + topicPostFix;
    mqttClient.publish(fullTopic.c_str(), value.c_str(), retain);
    Serial.println("Published to topic: " + fullTopic + " payload: " + value);
}

void mqttTransmitInitStat(String deviceName) {
    Serial.println("Transmitting init status: "+deviceName);
    mqttPublishStat(deviceName, "init", "{\"value1\":\"" + WiFi.localIP().toString() + 
                    "\",\"value2\":\"" + WiFi.macAddress() + 
                    "\",\"value3\":\"" + deviceName + "\"}", false);
}

bool mqttConnect() {
    if (settings.mqttDeviceName.length() == 0 || settings.mqttServer.length() == 0) {
        mqttConnected = false;
        return false;
    }
    
    mqttClient.setServer(settings.mqttServer.c_str(), settings.mqttPort);
    
    char clientId[64];
    snprintf(clientId, sizeof(clientId), "esp32_%s_%06X", 
             settings.mqttDeviceName.c_str(), ESP.getEfuseMac() & 0xFFFFFF);
    
    if (settings.mqttUsername.length() > 0) {
        mqttClient.connect(clientId, settings.mqttUsername.c_str(), 
                          settings.mqttPassword.c_str());
    } else {
        mqttClient.connect(clientId);
    }
    
    mqttConnected = mqttClient.connected();
    if (mqttConnected) {
        Serial.printf("MQTT connected to %s:%u\n", settings.mqttServer.c_str(), settings.mqttPort);
        mqttTransmitInitStat(settings.mqttDeviceName);
    }
    return mqttConnected;
}

void mqttUpdate() {
    if (settings.mqttDeviceName.length() == 0 || settings.mqttServer.length() == 0) return;
    
    if (!mqttClient.connected()) {
        mqttConnected = false;
        if (homeConnected) {
            mqttConnect();
        }
    } else {
        mqttClient.loop();
    }
}

bool connectHome() {
    if (settings.homeSsid.length() == 0) return false;
    WiFi.mode(WIFI_STA);
    WiFi.begin(settings.homeSsid.c_str(), settings.homePassword.c_str());
    const uint32_t deadline = millis() + settings.homeConnectTimeoutSeconds * 1000UL;
    while (WiFi.status() != WL_CONNECTED && millis() < deadline) delay(100);
    homeConnected = WiFi.status() == WL_CONNECTED;
    if (homeConnected && !ntpSyncStarted) {
        sntp_set_time_sync_notification_cb(onNtpTimeSync);
        configTime(0, 0, "pool.ntp.org", "time.nist.gov");
        ntpSyncStarted = true;
    }
    if (homeConnected) {
        mqttConnect();
    }
    return homeConnected;
}

bool uploadWigle() {
    if (settings.wigleToken.length() == 0 || !LittleFS.exists(kWiglePath)) return true;
    if (lastWigleUpload != 0 && millis() - lastWigleUpload < kWigleUploadIntervalMs) {
        Serial.println("WiGLE upload deferred: last one was under an hour ago");
        return true;
    }
    File file = LittleFS.open(kWiglePath, FILE_READ);
    if (!file) return false;

    WiFiClientSecure client;
    // The default 1 s read timeout is shorter than WiGLE's processing time,
    // which made successful uploads look failed and repeat.
    client.setTimeout(15000);
    client.setInsecure();
    if (!client.connect(kWigleHost, 443)) {
        Serial.println("WiGLE upload failed: TLS connection failed");
        file.close();
        return false;
    }
    // Counts even if the response is lost: WiGLE may already have the file.
    lastWigleUpload = millis();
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
    if (response.indexOf("\"success\":true") < 0 && response.indexOf(" 200 ") < 0) {
        Serial.println("WiGLE upload failed: server response did not confirm success");
        return false;
    }
    if (!LittleFS.remove(kWiglePath)) {
        Serial.println("WiGLE upload succeeded but wardrive.csv could not be removed");
        return false;
    }
    if (wigleBssids.size() > kMaxRememberedBssids) wigleBssids.clear();
    Serial.println("WiGLE upload succeeded; wardrive.csv removed");
    return true;
}

bool postRecords(const String &body, bool asJson, const char *label,
                 size_t records) {
    WiFiClientSecure secure;
    secure.setInsecure();
    WiFiClient plain;
    HTTPClient http;
    const bool isHttps = settings.gpsApiUrl.startsWith("https://");
    http.setConnectTimeout(15000);
    http.setTimeout(15000);
    const uint32_t startedAt = millis();
    const bool begun = isHttps
        ? http.begin(secure, settings.gpsApiUrl)
        : http.begin(plain, settings.gpsApiUrl);
    if (!begun) {
        Serial.printf("%s upload failed: HTTPClient could not parse the endpoint URL\n", label);
        return false;
    }
    http.addHeader("Content-Type", asJson ? "application/json" : "application/jsonl");
    if (settings.gpsApiBearerToken.length() > 0)
        http.addHeader("Authorization", String("Bearer ") + settings.gpsApiBearerToken);
    const int code = http.POST(body);
    String response = code > 0 ? http.getString() : http.errorToString(code);
    http.end();
    if (response.length() > 160) response = response.substring(0, 160);
    response.replace('\r', ' ');
    response.replace('\n', ' ');
    Serial.printf("%s upload: %u records, %u bytes -> HTTP %d after %lu ms: %s\n",
                  label, (unsigned)records, (unsigned)body.length(), code,
                  (unsigned long)(millis() - startedAt), response.c_str());
    return code >= 200 && code < 300;
}

// Uploads a JSON Lines log in batches so neither device RAM nor the server's
// request limits bound the file size. The file is removed only after every
// batch succeeds; the server deduplicates batches that are sent again.
bool uploadJsonlFile(const char *path, const char *label) {
    if (settings.gpsApiUrl.length() == 0 || !LittleFS.exists(path)) return true;
    File file = LittleFS.open(path, FILE_READ);
    if (!file) {
        Serial.printf("%s upload failed: could not open %s\n", label, path);
        return false;
    }

    const bool asJson = settings.gpsApiFormat == "json";
    String batch;
    batch.reserve(kUploadBatchBytes + 512);
    size_t batchRecords = 0;
    size_t sentRecords = 0;
    size_t skippedLines = 0;
    bool ok = true;
    while (ok) {
        const bool more = file.available();
        if (more) {
            String line = file.readStringUntil('\n');
            line.trim();
            if (line.length() > 0) {
                // A line cut short by power loss would make the server reject
                // the whole batch on every retry, so drop it here instead.
                JsonDocument check;
                if (deserializeJson(check, line) || !check.is<JsonObject>()) {
                    ++skippedLines;
                } else {
                    batch += line;
                    batch += asJson ? ',' : '\n';
                    ++batchRecords;
                }
            }
        }
        if (batchRecords > 0 &&
            (!more || batchRecords >= kUploadBatchRecords ||
             batch.length() >= kUploadBatchBytes)) {
            if (asJson) batch = "[" + batch.substring(0, batch.length() - 1) + "]";
            ok = postRecords(batch, asJson, label, batchRecords);
            if (ok) sentRecords += batchRecords;
            batch = "";
            batchRecords = 0;
        }
        if (!more) break;
    }
    file.close();
    if (skippedLines > 0)
        Serial.printf("%s upload: skipped %u unreadable lines in %s\n", label,
                      (unsigned)skippedLines, path);
    if (!ok) {
        Serial.printf("%s upload incomplete after %u records; %s kept for retry\n",
                      label, (unsigned)sentRecords, path);
        return false;
    }
    if (!LittleFS.remove(path)) {
        Serial.printf("%s upload succeeded but %s could not be removed\n", label, path);
        return false;
    }
    Serial.printf("%s upload succeeded: %u records; %s removed\n", label,
                  (unsigned)sentRecords, path);
    return true;
}

void uploadPending() {
    if (!homeConnected || millis() - lastUploadAttempt < settings.uploadRetrySeconds * 1000UL) return;
    lastUploadAttempt = millis();
    const bool wigleOk = uploadWigle();
    const bool gpsOk = uploadJsonlFile(kGpsPath, "GPS");
    const bool wifiOk = uploadJsonlFile(kServerWifiPath, "AP");
    if (wifiOk) serverBssids.clear();
    lastStatus = wigleOk && gpsOk && wifiOk ? "Uploads complete" : "Upload retry pending";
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

    const int16_t statusBarHeight = 18;
    const int16_t statusBarY = M5.Lcd.height() - statusBarHeight - 5;
    M5.Lcd.fillRoundRect(7, statusBarY, M5.Lcd.width() - 14,
                         statusBarHeight, 4, theme.panel);
    M5.Lcd.drawRoundRect(7, statusBarY, M5.Lcd.width() - 14,
                         statusBarHeight, 4, theme.muted);

    invalidateUiText();
    renderedScreen = 0;
    renderedUiTheme = currentTheme;
}

void drawMenuFrame(const UiTheme &theme) {
    drawUiHeader(theme);
    renderedMenuHeader = "";

    invalidateUiText();
    renderedScreen = 1;
    renderedUiTheme = currentTheme;
}

void drawMenuHeader(const UiTheme &theme) {
    String label = "MENU";
    if (homeConnected) label += " - " + WiFi.localIP().toString();
    if (renderedMenuHeader == label) return;

    M5.Lcd.fillRect(0, 26, M5.Lcd.width(), 14, theme.background);
    M5.Lcd.setTextColor(theme.muted, theme.background);
    M5.Lcd.setTextSize(1);
    M5.Lcd.setCursor(10, 30);
    M5.Lcd.print(label);
    renderedMenuHeader = label;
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

String htmlEscape(const String &value) {
    String escaped;
    escaped.reserve(value.length() + 8);
    for (size_t i = 0; i < value.length(); ++i) {
        switch (value[i]) {
            case '&': escaped += F("&amp;"); break;
            case '<': escaped += F("&lt;"); break;
            case '>': escaped += F("&gt;"); break;
            case '"': escaped += F("&quot;"); break;
            case '\'': escaped += F("&#39;"); break;
            default: escaped += value[i]; break;
        }
    }
    return escaped;
}

bool parseExcludedSsids(const String &input, std::vector<String> &result,
                        String &error) {
    result.clear();
    size_t start = 0;
    while (start <= input.length()) {
        const int newline = input.indexOf('\n', start);
        String ssid = newline < 0
            ? input.substring(start)
            : input.substring(start, static_cast<size_t>(newline));
        if (ssid.endsWith("\r")) ssid.remove(ssid.length() - 1);
        if (ssid.length() > 32) {
            error = "AP names must be at most 32 characters.";
            return false;
        }
        if (ssid.length() > 0) {
            bool duplicate = false;
            for (const String &existing : result) {
                if (existing == ssid) duplicate = true;
            }
            if (!duplicate) {
                if (result.size() >= kMaxExcludedSsids) {
                    error = "The AP exclusion list is limited to 32 names.";
                    return false;
                }
                result.push_back(ssid);
            }
        }
        if (newline < 0) break;
        start = static_cast<size_t>(newline) + 1;
    }
    return true;
}

String serializeExcludedSsids(const std::vector<String> &ssids) {
    JsonDocument document;
    JsonArray list = document.to<JsonArray>();
    for (const String &ssid : ssids) list.add(ssid);
    String serialized;
    serializeJson(document, serialized);
    return serialized;
}

uint32_t boundedSeconds(uint32_t value, uint32_t fallback) {
    return value > 0 && value <= kMaxSettingSeconds ? value : fallback;
}

void loadRuntimeSettings() {
    if (!preferences.begin("mcmd", false)) {
        lastStatus = "Preferences unavailable";
        Serial.println("Preferences initialization failed");
        return;
    }
    preferencesReady = true;

    settings.homeSsid = preferences.getString("home_ssid", HOME_AP_SSID);
    settings.homePassword = preferences.getString("home_pass", HOME_AP_PASSWORD);
    settings.homeBssid = preferences.getString("home_bssid", HOME_AP_BSSID);
    settings.wigleToken = preferences.getString("wigle_token", WIGLE_BASIC_TOKEN);
    settings.gpsApiUrl = preferences.getString("gps_url", GPS_API_URL);
    if (settings.gpsApiUrl == kLegacyGpsApiUrl ||
        settings.gpsApiUrl == String(kLegacyGpsApiUrl) + "/") {
        settings.gpsApiUrl = kGpsApiUrl;
        if (preferences.putString("gps_url", settings.gpsApiUrl) == 0) {
            lastStatus = "GPS endpoint migration failed";
            Serial.println("Could not save migrated GPS endpoint URL");
        } else {
            Serial.println("Migrated GPS endpoint to /ingest/gps");
        }
    }
    settings.gpsApiFormat = preferences.getString("gps_format", GPS_API_FORMAT);
    settings.gpsApiBearerToken = preferences.getString(
        "gps_bearer", defaultGpsApiBearerToken());
    if (!preferences.getBool(kGpsBearerMigrationKey, false)) {
        bool migrationSaved = true;
        if (settings.gpsApiBearerToken.length() == 0 &&
            defaultGpsApiBearerToken()[0] != '\0') {
            settings.gpsApiBearerToken = defaultGpsApiBearerToken();
            if (preferences.putString("gps_bearer", settings.gpsApiBearerToken) == 0) {
                lastStatus = "GPS token migration failed";
                Serial.println("Could not save configured GPS bearer token");
                migrationSaved = false;
            }
        }
        if (migrationSaved &&
            preferences.putBool(kGpsBearerMigrationKey, true) == 0) {
            lastStatus = "GPS token migration failed";
            Serial.println("Could not save GPS token migration state");
        }
    }
    settings.mqttServer = preferences.getString("mqtt_server", MQTT_SERVER);
    settings.mqttPort = preferences.getUShort("mqtt_port", MQTT_PORT);
    settings.mqttUsername = preferences.getString("mqtt_user", MQTT_USERNAME);
    settings.mqttPassword = preferences.getString("mqtt_pass", MQTT_PASSWORD);
    settings.mqttDeviceName = preferences.getString("mqtt_device", MQTT_DEVICE_NAME);
    settings.gpsLogIntervalSeconds = boundedSeconds(
        preferences.getUInt("gps_interval", GPS_LOG_INTERVAL_SECONDS),
        GPS_LOG_INTERVAL_SECONDS);
    settings.wifiScanIntervalSeconds = boundedSeconds(
        preferences.getUInt("wifi_interval", WIFI_SCAN_INTERVAL_SECONDS),
        WIFI_SCAN_INTERVAL_SECONDS);
    settings.homeConnectTimeoutSeconds = boundedSeconds(
        preferences.getUInt("home_timeout", HOME_CONNECT_TIMEOUT_SECONDS),
        HOME_CONNECT_TIMEOUT_SECONDS);
    settings.uploadRetrySeconds = boundedSeconds(
        preferences.getUInt("upload_retry", UPLOAD_RETRY_SECONDS),
        UPLOAD_RETRY_SECONDS);
    settings.displayIdleTimeoutSeconds = boundedSeconds(
        preferences.getUInt("idle_timeout", DISPLAY_IDLE_TIMEOUT_SECONDS),
        DISPLAY_IDLE_TIMEOUT_SECONDS);
    const uint32_t storedTheme = preferences.getUInt("theme", UI_THEME);
    settings.theme = storedTheme < kUiThemeCount ? storedTheme : UI_THEME;
    currentTheme = settings.theme;

    const String storedSsids = preferences.getString("exclude_ssids", "[]");
    JsonDocument document;
    const DeserializationError error = deserializeJson(document, storedSsids);
    if (error || !document.is<JsonArray>()) {
        lastStatus = "Saved AP exclusion list is invalid";
        Serial.printf("Could not load AP exclusion list: %s\n",
                      error ? error.c_str() : "expected JSON array");
        return;
    }
    for (JsonVariantConst item : document.as<JsonArrayConst>()) {
        if (!item.is<const char *>()) continue;
        const String ssid = item.as<const char *>();
        if (ssid.length() <= 32 && !isExcludedSsid(ssid) &&
            settings.excludedSsids.size() < kMaxExcludedSsids) {
            settings.excludedSsids.push_back(ssid);
        }
    }
}

bool saveRuntimeSettings(const RuntimeSettings &candidate) {
    if (!preferencesReady) return false;

    const auto putString = [](const char *key, const String &value) {
        const String missing = "__mcmd_missing__";
        const size_t written = preferences.putString(key, value);
        if (value.length() > 0 && written == 0) return false;
        return preferences.getString(key, missing) == value;
    };
    bool saved = true;
    saved &= putString("home_ssid", candidate.homeSsid);
    saved &= putString("home_pass", candidate.homePassword);
    saved &= putString("home_bssid", candidate.homeBssid);
    saved &= putString("wigle_token", candidate.wigleToken);
    saved &= putString("gps_url", candidate.gpsApiUrl);
    saved &= putString("gps_format", candidate.gpsApiFormat);
    saved &= putString("gps_bearer", candidate.gpsApiBearerToken);
    saved &= putString("mqtt_server", candidate.mqttServer);
    saved &= putString("mqtt_user", candidate.mqttUsername);
    saved &= putString("mqtt_pass", candidate.mqttPassword);
    saved &= putString("mqtt_device", candidate.mqttDeviceName);
    saved &= preferences.putUShort("mqtt_port", candidate.mqttPort) > 0;
    saved &= preferences.putUInt("gps_interval", candidate.gpsLogIntervalSeconds) > 0;
    saved &= preferences.putUInt("wifi_interval", candidate.wifiScanIntervalSeconds) > 0;
    saved &= preferences.putUInt("home_timeout", candidate.homeConnectTimeoutSeconds) > 0;
    saved &= preferences.putUInt("upload_retry", candidate.uploadRetrySeconds) > 0;
    saved &= preferences.putUInt("idle_timeout", candidate.displayIdleTimeoutSeconds) > 0;
    saved &= preferences.putUInt("theme", candidate.theme) > 0;
    saved &= preferences.putString("exclude_ssids",
                                   serializeExcludedSsids(candidate.excludedSsids)) > 0;
    return saved;
}

String formatUptime() {
    uint32_t seconds = millis() / 1000UL;
    const uint32_t days = seconds / 86400UL;
    seconds %= 86400UL;
    const uint32_t hours = seconds / 3600UL;
    seconds %= 3600UL;
    const uint32_t minutes = seconds / 60UL;
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "%lu d %02lu:%02lu",
             static_cast<unsigned long>(days),
             static_cast<unsigned long>(hours),
             static_cast<unsigned long>(minutes));
    return String(buffer);
}

void sendDashboard() {
    static const char dashboard[] PROGMEM = R"MCMD(
<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark"><title>MCMD Bruce</title>
<style>
:root{color-scheme:dark;--bg:#090e18;--panel:#111a29;--line:#25354c;--muted:#91a4bc;--text:#eaf2ff;--cyan:#51e2d0;--blue:#69a8ff;--green:#73e0a1;--red:#ff8c8c}
*{box-sizing:border-box}body{margin:0;background:radial-gradient(ellipse at 85% 0%,#17354b 0,transparent 36%),var(--bg);color:var(--text);font:15px/1.5 system-ui,-apple-system,Segoe UI,sans-serif}
.wrap{width:min(1080px,100% - 32px);margin:32px auto 48px}.top{display:flex;align-items:center;justify-content:space-between;gap:16px;margin-bottom:24px}
.brand{display:flex;align-items:center;gap:14px}.logo{width:46px;height:46px;border-radius:14px;display:grid;place-items:center;background:linear-gradient(135deg,var(--cyan),var(--blue));color:#08121b;font-weight:900;letter-spacing:-1px}
h1{font-size:clamp(23px,4vw,32px);letter-spacing:-.7px;margin:0}.sub,.hint{color:var(--muted);font-size:13px}.online{border:1px solid #285949;background:#10271f;color:var(--green);padding:7px 12px;border-radius:99px;font-size:12px;white-space:nowrap}
.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px;margin:18px 0 24px}.card,.section{background:linear-gradient(145deg,#141f31,var(--panel));border:1px solid var(--line);border-radius:16px}
.card{padding:16px;min-height:108px}.label{color:var(--muted);font-size:12px;text-transform:uppercase;letter-spacing:1px}.value{font-size:21px;font-weight:700;overflow-wrap:anywhere;margin-top:8px}.value.small{font-size:16px}
.section{padding:22px;margin-top:16px}.section h2{font-size:17px;margin:0 0 16px}.fields{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:14px}
.table-wrap{overflow-x:auto}table{width:100%;border-collapse:collapse;text-align:left}th,td{padding:10px 12px;border-bottom:1px solid var(--line);overflow-wrap:anywhere}th{color:var(--muted);font-size:12px;text-transform:uppercase;letter-spacing:.7px}td{font-variant-numeric:tabular-nums}tbody tr:last-child td{border-bottom:0}
.ap-add{width:34px;height:34px;padding:0;border:1px solid var(--line);border-radius:8px;background:#1a293d;color:var(--cyan);font-size:20px;line-height:1;cursor:pointer}.ap-add:disabled{opacity:.6;cursor:default}
label{display:block;color:#cad7e8;font-size:13px}input,select,textarea{width:100%;margin-top:6px;border:1px solid #344760;border-radius:9px;background:#0b1320;color:var(--text);padding:10px 11px;font:inherit;outline:none}
input:focus,select:focus,textarea:focus{border-color:var(--cyan);box-shadow:0 0 0 3px #51e2d022}textarea{resize:vertical;min-height:116px;font-family:ui-monospace,SFMono-Regular,Consolas,monospace}
.hint{margin-top:5px}.secret{display:flex;align-items:center;gap:7px;margin-top:7px;font-size:12px;color:var(--muted)}.secret input{width:auto;margin:0}
.actions{display:flex;align-items:center;justify-content:space-between;gap:12px;margin-top:20px}.button{border:0;border-radius:10px;background:linear-gradient(110deg,var(--cyan),var(--blue));color:#06121b;font-weight:800;padding:12px 18px;font:inherit;cursor:pointer}
.foot{color:var(--muted);font-size:12px;margin-top:16px}.foot strong{color:#d6e5f8}
@media(max-width:720px){.grid{grid-template-columns:repeat(2,minmax(0,1fr))}.wrap{margin-top:20px}}
@media(max-width:500px){.grid,.fields{grid-template-columns:1fr}.top{align-items:flex-start}.online{font-size:11px}}
</style></head><body><main class="wrap">
<header class="top"><div class="brand"><div class="logo">MB</div><div><h1>MCMD Bruce</h1><div class="sub">GPS &amp; Wi-Fi field console</div></div></div><div id="statsStatus" class="online">● HOME NETWORK</div></header>
<section class="grid">
<article class="card"><div class="label">GPS status</div><div id="gpsFix" class="value">{{GPS_FIX}}</div><div class="hint"><span id="satellites">{{SATELLITES}}</span> satellites · {{CLOCK}}</div></article>
<article class="card"><div class="label">Wi-Fi records</div><div id="wifiRecords" class="value">{{WIFI_RECORDS}}</div><div class="hint">Since boot</div></article>
<article class="card"><div class="label">GPS records</div><div id="gpsRecords" class="value">{{GPS_RECORDS}}</div><div class="hint">Since boot</div></article>
<article class="card"><div class="label">Most recent AP</div><div id="lastAp" class="value small">{{LAST_AP}}</div><div class="hint">Scanned name</div></article>
<article class="card"><div class="label">Device address</div><div id="ipAddress" class="value small">{{IP_ADDRESS}}</div><div class="hint">Local network only</div></article>
<article class="card"><div class="label">Uptime</div><div id="uptime" class="value small">{{UPTIME}}</div><div class="hint">Device runtime</div></article>
</section>
<section class="section"><h2>Latest Wi-Fi scan</h2><div class="table-wrap"><table><thead><tr><th>AP name</th><th>GPS coordinates</th><th>Whitelist</th></tr></thead><tbody id="accessPoints"><tr><td colspan="3" class="hint">Waiting for scan data</td></tr></tbody></table></div></section>
<form method="post" action="/save">
<input type="hidden" name="csrf" value="{{CSRF}}">
<section class="section"><h2>Home network</h2><div class="fields">
<label>Home AP name<input name="home_ssid" maxlength="32" required value="{{HOME_SSID}}"></label>
<label>Home AP password<input name="home_pass" type="password" maxlength="63" autocomplete="new-password" placeholder="Leave blank to keep current"></label>
<label class="secret"><input type="checkbox" name="clear_home_pass" value="1"> Clear saved home password</label>
<label>Optional AP BSSID<input name="home_bssid" maxlength="17" value="{{HOME_BSSID}}" placeholder="00:11:22:33:44:55"></label>
</div></section>
<section class="section"><h2>Upload destinations</h2><div class="fields">
<label>WiGLE basic token<input name="wigle_token" type="password" maxlength="512" autocomplete="new-password" placeholder="Leave blank to keep current"></label>
<label class="secret"><input type="checkbox" name="clear_wigle_token" value="1"> Clear saved WiGLE token</label>
<label>GPS endpoint URL<input name="gps_url" maxlength="512" value="{{GPS_URL}}" placeholder="Empty disables GPS uploads"></label>
<label>GPS payload format<select name="gps_format"><option value="owntracks" {{FMT_OWNTRACKS}}>OwnTracks JSON Lines</option><option value="json" {{FMT_JSON}}>JSON array</option></select></label>
<label>GPS bearer token<input name="gps_bearer" type="password" maxlength="512" autocomplete="new-password" placeholder="Leave blank to keep current"></label>
<label class="secret"><input type="checkbox" name="clear_gps_bearer" value="1"> Clear saved bearer token</label>
</div></section>
<section class="section"><h2>MQTT configuration</h2><div class="fields">
<label>MQTT server address<input name="mqtt_server" type="text" maxlength="128" value="{{MQTT_SERVER}}"></label>
<label>MQTT port<input name="mqtt_port" type="number" min="1" max="65535" value="{{MQTT_PORT}}"></label>
<label>MQTT device name<input name="mqtt_device" type="text" maxlength="128" value="{{MQTT_DEVICE}}"></label>
<label>MQTT username (optional)<input name="mqtt_user" type="text" maxlength="128" value="{{MQTT_USER}}"></label>
<label class="secret"><input type="checkbox" name="clear_mqtt_pass" value="1"> Clear saved MQTT password</label>
<label class="secret">MQTT password (optional)<input name="mqtt_pass" type="password" maxlength="128" value=""></label>
<div class="hint">MQTT connects only when on the home network. Leave server address empty to disable.</div>
</div></section>
<section class="section"><h2>Device behavior</h2><div class="fields">
<label>GPS log interval (seconds)<input name="gps_interval" type="number" min="1" max="3600" required value="{{GPS_INTERVAL}}"></label>
<label>Wi-Fi scan interval (seconds)<input name="wifi_interval" type="number" min="1" max="3600" required value="{{WIFI_INTERVAL}}"></label>
<label>Upload retry interval (seconds)<input name="upload_retry" type="number" min="1" max="3600" required value="{{UPLOAD_RETRY}}"></label>
<label>Home connect timeout (seconds)<input name="home_timeout" type="number" min="1" max="3600" required value="{{HOME_TIMEOUT}}"></label>
<label>Display idle timeout (seconds)<input name="idle_timeout" type="number" min="1" max="3600" required value="{{IDLE_TIMEOUT}}"></label>
<label>Startup theme<select name="theme"><option value="0" {{THEME_0}}>Cyber</option><option value="1" {{THEME_1}}>Amber</option><option value="2" {{THEME_2}}>Matrix</option></select></label>
</div></section>
<section class="section"><h2>AP names to never log</h2>
<label>One exact SSID per line<textarea name="exclude_ssids" maxlength="1200" placeholder="Guest Wi-Fi&#10;Private network">{{EXCLUDED_SSIDS}}</textarea></label>
<div class="hint">Matching is case-sensitive. Up to 32 names; excluded APs are omitted from the WiGLE log.</div></section>
<div class="actions"><button class="button" type="submit">Save settings &amp; restart</button><span class="hint">Configuration is stored on the device.</span></div>
</form>
<p class="foot"><strong>Network access:</strong> No login is required. Anyone on the home LAN can view stats and change settings. HTTP is unencrypted; do not expose port 80 to the internet.</p>
</main><script>
function renderAccessPoints(accessPoints){const body=document.getElementById('accessPoints');body.replaceChildren();if(!accessPoints.length){const row=body.insertRow();const cell=row.insertCell();cell.colSpan=3;cell.className='hint';cell.textContent='No access points found in the latest scan';return;}for(const ap of accessPoints){const row=body.insertRow();row.insertCell().textContent=ap.ssid||'(hidden SSID)';row.insertCell().textContent=ap.has_location?`${Number(ap.latitude).toFixed(6)}, ${Number(ap.longitude).toFixed(6)}`:'No GPS fix at scan';const cell=row.insertCell();const button=document.createElement('button');button.type='button';button.className='ap-add';button.textContent=ap.excluded?'✓':'+';button.disabled=ap.excluded||!ap.ssid;button.title=ap.excluded?'Already on the never-log list':ap.ssid?'Add AP name to the never-log list':'Hidden AP has no name';button.setAttribute('aria-label',button.title);if(ap.ssid&&!ap.excluded)button.addEventListener('click',()=>addApToWhitelist(ap.ssid,button));cell.appendChild(button);}}
async function addApToWhitelist(ssid,button){button.disabled=true;try{const csrf=document.querySelector('input[name="csrf"]').value;const response=await fetch('/api/whitelist',{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams({ssid,csrf})});const message=await response.text();if(!response.ok)throw new Error(message||'Could not add AP name');button.textContent='✓';button.title=message;button.setAttribute('aria-label',message);const list=document.querySelector('textarea[name="exclude_ssids"]');const names=list.value.split(/\r?\n/);if(!names.includes(ssid))list.value+=(list.value?'\n':'')+ssid;}catch(error){button.disabled=false;alert(error.message);}}
async function refreshStats(){try{const r=await fetch('/api/stats',{cache:'no-store'});if(!r.ok)throw new Error('stats request failed');const s=await r.json();document.getElementById('gpsFix').textContent=s.gps_fix?'FIX':'NO FIX';document.getElementById('satellites').textContent=s.satellites;document.getElementById('wifiRecords').textContent=s.wifi_records;document.getElementById('gpsRecords').textContent=s.gps_records;document.getElementById('lastAp').textContent=s.last_ap||'-';document.getElementById('ipAddress').textContent=s.ip;document.getElementById('uptime').textContent=s.uptime;renderAccessPoints(s.access_points||[]);document.getElementById('statsStatus').textContent='● LIVE';}catch(e){document.getElementById('statsStatus').textContent='● STATS OFFLINE';}}
setInterval(refreshStats,5000);
</script></body></html>
)MCMD";

    String page = FPSTR(dashboard);
    page.replace("{{GPS_FIX}}", hasValidFix() ? "FIX" : "NO FIX");
    page.replace("{{SATELLITES}}",
                 String(gps.satellites.isValid() ? gps.satellites.value() : 0));
    page.replace("{{CLOCK}}", htmlEscape(displayClock()));
    page.replace("{{WIFI_RECORDS}}", String(static_cast<unsigned long>(wifiRecords)));
    page.replace("{{GPS_RECORDS}}", String(static_cast<unsigned long>(gpsRecords)));
    page.replace("{{LAST_AP}}", htmlEscape(lastWifiName));
    page.replace("{{IP_ADDRESS}}", WiFi.localIP().toString());
    page.replace("{{UPTIME}}", formatUptime());
    page.replace("{{CSRF}}", webCsrfToken);
    page.replace("{{HOME_SSID}}", htmlEscape(settings.homeSsid));
    page.replace("{{HOME_BSSID}}", htmlEscape(settings.homeBssid));
    page.replace("{{GPS_URL}}", htmlEscape(settings.gpsApiUrl));
    page.replace("{{MQTT_SERVER}}", htmlEscape(settings.mqttServer));
    page.replace("{{MQTT_PORT}}", String(settings.mqttPort));
    page.replace("{{MQTT_DEVICE}}", htmlEscape(settings.mqttDeviceName));
    page.replace("{{MQTT_USER}}", htmlEscape(settings.mqttUsername));
    page.replace("{{GPS_INTERVAL}}", String(settings.gpsLogIntervalSeconds));
    page.replace("{{WIFI_INTERVAL}}", String(settings.wifiScanIntervalSeconds));
    page.replace("{{UPLOAD_RETRY}}", String(settings.uploadRetrySeconds));
    page.replace("{{HOME_TIMEOUT}}", String(settings.homeConnectTimeoutSeconds));
    page.replace("{{IDLE_TIMEOUT}}", String(settings.displayIdleTimeoutSeconds));
    page.replace("{{FMT_OWNTRACKS}}", settings.gpsApiFormat == "owntracks" ? "selected" : "");
    page.replace("{{FMT_JSON}}", settings.gpsApiFormat == "json" ? "selected" : "");
    page.replace("{{THEME_0}}", currentTheme == 0 ? "selected" : "");
    page.replace("{{THEME_1}}", currentTheme == 1 ? "selected" : "");
    page.replace("{{THEME_2}}", currentTheme == 2 ? "selected" : "");
    page.replace("{{EXCLUDED_SSIDS}}", [&]() {
        String list;
        for (const String &ssid : settings.excludedSsids) {
            if (list.length() > 0) list += '\n';
            list += htmlEscape(ssid);
        }
        return list;
    }());

    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "text/html; charset=utf-8", page);
}

bool readSecondsArgument(const char *name, uint32_t &value) {
    if (!webServer.hasArg(name)) return false;
    const String text = webServer.arg(name);
    if (text.length() == 0) return false;
    for (size_t i = 0; i < text.length(); ++i) {
        if (text[i] < '0' || text[i] > '9') return false;
    }
    const long parsed = text.toInt();
    if (parsed < 1 || parsed > kMaxSettingSeconds) return false;
    value = static_cast<uint32_t>(parsed);
    return true;
}

void sendSettingsError(const String &message) {
    webServer.send(400, "text/plain; charset=utf-8", message);
}

void handleSaveSettings() {
    if (!webServer.hasArg("csrf") || webServer.arg("csrf") != webCsrfToken) {
        webServer.send(403, "text/plain; charset=utf-8", "Invalid form token.");
        return;
    }
    if (!webServer.hasArg("home_ssid") || !webServer.hasArg("home_bssid") ||
        !webServer.hasArg("gps_url") || !webServer.hasArg("gps_format") ||
        !webServer.hasArg("exclude_ssids")) {
        sendSettingsError("Missing one or more settings.");
        return;
    }

    RuntimeSettings candidate = settings;
    candidate.homeSsid = webServer.arg("home_ssid");
    candidate.homeBssid = webServer.arg("home_bssid");
    candidate.gpsApiUrl = webServer.arg("gps_url");
    candidate.gpsApiFormat = webServer.arg("gps_format");
    if (candidate.homeSsid.length() == 0 || candidate.homeSsid.length() > 32 ||
        candidate.homeBssid.length() > 17 ||
        candidate.gpsApiUrl.length() > 512 ||
        (candidate.gpsApiFormat != "owntracks" && candidate.gpsApiFormat != "json")) {
        sendSettingsError("Invalid network or GPS endpoint setting.");
        return;
    }

    const String homePassword = webServer.arg("home_pass");
    const String wigleToken = webServer.arg("wigle_token");
    const String gpsBearer = webServer.arg("gps_bearer");
    if (homePassword.length() > 63 || wigleToken.length() > 512 ||
        gpsBearer.length() > 512) {
        sendSettingsError("A password or token exceeds its allowed length.");
        return;
    }
    if (webServer.hasArg("clear_home_pass")) candidate.homePassword = "";
    else if (homePassword.length() > 0) candidate.homePassword = homePassword;
    if (webServer.hasArg("clear_wigle_token")) candidate.wigleToken = "";
    else if (wigleToken.length() > 0) candidate.wigleToken = wigleToken;
    if (webServer.hasArg("clear_gps_bearer")) candidate.gpsApiBearerToken = "";
    else if (gpsBearer.length() > 0) candidate.gpsApiBearerToken = gpsBearer;

    const String mqttServer = webServer.arg("mqtt_server");
    const String mqttDevice = webServer.arg("mqtt_device");
    const String mqttUser = webServer.arg("mqtt_user");
    const String mqttPass = webServer.arg("mqtt_pass");
    const String mqttPortStr = webServer.arg("mqtt_port");
    if (mqttServer.length() > 128 || mqttDevice.length() > 128 ||
        mqttUser.length() > 128 || mqttPass.length() > 128) {
        sendSettingsError("An MQTT setting exceeds its allowed length.");
        return;
    }
    candidate.mqttServer = mqttServer;
    candidate.mqttDeviceName = mqttDevice;
    candidate.mqttUsername = mqttUser;
    uint16_t mqttPort = candidate.mqttPort;
    if (mqttPortStr.length() > 0) {
        mqttPort = static_cast<uint16_t>(mqttPortStr.toInt());
        if (mqttPort == 0) {
            sendSettingsError("MQTT port must be between 1 and 65535.");
            return;
        }
    }
    candidate.mqttPort = mqttPort;
    if (webServer.hasArg("clear_mqtt_pass")) candidate.mqttPassword = "";
    else if (mqttPass.length() > 0) candidate.mqttPassword = mqttPass;

    String error;
    if (!parseExcludedSsids(webServer.arg("exclude_ssids"),
                            candidate.excludedSsids, error) ||
        !readSecondsArgument("gps_interval", candidate.gpsLogIntervalSeconds) ||
        !readSecondsArgument("wifi_interval", candidate.wifiScanIntervalSeconds) ||
        !readSecondsArgument("upload_retry", candidate.uploadRetrySeconds) ||
        !readSecondsArgument("home_timeout", candidate.homeConnectTimeoutSeconds) ||
        !readSecondsArgument("idle_timeout", candidate.displayIdleTimeoutSeconds)) {
        if (error.length() == 0) error = "Intervals must be between 1 and 3600 seconds.";
        sendSettingsError(error);
        return;
    }
    if (!webServer.hasArg("theme")) {
        sendSettingsError("Missing theme setting.");
        return;
    }
    const String theme = webServer.arg("theme");
    if (theme != "0" && theme != "1" && theme != "2") {
        sendSettingsError("Invalid theme.");
        return;
    }
    candidate.theme = static_cast<uint8_t>(theme.toInt());

    if (!saveRuntimeSettings(candidate)) {
        lastStatus = "Preferences save failed";
        webServer.send(500, "text/plain; charset=utf-8",
                       "Could not save settings to device Preferences.");
        return;
    }
    settings = candidate;
    currentTheme = candidate.theme;
    webServer.send(200, "text/html; charset=utf-8",
        "<!doctype html><meta name=\"viewport\" content=\"width=device-width\">"
        "<title>MCMD Bruce</title><body style=\"background:#090e18;color:#eaf2ff;"
        "font:16px system-ui;padding:3rem\"><h1>Settings saved</h1>"
        "<p>The device is restarting and will reconnect using the saved settings.</p></body>");
    delay(700);
    ESP.restart();
}

void handleStats() {
    JsonDocument stats;
    stats["gps_fix"] = hasValidFix();
    stats["satellites"] = gps.satellites.isValid() ? gps.satellites.value() : 0;
    stats["wifi_records"] = wifiRecords;
    stats["gps_records"] = gpsRecords;
    stats["last_ap"] = lastWifiName;
    stats["ip"] = WiFi.localIP().toString();
    stats["uptime"] = formatUptime();
    stats["clock"] = displayClock();
    JsonArray accessPoints = stats["access_points"].to<JsonArray>();
    for (const ScannedAccessPoint &ap : latestAccessPoints) {
        JsonObject item = accessPoints.add<JsonObject>();
        item["ssid"] = ap.ssid;
        item["excluded"] = isExcludedSsid(ap.ssid);
        item["has_location"] = ap.hasLocation;
        if (ap.hasLocation) {
            item["latitude"] = ap.latitude;
            item["longitude"] = ap.longitude;
        }
    }
    String response;
    serializeJson(stats, response);
    webServer.sendHeader("Cache-Control", "no-store");
    webServer.send(200, "application/json; charset=utf-8", response);
}

void handleAddWhitelistAp() {
    if (!webServer.hasArg("csrf") || webServer.arg("csrf") != webCsrfToken) {
        webServer.send(403, "text/plain; charset=utf-8", "Invalid form token.");
        return;
    }
    if (!webServer.hasArg("ssid")) {
        sendSettingsError("Missing AP name.");
        return;
    }
    const String ssid = webServer.arg("ssid");
    if (ssid.length() == 0 || ssid.length() > 32 ||
        ssid.indexOf('\n') >= 0 || ssid.indexOf('\r') >= 0) {
        sendSettingsError("AP names must be 1 to 32 characters without line breaks.");
        return;
    }
    if (isExcludedSsid(ssid)) {
        webServer.send(200, "text/plain; charset=utf-8", "Already on the never-log list.");
        return;
    }
    if (settings.excludedSsids.size() >= kMaxExcludedSsids) {
        webServer.send(409, "text/plain; charset=utf-8",
                       "The AP exclusion list is limited to 32 names.");
        return;
    }

    RuntimeSettings candidate = settings;
    candidate.excludedSsids.push_back(ssid);
    if (!saveRuntimeSettings(candidate)) {
        lastStatus = "Preferences save failed";
        webServer.send(500, "text/plain; charset=utf-8",
                       "Could not save the AP exclusion list.");
        return;
    }
    settings = candidate;
    webServer.send(200, "text/plain; charset=utf-8",
                   "Added to the never-log list.");
}

void registerWebRoutes() {
    webCsrfToken = String(static_cast<unsigned long>(esp_random()), HEX) +
                   String(static_cast<unsigned long>(esp_random()), HEX);
    webServer.on("/", HTTP_GET, sendDashboard);
    webServer.on("/save", HTTP_POST, handleSaveSettings);
    webServer.on("/api/stats", HTTP_GET, handleStats);
    webServer.on("/api/whitelist", HTTP_POST, handleAddWhitelistAp);
    webServer.onNotFound([]() {
        webServer.send(404, "text/plain; charset=utf-8", "Not found.");
    });
}

void startWebServer() {
    if (webServerRunning) return;
    webServer.begin();
    webServerRunning = true;
    Serial.printf("Configuration server started at http://%s/\n",
                  WiFi.localIP().toString().c_str());
}

void startOtaService() {
    if (otaServiceRunning || WiFi.status() != WL_CONNECTED) return;
    const size_t passwordLength = strlen(OTA_PASSWORD);
    if (passwordLength > 0 && passwordLength < 8) {
        if (!otaPasswordWarningShown) {
            Serial.println("OTA disabled: use a blank OTA_PASSWORD or configure at least 8 characters");
            otaPasswordWarningShown = true;
        }
        return;
    }
    ArduinoOTA.setHostname("m5stickc-plus2-gps-wigle");
    if (passwordLength > 0) {
        ArduinoOTA.setPassword(OTA_PASSWORD);
    } else {
        Serial.println("OTA enabled without password protection");
    }
    ArduinoOTA.onStart([]() {
        Serial.println("OTA update started");
    });
    ArduinoOTA.onEnd([]() {
        Serial.println("\nOTA update complete");
    });
    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("OTA update error: %u\n", error);
    });
    ArduinoOTA.begin();
    otaServiceRunning = true;
    Serial.printf("OTA update service started at %s\n",
                  WiFi.localIP().toString().c_str());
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
        drawMenuHeader(theme);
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

    const int16_t statusBarY = M5.Lcd.height() - 18 - 5;
    drawUiText(6, 13, statusBarY + 4, M5.Lcd.width() - 26, 10, 1, lastWifiName,
               theme.text, theme.panel);
}

bool tryGpsBaud(uint32_t baud) {
    gpsSerial.end();
    gpsSerial.begin(baud, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    const uint32_t initialChecksumCount = gps.passedChecksum();
    const uint32_t startedAt = millis();
    while (millis() - startedAt < 2500) {
        while (gpsSerial.available()) gps.encode(gpsSerial.read());
        if (gps.passedChecksum() != initialChecksumCount) return true;
        delay(1);
    }
    return false;
}

void initializeGpsSerial() {
    constexpr uint32_t baudRates[] = {115200, 9600};
    while (true) {
        for (const uint32_t baud : baudRates) {
            Serial.printf("Checking GPS UART at %lu baud\n",
                          static_cast<unsigned long>(baud));
            if (tryGpsBaud(baud)) {
                Serial.printf("GPS UART detected at %lu baud\n",
                              static_cast<unsigned long>(baud));
                return;
            }
        }
    }
}
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_rtc = true;
    M5.begin(cfg);
    M5.Lcd.wakeup();
    M5.Lcd.setRotation(3);
    displayBrightness = M5.Lcd.getBrightness();
    if (displayBrightness == 0) displayBrightness = 128;
    M5.Lcd.setBrightness(displayBrightness);
    Serial.begin(115200);
    Serial.println("MCMD Bruce booted");
    rtcVoltageLowAtBoot = M5.Rtc.isEnabled() && M5.Rtc.getVoltLow();
    if (rtcVoltageLowAtBoot) {
        Serial.println("RTC backup voltage low; awaiting GPS or NTP time");
    }
    initializeGpsSerial();
    if (!LittleFS.begin(true)) {
        lastStatus = "LittleFS failed";
    } else {
        loadLoggedBssids(kWiglePath, "", wigleBssids);
        loadLoggedBssids(kServerWifiPath, "\"bssid\":\"", serverBssids);
    }
    loadRuntimeSettings();
    registerWebRoutes();
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false);
    delay(100);
    const uint32_t now = millis();
    lastWifiRecordMs = now;
    screenAwakeSince = now;
    updateGpsIdleTimer(now);
    updateDisplay();
    findMyBeaconBegin();
}

void loop() {
    M5.update();
    while (gpsSerial.available()) gps.encode(gpsSerial.read());
    syncClockFromGps();
    processNtpTimeSync();
    mqttUpdate();
    findMyBeaconLoop();

    const bool buttonAPressed = M5.BtnA.wasPressed();
    const bool buttonBPressed = M5.BtnB.wasPressed();
    const bool buttonCPressed = M5.BtnPWR.wasPressed();
    const bool buttonAHeld = M5.BtnA.isPressed();
    const bool buttonBHeld = M5.BtnB.isPressed();
    const bool buttonCHeld = M5.BtnPWR.isPressed();
    const uint32_t now = millis();
    updateGpsIdleTimer(now);
    if (!screenAwake) {
        if (buttonAPressed || buttonBPressed || buttonCPressed ||
            buttonAHeld || buttonBHeld || buttonCHeld)
            setDisplayAwake(true, now);
    } else if (buttonAPressed || buttonBPressed || buttonCPressed) {
        screenAwakeSince = now;
        if (menuOpen) {
            if (buttonCPressed) {
                menuSelection = (menuSelection + kMenuItemCount - 1) % kMenuItemCount;
            }
            if (buttonBPressed) {
                menuSelection = (menuSelection + 1) % kMenuItemCount;
            }
            if (buttonAPressed) {
                switch (menuSelection) {
                    case 0:
                        loggingEnabled = !loggingEnabled;
                        break;
                    case 1:
                        currentTheme = (currentTheme + 1) % kUiThemeCount;
                        if (preferencesReady &&
                            preferences.putUInt("theme", currentTheme) == 0) {
                            lastStatus = "Theme save failed";
                        }
                        break;
                    case 2:
                        lastWifiScan = millis();
                        scanNetworks();
                        menuOpen = false;
                        break;
                    case 3:
                        lastUploadAttempt = 0;
                        lastWigleUpload = 0;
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
        }
    }

    if (hasValidFix() &&
        (lastGpsLog == 0 ||
         millis() - lastGpsLog >= settings.gpsLogIntervalSeconds * 1000UL)) {
        lastGpsLog = millis();
        if (shouldLogGpsRecord()) appendGpsRecord();
    }
    if (lastWifiScan == 0 ||
        millis() - lastWifiScan >= settings.wifiScanIntervalSeconds * 1000UL) {
        lastWifiScan = millis();
        scanNetworks();
    }

    if (homeAvailable && WiFi.status() != WL_CONNECTED && connectHome()) {
        lastStatus = "Home network found";
    }
    if (WiFi.status() == WL_CONNECTED) {
        homeConnected = true;
        startWebServer();
        startOtaService();
        if (otaServiceRunning) ArduinoOTA.handle();
        webServer.handleClient();
        uploadPending();
    } else {
        if (otaServiceRunning) {
            ArduinoOTA.end();
            otaServiceRunning = false;
        }
        if (webServerRunning) {
            webServer.stop();
            webServerRunning = false;
        }
        homeConnected = false;
        homeAvailable = false;
    }

    const uint32_t displayNow = millis();
    updateGpsIdleTimer(displayNow);
    const uint32_t idleTimeoutMs = settings.displayIdleTimeoutSeconds * 1000UL;
    if (screenAwake && displayNow - screenAwakeSince >= idleTimeoutMs &&
        displayIdleTimedOut(displayNow)) {
        setDisplayAwake(false, displayNow);
    }
    if (screenAwake) updateDisplay();
    delay(10);
}
