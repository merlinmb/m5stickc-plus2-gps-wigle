# M5StickC Plus2 GPS/Wigle logger

A small PlatformIO project for an M5StickC Plus2 and M5Stack GPS Module v1.1. It combines two functions:

- GPS-assisted Wi-Fi discovery and Wigle CSV logging.
- Periodic GPS position logging as OwnTracks-compatible JSON Lines or a JSON array.

The device keeps collecting while away from the configured home AP. When the home AP is found, it connects and uploads pending files. The home AP is filtered out of the Wigle CSV by SSID and, optionally, BSSID.

## Setup

1. Copy `include/config.h.example` to `include/config.h`.
2. Set the home Wi-Fi credentials, Wigle basic token, and GPS API URL.
3. Connect the GPS module to the Grove connector. The default pins are RX 33 and TX 32 at 9600 baud.
4. Open this folder in VS Code with PlatformIO and build/upload `m5stickc-plus2`.

The flash layout uses one factory app slot (2.75 MiB) instead of dual OTA slots. Firmware updates must be uploaded over USB; wireless firmware updates and automatic rollback are not available. The LittleFS partition remains at the same offset and size as the previous layout.

The Wigle token is the Base64 value of `apiName:apiToken`. The GPS endpoint receives JSON Lines in `owntracks` mode, or a JSON array when `GPS_API_FORMAT` is `json`. WiGLE `FirstSeen` entries use GPS UTC, then the system clock (NTP after connecting to home Wi-Fi or the BM8563 RTC when available), and finally uptime. Fresh GPS or NTP time updates the system clock and RTC. The RTC is optional; if its backup-voltage flag is set, its time is ignored until GPS or NTP provides a trusted time. Logging continues without a valid RTC. The top line shows `HH:MM MCMD` when time is available. Button A (GPIO37) opens the menu and selects an item; Button C (GPIO35) moves up and Button B (GPIO39) moves down. Upload is available from the menu. Set `UI_THEME` in `include/config.h` to choose the startup theme (0 = Cyber, 1 = Amber, 2 = Matrix). The display sleeps after `DISPLAY_IDLE_TIMEOUT_SECONDS` if GPS has no fix or no new Wi-Fi AP records are gathered. Any button wakes it without activating a control; press again to navigate or select. The most recently scanned AP name appears in the lower status bar. Scanned APs are only added to the upload file when a current GPS fix is available. The display redraws only fields whose values change.

When connected to the configured home AP, the device serves a configuration and live-statistics dashboard at `http://<device-ip>/`; no login is required. Anyone on the home LAN can view statistics and change settings. The dashboard can update the home AP, upload destinations, intervals, display theme, and a persistent list of up to 32 exact SSIDs that are excluded from WiGLE logging. Submitted settings are saved in ESP32 Preferences and applied after restart; blank secret fields retain their existing values, with checkboxes to clear the home AP password and upload tokens. The status bar and dashboard use the most recently scanned AP name, even if it is excluded from logging.

The dashboard uses unencrypted HTTP. Keep it on a trusted home network and do not forward its port to the internet. Wi-Fi scans without a current GPS fix continue to be skipped.
