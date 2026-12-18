# M5StickC Plus2 GPS/Wigle logger

A small PlatformIO project for an M5StickC Plus2 and M5Stack GPS Module v1.1. It combines three functions:

- GPS-assisted Wi-Fi discovery and Wigle CSV logging.
- Periodic GPS position logging as OwnTracks-compatible JSON Lines or a JSON array.
- Optional Find My (OpenHaystack / macless-haystack) Bluetooth beacon.

The device keeps collecting while away from the configured home AP. When the home AP is found, it connects and uploads pending files. The home AP is filtered out of the Wigle CSV by SSID and, optionally, BSSID.

## Setup

1. Copy `include/config.h.example` to `include/config.h`.
2. Set the home Wi-Fi credentials, Wigle basic token, and GPS server bearer token (`GPS_INGEST_TOKEN` or `GPS_API_BEARER_TOKEN`). Use this device's own token: on `gps_logger` it is the value after `m5-plus2-01=` in `GPS_EXTRA_DEVICES`, so the server keeps the M5 track separate from the XIAO's. The GPS URL defaults to `https://gps.mgbeets.com/ingest/gps`; set it to an empty string to disable GPS uploads.
3. Connect the GPS module to the Grove connector. The default pins are RX 33 and TX 32. At startup, firmware repeatedly checks 115200 baud and then 9600 baud until it receives a valid NMEA sentence.
4. Open this folder in VS Code with PlatformIO and build/upload `m5stickc-plus2`.

The flash layout has two 3 MiB OTA app slots and a 1.875 MiB LittleFS partition on the device's 8 MB flash. The current firmware is too large for the 1.5625 MiB slots of the earlier 4 MiB layout. Back up files from LittleFS before changing from the previous partition layout; the partition relocation and size change do not preserve existing files. The first upload after this change must be done over USB to install the new partition table. Keep the default `m5stickc-plus2` environment for serial upload; once the device has the OTA-capable firmware, upload over Wi-Fi with `pio run -e m5stickc-plus2-ota -t upload --upload-port <device-ip>`. Set `OTA_PASSWORD` to at least 8 characters to require authentication, or leave it blank for unauthenticated OTA. Blank-password OTA should only be used on a trusted network; the firmware logs a warning when it starts without OTA password protection. OTA runs only while the device is connected to its configured home Wi-Fi. The dual slots do not enable automatic rollback.

The Wigle token is the Base64 value of `apiName:apiToken`. For `gps_logger`, the GPS endpoint is `https://gps.mgbeets.com/ingest/gps`; the bare host is not an ingestion URL. The endpoint receives JSON Lines in `owntracks` mode, or a JSON array when `GPS_API_FORMAT` is `json`; GPS submissions include a Bearer token from `GPS_INGEST_TOKEN` (falling back to `GPS_API_BEARER_TOKEN`), and can target either HTTP or HTTPS endpoints. A token entered in the dashboard overrides the configured default, and its clear-token checkbox disables it. WiGLE `FirstSeen` entries use GPS UTC, then the system clock (NTP after connecting to home Wi-Fi or the BM8563 RTC when available), and finally uptime. Fresh GPS or NTP time updates the system clock and RTC. The RTC is optional; if its backup-voltage flag is set, its time is ignored until GPS or NTP provides a trusted time. Logging continues without a valid RTC. The top line shows `HH:MM MCMD` when time is available. Button A (GPIO37) opens the menu and selects an item; Button C (GPIO35) moves up and Button B (GPIO39) moves down. Upload is available from the menu. Set `UI_THEME` in `include/config.h` to choose the startup theme (0 = Cyber, 1 = Amber, 2 = Matrix). The display sleeps after `DISPLAY_IDLE_TIMEOUT_SECONDS` if GPS has no fix or no new Wi-Fi AP records are gathered. Any button wakes it without activating a control; press again to navigate or select. The most recently scanned AP name appears in the lower status bar. Scanned APs are only added to the upload file when a current GPS fix is available. The display redraws only fields whose values change.

When connected to the configured home AP, the device serves a configuration and live-statistics dashboard at `http://<device-ip>/`; no login is required. Anyone on the home LAN can view statistics and change settings. The dashboard shows AP names and GPS coordinates from the latest Wi-Fi scan; coordinates are unavailable if there was no GPS fix at scan time. The `+` button adds that SSID to the persistent list of up to 32 exact names excluded from WiGLE logging. Each access point (BSSID) is logged for WiGLE once, so networks that share one SSID across many APs are all captured. Uploaded APs stay remembered until the device reboots, or until an upload with more than 4000 remembered, so a parked device does not resend its neighbours. WiGLE uploads are sent at most once an hour, separately from the GPS server uploads; the menu's upload item sends immediately. The dashboard can also update the home AP, upload destinations, intervals, display theme, and the exclusion list. Submitted settings are saved in ESP32 Preferences and applied after restart; blank secret fields retain their existing values, with checkboxes to clear the home AP password and upload tokens. The status bar and dashboard use the most recently scanned AP name, even if it is excluded from logging.

The dashboard uses unencrypted HTTP. Keep it on a trusted home network and do not forward its port to the internet. Wi-Fi scans without a current GPS fix continue to be skipped.

## Find My beacon

The device can broadcast as a Find My tag for a self-hosted macless-haystack server. Paste the "Advertisement key" (base64) values from the `PREFIX.keys` file made by `generate_keys.py` into `FINDMY_ADVERTISEMENT_KEYS` in `include/config.h`, and import `PREFIX_devices.json` into the haystack web app. Several keys are rotated every 30 minutes. Leave the list as `{ "" }` to turn the beacon off.

The serial console (115200 baud) shows when the beacon starts or changes key, then a status line about every 10 seconds:

```
[4 s] Find My beacon started broadcasting: key 1/1 as C0:11:22:33:44:55, every 1000 ms
[14 s] Find My beacon broadcasting: key 1/1 as C0:11:22:33:44:55, every 1000 ms
```

The number in brackets is seconds since boot, and the address is the one a BLE scanner app shows. The Bluetooth controller repeats the broadcast about once a second by itself and does not report each one, so the status line means that advertising is enabled and the controller still responds, not that a single broadcast was sent. Wi-Fi scans and uploads can delay it. If the controller stops responding, a `Find My: HCI command 0x2007 ...` error appears instead.

## Server uploads

GPS fixes are written to `/gps.jsonl` when they move more than 15 m from the last logged fix or GPS speed exceeds 5 km/h, so a parked device does not fill its storage. Each Wi-Fi access point seen with a GPS fix is also written once per pending file to `/wifi.jsonl` as a `{"_type":"wifi",...}` record with BSSID, SSID, RSSI, channel, authentication and position. Both files go to the GPS endpoint with the same token and format. The server shows the access points as a map layer. Uploads are sent in batches of up to 100 records; a file is removed only after every batch succeeds, and the server ignores batches it has already stored. Lines that are not valid JSON (for example after a power loss mid-write) are skipped and reported on the serial console. `/wifi.jsonl` stops growing at 192 KiB until it uploads, and logging pauses when less than 32 KiB of LittleFS space remains.
