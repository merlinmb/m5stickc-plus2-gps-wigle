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

The Wigle token is the Base64 value of `apiName:apiToken`. The GPS endpoint receives JSON Lines in `owntracks` mode, or a JSON array when `GPS_API_FORMAT` is `json`. WiGLE `FirstSeen` entries use GPS UTC, falling back to NTP after connecting to home Wi-Fi (or uptime if neither clock is available); the top line shows `HH:MM MCMD` when time is available. Press Button A to open the menu; A moves through the options and B selects. The menu controls logging, theme, Wi-Fi scanning, and upload. Button B on the main screen forces the next upload attempt. Set `UI_THEME` in `include/config.h` to choose the startup theme (0 = Cyber, 1 = Amber, 2 = Matrix). The display sleeps after `DISPLAY_IDLE_TIMEOUT_SECONDS` if GPS has no fix or no new Wi-Fi AP records are gathered. Pressing either button wakes it without activating a control; press again to use the menu or upload action. The most recently scanned AP name appears in the lower status bar. Scanned APs are only added to the upload file when a current GPS fix is available. The display redraws only fields whose values change.
