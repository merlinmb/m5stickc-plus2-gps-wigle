#pragma once

// Find My (OpenHaystack / macless-haystack) BLE beacon, kept separate from
// the GPS / Wi-Fi logger. It drives the BLE controller directly through raw
// HCI commands (no Bluedroid/NimBLE host), so it adds little flash and leaves
// the existing Wi-Fi, web, MQTT and upload code untouched.
//
// Configure FINDMY_ADVERTISEMENT_KEYS in config.h. With no keys configured
// the beacon stays off and the BLE controller memory is released at boot,
// exactly as before.

// Call once at the end of setup(), after the core GPS / Wi-Fi setup.
void findMyBeaconBegin();

// Call from loop(); rotates the advertised key when several are configured.
void findMyBeaconLoop();
