#include "FindMyBeacon.h"

#include <Arduino.h>
#include <esp_bt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>
#include "config.h"

#ifndef FINDMY_ADVERTISEMENT_KEYS
#define FINDMY_ADVERTISEMENT_KEYS { "" }
#endif

// The ESP32 controller (and any Bluedroid build) exposes the standard VHCI
// interface. Arduino builds the ESP32-C6 with NimBLE, whose controller is
// reached through the HCI transport that the NimBLE host itself uses.
#if defined(CONFIG_BT_NIMBLE_ENABLED) && !defined(CONFIG_IDF_TARGET_ESP32)
#define FINDMY_NIMBLE_TRANSPORT 1
extern "C" {
// From bt/porting/transport (esp_hci_transport.h, esp_hci_internal.h).
typedef int findmy_host_recv_fn(int type, uint8_t *data, uint16_t len);
int hci_transport_host_callback_register(findmy_host_recv_fn *callback);
int hci_transport_host_cmd_tx(uint8_t *data, uint32_t length);
uint8_t *r_ble_hci_trans_buf_alloc(int type);
void r_ble_hci_trans_buf_free(uint8_t *buf);
}
#else
#define FINDMY_NIMBLE_TRANSPORT 0
#endif

namespace {
constexpr size_t kKeyLength = 28;
// Same key lifetime as the macless-haystack ESP32 firmware.
constexpr uint32_t kKeyRotationMs = 30UL * 60UL * 1000UL;
// Continuous advertising every 1 s (0.625 ms units); short enough for
// passing iPhones to pick up, sparse enough not to disturb Wi-Fi scans.
constexpr uint16_t kAdvIntervalUnits = 1600;
constexpr uint32_t kCommandTimeoutMs = 500;
constexpr uint32_t kStatusLogMs = 10UL * 1000UL;

constexpr uint16_t kOpReset = 0x0C03;
constexpr uint16_t kOpLeSetRandomAddress = 0x2005;
constexpr uint16_t kOpLeSetAdvParams = 0x2006;
constexpr uint16_t kOpLeReadAdvTxPower = 0x2007;
constexpr uint16_t kOpLeSetAdvData = 0x2008;
constexpr uint16_t kOpLeSetAdvEnable = 0x200A;
constexpr uint8_t kEvtCommandComplete = 0x0E;
constexpr uint8_t kEvtCommandStatus = 0x0F;

const char *const kAdvertisementKeys[] = FINDMY_ADVERTISEMENT_KEYS;
constexpr size_t kKeySlots = sizeof(kAdvertisementKeys) / sizeof(kAdvertisementKeys[0]);

uint8_t keys[kKeySlots][kKeyLength];
size_t keyCount = 0;
size_t keyIndex = 0;
uint32_t lastAdvertiseAttemptMs = 0;
uint32_t lastStatusLogMs = 0;
bool controllerReady = false;
bool advertising = false;

SemaphoreHandle_t commandDone = nullptr;
volatile uint16_t pendingOpcode = 0;
volatile uint8_t commandStatus = 0xFF;

bool hasConfiguredKey() {
    for (const char *key : kAdvertisementKeys) {
        if (key != nullptr && key[0] != '\0') return true;
    }
    return false;
}

// Raw HCI event handler, run in the controller's task: event is
// {event code, parameter length, parameters...}. Completes the command that
// sendCommand() is waiting for; other events are not needed by a beacon.
void handleHciEvent(const uint8_t *event, uint16_t length) {
    if (length < 6) return;
    uint16_t opcode;
    uint8_t status;
    if (event[0] == kEvtCommandComplete) {
        opcode = event[3] | (event[4] << 8);
        status = event[5];
    } else if (event[0] == kEvtCommandStatus) {
        status = event[2];
        opcode = event[4] | (event[5] << 8);
    } else {
        return;
    }
    if (opcode != pendingOpcode) return;
    commandStatus = status;
    pendingOpcode = 0;
    xSemaphoreGive(commandDone);
}

#if FINDMY_NIMBLE_TRANSPORT
constexpr int kHciEventIndicator = 4;  // HCI_EVT_IND
constexpr int kHciCommandBuffer = 3;   // ESP_HCI_INTERNAL_BUF_CMD

int onControllerPacket(int type, uint8_t *data, uint16_t length) {
    (void)length;  // The NimBLE VHCI driver passes 0; the length is in data.
    if (type != kHciEventIndicator) return 0;
    handleHciEvent(data, data[1] + 2);
    r_ble_hci_trans_buf_free(data);  // The host owns delivered events.
    return 0;
}

bool registerHciHandler() {
    return hci_transport_host_callback_register(onControllerPacket) == 0;
}

bool transmitCommand(uint16_t opcode, const uint8_t *params, uint8_t length) {
    uint8_t *buffer = r_ble_hci_trans_buf_alloc(kHciCommandBuffer);
    if (buffer == nullptr) return false;
    buffer[0] = opcode & 0xFF;
    buffer[1] = opcode >> 8;
    buffer[2] = length;
    if (length > 0) memcpy(buffer + 3, params, length);
    // The controller frees the command buffer.
    return hci_transport_host_cmd_tx(buffer, 3 + length) == 0;
}
#else
void onSendAvailable() {}

int onControllerPacket(uint8_t *data, uint16_t length) {
    if (length >= 3 && data[0] == 0x04) handleHciEvent(data + 1, length - 1);
    return 0;
}

const esp_vhci_host_callback_t kVhciCallbacks = {onSendAvailable, onControllerPacket};

bool registerHciHandler() {
    return esp_vhci_host_register_callback(&kVhciCallbacks) == ESP_OK;
}

bool transmitCommand(uint16_t opcode, const uint8_t *params, uint8_t length) {
    uint8_t packet[4 + 32];
    if (length > sizeof(packet) - 4) return false;
    packet[0] = 0x01;  // H4 command packet
    packet[1] = opcode & 0xFF;
    packet[2] = opcode >> 8;
    packet[3] = length;
    if (length > 0) memcpy(packet + 4, params, length);
    const uint32_t startedAt = millis();
    while (!esp_vhci_host_check_send_available()) {
        if (millis() - startedAt >= kCommandTimeoutMs) return false;
        delay(1);
    }
    esp_vhci_host_send_packet(packet, 4 + length);
    return true;
}
#endif

bool sendCommand(uint16_t opcode, const uint8_t *params, uint8_t length) {
    xSemaphoreTake(commandDone, 0);
    commandStatus = 0xFF;
    pendingOpcode = opcode;
    if (!transmitCommand(opcode, params, length)) {
        pendingOpcode = 0;
        Serial.printf("Find My: could not send HCI command 0x%04X\n", opcode);
        return false;
    }
    if (xSemaphoreTake(commandDone, pdMS_TO_TICKS(kCommandTimeoutMs)) != pdTRUE) {
        pendingOpcode = 0;
        Serial.printf("Find My: HCI command 0x%04X timed out\n", opcode);
        return false;
    }
    if (commandStatus != 0) {
        Serial.printf("Find My: HCI command 0x%04X failed with status 0x%02X\n",
                      opcode, commandStatus);
        return false;
    }
    return true;
}

int base64Value(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

bool decodeKey(const char *text, uint8_t *key) {
    size_t written = 0;
    uint32_t buffer = 0;
    int bits = 0;
    for (const char *p = text; *p != '\0' && *p != '='; ++p) {
        if (*p == ' ') continue;
        const int value = base64Value(*p);
        if (value < 0) return false;
        buffer = (buffer << 6) | value;
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            if (written == kKeyLength) return false;
            key[written++] = (buffer >> bits) & 0xFF;
        }
    }
    return written == kKeyLength;
}

void logBroadcast(const char *event) {
    const uint8_t *key = keys[keyIndex];
    Serial.printf("[%lu s] Find My beacon %s: key %u/%u as %02X:%02X:%02X:%02X:%02X:%02X, every %u ms\n",
                  (unsigned long)(millis() / 1000), event, (unsigned)(keyIndex + 1),
                  (unsigned)keyCount, key[0] | 0xC0, key[1], key[2], key[3], key[4], key[5],
                  (unsigned)(kAdvIntervalUnits * 5 / 8));
}

// Payload and address layout follow macless-haystack's openhaystack_main.c.
bool advertiseKey(const uint8_t *key) {
    // Random static address (top two bits set) from the first 6 key bytes;
    // HCI takes it least significant byte first.
    const uint8_t address[6] = {key[5], key[4], key[3], key[2], key[1],
                                (uint8_t)(key[0] | 0xC0)};
    const uint8_t params[15] = {
        kAdvIntervalUnits & 0xFF, kAdvIntervalUnits >> 8,  // min interval
        kAdvIntervalUnits & 0xFF, kAdvIntervalUnits >> 8,  // max interval
        0x03,                                              // ADV_NONCONN_IND
        0x01,                                              // own address: random
        0x00, 0, 0, 0, 0, 0, 0,                            // no peer
        0x07,                                              // channels 37-39
        0x00,                                              // no filter
    };
    uint8_t data[32] = {
        31,                      // advertising data length
        0x1E, 0xFF, 0x4C, 0x00,  // manufacturer data, Apple
        0x12, 0x19,              // Offline Finding type and length
        0x00,                    // state
    };
    memcpy(&data[8], &key[6], 22);
    data[30] = key[0] >> 6;
    data[31] = 0x00;  // hint
    const uint8_t disable = 0x00;
    const uint8_t enable = 0x01;

    // The random address cannot change while advertising is enabled.
    if (advertising && !sendCommand(kOpLeSetAdvEnable, &disable, 1)) return false;
    advertising = false;
    if (!sendCommand(kOpLeSetRandomAddress, address, sizeof(address)) ||
        !sendCommand(kOpLeSetAdvParams, params, sizeof(params)) ||
        !sendCommand(kOpLeSetAdvData, data, sizeof(data)) ||
        !sendCommand(kOpLeSetAdvEnable, &enable, 1)) {
        return false;
    }
    advertising = true;
    lastStatusLogMs = millis();
    logBroadcast("started broadcasting");
    return true;
}
}  // namespace

// Arduino releases the BLE controller memory at boot unless this returns
// true, so keep it only when the beacon has keys to advertise.
extern "C" bool bleInUse(void) {
    return hasConfiguredKey();
}

void findMyBeaconBegin() {
    for (size_t i = 0; i < kKeySlots; ++i) {
        const char *text = kAdvertisementKeys[i];
        if (text == nullptr || text[0] == '\0') continue;
        if (decodeKey(text, keys[keyCount])) {
            ++keyCount;
        } else {
            Serial.printf("Find My: advertisement key %u is not a 28-byte base64 key; skipped\n",
                          (unsigned)(i + 1));
        }
    }
    if (keyCount == 0) {
        Serial.println("Find My beacon off: no advertisement keys configured");
        return;
    }

    commandDone = xSemaphoreCreateBinary();
    if (commandDone == nullptr || !btStartMode(BT_MODE_BLE)) {
        Serial.println("Find My: BLE controller could not be started");
        return;
    }
    if (!registerHciHandler()) {
        Serial.println("Find My: could not register the HCI event handler");
        return;
    }
    if (!sendCommand(kOpReset, nullptr, 0)) return;
    if (esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, ESP_PWR_LVL_P9) != ESP_OK) {
        Serial.println("Find My: could not raise advertising TX power");
    }
    controllerReady = true;
    keyIndex = esp_random() % keyCount;
    lastAdvertiseAttemptMs = millis();
    advertiseKey(keys[keyIndex]);
}

void findMyBeaconLoop() {
    // The controller repeats the advertisement on its own and reports no event
    // per broadcast, so log periodically after checking that it still responds.
    if (advertising && millis() - lastStatusLogMs >= kStatusLogMs) {
        lastStatusLogMs = millis();
        if (sendCommand(kOpLeReadAdvTxPower, nullptr, 0)) logBroadcast("broadcasting");
    }
    if (!controllerReady || (advertising && keyCount < 2)) return;
    if (millis() - lastAdvertiseAttemptMs < kKeyRotationMs) return;
    lastAdvertiseAttemptMs = millis();
    // Rotate to the next key, or retry the current one after a failure.
    if (advertising) keyIndex = (keyIndex + 1) % keyCount;
    if (!advertiseKey(keys[keyIndex])) {
        Serial.println("Find My: advertising update failed; retrying later");
    }
}
