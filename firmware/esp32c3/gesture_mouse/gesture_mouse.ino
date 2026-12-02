/*
 * gesture_mouse.ino - XIAO ESP32-C3 Bluetooth mouse bridge.
 *
 * Receives mouse packets from the STM32 over UART (D7 = GPIO20 RX,
 * D6 = GPIO21 TX, 115200 8N1) and sends them to the laptop as a standard
 * BLE HID mouse. Reports BLE link state back so the STM32 can drive the
 * status LED.
 *
 * Board:    "XIAO_ESP32C3" (esp32 Arduino core 3.x)
 * Library:  NimBLE-Arduino 2.x (Library Manager: "NimBLE-Arduino" by h2zero)
 * Power:    3V3 pin from the Nucleo. Do NOT plug in USB-C at the same time
 *           (it back-feeds the Nucleo 3.3 V rail). Flash it before wiring up.
 *
 * proto.c / proto.h in this folder are copies of shared/proto.{c,h}.
 */
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include "proto.h"

#define DEVICE_NAME       "Gesture Glasses"
#define UART_RX_PIN       20   /* D7 */
#define UART_TX_PIN       21   /* D6 */
#define UART_BAUD         115200
#define REPORT_ID_MOUSE   1
#define MIN_REPORT_MS     8    /* coalesce motion; button changes go out at once */
#define LINK_PERIOD_MS    500
#define STM_TIMEOUT_MS    2000 /* release buttons if the STM32 goes quiet */

/* 3 buttons, X, Y, wheel, AC pan: 5-byte report with ID 1. */
static const uint8_t REPORT_MAP[] = {
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x02,       // Usage (Mouse)
    0xA1, 0x01,       // Collection (Application)
    0x85, REPORT_ID_MOUSE,
    0x09, 0x01,       //   Usage (Pointer)
    0xA1, 0x00,       //   Collection (Physical)
    0x05, 0x09,       //     Usage Page (Buttons)
    0x19, 0x01,       //     Usage Minimum (1)
    0x29, 0x03,       //     Usage Maximum (3)
    0x15, 0x00,       //     Logical Minimum (0)
    0x25, 0x01,       //     Logical Maximum (1)
    0x95, 0x03,       //     Report Count (3)
    0x75, 0x01,       //     Report Size (1)
    0x81, 0x02,       //     Input (Data, Var, Abs)
    0x95, 0x01,       //     Report Count (1)
    0x75, 0x05,       //     Report Size (5)
    0x81, 0x03,       //     Input (Const) padding
    0x05, 0x01,       //     Usage Page (Generic Desktop)
    0x09, 0x30,       //     Usage (X)
    0x09, 0x31,       //     Usage (Y)
    0x09, 0x38,       //     Usage (Wheel)
    0x15, 0x81,       //     Logical Minimum (-127)
    0x25, 0x7F,       //     Logical Maximum (127)
    0x75, 0x08,       //     Report Size (8)
    0x95, 0x03,       //     Report Count (3)
    0x81, 0x06,       //     Input (Data, Var, Rel)
    0x05, 0x0C,       //     Usage Page (Consumer)
    0x0A, 0x38, 0x02, //     Usage (AC Pan)
    0x15, 0x81,       //     Logical Minimum (-127)
    0x25, 0x7F,       //     Logical Maximum (127)
    0x75, 0x08,       //     Report Size (8)
    0x95, 0x01,       //     Report Count (1)
    0x81, 0x06,       //     Input (Data, Var, Rel)
    0xC0,             //   End Collection
    0xC0              // End Collection
};

static NimBLEServer*         server;
static NimBLEHIDDevice*      hid;
static NimBLECharacteristic* input;
static volatile bool         connected;

static proto_parser_t parser;

/* Pending report state */
static uint8_t  btn_now, btn_sent;
static int32_t  acc_dx, acc_dy, acc_wheel, acc_pan;
static uint32_t last_report_ms, last_link_ms, last_stm_ms;
static bool     last_link_sent;

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* s, NimBLEConnInfo& info) override {
        connected = true;
        /* 7.5-15 ms interval for a responsive cursor. Units: 1.25 ms, timeout 10 ms. */
        s->updateConnParams(info.getConnHandle(), 6, 12, 0, 400);
        Serial.printf("connected: %s\n", info.getAddress().toString().c_str());
    }
    void onDisconnect(NimBLEServer* s, NimBLEConnInfo& info, int reason) override {
        connected = false;
        Serial.printf("disconnected (reason %d), advertising\n", reason);
        /* advertiseOnDisconnect is on by default, so advertising restarts itself */
    }
};

static void send_link(bool linked)
{
    uint8_t frame[PROTO_MAX_FRAME];
    uint8_t v = linked ? 1 : 0;
    size_t n = proto_encode(PKT_LINK, &v, 1, frame);
    Serial1.write(frame, n);
    last_link_sent = linked;
    last_link_ms = millis();
}

static int8_t take(int32_t* acc)
{
    int32_t v = *acc;
    if (v > 127)  v = 127;
    if (v < -127) v = -127;
    *acc -= v;
    return (int8_t)v;
}

static void flush_report(bool force)
{
    bool motion = acc_dx || acc_dy || acc_wheel || acc_pan;
    bool buttons_changed = btn_now != btn_sent;
    if (!motion && !buttons_changed)
        return;
    if (!force && !buttons_changed && millis() - last_report_ms < MIN_REPORT_MS)
        return;

    uint8_t rep[5];
    rep[0] = btn_now & 0x07;
    rep[1] = (uint8_t)take(&acc_dx);
    rep[2] = (uint8_t)take(&acc_dy);
    rep[3] = (uint8_t)take(&acc_wheel);
    rep[4] = (uint8_t)take(&acc_pan);
    btn_sent = btn_now;
    last_report_ms = millis();

    if (connected) {
        input->setValue(rep, sizeof rep);
        input->notify();
    }
}

static void handle_packet(const proto_pkt_t& p)
{
    last_stm_ms = millis();
    if (p.type == PKT_MOUSE && p.len >= 5) {
        uint8_t new_btn = p.payload[0];
        /* Send queued motion with the old button state before a change,
         * so a drag starts and ends exactly where the cursor was. */
        if (new_btn != btn_now)
            flush_report(true);
        btn_now = new_btn;
        acc_dx    += (int8_t)p.payload[1];
        acc_dy    += (int8_t)p.payload[2];
        acc_wheel += (int8_t)p.payload[3];
        acc_pan   += (int8_t)p.payload[4];
        flush_report(false);
    }
    /* PKT_PING only refreshes last_stm_ms */
}

void setup()
{
    Serial.begin(115200);                 /* USB CDC debug, when USB is used for flashing */
    Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    proto_parser_init(&parser);

    NimBLEDevice::init(DEVICE_NAME);
    NimBLEDevice::setSecurityAuth(true, false, true);          /* bond, no MITM, secure connections */
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT); /* "Just Works" pairing */

    server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());

    hid = new NimBLEHIDDevice(server);
    input = hid->getInputReport(REPORT_ID_MOUSE);
    hid->setManufacturer("EE186");
    hid->setPnp(0x02, 0x1209, 0x0001, 0x0100);                /* USB-IF VID source, pid.codes test VID */
    hid->setHidInfo(0x00, 0x02);                               /* not localized, normally connectable */
    hid->setReportMap((uint8_t*)REPORT_MAP, sizeof REPORT_MAP);
    hid->setBatteryLevel(100);
    server->start();

    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->setAppearance(HID_MOUSE);
    adv->addServiceUUID(hid->getHidService()->getUUID());
    adv->setName(DEVICE_NAME);
    adv->enableScanResponse(true);
    adv->start();

    Serial.println("Gesture Glasses BLE mouse ready, advertising");
}

void loop()
{
    while (Serial1.available()) {
        if (proto_parser_feed(&parser, (uint8_t)Serial1.read()))
            handle_packet(parser.pkt);
    }

    flush_report(false);

    bool linked = connected;
    if (linked != last_link_sent || millis() - last_link_ms >= LINK_PERIOD_MS)
        send_link(linked);

    /* If the STM32 resets mid-drag, don't leave the button stuck down. */
    if (btn_now && millis() - last_stm_ms > STM_TIMEOUT_MS) {
        btn_now = 0;
        acc_dx = acc_dy = acc_wheel = acc_pan = 0;
        flush_report(true);
        Serial.println("STM32 quiet: released buttons");
    }

    delay(1);
}
