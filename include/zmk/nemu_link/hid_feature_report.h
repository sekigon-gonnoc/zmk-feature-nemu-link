#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Vendor feature report shared by keyboard and standalone USB HID interfaces. */
#define NEMU_LINK_HID_FEATURE_REPORT_ID 0x7e
#define NEMU_LINK_HID_FEATURE_REPORT_SIZE 37
#define NEMU_LINK_HID_RF_REPORT_ID 0x7c
#define NEMU_LINK_HID_RF_REPORT_SIZE 64
#define NEMU_LINK_HID_RF_PROTOCOL_VERSION 1
#define NEMU_LINK_HID_FEATURE_PROTOCOL_VERSION 1
/* Feature GET capability byte 31: address/channels (bit 0), channels (bit 1), channel-only SET (bit
 * 3). Feature SET command byte 2: 1 writes key/address/channels, 3 updates channels only. */
#define NEMU_LINK_HID_FEATURE_MAGIC "NMLK"
#define NEMU_LINK_HID_FEATURE_ROLE_PERIPHERAL 1
#define NEMU_LINK_HID_FEATURE_ROLE_CENTRAL 2

/* Versioned RF measurement report. It is a separate report so existing
 * provisioning clients keep using the original 37-byte wire format. */
#define NEMU_LINK_HID_RF_REPORT_VERSION 1
#define NEMU_LINK_HID_RF_CMD_QUERY 0x20
#define NEMU_LINK_HID_RF_CMD_PREPARE 0x21
#define NEMU_LINK_HID_RF_CMD_START 0x22
#define NEMU_LINK_HID_RF_CMD_STATUS 0x23
#define NEMU_LINK_HID_RF_CMD_READ 0x24
#define NEMU_LINK_HID_RF_CMD_CANCEL 0x25

#define NEMU_LINK_HID_RF_STATE_IDLE 0
#define NEMU_LINK_HID_RF_STATE_PREPARED 1
#define NEMU_LINK_HID_RF_STATE_RX_READY 2
#define NEMU_LINK_HID_RF_STATE_RUNNING 3
#define NEMU_LINK_HID_RF_STATE_COMPLETE 4
#define NEMU_LINK_HID_RF_STATE_CANCELED 5
#define NEMU_LINK_HID_RF_STATE_ERROR 6
#define NEMU_LINK_HID_RF_STATE_RESTORED 7

#define NEMU_LINK_HID_RF_ROLE_RECEIVER 1
#define NEMU_LINK_HID_RF_ROLE_KEYBOARD 2
#define NEMU_LINK_HID_RF_DIRECTION_KEYBOARD_TO_RECEIVER 0
#define NEMU_LINK_HID_RF_DIRECTION_RECEIVER_TO_KEYBOARD 1
#define NEMU_LINK_HID_RF_TOPOLOGY_SINGLE 1
#define NEMU_LINK_HID_RF_TOPOLOGY_LEFT 2
#define NEMU_LINK_HID_RF_TOPOLOGY_RIGHT 3

/* QUERY/STATUS/READ responses use the same 64-byte layout. PREPARE fields:
 * 20..24 candidate mask; 25 direction; 26 peer ID; 27 phase rounds;
 * 36..39 sub-session deadline in milliseconds. READ request: 8..9 page.
 * READ response record: 10..63. All multibyte values are little-endian. */
int nemu_link_hid_rf_report_get(uint8_t out[NEMU_LINK_HID_RF_REPORT_SIZE]);
int nemu_link_hid_rf_report_set(const uint8_t *report, size_t length);
bool nemu_link_rf_session_busy(void);

/* GET: key registration status, identity, optional Dongle battery, shared radio
 * address and channel list. Bytes 31..35 report capabilities, count, and channels.
 * SET command 1 writes key/address/channels; command 3 writes channels only; command 4 clears the
 * complete record. Writes use up to three channel numbers.
 * Size includes the report ID. */
int nemu_link_hid_feature_report_get(uint8_t out[NEMU_LINK_HID_FEATURE_REPORT_SIZE]);
int nemu_link_hid_feature_report_set(const uint8_t *report, size_t length);
