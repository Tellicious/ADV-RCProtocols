/* BEGIN Header */
/**
 ******************************************************************************
 * \file            test_CRSF.c
 * \author          Andrea Vivani
 * \brief           CRSF protocol encoder / decoder test suite
 ******************************************************************************
 * \copyright
 *
 * Copyright 2025 Andrea Vivani
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and / or
 * sell copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
 * IN THE SOFTWARE.
 *
 ******************************************************************************
 */
/* END Header */

#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <cmocka.h>

#include "CRSF.h"

/* ============================================================================
 * CRSF test packets
 * ============================================================================ */

/* 0x02 GPS
 * lat = 45.463681°  ->  454636810 (int32, deg * 1e7, BE) → 0x1B19350A
 * lon = 9.188171°   ->   91881710 (int32, deg * 1e7, BE) → 0x057A00EE
 * gs  = 55.1 km / h   ->        551 (uint16, km / h * 10, BE) → 0x0227
 * hdg = 123.45°     ->      12345 (uint16, deg * 100, BE) → 0x3039
 * alt = 250 m       ->       1250 (uint16, meters + 1000, BE) → 0x04E2
 * sats = 9          ->       0x09
 */
const uint8_t test_gps_packet[] = {
    0xC8, 0x11, 0x02, 0x1B, 0x19, 0x35, 0x0A, // lat
    0x05, 0x7A, 0x00, 0xEE,                   // lon
    0x02, 0x27,                               // ground speed
    0x30, 0x39,                               // heading
    0x04, 0xE2,                               // altitude
    0x09,                                     // satellites
    0xD9                                      // CRC
};

/* 0x23 GPS Home
 * lat = 45.463681°  ->  454636810 (int32, deg * 1e7, BE) → 0x1B19350A
 * lon = 9.188171°   ->   91881710 (int32, deg * 1e7, BE) → 0x057A00EE
 * alt = 250 m       ->       1250 (uint16, meters + 1000, BE) → 0x04E2
 */
const uint8_t test_gps_home_packet[] = {
    0xC8, 0x0C, 0x23, 0x1B, 0x19, 0x35, 0x0A, // lat
    0x05, 0x7A, 0x00, 0xEE,                   // lon
    0x04, 0xE2,                               // altitude
    0x33                                      // CRC
};

/* 0x07 Variometer
 * v_speed = +20.12 m / s -> 2012 (int16, cm / s, BE) → 0x07DC
 */
const uint8_t test_vario_packet[] = {0xC8, 0x04, 0x07, 0x07, 0xDC, // v_speed
                                     0xE5};

/* 0x08 Battery Sensor(per spec)
 * voltage  = 16.8 V ->  168 (uint16, dV, BE)      → 0x00A8
 * current  = 12.3 A ->  123 (uint16, dA, BE)      → 0x007B
 * used     = 1500 mAh(uint24, BE)                → 0x0005DC
 * remaining= 78 %  (uint8)
 */
const uint8_t test_battery_packet[] = {0xC8, 0x0A, 0x08, 0x00, 0xA8, // voltage = 168 *0.1V = 16.8V
                                       0x00, 0x7B,                   // current = 123 *0.1A = 12.3A
                                       0x00, 0x05, 0xDC,             // used = 1500 mAh
                                       0x4E,                         // remaining = 78%
                                       0x02};

/* 0x09 Barometric Altitude(& VSpeed)
 * altitude = 1234 dm -> 11234 (int16, decimeters + 10000, BE) → 0x2BE2
 * v_speed  = -150 cm / s -> -150 (int8, packed, BE)            → 0xDD
 */
const uint8_t test_baro_packet[] = {0xC8, 0x05, 0x09, 0x2B, 0xE2, // altitude
                                    0xDD,                         // v_speed
                                    0x03};

/* 0x0A Airspeed
 * airspeed = 36.0 km / h -> 360 (uint16, km / h * 10, BE) → 0x0168
 */
const uint8_t test_airspeed_packet[] = {0xC8, 0x04, 0x0A, 0x01, 0x68, 0x2E};

/* 0x0B Heartbeat(no payload) */
const uint8_t test_heartbeat_packet[] = {0xC8, 0x04, 0x0B, 0x00, 0xEA, 0x36};

/* 0x0C RPM
 * source_id = 1
 * rpm 0 = 15000 (int24, BE) → 0x003A98
 * rpm 1 = -122000 (int24, BE) → 0xFE2370
 */
const uint8_t test_rpm_packet[] = {0xC8, 0x09, 0x0C, 0x01, 0x00, 0x3A, 0x98, 0xFE, 0x23, 0x70, 0x58};

/* 0x0D Temperature
 * source_id = 11
 * temp 0 = 25.3 °C -> 253 (int16, 0.1 °C, BE) → 0x00FD
 * temp 1 = -12.1 °C -> -121 (int16, 0.1 °C, BE) → 0xFF87
 */
const uint8_t test_temp_packet[] = {0xC8, 0x07, 0x0D, 0x0B, 0x00, 0xFD, 0xFF, 0x87, 0x7F};

/* 0x11 Barometer
 * pressure = 101325 Pa (int32, BE) → 0x00018BCD
 * baro_temp = 2550 centidegrees (int32, BE) → 0x000009F6
 */
const uint8_t test_barometer_packet[] = {0xC8, 0x0A, 0x11, 0x00, 0x01, 0x8B, 0xCD, 0x00, 0x00, 0x09, 0xF6, 0xC6};

/* 0x12 Magnetometer
 * field_x = 1500 (0x05DC), field_y = -2000 (0xF830), field_z = 32000 (0x7D00) (int16, BE)
 */
const uint8_t test_magnetometer_packet[] = {0xC8, 0x08, 0x12, 0x05, 0xDC, 0xF8, 0x30, 0x7D, 0x00, 0x71};

/* 0x13 Accel Gyro
 * sample_time = 123456 us (0x0001E240, BE)
 * gyro = {100, -200, 300} -> 0x0064, 0xFF38, 0x012C
 * acc  = {1000, -2000, 16000} -> 0x03E8, 0xF830, 0x3E80
 * gyro_temp = 2530 centidegrees -> 0x09E2
 */
const uint8_t test_accel_gyro_packet[] = {0xC8, 0x14, 0x13, 0x00, 0x01, 0xE2, 0x40, 0x00, 0x64, 0xFF, 0x38, 0x01, 0x2C, 0x03, 0xE8, 0xF8, 0x30, 0x3E, 0x80, 0x09, 0xE2, 0x99};

/* 0x14 Link Statistics
 * upRSSI1=0x41 (−65 dBm), upRSSI2=0x42 (−66 dBm), upLQ=98% (0x62), upSNR=−7 dB(0xF9)
 * ant=1, rfMode=3, upTxPwr=5
 * dnRSSI=0x46 (−70 dBm), dnLQ=99% (0x63), dnSNR=−9 dB(0xF7)
 */
const uint8_t test_linkstats_packet[] = {0xC8, 0x0C, 0x14, 0x41, 0x42, 0x62, 0xF9, 0x01, 0x03, 0x05, 0x46, 0x63, 0xF7, 0xEB};

/* 0x15 Link Statistics Repeater (identical layout to 0x14) */
const uint8_t test_linkstats_repeater_packet[] = {0xC8, 0x0C, 0x15, 0x41, 0x42, 0x62, 0xF9, 0x01, 0x03, 0x05, 0x46, 0x63, 0xF7, 0xDF};

/* 0x16 RC Channels Packed(16ch @ 1500)
 * ch0..15 = 1500 (11 - bit, LSB - first across 22 bytes)
 */
const uint8_t test_rc_channels_packet[] = {0xC8, 0x18, 0x16, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F,
                                           0x7C, 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C, 0xAD};

/* 0x1C Link Statistics RX
 * rssi = 86
 * rssi_percent = 92
 * link_quality = 80
 * snr = -10
 * rf_power = 14
 */
const uint8_t test_link_rx_id_packet[] = {0xC8, 0x07, 0x1C, 0x56, 0x5C, 0x50, 0xF6, 0x0E, 0x87};

/* 0x1D Link Statistics TX
 * rssi = 40
 * rssi_percent = 22
 * link_quality = 50
 * snr = -7
 * rf_power = 12
 * fps = 30
 */
const uint8_t test_link_tx_id_packet[] = {0xC8, 0x08, 0x1D, 0x28, 0x16, 0x32, 0xF9, 0x0C, 0x1E, 0xA3};

/* 0x1E Attitude
 * pitch = −0.78 rad -> −7800 (int16, rad * 10000, BE) → 0xE188
 * roll  = +0.12 rad ->  1200 (int16, rad * 10000, BE) → 0x04B0
 * yaw   = +1.57 rad -> 15700 (int16, rad * 10000, BE) → 0x3D54
 */
const uint8_t test_attitude_packet[] = {0xC8, 0x08, 0x1E, 0xE1, 0x88, 0x04, 0xB0, 0x3D, 0x54, 0x81};

/* 0x21 Flight Mode = "ANGLE" + NUL */
const uint8_t test_flightmode_packet[] = {0xC8, 0x08, 0x21, 'A', 'N', 'G', 'L', 'E', 0x00, 0x87};

/* ===== Extended frames(0x28 + ): payload begins [DEST, ORIGIN] ===== */

/* 0x28 Device Ping(DEST=BROADCAST(0x00), ORIGIN=RADIO_TX(0xEA)) */
const uint8_t test_device_ping_packet[] = {0xC8, 0x04, 0x28, 0x00, 0xEA, 0x54};

/* 0x29 Device Info(DEST=RADIO_TX, ORIGIN=FLIGHT_CONTROLLER)
 * serial=0x12345678, hw=0x00010002, sw=0x00030004, fieldCnt=5, paramVer=2, name="CRSF - DEV"
 */
const uint8_t test_device_info_packet[] = {0xC8, 0x1B, 0x29, 0xEA, 0xC8,                      // DEST, ORIGIN
                                           'C',  'R',  'S',  'F',  '-',  'D', 'E', 'V', 0x00, // name + NUL
                                           0x12, 0x34, 0x56, 0x78,                            // serial
                                           0x00, 0x01, 0x00, 0x02,                            // hw
                                           0x00, 0x03, 0x00, 0x04,                            // sw
                                           0x05, 0x02,                                        // fieldCnt, paramVer
                                           0xC6};

/* 0x2C Parameter Read request(DEST=FC, ORIGIN=RADIO_TX) number = 0x01, chunk_number=0x02 */
const uint8_t test_param_read_packet[] = {0xC8, 0x06, 0x2C, 0xC8, 0xEA, 0x01, 0x02, 0x3B};

/* 0x2D Parameter Write request(DEST=FC, ORIGIN=RADIO_TX) field id 0x0001, value=0x2A */
const uint8_t test_param_write_packet[] = {0xC8, 0x06, 0x2D, 0xC8, 0xEA, 0x01, 0x2A, 0x00};

/* 0x32 Command(DEST=CRSF_RX, ORIGIN=RADIO_TX) command_ID=Crossfire(0x10), Payload=BIND(0x01) */
const uint8_t test_command_packet[] = {0xC8, 0x07, 0x32, 0xEC, 0xEA, 0x10, 0x01, 0x34, 0xF6};

/* Test Constants and Helpers */

#if CRSF_ENABLE_FRESHNESS_CHECK
static uint32_t mock_timestamp = 12345;

static uint32_t test_getTimestamp_ms(void) { return mock_timestamp; }
#endif

static uint8_t test_calc_checksum(const uint8_t* data, uint8_t length, uint8_t poly) {
    uint8_t crc = 0x00; // Initialize CRC to 0
    for (uint8_t ii = 0; ii < length; ii++) {
        crc ^= data[ii];
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ poly;
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void test_build_dummy_RC_frame(uint8_t* frame, uint8_t* frameLength) {
    memset(frame, 0x00, CRSF_MAX_FRAME_LEN);

    *frameLength = 22U + 3U + 1U;
    frame[0] = CRSF_ADDRESS_BROADCAST;
    frame[1] = 22U + 2U;
    frame[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    for (uint8_t ii = 0; ii < 22; ii++) {
        frame[3 + ii] = ii + 80;
    }
    frame[25] = test_calc_checksum(frame + 2U, 23U, 0xD5U);
}

#if CRSF_ENABLE_COMMAND
/* GoldenFrame builder for Direct Command(0x32)
 * Frame: [addr][len][0x32][dest][origin][cmd_id][payload...][inner_crc(0xBA)][outer_crc(0xD5)]
 */
static void test_build_golden_CMD_frame(uint8_t bus_addr, uint8_t dest, uint8_t origin, uint8_t cmd_id, const uint8_t* pl, uint8_t pl_len, uint8_t* out, uint8_t* out_len) {
    uint8_t* pay = out + CRSF_STD_HDR_SIZE;
    uint8_t off = 0;

    out[0] = bus_addr;
    out[2] = CRSF_FRAMETYPE_COMMAND;

    pay[off++] = dest;
    pay[off++] = origin;
    pay[off++] = cmd_id;

    if (pl && pl_len) {
        memcpy(pay + off, pl, pl_len);
        off = (uint8_t)(off + pl_len);
    }

    /* inner(0xBA) over [type..last payload] */
    pay[off++] = test_calc_checksum(out + 2U, (uint8_t)(1U + 2U + 1U + pl_len), 0xBAU);

    /* outer(0xD5) */

    uint8_t len_plus_type = (uint8_t)(1U + off);
    out[1] = (uint8_t)(len_plus_type + CRSF_CRC_SIZE);
    out[CRSF_STD_HDR_SIZE + off] = test_calc_checksum(out + 2U, len_plus_type, 0xD5U);
    *out_len = (uint8_t)(CRSF_STD_HDR_SIZE + off + CRSF_CRC_SIZE);
}
#endif

static inline uint8_t* put_be32(uint8_t* p, int32_t v) {
    p[0] = (uint8_t)((uint32_t)v >> 24);
    p[1] = (uint8_t)((uint32_t)v >> 16);
    p[2] = (uint8_t)((uint32_t)v >> 8);
    p[3] = (uint8_t)((uint32_t)v);
    return p + 4U;
}

/* Raw frame builder for decoder tests: [sync][len][type][payload...][crc] */
static inline uint8_t test_make_frame(uint8_t* out, uint8_t type, const uint8_t* pl, uint8_t n) {
    out[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    out[1] = (uint8_t)(n + 2U);
    out[2] = type;
    memcpy(&out[3], pl, n);
    out[3U + n] = test_calc_checksum(&out[2], (uint8_t)(n + 1U), 0xD5U);
    return (uint8_t)(n + 4U);
}

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
/* Process a single-chunk 0x2B frame and parse its entry, as the application does */
static inline CRSF_Status_t test_process_entry_frame(CRSF_t* crsf, const uint8_t* frame, CRSF_FrameType_t* type) {
    CRSF_Status_t status = CRSF_processFrame(crsf, frame, type);
    if ((status == CRSF_SUCCESS) && (*type == CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY)) {
        status = CRSF_parseParamEntry(&(crsf->ParamSettingsEntry), crsf->ParamSettingsEntry.chunk_data, crsf->ParamSettingsEntry.chunk_len);
    }
    return status;
}
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP || CRSF_ENABLE_COMMAND
static uint8_t* put_cstr(uint8_t* p, const char* s) {
    while (*s) {
        *p++ = (uint8_t)*s++;
    }
    *p++ = 0;
    return p;
}
#endif

/* ============================================================================
 * INITIALIZATION AND CONFIGURATION TESTS
 * ============================================================================ */

static void test_init_null(void** state) {
    (void)state;
    CRSF_init(NULL); // Should not crash
}

static void test_init_defaults_and_clear(void** state) {
    (void)state;
    CRSF_t crsf;
    memset(&crsf, 0xFF, sizeof(crsf));
    CRSF_init(&crsf);

    /* Spot - check a few fields are 0 */
    for (uint8_t ii = 0; ii < CRSF_RC_CHANNELS; ii++) {
        assert_int_equal(crsf.RC.channels[ii], 0);
    }

#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats;
    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.commands_rx, 0);
    assert_int_equal(stats.frames_bad_addr, 0);
    assert_int_equal(stats.frames_bad_crc, 0);
    assert_int_equal(stats.frames_bad_len, 0);
    assert_int_equal(stats.frames_total, 0);
    assert_int_equal(stats.frames_unsupported, 0);
#endif

#if CRSF_ENABLE_FRESHNESS_CHECK
    assert_true(crsf.getTimestamp_ms == NULL);
    for (uint8_t ii = 0; ii < CRSF_TRACKED_FRAME_TYPES; ii++) {
        assert_int_equal(crsf._packet_times[ii], 0);
    }
#endif
}

#if CRSF_ENABLE_FRESHNESS_CHECK
static void test_timestamp_callback_setting(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);

    // Test setting callback
    CRSF_setTimestampCallback(&crsf, test_getTimestamp_ms);
    assert_false(crsf.getTimestamp_ms == NULL);

    // Test with NULL state
    CRSF_setTimestampCallback(NULL, test_getTimestamp_ms); // Should not crash
}
#endif

/* ============================================================================
 * BASIC TESTS
 * ============================================================================ */

static void test_build_null_ptrs(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    assert_true(CRSF_buildFrame(NULL, CRSF_ADDRESS_BROADCAST, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, frame, &frameLength) == CRSF_ERROR_NULL_POINTER);
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_BROADCAST, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, NULL, &frameLength) == CRSF_ERROR_NULL_POINTER);
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_BROADCAST, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, frame, NULL) == CRSF_ERROR_NULL_POINTER);
}

static void test_process_null_ptrs(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN] = {0};
    CRSF_FrameType_t frameType = 0;
    assert_true(CRSF_processFrame(NULL, frame, &frameType) == CRSF_ERROR_NULL_POINTER);
    assert_true(CRSF_processFrame(&crsf, NULL, &frameType) == CRSF_ERROR_NULL_POINTER);
    assert_true(CRSF_processFrame(&crsf, frame, NULL) == CRSF_ERROR_NULL_POINTER);
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
    assert_true(CRSF_parseParamEntry(NULL, frame, 4) == CRSF_ERROR_NULL_POINTER);
    assert_true(CRSF_parseParamEntry(&crsf.ParamSettingsEntry, NULL, 4) == CRSF_ERROR_NULL_POINTER);
#endif
}

#if CRSF_ENABLE_ADDRESS_VALIDATION
static void test_all_valid_addresses(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t buf[128];
    uint8_t frameLength = 0;

    /* Test all valid addresses from the enum */
    CRSF_Address_t valid_addresses[] = {
        CRSF_ADDRESS_BROADCAST,
        CRSF_ADDRESS_CLOUD,
        CRSF_ADDRESS_USB,
        CRSF_ADDRESS_BLUETOOTH_MODULE,
        CRSF_ADDRESS_WIFI_RECEIVER,
        CRSF_ADDRESS_VIDEO_RECEIVER,
        CRSF_ADDRESS_TBS_CORE_PNP_PRO,
        CRSF_ADDRESS_RESERVED1,
        CRSF_ADDRESS_ESC_1,
        CRSF_ADDRESS_ESC_2,
        CRSF_ADDRESS_ESC_3,
        CRSF_ADDRESS_ESC_4,
        CRSF_ADDRESS_ESC_5,
        CRSF_ADDRESS_ESC_6,
        CRSF_ADDRESS_ESC_7,
        CRSF_ADDRESS_ESC_8,
        CRSF_ADDRESS_CROSSFIRE_RESERVED1,
        CRSF_ADDRESS_CROSSFIRE_RESERVED2,
        CRSF_ADDRESS_CURRENT_SENSOR,
        CRSF_ADDRESS_GPS,
        CRSF_ADDRESS_TBS_BLACKBOX,
        CRSF_ADDRESS_FLIGHT_CONTROLLER,
        CRSF_ADDRESS_RESERVED2,
        CRSF_ADDRESS_RACE_TAG,
        CRSF_ADDRESS_VTX,
        CRSF_ADDRESS_RADIO_TRANSMITTER,
        CRSF_ADDRESS_REPEATER_RECEIVER,
        CRSF_ADDRESS_CRSF_RECEIVER,
        CRSF_ADDRESS_REPEATER_TRANSMITTER,
        CRSF_ADDRESS_CRSF_TRANSMITTER,
        CRSF_ADDRESS_ELRS_LUA,
    };

    for (uint8_t ii = 0; ii < sizeof(valid_addresses) / sizeof(valid_addresses[0]); ii++) {
        frameLength = 0;
        assert_int_not_equal(CRSF_buildFrame(&crsf, valid_addresses[ii], CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, buf, &frameLength), CRSF_ERROR_ADDR);
    }

    /* Test some invalid addresses (0x01/0x02 below NAT range, 0x88/0xAA/0xFF outside it) */
    uint8_t invalid_addresses[] = {0x01, 0x02, 0x88, 0xAA, 0xFF};
    for (uint8_t ii = 0; ii < sizeof(invalid_addresses) / sizeof(invalid_addresses[0]); ii++) {
        frameLength = 0;
        assert_true(CRSF_buildFrame(&crsf, invalid_addresses[ii], CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, buf, &frameLength) == CRSF_ERROR_ADDR);
    }
}

static void test_build_invalid_address(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    assert_true(CRSF_buildFrame(&crsf, 0xFF, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) == CRSF_ERROR_ADDR);
}

static void test_process_invalid_address(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_FrameType_t frameType = 0;
    frame[0] = 0xFF;
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_ADDR);
}
#endif
#if CRSF_ENABLE_ADDRESS_VALIDATION
static void test_address_validation_repeater_nat(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;

    /* Accepted addresses: build must not fail with CRSF_ERROR_ADDR
     * (it may return CRSF_ERROR_INVALID_FRAME if the type is disabled, which is fine). */
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_REPEATER_RECEIVER, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) != CRSF_ERROR_ADDR);
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_REPEATER_TRANSMITTER, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) != CRSF_ERROR_ADDR);
    assert_true(CRSF_buildFrame(&crsf, 0x40, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) != CRSF_ERROR_ADDR); /* NAT range */
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_NAT_MIN, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) != CRSF_ERROR_ADDR);
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_NAT_MAX, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) != CRSF_ERROR_ADDR);

    /* Rejected: 0x8B is neither a known device address nor within the NAT range */
    assert_true(CRSF_buildFrame(&crsf, 0x8B, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) == CRSF_ERROR_ADDR);
}
#endif

static void test_build_invalid_frame(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_BROADCAST, (CRSF_FrameType_t)0xFF, 0, frame, &frameLength) == CRSF_ERROR_INVALID_FRAME);
}

static void test_process_invalid_frame(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_FrameType_t frameType = 0;
    uint8_t frameLength = 0;
    test_build_dummy_RC_frame(frame, &frameLength);
    frame[2] = 0xFF;
    frame[frameLength - 1U] = test_calc_checksum(frame + 2U, frameLength - 3U, 0xD5U); // re - calculate checksum
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_INVALID_FRAME);
}

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_valid_lengths(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_FrameType_t frameType = 0;
    uint8_t frame[128];

    /* Test each frame type's length validation by constructing invalid frames */
    struct {
        CRSF_FrameType_t type;
        uint8_t min_payload_len;
        uint8_t valid_payload_len;
    } frame_tests[] = {
        {CRSF_FRAMETYPE_GPS, CRSF_WIRE_SIZE_GPS, CRSF_WIRE_SIZE_GPS},
        {CRSF_FRAMETYPE_GPS_TIME, CRSF_WIRE_SIZE_GPS_TIME, CRSF_WIRE_SIZE_GPS_TIME},
        {CRSF_FRAMETYPE_GPS_EXTENDED, CRSF_WIRE_SIZE_GPS_EXTENDED, CRSF_WIRE_SIZE_GPS_EXTENDED},
        {CRSF_FRAMETYPE_VARIO, CRSF_WIRE_SIZE_VARIO, CRSF_WIRE_SIZE_VARIO},
        {CRSF_FRAMETYPE_BATTERY_SENSOR, CRSF_WIRE_SIZE_BATTERY_SENSOR, CRSF_WIRE_SIZE_BATTERY_SENSOR},
        {CRSF_FRAMETYPE_BAROALT_VSPEED, CRSF_WIRE_SIZE_BAROALT_VSPEED, CRSF_WIRE_SIZE_BAROALT_VSPEED},
        {CRSF_FRAMETYPE_AIRSPEED, CRSF_WIRE_SIZE_AIRSPEED, CRSF_WIRE_SIZE_AIRSPEED},
        {CRSF_FRAMETYPE_HEARTBEAT, CRSF_WIRE_SIZE_HEARTBEAT, CRSF_WIRE_SIZE_HEARTBEAT},
        {CRSF_FRAMETYPE_RPM, CRSF_WIRE_SIZE_RPM_MIN, 7},
        {CRSF_FRAMETYPE_TEMPERATURE, CRSF_WIRE_SIZE_TEMPERATURE_MIN, 5},
        {CRSF_FRAMETYPE_VOLTAGES, CRSF_WIRE_SIZE_VOLTAGES_MIN, 5},
        {CRSF_FRAMETYPE_VTX, CRSF_WIRE_SIZE_VTX, CRSF_WIRE_SIZE_VTX},
        {CRSF_FRAMETYPE_BAROMETER, CRSF_WIRE_SIZE_BAROMETER, CRSF_WIRE_SIZE_BAROMETER},
        {CRSF_FRAMETYPE_MAGNETOMETER, CRSF_WIRE_SIZE_MAGNETOMETER, CRSF_WIRE_SIZE_MAGNETOMETER},
        {CRSF_FRAMETYPE_ACCEL_GYRO, CRSF_WIRE_SIZE_ACCEL_GYRO, CRSF_WIRE_SIZE_ACCEL_GYRO},
        {CRSF_FRAMETYPE_LINK_STATISTICS, CRSF_WIRE_SIZE_LINK_STATISTICS, CRSF_WIRE_SIZE_LINK_STATISTICS},
        {CRSF_FRAMETYPE_LINK_STATISTICS_REPEATER, CRSF_WIRE_SIZE_LINK_STATISTICS_REPEATER, CRSF_WIRE_SIZE_LINK_STATISTICS_REPEATER},
        {CRSF_FRAMETYPE_RC_CHANNELS_PACKED, CRSF_WIRE_SIZE_RC_CHANNELS_PACKED, CRSF_WIRE_SIZE_RC_CHANNELS_PACKED},
        {CRSF_FRAMETYPE_LINK_STATISTICS_RX, CRSF_WIRE_SIZE_LINK_STATISTICS_RX_MIN, CRSF_WIRE_SIZE_LINK_STATISTICS_RX},
        {CRSF_FRAMETYPE_LINK_STATISTICS_TX, CRSF_WIRE_SIZE_LINK_STATISTICS_TX_MIN, CRSF_WIRE_SIZE_LINK_STATISTICS_TX},
        {CRSF_FRAMETYPE_ATTITUDE, CRSF_WIRE_SIZE_ATTITUDE, CRSF_WIRE_SIZE_ATTITUDE},
        {CRSF_FRAMETYPE_MAVLINK_FC, CRSF_WIRE_SIZE_MAVLINK_FC, CRSF_WIRE_SIZE_MAVLINK_FC},
        {CRSF_FRAMETYPE_FLIGHT_MODE, CRSF_WIRE_SIZE_FLIGHT_MODE_MIN, 16},
        {CRSF_FRAMETYPE_ESP_NOW_MESSAGES, CRSF_WIRE_SIZE_ESP_NOW_MESSAGES, CRSF_WIRE_SIZE_ESP_NOW_MESSAGES},
        {CRSF_FRAMETYPE_DEVICE_PING, CRSF_WIRE_SIZE_PING, CRSF_WIRE_SIZE_PING},
        {CRSF_FRAMETYPE_DEVICE_INFO, CRSF_WIRE_SIZE_DEVICE_INFO_MIN, 20},
        {CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, CRSF_WIRE_SIZE_PARAM_ENTRY_MIN, 10},
        {CRSF_FRAMETYPE_PARAMETER_READ, CRSF_WIRE_SIZE_PARAM_READ, CRSF_WIRE_SIZE_PARAM_READ},
        {CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_WIRE_SIZE_PARAM_WRITE_MIN, 5},
        {CRSF_FRAMETYPE_COMMAND, CRSF_WIRE_SIZE_COMMAND_MIN, 6},
        {CRSF_FRAMETYPE_MAVLINK_ENVELOPE, CRSF_WIRE_SIZE_MAVLINK_ENV_MIN, 10},
        {CRSF_FRAMETYPE_MAVLINK_STATUS, CRSF_WIRE_SIZE_MAVLINK_STATUS, CRSF_WIRE_SIZE_MAVLINK_STATUS},
    };

    for (uint8_t ii = 0; ii < sizeof(frame_tests) / sizeof(frame_tests[0]); ii++) {
        /* Test frame too short */
        frame[0] = CRSF_ADDRESS_BROADCAST;
        frame[1] = frame_tests[ii].min_payload_len + 2U - 1U; // +1 for type +1 for CRC, -1 to make it invalid
        frame[2] = frame_tests[ii].type;
        memset(&frame[3], 0x00, frame[1] - 2U); /* fill payload */
        frame[frame[1] + 1U] = test_calc_checksum(frame + 2U, frame[1] - 1U, 0xD5U);

        assert_true(test_process_entry_frame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);

        /* Test valid frame length */
        frame[1] = frame_tests[ii].valid_payload_len + 2U; /* +1 for type +1 for CRC */
        memset(&frame[3], 0x00, frame[1] - 2U);            /* fill payload */
        frame[frame[1] + 1U] = test_calc_checksum(&frame[2], frame[1] - 1, 0xD5U);

        /* This might fail due to content but should pass length validation */
        assert_true(test_process_entry_frame(&crsf, frame, &frameType) != CRSF_ERROR_TYPE_LENGTH);
    }
}
#endif

static void test_process_wrong_length(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_FrameType_t frameType = 0;
    uint8_t frameLength = 0;
    test_build_dummy_RC_frame(frame, &frameLength);

    frame[1] = 0xFF; // Bigger than maximum
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_LENGTH);
    frame[1] = 1; // Smaller than minimum
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_LENGTH);
    frame[1] = 4; // Wrong for RC frame
#ifdef CRSF_CONFIG_RX
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
#endif
}

static void test_process_wrong_CRC(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_FrameType_t frameType = 0;
    uint8_t frameLength = 0;
    test_build_dummy_RC_frame(frame, &frameLength);

    frame[frameLength - 3U] += 1;
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_CHECKSUM_FAIL);
}

/* ============================================================================
 * STATISTICS TESTS
 * ============================================================================ */

#if CRSF_ENABLE_STATS
static void test_stats_getter_and_reset(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);

    CRSF_Stats_t stats;
    CRSF_getStats(&crsf, &stats);

    // Initial state
    assert_int_equal(stats.commands_rx, 0);
    assert_int_equal(stats.frames_bad_addr, 0);
    assert_int_equal(stats.frames_bad_crc, 0);
    assert_int_equal(stats.frames_bad_len, 0);
    assert_int_equal(stats.frames_total, 0);
    assert_int_equal(stats.frames_unsupported, 0);

    // Process some data to change stats
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength;
    CRSF_FrameType_t frameType;
    test_build_dummy_RC_frame(frame, &frameLength);
    CRSF_processFrame(&crsf, frame, &frameType);

    // Create bad frame
    frame[1] = 1; // Bad length
    CRSF_processFrame(&crsf, frame, &frameType);

    CRSF_getStats(&crsf, &stats);

    assert_int_equal(stats.frames_total, 2);
    assert_int_equal(stats.frames_bad_len, 1);

    // Test reset
    CRSF_resetStats(&crsf);
    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.commands_rx, 0);
    assert_int_equal(stats.frames_bad_addr, 0);
    assert_int_equal(stats.frames_bad_crc, 0);
    assert_int_equal(stats.frames_bad_len, 0);
    assert_int_equal(stats.frames_total, 0);
    assert_int_equal(stats.frames_unsupported, 0);
}

static void test_stats_null_arguments(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);

    CRSF_Stats_t stats;

    // Test NULL arguments - should not crash
    CRSF_getStats(NULL, &stats);
    CRSF_getStats(&crsf, NULL);
    CRSF_resetStats(NULL);
}

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_stats_comprehensive_counting(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);

    CRSF_Stats_t stats;

    // Process some data to change stats
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength;
    CRSF_FrameType_t frameType;
    uint8_t tmp = 0;
    test_build_dummy_RC_frame(frame, &frameLength);

    // Good servo frames
    for (uint8_t ii = 0; ii < 3; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }

    // Create bad frames
    tmp = frame[1];

    frame[1] = 1; // Bad length
    for (uint8_t ii = 0; ii < 2; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }

    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.frames_total, 5);
    assert_int_equal(stats.frames_bad_len, 2);

    frame[1] = 21; // Bad type length

    for (uint8_t ii = 0; ii < 2; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }

    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.frames_total, 7);
    assert_int_equal(stats.frames_bad_len, 4);
    frame[1] = tmp;

    tmp = frame[frameLength - 1U];
    frame[frameLength - 1U] += 1; // Bad CRC
    for (uint8_t ii = 0; ii < 3; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }

    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.frames_total, 10);
    assert_int_equal(stats.frames_bad_len, 4);
    assert_int_equal(stats.frames_bad_crc, 3);
    frame[frameLength - 1U] = tmp;

    tmp = frame[2];
    frame[2] = 0xFF; // Bad type
    frame[frameLength - 1] = test_calc_checksum(frame + 2U, frameLength - 3U, 0xD5U);
    for (uint8_t ii = 0; ii < 3; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }
    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.frames_total, 13);
    assert_int_equal(stats.frames_bad_len, 4);
    assert_int_equal(stats.frames_bad_crc, 3);
    assert_int_equal(stats.frames_unsupported, 3);
    frame[2] = tmp;
    frame[frameLength - 1] = test_calc_checksum(frame + 2U, frameLength - 3U, 0xD5U);

#if CRSF_ENABLE_ADDRESS_VALIDATION
    tmp = frame[0];
    frame[0] = 0xFF; // Bad Address
    for (uint8_t ii = 0; ii < 3; ii++) {
        CRSF_processFrame(&crsf, frame, &frameType);
    }
    CRSF_getStats(&crsf, &stats);
    assert_int_equal(stats.frames_total, 16);
    assert_int_equal(stats.frames_bad_len, 4);
    assert_int_equal(stats.frames_bad_crc, 3);
    assert_int_equal(stats.frames_unsupported, 3);
    assert_int_equal(stats.frames_bad_addr, 3);
    frame[0] = tmp;
#endif
}
#endif
#endif

/* ============================================================================
 * FRESHNESS CHECKING TESTS
 * ============================================================================ */

#if CRSF_ENABLE_FRESHNESS_CHECK
static void test_freshness_basic_functionality(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_setTimestampCallback(&crsf, test_getTimestamp_ms);

    // Initially no frames should be fresh
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 100));
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_GPS, 100));

    // Process some data
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength;
    CRSF_FrameType_t frameType;
    test_build_dummy_RC_frame(frame, &frameLength);
    CRSF_processFrame(&crsf, frame, &frameType);

    // Should be fresh immediately
    assert_true(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 0));
    assert_true(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 100));
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_GPS, 100)); // Different type

    // Advance time
    mock_timestamp += 50;
    assert_true(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 100)); // Still fresh
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 30)); // Too old

    // Advance time further
    mock_timestamp += 100;
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 100)); // Now stale
}

static void test_freshness_invalid_arguments(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_setTimestampCallback(&crsf, test_getTimestamp_ms);

    // Process some data
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength;
    CRSF_FrameType_t frameType;
    test_build_dummy_RC_frame(frame, &frameLength);
    CRSF_processFrame(&crsf, frame, &frameType);

    // Test invalid frame type
    assert_false(CRSF_isFrameFresh(&crsf, CRSF_TRACKED_FRAME_TYPES, 10));
    assert_false(CRSF_isFrameFresh(&crsf, 255, 10));

    // Test NULL state
    assert_false(CRSF_isFrameFresh(NULL, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 10));

    // Test no callback set
    CRSF_t no_callback;
    CRSF_init(&no_callback);
    assert_false(CRSF_isFrameFresh(&no_callback, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 10));
}

static void test_freshness_edge_cases(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_setTimestampCallback(&crsf, test_getTimestamp_ms);

    // Process some data
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength;
    CRSF_FrameType_t frameType;
    test_build_dummy_RC_frame(frame, &frameLength);
    CRSF_processFrame(&crsf, frame, &frameType);

    assert_true(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 0));

    // Test timestamp wrap - around scenario
    mock_timestamp = UINT32_MAX - 10;
    CRSF_processFrame(&crsf, frame, &frameType);

    mock_timestamp = 10; // Wrapped around
    assert_true(CRSF_isFrameFresh(&crsf, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 30));
}
#endif

/* ============================================================================
 * FRAME TESTS (grouped per frame: build -> process -> roundtrip)
 * ============================================================================ */

/* ---------------------------------------------------------------------------
 * 0x02 GPS
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_RX)
static void test_build_gps(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.GPS.latitude = 454636810; // 45.463681° * 1e7
    crsf.GPS.longitude = 91881710; //  9.188171° * 1e7
    crsf.GPS.groundspeed = 551;    // 55.1 km / h * 10
    crsf.GPS.heading = 12345;      // 123.45° * 100
    crsf.GPS.altitude = 1250;      // meters + 1000
    crsf.GPS.satellites = 9;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_GPS, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_gps_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_TX)
static void test_process_gps(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_gps_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_GPS);
    assert_int_equal(crsf.GPS.latitude, 454636810);
    assert_int_equal(crsf.GPS.longitude, 91881710);
    assert_int_equal(crsf.GPS.groundspeed, 551);
    assert_int_equal(crsf.GPS.heading, 12345);
    assert_int_equal(crsf.GPS.altitude, 1250);
    assert_int_equal(crsf.GPS.satellites, 9);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS
static void test_roundtrip_gps(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case GPS packet */
    tx.GPS.altitude = 0xABCD;
    tx.GPS.groundspeed = 40;
    tx.GPS.heading = 3;
    tx.GPS.latitude = (int32_t)0xABCDEF12;
    tx.GPS.longitude = (int32_t)0x8BCDEF12;
    tx.GPS.satellites = 2;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CRSF_RECEIVER, CRSF_FRAMETYPE_GPS, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_GPS_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_GPS);

    /* Check received frame */
    assert_int_equal(rx.GPS.altitude, 0xABCD);
    assert_int_equal(rx.GPS.groundspeed, 40);
    assert_int_equal(rx.GPS.heading, 3);
    assert_int_equal(rx.GPS.latitude, (int32_t)0xABCDEF12);
    assert_int_equal(rx.GPS.longitude, (int32_t)0x8BCDEF12);
    assert_int_equal(rx.GPS.satellites, 2);

#if CRSF_ENABLE_STATS
    assert_int_equal(rx.Stats.frames_total, 1);
#endif
#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_GPS < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x03 GPS_TIME
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS_TIME
static void test_roundtrip_gps_time(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case GPS time packet */
    tx.GPS_Time.year = 2025;
    tx.GPS_Time.month = 12;
    tx.GPS_Time.day = 31;
    tx.GPS_Time.hour = 23;
    tx.GPS_Time.minute = 59;
    tx.GPS_Time.second = 59;
    tx.GPS_Time.millisecond = 999;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_GPS, CRSF_FRAMETYPE_GPS_TIME, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_GPS_Time_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_GPS_TIME);

    /* Check received frame */
    assert_int_equal(rx.GPS_Time.year, 2025);
    assert_int_equal(rx.GPS_Time.month, 12);
    assert_int_equal(rx.GPS_Time.day, 31);
    assert_int_equal(rx.GPS_Time.hour, 23);
    assert_int_equal(rx.GPS_Time.minute, 59);
    assert_int_equal(rx.GPS_Time.second, 59);
    assert_int_equal(rx.GPS_Time.millisecond, 999);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_GPS_TIME < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS_TIME, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS_TIME, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x06 GPS_EXTENDED
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS_EXTENDED
static void test_roundtrip_gps_extended(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case GPS extended packet */
    tx.GPS_Ext.fix_type = 3;
    tx.GPS_Ext.n_speed = 0x7BCD;
    tx.GPS_Ext.e_speed = (int16_t)0xABCD;
    tx.GPS_Ext.v_speed = -500;
    tx.GPS_Ext.h_speed_acc = 100;
    tx.GPS_Ext.track_acc = 50;
    tx.GPS_Ext.alt_ellipsoid = 1500;
    tx.GPS_Ext.h_acc = 300;
    tx.GPS_Ext.v_acc = 200;
    tx.GPS_Ext.reserved = 0xAA;
    tx.GPS_Ext.hDOP = 15;
    tx.GPS_Ext.vDOP = 25;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_GPS, CRSF_FRAMETYPE_GPS_EXTENDED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_GPS_Ext_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_GPS_EXTENDED);

    /* Check received frame */
    assert_int_equal(rx.GPS_Ext.fix_type, 3);
    assert_int_equal(rx.GPS_Ext.n_speed, 0x7BCD);
    assert_int_equal(rx.GPS_Ext.e_speed, (int16_t)0xABCD);
    assert_int_equal(rx.GPS_Ext.v_speed, -500);
    assert_int_equal(rx.GPS_Ext.h_speed_acc, 100);
    assert_int_equal(rx.GPS_Ext.track_acc, 50);
    assert_int_equal(rx.GPS_Ext.alt_ellipsoid, 1500);
    assert_int_equal(rx.GPS_Ext.h_acc, 300);
    assert_int_equal(rx.GPS_Ext.v_acc, 200);
    assert_int_equal(rx.GPS_Ext.reserved, 0xAA);
    assert_int_equal(rx.GPS_Ext.hDOP, 15);
    assert_int_equal(rx.GPS_Ext.vDOP, 25);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_GPS_EXTENDED < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS_EXTENDED, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_GPS_EXTENDED, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x07 VARIO
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_RX)
static void test_build_vario(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Vario.v_speed = (int16_t)(20.12f * 100); // cm / s
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_VARIO, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_vario_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_TX)
static void test_process_vario(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_vario_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VARIO);
    assert_int_equal(crsf.Vario.v_speed, (int16_t)(20.12f * 100));
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VARIO
static void test_roundtrip_vario(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case vario packet */
    tx.Vario.v_speed = (int16_t)0xABCD; // Strong downward speed

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_VARIO, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Vario_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VARIO);

    /* Check received frame */
    assert_int_equal(rx.Vario.v_speed, (int16_t)0xABCD);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_VARIO < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VARIO, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VARIO, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x08 BATTERY_SENSOR
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_RX)
static void test_build_battery(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Battery.voltage = 168;        // 16.8V
    crsf.Battery.current = 123;        // 12.3A
    crsf.Battery.capacity_used = 1500; // 1500 mAh
    crsf.Battery.remaining = 78;       // 78%
    crsf.Battery.id = 3;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BATTERY_SENSOR, 0, frame, &frameLength) == CRSF_SUCCESS);
    /* legacy payload + optional sensor id */
    uint8_t pl[CRSF_WIRE_SIZE_BATTERY_SENSOR_ID], golden[CRSF_MAX_FRAME_LEN];
    memcpy(pl, &test_battery_packet[CRSF_STD_HDR_SIZE], CRSF_WIRE_SIZE_BATTERY_SENSOR);
    pl[8] = 3;
    const uint8_t goldenLength = test_make_frame(golden, CRSF_FRAMETYPE_BATTERY_SENSOR, pl, sizeof(pl));
    assert_int_equal(frameLength, goldenLength);
    assert_memory_equal(frame, golden, goldenLength);
}
#endif
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_TX)
static void test_process_battery(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_battery_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BATTERY_SENSOR);
    assert_int_equal(crsf.Battery.voltage, 168);
    assert_int_equal(crsf.Battery.current, 123);
    assert_int_equal(crsf.Battery.capacity_used, 1500);
    assert_int_equal(crsf.Battery.remaining, 78);
    assert_int_equal(crsf.Battery.id, 0); /* legacy frame */

    /* optional sensor id */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t pl[CRSF_WIRE_SIZE_BATTERY_SENSOR_ID];
    memcpy(pl, &test_battery_packet[CRSF_STD_HDR_SIZE], CRSF_WIRE_SIZE_BATTERY_SENSOR);
    pl[8] = 7;
    (void)test_make_frame(frame, CRSF_FRAMETYPE_BATTERY_SENSOR, pl, sizeof(pl));
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.Battery.remaining, 78);
    assert_int_equal(crsf.Battery.id, 7);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_BATTERY_SENSOR
static void test_roundtrip_battery_sensor(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case battery packet */
    tx.Battery.voltage = 0x7BCD;          // Maximum voltage
    tx.Battery.current = (int16_t)0xABCD; // Negative current(regenerative braking)
    tx.Battery.capacity_used = 0xFFFFFF;  // Maximum capacity used(24 - bit)
    tx.Battery.remaining = 0;             // Empty battery

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CURRENT_SENSOR, CRSF_FRAMETYPE_BATTERY_SENSOR, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Battery_t) + 3U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BATTERY_SENSOR);

    /* Check received frame */
    assert_int_equal(rx.Battery.voltage, 0x7BCD);
    assert_int_equal(rx.Battery.current, (int16_t)0xABCD);
    assert_int_equal(rx.Battery.capacity_used, 0xFFFFFF);
    assert_int_equal(rx.Battery.remaining, 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_BATTERY_SENSOR < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_BATTERY_SENSOR, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_BATTERY_SENSOR, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x09 BAROALT_VSPEED
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_RX)
static void test_build_baro(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.BaroAlt_VS.altitude = 1234; // 1234 dm
    crsf.BaroAlt_VS.vertical_speed = -150;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_baro_packet[ii]);
    }

    /* vertical speed beyond the +-25 m/s range saturates */
    const int16_t vsIn[] = {2700, 5000, INT16_MAX, -2700, -5000, INT16_MIN + 1};
    const int8_t vsOut[] = {127, 127, 127, -127, -127, -127};
    for (uint8_t ii = 0; ii < (uint8_t)(sizeof(vsIn) / sizeof(vsIn[0])); ii++) {
        crsf.BaroAlt_VS.vertical_speed = vsIn[ii];
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
        assert_int_equal((int8_t)frame[CRSF_STD_HDR_SIZE + 2U], vsOut[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
static void test_process_baro(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_baro_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);
    assert_int_equal(crsf.BaroAlt_VS.altitude, 1234);
    assert_int_in_range(crsf.BaroAlt_VS.vertical_speed, -155, -145);

    /* most negative packed vertical speed (-128) */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    const uint8_t pl[] = {0x00, 0x00, 0x80};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_BAROALT_VSPEED, pl, sizeof(pl));
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.BaroAlt_VS.vertical_speed, -2688);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_BAROALT_VSPEED
static void test_roundtrip_baroalt_vspeed(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* First test */
    tx.BaroAlt_VS.altitude = -15000;
    tx.BaroAlt_VS.vertical_speed = 1500;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 3U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);

    /* Check received frame(note: packed format may have precision loss) */
    assert_int_equal(rx.BaroAlt_VS.altitude, -10000);
    assert_true(abs(rx.BaroAlt_VS.vertical_speed - tx.BaroAlt_VS.vertical_speed) < abs(rx.BaroAlt_VS.vertical_speed / 100) + 1);

    /* Second test */
    tx.BaroAlt_VS.altitude = 10001;
    tx.BaroAlt_VS.vertical_speed = -1500;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 3U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);

    /* Check received frame(note: packed format may have precision loss) */
    assert_int_equal(rx.BaroAlt_VS.altitude, tx.BaroAlt_VS.altitude);
    assert_true(abs(rx.BaroAlt_VS.vertical_speed - tx.BaroAlt_VS.vertical_speed) < abs(rx.BaroAlt_VS.vertical_speed / 100) + 1);

    /* Third test */
    tx.BaroAlt_VS.altitude = 35003;
    tx.BaroAlt_VS.vertical_speed = 0;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 3U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);

    /* Check received frame(note: packed format may have precision loss) */
    assert_true(abs(rx.BaroAlt_VS.altitude - tx.BaroAlt_VS.altitude) < 10);
    assert_int_equal(rx.BaroAlt_VS.vertical_speed, tx.BaroAlt_VS.vertical_speed);

    /* Fourth test */
    tx.BaroAlt_VS.altitude = 500000;
    tx.BaroAlt_VS.vertical_speed = 0;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 3U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);

    /* Check received frame(note: packed format may have precision loss) */
    assert_int_equal(rx.BaroAlt_VS.altitude, 327660);
    assert_int_equal(rx.BaroAlt_VS.vertical_speed, tx.BaroAlt_VS.vertical_speed);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_BAROALT_VSPEED < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_BAROALT_VSPEED, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_BAROALT_VSPEED, 5));
        mock_timestamp -= 10;
    }
#endif
}

#if CRSF_USE_BAROALT_LUT
/**
 * Exercise all code paths in the LUT-based BaroAlt VSpeed pack/unpack
 * via the public build/process API.
 */
static void test_baroalt_lut_edge_cases(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    /* Test vectors: {input vs, expected sign of output, max absolute error} */
    struct {
        int16_t vs_in;
        int8_t expected_sign; /* -1, 0, +1 */
        int16_t max_error;
    } vectors[] = {
        {0, 0, 0},        /* Zero: early return path */
        {3, 1, 5},        /* Tiny positive: bottom of LUT */
        {-5, -1, 5},      /* Tiny negative: bottom of LUT + sign */
        {150, 1, 10},     /* Normal: mid-LUT binary search (golden vector) */
        {-150, -1, 10},   /* Normal negative */
        {500, 1, 20},     /* Medium */
        {1500, 1, 50},    /* Large */
        {-1500, -1, 50},  /* Large negative */
        {2700, 1, 150},   /* Beyond LUT max: triggers clamp to index 127 */
        {-2700, -1, 150}, /* Negative clamp */
    };

    for (uint8_t ii = 0; ii < sizeof(vectors) / sizeof(vectors[0]); ii++) {
        CRSF_init(&tx);
        CRSF_init(&rx);
        tx.BaroAlt_VS.altitude = 5000; /* Fixed, not the focus of this test */
        tx.BaroAlt_VS.vertical_speed = vectors[ii].vs_in;

        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROALT_VSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
        assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
        assert_true(frameType == CRSF_FRAMETYPE_BAROALT_VSPEED);

        /* Verify sign */
        if (vectors[ii].expected_sign > 0) {
            assert_true(rx.BaroAlt_VS.vertical_speed > 0);
        } else if (vectors[ii].expected_sign < 0) {
            assert_true(rx.BaroAlt_VS.vertical_speed < 0);
        } else {
            assert_int_equal(rx.BaroAlt_VS.vertical_speed, 0);
        }

        /* Verify magnitude within tolerance */
        assert_true(abs(rx.BaroAlt_VS.vertical_speed - vectors[ii].vs_in) <= vectors[ii].max_error);
    }
}
#endif
#endif

/* ---------------------------------------------------------------------------
 * 0x0A AIRSPEED
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_RX)
static void test_build_airspeed(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Airspeed.speed = 360; // 36.0 km / h
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_AIRSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_airspeed_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_TX)
static void test_process_airspeed(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_airspeed_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_AIRSPEED);
    assert_int_equal(crsf.Airspeed.speed, 360);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_AIRSPEED
static void test_roundtrip_airspeed(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case airspeed packet */
    tx.Airspeed.speed = (uint16_t)0xABCD; // Maximum airspeed

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_AIRSPEED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Airspeed_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_AIRSPEED);

    /* Check received frame */
    assert_int_equal(rx.Airspeed.speed, (uint16_t)0xABCD);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_AIRSPEED < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_AIRSPEED, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_AIRSPEED, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x0B HEARTBEAT
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_HEARTBEAT
static void test_build_heartbeat(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Heartbeat.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_heartbeat_packet[ii]);
    }
}

static void test_process_heartbeat(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_heartbeat_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_HEARTBEAT);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_HEARTBEAT
static void test_roundtrip_heartbeat(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Heartbeat packet */
    tx.Heartbeat.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_BROADCAST, CRSF_FRAMETYPE_HEARTBEAT, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Heartbeat_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_HEARTBEAT);

    /* Check received frame */
    assert_true(rx.Heartbeat.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_HEARTBEAT < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_HEARTBEAT, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_HEARTBEAT, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x0C RPM
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_RX)
static void test_build_rpm(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.RPM.rpm_source_id = 1;
    crsf.RPM.rpm_value[0] = 15000;
    crsf.RPM.rpm_value[1] = -122000;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RPM, 2, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_rpm_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_TX)
static void test_process_rpm(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_rpm_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RPM);
    assert_int_equal(crsf.RPM.rpm_source_id, 1);
    assert_int_equal(crsf.RPM.rpm_value[0], 15000);
    assert_int_equal(crsf.RPM.rpm_value[1], -122000);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_RPM
static void test_roundtrip_rpm(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case RPM packet with multiple motors */
    tx.RPM.rpm_source_id = 5;
    tx.RPM.rpm_value[0] = 12021;   // Positive RPM
    tx.RPM.rpm_value[1] = -8122;   // Negative RPM(reverse)
    tx.RPM.rpm_value[2] = 8367053; // Maximum positive RPM
    tx.RPM.rpm_value[3] = -344866; // Maximum negative RPM

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RPM, 4, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 4 * 3 + 3U + 1U); // source_id + 4 * int24 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RPM);

    /* Check received frame */
    assert_int_equal(rx.RPM.rpm_source_id, 5);
    assert_int_equal(rx.RPM.rpm_value[0], 12021);
    assert_int_equal(rx.RPM.rpm_value[1], -8122);
    assert_int_equal(rx.RPM.rpm_value[2], 8367053);
    assert_int_equal(rx.RPM.rpm_value[3], -344866);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_RPM < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RPM, 20));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_rpm_single_motor(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Minimum RPM packet - single motor */
    tx.RPM.rpm_source_id = 0;
    tx.RPM.rpm_value[0] = -1;

    /* Test Build with 1 value */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RPM, 1, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 1 * 3 + 3U + 1U); // source_id + 1 * int24 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RPM);

    /* Check received frame */
    assert_int_equal(rx.RPM.rpm_source_id, 0);
    assert_int_equal(rx.RPM.rpm_value[0], -1);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_RPM < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RPM, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RPM, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_rpm_zero_values(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* RPM packet with 0 values - should create minimum frame */
    tx.RPM.rpm_source_id = 3;

    /* Test Build with 0 values */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RPM, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 3 + 3U + 1U); // source_id + min 3 bytes + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RPM);

    /* Check received frame */
    assert_int_equal(rx.RPM.rpm_source_id, 3);
    assert_int_equal(rx.RPM.rpm_value[0], 0); // Should be 0 from minimum frame

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_RPM < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RPM, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RPM, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x0D TEMPERATURE
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_RX)
static void test_build_temp(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Temperature.temp_source_id = 11;
    crsf.Temperature.temperature[0] = 25.3 * 10;
    crsf.Temperature.temperature[1] = -12.1 * 10;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_TEMPERATURE, 2, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_temp_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_TX)
static void test_process_temp(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_temp_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_TEMPERATURE);
    assert_int_equal(crsf.Temperature.temp_source_id, 11);
    assert_int_equal(crsf.Temperature.temperature[0], 25.3 * 10);
    assert_int_equal(crsf.Temperature.temperature[1], -12.1 * 10);

    /* fixed source IDs */
    assert_int_equal(CRSF_TEMP_SOURCE_TX_DEVICE, CRSF_ADDRESS_CRSF_TRANSMITTER);
    assert_int_equal(CRSF_TEMP_SOURCE_RX_DEVICE, CRSF_ADDRESS_CRSF_RECEIVER);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_TEMPERATURE
static void test_roundtrip_temperature(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case temperature packet with multiple sensors */
    tx.Temperature.temp_source_id = 1;
    tx.Temperature.temperature[0] = 850;             // 85.0°C(hot ESC)
    tx.Temperature.temperature[1] = -50;             // -5.0°C(cold ambient)
    tx.Temperature.temperature[2] = 250;             // 25.0°C(normal)
    tx.Temperature.temperature[3] = 0x7BCD;          // Maximum temperature
    tx.Temperature.temperature[4] = (int16_t)0xABCD; // Minimum temperature

    /* Test Build with 5 values */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_TEMPERATURE, 5, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 5 * 2 + 3U + 1U); // source_id + 5 * int16 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_TEMPERATURE);

    /* Check received frame */
    assert_int_equal(rx.Temperature.temp_source_id, 1);
    assert_int_equal(rx.Temperature.temperature[0], 850);
    assert_int_equal(rx.Temperature.temperature[1], -50);
    assert_int_equal(rx.Temperature.temperature[2], 250);
    assert_int_equal(rx.Temperature.temperature[3], 0x7BCD);
    assert_int_equal(rx.Temperature.temperature[4], (int16_t)0xABCD);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_TEMPERATURE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_temperature_single_sensor(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Minimum temperature packet - single sensor */
    tx.Temperature.temp_source_id = 0;
    tx.Temperature.temperature[0] = 200; // 20.0°C

    /* Test Build with 1 value */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_TEMPERATURE, 1, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 1 * 2 + 3U + 1U); // source_id + 1 * int16 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_TEMPERATURE);

    /* Check received frame */
    assert_int_equal(rx.Temperature.temp_source_id, 0);
    assert_int_equal(rx.Temperature.temperature[0], 200);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_TEMPERATURE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_temperature_zero_values(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Temperature packet with 0 values - should create minimum frame */
    tx.Temperature.temp_source_id = 2;

    /* Test Build with 0 values */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_TEMPERATURE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 2 + 3U + 1U); // source_id + min 2 bytes + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_TEMPERATURE);

    /* Check received frame */
    assert_int_equal(rx.Temperature.temp_source_id, 2);
    assert_int_equal(rx.Temperature.temperature[0], 0); // Should be 0 from minimum frame

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_TEMPERATURE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_TEMPERATURE, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x0E VOLTAGES
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VOLTAGES
static void test_roundtrip_voltages(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case voltages packet with multiple cells */
    tx.Voltages.Voltage_source_id = 0;
    tx.Voltages.Voltage_values[0] = 4200;   // 4.2V (full LiPo cell)
    tx.Voltages.Voltage_values[1] = 3700;   // 3.7V (nominal)
    tx.Voltages.Voltage_values[2] = 3000;   // 3.0V (low)
    tx.Voltages.Voltage_values[3] = 0xABCD; // Maximum voltage
    tx.Voltages.Voltage_values[4] = 0;      // Minimum voltage

    /* Test Build with 5 values */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CURRENT_SENSOR, CRSF_FRAMETYPE_VOLTAGES, 5, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 5 * 2U + 3U + 1U); // source_id + 5 * uint16 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VOLTAGES);

    /* Check received frame */
    assert_int_equal(rx.Voltages.Voltage_source_id, 0);
    assert_int_equal(rx.Voltages.Voltage_values[0], 4200);
    assert_int_equal(rx.Voltages.Voltage_values[1], 3700);
    assert_int_equal(rx.Voltages.Voltage_values[2], 3000);
    assert_int_equal(rx.Voltages.Voltage_values[3], 0xABCD);
    assert_int_equal(rx.Voltages.Voltage_values[4], 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_VOLTAGES < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_voltages_single_cell(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Minimum voltages packet - single cell */
    tx.Voltages.Voltage_source_id = 1;
    tx.Voltages.Voltage_values[0] = 3850; // 3.85V

    /* Test Build with 1 value */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CURRENT_SENSOR, CRSF_FRAMETYPE_VOLTAGES, 1, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 1 * 2U + 3U + 1U); // source_id + 1 * uint16 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VOLTAGES);

    /* Check received frame */
    assert_int_equal(rx.Voltages.Voltage_source_id, 1);
    assert_int_equal(rx.Voltages.Voltage_values[0], 3850);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_VOLTAGES < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_voltages_zero_values(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Minimum voltages packet - single cell */
    tx.Voltages.Voltage_source_id = 1;

    /* Test Build with 1 value */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CURRENT_SENSOR, CRSF_FRAMETYPE_VOLTAGES, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 1 + 1 * 2U + 3U + 1U); // source_id + 1 * uint16 + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VOLTAGES);

    /* Check received frame */
    assert_int_equal(rx.Voltages.Voltage_source_id, 1);
    assert_int_equal(rx.Voltages.Voltage_values[0], 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_VOLTAGES < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VOLTAGES, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x10 VTX
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VTX
static void test_roundtrip_vtx(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case VTX packet */
    tx.VTX.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.VTX.power_dBm = 30;       // High power
    tx.VTX.frequency_MHz = 5800; // 5.8GHz band
    tx.VTX.pit_mode = 1;         // Pit mode on
    tx.VTX.pitmode_control = 2;  // Switch control
    tx.VTX.pitmode_switch = 8;   // Channel 9

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_VTX, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_VTX_t) + 3U + 1U);
    assert_int_equal(frame[CRSF_STD_HDR_SIZE + 4U], (1U | (2U << 1) | (8U << 3))); // pit mode bits on the wire

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_VTX);

    /* Check received frame */
    assert_true(rx.VTX.origin_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_int_equal(rx.VTX.power_dBm, 30);
    assert_int_equal(rx.VTX.frequency_MHz, 5800);
    assert_int_equal(rx.VTX.pit_mode, 1);
    assert_int_equal(rx.VTX.pitmode_control, 2);
    assert_int_equal(rx.VTX.pitmode_switch, 8);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_VTX < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VTX, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_VTX, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x11 BAROMETER
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_RX)
static void test_build_barometer(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Barometer.pressure_pa = 101325;
    crsf.Barometer.baro_temp = 2550;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_BAROMETER, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(test_barometer_packet));
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_barometer_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_TX)
static void test_process_barometer(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_barometer_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_BAROMETER);
    assert_int_equal(crsf.Barometer.pressure_pa, 101325);
    assert_int_equal(crsf.Barometer.baro_temp, 2550);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x12 MAGNETOMETER
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_RX)
static void test_build_magnetometer(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Magnetometer.field_x = 1500;
    crsf.Magnetometer.field_y = -2000;
    crsf.Magnetometer.field_z = 32000;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAGNETOMETER, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(test_magnetometer_packet));
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_magnetometer_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_TX)
static void test_process_magnetometer(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_magnetometer_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAGNETOMETER);
    assert_int_equal(crsf.Magnetometer.field_x, 1500);
    assert_int_equal(crsf.Magnetometer.field_y, -2000);
    assert_int_equal(crsf.Magnetometer.field_z, 32000);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x13 ACCEL_GYRO
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_RX)
static void test_build_accel_gyro(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.AccelGyro.sample_time = 123456;
    crsf.AccelGyro.gyro_x = 100;
    crsf.AccelGyro.gyro_y = -200;
    crsf.AccelGyro.gyro_z = 300;
    crsf.AccelGyro.acc_x = 1000;
    crsf.AccelGyro.acc_y = -2000;
    crsf.AccelGyro.acc_z = 16000;
    crsf.AccelGyro.gyro_temp = 2530;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_ACCEL_GYRO, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(test_accel_gyro_packet));
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_accel_gyro_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_TX)
static void test_process_accel_gyro(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_accel_gyro_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_ACCEL_GYRO);
    assert_int_equal(crsf.AccelGyro.sample_time, 123456);
    assert_int_equal(crsf.AccelGyro.gyro_x, 100);
    assert_int_equal(crsf.AccelGyro.gyro_y, -200);
    assert_int_equal(crsf.AccelGyro.gyro_z, 300);
    assert_int_equal(crsf.AccelGyro.acc_x, 1000);
    assert_int_equal(crsf.AccelGyro.acc_y, -2000);
    assert_int_equal(crsf.AccelGyro.acc_z, 16000);
    assert_int_equal(crsf.AccelGyro.gyro_temp, 2530);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x14 LINK_STATISTICS
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_LINK_STATISTICS
static void test_build_linkstats(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.LinkStatistics.up_rssi_ant1 = 0x41;
    crsf.LinkStatistics.up_rssi_ant2 = 0x42;
    crsf.LinkStatistics.up_link_quality = 0x62;
    crsf.LinkStatistics.up_snr = -7;
    crsf.LinkStatistics.active_antenna = 1;
    crsf.LinkStatistics.rf_profile = 3;
    crsf.LinkStatistics.up_rf_power = 5;
    crsf.LinkStatistics.down_rssi = 0x46;
    crsf.LinkStatistics.down_link_quality = 0x63;
    crsf.LinkStatistics.down_snr = -9;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_LINK_STATISTICS, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_linkstats_packet[ii]);
    }
}

static void test_process_linkstats(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_linkstats_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS);
    assert_int_equal(crsf.LinkStatistics.up_rssi_ant1, 0x41);
    assert_int_equal(crsf.LinkStatistics.up_rssi_ant2, 0x42);
    assert_int_equal(crsf.LinkStatistics.up_link_quality, 0x62);
    assert_int_equal(crsf.LinkStatistics.up_snr, (int8_t)0xF9);
    assert_int_equal(crsf.LinkStatistics.active_antenna, 1);
    assert_int_equal(crsf.LinkStatistics.rf_profile, 3);
    assert_int_equal(crsf.LinkStatistics.up_rf_power, 5);
    assert_int_equal(crsf.LinkStatistics.down_rssi, 0x46);
    assert_int_equal(crsf.LinkStatistics.down_link_quality, 0x63);
    assert_int_equal(crsf.LinkStatistics.down_snr, (int8_t)0xF7);
}

static void test_process_linkstats_short(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_FrameType_t frameType = 0;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t payloadLen = CRSF_WIRE_SIZE_LINK_STATISTICS - 1U;
    frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[1] = payloadLen + 2U;
    frame[2] = CRSF_FRAMETYPE_LINK_STATISTICS;
    memset(&frame[3], 0x00, payloadLen);
    frame[payloadLen + 3U] = test_calc_checksum(&frame[2], payloadLen + 1U, 0xD5U);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS
static void test_roundtrip_link_statistics(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case link statistics packet */
    tx.LinkStatistics.up_rssi_ant1 = 120;   // -120 dBm
    tx.LinkStatistics.up_rssi_ant2 = 110;   // -110 dBm
    tx.LinkStatistics.up_link_quality = 95; // 95%
    tx.LinkStatistics.up_snr = -10;         // -10 dB
    tx.LinkStatistics.active_antenna = 1;
    tx.LinkStatistics.rf_profile = 2;         // 150fps
    tx.LinkStatistics.up_rf_power = 8;        // 50mW
    tx.LinkStatistics.down_rssi = 100;        // -100 dBm
    tx.LinkStatistics.down_link_quality = 85; // 85%
    tx.LinkStatistics.down_snr = 5;           // 5 dB

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CRSF_RECEIVER, CRSF_FRAMETYPE_LINK_STATISTICS, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_LinkStatistics_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS);

    /* Check received frame */
    assert_int_equal(rx.LinkStatistics.up_rssi_ant1, 120);
    assert_int_equal(rx.LinkStatistics.up_rssi_ant2, 110);
    assert_int_equal(rx.LinkStatistics.up_link_quality, 95);
    assert_int_equal(rx.LinkStatistics.up_snr, -10);
    assert_int_equal(rx.LinkStatistics.active_antenna, 1);
    assert_int_equal(rx.LinkStatistics.rf_profile, 2);
    assert_int_equal(rx.LinkStatistics.up_rf_power, 8);
    assert_int_equal(rx.LinkStatistics.down_rssi, 100);
    assert_int_equal(rx.LinkStatistics.down_link_quality, 85);
    assert_int_equal(rx.LinkStatistics.down_snr, 5);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_LINK_STATISTICS < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x15 LINK_STATISTICS_REPEATER
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_REPEATER
static void test_build_linkstats_repeater(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.LinkStatisticsRepeater.up_rssi_ant1 = 0x41;
    crsf.LinkStatisticsRepeater.up_rssi_ant2 = 0x42;
    crsf.LinkStatisticsRepeater.up_link_quality = 0x62;
    crsf.LinkStatisticsRepeater.up_snr = (int8_t)0xF9;
    crsf.LinkStatisticsRepeater.active_antenna = 1;
    crsf.LinkStatisticsRepeater.rf_profile = 3;
    crsf.LinkStatisticsRepeater.up_rf_power = 5;
    crsf.LinkStatisticsRepeater.down_rssi = 0x46;
    crsf.LinkStatisticsRepeater.down_link_quality = 0x63;
    crsf.LinkStatisticsRepeater.down_snr = (int8_t)0xF7;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_LINK_STATISTICS_REPEATER, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(test_linkstats_repeater_packet));
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_linkstats_repeater_packet[ii]);
    }
}

static void test_process_linkstats_repeater(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_linkstats_repeater_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS_REPEATER);
    assert_int_equal(crsf.LinkStatisticsRepeater.up_rssi_ant1, 0x41);
    assert_int_equal(crsf.LinkStatisticsRepeater.up_rssi_ant2, 0x42);
    assert_int_equal(crsf.LinkStatisticsRepeater.up_link_quality, 0x62);
    assert_int_equal(crsf.LinkStatisticsRepeater.up_snr, (int8_t)0xF9);
    assert_int_equal(crsf.LinkStatisticsRepeater.active_antenna, 1);
    assert_int_equal(crsf.LinkStatisticsRepeater.rf_profile, 3);
    assert_int_equal(crsf.LinkStatisticsRepeater.up_rf_power, 5);
    assert_int_equal(crsf.LinkStatisticsRepeater.down_rssi, 0x46);
    assert_int_equal(crsf.LinkStatisticsRepeater.down_link_quality, 0x63);
    assert_int_equal(crsf.LinkStatisticsRepeater.down_snr, (int8_t)0xF7);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x16 RC_CHANNELS_PACKED
 * ------------------------------------------------------------------------- */
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
static void test_build_rc_channels(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    for (uint8_t ch = 0; ch < 16; ch++) {
        crsf.RC.channels[ch] = 1500;
    }
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_rc_channels_packet[ii]);
    }
}
#endif
#if CRSF_USE_PACKED_RC_BITFIELDS && CRSF_ENABLE_RC_CHANNELS
static void test_rc_packed_bitfield_layout(void** state) {
    (void)state;

    /* Test 1: single channel — verify bit position of ch0 */
    CRSF_RC_Packed_t p;
    uint8_t buf[22];
    memset(&p, 0, sizeof(p));
    p.ch0 = 0x7FFU;
    memcpy(buf, &p, sizeof(p));
    /* ch0 occupies bits 0..10: byte 0 = all 8 lower bits = 0xFF, byte 1 low 3 bits = 0x07 */
    assert_int_equal(buf[0], 0xFF);
    assert_int_equal(buf[1], 0x07);

    /* Test 2: second channel — verify bit position of ch1 */
    memset(&p, 0, sizeof(p));
    p.ch1 = 0x7FFU;
    memcpy(buf, &p, sizeof(p));
    /* ch1 occupies bits 11..21: byte 1 high 5 bits = 0xF8, byte 2 all = 0x3F */
    assert_int_equal(buf[0], 0x00);
    assert_int_equal(buf[1], 0xF8);
    assert_int_equal(buf[2], 0x3F);

    /* Test 3: full roundtrip — all channels at center (992 ticks) must match
     * the known-good test_rc_channels_packet payload bytes (offset 3..24).
     * This is the same golden vector used by test_build_rc_channels. */
    memset(&p, 0, sizeof(p));
    p.ch0 = 992;
    p.ch1 = 992;
    p.ch2 = 992;
    p.ch3 = 992;
    p.ch4 = 992;
    p.ch5 = 992;
    p.ch6 = 992;
    p.ch7 = 992;
    p.ch8 = 992;
    p.ch9 = 992;
    p.ch10 = 992;
    p.ch11 = 992;
    p.ch12 = 992;
    p.ch13 = 992;
    p.ch14 = 992;
    p.ch15 = 992;
    memcpy(buf, &p, sizeof(p));
    for (uint8_t ii = 0; ii < 22; ii++) {
        assert_int_equal(buf[ii], test_rc_channels_packet[3 + ii]);
    }
}
#endif
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
static void test_process_rc_channels(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_rc_channels_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RC_CHANNELS_PACKED);
    for (uint8_t ch = 0; ch < CRSF_RC_CHANNELS; ch++) {
        assert_int_equal(crsf.RC.channels[ch], 1500);
    }
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_ENABLE_RC_CHANNELS
static void test_roundtrip_rc_channels_packed(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case RC channels packet */
    tx.RC.channels[0] = 1000; // Minimum
    tx.RC.channels[1] = 1500; // Center
    tx.RC.channels[2] = 2000; // Maximum
    tx.RC.channels[3] = 1250; // Quarter
    tx.RC.channels[4] = 1750; // Three quarters
    for (uint8_t ii = 5; ii < CRSF_RC_CHANNELS; ii++) {
        tx.RC.channels[ii] = 1000 + (ii * 62); // Spread across range
    }

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 22 + 3U + 1U); // 22 bytes for packed channels + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_RC_CHANNELS_PACKED);

    /* Check received frame(allow small tolerance due to packing / unpacking) */
    for (uint8_t ii = 0; ii < CRSF_RC_CHANNELS; ii++) {
        assert_true(abs((int)rx.RC.channels[ii] - (int)tx.RC.channels[ii]) <= 2);
    }

    /* values outside the 11-bit range (880..2159 us) are clamped, not wrapped */
    tx.RC.channels[0] = 800;
    tx.RC.channels[1] = 2200;
    tx.RC.channels[2] = 0;
    tx.RC.channels[3] = 65535;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.RC.channels[0], 880);
    assert_int_equal(rx.RC.channels[1], 2159);
    assert_int_equal(rx.RC.channels[2], 880);
    assert_int_equal(rx.RC.channels[3], 2159);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_RC_CHANNELS_PACKED, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x1C LINK_STATISTICS_RX
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_RX
static void test_build_link_rx_id(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.LinkStatisticsRX.rssi_db = 86;
    crsf.LinkStatisticsRX.rssi_percent = 92;
    crsf.LinkStatisticsRX.link_quality = 80;
    crsf.LinkStatisticsRX.snr = -10;
    crsf.LinkStatisticsRX.rf_power_db = 14;
    crsf.LinkStatisticsRX.rssi_ant2_db = 90;
    crsf.LinkStatisticsRX.active_antenna = 1;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_LINK_STATISTICS_RX, 0, frame, &frameLength) == CRSF_SUCCESS);
    /* extended form: legacy payload + rssi_ant2_db + active_antenna */
    uint8_t pl[CRSF_WIRE_SIZE_LINK_STATISTICS_RX], golden[CRSF_MAX_FRAME_LEN];
    memcpy(pl, &test_link_rx_id_packet[CRSF_STD_HDR_SIZE], CRSF_WIRE_SIZE_LINK_STATISTICS_RX_MIN);
    pl[5] = 90;
    pl[6] = 1;
    const uint8_t goldenLength = test_make_frame(golden, CRSF_FRAMETYPE_LINK_STATISTICS_RX, pl, sizeof(pl));
    assert_int_equal(frameLength, goldenLength);
    assert_memory_equal(frame, golden, goldenLength);
}

static void test_process_link_rx_id(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_link_rx_id_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS_RX);
    assert_int_equal(crsf.LinkStatisticsRX.rssi_db, 86);
    assert_int_equal(crsf.LinkStatisticsRX.rssi_percent, 92);
    assert_int_equal(crsf.LinkStatisticsRX.link_quality, 80);
    assert_int_equal(crsf.LinkStatisticsRX.snr, -10);
    assert_int_equal(crsf.LinkStatisticsRX.rf_power_db, 14);
    assert_int_equal(crsf.LinkStatisticsRX.rssi_ant2_db, 0); /* legacy frame */
    assert_int_equal(crsf.LinkStatisticsRX.active_antenna, 0);

    /* extended form with rssi_ant2_db and active_antenna */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    const uint8_t ext[] = {50, 80, 100, (uint8_t)-7, 20, 55, 1};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_LINK_STATISTICS_RX, ext, sizeof(ext));
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.LinkStatisticsRX.rf_power_db, 20);
    assert_int_equal(crsf.LinkStatisticsRX.rssi_ant2_db, 55);
    assert_int_equal(crsf.LinkStatisticsRX.active_antenna, 1);

    /* a following legacy frame clears them */
    assert_true(CRSF_processFrame(&crsf, test_link_rx_id_packet, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.LinkStatisticsRX.rssi_ant2_db, 0);
    assert_int_equal(crsf.LinkStatisticsRX.active_antenna, 0);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS_RX
static void test_roundtrip_link_statistics_rx(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case link statistics RX packet */
    tx.LinkStatisticsRX.rssi_db = 80;      // -80 dBm
    tx.LinkStatisticsRX.rssi_percent = 75; // 75%
    tx.LinkStatisticsRX.link_quality = 90; // 90%
    tx.LinkStatisticsRX.snr = INT8_MIN;    // Minimum SNR
    tx.LinkStatisticsRX.rf_power_db = 20;  // 20 dBm

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CRSF_RECEIVER, CRSF_FRAMETYPE_LINK_STATISTICS_RX, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_LinkStatisticsRX_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS_RX);

    /* Check received frame */
    assert_int_equal(rx.LinkStatisticsRX.rssi_db, 80);
    assert_int_equal(rx.LinkStatisticsRX.rssi_percent, 75);
    assert_int_equal(rx.LinkStatisticsRX.link_quality, 90);
    assert_int_equal(rx.LinkStatisticsRX.snr, INT8_MIN);
    assert_int_equal(rx.LinkStatisticsRX.rf_power_db, 20);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_LINK_STATISTICS_RX < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS_RX, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS_RX, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x1D LINK_STATISTICS_TX
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_TX
static void test_build_link_tx_id(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.LinkStatisticsTX.rssi_db = 40;
    crsf.LinkStatisticsTX.rssi_percent = 22;
    crsf.LinkStatisticsTX.link_quality = 50;
    crsf.LinkStatisticsTX.snr = -7;
    crsf.LinkStatisticsTX.rf_power_db = 12;
    crsf.LinkStatisticsTX.fps = 30;
    crsf.LinkStatisticsTX.rssi_ant2_db = 44;
    crsf.LinkStatisticsTX.active_antenna = 0;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_LINK_STATISTICS_TX, 0, frame, &frameLength) == CRSF_SUCCESS);
    /* extended form: legacy payload + rssi_ant2_db + active_antenna */
    uint8_t pl[CRSF_WIRE_SIZE_LINK_STATISTICS_TX], golden[CRSF_MAX_FRAME_LEN];
    memcpy(pl, &test_link_tx_id_packet[CRSF_STD_HDR_SIZE], CRSF_WIRE_SIZE_LINK_STATISTICS_TX_MIN);
    pl[6] = 44;
    pl[7] = 0;
    const uint8_t goldenLength = test_make_frame(golden, CRSF_FRAMETYPE_LINK_STATISTICS_TX, pl, sizeof(pl));
    assert_int_equal(frameLength, goldenLength);
    assert_memory_equal(frame, golden, goldenLength);
}

static void test_process_link_tx_id(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_link_tx_id_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS_TX);
    assert_int_equal(crsf.LinkStatisticsTX.rssi_db, 40);
    assert_int_equal(crsf.LinkStatisticsTX.rssi_percent, 22);
    assert_int_equal(crsf.LinkStatisticsTX.link_quality, 50);
    assert_int_equal(crsf.LinkStatisticsTX.snr, -7);
    assert_int_equal(crsf.LinkStatisticsTX.rf_power_db, 12);
    assert_int_equal(crsf.LinkStatisticsTX.fps, 30);
    assert_int_equal(crsf.LinkStatisticsTX.rssi_ant2_db, 0); /* legacy frame */
    assert_int_equal(crsf.LinkStatisticsTX.active_antenna, 0);

    /* extended form with rssi_ant2_db and active_antenna */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    const uint8_t ext[] = {40, 22, 50, (uint8_t)-7, 12, 30, 66, 1};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_LINK_STATISTICS_TX, ext, sizeof(ext));
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.LinkStatisticsTX.fps, 30);
    assert_int_equal(crsf.LinkStatisticsTX.rssi_ant2_db, 66);
    assert_int_equal(crsf.LinkStatisticsTX.active_antenna, 1);

    /* a following legacy frame clears them */
    assert_true(CRSF_processFrame(&crsf, test_link_tx_id_packet, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.LinkStatisticsTX.rssi_ant2_db, 0);
    assert_int_equal(crsf.LinkStatisticsTX.active_antenna, 0);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS_TX
static void test_roundtrip_link_statistics_tx(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case link statistics TX packet */
    tx.LinkStatisticsTX.rssi_db = 60;       // -60 dBm
    tx.LinkStatisticsTX.rssi_percent = 100; // 100%
    tx.LinkStatisticsTX.link_quality = 0;   // 0% (worst case)
    tx.LinkStatisticsTX.snr = INT8_MAX;     // Maximum SNR
    tx.LinkStatisticsTX.rf_power_db = 30;   // 30 dBm
    tx.LinkStatisticsTX.fps = 150;          // 15.0 fps

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_CRSF_TRANSMITTER, CRSF_FRAMETYPE_LINK_STATISTICS_TX, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_LinkStatisticsTX_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_LINK_STATISTICS_TX);

    /* Check received frame */
    assert_int_equal(rx.LinkStatisticsTX.rssi_db, 60);
    assert_int_equal(rx.LinkStatisticsTX.rssi_percent, 100);
    assert_int_equal(rx.LinkStatisticsTX.link_quality, 0);
    assert_int_equal(rx.LinkStatisticsTX.snr, INT8_MAX);
    assert_int_equal(rx.LinkStatisticsTX.rf_power_db, 30);
    assert_int_equal(rx.LinkStatisticsTX.fps, 150);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_LINK_STATISTICS_TX < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS_TX, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_LINK_STATISTICS_TX, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x1E ATTITUDE
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_RX)
static void test_build_attitude(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Attitude.roll = 1200; // rad * 10000
    crsf.Attitude.pitch = -7800;
    crsf.Attitude.yaw = 15700;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_ATTITUDE, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_attitude_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_TX)
static void test_process_attitude(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_attitude_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_ATTITUDE);
    assert_int_equal(crsf.Attitude.roll, 1200);
    assert_int_equal(crsf.Attitude.pitch, -7800);
    assert_int_equal(crsf.Attitude.yaw, 15700);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_ATTITUDE
static void test_roundtrip_attitude(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case attitude packet */
    tx.Attitude.pitch = 0x7BCD;         // Maximum pitch
    tx.Attitude.roll = (int16_t)0xABCD; // Minimum roll
    tx.Attitude.yaw = 0;                // Zero yaw

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_ATTITUDE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Attitude_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_ATTITUDE);

    /* Check received frame */
    assert_int_equal(rx.Attitude.pitch, 0x7BCD);
    assert_int_equal(rx.Attitude.roll, (int16_t)0xABCD);
    assert_int_equal(rx.Attitude.yaw, 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_ATTITUDE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_ATTITUDE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_ATTITUDE, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x1F MAVLINK_FC
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_FC
static void test_roundtrip_mavlink_fc(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case MAVLink FC packet */
    tx.MAVLinkFC.airspeed = 0x7BCD;
    tx.MAVLinkFC.base_mode = 0xAB;
    tx.MAVLinkFC.custom_mode = 0xABCDEF12;
    tx.MAVLinkFC.autopilot_type = 3;
    tx.MAVLinkFC.firmware_type = 1;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_FC, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_MAVLinkFC_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_FC);

    /* Check received frame */
    assert_int_equal(rx.MAVLinkFC.airspeed, 0x7BCD);
    assert_int_equal(rx.MAVLinkFC.base_mode, 0xAB);
    assert_int_equal(rx.MAVLinkFC.custom_mode, 0xABCDEF12);
    assert_int_equal(rx.MAVLinkFC.autopilot_type, 3);
    assert_int_equal(rx.MAVLinkFC.firmware_type, 1);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_MAVLINK_FC < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_FC, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_FC, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x21 FLIGHT_MODE
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_FLIGHT_MODE
static void test_build_flightmode(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    strncpy((char*)crsf.FlightMode.flight_mode, "ANGLE", sizeof(crsf.FlightMode.flight_mode));
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_FLIGHT_MODE, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_flightmode_packet[ii]);
    }
}

static void test_process_flightmode(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_flightmode_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_FLIGHT_MODE);
    assert_string_equal(crsf.FlightMode.flight_mode, "ANGLE");

    /* a shorter string replaces a longer one completely */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    (void)test_make_frame(frame, CRSF_FRAMETYPE_FLIGHT_MODE, (const uint8_t*)"ANGLE_MODE", 11U);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    (void)test_make_frame(frame, CRSF_FRAMETYPE_FLIGHT_MODE, (const uint8_t*)"ACRO", 5U);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(crsf.FlightMode.flight_mode, "ACRO");
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_FLIGHT_MODE
static void test_roundtrip_flight_mode(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case flight mode packet - test maximum length */
    strncpy(tx.FlightMode.flight_mode, "ACRO_MODE_TEST_", sizeof(tx.FlightMode.flight_mode)); // 15 chars + null

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_FLIGHT_MODE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, strlen(tx.FlightMode.flight_mode) + 1 + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_FLIGHT_MODE);

    /* Check received frame */
    assert_string_equal(rx.FlightMode.flight_mode, "ACRO_MODE_TEST_");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_FLIGHT_MODE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_FLIGHT_MODE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_FLIGHT_MODE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_flight_mode_short(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Minimum flight mode packet - short name */
    strncpy(tx.FlightMode.flight_mode, "A", sizeof(tx.FlightMode.flight_mode)); // Single character + null

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_FLIGHT_MODE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 2 + 3U + 1U); // "A" + null + header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_FLIGHT_MODE);

    /* Check received frame */
    assert_string_equal(rx.FlightMode.flight_mode, "A");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_FLIGHT_MODE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_FLIGHT_MODE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_FLIGHT_MODE, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x22 ESP_NOW_MESSAGES
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_ESP_NOW_MESSAGES
static void test_roundtrip_esp_now_messages(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case ESP - NOW messages packet */
    tx.ESPNowMessages.VAL1 = 0xAB; // Maximum seat position
    tx.ESPNowMessages.VAL2 = 0;    // First lap
    strncpy(tx.ESPNowMessages.VAL3, "12:34.567", sizeof(tx.ESPNowMessages.VAL3));
    strncpy(tx.ESPNowMessages.VAL4, "01:23.456", sizeof(tx.ESPNowMessages.VAL4));
    strncpy(tx.ESPNowMessages.FREE_TEXT, "RACE MODE ACTIVE!!!", sizeof(tx.ESPNowMessages.FREE_TEXT));

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RACE_TAG, CRSF_FRAMETYPE_ESP_NOW_MESSAGES, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_ESPNowMessages_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_ESP_NOW_MESSAGES);

    /* Check received frame */
    assert_int_equal(rx.ESPNowMessages.VAL1, 0xAB);
    assert_int_equal(rx.ESPNowMessages.VAL2, 0);
    assert_string_equal(rx.ESPNowMessages.VAL3, "12:34.567");
    assert_string_equal(rx.ESPNowMessages.VAL4, "01:23.456");
    assert_string_equal(rx.ESPNowMessages.FREE_TEXT, "RACE MODE ACTIVE!!!");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_ESP_NOW_MESSAGES < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_ESP_NOW_MESSAGES, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_ESP_NOW_MESSAGES, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x23 GPS_HOME
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_RX)
static void test_build_gps_home(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.GPS_Home.latitude = 454636810; // 45.463681° * 1e7
    crsf.GPS_Home.longitude = 91881710; //  9.188171° * 1e7
    crsf.GPS_Home.altitude = 1250;      // meters + 1000
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_GPS_HOME, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(test_gps_home_packet));
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_gps_home_packet[ii]);
    }
}
#endif
#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_TX)
static void test_process_gps_home(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_gps_home_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_GPS_HOME);
    assert_int_equal(crsf.GPS_Home.latitude, 454636810);
    assert_int_equal(crsf.GPS_Home.longitude, 91881710);
    assert_int_equal(crsf.GPS_Home.altitude, 1250);

    /* too short */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    (void)test_make_frame(frame, CRSF_FRAMETYPE_GPS_HOME, &test_gps_home_packet[CRSF_STD_HDR_SIZE], CRSF_WIRE_SIZE_GPS_HOME - 1U);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x28 DEVICE_PING
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_build_device_ping(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Ping.dest_address = CRSF_ADDRESS_BROADCAST;
    crsf.Ping.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_DEVICE_PING, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_device_ping_packet[ii]);
    }
}

static void test_process_device_ping(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_device_ping_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_DEVICE_PING);
    assert_true(crsf.Ping.dest_address == CRSF_ADDRESS_BROADCAST);
    assert_true(crsf.Ping.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_roundtrip_device_ping(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Device ping packet */
    tx.Ping.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Ping.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_BROADCAST, CRSF_FRAMETYPE_DEVICE_PING, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_Ping_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_DEVICE_PING);

    /* Check received frame */
    assert_true(rx.Ping.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(rx.Ping.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_DEVICE_PING < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_DEVICE_PING, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_DEVICE_PING, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x29 DEVICE_INFO
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_build_device_info(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.DeviceInfo.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.DeviceInfo.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.DeviceInfo.Serial_number = 0x12345678;
    crsf.DeviceInfo.Hardware_ID = 0x00010002;
    crsf.DeviceInfo.Firmware_ID = 0x00030004;
    crsf.DeviceInfo.Parameters_total = 5;
    crsf.DeviceInfo.Parameter_version_number = 2;
    strncpy((char*)crsf.DeviceInfo.Device_name, "CRSF-DEV", sizeof(crsf.DeviceInfo.Device_name));
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_DEVICE_INFO, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_device_info_packet[ii]);
    }
}

static void test_process_device_info(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_device_info_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_DEVICE_INFO);
    assert_true(crsf.DeviceInfo.dest_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_true(crsf.DeviceInfo.origin_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_int_equal(crsf.DeviceInfo.Serial_number, 0x12345678);
    assert_int_equal(crsf.DeviceInfo.Hardware_ID, 0x00010002);
    assert_int_equal(crsf.DeviceInfo.Firmware_ID, 0x00030004);
    assert_int_equal(crsf.DeviceInfo.Parameters_total, 5);
    assert_int_equal(crsf.DeviceInfo.Parameter_version_number, 2);
    assert_string_equal((char*)crsf.DeviceInfo.Device_name, "CRSF-DEV");

    /* unterminated device name: the following fields stay aligned */
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t pl[22];
    memset(pl, 'N', sizeof(pl));
    pl[0] = CRSF_ADDRESS_RADIO_TRANSMITTER;
    pl[1] = CRSF_ADDRESS_CRSF_TRANSMITTER;
    memset(&pl[sizeof(pl) - 14U], 0x11, 14U); /* serial, hw, fw, params_total, param_version */
    (void)test_make_frame(frame, CRSF_FRAMETYPE_DEVICE_INFO, pl, sizeof(pl));
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(crsf.DeviceInfo.Device_name, "NNNNNN");
    assert_int_equal(crsf.DeviceInfo.Serial_number, 0x11111111U);
    assert_int_equal(crsf.DeviceInfo.Parameters_total, 0x11);
    assert_int_equal(crsf.DeviceInfo.Parameter_version_number, 0x11);
}

static void test_process_device_info_min_length(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_init(&crsf);
    CRSF_FrameType_t frameType = 0;
    uint8_t frame[CRSF_MAX_FRAME_LEN];

    for (uint8_t payloadLen = 15; payloadLen <= 16; payloadLen++) {
        frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        frame[1] = payloadLen + 2U;
        frame[2] = CRSF_FRAMETYPE_DEVICE_INFO;
        memset(&frame[3], 0x00, payloadLen);
        frame[payloadLen + 3U] = test_calc_checksum(&frame[2], payloadLen + 1U, 0xD5U);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }

    /* 17-byte payload (empty name) must pass length validation */
    uint8_t payloadLen = CRSF_WIRE_SIZE_DEVICE_INFO_MIN;
    frame[0] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[1] = payloadLen + 2U;
    frame[2] = CRSF_FRAMETYPE_DEVICE_INFO;
    memset(&frame[3], 0x00, payloadLen);
    frame[payloadLen + 3U] = test_calc_checksum(&frame[2], payloadLen + 1U, 0xD5U);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) != CRSF_ERROR_TYPE_LENGTH);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_roundtrip_device_info(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case device info packet */
    tx.DeviceInfo.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.DeviceInfo.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    strncpy(tx.DeviceInfo.Device_name, "TestFC", sizeof(tx.DeviceInfo.Device_name));
    tx.DeviceInfo.Serial_number = 0xABCDEF12;
    tx.DeviceInfo.Hardware_ID = 0x12345678;
    tx.DeviceInfo.Firmware_ID = 0x87654321;
    tx.DeviceInfo.Parameters_total = 0xAB;
    tx.DeviceInfo.Parameter_version_number = 42;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_DEVICE_INFO, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 23U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_DEVICE_INFO);

    /* Check received frame */
    assert_true(rx.DeviceInfo.dest_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_true(rx.DeviceInfo.origin_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_string_equal(rx.DeviceInfo.Device_name, "TestFC");
    assert_int_equal(rx.DeviceInfo.Serial_number, 0xABCDEF12);
    assert_int_equal(rx.DeviceInfo.Hardware_ID, 0x12345678);
    assert_int_equal(rx.DeviceInfo.Firmware_ID, 0x87654321);
    assert_int_equal(rx.DeviceInfo.Parameters_total, 0xAB);
    assert_int_equal(rx.DeviceInfo.Parameter_version_number, 42);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_DEVICE_INFO < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_DEVICE_INFO, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_DEVICE_INFO, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif
#if CRSF_TEL_ENABLE_PARAMETER_GROUP && defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_device_name_long(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;
    CRSF_init(&tx);
    CRSF_init(&rx);

    const char* name = "ABCDEFGHIJKLMNOPQRSTUVW"; /* 23 chars, > old 16-byte limit */
    strncpy((char*)tx.DeviceInfo.Device_name, name, CRSF_MAX_DEVICE_NAME_LEN - 1U);
    tx.DeviceInfo.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.DeviceInfo.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.DeviceInfo.Serial_number = 0x11223344;
    tx.DeviceInfo.Hardware_ID = 0x55667788;
    tx.DeviceInfo.Firmware_ID = 0x99AABBCC;
    tx.DeviceInfo.Parameters_total = 7;
    tx.DeviceInfo.Parameter_version_number = 1;

    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_DEVICE_INFO, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_DEVICE_INFO);
    assert_string_equal((char*)rx.DeviceInfo.Device_name, name);
    assert_int_equal(rx.DeviceInfo.Serial_number, 0x11223344);
    assert_int_equal(rx.DeviceInfo.Parameter_version_number, 1);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x2B PARAMETER_SETTINGS_ENTRY
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_roundtrip_parameter_settings_entry(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case parameter settings entry packet */
    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamSettingsEntry.Parameter_number = 0xAB;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 5;
    tx.ParamSettingsEntry.parent = 0xFA;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FLOAT;
    tx.ParamSettingsEntry.type.hidden = 0;
    memcpy(tx.ParamSettingsEntry.name, "TestName", 9);
    // Fill payload with test data
    tx.ParamSettingsEntry.payload.f.value = 1255;
    tx.ParamSettingsEntry.payload.f.min = -1000;
    tx.ParamSettingsEntry.payload.f.max = 2000;
    tx.ParamSettingsEntry.payload.f.def = 1000;
    tx.ParamSettingsEntry.payload.f.precision = 1;
    tx.ParamSettingsEntry.payload.f.step = 12;
    memcpy(tx.ParamSettingsEntry.payload.f.units, "mVA", 4U);

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 40U + 3U + 1U);

    /* Test Process */
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY);

    /* Check received frame */
    assert_true(rx.ParamSettingsEntry.dest_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_true(rx.ParamSettingsEntry.origin_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_int_equal(rx.ParamSettingsEntry.Parameter_number, 0xAB);
    assert_int_equal(rx.ParamSettingsEntry.Parameter_chunks_remaining, 0); // set by the encoder
    assert_int_equal(rx.ParamSettingsEntry.parent, 0xFA);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_FLOAT);
    assert_int_equal(rx.ParamSettingsEntry.type.hidden, 0);
    assert_string_equal(rx.ParamSettingsEntry.name, "TestName");
    // Process payload with test data
    assert_int_equal(rx.ParamSettingsEntry.payload.f.value, 1255);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.min, -1000);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.max, 2000);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.def, 1000);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.precision, 1);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.step, 12);
    assert_string_equal(rx.ParamSettingsEntry.payload.f.units, "mVA");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 5));
        mock_timestamp -= 10;
    }
#endif

    /* entry longer than one frame: sent in chunks, collected by the application and parsed */
    CRSF_init(&tx);
    CRSF_init(&rx);
    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamSettingsEntry.Parameter_number = 9;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FOLDER;
    strcpy(tx.ParamSettingsEntry.name, "Folder with long nm");
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 40U;
    for (uint8_t ii = 0; ii < 40U; ii++) {
        tx.ParamSettingsEntry.payload.folder.children[ii] = (uint8_t)(ii + 10U);
    }
    uint8_t entry[128], entryLen = 0;
    for (uint8_t chunk = 0; chunk < 2U; chunk++) {
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, chunk, frame, &frameLength) == CRSF_SUCCESS);
        assert_int_equal(frameLength, (chunk == 0U) ? CRSF_MAX_FRAME_LEN : (CRSF_STD_HDR_SIZE + 4U + 7U + CRSF_CRC_SIZE));
        assert_int_equal(tx.ParamSettingsEntry.Parameter_chunks_remaining, 1U - chunk);
        assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(rx.ParamSettingsEntry.Parameter_number, 9);
        assert_int_equal(rx.ParamSettingsEntry.Parameter_chunks_remaining, 1U - chunk);
        memcpy(&entry[entryLen], rx.ParamSettingsEntry.chunk_data, rx.ParamSettingsEntry.chunk_len);
        entryLen = (uint8_t)(entryLen + rx.ParamSettingsEntry.chunk_len);
    }
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 2, frame, &frameLength) == CRSF_ERROR_CHUNK);
    assert_int_equal(entryLen, 63);
    assert_true(CRSF_parseParamEntry(&rx.ParamSettingsEntry, entry, entryLen) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_FOLDER);
    assert_string_equal(rx.ParamSettingsEntry.name, "Folder with long nm");
    assert_int_equal(rx.ParamSettingsEntry.payload.folder.childrenCnt, 40);
    assert_memory_equal(rx.ParamSettingsEntry.payload.folder.children, tx.ParamSettingsEntry.payload.folder.children, 40U);
}
#endif

/* ---------------------------------------------------------------------------
 * 0x2C PARAMETER_READ
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_build_param_read(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.ParamRead.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.ParamRead.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.ParamRead.Parameter_number = 1;
    crsf.ParamRead.Parameter_chunk_number = 2;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_READ, 0, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_param_read_packet[ii]);
    }
}

static void test_process_param_read(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_param_read_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_READ);
    assert_true(crsf.ParamRead.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(crsf.ParamRead.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_int_equal(crsf.ParamRead.Parameter_number, 1);
    assert_int_equal(crsf.ParamRead.Parameter_chunk_number, 2);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_roundtrip_parameter_read(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case parameter read packet */
    tx.ParamRead.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamRead.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamRead.Parameter_number = 0xAB;
    tx.ParamRead.Parameter_chunk_number = 0xCD;

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_READ, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_ParamRead_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_READ);

    /* Check received frame */
    assert_true(rx.ParamRead.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(rx.ParamRead.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_int_equal(rx.ParamRead.Parameter_number, 0xAB);
    assert_int_equal(rx.ParamRead.Parameter_chunk_number, 0xCD);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_READ < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_READ, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_READ, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x2D PARAMETER_WRITE
 * ------------------------------------------------------------------------- */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_build_param_write(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.ParamWrite.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.ParamWrite.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.ParamWrite.Parameter_number = 1;
    crsf.ParamWrite.Data[0] = 0x2A;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_WRITE, 1, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_param_write_packet[ii]);
    }
}

static void test_process_param_write(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_param_write_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_WRITE);
    assert_true(crsf.ParamWrite.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(crsf.ParamWrite.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_int_equal(crsf.ParamWrite.Parameter_number, 1);
    assert_int_equal(crsf.ParamWrite.Data[0], 0x2A);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_roundtrip_parameter_write(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case parameter write packet */
    tx.ParamWrite.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamWrite.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamWrite.Parameter_number = 100;
    // Fill data with test pattern
    for (uint8_t ii = 0; ii < 15; ii++) {
        tx.ParamWrite.Data[ii] = 0x55 + ii;
    }

    /* Test Build with 15 data bytes */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, 15, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 18U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_WRITE);

    /* Check received frame */
    assert_true(rx.ParamWrite.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(rx.ParamWrite.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_int_equal(rx.ParamWrite.Parameter_number, 100);
    for (uint8_t ii = 0; ii < 15; ii++) {
        assert_int_equal(rx.ParamWrite.Data[ii], 0x55 + ii);
    }

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_WRITE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_parameter_write_oversized(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;
    uint8_t testPattern[CRSF_MAX_PARAM_DATA_LEN + 10];

    CRSF_init(&tx);
    CRSF_init(&rx);

    // Create test pattern
    for (uint8_t ii = 0; ii < sizeof(testPattern); ii++) {
        testPattern[ii] = ii;
    }

    // Setup oversized payload
    tx.ParamWrite.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamWrite.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamWrite.Parameter_number = 0x42;
    memcpy(tx.ParamWrite.Data, testPattern, sizeof(testPattern));

    /* Test Build with oversized payload */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, sizeof(testPattern), frame, &frameLength) == CRSF_SUCCESS);
    assert_true(frameLength == CRSF_MAX_PARAM_DATA_LEN + 3U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_WRITE);

    /* Verify payload was truncated to max size */
    for (uint8_t ii = 0; ii < CRSF_MAX_PARAM_DATA_LEN; ii++) {
        assert_int_equal(rx.ParamWrite.Data[ii], testPattern[ii]);
    }

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_WRITE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_parameter_write_min_payload(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);

    // Test minimal payload case(tests paramLen == 3U branch)
    tx.ParamWrite.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.ParamWrite.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamWrite.Parameter_number = 100;

    /* Test Build with minimal payload */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 4U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_PARAMETER_WRITE);

    /* Check received frame */
    assert_true(rx.ParamWrite.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(rx.ParamWrite.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_int_equal(rx.ParamWrite.Parameter_number, 100);
    assert_int_equal(rx.ParamWrite.Data[0], 0); // Should be zero - filled

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_WRITE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_WRITE, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

/* ---------------------------------------------------------------------------
 * 0x32 COMMAND
 * ------------------------------------------------------------------------- */
#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_TX)
static void test_build_command(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_init(&crsf);
    crsf.Command.dest_address = CRSF_ADDRESS_CRSF_RECEIVER;
    crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;                           // FC
    crsf.Command.payload.crossfire.subCommand = CRSF_CMD_CF_SET_RX_BIND_MODE; // Force Disarm
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 1, frame, &frameLength) == CRSF_SUCCESS);
    for (uint8_t ii = 0; ii < frameLength; ii++) {
        assert_int_equal(frame[ii], test_command_packet[ii]);
    }
}
#endif
#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX)
static void test_process_command(void** state) {
    (void)state;
    CRSF_t crsf;
    CRSF_FrameType_t frameType;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, test_command_packet, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_COMMAND);
    assert_true(crsf.Command.dest_address == CRSF_ADDRESS_CRSF_RECEIVER);
    assert_true(crsf.Command.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_true(crsf.Command.Command_ID == CRSF_CMDID_CROSSFIRE);
    assert_true(crsf.Command.payload.crossfire.subCommand == CRSF_CMD_CF_SET_RX_BIND_MODE);
}
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_ENABLE_COMMAND
static void test_roundtrip_command(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case command packet */
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_SCREEN;
    tx.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
    strncpy(tx.Command.payload.screen.popupMessageStart.Header, "TestHH", sizeof(tx.Command.payload.screen.popupMessageStart.Header));
    strncpy(tx.Command.payload.screen.popupMessageStart.Info_message, "What", sizeof(tx.Command.payload.screen.popupMessageStart.Info_message));
    tx.Command.payload.screen.popupMessageStart.Max_timeout_interval = 3;
    tx.Command.payload.screen.popupMessageStart.Close_button_option = 1;
    tx.Command.payload.screen.popupMessageStart.add_data.present = 1;
    strncpy(tx.Command.payload.screen.popupMessageStart.add_data.selectionText, "qq", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.selectionText));
    tx.Command.payload.screen.popupMessageStart.add_data.value = 5;
    tx.Command.payload.screen.popupMessageStart.add_data.minValue = 2;
    tx.Command.payload.screen.popupMessageStart.add_data.maxValue = 7;
    tx.Command.payload.screen.popupMessageStart.add_data.defaultValue = 4;
    strncpy(tx.Command.payload.screen.popupMessageStart.add_data.unit, "mV", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.unit));
    tx.Command.payload.screen.popupMessageStart.has_possible_values = 1;
    strncpy(tx.Command.payload.screen.popupMessageStart.possible_values, "2;3", sizeof(tx.Command.payload.screen.popupMessageStart.possible_values));

    /* Test Build with 32 payload bytes */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_COMMAND, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 32U + 1U + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_COMMAND);

    /* Check received frame */
    assert_true(rx.Command.dest_address == CRSF_ADDRESS_FLIGHT_CONTROLLER);
    assert_true(rx.Command.origin_address == CRSF_ADDRESS_RADIO_TRANSMITTER);
    assert_true(rx.Command.Command_ID == CRSF_CMDID_SCREEN);
    assert_true(rx.Command.payload.screen.subCommand == CRSF_CMD_SCREEN_POPUP_MESSAGE_START);
    assert_string_equal(rx.Command.payload.screen.popupMessageStart.Header, "TestHH");
    assert_string_equal(rx.Command.payload.screen.popupMessageStart.Info_message, "What");
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.Max_timeout_interval, 3);
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.Close_button_option, 1);
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.present, 1);
    assert_string_equal(rx.Command.payload.screen.popupMessageStart.add_data.selectionText, "qq");
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.value, 5);
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.minValue, 2);
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.maxValue, 7);
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.defaultValue, 4);
    assert_string_equal(rx.Command.payload.screen.popupMessageStart.add_data.unit, "mV");
    assert_int_equal(rx.Command.payload.screen.popupMessageStart.has_possible_values, 1);
    assert_string_equal(rx.Command.payload.screen.popupMessageStart.possible_values, "2;3");

#if CRSF_ENABLE_STATS
    assert_int_equal(rx.Stats.commands_rx, 1);
#endif
#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_COMMAND < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_COMMAND, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_COMMAND, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_command_oversized(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;

    CRSF_init(&tx);
    CRSF_init(&rx);

    // Setup oversized payload
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_SCREEN;
    tx.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
    strncpy(tx.Command.payload.screen.popupMessageStart.Header, "Test Header", sizeof(tx.Command.payload.screen.popupMessageStart.Header));
    strncpy(tx.Command.payload.screen.popupMessageStart.Info_message, "Information message", sizeof(tx.Command.payload.screen.popupMessageStart.Info_message));
    tx.Command.payload.screen.popupMessageStart.Max_timeout_interval = 3;
    tx.Command.payload.screen.popupMessageStart.Close_button_option = 1;
    tx.Command.payload.screen.popupMessageStart.add_data.present = 1;
    strncpy(tx.Command.payload.screen.popupMessageStart.add_data.selectionText, "SelectionT", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.selectionText));
    tx.Command.payload.screen.popupMessageStart.add_data.value = 5;
    tx.Command.payload.screen.popupMessageStart.add_data.minValue = 2;
    tx.Command.payload.screen.popupMessageStart.add_data.maxValue = 7;
    tx.Command.payload.screen.popupMessageStart.add_data.defaultValue = 4;
    strncpy(tx.Command.payload.screen.popupMessageStart.add_data.unit, "Jkg", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.unit));
    tx.Command.payload.screen.popupMessageStart.has_possible_values = 1;
    strncpy(tx.Command.payload.screen.popupMessageStart.possible_values, "2;3;4;5;6;7;8;9;10", sizeof(tx.Command.payload.screen.popupMessageStart.possible_values));

    /* Test Build with oversized payload */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_COMMAND, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, CRSF_MAX_COMMAND_PAYLOAD + 8U);
#if CRSF_MAX_COMMAND_PAYLOAD == 56U
    assert_string_equal((char*)&frame[frameLength - 4U], "2");
#endif

    strncpy(tx.Command.payload.screen.popupMessageStart.Header, "Longer Test Header", sizeof(tx.Command.payload.screen.popupMessageStart.Header));
    strncpy(tx.Command.payload.screen.popupMessageStart.Info_message, "Information message", sizeof(tx.Command.payload.screen.popupMessageStart.Info_message));
    strncpy(tx.Command.payload.screen.popupMessageStart.add_data.selectionText, "SelectionTxt", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.selectionText));
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_COMMAND, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, CRSF_MAX_COMMAND_PAYLOAD + 8U);
#if CRSF_MAX_COMMAND_PAYLOAD == 56U
    assert_string_equal((char*)&frame[frameLength - 16U], "Selecti");
    assert_string_equal((char*)&frame[frameLength - 4U], "J");
#endif

#if CRSF_ENABLE_STATS
    assert_int_equal(rx.Stats.commands_rx, 0);
#endif
#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_COMMAND < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_COMMAND, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_COMMAND, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_error_command_bad_inner_crc(void** state) {
    (void)state;
    CRSF_t crsf;

    CRSF_init(&crsf);

    // Process some data to change stats
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_FrameType_t frameType;
    frame[0] = CRSF_ADDRESS_BROADCAST;
    frame[1] = 10;
    frame[2] = CRSF_FRAMETYPE_COMMAND;
    frame[3] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    frame[4] = CRSF_ADDRESS_CRSF_TRANSMITTER;
    frame[5] = 1;
    frame[6] = 'B';
    frame[7] = 'A';
    frame[8] = 'D';
    frame[9] = '\0';
    frame[10] = test_calc_checksum(frame + 2U, 8, 0xBAU) + 1U;
    frame[11] = test_calc_checksum(frame + 2U, 9, 0xD5U);

    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_CMD_CHECKSUM_FAIL);
}
#endif

/* ---------------------------------------------------------------------------
 * 0xAA MAVLINK_ENVELOPE
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_ENVELOPE
static void test_roundtrip_mavlink_envelope(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case MAVLink envelope packet */
    tx.MAVLinkEnv.total_chunks = 10; // Maximum chunks
    tx.MAVLinkEnv.current_chunk = 7; // Middle chunk
    tx.MAVLinkEnv.data_size = 40;    // Test data size
    // Fill data with test pattern
    for (uint8_t ii = 0; ii < 40; ii++) {
        tx.MAVLinkEnv.data[ii] = ii ^ 0xAA;
    }

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_ENVELOPE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, 40U + 2U + 3U + 1U); // data_size + 2 header bytes + frame header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_ENVELOPE);

    /* Check received frame */
    assert_int_equal(rx.MAVLinkEnv.total_chunks, 10);
    assert_int_equal(rx.MAVLinkEnv.current_chunk, 7);
    assert_int_equal(rx.MAVLinkEnv.data_size, 40);
    for (uint8_t ii = 0; ii < 40; ii++) {
        assert_int_equal(rx.MAVLinkEnv.data[ii], ii ^ 0xAA);
    }

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_mavlink_envelope_max_data(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Maximum MAVLink envelope packet */
    tx.MAVLinkEnv.total_chunks = 1;
    tx.MAVLinkEnv.current_chunk = 0;
    tx.MAVLinkEnv.data_size = CRSF_MAX_MAVLINK_PAYLOAD; // Maximum data size
    // Fill data with test pattern
    for (uint8_t ii = 0; ii < CRSF_MAX_MAVLINK_PAYLOAD; ii++) {
        tx.MAVLinkEnv.data[ii] = ii;
    }

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_ENVELOPE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(frameLength == CRSF_MAX_MAVLINK_PAYLOAD + 2 + 3U + 1U); // max data + 2 header bytes + frame header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_ENVELOPE);

    /* Check received frame */
    assert_int_equal(rx.MAVLinkEnv.total_chunks, 1);
    assert_int_equal(rx.MAVLinkEnv.current_chunk, 0);
    assert_true(rx.MAVLinkEnv.data_size == CRSF_MAX_MAVLINK_PAYLOAD);
    for (uint8_t ii = 0; ii < CRSF_MAX_MAVLINK_PAYLOAD; ii++) {
        assert_int_equal(rx.MAVLinkEnv.data[ii], ii);
    }

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 5));
        mock_timestamp -= 10;
    }
#endif
}

static void test_roundtrip_mavlink_envelope_limited_size(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);

    // Test oversized data case(tests data_size > CRSF_MAX_MAVLINK_PAYLOAD branch)
    tx.MAVLinkEnv.total_chunks = 1;
    tx.MAVLinkEnv.current_chunk = 0;
    tx.MAVLinkEnv.data_size = 100; // Larger than max allowed(58)

    // Fill data with test pattern
    for (uint8_t ii = 0; ii < CRSF_MAX_MAVLINK_PAYLOAD; ii++) {
        tx.MAVLinkEnv.data[ii] = ii;
    }

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_ENVELOPE, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(frameLength == CRSF_MAX_MAVLINK_PAYLOAD + 2 + 3U + 1U); // max data + 2 header bytes + frame header + CRC

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_ENVELOPE);

    /* Check received frame */
    assert_int_equal(rx.MAVLinkEnv.total_chunks, 1);
    assert_int_equal(rx.MAVLinkEnv.current_chunk, 0);
    assert_true(rx.MAVLinkEnv.data_size == CRSF_MAX_MAVLINK_PAYLOAD); // Should be limited to max size

    // Verify data was truncated correctly
    for (uint8_t ii = 0; ii < CRSF_MAX_MAVLINK_PAYLOAD; ii++) {
        assert_int_equal(rx.MAVLinkEnv.data[ii], ii);
    }

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_ENVELOPE, 5));
        mock_timestamp -= 10;
    }
#endif

    /* data_size larger than the data carried by the frame */
    const uint8_t truncated[] = {0x00, 58U, 0xAB, 0xCD};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_MAVLINK_ENVELOPE, truncated, sizeof(truncated));
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
#if CRSF_ENABLE_STATS
    assert_int_equal(rx.Stats.frames_bad_len, 1);
#endif
}

static void test_mavlink_envelope_nibble_order(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.MAVLinkEnv.total_chunks = 2;
    tx.MAVLinkEnv.current_chunk = 1;
    tx.MAVLinkEnv.data_size = 3;
    tx.MAVLinkEnv.data[0] = 0xAA;
    tx.MAVLinkEnv.data[1] = 0xBB;
    tx.MAVLinkEnv.data[2] = 0xCC;

    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_ENVELOPE, 0, frame, &frameLength) == CRSF_SUCCESS);
    /* payload starts at frame[3]: header byte then data_size */
    assert_int_equal(frame[3], 0x21); /* high nibble = total (2), low nibble = current (1) */
    assert_int_equal(frame[4], 3);

    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_ENVELOPE);
    assert_int_equal(rx.MAVLinkEnv.total_chunks, 2);
    assert_int_equal(rx.MAVLinkEnv.current_chunk, 1);
    assert_int_equal(rx.MAVLinkEnv.data_size, 3);
}
#endif

/* ---------------------------------------------------------------------------
 * 0xAC MAVLINK_STATUS
 * ------------------------------------------------------------------------- */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_STATUS
static void test_roundtrip_mavlink_status(void** state) {
    (void)state;

    CRSF_t tx, rx;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    uint8_t frameLength = 0;
    CRSF_FrameType_t frameType;

    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* Edge case MAVLink status packet */
    tx.MAVLinkStat.sensor_present = 0xABCDEF12; // All sensors present
    tx.MAVLinkStat.sensor_enabled = 0x55555555; // Alternating pattern
    tx.MAVLinkStat.sensor_health = 0xAAAAAAAA;  // Alternating pattern

    /* Test Build */
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_MAVLINK_STATUS, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(CRSF_MAVLinkStat_t) + 3U + 1U);

    /* Test Process */
    assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_MAVLINK_STATUS);

    /* Check received frame */
    assert_int_equal(rx.MAVLinkStat.sensor_present, 0xABCDEF12);
    assert_int_equal(rx.MAVLinkStat.sensor_enabled, 0x55555555);
    assert_int_equal(rx.MAVLinkStat.sensor_health, 0xAAAAAAAA);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_MAVLINK_STATUS < 0xFF) {
        mock_timestamp += 10;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_STATUS, 20));
        assert_false(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_MAVLINK_STATUS, 5));
        mock_timestamp -= 10;
    }
#endif
}
#endif

//TODO what should I do with this?
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP

/* finalize length + CRC8(D5) over [Type..payload] */
static inline void finalize_length_and_crc(uint8_t* frame, uint8_t** p_end, uint8_t* out_len) {
    uint8_t* p = *p_end;

    /* Ltp = bytes from [Type] (frame[2]) through the last payload byte(exclusive of CRC) */
    uint8_t Ltp = (uint8_t)(p - (frame + 2)); /* type + payload length */

    /* frame[1] counts [Type..CRC] inclusive, so add 1 for the CRC byte */
    frame[1] = (uint8_t)(Ltp + 1U);

    /* CRC is computed over [Type..payload] (Ltp bytes) */
    uint8_t crc = test_calc_checksum(frame + 2, Ltp, 0xD5U);

    /* CRC lives at index(addr,len) + (Type..payload) = frame[1] + 1 */
    frame[frame[1] + 1U] = crc;

    /* total frame length in bytes(including addr + len) */
    *out_len = (uint8_t)(frame[1] + 2U);

    /* (optional) move p to CRC position if the caller wants to append after CRC */
    *p_end = frame + (frame[1] + 1U);
}

/* Convenience to deliberately truncate declared payload length and recompute CRC. 
   new_payload_len counts bytes AFTER the address + length, i.e., number of bytes from after [Type] up to but EXCLUDING CRC. */
static inline void set_declared_payload_length(uint8_t* frame, uint8_t new_payload_len, uint8_t* out_len) {
    frame[1] = (uint8_t)(new_payload_len + 2U); /* +2 for type and CRC */
    frame[CRSF_STD_HDR_SIZE + new_payload_len] = test_calc_checksum(frame + 2, new_payload_len + 1U, 0xD5U);
    *out_len = (uint8_t)(CRSF_STD_HDR_SIZE + new_payload_len + 1U);
}

/* ========================================================================== */
/* FLOAT(0x08)                                                                */
/* ========================================================================== */

/* Encode vs goldenFrame */
static void test_build_param_float(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x2A;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x00;
    tx.ParamSettingsEntry.type.hidden = 0;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FLOAT;
    strncpy(tx.ParamSettingsEntry.name, "Gain", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.f.value = 1255;
    tx.ParamSettingsEntry.payload.f.min = -1000;
    tx.ParamSettingsEntry.payload.f.max = 2000;
    tx.ParamSettingsEntry.payload.f.def = 1000;
    tx.ParamSettingsEntry.payload.f.precision = 1;
    tx.ParamSettingsEntry.payload.f.step = 12;
    strncpy(tx.ParamSettingsEntry.payload.f.units, "mVA", sizeof(tx.ParamSettingsEntry.payload.f.units));

    uint8_t builtFrame[128], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[128], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;          /* bus addr */
    p++;                                            /* length placeholder */
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY; /* 0x2B */

    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER; /* dest */
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;  /* origin */
    *p++ = 0x2A;                           /* param # */
    *p++ = 0x00;                           /* chunks rem */

    *p++ = 0x00;                                  /* parent */
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_FLOAT; /* type byte */
    p = put_cstr(p, "Gain");

    p = put_be32(p, tx.ParamSettingsEntry.payload.f.value);
    p = put_be32(p, tx.ParamSettingsEntry.payload.f.min);
    p = put_be32(p, tx.ParamSettingsEntry.payload.f.max);
    p = put_be32(p, tx.ParamSettingsEntry.payload.f.def);
    *p++ = tx.ParamSettingsEntry.payload.f.precision;
    p = put_be32(p, tx.ParamSettingsEntry.payload.f.step);
    p = put_cstr(p, tx.ParamSettingsEntry.payload.f.units);

    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

/* Decode goldenFrame(+ freshness guarded) */
static void test_process_param_float(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    /* build goldenFrame inline */
    uint8_t goldenFrame[128], goldenLength = 0;
    {
        uint8_t* p = goldenFrame;
        *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        p++;
        *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
        *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
        *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
        *p++ = 0x31; /* param# */
        *p++ = 0x00; /* chunks */
        *p++ = 0x00; /* parent */
        *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_FLOAT;
        p = put_cstr(p, "F2");
        p = put_be32(p, -1);
        p = put_be32(p, -2);
        p = put_be32(p, 3);
        p = put_be32(p, 0);
        *p++ = 1;
        p = put_be32(p, 7);
        p = put_cstr(p, "v");
        finalize_length_and_crc(goldenFrame, &p, &goldenLength);
    }

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(frameType, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_FLOAT);
    assert_string_equal(rx.ParamSettingsEntry.name, "F2");
    assert_int_equal(rx.ParamSettingsEntry.payload.f.value, -1);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.min, -2);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.max, 3);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.def, 0);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.precision, 1);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.step, 7);
    assert_string_equal(rx.ParamSettingsEntry.payload.f.units, "v");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        mock_timestamp += 5;
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
        mock_timestamp -= 5;
    }
#endif
}

/* Roundtrip(+ freshness / stats guarded) */
static void test_roundtrip_param_float(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif
#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats0, stats1;
    CRSF_getStats(&rx, &stats0);
#endif

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x33;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FLOAT;
    strncpy(tx.ParamSettingsEntry.name, "F3", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.f.value = 10;
    tx.ParamSettingsEntry.payload.f.min = 0;
    tx.ParamSettingsEntry.payload.f.max = 100;
    tx.ParamSettingsEntry.payload.f.def = 50;
    tx.ParamSettingsEntry.payload.f.precision = 0;
    tx.ParamSettingsEntry.payload.f.step = 5;
    strncpy(tx.ParamSettingsEntry.payload.f.units, "uS", sizeof(tx.ParamSettingsEntry.payload.f.units));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(frameType, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.step, 5);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 1));
    }
#endif
#if CRSF_ENABLE_STATS
    CRSF_getStats(&rx, &stats1);
    assert_true(stats1.frames_total == (uint32_t)(stats0.frames_total + 1U));
#endif

#if CRSF_MAX_PARAM_STRING_LENGTH > 32
    /* name too long to leave room for the FLOAT fields in one frame: two chunks */
    memset(tx.ParamSettingsEntry.name, 'N', CRSF_MAX_PARAM_STRING_LENGTH - 1U);
    tx.ParamSettingsEntry.name[CRSF_MAX_PARAM_STRING_LENGTH - 1U] = '\0';
    uint8_t entry[128], entryLen = 0;
    for (uint8_t chunk = 0; chunk < 2U; chunk++) {
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, chunk, frame, &frameLength) == CRSF_SUCCESS);
        assert_true(CRSF_processFrame(&rx, frame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(rx.ParamSettingsEntry.Parameter_chunks_remaining, 1U - chunk);
        memcpy(&entry[entryLen], rx.ParamSettingsEntry.chunk_data, rx.ParamSettingsEntry.chunk_len);
        entryLen = (uint8_t)(entryLen + rx.ParamSettingsEntry.chunk_len);
    }
    assert_true(CRSF_parseParamEntry(&rx.ParamSettingsEntry, entry, entryLen) == CRSF_SUCCESS);
    assert_string_equal(rx.ParamSettingsEntry.name, tx.ParamSettingsEntry.name);
    assert_int_equal(rx.ParamSettingsEntry.payload.f.value, tx.ParamSettingsEntry.payload.f.value);
    assert_string_equal(rx.ParamSettingsEntry.payload.f.units, tx.ParamSettingsEntry.payload.f.units);
#endif
}

/* Per - type errors(truncate float body to be too short) */
static void test_param_float_errors(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x34;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x02;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FLOAT;
    strncpy(tx.ParamSettingsEntry.name, "ErrF", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.f.value = 1;
    tx.ParamSettingsEntry.payload.f.min = 2;
    tx.ParamSettingsEntry.payload.f.max = 3;
    tx.ParamSettingsEntry.payload.f.def = 4;
    tx.ParamSettingsEntry.payload.f.precision = 1;
    tx.ParamSettingsEntry.payload.f.step = 1;
    strncpy(tx.ParamSettingsEntry.payload.f.units, "x", sizeof(tx.ParamSettingsEntry.payload.f.units));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

    /* compute name end offset: payload start is at(STD_HDR_SIZE + 1 type byte); 
       within payload: first 6 bytes are dest,origin,param,chunks,parent,type; then name\0 */
    uint8_t name_len = (uint8_t)(strlen(tx.ParamSettingsEntry.name) + 1U);
    uint8_t off_after_name = (uint8_t)(6U + name_len);
    /* FLOAT body needs 4 * 4 + 1 + 4 + 1(min unit NUL) = 21+ at least. Keep only 20 -> TYPE_LENGTH */
    set_declared_payload_length(frame, (uint8_t)(off_after_name + 20U), &frameLength);

    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
}

/* ========================================================================== */
/* STRING(0x0A)                                                               */
/* ========================================================================== */

static void test_build_param_string(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x05;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x00;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_STRING;
    strncpy(tx.ParamSettingsEntry.name, "SSID", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.str.value, "MyWiFi", sizeof(tx.ParamSettingsEntry.payload.str.value));
    tx.ParamSettingsEntry.payload.str.has_max_len = 1;
    tx.ParamSettingsEntry.payload.str.max_len = 20;

    uint8_t builtFrame[128], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[128], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x05;
    *p++ = 0x00;
    *p++ = 0x00;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_STRING;
    p = put_cstr(p, "SSID");
    p = put_cstr(p, "MyWiFi");
    *p++ = 20;
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);

    /* has_max_len is decode-only: the maximum length are always encoded */
    tx.ParamSettingsEntry.payload.str.has_max_len = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);
    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

static void test_process_param_string(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    uint8_t goldenFrame[128], goldenLength = 0;
    {
        uint8_t* p = goldenFrame;
        *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        p++;
        *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
        *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
        *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
        *p++ = 0x06;
        *p++ = 0x00;
        *p++ = 0x00;
        *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_STRING;
        p = put_cstr(p, "Nm");
        p = put_cstr(p, "World"); /* no max_len byte */
        finalize_length_and_crc(goldenFrame, &p, &goldenLength);
    }

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_STRING);
    assert_string_equal(rx.ParamSettingsEntry.name, "Nm");
    assert_string_equal(rx.ParamSettingsEntry.payload.str.value, "World");
    assert_int_equal(rx.ParamSettingsEntry.payload.str.has_max_len, 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif
}

static void test_roundtrip_param_string(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif
#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats0, stats1;
    CRSF_getStats(&rx, &stats0);
#endif

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x07;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_STRING;
    strncpy(tx.ParamSettingsEntry.name, "S", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.str.value, "abc", sizeof(tx.ParamSettingsEntry.payload.str.value));
    tx.ParamSettingsEntry.payload.str.has_max_len = 1;
    tx.ParamSettingsEntry.payload.str.max_len = 8;

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(rx.ParamSettingsEntry.payload.str.value, "abc");
    assert_int_equal(rx.ParamSettingsEntry.payload.str.max_len, 8);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 1));
    }
#endif
#if CRSF_ENABLE_STATS
    CRSF_getStats(&rx, &stats1);
    assert_true(stats1.frames_total == (uint32_t)(stats0.frames_total + 1U));
#endif
}

/* Oversize(STRING has a string payload) – long value, decode still OK(truncated by encoder) */
static void test_roundtrip_param_string_oversize(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x08;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x00;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_STRING;
    strncpy(tx.ParamSettingsEntry.name, "TXT", sizeof(tx.ParamSettingsEntry.name));
    char big[80];
    memset(big, 'X', sizeof(big) - 1);
    big[sizeof(big) - 1] = 0;
    strncpy(tx.ParamSettingsEntry.payload.str.value, big, sizeof(tx.ParamSettingsEntry.payload.str.value));
    tx.ParamSettingsEntry.payload.str.has_max_len = 0;

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    /* value got truncated to MAX string */
    assert_true(strlen(rx.ParamSettingsEntry.payload.str.value) <= (CRSF_MAX_PARAM_STRING_LENGTH - 1U));
}

/* ========================================================================== */
/* TEXT_SELECTION(0x09)                                                       */
/* ========================================================================== */

static void test_build_param_textsel(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x10;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_TEXT_SELECTION;
    strncpy(tx.ParamSettingsEntry.name, "Mode", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.sel.options, "Acro;Stab;Horizon", sizeof(tx.ParamSettingsEntry.payload.sel.options));
    tx.ParamSettingsEntry.payload.sel.value = 2;
    tx.ParamSettingsEntry.payload.sel.hasOptData = 1;
    tx.ParamSettingsEntry.payload.sel.min = 0;
    tx.ParamSettingsEntry.payload.sel.max = 3;
    tx.ParamSettingsEntry.payload.sel.def = 1;
    strncpy(tx.ParamSettingsEntry.payload.sel.units, "idx", sizeof(tx.ParamSettingsEntry.payload.sel.units));

    uint8_t builtFrame[160], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[160], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x10;
    *p++ = 0x00;
    *p++ = 0x01;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_TEXT_SELECTION;
    p = put_cstr(p, "Mode");
    p = put_cstr(p, "Acro;Stab;Horizon");
    *p++ = 2;
    *p++ = 0;
    *p++ = 3;
    *p++ = 1;
    p = put_cstr(p, "idx");
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);

    /* hasOptData is decode-only: min, max, default and unit are always encoded */
    tx.ParamSettingsEntry.payload.sel.hasOptData = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);
    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

static void test_process_param_textsel(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    uint8_t goldenFrame[128], goldenLength = 0;
    {
        uint8_t* p = goldenFrame;
        *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        p++;
        *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
        *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
        *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
        *p++ = 0x11;
        *p++ = 0x00;
        *p++ = 0x01;
        *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_TEXT_SELECTION;
        p = put_cstr(p, "Rates");
        p = put_cstr(p, "LO;HI");
        *p++ = 0; /* value */
        /* no optional fields */
        finalize_length_and_crc(goldenFrame, &p, &goldenLength);
    }

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_TEXT_SELECTION);
    assert_string_equal(rx.ParamSettingsEntry.name, "Rates");
    assert_string_equal(rx.ParamSettingsEntry.payload.sel.options, "LO;HI");
    assert_int_equal(rx.ParamSettingsEntry.payload.sel.value, 0);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif
}

static void test_roundtrip_param_textsel(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif
#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats0, stats1;
    CRSF_getStats(&rx, &stats0);
#endif

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x12;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_TEXT_SELECTION;
    strncpy(tx.ParamSettingsEntry.name, "TS", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.sel.options, "X;Y", sizeof(tx.ParamSettingsEntry.payload.sel.options));
    tx.ParamSettingsEntry.payload.sel.value = 1;
    tx.ParamSettingsEntry.payload.sel.hasOptData = 1;
    tx.ParamSettingsEntry.payload.sel.min = 0;
    tx.ParamSettingsEntry.payload.sel.max = 1;
    tx.ParamSettingsEntry.payload.sel.def = 1;
    strncpy(tx.ParamSettingsEntry.payload.sel.units, "u", sizeof(tx.ParamSettingsEntry.payload.sel.units));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.payload.sel.value, 1);

#if CRSF_ENABLE_STATS
    CRSF_getStats(&rx, &stats1);
    assert_true(stats1.frames_total == (uint32_t)(stats0.frames_total + 1U));
#endif
}

/* Oversize(has string payload): very long options; encode stays valid and may drop optional data */
static void test_rountrip_param_textsel_oversize(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x13;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_TEXT_SELECTION;
    strncpy(tx.ParamSettingsEntry.name, "O", sizeof(tx.ParamSettingsEntry.name));
    char longopt[100];
    memset(longopt, 'A', sizeof(longopt) - 1);
    longopt[sizeof(longopt) - 1] = 0;
    strncpy(tx.ParamSettingsEntry.payload.sel.options, longopt, sizeof(tx.ParamSettingsEntry.payload.sel.options));
    tx.ParamSettingsEntry.payload.sel.value = 0;
    tx.ParamSettingsEntry.payload.sel.hasOptData = 1;
    tx.ParamSettingsEntry.payload.sel.min = 0;
    tx.ParamSettingsEntry.payload.sel.max = 1;
    tx.ParamSettingsEntry.payload.sel.def = 0;
    strncpy(tx.ParamSettingsEntry.payload.sel.units, "u", sizeof(tx.ParamSettingsEntry.payload.sel.units));

    uint8_t frame[160], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    /* options truncated; optional data may have been omitted by encoder */
    assert_int_equal(rx.ParamSettingsEntry.payload.sel.value, 0);
}

/* Errors: declare payload too short( < 2 after name) */
static void test_error_param_textsel(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x14;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x01;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_TEXT_SELECTION;
    strncpy(tx.ParamSettingsEntry.name, "E", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.sel.options, "A;B", sizeof(tx.ParamSettingsEntry.payload.sel.options));
    tx.ParamSettingsEntry.payload.sel.value = 0;
    tx.ParamSettingsEntry.payload.sel.hasOptData = 0;

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

    uint8_t name_len = (uint8_t)(strlen(tx.ParamSettingsEntry.name) + 1U);
    uint8_t off_after_name = (uint8_t)(6U + name_len);
    set_declared_payload_length(frame, (uint8_t)(off_after_name + 1U), &frameLength); /* <2 */
    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);

    /* options without the value byte */
    const uint8_t pl[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 3, 0, 0, CRSF_PARAM_TEXT_SELECTION, 'N', 0, 'a', ';', 'b', 0};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, pl, sizeof(pl));
    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
}

/* ========================================================================== */
/* FOLDER(0x0B)                                                               */
/* ========================================================================== */

static void test_build_param_folder(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x00;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0xFF; /* root */
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FOLDER;
    strncpy(tx.ParamSettingsEntry.name, "ROOT", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 2;
    tx.ParamSettingsEntry.payload.folder.children[0] = 1;
    tx.ParamSettingsEntry.payload.folder.children[1] = 2;

    uint8_t builtFrame[128], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[128], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x00;
    *p++ = 0x00;
    *p++ = 0xFF;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_FOLDER;
    p = put_cstr(p, "ROOT");
    *p++ = 1;
    *p++ = 2;
    *p++ = 0xFF; /* children then terminator */
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

static void test_process_param_folder(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    uint8_t goldenFrame[128], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x20;
    *p++ = 0x00;
    *p++ = 0x10;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_FOLDER;
    p = put_cstr(p, "Ff");
    *p++ = 5;
    *p++ = 6;
    *p++ = 0xFF;
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_FOLDER);
    assert_string_equal(rx.ParamSettingsEntry.name, "Ff");
    assert_int_equal(rx.ParamSettingsEntry.payload.folder.childrenCnt, 2);
    assert_int_equal(rx.ParamSettingsEntry.payload.folder.children[0], 5);
    assert_int_equal(rx.ParamSettingsEntry.payload.folder.children[1], 6);

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif
}

static void test_roundtrip_param_folder(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x21;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x10;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FOLDER;
    strncpy(tx.ParamSettingsEntry.name, "RF", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 3;
    tx.ParamSettingsEntry.payload.folder.children[0] = 1;
    tx.ParamSettingsEntry.payload.folder.children[1] = 2;
    tx.ParamSettingsEntry.payload.folder.children[2] = 3;

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.payload.folder.childrenCnt, 3);
}

/* FOLDER has no string payload -> no oversize test per your rule */

/* Per - type error: truncate so that there is no 0xFF terminator */
static void test_error_param_folder(void** state) {
    (void)state;
    /* build a valid folder and then drop the terminator by decreasing declared length */
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x22;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x10;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_FOLDER;
    strncpy(tx.ParamSettingsEntry.name, "E", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 1;
    tx.ParamSettingsEntry.payload.folder.children[0] = 7;

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

    /* shorten by 1 to remove trailing 0xFF */
    set_declared_payload_length(frame, (uint8_t)((frame[1] - 1U) - 3U), &frameLength);
    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);

    /* encoder: more children than the folder struct holds */
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 200U;
    assert_int_equal(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength), CRSF_ERROR_TYPE_LENGTH);

    /* encoder: children list exactly filling the frame, nothing written past it */
    memset(frame, 0xA5, sizeof(frame));
    tx.ParamSettingsEntry.payload.folder.childrenCnt = 51U;
    for (uint8_t ii = 0; ii < 51U; ii++) {
        tx.ParamSettingsEntry.payload.folder.children[ii] = (uint8_t)(ii + 1U);
    }
    assert_int_equal(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength), CRSF_SUCCESS);
    assert_int_equal(frameLength, CRSF_MAX_FRAME_LEN);
    assert_int_equal(frame[CRSF_MAX_FRAME_LEN - 2U], 0xFF);
    for (uint8_t ii = CRSF_MAX_FRAME_LEN; ii < sizeof(frame); ii++) {
        assert_int_equal(frame[ii], 0xA5);
    }

    /* reassembled entry with more children than the folder struct holds */
    uint8_t entry[2U + 2U + 60U + 1U] = {0, CRSF_PARAM_FOLDER, 'F', 0};
    for (uint8_t ii = 0; ii < 60U; ii++) {
        entry[4U + ii] = (uint8_t)(ii + 1U);
    }
    entry[sizeof(entry) - 1U] = 0xFF;
    assert_int_equal(CRSF_parseParamEntry(&tx.ParamSettingsEntry, entry, sizeof(entry)), CRSF_ERROR_TYPE_LENGTH);
}

/* ========================================================================== */
/* INFO(0x0C)                                                                 */
/* ========================================================================== */

static void test_build_param_info(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x30;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x02;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_INFO;
    strncpy(tx.ParamSettingsEntry.name, "FW", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.info.text, "v1.2.3", sizeof(tx.ParamSettingsEntry.payload.info.text));

    uint8_t builtFrame[128], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[128], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x30;
    *p++ = 0x00;
    *p++ = 0x02;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_INFO;
    p = put_cstr(p, "FW");
    p = put_cstr(p, "v1.2.3");
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

static void test_process_param_info(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    uint8_t goldenFrame[128], goldenLength = 0;
    {
        uint8_t* p = goldenFrame;
        *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        p++;
        *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
        *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
        *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
        *p++ = 0x31;
        *p++ = 0x00;
        *p++ = 0x02;
        *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_INFO;
        p = put_cstr(p, "I");
        p = put_cstr(p, "ok");
        finalize_length_and_crc(goldenFrame, &p, &goldenLength);
    }

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_INFO);
    assert_string_equal(rx.ParamSettingsEntry.name, "I");
    assert_string_equal(rx.ParamSettingsEntry.payload.info.text, "ok");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif

    /* empty info string */
    const uint8_t emptyInfo[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 5, 0, 0, CRSF_PARAM_INFO, 'N', 0, 0};
    (void)test_make_frame(goldenFrame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, emptyInfo, sizeof(emptyInfo));
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(rx.ParamSettingsEntry.payload.info.text, "");
}

static void test_roundtrip_param_info(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif
#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats0, stats1;
    CRSF_getStats(&rx, &stats0);
#endif

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x32;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x02;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_INFO;
    strncpy(tx.ParamSettingsEntry.name, "R", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.info.text, "hello", sizeof(tx.ParamSettingsEntry.payload.info.text));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(rx.ParamSettingsEntry.payload.info.text, "hello");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif
#if CRSF_ENABLE_STATS
    CRSF_getStats(&rx, &stats1);
    assert_true(stats1.frames_total == (uint32_t)(stats0.frames_total + 1U));
#endif
}

/* Oversize(INFO has string) – long info text still decodes(truncated by encoder) */
static void test_roundtrip_param_info_oversize(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x33;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x02;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_INFO;
    strncpy(tx.ParamSettingsEntry.name, "T", sizeof(tx.ParamSettingsEntry.name));
    char longtxt[100];
    memset(longtxt, 'z', sizeof(longtxt) - 1);
    longtxt[sizeof(longtxt) - 1] = 0;
    strncpy(tx.ParamSettingsEntry.payload.info.text, longtxt, sizeof(tx.ParamSettingsEntry.payload.info.text));

    uint8_t frame[160], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(strlen(rx.ParamSettingsEntry.payload.info.text) <= (CRSF_MAX_PARAM_STRING_LENGTH - 1U));
}

/* Errors: cut trailing NUL of info string => TYPE_LENGTH */
static void test_error_param_info(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x34;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x02;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_INFO;
    strncpy(tx.ParamSettingsEntry.name, "E", sizeof(tx.ParamSettingsEntry.name));
    strncpy(tx.ParamSettingsEntry.payload.info.text, "Z", sizeof(tx.ParamSettingsEntry.payload.info.text));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    /* drop 2 bytes */
    set_declared_payload_length(frame, (uint8_t)((frame[1] - 1U) - 2U), &frameLength);
    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
}

/* ========================================================================== */
/* COMMAND(0x0D)                                                              */
/* ========================================================================== */

static void test_build_param_command(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x40;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x03;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_COMMAND;
    strncpy(tx.ParamSettingsEntry.name, "Bind", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.cmd.status = READY;
    tx.ParamSettingsEntry.payload.cmd.timeout = 10;
    strncpy(tx.ParamSettingsEntry.payload.cmd.info, "OK", sizeof(tx.ParamSettingsEntry.payload.cmd.info));

    uint8_t builtFrame[160], builtLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, builtFrame, &builtLength) == CRSF_SUCCESS);

    uint8_t goldenFrame[160], goldenLength = 0;
    uint8_t* p = goldenFrame;
    *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    p++;
    *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
    *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
    *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
    *p++ = 0x40;
    *p++ = 0x00;
    *p++ = 0x03;
    *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_COMMAND;
    p = put_cstr(p, "Bind");
    *p++ = (uint8_t)READY;
    *p++ = 10;
    p = put_cstr(p, "OK");
    finalize_length_and_crc(goldenFrame, &p, &goldenLength);

    assert_int_equal(builtLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, goldenLength);
}

static void test_process_param_command(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif

    uint8_t goldenFrame[160], goldenLength = 0;
    {
        uint8_t* p = goldenFrame;
        *p++ = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        p++;
        *p++ = CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY;
        *p++ = CRSF_ADDRESS_RADIO_TRANSMITTER;
        *p++ = CRSF_ADDRESS_CRSF_TRANSMITTER;
        *p++ = 0x41;
        *p++ = 0x00;
        *p++ = 0x03;
        *p++ = (0U << 7) | (uint8_t)CRSF_PARAM_COMMAND;
        p = put_cstr(p, "C");
        *p++ = (uint8_t)READY;
        *p++ = 10;
        p = put_cstr(p, "ok");
        finalize_length_and_crc(goldenFrame, &p, &goldenLength);
    }

    CRSF_FrameType_t frameType;
    assert_true(test_process_entry_frame(&rx, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_COMMAND);
    assert_string_equal(rx.ParamSettingsEntry.name, "C");
    assert_int_equal(rx.ParamSettingsEntry.payload.cmd.status, READY);
    assert_int_equal(rx.ParamSettingsEntry.payload.cmd.timeout, 10);
    assert_string_equal(rx.ParamSettingsEntry.payload.cmd.info, "ok");

#if CRSF_ENABLE_FRESHNESS_CHECK
    if (CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY < 0xFF) {
        assert_true(CRSF_isFrameFresh(&rx, CRSF_TRK_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 10));
    }
#endif
}

static void test_roundtrip_param_command(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);
#if CRSF_ENABLE_FRESHNESS_CHECK
    CRSF_setTimestampCallback(&rx, test_getTimestamp_ms);
#endif
#if CRSF_ENABLE_STATS
    CRSF_Stats_t stats0, stats1;
    CRSF_getStats(&rx, &stats0);
#endif

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x42;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x03;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_COMMAND;
    strncpy(tx.ParamSettingsEntry.name, "Rc", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.cmd.status = PROGRESS;
    tx.ParamSettingsEntry.payload.cmd.timeout = 1;
    strncpy(tx.ParamSettingsEntry.payload.cmd.info, "", sizeof(tx.ParamSettingsEntry.payload.cmd.info));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);

#if CRSF_ENABLE_STATS
    CRSF_getStats(&rx, &stats1);
    assert_true(stats1.frames_total == (uint32_t)(stats0.frames_total + 1U));
#endif
}

/* Oversize(COMMAND has string 'info') – long string still decodes(truncated by encoder) */
static void test_roundtrip_param_command_oversize(void** state) {
    (void)state;
    CRSF_t tx, rx;
    CRSF_init(&tx);
    CRSF_init(&rx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x43;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x03;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_COMMAND;
    strncpy(tx.ParamSettingsEntry.name, "O", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.cmd.status = READY;
    tx.ParamSettingsEntry.payload.cmd.timeout = 5;
    char longtxt[100];
    memset(longtxt, 'y', sizeof(longtxt) - 1);
    longtxt[sizeof(longtxt) - 1] = 0;
    strncpy(tx.ParamSettingsEntry.payload.cmd.info, longtxt, sizeof(tx.ParamSettingsEntry.payload.cmd.info));

    uint8_t frame[160], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_true(strlen(rx.ParamSettingsEntry.payload.cmd.info) <= (CRSF_MAX_PARAM_STRING_LENGTH - 1U));
}

/* Errors: too short( < 2 for status + timeout) */
static void test_error_param_command(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);

    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 0x44;
    tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
    tx.ParamSettingsEntry.parent = 0x03;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_COMMAND;
    strncpy(tx.ParamSettingsEntry.name, "E", sizeof(tx.ParamSettingsEntry.name));
    tx.ParamSettingsEntry.payload.cmd.status = READY;
    tx.ParamSettingsEntry.payload.cmd.timeout = 1;
    strncpy(tx.ParamSettingsEntry.payload.cmd.info, "", sizeof(tx.ParamSettingsEntry.payload.cmd.info));

    uint8_t frame[128], frameLength = 0;
    CRSF_FrameType_t frameType;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);
    uint8_t name_len = (uint8_t)(strlen(tx.ParamSettingsEntry.name) + 1U);
    uint8_t off_after_name = (uint8_t)(6U + name_len);
    set_declared_payload_length(frame, (uint8_t)(off_after_name + 1U), &frameLength); /* only 1 byte after name */
    assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
}

/* ========================================================================== */
/* OUT_OF_RANGE(0x7F)                                                         */
/* ========================================================================== */

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
static void test_build_param_out_of_range(void** state) {
    (void)state;
    CRSF_t tx;
    CRSF_init(&tx);
    tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    tx.ParamSettingsEntry.Parameter_number = 42;
    tx.ParamSettingsEntry.type.v = CRSF_PARAM_OUT_OF_RANGE;

    uint8_t frame[CRSF_MAX_FRAME_LEN], frameLength = 0;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

    /* parent, type, empty name, no value */
    const uint8_t expected[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 42, 0, 0, CRSF_PARAM_OUT_OF_RANGE, 0};
    assert_int_equal(frameLength, sizeof(expected) + 4U);
    assert_memory_equal(&frame[CRSF_STD_HDR_SIZE], expected, sizeof(expected));
}

static void test_process_param_out_of_range(void** state) {
    (void)state;
    CRSF_t rx;
    CRSF_FrameType_t frameType;
    uint8_t frame[CRSF_MAX_FRAME_LEN];
    CRSF_init(&rx);

    const uint8_t withName[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 42, 0, 0, CRSF_PARAM_OUT_OF_RANGE, 0};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, withName, sizeof(withName));
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.ParamSettingsEntry.Parameter_number, 42);
    assert_int_equal(rx.ParamSettingsEntry.type.v, CRSF_PARAM_OUT_OF_RANGE);

    /* the name may be missing too */
    const uint8_t noName[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 43, 0, 0, CRSF_PARAM_OUT_OF_RANGE};
    (void)test_make_frame(frame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, noName, sizeof(noName));
    assert_true(test_process_entry_frame(&rx, frame, &frameType) == CRSF_SUCCESS);
    assert_string_equal(rx.ParamSettingsEntry.name, "");
}
#endif

/* ========================================================================== */
/* GENERAL paramEntry errors(type - agnostic)                                   */
/* ========================================================================== */

static void test_param_entry_general_errors(void** state) {
    (void)state;

    /* Unknown / invalid type at encode => INVALID_FRAME */
    {
        CRSF_t tx;
        CRSF_init(&tx);
        uint8_t frame[128], frameLength = 0;
        tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
        tx.ParamSettingsEntry.Parameter_number = 0x60;
        tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
        tx.ParamSettingsEntry.parent = 0x01;
        tx.ParamSettingsEntry.type.byte = 0x7E; /* not a spec type (0x7F is OUT_OF_RANGE) */
        strncpy(tx.ParamSettingsEntry.name, "X", sizeof(tx.ParamSettingsEntry.name));
        assert_int_equal(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength), CRSF_ERROR_INVALID_FRAME);
    }

    /* Unknown type at decode => INVALID_FRAME(mutate type byte in payload after build) */
    {
        CRSF_t tx;
        CRSF_init(&tx);
        uint8_t frame[128], frameLength = 0;
        CRSF_FrameType_t frameType;

        tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
        tx.ParamSettingsEntry.Parameter_number = 0x61;
        tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
        tx.ParamSettingsEntry.parent = 0x01;
        tx.ParamSettingsEntry.type.v = CRSF_PARAM_INFO;
        strncpy(tx.ParamSettingsEntry.name, "Y", sizeof(tx.ParamSettingsEntry.name));
        strncpy(tx.ParamSettingsEntry.payload.info.text, "ok", sizeof(tx.ParamSettingsEntry.payload.info.text)); // < - - 2 chars + NUL = 3 bytes >= guard

        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

        /* Type byte sits at payload offset 5 (dest,origin,number,chunks,parent,TYPE) */
        frame[CRSF_STD_HDR_SIZE + 5U] = 0x7E; // unknown (0x7F is OUT_OF_RANGE)

        /* Recompute CRC: CRC over [Type..payload] where Ltp = frame[1] - 1, CRC at index frame[1] + 1 */
        {
            uint8_t Ltp = (uint8_t)(frame[1] - 1U);
            frame[frame[1] + 1U] = test_calc_checksum(frame + 2U, Ltp, 0xD5U);
        }

        assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_INVALID_FRAME);
    }

    /* Top - level decode guard: length < 1 after name -> TYPE_LENGTH(use INT8 zero - payload type) */
    {
        CRSF_t tx;
        CRSF_init(&tx);
        uint8_t frame[128], frameLength = 0;
        CRSF_FrameType_t frameType;
        tx.ParamSettingsEntry.dest_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.ParamSettingsEntry.origin_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
        tx.ParamSettingsEntry.Parameter_number = 0x62;
        tx.ParamSettingsEntry.Parameter_chunks_remaining = 0;
        tx.ParamSettingsEntry.parent = 0x01;
        tx.ParamSettingsEntry.type.v = CRSF_PARAM_FLOAT; /* no payload */
        strncpy(tx.ParamSettingsEntry.name, "G", sizeof(tx.ParamSettingsEntry.name));
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, 0, frame, &frameLength) == CRSF_SUCCESS);

        /* Force(remaining bytes after name) < 1 by shrinking payload length */
        uint8_t name_len = (uint8_t)(strlen(tx.ParamSettingsEntry.name) + 1U);
        uint8_t off_after_name = (uint8_t)(6U + name_len);
        set_declared_payload_length(frame, (uint8_t)(off_after_name), &frameLength);
        assert_int_equal(test_process_entry_frame(&tx, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
    }
    /* unterminated name filling the whole frame */
    {
        CRSF_t crsf;
        CRSF_FrameType_t frameType;
        uint8_t frame[CRSF_MAX_FRAME_LEN];
        uint8_t pl[CRSF_MAX_PAYLOAD_LEN];
        memset(pl, 'A', sizeof(pl));
        pl[0] = CRSF_ADDRESS_RADIO_TRANSMITTER;
        pl[1] = CRSF_ADDRESS_CRSF_TRANSMITTER;
        pl[2] = 1;                 /* parameter number */
        pl[3] = 0;                 /* chunks remaining */
        pl[4] = 0;                 /* parent */
        pl[5] = CRSF_PARAM_FOLDER; /* type */
        CRSF_init(&crsf);
        (void)test_make_frame(frame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, pl, sizeof(pl));
        assert_int_equal(test_process_entry_frame(&crsf, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
    }
    /* shortest accepted frame: no room for parent and type */
    {
        CRSF_t crsf;
        CRSF_FrameType_t frameType;
        uint8_t frame[CRSF_MAX_FRAME_LEN];
        const uint8_t pl[] = {CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_TRANSMITTER, 3, 0, 0};
        CRSF_init(&crsf);
        (void)test_make_frame(frame, CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY, pl, sizeof(pl));
        assert_int_equal(test_process_entry_frame(&crsf, frame, &frameType), CRSF_ERROR_TYPE_LENGTH);
    }
}

#endif /* TX && RX && PARAMETER_GROUP */

/* ============================================================================
 * COMMAND PAYLOAD TESTS
 * ============================================================================ */
// 0xFF COMMAND ACK
#if CRSF_ENABLE_COMMAND
#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_ack_all(void** state) {
    (void)state;
    /* min command */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[4];
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_COMMAND_ACK;
        crsf.Command.payload.ACK.Command_ID = CRSF_CMDID_FC;
        crsf.Command.payload.ACK.SubCommand_ID = CRSF_CMD_FC_FORCE_DISARM;
        crsf.Command.payload.ACK.Action = 1;
        crsf.Command.payload.ACK.Information[0] = '\0';
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        p[0] = CRSF_CMDID_FC;
        p[1] = CRSF_CMD_FC_FORCE_DISARM;
        p[2] = 1;
        p[3] = 0; /* empty Information string is still NUL-terminated */
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_COMMAND_ACK, p, 4, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* with info */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0;
        uint8_t goldenFrame[128], goldenLength = 0;

        const char* info = "All good"; /* includes terminating NULL in goldenFrame */
        uint8_t p[3 + 9];              /* 3 fixed + "All good" + '\0' = 3 + 8 */

        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_COMMAND_ACK;
        crsf.Command.payload.ACK.Command_ID = CRSF_CMDID_FC;
        crsf.Command.payload.ACK.SubCommand_ID = CRSF_CMD_FC_FORCE_DISARM;
        crsf.Command.payload.ACK.Action = 1;
        strncpy(crsf.Command.payload.ACK.Information, info, sizeof(crsf.Command.payload.ACK.Information));

        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);

        /* goldenFrame */
        p[0] = CRSF_CMDID_FC;
        p[1] = CRSF_CMD_FC_FORCE_DISARM;
        p[2] = 1;
        memcpy(&p[3], info, 9); /* "All good" (8) + '\0' */
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_COMMAND_ACK, p, 3 + 9, goldenFrame,
                                    &goldenLength);

        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_ack_all(void** state) {
    (void)state;
    /* min command */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[3];
        CRSF_FrameType_t frameType = 0;
        p[0] = CRSF_CMDID_LED;
        p[1] = CRSF_CMD_LED_SET_TO_DEFAULT;
        p[2] = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_COMMAND_ACK, p, 3, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.ACK.Command_ID == CRSF_CMDID_LED);
        assert_true(crsf.Command.payload.ACK.SubCommand_ID == CRSF_CMD_LED_SET_TO_DEFAULT);
        assert_int_equal(crsf.Command.payload.ACK.Action, 0);
    }
    /* with info */
    {
        CRSF_t crsf;
        uint8_t frame[128], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        const char* info = "All good";

        uint8_t p[3 + 9];
        p[0] = CRSF_CMDID_LED;
        p[1] = CRSF_CMD_LED_SET_TO_DEFAULT;
        p[2] = 0;
        memcpy(&p[3], info, 9); /* includes NULL */

        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_COMMAND_ACK, p, 3 + 9, frame,
                                    &frameLength);

        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.ACK.Command_ID == CRSF_CMDID_LED);
        assert_true(crsf.Command.payload.ACK.SubCommand_ID == CRSF_CMD_LED_SET_TO_DEFAULT);
        assert_int_equal(crsf.Command.payload.ACK.Action, 0);
        assert_string_equal(crsf.Command.payload.ACK.Information, info);
    }
}

static void test_process_cmd_ack_invalid_len(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[128], goldenLength = 0, p[2];
    CRSF_FrameType_t frameType = 0;
    p[0] = CRSF_CMDID_LED;
    p[1] = CRSF_CMD_LED_OVERRIDE_COLOR; /* missing Action */
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_COMMAND_ACK, p, 2, goldenFrame,
                                &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_ack(void** state) {
    (void)state;
    /* minimal */
    {
        CRSF_t tx, rx;
        uint8_t builtFrame[128], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_COMMAND_ACK;
        tx.Command.payload.ACK.Command_ID = CRSF_CMDID_BLUETOOTH;
        tx.Command.payload.ACK.SubCommand_ID = CRSF_CMD_BT_ENABLE;
        tx.Command.payload.ACK.Action = 1;
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
        assert_true(rx.Command.payload.ACK.Command_ID == CRSF_CMDID_BLUETOOTH);
        assert_true(rx.Command.payload.ACK.SubCommand_ID == CRSF_CMD_BT_ENABLE);
        assert_int_equal(rx.Command.payload.ACK.Action, 1);
    }
    /* with info */
    {
        CRSF_t tx, rx;
        uint8_t buf[128], frameLength = 0;
        CRSF_FrameType_t frameType = 0;

        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_COMMAND_ACK;
        tx.Command.payload.ACK.Command_ID = CRSF_CMDID_BLUETOOTH;
        tx.Command.payload.ACK.SubCommand_ID = CRSF_CMD_BT_ENABLE;
        tx.Command.payload.ACK.Action = 1;
        strncpy(tx.Command.payload.ACK.Information, "OK", sizeof(tx.Command.payload.ACK.Information));

        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, buf, &frameLength) == CRSF_SUCCESS);

        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, buf, &frameType) == CRSF_SUCCESS);
        assert_true(rx.Command.payload.ACK.Command_ID == CRSF_CMDID_BLUETOOTH);
        assert_true(rx.Command.payload.ACK.SubCommand_ID == CRSF_CMD_BT_ENABLE);
        assert_int_equal(rx.Command.payload.ACK.Action, 1);
        assert_string_equal(rx.Command.payload.ACK.Information, "OK");
    }
}
#endif

// 0x01 FC

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_fc(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_FC_FORCE_DISARM};
    CRSF_init(&crsf);
    crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.Command.Command_ID = CRSF_CMDID_FC;
    crsf.Command.payload.FC.subCommand = CRSF_CMD_FC_FORCE_DISARM;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FC, p, 1, goldenFrame, &goldenLength);
    assert_int_equal(frameLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, frameLength);
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_fc(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_FC_SCALE_CHANNEL};
    CRSF_FrameType_t frameType = 0;
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FC, p, 1, goldenFrame, &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_true(crsf.Command.payload.FC.subCommand == CRSF_CMD_FC_SCALE_CHANNEL);
}

static void test_process_cmd_fc_invalid_len(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[48], goldenLength = 0;
    CRSF_FrameType_t frameType = 0;
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FC, NULL, 0, goldenFrame, &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}

#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_fc(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_FC;
    tx.Command.payload.FC.subCommand = CRSF_CMD_FC_SCALE_CHANNEL;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_true(rx.Command.payload.FC.subCommand == CRSF_CMD_FC_SCALE_CHANNEL);
}
#endif

// 0x03 BLUETOOTH

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_bt_all(void** state) {
    (void)state;
    /* RESET */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_BT_RESET};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_BLUETOOTH;
        crsf.Command.payload.Bluetooth.subCommand = CRSF_CMD_BT_RESET;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_BLUETOOTH, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* ENABLE=1 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_BT_ENABLE, 1};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_BLUETOOTH;
        crsf.Command.payload.Bluetooth.subCommand = CRSF_CMD_BT_ENABLE;
        crsf.Command.payload.Bluetooth.Enable = 1;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_BLUETOOTH, p, 2, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_bt_all(void** state) {
    (void)state;
    /* ENABLE=0 */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_BT_ENABLE, 0};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_BLUETOOTH, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.Bluetooth.subCommand == CRSF_CMD_BT_ENABLE);
        assert_int_equal(crsf.Command.payload.Bluetooth.Enable, 0);
    }
    /* RESET */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_BT_RESET};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_BLUETOOTH, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.Bluetooth.subCommand == CRSF_CMD_BT_RESET);
    }
}

static void test_process_cmd_bt_invalid_len(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[48], goldenLength = 0;
    CRSF_FrameType_t frameType = 0;
    /* decoder requires length >= 1 (subcmd) */
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_BLUETOOTH, NULL, 0, goldenFrame,
                                &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_bt(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_BLUETOOTH;
    tx.Command.payload.Bluetooth.subCommand = CRSF_CMD_BT_ENABLE;
    tx.Command.payload.Bluetooth.Enable = 1;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_true(rx.Command.payload.Bluetooth.subCommand == CRSF_CMD_BT_ENABLE);
    assert_int_equal(rx.Command.payload.Bluetooth.Enable, 1);
}
#endif

// 0x05 OSD

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_osd_all(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t builtFrame[128], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_OSD_SEND_BUTTONS, (uint8_t)((1U << 0) | (1U << 4))};
    CRSF_init(&crsf);
    crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.Command.Command_ID = CRSF_CMDID_OSD;
    crsf.Command.payload.OSD.subCommand = CRSF_CMD_OSD_SEND_BUTTONS;
    crsf.Command.payload.OSD.buttons = p[1];
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_OSD, p, 2, goldenFrame, &goldenLength);
    assert_int_equal(frameLength, goldenLength);
    assert_memory_equal(builtFrame, goldenFrame, frameLength);

    /* named button bits: bit 7 = Enter, 6 = Up, 5 = Down, 4 = Left, 3 = Right */
    crsf.Command.payload.OSD.buttons = 0;
    crsf.Command.payload.OSD.enter = 1;
    assert_int_equal(crsf.Command.payload.OSD.buttons, 0x80);
    crsf.Command.payload.OSD.buttons = 0;
    crsf.Command.payload.OSD.up = 1;
    assert_int_equal(crsf.Command.payload.OSD.buttons, 0x40);
    crsf.Command.payload.OSD.buttons = 0;
    crsf.Command.payload.OSD.down = 1;
    assert_int_equal(crsf.Command.payload.OSD.buttons, 0x20);
    crsf.Command.payload.OSD.buttons = 0;
    crsf.Command.payload.OSD.left = 1;
    assert_int_equal(crsf.Command.payload.OSD.buttons, 0x10);
    crsf.Command.payload.OSD.buttons = 0;
    crsf.Command.payload.OSD.right = 1;
    assert_int_equal(crsf.Command.payload.OSD.buttons, 0x08);
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_osd_buttons(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[18], goldenLength = 0, p[2] = {CRSF_CMD_OSD_SEND_BUTTONS, (uint8_t)((1U << 1) | (1U << 3))};
    CRSF_FrameType_t frameType = 0;
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_OSD, p, 2, goldenFrame, &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.Command.payload.OSD.buttons, p[1]);
}

static void test_process_cmd_osd_invalid_len(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_OSD_SEND_BUTTONS};
    CRSF_FrameType_t frameType = 0;
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_OSD, p, 1, goldenFrame, &goldenLength);
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_osd(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_OSD;
    tx.Command.payload.OSD.subCommand = CRSF_CMD_OSD_SEND_BUTTONS;
    tx.Command.payload.OSD.enter = 1;
    tx.Command.payload.OSD.down = 1;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.Command.payload.OSD.enter, 1);
    assert_int_equal(rx.Command.payload.OSD.down, 1);
}
#endif

// 0x08 VTX

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_vtx_all(void** state) {
    (void)state;
    /* SET_FREQUENCY 5800 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[3] = {CRSF_CMD_VTX_SET_FREQUENCY, (uint8_t)(5800 >> 8), (uint8_t)5800};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_VTX;
        crsf.Command.payload.VTX.subCommand = CRSF_CMD_VTX_SET_FREQUENCY;
        crsf.Command.payload.VTX.FrequencyMHz = 5800;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 3, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* ENABLE_PITMODE_ON_PUP(packed) */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP, (uint8_t)((1U) | (2U << 1) | (7U << 3))};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_VTX;
        crsf.Command.payload.VTX.subCommand = CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP;
        crsf.Command.payload.VTX.PitMode = 1;
        crsf.Command.payload.VTX.pitmode_control = 2;
        crsf.Command.payload.VTX.pitmode_switch = 7;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 2, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* SET_POWER 14 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_VTX_SET_POWER, 14};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_VTX;
        crsf.Command.payload.VTX.subCommand = CRSF_CMD_VTX_SET_POWER;
        crsf.Command.payload.VTX.Power_dBm = 14;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 2, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_VTX;
        crsf.Command.payload.VTX.subCommand = (CRSF_CommandVTX_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_vtx_all(void** state) {
    (void)state;
    /* freq */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[3] = {CRSF_CMD_VTX_SET_FREQUENCY, (uint8_t)(5325 >> 8), (uint8_t)5325};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 3, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.VTX.FrequencyMHz, 5325);
    }
    /* power */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_VTX_SET_POWER, 10};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.VTX.Power_dBm, 10);
    }
    /* default */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.VTX.subCommand, 0x7E);
    }
}

static void test_process_cmd_vtx_invalid_len(void** state) {
    (void)state;
    /* general */
    {
        CRSF_t crsf;
        uint8_t frame[32], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        /* Build raw frame with Command ID = VTX, but zero bytes of command payload */
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, NULL, 0, frame, &frameLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* set frequency */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_VTX_SET_FREQUENCY};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* pitmode */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 1, goldenFrame,
                                    &goldenLength); /* missing config byte */
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* power */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_VTX_SET_POWER};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_VTX, p, 1, goldenFrame,
                                    &goldenLength); /* missing power byte */
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
}

#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_vtx(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_VTX;
    tx.Command.payload.VTX.subCommand = CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP;
    tx.Command.payload.VTX.PitMode = 1;
    tx.Command.payload.VTX.pitmode_control = 3;
    tx.Command.payload.VTX.pitmode_switch = 15;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.Command.payload.VTX.PitMode, 1);
    assert_int_equal(rx.Command.payload.VTX.pitmode_control, 3);
    assert_int_equal(rx.Command.payload.VTX.pitmode_switch, 15);
}
#endif

// 0x09 LED

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_led_all(void** state) {
    (void)state;
    /* SET_TO_DEFAULT */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[1] = {CRSF_CMD_LED_SET_TO_DEFAULT};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = CRSF_CMD_LED_SET_TO_DEFAULT;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* OVERRIDE_COLOR H=300,S=100,V=200 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[4];
        uint32_t v = ((uint32_t)(300 & 0x1FF) << 15) | ((uint32_t)(100 & 0x7F) << 8) | 200;
        p[0] = CRSF_CMD_LED_OVERRIDE_COLOR;
        p[1] = (uint8_t)(v >> 16);
        p[2] = (uint8_t)(v >> 8);
        p[3] = (uint8_t)v;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = CRSF_CMD_LED_OVERRIDE_COLOR;
        crsf.Command.payload.LED.overrideColor.H = 300;
        crsf.Command.payload.LED.overrideColor.S = 100;
        crsf.Command.payload.LED.overrideColor.V = 200;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 4, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* OVERRIDE_SHIFT 333ms, H=511,S=127,V=255 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[6];
        uint32_t v = ((uint32_t)511 << 15) | ((uint32_t)127 << 8) | 255;
        p[0] = CRSF_CMD_LED_OVERRIDE_SHIFT;
        p[1] = (uint8_t)(333 >> 8);
        p[2] = (uint8_t)333;
        p[3] = (uint8_t)(v >> 16);
        p[4] = (uint8_t)(v >> 8);
        p[5] = (uint8_t)v;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = CRSF_CMD_LED_OVERRIDE_SHIFT;
        crsf.Command.payload.LED.overrideShift.interval_ms = 333;
        crsf.Command.payload.LED.overrideShift.H = 511;
        crsf.Command.payload.LED.overrideShift.S = 127;
        crsf.Command.payload.LED.overrideShift.V = 255;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 6, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* OVERRIDE_PULSE 250ms + HSV pairs */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[9];
        uint32_t a = ((uint32_t)1 << 15) | ((uint32_t)2 << 8) | 3, z = ((uint32_t)4 << 15) | ((uint32_t)5 << 8) | 6;
        p[0] = CRSF_CMD_LED_OVERRIDE_PULSE;
        p[1] = (uint8_t)(250 >> 8);
        p[2] = (uint8_t)250;
        p[3] = (uint8_t)(a >> 16);
        p[4] = (uint8_t)(a >> 8);
        p[5] = (uint8_t)a;
        p[6] = (uint8_t)(z >> 16);
        p[7] = (uint8_t)(z >> 8);
        p[8] = (uint8_t)z;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = CRSF_CMD_LED_OVERRIDE_PULSE;
        crsf.Command.payload.LED.overridePulse.duration_ms = 250;
        crsf.Command.payload.LED.overridePulse.H_start = 1;
        crsf.Command.payload.LED.overridePulse.S_start = 2;
        crsf.Command.payload.LED.overridePulse.V_start = 3;
        crsf.Command.payload.LED.overridePulse.H_stop = 4;
        crsf.Command.payload.LED.overridePulse.S_stop = 5;
        crsf.Command.payload.LED.overridePulse.V_stop = 6;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 9, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* OVERRIDE_BLINK 1200ms + HSV pairs */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[9];
        uint32_t a = ((uint32_t)100 << 15) | ((uint32_t)40 << 8) | 10, z = ((uint32_t)255 << 15) | ((uint32_t)100 << 8) | 200;
        p[0] = CRSF_CMD_LED_OVERRIDE_BLINK;
        p[1] = (uint8_t)(1200 >> 8);
        p[2] = (uint8_t)1200;
        p[3] = (uint8_t)(a >> 16);
        p[4] = (uint8_t)(a >> 8);
        p[5] = (uint8_t)a;
        p[6] = (uint8_t)(z >> 16);
        p[7] = (uint8_t)(z >> 8);
        p[8] = (uint8_t)z;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = CRSF_CMD_LED_OVERRIDE_BLINK;
        crsf.Command.payload.LED.overrideBlink.interval_ms = 1200;
        crsf.Command.payload.LED.overrideBlink.H_start = 100;
        crsf.Command.payload.LED.overrideBlink.S_start = 40;
        crsf.Command.payload.LED.overrideBlink.V_start = 10;
        crsf.Command.payload.LED.overrideBlink.H_stop = 255;
        crsf.Command.payload.LED.overrideBlink.S_stop = 100;
        crsf.Command.payload.LED.overrideBlink.V_stop = 200;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 9, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_LED;
        crsf.Command.payload.LED.subCommand = (CRSF_CommandLED_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_led_all(void** state) {
    (void)state;
    /* COLOR */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[4];
        uint32_t v = ((uint32_t)321 << 15) | ((uint32_t)55 << 8) | 123;
        CRSF_FrameType_t frameType = 0;
        p[0] = CRSF_CMD_LED_OVERRIDE_COLOR;
        p[1] = (uint8_t)(v >> 16);
        p[2] = (uint8_t)(v >> 8);
        p[3] = (uint8_t)v;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 4, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.LED.overrideColor.H, 321);
        assert_int_equal(crsf.Command.payload.LED.overrideColor.S, 55);
        assert_int_equal(crsf.Command.payload.LED.overrideColor.V, 123);
    }
    /* SHIFT */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[6];
        uint32_t v = ((uint32_t)100 << 15) | ((uint32_t)20 << 8) | 5;
        CRSF_FrameType_t frameType = 0;
        p[0] = CRSF_CMD_LED_OVERRIDE_SHIFT;
        p[1] = (uint8_t)(200 >> 8);
        p[2] = (uint8_t)200;
        p[3] = (uint8_t)(v >> 16);
        p[4] = (uint8_t)(v >> 8);
        p[5] = (uint8_t)v;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 6, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.LED.overrideShift.interval_ms, 200);
        assert_int_equal(crsf.Command.payload.LED.overrideShift.H, 100);
        assert_int_equal(crsf.Command.payload.LED.overrideShift.S, 20);
        assert_int_equal(crsf.Command.payload.LED.overrideShift.V, 5);
    }
    /* BLINK */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[9];
        uint32_t a = ((uint32_t)100 << 15) | ((uint32_t)40 << 8) | 10, z = ((uint32_t)255 << 15) | ((uint32_t)100 << 8) | 200;
        CRSF_FrameType_t frameType = 0;
        p[0] = CRSF_CMD_LED_OVERRIDE_BLINK;
        p[1] = (uint8_t)(1200 >> 8);
        p[2] = (uint8_t)1200;
        p[3] = (uint8_t)(a >> 16);
        p[4] = (uint8_t)(a >> 8);
        p[5] = (uint8_t)a;
        p[6] = (uint8_t)(z >> 16);
        p[7] = (uint8_t)(z >> 8);
        p[8] = (uint8_t)z;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 9, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.LED.overrideBlink.interval_ms, 1200);
    }
    /* DEFAULT */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.LED.subCommand, 0x7E);
    }
}

static void test_process_cmd_led_invalid_len(void** state) {
    (void)state;
    /* general */
    {
        CRSF_t crsf;
        CRSF_FrameType_t frameType = 0;
        uint8_t frame[48], frameLength = 0;

        /* Command ID = LED, but zero - byte LED payload */
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, NULL, 0, frame, &frameLength);

        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* override color */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_LED_OVERRIDE_COLOR, 0xAA};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* override pulse */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[4] = {CRSF_CMD_LED_OVERRIDE_PULSE, 0x00, 0xF0, 0xAA};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 4, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* override blink */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[4] = {CRSF_CMD_LED_OVERRIDE_BLINK, 0x00, 0x10, 0xAA};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 4, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* override shift */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[3] = {CRSF_CMD_LED_OVERRIDE_SHIFT, 0x01, 0x02};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_LED, p, 3, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_led(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_LED;
    tx.Command.payload.LED.subCommand = CRSF_CMD_LED_OVERRIDE_PULSE;
    tx.Command.payload.LED.overridePulse.duration_ms = 250;
    tx.Command.payload.LED.overridePulse.H_start = 1;
    tx.Command.payload.LED.overridePulse.S_start = 2;
    tx.Command.payload.LED.overridePulse.V_start = 3;
    tx.Command.payload.LED.overridePulse.H_stop = 4;
    tx.Command.payload.LED.overridePulse.S_stop = 5;
    tx.Command.payload.LED.overridePulse.V_stop = 6;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.Command.payload.LED.overridePulse.duration_ms, 250);
}
#endif

// 0x0A GENERAL

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_general_all(void** state) {
    (void)state;
    /* proposal port=2, 921600 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0,
                                 p[6] = {CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL, 2, (uint8_t)(921600 >> 24), (uint8_t)(921600 >> 16), (uint8_t)(921600 >> 8), (uint8_t)921600};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_GENERAL;
        crsf.Command.payload.general.subCommand = CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL;
        crsf.Command.payload.general.protocolSpeedProposal.port_id = 2;
        crsf.Command.payload.general.protocolSpeedProposal.proposed_baudrate = 921600U;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 6, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* response port=1 accept=1 */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[3] = {CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE, 1, 1};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_GENERAL;
        crsf.Command.payload.general.subCommand = CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE;
        crsf.Command.payload.general.protocolSpeedResponse.port_id = 1;
        crsf.Command.payload.general.protocolSpeedResponse.response = 1;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 3, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_GENERAL;
        crsf.Command.payload.general.subCommand = (CRSF_CommandGen_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_general_all(void** state) {
    (void)state;
    /* proposal */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[6];
        CRSF_FrameType_t frameType = 0;
        uint32_t baud = 115200;
        p[0] = CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL;
        p[1] = 9;
        p[2] = (uint8_t)(baud >> 24);
        p[3] = (uint8_t)(baud >> 16);
        p[4] = (uint8_t)(baud >> 8);
        p[5] = (uint8_t)baud;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 6, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.general.protocolSpeedProposal.port_id, 9);
        assert_int_equal(crsf.Command.payload.general.protocolSpeedProposal.proposed_baudrate, baud);
    }

    /* response */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[128], goldenLength = 0, p[3] = {CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE, 3, 0};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 3, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.general.protocolSpeedResponse.port_id, 3);
        assert_int_equal(crsf.Command.payload.general.protocolSpeedResponse.response, 0);
    }
    /* default */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.general.subCommand, 0x7E);
    }
}

static void test_process_cmd_general_invalid_len(void** state) {
    (void)state;
    /* general */
    {
        CRSF_t crsf;
        CRSF_FrameType_t frameType = 0;
        uint8_t frame[32], frameLength = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, NULL, 0, frame,
                                    &frameLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* proposal */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL, 2};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* response */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_GENERAL, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
}

#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_general_all(void** state) {
    (void)state;
    /* proposal */
    {
        CRSF_t tx, rx;
        uint8_t builtFrame[128], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_GENERAL;
        tx.Command.payload.general.subCommand = CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL;
        tx.Command.payload.general.protocolSpeedProposal.port_id = 4;
        tx.Command.payload.general.protocolSpeedProposal.proposed_baudrate = 230400U;
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(rx.Command.payload.general.protocolSpeedProposal.port_id, 4);
        assert_int_equal(rx.Command.payload.general.protocolSpeedProposal.proposed_baudrate, 230400U);
    }
    /* response */
    {
        CRSF_t tx, rx;
        uint8_t builtFrame[128], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_GENERAL;
        tx.Command.payload.general.subCommand = CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE;
        tx.Command.payload.general.protocolSpeedResponse.port_id = 5;
        tx.Command.payload.general.protocolSpeedResponse.response = 1;
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(rx.Command.payload.general.protocolSpeedResponse.port_id, 5);
        assert_int_equal(rx.Command.payload.general.protocolSpeedResponse.response, 1);
    }
}
#endif

// 0x10 CROSSFIRE

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_cf_all(void** state) {
    (void)state;
    /* SET_BIND_ID(6b) */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128], frameLength = 0, goldenFrame[128], goldenLength = 0, p[7];
        uint8_t id[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0x00, 0x01};
        p[0] = CRSF_CMD_CF_SET_BIND_ID;
        memcpy(&p[1], id, 6);
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
        crsf.Command.payload.crossfire.subCommand = CRSF_CMD_CF_SET_BIND_ID;
        crsf.Command.payload.crossfire.setBindId.len = 6;
        memcpy(crsf.Command.payload.crossfire.setBindId.bytes, id, 6);
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 7, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* MODEL_SELECTION */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_CF_MODEL_SELECTION, 3};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
        crsf.Command.payload.crossfire.subCommand = CRSF_CMD_CF_MODEL_SELECTION;
        crsf.Command.payload.crossfire.Model_Number = 3;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 2, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
        crsf.Command.payload.crossfire.subCommand = (CRSF_CommandCF_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* SET_BIND_ID longer than setBindId.bytes */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
        crsf.Command.payload.crossfire.subCommand = CRSF_CMD_CF_SET_BIND_ID;
        crsf.Command.payload.crossfire.setBindId.len = 200U;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* sub-commands without payload: enable/disable RX telemetry, factory reset, reset to factory firmware */
    for (uint8_t sub = CRSF_CMD_CF_ENABLE_RX_TELEMETRY; sub <= CRSF_CMD_CF_RESET_TO_FACTORY_FIRMWARE; sub++) {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
        crsf.Command.payload.crossfire.subCommand = (CRSF_CommandCF_subCMD_t)sub;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, &sub, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_cf_all(void** state) {
    (void)state;
    /* bind len=4 */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[5] = {CRSF_CMD_CF_SET_BIND_ID, 1, 2, 3, 4};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 5, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.crossfire.setBindId.len, 4);
        assert_memory_equal(crsf.Command.payload.crossfire.setBindId.bytes, p + 1, 4);
    }
    /* model selection */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_CF_MODEL_SELECTION, 9};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.crossfire.Model_Number, 9);
    }
    /* default */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.crossfire.subCommand, 0x7E);
    }
    /* sub-commands without payload: enable/disable RX telemetry, factory reset, reset to factory firmware */
    for (uint8_t sub = CRSF_CMD_CF_ENABLE_RX_TELEMETRY; sub <= CRSF_CMD_CF_RESET_TO_FACTORY_FIRMWARE; sub++) {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0;
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, &sub, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.crossfire.subCommand, sub);
    }
}

static void test_process_cmd_cf_invalid_len(void** state) {
    (void)state;
    /* general */
    {
        uint8_t frame[32], frameLength = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, NULL, 0, frame,
                                    &frameLength);
        CRSF_t crsf;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* model */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_CF_MODEL_SELECTION};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
#if CRSF_MAX_COMMAND_PAYLOAD < 56
    /* bind ID longer than setBindId.bytes */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[64], goldenLength = 0, p[41] = {CRSF_CMD_CF_SET_BIND_ID};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_CROSSFIRE, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
#endif
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_cf(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_CROSSFIRE;
    tx.Command.payload.crossfire.subCommand = CRSF_CMD_CF_CURRENT_MODEL_REPLY;
    tx.Command.payload.crossfire.Model_Number = 11;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_int_equal(rx.Command.payload.crossfire.Model_Number, 11);
}
#endif

// 0x20 FLOW CONTROL

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_rcwifi_all(void** state) {
    (void)state;
    /* spec examples: dest = TX module, origin = WiFi receiver */
    const uint8_t enable[] = {0xC8, 0x07, 0x32, 0xEE, 0x13, 0x13, 0x01, 0x66, 0x06};
    const uint8_t disable[] = {0xC8, 0x07, 0x32, 0xEE, 0x13, 0x13, 0x02, 0x12, 0x8E};
    CRSF_t crsf;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_init(&crsf);
    crsf.Command.dest_address = CRSF_ADDRESS_CRSF_TRANSMITTER;
    crsf.Command.origin_address = CRSF_ADDRESS_WIFI_RECEIVER;
    crsf.Command.Command_ID = CRSF_CMDID_RC_OVER_WIFI;
    crsf.Command.payload.rcOverWiFi.subCommand = CRSF_CMD_RCWIFI_ENABLE;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(enable));
    assert_memory_equal(builtFrame, enable, sizeof(enable));
    crsf.Command.payload.rcOverWiFi.subCommand = CRSF_CMD_RCWIFI_DISABLE;
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    assert_int_equal(frameLength, sizeof(disable));
    assert_memory_equal(builtFrame, disable, sizeof(disable));
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_rcwifi_all(void** state) {
    (void)state;
    const uint8_t enable[] = {0xC8, 0x07, 0x32, 0xEE, 0x13, 0x13, 0x01, 0x66, 0x06};
    const uint8_t disable[] = {0xC8, 0x07, 0x32, 0xEE, 0x13, 0x13, 0x02, 0x12, 0x8E};
    CRSF_t crsf;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, enable, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.Command.Command_ID, CRSF_CMDID_RC_OVER_WIFI);
    assert_int_equal(crsf.Command.origin_address, CRSF_ADDRESS_WIFI_RECEIVER);
    assert_int_equal(crsf.Command.payload.rcOverWiFi.subCommand, CRSF_CMD_RCWIFI_ENABLE);
    assert_true(CRSF_processFrame(&crsf, disable, &frameType) == CRSF_SUCCESS);
    assert_int_equal(crsf.Command.payload.rcOverWiFi.subCommand, CRSF_CMD_RCWIFI_DISABLE);
}

static void test_process_cmd_rcwifi_invalid_len(void** state) {
    (void)state;
    uint8_t frame[32], frameLength = 0;
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_RC_OVER_WIFI, NULL, 0, frame,
                                &frameLength);
    CRSF_t crsf;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&crsf);
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
}
#endif

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_flow_all(void** state) {
    (void)state;
    /* subscribe GPS 250ms */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[4] = {CRSF_CMD_FLOW_SUBSCRIBE, CRSF_FRAMETYPE_GPS, 0x00, 0xFA};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_FLOW_CTRL;
        crsf.Command.payload.flow.subCommand = CRSF_CMD_FLOW_SUBSCRIBE;
        crsf.Command.payload.flow.Frame_type = CRSF_FRAMETYPE_GPS;
        crsf.Command.payload.flow.Max_interval_time_ms = 250;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 4, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* unsubscribe VOLTAGES */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_FLOW_UNSUBSCRIBE, CRSF_FRAMETYPE_VOLTAGES};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_FLOW_CTRL;
        crsf.Command.payload.flow.subCommand = CRSF_CMD_FLOW_UNSUBSCRIBE;
        crsf.Command.payload.flow.Frame_type = CRSF_FRAMETYPE_VOLTAGES;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 2, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_FLOW_CTRL;
        crsf.Command.payload.flow.subCommand = (CRSF_CommandFlow_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_flow_all(void** state) {
    (void)state;
    /* SUBSCRIBE RPM 1024ms */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[4] = {CRSF_CMD_FLOW_SUBSCRIBE, CRSF_FRAMETYPE_RPM, 0x04, 0x00};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 4, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.flow.Frame_type == CRSF_FRAMETYPE_RPM);
        assert_int_equal(crsf.Command.payload.flow.Max_interval_time_ms, 1024);
    }
    /* UNSUBSCRIBE HEARTBEAT */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_FLOW_UNSUBSCRIBE, CRSF_FRAMETYPE_HEARTBEAT};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_true(crsf.Command.payload.flow.Frame_type == CRSF_FRAMETYPE_HEARTBEAT);
    }
    /* default */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.flow.subCommand, 0x7E);
    }
}

static void test_process_cmd_flow_invalid_len(void** state) {
    (void)state;
    /* general */ {
        uint8_t frame[32], frameLength = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, NULL, 0, frame,
                                    &frameLength);
        CRSF_t crsf;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* subscribe */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_FLOW_SUBSCRIBE, CRSF_FRAMETYPE_GPS};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* unsubscribe */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_FLOW_UNSUBSCRIBE};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_FLOW_CTRL, p, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_flow(void** state) {
    (void)state;
    CRSF_t tx, rx;
    uint8_t builtFrame[64], frameLength = 0;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&tx);
    tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    tx.Command.Command_ID = CRSF_CMDID_FLOW_CTRL;
    tx.Command.payload.flow.subCommand = CRSF_CMD_FLOW_SUBSCRIBE;
    tx.Command.payload.flow.Frame_type = CRSF_FRAMETYPE_ATTITUDE;
    tx.Command.payload.flow.Max_interval_time_ms = 500;
    assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
    CRSF_init(&rx);
    assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
    assert_true(rx.Command.payload.flow.Frame_type == CRSF_FRAMETYPE_ATTITUDE);
    assert_int_equal(rx.Command.payload.flow.Max_interval_time_ms, 500);
}
#endif

// 0x22 SCREEN

#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_screen_all(void** state) {
    (void)state;
    /* 1) minimal popup(no optionals) */
    {
        CRSF_t crsf;
        uint8_t builtFrame[160], frameLength = 0, goldenFrame[160], goldenLength = 0, tmp[128], *p = tmp;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "H", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "I", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 7;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.present = 0;
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 0;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        *p++ = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        p = put_cstr(p, "H");
        p = put_cstr(p, "I");
        *p++ = 7;
        *p++ = 1;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, tmp, (uint8_t)(p - tmp),
                                    goldenFrame, &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* 2) minimal + add_data only */
    {
        CRSF_t crsf;
        uint8_t builtFrame[160], frameLength = 0, goldenFrame[160], goldenLength = 0, tmp[128], *p = tmp;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "T", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "I", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 10;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 0;
        crsf.Command.payload.screen.popupMessageStart.add_data.present = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText, "S", sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText));
        crsf.Command.payload.screen.popupMessageStart.add_data.value = 3;
        crsf.Command.payload.screen.popupMessageStart.add_data.minValue = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.maxValue = 9;
        crsf.Command.payload.screen.popupMessageStart.add_data.defaultValue = 5;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.unit, "u", sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.unit));
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 0;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        *p++ = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        p = put_cstr(p, "T");
        p = put_cstr(p, "I");
        *p++ = 10;
        *p++ = 0;
        p = put_cstr(p, "S");
        *p++ = 3;
        *p++ = 1;
        *p++ = 9;
        *p++ = 5;
        p = put_cstr(p, "u");
        assert_true((p - tmp) <= 32);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, tmp, (uint8_t)(p - tmp),
                                    goldenFrame, &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* 3) possible_values only */
    {
        CRSF_t crsf;
        uint8_t builtFrame[160], frameLength = 0, goldenFrame[160], goldenLength = 0, tmp[128], *p = tmp;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "H2", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "I2", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 2;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.present = 0;
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.possible_values, "A;B", sizeof(crsf.Command.payload.screen.popupMessageStart.possible_values));
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        *p++ = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        p = put_cstr(p, "H2");
        p = put_cstr(p, "I2");
        *p++ = 2;
        *p++ = 1;
        *p++ = 0; /* empty add_data (spec: single NUL) before possible_values */
        p = put_cstr(p, "A;B");
        assert_true((p - tmp) <= 32);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, tmp, (uint8_t)(p - tmp),
                                    goldenFrame, &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* 4) maximal(both optionals) */
    {
        CRSF_t crsf;
        uint8_t builtFrame[160], frameLength = 0, goldenFrame[160], goldenLength = 0, tmp[128], *p = tmp;
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "H", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "I", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 60;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.present = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText, "S", sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText));
        crsf.Command.payload.screen.popupMessageStart.add_data.value = 5;
        crsf.Command.payload.screen.popupMessageStart.add_data.minValue = 0;
        crsf.Command.payload.screen.popupMessageStart.add_data.maxValue = 9;
        crsf.Command.payload.screen.popupMessageStart.add_data.defaultValue = 2;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.unit, "u", sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.unit));
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.possible_values, "A;B", sizeof(crsf.Command.payload.screen.popupMessageStart.possible_values));
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        *p++ = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        p = put_cstr(p, "H");
        p = put_cstr(p, "I");
        *p++ = 60;
        *p++ = 1;
        p = put_cstr(p, "S");
        *p++ = 5;
        *p++ = 0;
        *p++ = 9;
        *p++ = 2;
        p = put_cstr(p, "u");
        p = put_cstr(p, "A;B");
        assert_true((p - tmp) <= 32);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, tmp, (uint8_t)(p - tmp),
                                    goldenFrame, &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* 5) SELECTION_RETURN(build) — missing earlier */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[3] = {CRSF_CMD_SCREEN_SELECTION_RETURN, 7, 1};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_SELECTION_RETURN;
        crsf.Command.payload.screen.selectionReturn.value = 7;
        crsf.Command.payload.screen.selectionReturn.response = 1;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, 3, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
    /* 6) default subcmd */
    {
        CRSF_t crsf;
        uint8_t builtFrame[64], frameLength = 0, goldenFrame[48], goldenLength = 0, p[1] = {0x7E};
        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = (CRSF_CommandScreen_subCMD_t)0x7E;
        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, 1, goldenFrame,
                                    &goldenLength);
        assert_int_equal(frameLength, goldenLength);
        assert_memory_equal(builtFrame, goldenFrame, frameLength);
    }
}

static void test_build_cmd_screen_overflow_invalid_len(void** state) {
    (void)state;
    /* info */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128];
        uint8_t frameLength = 0;
        char longInfo[20];
        memset(longInfo, 'I', 19);
        longInfo[19] = '\0';

        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "HHHHHHHHHHH", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, longInfo, sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 7;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.present = 0;
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 0;

        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        assert_uint_in_range(frameLength, 0, CRSF_MAX_COMMAND_PAYLOAD + 8U);
    }
    /* additional data */

    {
        CRSF_t crsf;
        uint8_t builtFrame[128];
        uint8_t frameLength = 0;

        char sel[20];
        memset(sel, 'S', 19);
        sel[19] = '\0'; /* A=19 */
        char unit[5];
        memset(unit, 'u', 4);
        unit[4] = '\0'; /* B=5 (20 + 5=25) */

        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;

        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "H", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "I", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 10;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 0;

        crsf.Command.payload.screen.popupMessageStart.add_data.present = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText, sel, sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText));
        crsf.Command.payload.screen.popupMessageStart.add_data.value = 3;
        crsf.Command.payload.screen.popupMessageStart.add_data.minValue = 1;
        crsf.Command.payload.screen.popupMessageStart.add_data.maxValue = 9;
        crsf.Command.payload.screen.popupMessageStart.add_data.defaultValue = 5;
        strncpy(crsf.Command.payload.screen.popupMessageStart.add_data.unit, unit, sizeof(crsf.Command.payload.screen.popupMessageStart.add_data.unit));

        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 0;

        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        assert_uint_in_range(frameLength, 0, CRSF_MAX_COMMAND_PAYLOAD + 8U);
    }

    /* possible values */
    {
        CRSF_t crsf;
        uint8_t builtFrame[128];
        uint8_t frameLength = 0;

        char pv[20];
        memset(pv, 'A', 19);
        pv[19] = '\0';

        CRSF_init(&crsf);
        crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        crsf.Command.Command_ID = CRSF_CMDID_SCREEN;
        crsf.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;

        strncpy(crsf.Command.payload.screen.popupMessageStart.Header, "HHHH", sizeof(crsf.Command.payload.screen.popupMessageStart.Header));
        strncpy(crsf.Command.payload.screen.popupMessageStart.Info_message, "IIII", sizeof(crsf.Command.payload.screen.popupMessageStart.Info_message));
        crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval = 60;
        crsf.Command.payload.screen.popupMessageStart.Close_button_option = 1;

        crsf.Command.payload.screen.popupMessageStart.add_data.present = 0;
        crsf.Command.payload.screen.popupMessageStart.has_possible_values = 1;
        strncpy(crsf.Command.payload.screen.popupMessageStart.possible_values, pv, sizeof(crsf.Command.payload.screen.popupMessageStart.possible_values));

        assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        assert_uint_in_range(frameLength, 0, CRSF_MAX_COMMAND_PAYLOAD + 8U);
    }
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_screen_all(void** state) {
    (void)state;
    /* minimal popup */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[160], goldenLength = 0, tmp[128], *p = tmp;
        CRSF_FrameType_t frameType = 0;
        *p++ = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        p = put_cstr(p, "H");
        p = put_cstr(p, "I");
        *p++ = 7;
        *p++ = 1;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, tmp, (uint8_t)(p - tmp),
                                    goldenFrame, &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.Header, "H");
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.Info_message, "I");
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval, 7);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.Close_button_option, 1);
    }
    /* selection return */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p2[3] = {CRSF_CMD_SCREEN_SELECTION_RETURN, 7, 1};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p2, 3, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.screen.selectionReturn.value, 7);
        assert_int_equal(crsf.Command.payload.screen.selectionReturn.response, 1);
    }

    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p3[1] = {0x7E};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p3, 1, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal((uint8_t)crsf.Command.payload.screen.subCommand, 0x7E);
    }
    /* pop-up start with the mandatory fields only */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[] = {CRSF_CMD_SCREEN_POPUP_MESSAGE_START, 'H', 0, 'I', 0, 5, 1};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.Header, "H");
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.Info_message, "I");
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.Max_timeout_interval, 5);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.add_data.present, 0);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.has_possible_values, 0);
    }
    /* empty add_data (single NUL) followed by possible values */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[] = {CRSF_CMD_SCREEN_POPUP_MESSAGE_START, 'H', 0, 'I', 0, 10, 1, 0, 'Y', 'e', 's', ';', 'N', 'o', 0};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.add_data.present, 0);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.has_possible_values, 1);
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.possible_values, "Yes;No");
    }
    /* add_data followed by possible values */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[] = {CRSF_CMD_SCREEN_POPUP_MESSAGE_START, 'H', 0, 'I', 0, 10, 1, 'S', 0, 5, 0, 9, 4, '%', 0, 'a', ';', 'b', 0};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_SUCCESS);
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.add_data.present, 1);
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.add_data.selectionText, "S");
        assert_int_equal(crsf.Command.payload.screen.popupMessageStart.add_data.maxValue, 9);
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.add_data.unit, "%");
        assert_string_equal(crsf.Command.payload.screen.popupMessageStart.possible_values, "a;b");
    }
}

static void test_process_cmd_screen_invalid_len(void** state) {
    (void)state;
    /* general */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0;
        CRSF_FrameType_t frameType = 0;
        /* requires at least 1 byte subcmd */
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, NULL, 0, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* selection return */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[2] = {CRSF_CMD_SCREEN_SELECTION_RETURN, 9};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, 2, goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* pop-up start without room for its mandatory fields */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[1] = {CRSF_CMD_SCREEN_POPUP_MESSAGE_START};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
    /* non-empty selectionText without the fields that follow it */
    {
        CRSF_t crsf;
        uint8_t goldenFrame[48], goldenLength = 0, p[] = {CRSF_CMD_SCREEN_POPUP_MESSAGE_START, 'H', 0, 'I', 0, 10, 1, 'S', 0, 5, 0};
        CRSF_FrameType_t frameType = 0;
        test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_SCREEN, p, sizeof(p), goldenFrame,
                                    &goldenLength);
        CRSF_init(&crsf);
        assert_true(CRSF_processFrame(&crsf, goldenFrame, &frameType) == CRSF_ERROR_TYPE_LENGTH);
    }
}
#endif

#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
static void test_roundtrip_cmd_screen(void** state) {
    (void)state;
    /* popup message */
    {
        CRSF_t tx, rx;
        uint8_t builtFrame[64], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_SCREEN;
        tx.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_POPUP_MESSAGE_START;
        strncpy(tx.Command.payload.screen.popupMessageStart.Header, "Head", sizeof(tx.Command.payload.screen.popupMessageStart.Header));
        strncpy(tx.Command.payload.screen.popupMessageStart.Info_message, "Info", sizeof(tx.Command.payload.screen.popupMessageStart.Info_message));
        tx.Command.payload.screen.popupMessageStart.Max_timeout_interval = 10;
        tx.Command.payload.screen.popupMessageStart.Close_button_option = 1;
        tx.Command.payload.screen.popupMessageStart.add_data.present = 1;
        tx.Command.payload.screen.popupMessageStart.add_data.value = 5;
        tx.Command.payload.screen.popupMessageStart.add_data.maxValue = 7;
        tx.Command.payload.screen.popupMessageStart.add_data.minValue = 2;
        tx.Command.payload.screen.popupMessageStart.add_data.defaultValue = 3;
        strncpy(tx.Command.payload.screen.popupMessageStart.add_data.selectionText, "Pow", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.selectionText));
        strncpy(tx.Command.payload.screen.popupMessageStart.add_data.unit, "W", sizeof(tx.Command.payload.screen.popupMessageStart.add_data.unit));
        tx.Command.payload.screen.popupMessageStart.has_possible_values = 1;
        strncpy(tx.Command.payload.screen.popupMessageStart.possible_values, "3;5", sizeof(tx.Command.payload.screen.popupMessageStart.possible_values));
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
        assert_true(rx.Command.payload.screen.subCommand == CRSF_CMD_SCREEN_POPUP_MESSAGE_START);
        assert_string_equal(rx.Command.payload.screen.popupMessageStart.Header, "Head");
        assert_string_equal(rx.Command.payload.screen.popupMessageStart.Info_message, "Info");
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.Max_timeout_interval, 10);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.Close_button_option, 1);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.present, 1);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.value, 5);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.maxValue, 7);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.minValue, 2);
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.add_data.defaultValue, 3);
        assert_string_equal(rx.Command.payload.screen.popupMessageStart.add_data.selectionText, "Pow");
        assert_string_equal(rx.Command.payload.screen.popupMessageStart.add_data.unit, "W");
        assert_int_equal(rx.Command.payload.screen.popupMessageStart.has_possible_values, 1);
        assert_string_equal(rx.Command.payload.screen.popupMessageStart.possible_values, "3;5");
    }
    /* selection return */
    {
        CRSF_t tx, rx;
        uint8_t builtFrame[64], frameLength = 0;
        CRSF_FrameType_t frameType = 0;
        CRSF_init(&tx);
        tx.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
        tx.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
        tx.Command.Command_ID = CRSF_CMDID_SCREEN;
        tx.Command.payload.screen.subCommand = CRSF_CMD_SCREEN_SELECTION_RETURN;
        tx.Command.payload.screen.selectionReturn.value = 5;
        tx.Command.payload.screen.selectionReturn.response = 1;
        assert_true(CRSF_buildFrame(&tx, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, builtFrame, &frameLength) == CRSF_SUCCESS);
        CRSF_init(&rx);
        assert_true(CRSF_processFrame(&rx, builtFrame, &frameType) == CRSF_SUCCESS);
        assert_true(rx.Command.payload.screen.subCommand == CRSF_CMD_SCREEN_SELECTION_RETURN);
        assert_int_equal(rx.Command.payload.screen.selectionReturn.value, 5);
        assert_int_equal(rx.Command.payload.screen.selectionReturn.response, 1);
    }
}
#endif

// INVALID CMD ID
#if defined(CRSF_CONFIG_TX)
static void test_build_cmd_invalid_cmd_id(void** state) {
    (void)state;
    CRSF_t crsf;
    uint8_t frame[128], frameLength = 0;
    CRSF_init(&crsf);
    crsf.Command.dest_address = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    crsf.Command.origin_address = CRSF_ADDRESS_RADIO_TRANSMITTER;
    crsf.Command.Command_ID = CRSF_CMDID_RESERVED_12; /* not implemented by encoder -> default case */
                                                      /* Should fail while building payload; CRSF_buildFrame returns CRSF_ERROR_INVALID_FRAME */
    assert_true(CRSF_buildFrame(&crsf, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_COMMAND, 0, frame, &frameLength) == CRSF_ERROR_INVALID_FRAME);
}
#endif

#if defined(CRSF_CONFIG_RX)
static void test_process_cmd_invalid_cmd_id(void** state) {
    (void)state;
    uint8_t frame[32], frameLength = 0;
    /* Use an unknown Command_ID(e.g., 0x7E) to drive the decoder’s default: path */
    test_build_golden_CMD_frame(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_CMDID_RESERVED_12, NULL, 0, frame,
                                &frameLength);
    CRSF_t crsf;
    CRSF_FrameType_t frameType = 0;
    CRSF_init(&crsf);
    /* Decoder default falls through and returns OK */
    assert_true(CRSF_processFrame(&crsf, frame, &frameType) == CRSF_SUCCESS);
    assert_true(frameType == CRSF_FRAMETYPE_COMMAND);
}
#endif /* RX */
#endif /* CRSF_ENABLE_COMMAND */

/* ============================================================================
 * MAIN TEST RUNNER
 * ============================================================================ */

int main(void) {
    const struct CMUnitTest tests[] = {
        /* Initialization */
        cmocka_unit_test(test_init_null),
        cmocka_unit_test(test_init_defaults_and_clear),
#if CRSF_ENABLE_FRESHNESS_CHECK
        cmocka_unit_test(test_timestamp_callback_setting),
#endif

        /* Basic Tests */
        cmocka_unit_test(test_build_null_ptrs),
        cmocka_unit_test(test_process_null_ptrs),
#if CRSF_ENABLE_ADDRESS_VALIDATION
        cmocka_unit_test(test_all_valid_addresses),
        cmocka_unit_test(test_build_invalid_address),
        cmocka_unit_test(test_process_invalid_address),
        cmocka_unit_test(test_address_validation_repeater_nat),
#endif
        cmocka_unit_test(test_build_invalid_frame),
        cmocka_unit_test(test_process_invalid_frame),
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_valid_lengths),
#endif
        cmocka_unit_test(test_process_wrong_length),
        cmocka_unit_test(test_process_wrong_CRC),

#if CRSF_ENABLE_STATS
        /* Statistics Tests */
        cmocka_unit_test(test_stats_getter_and_reset),
        cmocka_unit_test(test_stats_null_arguments),
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_stats_comprehensive_counting),
#endif
#endif

#if CRSF_ENABLE_FRESHNESS_CHECK
        /* Freshness Tests */
        cmocka_unit_test(test_freshness_basic_functionality),
        cmocka_unit_test(test_freshness_invalid_arguments),
        cmocka_unit_test(test_freshness_edge_cases),
#endif

    /* Frame Tests (grouped per frame: build -> process -> roundtrip) */
    /* 0x02 GPS */
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_gps),
#endif
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_gps),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS
        cmocka_unit_test(test_roundtrip_gps),
#endif
    /* 0x03 GPS_TIME */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS_TIME
        cmocka_unit_test(test_roundtrip_gps_time),
#endif
    /* 0x06 GPS_EXTENDED */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_GPS_EXTENDED
        cmocka_unit_test(test_roundtrip_gps_extended),
#endif
    /* 0x07 VARIO */
#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_vario),
#endif
#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_vario),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VARIO
        cmocka_unit_test(test_roundtrip_vario),
#endif
    /* 0x08 BATTERY_SENSOR */
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_battery),
#endif
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_battery),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_BATTERY_SENSOR
        cmocka_unit_test(test_roundtrip_battery_sensor),
#endif
    /* 0x09 BAROALT_VSPEED */
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_baro),
#endif
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_baro),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_BAROALT_VSPEED
        cmocka_unit_test(test_roundtrip_baroalt_vspeed),
#if CRSF_USE_BAROALT_LUT
        cmocka_unit_test(test_baroalt_lut_edge_cases),
#endif
#endif
    /* 0x0A AIRSPEED */
#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_airspeed),
#endif
#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_airspeed),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_AIRSPEED
        cmocka_unit_test(test_roundtrip_airspeed),
#endif
    /* 0x0B HEARTBEAT */
#if CRSF_TEL_ENABLE_HEARTBEAT
        cmocka_unit_test(test_build_heartbeat),
        cmocka_unit_test(test_process_heartbeat),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_HEARTBEAT
        cmocka_unit_test(test_roundtrip_heartbeat),
#endif
    /* 0x0C RPM */
#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_rpm),
#endif
#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_rpm),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_RPM
        cmocka_unit_test(test_roundtrip_rpm),
        cmocka_unit_test(test_roundtrip_rpm_single_motor),
        cmocka_unit_test(test_roundtrip_rpm_zero_values),
#endif
    /* 0x0D TEMPERATURE */
#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_temp),
#endif
#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_temp),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_TEMPERATURE
        cmocka_unit_test(test_roundtrip_temperature),
        cmocka_unit_test(test_roundtrip_temperature_single_sensor),
        cmocka_unit_test(test_roundtrip_temperature_zero_values),
#endif
    /* 0x0E VOLTAGES */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VOLTAGES
        cmocka_unit_test(test_roundtrip_voltages),
        cmocka_unit_test(test_roundtrip_voltages_single_cell),
        cmocka_unit_test(test_roundtrip_voltages_zero_values),
#endif
    /* 0x10 VTX */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_VTX
        cmocka_unit_test(test_roundtrip_vtx),
#endif
    /* 0x11 BAROMETER */
#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_barometer),
#endif
#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_barometer),
#endif
    /* 0x12 MAGNETOMETER */
#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_magnetometer),
#endif
#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_magnetometer),
#endif
    /* 0x13 ACCEL_GYRO */
#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_accel_gyro),
#endif
#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_accel_gyro),
#endif
    /* 0x14 LINK_STATISTICS */
#if CRSF_TEL_ENABLE_LINK_STATISTICS
        cmocka_unit_test(test_build_linkstats),
        cmocka_unit_test(test_process_linkstats),
        cmocka_unit_test(test_process_linkstats_short),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS
        cmocka_unit_test(test_roundtrip_link_statistics),
#endif
    /* 0x15 LINK_STATISTICS_REPEATER */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_REPEATER
        cmocka_unit_test(test_build_linkstats_repeater),
        cmocka_unit_test(test_process_linkstats_repeater),
#endif
    /* 0x16 RC_CHANNELS_PACKED */
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_rc_channels),
#endif
#if CRSF_USE_PACKED_RC_BITFIELDS && CRSF_ENABLE_RC_CHANNELS
        cmocka_unit_test(test_rc_packed_bitfield_layout),
#endif
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_rc_channels),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_ENABLE_RC_CHANNELS
        cmocka_unit_test(test_roundtrip_rc_channels_packed),
#endif
    /* 0x1C LINK_STATISTICS_RX */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_RX
        cmocka_unit_test(test_build_link_rx_id),
        cmocka_unit_test(test_process_link_rx_id),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS_RX
        cmocka_unit_test(test_roundtrip_link_statistics_rx),
#endif
    /* 0x1D LINK_STATISTICS_TX */
#if CRSF_TEL_ENABLE_LINK_STATISTICS_TX
        cmocka_unit_test(test_build_link_tx_id),
        cmocka_unit_test(test_process_link_tx_id),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_LINK_STATISTICS_TX
        cmocka_unit_test(test_roundtrip_link_statistics_tx),
#endif
    /* 0x1E ATTITUDE */
#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_attitude),
#endif
#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_attitude),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_ATTITUDE
        cmocka_unit_test(test_roundtrip_attitude),
#endif
    /* 0x1F MAVLINK_FC */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_FC
        cmocka_unit_test(test_roundtrip_mavlink_fc),
#endif
    /* 0x21 FLIGHT_MODE */
#if CRSF_TEL_ENABLE_FLIGHT_MODE
        cmocka_unit_test(test_build_flightmode),
        cmocka_unit_test(test_process_flightmode),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_FLIGHT_MODE
        cmocka_unit_test(test_roundtrip_flight_mode),
        cmocka_unit_test(test_roundtrip_flight_mode_short),
#endif
    /* 0x22 ESP_NOW_MESSAGES */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_ESP_NOW_MESSAGES
        cmocka_unit_test(test_roundtrip_esp_now_messages),
#endif
    /* 0x23 GPS_HOME */
#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_build_gps_home),
#endif
#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_process_gps_home),
#endif
    /* 0x28 DEVICE_PING */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_build_device_ping),
        cmocka_unit_test(test_process_device_ping),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_roundtrip_device_ping),
#endif
    /* 0x29 DEVICE_INFO */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_build_device_info),
        cmocka_unit_test(test_process_device_info),
        cmocka_unit_test(test_process_device_info_min_length),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_roundtrip_device_info),
#endif
#if CRSF_TEL_ENABLE_PARAMETER_GROUP && defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_device_name_long),
#endif
    /* 0x2B PARAMETER_SETTINGS_ENTRY */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_roundtrip_parameter_settings_entry),
#endif
    /* 0x2C PARAMETER_READ */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_build_param_read),
        cmocka_unit_test(test_process_param_read),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_roundtrip_parameter_read),
#endif
    /* 0x2D PARAMETER_WRITE */
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_build_param_write),
        cmocka_unit_test(test_process_param_write),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        cmocka_unit_test(test_roundtrip_parameter_write),
        cmocka_unit_test(test_roundtrip_parameter_write_oversized),
        cmocka_unit_test(test_roundtrip_parameter_write_min_payload),
#endif
    /* 0x32 COMMAND */
#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_command),
#endif
#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_command),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_ENABLE_COMMAND
        cmocka_unit_test(test_roundtrip_command),
        cmocka_unit_test(test_roundtrip_command_oversized),
        cmocka_unit_test(test_error_command_bad_inner_crc),
#endif
    /* 0xAA MAVLINK_ENVELOPE */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_ENVELOPE
        cmocka_unit_test(test_roundtrip_mavlink_envelope),
        cmocka_unit_test(test_roundtrip_mavlink_envelope_max_data),
        cmocka_unit_test(test_roundtrip_mavlink_envelope_limited_size),
        cmocka_unit_test(test_mavlink_envelope_nibble_order),
#endif
    /* 0xAC MAVLINK_STATUS */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_MAVLINK_STATUS
        cmocka_unit_test(test_roundtrip_mavlink_status),
#endif

/* Parameter Entry Test */
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX) && CRSF_TEL_ENABLE_PARAMETER_GROUP
        // FLOAT
        cmocka_unit_test(test_build_param_float),
        cmocka_unit_test(test_process_param_float),
        cmocka_unit_test(test_roundtrip_param_float),
        cmocka_unit_test(test_param_float_errors),

        // STRING
        cmocka_unit_test(test_build_param_string),
        cmocka_unit_test(test_process_param_string),
        cmocka_unit_test(test_roundtrip_param_string),
        cmocka_unit_test(test_roundtrip_param_string_oversize),

        // TEXT_SELECTION
        cmocka_unit_test(test_build_param_textsel),
        cmocka_unit_test(test_process_param_textsel),
        cmocka_unit_test(test_roundtrip_param_textsel),
        cmocka_unit_test(test_rountrip_param_textsel_oversize),
        cmocka_unit_test(test_error_param_textsel),

        // FOLDER
        cmocka_unit_test(test_build_param_folder),
        cmocka_unit_test(test_process_param_folder),
        cmocka_unit_test(test_roundtrip_param_folder),
        cmocka_unit_test(test_error_param_folder),

        // INFO
        cmocka_unit_test(test_build_param_info),
        cmocka_unit_test(test_process_param_info),
        cmocka_unit_test(test_roundtrip_param_info),
        cmocka_unit_test(test_roundtrip_param_info_oversize),
        cmocka_unit_test(test_error_param_info),

        // COMMAND
        cmocka_unit_test(test_build_param_command),
        cmocka_unit_test(test_process_param_command),
        cmocka_unit_test(test_roundtrip_param_command),
        cmocka_unit_test(test_roundtrip_param_command_oversize),
        cmocka_unit_test(test_error_param_command),
        cmocka_unit_test(test_build_param_out_of_range),
        cmocka_unit_test(test_process_param_out_of_range),

        // GENERAL
        cmocka_unit_test(test_param_entry_general_errors),
#endif

#if CRSF_ENABLE_COMMAND
    /* Command Payload Tests */
    // 0xFF COMMAND ACK
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_ack_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_ack_all),
        cmocka_unit_test(test_process_cmd_ack_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_ack),
#endif

    // 0x01 FC
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_fc),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_fc),
        cmocka_unit_test(test_process_cmd_fc_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_fc),
#endif

    // 0x03 BLUETOOTH
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_bt_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_bt_all),
        cmocka_unit_test(test_process_cmd_bt_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_bt),
#endif

    // 0x05 OSD
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_osd_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_osd_buttons),
        cmocka_unit_test(test_process_cmd_osd_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_osd),
#endif

    // 0x08 VTX
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_vtx_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_vtx_all),
        cmocka_unit_test(test_process_cmd_vtx_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_vtx),
#endif

    // 0x09 LED
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_led_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_led_all),
        cmocka_unit_test(test_process_cmd_led_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_led),
#endif

    // 0x0A GENERAL
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_general_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_general_all),
        cmocka_unit_test(test_process_cmd_general_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_general_all),
#endif

    // 0x10 CROSSFIRE
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_cf_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_cf_all),
        cmocka_unit_test(test_process_cmd_cf_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_cf),
#endif
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_rcwifi_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_rcwifi_all),
        cmocka_unit_test(test_process_cmd_rcwifi_invalid_len),
#endif

    // 0x20 FLOW CONTROL
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_flow_all),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_flow_all),
        cmocka_unit_test(test_process_cmd_flow_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_flow),
#endif

    // 0x22 SCREEN
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_screen_all),
        cmocka_unit_test(test_build_cmd_screen_overflow_invalid_len),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_screen_all),
        cmocka_unit_test(test_process_cmd_screen_invalid_len),
#endif
#if defined(CRSF_CONFIG_TX) && defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_roundtrip_cmd_screen),
#endif

    // INVALID CMD ID
#if defined(CRSF_CONFIG_TX)
        cmocka_unit_test(test_build_cmd_invalid_cmd_id),
#endif
#if defined(CRSF_CONFIG_RX)
        cmocka_unit_test(test_process_cmd_invalid_cmd_id),
#endif
#endif /* CRSF_ENABLE_COMMAND */

    };

    printf("CTEST_FULL_OUTPUT\n");
    return cmocka_run_group_tests(tests, NULL, NULL);
}
