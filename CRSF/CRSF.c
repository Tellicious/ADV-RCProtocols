/* BEGIN Header */
/**
 ******************************************************************************
 * \file            CRSF.c
 * \author          Andrea Vivani
 * \brief           CRSF protocol decoder/encoder
 ******************************************************************************
 * \copyright
 *
 * Copyright 2025 Andrea Vivani
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to
 * deal in the Software without restriction, including without limitation the
 * rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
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

#include "CRSF.h"
#include <string.h>
#include "CRSF_CRC.h"
#include "CRSF_types.h"
#if !CRSF_USE_BAROALT_LUT
#include <math.h>
#endif

/* Macros --------------------------------------------------------------------*/

// Helper macros
#define BUILD_FRAME(TYPE, VAR)                                                                                                                                                     \
    case CRSF_FRAMETYPE_##TYPE: (void)memcpy(payload, &(crsf->VAR), sizeof(CRSF_##VAR##_t))
#define UPDATE_LENGTH(VAR) *frameLength += sizeof(CRSF_##VAR##_t)

#define PROCESS_FRAME(TYPE, VAR)                                                                                                                                                   \
    case CRSF_FRAMETYPE_##TYPE: (void)memcpy(&(crsf->VAR), payload, sizeof(CRSF_##VAR##_t))
#define UPDATE_FRESHNESS(TYPE)                                                                                                                                                     \
    if (CRSF_ENABLE_FRESHNESS_CHECK && (CRSF_TRK_FRAMETYPE_##TYPE < 0xFF)) {                                                                                                       \
        CRSF_updateTimestamp(crsf, CRSF_TRK_FRAMETYPE_##TYPE);                                                                                                                     \
    }

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
/* Largest serialized 0x2B entry: parent + type + name + largest value part (folder children list or text selection) */
#define CRSF_PARAM_VALUE_MAX_LEN ((CRSF_MAX_PARAM_SETTINGS_PAYLOAD > (CRSF_MAX_PARAM_STRING_LENGTH + 9U)) ? CRSF_MAX_PARAM_SETTINGS_PAYLOAD : (CRSF_MAX_PARAM_STRING_LENGTH + 9U))
#define CRSF_PARAM_ENTRY_MAX_LEN (2U + CRSF_MAX_PARAM_STRING_LENGTH + CRSF_PARAM_VALUE_MAX_LEN)
_Static_assert(CRSF_PARAM_ENTRY_MAX_LEN <= 255U, "CRSF_MAX_PARAM_STRING_LENGTH too large for 0x2B entry serialization");
#endif

/* Helper functions ----------------------------------------------------------*/

static inline float basicMathAbsF(float value) { return (value >= 0.0f) ? value : (-value); }

static inline int32_t basicMathAbsI(int32_t value) { return (value >= 0) ? value : (-value); }

#define ABS(value) (_Generic((value), float: basicMathAbsF, default: basicMathAbsI)(value))

#define SIGN(x)    (((x) >= 0) ? 1 : -1)

/* Private Function Prototypes -----------------------------------------------*/

static uint8_t CRSF_validateFrameLength(CRSF_FrameType_t type, uint8_t payloadLength);

#if CRSF_ENABLE_ADDRESS_VALIDATION
static CRSF_Status_t CRSF_isValidAddress(CRSF_Address_t addr);
#endif

#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_RX)
static void CRSF_packBaroAltVSpeed(uint8_t* payload, const CRSF_BaroAlt_VS_t* baroAltVS);
#endif

#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
static void CRSF_unpackBaroAltVSpeed(const uint8_t* payload, CRSF_BaroAlt_VS_t* baroAltVS);
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
static void CRSF_packRC(uint8_t* payload, const CRSF_RC_Channels_t* rc);
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
static void CRSF_unpackRC(const uint8_t* payload, CRSF_RC_Channels_t* rc);
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static CRSF_Status_t CRSF_encodeParamEntry(CRSF_ParamType_t type, const CRSF_ParamEntry_t* in, uint8_t* payload, uint8_t capacity, uint8_t* length);
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static CRSF_Status_t CRSF_decodeParamEntry(CRSF_ParamType_t type, CRSF_ParamEntry_t* out, const uint8_t* payload, uint8_t length);
static CRSF_Status_t CRSF_serializeParamEntry(const CRSF_ParamSettingsEntry_t* entry, uint8_t* data, uint8_t capacity, uint8_t* length);
#endif

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_TX)
static CRSF_Status_t CRSF_encodeCommandPayload(CRSF_CommandID_t commandID, const CRSF_CommandPayload_t* in, uint8_t* payload, uint8_t* length);
#endif

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX)
static CRSF_Status_t CRSF_decodeCommandPayload(CRSF_CommandID_t commandID, CRSF_CommandPayload_t* out, const uint8_t* payload, uint8_t length);
#endif

static inline void CRSF_updateTimestamp(CRSF_t* crsf, uint8_t frame_type);

// Helpers
static inline uint8_t CRSF_packBE16(uint8_t* dest, const uint16_t value);
static inline uint8_t CRSF_packBE32(uint8_t* dest, const uint32_t value);
static inline uint8_t CRSF_packString(uint8_t* payload, const char* string, const uint8_t maxStringLength, const uint8_t maxPayloadLength);
static inline void CRSF_packHSV(uint8_t* dest, uint16_t H, uint8_t S, uint8_t V);
static inline uint8_t CRSF_unpackBE16(const uint8_t* src, void* value);
static inline uint8_t CRSF_unpackBE32(const uint8_t* src, void* value);
static inline uint8_t CRSF_unpackString(const uint8_t* payload, char* string, const uint8_t maxStringLength, const uint8_t maxPayloadLength);
static inline void CRSF_unpackHSV(const uint8_t* src, uint16_t* H, uint8_t* S, uint8_t* V);
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
static inline uint16_t CRSF_RCTicksToUs(uint32_t ticks);
#endif
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
static inline uint16_t CRSF_RCUsToTicks(uint16_t us);
#endif

/* Functions -----------------------------------------------------------------*/

void CRSF_init(CRSF_t* crsf) {
    if (!crsf) {
        return;
    }
    (void)memset(crsf, 0x00, sizeof(*crsf));
}

#if CRSF_ENABLE_FRESHNESS_CHECK
void CRSF_setTimestampCallback(CRSF_t* crsf, uint32_t (*get_ms)(void)) {
    if (!crsf) {
        return;
    }
    crsf->getTimestamp_ms = get_ms;
}
#endif

CRSF_Status_t CRSF_buildFrame(CRSF_t* crsf, uint8_t bus_addr, CRSF_FrameType_t type, uint8_t values, uint8_t* frame, uint8_t* frameLength) {
    if (!crsf || !frame || !frameLength) {
        return CRSF_ERROR_NULL_POINTER;
    }

#if CRSF_ENABLE_ADDRESS_VALIDATION
    if (CRSF_isValidAddress((CRSF_Address_t)bus_addr) == CRSF_ERROR_ADDR) {
        return CRSF_ERROR_ADDR;
    }
#endif
    (void)memset(frame, 0x00, CRSF_MAX_FRAME_LEN);

    // Header
    frame[0] = bus_addr;
    frame[2] = type;
    *frameLength = 1;

    uint8_t* payload = &frame[CRSF_STD_HDR_SIZE];
    uint8_t off = 0;
    (void)off;

    switch (type) {
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_GPS:
            off += CRSF_packBE32(&payload[off], crsf->GPS.latitude);
            off += CRSF_packBE32(&payload[off], crsf->GPS.longitude);
            off += CRSF_packBE16(&payload[off], crsf->GPS.groundspeed);
            off += CRSF_packBE16(&payload[off], crsf->GPS.heading);
            off += CRSF_packBE16(&payload[off], crsf->GPS.altitude);
            payload[off] = crsf->GPS.satellites;
            UPDATE_LENGTH(GPS);
            break;
#endif

#if CRSF_TEL_ENABLE_GPS_TIME && defined(CRSF_CONFIG_RX)
            BUILD_FRAME(GPS_TIME, GPS_Time);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Time.year);
            off += 5U * sizeof(uint8_t);
            (void)CRSF_packBE16(&payload[off], crsf->GPS_Time.millisecond);
            UPDATE_LENGTH(GPS_Time);
            break;
#endif

#if CRSF_TEL_ENABLE_GPS_EXTENDED && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_GPS_EXTENDED:
            payload[off] = crsf->GPS_Ext.fix_type;
            off++;
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.n_speed);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.e_speed);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.v_speed);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.h_speed_acc);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.track_acc);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.alt_ellipsoid);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.h_acc);
            off += CRSF_packBE16(&payload[off], crsf->GPS_Ext.v_acc);
            payload[off] = crsf->GPS_Ext.reserved;
            off++;
            payload[off] = crsf->GPS_Ext.hDOP;
            off++;
            payload[off] = crsf->GPS_Ext.vDOP;
            UPDATE_LENGTH(GPS_Ext);
            break;

#endif

#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_GPS_HOME:
            off += CRSF_packBE32(&payload[off], crsf->GPS_Home.latitude);
            off += CRSF_packBE32(&payload[off], crsf->GPS_Home.longitude);
            (void)CRSF_packBE16(&payload[off], crsf->GPS_Home.altitude);
            UPDATE_LENGTH(GPS_Home);
            break;
#endif

#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_VARIO:
            (void)CRSF_packBE16(payload, crsf->Vario.v_speed);
            UPDATE_LENGTH(Vario);
            break;
#endif

#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_BATTERY_SENSOR:
            off += CRSF_packBE16(&payload[off], crsf->Battery.voltage);
            off += CRSF_packBE16(&payload[off], crsf->Battery.current);
            payload[off] = (uint8_t)(crsf->Battery.capacity_used >> 16);
            off++;
            payload[off] = (uint8_t)((crsf->Battery.capacity_used >> 8) & 0xFFU);
            off++;
            payload[off] = (uint8_t)((crsf->Battery.capacity_used) & 0xFFU);
            off++;
            payload[off] = crsf->Battery.remaining;
            off++;
            payload[off] = crsf->Battery.id;
            off++;
            *frameLength += off;
            break;
#endif

#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_BAROALT_VSPEED:
            CRSF_packBaroAltVSpeed(payload, &(crsf->BaroAlt_VS));
            *frameLength += CRSF_WIRE_SIZE_BAROALT_VSPEED;
            break;
#endif

#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_AIRSPEED:
            (void)CRSF_packBE16(payload, crsf->Airspeed.speed);
            UPDATE_LENGTH(Airspeed);
            break;
#endif

#if CRSF_TEL_ENABLE_HEARTBEAT
        case CRSF_FRAMETYPE_HEARTBEAT:
            (void)CRSF_packBE16(payload, crsf->Heartbeat.origin_address);
            UPDATE_LENGTH(Heartbeat);
            break;
#endif

#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_RPM: {
            payload[off] = crsf->RPM.rpm_source_id;
            off++;

            uint8_t rpm_count = (values > CRSF_MAX_RPM_VALUES) ? CRSF_MAX_RPM_VALUES : values;
            for (uint8_t ii = 0; ii < rpm_count; ii++) {
                uint32_t val = ((uint32_t)crsf->RPM.rpm_value[ii] & 0xFFFFFFU);
                payload[off] = (uint8_t)((val >> 16) & 0xFFU);
                off++;
                payload[off] = (uint8_t)((val >> 8) & 0xFFU);
                off++;
                payload[off] = (uint8_t)(val & 0xFFU);
                off++;
            }

            if (off < 4U) {
                payload[off] = 0;
                off++;
                payload[off] = 0;
                off++;
                payload[off] = 0;
                off++;
            }

            *frameLength += off;
            break;
        }
#endif

#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_TEMPERATURE:
            payload[off] = crsf->Temperature.temp_source_id;
            off++;

            uint8_t temp_count = (values > CRSF_MAX_TEMPERATURE_VALUES) ? CRSF_MAX_TEMPERATURE_VALUES : values;
            for (uint8_t ii = 0; ii < temp_count; ii++) {
                off += CRSF_packBE16(&payload[off], crsf->Temperature.temperature[ii]);
            }

            if (off < 3U) {
                payload[off] = 0;
                off++;
                payload[off] = 0;
                off++;
            }

            *frameLength += off;
            break;
#endif

#if CRSF_TEL_ENABLE_VOLTAGES && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_VOLTAGES:
            payload[off] = crsf->Voltages.Voltage_source_id;
            off++;

            uint8_t volt_count = (values > CRSF_MAX_VOLTAGE_VALUES) ? CRSF_MAX_VOLTAGE_VALUES : values;
            for (uint8_t ii = 0; ii < volt_count; ii++) {
                off += CRSF_packBE16(&payload[off], crsf->Voltages.Voltage_values[ii]);
            }

            if (off < 3U) {
                payload[off] = 0;
                off++;
                payload[off] = 0;
                off++;
            }

            *frameLength += off;
            break;
#endif

#if CRSF_TEL_ENABLE_VTX && defined(CRSF_CONFIG_RX)
            BUILD_FRAME(VTX, VTX);
            off += sizeof(uint16_t);
            (void)CRSF_packBE16(&payload[off], crsf->VTX.frequency_MHz);
            UPDATE_LENGTH(VTX);
            break;
#endif

#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_BAROMETER:
            off += CRSF_packBE32(&payload[off], crsf->Barometer.pressure_pa);
            (void)CRSF_packBE32(&payload[off], crsf->Barometer.baro_temp);
            UPDATE_LENGTH(Barometer);
            break;
#endif

#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_MAGNETOMETER:
            off += CRSF_packBE16(&payload[off], crsf->Magnetometer.field_x);
            off += CRSF_packBE16(&payload[off], crsf->Magnetometer.field_y);
            (void)CRSF_packBE16(&payload[off], crsf->Magnetometer.field_z);
            UPDATE_LENGTH(Magnetometer);
            break;
#endif

#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_ACCEL_GYRO:
            off += CRSF_packBE32(&payload[off], crsf->AccelGyro.sample_time);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.gyro_x);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.gyro_y);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.gyro_z);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.acc_x);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.acc_y);
            off += CRSF_packBE16(&payload[off], crsf->AccelGyro.acc_z);
            (void)CRSF_packBE16(&payload[off], crsf->AccelGyro.gyro_temp);
            UPDATE_LENGTH(AccelGyro);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS
            BUILD_FRAME(LINK_STATISTICS, LinkStatistics);
            UPDATE_LENGTH(LinkStatistics);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_REPEATER
            BUILD_FRAME(LINK_STATISTICS_REPEATER, LinkStatisticsRepeater);
            UPDATE_LENGTH(LinkStatisticsRepeater);
            break;
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_RC_CHANNELS_PACKED:
            CRSF_packRC(payload, &(crsf->RC));
            *frameLength += CRSF_WIRE_SIZE_RC_CHANNELS_PACKED;
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_RX
            BUILD_FRAME(LINK_STATISTICS_RX, LinkStatisticsRX);
            UPDATE_LENGTH(LinkStatisticsRX);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_TX
            BUILD_FRAME(LINK_STATISTICS_TX, LinkStatisticsTX);
            UPDATE_LENGTH(LinkStatisticsTX);
            break;

#endif

#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_ATTITUDE:
            off += CRSF_packBE16(payload, crsf->Attitude.pitch);
            off += CRSF_packBE16(&payload[off], crsf->Attitude.roll);
            (void)CRSF_packBE16(&payload[off], crsf->Attitude.yaw);
            UPDATE_LENGTH(Attitude);
            break;
#endif

#if CRSF_TEL_ENABLE_MAVLINK_FC
            BUILD_FRAME(MAVLINK_FC, MAVLinkFC);
            off += CRSF_packBE16(&payload[off], crsf->MAVLinkFC.airspeed);
            off += sizeof(uint8_t);
            (void)CRSF_packBE32(&payload[off], crsf->MAVLinkFC.custom_mode);
            UPDATE_LENGTH(MAVLinkFC);
            break;
#endif

#if CRSF_TEL_ENABLE_FLIGHT_MODE
        case CRSF_FRAMETYPE_FLIGHT_MODE: *frameLength += CRSF_packString(&payload[off], crsf->FlightMode.flight_mode, CRSF_MAX_FLIGHT_MODE_NAME_LEN, CRSF_MAX_PAYLOAD_LEN); break;
#endif

#if CRSF_TEL_ENABLE_ESP_NOW_MESSAGES
            BUILD_FRAME(ESP_NOW_MESSAGES, ESPNowMessages);
            UPDATE_LENGTH(ESPNowMessages);
            break;
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
            BUILD_FRAME(DEVICE_PING, Ping);
            UPDATE_LENGTH(Ping);
            break;

        case CRSF_FRAMETYPE_DEVICE_INFO:
            payload[off] = crsf->DeviceInfo.dest_address;
            off++;
            payload[off] = crsf->DeviceInfo.origin_address;
            off++;
            off += CRSF_packString(&payload[off], crsf->DeviceInfo.Device_name, CRSF_MAX_DEVICE_NAME_LEN, CRSF_MAX_PAYLOAD_LEN - off - 14U);
            off += CRSF_packBE32(&payload[off], crsf->DeviceInfo.Serial_number);
            off += CRSF_packBE32(&payload[off], crsf->DeviceInfo.Hardware_ID);
            off += CRSF_packBE32(&payload[off], crsf->DeviceInfo.Firmware_ID);
            payload[off] = crsf->DeviceInfo.Parameters_total;
            off++;
            payload[off] = crsf->DeviceInfo.Parameter_version_number;
            off++;
            *frameLength += off;
            break;

        case CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY: {
            uint8_t entry[CRSF_PARAM_ENTRY_MAX_LEN];
            uint8_t entryLen = 0U;
            CRSF_Status_t retStatus = CRSF_serializeParamEntry(&(crsf->ParamSettingsEntry), entry, (uint8_t)sizeof(entry), &entryLen);
            if (retStatus != CRSF_SUCCESS) {
                return retStatus;
            }
            const uint8_t chunks = (uint8_t)((entryLen + CRSF_MAX_PARAM_SETTINGS_PAYLOAD - 1U) / CRSF_MAX_PARAM_SETTINGS_PAYLOAD);
            if (values >= chunks) {
                return CRSF_ERROR_CHUNK;
            }
            const uint8_t start = (uint8_t)(values * CRSF_MAX_PARAM_SETTINGS_PAYLOAD);
            const uint8_t leftLen = (uint8_t)(entryLen - start);
            const uint8_t sliceLen = (leftLen > CRSF_MAX_PARAM_SETTINGS_PAYLOAD) ? CRSF_MAX_PARAM_SETTINGS_PAYLOAD : leftLen;
            crsf->ParamSettingsEntry.Parameter_chunks_remaining = (uint8_t)(chunks - values - 1U);
            payload[off] = crsf->ParamSettingsEntry.dest_address;
            off++;
            payload[off] = crsf->ParamSettingsEntry.origin_address;
            off++;
            payload[off] = crsf->ParamSettingsEntry.Parameter_number;
            off++;
            payload[off] = crsf->ParamSettingsEntry.Parameter_chunks_remaining;
            off++;
            (void)memcpy(&payload[off], &entry[start], sliceLen);
            off += sliceLen;
            *frameLength += off;
            break;
        }

            BUILD_FRAME(PARAMETER_READ, ParamRead);
            UPDATE_LENGTH(ParamRead);
            break;

        case CRSF_FRAMETYPE_PARAMETER_WRITE: {
            uint8_t paramLen = ((values > CRSF_MAX_PARAM_DATA_LEN) ? CRSF_MAX_PARAM_DATA_LEN : values) + 3U;
            (void)memcpy(payload, &(crsf->ParamWrite), paramLen);
            *frameLength += paramLen;
            if (paramLen == 3U) {
                payload[3] = 0;
                *frameLength += sizeof(uint8_t);
            }
            break;
        }
#endif

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_COMMAND: {
            payload[off] = crsf->Command.dest_address;
            off++;
            payload[off] = crsf->Command.origin_address;
            off++;
            payload[off] = (uint8_t)crsf->Command.Command_ID;
            off++;
            CRSF_Status_t retStatus = CRSF_encodeCommandPayload(crsf->Command.Command_ID, &(crsf->Command.payload), &payload[off], &off);
            if (retStatus != CRSF_SUCCESS) {
                return retStatus;
            }
            payload[off] = CRSF_calcChecksumCMD(&frame[2U], off + sizeof(uint8_t));
            *frameLength += off + sizeof(uint8_t); //including also inner CRC
            break;
        }
#endif

#if CRSF_TEL_ENABLE_MAVLINK_ENVELOPE
        case CRSF_FRAMETYPE_MAVLINK_ENVELOPE:
            crsf->MAVLinkEnv.data_size = (crsf->MAVLinkEnv.data_size > CRSF_MAX_MAVLINK_PAYLOAD) ? CRSF_MAX_MAVLINK_PAYLOAD : crsf->MAVLinkEnv.data_size;
            /* Header byte: total_chunks in high nibble (bits 4-7), current_chunk in low nibble (bits 0-3)
               Packed explicitly (not via bitfield memcpy) to stay endianness/compiler independent */
            payload[0] = (uint8_t)(((crsf->MAVLinkEnv.total_chunks & 0x0FU) << 4U) | (crsf->MAVLinkEnv.current_chunk & 0x0FU));
            payload[1] = crsf->MAVLinkEnv.data_size;
            (void)memcpy(&payload[2U], crsf->MAVLinkEnv.data, crsf->MAVLinkEnv.data_size);
            *frameLength += crsf->MAVLinkEnv.data_size + 2U;
            break;
#endif

#if CRSF_TEL_ENABLE_MAVLINK_STATUS
        case CRSF_FRAMETYPE_MAVLINK_STATUS:
            off += CRSF_packBE32(payload, crsf->MAVLinkStat.sensor_present);
            off += CRSF_packBE32(&payload[off], crsf->MAVLinkStat.sensor_enabled);
            (void)CRSF_packBE32(&payload[off], crsf->MAVLinkStat.sensor_health);
            UPDATE_LENGTH(MAVLinkStat);
            break;
#endif
        default: (void)payload; return CRSF_ERROR_INVALID_FRAME;
    }

    *frameLength += CRSF_CRC_SIZE;
    frame[1] = *frameLength;

    frame[*frameLength + 1U] = CRSF_calcChecksum(&frame[2U], *frameLength - CRSF_CRC_SIZE);
    *frameLength += 2U; //Adding also address and length
    return CRSF_SUCCESS;
}

CRSF_Status_t CRSF_processFrame(CRSF_t* crsf, const uint8_t* frame, CRSF_FrameType_t* recType) {
    if (!crsf || !frame || !recType) {
        return CRSF_ERROR_NULL_POINTER;
    }

    const uint8_t payloadLength = frame[1] - 1U - CRSF_CRC_SIZE; // Removing the type and CRC bytes
    const CRSF_FrameType_t type = (CRSF_FrameType_t)frame[2];
    *recType = type;

#if CRSF_ENABLE_STATS
    crsf->Stats.frames_total++;
#endif

#if CRSF_ENABLE_ADDRESS_VALIDATION
    if (CRSF_isValidAddress((CRSF_Address_t)frame[0]) == CRSF_ERROR_ADDR) {
#if CRSF_ENABLE_STATS
        crsf->Stats.frames_bad_addr++;
#endif
        return CRSF_ERROR_ADDR;
    }
#endif

    if ((frame[1] < (CRSF_MIN_FRAME_LEN - 2U)) || (frame[1] > (CRSF_MAX_FRAME_LEN - 2U))) {
#if CRSF_ENABLE_STATS
        crsf->Stats.frames_bad_len++;
#endif
        return CRSF_ERROR_LENGTH;
    }

    /* Frame length validation */
    if (!CRSF_validateFrameLength(type, payloadLength)) {
#if CRSF_ENABLE_STATS
        crsf->Stats.frames_bad_len++;
#endif
        return CRSF_ERROR_TYPE_LENGTH;
    }

    /* Payload CRC check */
    if (CRSF_calcChecksum(&frame[2U], payloadLength + 1U) != frame[payloadLength + CRSF_STD_HDR_SIZE]) {
#if CRSF_ENABLE_STATS
        crsf->Stats.frames_bad_crc++;
#endif
        return CRSF_ERROR_CHECKSUM_FAIL;
    }

    //Process
    const uint8_t* payload = &frame[CRSF_STD_HDR_SIZE];
    uint8_t off = 0;
    (void)off;

    switch (type) {

#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS:
            off += CRSF_unpackBE32(&payload[off], &(crsf->GPS.latitude));
            off += CRSF_unpackBE32(&payload[off], &(crsf->GPS.longitude));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS.groundspeed));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS.heading));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS.altitude));
            crsf->GPS.satellites = payload[off];
            UPDATE_FRESHNESS(GPS);
            break;
#endif

#if CRSF_TEL_ENABLE_GPS_TIME && defined(CRSF_CONFIG_TX)
            PROCESS_FRAME(GPS_TIME, GPS_Time);
            (void)CRSF_unpackBE16(payload, &(crsf->GPS_Time.year));
            (void)CRSF_unpackBE16(&payload[7U], &(crsf->GPS_Time.millisecond));
            UPDATE_FRESHNESS(GPS_TIME);
            break;
#endif

#if CRSF_TEL_ENABLE_GPS_EXTENDED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS_EXTENDED:
            crsf->GPS_Ext.fix_type = payload[off];
            off++;
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.n_speed));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.e_speed));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.v_speed));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.h_speed_acc));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.track_acc));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.alt_ellipsoid));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.h_acc));
            off += CRSF_unpackBE16(&payload[off], &(crsf->GPS_Ext.v_acc));
            crsf->GPS_Ext.reserved = payload[off];
            off++;
            crsf->GPS_Ext.hDOP = payload[off];
            off++;
            crsf->GPS_Ext.vDOP = payload[off];
            UPDATE_FRESHNESS(GPS_EXTENDED);
            break;
#endif

#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS_HOME:
            off += CRSF_unpackBE32(&payload[off], &(crsf->GPS_Home.latitude));
            off += CRSF_unpackBE32(&payload[off], &(crsf->GPS_Home.longitude));
            (void)CRSF_unpackBE16(&payload[off], &(crsf->GPS_Home.altitude));
            UPDATE_FRESHNESS(GPS_HOME);
            break;
#endif

#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_VARIO:
            (void)CRSF_unpackBE16(&payload[off], &(crsf->Vario.v_speed));
            UPDATE_FRESHNESS(VARIO);
            break;
#endif
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BATTERY_SENSOR:
            off += CRSF_unpackBE16(&payload[off], &(crsf->Battery.voltage));
            off += CRSF_unpackBE16(&payload[off], &(crsf->Battery.current));
            crsf->Battery.capacity_used = ((uint32_t)payload[off] << 16) | ((uint32_t)payload[off + 1U] << 8) | ((uint32_t)payload[off + 2U]);
            off += 3U; //sizeof uint24_t
            crsf->Battery.remaining = payload[off];
            crsf->Battery.id = (payloadLength >= CRSF_WIRE_SIZE_BATTERY_SENSOR_ID) ? payload[off + 1U] : 0U;
            UPDATE_FRESHNESS(BATTERY_SENSOR);
            break;
#endif
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BAROALT_VSPEED:
            CRSF_unpackBaroAltVSpeed(payload, &(crsf->BaroAlt_VS));
            UPDATE_FRESHNESS(BAROALT_VSPEED);
            break;
#endif

#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_AIRSPEED:
            (void)CRSF_unpackBE16(&payload[off], &(crsf->Airspeed.speed));
            UPDATE_FRESHNESS(AIRSPEED);
            break;
#endif

#if CRSF_TEL_ENABLE_HEARTBEAT
        case CRSF_FRAMETYPE_HEARTBEAT:
            (void)CRSF_unpackBE16(&payload[off], &(crsf->Heartbeat.origin_address));
            UPDATE_FRESHNESS(HEARTBEAT);
            break;
#endif

#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_RPM: {
            uint8_t rpmCount = (payloadLength - sizeof(crsf->RPM.rpm_source_id)) / 3U;
            rpmCount = (rpmCount > CRSF_MAX_RPM_VALUES) ? CRSF_MAX_RPM_VALUES : rpmCount;
            crsf->RPM.rpm_source_id = payload[off];
            off++;
            for (uint8_t ii = 0; ii < rpmCount; ii++) {
                uint32_t val = ((uint32_t)payload[off] << 16) | ((uint32_t)payload[off + 1U] << 8) | ((uint32_t)payload[off + 2U]);
                uint32_t rpmSext = val | 0xFF000000U;
                crsf->RPM.rpm_value[ii] = ((val & 0x800000U) != 0U) ? (int32_t)rpmSext : (int32_t)val; // Sign extend if negative
                off += 3U;
            }
            UPDATE_FRESHNESS(RPM);
            break;
        }
#endif

#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_TEMPERATURE: {
            uint8_t tempCount = (payloadLength - sizeof(crsf->Temperature.temp_source_id)) / sizeof(uint16_t);
            tempCount = (tempCount > CRSF_MAX_TEMPERATURE_VALUES) ? CRSF_MAX_TEMPERATURE_VALUES : tempCount;
            crsf->Temperature.temp_source_id = payload[off];
            off++;
            for (uint8_t ii = 0; ii < tempCount; ii++) {
                off += CRSF_unpackBE16(&payload[off], &(crsf->Temperature.temperature)[ii]);
            }
            UPDATE_FRESHNESS(TEMPERATURE);
            break;
        }
#endif

#if CRSF_TEL_ENABLE_VOLTAGES && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_VOLTAGES: {
            uint8_t voltCount = (payloadLength - sizeof(crsf->Voltages.Voltage_source_id)) / sizeof(uint16_t);
            voltCount = (voltCount > CRSF_MAX_VOLTAGE_VALUES) ? CRSF_MAX_VOLTAGE_VALUES : voltCount;
            crsf->Voltages.Voltage_source_id = payload[off];
            off++;
            for (uint8_t ii = 0; ii < voltCount; ii++) {
                off += CRSF_unpackBE16(&payload[off], &(crsf->Voltages.Voltage_values)[ii]);
            }
            UPDATE_FRESHNESS(VOLTAGES);
            break;
        }
#endif

#if CRSF_TEL_ENABLE_VTX && defined(CRSF_CONFIG_TX)
            PROCESS_FRAME(VTX, VTX);
            off += sizeof(uint16_t);
            (void)CRSF_unpackBE16(&payload[off], &(crsf->VTX.frequency_MHz));
            UPDATE_FRESHNESS(VTX);
            break;
#endif

#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BAROMETER:
            off += CRSF_unpackBE32(&payload[off], &(crsf->Barometer.pressure_pa));
            (void)CRSF_unpackBE32(&payload[off], &(crsf->Barometer.baro_temp));
            UPDATE_FRESHNESS(BAROMETER);
            break;
#endif

#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_MAGNETOMETER:
            off += CRSF_unpackBE16(&payload[off], &(crsf->Magnetometer.field_x));
            off += CRSF_unpackBE16(&payload[off], &(crsf->Magnetometer.field_y));
            (void)CRSF_unpackBE16(&payload[off], &(crsf->Magnetometer.field_z));
            UPDATE_FRESHNESS(MAGNETOMETER);
            break;
#endif

#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_ACCEL_GYRO:
            off += CRSF_unpackBE32(&payload[off], &(crsf->AccelGyro.sample_time));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.gyro_x));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.gyro_y));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.gyro_z));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.acc_x));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.acc_y));
            off += CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.acc_z));
            (void)CRSF_unpackBE16(&payload[off], &(crsf->AccelGyro.gyro_temp));
            UPDATE_FRESHNESS(ACCEL_GYRO);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS
            PROCESS_FRAME(LINK_STATISTICS, LinkStatistics);
            UPDATE_FRESHNESS(LINK_STATISTICS);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_REPEATER
            PROCESS_FRAME(LINK_STATISTICS_REPEATER, LinkStatisticsRepeater);
            UPDATE_FRESHNESS(LINK_STATISTICS_REPEATER);
            break;
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_RC_CHANNELS_PACKED:
            CRSF_unpackRC(payload, &(crsf->RC));
            UPDATE_FRESHNESS(RC_CHANNELS_PACKED);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_RX
        case CRSF_FRAMETYPE_LINK_STATISTICS_RX:
            /* legacy frames do not carry rssi_ant2_db / active_antenna: they read as 0 */
            (void)memset(&(crsf->LinkStatisticsRX), 0x00, sizeof(CRSF_LinkStatisticsRX_t));
            (void)memcpy(&(crsf->LinkStatisticsRX), payload, ((size_t)payloadLength < sizeof(CRSF_LinkStatisticsRX_t)) ? payloadLength : sizeof(CRSF_LinkStatisticsRX_t));
            UPDATE_FRESHNESS(LINK_STATISTICS_RX);
            break;
#endif

#if CRSF_TEL_ENABLE_LINK_STATISTICS_TX
        case CRSF_FRAMETYPE_LINK_STATISTICS_TX:
            /* legacy frames do not carry rssi_ant2_db / active_antenna: they read as 0 */
            (void)memset(&(crsf->LinkStatisticsTX), 0x00, sizeof(CRSF_LinkStatisticsTX_t));
            (void)memcpy(&(crsf->LinkStatisticsTX), payload, ((size_t)payloadLength < sizeof(CRSF_LinkStatisticsTX_t)) ? payloadLength : sizeof(CRSF_LinkStatisticsTX_t));
            UPDATE_FRESHNESS(LINK_STATISTICS_TX);
            break;
#endif

#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_ATTITUDE:
            off += CRSF_unpackBE16(payload, &(crsf->Attitude.pitch));
            off += CRSF_unpackBE16(&payload[off], &(crsf->Attitude.roll));
            (void)CRSF_unpackBE16(&payload[off], &(crsf->Attitude.yaw));
            UPDATE_FRESHNESS(ATTITUDE);
            break;
#endif

#if CRSF_TEL_ENABLE_MAVLINK_FC
            PROCESS_FRAME(MAVLINK_FC, MAVLinkFC);
            off += CRSF_unpackBE16(payload, &(crsf->MAVLinkFC.airspeed));
            off += sizeof(uint8_t);
            (void)CRSF_unpackBE32(&payload[off], &(crsf->MAVLinkFC.custom_mode));
            UPDATE_FRESHNESS(MAVLINK_FC);
            break;
#endif

#if CRSF_TEL_ENABLE_FLIGHT_MODE
        case CRSF_FRAMETYPE_FLIGHT_MODE:
            (void)CRSF_unpackString(payload, crsf->FlightMode.flight_mode, CRSF_MAX_FLIGHT_MODE_NAME_LEN, payloadLength - off);
            UPDATE_FRESHNESS(FLIGHT_MODE);
            break;
#endif

#if CRSF_TEL_ENABLE_ESP_NOW_MESSAGES
            PROCESS_FRAME(ESP_NOW_MESSAGES, ESPNowMessages);
            UPDATE_FRESHNESS(ESP_NOW_MESSAGES);
            break;
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
            PROCESS_FRAME(DEVICE_PING, Ping);
            UPDATE_FRESHNESS(DEVICE_PING);
            break;

        case CRSF_FRAMETYPE_DEVICE_INFO: {
            crsf->DeviceInfo.dest_address = payload[off];
            off++;
            crsf->DeviceInfo.origin_address = payload[off];
            off++;
            off += CRSF_unpackString(&payload[off], crsf->DeviceInfo.Device_name, CRSF_MAX_DEVICE_NAME_LEN, payloadLength - off - 14U);
            off += CRSF_unpackBE32(&payload[off], &(crsf->DeviceInfo.Serial_number));
            off += CRSF_unpackBE32(&payload[off], &(crsf->DeviceInfo.Hardware_ID));
            off += CRSF_unpackBE32(&payload[off], &(crsf->DeviceInfo.Firmware_ID));
            crsf->DeviceInfo.Parameters_total = payload[off];
            off++;
            crsf->DeviceInfo.Parameter_version_number = payload[off];
            UPDATE_FRESHNESS(DEVICE_INFO);
            break;
        }
        case CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY:
            crsf->ParamSettingsEntry.dest_address = payload[off];
            off++;
            crsf->ParamSettingsEntry.origin_address = payload[off];
            off++;
            crsf->ParamSettingsEntry.Parameter_number = payload[off];
            off++;
            crsf->ParamSettingsEntry.Parameter_chunks_remaining = payload[off];
            off++;
            crsf->ParamSettingsEntry.chunk_len = (uint8_t)(payloadLength - off);
            (void)memcpy(crsf->ParamSettingsEntry.chunk_data, &payload[off], crsf->ParamSettingsEntry.chunk_len);
            UPDATE_FRESHNESS(PARAMETER_SETTINGS_ENTRY);
            break;

            PROCESS_FRAME(PARAMETER_READ, ParamRead);
            UPDATE_FRESHNESS(PARAMETER_READ);
            break;

        case CRSF_FRAMETYPE_PARAMETER_WRITE:
            (void)memcpy(&(crsf->ParamWrite), payload, payloadLength < (CRSF_MAX_PARAM_DATA_LEN + 3U) ? payloadLength : (CRSF_MAX_PARAM_DATA_LEN + 3U));
            UPDATE_FRESHNESS(PARAMETER_WRITE);
            break;
#endif

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_COMMAND:
            if (payload[payloadLength - 1U] != CRSF_calcChecksumCMD(&payload[-1], payloadLength)) {
                return CRSF_ERROR_CMD_CHECKSUM_FAIL;
            }
            crsf->Command.dest_address = payload[off];
            off++;
            crsf->Command.origin_address = payload[off];
            off++;
            crsf->Command.Command_ID = (CRSF_CommandID_t)payload[off];
            off++;
            if (CRSF_decodeCommandPayload(crsf->Command.Command_ID, &(crsf->Command.payload), &payload[off], payloadLength - 4U) != CRSF_SUCCESS) {
                return CRSF_ERROR_TYPE_LENGTH;
            };

#if CRSF_ENABLE_STATS
            crsf->Stats.commands_rx++;
#endif
            UPDATE_FRESHNESS(COMMAND);
            break;

#endif

#if CRSF_TEL_ENABLE_MAVLINK_ENVELOPE
        case CRSF_FRAMETYPE_MAVLINK_ENVELOPE: {
            /* Header byte: total_chunks in high nibble (bits 4-7), current_chunk in low nibble (bits 0-3) */
            /* data_size must not exceed the bytes actually carried by this frame (the CRC only covers those) */
            if (payload[1] > (payloadLength - 2U)) {
#if CRSF_ENABLE_STATS
                crsf->Stats.frames_bad_len++;
#endif
                return CRSF_ERROR_TYPE_LENGTH;
            }
            crsf->MAVLinkEnv.total_chunks = (payload[0] >> 4U) & 0x0FU;
            crsf->MAVLinkEnv.current_chunk = payload[0] & 0x0FU;
            uint8_t dataSize = (payload[1] > CRSF_MAX_MAVLINK_PAYLOAD) ? CRSF_MAX_MAVLINK_PAYLOAD : payload[1];
            crsf->MAVLinkEnv.data_size = dataSize;
            (void)memcpy(crsf->MAVLinkEnv.data, &payload[2U], dataSize);
            UPDATE_FRESHNESS(MAVLINK_ENVELOPE);
            break;
        }
#endif

#if CRSF_TEL_ENABLE_MAVLINK_STATUS
        case CRSF_FRAMETYPE_MAVLINK_STATUS:
            off += CRSF_unpackBE32(&payload[off], &(crsf->MAVLinkStat.sensor_present));
            off += CRSF_unpackBE32(&payload[off], &(crsf->MAVLinkStat.sensor_enabled));
            (void)CRSF_unpackBE32(&payload[off], &(crsf->MAVLinkStat.sensor_health));
            UPDATE_FRESHNESS(MAVLINK_STATUS);
            break;
#endif
        default: (void)payload;
#if CRSF_ENABLE_STATS
            crsf->Stats.frames_unsupported++;
#endif
            return CRSF_ERROR_INVALID_FRAME;
    }
    return CRSF_SUCCESS;
}

#if CRSF_ENABLE_STATS
void CRSF_getStats(const CRSF_t* crsf, CRSF_Stats_t* stats) {
    if (!crsf || !stats) {
        return;
    }
    *stats = crsf->Stats;
}

void CRSF_resetStats(CRSF_t* crsf) {
    if (!crsf) {
        return;
    }
    (void)memset(&(crsf->Stats), 0x00, sizeof(crsf->Stats));
}
#endif

#if CRSF_ENABLE_FRESHNESS_CHECK
uint8_t CRSF_isFrameFresh(const CRSF_t* crsf, uint8_t frame_type, uint32_t max_age_ms) {
    if (!crsf || !crsf->getTimestamp_ms) {
        return 0;
    }
    if (frame_type >= (uint8_t)CRSF_TRACKED_FRAME_TYPES) {
        return 0;
    }

    return (crsf->getTimestamp_ms() - crsf->_packet_times[frame_type]) <= max_age_ms;
}
#endif

/* Private Functions ---------------------------------------------------------*/

static uint8_t CRSF_validateFrameLength(CRSF_FrameType_t type, uint8_t payloadLength) {
    switch (type) {
#if CRSF_TEL_ENABLE_GPS && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS: return (payloadLength >= CRSF_WIRE_SIZE_GPS);
#endif
#if CRSF_TEL_ENABLE_GPS_TIME && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS_TIME: return (payloadLength >= CRSF_WIRE_SIZE_GPS_TIME);
#endif
#if CRSF_TEL_ENABLE_GPS_EXTENDED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS_EXTENDED: return (payloadLength >= CRSF_WIRE_SIZE_GPS_EXTENDED);
#endif
#if CRSF_TEL_ENABLE_GPS_HOME && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_GPS_HOME: return (payloadLength >= CRSF_WIRE_SIZE_GPS_HOME);
#endif
#if CRSF_TEL_ENABLE_VARIO && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_VARIO: return (payloadLength >= CRSF_WIRE_SIZE_VARIO);
#endif
#if CRSF_TEL_ENABLE_BATTERY_SENSOR && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BATTERY_SENSOR: return (payloadLength >= CRSF_WIRE_SIZE_BATTERY_SENSOR);
#endif
#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BAROALT_VSPEED: return (payloadLength >= CRSF_WIRE_SIZE_BAROALT_VSPEED);
#endif
#if CRSF_TEL_ENABLE_AIRSPEED && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_AIRSPEED: return (payloadLength >= CRSF_WIRE_SIZE_AIRSPEED);
#endif
#if CRSF_TEL_ENABLE_HEARTBEAT
        case CRSF_FRAMETYPE_HEARTBEAT: return (payloadLength >= CRSF_WIRE_SIZE_HEARTBEAT);
#endif
#if CRSF_TEL_ENABLE_RPM && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_RPM: return (payloadLength >= CRSF_WIRE_SIZE_RPM_MIN);
#endif
#if CRSF_TEL_ENABLE_TEMPERATURE && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_TEMPERATURE: return (payloadLength >= CRSF_WIRE_SIZE_TEMPERATURE_MIN);
#endif
#if CRSF_TEL_ENABLE_VOLTAGES && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_VOLTAGES: return (payloadLength >= CRSF_WIRE_SIZE_VOLTAGES_MIN);
#endif
#if CRSF_TEL_ENABLE_VTX && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_VTX: return (payloadLength >= CRSF_WIRE_SIZE_VTX);
#endif
#if CRSF_TEL_ENABLE_BAROMETER && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_BAROMETER: return (payloadLength >= CRSF_WIRE_SIZE_BAROMETER);
#endif
#if CRSF_TEL_ENABLE_MAGNETOMETER && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_MAGNETOMETER: return (payloadLength >= CRSF_WIRE_SIZE_MAGNETOMETER);
#endif
#if CRSF_TEL_ENABLE_ACCEL_GYRO && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_ACCEL_GYRO: return (payloadLength >= CRSF_WIRE_SIZE_ACCEL_GYRO);
#endif
#if CRSF_TEL_ENABLE_LINK_STATISTICS
        case CRSF_FRAMETYPE_LINK_STATISTICS: return (payloadLength >= CRSF_WIRE_SIZE_LINK_STATISTICS);
#endif
#if CRSF_TEL_ENABLE_LINK_STATISTICS_REPEATER
        case CRSF_FRAMETYPE_LINK_STATISTICS_REPEATER: return (payloadLength >= CRSF_WIRE_SIZE_LINK_STATISTICS_REPEATER);
#endif
#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
        case CRSF_FRAMETYPE_RC_CHANNELS_PACKED: return (payloadLength >= CRSF_WIRE_SIZE_RC_CHANNELS_PACKED);
#endif
#if CRSF_TEL_ENABLE_LINK_STATISTICS_RX
        case CRSF_FRAMETYPE_LINK_STATISTICS_RX: return (payloadLength >= CRSF_WIRE_SIZE_LINK_STATISTICS_RX_MIN);
#endif
#if CRSF_TEL_ENABLE_LINK_STATISTICS_TX
        case CRSF_FRAMETYPE_LINK_STATISTICS_TX: return (payloadLength >= CRSF_WIRE_SIZE_LINK_STATISTICS_TX_MIN);
#endif
#if CRSF_TEL_ENABLE_ATTITUDE && defined(CRSF_CONFIG_TX)
        case CRSF_FRAMETYPE_ATTITUDE: return (payloadLength >= CRSF_WIRE_SIZE_ATTITUDE);
#endif
#if CRSF_TEL_ENABLE_MAVLINK_FC
        case CRSF_FRAMETYPE_MAVLINK_FC: return (payloadLength >= CRSF_WIRE_SIZE_MAVLINK_FC);
#endif
#if CRSF_TEL_ENABLE_FLIGHT_MODE
        case CRSF_FRAMETYPE_FLIGHT_MODE: return (payloadLength >= CRSF_WIRE_SIZE_FLIGHT_MODE_MIN);
#endif
#if CRSF_TEL_ENABLE_ESP_NOW_MESSAGES
        case CRSF_FRAMETYPE_ESP_NOW_MESSAGES: return (payloadLength >= CRSF_WIRE_SIZE_ESP_NOW_MESSAGES);
#endif
#if CRSF_TEL_ENABLE_PARAMETER_GROUP
        case CRSF_FRAMETYPE_DEVICE_PING: return (payloadLength >= CRSF_WIRE_SIZE_PING);
        case CRSF_FRAMETYPE_DEVICE_INFO: return (payloadLength >= CRSF_WIRE_SIZE_DEVICE_INFO_MIN);
        case CRSF_FRAMETYPE_PARAMETER_SETTINGS_ENTRY: return (payloadLength >= CRSF_WIRE_SIZE_PARAM_ENTRY_MIN);
        case CRSF_FRAMETYPE_PARAMETER_READ: return (payloadLength >= CRSF_WIRE_SIZE_PARAM_READ);
        case CRSF_FRAMETYPE_PARAMETER_WRITE: return (payloadLength >= CRSF_WIRE_SIZE_PARAM_WRITE_MIN);
#endif
#if CRSF_ENABLE_COMMAND
        case CRSF_FRAMETYPE_COMMAND: return (payloadLength >= CRSF_WIRE_SIZE_COMMAND_MIN);
#endif
#if CRSF_TEL_ENABLE_MAVLINK_ENVELOPE
        case CRSF_FRAMETYPE_MAVLINK_ENVELOPE: return (payloadLength >= CRSF_WIRE_SIZE_MAVLINK_ENV_MIN);
#endif
#if CRSF_TEL_ENABLE_MAVLINK_STATUS
        case CRSF_FRAMETYPE_MAVLINK_STATUS: return (payloadLength >= CRSF_WIRE_SIZE_MAVLINK_STATUS);
#endif
        default: break;
    }
    return (payloadLength <= CRSF_MAX_PAYLOAD_LEN);
}

#if CRSF_ENABLE_ADDRESS_VALIDATION
static CRSF_Status_t CRSF_isValidAddress(CRSF_Address_t addr) {
    switch (addr) {
        case CRSF_ADDRESS_BROADCAST:
        case CRSF_ADDRESS_CLOUD:
        case CRSF_ADDRESS_USB:
        case CRSF_ADDRESS_BLUETOOTH_MODULE:
        case CRSF_ADDRESS_WIFI_RECEIVER:
        case CRSF_ADDRESS_VIDEO_RECEIVER:
        case CRSF_ADDRESS_TBS_CORE_PNP_PRO:
        case CRSF_ADDRESS_RESERVED1:
        case CRSF_ADDRESS_ESC_1:
        case CRSF_ADDRESS_ESC_2:
        case CRSF_ADDRESS_ESC_3:
        case CRSF_ADDRESS_ESC_4:
        case CRSF_ADDRESS_ESC_5:
        case CRSF_ADDRESS_ESC_6:
        case CRSF_ADDRESS_ESC_7:
        case CRSF_ADDRESS_ESC_8:
        case CRSF_ADDRESS_CROSSFIRE_RESERVED1:
        case CRSF_ADDRESS_CROSSFIRE_RESERVED2:
        case CRSF_ADDRESS_CURRENT_SENSOR:
        case CRSF_ADDRESS_GPS:
        case CRSF_ADDRESS_TBS_BLACKBOX:
        case CRSF_ADDRESS_FLIGHT_CONTROLLER:
        case CRSF_ADDRESS_RESERVED2:
        case CRSF_ADDRESS_RACE_TAG:
        case CRSF_ADDRESS_VTX:
        case CRSF_ADDRESS_RADIO_TRANSMITTER:
        case CRSF_ADDRESS_REPEATER_RECEIVER:
        case CRSF_ADDRESS_CRSF_RECEIVER:
        case CRSF_ADDRESS_REPEATER_TRANSMITTER:
        case CRSF_ADDRESS_CRSF_TRANSMITTER:
        case CRSF_ADDRESS_ELRS_LUA: return CRSF_SUCCESS;
        default:
            /* Dynamic address space for NAT (0x20-0x7F) */
            if (((uint8_t)addr >= CRSF_ADDRESS_NAT_MIN) && ((uint8_t)addr <= CRSF_ADDRESS_NAT_MAX)) {
                return CRSF_SUCCESS;
            }
            return CRSF_ERROR_ADDR;
    }
}
#endif

#if CRSF_USE_BAROALT_LUT && CRSF_TEL_ENABLE_BAROALT_VSPEED
/**
 * Vertical speed unpack LUT: index = abs(packed), value = abs(cm/s).
 * Generated from: round((exp(i * 0.026) - 1.0) * 100) for i = 0..127.
 * Kl = 100, Kr = 0.026 (matches spec constants).
 */
static const uint16_t CRSF_VSPEED_LUT[129] = {0,    3,    5,    8,    11,   14,   17,   20,   23,   26,   30,   33,   37,   40,   44,   48,   52,   56,   60,   64,   68,   73,
                                              77,   82,   87,   92,   97,   102,  107,  113,  118,  124,  130,  136,  142,  148,  155,  162,  169,  176,  183,  190,  198,  206,
                                              214,  222,  231,  239,  248,  258,  267,  277,  287,  297,  307,  318,  329,  340,  352,  364,  376,  388,  401,  414,  428,  442,
                                              456,  471,  486,  501,  517,  533,  550,  567,  585,  603,  621,  640,  660,  680,  700,  722,  743,  765,  788,  812,  836,  860,
                                              886,  911,  938,  965,  994,  1022, 1052, 1082, 1113, 1145, 1178, 1212, 1246, 1282, 1318, 1356, 1394, 1433, 1474, 1515, 1558, 1601,
                                              1646, 1692, 1739, 1788, 1838, 1889, 1941, 1995, 2050, 2107, 2165, 2224, 2286, 2348, 2413, 2479, 2547, 2617, 2688};

/**
 * Binary search on CRSF_VSPEED_LUT for the nearest packed value.
 * Returns the index (0–127) whose LUT entry is closest to abs_vs.
 */
static uint8_t CRSF_findPackedVSpeed(uint16_t abs_vs) {
    if (abs_vs >= CRSF_VSPEED_LUT[127]) {
        return 127U;
    }
    uint8_t lo = 0U;
    uint8_t hi = 127U;
    while ((uint8_t)(lo + 1U) < hi) {
        uint8_t mid = (uint8_t)((lo + hi) / 2U);
        if (CRSF_VSPEED_LUT[mid] <= abs_vs) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return ((abs_vs - CRSF_VSPEED_LUT[lo]) <= (CRSF_VSPEED_LUT[hi] - abs_vs)) ? lo : hi;
}
#endif /* CRSF_USE_BAROALT_LUT && CRSF_TEL_ENABLE_BAROALT_VSPEED */

#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_RX)
static void CRSF_packBaroAltVSpeed(uint8_t* payload, const CRSF_BaroAlt_VS_t* baroAltVS) {

    // Pack altitude (integer-only, unchanged)
    uint16_t altPacked;
    if (baroAltVS->altitude < -10000) {
        altPacked = 0;
    } else if (baroAltVS->altitude < 22768) {
        altPacked = baroAltVS->altitude + 10000;
    } else if (baroAltVS->altitude > 327655) {
        altPacked = 0xFFFEU;
    } else {
        altPacked = ((baroAltVS->altitude + 5) / 10) | 0x8000;
    }

    // Pack vertical speed
    int8_t vsPacked;
#if CRSF_USE_BAROALT_LUT
    if (baroAltVS->vertical_speed == 0) {
        vsPacked = 0;
    } else {
        uint8_t idx = CRSF_findPackedVSpeed((uint16_t)ABS(baroAltVS->vertical_speed));
        int32_t vsRaw = (int32_t)idx * SIGN(baroAltVS->vertical_speed);
        vsPacked = (int8_t)vsRaw;
    }
#else
    const float Kl = 100.0f;
    const float Kr = 0.026f;
    if (baroAltVS->vertical_speed == 0) {
        vsPacked = 0;
    } else {
        float vsAbs = roundf(logf((ABS((float)baroAltVS->vertical_speed) / Kl) + 1.0f) / Kr);
        if (vsAbs > 127.0f) {
            vsAbs = 127.0f;
        }
        vsPacked = (int8_t)(vsAbs * (float)SIGN(baroAltVS->vertical_speed));
    }
#endif /* CRSF_USE_BAROALT_LUT */

    payload[0] = (uint8_t)((altPacked >> 8U) & 0xFFU);
    payload[1] = (uint8_t)(altPacked & 0xFFU);
    payload[2] = (uint8_t)(vsPacked);
}
#endif

#if CRSF_TEL_ENABLE_BAROALT_VSPEED && defined(CRSF_CONFIG_TX)
static void CRSF_unpackBaroAltVSpeed(const uint8_t* payload, CRSF_BaroAlt_VS_t* baroAltVS) {

    uint16_t altPacked = (uint16_t)(payload[1] | (payload[0] << 8U));
    int8_t vsPacked = (int8_t)payload[2];

    // Unpack altitude (integer-only, unchanged)
    if ((altPacked & 0x8000U) != 0U) {
        const uint16_t altRaw = altPacked & 0x7FFFU;
        baroAltVS->altitude = (int32_t)altRaw * 10;
    } else {
        baroAltVS->altitude = (int32_t)altPacked - 10000;
    }
    // Unpack vertical speed
#if CRSF_USE_BAROALT_LUT
    if (vsPacked == 0) {
        baroAltVS->vertical_speed = 0;
    } else {
        int32_t vsLut = (int32_t)CRSF_VSPEED_LUT[ABS(vsPacked)] * SIGN(vsPacked);
        baroAltVS->vertical_speed = (int16_t)vsLut;
    }
#else
    const float Kl = 100.0f;
    const float Kr = 0.026f;
    float vsExp = (expf(ABS((float)vsPacked) * Kr) - 1.0f) * Kl * (float)SIGN(vsPacked);
    baroAltVS->vertical_speed = (int16_t)vsExp;
#endif /* CRSF_USE_BAROALT_LUT */
}
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
static void CRSF_packRC(uint8_t* payload, const CRSF_RC_Channels_t* rc) {
#if CRSF_USE_PACKED_RC_BITFIELDS
    CRSF_RC_Packed_t packed;
    packed.ch0 = CRSF_RCUsToTicks(rc->channels[0]);
    packed.ch1 = CRSF_RCUsToTicks(rc->channels[1]);
    packed.ch2 = CRSF_RCUsToTicks(rc->channels[2]);
    packed.ch3 = CRSF_RCUsToTicks(rc->channels[3]);
    packed.ch4 = CRSF_RCUsToTicks(rc->channels[4]);
    packed.ch5 = CRSF_RCUsToTicks(rc->channels[5]);
    packed.ch6 = CRSF_RCUsToTicks(rc->channels[6]);
    packed.ch7 = CRSF_RCUsToTicks(rc->channels[7]);
    packed.ch8 = CRSF_RCUsToTicks(rc->channels[8]);
    packed.ch9 = CRSF_RCUsToTicks(rc->channels[9]);
    packed.ch10 = CRSF_RCUsToTicks(rc->channels[10]);
    packed.ch11 = CRSF_RCUsToTicks(rc->channels[11]);
    packed.ch12 = CRSF_RCUsToTicks(rc->channels[12]);
    packed.ch13 = CRSF_RCUsToTicks(rc->channels[13]);
    packed.ch14 = CRSF_RCUsToTicks(rc->channels[14]);
    packed.ch15 = CRSF_RCUsToTicks(rc->channels[15]);
    (void)memcpy(payload, &packed, sizeof(packed));
#else
    uint32_t bitBuf = 0;
    uint8_t bitCnt = 0;
    uint8_t* p = payload;

    for (uint8_t ii = 0; ii < (uint8_t)CRSF_RC_CHANNELS; ii++) {
        // Map 1000..2000us <-> 172..1811 (11-bit)
        int32_t ticks = CRSF_RCUsToTicks(rc->channels[ii]);
        uint16_t val = (uint16_t)ticks;
        bitBuf |= ((uint32_t)val & 0x7FFU) << bitCnt;
        bitCnt += 11U;

        while (bitCnt >= 8U) {
            *p = (uint8_t)bitBuf;
            p++;
            bitBuf >>= 8;
            bitCnt -= 8U;
        }
    }
#endif /* CRSF_USE_PACKED_RC_BITFIELDS */
}
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
static void CRSF_unpackRC(const uint8_t* payload, CRSF_RC_Channels_t* rc) {
#if CRSF_USE_PACKED_RC_BITFIELDS
    CRSF_RC_Packed_t packed;
    (void)memcpy(&packed, payload, sizeof(packed));
    rc->channels[0] = CRSF_RCTicksToUs(packed.ch0);
    rc->channels[1] = CRSF_RCTicksToUs(packed.ch1);
    rc->channels[2] = CRSF_RCTicksToUs(packed.ch2);
    rc->channels[3] = CRSF_RCTicksToUs(packed.ch3);
    rc->channels[4] = CRSF_RCTicksToUs(packed.ch4);
    rc->channels[5] = CRSF_RCTicksToUs(packed.ch5);
    rc->channels[6] = CRSF_RCTicksToUs(packed.ch6);
    rc->channels[7] = CRSF_RCTicksToUs(packed.ch7);
    rc->channels[8] = CRSF_RCTicksToUs(packed.ch8);
    rc->channels[9] = CRSF_RCTicksToUs(packed.ch9);
    rc->channels[10] = CRSF_RCTicksToUs(packed.ch10);
    rc->channels[11] = CRSF_RCTicksToUs(packed.ch11);
    rc->channels[12] = CRSF_RCTicksToUs(packed.ch12);
    rc->channels[13] = CRSF_RCTicksToUs(packed.ch13);
    rc->channels[14] = CRSF_RCTicksToUs(packed.ch14);
    rc->channels[15] = CRSF_RCTicksToUs(packed.ch15);
#else
    uint32_t bitBuf = 0;
    uint8_t bitCnt = 0;
    const uint8_t* p = payload;

    for (uint8_t ii = 0; ii < (uint8_t)CRSF_RC_CHANNELS; ii++) {
        while (bitCnt < 11U) {
            bitBuf |= ((uint32_t)(*p++)) << bitCnt;
            bitCnt += 8U;
        }
        // Map 1000..2000us <-> 172..1811 (11-bit)
        rc->channels[ii] = CRSF_RCTicksToUs((uint16_t)(bitBuf & 0x7FFU));
        bitBuf >>= 11U;
        bitCnt -= 11U;
    }
#endif /* CRSF_USE_PACKED_RC_BITFIELDS */
}
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static CRSF_Status_t CRSF_encodeParamEntry(CRSF_ParamType_t type, const CRSF_ParamEntry_t* in, uint8_t* payload, uint8_t capacity, uint8_t* length) {
    uint8_t off = 0;

    switch (type) {

        case CRSF_PARAM_FLOAT: {
            off += CRSF_packBE32(&payload[off], in->f.value);
            off += CRSF_packBE32(&payload[off], in->f.min);
            off += CRSF_packBE32(&payload[off], in->f.max);
            off += CRSF_packBE32(&payload[off], in->f.def);
            payload[off] = in->f.precision;
            off++;
            off += CRSF_packBE32(&payload[off], in->f.step);
            off += CRSF_packString(&payload[off], in->f.units, 5U, capacity - off);
            break;
        }

        case CRSF_PARAM_TEXT_SELECTION: {
            off += CRSF_packString(&payload[off], in->sel.options, CRSF_MAX_PARAM_STRING_LENGTH, capacity - ((4U * sizeof(uint8_t)) + 1U));
            payload[off] = in->sel.value;
            off++;
            payload[off] = in->sel.min;
            off++;
            payload[off] = in->sel.max;
            off++;
            payload[off] = in->sel.def;
            off++;
            off += CRSF_packString(&payload[off], in->sel.units, 5U, capacity - off);
            break;
        }

        case CRSF_PARAM_STRING: {
            /* The spec always carries String_max_length after the value (has_max_len is decode-only) */
            off += CRSF_packString(&payload[off], in->str.value, CRSF_MAX_PARAM_STRING_LENGTH, capacity - 1U);
            payload[off] = in->str.max_len;
            off++;
            break;
        }

        case CRSF_PARAM_FOLDER: {
            if (in->folder.childrenCnt > sizeof(in->folder.children)) {
                return CRSF_ERROR_TYPE_LENGTH; // more children than the folder struct holds
            }
            (void)memcpy(&payload[off], in->folder.children, in->folder.childrenCnt);
            off += in->folder.childrenCnt;
            payload[off] = 0xFF;
            off++;
            break;
        }

        case CRSF_PARAM_INFO: off += CRSF_packString(&payload[off], in->info.text, CRSF_MAX_PARAM_STRING_LENGTH, capacity); break;

        case CRSF_PARAM_COMMAND:
            payload[off] = (uint8_t)in->cmd.status;
            off++;
            payload[off] = in->cmd.timeout;
            off++;
            off += CRSF_packString(&payload[off], in->cmd.info, CRSF_MAX_PARAM_STRING_LENGTH, capacity - off);
            break;

        case CRSF_PARAM_OUT_OF_RANGE:
            break; // no value

        /*case CRSF_PARAM_INT8:
        case CRSF_PARAM_UINT8:
        case CRSF_PARAM_INT16:
        case CRSF_PARAM_UINT16:
        case CRSF_PARAM_INT32:
        case CRSF_PARAM_UINT32:*/
        default: return CRSF_ERROR_INVALID_FRAME;
    }

    *length += off;
    return CRSF_SUCCESS;
}
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static CRSF_Status_t CRSF_decodeParamEntry(CRSF_ParamType_t type, CRSF_ParamEntry_t* out, const uint8_t* payload, uint8_t length) {
    if ((type != CRSF_PARAM_OUT_OF_RANGE) && (length < 1U)) {
        return CRSF_ERROR_TYPE_LENGTH;
    }
    uint8_t off = 0;
    switch (type) {

        case CRSF_PARAM_FLOAT: {
            if (length < (off + (4U * 4U) + 1U + 4U)) {
                return CRSF_ERROR_TYPE_LENGTH; // cur,min,max,def,prec,step
            }
            off += CRSF_unpackBE32(&payload[off], &(out->f.value));
            off += CRSF_unpackBE32(&payload[off], &(out->f.min));
            off += CRSF_unpackBE32(&payload[off], &(out->f.max));
            off += CRSF_unpackBE32(&payload[off], &(out->f.def));
            out->f.precision = payload[off];
            off++;
            off += CRSF_unpackBE32(&payload[off], &(out->f.step));
            (void)CRSF_unpackString(&payload[off], out->f.units, 5U, length - off);
            break;
        }

        case CRSF_PARAM_TEXT_SELECTION:
            if (length < (off + 2U)) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            off += CRSF_unpackString(&payload[off], out->sel.options, CRSF_MAX_PARAM_STRING_LENGTH, length - off);
            if (off >= length) {
                return CRSF_ERROR_TYPE_LENGTH; // current value byte missing
            }
            out->sel.value = payload[off];
            off++;
            out->sel.hasOptData = 0U;
            if ((off + 3U) < length) {
                out->sel.hasOptData = 1U;
                out->sel.min = payload[off];
                off++;
                out->sel.max = payload[off];
                off++;
                out->sel.def = payload[off];
                off++;
                (void)CRSF_unpackString(&payload[off], out->sel.units, 5U, length - off);
            }
            break;

        case CRSF_PARAM_STRING:
            off += CRSF_unpackString(&payload[off], out->str.value, CRSF_MAX_PARAM_STRING_LENGTH, length - off);
            if (off < length) {
                out->str.has_max_len = 1U;
                out->str.max_len = payload[off];
            } else {
                out->str.has_max_len = 0U;
                out->str.max_len = 0;
            }
            break;

        case CRSF_PARAM_FOLDER: {
            out->folder.childrenCnt = 0;
            for (uint8_t ii = 0; ii < length; ii++) {
                if (payload[off] == 0xFFU) {
                    break;
                }
                if (ii >= sizeof(out->folder.children)) {
                    return CRSF_ERROR_TYPE_LENGTH; // more children than the folder struct can hold
                }
                out->folder.children[ii] = payload[off];
                off++;
                out->folder.childrenCnt++;
            }
            break;
        }

        case CRSF_PARAM_INFO:
            /* an empty info string (single NUL) is valid, an unterminated one is truncated */
            if (memchr(&payload[off], 0, length - off) == NULL) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            (void)CRSF_unpackString(&payload[off], out->info.text, CRSF_MAX_PARAM_STRING_LENGTH, length - off);
            break;

        case CRSF_PARAM_COMMAND:
            if (length < (off + 2U)) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->cmd.status = (CRSF_ParamEntryCommandStatus_t)payload[off];
            off++;
            out->cmd.timeout = payload[off];
            off++;
            (void)CRSF_unpackString(&payload[off], out->cmd.info, CRSF_MAX_PARAM_STRING_LENGTH, length - off);
            break;

        case CRSF_PARAM_OUT_OF_RANGE:
            break; // end of parameter list / requested number out of range: no value

        /*case CRSF_PARAM_INT8:
        case CRSF_PARAM_UINT8:
        case CRSF_PARAM_INT16:
        case CRSF_PARAM_UINT16:
        case CRSF_PARAM_INT32:
        case CRSF_PARAM_UINT32:*/
        default: return CRSF_ERROR_INVALID_FRAME;
    }
    return CRSF_SUCCESS;
}
#endif

#if CRSF_TEL_ENABLE_PARAMETER_GROUP
static CRSF_Status_t CRSF_serializeParamEntry(const CRSF_ParamSettingsEntry_t* entry, uint8_t* data, uint8_t capacity, uint8_t* length) {
    uint8_t off = 0;
    data[off] = entry->parent;
    off++;
    data[off] = entry->type.byte;
    off++;
    off += CRSF_packString(&data[off], entry->name, CRSF_MAX_PARAM_STRING_LENGTH, capacity - off);
    CRSF_Status_t retStatus = CRSF_encodeParamEntry(entry->type.v, &(entry->payload), &data[off], capacity - off, &off);
    if (retStatus == CRSF_SUCCESS) {
        *length = off;
    }
    return retStatus;
}

CRSF_Status_t CRSF_parseParamEntry(CRSF_ParamSettingsEntry_t* entry, const uint8_t* data, uint8_t length) {
    if (!entry || !data) {
        return CRSF_ERROR_NULL_POINTER;
    }
    if (length < 2U) {
        return CRSF_ERROR_TYPE_LENGTH; // parent + type
    }
    uint8_t off = 0;
    entry->parent = data[off];
    off++;
    entry->type.byte = data[off];
    off++;
    off += CRSF_unpackString(&data[off], entry->name, CRSF_MAX_PARAM_STRING_LENGTH, length - off);
    return CRSF_decodeParamEntry(entry->type.v, &(entry->payload), &data[off], length - off);
}
#endif

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_TX)
static CRSF_Status_t CRSF_encodeCommandPayload(CRSF_CommandID_t commandID, const CRSF_CommandPayload_t* in, uint8_t* payload, uint8_t* length) {
    uint8_t off = 0;

    switch (commandID) {
        case CRSF_CMDID_COMMAND_ACK:
            payload[off] = in->ACK.Command_ID;
            off++;
            payload[off] = in->ACK.SubCommand_ID;
            off++;
            payload[off] = in->ACK.Action;
            off++;

            // Information is a NUL-terminated string: an empty one is sent as a single NUL byte
            off += CRSF_packString(&payload[off], in->ACK.Information, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, CRSF_MAX_COMMAND_PAYLOAD - off);
            break;

        case CRSF_CMDID_FC:
            payload[off] = (uint8_t)in->FC.subCommand;
            off++;
            break;

        case CRSF_CMDID_BLUETOOTH:
            payload[off] = (uint8_t)in->Bluetooth.subCommand;
            off++;
            if (in->Bluetooth.subCommand == CRSF_CMD_BT_ENABLE) {
                payload[off] = in->Bluetooth.Enable;
                off++;
            }
            break;

        case CRSF_CMDID_OSD:
            payload[off] = (uint8_t)in->OSD.subCommand;
            off++;
            if (in->OSD.subCommand == CRSF_CMD_OSD_SEND_BUTTONS) {
                payload[off] = in->OSD.buttons;
                off++;
            }
            break;

        case CRSF_CMDID_VTX:
            payload[off] = (uint8_t)in->VTX.subCommand;
            off++;
            switch (in->VTX.subCommand) {
                case CRSF_CMD_VTX_SET_FREQUENCY: off += CRSF_packBE16(&payload[off], in->VTX.FrequencyMHz); break;
                case CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP:
                    payload[off] = in->VTX.pitModeCfg;
                    off++;
                    break;
                case CRSF_CMD_VTX_SET_DYNAMIC_POWER:
                case CRSF_CMD_VTX_SET_POWER:
                    payload[off] = in->VTX.Power_dBm;
                    off++;
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_LED:
            payload[off] = (uint8_t)in->LED.subCommand;
            off++;
            switch (in->LED.subCommand) {
                case CRSF_CMD_LED_OVERRIDE_COLOR:
                    CRSF_packHSV(&payload[off], in->LED.overrideColor.H, in->LED.overrideColor.S, in->LED.overrideColor.V);
                    off += 3U;
                    break;
                case CRSF_CMD_LED_OVERRIDE_PULSE:
                    off += CRSF_packBE16(&payload[off], in->LED.overridePulse.duration_ms);
                    CRSF_packHSV(&payload[off], in->LED.overridePulse.H_start, in->LED.overridePulse.S_start, in->LED.overridePulse.V_start);
                    off += 3U;
                    CRSF_packHSV(&payload[off], in->LED.overridePulse.H_stop, in->LED.overridePulse.S_stop, in->LED.overridePulse.V_stop);
                    off += 3U;
                    break;
                case CRSF_CMD_LED_OVERRIDE_BLINK:
                    off += CRSF_packBE16(&payload[off], in->LED.overrideBlink.interval_ms);
                    CRSF_packHSV(&payload[off], in->LED.overrideBlink.H_start, in->LED.overrideBlink.S_start, in->LED.overrideBlink.V_start);
                    off += 3U;
                    CRSF_packHSV(&payload[off], in->LED.overrideBlink.H_stop, in->LED.overrideBlink.S_stop, in->LED.overrideBlink.V_stop);
                    off += 3U;
                    break;
                case CRSF_CMD_LED_OVERRIDE_SHIFT:
                    off += CRSF_packBE16(&payload[off], in->LED.overrideShift.interval_ms);
                    CRSF_packHSV(&payload[off], in->LED.overrideShift.H, in->LED.overrideShift.S, in->LED.overrideShift.V);
                    off += 3U;
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_GENERAL:
            payload[off] = (uint8_t)in->general.subCommand;
            off++;
            switch (in->general.subCommand) {
                case CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL:
                    payload[off] = in->general.protocolSpeedProposal.port_id;
                    off++;
                    off += CRSF_packBE32(&payload[off], in->general.protocolSpeedProposal.proposed_baudrate);
                    break;
                case CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE:
                    payload[off] = in->general.protocolSpeedResponse.port_id;
                    off++;
                    payload[off] = in->general.protocolSpeedResponse.response ? 1 : 0;
                    off++;
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_CROSSFIRE:
            payload[off] = (uint8_t)in->crossfire.subCommand;
            off++;
            switch (in->crossfire.subCommand) {
                case CRSF_CMD_CF_SET_BIND_ID:
                    if (in->crossfire.setBindId.len > sizeof(in->crossfire.setBindId.bytes)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    (void)memcpy(&payload[off], in->crossfire.setBindId.bytes, in->crossfire.setBindId.len);
                    off += in->crossfire.setBindId.len;
                    break;
                case CRSF_CMD_CF_MODEL_SELECTION:
                case CRSF_CMD_CF_CURRENT_MODEL_REPLY:
                    payload[off] = in->crossfire.Model_Number;
                    off++;
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_RC_OVER_WIFI:
            payload[off] = (uint8_t)in->rcOverWiFi.subCommand;
            off++;
            break;
        case CRSF_CMDID_FLOW_CTRL:
            payload[off] = (uint8_t)in->flow.subCommand;
            off++;
            switch (in->flow.subCommand) {
                case CRSF_CMD_FLOW_SUBSCRIBE:
                    payload[off] = in->flow.Frame_type;
                    off++;
                    off += CRSF_packBE16(&payload[off], in->flow.Max_interval_time_ms);
                    break;
                case CRSF_CMD_FLOW_UNSUBSCRIBE:
                    payload[off] = in->flow.Frame_type;
                    off++;
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_SCREEN:
            payload[off] = (uint8_t)in->screen.subCommand;
            off++;
            switch (in->screen.subCommand) {
                case CRSF_CMD_SCREEN_POPUP_MESSAGE_START: {
                    uint8_t reqNextValues = CRSF_MIN_STRING_LENGTH + (2U * sizeof(uint8_t));
                    // Pack header string
                    off += CRSF_packString(&payload[off], in->screen.popupMessageStart.Header, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, CRSF_MAX_COMMAND_PAYLOAD - off - reqNextValues);

                    // Pack info message string
                    reqNextValues -= CRSF_MIN_STRING_LENGTH;
                    off +=
                        CRSF_packString(&payload[off], in->screen.popupMessageStart.Info_message, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, CRSF_MAX_COMMAND_PAYLOAD - off - reqNextValues);

                    // Pack timeout and close button option
                    payload[off] = in->screen.popupMessageStart.Max_timeout_interval;
                    off++;
                    payload[off] = in->screen.popupMessageStart.Close_button_option ? 1U : 0U;
                    off++;

                    // Additional data (optional). When it is not sent but possible values follow, an empty
                    // add_data (single NUL byte) is written so that the receiver does not read them as selectionText.
                    uint8_t writePossible = in->screen.popupMessageStart.has_possible_values ? 1U : 0U;
                    reqNextValues = (2U * CRSF_MIN_STRING_LENGTH) + (4U * sizeof(uint8_t));
                    if (in->screen.popupMessageStart.add_data.present && (in->screen.popupMessageStart.add_data.selectionText[0] != '\0')
                        && ((off + reqNextValues) <= CRSF_MAX_COMMAND_PAYLOAD)) {
                        reqNextValues -= CRSF_MIN_STRING_LENGTH;
                        off += CRSF_packString(&payload[off], in->screen.popupMessageStart.add_data.selectionText, CRSF_MAX_COMMAND_PAYLOAD_STRINGS,
                                               CRSF_MAX_COMMAND_PAYLOAD - off - reqNextValues);
                        payload[off] = in->screen.popupMessageStart.add_data.value;
                        off++;
                        payload[off] = in->screen.popupMessageStart.add_data.minValue;
                        off++;
                        payload[off] = in->screen.popupMessageStart.add_data.maxValue;
                        off++;
                        payload[off] = in->screen.popupMessageStart.add_data.defaultValue;
                        off++;
                        off += CRSF_packString(&payload[off], in->screen.popupMessageStart.add_data.unit, 5U, CRSF_MAX_COMMAND_PAYLOAD - off);
                    } else if (writePossible && ((off + 1U + CRSF_MIN_STRING_LENGTH) <= CRSF_MAX_COMMAND_PAYLOAD)) {
                        payload[off] = 0U; // empty add_data
                        off++;
                    } else {
                        writePossible = 0U; // possible values cannot be placed unambiguously
                    }
                    // Pack possible values if present
                    if (writePossible && ((off + CRSF_MIN_STRING_LENGTH) <= CRSF_MAX_COMMAND_PAYLOAD)) {
                        off += CRSF_packString(&payload[off], in->screen.popupMessageStart.possible_values, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, CRSF_MAX_COMMAND_PAYLOAD - off);
                    }
                    break;
                }
                case CRSF_CMD_SCREEN_SELECTION_RETURN:
                    payload[off] = in->screen.selectionReturn.value;
                    off++;
                    payload[off] = in->screen.selectionReturn.response ? 1U : 0U;
                    off++;
                    break;
                default: break;
            }
            break;

        default: return CRSF_ERROR_INVALID_FRAME;
    }
    *length += off;
    return CRSF_SUCCESS;
}
#endif /* CRSF_ENABLE_COMMAND && && defined(CRSF_CONFIG_TX) */

#if CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX)
static CRSF_Status_t CRSF_decodeCommandPayload(CRSF_CommandID_t commandID, CRSF_CommandPayload_t* out, const uint8_t* payload, uint8_t length) {
    uint8_t off = 0;

    switch (commandID) {
        case CRSF_CMDID_COMMAND_ACK:
            if (length < 3U) {
                return CRSF_ERROR_TYPE_LENGTH; // Command_ID, SubCommand_ID, Action
            }
            out->ACK.Command_ID = payload[off];
            off++;
            out->ACK.SubCommand_ID = payload[off];
            off++;
            out->ACK.Action = payload[off];
            off++;
            if (length > (off + 1U)) {
                (void)CRSF_unpackString(&payload[off], out->ACK.Information, CRSF_MAX_COMMAND_PAYLOAD - 3U, length - off);
            } else {
                out->ACK.Information[0] = '\0';
            }
            break;

        case CRSF_CMDID_FC:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->FC.subCommand = (CRSF_CommandFC_subCMD_t)payload[off];
            break;

        case CRSF_CMDID_BLUETOOTH:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->Bluetooth.subCommand = (CRSF_CommandBT_subCMD_t)payload[off];
            off++;
            if (out->Bluetooth.subCommand == CRSF_CMD_BT_ENABLE) {
                out->Bluetooth.Enable = payload[off];
            }
            break;

        case CRSF_CMDID_OSD:
            if (length < 2U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->OSD.subCommand = (CRSF_CommandOSD_subCMD_t)payload[off];
            off++;
            if (out->OSD.subCommand == CRSF_CMD_OSD_SEND_BUTTONS) {
                out->OSD.buttons = payload[off];
            }
            break;

        case CRSF_CMDID_VTX:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->VTX.subCommand = (CRSF_CommandVTX_subCMD_t)payload[off];
            off++;
            switch (out->VTX.subCommand) {
                case CRSF_CMD_VTX_SET_FREQUENCY:
                    if (length < (off + 2U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    (void)CRSF_unpackBE16(&payload[off], &out->VTX.FrequencyMHz);
                    break;
                case CRSF_CMD_VTX_ENABLE_PITMODE_ON_PUP:
                    if (length < (off + 1U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->VTX.pitModeCfg = payload[off];
                    break;
                case CRSF_CMD_VTX_SET_DYNAMIC_POWER:
                case CRSF_CMD_VTX_SET_POWER:
                    if (length < (off + 1U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->VTX.Power_dBm = payload[off];
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_LED:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->LED.subCommand = (CRSF_CommandLED_subCMD_t)payload[off];
            off++;
            switch (out->LED.subCommand) {
                case CRSF_CMD_LED_OVERRIDE_COLOR:
                    if (length < (off + 3U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    CRSF_unpackHSV(&payload[off], &out->LED.overrideColor.H, &out->LED.overrideColor.S, &out->LED.overrideColor.V);
                    break;
                case CRSF_CMD_LED_OVERRIDE_PULSE:
                    if (length < (off + 8U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    off += CRSF_unpackBE16(&payload[off], &out->LED.overridePulse.duration_ms);
                    CRSF_unpackHSV(&payload[off], &out->LED.overridePulse.H_start, &out->LED.overridePulse.S_start, &out->LED.overridePulse.V_start);
                    off += 3U;
                    CRSF_unpackHSV(&payload[off], &out->LED.overridePulse.H_stop, &out->LED.overridePulse.S_stop, &out->LED.overridePulse.V_stop);
                    break;
                case CRSF_CMD_LED_OVERRIDE_BLINK:
                    if (length < (off + 8U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    off += CRSF_unpackBE16(&payload[off], &out->LED.overrideBlink.interval_ms);
                    CRSF_unpackHSV(&payload[off], &out->LED.overrideBlink.H_start, &out->LED.overrideBlink.S_start, &out->LED.overrideBlink.V_start);
                    off += 3U;
                    CRSF_unpackHSV(&payload[off], &out->LED.overrideBlink.H_stop, &out->LED.overrideBlink.S_stop, &out->LED.overrideBlink.V_stop);
                    break;
                case CRSF_CMD_LED_OVERRIDE_SHIFT:
                    if (length < (off + 5U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    off += CRSF_unpackBE16(&payload[off], &out->LED.overrideShift.interval_ms);
                    CRSF_unpackHSV(&payload[off], &out->LED.overrideShift.H, &out->LED.overrideShift.S, &out->LED.overrideShift.V);
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_GENERAL:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->general.subCommand = (CRSF_CommandGen_subCMD_t)payload[off];
            off++;
            switch (out->general.subCommand) {
                case CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL:
                    if (length < (off + 5U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->general.protocolSpeedProposal.port_id = payload[off];
                    off++;
                    (void)CRSF_unpackBE32(&payload[off], &(out->general.protocolSpeedProposal.proposed_baudrate));
                    break;
                case CRSF_CMD_GEN_CRSF_PROTOCOL_SPEED_PROPOSAL_RESPONSE:
                    if (length < (off + 2U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->general.protocolSpeedResponse.port_id = payload[off];
                    off++;
                    out->general.protocolSpeedResponse.response = (payload[off] != 0U);
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_CROSSFIRE:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->crossfire.subCommand = (CRSF_CommandCF_subCMD_t)payload[off];
            off++;
            switch (out->crossfire.subCommand) {
                case CRSF_CMD_CF_SET_BIND_ID:
                    if ((size_t)(length - off) > sizeof(out->crossfire.setBindId.bytes)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    (void)memcpy(out->crossfire.setBindId.bytes, &payload[off], length - off);
                    out->crossfire.setBindId.len = length - off;
                    break;
                case CRSF_CMD_CF_MODEL_SELECTION:
                case CRSF_CMD_CF_CURRENT_MODEL_REPLY:
                    if (length < (off + 1U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->crossfire.Model_Number = payload[off];
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_RC_OVER_WIFI:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->rcOverWiFi.subCommand = (CRSF_CommandRCWiFi_subCMD_t)payload[off];
            break;

        case CRSF_CMDID_FLOW_CTRL:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->flow.subCommand = (CRSF_CommandFlow_subCMD_t)payload[off];
            off++;
            switch (out->flow.subCommand) {
                case CRSF_CMD_FLOW_SUBSCRIBE:
                    if (length < (off + 3U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->flow.Frame_type = payload[off];
                    off++;
                    (void)CRSF_unpackBE16(&payload[off], &out->flow.Max_interval_time_ms);
                    break;
                case CRSF_CMD_FLOW_UNSUBSCRIBE:
                    if (length < (off + 1U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->flow.Frame_type = payload[off];
                    break;
                default: break;
            }
            break;

        case CRSF_CMDID_SCREEN:
            if (length < 1U) {
                return CRSF_ERROR_TYPE_LENGTH;
            }
            out->screen.subCommand = (CRSF_CommandScreen_subCMD_t)payload[off];
            off++;
            switch (out->screen.subCommand) {
                case CRSF_CMD_SCREEN_POPUP_MESSAGE_START: {
                    if (length < (off + 4U)) {
                        return CRSF_ERROR_TYPE_LENGTH; // Header + Info terminators, timeout, close button
                    }
                    off += CRSF_unpackString(&payload[off], out->screen.popupMessageStart.Header, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, length - off - 2U);
                    off += CRSF_unpackString(&payload[off], out->screen.popupMessageStart.Info_message, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, length - off - 2U);
                    out->screen.popupMessageStart.Max_timeout_interval = payload[off];
                    off++;
                    out->screen.popupMessageStart.Close_button_option = (payload[off] != 0U);
                    off++;

                    // Additional data (optional): absent if the frame ends here, a single NUL byte if empty
                    out->screen.popupMessageStart.add_data.present = 0U;
                    out->screen.popupMessageStart.add_data.selectionText[0] = '\0';
                    out->screen.popupMessageStart.has_possible_values = 0U;
                    out->screen.popupMessageStart.possible_values[0] = '\0';
                    if (off < length) {
                        if (payload[off] == 0U) {
                            off++;
                        } else {
                            off += CRSF_unpackString(&payload[off], out->screen.popupMessageStart.add_data.selectionText, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, length - off);
                            if (length < (off + 5U)) {
                                return CRSF_ERROR_TYPE_LENGTH; // value, minValue, maxValue, defaultValue + unit terminator
                            }
                            out->screen.popupMessageStart.add_data.value = payload[off];
                            off++;
                            out->screen.popupMessageStart.add_data.minValue = payload[off];
                            off++;
                            out->screen.popupMessageStart.add_data.maxValue = payload[off];
                            off++;
                            out->screen.popupMessageStart.add_data.defaultValue = payload[off];
                            off++;
                            off += CRSF_unpackString(&payload[off], out->screen.popupMessageStart.add_data.unit, 5U, length - off);
                            out->screen.popupMessageStart.add_data.present = 1U;
                        }

                        // Possible values (optional)
                        if (off < length) {
                            out->screen.popupMessageStart.has_possible_values = 1U;
                            (void)CRSF_unpackString(&payload[off], out->screen.popupMessageStart.possible_values, CRSF_MAX_COMMAND_PAYLOAD_STRINGS, length - off);
                        }
                    }

                    break;
                }
                case CRSF_CMD_SCREEN_SELECTION_RETURN:
                    if (length < (off + 2U)) {
                        return CRSF_ERROR_TYPE_LENGTH;
                    }
                    out->screen.selectionReturn.value = payload[off];
                    off++;
                    out->screen.selectionReturn.response = (payload[off] != 0U);
                    break;
                default: break;
            }
            break;

        default: break;
    }
    return CRSF_SUCCESS;
}
#endif /* CRSF_ENABLE_COMMAND && defined(CRSF_CONFIG_RX) */

static inline void CRSF_updateTimestamp(CRSF_t* crsf, uint8_t frame_type) {
#if CRSF_ENABLE_FRESHNESS_CHECK
    if ((crsf != NULL) && (crsf->getTimestamp_ms != NULL) && (frame_type < (uint8_t)CRSF_TRACKED_FRAME_TYPES)) {
        crsf->_packet_times[frame_type] = crsf->getTimestamp_ms();
    }
#else
    (void)crsf;
    (void)frame_type;
#endif /* CRSF_ENABLE_FRESHNESS_CHECK */
}

/* Helpers -------------------------------------------------------------------*/

static inline uint8_t CRSF_packBE16(uint8_t* dest, const uint16_t value) {
    uint16_t be_value = HTOBE16(value);
    (void)memcpy(dest, &be_value, sizeof(uint16_t));
    return sizeof(uint16_t);
}

static inline uint8_t CRSF_packBE32(uint8_t* dest, const uint32_t value) {
    uint32_t be_value = HTOBE32(value);
    (void)memcpy(dest, &be_value, sizeof(uint32_t));
    return sizeof(uint32_t);
}

static inline uint8_t CRSF_packString(uint8_t* payload, const char* string, const uint8_t maxStringLength, const uint8_t maxPayloadLength) {
    uint8_t strLen = strnlen(string, maxStringLength - 1U);
    if ((strLen + 1U) > maxPayloadLength) {
        strLen = maxPayloadLength - 1U;
    }
    (void)memcpy(payload, string, strLen);
    payload[strLen] = '\0';
    return (strLen + 1U);
}

static inline void CRSF_packHSV(uint8_t* dest, uint16_t H, uint8_t S, uint8_t V) {
    uint32_t v = (((uint32_t)H & 0x1FFU) << 15) | (((uint32_t)S & 0x7FU) << 8) | (uint32_t)V;
    dest[0] = (uint8_t)(v >> 16);
    dest[1] = (uint8_t)(v >> 8);
    dest[2] = (uint8_t)v;
}

static inline uint8_t CRSF_unpackBE16(const uint8_t* src, void* value) {
    uint16_t be_value;
    (void)memcpy(&be_value, src, sizeof(uint16_t));
    const uint16_t host_value = BE16TOH(be_value);
    (void)memcpy(value, &host_value, sizeof(uint16_t));
    return sizeof(uint16_t);
}

static inline uint8_t CRSF_unpackBE32(const uint8_t* src, void* value) {
    uint32_t be_value;
    (void)memcpy(&be_value, src, sizeof(uint32_t));
    const uint32_t host_value = BE32TOH(be_value);
    (void)memcpy(value, &host_value, sizeof(uint32_t));
    return sizeof(uint32_t);
}

static inline uint8_t CRSF_unpackString(const uint8_t* payload, char* string, const uint8_t maxStringLength, const uint8_t maxPayloadLength) {
    const uint8_t textLen = (uint8_t)strnlen((const char*)payload, maxPayloadLength);
    const uint8_t copyLen = (textLen < maxStringLength) ? textLen : (uint8_t)(maxStringLength - 1U);
    (void)memcpy(string, payload, copyLen);
    string[copyLen] = '\0';
    return (textLen < maxPayloadLength) ? (uint8_t)(textLen + 1U) : maxPayloadLength;
}

static inline void CRSF_unpackHSV(const uint8_t* src, uint16_t* H, uint8_t* S, uint8_t* V) {
    uint32_t v = ((uint32_t)src[0] << 16) | ((uint32_t)src[1] << 8) | src[2];
    *H = (uint16_t)((v >> 15) & 0x1FFU);
    *S = (uint8_t)((v >> 8) & 0x7FU);
    *V = (uint8_t)(v & 0xFFU);
}

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_RX)
static inline uint16_t CRSF_RCTicksToUs(uint32_t ticks) {
    const int32_t us = ((((int32_t)ticks - 992) * 5) / 8) + 1500;
    return (uint16_t)us;
}
#endif

#if CRSF_ENABLE_RC_CHANNELS && defined(CRSF_CONFIG_TX)
static inline uint16_t CRSF_RCUsToTicks(uint16_t us) {
    int32_t ticks = ((((int32_t)us - 1500) * 8) / 5) + 992;
    if (ticks < 0) {
        ticks = 0;
    } else if (ticks > 0x7FF) {
        ticks = 0x7FF; // 11-bit channel value
    } else {
        /* No action required */
    }
    return (uint16_t)ticks;
}
#endif
