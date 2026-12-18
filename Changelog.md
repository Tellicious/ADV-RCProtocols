# Changelog

## v2.1.0

**Improvements:**
- Improved SymaX MISRA compliance

## v2.0.0

**Breaking changes:**
- CRSF: `CRSF_processFrame()` decodes only the chunk header and the chunk data of parameter entry (0x2B) frames (`ParamSettingsEntry.chunk_data` / `chunk_len`); complete entries are parsed with the new `CRSF_parseParamEntry()`
- CRSF: for parameter entry frames `CRSF_buildFrame()` uses `values` as the chunk number and sets `Parameter_chunks_remaining`
- CRSF: `CRSF_LinkStatisticsRX_t`, `CRSF_LinkStatisticsTX_t` and `CRSF_Battery_t` have new members; `CRSF_WIRE_SIZE_LINK_STATISTICS_RX/TX` are 7/8 (legacy sizes: `..._MIN`) and the encoder sends the longer frames
- iBus: removed `IBUS_MEAS_TYPE_GPS` (compound GPS sensor, it sent incorrect data); register `GPS_STATUS`, `GPS_LAT`, `GPS_LON` and `GPS_ALT` instead

**New features:**
- Added CRSF parameter entry chunks for entries longer than 56 bytes (chunking is managed by the application) and `CRSF_ERROR_CHUNK`
- Added CRSF 0x23 GPS Home frame (`CRSF_TEL_ENABLE_GPS_HOME`)
- Added CRSF Link Statistics RX/TX antenna 2 RSSI and active antenna
- Added CRSF Battery Sensor id
- Added CRSF RC Over WiFi command and Crossfire RX telemetry and factory reset sub-commands
- Added CRSF fixed temperature source IDs
- Added iBus channels 15-18 (`IBUS_MAX_CHANNELS` up to 18)
  
**Improvements:**
- Removed unnecessary check on Vertical Speed value in CRSF packing / unpacking functions
 
## v1.3.1

**Improvements:**
- Removed unreachable branches and a duplicate definition
- Added tests for all the fixes, a test configuration with non-default CRSF buffer sizes and compile checks of the CRSF size limits
- Readme: corrected defaults and ranges, added behaviour notes
- Fixed the `DEBUG` definition of the test builds

**Bugfix:**
- Fixed CRSF string decoding: strings are always terminated and never read past the frame
- Fixed CRSF MAVLink envelope decoding when `data_size` exceeds the frame
- Fixed CRSF parameter entry (0x2B) bounds checks when decoding and encoding
- Fixed CRSF command frame minimum length (4 bytes) and pop-up message / SET_BIND_ID length checks
- Fixed unaligned accesses into packed CRSF structs
- Fixed CRSF vertical speed packing above 25 m/s without the LUT (sign flip)
- Fixed CRSF pop-up message `add_data` encoding and decoding (an empty `add_data` is a single NUL byte)
- Fixed CRSF OUT_OF_RANGE parameter type (end of parameter list) not being decoded and encoded
- Fixed CRSF TEXT_SELECTION, STRING and Command ACK encoding to include all the fields defined by the spec
- Fixed CRSF OSD button bit order
- Fixed CRSF wire bitfields on big-endian targets
- Fixed CRSF encoder writing past the frame with large `CRSF_MAX_COMMAND_PAYLOAD`, `CRSF_MAX_MAVLINK_PAYLOAD` or `CRSF_MAX_PARAM_DATA_LEN` (now range-checked)
- Fixed iBus sensor IDs and sizes to match the FlySky table, added `IBUS_MEAS_TYPE_GPS_ALT` and `IBUS_MEAS_TYPE_ALT_MAX`
- Fixed iBus non-standard sensor IDs 0x85-0x8A (standard ID or alias of the standard sensor)
- Fixed iBus channel decoding with 18-channel firmware (12-bit slots)
- Fixed PWM pulse width with timer wrap-around, auto-reload values other than 0xFFFF and a first falling edge; out-of-range channels return `PWM_ERROR`
- Fixed PPM reporting a packet for a sync gap without channels
- Fixed SymaX unaligned store of the 0x1E/0x1F hopping channels
- Fixed CRSF vertical speed LUT read past the table end for a packed value of -128
- Fixed CRSF RC channel values outside 880..2159 us wrapping to the opposite end of the range (now clamped)
- Fixed SymaX unique ID address, now configurable with `SYMAX_UID_ADDRESS` (default: STM32F1)

**Behaviour changes:**
- iBus: most extended sensor IDs changed; `IBUS_MEAS_TYPE_ALT` is 0x83 (4 bytes, 0.01 m), `GROUND_SPEED` is 0x13 (0.01 m/s), `HOME_DIST`, `GPS_HEADING` and `FLIGHT_MODE` are aliases of `DIST`, `COG` and `MODE`
- CRSF: `CRSF_WIRE_SIZE_COMMAND_MIN` is 4; 0x7F is a valid parameter type (OUT_OF_RANGE); `CRSF_USE_PACKED_RC_BITFIELDS` cannot be forced on big-endian targets
- Compile-time range checks for `PWM_MAX_CHANNELS` (1..16), `IBUS_MAX_CHANNELS` (1..14), `IBUS_TEL_MAX_SENSORS` (1..16), `CRSF_MAX_COMMAND_PAYLOAD` (6..56), `CRSF_MAX_MAVLINK_PAYLOAD` (1..58) and `CRSF_MAX_PARAM_DATA_LEN` (1..57)
- PWM: removed the unused `_lastTimerCounter` field from `PWM_t`
- CRSF: RC channel values outside 880..2159 us are clamped

## v1.3.0

**Improvements:**
- Reviewed code to improve MISRA compliance

## v1.2.0
**New features:**
- Added new Barometer, Magnetometer, Accel_Gyro and Link Statistics Repeater frame types to CRSF with tests
 
## v1.1.0

**New features:**
- Added Baro altitude and vertical speed support via lookup tables (LUT) with comprehensive tests
- Added packed bitfield encoding for RC channels to reduce memory footprint

**Improvements:**
- Added CRSF wire sizes as constants
- Added compile-time static assertions to validate payload struct sizes at build time
- Extended valid CRSF address range for broader protocol support

**Bugfix:**
- Fixed CMakeLists.txt for compilation on case-sensitive file systems (Linux/macOS)
- Added missing trailing newlines to PPM and PWM source files

## v1.0.0

- Initial release