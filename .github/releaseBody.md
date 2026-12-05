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
 
See [Changelog](Changelog.md)