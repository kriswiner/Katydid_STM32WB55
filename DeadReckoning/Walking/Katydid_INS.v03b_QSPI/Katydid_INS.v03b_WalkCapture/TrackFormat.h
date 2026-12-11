#ifndef KATYDID_TRACK_FORMAT_H
#define KATYDID_TRACK_FORMAT_H

#include <Arduino.h>
#include <SFLASH.h>

namespace TrackFormat
{
constexpr uint32_t magic = 0x3144544B; // KTD1, little endian
constexpr uint8_t  version = 4;
constexpr uint32_t pageBytes = 256;
constexpr uint32_t regionBytes = 16 * 1024 * 1024;
constexpr uint32_t durationUs = 60000000;
constexpr uint16_t maxRecords = 60000;
constexpr uint16_t recordsPerPage = 5;
constexpr uint16_t slotPages = 2 + (maxRecords + recordsPerPage - 1) / recordsPerPage;
enum PageType : uint8_t { Header = 1, Data = 2, Footer = 3 };
enum StopReason : uint8_t { StationaryStop = 1, BaselineTimeout = 2,
                            NoMotionTimeout = 3, WalkTimeout = 4 };
enum RecordFlag : uint8_t { StatusValid = 1, GyroValid = 2, AccelValid = 4, FusionValid = 8, QuatValid = 16, ReadFault = 32 };

struct Record
{
  uint32_t edgeUs;             // Host interrupt time since capture start
  uint16_t missedEdges;        // Coalesced edges before this observation
  uint8_t status;              // Raw module data-ready register
  uint8_t flags;               // Which fields were read successfully
  int16_t gyro[3];
  int16_t accel[3];
  int16_t quat[4];             // Quaternion in Q14, [w,x,y,z]
  int16_t linearAccel[3];
  int16_t gravity[3];
  uint16_t imuReadUs;          // Host read completion relative to edge
  uint16_t fusionReadUs;
};
static_assert(sizeof(Record) == 44, "Unexpected record size");

struct Metadata
{
  uint32_t captureDurationUs;
  uint32_t calibrationMs;
  float gyroDpsPerCount;
  float accelGPerCount;
  uint8_t firmwareId;
  uint8_t metadataFlags;
  uint8_t accelScale;
  uint8_t accelOdr;
  uint8_t gyroScale;
  uint8_t gyroOdr;
  uint8_t magOdr;
  uint8_t baroOdr;
  // Bit 3 of metadataFlags marks valid gyro verification values.
  uint16_t gyroVerifySamples;
  float gyroVerifyMeanDps[3];
  float gyroVerifySigmaDps[3];
  // Bit 4 of metadataFlags marks the optional capture revision.
  char captureRevision;
  uint32_t motionWindowUs;
  uint32_t baselineStillUs;
  uint32_t stopStillUs;
  float quietGyroRmsDps;
  float quietGyroPeakDps;
  float quietAccelRmsG;
  float quietGravityToleranceG;
  float startGyroPeakDps;
  float startAccelRmsG;
  uint16_t minSamplesPerWindow;
  uint8_t startMotionWindows;
};

struct Summary
{
  uint32_t records;
  uint32_t dataPages;
  uint32_t observedEdges;
  uint32_t coalescedEdges;
  uint32_t i2cFailures;
  uint32_t maxServiceUs;
  uint32_t gyroSamples;
  uint32_t accelSamples;
  uint32_t fusionSamples;
  uint32_t quatFailures;
  uint32_t maxQueuePages;
  uint32_t bufferOverruns;
  uint32_t maxFlashCallUs;
  uint32_t actualDurationUs;
  uint32_t baselineEndUs;
  uint32_t motionStartUs;
  uint32_t finalRestStartUs;
  uint32_t invalidMotionWindows;
  uint8_t stopReason;
};

struct Page
{
  uint32_t identifier;
  uint32_t runPage;
  uint16_t pageIndex;
  uint8_t formatVersion;
  uint8_t type;
  uint8_t recordCount;
  uint8_t reserved[3];
  uint32_t checksum;
  uint8_t payload[236];
};
static_assert(sizeof(Page) == pageBytes, "Unexpected page size");
static_assert(sizeof(Record) * recordsPerPage <= sizeof(Page::payload), "Records do not fit");

inline uint32_t crc32(const Page& page)
{
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&page);
  uint32_t crc = 0xFFFFFFFF;
  for (size_t index = 0; index < sizeof(Page); ++index)
  {
    const uint8_t value = (index >= offsetof(Page, checksum) &&
                          index < offsetof(Page, checksum) + sizeof(page.checksum))
                          ? 0 : bytes[index];
    crc ^= value;
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320 : 0);
  }
  return ~crc;
}

inline void prepare(Page& page, uint32_t runPage, uint16_t index, PageType type, uint8_t count = 0)
{
  memset(&page, 0xFF, sizeof(page));
  page.identifier = magic;
  page.runPage = runPage;
  page.pageIndex = index;
  page.formatVersion = version;
  page.type = type;
  page.recordCount = count;
  page.checksum = 0;
}

inline bool isValid(const Page& page, uint32_t runPage, uint16_t index, PageType type)
{
  return page.identifier == magic && page.formatVersion == version && page.runPage == runPage &&
         page.pageIndex == index && page.type == type && page.checksum == crc32(page);
}

inline bool erased(const Page& page)
{
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&page);
  for (size_t index = 0; index < sizeof(Page); ++index)
    if (bytes[index] != 0xFF) return false;
  return true;
}

inline bool geometry(uint32_t& first, uint32_t& slots)
{
  uint8_t manufacturer;
  uint16_t device;
  if (!SFLASH.identify(manufacturer, device) || SFLASH.pageSize() != pageBytes ||
      SFLASH.length() < regionBytes || SFLASH.length() % pageBytes != 0) return false;
  first = SFLASH.length() - regionBytes;
  // The installed SFLASH implementation rejects reads ending exactly at length().
  slots = (regionBytes / pageBytes - 1) / slotPages;
  return true;
}

inline uint32_t slotAddress(uint32_t first, uint32_t slot)
{
  return first + slot * slotPages * pageBytes;
}
// Verify the variable-length event stream against the committed summary.
// Called only while the flash is idle, never during sensor collection.
inline bool validateDataPages(uint32_t base, const Metadata& meta, const Summary& totals, Page& page)
{
  if (!totals.records || totals.records > maxRecords ||
      totals.dataPages != (totals.records + recordsPerPage - 1) / recordsPerPage ||
      totals.dataPages > slotPages - 2 || totals.bufferOverruns ||
      totals.observedEdges != totals.records + totals.coalescedEdges) return false;
  if (meta.captureDurationUs != durationUs || !meta.motionWindowUs ||
      !meta.baselineStillUs || !meta.stopStillUs ||
      meta.baselineStillUs > durationUs || meta.stopStillUs > durationUs)
    return false;
  if (!totals.actualDurationUs || totals.actualDurationUs > durationUs ||
      totals.stopReason < StationaryStop || totals.stopReason > WalkTimeout ||
      totals.baselineEndUs > totals.actualDurationUs ||
      totals.motionStartUs > totals.actualDurationUs ||
      totals.finalRestStartUs > totals.actualDurationUs) return false;
  if (totals.stopReason == StationaryStop &&
      (totals.baselineEndUs < meta.baselineStillUs || totals.motionStartUs < totals.baselineEndUs ||
       totals.finalRestStartUs <= totals.motionStartUs ||
       totals.actualDurationUs - totals.finalRestStartUs < meta.stopStillUs)) return false;
  if (totals.stopReason != StationaryStop && totals.actualDurationUs != durationUs)
    return false;
  uint32_t seen = 0;
  uint32_t previousUs = 0;
  uint32_t gyro = 0, accel = 0, fusion = 0;
  uint32_t missed = 0;
  for (uint16_t index = 1; index <= totals.dataPages; ++index)
  {
    const uint8_t expected = min((uint32_t)recordsPerPage, totals.records - seen);
    if (!SFLASH.read(base + index * pageBytes, &page, pageBytes) ||
        !isValid(page, base / pageBytes, index, Data) ||
        page.recordCount != expected) return false;
    for (uint8_t offset = 0; offset < expected; ++offset)
    {
      Record record;
      memcpy(&record, page.payload + offset * sizeof(Record), sizeof(record));
      if (record.edgeUs >= durationUs || record.edgeUs > totals.actualDurationUs ||
          (seen && record.edgeUs <= previousUs)) return false;
      previousUs = record.edgeUs;
      missed += record.missedEdges;
      gyro += (record.flags & GyroValid) != 0;
      accel += (record.flags & AccelValid) != 0;
      fusion += (record.flags & FusionValid) != 0;
      ++seen;
    }
  }
  return seen == totals.records && gyro == totals.gyroSamples &&
         accel == totals.accelSamples && fusion == totals.fusionSamples &&
         missed == totals.coalescedEdges;
}
}

#endif
