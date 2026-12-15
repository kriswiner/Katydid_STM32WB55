#include "TrackFormat.h"

using namespace TrackFormat;

static Page flashPage;
static uint32_t firstAddress;
static uint32_t slotCount;

static bool readPage(uint32_t base, uint16_t index);
static bool validateTrack(uint32_t slot, TrackFormat::Metadata& meta, TrackFormat::Summary& totals);
static void dumpTrack(uint32_t slot, const TrackFormat::Metadata& meta, const TrackFormat::Summary& totals);

void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10);
  Serial.println("# Katydid v.04a flash reader (format 6). L lists, D dumps latest, S3 + Enter dumps slot 3.");
}

void loop()
{
  if (!Serial.available()) return;
  const int command = Serial.read();
  // S collects a decimal slot number. Enter submits it.
  static bool selectingSlot = false;
  static int slotNumber = -1;
  static bool invalidSlot = false;
  int selectedSlot = -1;

  if (command == 'S' || command == 's')
  {
    selectingSlot = true;
    slotNumber = -1;
    invalidSlot = false;
    return;
  }
  if (selectingSlot)
  {
    if (command != '\r' && command != '\n')
    {
      if (command < '0' || command > '9' || slotNumber >= 10)
        invalidSlot = true;
      else
        slotNumber = max(slotNumber, 0) * 10 + command - '0';
      return;
    }
    selectingSlot = false;
    if (invalidSlot || slotNumber < 0)
    {
      Serial.println("# Enter a slot number, for example S4.");
      return;
    }
    selectedSlot = slotNumber;
  }
  else if (command != 'L' && command != 'l' && command != 'D' && command != 'd')
  {
    return;
  }
  if (!SFLASH.begin())
  {
    Serial.println("# Flash open failed.");
    return;
  }
  if (!geometry(firstAddress, slotCount) || SFLASH.busy())
  {
    Serial.println("# Flash geometry or readiness check failed.");
    if (!SFLASH.busy()) SFLASH.end();
    return;
  }
  // Verify the requested slot before dumping its CSV rows.
  if (selectedSlot >= 0)
  {
    Metadata meta;
    Summary totals;
    if ((uint32_t)selectedSlot < slotCount && validateTrack(selectedSlot, meta, totals))
      dumpTrack(selectedSlot, meta, totals);
    else
    {
      Serial.print("# No verified capture in slot ");
      Serial.println(selectedSlot);
    }
    SFLASH.end();
    return;
  }

  bool found = false;
  for (uint32_t index = slotCount; index > 0; --index)
  {
    const uint32_t slot = index - 1;
    Metadata meta;
    Summary totals;
    if (validateTrack(slot, meta, totals))
    {
      found = true;
      if (command == 'd' || command == 'D')
      {
        dumpTrack(slot, meta, totals);
        break;
      }
      Serial.print("# Verified slot "); Serial.print(slot);
      Serial.print(", records="); Serial.println(totals.records);
    }
    else if (readPage(slotAddress(firstAddress, slot), 0) && flashPage.identifier == magic)
    {
      Serial.print("# Incomplete or corrupt track slot "); Serial.println(slot);
    }
  }
  if (!found) Serial.println("# No complete format-6 walks found.");
  SFLASH.end();
}


static bool readPage(uint32_t base, uint16_t index)
{
  return SFLASH.read(base + index * pageBytes, &flashPage, pageBytes);
}

static bool validateTrack(uint32_t slot, Metadata& meta, Summary& totals)
{
  const uint32_t base = slotAddress(firstAddress, slot);
  const uint32_t runPage = base / pageBytes;
  if (!readPage(base, 0) || !isValid(flashPage, runPage, 0, Header) || flashPage.recordCount)
    return false;
  memcpy(&meta, flashPage.payload, sizeof(meta));
  if (meta.captureDurationUs != durationUs) return false;

  if (!readPage(base, slotPages - 1) ||
      !isValid(flashPage, runPage, slotPages - 1, Footer) || flashPage.recordCount)
    return false;
  memcpy(&totals, flashPage.payload, sizeof(totals));
  return validateDataPages(base, meta, totals, flashPage);
}


// Export native counts as integers. Empty fields indicate no fresh sample.
// Dump compact records with sufficient precision to reconstruct the path.
static void dumpTrack(uint32_t slot, const Metadata& meta, const Summary& totals)
{
  Serial.print("# slot="); Serial.print(slot);
  Serial.print(" format_version="); Serial.print(version);
  Serial.print(" calibration_ms="); Serial.println(meta.calibrationMs);
  Serial.println("slot,start_us,end_us,stride_horizontal_m,dx_m,dy_m,dz_m,vx_mps,vy_mps,vz_mps,flags");
  const uint32_t base = slotAddress(firstAddress,slot);
  for (uint16_t pageIndex=1; pageIndex<=totals.dataPages; ++pageIndex) {
    if (!readPage(base,pageIndex) ||
        !isValid(flashPage,base/pageBytes,pageIndex,Data)) {
      Serial.println("# READ FAILED");
      return;
    }
    for (uint8_t i=0; i<flashPage.recordCount; ++i) {
      Record stride;
      memcpy(&stride,flashPage.payload+i*sizeof(Record),sizeof(stride));
      Serial.print(slot); Serial.print(',');
      Serial.print(stride.startUs); Serial.print(',');
      Serial.print(stride.endUs); Serial.print(','); Serial.print(hypotf(stride.dx,stride.dy),6);
      const float fields[]{stride.dx,stride.dy,stride.dz,stride.vx,stride.vy,stride.vz};
      for (float value : fields) { Serial.print(','); Serial.print(value,6); }
      Serial.print(','); Serial.println(stride.flags);
    }
  }
  Serial.print("# COMPLETE strides="); Serial.print(totals.records);
  Serial.print(" path_m="); Serial.print(totals.pathM,6);
  Serial.print(" net_x_m="); Serial.print(totals.netX,6);
  Serial.print(" net_y_m="); Serial.print(totals.netY,6);
  Serial.print(" net_z_m="); Serial.print(totals.netZ,6);
  Serial.print(" duration_us="); Serial.print(totals.actualDurationUs);
  Serial.print(" stop_reason="); Serial.print(totals.stopReason == StationaryStop ? "stationary" :
      totals.stopReason == BaselineTimeout ? "baseline_timeout" :
      totals.stopReason == NoMotionTimeout ? "no_motion_timeout" : "walk_timeout");
  Serial.print(" edges="); Serial.print(totals.observedEdges);
  Serial.print(" i2c_failures="); Serial.print(totals.i2cFailures);
  Serial.print(" coalesced_edges="); Serial.print(totals.coalescedEdges);
  Serial.print(" long_intervals="); Serial.print(totals.longIntervals);
  Serial.print(" sample_faults="); Serial.print(totals.sampleFaults);
  Serial.print(" max_service_us="); Serial.println(totals.maxServiceUs);
}


