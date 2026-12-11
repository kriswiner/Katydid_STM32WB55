#include "TrackFormat.h"

using namespace TrackFormat;

static Page flashPage;
static uint32_t firstAddress;
static uint32_t slotCount;

static bool readPage(uint32_t base, uint16_t index);
static bool validateTrack(uint32_t slot, TrackFormat::Metadata& meta, TrackFormat::Summary& totals);
static void dumpTrack(uint32_t slot, const TrackFormat::Metadata& meta, const TrackFormat::Summary& totals);
static void printFields(const int16_t* values, uint8_t count, bool valid);

void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10);
  Serial.println("# Katydid v.03a flash reader (format 4). L lists, D dumps latest, S4 + Enter dumps slot 4.");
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
  if (!found) Serial.println("# No complete format-4 walks found.");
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
static void printFields(const int16_t* values, uint8_t count, bool valid)
{
  for (uint8_t index = 0; index < count; ++index)
  {
    Serial.print(',');
    if (valid) Serial.print(values[index]);
  }
}

static void dumpTrack(uint32_t slot, const Metadata& meta, const Summary& totals)
{
  const uint32_t base = slotAddress(firstAddress, slot);
  Serial.print("# slot="); Serial.print(slot);
  Serial.print(" format_version="); Serial.print(version);
  Serial.print(" flash_base="); Serial.print(base);
  Serial.print(" duration_us="); Serial.print(totals.actualDurationUs);
  Serial.print(" max_duration_us="); Serial.print(meta.captureDurationUs);
  Serial.print(" calibration_ms="); Serial.print(meta.calibrationMs);
  Serial.print(" firmware_id_known="); Serial.print((meta.metadataFlags & 1) != 0);
  Serial.print(" firmware_id=0x"); Serial.print(meta.firmwareId, HEX);
  Serial.print(" config_readback_ok="); Serial.print((meta.metadataFlags & 2) != 0);
  Serial.print(" scaled_output_expected="); Serial.println((meta.metadataFlags & 4) != 0);
  Serial.print("# accel_scale_code="); Serial.print(meta.accelScale);
  Serial.print(" accel_odr_code="); Serial.print(meta.accelOdr);
  Serial.print(" gyro_scale_code="); Serial.print(meta.gyroScale);
  Serial.print(" gyro_odr_code="); Serial.print(meta.gyroOdr);
  Serial.print(" mag_odr_code="); Serial.print(meta.magOdr);
  Serial.print(" baro_odr_code="); Serial.print(meta.baroOdr);
  Serial.print(" gyro_dps_per_count="); Serial.print(meta.gyroDpsPerCount, 9);
  Serial.print(" accel_g_per_count="); Serial.println(meta.accelGPerCount, 9);
  if (meta.metadataFlags & 16)
  {
    Serial.print("# CAPTURE_REVISION v.03");
    Serial.println(meta.captureRevision);
  }
  // Print the verification results and walking control configuration.
  if (meta.metadataFlags & 8)
  {
    Serial.print("# GYRO_VERIFY PASS samples="); Serial.print(meta.gyroVerifySamples);
    Serial.print(" mean_dps=");
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
      if (axis) Serial.print(',');
      Serial.print(meta.gyroVerifyMeanDps[axis], 4);
    }
    Serial.print(" sigma_dps=");
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
      if (axis) Serial.print(',');
      Serial.print(meta.gyroVerifySigmaDps[axis], 4);
    }
    Serial.println();
  }
  else Serial.println("# GYRO_VERIFY not recorded by this firmware");
  Serial.print("# WALK_CONFIG window_us="); Serial.print(meta.motionWindowUs);
  Serial.print(" baseline_still_us="); Serial.print(meta.baselineStillUs);
  Serial.print(" stop_still_us="); Serial.print(meta.stopStillUs);
  Serial.print(" quiet_gyro_rms_dps="); Serial.print(meta.quietGyroRmsDps, 3);
  Serial.print(" quiet_gyro_peak_dps="); Serial.print(meta.quietGyroPeakDps, 3);
  Serial.print(" quiet_accel_rms_g="); Serial.print(meta.quietAccelRmsG, 4);
  Serial.print(" quiet_gravity_tolerance_g="); Serial.print(meta.quietGravityToleranceG, 4);
  Serial.print(" start_gyro_peak_dps="); Serial.print(meta.startGyroPeakDps, 3);
  Serial.print(" start_accel_rms_g="); Serial.print(meta.startAccelRmsG, 4);
  Serial.print(" min_window_samples="); Serial.print(meta.minSamplesPerWindow);
  Serial.print(" start_motion_windows="); Serial.println(meta.startMotionWindows);
  Serial.print("# WALK baseline_end_us="); Serial.print(totals.baselineEndUs);
  Serial.print(" motion_start_us="); Serial.print(totals.motionStartUs);
  Serial.print(" final_rest_start_us="); Serial.print(totals.finalRestStartUs);
  Serial.print(" duration_us="); Serial.print(totals.actualDurationUs);
  Serial.print(" stop_reason=");
  switch (totals.stopReason)
  {
    case StationaryStop: Serial.println("stationary"); break;
    case BaselineTimeout: Serial.println("baseline_timeout"); break;
    case NoMotionTimeout: Serial.println("no_motion_timeout"); break;
    case WalkTimeout: Serial.println("walk_timeout"); break;
  }
  Serial.println("slot,t_edge_us,status,flags,missed_drdy,imu_read_us,fusion_read_us,"
                 "gx_count,gy_count,gz_count,ax_count,ay_count,az_count,q0_q14,q1_q14,q2_q14,q3_q14,"
                 "lin_x_count,lin_y_count,lin_z_count,grav_x_count,grav_y_count,grav_z_count");
  uint32_t remaining = totals.records;
  for (uint16_t index = 1; remaining; ++index)
  {
    const uint8_t count = min((uint32_t)recordsPerPage, remaining);
    if (!readPage(base, index) || !isValid(flashPage, base / pageBytes, index, Data) ||
        flashPage.recordCount != count)
    {
      Serial.println("# ERROR: read failed during CSV export");
      return;
    }
    for (uint8_t offset = 0; offset < count; ++offset)
    {
      Record record;
      memcpy(&record, flashPage.payload + offset * sizeof(Record), sizeof(record));
      Serial.print(slot);
      Serial.print(','); Serial.print(record.edgeUs);
      Serial.print(','); if (record.flags & StatusValid) Serial.print(record.status);
      Serial.print(','); Serial.print(record.flags);
      Serial.print(','); Serial.print(record.missedEdges);
      Serial.print(','); if (record.flags & (GyroValid | AccelValid)) Serial.print(record.imuReadUs);
      Serial.print(','); if (record.flags & FusionValid) Serial.print(record.fusionReadUs);
      printFields(record.gyro, 3, record.flags & GyroValid);
      printFields(record.accel, 3, record.flags & AccelValid);
      printFields(record.quat, 4, record.flags & QuatValid);
      printFields(record.linearAccel, 3, record.flags & FusionValid);
      printFields(record.gravity, 3, record.flags & FusionValid);
      Serial.println();
    }
    remaining -= count;
  }
  Serial.print("# COMPLETE records="); Serial.print(totals.records);
  Serial.print(" data_pages="); Serial.print(totals.dataPages);
  Serial.print(" observed_edges="); Serial.print(totals.observedEdges);
  Serial.print(" coalesced_edges="); Serial.print(totals.coalescedEdges);
  Serial.print(" i2c_failures="); Serial.print(totals.i2cFailures);
  Serial.print(" max_service_us="); Serial.print(totals.maxServiceUs);
  Serial.print(" gyro_samples="); Serial.print(totals.gyroSamples);
  Serial.print(" accel_samples="); Serial.print(totals.accelSamples);
  Serial.print(" fusion_samples="); Serial.print(totals.fusionSamples);
  Serial.print(" quaternion_failures="); Serial.print(totals.quatFailures);
  Serial.print(" max_queue_pages="); Serial.print(totals.maxQueuePages);
  Serial.print(" buffer_overruns="); Serial.print(totals.bufferOverruns);
  Serial.print(" max_flash_call_us="); Serial.print(totals.maxFlashCallUs);
  Serial.print(" invalid_motion_windows="); Serial.println(totals.invalidMotionWindows);
}

