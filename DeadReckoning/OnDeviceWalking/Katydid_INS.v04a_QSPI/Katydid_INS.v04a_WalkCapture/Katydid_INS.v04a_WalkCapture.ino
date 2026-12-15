#include "STM32WB.h"
#include "Alarms.h"
#include "I2Cdev.h"
#include "USFSMAX.h"
#include "Sensor_cal.h"
#include "Globals.h"
#include "TrackFormat.h"
#include "StrideStream.h"
#include "WalkDetector.h"
#include <math.h>


// Use the shared flash record definitions without repeating TrackFormat::. 
using namespace TrackFormat;

static I2Cdev bus(&SENSOR_0_WIRE_INSTANCE);
static USFSMAX module(&bus, 0);
static Sensor_cal calibration(&bus, &module, 0);

// Each queued page stays in SRAM until its flash program has completed.
// 64 pages (~16 KiB) absorb short scheduling delays without losing data.
static constexpr uint8_t queueCapacity = 8;
static Page pageQueue[queueCapacity];
static Page controlPage;
static Page verifyBuffer;
static Metadata metadata;
static Summary summary;
static uint8_t queueHead = 0;
static uint8_t queueTail = 0;
static uint8_t queuedPages = 0;
static uint8_t activeRecords = 0;
static uint16_t nextPageIndex = 1;
static bool programInFlight = false;
static bool flashOpen = false;
static uint32_t programStartMs = 0;
static uint32_t lastFlashPollUs = 0;
static uint32_t flashBase = 0;
static uint32_t reservedSlot = 0;

static uint32_t startedUs = 0;
static uint32_t lastProcessedEdge = 0;
static uint32_t failureStart = 0;
static WalkDetector walkDetector;
static StrideStream strideStream;
static uint32_t sampleFaults = 0;
static constexpr uint32_t preparationMs = 10000;
static volatile uint32_t drdySequence = 0;
static volatile uint32_t lastDrdyUs = 0;

enum class State { Preparing, Calibrating, Capturing, Done, Error };
static State state = State::Error;
static const char* errorReason = nullptr;

// Verify the MAX32660 gyro calibration from fresh stationary host readings.
// Thresholds are deliberately above the previously measured gyro noise.
static constexpr uint32_t gyroVerifyMs = 1000;
static constexpr uint16_t gyroVerifyMinSamples = 500;
static constexpr float gyroVerifyMaxBiasDps = 0.25f;
// Standing on a shoe adds small involuntary motion during verification.
static constexpr float gyroVerifyMaxSigmaDps = 0.35f;
static bool gyroVerificationAttempted = false;
static bool gyroVerificationPassed = false;
static bool gyroVerificationPrinted = false;

static bool savedPrinted = false;

// Battery readings take time; only check between captures.
static constexpr uint32_t batteryCheckIntervalMs = 60000;
static constexpr float lowBatteryVolts = 3.65f;
static constexpr float batteryRecoveredVolts = 3.70f;
static uint32_t lastBatteryCheckMs = 0;
static bool batteryChecked = false;
static bool lowBattery = false;

// Helper declarations keep the Arduino setup and loop near the top.
static bool reserveBlankSlot();
static bool calibrateGyro();
static bool verifyGyroCalibration();
static void reportGyroVerification();
static void reportTrackStatus();
static void waitForPreparation();
static bool startCapture();
static void completeCapture();
static bool beginTrack();
static bool programControlPage(uint16_t index);
static void sealPage();
static bool appendRecord(const TrackFormat::Record& record);
static void onDrdy();
static void serviceDrdy();
static bool saveStride(const StrideStream::Result& stride);
static bool serviceFlash(bool prioritizeDrdy);
static bool finishTrack();
static void setCaptureError(const char* reason);
static void checkBattery();
static void showState();


// Initialize the flash, module and startup gyro calibration.
void setup()
{
  Serial.begin(115200);
  LEDPIN_PINMODE;
  Alarms::blueLEDoff();
  pinMode(INT_PIN, INPUT);
  pinMode(USFS_WAKE, OUTPUT);
  digitalWrite(USFS_WAKE, LOW);
  // Reset starts the test. Allow time to stand comfortably at the start.
  waitForPreparation();
  state = State::Calibrating;
  Alarms::blueLEDon();
  if (!reserveBlankSlot())
  {
    setCaptureError("No blank track slot, or QSPI flash not ready.");
    return;
  }

  bus.begin(100000);
  delay(2000);
  if (!module.init_USFSMAX())
  {
    setCaptureError("USFSMAX initialization failed.");
    return;
  }

  if (module.readFirmwareId(metadata.firmwareId))
    metadata.metadataFlags |= 1;
  if (module.Retreive_cfg())
  {
    metadata.metadataFlags |= 2;
    metadata.accelScale = Cfg[1].Ascale;
    metadata.accelOdr = Cfg[1].AODR;
    metadata.gyroScale = Cfg[1].Gscale;
    metadata.gyroOdr = Cfg[1].GODR;
    metadata.magOdr = Cfg[1].MODR;
    metadata.baroOdr = Cfg[1].PODR;
  }
  if (!ScaledSensorDataFlag || EulerQuatFlag)
  {
    setCaptureError("Track capture expects scaled sensor words and quaternion output.");
    return;
  }
  metadata.metadataFlags |= 4; // Host expects factory-scaled module words.
  metadata.metadataFlags |= 16; // Capture revision is present in the header.
  metadata.captureRevision = 'a';
  metadata.motionWindowUs = WalkSettings::windowUs;
  metadata.baselineStillUs = WalkSettings::baselineStillUs;
  metadata.stopStillUs = WalkSettings::stopStillUs;
  metadata.quietGyroRmsDps = WalkSettings::quietGyroRmsDps;
  metadata.quietGyroPeakDps = WalkSettings::quietGyroPeakDps;
  metadata.quietAccelRmsG = WalkSettings::quietAccelRmsG;
  metadata.quietGravityToleranceG = WalkSettings::quietGravityToleranceG;
  metadata.startGyroPeakDps = WalkSettings::startGyroPeakDps;
  metadata.startAccelRmsG = WalkSettings::startAccelRmsG;
  metadata.minSamplesPerWindow = WalkSettings::minSamplesPerWindow;
  metadata.startMotionWindows = WalkSettings::startMotionWindows;
  metadata.captureDurationUs = durationUs;
  metadata.gyroDpsPerCount = dps_per_count;
  metadata.accelGPerCount = g_per_count;
  bus.setClock(I2C_CLOCK);
  delay(100);
  if (!calibrateGyro())
  {
    setCaptureError("Gyro calibration request or busy-to-clear confirmation failed.");
    return;
  }

  // A calibration-done status is not evidence of a good zero-rate bias.
  // Keep the shoe still for this additional second before the stationary lead-in.
  Alarms::blueLEDon();
  if (!verifyGyroCalibration())
  {
    setCaptureError("Gyro verification failed. Keep the box still and reset.");
    return;
  }

  // Automatically begin recording the stationary lead-in.
  reportGyroVerification();
  if (!startCapture())
    setCaptureError("Could not start the walk capture.");
}


// Run one experiment per reset, giving sensor service priority over flash.
void loop()
{
  if (state == State::Capturing)
  {
    serviceDrdy();
    if (state == State::Capturing)
    {
      if (walkDetector.stopped || micros() - startedUs >= durationUs)
        completeCapture();
      else if (!serviceFlash(true))
        setCaptureError("Flash program failed or timed out during capture.");
    }
  }

  if (state != State::Capturing)
  {
    reportGyroVerification();
    reportTrackStatus();
  }
  if (state == State::Done) checkBattery();
  showState();
  if (state == State::Error)
  {
    if (flashOpen && !SFLASH.busy())
    {
      SFLASH.end();
      flashOpen = false;
    }
    if (errorReason && Serial)
    {
      Serial.println(errorReason);
      errorReason = nullptr;
    }
  }
}


// Stop acquiring on an error; a run without a verified footer is incomplete.
static void setCaptureError(const char* reason)
{
  if (state == State::Capturing) detachInterrupt(INT_PIN);
  errorReason = reason;
  state = State::Error;
}


// Indicate the ten-second preparation period before any calibration.
static void waitForPreparation()
{
  state = State::Preparing;
  const uint32_t start = millis();
  while (millis() - start < preparationMs)
  {
    showState();
    delay(10);
  }
}


// Open the reserved flash slot and arm the existing DRDY interrupt.
static bool startCapture()
{
  if (!beginTrack()) return false;
  uint8_t ignoredStatus;
  if (!module.readDataReadyStatus(ignoredStatus)) return false;
  failureStart = bus.failures();
  lastProcessedEdge = drdySequence;
  startedUs = micros();
  attachInterrupt(INT_PIN, onDrdy, RISING);
  state = State::Capturing;
  return true;
}


// Commit a normal stationary stop or a capped, explicitly labelled capture.
// The entire recorded rest interval is preserved for offline processing.
static void completeCapture()
{
  detachInterrupt(INT_PIN);
  serviceDrdy(); // Preserve a final pending observation before the deadline.
  if (state != State::Capturing) return;

  summary.actualDurationUs = min(micros() - startedUs, durationUs);
  summary.baselineEndUs = walkDetector.baselineEndUs;
  summary.motionStartUs = walkDetector.motionStartUs;
  summary.finalRestStartUs = walkDetector.finalRestStartUs;
  summary.invalidMotionWindows = walkDetector.invalidWindows;
  if (walkDetector.stopped) summary.stopReason = StationaryStop;
  else if (walkDetector.phase == WalkPhase::Baseline) summary.stopReason = BaselineTimeout;
  else if (walkDetector.phase == WalkPhase::AwaitingMotion) summary.stopReason = NoMotionTimeout;
  else summary.stopReason = WalkTimeout;

  const bool stationary = summary.stopReason == StationaryStop;
  const uint32_t limit = stationary ? summary.finalRestStartUs :
      summary.actualDurationUs - min(summary.actualDurationUs, uint32_t(60000));
  if (!strideStream.process(summary.motionStartUs, limit, true, stationary,
                            metadata.gyroDpsPerCount, metadata.accelGPerCount, saveStride))
  {
    setCaptureError("Stride processing or slot capacity failed.");
    return;
  }
  summary.sampleFaults = sampleFaults;
  summary.i2cFailures = bus.failures() - failureStart;
  Alarms::blueLEDon();
  if (!finishTrack())
    setCaptureError("Flash commit or verification failed. Check the slot with FlashReader.");
  else state = State::Done;
}


// Timestamp the latest host DRDY edge; no sensor or flash I/O in the ISR.
static void onDrdy()
{
  lastDrdyUs = micros();
  ++drdySequence;
}


// Preparation, calibration, and the stationary lead-in have distinct cues.
// Slow blinking means ready to walk or walking. Stay still at the finish;
// three flashes indicate a verified stop, two flashes a saved timeout.
static void showState()
{
  const uint32_t now = millis();
  const uint32_t savedPhase = now % 2200;
  const bool slowBlink = now % 1000 < 500;
  const bool preparing = state == State::Preparing && now % 400 < 150;
  const bool solid = state == State::Calibrating ||
      (state == State::Capturing && walkDetector.phase == WalkPhase::Baseline);
  const bool moving = state == State::Capturing &&
      walkDetector.phase != WalkPhase::Baseline && slowBlink;
  const uint32_t savedLength = summary.stopReason == StationaryStop ? 750 : 500;
  const bool saved = state == State::Done && savedPhase < savedLength &&
      savedPhase % 250 < 125;
  const bool error = state == State::Error && now % 240 < 120;
  // The low-battery alert remains available after the capture is saved.
  const bool batteryFlash = savedPhase < 800 && savedPhase % 160 < 80;
  if (state == State::Done && lowBattery ? batteryFlash :
      (preparing || solid || moving || saved || error)) Alarms::blueLEDon();
  else Alarms::blueLEDoff();
}


// Reserve a completely erased slot before the experiment.
static bool reserveBlankSlot()
{
  if (!SFLASH.begin()) return false;
  uint32_t first, slots;
  bool found = false;
  if (geometry(first, slots) && !SFLASH.busy())
  {
    for (uint32_t slot = 0; slot < slots && !found; ++slot)
    {
      const uint32_t base = slotAddress(first, slot);
      uint16_t index = 0;
      for (; index < slotPages; ++index)
      {
        if (!SFLASH.read(base + index * pageBytes, &verifyBuffer, sizeof(verifyBuffer)))
        {
          SFLASH.end();
          return false;
        }
        if (!erased(verifyBuffer)) break;
      }
      if (index == slotPages)
      {
        flashBase = base;
        reservedSlot = slot;
        found = true;
      }
    }
  }
  if (!SFLASH.busy()) SFLASH.end();
  return found;
}


// Confirm the module's gyro calibration starts and then completes.
static bool calibrateGyro()
{
  delay(5000);
  calibration.GyroCal();
  if (!gyroCalActive[0]) return false;
  const uint32_t start = millis();
  bool sawBusy = false;
  while (millis() - start < 10000)
  {
    uint8_t status;
    if (module.readCalibrationStatus(status))
    {
      if (status & 1) sawBusy = true;
      else if (sawBusy)
      {
        gyroCalActive[0] = 0;
        metadata.calibrationMs = millis() - start;
        return true;
      }
    }
    delay(10);
  }
  return false;
}


// Check actual fresh gyro output for one second after the module reports done.
// Use the existing DRDY interrupt and driver functions, just as in capture.
// Online mean and variance avoid allocating a sample buffer.
static bool verifyGyroCalibration()
{
  gyroVerificationAttempted = true;
  uint8_t status;
  if (!module.readDataReadyStatus(status)) return false;

  float mean[3] = {};
  float sumSquares[3] = {};
  uint32_t previousSequence = drdySequence;
  const uint32_t failureCount = bus.failures();
  bool missed = false;
  const uint32_t startMs = millis();
  attachInterrupt(INT_PIN, onDrdy, RISING);
  while (millis() - startMs < gyroVerifyMs)
  {
    noInterrupts();
    const uint32_t sequence = drdySequence;
    interrupts();
    if (sequence == previousSequence) continue;
    if (sequence - previousSequence > 1) missed = true;
    previousSequence = sequence;

    if (!module.readDataReadyStatus(status)) break;
    if (!(status & 0x01)) continue;
    if (!module.GyroAccel_getADC()) break;

    const uint16_t count = ++metadata.gyroVerifySamples;
    for (uint8_t axis = 0; axis < 3; ++axis)
    {
      const float rate = gyroADC[0][axis] * metadata.gyroDpsPerCount;
      const float delta = rate - mean[axis];
      mean[axis] += delta / count;
      sumSquares[axis] += delta * (rate - mean[axis]);
    }
  }
  detachInterrupt(INT_PIN);

  bool good = metadata.gyroVerifySamples >= gyroVerifyMinSamples &&
              !missed && bus.failures() == failureCount;
  for (uint8_t axis = 0; axis < 3; ++axis)
  {
    metadata.gyroVerifyMeanDps[axis] = mean[axis];
    const float variance = metadata.gyroVerifySamples > 1 ?
        sumSquares[axis] / (metadata.gyroVerifySamples - 1) : 0.0f;
    metadata.gyroVerifySigmaDps[axis] = sqrtf(fmaxf(variance, 0.0f));
    if (fabsf(mean[axis]) > gyroVerifyMaxBiasDps ||
        metadata.gyroVerifySigmaDps[axis] > gyroVerifyMaxSigmaDps) good = false;
  }
  gyroVerificationPassed = good;
  if (good) metadata.metadataFlags |= 8; // Stored in the existing track header.
  return good;
}


// Report the measured residual bias and noise once when USB is available.
// During an untethered capture these same values are stored in flash metadata.
static void reportGyroVerification()
{
  if (!gyroVerificationAttempted || gyroVerificationPrinted || !Serial) return;
  gyroVerificationPrinted = true;
  Serial.print("# GYRO_VERIFY ");
  Serial.print(gyroVerificationPassed ? "PASS" : "FAIL");
  Serial.print(" samples="); Serial.print(metadata.gyroVerifySamples);
  Serial.print(" mean_dps=");
  for (uint8_t axis = 0; axis < 3; ++axis)
  {
    if (axis) Serial.print(',');
    Serial.print(metadata.gyroVerifyMeanDps[axis], 4);
  }
  Serial.print(" sigma_dps=");
  for (uint8_t axis = 0; axis < 3; ++axis)
  {
    if (axis) Serial.print(',');
    Serial.print(metadata.gyroVerifySigmaDps[axis], 4);
  }
  Serial.println();
}


// Report the completed slot and termination reason when USB is available.
static void reportTrackStatus()
{
  if (!Serial || state != State::Done || savedPrinted) return;
  savedPrinted = true;
  Serial.print("# WALK_SAVED slot="); Serial.print(reservedSlot);
  Serial.print(" records="); Serial.print(summary.records);
  Serial.print(" duration_us="); Serial.print(summary.actualDurationUs);
  Serial.print(" stop_reason="); Serial.println(summary.stopReason);
}


// Program a header/footer outside the timed experiment, then verify readback.
static bool programControlPage(uint16_t index)
{
  const uint32_t address = flashBase + index * pageBytes;
  if (SFLASH.busy()) return false;
  controlPage.checksum = crc32(controlPage);
  if (!SFLASH.program(address, &controlPage, pageBytes)) return false;
  const uint32_t start = millis();
  while (SFLASH.busy())
    if (millis() - start >= 100) return false;
  return SFLASH.status() == SFLASH_STATUS_SUCCESS &&
         SFLASH.read(address, &verifyBuffer, pageBytes) &&
         memcmp(&controlPage, &verifyBuffer, pageBytes) == 0;
}


// Write and verify the header before the first timestamped sensor event.
static bool beginTrack()
{
  if (!SFLASH.begin()) return false;
  flashOpen = true;
  prepare(controlPage, flashBase / pageBytes, 0, Header);
  memcpy(controlPage.payload, &metadata, sizeof(metadata));
  return programControlPage(0);
}


// Publish the current page to the queue. The tail cannot be reused until
// the flash program completes. A partial final page is sealed at the stop.
static void sealPage()
{
  ++queuedPages;
  if (queuedPages > summary.maxQueuePages) summary.maxQueuePages = queuedPages;
  queueHead = (queueHead + 1) % queueCapacity;
  ++nextPageIndex;
  activeRecords = 0;
}


// Append one observation without waiting for flash. A full queue aborts
// the capture explicitly instead of overwriting unread data.
static bool appendRecord(const Record& record)
{
  if (summary.records >= maxRecords || queuedPages == queueCapacity)
  {
    ++summary.bufferOverruns;
    return false;
  }
  Page& page = pageQueue[queueHead];
  if (!activeRecords)
    prepare(page, flashBase / pageBytes, nextPageIndex, Data);
  memcpy(page.payload + activeRecords * sizeof(Record), &record, sizeof(record));
  page.recordCount = ++activeRecords;
  ++summary.records;
  if (activeRecords == recordsPerPage) sealPage();
  return true;
}


// Store displacement in the initial horizontal frame, plus vertical motion.
// X and Y are referenced to the shoe at startup, not magnetic north.
static bool saveStride(const StrideStream::Result& stride)
{
  using V = StrideStream::V;
  const V up = strideStream.up;
  V y = V{0,1,0} - up*up.y;
  if (y.length() < 0.01f) y = V{1,0,0} - up*up.x;
  y = y*(1.0f/y.length());
  const V x = y.cross(up);
  const V p = stride.displacement;
  const V v = stride.residual;
  const bool longInterval = stride.endUs - stride.startUs > 2000000;
  const Record record{stride.startUs,stride.endUs,p.dot(x),p.dot(y),p.dot(up),
                      v.dot(x),v.dot(y),v.dot(up),
                      uint32_t(longInterval) | (sampleFaults ? uint32_t(2) : uint32_t(0))};
  if (!appendRecord(record)) return false;
  summary.netX += record.dx;
  summary.netY += record.dy;
  summary.netZ += record.dz;
  summary.pathM += hypotf(record.dx,record.dy);
  summary.longIntervals += longInterval;
  return true;
}


// Service the host interrupt first. Fusion is still active on the module,
// while the host estimator uses the calibrated gyro and accelerometer.
static void serviceDrdy()
{
  noInterrupts();
  const uint32_t sequence = drdySequence;
  const uint32_t edgeUs = lastDrdyUs;
  interrupts();
  const uint32_t newEdges = sequence-lastProcessedEdge;
  if (!newEdges) return;
  lastProcessedEdge = sequence;
  const uint32_t elapsedUs = edgeUs-startedUs;
  if (elapsedUs >= durationUs) return;

  const uint32_t serviceStart = micros();
  StrideStream::Sample sample{};
  sample.us = elapsedUs;
  summary.observedEdges += newEdges;
  summary.coalescedEdges += newEdges-1;
  uint8_t status;
  const bool read = module.readDataReadyStatus(status) &&
                    (status & 3) == 3 && module.GyroAccel_getADC();
  if (read) {
    memcpy(sample.g,gyroADC[0],sizeof(sample.g));
    memcpy(sample.a,accADC[0],sizeof(sample.a));
    ++summary.gyroSamples;
    ++summary.accelSamples;
    strideStream.add(sample,metadata.gyroDpsPerCount,metadata.accelGPerCount);
  }
  if (!read || newEdges != 1) ++sampleFaults;
  walkDetector.observe(elapsedUs,read && newEdges==1,sample.g,sample.a,
                       metadata.gyroDpsPerCount,metadata.accelGPerCount,
                       metadata.gyroVerifyMeanDps);
  if (!walkDetector.stopped && elapsedUs > StrideStream::lagUs &&
      !strideStream.process(walkDetector.motionStartUs,elapsedUs-StrideStream::lagUs,
                            false,false,metadata.gyroDpsPerCount,
                            metadata.accelGPerCount,saveStride))
    setCaptureError("Stride processing or slot capacity failed.");
  const uint32_t serviceUs = micros()-serviceStart;
  if (serviceUs > summary.maxServiceUs) summary.maxServiceUs = serviceUs;
}


// Poll an ongoing program or start one queued page when the flash is idle.
// No waiting for flash during motion; SFLASH itself still issues commands
// synchronously, so measure the longest call and monitor lost DRDY edges.
static bool serviceFlash(bool prioritizeDrdy)
{
  const uint32_t startUs = micros();
  if (programInFlight)
  {
    if (startUs - lastFlashPollUs < 250) return true;
    lastFlashPollUs = startUs;
    const bool busy = SFLASH.busy();
    const uint32_t callUs = micros() - startUs;
    if (callUs > summary.maxFlashCallUs) summary.maxFlashCallUs = callUs;
    if (busy) return millis() - programStartMs < 100;
    if (SFLASH.status() != SFLASH_STATUS_SUCCESS) return false;
    programInFlight = false;
    queueTail = (queueTail + 1) % queueCapacity;
    --queuedPages;
    ++summary.dataPages;
    return true;
  }

  if (!queuedPages) return true;
  if (prioritizeDrdy && drdySequence != lastProcessedEdge) return true;
  Page& page = pageQueue[queueTail];
  page.checksum = crc32(page);
  const uint32_t address = flashBase + page.pageIndex * pageBytes;
  if (!SFLASH.program(address, &page, pageBytes)) return false;
  programInFlight = true;
  programStartMs = millis();
  lastFlashPollUs = micros();
  const uint32_t callUs = lastFlashPollUs - startUs;
  if (callUs > summary.maxFlashCallUs) summary.maxFlashCallUs = callUs;
  return true;
}


// After the experiment, finish the queued writes and verify every data page.
// The fixed final slot page holds the commit footer; interrupted runs are
// ignored by the reader. No flash readback is performed during acquisition.
static bool finishTrack()
{
  if (activeRecords) sealPage();
  const uint32_t start = millis();
  while (queuedPages)
  {
    if (!serviceFlash(false) || millis() - start >= 3000) return false;
  }
  if (!summary.gyroSamples || !summary.accelSamples ||
      !validateDataPages(flashBase, metadata, summary, verifyBuffer)) return false;

  prepare(controlPage, flashBase / pageBytes, slotPages - 1, Footer);
  memcpy(controlPage.payload, &summary, sizeof(summary));
  if (!programControlPage(slotPages - 1)) return false;
  SFLASH.end();
  flashOpen = false;
  return true;
}

// Read at the first idle opportunity, then once per minute. Hysteresis
// keeps the warning stable near the threshold.
static void checkBattery()
{
  const uint32_t now = millis();
  if (batteryChecked && now - lastBatteryCheckMs < batteryCheckIntervalMs) return;
  lastBatteryCheckMs = now;
  batteryChecked = true;

  const float volts = STM32WB.readBattery();
  if (!isfinite(volts) || volts <= 0.0f) return;
  lowBattery = volts < (lowBattery ? batteryRecoveredVolts : lowBatteryVolts);

  if (Serial)
  {
    Serial.print("Battery voltage: ");
    Serial.print(volts, 3);
    Serial.println(lowBattery ? " V (charge needed)" : " V");
  }
}


