Katydid INS v.02i | Eight-traversal validation

This revision uses the same format-3 QSPI record/page layout as v.02g.
The optional header includes verified gyro residual mean/noise and the capture revision.
FlashReader v.02f reads v.02g, v.02h and v.02i tracks. Existing v.02g runs
can remain in flash. For the eight-traversal experiment, back up any existing runs and erase once to make all eight slots available.
Back up any captures before erasing the flash.

Startup gyro verification:
  After the USFSMAX calibration busy-to-clear status, the recorder
  measures fresh gyro readings for an additional second. Keep the box
  stationary until the short single ready flash appears.
  The check requires at least 500 fresh samples, no failed I2C reads or
  coalesced edges during the check, absolute mean <= 0.25 dps and
  standard deviation <= 0.15 dps on each axis. The thresholds are near
  five and three times the observed settled gyro noise, respectively.
  A failed check produces the normal rapid fault flashes and does not
  arm. Keep the box still and reset. If USB is connected, the main sketch
  reports # GYRO_VERIFY PASS/FAIL with the measured mean and sigma.
  Passing results are stored in the track header and printed by the reader.
  Calibration verification executes before acquisition, so it does not
  change the timestamped logging path.

TrackCapture v.02i:
  - One 20-second run per reset. Same 5 s still / 10 s motion / 5 s still.
  - Same 100 kHz initialization and 400 kHz run-mode I2C, module ODRs and
    fusion settings as v.02g. Use the repaired 64 MHz STM32WB core and the
    Katydid board variant BUTTON mapping (STM32WB_GPIO_PIN_PH3).
  - On each observed DRDY edge, read the module's data-ready flags. Store
    fresh gyro and accelerometer words individually, and when fusion is
    ready, read quaternion, linear acceleration and gravity together.
  - No 10 ms averaging in the recorder; all successfully read fresh
    samples have an individual host DRDY timestamp. The two read-completion
    offsets are relative to that edge. The MAX32660 provides no independent
    source timestamp. A coalesced edge count indicates missing observations.
  - A page holds 5 x 44-byte records. Up to 20,000 records per track.
    Approximately 17,260 records anticipated from previous 863 Hz DRDY
    measurements, with fusion data on a subset of those events.
  - A 64-page (16 KiB) RAM queue absorbs short programming delays. Sensor
    service has priority. Page programs start when no program is in flight,
    busy status is polled between sensor services, with a 100 ms program
    timeout. The underlying flash API still performs synchronous command
    transfers; lost events and latency must be evaluated on hardware.
  - After the run, finish queued programs and check every data page CRC,
    count and timestamp before committing and verifying the footer. No erase
    or readback during motion. A queue overrun or flash failure aborts the
    capture; the reader ignores incomplete tracks. Up to 8 slots.
  - No serial output during a capture. Idle voltage checks retained.

Eight-traversal procedure:
  1. Save existing captures if needed, and erase QSPI once. This gives
     eight available slots. There is no separate new stationary test in
     this batch, because the v.02h stationary logger test already passed.
     Upload v.02i TrackCapture.
  2. Use the same measured three-foot dining-table track, nonmagnetic
     stops and sensor orientation. Keep the box still until the single
     ready blink after gyro calibration and the one-second verification.
  3. Press BOOT once. Steady LED = first five seconds. Slow (1 Hz) blink =
     middle ten seconds. Steady again = last five seconds and final save.
     Repeating three flashes = verified complete. Reset for next run.
     Continuous rapid blinking = fault; five quick flashes then a pause =
     battery low. Do not reset before save completes.
  4. Record four forward and four reverse runs in alternating order.
     Slots 0,2,4,6 forward; slots 1,3,5,7 reverse, if following this order.
     Record actual slot and direction, and any unusual motion or impact.
     Stop at the endpoint gently and hold the device at rest.
  5. Upload FlashReader v.02f using normal internal flash DFU. Connect
     CoolTerm at 115200, timestamps OFF. L lists verified slots, D dumps
     newest, S0 + Enter dumps slot 0, S1 selects slot 1, etc. Lowercase
     accepted. Save all exports in a plain text file. Wait for # COMPLETE
     after each slot before sending the next command.
  6. The new reader reports # CAPTURE_REVISION v.02i and # GYRO_VERIFY.
     When USB is connected, the recorder also reports TRACK_READY and
     TRACK_SAVED slot numbers. It does not print during capture.

CSV format:
  t_edge_us is elapsed host micros at the observed interrupt, independently
  of flash write time. status is the decimal data-ready byte. flags:
    bit 0 (1): status read OK
    bit 1 (2): gyro valid/fresh
    bit 2 (4): accel valid/fresh
    bit 3 (8): linear acceleration and gravity valid/fresh
    bit 4 (16): quaternion valid/fresh
    bit 5 (32): read or quaternion validation fault
  Blank fields indicate unavailable data, not a zero sample. Gyro and accel
  are native counts; use the scaling factors from the metadata. Quaternion
  is Q14 (divide by 16384). Linear acceleration and gravity are native
  fusion counts, approximately 0.000488 g/count in the present configuration
  as established by the v.02f stationary gravity vector. Confirm as needed.
  imu_read_us and fusion_read_us quantify delay to successful I2C completion
  from the associated edge. They are not sensor source timestamps.

Footer checks:
  records, observed_edges, gyro_samples, accel_samples, fusion_samples,
  coalesced_edges, i2c_failures, quaternion_failures, max_service_us,
  max_queue_pages, buffer_overruns, max_flash_call_us, data_pages.
  For the first stationary test, verify zero coalesced_edges, i2c_failures
  and buffer_overruns and assess the observed edge rate and queue high-water
  mark. If loss occurs, save the result and share it before moving tests.


Offline analysis (AnalyzeTrack.py):
  Replay the reader CSV on the PC using Python 2.7 or 3 without packages.
  Example (PowerShell, from this package folder):
    python AnalyzeTrack.py "C:\path\to\capture.txt" --distance-ft 3 --forward-slots 0,2,4,6 --reverse-slots 1,3,5,7
  Specify the actual direction/slot mapping. The known distance is used
  only in scoring, after the displacement estimates have been computed.

  Frozen primary estimator: the v.02h gyro integration with endpoint tilt
  alignment and a zero-final-velocity correction, using real sample times.
  Quiet pre/post intervals and the actual movement duration are detected
  from USFSMAX gyro and acceleration. This assumes one traversal after 5 s.
  A small preparatory disturbance extends the start to the preceding quiet
  interval; the measured distance does not determine this window.

  For comparison, the script calculates four estimates on the same data:
    1. Gyro, using initial bias and zero-final-velocity correction.
    2. Primary: gyro plus endpoint gravity alignment.
    3. Forward/backward gyro integration, using interpolated start/end
       bias and endpoint gravity alignment. The backward path shares the
       same gyro measurements and preserves the forward yaw.
    4. Method 3 plus a linearly varying acceleration residual from the
       two stationary gravity-aligned endpoint means.
  The last two did not materially improve the four available v.02h
  validation slides, so the simpler method 2 remains the primary method.
  A single static orientation cannot identify all accelerometer biases.

  Per-slot quality: pre/post bias, peak angular rate and acceleration,
  peak tilt, motion duration, disagreement between the attitude paths,
  end acceleration residual and uncorrected final speed. A warning at
  >0.50 m/s final speed is an advisory selected from the development
  data; it does not reject the run. Valid captures are scored whether or
  not their distance estimate is close to the measured track length.

  Report signed mean, sample SD of signed errors, MAE, median absolute and
  maximum absolute error, with the primary method also split by direction.
  When at least eight valid repeated trials are available, flag any signed,
  direction-aligned error more than two sample SD from the batch mean and
  report the screened MAE separately. Do not apply this to arbitrary
  path lengths or treat it as evidence of a mechanical fault. The all-run
  primary result remains the benchmark.

  Incomplete capture, missing IMU data, excessive gyro bias/noise, or no
  confirmed rest at either end are explicit data-quality failures.
  No BMA400 or sensor-setting changes. Raw capture remains unchanged.