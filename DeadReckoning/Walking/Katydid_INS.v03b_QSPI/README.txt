Katydid INS v.03b | Automatic shoe-mounted WalkCapture

This is a derivative of v.02i. Raw full-rate sensor configuration,
100 kHz initialization, 400 kHz capture, gyro verification, the 64-page
SRAM queue and flash programming/verification are retained.
It uses the repaired 64 MHz STM32WB core.

v.03b changes the one-second gyro verification standard deviation limit
from 0.15 to 0.35 deg/s on each axis to accommodate standing on a shoe.
The absolute mean-bias limit remains 0.25 deg/s and all other
verification requirements and motion/stop thresholds are unchanged.
The v.03a reader remains compatible; format 4 and slot geometry are
unchanged. No erase is required when switching from v.03a if free slots
remain. A failed gyro verification does not start or reserve a written
capture header.

IMPORTANT: Format 4 uses the full 16 MiB QSPI address space, with five
fixed slots, each holding up to 60 seconds (60,000 records maximum).
Save any earlier tracks using their matching reader, then erase QSPI
once before the first v.03b test. No erase between the five runs.
The recorder itself never erases or overwrites used pages. Format-3
readers cannot read these new walk slots.

Mount the box securely on the shoe and align yourself with the straight
track. The unit starts automatically at every reset or power-on, including
the reboot after uploading firmware. For an untethered test, disconnect
USB and reset when in position; the BOOT button is not used.

LED indications and operation (one walk per reset):
  1. Reset. Fast blinking for ten seconds: prepare and get into position.
  2. Solid LED: flash/sensor initialization, gyro calibration and verified
     zero-rate bias. Remain stationary. This phase includes the original
     startup delays, so its duration varies.
  3. Solid continues: recording starts automatically. The device checks
     for five continuous seconds of stationary IMU data.
  4. Slow blink (1 Hz): ready to walk. Walk at a comfortable pace;
     no need to watch the LED during the traversal. The recorder keeps
     all samples while waiting for actual motion and during walking.
  5. Arrive and stand still. After detected walking, five consecutive
     seconds of stationary data trigger automatic capture termination.
     The LED is solid while the queued flash pages and footer are verified.
  6. Repeating THREE short flashes: normal stationary stop, saved.
     Repeating TWO short flashes: saved at the 60-second cap; inspect
     the exported stop reason before accepting it as a completed walk.
     Very rapid continuous flashing: fault. Keep still and reset if
     startup gyro verification fails. Five rapid flashes then a pause
     after saving mean battery below 3.65 V (charge).
  7. Reset for the next walk.

Capture duration:
  The 60-second cap starts when recording begins, after preparation and
  gyro calibration. It includes stationary lead-in, any wait before first
  motion, the walk, and destination rest. The capture ends early only
  after verified baseline, detected walking, and continuous final rest.
  An unstarted or unfinished walk is still saved at the cap, with an
  explicit baseline_timeout, no_motion_timeout or walk_timeout reason.

WalkDetector.h contains the adjustable recording-control settings:
  100 ms IMU measurement windows with at least 50 valid fresh samples.
  A quiet window requires gyro RMS <= 2 dps, peak <= 5 dps,
  three-axis acceleration variation RMS <= 20 mg about the local mean,
  and mean gravity magnitude within 50 mg of 1 g.
  Motion onset requires two consecutive nonquiet windows including
  a strong motion observation (8 dps peak gyro, 30 mg accel variation,
  or mean gravity outside the quiet range).
  Missing/invalid samples cancel any continuous-still dwell. A separate
  five-second dwell prevents a normal short stance from ending capture.
  These provisional thresholds operate recording control, not pedestrian
  step-level ZUPT. Full raw data are retained for the offline estimator.
  Inherited module/gyro calibration LED toggles are replaced by equivalent
  delays in this derivative so the main sketch owns its LED indications.

First experiment:
  Use a measured short straight path (e.g. 5-10 m), with both the start
  and destination foot placement documented. Stand still until the slow
  blink; walk without rushing; stand still until the terminal pattern.
  Note the actual distance and which foot carries the sensor. Record
  any pause or adjustment. For the first test, one normal walk is enough
  to check the stop detector and capture timing before the 28 m test.

Readout:
  Upload Katydid_INS.v03a_FlashReader using normal internal flash DFU.
  Connect CoolTerm, timestamps OFF. L lists verified walks; D dumps
  latest; S0 + Enter dumps slot 0, S1 selects slot 1, etc. Save the full
  output as plain text and wait for # COMPLETE before the next command.

  Header # WALK_CONFIG prints thresholds; # WALK reports baseline_end_us,
  motion_start_us, final_rest_start_us, actual duration, and stop reason
  measured relative to capture start. These are recording-control events
  and do not constrain the displacement estimator. CSV columns are the
  same individual timestamped native gyro/accel/fusion samples as v.02i.
  The footer includes record counts, missing edges, I2C failures, queue
  high-water mark, maximum latency and invalid_motion_windows.
  For a normal walk expect stop_reason=stationary, no missed edges,
  no I2C failures or overruns, and a final five-second quiet interval.
