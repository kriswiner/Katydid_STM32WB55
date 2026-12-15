Katydid v.04a | On-device stride estimation

Sketches
  Katydid_INS.v04a_WalkCapture   Records one trial after reset.
  Katydid_INS.v04a_FlashReader   Lists and exports committed trials.

Use Katydid-WB55CG with the repaired 64 MHz TleraCorp STM32WB core.
Save any format-5 trials using the v.03c reader before erasing QSPI.
Erase QSPI once before starting format 6. There are 32 append-only slots.
Each slot reserves 10,752 bytes and can hold up to 240 stride intervals.
The recording cap is 90 seconds including stationary lead-in and finish.
A run writes a header, compact stride pages, and a verified commit footer.
The data are independent of USB or BLE during collection.

First test
  1. Load WalkCapture. Leave the assembled unit completely still on a
     stable surface, reset it, and keep it still through the 90 s capture.
  2. Wait for the repeating two-flash saved pattern. This is an expected
     no-motion timeout. A walking trial with a stationary finish gives
     three flashes. Continuous rapid blinking indicates an error.
  3. Load FlashReader to internal flash using the usual upload workflow.
     Connect to USB serial at 115200 and send D (latest) or L (list).
     S0 through S31 followed by Enter selects a slot. The stationary
     trial should show no_motion_timeout, zero strides and zero distances.
  4. Reinstall WalkCapture for a straight walk. Reset at the start,
     remain still until the slow blink, walk the 208.5-inch path, then
     hold the foot planted until the three-flash pattern. Save the reader
     output, including the COMPLETE line, for review.

What is calculated
  The capture-control detector and gyro checks use the v.03c thresholds.
  The stride detector uses centered 100 ms windows at a 20 ms hop and
  chooses the quietest eligible anchor in each group. Raw samples are
  held in a bounded RAM ring and processed about 5.26 s behind capture
  so the final quiet dwell can determine which anchor ends the walk.
  No full-rate samples are written to QSPI. Capture flags identify long
  intervals and indicate prior sample faults. Read the trial counters
  before trusting a trajectory with lost samples.

  Each row contains anchor times, horizontal stride length, signed X/Y/Z
  displacement, and signed pre-correction velocity residual. The axes
  are fixed at startup, with Z along the initial gravity-reference
  axis. The sum of horizontal stride lengths is path_m. The norm of
  (net_x_m,net_y_m) is straight endpoint distance or loop closure.
  Calibrated gyro and accelerometer drive the estimator. The host does
  not read the module's fusion outputs during capture in this revision.

Verification
  Both sketches compiled and linked for Cortex-M4 using the local
  Katydid core and the same core/library objects as the earlier builds.
  The archived-data check exercised the stance-selection calculation
  and compared checkpoint integration against the existing Python replay.
  It covered two straight files and three forward-loop slots, including
  a timeout. It used recorded motion and stop times. This check validates
  the equations and replay anchors, not on-board execution or timing.
