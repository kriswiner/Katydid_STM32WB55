**Sensor acquisition and stationary detection**

The shoe-mounted Katydid logs factory-calibrated three-axis acceleration and angular velocity from the
USFSMAX at approximately 863 Hz. Each fresh sample is timestamped at the host data-ready interrupt.
The MAX32660 quaternion, gravity vector and gravity-free linear acceleration are also recorded at
approximately 115 Hz for comparison. WalkCapture v.03b verifies the gyro calibration, obtains five
seconds of quiet initial data, detects walking, and terminates after five continuous seconds of rest
(60-second maximum capture). The raw data are streamed to QSPI through a page queue. These
recording-control functions execute on the STM32WB55 MCU.

**Attitude estimation and gravity removal**

The present trajectory estimator replays the logged accelerometer and gyro data offline. Initial stationary
samples establish a residual gyro bias and the gravity vector in the starting sensor frame. The
bias-corrected angular rates are integrated using the actual timestamps to propagate a quaternion; the
USFSMAX gyro Z-axis sign is inverted to match the accelerometer coordinate convention, as in the
original host fusion code. The resulting rotation transforms acceleration into the initial reference frame,
from which the resting gravity vector is subtracted. This gives the linear acceleration to integrate. The
current estimator uses these host-derived quantities; the USFSMAX fusion outputs are retained for
comparison, and magnetic heading and prescribed stride length are not used.

**Stride integration and zero-velocity correction**

Brief low-motion intervals when the sensed foot is planted provide velocity constraints. 
A simple zero-velocity correction is applied independently to each detected stride.

1. Identify a stationary interval when the shoe is planted.
2. Integrate the gyro to determine attitude throughout the stride.
3. Remove gravity from the accelerometer measurements.
4. Integrate acceleration to obtain velocity, starting from zero.
5. At the next stationary interval, calculate the residual velocity error.
6. Distribute that error linearly over the stride, then integrate the corrected velocity to obtain displacement.
   
Mathematically, for a stride of duration \(T\):

<img width="318" height="53" alt="Capture" src="https://github.com/user-attachments/assets/1ebf560d-0fc0-4ff8-ab17-c2c6d4b251ed" />

This is equivalent to removing a constant acceleration error over that stride. The principal advantage is that velocity errors accumulate over approximately one to two seconds, instead of the entire traversal.

Candidate stance intervals are found from the gyro RMS, accelerometer variation and acceleration magnitude in short
windows. For each interval between selected stance times, linear acceleration is integrated to velocity
and position. The residual terminal velocity is distributed as a linear correction over the interval,
equivalent to subtracting a constant acceleration error. If T is the stride interval, the corrected
displacement is

pcorrected = praw - (T/2) vraw(T).

The corrected displacement vectors are summed into a trajectory and projected onto the horizontal
plane. This method needs no measured reference distance, magnetometer or Kalman filter. The
calculation is amenable to real-time execution on the MCU, while the current experiments use offline
replay to refine stance detection.
