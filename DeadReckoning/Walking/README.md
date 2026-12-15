## Sensor acquisition and recording control

The Katydid is attached to the side of the left shoe for the walking experiments. WalkCapture v.03b logs factory-calibrated three-axis acceleration and angular velocity from the USFSMAX at approximately 863 Hz. The data are timestamped at the host data-ready interrupt. The MAX32660 quaternion, gravity vector and linear acceleration are also recorded at approximately 115 Hz, providing a reference for evaluating the coprocessor's fusion algorithm. Data are transferred to QSPI flash using a buffered page-writing method as they are acquired.

The device starts automatically on reset, allowing ten seconds for the user to prepare before gyro calibration begins. After calibration and verification, the recorder requires five continuous seconds of stationary data before indicating that walking can begin. It then detects the onset of walking and automatically terminates the recording when the shoe has come to rest for five continuous seconds. A maximum recording duration of 60 seconds accommodates longer walks and provides a fallback if motion or rest is not detected. These recording-control functions execute on the STM32WB55 MCU. FlashReader v.03a exports the recorded samples and capture diagnostics for offline analysis on the laptop.

## Attitude estimation and gravity removal

The trajectory estimator uses the factory-calibrated gyro and accelerometer samples recorded throughout the walk. The initial stationary data are used to estimate the residual gyro bias and the direction of gravity in the starting sensor frame. We integrate the bias-corrected angular rates using the actual sample timestamps to propagate a quaternion continuously through the walk. The USFSMAX gyro Z-axis sign is inverted to match the accelerometer coordinate convention, as in the original host fusion code. The estimated quaternion rotates the measured acceleration into the starting reference frame, from which we subtract the initial resting acceleration vector to obtain an estimate of linear acceleration.

We compared this method with the USFSMAX-supplied gravity, linear acceleration and quaternion outputs on the same recorded walking experiments. For the current shoe-mounted test conditions, gyro-derived attitude and gravity removal produced substantially more accurate displacement estimates. During walking, the coprocessor gravity direction differed from the gyro-derived direction by approximately 13.5–15.8 degrees RMS across five tests. This suggests that the dynamic acceleration of the foot may influence the coprocessor's gravity estimate. The coprocessor's fusion outputs continue to be recorded for comparison.

## Stride detection and trajectory estimation

Individual stance intervals are detected offline from the gyro RMS angular rate, accelerometer variation and the proximity of the mean acceleration magnitude to 1 g in short, overlapping measurement windows. We select a low-motion point within each candidate stationary interval to delimit successive stride intervals. A separate, longer stationary dwell is used by the recorder to determine when the entire walk has ended.

Linear acceleration is integrated to obtain velocity and displacement over each interval between detected stationary foot placements. The residual velocity at the next stance is used to correct the accumulated velocity and displacement errors over that interval. The corrected displacement vectors are summed to reconstruct the three-dimensional trajectory and projected onto the horizontal plane to estimate horizontal travel. The attitude quaternion is propagated continuously, and the velocity estimate is reset at successive confirmed stances. Recalibration of the residual gyro or accelerometer biases during individual stances is a potential future improvement.

The principle and mathematics of the zero-velocity correction, including its distinction from sensor bias recalibration, are explained in detail in the [main DeadReckoning README](../README.md#zero-velocity-correction-and-sensor-bias-recalibration).

The current estimator determines the trajectory without a prescribed stride length, a measured track distance or a Kalman filter. Relative changes in heading are obtained from gyro integration, and the initial USFSMAX quaternion can optionally supply a compass reference for expressing the trajectory in compass coordinates. The measured track dimensions are used to assess the resulting estimates.

## Preliminary experimental results

Four successive straight walks along a 208.5-inch path, twice forward and twice in reverse, gave the following estimated horizontal endpoint displacement magnitudes.

| Trial | Direction | Estimated distance (inches) | Signed error |
| --- | --- | ---: | ---: |
| 1 | Forward | 204.93 | −1.71% |
| 2 | Reverse | 207.42 | −0.52% |
| 3 | Forward | 207.75 | −0.36% |
| 4 | Reverse | 206.82 | −0.80% |

The mean absolute distance error was 0.85%, with a standard deviation of 1.26 inches in the four estimated distances.

A separate two-leg test consisted of a 208.5-inch straight walk followed by a 90-degree turn and a 90.5-inch straight walk. The estimated total horizontal path length was 292.2 inches for the measured 299-inch path (2.28% error), and the angle between the estimated travel directions was 93.2 degrees.

These preliminary results characterize the present indoor shoe-mounted test configuration. Longer routes, additional turns and closed-loop experiments will help determine how longitudinal and lateral position errors accumulate over distance.

**Complete loop walk results**

Four complete ~30 meter loop circuits following the irregularly-placed wood inlay at the boundary of an oak wood floor produced the followiong results:

<img width="827" height="844" alt="LoopResults" src="https://github.com/user-attachments/assets/ecbb9387-0c63-4427-a0ac-a1e1bd4aa1c3" />


Four forward walks followed a 30.37 m loop marked by a cherry-wood floor inlay. Offline reconstruction using stance-to-stance zero-velocity corrections gave a mean horizontal path length of 29.90 m, with a sample standard deviation of 0.26 m (0.87%). The mean estimate was 1.54% short of the measured inlay length, and the mean horizontal end offset was 27 cm (0.90% of the loop length). One recording reached its time limit as the last step was placed and is included provisionally. Using only the three runs with confirmed stationary finishes gives a 1.74% mean shortfall, a 0.28 m standard deviation, and a 30 cm mean horizontal end offset.

All four earlier walks on a 208.5-inch straight path also came up short, by 0.85% on average. If the same fractional shortfall carried over to the loop, it would account for about 26 cm of the 47 cm mean deficit. Corner cutting could contribute to the remaining difference. The estimator sums straight-line distances between successive planted positions of the instrumented shoe, so a pair of stances that straddles a turn can yield a shorter distance than following the inlay through the vertex. The trials offer a way to estimate the scale of these effects, but do not establish how much each contributed.

The systemic ~1% shortfall in the distance estimation was reduced to ~ -0.35% when better care was taken to line up the test device consistently on the floowr inlay. This error (0.0035 x 208.5 inches ~ 0.73 inches) is about the same as the width of the inlay used as a fiducial, so is at the limit of accuracy.

### Effect of zero-velocity correction

On three walks along a measured **208.5-inch (5.296 m)** straight path, the on-device estimator achieved a **0.70% mean absolute error in horizontal endpoint distance**. We reconstructed two comparison cases from the same logs using the recorded displacement vectors and signed terminal velocity residuals. Both comparisons used the same stance times and attitude estimates as the on-device calculation.

| Velocity treatment | Mean absolute endpoint error | Range across three walks |
| --- | ---: | ---: |
| Continuous double integration | 95% | 39–185% |
| Zero-velocity reset at each stance | 9.1% | 6.4–11.5% |
| Stance reset plus linear correction over the preceding stride | **0.70%** | **0.35–1.13%** |

Resetting velocity at each stance prevents the residual velocity from carrying into the next stride. The linear correction uses that residual to adjust the displacement accumulated during the preceding stride. In these three walks, adding the correction reduced mean endpoint-distance error by **about 13×**, from roughly **10% to 1%**.

For **summed horizontal path length**, mean absolute error fell from **14.0% to 0.56%**. One walk with large estimated sideways drift accounted for much of the reset-only error.
