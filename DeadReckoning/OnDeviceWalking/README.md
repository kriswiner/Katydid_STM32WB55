## On-device walking estimator (v.04)

The v.03 walking sketches recorded timestamped, full-rate USFSMAX sensor data to QSPI flash. After each walk, a Python replay selected 
stationary foot placements, integrated the calibrated gyro and accelerometer data, and used each confirmed stance to correct the velocity 
error accumulated over the preceding stride.

Version v.04a moves stance selection, inertial integration, and zero-velocity correction onto the Katydid’s STM32WB55. The MCU keeps a short 
rolling buffer of full-rate samples in RAM and writes one compact record per accepted stance-to-stance interval to QSPI. Each record includes 
the interval times, three-axis displacement, horizontal interval length, signed velocity residual before correction, and quality flags. A trial 
summary reports total horizontal path length, net displacement by axis, and diagnostics. The matching FlashReader exports these records over USB 
as CSV, which is enough to reconstruct and plot the trajectory.

The first stationary test produced zero strides and zero displacement. In three subsequent walks along the measured **208.5-inch (5.296 m)** 
straight path, the on-device estimator achieved a **0.70% mean absolute error in horizontal endpoint distance**. The horizontal path length 
sums the lengths of the individual intervals. The horizontal endpoint distance is the magnitude of the net X and Y displacement and serves as 
the closure error when a walk returns to its starting point.

### Effect of zero-velocity correction

On three walks along a measured **208.5-inch (5.296 m)** straight path, the on-device estimator achieved a **0.70% mean absolute error in horizontal endpoint distance**. We reconstructed two comparison cases from the same logs using the recorded displacement vectors and signed terminal velocity residuals. Both comparisons used the same stance times and attitude estimates as the on-device calculation.

| Velocity treatment | Mean absolute endpoint error | Range across three walks |
| --- | ---: | ---: |
| Continuous double integration | 95% | 39–185% |
| Zero-velocity reset at each stance | 9.1% | 6.4–11.5% |
| Stance reset plus linear correction over the preceding stride | **0.70%** | **0.35–1.13%** |

Resetting velocity at each stance prevents the residual velocity from carrying into the next stride. The linear correction uses that residual to adjust the displacement accumulated during the preceding stride. In these three walks, adding the correction reduced mean endpoint-distance error by **about 13×**, from roughly **10% to 1%**.

For **summed horizontal path length**, mean absolute error fell from **14.0% to 0.56%**. One walk with large estimated sideways drift accounted for much of the reset-only error.
