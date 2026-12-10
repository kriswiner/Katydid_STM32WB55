**Data acquisition**
The Katydid records individual factory-calibrated accelerometer and gyroscope samples from the USFSMAX at approximately 863 Hz, 
together with the coprocessor quaternion, gravity vector and linear acceleration at approximately 115 Hz. Timestamped data are 
logged to QSPI flash using a buffered page-writing method. Twenty-second experiments include stationary periods before and after 
translation, providing measurements for bias estimation and zero-velocity correction.

**Traversal estimation**
The host estimates residual gyro bias and initial attitude from the stationary data preceding motion. The actual traversal interval 
is determined automatically from accelerometer and gyroscope measurements. Gyroscope integration tracks changes in orientation, allowing 
gravity to be removed from the measured acceleration before double integration to estimate three-dimensional displacement. Known stationary
conditions at both endpoints are used to correct accumulated velocity errors. An additional attitude correction uses the final stationary 
gravity vector to reduce residual tilt error. Bidirectional attitude integration and time-dependent bias corrections were also evaluated 
but provided little additional improvement.

**Experimental results**
For repeated three-foot traversals, the three best runs in one four-run experiment achieved a mean absolute along-track error of 
approximately 6%. A subsequent eight-run experiment produced a mean absolute error of 27%, demonstrating considerable variability 
associated with hand-directed motion and mechanical disturbances. The estimated direction of travel was generally correct. These 
experiments established a functional data acquisition and analysis workflow and identified stationary detection, gravity compensation 
and motion quality assessment as important areas for further development of IMU-only dead reckoning.

