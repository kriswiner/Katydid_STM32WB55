## Dead Reckoning using inertial sensors

Here we are making use of the [Katydid](https://www.tindie.com/products/tleracorp/katydid-wearable-ble-sensor-board/) wearable development platform with a [USFSMAX module](https://www.tindie.com/products/onehorse/usfsmax-module-and-carrier/?pt=ac_prod_search) to estimate distance traversal (*i.e.*, dead reckoning) using the calibrated IMU sensor data and other outputs of the USFSMAX module for inertial navigation.

We mounted the Katydid on top of an off-the-shelf Hammond box ([1551QTBU](https://www.hammfg.com/pdf/1551Q.pdf)) so the USB connector, power switch, and reset and user buttons could be available to the user while providing a small but more or less rigid 22.6 gram integrated device for testing and algorithm development.

<img width="1698" height="1698" alt="IMG_1147" src="https://github.com/user-attachments/assets/a9e82d19-3229-43d1-af29-0926f491d61c" />

*Katydid test device with Katydid mounted on top of a stock Hammond box using two non-magnetic screws. The battery connects under the pcb through  a hole drilled into the box via JST connector; the 150 mAh 1S LiPo battery is stored inside the box and charged by the STBC08 on-board charger.*

Test programs are loaded using the Arduino IDE via the USB and then the device is tested untethered using battery power alone. Data is stored in the 16-MByte QSPI flash on the Katydid. Data is subsequently downloaded to the laptop via USB serial for further analysis using a helper flashReader utility.

The first set of tests made use a linear test track marked with felt pad stops at either end of a 3-foot path.

<img width="3916" height="1051" alt="IMG_1148" src="https://github.com/user-attachments/assets/1a5070db-af63-4eec-8714-aacef38f1bea" />

*Linear test track consisting of a right-angled piece of wood and felt stops at 3-foot separation.*

Reset was used to start the test program, and a series of led indications was used to indicate when to press the user button to begin collecting data, etc. Then the test device was moved manually from one stop to the other for each test data set. This manual operation introduced quite a lot of variability into the test data that significantly affected accuracy, due mostly to the small size, low weight, and tapered sides of the test device.

The next type of testing is using a natural gait. For this purpose, we attached the test device onto our left shoe using a rubber band. This provides a reasonably secure mounting if one is careful. We made use of the cherry inlay in our living room as a track, with the length of each section measured to one-quarter inch using a tape measure.

<img width="2985" height="2440" alt="IMG_1149" src="https://github.com/user-attachments/assets/b61298b3-089c-452f-b2f3-557ce32d05a3" />

*Test device mounted on the side of a shoe, with cherry inlay that serves as a test track*

## Zero-velocity correction and sensor bias recalibration

The advantage of shoe mounting is that individual strides can be identified from the IMU measurements and the shoe comes to rest briefly during ordinary walking. These momentary stops provide a very useful constraint for inertial navigation. When the shoe is planted on the floor and stationary, its velocity in the navigation frame is known to be zero. We can use this fact to correct errors accumulated during the preceding stride, a method often called a zero-velocity update (ZUPT)*.

In the present implementation, we estimate the residual gyro bias and the direction of gravity from stationary data collected before the walk. During the walk, we integrate the bias-corrected gyro measurements to keep track of the orientation of the test device, using this orientation to remove the effect of gravity from the accelerometer measurements. Integrating the resulting linear acceleration once gives velocity and integrating it a second time gives displacement. We perform the velocity and displacement integration over the intervals between successive detected stationary foot placements, while propagating attitude continuously throughout the walk.

### How the zero-velocity correction works

Consider a stride that lasts 1.5 seconds. At the beginning of the stride the shoe is stationary, so we initialize its estimated velocity to zero. After integrating the acceleration over the stride, suppose the estimated velocity when the shoe next comes to rest is 0.10 m/s. Since we have identified another stationary interval, we know that the actual final velocity is zero. There is therefore a velocity estimation error of 0.10 m/s at the end of the stride.

We assume, as a first approximation, that this error accumulated at a constant rate during the stride. We can then remove a linearly increasing velocity error from the estimated velocity, starting with zero correction at the beginning of the stride and reaching the full residual velocity correction at the end. In three dimensions, for a stride interval of duration $T$,

$$
\mathbf{v}_{\mathrm{corrected}}(t) =
\mathbf{v}_{\mathrm{raw}}(t) -
\frac{t}{T}\mathbf{v}_{\mathrm{raw}}(T).
$$

Integrating this corrected velocity gives the following displacement estimate for the stride.

$$
\mathbf{p}_{\mathrm{corrected}} =
\mathbf{p}_{\mathrm{raw}} -
\frac{T}{2}\mathbf{v}_{\mathrm{raw}}(T).
$$

For the example above, the displacement correction along the direction of the velocity error is (1.5 s / 2) × 0.10 m/s = 0.075 m, or 7.5 cm. We apply the correction to all three axes and add the corrected displacement of each successive stride to estimate the trajectory. The calculation uses the measured stride duration and the known stationary conditions at its endpoints, independently of the actual distance walked.

This correction is mathematically equivalent to removing an effective constant acceleration error over that particular stride. The underlying velocity error could have originated from residual accelerometer bias, gyro bias, inaccurate gravity removal, sensor noise, or some combination of these. We can correct the accumulated velocity error without having to identify its source. Repeated foot placements restrict the time over which velocity errors accumulate to roughly one or two seconds at our walking pace, which is a major advantage over integrating acceleration continuously over an entire walk.

### How sensor bias recalibration differs

The same stationary foot placements can also be used to estimate the residual sensor biases themselves. The actual angular velocity of a stationary shoe is zero. For example, if the gyro reports an average angular velocity of +0.05 degrees per second on one axis during a sufficiently quiet stance, that reading is an estimate of the residual gyro bias on that axis. We could subtract this estimated bias from subsequent gyro measurements to reduce the accumulation of attitude error and improve gravity removal during the following stride.

Estimating accelerometer bias is more involved because a stationary accelerometer measures approximately 1 g due to gravity. With an accurate estimate of the device's orientation, we can predict the components of the gravity vector along the three accelerometer axes and compare them with the measured values. A residual difference can contain both accelerometer bias and attitude error. Measurements in multiple known orientations provide additional information for separating these contributions.

| Method | Quantity corrected | Effect |
| --- | --- | --- |
| Zero-velocity correction | Estimated velocity and displacement | Corrects accumulated integration errors over the completed stride using known stationary endpoints. |
| Sensor bias recalibration | Measured angular velocity or acceleration | Improves the sensor measurements used to estimate attitude, velocity and displacement during subsequent motion. |

The two methods are complementary. Bias estimation can reduce the errors entering the inertial calculations, while zero-velocity correction can constrain the errors accumulated during those calculations. Our current estimator uses the USFSMAX factory-calibrated sensor data, verifies the startup gyro calibration, and estimates a residual gyro bias and resting gravity vector before the walk. The correction applied at successive foot placements is presently a zero-velocity correction. Updating the gyro and accelerometer bias estimates at each stationary foot placement is a possible future improvement that we plan to assess separately.

The zero-velocity correction method has allowed for remarkable repeatability in our first short walking tests, as this four-sample data set shows:

<img width="920" height="370" alt="StraightPathWalkTest" src="https://github.com/user-attachments/assets/db1a6061-b546-4c5d-830c-3fc74d8993d1" />

*Inferred distance walked over a 208.5-inch linear path in four trials, two forward and two reverse traversals. The mean absolute distance error was 0.85%.*

*References worth reading
- [Foxlin (2005)](https://pubmed.ncbi.nlm.nih.gov/16315476/), Pedestrian Tracking with Shoe-Mounted Inertial Sensors. The classic reference. When the shoe is planted, the filter uses the fact that its velocity should be zero as a measurement. The filter can use that information to correct related navigation errors, but a stationary foot gives it no absolute heading reference. Foxlin reported about 2 m of endpoint error after a 741 m outdoor loop, or about 0.3%, without external aiding.
- [Nilsson et al. (2012)](https://ieeexplore.ieee.org/document/6236875/), Foot-mounted INS for everybody—an open-source embedded implementation. The most directly relevant reference for Katydid. On a 50 m straight walk, they reported endpoint deviations of about ±0.15 m along track and ±0.5 m across track, using the mean endpoint to align the trials. On an approximately 80 m figure-eight, they reported closure on the order of 0.15 m, or 0.2%. The straight-walk results are especially useful because they show how much larger sideways error can be than distance error.
- [Skog et al. (2010)](https://ieeexplore.ieee.org/document/5523938), Zero-Velocity Detection—An Algorithm Evaluation. This is the reference I’d use when we revisit how to decide that the foot is stationary. In a [companion walking experiment](https://ieeexplore.ieee.org/document/5646936), the best detectors achieved 0.14% RMS 3-D closure error on an approximately 84 m loop at 5 km/h. That’s about 12 cm, under controlled conditions with selected detector thresholds.







