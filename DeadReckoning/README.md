Here we are making use of the [Katydid](https://www.tindie.com/products/tleracorp/katydid-wearable-ble-sensor-board/) wearable development platform with a [USFSMAX module](https://www.tindie.com/products/onehorse/usfsmax-module-and-carrier/?pt=ac_prod_search) to estimate distance traversal (*i.e.*, dead reckoning) using the calibrated IMU sensor data and other outputs of the USFSMAX module for inertial navigation.

We mounted the Katydid on top of an off-the-shelf Hammond box ([1551QTBU](https://www.hammfg.com/pdf/1551Q.pdf)) so the USB connector, power switch, and reset and user buttons could be available to the user while providing a small but more or less rigid 22.6 gram integrated device for testing and algorithm development.

<img width="1698" height="1698" alt="IMG_1147" src="https://github.com/user-attachments/assets/a9e82d19-3229-43d1-af29-0926f491d61c" />

*Katydid test device with Katydid mounted on top of a stock Hammond box using two non-magnetic screws. The battery connects under the pcb through  a hole drilled into the box via JST connector; the 150 mAH 1S LiPo battery is stored inside the box and charged by the STBC08 on-board charger.*

Test programs are loaded using the Arduino IDE via the USB and then the device is tested untethered using battery power alone. Data is stored in the 16-MByte QSPI flash on the Katydid. Data is subsequently downloaded to the laptop via USB serial for further analysis using a helper flashReader utility.

The first set of tests made use a linear test track marked with felt pad stops at either end of a 3-foot path.

<img width="3916" height="1051" alt="IMG_1148" src="https://github.com/user-attachments/assets/1a5070db-af63-4eec-8714-aacef38f1bea" />

*Linear test track consisting of a right-angled piece of wood and felt stops at 3-foot separation.*

Reset was used to start the test program, and a series of led indications was used to indicate when to press the user button to begin collecting data, etc. Then the test device was moved manually from one stop to the other for each test data set. This manual operation introduced quite a lot of variability into the test data that significantly affected accuracy, due mostly to the small size, low weight, and tapered sides of the test device.

The next type of testing is using a natural gait. For this purpose, we attached the test device onto our left shoe using a rubber band. This provides a reasonably secure mounting if one is careful. We made use of the cherry inlay in our living room as a track, with the length of each section measured to one-half inch using a tape measure.

<img width="2985" height="2440" alt="IMG_1149" src="https://github.com/user-attachments/assets/b61298b3-089c-452f-b2f3-557ce32d05a3" />

*Test device mounted on the side of a shoe, with cherry inlay that serves as a test track*

The advantage of shoe mounting is that it is straightforwad to measure both stride (*i.e.*, pedometry) and momentary no-motion stops where both the accel and gyro biases can be recalibrated thereby reducing gyro drift and improving accuracy.

And this momentary-stop bias recalibration method allows for remarkable, repeatabe accuracy as this four sample data set shows:

<img width="920" height="370" alt="StraightPathWalkTest" src="https://github.com/user-attachments/assets/db1a6061-b546-4c5d-830c-3fc74d8993d1" />

*Inferred distance walked over a 208.5-inch linear path in four trials, 2x forward + backward traversals. The mean error is a remarkable 0.85%!*






