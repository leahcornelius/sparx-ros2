# Gemini offline yaw EKF trial

The trial used the known-angle bag `gemini-known-angle-20261220-135332` and the existing 1,695 RF2O estimates. It used a two-state yaw and yaw-rate EKF in NumPy. RF2O supplied yaw, and the mounted Gemini supplied bias-corrected yaw rate. RF2O translation and the live mapper were left outside this trial. This is an offline comparison and has not validated the ROS `robot_localization` node or its configuration.

The first five seconds yielded a gyro yaw-rate bias of 0.008154 rad/s. A provisional 2° standard deviation was assigned to RF2O yaw, and a 0.005 rad/s standard-deviation floor was used for gyro uncertainty. These weights were chosen for this trial. They are not measured sensor accuracy. The nominal turn references are floor marks rather than measured ground truth.

| Metric | RF2O only | RF2O + IMU |
| --- | ---: | ---: |
| Mean deviation from four nominal quarter-turns | 2.00° | 1.93° |
| Absolute late stationary shift | 1.56° | 1.50° |
| Final displacement from initial stationary heading | −2.92° | −2.72° |

Full fusion differed from RF2O by 0.45° RMS. At four half-turn threshold crossings, linear interpolation on about 10 Hz output samples placed the fused trace 21, 22, 45 and 22 ms after RF2O. These are relative crossing estimates below one scan period, not independently measured latency.

Dropping all IMU samples between 65 and 70 seconds during the third turn left continuous estimates while RF2O updates continued. The dropped trace differed from full fusion by up to 2.04° in the dropout and first recovery second. This check does not cover RF2O loss or both sensors disappearing. Real heading accuracy and good deployment covariances remain unverified. The next candidate should be evaluated on a separate repeat capture before considering `robot_localization` or changing TF ownership.
