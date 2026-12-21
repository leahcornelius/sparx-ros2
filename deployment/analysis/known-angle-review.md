# Gemini known-angle calibration review

Bag `gemini-known-angle-20261220-135332` captured 169.45 seconds, 34,151 IMU messages, 1,696 scans and two static TF messages. The RF2O library processed the saved scans offline. All 1,695 estimates overlapped the IMU timeline. The original bag was read without changing it.

The recorded mounting transform expresses the gyro in `base_footprint`. The comparison subtracts the first five seconds' mean yaw rate of 0.008154 rad/s and integrates the result. Mean yaw rate at the end was 0.008226 rad/s before correction. See `known-angle-summary.json` for the recorded metrics. The full CSV remains with the local bag.

Settled headings were averaged in the labeled windows below and differenced. The signed references reflect the measured sequence. They do not independently identify whether the operator called a given turn left or right.

| Turn | Before → after averaging windows from first IMU stamp | Nominal signed change | RF2O | Gemini gyro |
| --- | --- | ---: | ---: | ---: |
| 1 | 10–16 s → 33–39 s | −90° | −90.83° | −92.37° |
| 2 | 33–39 s → 53–60 s | +90° | +92.06° | +91.64° |
| 3 | 53–60 s → 76–83 s | +90° | +86.16° | +87.34° |
| 4 | 76–83 s → 96–108 s | −90° | −88.74° | −89.03° |

The traces show four settled quarter-turns. Brief heading corrections near 26–28 s and 72–73 s are part of turns 1 and 3. From roughly 93 s to the end the IMU remained stationary, and neither trace shows two more quarter-turns. Across the recording the yaw difference was 1.42° RMS. In the stationary windows at 96–108 s and 155–165 s, RF2O shifted by −1.56° and the corrected gyro estimate shifted by +0.07°. Tape marks supply a nominal reference and do not provide a measured heading uncertainty.
