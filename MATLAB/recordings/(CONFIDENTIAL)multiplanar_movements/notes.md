# Multiplanar movements: extraction of the sternum pose

**Confidential dataset.**

This document describes the files in the multiplanar movements dataset and the procedure used to extract the sternum pose (position and orientation) during running for motion simulation.

## 1. File description

### 1.1 Folders

The dataset contains one folder per participant, `EELM_36C` and `KHLN_34D`. Each folder contains seven subfolders with one activity each:

| Subfolder | Activity |
|---|---|
| `Run` | quiet standing, acceleration, and running at one steady pace |
| `Calibration` | quiet standing, one forward bend of approximately 65–70°, return to standing |
| `CBSwingLeft`, `CBSwingRight` | approximately 10 swings with trunk rotation ("CB" presumably denotes cross-body) |
| `CMJump` | approximately 10 countermovement jumps |
| `Goblet Squat` | approximately 10 squats with a forward lean of 30–45°, and additional forward bends of 90° or more, presumably to pick up or put down the weight |
| `SkaterHops` | approximately 13–14 side-to-side hops, one per second |

The activities follow from the folder names. The numbers of repetitions and the angles were estimated from the signals.

### 1.2 Files

Each subfolder contains one CSV file from one IMU.

**`EELM_36C`**

| Subfolder | File | Rows | Duration (s) |
|---|---|---|---|
| `Run` | `NRM-EELM0724-36C-energy-Run_TS-04658_2026-01-14-11-40-44_aligned.csv` | 175,250 | 109.5 |
| `Calibration` | `NRM-EELM0724-Energy-36C-CalibrationTrunk_TS-04658_2026-01-14-11-42-33_aligned.csv` | 37,201 | 23.3 |
| `CBSwingLeft` | `NRM-EELM0724-36C-Energy-CBSwingLeft_TS-04658_2026-01-14-11-41-22_aligned.csv` | 45,689 | 28.6 |
| `CBSwingRight` | `NRM-EELM0724-36C-Energy-CBSwingRight-correct_TS-04658_2026-01-14-11-41-10_aligned.csv` | 51,384 | 32.1 |
| `CMJump` | `NRM-EELM0724-36C-Energy-CMJump_TS-04658_2026-01-14-11-41-00_aligned.csv` | 44,220 | 27.6 |
| `Goblet Squat` | `NRM-EELM0724-36C-Energy-GobletSquat_TS-04658_2026-01-14-11-40-53_aligned.csv` | 58,584 | 36.6 |
| `SkaterHops` | `NRM-EELM0724-36C-Energy-SkaterHops_TS-04658_2026-01-14-11-41-31_aligned.csv` | 33,855 | 21.2 |

**`KHLN_34D`**

| Subfolder | File | Rows | Duration (s) |
|---|---|---|---|
| `Run` | `NRM-KHLN1020-34D-Energy-Run_TS-04325_2026-01-23-10-04-07_aligned.csv` | 164,178 | 102.6 |
| `Calibration` | `NRM-KHLN1020-34D-Energy-CalibrationTrunk_TS-04325_2026-01-23-10-06-02_aligned.csv` | 26,086 | 16.3 |
| `CBSwingLeft` | `NRM-KHLN1020-34D-Energy-CBSwingLeft_TS-04325_2026-01-23-10-04-55_aligned.csv` | 44,722 | 28.0 |
| `CBSwingRight` | `NRM-KHLN1020-34D-Energy-CBSwingRight_TS-04325_2026-01-23-10-04-48_aligned.csv` | 41,533 | 26.0 |
| `CMJump` | `NRM-KHLN1020-34D-Energy-CMJump_TS-04325_2026-01-23-10-04-33_aligned.csv` | 50,301 | 31.4 |
| `Goblet Squat` | `NRM-KHLN1020-34D-Energy-GobletSquat_TS-04325_2026-01-23-10-04-23_aligned.csv` | 60,817 | 38.0 |
| `SkaterHops` | `NRM-KHLN1020-34D-Energy-SkaterHops_TS-04325_2026-01-23-10-05-03_aligned.csv` | 40,722 | 25.5 |

The file names contain the participant code (`EELM0724`), the bra size (`36C`), presumably the bra model (`Energy`), the activity, the sensor number (`TS-04658`), and a date and time. The time is presumably that of the file export, because the times of successive files are closer together than the durations of the recordings.

### 1.3 Data format

All files are CSV files with a sampling rate of 1600 Hz and the same 13 columns:

| Column(s) | Quantity | Unit | Range | Considered |
|---|---|---|---|---|
| `time_s` | time | s | – | yes |
| `ax, ay, az` | acceleration, including gravity | m/s² | ±16 g | yes |
| `gx, gy, gz` | angular velocity | deg/s | – | yes |
| `mx, my, mz` | magnetic field | µT | – | no (calibration was not possible in the Run files; in other recordings the heading was incorrect) |
| `highg_ax, highg_ay, highg_az` | acceleration, high-range sensor | m/s² | ±200 g | no (the ±16 g range is not exceeded in the considered files) |

The sensor axes are: x up-down, y side-to-side, z forward-back (pointing out of the chest).

### 1.4 Sensor position

The sensor position is not stated in the files. The position is presumably the sternum: the calibration files are named "CalibrationTrunk", and during standing the sensor is tilted backward by approximately 31° with almost no sideways tilt.

### 1.5 Data quality

The files contain no missing values and no gaps. The ±16 g range is not exceeded.

## 2. Files considered for motion simulation

For motion simulation, the `Run` files of both participants were considered:

- `EELM_36C\Run\NRM-EELM0724-36C-energy-Run_TS-04658_2026-01-14-11-40-44_aligned.csv`
- `KHLN_34D\Run\NRM-KHLN1020-34D-Energy-Run_TS-04325_2026-01-23-10-04-07_aligned.csv`

The `Calibration` file of each participant is used as static reference for upright standing. The remaining activities contain no steady running and were not considered.

## 3. Contents of the considered files

**`Run` files**

| Participant | Interval (s) | Contents | Step rate (steps/min) |
|---|---|---|---|
| EELM_36C | 0–10.5 | calm stage (almost no movement) | – |
| | 10.5–19.3 | first steps and acceleration; excluded | increasing |
| | **19.3–104.1** | **steady running (run 1), 84.8 s** | **159** |
| | 104.1–109.5 | running until the end of the file; excluded | 159 |
| KHLN_34D | 0–8.2 | calm stage, with a forward lean of 11–24° | – |
| | 8.2–20.0 | first steps and acceleration; excluded | increasing |
| | **20.0–94.1** | **steady running (run 1), 74.1 s** | **169** |
| | 94.1–102.6 | end of running and deceleration; excluded | decreasing |

Each participant ran at one pace. The step rate of KHLN decreases slightly from approximately 172 to 168 steps/min. The files contain only a few steps between standing and running, which do not form a steady walking stage.

**`Calibration` files**

| Participant | Contents |
|---|---|
| EELM_36C | quiet standing for approximately 13 s, one forward bend of approximately 65°, return to standing |
| KHLN_34D | quiet standing for approximately 5 s, one forward bend of approximately 68°, return to standing, movement from approximately 15 s |

## 4. Pose extraction procedure

The step numbers correspond to the comments in `runPose.m`.

### 4.1 Notation

| Symbol | Meaning |
|---|---|
| $\mathbf a_s,\ \boldsymbol\omega_s$ | measured acceleration and angular velocity in sensor axes |
| $\mathbf a_b,\ \boldsymbol\omega_b$ | acceleration and angular velocity in body axes |
| $\mathbf a_w$ | acceleration without gravity in fixed axes |
| $\mathbf e_x,\ \mathbf e_y,\ \mathbf e_z$ | unit vectors along x, y and z |
| $q$ | unit quaternion rotating body axes to fixed axes, with rotation matrix $\mathbf R(q)$ |
| $\otimes$ | quaternion product |
| $\phi,\ \theta,\ \psi$ | roll, pitch, yaw |
| $\mathbf p,\ \mathbf v$ | position, velocity |
| $f_s$ | output sampling rate, 1000 Hz |
| $g$ | gravitational acceleration, 9.80665 m/s² |
| $\mathrm{LP}_{f_c},\ \mathrm{HP}_{f_c}$ | zero-phase low-pass and high-pass filter with cut-off frequency $f_c$ (Hz) |

Body axes are defined as x forward, y left and z up.

All filters are Butterworth filters of order $n$, applied forwards and backwards (`filtfilt`). This gives zero phase delay and the magnitude responses

$$
|\mathrm{LP}_{f_c}(f)| \approx \frac{1}{1 + (f/f_c)^{2n}}, \qquad
|\mathrm{HP}_{f_c}(f)| \approx \frac{1}{1 + (f_c/f)^{2n}}
$$

### Step 1: Data import

Time, acceleration and angular velocity are read from the `Run` file and from the `Calibration` file.

### Step 2: Preprocessing

The signals are low-pass filtered at 100 Hz ($n = 4$) and resampled from 1600 Hz to 1000 Hz with a cubic spline:

$$
\tilde{\mathbf a}_s(t_k) = \mathrm{spline}\big[\mathrm{LP}_{100}(\mathbf a_s)\big](t_k), \qquad
\tilde{\boldsymbol\omega}_s(t_k) = \mathrm{spline}\big[\mathrm{LP}_{100}(\boldsymbol\omega_s)\big](t_k), \qquad
t_k = t_0 + \frac{k}{f_s}
$$

### Step 3: Static reference

The `Calibration` file is used as static reference. The calm stage of the `Run` file is not used, because KHLN leans forward by 11–24° during this stage. For EELM, the vertical directions from the calm stage and from the `Calibration` file agree within 1.4°. Within the static reference, the 3 s window $W$ with the smallest variation of the angular velocity is selected:

$$
W = \arg\min_{W'} \ \max_{i \in \{x,y,z\}} \ \mathrm{SD}_{W'}(\omega_{s,i})
$$

The mean values over $W$ give the gyroscope bias $\mathbf b$ and the vertical direction $\hat{\mathbf u}$ in sensor axes:

$$
\mathbf b = \overline{\boldsymbol\omega}_s, \qquad
\hat{\mathbf u} = \frac{\overline{\mathbf a}_s}{\lVert \overline{\mathbf a}_s \rVert}
$$

### Step 4: Transformation from sensor axes to body axes

The forward direction $\hat{\mathbf f}$ is the horizontal component of the sensor z axis. The left direction $\hat{\mathbf l}$ completes the right-handed system:

$$
\hat{\mathbf f} = \frac{\mathbf e_z - (\mathbf e_z \cdot \hat{\mathbf u})\,\hat{\mathbf u}}{\lVert \mathbf e_z - (\mathbf e_z \cdot \hat{\mathbf u})\,\hat{\mathbf u} \rVert}, \qquad
\hat{\mathbf l} = \hat{\mathbf u} \times \hat{\mathbf f}, \qquad
\mathbf R_{bs} = \begin{bmatrix} \hat{\mathbf f}^T \\ \hat{\mathbf l}^T \\ \hat{\mathbf u}^T \end{bmatrix}
$$

$$
\mathbf a_b = \mathbf R_{bs}\,\tilde{\mathbf a}_s, \qquad
\boldsymbol\omega_b = \mathbf R_{bs}\,(\tilde{\boldsymbol\omega}_s - \mathbf b)
$$

### Step 5: Orientation from angular velocity

The gyroscope measures body rates, which are not equal to the roll, pitch and yaw rates. The orientation is therefore integrated with quaternions:

$$
\boldsymbol\delta_k = \frac{\boldsymbol\omega_b[k-1] + \boldsymbol\omega_b[k]}{2 f_s}, \qquad
q_g[k] = q_g[k-1] \otimes
\begin{bmatrix} \cos\big(\lVert\boldsymbol\delta_k\rVert/2\big) \\[4pt] \dfrac{\boldsymbol\delta_k}{\lVert\boldsymbol\delta_k\rVert}\,\sin\big(\lVert\boldsymbol\delta_k\rVert/2\big) \end{bmatrix}, \qquad
q_g[0] = \begin{bmatrix} 1 \\ \mathbf 0 \end{bmatrix}
$$

$q_g$ is accurate over short times, but drifts slowly because of small gyroscope errors.

### Step 6: Drift correction of roll and pitch

The measured acceleration is the sum of gravity and the acceleration caused by movement. At a steady pace, the movement part averages to zero over several strides, because the mean velocity is constant. The averaged acceleration is therefore vertical:

$$
\mathbf g_w = \mathrm{LP}_{0.15}\big(\mathbf R(q_g)\,\mathbf a_b\big), \qquad
\hat{\mathbf g} = \frac{\mathbf g_w}{\lVert \mathbf g_w \rVert}
$$

The cut-off frequency of 0.15 Hz ($n = 2$) corresponds to an averaging time of approximately 7 s (approximately 9 strides). The correction $c$ is the slowly varying rotation that aligns $\hat{\mathbf g}$ with the vertical. It is updated at every sample by the smallest additional rotation $\delta c$:

$$
\mathbf h = \mathbf R(c[k-1])\,\hat{\mathbf g}[k], \qquad
\delta c = \frac{1}{\sqrt{2(1+h_z)}}\begin{bmatrix} 1+h_z \\ h_y \\ -h_x \\ 0 \end{bmatrix}, \qquad
c[k] = \delta c \otimes c[k-1]
$$

$$
q[k] = c[k] \otimes q_g[k]
$$

Roll and pitch are obtained from $q$ with the rotation order yaw, roll, pitch (ZXY):

$$
\mathbf R(q) = \mathbf R_z(\psi)\,\mathbf R_x(\phi)\,\mathbf R_y(\theta)
$$

### Step 7: Yaw

Gravity contains no information about yaw. The yaw rate is calculated from the body rates and integrated. Drift is removed with a high-pass filter at 0.35 Hz ($n = 2$):

$$
\dot\psi = \boldsymbol\omega_b \cdot \big(\mathbf R(q)^T \mathbf e_z\big) - \dot\theta\,\sin\phi, \qquad
\psi = \mathrm{HP}_{0.35}\Big(\mathrm{detrend}\int \dot\psi \, dt\Big)
$$

The expression for $\dot\psi$ is exact for the rotation order ZXY.

### Step 8: Position

Gravity is subtracted in fixed axes, and the acceleration is integrated twice. The same high-pass filter is applied before the first integration and after each integration:

$$
\mathbf a_w = \mathbf R_z(\psi)\,\mathbf R_x(\phi)\,\mathbf R_y(\theta)\,\mathbf a_b - g\,\mathbf e_z
$$

$$
\mathbf v = \mathrm{HP}_{0.35}\Big(\int \mathrm{HP}_{0.35}(\mathbf a_w)\,dt\Big), \qquad
\mathbf p = \mathrm{HP}_{0.35}\Big(\int \mathbf v\,dt\Big)
$$

All integrals use the trapezoidal rule, implemented with the MATLAB function `filter`:

$$
y[k] = y[k-1] + \frac{x[k] + x[k-1]}{2 f_s}
$$

The stride frequency is 1.3–1.4 Hz. The three filter passes reduce the side-to-side amplitude, which occurs at the stride frequency, by 1.1–1.5%. The vertical amplitude, which occurs at the step frequency, is reduced by approximately 0.1%.

### Step 9: Stage detection

The calm, walking and running stages are detected as described in section 6.

### Step 10: Centring

Within each stage, position and yaw are expressed relative to their mean value. Roll and pitch are not centred, so the forward lean is preserved:

$$
\mathbf p \leftarrow \mathbf p - \overline{\mathbf p}_{\mathrm{stage}}, \qquad
\psi \leftarrow \psi - \overline\psi_{\mathrm{stage}}
$$

### 4.2 Reference orientation (pitch = 0°)

**A pitch of 0° corresponds to upright standing, not to the true vertical.** During standing, the IMU is tilted backward: its upper end is further back than its lower end, because of the slope of the chest and the placement of the sensor. This tilt, $\arctan(\hat u_z/\hat u_x)$, is removed in step 4 and is **not** contained in the pitch values:

| Participant | Backward tilt of the IMU during standing |
|---|---|
| EELM_36C | 31° |
| KHLN_34D | 32° |

All pitch values are relative to standing. For example, the mean pitch of 5.2° of EELM during running corresponds to a forward rotation of 5.2° from standing. In this condition, the IMU is tilted backward by approximately 26° relative to the vertical.

If the angle of the IMU relative to the true vertical is required, the tilt in the table has to be subtracted from the pitch values. For a motion simulator that uses torso motion with 0° at upright posture, no change is required.

### 4.3 Design choices

- **Resampling:** cubic spline and linear interpolation differ by approximately 0.002 m/s² (RMS), because the signals are already low-pass filtered.
- **Integration:** `filter` with the trapezoidal rule gives the same result as `cumtrapz`.
- **Rotation order:** the common order yaw, pitch, roll (ZYX) is singular at a pitch of 90°, which is reached when the trunk bends forward. The order ZXY is singular only at a roll of 90°.
- **Gyroscope bias:** taken from the `Calibration` file. When only the gyroscope was integrated over 60 s, the tilt error reached 6–21° with this bias and 76–133° with the mean angular velocity of the run as bias. The mean of a run is not a valid bias, because a coning motion of the trunk produces a non-zero mean body rate without net rotation.
- **Magnetometer:** not used. After calibration, 9 of the 14 files showed a plausible field strength, but in several of these the heading deviated from the gyroscope by 20–41°. Magnetic disturbance by steel in the laboratory or by the weight held at the chest is a possible cause. In the `Run` files, calibration was not possible.

## 5. MATLAB files

`runPose.m` computes the pose according to section 4:

```matlab
[t, pose, stages] = runPose("EELM_36C");    % person: "EELM_36C" or "KHLN_34D"
```

| Output | Description |
|---|---|
| `t` | time from the start of the recording (s), 1000 Hz, within the steady running |
| `pose` | N × 6 matrix `[x y z roll pitch yaw]`, in metres and degrees |
| `stages` | table of the detected stages: start (s), stop (s), step rate (steps per minute) |

| Column of `pose` | Positive direction | Zero |
|---|---|---|
| x, y, z | forward, left, up | mean position of the stage |
| roll | lean to the right | upright standing |
| pitch | forward lean | upright standing |
| yaw | rotation to the left | mean direction of the stage |

The function also draws a figure with the tabs Acceleration, Orientation, Position and Stages. The returned stage is marked in yellow and the other detected stages in grey. No files are written. The execution time is a few seconds.

`compareAngles.m` compares the angles with those of the MATLAB function `imufilter` (section 7).

**Requirements:** MATLAB R2025a or newer, Signal Processing Toolbox, and Navigation Toolbox (or Sensor Fusion and Tracking Toolbox).

## 6. Stage detection

1. **Calm stage:** lasts from the start of the recording until the standard deviation of $\lVert\mathbf a_b\rVert$ over 2 s first exceeds 0.7 m/s².

2. **Steps:** the vertical component of $\mathbf a_w$ is low-pass filtered at 5 Hz. Each remaining peak (height above 2 m/s², spacing of at least 0.25 s) at time $\tau_i$ is one step. The step rate in steps per minute is calculated with a running median over 9 steps:

$$
r_i = \frac{60}{\mathrm{med}_9(\tau_{i+1} - \tau_i)}
$$

3. **Walking and running:** running contains a flight phase in every step, during which the measured acceleration approaches 0 g. Walking contains no flight phase. A step is classified as running if

$$
\mathrm{med}_9\Big(\min_{\tau_i \le t < \tau_{i+1}} \frac{\lVert\mathbf a_b(t)\rVert}{g}\Big) < 0.25
$$

The median of this minimum is approximately 0.1 g during running for both participants.

4. **Changes of pace:** walking and running segments are subdivided where the mean step rate changes (`findchangepts`, `MinThreshold` = 4000, minimum distance 60 steps).

5. **Steady intervals:** segments with fewer than 60 steps are discarded. At each end of the remaining segments, 5 s are excluded, because the pace may still be changing.

The detected stages are listed in section 3. The speed in m/s cannot be determined from the IMU and is not stated in the files.

## 7. Comparison with `imufilter`

The MATLAB function `imufilter` also estimates orientation from accelerometer and gyroscope data. It is not used here, because it gives an incorrect forward lean during running. `imufilter` corrects the orientation at every sample and assumes that the accelerometer mainly measures gravity. Its default setting corresponds to a movement acceleration of approximately 0.1 m/s², whereas the vertical acceleration during running varies by approximately 10 m/s² (standard deviation). Part of the movement acceleration is therefore interpreted as tilt.

**Recorded data.** An error in the lean angle projects part of gravity onto the forward axis, which appears as a constant forward acceleration. The integrated forward acceleration (apparent speed gain) must remain close to zero at a steady pace:

| Participant | Mean forward lean, `imufilter` | Mean forward lean, `runPose` | Apparent speed gain, `imufilter` | Apparent speed gain, `runPose` |
|---|---|---|---|---|
| EELM_36C | 7.7° | 5.2° | 39.4 m/s | −0.1 m/s |
| KHLN_34D | 9.6° | 8.5° | 14.2 m/s | 0.0 m/s |

`compareAngles.m` reproduces these values. In `runPose.m`, the apparent speed gain is close to zero by design (step 6). This comparison therefore shows the error of `imufilter`, but does not prove the accuracy of `runPose.m`.

**Simulated data.** Sensor signals with known orientation were simulated from the mean stride of each stage and processed with both methods. The table gives the mean forward lean:

| Participant | Recorded data: `imufilter` minus `runPose` | Simulated data: error of `imufilter` | Simulated data: error of `runPose` |
|---|---|---|---|
| EELM_36C | 2.5° | 2.5° | 0.0° |
| KHLN_34D | 1.1° | 1.1° | 0.0° |

The error of `imufilter` in the simulation agrees with its deviation in the recorded data. This indicates that the deviation is caused by `imufilter`.

**Filter settings.** Changing `LinearAccelerationNoise` did not remove the error. For EELM, values of 1 and 100 resulted in lean errors of 3.0° and 9.1°.

## 8. Results

The table gives the mean forward lean and the range of each pose component (2nd to 98th percentile). For x, y and z, the width of the range is given.

| Participant | Mean forward lean | x (cm) | y (cm) | z (cm) | Roll (°) | Pitch (°) | Yaw (°) |
|---|---|---|---|---|---|---|---|
| EELM_36C | 5.2° | 1.7 | 8.4 | 9.9 | −5 to 2 | 2 to 9 | −20 to 23 |
| KHLN_34D | 8.5° | 1.8 | 5.2 | 8.9 | −3 to 4 | 4 to 14 | −13 to 12 |

## 9. Verification and limitations

### 9.1 Verification

- **Simulated data with known pose** (running; 1600 Hz, with sensor noise, gyroscope bias and a mounting tilt of 31°): the RMS error was below 0.1° for the angles and below 0.5 mm for the position. Movement of the sensor relative to the skin was not simulated, so larger errors are expected for recorded data.
- **Yaw rate equation and rotation order:** verified with synthetic motion; the maximum error was 0.003 deg/s.
- **Sensor alignment:** the rotation axis of the forward bend in the `Calibration` files shows that the sensor z axis points forward within approximately 2°.

### 9.2 Limitations

- **Position** describes the movement within each stride relative to the mean position. It does not contain the distance travelled.
- **Slow changes:** components below 0.35 Hz are removed from x, y, z and yaw. Slow turns are therefore not contained in the data.
- **Axes:** x and y follow the mean direction of the participant, not fixed room directions.
- **Transitions:** outside the steady running, the lean angles are less accurate, because the movement acceleration does not average to zero while the pace changes.
- **Sensor displacement:** the sensor is assumed not to have moved between the `Calibration` and the `Run` recording. This cannot be verified from the data.
- **Reference measurement:** no independent measurement of orientation or position is available, so the absolute accuracy for the recorded data is unknown.

## 10. Notes on the activities not considered

Step 6 requires that the movement acceleration averages to zero within approximately 7 s. This has to be verified before the procedure is applied to the swings, jumps, squats or hops. If the condition is not met, the MATLAB function `imufilter` can be used instead, with the following settings:

- The accelerometer signal is supplied with inverted sign.
- The filter is initialised with a low-pass filtered sample and run backwards over the first 5 s before the actual pass.
- The `Calibration` file is used as static reference. The `CMJump` file of EELM contains no interval of quiet standing.
- The high-pass cut-off frequency is set to approximately one quarter of the dominant movement frequency.

In the `CMJump` files, the forward lean reaches approximately 55° for EELM and 85–90° for KHLN. In the `Goblet Squat` files, it reaches 90° or more.
