# ExemplarBreastTorsoMovements_IMUs: extraction of the sternum pose

This document describes the files in the ExemplarBreastTorsoMovements_IMUs dataset and the procedure used to extract the sternum pose (position and orientation) during walking and running for motion simulation.

## 1. File description

### 1.1 Folders

| Folder | Participant | Activity | Duration |
|---|---|---|---|
| `IMU_Running_34C_4p5m_energy` | BNBY (34C) | quiet standing, walking, and running at four step-rate levels | 15 min 23 s |
| `IMU_Running_36D_4ms_energy` | RLJM (36D) | quiet standing, walking, and running at four step-rate levels | 15 min 56 s |
| `IMU_Lateral_Throw_34D` | AYAT (34D) | standing; approximately 10 lateral throws with trunk rotation to both sides; one forward bend of approximately 90° near the end | 34 s |
| `IMU_Lateral_Throw_34DD` | LAMN (34DD) | as above | 30 s |
| `IMU_Stairs_Down_34D` | AYAT (34D) | standing for approximately 3 s, then stair descent with approximately 16 steps | 8.8 s |
| `IMU_Stairs_Down_34DD` | LAMN (34DD) | stair descent with approximately 14 steps | 5.5 s |
| `Mocap_Running_barebreasted` | RGBH1325 (34C), RGBH2130 | motion capture of running, stored as single strides | – |

The activities follow from the folder names. The numbers of throws and steps were estimated from the signals.

### 1.2 IMU files

Each IMU folder contains three CSV files, one for each sensor position: sternum, left breast and right breast.

| Folder | File | Rows | Duration (s) |
|---|---|---|---|
| `IMU_Running_34C_4p5m_energy` | `VO2-BNBY-34C-ENERGY-incremental-1_STERNUM.csv` | 1,477,290 | 923.3 |
| | `VO2-BNBY-34C-ENERGY-incremental-1_LEFTBREAST.csv` | 1,477,290 | 923.3 |
| | `VO2-BNBY-34C-ENERGY-incremental-1_RIGHTBREAST.csv` | 1,477,290 | 923.3 |
| `IMU_Running_36D_4ms_energy` | `VO2-RLJM-ENERGY-incremental-1_STERNUM.csv` | 1,529,372 | 955.9 |
| | `VO2-RLJM-ENERGY-incremental-1_LEFTBREAST.csv` | 1,529,685 | 956.1 |
| | `VO2-RLJM-ENERGY-incremental-1_RIGHTBREAST.csv` | 1,529,500 | 955.9 |
| `IMU_Lateral_Throw_34D` | `Stealth-AYAT-34D-C5-lateral01_STERNUM_aligned.csv` | 54,538 | 34.1 |
| | `Stealth-AYAT-34D-C5-lateral01_LEFTBREAST_aligned.csv` | 55,124 | 34.5 |
| | `Stealth-AYAT-34D-C5-lateral01_RIGHTBREAST_aligned.csv` | 55,088 | 34.4 |
| `IMU_Lateral_Throw_34DD` | `Stealth-LAMN-34DD-C5-lateralthrow01_STERNUM_aligned.csv` | 48,322 | 30.2 |
| | `Stealth-LAMN-34DD-C5-lateralthrow01_LEFTBREASTaligned.csv` | 49,101 | 30.7 |
| | `Stealth-LAMN-34DD-C5-lateralthrow01_RIGHTBREASTaligned.csv` | 48,963 | 30.6 |
| `IMU_Stairs_Down_34D` | `Stealth-AYAT-34D-C5-stairs01_STERNUM_aligned.csv` | 14,080 | 8.8 |
| | `Stealth-AYAT-34D-C5-stairs01_LEFTBREAST_aligned.csv` | 14,080 | 8.8 |
| | `Stealth-AYAT-34D-C5-stairs01_RIGHTBREAST_aligned.csv` | 14,080 | 8.8 |
| `IMU_Stairs_Down_34DD` | `Stealth-LAMN-34DD-C5-stairs01_STERNUM_aligned.csv` | 8,823 | 5.5 |
| | `Stealth-LAMN-34DD-C5-stairs01_LEFTBREAST_aligned.csv` | 8,823 | 5.5 |
| | `Stealth-LAMN-34DD-C5-stairs01_RIGHTBREAST_aligned.csv` | 8,823 | 5.5 |

### 1.3 IMU data format

All IMU files are CSV files with a sampling rate of 1600 Hz and the same 13 columns. The columns are described in `IMU_legend.xlsx`, which states a sampling rate of 112 Hz for the magnetometer; its values are upsampled to 1600 Hz in the files.

| Column(s) | Quantity | Unit | Range | Considered |
|---|---|---|---|---|
| `time_s` | time | s | – | yes |
| `ax, ay, az` | acceleration, including gravity | m/s² | ±16 g | yes |
| `gx, gy, gz` | angular velocity | deg/s | – | yes |
| `mx, my, mz` | magnetic field | µT | – | no (calibration was not possible in the considered files, because the trunk rotates too little) |
| `highg_ax, highg_ay, highg_az` | acceleration, high-range sensor | m/s² | ±200 g | no (the ±16 g range is not exceeded in the considered files) |

The sensor axes are: x up-down, y side-to-side, z forward-back (pointing out of the chest).

### 1.4 Motion capture files

| File | Contents |
|---|---|
| `34C_RGBH1325_BreastMotion1_Running_Barebreasted.xlsx` | one averaged stride |
| `RGBH2130 Breast Motion 1.xlsx` | 27 strides: 9 "BB" (presumably bare-breasted), 10 "Energy HI" and 8 "Energy LI" |

The files contain position, velocity and acceleration of the sternum and the left nipple. The stated sampling rate is 250 Hz. Each stride is normalised to 101 samples (0–100% of the stride), so the files contain no time axis. The columns are described in `mocap_legend.xlsx`.

### 1.5 Data quality

- **RLJM, sternum:** the first 1.6 s are invalid (linear ramp with values outside the physical range). The first 2 s of both considered files are excluded.
- **RLJM, breast sensors:** the ±16 g range is exceeded at some impacts after approximately 13 min, and the corresponding peaks are clipped.
- **Right breast sensors, running files:** the first 0.05–0.15 s are invalid (linear ramp).
- **High-range accelerometer:** the signals contain noise, offsets and a number of samples with the value zero.
- **Synchronisation:** the three sensors agree within approximately 10 ms in the running files.

## 2. Files considered for motion simulation

For motion simulation, the following two files were considered:

- `IMU_Running_34C_4p5m_energy\VO2-BNBY-34C-ENERGY-incremental-1_STERNUM.csv`
- `IMU_Running_36D_4ms_energy\VO2-RLJM-ENERGY-incremental-1_STERNUM.csv`

The remaining files were not considered for the following reasons:

- **Breast sensors:** the simulated motion is that of the sternum.
- **Lateral throws and stair descent:** the recordings contain no steady walking or running.
- **Motion capture:** the files contain no orientation.

## 3. Contents of the considered files

Both files contain a quiet standing phase, a walking phase, and four running phases of approximately 2.5–3 min with increasing step rate. The tables list the steady part of each phase, as detected by the procedure in section 6. The transitions between the phases are excluded.

**BNBY**

| Stage | Start (s) | Stop (s) | Duration (s) | Step rate (steps/min) |
|---|---|---|---|---|
| calm (standing) | 2.0 | 52.1 | 50.1 | – |
| walk | 61.1 | 224.9 | 163.8 | 128 |
| run 1 | 235.2 | 408.2 | 173.0 | 163 |
| run 2 | 418.6 | 585.9 | 167.3 | 172 |
| run 3 | 596.2 | 765.5 | 169.3 | 178 |
| run 4 | 775.8 | 918.1 | 142.2 | 184 |

**RLJM**

| Stage | Start (s) | Stop (s) | Duration (s) | Step rate (steps/min) |
|---|---|---|---|---|
| calm (standing) | 2.0 | 70.2 | 68.2 | – |
| walk | 78.1 | 247.2 | 169.1 | 127 |
| run 1 | 257.6 | 424.7 | 167.2 | 164 |
| run 2 | 435.1 | 604.7 | 169.6 | 172 |
| run 3 | 615.1 | 783.3 | 168.2 | 180 |
| run 4 | 793.6 | 950.8 | 157.2 | 190 |

In run 1 of RLJM, the step rate rises and the impact acceleration decreases for a few seconds near 305 s and 350 s. These intervals are contained in the stage.

The folder names contain `4p5m` and `4ms`, which presumably denote speeds of 4.5 m/s and 4 m/s. The stage to which these values refer is not stated.

## 4. Pose extraction procedure

The step numbers correspond to the comments in `runPoseExemplar.m`.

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

Time, acceleration and angular velocity are read from the CSV file. The first 2 s are excluded (section 1.5).

### Step 2: Preprocessing

The signals are low-pass filtered at 100 Hz ($n = 4$) and resampled from 1600 Hz to 1000 Hz with a cubic spline:

$$
\tilde{\mathbf a}_s(t_k) = \mathrm{spline}\big[\mathrm{LP}_{100}(\mathbf a_s)\big](t_k), \qquad
\tilde{\boldsymbol\omega}_s(t_k) = \mathrm{spline}\big[\mathrm{LP}_{100}(\boldsymbol\omega_s)\big](t_k), \qquad
t_k = t_0 + \frac{k}{f_s}
$$

### Step 3: Static reference

No separate calibration recording is available. The interval from 5 s to 45 s of the same file, which contains quiet standing, is used as static reference. Within the static reference, the 3 s window $W$ with the smallest variation of the angular velocity is selected:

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

The cut-off frequency of 0.15 Hz ($n = 2$) corresponds to an averaging time of approximately 7 s (approximately 7 strides during walking and 10 strides during running). The correction $c$ is the slowly varying rotation that aligns $\hat{\mathbf g}$ with the vertical. It is updated at every sample by the smallest additional rotation $\delta c$:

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

The stride frequency is approximately 1.1 Hz during walking and 1.4–1.6 Hz during running. The three filter passes reduce the side-to-side amplitude, which occurs at the stride frequency, by approximately 3% during walking and 1% during running. The vertical amplitude, which occurs at the step frequency, is reduced by less than 0.3%.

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
| BNBY | 28° |
| RLJM | 31° |

All pitch values are relative to standing. For example, the mean pitch of 16.8° of BNBY in run 1 corresponds to a forward rotation of 16.8° from standing. In this condition, the IMU is tilted backward by approximately 11° relative to the vertical.

If the angle of the IMU relative to the true vertical is required, the tilt in the table has to be subtracted from the pitch values. For a motion simulator that uses torso motion with 0° at upright posture, no change is required.

### 4.3 Design choices

- **Resampling:** cubic spline and linear interpolation differ by approximately 0.002 m/s² (RMS), because the signals are already low-pass filtered.
- **Integration:** `filter` with the trapezoidal rule gives the same result as `cumtrapz`.
- **Rotation order:** the common order yaw, pitch, roll (ZYX) is singular at a pitch of 90°, which is reached when the trunk bends forward. The order ZXY is singular only at a roll of 90°.
- **Magnetometer:** not used. In the lateral throw recordings, in which calibration was possible, the magnetometer heading agreed with the gyroscope and provided no additional information. In the running files, calibration was not possible.

## 5. MATLAB files

`runPoseExemplar.m` computes the pose according to section 4:

```matlab
[t, pose, stages] = runPoseExemplar("BNBY", "walk");     % person: "BNBY" or "RLJM"
[t, pose, stages] = runPoseExemplar("BNBY", "run 1");    % stage: "walk", "run 1" to "run 4"
```

| Output | Description |
|---|---|
| `t` | time from the start of the recording (s), 1000 Hz, within the selected stage |
| `pose` | N × 6 matrix `[x y z roll pitch yaw]`, in metres and degrees |
| `stages` | table of the detected stages: start (s), stop (s), step rate (steps per minute) |

| Column of `pose` | Positive direction | Zero |
|---|---|---|
| x, y, z | forward, left, up | mean position of the stage |
| roll | lean to the right | upright standing |
| pitch | forward lean | upright standing |
| yaw | rotation to the left | mean direction of the stage |

The function also draws a figure with the tabs Acceleration, Orientation, Position and Stages. The returned stage is marked in yellow and the other detected stages in grey. No files are written. The execution time is approximately 10 s.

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

The median of this minimum is 0.4–0.5 g during walking and 0.1–0.2 g during running.

4. **Changes of pace:** walking and running segments are subdivided where the mean step rate changes (`findchangepts`, `MinThreshold` = 4000, minimum distance 60 steps).

5. **Steady intervals:** segments with fewer than 60 steps are discarded. At each end of the remaining segments, 5 s are excluded, because the pace may still be changing.

The detected stages are listed in section 3. The speed in m/s cannot be determined from the IMU and is not stated in the files.

## 7. Comparison with `imufilter`

The MATLAB function `imufilter` also estimates orientation from accelerometer and gyroscope data. It is not used here, because it gives an incorrect forward lean during running. `imufilter` corrects the orientation at every sample and assumes that the accelerometer mainly measures gravity. Its default setting corresponds to a movement acceleration of approximately 0.1 m/s², whereas the vertical acceleration during running varies by approximately 10 m/s² (standard deviation). Part of the movement acceleration is therefore interpreted as tilt.

**Recorded data.** An error in the lean angle projects part of gravity onto the forward axis, which appears as a constant forward acceleration. The integrated forward acceleration (apparent speed gain) must remain close to zero at a steady pace:

| Stage | Mean forward lean, `imufilter` | Mean forward lean, `runPoseExemplar` | Apparent speed gain, `imufilter` | Apparent speed gain, `runPoseExemplar` |
|---|---|---|---|---|
| BNBY walk | 10.7° | 10.6° | −0.2 m/s | 0.1 m/s |
| BNBY run 1 | 17.7° | 16.8° | 33.0 m/s | −0.1 m/s |
| BNBY run 2 | 19.4° | 17.9° | 49.5 m/s | −0.1 m/s |
| BNBY run 3 | 20.5° | 18.5° | 66.9 m/s | −0.4 m/s |
| BNBY run 4 | 20.0° | 16.9° | 79.9 m/s | −0.1 m/s |
| RLJM walk | 5.1° | 4.9° | 4.4 m/s | 0.0 m/s |
| RLJM run 1 | 6.7° | 5.4° | 42.4 m/s | −0.3 m/s |
| RLJM run 2 | 8.1° | 5.9° | 66.8 m/s | −0.1 m/s |
| RLJM run 3 | 8.6° | 5.6° | 91.0 m/s | −0.1 m/s |
| RLJM run 4 | 10.9° | 6.5° | 124.7 m/s | −0.5 m/s |

`compareAngles.m` reproduces these values. In `runPoseExemplar.m`, the apparent speed gain is close to zero by design (step 6). This comparison therefore shows the error of `imufilter`, but does not prove the accuracy of `runPoseExemplar.m`.

**Simulated data.** Sensor signals with known orientation were simulated from the mean stride of each stage and processed with both methods. The table gives the mean forward lean:

| Stage | Recorded data: `imufilter` minus `runPoseExemplar` | Simulated data: error of `imufilter` | Simulated data: error of `runPoseExemplar` |
|---|---|---|---|
| BNBY walk | 0.1° | 0.1° | 0.0° |
| BNBY run 1 | 0.9° | 0.9° | 0.0° |
| BNBY run 4 | 3.1° | 3.1° | 0.0° |
| RLJM walk | 0.2° | 0.2° | 0.0° |
| RLJM run 1 | 1.3° | 1.3° | 0.0° |
| RLJM run 4 | 4.4° | 4.4° | 0.0° |

The error of `imufilter` in the simulation agrees with its deviation in the recorded data. This indicates that the deviation is caused by `imufilter`.

**Filter settings.** Changing `LinearAccelerationNoise` did not remove the error. For BNBY run 1, values of 1 and 100 resulted in lean errors of 1.4° and 9.5°.

During walking, the error of `imufilter` is small, because the movement acceleration is lower. The same procedure is nevertheless used for walking and running to keep the results comparable.

## 8. Results

The table gives the mean forward lean and the range of each pose component (2nd to 98th percentile). For x, y and z, the width of the range is given.

| Stage | Mean forward lean | x (cm) | y (cm) | z (cm) | Roll (°) | Pitch (°) | Yaw (°) |
|---|---|---|---|---|---|---|---|
| BNBY walk | 10.6° | 2.9 | 3.3 | 6.7 | −4 to 4 | 6 to 15 | −3 to 3 |
| BNBY run 1 | 16.8° | 2.1 | 6.0 | 9.5 | −3 to 6 | 12 to 21 | −17 to 15 |
| BNBY run 2 | 17.9° | 2.1 | 6.6 | 9.5 | −3 to 7 | 13 to 22 | −19 to 17 |
| BNBY run 3 | 18.5° | 2.2 | 7.1 | 10.4 | −2 to 8 | 12 to 23 | −21 to 18 |
| BNBY run 4 | 16.9° | 2.4 | 7.9 | 10.6 | −2 to 9 | 9 to 23 | −23 to 21 |
| RLJM walk | 4.9° | 2.4 | 4.2 | 5.3 | −4 to 4 | −1 to 11 | −5 to 6 |
| RLJM run 1 | 5.4° | 2.1 | 5.6 | 10.5 | −4 to 3 | −6 to 16 | −19 to 18 |
| RLJM run 2 | 5.9° | 2.4 | 6.3 | 11.0 | −5 to 4 | −4 to 16 | −22 to 21 |
| RLJM run 3 | 5.6° | 2.6 | 6.7 | 10.8 | −5 to 5 | −4 to 16 | −24 to 22 |
| RLJM run 4 | 6.5° | 2.7 | 7.5 | 10.3 | −6 to 5 | −3 to 16 | −28 to 25 |

From run 1 to run 4, the side-to-side movement and the yaw range increase in both participants.

## 9. Verification and limitations

### 9.1 Verification

- **Simulated data with known pose** (walking and running; 1600 Hz, with sensor noise, gyroscope bias and a mounting tilt of 31°): the RMS error was below 0.1° for the angles and below 0.5 mm for the position. Movement of the sensor relative to the skin was not simulated, so larger errors are expected for recorded data.
- **Yaw rate equation and rotation order:** verified with synthetic motion; the maximum error was 0.003 deg/s.

### 9.2 Limitations

- **Position** describes the movement within each stride relative to the mean position. It does not contain the distance travelled.
- **Slow changes:** components below 0.35 Hz are removed from x, y, z and yaw. Slow turns are therefore not contained in the data.
- **Axes:** x and y follow the mean direction of the participant, not fixed room directions.
- **Transitions:** between the stages, the lean angles are less accurate, because the movement acceleration does not average to zero while the pace changes.
- **Static reference:** the posture varies during standing, which can shift all lean angles of a file by a constant value. The typical standing posture of BNBY is inclined 2.3° further forward than the 3 s window used as reference. With the typical posture as reference, all forward lean values of BNBY would be approximately 2.3° lower. For RLJM, the difference is 0.4°.
- **Sensor alignment:** the sensor z axis is assumed to point straight forward. The recordings contain no movement from which this can be verified.
- **Reference measurement:** no independent measurement of orientation or position is available, so the absolute accuracy for the recorded data is unknown.

## 10. Notes on the files not considered

### 10.1 Lateral throws and stair descent

Step 6 requires a steady pace, which is not present in these recordings. The MATLAB function `imufilter` can be used instead, with the following settings:

- The accelerometer signal is supplied with inverted sign.
- The filter is initialised with a low-pass filtered sample and run backwards over the first 5 s before the actual pass. Otherwise, recordings that start during movement can result in an inverted orientation.
- The interval of 1 s with the least motion is used as static reference.
- The high-pass cut-off frequency is set to approximately one quarter of the dominant movement frequency: 0.11 Hz for the throws and 0.4 Hz for the stairs.

With these settings, the throws show yaw rotations of approximately 60–90° to each side, repeated every 2.2–2.4 s. The stair descent shows approximately 3 steps per second, a forward lean of 5–7°, and a yaw range of approximately ±10°. The uncertainty of the position is at least 1–2 cm. The descent itself is removed by the high-pass filter.

### 10.2 Breast sensors

The breast sensors are also tilted sideways. The definition of the forward direction in step 4 has to be adapted before these files are processed.

### 10.3 Motion capture

- The participants differ from those of the IMU files, so a direct validation is not possible.
- The axis labels should be verified before use. The sternum x column, described as forward-back, oscillates once per stride, which is characteristic of side-to-side movement. The largest acceleration peaks in the sternum z column, described as up-down, point downward, whereas landing impacts accelerate the trunk upward. The axes may therefore be interchanged and inverted.
- In `RGBH2130 Breast Motion 1.xlsx`, `Sheet1` contains the averages. In the sheets of the individual quantities, columns B–J contain the "BB" strides, K–T "Energy HI", and U–AB "Energy LI".
