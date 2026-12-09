# Hexapod MATLAB

Rotary Stewart platform (6 cranks, 3 slave Teensies) that moves a torso manikin. The repo does two jobs:

1. **`runBoundsCheck`**: can the hexapod run this trajectory? Source motion → reference → limits (stops if any
   fails) → qRef file for the firmware → simulation → sim against reference.
2. **`runValidation`**: did the hexapod run it true? Logged crank angles against the played qRef; the pose, velocity
   and acceleration they give (forward kinematics) against the reference; the torso IMU they predict against the
   measured one.

Controller design experiments sit in `controllers/`. Each script runs every step every time. The only choices are the
variables at its top. Run `startup` first. It puts everything except `old/` and `output/` on the path.

## Conventions

- Units are m, kg, rad, s. Torques are at the crank (motor = crank/9). qRef has one row per 1 kHz firmware tick.
- A pose is `[x y z Rx Ry Rz]` of the platform origin from home, XYZ Euler, as N x 6.
- A motion is `[t pose]`, as N x 7.
- `robot = hexapodRobot()` is the one numeric struct every script and model reads.
- A run (sim or hexapod) has `run.motor` (t, q, ...) and `run.platform` (t, x, v, a, w, alpha). That is why
  `compareToReference` and the plots take either kind.
- Names say what a function returns. `run*` files are scripts you press Run on. Every file opens with one line
  saying what it does, then its inputs and outputs.

## Layout

```
runBoundsCheck.m  runValidation.m  startup.m
workspaceViolations.m   live script: where and when a trajectory leaves the position workspace
robot/            hexapodRobot (geometry, motor, drive, limits, torso IMU mount), bodyModels (cad, lumped), cad/
trajectory/       motionSource (every source by name), referenceTrajectory, boundsCheck, exportQRef
  designed/       sineMotion, runningMotion, runningBounce, stepMotion, motorStepTest, bumpSequence
  datasets/       readCameraCapture, readUbc, readLll1, readLll2: one reader per dataset, same output
  shaping/        placePlatform, rigidTransform, warpTrajectoryClock, taperTrajectory, smoothWindow
mechanics/        xyzRotation, skew3
  kinematics/     poseRates, angularRates
    inverse/      inverseKinematics, workspaceUse (leg reach, rod-end tilt), crankRates, deriveInverseKinematics
    forward/      forwardKinematics, forwardKinematicsStep, kinematicJacobian, deriveForwardKinematics
  dynamics/       crankDynamics (M, bias at one instant), crankDynamicsModel, inverseDynamics (Newton-Euler),
                  inverseDynamicsLagrange (the cross-check), deriveInverseDynamics, runDynamicsCheck
imu/              imuToPose (recording -> pose), poseToImu (pose -> what the torso IMU reads), readImuCsv
validation/       readHexapodLog, readHexapodRun, compareToReference, alignImu, foldLoops
simscape/         the five models, buildLumpedTorqueModels, readSimulation, getSimSignal
controllers/      velocityPDSetup, torquePDSetup, computedTorqueSetup, computedTorqueLaw, runMassMismatch
plots/            plotReferenceStages, plotMotorAngles, plotPlatformInfo, plotMotorInfo, plotTrajectory,
                  plotDynamicsCheck, plotImuComparison, plotLoopFolds, decorateAxes
utils/            timeDerivative, estimateDelay
tests/            testKinematics, testInverseDynamics, testCrankDynamics, testImu   (runtests('tests'))
input/            imuData/ (ubcv/, LLL/dataset1/, LLL/dataset2/; kept out of git), datasetFolder (paths),
                  hexapodRuns.csv (the logged runs), cameraCapture/
output/           qRef/ (files for the firmware's Trajectories/; trajectories.md describes the dataset ones), results/
old/              parked code and earlier results;  papers/
```

## Sources (`runBoundsCheck` `source`)

| source | what |
|---|---|
| `sine`, `running`, `steps` | designed torso motion, `cycles` repeats; the point 10 cm below the platform origin |
| `camera`, `cameraRunningZ` | camera-captured running cycle, with its z swapped for `runningBounce` in the second |
| `motorSteps` | each crank in turn to ±1 rad, no inverse kinematics |
| `lll2/<recording>` | LLL dataset 2, e.g. `lll2/IMU_Lateral_Throw_34D`; per-recording windows in `readLll2` |
| `lll1/<participant>/<trial>` | LLL dataset 1, e.g. `lll1/KHLN_34D/Run`; upright posture from the Calibration trial, gyro bias per trial |
| `ubc/<file>` | UBC running, e.g. `ubc/Aug28_10_runlong`; axes x fore-aft, y side, z up; assumed forward is +x, sternum mount |

Recorded motions are sternum IMUs, placed 32 cm above the platform origin. Their drift is dropped and their mean
position goes where its worst moment has the most room. Nothing else is changed. The bounds check reports and never
reshapes, and `exportQRef` refuses a reference that failed it. File length is a bound too: the slave firmware holds
23,808 rows (23.8 s) and loops the file. The datasets are under `input/imuData/` and kept out of git for now: six files
are over GitHub's 100 MB limit.

## Models (`simscape/`)

| model | for | reads |
|---|---|---|
| `cadPosition` | vets a new trajectory: CAD body, cranks follow `ref.q` | robot, ref |
| `cadVelocityPD` | the hexapod's velocity loop on the identified drive | robot, ref, velocityPD |
| `lumpedPosition` | theory check, lumped body, ideal | robot, ref |
| `lumpedTorquePD` | feedforward + PD per motor (built by buildLumpedTorqueModels) | robot, ref, torquePD |
| `lumpedComputedTorque` | full computed torque (built by buildLumpedTorqueModels) | robot, ref, computedTorque |

## Findings (Dec 9, 2026)

**The hexapod and its models**
- **Dynamics check:** Newton-Euler and Lagrange agree to 4e-11 N m. Against Simscape (inverse dynamics run on the
  motion each sim actually made): cadPosition 19.70 vs 19.51 N m peak, 1.1% error; cadVelocityPD 10.89 vs 10.98,
  1.2%; lumpedPosition 18.44 vs 18.40, 2.6%. At home and at rest a crank carries 1.504 N m (cad) and 1.437 N m
  (lumped).
- **Validation (Oct 5 runs, `synth_3Hz.csv` = running 30 cycles):** the platform follows the reference 19–21 ms
  late, then within 1.2–1.5 mm and 0.3–0.4°. The torso IMU correlates at r 0.93–0.96 (up), 0.63–0.68 (side),
  0.86–0.91 (out), and 0.95–0.99 for the rates. That is the highest torque played so far: 21.6 N m requested.
- **Torso IMU mount:** the mount in `hexapodRobot` matches the CAD within 1 mm and 0.1°. `poseToImu` reproduces the
  CAD model's own torso IMU to 0.4% (force) and 0.2% (rate).
- **Firmware:** a slave holds 23,808 rows (23.8 s) and loops the file (SuC.ino, Oct 6). File length is now a bound,
  and `exportQRef` refuses anything that fails a bound.

**From an IMU recording to the hexapod**
- **Frames are right.**
  - Every sternum recording reads about [0.85, 0, 0.52] g standing: x up, z out of the chest, tilted 26–32°.
  - The gyro carries gravity to within 0.7° over a 32° bend and 1.2° over a 68° bend.
  - In the slower recordings, gravity turns the way the gyro says (r 0.65–0.99), and reversing any gyro axis makes
    that worse.
  - FINDINGS' `sternumPose` agrees on stairs 34D: lean r 0.95 (rms 1.7°), side lean 0.92, twist 0.99.
- **Filtering doesn't cause the violations.**
  - Throws cut from the raw data and processed on their own give the same verdict as the whole recording.
  - The 36D run's violations are stride peaks, not transitions or filter edges. There is only 1–5 mm of translation
    below 1 Hz, and removing everything below 1.5 Hz still leaves its worst moment at 104%.
- **What the drift filter costs.** Translation and twist below 0.5 Hz are dropped. The throws play ±32–41° of twist,
  where `sternumPose` (0.11 Hz) estimates ±60–85°; the larger twist would break the rod-end limit.
- **The vertical bounce is uncertain.** On stairs 34D it is 150 mm peak to peak here and 105 mm in `sternumPose`. No
  recording has IMU and mocap on the same person.
- **The sternum lever matters.** Reproducing the motion at the sternum, 32 cm up, means lean and twist swing the
  platform: about 5.6 mm per degree of lean, and up to 20 cm in the throws.

**Placement of recordings (fixed Dec 9)**

`placePlatform` moves a recording's average position to where its worst moment has the most room. Its search used
to stall far from that spot, because the worst moment jumps between legs and instants. It now minimises a smooth
version of the worst value, and reaches the same answer from different starting points and on a brute-force grid.
- **Stairs 34D:** the shift went from (5, −6, 59) to (−27, 2, 25) mm. Leg reach 0.96 → 0.68, crank speed
  9.9 → 8.7 rad/s, requested torque 42.8 → 40.1 N m. The file was rebuilt.
- **Throw 34DD:** inside every limit 80% of the time instead of 24%. It still fails on its biggest throws.
- **Unchanged:** the 15-minute runs land where the old search put them, and no verdict changed.

## Trajectories

Checked with `runBoundsCheck` / `boundsCheck`. Limits are leg reach 0.98, rod-end tilt 27.5°, crank speed
11.4 rad/s, crank torque 45 N m peak / 13 rms, and 23,808 rows. "Inside" is the share of time inside every limit
except length; * marks recordings where some poses are out of reach, so only leg reach and rod-end tilt count there.
Details and concerns for every dataset trajectory are in `output/qRef/trajectories.md`.

**Designed**

| trajectory | length | result | closest or broken limits | note |
|---|---|---|---|---|
| running 30 | 11.0 s | passes, `synth_3Hz.csv` | reach 0.64, tilt 17.4°, speed 8.9, torque 21.6 | played and validated on Oct 5 |
| sine 15 | 11.0 s | passes | reach 0.60, tilt 14.6°, speed 8.9, torque 6.7 | |
| camera 15 | 12.4 s | passes | reach 0.66, tilt 12.4°, speed 9.4, torque 7.6 | |
| cameraRunningZ 15 | 12.4 s | passes | speed 10.4 (91%), torque 21.8 | |
| steps 1 | 50 s | fails | length 50,001 rows | motion is tiny (torque 2 N m); fewer axes per file would fit |
| motorSteps | 49 s | **fails** | **rod-end tilt 57°**, length | one crank at 1 rad tilts its rod end past the cone: don't play it as is |

**LLL dataset 2 (sternum)**

| trajectory | length | result | broken (closest) limits | inside | note |
|---|---|---|---|---|---|
| Stairs_Down_34D | 8.8 s | passes, `lll2_IMU_Stairs_Down_34D.csv` | (reach 0.68, tilt 18.7°, speed 8.7, torque 40.1 for 4 ms) | 100% | velocity-loop sim peaks at 11.0 N m, like `synth_3Hz` |
| Stairs_Down_34DD | 5.5 s | fails | speed 17.7, torque 52.3 | 97.5% | position fits; steps too hard |
| Lateral_Throw_34D | 29.8 s | fails | length 30,800 rows; (tilt 27.4°) | 100% | a ~22 s window would fit in memory, with almost no rod-end margin |
| Lateral_Throw_34DD | 27.2 s | fails | reach 1.28, tilt 36.0°, length | 80%* | its biggest throws don't fit |
| Running_34C (15 min) | 923 s | fails | speed 14.6, torque 84.0 (at 13–13.5 min), length | 99.4% | first 4.3 min inside every limit: source of windows |
| Running_36D (15 min) | 956 s | fails | reach 1.07, tilt 30.0°, length | 99.5%* | violations are stride peaks; the first 1.6 s of sensor junk is replaced |

**LLL dataset 1 (sternum; upright posture from each participant's Calibration trial)**

| trajectory | length | result | broken limits | inside | note |
|---|---|---|---|---|---|
| EELM Run | 110 s | fails | torque 64.3, length | 99.9% | position fits; first 31.8 s inside every limit |
| KHLN Run | 103 s | fails | torque 54.3, length | ~100% | position fits; first 17.8 s inside every limit; its mean lean shifts by 23° depending on which upright is used |
| EELM / KHLN Calibration | 23 / 16 s | fail | reach 1.22 / 1.25, tilt 34° / 35°, length (EELM) | 77% / 76%* | the 68° forward bend |
| EELM / KHLN CBSwingLeft | 29 / 28 s | fail | reach 1.41 / 1.38, tilt 40° / 39°, length | 59% / 64%* | twist up to ±59° |
| EELM / KHLN CBSwingRight | 32 / 26 s | fail | reach 1.35 / 1.23, tilt 38° / 35°, length | 80% / 76%* | |
| EELM / KHLN CMJump | 28 / 31 s | fail | reach 2.63 / 2.42, tilt 74° / 67°, length | 4% / 45%* | jumps of ~0.5 m |
| EELM / KHLN Goblet Squat | 37 / 38 s | fail | reach 2.19 / 2.21, tilt 62° / 79°, length | 37% / 30%* | trunk bends past 90° |
| EELM / KHLN SkaterHops | 21 / 25 s | fail | reach 1.32 / 1.38, tilt 37° / 39°, length (KHLN) | 40% / 54%* | ±15 cm sideways |

**UBC:** 18 running recordings, copied but not processed. The sensor's position and forward direction aren't known
yet.

**Summary:** running fits the workspace by position, but needs ~20 s windows (and the LLL 1 runs need less torque).
Stairs 34D fits as a whole, with a clear margin. Throw 34D fits only as a window, with almost no margin. The swings, jumps, squats, hops,
calibration bends and throw 34DD don't fit, wherever they're placed.
