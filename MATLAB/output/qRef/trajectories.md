# qRef trajectories from the LLL IMU datasets

All 20 sternum recordings of LLL dataset 1 (multiplanar movements) and LLL dataset 2 (Exemplar breast and torso
movements) went through `referenceTrajectory` and `boundsCheck`. A qRef file is written only when every limit passes;
nothing is ever scaled or reshaped to make it pass. UBC is copied but not processed yet.

**One file passes: `lll2_IMU_Stairs_Down_34D.csv`.** It was rebuilt on Dec 9 with the fixed placement (see step 6)
and now has a clear margin on every position and speed limit. The other 19 have no file. For each one, this page
says why, and which stretch of it does stay inside every limit.

Any single recording can be re-made with `runBoundsCheck` (source `'lll1/<participant>/<trial>'` or
`'lll2/<recording>'`), and looked at with the live script `workspaceViolations`.

## From the IMU to the cranks, and what was checked

1. **Sensor axes.** The legend says x up, y side, z out of the chest. All 20 recordings read about [0.85, 0, 0.52] g
   standing. So x points up and z points out of the chest, tilted 26–32° up; the manikin's IMU is tilted 26.6°.
2. **Gyro and accelerometer agree, and the frame is right-handed.** In the slow calibration bends, the gyro alone
   carries gravity to within 0.7° over a 32° bend (EELM) and 1.2° over a 68° bend (KHLN). In the eight slower
   recordings (calibrations, squats, throws, stairs), the way gravity turns follows the gyro best with the axes as
   recorded, at a correlation of 0.65–0.99. Reversing y makes it negative (−0.2 to −0.99). Reversing x or z drops
   it; throw 34D, for example, falls from 0.70 to 0.26 and 0.14. (In running and swings, body acceleration masks
   gravity, so this test can't decide there.)
3. **Level frame (x forward, y left, z up).** Up is gravity while standing upright; forward is the sensor's z axis
   flattened. Zero angles are that upright posture. For LLL 2 that's a standing window per recording; for LLL 1 it's
   the participant's Calibration trial. The gyro bias is each trial's own (FINDINGS: it differs by 1–2 °/s between
   trials).
4. **Orientation and position.** The gyro carries the orientation, and gravity stops the tilt drifting. Heading and
   translation below 0.5 Hz are dropped as drift, while lean is kept.
5. **Onto the hexapod.** The upright human frame is the platform frame at home: forward is the manikin's chest
   (+x), left is +y, up is +z. The motion is reproduced at the manikin's sternum IMU, 8 cm forward of and 32 cm above
   the platform origin. The platform moves so that point follows the recorded sternum, so every degree of lean also
   moves the platform about 5.6 mm.
6. **Mean position.** An IMU can't know it, so the motion's average position goes where its worst moment has the
   most room. Until Dec 9 the search for that spot often stalled far from it; it now minimises a smooth version of
   the worst value and finds it. Then the motion eases in and out over 1 s, from and back to home.
7. **Bounds.** Leg reach, rod-end tilt, crank speed, and crank torque (peak and rms, from inverse dynamics with the
   CAD body) are all checked, plus file length. The slave firmware (SuC.ino, Oct 6) holds 23,808 rows (23.8 s) and
   loops the file. A longer file would be cut, and playback would then jump from mid-motion back to row 0.
8. **Independent cross-check.** FINDINGS' `sternumPose` on stairs 34D agrees with ours: forward lean correlates at
   0.95 (rms difference 1.7°), side lean at 0.92, twist at 0.99, and the body's up axis differs by a median of 1.6°.
9. **Filtering isn't what breaks the limits.** The throws cut from the raw data and processed on their own get the
   same verdict. The 36D run's violations are stride peaks, not transitions: removing every translation below 1.5 Hz
   still leaves its worst moment at 104%.

## Concerns that apply to every file

- **Firmware limit.** The 23,808-row limit comes from the Oct 6 firmware. If the firmware has changed, update
  `robot.firmware.maxRows`.
- **Untested torque.** The highest torque ever played on the hexapod is `synth_3Hz` (running, 30 cycles): 21.6 N m
  requested, validated on Oct 5. In the velocity-loop sim that file peaks at about 11 N m.
- **Manikin mass.** Torque comes from the CAD body with a 2.5 kg torso. A heavier manikin raises every torque.
- **Position is unvalidated.** FINDINGS has no recording with IMU and mocap on the same person. On stairs 34D our
  vertical bounce is 150 mm peak to peak; `sternumPose` gives 105 mm.
- **Slow motion is lost.** Anything slower than 0.5 Hz is dropped as drift: slow turns, the stairs descent itself,
  and most of a throw's twist. For the throws we play ±32–41° of twist, where `sternumPose` (drift cut at 0.11 Hz)
  estimates ±60–85°. With the larger twist, throw 34D would exceed the rod-end limit it is already touching.
- **Euler angles past 90°.** XYZ Euler angles break when the trunk bends past 90° (squats, deep jumps). Those
  trials are far out of reach anyway.

## Summary

| recording | length | file | breaks | inside every limit | longest stretch inside |
|---|---|---|---|---|---|
| lll2 Stairs_Down_34D | 8.8 s | **written** | nothing | 100% | all of it |
| lll2 Stairs_Down_34DD | 5.5 s | no | speed 17.7 of 11.4 rad/s, torque 52.3 of 45 N m | 97.5% | 0–1.5 s |
| lll2 Lateral_Throw_34D | 29.8 s | no | length 30,800 rows (tilt 27.4 of 27.5°) | 100% | all motion limits, but too long |
| lll2 Lateral_Throw_34DD | 27.2 s | no | reach 1.28, tilt 36.0°, length | 80%* | 0–5.3 s* |
| lll2 Running_34C | 923 s | no | speed 14.6, torque 84.0, length ×39 | 99.35% | 0–256 s |
| lll2 Running_36D | 956 s | no | reach 1.07, tilt 30.0°, length ×40 | 99.5%* | 0–300 s* |
| lll1 EELM Run | 110 s | no | torque 64.3 N m, length | 99.9% | 0–31.8 s |
| lll1 KHLN Run | 103 s | no | torque 54.3 N m, length | ~100% | 0–17.8 s |
| lll1 EELM / KHLN Calibration | 23 / 16 s | no | reach 1.22 / 1.25, tilt 34–35°, length (EELM) | 77% / 76%* | 0–13.0 s / 10.1–16.3 s* |
| lll1 EELM / KHLN CBSwingLeft | 29 / 28 s | no | reach 1.41 / 1.38, tilt 40 / 39°, length | 59% / 64%* | 0–5.1 / 0–4.5 s* |
| lll1 EELM / KHLN CBSwingRight | 32 / 26 s | no | reach 1.35 / 1.23, tilt 38 / 35°, length | 80% / 76%* | 0–8.1 / 0–5.4 s* |
| lll1 EELM / KHLN CMJump | 28 / 31 s | no | reach 2.63 / 2.42, tilt 74 / 67°, length | 4% / 45%* | none |
| lll1 EELM / KHLN Goblet Squat | 37 / 38 s | no | reach 2.19 / 2.21, tilt 62 / 79°, length | 37% / 30%* | 0–12.0 / 0–3.7 s* |
| lll1 EELM / KHLN SkaterHops | 21 / 25 s | no | reach 1.32 / 1.38, tilt 37 / 39°, length (KHLN) | 40% / 54%* | 0–5.5 / 0–3.9 s* |

Times are seconds into the recording. *Some poses are out of reach, so speed and torque couldn't be worked out;
these are judged on leg reach and rod-end tilt only. A stretch is only a candidate: cut out on its own, it gets
re-placed and eased in and out, so it has to go through `runBoundsCheck` again before it gets a file.

## lll2_IMU_Stairs_Down_34D.csv (written)

**What it is.** Participant 34D walking down stairs: standing at the top, then about 5 steps from 3 s, 8.8 s in all.
The file is 9.8 s long (9,800 rows) including the 1 s ease in and out. The upright posture is the standing at
0.2–2.8 s. The recording is never still enough for a gyro bias, so none is used. The average position sits 27 mm
back and 25 mm up from home.

**What it asks of the hexapod.** Lean −1 to 15° forward, roll −2 to 4°, twist −8 to 10°. Platform −49..0 mm
forward, −23..22 mm side, −46..71 mm up.

| limit | worst | allowed | use | when (into the recording) |
|---|---|---|---|---|
| leg reach | 0.68 | 0.98 | 70% | 5.9 s |
| rod-end tilt | 18.7° | 27.5° | 68% | 6.2 s |
| crank speed | 8.66 rad/s | 11.4 | 76% | 4.1 s |
| crank torque peak | 40.1 N m | 45 | 89% | 6.0 s |
| crank torque rms | 3.4 N m | 13 | 26% | |
| file length | 9,800 rows | 23,808 | 41% | |

**File checks.** It starts and ends exactly at home, has no NaNs, and its largest step between rows is 0.50°. It
matches the reference to 6e-16 rad.

**Simulations.**
- cadPosition (cranks follow the file exactly): 36.8 N m peak, 2 ms lag.
- cadVelocityPD (the hexapod's own velocity loop and drive): 11.0 N m peak, 14 ms lag, then 0.33 mm / 0.05° rms.
  That's the same delivered torque as `synth_3Hz`, which already ran fine.

**Concerns.**
- **The torque peak.** 40.1 N m is a 4 ms spike at a foot strike (6.5 s into the file); nothing else comes within
  80% of any limit. The velocity loop doesn't follow the spike (11.0 N m in the sim). If the loop gains are raised,
  the spike comes back.
- **The vertical bounce** is the least certain part (150 mm here against 105 mm from `sternumPose`). The slow
  descent itself is dropped as drift.
- **Play it with the e-stop in hand** the first time, like any new file.

## Not written: what stops each one

**lll2 Lateral_Throw_34D.** About 10 twisting throws, one every ~2.4 s, from 5.5 s. The recording is cut at 29.8 s,
before the bend-down at the end.
- It passes every motion limit: reach 0.94, torque 22.1 N m. But rod-end tilt reaches 27.4° against 27.5°.
- It is 30,800 rows, too long for the firmware.
- The twist is the uncertain part (see "Slow motion is lost" above). The real twist is probably bigger than what we
  play, and that would break the tilt limit.
- A ~22 s window would fit in memory, but the rod-end margin stays near zero.

**lll2 Lateral_Throw_34DD.** The same kind of throws, larger: twist ±46°. Inside 80% of the time, but the biggest
throws break leg reach (1.28) and rod-end tilt (36.0°). It is also too long.

**lll2 Stairs_Down_34DD.** About 6 steps from 1 s, only 0.1–1 s standing before the first step. Position fits
(reach 0.85), but it needs 17.7 rad/s of crank speed and 52.3 N m of torque at 1.6 s: harder steps than 34D.

**lll2 Running_34C and Running_36D.** Incremental treadmill runs of about 15 min: standing to 50 s, walking, then
running up to ~3 steps/s. They are 39–40 times too long for the firmware.
- 34C fits by position the whole time (reach 0.95, tilt 26.8°) but breaks crank speed (14.6 rad/s) and torque
  (84 N m) at 13–13.5 min, the fastest running.
- 36D is out of position bounds 0.5% of the time: brief stride peaks from minute 7 on, only just over (leg reach
  up to 1.07, tilt 30.0°). Its first 1.6 s of sensor junk (up to 25 g, the only clipping in any sternum file) is
  replaced with the standing values.
- The first 4.3 min of 34C stay inside every limit, and the first 5 min of 36D inside reach and tilt (its torque
  couldn't be worked out). These are the most promising source of ~20 s windows.

**lll1 Run, EELM and KHLN.** About 100 s of running.
- Reach (0.64–0.68), tilt (19–20°) and speed (10.0–10.2 of 11.4 rad/s) pass. Torque doesn't: 64.3 N m (EELM at
  91 s) and 54.3 N m (KHLN at 94 s). Both are also too long.
- They stay inside every limit for the first 31.8 s (EELM) and 17.8 s (KHLN).
- KHLN never stands still in this trial, so its upright posture comes from the Calibration trial. FINDINGS: its
  mean lean is +10° that way and −13° from the trial's own quietest moment. That 23° depends only on which upright
  is used.

**lll1 Calibration, EELM and KHLN.** Standing, one forward bend of 67.5° (EELM) or 68.7° (KHLN), standing up
again; KHLN turns and walks off at about 15 s. The bend is far out of reach. The standing parts are inside but hold
no motion worth playing.

**lll1 CBSwingLeft and CBSwingRight, both participants.** Cross-body swings: twist up to ±59°, lean up to 34°. The
big swings break leg reach (1.23–1.41) and rod-end tilt (35–40°) within the first 5–8 s. EELM's right-swing file
is named "…-correct", probably a retake.

**lll1 CMJump, both participants.** Countermovement jumps: the trunk bends 56° (EELM) and up to 76° (KHLN; FINDINGS
says 85–90° every rep, unverified against video), and the sternum moves up to half a metre vertically. Far out of
reach; nothing usable.

**lll1 Goblet Squat, both participants.** Squats holding a kettlebell. The trunk bends past 90° (97° and 110°) when
picking it up or putting it down, which also breaks the Euler angles. Far out of reach; only the quiet start fits.

**lll1 SkaterHops, both participants.** Side-to-side hops: lean up to 45°, ±15 cm sideways. Out of reach after the
first 5.5 s (EELM) and 3.9 s (KHLN).

## Not converted

- **UBC** (`input/imuData/ubcv/`): copied; extraction later. Its sensor position and forward direction aren't
  known yet.
- **LLL 2 mocap** (`Mocap_Running_barebreasted`): stride-normalised sternum displacement only (no rotations, no
  stride duration). It's not a trajectory as it stands.
- **Breast sensors** (both datasets): not used. The manikin's IMU is on the sternum, and the breast sensors tilt
  sideways, so their frames would need their own check first.
