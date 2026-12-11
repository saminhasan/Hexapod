# What the hexapod can play from input/

Every file in `input/` went through `referenceTrajectory` and `boundsCheck` over its whole length.
Nothing is scaled or reshaped to pass; only the mean position is chosen, for the most room. How each motion was
extracted is in the `notes.md` of its folder in `recordings/`.

The firmware holds 23,808 rows, so a piece can be at most 22.8 s (plus 1 s for easing in and out). Pieces are given in
seconds of the recording, the same clock as in `notes.md`. A piece is placed again on its own, so it always goes
through `runBoundsCheck` before it gets a file.

| file in input/ | seconds | reach (0.98) | tilt (27.5°) | speed (12 rad/s) | torque (45 N m) | rms (13) | pieces to take |
|---|---|---|---|---|---|---|---|
| exemplar_BNBY_34C_walk_128spm | 61–225 | 0.58 | 16.2 | 6.2 | 15.1 | 2.8 | anywhere |
| exemplar_RLJM_36D_walk_127spm | 78–247 | 0.64 | 18.2 | 6.2 | 19.8 | 4.2 | anywhere |
| exemplar_BNBY_34C_run1_163spm | 235–408 | 0.88 | 24.8 | **12.4** | 28.6 | 4.6 | 235.2–286.7, 286.8–402.3 |
| exemplar_BNBY_34C_run2_172spm | 419–586 | 0.93 | 26.1 | **13.6** | 38.0 | 5.4 | 419.2–524.0 |
| exemplar_BNBY_34C_run3_178spm | 596–766 | 0.94 | 26.5 | **13.9** | **53.9** | 7.3 | 640.2–649.9 |
| exemplar_BNBY_34C_run4_184spm | 776–918 | 0.95 | 27.0 | **14.6** | **82.1** | 10.2 | none over 4.1 s |
| multiplanar_EELM_36C_run_159spm | 19–104 | 0.68 | 19.4 | 9.6 | **67.0** | 4.8 | 19.3–29.6 |
| multiplanar_KHLN_34D_run_169spm | 20–94 | 0.66 | 18.5 | 9.8 | **53.5** | 7.3 | 71.1–84.7 |
| exemplar_RLJM_36D_run1_164spm | 258–425 | 0.97 | 27.5 | **15.8** | **120** | **15.4** | none |
| exemplar_RLJM_36D_run2_172spm | 435–605 | 0.97 | 27.3 | **20.2** | **149** | **18.2** | none |
| exemplar_RLJM_36D_run3_180spm | 615–783 | 0.90 | 27.3 | **21.1** | **181** | **20.8** | none |
| exemplar_RLJM_36D_run4_190spm | 794–951 | 0.94 | 26.4 | **20.9** | **183** | **23.2** | none |
| camera_run_15cycles | 0–11.4 | 0.48 | 13.3 | 8.5 | 8.3 | 3.2 | all of it |
| camera_run_designedBounce_15cycles | 0–11.4 | 0.45 | 12.3 | 9.4 | 21.7 | 3.2 | all of it |

**Bold** breaks the limit. Except for the camera ones, every file is also too long to play whole.

**Tried through to the simulation:** BNBY run 1, piece 303–325 s: reach 0.82, tilt 22.8°, speed 10.1, torque 22.5 N m,
23,000 rows. It starts and ends at home, with at most 0.58° between rows.

## Concerns

- **Crank speed.** The limit is where the slave firmware cuts the speed command (`MAX_VELOCITY_RADS` in motorAxis.h).
  The command runs above the motion's own speed because it also corrects position, so it can be cut for a moment in a
  motion that passes. In cadVelocityPD, BNBY run 1 at 303–325 s (10.1 rad/s) asks for up to 13.0, over 12 for 0.7% of the time;
  at 276–298 s (12.4 rad/s) up to 15.1, 2.5% of the time. The walk stays below 7.
- **Untested torque.** The most played so far is `synth_3Hz`: 21.6 N m requested. Torque comes from the CAD body with a
  2.5 kg torso; a heavier manikin raises it.
- **Position is unvalidated.** No recording has IMU and motion capture on the same person.
- **The mean lean depends on how the person stood** in the reference seconds: about 2.3° for BNBY (`notes.md`).
- **First time for any file:** e-stop in hand.

## No files

- **ubcv:** waiting for where the sensor sat and which way it faced, see its `notes.md`.
- **Stairs, throws, swings, jumps, squats, hops:** `notes.md` leaves them out, since the extraction needs a steady pace.
