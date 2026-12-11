# cameraCapture

One running cycle of the torso, captured by camera.

- `Rots100.csv`: the filtered cycle, the one used. `Rots_raw.csv`: the unfiltered one.
- Columns: time (s), x, y, z (m), Rx, Ry, Rz (deg), one row per 7.5 ms. x and y are zero: only the bounce and the
  rotations were captured.

`makeInputs.m` takes the mean off every column (so the average lean is not played), repeats the cycle 15 times and
splines it to one row per ms. The captured point sits 10 cm below the platform origin (`robot.torsoOffset`). It writes
two files:

- `camera_run_15cycles`: as captured.
- `camera_run_designedBounce_15cycles`: the same rotations with the bounce of the designed running motion
  (`runningBounce`).
