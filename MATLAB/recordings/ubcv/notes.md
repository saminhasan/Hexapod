# ubcv

18 running recordings from one IMU, `IMUData/<date>_<number>_run.mat` and `..._runlong.mat`. Each holds `data_mtl`:
time (s), acceleration (m/s^2), angular velocity (deg/s), id.

**No input files yet. Two things are unknown:**

1. Where on the body the sensor sat. The platform motion depends on it.
2. Which way its x axis pointed, forward or backward. From the signals, x is fore-aft (it and the turning about z sway
   at step rate), y is side to side (stride rate) and z is up.

Fill both in at the top of `makeInputs.m` and run it.

There is no standing period. So zero lean would be the average running posture, and no gyro offset can be taken out.
The extraction is `utils/imuToPose.m`: gyro for orientation, gravity to stop the lean drifting, turning and translation
below 0.5 Hz dropped.
