# Hexapod MATLAB

Makes a rotary Stewart platform (6 cranks) move a torso manikin the way a person's torso moves, and checks that it did.

```
recordings/  ->  input/  ->  runBoundsCheck  ->  output/references/  ->  hexapod  ->  runValidation
raw data         platform    can it play it?     crank angles + pose                  did it run true?
                 motion
```

## Use

**Before a run:** open `runBoundsCheck.m`, set the variables at the top, press Run.
- `source`: a file name in `input/`, or a designed motion (`sine`, `running`, `steps`, `motorSteps`) with its `cycles`.
- `piece = [start stop]`: the seconds of a recording to play. The firmware holds 23.8 s, so most recordings need it.
- `model`: the simulation to run, see below.

It checks leg reach, rod-end tilt, crank speed, crank torque and file length, then simulates the motion and plots its
speed and torque against the limits. Only a motion that passes every limit is exported; for a recording that fails, it
lists the stretches that would pass. It never scales or reshapes a motion; it only picks a recording's average position,
which an IMU can't know. `workspaceViolations.m` shows where and when a motion leaves the workspace.

**Exports** go to `output/references/<motion>_<date>_<time>/` and are never overwritten. Each folder has the crank angles
for the firmware (`..._qRef.csv`), the platform pose on the same rows (`..._poseRef.csv`) and `info.json`.

**After a run:** add a row to `validation/hexapodRuns.csv` and run `runValidation.m`. It compares the logged crank
angles, and the platform motion they give, with the reference that was played, and the manikin's IMU with what that motion
should make it read. All rows have to be runs of the same reference.

**New dataset:** put its folder in `recordings/` with a `makeInputs.m` and a `notes.md` (how it was extracted, where
the sensor sat, what is unsure). `makeInputs.m` saves through `saveInput`. Nothing else changes.

## Parts

| folder | does | give it → get |
|---|---|---|
| `recordings/` | one folder per dataset, each with its own extraction | raw data → files in `input/` |
| `trajectory/` | builds and checks what the hexapod plays | `referenceTrajectory(robot, source, cycles, piece)` → `ref`; `boundsCheck(robot, ref)` → pass or fail |
| `robot/` | the machine: geometry, masses, limits, IMU position, CAD; every model reads it | `hexapodRobot()` → `robot` |
| `mechanics/` | kinematics and dynamics, forward and inverse, with their derivations | pose ↔ crank angles; motion → torque |
| `simscape/` | the simulation models | `readSimulation(sim(model), robot)` → `run` |
| `controllers/` | gains and control laws, controller experiments | `robot`, `ref` → gains |
| `validation/` | reads hexapod logs and compares | log, played file → `run` |
| `plots/`, `utils/`, `tests/` | figures, shared helpers, `runtests('tests')` | |

`output/` holds what the scripts write; `output/references/trajectories.md` lists what each input can do. `old/` is parked.

## Formats

- **Units:** m, kg, s, rad. Torque and speed are at the crank.
- **Axes:** x forward (the manikin's chest), y left, z up.
- **Pose:** `[x y z Rx Ry Rz]` of the platform origin from home, XYZ Euler.
- **Motion:** `[t pose]`, one row per ms. An `input/` file holds one, plus the recorded IMU if there was one.
- **qRef, poseRef:** six crank angles, and the six pose values they give; one row per ms, no header.
- **run:** `run.motor` (t, q, ...) and `run.platform` (t, x, v, a, w, alpha), the same from a simulation or the hexapod.

## Models

| model | body | drive |
|---|---|---|
| `cadPosition` | CAD | cranks follow the angles exactly; use it to vet a trajectory |
| `cadVelocityPD` | CAD | the hexapod's velocity loop |
| `lumpedPosition` | lumped | cranks follow the angles exactly |
| `lumpedTorquePD` | lumped | feedforward torque + PD per motor |
| `lumpedComputedTorque` | lumped | computed torque over all six motors |

The last two are built from `lumpedPosition` by `simscape/buildLumpedTorqueModels.m`.

## Needs

MATLAB (written in R2026a), Simulink, Simscape Multibody, and the Signal Processing, Navigation, Statistics and Phased
Array toolboxes. Symbolic Math is only for the `derive*` scripts. `startup.m` also calls the MATLAB MCP Server toolbox.
