% runBoundsCheck.m: can the hexapod run this trajectory?
% source motion -> reference -> limits (stops here if any fails) -> qRef file -> simulation -> sim against reference.
% Every step runs every time; the only choices are the three below
clc; close all; clear all; %#ok<CLALL>
startup
source = 'running';     % designed: sine, running, camera, cameraRunningZ, steps, motorSteps
                        % recorded: 'ubc/<file>', 'lll1/<participant>/<trial>', 'lll2/<recording>',
                        % e.g. 'ubc/Aug28_10_run', 'lll1/KHLN_34D/Run', 'lll2/IMU_Lateral_Throw_34D'

source = lll2_IMU_Stairs_Down_34D
cycles = 30;            % designed motions only
model = 'cadPosition';  % cadPosition: vets a new trajectory (CAD body, cranks follow qRef)
                        % cadVelocityPD: the hexapod's velocity loop on the identified drive
                        % lumpedPosition, lumpedTorquePD, lumpedComputedTorque: theory checks (lumped body, ideal)

robot = hexapodRobot();
ref = referenceTrajectory(robot, source, cycles);
plotReferenceStages(ref);
plotMotorAngles(ref.t, ref.q);

bounds = boundsCheck(robot, ref);
assert(bounds.pass, 'runBoundsCheck:Limits', '%s asks for more than the hexapod can do, see the table above', source);

exportQRef(ref, bounds);                                        % output/qRef/: copy it to the firmware's Trajectories/

velocityPD = velocityPDSetup();                                 % read by cadVelocityPD
torquePD = torquePDSetup(robot, ref, 2*pi*15, 1);               % read by lumpedTorquePD
computedTorque = computedTorqueSetup(robot, ref, 2*pi*15, 1);   % read by lumpedComputedTorque

simulated = readSimulation(sim(model), robot);
plotPlatformInfo(simulated, ref, robot);
plotMotorInfo(simulated, ref, robot);
