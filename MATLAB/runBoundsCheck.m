% runBoundsCheck.m: can the hexapod run this trajectory?
% source motion -> reference -> limits -> export (only if every limit passes) -> simulation, with its speed and torque
% against the limits, its motion against the reference and, for a motion from an IMU, the manikin's IMU against the person's.
% Every step runs every time; the only choices are the four below
clc; close all; clear all; %#ok<CLALL>
startup
source = 'running';     % designed: sine, running, steps, motorSteps
                        % recorded: a file name in input/, e.g. 'exemplar_BNBY_34C_walk_128spm'
cycles = 30;            % designed motions only
piece = [];             % recorded only: [start stop] s to play, [] all of it. The firmware holds 23.8 s,
                        % and a whole recording takes minutes to simulate
model = 'cadPosition';  % cadPosition: vets a new trajectory (CAD body, cranks follow qRef)
                        % cadVelocityPD: the hexapod's velocity loop on the identified drive
                        % lumpedPosition, lumpedTorquePD, lumpedComputedTorque: theory checks (lumped body, ideal)

robot = hexapodRobot();
ref = referenceTrajectory(robot, source, cycles, piece);
plotReferenceStages(ref);
plotMotorAngles(ref.t, ref.q);

bounds = boundsCheck(robot, ref);
if bounds.pass, exportReference(ref, bounds);                   % output/references/: its qRef goes to the firmware
else, fprintf('NOT EXPORTED: %s breaks a limit, see the table above\n', source); end
assert(all(ref.reachable), 'runBoundsCheck:Reach', ['nothing to simulate: the legs can''t reach part of %s, ' ...
    'workspaceViolations shows where'], source);

velocityPD = velocityPDSetup();                                 % read by cadVelocityPD
torquePD = torquePDSetup(robot, ref, 2*pi*15, 1);               % read by lumpedTorquePD
computedTorque = computedTorqueSetup(robot, ref, 2*pi*15, 1);   % read by lumpedComputedTorque

simulated = readSimulation(sim(model), robot);
plotPlatformInfo(simulated, ref, robot);
plotMotorInfo(simulated, ref, robot);
if ~isempty(ref.imu)
    L = compareImu(simulated.imu, ref);
    fig = plotImuComparison(L, sprintf('%s | manikin IMU in %s vs the person''s | simulation lags %.1f ms', source, model, 1000*L.offset), ...
        {'person', 'manikin (simulation)'});
    fig.Visible = 'on';
end
