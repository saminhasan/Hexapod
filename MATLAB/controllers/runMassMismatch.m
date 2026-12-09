% runMassMismatch.m: lumpedTorquePD (feedforward + PD per motor) against lumpedComputedTorque (full computed torque)
% when the controller's mass model is wrong. The plant (lumped body) never changes; both controllers, gains included,
% are built from the same wrong body. Set casesToRun first for a subset (each sim takes minutes); results collect
% in output/results/massMismatch.mat, a rerun replaces its rows
if ~exist('casesToRun', 'var'), casesToRun = 1:5; end
run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup.m'));
robot = hexapodRobot();
ref = referenceTrajectory(robot, 'running', 30);
bodies = bodyModels(robot);
plant = bodies(2);
scaleTorso = @(b, s) setfield(setfield(b, 'torsoMass', s*b.torsoMass), 'torsoInertia', s*b.torsoInertia);
noRotor = @(b) setfield(b, 'reflectedInertia', 0*b.reflectedInertia);
cases = {
    'nominal',              plant
    'torso +30%',           scaleTorso(plant, 1.3)
    'torso -30%',           scaleTorso(plant, 0.7)
    'no rotor inertia',     noRotor(plant)
    'torso +30%, no rotor', noRotor(scaleTorso(plant, 1.3))
    };
file = fullfile(fileparts(mfilename('fullpath')), '..', 'output', 'results', 'massMismatch.mat');
if isfile(file), load(file, 'R'); else, R = table(); end
for c = casesToRun
    torquePD = torquePDSetup(robot, ref, 2*pi*15, 1, cases{c,2});
    computedTorque = computedTorqueSetup(robot, ref, 2*pi*15, 1, cases{c,2});
    for model = ["lumpedTorquePD", "lumpedComputedTorque"]
        in = Simulink.SimulationInput(model).setVariable('robot', robot).setVariable('ref', ref) ...
            .setVariable('torquePD', torquePD).setVariable('computedTorque', computedTorque);
        tic; simRun = readSimulation(sim(in), robot); seconds = toc;
        row = [table(string(cases{c,1}), model, 'VariableNames', {'case', 'model'}), trackingError(simRun, ref), ...
            table(seconds, 'VariableNames', {'sim_s'})];
        if ~isempty(R), R(R.case == row.case & R.model == row.model, :) = []; end
        R = [R; row]; %#ok<AGROW>
        fprintf('%-22s %-21s position rms [%s] mm  angle rms [%s] deg  motor rms %.3f deg  peak %.1f N m  (%.0f s)\n', ...
            cases{c,1}, model, sprintf('%.3f ', row.position_mm), sprintf('%.4f ', row.angle_deg), row.motor_deg, ...
            row.peak_Nm, seconds);
        save(file, 'R');
    end
end
disp(R);

function row = trackingError(simRun, ref)
    % rms error against the reference at the same instant (no delay taken out, lag counts): platform position (mm),
    % angle (deg), motor angle (deg), and the peak crank torque; the first and last 0.5 s are left out
    P = simRun.platform; M = simRun.motor;
    k = P.t > 0.5 & P.t < P.t(end) - 0.5;
    xr = interp1(ref.t, ref.x, P.t(k));
    position = 1000*rms(P.x(k,1:3) - xr(:,1:3));
    angle = rad2deg(rms(wrapToPi(P.x(k,4:6) - xr(:,4:6))));
    k = M.t > 0.5 & M.t < M.t(end) - 0.5;
    motor = rad2deg(M.q(k,:) - interp1(ref.t, ref.q, M.t(k)));
    row = table(position, angle, rms(motor(:)), max(abs(M.tau), [], 'all'), ...
        'VariableNames', {'position_mm', 'angle_deg', 'motor_deg', 'peak_Nm'});
end
