% runDynamicsCheck.m: inverse dynamics (Newton-Euler and Lagrange) against the Simscape torques of cadPosition,
% cadVelocityPD and lumpedPosition, each with its own body model. The loops change the motion, so inverse dynamics
% also runs on what each sim's platform actually did (its logged world-frame rates). Torques crank side, N m.
% Leaves results and summary in the workspace; files go to output/results/dynamicsCheck/
clc; close all; clear all; %#ok<CLALL>
here = fileparts(mfilename('fullpath'));
run(fullfile(here, '..', '..', 'startup.m'));
source = 'running';
cycles = 30;
runSims = true;     % false: inverse dynamics only, much faster

robot = hexapodRobot();
bodies = bodyModels(robot);
ref = referenceTrajectory(robot, source, cycles);
velocityPD = velocityPDSetup();
outDir = fullfile(here, '..', '..', 'output', 'results', 'dynamicsCheck');
if ~isfolder(outDir), mkdir(outDir); end
models = ["cadPosition", "cadVelocityPD", "lumpedPosition"];
modelBody = [1 1 2];                                   % bodies: cad, lumped

results = struct();
summary = table();
for i = 1:numel(models)
    body = bodies(modelBody(i));
    res.command = inverseDynamics(robot, body, ref.t, ref.x);
    res.commandLagrange = inverseDynamicsLagrange(robot, body, ref.t, ref.x);
    methodDiff = max(abs(res.commandLagrange.tau - res.command.tau), [], 'all');
    fprintf('%s (%s body): requested-motion peak %.3f N m, Lagrange - Newton-Euler %.2g N m\n', models(i), body.name, ...
        max(abs(res.command.tau), [], 'all'), methodDiff);
    if runSims
        in = Simulink.SimulationInput(models(i)).setVariable('robot', robot).setVariable('ref', ref) ...
            .setVariable('velocityPD', velocityPD);
        tic; out = sim(in); seconds = toc;
        simRun = readSimulation(out, robot);
        res.simTime = simRun.motor.t;
        res.simTau = simRun.motor.tau;
        P = simRun.platform;
        [tp, keep] = unique(P.t, 'stable');
        on = @(v) interp1(tp, v(keep,:), ref.t, 'linear');
        actual = interp1(tp, P.x(keep,:), ref.t, 'pchip');
        kin = struct('linearVelocity', on(P.v), 'linearAcceleration', on(P.a), 'angularVelocity', on(P.w), ...
            'angularAcceleration', on(P.alpha));
        res.achieved = inverseDynamics(robot, body, ref.t, actual, kin);
        res.achievedLagrange = inverseDynamicsLagrange(robot, body, ref.t, actual, kin);
        [ts, keep] = unique(res.simTime, 'stable');
        simOnRef = interp1(ts, res.simTau(keep,:), ref.t, 'linear');
        err = res.achieved.tau - simOnRef;
        nrmse = 100*rms(err)./max(rms(simOnRef), eps);
        methodDiff = max(methodDiff, max(abs(res.achievedLagrange.tau - res.achieved.tau), [], 'all'));
        summary = [summary; table(models(i), string(body.name), max(abs(res.simTau), [], 'all'), ...
            max(abs(res.command.tau), [], 'all'), max(abs(res.achieved.tau), [], 'all'), mean(nrmse), methodDiff, ...
            seconds, 'VariableNames', {'Model', 'Body', 'SimPeakNm', 'RequestedPeakNm', 'AchievedPeakNm', ...
            'MeanMotorNRMSEPercent', 'MethodDifferenceNm', 'SimSeconds'})]; %#ok<AGROW>
        fprintf('   Simscape peak %.3f, achieved-motion peak %.3f N m, mean motor NRMSE %.2f%%\n', ...
            max(abs(res.simTau), [], 'all'), max(abs(res.achieved.tau), [], 'all'), mean(nrmse));
    end
    results.(models(i)) = res;
    exportgraphics(plotDynamicsCheck(char(models(i)), res), fullfile(outDir, models(i) + ".png"), 'Resolution', 140);
    clear res
end
disp(summary);
save(fullfile(outDir, 'results.mat'), 'results', 'summary', 'bodies', 'ref');
if ~isempty(summary), writetable(summary, fullfile(outDir, 'summary.csv')); end
