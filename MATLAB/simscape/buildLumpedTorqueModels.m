% buildLumpedTorqueModels.m: makes lumpedTorquePD.slx and lumpedComputedTorque.slx from lumpedPosition.slx, all in
% this folder (lumpedPosition is not touched; rerun after editing it). Both are ideal like lumpedPosition: continuous, true angle and
% speed, no delay, no torque limit. References come from cubic-spline lookups (linear ones kink every 1 ms row)
%   lumpedTorquePD          each servo on its own: tau = tauFF + Kp*(qRef - q) + Kd*(qdRef - qd)    (torquePD)
%   lumpedComputedTorque    one central block: x = forward kinematics of the six angles, then computedTorqueLaw
%                           (M couples all six joints)                                              (computedTorque)
% Servo3-6 warn about an unconnected line: a stray line already in lumpedPosition, delete it there by hand once
folder = fileparts(mfilename('fullpath'));
bdclose('all');

% feedforward + PD per servo
mdl = 'lumpedTorquePD';
copyfile(fullfile(folder, 'lumpedPosition.slx'), fullfile(folder, [mdl '.slx']), 'f');
load_system(fullfile(folder, [mdl '.slx']));
for k = 1:6
    s = sprintf('%s/Servo%d', mdl, k);
    [cv, qName, qdName, p] = torqueServo(s, k, 'tauFF', sprintf('torquePD.tauFF(:,%d)', k));
    add_block('simulink/Math Operations/Sum', [s '/eq'], 'Inputs', '+-', 'Position', p + [120 0 90 0]);
    add_block('simulink/Math Operations/Sum', [s '/eqd'], 'Inputs', '+-', 'Position', p + [120 60 90 60]);
    add_block('simulink/Math Operations/Gain', [s '/Kp'], 'Gain', sprintf('torquePD.Kp(%d)', k), 'Position', p + [180 0 160 0]);
    add_block('simulink/Math Operations/Gain', [s '/Kd'], 'Gain', sprintf('torquePD.Kd(%d)', k), 'Position', p + [180 60 160 60]);
    add_block('simulink/Math Operations/Sum', [s '/tau'], 'Inputs', '+++', 'Position', p + [260 20 230 100]);
    add_line(s, 'qRef/1', 'eq/1', 'autorouting', 'on');
    add_line(s, [qName '/1'], 'eq/2', 'autorouting', 'on');
    add_line(s, 'qdRef/1', 'eqd/1', 'autorouting', 'on');
    add_line(s, [qdName '/1'], 'eqd/2', 'autorouting', 'on');
    add_line(s, 'eq/1', 'Kp/1', 'autorouting', 'on');
    add_line(s, 'eqd/1', 'Kd/1', 'autorouting', 'on');
    add_line(s, 'Kp/1', 'tau/1', 'autorouting', 'on');
    add_line(s, 'Kd/1', 'tau/2', 'autorouting', 'on');
    add_line(s, 'tauFF/1', 'tau/3', 'autorouting', 'on');
    add_line(s, 'tau/1', [cv '/1'], 'autorouting', 'on');
end
save_system(mdl);
close_system(mdl);
fprintf('built %s\n', fullfile(folder, [mdl '.slx']));

% full computed torque: torque in from the central block, state and references out to it
mdl = 'lumpedComputedTorque';
copyfile(fullfile(folder, 'lumpedPosition.slx'), fullfile(folder, [mdl '.slx']), 'f');
load_system(fullfile(folder, [mdl '.slx']));
for k = 1:6
    s = sprintf('%s/Servo%d', mdl, k);
    [cv, qName, qdName, p] = torqueServo(s, k, 'qddRef', sprintf('ref.qdd(:,%d)', k));
    add_block('simulink/Sources/In1', [s '/tau'], 'Position', p + [120 -60 90 -60]);
    add_line(s, 'tau/1', [cv '/1'], 'autorouting', 'on');
    add_block('simulink/Signal Routing/Mux', [s '/state Mux'], 'Inputs', '5', 'Position', [560 130 565 230]);
    add_block('simulink/Sinks/Out1', [s '/state'], 'Position', [600 170 630 190]);   % [q qd qRef qdRef qddRef]
    add_line(s, [qName '/1'], 'state Mux/1', 'autorouting', 'on');
    add_line(s, [qdName '/1'], 'state Mux/2', 'autorouting', 'on');
    add_line(s, 'qRef/1', 'state Mux/3', 'autorouting', 'on');
    add_line(s, 'qdRef/1', 'state Mux/4', 'autorouting', 'on');
    add_line(s, 'qddRef/1', 'state Mux/5', 'autorouting', 'on');
    add_line(s, 'state Mux/1', 'state/1', 'autorouting', 'on');
end
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/Computed Torque'], 'Position', [140 520 260 580]);
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', [mdl '/Computed Torque']);
chart.Script = strjoin({
    'function tau = control(t, s, computedTorque)'
    '% pose from forward kinematics started at the commanded pose for t (always close: no memory, the block stays'
    '% continuous), then computed torque'
    'S = reshape(s, 5, 6); % rows q qd qRef qdRef qddRef, one column per motor'
    'i = min(max(floor(t/computedTorque.dt) + 1, 1), size(computedTorque.xRef, 1));'
    'x = forwardKinematicsStep(computedTorque.dyn.geom, S(1,:).'', computedTorque.xRef(i,:).'');'
    'tau = computedTorqueLaw(computedTorque.dyn, x, S(1,:).'', S(2,:).'', S(3,:).'', S(4,:).'', S(5,:).'', computedTorque.wn, computedTorque.zeta);'
    }, newline);
chart.find('-isa', 'Stateflow.Data', 'Name', 'computedTorque').Scope = 'Parameter';
add_block('simulink/Signal Routing/Mux', [mdl '/states'], 'Inputs', '6', 'Position', [60 500 65 600]);
add_block('simulink/Signal Routing/Demux', [mdl '/Demux'], 'Outputs', '6', 'Position', [320 500 325 600]);
add_line(mdl, 'Clock/1', 'Computed Torque/1', 'autorouting', 'on');
add_line(mdl, 'states/1', 'Computed Torque/2', 'autorouting', 'on');
add_line(mdl, 'Computed Torque/1', 'Demux/1', 'autorouting', 'on');
for k = 1:6
    add_line(mdl, sprintf('Servo%d/2', k), sprintf('states/%d', k), 'autorouting', 'on');
    add_line(mdl, sprintf('Demux/%d', k), sprintf('Servo%d/2', k), 'autorouting', 'on');
end
save_system(mdl);
close_system(mdl);
fprintf('built %s\n', fullfile(folder, [mdl '.slx']));

function [cv, qName, qdName, p] = torqueServo(s, k, extraName, extraTable)
    % switches servo subsystem s (motor k) from angle driven to torque driven and leaves three reference lookups on
    % ref.t, all the same cubic spline: qRef (the old angle lookup), qdRef (ref.qd) and extraName (extraTable).
    % Returns the converter name, the sensed angle/speed block names and qRef's position
    r = [s '/Revolute Joint1'];
    cv = find_system(s, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^Simulink-PS Converter');
    cv = get_param(cv{1}, 'Name');
    pc = get_param([s '/Mux'], 'PortConnectivity');
    qName = get_param(pc(1).SrcBlock, 'Name');
    qdName = get_param(pc(2).SrcBlock, 'Name');
    % torque in, motion out; torque sensing stays on, so motorData slot 4 is the applied torque
    set_param(r, 'TorqueActuationMode', 'InputTorque', 'MotionActuationMode', 'ComputedMotion');
    set_param([s '/' cv], 'FilteringAndDerivatives', 'zero', 'Unit', 'N*m');
    ph = get_param([s '/' cv], 'PortHandles'); pr = get_param(r, 'PortHandles');
    if get_param(pr.LConn(2), 'Line') < 0           % the mode switch drops the physical line to the actuation port
        add_line(s, ph.RConn(1), pr.LConn(2), 'autorouting', 'on');
    end
    delete_line(s, '1-D Lookup Table/1', [cv '/1']);
    set_param([s '/1-D Lookup Table'], 'Name', 'qRef');
    p = get_param([s '/qRef'], 'Position');
    add_block([s '/qRef'], [s '/qdRef'], 'Table', sprintf('ref.qd(:,%d)', k), 'Position', p + [0 60 0 60]);
    add_block([s '/qRef'], [s '/' extraName], 'Table', extraTable, 'Position', p + [0 120 0 120]);
    add_line(s, 'time/1', 'qdRef/1', 'autorouting', 'on');
    add_line(s, 'time/1', [extraName '/1'], 'autorouting', 'on');
end
