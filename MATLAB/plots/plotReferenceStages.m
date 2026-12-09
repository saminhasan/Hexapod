function plotReferenceStages(ref)
    % what referenceTrajectory did: the source motion requested vs as played (platform motion mapped back), then the
    % platform motion, clock-warped and tapered, all on the source clock so only the taper is left to see
    %   ref     referenceTrajectory (the motor test has no source motion: platform only)
    if ~isempty(ref.body)
        played = rigidTransform([ref.t, ref.x], -ref.bodyToPlatform, false);
        played(:,2:4) = played(:,2:4) + ref.centerOffset;
        played(:,1) = ref.sourceTime;
        plotTrajectory({ref.body, played}, {'requested', 'as played'}, 'Source Motion');
    end
    plotTrajectory({ref.platform, [ref.sourceTime, ref.warped(:,2:7)], [ref.sourceTime, ref.x]}, ...
        {'platform', 'clock warped', 'tapered'}, 'Platform Motion');
end
