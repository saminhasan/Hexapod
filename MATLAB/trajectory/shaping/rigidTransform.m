function [moved, centerOffset] = rigidTransform(trajectory, rAB, center)
    % moves a motion from body point A to point B on the same rigid body; angles pass through, so
    % rigidTransform(moved, -rAB, false) plus centerOffset gives the original back
    %   trajectory      [t x y z Rx Ry Rz] of A (s, m, rad)
    %   rAB             B from A, A's body axes (m)
    %   center          subtract the mean position (default true)
    %   moved           [t x y z Rx Ry Rz] of B
    %   centerOffset    1 x 3 mean position taken off (m)
    if nargin < 3 || isempty(center), center = true; end
    moved = trajectory;
    moved(:,2:4) = trajectory(:,2:4) + reshape(pagemtimes(xyzRotation(trajectory(:,5:7)), rAB(:)), 3, []).';
    centerOffset = zeros(1, 3);
    if center
        centerOffset = mean(moved(:,2:4), 1);
        moved(:,2:4) = moved(:,2:4) - centerOffset;
    end
end
