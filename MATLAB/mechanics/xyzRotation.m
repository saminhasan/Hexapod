function [R, E, Ea, Eb] = xyzRotation(a)
    % rotation from XYZ Euler angles, R = Rx(a1)*Ry(a2)*Rz(a3), same as eul2rotm(a, 'XYZ')
    %   a           N x 3 angles (rad), or one set as a 3-vector
    %   R           3 x 3 x N rotation, body -> world
    %   E           3 x 3 x N map from Euler rates to angular velocity (world axes)
    %   Ea, Eb      3 x 3 x N derivatives of E with respect to a1 and a2
    %#codegen
    A = reshape(a, [], 3);              % one set as a row, many as they are
    n = size(A, 1);
    ca = reshape(cos(A(:,1)), 1, 1, n); sa = reshape(sin(A(:,1)), 1, 1, n);
    cb = reshape(cos(A(:,2)), 1, 1, n); sb = reshape(sin(A(:,2)), 1, 1, n);
    cc = reshape(cos(A(:,3)), 1, 1, n); sc = reshape(sin(A(:,3)), 1, 1, n);
    o = zeros(1, 1, n); l = ones(1, 1, n);
    R = [cb.*cc,                -cb.*sc,                sb
         sa.*sb.*cc + ca.*sc,   -sa.*sb.*sc + ca.*cc,   -sa.*cb
         -ca.*sb.*cc + sa.*sc,  ca.*sb.*sc + sa.*cc,    ca.*cb];
    E = [l, o, sb; o, ca, -sa.*cb; o, sa, ca.*cb];
    Ea = [o, o, o; o, -sa, -ca.*cb; o, ca, -sa.*cb];
    Eb = [o, o, cb; o, o, sa.*sb; o, o, -ca.*sb];
end
