function coeff_aligned = alignSecondAxisHelper(ptCloud, coeff, center)
% alignSecondAxisHelper  Ensures the second axis of coeff aligns with the major direction of a point cloud.
%
%   coeff_aligned = alignSecondAxisHelper(ptCloud, coeff, center)
%
%   Shifts and rotates the point cloud, then checks which Y direction (second axis)
%   contains more variance. Flips Y and Z in coeff if needed to align with the
%   principal spread direction.
%
% This function is for internal use only and maybe removed in the future.

%   Copyright 2025 The MathWorks, Inc.

% Center the point cloud at the origin
ptCloud_aligned = pctransform(ptCloud, rigid3d(eye(3), -center));
% Apply the rotation matrix
ptCloud_aligned = pctransform(ptCloud_aligned, rigid3d(coeff, [0 0 0]));

% Get Y-coordinates
points_y = ptCloud_aligned.Location(:, 2);
posy = points_y > 0;

% Compute moments on positive and negative Y sides
moments_pos = sum(points_y(posy) .^ 2);
moments_neg = sum(points_y(~posy) .^ 2);

% Prepare a flipped rotation (flip Y and Z axes)
coeff_rot = coeff;
coeff_rot(:, 2) = -coeff(:, 2);
coeff_rot(:, 3) = -coeff(:, 3);

% Select the orientation with greater positive Y moment
if (moments_pos > moments_neg)
    coeff_aligned = coeff;
else
    coeff_aligned = coeff_rot;
end
end