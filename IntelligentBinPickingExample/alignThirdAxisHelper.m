function coeff_aligned = alignThirdAxisHelper(ptCloud, coeff, center)
% alignThirdAxisHelper  Ensures the third axis of coeff aligns with the major Z direction of a point cloud.
%
%   coeff_aligned = alignThirdAxisHelper(ptCloud, coeff, center)
%
%   Shifts and rotates the point cloud, then checks which Z direction (third axis)
%   contains more variance. Flips X and Z in coeff if needed to align with the
%   principal spread direction.
%
% This function is for internal use only and maybe removed in the future.
%

%   Copyright 2025 The MathWorks, Inc.

% Center the point cloud at the origin
ptCloud_aligned = pctransform(ptCloud, rigid3d(eye(3), -center));
% Apply the rotation matrix
ptCloud_aligned = pctransform(ptCloud_aligned, rigid3d(coeff, [0 0 0]));

% Get Z-coordinates
points_z = ptCloud_aligned.Location(:, 3);
posz = points_z > 0;

% Compute moments on positive and negative Z sides
moments_pos = sum(points_z(posz) .^ 2);
moments_neg = sum(points_z(~posz) .^ 2);

% Prepare a flipped rotation (flip X and Z axes)
coeff_rot = coeff;
coeff_rot(:, 1) = -coeff(:, 1);
coeff_rot(:, 3) = -coeff(:, 3);

% Select the orientation with greater positive Z moment
if (moments_pos > moments_neg)
    coeff_aligned = coeff;
else
    coeff_aligned = coeff_rot;
end
end
