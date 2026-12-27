function env = exampleHelperGenerateCollisionEnvironmentInPlanner(targetEnv, binLength, binWidth, binHeight, binCenterPosition, binRotation, numObstacles, obstacles)
%This function is for internal use only and may be removed in the future.
% This helper function generates a collision environment array with
% the bin, parts and the camera

%   Copyright 2023-2025 The MathWorks, Inc.

% Constants for collision object dimensions
WALL_THICKNESS = 0.0010;    % Thickness of bin walls (m)
TABLE_THICKNESS = 0.05;     % Thickness of tables (m)
CAMERA_DIMENSIONS = [0.04, 0.1, 0.04]; % Camera dimensions [length, width, height] (m)
% Part dimensions based on target environment
PART_LENGTH_SIM3D = 0.0608;  % Part length for Sim3D environment (m)
PART_WIDTH_SIM3D = 0.0608;   % Part width for Sim3D environment (m)
PART_LENGTH_HW = 0.1016;  % Part length for other environments (m)
PART_WIDTH_HW = 0.0508;   % Part width for other environments (m)
PART_HEIGHT = 0.0508;        % Part height for all environments (m)


% Add CollisionBox face 1 (Thickness 0.001 assumed)
b1 = collisionBox(binLength, WALL_THICKNESS, binHeight);
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    b1.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    b1.Pose(1:3,4) = (binCenterPosition+[0 binWidth/2 0]+[0 0.001 0.16]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    b1.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]);
    b1.Pose(1:3,4) = binCenterPosition+[0 binWidth/2 0];
end

% Add CollisionBox face 2 (Thickness 0.001 assumed)
b2 = collisionBox(binLength, WALL_THICKNESS, binHeight);
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    b2.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    b2.Pose(1:3,4) = (binCenterPosition+[0 -binWidth/2 0]+[0 -0.001 0.16]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    b2.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]);
    b2.Pose(1:3,4) = binCenterPosition+[0 -binWidth/2 0];
end

% Add CollisionBox face 3 (Thickness 0.001 assumed)
b3 = collisionBox(WALL_THICKNESS, binWidth, binHeight);
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    b3.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    b3.Pose(1:3,4) = (binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[binLength/2;0;0])'+[0.003 0 0.16]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    b3.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]);
    b3.Pose(1:3,4) = binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[binLength/2;0;0])';
end

% Add CollisionBox face 4 (Thickness 0.001 assumed)
b4 = collisionBox(WALL_THICKNESS, binWidth, binHeight);
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    b4.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    b4.Pose(1:3,4) = (binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[-binLength/2;0;0])' +[-0.003 0 0.16]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    b4.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]);
    b4.Pose(1:3,4) = binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[-binLength/2;0;0])';
end

% Add CollisionBox face 5 (Thickness 0.001 assumed)
b5 = collisionBox(binLength, binWidth, WALL_THICKNESS);
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    b5.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    b5.Pose(1:3,4) = (binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[0;0;-binHeight/2])' +[0 0 0.015]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    b5.Pose(1:3,1:3) = eul2rotm([0 binRotation*pi/180 0]);
    b5.Pose(1:3,4) = binCenterPosition + (eul2rotm([0 binRotation*pi/180 0])*[0;0;-binHeight/2])';
end

% Add CollisionBox Place Table (Thickness 0.05 assumed)
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    table = collisionBox(0.78, 0.5, TABLE_THICKNESS);
    table.Pose(1:3,1:3) = eul2rotm([0 0 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    table.Pose(1:3,4) = ([0.15 0.68 0.523]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];

    table2 = collisionBox(0.78, 0.5, TABLE_THICKNESS);
    table2.Pose(1:3,1:3) = eul2rotm([0 0 0]*[-1 0 0; 0 -1 0; 0 0 1]);
    table2.Pose(1:3,4) = ([0.15 -0.68 0.523]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    table = collisionBox(0.5, 0.9, TABLE_THICKNESS);
    table.Pose(1:3,1:3) = eul2rotm([0 0 0]);
    table.Pose(1:3,4) = [0 0.9 -0.09];
    table2 = collisionBox(0, 0, 0);
end

% Add camera as a collision box
camera = collisionBox(CAMERA_DIMENSIONS(1), CAMERA_DIMENSIONS(2), CAMERA_DIMENSIONS(3));
if targetEnv == TargetEnvs.Sim3d
    % From Unreal to MATLAB coordinate, y,pitch and yaw signs get changed.
    camera.Pose(1:3,1:3) = eul2rotm([pi/2, pi/2, pi/2]*[-1 0 0; 0 -1 0; 0 0 1]);
    camera.Pose(1:3,4) = ([0.48, 0, 1.2]- [0 0 0.625001])*[1 0 0; 0 -1 0; 0 0 1];
else
    camera.Pose(1:3,1:3) = eul2rotm([0 0 0]);
    camera.Pose(1:3,4) = [0.54 0 0.61];
end

% Create the collision environment array based on target platform
if targetEnv == TargetEnvs.Sim3d
    env = {b1, b2, b3, b4, b5, table, table2, camera}; % Collision environment array for Unreal Engine
else
    env = {b1, b2, b3, b4, b5, table, camera}; % Collision environment array for other platforms
end

% Define Part dimensions (cuboid) based on target platform
% Define Part dimensions based on target platform
if targetEnv == TargetEnvs.Sim3d
    partLength = PART_LENGTH_SIM3D;
    partWidth = PART_WIDTH_SIM3D;
else
    partLength = PART_LENGTH_HW;
    partWidth = PART_WIDTH_HW;
end
partHeight = PART_HEIGHT;

% Create collision from given part ground truth of a box shape
% using collisionBox
for i = coder.unroll(1:20)
    if i <= numObstacles
        coder.inline('never');
        B = collisionBox(partLength, partWidth, partHeight);
        objPos = obstacles(i, 1:3);
        objYaw = obstacles(i, 4);
        B.Pose(1:3,4) = [objPos(1) objPos(2) (binCenterPosition(3) - (binHeight/2) + (partHeight/2) + 0.002)]';
        B.Pose(1:3,1:3) = eul2rotm([deg2rad(objYaw+90) 0 0]);
        env{end+1} = B;
    end
end
end
