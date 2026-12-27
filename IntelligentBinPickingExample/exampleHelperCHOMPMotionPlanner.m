function [optimpickconfig, timePoints] = exampleHelperCHOMPMotionPlanner(targetEnv, ...
    binLength, binWidth, binHeight, binCenterPosition, binRotation, ...
    numObstacles, obstaclePose, configs, GripperType, objYaw)
%exampleHelperCHOMPMotionPlanner Implementation of CHOMP motion planner for MEX
%
%   This function is for internal use only and may be removed in a future release
%
%   Inputs:
%      targetEnv:    Target environment enum (cast to uint8):
%                    - TargetEnvs.Gazebo(0): Gazebo simulation
%                    - TargetEnvs.URSim(1): URSim simulation
%                    - TargetEnvs.Hardware(2): Hardware platform
%                    - TargetEnvs.Sim3d(3): Unreal Engine 3D simulation
%      binLength     Length of the bin (m)
%      binWidth      Width of the bin (m)
%      binHeight     Height of the bin (m)
%      binCenterPosition   XYZ-position of the bin center (m)
%      binRotation         Euler XYZ Orientation of the bin (rad)
%      numObstacles        Number of obstacles (parts) in the bin
%      obstaclePose        Pose of each part as a numObstacles x 4 matrix.
%                          Each pose is given as a 4-vector consisting of
%                          the xyz position (m) and the orientation of the
%                          object (rad). Since the planner is configured
%                          for cluttered but flat scenarios, this is
%                          sufficient.
%      configs             Matrix of input Mx6 input configurations (m)
%      GripperType         Gripper type, indicated as GripperTypeEnum
%      objYaw              Yaw of the object (rad)
%
%   Outputs:
%      optimpickconfig     Optimized path configurations
%      timePoints          Time points corresponding to each configuration
%
% Commands for MEXing this function
% bl = coder.typeof(1);
% bw = coder.typeof(1);
% bh = coder.typeof(1);
% bcp = coder.typeof([1, 1,2]);
% br = coder.typeof(1);
% no = coder.typeof(1);
% tf = coder.typeof(uint8(1));
% cnfgs = coder.typeof(1, [3,6], [1 0]);
% obs = coder.typeof(1, [20, 4], [1, 0]);
% objYaw = coder.typeof(1);
% GripperType = coder.typeof(uint8(1));
% codegen exampleHelperCHOMPMotionPlanner.m -args {tf, bl, bw, bh, bcp, br, no, obs, cnfgs, GripperType, objYaw}
%#codegen

%   Copyright 2024-2025 The MathWorks, Inc.

% Define constants for better readability
SPHERES_PER_UNIT_LENGTH = 22;
SPHERE_RADIUS = 1/SPHERES_PER_UNIT_LENGTH;
MAX_SPHERES = 500;
COLLISION_COST_WEIGHT = 12;
SMOOTHNESS_COST_WEIGHT = 1e-5;
LEARNING_RATE = 5;
UNREAL_ENGINE_TIME_STEP = 0.10;  % Smaller time step for Unreal Engine for smoother motion
STANDARD_TIME_STEP = 0.25;       % Standard time step for other platforms
DEFAULT_END_TIME = 2;            % Default end time for trajectory

% Create a collision environment for the motion planner
env = exampleHelperGenerateCollisionEnvironmentInPlanner(targetEnv, binLength, binWidth, binHeight, binCenterPosition, binRotation, numObstacles, obstaclePose);

% Spherical approximation of the collision environment
sphobstacles = zeros(4, MAX_SPHERES);
coder.varsize('sphobstacles', [4, MAX_SPHERES], [0 1]);
startIdx = 1;
for k = 1:length(env)
    sph = exampleHelperApproximateCollisionBoxSpheresBinPicking(env{k}, SPHERE_RADIUS);
    sphobstacles(:, startIdx:startIdx+size(sph,2)-1) = sph;
    startIdx = startIdx + 1;
end

% Create persistent variables for the rigidBodyTree and 2 CHOMP planners
persistent robot chompPlace chompPick

if isempty(robot)
    % RBT model of UR5e
    rbt = importrobot("universalUR5e.urdf", 'DataFormat', 'row', 'MaxNumBodies', 24);

    % Add gripper
    robot = exampleHelperAddGripper(rbt, GripperType);

    % Modify the transform between the base and the first body for hardware
    if targetEnv == TargetEnvs.Hardware || targetEnv == TargetEnvs.URSim
        tformZYX = eul2tform([0 0 0]);
        setFixedTransform(robot.getBody('base_link_inertia').Joint, tformZYX);
    end
end

if isempty(chompPick)
    chompPick = manipulatorCHOMP(robot);
    chompPick.SphericalObstacles = sphobstacles;
    chompPick.CollisionOptions.CollisionCostWeight = COLLISION_COST_WEIGHT;
    chompPick.SmoothnessOptions.SmoothnessCostWeight = SMOOTHNESS_COST_WEIGHT;
    chompPick.SolverOptions.LearningRate = LEARNING_RATE;
end

if isempty(chompPlace)
    % For the "place" action, add the object to the end of the RBT for
    % collision checking
    robot = exampleHelperAttachPartAtEndEffector(robot, objYaw);

    chompPlace = manipulatorCHOMP(robot);
    chompPlace.SphericalObstacles = sphobstacles;
    chompPlace.CollisionOptions.CollisionCostWeight = COLLISION_COST_WEIGHT;
    chompPlace.SmoothnessOptions.SmoothnessCostWeight = SMOOTHNESS_COST_WEIGHT;
    chompPlace.SolverOptions.LearningRate = LEARNING_RATE;
end

% Select appropriate time step based on target platform
if targetEnv == TargetEnvs.Sim3d
    timeStep = UNREAL_ENGINE_TIME_STEP;
else
    timeStep = STANDARD_TIME_STEP;
end

% Determine if this is a place or pick operation based on config count
if size(configs, 1) == 3
    % Start, intermediate, and end configurations
    initialTimePoints = [0, 1, DEFAULT_END_TIME];

    % Call optimize to get optimized trajectory and time samples
    [optimpickconfig, timePoints] = optimize(chompPlace, configs, initialTimePoints, timeStep, ...
        InitialTrajectoryFit="minjerkpolytraj");
else
    % For pick operation (2 configurations)
    initialTimePoints = [0, DEFAULT_END_TIME];

    % Call optimize to get optimized trajectory and time samples
    [optimpickconfig, timePoints] = optimize(chompPick, configs, initialTimePoints, timeStep, ...
        InitialTrajectoryFit="minjerkpolytraj");
end
end

% LocalWords:  targetEnv TargetEnvs XYZ xyz configs optimpickconfig Xing bw bh bcp cnfgs
% LocalWords:  sphobstacles RBT urdf minjerkpolytraj
