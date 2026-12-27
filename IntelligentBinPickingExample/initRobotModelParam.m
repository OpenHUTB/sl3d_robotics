%initRobotModelParam Initialize robot model parameters for IBP system
% This script initializes and sets the correct parameters for the Intelligent Bin
% Picking (IBP) model based on the target environment and gripper type.

%   Copyright 2025 The MathWorks, Inc.

%% Check for the environment variables
% Default configuration constants
DEFAULT_IP_ADDRESS = '192.168.1.10';

% Set default target environment
if ~exist('targetEnv', 'var')
    targetEnv = TargetEnvs.Sim3d;
    initSim3DRobotModelParam; % Required for the first time
end

% Set the Gripper Type
if ~exist('gripperType', 'var')
    gripperType = GripperTypeEnum.Vacuum;
end

% Set the UR Controller IP
if ~exist('ipAddress', 'var')
    ipAddress = DEFAULT_IP_ADDRESS;
end

fprintf('**************************************************************\n');
fprintf(['>>>> Setting Parameters <<<<\n', ...
    '  TargetEnv        : %s\n', ...
    '  GripperType      : %s\n\n'], ...
    char(targetEnv), char(gripperType));
fprintf('**************************************************************\n');

%% Update the required parameters
%If only one initial detection needs to be performed, set to true
isSingleDetection = true;

% Motion planning parameters
homePosition = getHomePosition(targetEnv);
retractHomePosition = homePosition;

% EE translation and trajectory
if targetEnv == TargetEnvs.URSim || targetEnv == TargetEnvs.Sim3d
    TargetEETranslation = [0, 0, 0.015];
    downSampleForTrajectoryWaypoints = 20;
end

%Robot Specification
robotInitialBaseTranslation = [0 0 0.625001]*[1 0 0; 0 -1 0; 0 0 1];
robotInitialBaseRotation = [0 0 0]*[1 0 0; 0 -1 0; 0 0 -1];
graspRegionTranslation = [0.014 0.014 0.0230];

% Place position on IK failure
IKFailurePlaceConfigGZ = [0.7950 -0.5093 0.2500 -1.3115 -1.5708 0];
IKFailurePlaceConfig = IKFailurePlaceConfigGZ;

% Set max acceleration and velocity limits for motion planning with hardware
maxqd = pi/1.3; %rad / s
maxqdd = deg2rad(180); % rad / s2
vellimits = repmat([-maxqd; maxqd], 1, 6);
accellimits = repmat([-maxqdd; maxqdd], 1, 6);

% Position threshold for IK
poseThr = 1e-3;

% Bin dimensions and position
[binLength, binWidth, binHeight, binCenterPosition, binRotation] = getBinParameters(targetEnv);

% Pose detection parameters
poseDetectionParams = getPoseDetectionParameters(targetEnv);
if ~isempty(poseDetectionParams)
    maxDepth = poseDetectionParams.maxDepth;
    maxBinDistance = poseDetectionParams.maxBinDistance;
    binOrientation = poseDetectionParams.binOrientation;
    targetAreaMask = poseDetectionParams.targetAreaMask;
    maxObjectDetection = poseDetectionParams.maxObjectDetection;
    predictionConfidenceScore = poseDetectionParams.predictionConfidenceScore;
end

% PVC object dimensions (approximate)
% This will be used for the collision creation
motionParam = getPartDimensions(targetEnv);

% Transformation matrix: From camera to the world reference frame
[rotationFromRobotToCam, posDepthCam] = getCameraTransformation(targetEnv);

%% Load gen 3 parameters (joint limits, numJoints)
fprintf('Loading Robot Model and Parameters...')

rbt = loadrobot('universalUR5e', 'DataFormat', 'row');
ur5e = exampleHelperAddGripper(rbt, gripperType);
% Post processing to flip the rbt to match the actual HW
if targetEnv == TargetEnvs.Hardware || targetEnv == TargetEnvs.URSim
    tformZYX = eul2tform([0 0 0]);
    setFixedTransform(ur5e.getBody('base_link_inertia').Joint, tformZYX);
end
homePoseCartesian = getTransform(ur5e, homePosition, ur5e.BodyNames{end});
robotParams = loadRobotParameters();
fprintf('OK\n');

%% Define max errors for motion planner tasks
fprintf('Loading Planner Tasks Maximum Errors...\n');
% Maximum errors allowed for SE3 Tasks
posTargetError = 0.01;
disp("posTargetError: " + posTargetError);

%% Define component sample times
fprintf('Loading Model Simulation Parameters...');
TaskPlannerSampleTime = getTaskPlannerSampleTime(targetEnv);
RigidBodyTreeVisualizerSampleTime = 0.1;

%% Load all communication buses
LoadBuses();

%% Helper Functions
function homePos = getHomePosition(targetEnv)
% Returns home position based on target environment
if targetEnv == TargetEnvs.URSim || targetEnv == TargetEnvs.Hardware
    homePos = deg2rad([165 -126 113 -80 -91 76]);
elseif targetEnv == TargetEnvs.Sim3d
    homePos = deg2rad([-15 -126 113 -80 -91 76]);
end
end


function [binLength, binWidth, binHeight, binCenterPosition, binRotation] = getBinParameters(targetEnv)
% Returns bin parameters based on target environment
if targetEnv == TargetEnvs.Hardware
    binLength = 0.31; % Along X axis
    binWidth = 0.5; % Along Y axis
    binHeight = 0.11;
    binCenterPosition = [0.46 0 -0.035];
    binRotation = 0;
elseif targetEnv == TargetEnvs.Sim3d || targetEnv == TargetEnvs.URSim
    binLength = 1.6*0.24; % Along X axis
    binWidth = 1.42*0.4; % Along Y axis
    binHeight = 0.03;
    binCenterPosition = [0.48 0 0.55];
    binRotation = 0;
end
end

function params = getPoseDetectionParameters(targetEnv)
% Returns pose detection parameters based on target environment
params = struct();

if targetEnv == TargetEnvs.URSim || targetEnv == TargetEnvs.Sim3d
    params.maxDepth = 1.12;
    params.maxBinDistance = 0.6;
    params.binOrientation = [0, 0, -1];
    params.targetAreaMask = [[264, 101]; [1015, 101]; [1015, 612]; [264, 612]];
    params.maxObjectDetection = 8;
    params.predictionConfidenceScore = 0.85;
else
    % For Hardware or other environments where these aren't used
    params = [];
end
end

function motionParam = getPartDimensions(targetEnv)
% Returns part dimensions based on target environment
motionParam = struct();
if targetEnv == TargetEnvs.Hardware
    motionParam.partheight = 0.0508;
    motionParam.partWidth = 0.0508;
    motionParam.partLength = 0.1016;
elseif targetEnv == TargetEnvs.Sim3d || targetEnv == TargetEnvs.URSim
    motionParam.partheight = 0.03;
    motionParam.partWidth = 0.0708;
    motionParam.partLength = 0.07;
end
end

function [rotation, position] = getCameraTransformation(targetEnv)
% Returns camera transformation based on target environment
if targetEnv == TargetEnvs.Hardware
    rotation = [0.0155  0.9989 -0.0447;
        0.9997 -0.0147  0.0176;
        0.0169 -0.0450 -0.9988];
    position = [0.5747 -0.0372 0.63];
elseif targetEnv == TargetEnvs.Sim3d || targetEnv == TargetEnvs.URSim
    rotation = [0 0 1; 0 1 0; -1 0 0];
    position = [0.48, 0, 1.15];
end
end

function sampleTime = getTaskPlannerSampleTime(targetEnv)
% Returns task planner sample time based on target environment
if targetEnv == TargetEnvs.Hardware || targetEnv == TargetEnvs.URSim
    sampleTime = 0.1;
elseif targetEnv == TargetEnvs.Sim3d
    sampleTime = 0.0500;
end
end

% LocalWords:  IBP targetEnv ip Env EE IK rbt
