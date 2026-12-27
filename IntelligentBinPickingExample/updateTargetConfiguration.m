%updateTargetConfiguration Initialize IBP model parameters and modules based on deployment target.
%
% This function is for internal use only and may be removed in the future.
%
% This script sets the appropriate parameters and subsystem models for the Intelligent Bin Picking (IBP) model,
% depending on the selected deployment environment (Sim3D, Hardware, or URSim). It ensures that the correct
% detection, planning, and deployment modules are configured for each target.
%

%   Copyright 2025 The MathWorks, Inc.

% Initialize the generic parameters for all the models.
initRobotModelParam;
% Perform required set param on the model based on targetEnv
if targetEnv == TargetEnvs.Sim3d
    % init Sim3D parameters
    initSim3DRobotModelParam;
    set_param('IntelligentBinPicking_Harness/Object Detector', 'ModelName', 'PosemaskRCNN_Detection_Module.slx');
    set_param('IntelligentBinPicking_Harness/Trajectory Planner', 'ModelName', 'CHOMP_Trajectory_Planner_Module.slx');
    set_param('IntelligentBinPicking_Harness/Deployment Target', 'ModelName', 'Simulink_3D_IBP_Target');
    disp("Parameters initialized for robot in Sim3d");
elseif targetEnv == TargetEnvs.Hardware
    initHardwareRobotModelParam;
    % init Cobot parameters for RTDE
    set_param('IntelligentBinPicking_Harness/Object Detector', 'ModelName', 'YoloV4_Detection_Module.slx');
    set_param('IntelligentBinPicking_Harness/Trajectory Planner', 'ModelName', 'CHOMP_Minjerk_Trajectory_Planner_Module.slx');
    set_param('IntelligentBinPicking_Harness/Deployment Target', 'ModelName', 'Simulink_3D_CobotHardware_IBP_Target.slx');
    disp("Parameters initialized for robot in Hardware");
elseif targetEnv == TargetEnvs.URSim
    initSim3DRobotModelParam;
    set_param('IntelligentBinPicking_Harness/Object Detector', 'ModelName', 'PosemaskRCNN_Detection_Module.slx');
    set_param('IntelligentBinPicking_Harness/Trajectory Planner', 'ModelName', 'CHOMP_Minjerk_Trajectory_Planner_Module.slx');
    set_param('IntelligentBinPicking_Harness/Deployment Target', 'ModelName', 'Simulink_3D_URSim_IBP_Target.slx');
    disp("Parameters initialized for robot in URSim");
end

% LocalWords:  IBP
