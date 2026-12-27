classdef (StrictDefaults) PerceptionAndLocalization < matlab.System
    % PerceptionAndLocalizationSO Calculate object pose from image and
    % point cloud data
    %

    %   Copyright 2023-2025 The MathWorks, Inc.

    % Public, tunable properties
    properties
        %PlaneThickness Plane thickness
        PlaneThickness = 0.01;

        %normalvector Normal Vector
        normalvector = [0 0 1];

        %maxPlaneTilt Max Plane Tilt
        maxPlaneTilt = 2;%degs

        %gridDownsample Grid down sample
        gridDownsample = 1e-3

        %posDepthCam Position of depth camera [x, y, z] in meters
        % x: 0.55m (0.53+0.02) forward from robot base
        % y: 0.02m to the right from robot base
        % z: 0.575m (1.2-0.625) up from robot base
        posDepthCam = [0.53+0.02 0.02 1.2-0.625];

        %rotationFromRobotToCam Rotation of camera from robot base
        rotationFromRobotToCam = eul2rotm([pi/2, pi, 0],"ZYZ");

        %maxVisionObjects Maximum objects to detect
        maxVisionObjects = 15

        %colorThreshold Color Threshold
        colorThreshold = 100; %The color threshold for removing the plane from the point cloud data.
    end

    % Public, non-tunable properties
    properties (Nontunable)
        % Canonical model of the objects
        models =   containers.Map;
        % Canonical model of the objects
        modelPartial =   containers.Map;
    end

    % Private properties for constants that shouldn't be exposed
    properties (Access = private, Constant)
        % Maximum number of trials for plane fitting algorithm
        maxPlaneFitTrials = 3000;

        % Z-axis adjustment for object pose (in meters)
        zAxisAdjustment = -0.015;

        % Number of columns in object pose matrix:
        % [x, y, z, orientation, objectTypeID]
        poseMatrixColumns = 5;

        % Degrees in half circle - used for angle normalization
        halfCircleDegrees = 180;

        % Success status code
        statusSuccess = int32(1);

        % Failure status code
        statusFailure = int32(-1);
    end

    methods
        % Constructor
        function obj = PerceptionAndLocalization(varargin)
            % Do nothing.
        end
    end

    methods (Access = protected)
        %% Common functions
        function [status, numObjects, objectPose] = stepImpl(obj,ptCloudXYZ, rgbImage, bboxes,label)
            %Obtain pose of objects to pick using PCA on point cloud
            if ~isempty(bboxes)
                ptCloud = pointCloud(ptCloudXYZ);

                %Fit plane and remove the plane
                [~, ~, nonPlaneIdx] = pcfitplane(ptCloud, obj.PlaneThickness, "MaxNumTrials", obj.maxPlaneFitTrials);
                colorMeetIdx = rgbImage > obj.colorThreshold;
                colorMeetIdx = colorMeetIdx(:, :, 1) & colorMeetIdx(:, :, 2) & colorMeetIdx(:, :, 3);

                col_nonPlaneIdx = intersect(find(colorMeetIdx), nonPlaneIdx);
                [m, n, ~] = size(rgbImage);
                nonPlaneMask = false(m*n, 1);
                nonPlaneMask(col_nonPlaneIdx) = true;

                [xyz,~,ptCloudParameterVector] = findObjectPoses(ptCloud,rgbImage, bboxes,label,obj.models,obj.modelPartial,obj.gridDownsample, nonPlaneMask);

                numObjects = uint32(size(bboxes, 1));
                % Initialize pose matrix with columns: [x, y, z, orientation, objectTypeID]
                partGT = zeros(numObjects, obj.poseMatrixColumns);

                thetaNew = zeros(numObjects,1);
                if ~isempty(ptCloudParameterVector)
                    for idx = 1:numObjects
                        U = ptCloudParameterVector{idx}.UVW(:,1);
                        V = ptCloudParameterVector{idx}.UVW(:,2);
                        W = ptCloudParameterVector{idx}.UVW(:,3);
                        majorAxis = [U(1), V(1), W(1)];
                        majorAxis = (obj.rotationFromRobotToCam*majorAxis')';
                        %This calculates the angle between the positive y axis ([ 0 1 0]) and the major axis of the object in an anti-clockwise direction
                        thetaNew(idx) = atan2d(dot([0 0 1],cross([  0 1 0],majorAxis)),dot([ 0 1 0],majorAxis));
                        % If angle is negative, add 180 degrees to normalize to [0, 360] range
                        if (thetaNew(idx)<0)
                            thetaNew(idx) = obj.halfCircleDegrees + thetaNew(idx);
                        end
                    end

                    % Initialize pose matrix for all possible objects
                    partGT = zeros(obj.maxVisionObjects, obj.poseMatrixColumns);
                    for i=1:length(ptCloudParameterVector)
                        % Transform object position from camera to robot base frame
                        partGT(i,1:3) = obj.rotationFromRobotToCam*xyz(i,:)' + obj.posDepthCam';
                        % Store orientation angle
                        partGT(i,4) = thetaNew(i);
                        % Apply Z-axis adjustment to account for object height/gripper offset
                        partGT(i,3) = partGT(i,3) + obj.zAxisAdjustment;
                        % Store object type ID
                        partGT(i,5) = double(ObjectTypesID(ptCloudParameterVector{i}.class));
                    end
                end

                if numObjects < obj.maxVisionObjects
                    status = obj.statusSuccess;

                    % Fill detected objects info
                    objectPose = partGT;
                else
                    status = obj.statusFailure;
                    numObjects = uint32(0);
                    % Empty pose matrix with columns: [x, y, z, orientation, objectTypeID]
                    objectPose = zeros(1, obj.poseMatrixColumns);
                end
            else
                status = obj.statusFailure;
                numObjects = uint32(0);
                % Empty pose matrix for all possible objects
                objectPose = zeros(obj.maxVisionObjects, obj.poseMatrixColumns);
            end
        end

        %% Backup/restore functions
        function s = saveObjectImpl(obj)
            % Set properties in structure s to values in object obj

            % Set public properties and states
            s = saveObjectImpl@matlab.System(obj);

            % Set private and protected properties
            %s.myproperty = obj.myproperty;
        end

        function loadObjectImpl(obj,s,wasLocked)
            % Set properties in object obj to values in structure s

            % Set private and protected properties
            % obj.myproperty = s.myproperty;

            % Set public properties and states
            loadObjectImpl@matlab.System(obj,s,wasLocked);
        end

        %% Simulink functions
        function ds = getDiscreteStateImpl(~)
            % Return structure of properties with DiscreteState attribute
            ds = struct([]);
        end

        function flag = isInputSizeMutableImpl(~,index)
            % Return false if input size cannot change
            % between calls to the System object
            if index == 3 || index == 4
                flag = true;
            else
                flag = false;
            end
        end

        function [out1, out2, out3] = getOutputSizeImpl(obj)
            % Return size for each output port
            out1 = [1 1];
            out2 = [1 1];
            out3 = [obj.maxVisionObjects, obj.poseMatrixColumns];
        end

        function [out1, out2, out3] = isOutputFixedSizeImpl(~)
            out1 = true;
            out2 = true;
            out3 = true;
        end

        function [out1, out2, out3] = getOutputDataTypeImpl(~)
            out1 = 'int32';
            out2 = 'uint32';
            out3 = 'double';
        end

        function [out1, out2, out3] = isOutputComplexImpl(~)
            out1 = false;
            out2 = false;
            out3 = false;
        end

        function icon = getIconImpl(~)
            % Define icon for System block
            icon = mfilename("class"); % Use class name
        end
    end

    methods (Static, Access = protected)
        %% Simulink customization functions
        function header = getHeaderImpl
            % Define header panel for System block dialog
            header = matlab.system.display.Header(mfilename("class"));
        end

        function group = getPropertyGroupsImpl
            % Define property section(s) for System block dialog
            group = matlab.system.display.Section(mfilename("class"));
        end
    end
end

% LocalWords:  normalvector degs ZYZ
