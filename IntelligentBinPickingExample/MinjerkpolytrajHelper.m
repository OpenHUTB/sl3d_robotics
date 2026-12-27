classdef (StrictDefaults) MinjerkpolytrajHelper < matlab.System
    %MinjerkpolytrajHelper Process and validate robot trajectory
    %   Processes and validates a trajectory for robot motion planning,
    %   resampling it to a fixed number of points.
    %

    %   Copyright 2025 The MathWorks, Inc.

    % Public, non-tunable properties
    properties (Nontunable)
        NumSamples = 10;
    end

    methods
        % Constructor
        function obj = MinjerkpolytrajHelper()
            % Support name-value pair arguments when constructing object
        end
    end

    methods (Access = protected)
        %% Common functions
        function setupImpl(~)
            % Perform one-time calculations, such as computing constants
        end

        function [status, numPoints, q, isValid] = stepImpl(obj, planPath, timePoints)
            % Initialize outputs
            status = int32(-1);
            numPoints = uint32(0);
            q = zeros(6, obj.NumSamples);
            isValid = int32(-1);

            % Determine the last index of non-zero elements in planPath
            lastIdx = find(any(planPath), 1, 'last');
            if ~isempty(lastIdx)
                % Extract the relevant part of the path
                path = planPath(:, 1:lastIdx);
                
                % Extract the relevant time points
                times = timePoints(1:lastIdx);
                
                % If we need to resample to match NumSamples
                if lastIdx ~= obj.NumSamples
                    % Create a new time vector for resampling
                    newTimes = linspace(times(1), times(end), obj.NumSamples);
                    
                    % Resample each joint trajectory using interp1
                    for i = 1:size(path, 1)
                        q(i, :) = interp1(times, path(i, :), newTimes, 'pchip');
                    end
                else
                    % If the number of points already matches, just use the path directly
                    q = path;
                end
                
                % Set status to indicate successful trajectory processing
                status = int32(1);
                numPoints = uint32(obj.NumSamples);
                
                % Check if the number of points exceeds the maximum allowed
                if numPoints > obj.NumSamples
                    disp('Planner::Number of points greater than maximum number of points supported by API');
                    disp(numPoints);
                    status = int32(-2);
                end
                
                % If status is valid, mark the trajectory as valid
                if status == 1
                    isValid = int32(1);
                end
            end
        end

        function flag = isInputSizeMutableImpl(~,~)
            % Return false if input size cannot change
            % between calls to the System object
            flag = false;
        end

        function [out1, out2, out3, out4] = getOutputSizeImpl(obj)
            % Return size for each output port
            out1 = [1 1];            % status
            out2 = [1 1];            % numPoints
            out3 = [6 obj.NumSamples]; % q
            out4 = [1 1];            % isValid
        end

        function [out1, out2, out3, out4] = getOutputDataTypeImpl(~)
            % Return data type for each output port
            out1 = 'int32';   % status
            out2 = 'uint32';  % numPoints
            out3 = 'double';  % q
            out4 = 'int32';   % isValid
        end

        function [out1, out2, out3, out4] = isOutputFixedSizeImpl(~)
            % Return fixed size status for each output port
            out1 = true;  % status
            out2 = true;  % numPoints
            out3 = true;  % q
            out4 = true;  % isValid
        end

        function [out1, out2, out3, out4] = isOutputComplexImpl(~)
            % Return complexity status for each output port
            out1 = false; % status
            out2 = false; % numPoints
            out3 = false; % q
            out4 = false; % isValid
        end

        function icon = getIconImpl(~)
            % Define icon for System block
            icon = mfilename("class"); % Use class name
            % icon = "My System"; % Example: text icon
            % icon = ["My","System"]; % Example: multi-line text icon
            % icon = matlab.system.display.Icon("myicon.jpg"); % Example: image file icon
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
