% initHardwareRobotModelParam  Initialize parameters for perception, motion planning, and integration.
%
% This function is for internal use only and may be removed in the future.
%
% This script contains parameters used in the project's perception, motion planning, and integration modules.
% It runs at project initialization. Modify these parameters if using a different setup.
%

%   Copyright 2025 The MathWorks, Inc.

%% Perception parameters
% YOLOv4 parameters
yoloScoreThr = 0.8;        % YOLO score threshold
gridDownsample = 0.001;    % Measured point downsample grid size
PlaneThickness = 0.015;
normalvector = [0 0 1];
maxPlaneTilt = 5;          % in degrees
colorTable = {             % color for visualization
    [0   114   189]
    [217    83    25]
    [237   177    32]
    [126    47   142]};

%% Define Canonical point cloud model of the objects
fprintf('Loading Object model point cloud...');

% Step 1: Load and process point cloud models
dir_list = dir(fullfile("*.ply"));
model_scale = 1.0;%model point cloud scale, if CAD is same as real, should be 1.0
models_set = cell(numel(dir_list), 1); %#ok<PREALL>

debug_view_flag = false; %if true, you can see the model cloud figure;
if debug_view_flag
    figure; %#ok<UNRCH>
    title("model");
    tiledlayout('flow');
end

% Step 2: Load model point clouds
models_set = loadModelPointClouds(dir_list, model_scale, colorTable, debug_view_flag);
model_keys = ["I", "X", "L", "T"];
models = containers.Map(model_keys, models_set);

% Step 3: Create partial point clouds
models_rot_forPartial = {[0, 0, 0],[0, 0, 0],[0, 0, 0],[0, 0, 0]};
models_rot = containers.Map(model_keys, models_rot_forPartial);
models_full = containers.Map();
for i = 1:length(model_keys)
    key = model_keys(i);
    models_full(key) = models(key);
end

% Step 4: Create partial point clouds
model_partial_set = createPartialPointClouds(models, model_keys, models_rot);

% Step 5: Perform PCA analysis
pca_set = performPCAAnalysis(model_partial_set, model_keys, debug_view_flag);

% Step 6: Create final model structures
model_partials = createFinalModelStructures(model_partial_set, pca_set, model_keys, models_rot_forPartial);
fprintf('OK\n');
collisionEnv = {};

%% Helper Functions
function models_set = loadModelPointClouds(dir_list, model_scale, colorTable, debug_view_flag)
% Load and process point cloud models from PLY files
models_set = cell(numel(dir_list), 1);

for counter = 1:numel(dir_list)
    f = dir_list(counter);
    filename = fullfile(f.folder, strcat(filesep, f.name));
    pc_temp = pcdownsample(pcread(filename), "gridAverage", 0.001);
    pc_temp = pointCloud(pc_temp.Location * model_scale);
    centroid = mean(pc_temp.Location);
    models_set{counter}.fullcloud = pointCloud(pc_temp.Location - centroid);
    models_set{counter}.centroid = centroid;
    models_set{counter}.color = colorTable{counter};

    if debug_view_flag
        nexttile;
        pcshow(models_set{counter}.fullcloud);
    end
end
end

function model_partial_set = createPartialPointClouds(models, model_keys, models_rot)
% Create partial point clouds from different viewpoints
counter = 1;
model_partial_set = cell(numel(model_keys), 1);
partial_downsample_size = 0.001;

for key = model_keys
    m_cloud = models(key).fullcloud;
    rots = models_rot(key);

    % make partial point cloud along z axis
    for i = 1:height(rots)
        aRot = rots(i, :);
        tform = eul2tform(aRot);
        m_partial = makePartialCloud(m_cloud, partial_downsample_size, tform);
        model_partial_set{counter, i} = m_partial;
    end
    counter = counter + 1;
end
end

function pca_set = performPCAAnalysis(model_partial_set, model_keys, debug_view_flag)
% Perform PCA analysis on partial point clouds
pca_set = cell(numel(model_keys), size(model_partial_set, 2));
count = 1;

if debug_view_flag
    figure;
    title("modelWithPCA");
    tiledlayout('flow');
end

for k = model_keys
    partials = model_partial_set(count, :);
    for j = 1:numel(partials)
        modelCloud = partials{j};
        if isempty(modelCloud)
            continue
        end
        if iscell(modelCloud)
            modelCloud = modelCloud{1};
        end
        [coeff, score, latent] = pca(modelCloud.Location);
        if (det(coeff) < 0)  % det = -1 means right-handed system, so transforms into left-handed system
            coeff(:, 2) = -coeff(:, 2);
        end

        center = mean(modelCloud.Location);
        coeff = alignSecondAxisHelper(modelCloud, coeff, center);
        coeff = alignThirdAxisHelper(modelCloud, coeff, center);
        [U,V,W] = makeUVWfromCoeff(coeff);

        % pca object save
        pca_struct.coeff = coeff;
        pca_struct.score = score;
        pca_struct.latent = latent;
        pca_struct.centroid = center;
        pca_set{count, j} = pca_struct;

        if debug_view_flag
            nexttile;
            pcshow(modelCloud,'VerticalAxisDir','Down', "MarkerSize", 18);view([0, -90]);
            hold on;
            quiver3(center(1), center(2), center(3), U(1), V(1), W(1), 'r');
            quiver3(center(1), center(2), center(3), U(2), V(2), W(2), 'g');
            quiver3(center(1), center(2), center(3), U(3), V(3), W(3), 'b');
            length_pca = sqrt(latent) * 1000;
            txt_title = [sprintf("%.1f ", length_pca(1)), sprintf("%.1f %d", length_pca(2),...
                round(100*length_pca(2)/length_pca(1))), sprintf("%.1f %d", length_pca(3),...
                round(100*length_pca(3)/length_pca(1)))];
            title(txt_title)
            hold off;
        end
    end
    count = count + 1;
end
end

function model_partials = createFinalModelStructures(model_partial_set, pca_set, model_keys, models_rot_forPartial)
% Create final model structures
model_struct_cell = cell(numel(model_keys), 1);

for i = 1:numel(model_keys)
    key = model_keys(i); %#ok<NASGU>

    clear model_struct;
    for j = 1:size(model_partial_set, 2)
        if isempty(model_partial_set{i, j})
            continue
        end
        model_struct(j).model = model_partial_set{i, j};
        model_struct(j).pca = pca_set{i, j};
        model_struct(j).rotZYX = models_rot_forPartial{i}(j, :);
    end
    model_struct_cell{i} = model_struct;
end

model_partials = containers.Map(model_keys, model_struct_cell);
end

function partialCloud = makePartialCloud(m, partial_downsample_size, tform)
% Create a partial point cloud from a specific viewpoint
arguments
    m pointCloud
    partial_downsample_size {mustBeNumeric}
    tform (4, 4) {mustBeNumeric} = eye(4, 4) %tform is tform * pts style, multiply from left
end
m = pctransform(m, rigid3d(tform')); %CVT style, multiply from right
[~, idx_z] = sort(m.Location(:, 3));
pt_sorted = m.Location(idx_z, :); % sort by z

center = mean(pt_sorted);
visible_flags = pt_sorted(:, 3) > center(3);

idx_nn = rangesearch(pt_sorted(:, 1:2), pt_sorted(:, 1:2), partial_downsample_size/4); %find neighbor by xy plane
%visible_flags = true(height(m.Location), 1);
for j = 1:numel(idx_nn)
    for k = 2:numel(idx_nn{j})
        p_n = pt_sorted(idx_nn{j}(k), :);
        if pt_sorted(j, 3) - p_n(3) > partial_downsample_size/4
            visible_flags(idx_nn{j}(k)) = false;
        end
    end
end
m_tr = pointCloud(pt_sorted(visible_flags, :));
m_partial = pctransform(m_tr, rigid3d(tform));
partialCloud = pcdownsample(m_partial, "gridAverage", partial_downsample_size);
end

% LocalWords:  YOL YOLOv YOLO pca tform pts CVT
