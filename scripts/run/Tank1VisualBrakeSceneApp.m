classdef Tank1VisualBrakeSceneApp < handle
    %TANK1VISUALBRAKESCENEAPP UI for visual belt braking scenarios.
    % 中文说明：交付用 Panel App，负责编辑场景参数、Apply、Run 和打开当前主模型。

    properties (Access = private)
        UIFigure matlab.ui.Figure
        Grid matlab.ui.container.GridLayout
        PresetDropDown matlab.ui.control.DropDown
        ApplyButton matlab.ui.control.Button
        RunButton matlab.ui.control.Button
        OpenButton matlab.ui.control.Button
        StatusLabel matlab.ui.control.Label
        Fields struct = struct()
        ModelName string = "tank1_visual_belt_contact_work"
        PresetNames string = [ ...
            "Brake_HighMu_Flat"
            "Brake_LowMu_Flat"
            "Brake_SplitMu"
            "Brake_Uphill"
            "Brake_Downhill"
            "Brake_Docking_Road"
            "Diff_Brake_Turn"]
        PresetLabels string = [ ...
            "Brake_HighMu_Flat（高附着平路制动）"
            "Brake_LowMu_Flat（低附着平路制动）"
            "Brake_SplitMu（对开路面分路附着制动）"
            "Brake_Uphill（上坡制动）"
            "Brake_Downhill（下坡制动）"
            "Brake_Docking_Road（对接路面制动）"
            "Diff_Brake_Turn（差速制动转向）"]
    end

    methods (Access = public)
        function app = Tank1VisualBrakeSceneApp(varargin)
            p = inputParser;
            addParameter(p, 'ModelName', app.ModelName, @(x) ischar(x) || (isstring(x) && isscalar(x)));
            addParameter(p, 'Scene', app.PresetNames(1), @(x) ischar(x) || (isstring(x) && isscalar(x)));
            parse(p, varargin{:});

            app.ModelName = string(p.Results.ModelName);
            createComponents(app);
            app.PresetDropDown.Value = char(p.Results.Scene);
            loadPreset(app, app.PresetDropDown.Value);

            if nargout == 0
                clear app
            end
        end

        function delete(app)
            if ~isempty(app.UIFigure) && isvalid(app.UIFigure)
                delete(app.UIFigure);
            end
        end
    end

    methods (Access = private)
        function createComponents(app)
            app.UIFigure = uifigure( ...
                'Name', 'tank1 Visual Brake Scene', ...
                'Position', [100 100 700 820]);

            app.Grid = uigridlayout(app.UIFigure, [4 1]);
            app.Grid.RowHeight = {'fit', '1x', 'fit', 'fit'};
            app.Grid.ColumnWidth = {'1x'};
            app.Grid.Padding = [12 12 12 12];
            app.Grid.RowSpacing = 8;

            presetGrid = uigridlayout(app.Grid, [1 2]);
            presetGrid.Layout.Row = 1;
            presetGrid.ColumnWidth = {'fit', '1x'};
            uilabel(presetGrid, 'Text', 'Scene');
            app.PresetDropDown = uidropdown(presetGrid, ...
                'Items', cellstr(app.PresetLabels), ...
                'ItemsData', cellstr(app.PresetNames), ...
                'ValueChangedFcn', @(src, ~) loadPreset(app, src.Value));
            app.PresetDropDown.Layout.Column = 2;

            fieldsGrid = uigridlayout(app.Grid, [17 2]);
            fieldsGrid.Layout.Row = 2;
            fieldsGrid.ColumnWidth = {'1x', 120};
            fieldsGrid.RowHeight = repmat({'fit'}, 1, 17);
            fieldsGrid.RowSpacing = 4;

            addNumericField(app, fieldsGrid, 1, 'surface_mu_left', 'Surface mu left（左侧路面附着系数）');
            addNumericField(app, fieldsGrid, 2, 'surface_mu_right', 'Surface mu right（右侧路面附着系数）');
            addNumericField(app, fieldsGrid, 3, 'longitudinal_grade_deg', 'Longitudinal grade deg（纵向坡度，度）');
            addNumericField(app, fieldsGrid, 4, 'lateral_grade_deg', 'Lateral grade deg（横向坡度，度）');
            addNumericField(app, fieldsGrid, 5, 'brake_level', 'Brake level（制动强度，0到1）');
            addNumericField(app, fieldsGrid, 6, 'brake_start_time_s', 'Brake start time s（制动开始介入时间，秒）');
            addNumericField(app, fieldsGrid, 7, 'throttle_level', 'Throttle level（油门强度，0到1）');
            addNumericField(app, fieldsGrid, 8, 'steer_level', 'Steer / diff level（转向/差速指令，-1到1）');
            addNumericField(app, fieldsGrid, 9, 'diff_brake_bias', 'Diff brake bias（左右差速制动偏置，-1到1）');
            addNumericField(app, fieldsGrid, 10, 'road_step_height_m', 'Road step height m（对接台阶高度，米）');
            addNumericField(app, fieldsGrid, 11, 'joint_bump_height_m', 'Joint bump height m（接缝凸起高度，米）');
            addNumericField(app, fieldsGrid, 12, 'base_rough_amp_m', 'Base roughness amp m（基础不平度幅值，米）');
            addNumericField(app, fieldsGrid, 13, 'stop_time_s', 'Stop time s（仿真停止时间，秒）');
            addNumericField(app, fieldsGrid, 14, 'max_drive_torque_n_m', 'Max drive torque N*m（单侧最大驱动扭矩，牛米）');
            addNumericField(app, fieldsGrid, 15, 'max_brake_torque_n_m', 'Max brake torque N*m（单侧最大制动扭矩，牛米）');
            addNumericField(app, fieldsGrid, 16, 'initial_speed_mps', 'Initial speed m/s（RL初始车速，米每秒）');
            addNumericField(app, fieldsGrid, 17, 'rl_sample_time_s', 'RL sample time s（RL采样时间，秒）');

            buttonGrid = uigridlayout(app.Grid, [1 3]);
            buttonGrid.Layout.Row = 3;
            buttonGrid.ColumnWidth = {'1x', '1x', '1x'};
            app.ApplyButton = uibutton(buttonGrid, ...
                'Text', 'Apply', ...
                'ButtonPushedFcn', @(~, ~) applyScene(app, false));
            app.RunButton = uibutton(buttonGrid, ...
                'Text', 'Run', ...
                'ButtonPushedFcn', @(~, ~) applyScene(app, true));
            app.OpenButton = uibutton(buttonGrid, ...
                'Text', 'Open Model', ...
                'ButtonPushedFcn', @(~, ~) openModel(app));

            app.StatusLabel = uilabel(app.Grid, ...
                'Text', 'Ready', ...
                'WordWrap', 'on');
            app.StatusLabel.Layout.Row = 4;
        end

        function addNumericField(app, parent, row, fieldName, labelText)
            label = uilabel(parent, 'Text', labelText);
            label.Layout.Row = row;
            label.Layout.Column = 1;

            field = uieditfield(parent, 'numeric');
            field.Layout.Row = row;
            field.Layout.Column = 2;
            app.Fields.(fieldName) = field;
        end

        function loadPreset(app, sceneName)
            scene = make_tank1_visual_brake_scene(sceneName);
            app.Fields.surface_mu_left.Value = scene.surface_mu_left;
            app.Fields.surface_mu_right.Value = scene.surface_mu_right;
            app.Fields.longitudinal_grade_deg.Value = scene.grade_longitudinal_deg;
            app.Fields.lateral_grade_deg.Value = scene.grade_lateral_deg;
            app.Fields.brake_level.Value = scene.target_brake_level;
            app.Fields.brake_start_time_s.Value = scene.brake_start_time_s;
            app.Fields.throttle_level.Value = scene.target_throttle_level;
            app.Fields.steer_level.Value = scene.target_steer_level;
            app.Fields.diff_brake_bias.Value = scene.diff_brake_bias;
            app.Fields.road_step_height_m.Value = scene.dock_step_height_m;
            app.Fields.joint_bump_height_m.Value = scene.joint_bump_height_m;
            app.Fields.base_rough_amp_m.Value = scene.base_rough_amp_m;
            app.Fields.stop_time_s.Value = scene.t_stop;
            app.Fields.max_drive_torque_n_m.Value = scene.max_side_drive_torque_n_m;
            app.Fields.max_brake_torque_n_m.Value = scene.max_side_brake_torque_n_m;
            app.Fields.initial_speed_mps.Value = scene.initial_speed_mps;
            app.Fields.rl_sample_time_s.Value = scene.rl_sample_time_s;
            app.StatusLabel.Text = sprintf('Loaded %s', scene.name);
        end

        function applyScene(app, runAfterApply)
            args = buildApplyArgs(app);
            try
                if runAfterApply
                    simOut = run_tank1_visual_belt_contact_work(args{:}); %#ok<NASGU>
                    app.StatusLabel.Text = sprintf('Ran %s', app.PresetDropDown.Value);
                else
                    state = apply_tank1_visual_brake_scene(args{:});
                    set_param(char(state.modelName), 'SimulationCommand', 'update');
                    road = evalin('base', 'tank1Visual.road');
                    contactZ = road.surface_z_m(:);
                    contactRange = max(contactZ) - min(contactZ);
                    app.StatusLabel.Text = sprintf( ...
                        'Applied %s | road %s | grade %.1f deg | RoadSurface 3D height range %.2f m', ...
                        app.PresetDropDown.Value, ...
                        char(string(road.terrain_style)), ...
                        app.Fields.longitudinal_grade_deg.Value, ...
                        contactRange);
                end
            catch ME
                app.StatusLabel.Text = sprintf('Error: %s', ME.message);
                uialert(app.UIFigure, ME.message, 'tank1 Visual Brake Scene');
            end
        end

        function args = buildApplyArgs(app)
            args = { ...
                'ModelName', app.ModelName, ...
                'Scene', string(app.PresetDropDown.Value), ...
                'OpenModel', true, ...
                'SurfaceMuLeft', app.Fields.surface_mu_left.Value, ...
                'SurfaceMuRight', app.Fields.surface_mu_right.Value, ...
                'LongitudinalGradeDeg', app.Fields.longitudinal_grade_deg.Value, ...
                'LateralGradeDeg', app.Fields.lateral_grade_deg.Value, ...
                'BrakeLevel', app.Fields.brake_level.Value, ...
                'BrakeStartTime', app.Fields.brake_start_time_s.Value, ...
                'ThrottleLevel', app.Fields.throttle_level.Value, ...
                'SteerLevel', app.Fields.steer_level.Value, ...
                'DiffBrakeBias', app.Fields.diff_brake_bias.Value, ...
                'RoadStepHeightM', app.Fields.road_step_height_m.Value, ...
                'JointBumpHeightM', app.Fields.joint_bump_height_m.Value, ...
                'BaseRoughAmpM', app.Fields.base_rough_amp_m.Value, ...
                'StopTime', app.Fields.stop_time_s.Value, ...
                'MaxDriveTorqueNm', app.Fields.max_drive_torque_n_m.Value, ...
                'MaxBrakeTorqueNm', app.Fields.max_brake_torque_n_m.Value, ...
                'InitialSpeedMps', app.Fields.initial_speed_mps.Value, ...
                'RLSampleTime', app.Fields.rl_sample_time_s.Value};
        end

        function openModel(app)
            try
                modelPath = currentProjectModelPath(app);
                modelName = char(app.ModelName);
                if bdIsLoaded(modelName)
                    loadedPath = get_param(modelName, 'FileName');
                    if sameFile(app, loadedPath, modelPath)
                        if strcmp(get_param(modelName, 'Dirty'), 'off')
                            close_system(modelName, 0);
                            load_system(modelPath);
                        end
                    else
                        if strcmp(get_param(modelName, 'Dirty'), 'on')
                            error('tank1:LoadedModelPathMismatch', ...
                                ['A dirty model named %s is already loaded from a different path:\n%s\n', ...
                                'The project model is:\n%s\n', ...
                                'Save or close the loaded model before opening this project model.'], ...
                                modelName, loadedPath, modelPath);
                        end
                        close_system(modelName, 0);
                        load_system(modelPath);
                    end
                else
                    load_system(modelPath);
                end
                open_system(modelName);
                app.StatusLabel.Text = sprintf('Opened %s', modelName);
            catch ME
                app.StatusLabel.Text = sprintf('Error: %s', ME.message);
                uialert(app.UIFigure, ME.message, 'tank1 Visual Brake Scene');
            end
        end

        function modelPath = currentProjectModelPath(app)
            scriptDir = fileparts(mfilename('fullpath'));
            projectDir = fileparts(fileparts(scriptDir));
            addpath(fullfile(projectDir, 'project'));
            paths = tank1_add_project_paths(projectDir);
            modelPath = fullfile(paths.models.main, [char(app.ModelName) '.slx']);
            if exist(modelPath, 'file') == 0
                error('tank1:MissingModel', 'Model not found: %s', modelPath);
            end
        end

        function tf = sameFile(~, pathA, pathB)
            try
                fileA = char(java.io.File(pathA).getCanonicalPath());
                fileB = char(java.io.File(pathB).getCanonicalPath());
                tf = strcmpi(fileA, fileB);
            catch
                tf = strcmpi(char(pathA), char(pathB));
            end
        end
    end
end
