function tuning = tank1_apply_contact_tuning(modelName, scene)
%TANK1_APPLY_CONTACT_TUNING Apply contact-only support tuning to model workspace.
% 中文说明：把场景中的接触刚度、阻尼和车体高度参数写入模型工作区。
%
% This does not re-enable root support. It only adjusts contact parameters
% and the initial body/contact datum used by the running gear.

if nargin < 1 || isempty(modelName)
    modelName = bdroot;
end
if nargin < 2 || isempty(scene)
    scene = struct();
end

tuning = local_default_tuning(scene);
tuning = local_merge_base_override(tuning);

if ~bdIsLoaded(modelName)
    return;
end

mw = get_param(char(modelName), 'ModelWorkspace');

try
    roller = getVariable(mw, 'tank1Roller2');
    roller = local_apply_roller_tuning(roller, tuning);
    assignin(mw, 'tank1Roller2', roller);
catch
end

try
    nativeTrack = getVariable(mw, 'tank1NativeTrack');
    nativeTrack = local_apply_native_track_tuning(nativeTrack, tuning);
    assignin(mw, 'tank1NativeTrack', nativeTrack);
catch
end

assignin('base', 'tank1ContactTuningLast', tuning);
end

function tuning = local_default_tuning(scene)
% Imported frames make the 6DOF Py coordinate the contact vertical datum.
% The *_z_m scene name is accepted as a z-up user-facing alias.
tuning = struct( ...
    'body_vertical_equilibrium_y_m', local_first_scene_scalar(scene, ...
        {'contact_body_vertical_equilibrium_y_m', 'contact_body_vertical_equilibrium_z_m'}, NaN), ...
    'normal_stiffness', local_scene_scalar(scene, 'contact_normal_stiffness', NaN), ...
    'normal_damping', local_scene_scalar(scene, 'contact_normal_damping', NaN), ...
    'normal_transition_region_width', local_scene_scalar(scene, 'contact_normal_transition_region_width', NaN));
end

function value = local_first_scene_scalar(scene, fieldNames, defaultValue)
value = defaultValue;
for idx = 1:numel(fieldNames)
    candidate = local_scene_scalar(scene, fieldNames{idx}, NaN);
    if isfinite(candidate)
        value = candidate;
        return;
    end
end
end

function value = local_scene_scalar(scene, fieldName, defaultValue)
if isstruct(scene) && isfield(scene, fieldName)
    value = double(scene.(fieldName));
else
    value = defaultValue;
end
if ~isscalar(value) || ~isfinite(value)
    value = defaultValue;
end
end

function tuning = local_merge_base_override(tuning)
overrideName = 'tank1ContactTuningOverride';
if evalin('base', sprintf('exist(''%s'', ''var'')', overrideName)) ~= 1
    return;
end

override = evalin('base', overrideName);
if ~isstruct(override)
    warning('tank1:InvalidContactTuningOverride', ...
        'Ignoring %s because it is not a struct.', overrideName);
    return;
end

fields = fieldnames(tuning);
for idx = 1:numel(fields)
    fieldName = fields{idx};
    if isfield(override, fieldName)
        value = double(override.(fieldName));
        if isscalar(value) && isfinite(value)
            tuning.(fieldName) = value;
        end
    end
end
end

function roller = local_apply_roller_tuning(roller, tuning)
if ~isfield(roller, 'contact')
    return;
end
if isfinite(tuning.normal_stiffness)
    roller.contact.normalStiffness = max(1.0, tuning.normal_stiffness);
end
if isfinite(tuning.normal_damping)
    roller.contact.normalDamping = max(0.0, tuning.normal_damping);
end
if isfinite(tuning.normal_transition_region_width)
    roller.contact.normalTransitionRegionWidth = max(1.0e-7, tuning.normal_transition_region_width);
end
end

function nativeTrack = local_apply_native_track_tuning(nativeTrack, tuning)
if ~isfield(nativeTrack, 'mount')
    return;
end
if isfinite(tuning.body_vertical_equilibrium_y_m)
    nativeTrack.mount.bodyVerticalEquilibriumY_m = tuning.body_vertical_equilibrium_y_m;
    nativeTrack.mount.bodyVerticalEquilibriumNote = ...
        'Overridden by tank1_apply_contact_tuning for contact-only 6DOF support bring-up.';
end
end
