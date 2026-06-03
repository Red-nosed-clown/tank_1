function tank1_refresh_rl_agent_block(varargin)
%TANK1_REFRESH_RL_AGENT_BLOCK Rebuild the TD3Agent block after interface changes.
% 中文说明：当观测维度变化后，重建 RL Agent 块以清除内部缓存的旧接口。

p = inputParser;
addParameter(p, 'SaveModel', true, @(x) islogical(x) || isnumeric(x));
parse(p, varargin{:});

projectDir = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(projectDir, 'project'));
paths = tank1_add_project_paths(projectDir);

model = 'tank1_visual_belt_contact_work';
modelPath = fullfile(paths.models.main, [model '.slx']);
load_system(modelPath);
load_system('rllib');

rlBlock = local_find_rl_block(model);
agentBlock = [rlBlock '/TD3Agent'];
if getSimulinkBlockHandle(agentBlock) >= 0
    delete_block(agentBlock);
end
add_block('rllib/RL Agent', agentBlock, ...
    'Agent', 'tank1TD3Agent', ...
    'TreatAsDirectFeedthrough', 'off', ...
    'Position', [470 190 610 285]);

local_connect_replace([rlBlock '/ObservationRewardDone'], 1, agentBlock, 1);
local_connect_replace([rlBlock '/ObservationRewardDone'], 2, agentBlock, 2);
local_connect_replace([rlBlock '/ObservationRewardDone'], 3, agentBlock, 3);
local_connect_replace(agentBlock, 1, [rlBlock '/ActionLimit'], 1);

if logical(p.Results.SaveModel)
    save_system(model);
end
end

function rlBlock = local_find_rl_block(model)
candidates = { ...
    [model '/DriveAndComman/RLBrakeController'], ...
    [model '/DriveAndCommand/RLBrakeController'], ...
    [model '/RLBrakeController']};
for idx = 1:numel(candidates)
    if getSimulinkBlockHandle(candidates{idx}) >= 0
        rlBlock = candidates{idx};
        return;
    end
end
error('tank1:MissingRLBrakeController', 'RLBrakeController was not found in %s.', model);
end

function local_connect_replace(srcBlock, srcPort, dstBlock, dstPort)
dstHandles = get_param(dstBlock, 'PortHandles');
oldLine = get_param(dstHandles.Inport(dstPort), 'Line');
if oldLine > 0
    delete_line(oldLine);
end
srcHandles = get_param(srcBlock, 'PortHandles');
add_line(get_param(dstBlock, 'Parent'), srcHandles.Outport(srcPort), dstHandles.Inport(dstPort), 'autorouting', 'on');
end
