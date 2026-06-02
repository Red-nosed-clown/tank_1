function agent = tank1_create_td3_agent(tank1Visual, varargin)
%TANK1_CREATE_TD3_AGENT Create a TD3 agent for left/right brake torque.
% 中文说明：创建左右制动扭矩 TD3 智能体及其观测/动作规格。
p = inputParser;
addParameter(p, 'SampleTime', NaN, @(x) isnumeric(x) && isscalar(x));
addParameter(p, 'NumHiddenUnit', 128, @(x) isnumeric(x) && isscalar(x) && x > 0);
parse(p, varargin{:});
opts = p.Results;

if nargin < 1 || isempty(tank1Visual)
    if evalin('base', 'exist(''tank1Visual'', ''var'')') ~= 1
        tank1_visual_belt_contact_work_init;
    end
    tank1Visual = evalin('base', 'tank1Visual');
end

[obsInfo, actInfo] = tank1_rl_specs(tank1Visual);
initOpts = rlAgentInitializationOptions(NumHiddenUnit=opts.NumHiddenUnit);
agentOpts = rlTD3AgentOptions;
if isfinite(opts.SampleTime)
    agentOpts.SampleTime = opts.SampleTime;
else
    agentOpts.SampleTime = tank1Visual.rl.sample_time_s;
end
agentOpts.ExperienceBufferLength = 2e5;
agentOpts.MiniBatchSize = 128;
agentOpts.DiscountFactor = 0.995;
agentOpts.TargetSmoothFactor = 5e-3;
agentOpts.PolicyUpdateFrequency = 2;

agent = rlTD3Agent(obsInfo, actInfo, initOpts, agentOpts);
end
