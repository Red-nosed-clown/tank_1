function tank1_rl_plot_report(results)
%TANK1_RL_PLOT_REPORT Plot compact strategy comparison charts.

if isempty(results)
    return;
end

strategy = string({results.Strategy}).';
scene = string({results.Scene}).';
stopDistance = arrayfun(@(r) r.Metrics.stopDistance_m, results).';
maxYaw = arrayfun(@(r) r.Metrics.maxYawRate_radps, results).';
maxLat = arrayfun(@(r) r.Metrics.maxLateralOffset_m, results).';
meanDecel = arrayfun(@(r) r.Metrics.meanDecel_mps2, results).';

tbl = table(scene, strategy, stopDistance, maxYaw, maxLat, meanDecel, ...
    'VariableNames', {'Scene','Strategy','StopDistance_m','MaxYawRate_radps','MaxLateralOffset_m','MeanDecel_mps2'});
assignin('base', 'tank1BrakeStrategyTable', tbl);
disp(tbl);

figure('Name', 'Tank1 Brake Strategy Comparison');
tiledlayout(2,2);
nexttile;
bar(categorical(strategy + "_" + scene), stopDistance);
ylabel('Stop distance (m)');
xtickangle(30);
nexttile;
bar(categorical(strategy + "_" + scene), maxYaw);
ylabel('Max yaw rate (rad/s)');
xtickangle(30);
nexttile;
bar(categorical(strategy + "_" + scene), maxLat);
ylabel('Max lateral offset (m)');
xtickangle(30);
nexttile;
bar(categorical(strategy + "_" + scene), meanDecel);
ylabel('Mean decel (m/s^2)');
xtickangle(30);
end
