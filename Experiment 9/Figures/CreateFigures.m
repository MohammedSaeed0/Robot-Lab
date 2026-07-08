%% Task 1
% Extract data
S = load("task1.mat");
task1 = S.task1;
Q_task1  = task1.Q;
Qd_task1 = task1.Qd;
beta_b_act_task1 = task1.beta_b_act;
beta_b_task1     = task1.beta_b;
time_task1       = task1.Time;

% --- Plot Q vs Qd for each joint ---
fig1 = figure('Name','Joint Tracking: Actual vs Desired');
for j = 1:3
    subplot(3,1,j);
    plot(time_task1, Qd_task1(:,j), 'b--', 'LineWidth', 1.5); hold on;
    plot(time_task1, Q_task1(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(sprintf('$q_%d$ [rad]', j), 'Interpreter', 'latex');
    legend({'Desired', 'Actual'}, 'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('Joint %d: Actual vs Desired Position', j), 'Interpreter', 'latex');
    grid on;
end

% Save figure as PNG in the same directory as this script
exportgraphics(fig1, 'task1_tracking.png', 'Resolution', 300);

% --- Base parameter comparison (actual vs estimated) ---
abs_err_beta = abs(beta_b_act_task1 - beta_b_task1);

fprintf('\n--- Base Parameter Comparison ---\n');
disp(table((1:length(beta_b_task1))', beta_b_act_task1, beta_b_task1, abs_err_beta, ...
    'VariableNames', {'Param_Index','Actual','Estimated','AbsError'}));