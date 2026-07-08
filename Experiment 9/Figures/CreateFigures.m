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
exportgraphics(fig1, 'task1_tracking.png', 'Resolution', 600);

% --- Base parameter comparison (actual vs estimated) ---
abs_err_beta = abs(beta_b_act_task1 - beta_b_task1);

fprintf('\n--- Base Parameter Comparison ---\n');
disp(table((1:length(beta_b_task1))', beta_b_act_task1, beta_b_task1, abs_err_beta, ...
    'VariableNames', {'Param_Index','Actual','Estimated','AbsError'}));

%% Task 2
% Extract data
S = load("task2.mat");
task2 = S.task2;
time_t2       = task2.time;
r_1_t2        = task2.r_1;         % residual, case 1 (impulsive collision)
r_2_t2        = task2.r_2;         % residual, case 2 (constant force)
tau_ext_1_t2  = task2.tau_ext_1;   % true external torque, case 1
tau_ext_2_t2  = task2.tau_ext_2;   % true external torque, case 2

% --- Case 1: Gaussian pulse (simulated collision) ---
fig1 = figure('Name','Task 2 - Case 1: Impulsive Collision');
for j = 1:3
    subplot(3,1,j);
    plot(time_t2, tau_ext_1_t2(:,j), 'b--', 'LineWidth', 1.2); hold on;
    plot(time_t2, r_1_t2(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(sprintf('$\\tau_%d$ [Nm]', j), 'Interpreter', 'latex');
    legend({'$\tau_{ext}$ (true)', '$r$ (residual)'}, ...
        'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('Joint %d', j), 'Interpreter', 'latex', 'FontSize', 10);
    grid on;
end
sgtitle('Case 1: Residual vs. True External Torque (Impulsive Collision)', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig1, 'task2_case1_residual.png', 'Resolution', 600);

% --- Case 2: Constant Cartesian force ---
fig2 = figure('Name','Task 2 - Case 2: Constant External Force');
for j = 1:3
    subplot(3,1,j);
    plot(time_t2, tau_ext_2_t2(:,j), 'b--', 'LineWidth', 1.2); hold on;
    plot(time_t2, r_2_t2(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(sprintf('$\\tau_%d$ [Nm]', j), 'Interpreter', 'latex');
    legend({'$\tau_{ext}$ (true)', '$r$ (residual)'}, ...
        'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('Joint %d', j), 'Interpreter', 'latex', 'FontSize', 10);
    grid on;
end
sgtitle('Case 2: Residual vs. True External Torque (Constant Force, removed at $t=2$s)', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig2, 'task2_case2_residual.png', 'Resolution', 600);