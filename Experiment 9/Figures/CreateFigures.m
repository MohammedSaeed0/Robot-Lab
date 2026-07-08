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

%% Task 3
S = load("task3.mat");
task3 = S.task3;
time_t3         = task3.Time;
x_no_col_t3     = task3.x_no_col;
xd_no_col_t3    = task3.xd_no_col;
x_col_K_50_t3   = task3.x_col_K_50;
xd_col_K_50_t3  = task3.xd_col_K_50;
x_col_K_500_t3  = task3.x_col_K_500;
xd_col_K_500_t3 = task3.xd_col_K_500;
x_col_K_5000_t3 = task3.x_col_K_5000;
xd_col_K_5000_t3= task3.xd_col_K_5000;

comp_labels = {'$x$ [m]', '$z$ [m]'};        % axis labels
comp_names  = {'X-position', 'Z-position'};  % plain names for titles

% --- Figure 1: no-collision tracking, position + angle together ---
fig1 = figure('Name','Task 3 - No Collision Tracking', ...
    'Position', [100 100 700 800]);
for j = 1:2
    subplot(3,1,j);
    plot(time_t3, xd_no_col_t3(:,j), 'b--', 'LineWidth', 1.2); hold on;
    plot(time_t3, x_no_col_t3(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(comp_labels{j}, 'Interpreter', 'latex');
    legend({'Desired', 'Actual'}, 'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('End-Effector %s', comp_names{j}), 'Interpreter', 'latex', 'FontSize', 10);
    grid on;
end
subplot(3,1,3);
plot(time_t3, x_no_col_t3(:,3), 'k-', 'LineWidth', 1.2);
xlabel('Time [s]', 'Interpreter', 'latex');
ylabel('$\phi$ [rad]', 'Interpreter', 'latex');
title('End-Effector Orientation (Uncontrolled DOF)', ...
    'Interpreter', 'latex', 'FontSize', 10);
grid on;
sgtitle('No Collision: Reference vs. Actual End-Effector Position and Angle', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig1, 'task3_no_collision.png', 'Resolution', 600);

% --- Figure 2: collision response for K_x = 50, 500, 5000 (3x2 grid) ---
K_data = {x_col_K_50_t3, xd_col_K_50_t3, 50; ...
          x_col_K_500_t3, xd_col_K_500_t3, 500; ...
          x_col_K_5000_t3, xd_col_K_5000_t3, 5000};

fig2 = figure('Name','Task 3 - Collision Response vs Stiffness', ...
    'Position', [100 100 900 800]);
for k = 1:3
    x_k  = K_data{k,1};
    xd_k = K_data{k,2};
    Kval = K_data{k,3};
    for j = 1:2
        subplot(3,2,(k-1)*2+j);
        plot(time_t3, xd_k(:,j), 'b--', 'LineWidth', 1.2); hold on;
        plot(time_t3, x_k(:,j), 'r-', 'LineWidth', 1);
        xlabel('Time [s]', 'Interpreter', 'latex');
        ylabel(comp_labels{j}, 'Interpreter', 'latex');
        if k == 1
            legend({'Desired', 'Actual'}, 'Location', 'best', 'Interpreter', 'latex');
        end
        title(sprintf('$K_x=%d$, %s', Kval, comp_names{j}), ...
            'Interpreter', 'latex', 'FontSize', 9);
        grid on;
    end
end
sgtitle('Collision Response: Reference vs. Actual Position for Varying $K_x$', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig2, 'task3_collision_stiffness_comparison.png', 'Resolution', 600);

% --- Figure 3: end-effector angle during collision, for varying K_x ---
phi_col_K_50   = x_col_K_50_t3(:,3);
phi_col_K_500  = x_col_K_500_t3(:,3);
phi_col_K_5000 = x_col_K_5000_t3(:,3);

fig3 = figure('Name','Task 3 - End-Effector Angle vs Stiffness (Collision)');
plot(time_t3, phi_col_K_50,   'r-', 'LineWidth', 1.2); hold on;
plot(time_t3, phi_col_K_500,  'g-', 'LineWidth', 1.2);
plot(time_t3, phi_col_K_5000, 'b-', 'LineWidth', 1.2);
xlabel('Time [s]', 'Interpreter', 'latex');
ylabel('$\phi$ [rad]', 'Interpreter', 'latex');
legend({'$K_x=50$', '$K_x=500$', '$K_x=5000$'}, ...
    'Location', 'best', 'Interpreter', 'latex');
title('End-Effector Orientation (Uncontrolled DOF) During Collision', ...
    'Interpreter', 'latex', 'FontSize', 11);
grid on;
exportgraphics(fig3, 'task3_angle_collision_comparison.png', 'Resolution', 600);

%% Task 4
% Extract important quantities
S = load("task4.mat");
task4        = S.task4;
time_t4      = task4.Time;
x_no_col_t4  = task4.x_no_col;
xd_no_col_t4 = task4.xd_no_col;
x_col_t4     = task4.x_col;
xd_col_t4    = task4.xd_col;

comp_labels = {'$x$ [m]', '$z$ [m]', '$\phi$ [rad]'};
comp_names  = {'X-position', 'Z-position', 'Orientation $\phi$'};

% --- Figure 1: no-collision tracking (x, z, phi) ---
fig1 = figure('Name','Task 4 - No Collision Tracking', ...
    'Position', [100 100 700 800]);
for j = 1:3
    subplot(3,1,j);
    plot(time_t4, xd_no_col_t4(:,j), 'b--', 'LineWidth', 1.2); hold on;
    plot(time_t4, x_no_col_t4(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(comp_labels{j}, 'Interpreter', 'latex');
    legend({'Desired', 'Actual'}, 'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('End-Effector %s', comp_names{j}), 'Interpreter', 'latex', 'FontSize', 10);
    grid on;
end
sgtitle('No Collision: Reference vs. Actual End-Effector Pose', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig1, 'task4_no_collision.png', 'Resolution', 600);

% --- Figure 2: collision tracking (x, z, phi) ---
fig2 = figure('Name','Task 4 - Collision Tracking', ...
    'Position', [100 100 700 800]);
for j = 1:3
    subplot(3,1,j);
    plot(time_t4, xd_col_t4(:,j), 'b--', 'LineWidth', 1.2); hold on;
    plot(time_t4, x_col_t4(:,j), 'r-', 'LineWidth', 1);
    xlabel('Time [s]', 'Interpreter', 'latex');
    ylabel(comp_labels{j}, 'Interpreter', 'latex');
    legend({'Desired', 'Actual'}, 'Location', 'best', 'Interpreter', 'latex');
    title(sprintf('End-Effector %s', comp_names{j}), 'Interpreter', 'latex', 'FontSize', 10);
    grid on;
end
sgtitle('With Collision: Reference vs. Actual End-Effector Pose', ...
    'Interpreter', 'latex', 'FontSize', 11);
exportgraphics(fig2, 'task4_collision.png', 'Resolution', 600);