%% EXP05 - Adaptive Control of a Planar Manipulator (ACM)
% Complete simulation script - just run this file to generate all plots
% No Simulink needed - everything runs in MATLAB using ode45/RK4

close all; clear; clc;

%% Robot Parameters (true values)
p1  = 3.473;   % [kgm^2]
p2  = 0.196;   % [kgm^2]
p3  = 0.242;   % [kgm^2]
fd1 = 5.3;     % [Nms]
fd2 = 1.1;     % [Nms]
theta_true = [p1; p2; p3; fd1; fd2];

tau_sat = 200;  % Torque saturation [Nm]
Ts = 0.001;     % Fixed step size

robot.p1 = p1; robot.p2 = p2; robot.p3 = p3;
robot.fd1 = fd1; robot.fd2 = fd2;
robot.theta = theta_true;
robot.tau_sat = tau_sat;

fprintf('EXP05 - Adaptive Control of a Planar Manipulator\n');
fprintf('Robot parameters loaded.\n\n');

%% Control Gains
% T1 and T2 baseline
% alpha  = 10;       % Filtered tracking error bandwidth
% k_gain = 20;       % Proportional gain on r
% gamma  = 1.0;      % Adaptation gain: Gamma = gamma*I
% beta   = 5.0;      % Torque filter parameter (T2)
% T_sim  = 20;       % Simulation time [s]

alpha  = 1;       % Filtered tracking error bandwidth
k_gain = 10;       % Proportional gain on r
gamma  = 1.0;      % Adaptation gain: Gamma = gamma*I
beta   = 0.2;      % Torque filter parameter (T2)
T_sim  = 20;       % Simulation time [s]

% T3 tuned gains
% alpha3  = 15;
% k_gain3 = 100;
% gamma3  = 5.0;
% beta3   = 10.0;

alpha3  = 0.5;
k_gain3 = 10;
gamma3  = 5.0;
beta3   = 0.3;

fprintf('Gains (T1/T2): alpha=%.0f, k=%.0f, Gamma=%.1f*I, beta=%.1f\n',...
    alpha, k_gain, gamma, beta);
fprintf('Gains (T3):    alpha=%.0f, k=%.0f, Gamma=%.1f*I, beta=%.1f\n\n',...
    alpha3, k_gain3, gamma3, beta3);

%% ================================================================
%  TASK 1: Traditional Adaptive Controller
%  ================================================================
fprintf('=== TASK 1: Traditional Adaptive Controller ===\n');

% Save original font size and set larger for Task 1 plots
orig_font_size = 12;
set(0, 'DefaultAxesFontSize', 14);

% Initial state: [q1, q2, qdot1, qdot2, theta_hat(5)] = 9 states
x0_t1 = zeros(9, 1);
[t1, x1] = rk4_fixed(@(t,x) dyn_T1(t, x, robot, alpha, k_gain, gamma, false), ...
                      T_sim, Ts, x0_t1);

% Extract results
[e1, r1, tau1] = postproc_T1(t1, x1, robot, alpha, k_gain, false);

fprintf('  Final tracking error: e1=%.5f, e2=%.5f\n', e1(end,1), e1(end,2));
fprintf('  Final theta_hat: [%.3f %.3f %.3f %.3f %.3f]\n', x1(end,5:9));
fprintf('  True theta:      [%.3f %.3f %.3f %.3f %.3f]\n\n', theta_true);

% Create Plots folder if it doesn't exist
plot_dir = "C:\Mohammed_new_laptop\TUM\Semester Courses\Semester 2\Robot Modelling and Identification Lab\Robot-Lab\Experiment 5\Plots";
if ~exist(plot_dir, 'dir')
    mkdir(plot_dir);
end

% Plot T1 - Tracking Errors
fig = figure('Name','T1 - Tracking Errors');
subplot(2,1,1); plot(t1, e1(:,1), 'b', 'LineWidth', 0.7);
ylabel('$e_1$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 1: Traditional Adaptive - Tracking Errors', 'Interpreter', 'latex', 'FontSize', 16);
grid on;
legend('Joint 1 Tracking Error', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
subplot(2,1,2); plot(t1, e1(:,2), 'r', 'LineWidth', 0.7);
ylabel('$e_2$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
grid on;
legend('Joint 2 Tracking Error', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T1_tracking_errors.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Plot T1 - Parameters
param_names = {'p_1','p_2','p_3','f_{d1}','f_{d2}'};
fig = figure('Name','T1 - Parameters');
for j = 1:5
    subplot(5,1,j);
    plot(t1, x1(:,4+j), 'b', 'LineWidth', 0.7); hold on;
    yline(theta_true(j), 'r--', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 1: Actual vs Estimated Parameters', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['Estimated $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'east', 'Interpreter', 'latex', 'FontSize', 13);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T1_parameters.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Plot T1 - Control Torque
fig = figure('Name','T1 - Control Torque');
subplot(2,1,1); plot(t1, tau1(:,1), 'b', 'LineWidth', 0.5);
ylabel('$\tau_1$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 1: Control Torque', 'Interpreter', 'latex', 'FontSize', 16);
grid on;
legend('Control Torque Joint 1', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
subplot(2,1,2); plot(t1, tau1(:,2), 'r', 'LineWidth', 0.5);
ylabel('$\tau_2$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
grid on;
legend('Control Torque Joint 2', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T1_control_torque.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Restore original font size for subsequent plots
set(0, 'DefaultAxesFontSize', orig_font_size);

%% ================================================================
%  TASK 2: Composite Adaptive Controller
%  ================================================================
fprintf('=== TASK 2: Composite Adaptive Controller ===\n');

% Save original font size and set larger for Task 2 plots
orig_font_size = 12;
set(0, 'DefaultAxesFontSize', 14);

% State: [q(2) qdot(2) theta_hat(5) tau_f(2) Za(10) Zc(10) GLS(25)] = 56
x0_t2 = zeros(56, 1);
x0_t2(32:56) = reshape(gamma*eye(5), 25, 1);  % GLS(0) = gamma*I

[t2, x2] = rk4_fixed(@(t,x) dyn_T2(t, x, robot, alpha, k_gain, beta, false), ...
                      T_sim, Ts, x0_t2);

[e2, r2, tau2] = postproc_T2(t2, x2, robot, alpha, k_gain, beta, false);

fprintf('  Final tracking error: e1=%.5f, e2=%.5f\n', e2(end,1), e2(end,2));
fprintf('  Final theta_hat: [%.3f %.3f %.3f %.3f %.3f]\n', x2(end,5:9));
fprintf('  True theta:      [%.3f %.3f %.3f %.3f %.3f]\n\n', theta_true);

% Plot T2 - Tracking Errors
fig = figure('Name','T2 - Tracking Errors');
subplot(2,1,1); plot(t2, e2(:,1), 'b', 'LineWidth', 0.7);
ylabel('$e_1$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 2: Composite Adaptive - Tracking Errors', 'Interpreter', 'latex', 'FontSize', 16);
grid on;
legend('Joint 1 Tracking Error', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
subplot(2,1,2); plot(t2, e2(:,2), 'r', 'LineWidth', 0.7);
ylabel('$e_2$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
grid on;
legend('Joint 2 Tracking Error', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T2_tracking_errors.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Plot T2 - Parameters
param_names = {'p_1','p_2','p_3','f_{d1}','f_{d2}'};
fig = figure('Name','T2 - Parameters');
for j = 1:5
    subplot(5,1,j);
    plot(t2, x2(:,4+j), 'b', 'LineWidth', 0.7); hold on;
    yline(theta_true(j), 'r--', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 2: Actual vs Estimated Parameters', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['Estimated $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'east', 'Interpreter', 'latex', 'FontSize', 13);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T2_parameters.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Plot T2 - Control Torque
fig = figure('Name','T2 - Control Torque');
subplot(2,1,1); plot(t2, tau2(:,1), 'b', 'LineWidth', 0.5);
ylabel('$\tau_1$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 2: Control Torque', 'Interpreter', 'latex', 'FontSize', 16);
grid on;
legend('Control Torque Joint 1', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
subplot(2,1,2); plot(t2, tau2(:,2), 'r', 'LineWidth', 0.5);
ylabel('$\tau_2$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
grid on;
legend('Control Torque Joint 2', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T2_control_torque.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Restore original font size for subsequent plots
set(0, 'DefaultAxesFontSize', orig_font_size);

%% ================================================================
%  TASK 3: Tuned Composite Controller
%  ================================================================
fprintf('=== TASK 3: Tuned Composite Controller ===\n');

% Save original font size and set larger for Task 3 plots
orig_font_size = 12;
set(0, 'DefaultAxesFontSize', 14);

x0_t3 = zeros(56, 1);
x0_t3(32:56) = reshape(gamma3*eye(5), 25, 1);

[t3, x3] = rk4_fixed(@(t,x) dyn_T2(t, x, robot, alpha3, k_gain3, beta3, false), ...
                      T_sim, Ts, x0_t3);

[e3, ~, tau3] = postproc_T2(t3, x3, robot, alpha3, k_gain3, beta3, false);

fprintf('  Final tracking error: e1=%.5f, e2=%.5f\n', e3(end,1), e3(end,2));
fprintf('  Final theta_hat: [%.3f %.3f %.3f %.3f %.3f]\n\n', x3(end,5:9));

[~, ~, tau2_cmp] = postproc_T2(t2, x2, robot, alpha, k_gain, beta, false);
[~, ~, tau3_cmp] = postproc_T2(t3, x3, robot, alpha3, k_gain3, beta3, false);

% T3 vs T2: Tracking error comparison
fig = figure('Name','T3 vs T2 - Tracking Errors');
subplot(2,1,1);
plot(t2, e2(:,1), 'b', 'LineWidth', 0.7); hold on;
plot(t3, e3(:,1), 'r--', 'LineWidth', 0.7);
ylabel('$e_1$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 3 vs Task 2: Tracking Error Comparison', 'Interpreter', 'latex', 'FontSize', 16);
legend('Task 2 Baseline', 'Task 3 Tuned', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
grid on;
subplot(2,1,2);
plot(t2, e2(:,2), 'b', 'LineWidth', 0.7); hold on;
plot(t3, e3(:,2), 'r--', 'LineWidth', 0.7);
ylabel('$e_2$ [rad]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
legend('Task 2 Baseline', 'Task 3 Tuned', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
grid on;
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T3_vs_T2_tracking_errors.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% T3 vs T2: Parameter estimates comparison
fig = figure('Name','T3 vs T2 - Parameters');
for j = 1:5
    subplot(5,1,j);
    plot(t2, x2(:,4+j), 'b', 'LineWidth', 0.7); hold on;
    plot(t3, x3(:,4+j), 'r--', 'LineWidth', 0.7);
    yline(theta_true(j), 'k:', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 3 vs Task 2: Parameter Estimates Comparison', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['Task 2 $' param_names{j} '$'], ['Task 3 $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'east', 'Interpreter', 'latex', 'FontSize', 13);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T3_vs_T2_parameters.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% T3 vs T2: Control input comparison
fig = figure('Name','T3 vs T2 - Control Inputs');
subplot(2,1,1);
plot(t2, tau2_cmp(:,1), 'b', 'LineWidth', 0.5); hold on;
plot(t3, tau3_cmp(:,1), 'r--', 'LineWidth', 0.5);
ylabel('$\tau_1$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
title('Task 3 vs Task 2: Control Input Comparison', 'Interpreter', 'latex', 'FontSize', 16);
legend('Task 2 Baseline', 'Task 3 Tuned', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
grid on;
subplot(2,1,2);
plot(t2, tau2_cmp(:,2), 'b', 'LineWidth', 0.5); hold on;
plot(t3, tau3_cmp(:,2), 'r--', 'LineWidth', 0.5);
ylabel('$\tau_2$ [Nm]', 'Interpreter', 'latex', 'FontSize', 14);
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
legend('Task 2 Baseline', 'Task 3 Tuned', 'Location', 'best', 'Interpreter', 'latex', 'FontSize', 13);
grid on;
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T3_vs_T2_control_inputs.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Restore original font size
set(0, 'DefaultAxesFontSize', orig_font_size);

%% ================================================================
%  TASK 4: Probing Signals
%  ================================================================
fprintf('=== TASK 4: Probing Signals ===\n');

% T4a: Traditional + probing
x0_t4a = zeros(9, 1);
[t4a, x4a] = rk4_fixed(@(t,x) dyn_T1(t, x, robot, alpha, k_gain, gamma, true), ...
                        T_sim, Ts, x0_t4a);
fprintf('  T4a (trad+probe): theta_hat = [%.3f %.3f %.3f %.3f %.3f]\n', x4a(end,5:9));

% T4b: Composite + probing
x0_t4b = zeros(56, 1);
x0_t4b(32:56) = reshape(gamma*eye(5), 25, 1);
[t4b, x4b] = rk4_fixed(@(t,x) dyn_T2(t, x, robot, alpha, k_gain, beta, true), ...
                        T_sim, Ts, x0_t4b);
fprintf('  T4b (comp+probe): theta_hat = [%.3f %.3f %.3f %.3f %.3f]\n\n', x4b(end,5:9));

% T4c: Tuned Composite + probing
x0_t4c = zeros(56,1);
x0_t4c(32:56) = reshape(gamma3*eye(5),25,1);
[t4c, x4c] = rk4_fixed(@(t,x) dyn_T2(t, x, robot, alpha3, k_gain3, beta3, true), ...
                        T_sim, Ts, x0_t4c);
fprintf('  T4c (tuned comp+probe): theta_hat = [%.3f %.3f %.3f %.3f %.3f]\n\n', x4c(end,5:9));

% Save original font size
orig_font_size = 12;
set(0, 'DefaultAxesFontSize', 14);

% --- Task 4.1: Traditional Controller - Effect of Probing ---
fig = figure('Name','T4.1 - Traditional Adaptive Controller With Probing Signals');
for j = 1:5
    subplot(5,1,j);
    plot(t1,  x1(:,4+j),  'b',  'LineWidth', 0.7); hold on;
    plot(t4a, x4a(:,4+j), 'r--','LineWidth', 0.7);
    yline(theta_true(j), 'k:', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 4.1: Traditional Adaptive Controller - Effect of Probing Signals', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['No Probing Signal $' param_names{j} '$'], ['Probing Signal $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'best', 'Interpreter', 'latex', 'FontSize', 9);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T4_1_traditional_probing.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% --- Task 4.2: Composite Controller - Effect of Probing ---
fig = figure('Name','T4.2 - Composite Adaptive Controller With Probing Signals');
for j = 1:5
    subplot(5,1,j);
    plot(t2,  x2(:,4+j),  'b',  'LineWidth', 0.7); hold on;
    plot(t4b, x4b(:,4+j), 'r--','LineWidth', 0.7);
    yline(theta_true(j), 'k:', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 4.2: Composite Adaptive Controller - Effect of Probing Signals', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['No Probing Signal $' param_names{j} '$'], ['Probing Signal $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'best', 'Interpreter', 'latex', 'FontSize', 9);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T4_2_composite_probing.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% --- Task 4.3: Tuned Composite Controller - Effect of Probing ---
fig = figure('Name','T4.3 - Tuned Composite Adaptive Controller With Probing Signals');
for j = 1:5
    subplot(5,1,j);
    plot(t3,  x3(:,4+j),  'b',  'LineWidth', 0.7); hold on;
    plot(t4c, x4c(:,4+j), 'r--','LineWidth', 0.7);
    yline(theta_true(j), 'k:', 'LineWidth', 1);
    ylabel(['$' param_names{j} '$'], 'Interpreter', 'latex', 'FontSize', 14); grid on;
    if j==1, title('Task 4.3: Tuned Composite Adaptive Controller - Effect of Probing Signals', 'Interpreter', 'latex', 'FontSize', 16); end
    legend(['No Probing Signal $' param_names{j} '$'], ['Probing Signal $' param_names{j} '$'], ['True $' param_names{j} '$'], ...
           'Location', 'best', 'Interpreter', 'latex', 'FontSize', 9);
end
xlabel('Time [s]', 'Interpreter', 'latex', 'FontSize', 14);
orig_pos = get(fig, 'Units');
set(fig, 'Units', 'normalized');
orig_outer = get(fig, 'OuterPosition');
set(fig, 'OuterPosition', [0 0 1 1]);
exportgraphics(fig, fullfile(plot_dir, 'T4_3_tuned_composite_probing.png'), 'Resolution', 600);
set(fig, 'OuterPosition', orig_outer);
set(fig, 'Units', orig_pos);

% Restore original font size
set(0, 'DefaultAxesFontSize', orig_font_size);

fprintf('All simulations complete.\n');
%% ================================================================
%  HELPER FUNCTIONS
%  ================================================================

function [t_out, x_out] = rk4_fixed(f, tf, dt, x0)
    N = round(tf/dt);
    n = length(x0);
    x_out = zeros(N+1, n);
    t_out = (0:N)' * dt;
    x_out(1,:) = x0';
    x = x0;
    for i = 1:N
        ti = (i-1)*dt;
        k1 = f(ti, x);
        k2 = f(ti+0.5*dt, x+0.5*dt*k1);
        k3 = f(ti+0.5*dt, x+0.5*dt*k2);
        k4 = f(ti+dt, x+dt*k3);
        x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
        x_out(i+1,:) = x';
    end
end

%% Desired trajectory
function [qd, qd_d, qd_dd] = desired_traj(t)
    qd    = [sin(3*t); 2*cos(t)];
    qd_d  = [3*cos(3*t); -2*sin(t)];
    qd_dd = [-9*sin(3*t); -2*cos(t)];
end

%% Mass matrix M(q)
function M = mass_mat(q, robot)
    c2 = cos(q(2));
    M = [robot.p1+2*robot.p3*c2,  robot.p2+robot.p3*c2;
         robot.p2+robot.p3*c2,    robot.p2];
end

%% Coriolis matrix C(q, qdot)
function C = coriolis_mat(q, qdot, robot)
    h = robot.p3 * sin(q(2));
    C = [-h*qdot(2), -h*(qdot(1)+qdot(2));
          h*qdot(1),  0];
end

%% Friction vector
function fv = friction_vec(qdot, robot)
    fv = [robot.fd1*qdot(1); robot.fd2*qdot(2)];
end

%% Regressor Y(.) for adaptive controller
function Y = regressor_Y(q, qdot, e, edot, qd_d, qd_dd, al)
    c2 = cos(q(2)); s2 = sin(q(2));
    sig1 = qd_dd + al*edot;
    sig2 = qd_d  + al*e;
    Y = zeros(2, 5);
    Y(1,1) = sig1(1);
    Y(1,2) = sig1(2);
    Y(1,3) = 2*c2*sig1(1) + c2*sig1(2) ...
             - s2*qdot(2)*sig2(1) - s2*(qdot(1)+qdot(2))*sig2(2);
    Y(1,4) = qdot(1);
    Y(2,2) = sig1(1) + sig1(2);
    Y(2,3) = c2*sig1(1) + s2*qdot(1)*sig2(1);
    Y(2,5) = qdot(2);
end

%% Ya matrix for torque filtering
function Ya = Ya_mat(q, qdot)
    c2 = cos(q(2));
    Ya = zeros(2, 5);
    Ya(1,1) = qdot(1); Ya(1,2) = qdot(2);
    Ya(1,3) = c2*(2*qdot(1)+qdot(2));
    Ya(2,2) = qdot(1)+qdot(2);
    Ya(2,3) = c2*qdot(1);
end

%% Yc matrix for torque filtering
function Yc = Yc_mat(q, qdot)
    s2 = sin(q(2));
    Yc = zeros(2, 5);
    Yc(1,4) = qdot(1);
    Yc(2,3) = s2*qdot(1)*(qdot(1)+qdot(2));
    Yc(2,5) = qdot(2);
end

%% Probing signals
function p = probing_signal(t)
    h = exp(-0.05*t) * tanh(10*t);
    p = [h*(-10*sin(7*pi*t) + 5*sin(exp(t)));
         h*(-10*sin(9*pi*t) + 10*sin(exp(2*t)))];
end

%% T1 Dynamics: Traditional Adaptive Controller
function dx = dyn_T1(t, x, robot, al, k, gam, use_probe)
    q    = x(1:2);
    qdot = x(3:4);
    th   = x(5:9);

    [qd, qd_d, qd_dd] = desired_traj(t);
    e  = qd - q;
    ed = qd_d - qdot;
    r  = ed + al*e;

    Y = regressor_Y(q, qdot, e, ed, qd_d, qd_dd, al);
    tau = k*r + Y*th;
    if use_probe
        tau = tau + probing_signal(t);
    end
    tau = max(min(tau, robot.tau_sat), -robot.tau_sat);

    M = mass_mat(q, robot);
    C = coriolis_mat(q, qdot, robot);
    F = friction_vec(qdot, robot);
    qacc = M \ (tau - C*qdot - F);

    Gamma = gam * eye(5);
    thd = Gamma * (Y' * r);

    dx = [qdot; qacc; thd];
end

%% T2 Dynamics: Composite Adaptive Controller
function dx = dyn_T2(t, x, robot, al, k, bt, use_probe)
    q    = x(1:2);
    qdot = x(3:4);
    th   = x(5:9);
    tf_  = x(10:11);
    ZA   = reshape(x(12:21), 2, 5);
    ZC   = reshape(x(22:31), 2, 5);
    GL   = reshape(x(32:56), 5, 5);

    [qd, qd_d, qd_dd] = desired_traj(t);
    e  = qd - q;
    ed = qd_d - qdot;
    r  = ed + al*e;

    Y = regressor_Y(q, qdot, e, ed, qd_d, qd_dd, al);
    tau = k*r + Y*th;
    if use_probe
        tau = tau + probing_signal(t);
    end
    tau = max(min(tau, robot.tau_sat), -robot.tau_sat);

    M = mass_mat(q, robot);
    C = coriolis_mat(q, qdot, robot);
    F = friction_vec(qdot, robot);
    qacc = M \ (tau - C*qdot - F);

    YA  = Ya_mat(q, qdot);
    YCC = Yc_mat(q, qdot);
    Yf  = ZA + bt*YA + ZC;

    tft = tf_ - Yf*th;
    thd = GL*(Y'*r) + GL*(Yf'*tft);

    tf_d  = -bt*tf_ + bt*tau;
    ZA_d  = -bt*ZA - bt^2*YA;
    ZC_d  = -bt*ZC + bt*YCC;
    GL_d  = -GL*(Yf'*Yf)*GL;

    dx = zeros(56, 1);
    dx(1:2)   = qdot;
    dx(3:4)   = qacc;
    dx(5:9)   = thd;
    dx(10:11) = tf_d;
    dx(12:21) = ZA_d(:);
    dx(22:31) = ZC_d(:);
    dx(32:56) = GL_d(:);
end

%% Post-processing for T1
function [e_out, r_out, tau_out] = postproc_T1(t, x, robot, al, k, use_probe)
    N = length(t);
    e_out = zeros(N, 2);
    r_out = zeros(N, 2);
    tau_out = zeros(N, 2);
    for i = 1:N
        q = x(i,1:2)'; qdot = x(i,3:4)'; th = x(i,5:9)';
        [qd, qd_d, qd_dd] = desired_traj(t(i));
        e = qd - q; ed = qd_d - qdot;
        r = ed + al*e;
        Y = regressor_Y(q, qdot, e, ed, qd_d, qd_dd, al);
        tau = k*r + Y*th;
        if use_probe, tau = tau + probing_signal(t(i)); end
        tau = max(min(tau, robot.tau_sat), -robot.tau_sat);
        e_out(i,:) = e'; r_out(i,:) = r'; tau_out(i,:) = tau';
    end
end

%% Post-processing for T2
function [e_out, r_out, tau_out] = postproc_T2(t, x, robot, al, k, bt, use_probe)
    N = length(t);
    e_out = zeros(N, 2);
    r_out = zeros(N, 2);
    tau_out = zeros(N, 2);
    for i = 1:N
        q = x(i,1:2)'; qdot = x(i,3:4)'; th = x(i,5:9)';
        [qd, qd_d, qd_dd] = desired_traj(t(i));
        e = qd - q; ed = qd_d - qdot;
        r = ed + al*e;
        Y = regressor_Y(q, qdot, e, ed, qd_d, qd_dd, al);
        tau = k*r + Y*th;
        if use_probe, tau = tau + probing_signal(t(i)); end
        tau = max(min(tau, robot.tau_sat), -robot.tau_sat);
        e_out(i,:) = e'; r_out(i,:) = r'; tau_out(i,:) = tau';
    end
end
