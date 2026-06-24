
%% EXP07 - ICR: Simulation and Plotting Script
%  Simulates all tasks using ode45 with full nonlinear 2-link robot dynamics
%  Generates publication-quality plots for the report

%% Load parameters
if ~exist('alpha_dyn','var')
    run('init_exp07_matlab.m');
end

fprintf('\n========== Running Simulations ==========\n');
fig_dir = fullfile(pwd, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

%% =====================================================================
%  T1: GRAVITY COMPENSATION WITH STEP DISTURBANCE
%  =====================================================================
fprintf('\nSimulating T1: Gravity Compensation...\n');
tspan1 = [0 20];
x0_T1 = [0; 0; 0; 0]; % [q1, q2, q1_dot, q2_dot]

% T1a: With gravity compensation
[t1a, y1a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, d_fric, 1, [0;0], [0;0], 0, 0, ...
    tau_ext_1, tau_ext_2, t_start_ext, t_end_ext), ...
    tspan1, x0_T1, odeset('MaxStep', 0.001));

% T1b: Without gravity compensation
[t1b, y1b] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, d_fric, 0, [0;0], [0;0], 0, 0, ...
    tau_ext_1, tau_ext_2, t_start_ext, t_end_ext), ...
    tspan1, x0_T1, odeset('MaxStep', 0.001));

% --- Figure 1: With gravity compensation ---
figure('Position', [100 100 1000 600]);
subplot(2,1,1);
plot(t1a, y1a(:,1), 'b-', 'LineWidth', 1.5);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('Task 1: With Gravity Compensation --- External Torque Pulse [0.5, 3.0] Nm, $t = [0, 0.2]$ s', 'Interpreter', 'latex');
grid on;
subplot(2,1,2);
plot(t1a, y1a(:,2), 'b-', 'LineWidth', 1.5);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T1_with_gravity_comp.png'));
fprintf('  T1 (with grav. comp.) plot saved.\n');
fprintf('  Final q1=%.4f, q2=%.4f rad\n', y1a(end,1), y1a(end,2));

% --- Figure 2: Without gravity compensation ---
figure('Position', [100 100 1000 600]);
subplot(2,1,1);
plot(t1b, y1b(:,1), 'r-', 'LineWidth', 1.5);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('Task 1: Without Gravity Compensation --- External Torque Pulse [0.5, 3.0] Nm, $t = [0, 0.2]$ s', 'Interpreter', 'latex');
grid on;
subplot(2,1,2);
plot(t1b, y1b(:,2), 'r-', 'LineWidth', 1.5);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T1_without_gravity_comp.png'));
fprintf('  T1 (without grav. comp.) plot saved.\n');
fprintf('  Final q1=%.4f, q2=%.4f rad\n', y1b(end,1), y1b(end,2));

%% =====================================================================
%  T2a: STIFFNESS CONTROL F = K*Delta_q, NO FRICTION
%% =====================================================================
fprintf('\nSimulating T2a: Stiffness Control (no friction)...\n');

tspan2 = [0 6];
x0_T2 = [0; 0; 0; 0];

K_low  = K_values_T2a(K_values_T2a <= 50);
K_high = K_values_T2a(K_values_T2a > 50);
styles_low  = {'-', '--', ':'};
styles_high = {'-', '--'};
colors_low  = lines(length(K_low));
colors_high = lines(length(K_high));

% --- Figure: No gravity compensation ---
figure('Position', [100 100 1200 800]);

% Low K, q1
subplot(2,2,1);
for j = 1:length(K_low)
    K_val = K_low(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,1), styles_low{j}, 'Color', colors_low(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q1_d q1_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('Low $K \in \{10, 25, 50\}$', 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$K = %d$', v), K_low, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% High K, q1
subplot(2,2,2);
for j = 1:length(K_high)
    K_val = K_high(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,1), styles_high{j}, 'Color', colors_high(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q1_d q1_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('High $K \in \{100, 200\}$', 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$K = %d$', v), K_high, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% Low K, q2
subplot(2,2,3);
for j = 1:length(K_low)
    K_val = K_low(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,2), styles_low{j}, 'Color', colors_low(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q2_d q2_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$K = %d$', v), K_low, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% High K, q2
subplot(2,2,4);
for j = 1:length(K_high)
    K_val = K_high(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,2), styles_high{j}, 'Color', colors_high(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q2_d q2_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$K = %d$', v), K_high, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;

sgtitle('Task 2a: $F = K \Delta q$ (no friction, no gravity comp.)', 'Interpreter', 'latex');
print('-dpng', '-r150', fullfile(fig_dir, 'T2a_stiffness_no_grav.png'));
fprintf('  T2a (no grav. comp.) plot saved.\n');

% --- Figure: With gravity compensation ---
figure('Position', [100 100 1200 800]);

% Low K, q1
subplot(2,2,1);
for j = 1:length(K_low)
    K_val = K_low(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 1, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,1), styles_low{j}, 'Color', colors_low(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q1_d q1_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('Low $K \in \{10, 25, 50\}$', 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$K = %d$', v), K_low, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% High K, q1
subplot(2,2,2);
for j = 1:length(K_high)
    K_val = K_high(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 1, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,1), styles_high{j}, 'Color', colors_high(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q1_d q1_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title('High $K \in \{100, 200\}$', 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$K = %d$', v), K_high, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% Low K, q2
subplot(2,2,3);
for j = 1:length(K_low)
    K_val = K_low(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 1, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,2), styles_low{j}, 'Color', colors_low(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q2_d q2_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$K = %d$', v), K_low, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;

% High K, q2
subplot(2,2,4);
for j = 1:length(K_high)
    K_val = K_high(j);
    [t2a, y2a] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, 0, 1, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2, x0_T2, odeset('MaxStep', 0.001));
    plot(t2a, y2a(:,2), styles_high{j}, 'Color', colors_high(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2(1) tspan2(end)], [q2_d q2_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$K = %d$', v), K_high, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;

sgtitle('Task 2a: $F = K \Delta q$ (no friction, WITH gravity comp.)', 'Interpreter', 'latex');
print('-dpng', '-r150', fullfile(fig_dir, 'T2a_stiffness_with_grav.png'));
fprintf('  T2a (with grav. comp.) plot saved.\n');

%% =====================================================================
%  T2b: STIFFNESS CONTROL WITH FRICTION, NO GRAVITY COMP
%% =====================================================================
fprintf('\nSimulating T2b: Stiffness + Friction (no gravity comp.)...\n');

tspan2b = [0 10];
x0_T2b  = [0; 0; 0; 0];
K_vals_2b = [25, 50, 100, 200];
colors_2b = lines(length(K_vals_2b));
styles_2b = {'-', '--', ':', '-.'};

figure('Position', [100 100 1000 600]);

subplot(2,1,1);
for j = 1:length(K_vals_2b)
    K_val = K_vals_2b(j);
    [t2b, y2b] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, d_fric, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2b, x0_T2b, odeset('MaxStep', 0.001));
    plot(t2b, y2b(:,1), styles_2b{j}, 'Color', colors_2b(j,:), 'LineWidth', 1.2); hold on;
    fprintf('  K=%d: final q1=%.4f (err=%.4f), q2=%.4f (err=%.4f)\n', ...
        K_val, y2b(end,1), abs(q1_d-y2b(end,1)), y2b(end,2), abs(q2_d-y2b(end,2)));
end
plot([tspan2b(1) tspan2b(end)], [q1_d q1_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title(sprintf('Task 2b: $F = K \\Delta q$, friction $= %.1f$, no gravity comp.', d_fric), 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$K = %d$', v), K_vals_2b, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
for j = 1:length(K_vals_2b)
    K_val = K_vals_2b(j);
    [t2b, y2b] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, d_fric, 0, q_d, [0;0], K_val, 0, 0, 0, 0, 0), ...
        tspan2b, x0_T2b, odeset('MaxStep', 0.001));
    plot(t2b, y2b(:,2), styles_2b{j}, 'Color', colors_2b(j,:), 'LineWidth', 1.2); hold on;
end
plot([tspan2b(1) tspan2b(end)], [q2_d q2_d], 'k-', 'LineWidth', 1.8);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$K = %d$', v), K_vals_2b, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;

print('-dpng', '-r150', fullfile(fig_dir, 'T2b_friction_no_grav.png'));
fprintf('  T2b plot saved.\n');

%% =====================================================================
%  T2c: IMPEDANCE CONTROL F = K*Dq + D*Dq_dot, FRICTION + GRAV COMP
%% =====================================================================
fprintf('\nSimulating T2c: Impedance Control (friction + gravity comp.)...\n');

tspan2c = [0 10];
figure('Position', [100 100 1000 600]);
colors_2c = lines(length(D_values_T2c));

subplot(2,1,1);
for j = 1:length(D_values_T2c)
    D_val = D_values_T2c(j);
    [t2c, y2c] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, d_fric, 1, q_d, [0;0], K_T2c, D_val, 0, 0, 0, 0), ...
        tspan2c, x0_T2, odeset('MaxStep', 0.001));
    plot(t2c, y2c(:,1), '-', 'Color', colors_2c(j,:), 'LineWidth', 1.2); hold on;
    fprintf('  D=%d: final q1=%.4f (err=%.6f), q2=%.4f (err=%.6f)\n', ...
        D_val, y2c(end,1), abs(q1_d-y2c(end,1)), y2c(end,2), abs(q2_d-y2c(end,2)));
end
yline(q1_d, '--', 'LineWidth', 1.0);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title(sprintf(['Task 2c: $F = K \\Delta q + D \\Delta \\dot{q}$,' ...
    ' $K=%d$, $d_{fric}$ $= 0.5$ Nm$\\cdot$s/rad, gravity compensation ON'], K_T2c), 'Interpreter', 'latex');
leg = arrayfun(@(v) sprintf('$D = %d$', v), D_values_T2c, 'UniformOutput', false);
leg{end+1} = '$q_{1,d}$';
legend(leg, 'Location', 'best', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
for j = 1:length(D_values_T2c)
    D_val = D_values_T2c(j);
    [t2c, y2c] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, d_fric, 1, q_d, [0;0], K_T2c, D_val, 0, 0, 0, 0), ...
        tspan2c, x0_T2, odeset('MaxStep', 0.001));
    plot(t2c, y2c(:,2), '-', 'Color', colors_2c(j,:), 'LineWidth', 1.2); hold on;
end
yline(q2_d, '--', 'LineWidth', 1.0);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
leg2 = arrayfun(@(v) sprintf('$D = %d$', v), D_values_T2c, 'UniformOutput', false);
leg2{end+1} = '$q_{2,d}$';
legend(leg2, 'Location', 'best', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T2c_impedance.png'));
fprintf('  T2c plot saved.\n');

%% =====================================================================
%  T2 COMPARISON: All three systems side by side
%% =====================================================================
fprintf('\nGenerating T2 comparison plot...\n');

K_comp = 50;
D_comp = 10;
tspan2d = [0 10];

% System a: K only, no friction, no grav comp
[ta, ya] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, 0, 0, q_d, [0;0], K_comp, 0, 0, 0, 0, 0), ...
    tspan2d, x0_T2, odeset('MaxStep', 0.001));

% System b: K, friction, no grav comp
[tb, yb] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, d_fric, 0, q_d, [0;0], K_comp, 0, 0, 0, 0, 0), ...
    tspan2d, x0_T2, odeset('MaxStep', 0.001));

% System c: K+D, friction, grav comp
[tc, yc] = ode45(@(t,x) robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, d_fric, 1, q_d, [0;0], K_comp, D_comp, 0, 0, 0, 0), ...
    tspan2d, x0_T2, odeset('MaxStep', 0.001));

figure('Position', [100 100 1000 600]);
subplot(2,1,1);
plot(ta, ya(:,1), 'b-', 'LineWidth', 1.2); hold on;
plot(tb, yb(:,1), 'r-', 'LineWidth', 1.2);
plot(tc, yc(:,1), 'g-', 'LineWidth', 1.5);
yline(q1_d, 'k:', 'LineWidth', 1.0);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title(sprintf(['Task 2 Comparison: ', ...
    '$K=%d\\,\\mathrm{Nm}$, ', ...
    '$D=%d\\,\\mathrm{Nm}\\cdot\\mathrm{s}/\\mathrm{rad}$ ', ...
    '(for system c)'], ...
    K_comp, D_comp), ...
    'Interpreter', 'latex');
legend('(a) $K$ only, no fric., no grav.', '(b) $K$, friction, no grav.', ...
       '(c) $K$+$D$, friction, grav. comp.', '$q_{1,d}$', ...
       'Location', 'northeast', 'Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(ta, ya(:,2), 'b-', 'LineWidth', 1.2); hold on;
plot(tb, yb(:,2), 'r-', 'LineWidth', 1.2);
plot(tc, yc(:,2), 'g-', 'LineWidth', 1.5);
yline(q2_d, 'k:', 'LineWidth', 1.0);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
legend('(a) $K$ only, no fric., no grav.', '(b) $K$, friction, no grav.', ...
       '(c) $K$+$D$, friction, grav. comp.', '$q_{2,d}$', ...
       'Location', 'best', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T2_comparison.png'));
fprintf('  T2 comparison plot saved.\n');

%% =====================================================================
%  T3: CARTESIAN IMPEDANCE CONTROL
%% =====================================================================
fprintf('\nSimulating T3: Cartesian Impedance Control...\n');

tspan3 = [0 3];
x0_T3 = [0; 0; 0; 0];

% T3c: Different gain configurations
% T3c: Different gain configurations
gain_configs = {
    struct('kx',100, 'ky',100, 'kphi',50, ...
           'dx',20, 'dy',20, 'dphi',10, ...
           'label','Balanced');

    struct('kx',300, 'ky',300, 'kphi',10, ...
           'dx',30, 'dy',30, 'dphi',5, ...
           'label','$x,y$ priority');

    struct('kx',300, 'ky',30, 'kphi',300, ...
           'dx',30, 'dy',10, 'dphi',30, ...
           'label','$x,\phi$ priority');

    struct('kx',30, 'ky',300, 'kphi',300, ...
           'dx',10, 'dy',30, 'dphi',30, ...
           'label','$y,\phi$ priority');

    struct('kx',300, 'ky',300, 'kphi',0, ...
           'dx',30, 'dy',30, 'dphi',0, ...
           'label','$K_{\phi}=0$ ($x,y$ only)');
};
figure('Position', [100 100 1100 800]);
colors_3 = lines(length(gain_configs));

for j = 1:length(gain_configs)
    gc = gain_configs{j};
    Kc = diag([gc.kx, gc.ky, gc.kphi]);
    Dc = diag([gc.dx, gc.dy, gc.dphi]);

    [t3, y3] = ode45(@(t,x) robot_ode_cart(t, x, m1, m2, l1, l2, lc1, lc2, ...
        I1zz, I2zz, g, d_fric, 1, x_s, Kc, Dc), ...
        tspan3, x0_T3, odeset('MaxStep', 0.001));

    % Compute Cartesian trajectory
    x_E = l1*cos(y3(:,1)) + l2*cos(y3(:,1)+y3(:,2));
    y_E = l1*sin(y3(:,1)) + l2*sin(y3(:,1)+y3(:,2));
    phi_E = y3(:,1) + y3(:,2);

    subplot(3,1,1);
    plot(t3, x_E, '-', 'Color', colors_3(j,:), 'LineWidth', 1.2); hold on;
    subplot(3,1,2);
    plot(t3, y_E, '-', 'Color', colors_3(j,:), 'LineWidth', 1.2); hold on;
    subplot(3,1,3);
    plot(t3, phi_E, '-', 'Color', colors_3(j,:), 'LineWidth', 1.2); hold on;

    fprintf('  %s: final x=%.4f (err=%.4f), y=%.4f (err=%.4f), phi=%.4f (err=%.4f)\n', ...
        gc.label, x_E(end), abs(x_ref-x_E(end)), y_E(end), abs(y_ref-y_E(end)), ...
        phi_E(end), abs(phi_ref-phi_E(end)));
end

subplot(3,1,1);
yline(x_ref, '--', 'LineWidth', 1.5);
ylabel('$x_E$ (m)', 'Interpreter', 'latex');
title('T3c: Cartesian Impedance Control, $x_s = [0.9,\ 0.9,\ \pi/2]^T$', 'Interpreter', 'latex');
legend(cellfun(@(c) c.label, gain_configs, 'UniformOutput', false), ...
       'Location', 'best', 'Interpreter', 'latex');
grid on;
subplot(3,1,2);
yline(y_ref, '--', 'LineWidth', 1.5);
ylabel('$y_E$ (m)', 'Interpreter', 'latex');
legend(cellfun(@(c) c.label, gain_configs, 'UniformOutput', false), ...
       'Location', 'best', 'Interpreter', 'latex');
grid on;
subplot(3,1,3);
yline(phi_ref, '--', 'LineWidth', 1.5);
ylabel('$\phi_E$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
legend(cellfun(@(c) c.label, gain_configs, 'UniformOutput', false), ...
       'Location', 'best', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T3c_cartesian.png'));
fprintf('  T3c Cartesian plot saved.\n');

%% T3: Joint angles for Cartesian control
figure('Position', [100 100 1000 500]);
gc = gain_configs{1};
Kc = diag([gc.kx, gc.ky, gc.kphi]);
Dc = diag([gc.dx, gc.dy, gc.dphi]);
[t3j, y3j] = ode45(@(t,x) robot_ode_cart(t, x, m1, m2, l1, l2, lc1, lc2, ...
    I1zz, I2zz, g, d_fric, 1, x_s, Kc, Dc), ...
    tspan3, x0_T3, odeset('MaxStep', 0.001));

subplot(2,1,1);
plot(t3j, y3j(:,1), 'b-', 'LineWidth', 1.5);
ylabel('$q_1$ (rad)', 'Interpreter', 'latex');
title(sprintf('T3: Joint Angles under Cartesian Impedance (%s)', gc.label), 'Interpreter', 'latex');
grid on;
subplot(2,1,2);
plot(t3j, y3j(:,2), 'b-', 'LineWidth', 1.5);
ylabel('$q_2$ (rad)', 'Interpreter', 'latex');
xlabel('Time (s)', 'Interpreter', 'latex');
grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T3_joint_angles.png'));

%% T3: XY workspace plot
figure('Position', [100 100 700 700]);
x_E_j = l1*cos(y3j(:,1)) + l2*cos(y3j(:,1)+y3j(:,2));
y_E_j = l1*sin(y3j(:,1)) + l2*sin(y3j(:,1)+y3j(:,2));
plot(x_E_j, y_E_j, 'b-', 'LineWidth', 1.5); hold on;
plot(x_ref, y_ref, 'rp', 'MarkerSize', 15, 'MarkerFaceColor', 'r');
plot(x_E_j(1), y_E_j(1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(x_E_j(end), y_E_j(end), 'bs', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
% Draw workspace boundary
theta_ws = linspace(0, 2*pi, 200);
plot((l1+l2)*cos(theta_ws), (l1+l2)*sin(theta_ws), 'k--', 'LineWidth', 0.5);
plot(abs(l1-l2)*cos(theta_ws), abs(l1-l2)*sin(theta_ws), 'k--', 'LineWidth', 0.5);
xlabel('$x$ (m)', 'Interpreter', 'latex');
ylabel('$y$ (m)', 'Interpreter', 'latex');
title('T3: End-Effector Trajectory in Workspace (Balanced Gains)', 'Interpreter', 'latex');
legend('Trajectory', 'Target $x_s$', 'Start', 'Final', ...
       'Location', 'best', 'Interpreter', 'latex');
axis equal; grid on;
print('-dpng', '-r150', fullfile(fig_dir, 'T3_workspace.png'));
fprintf('  T3 workspace plot saved.\n');

fprintf('\n========== All Simulations Complete ==========\n');

%% =====================================================================
%  ODE FUNCTIONS
%% =====================================================================

function dxdt = robot_ode(t, x, m1, m2, l1, l2, lc1, lc2, I1zz, I2zz, ...
                          g_val, d_fric, grav_comp, q_d, q_dot_d, K, D, ...
                          tau_ext_1, tau_ext_2, t_start, t_end)
    q1 = x(1); q2 = x(2); q1d = x(3); q2d = x(4);
    qdot = [q1d; q2d];

    % Inertia matrix M(q)
    alpha = m1*lc1^2 + m2*(l1^2 + lc2^2) + I1zz + I2zz;
    beta = m2*l1*lc2;
    gam = m2*lc2^2 + I2zz;

    M = [alpha + 2*beta*cos(q2), gam + beta*cos(q2);
         gam + beta*cos(q2),     gam];

    % Coriolis/centrifugal
    hv = beta*sin(q2);
    C = [-hv*q2d, -hv*(q1d+q2d);
          hv*q1d,  0];

    % Gravity
    g1 = (m1*lc1 + m2*l1)*g_val*cos(q1) + m2*lc2*g_val*cos(q1+q2);
    g2 = m2*lc2*g_val*cos(q1+q2);
    grav = [g1; g2];

    % Friction
    fric = d_fric * qdot;

    % Gravity compensation
    tau_G = grav_comp * grav;

    % Impedance control: F = K*Delta_q + D*Delta_q_dot
    Delta_q = q_d - [q1; q2];
    Delta_qdot = q_dot_d - qdot;
    tau_imp = K * Delta_q + D * Delta_qdot;

    % External torque (step)
    if t >= t_start && t <= t_end
        tau_ext = [tau_ext_1; tau_ext_2];
    else
        tau_ext = [0; 0];
    end

    % Total torque: tau_total = tau_imp + tau_G + tau_ext
    tau_total = tau_imp + tau_G + tau_ext;

    % Equations of motion: M*qddot + C*qdot + fric + grav = tau_total
    qddot = M \ (tau_total - C*qdot - fric - grav);

    dxdt = [q1d; q2d; qddot(1); qddot(2)];
end

function dxdt = robot_ode_cart(t, x, m1, m2, l1, l2, lc1, lc2, I1zz, I2zz, ...
                               g_val, d_fric, grav_comp, x_s, K_cart, D_cart)
    q1 = x(1); q2 = x(2); q1d = x(3); q2d = x(4);
    qdot = [q1d; q2d];

    % Inertia matrix
    alpha = m1*lc1^2 + m2*(l1^2 + lc2^2) + I1zz + I2zz;
    beta = m2*l1*lc2;
    gam = m2*lc2^2 + I2zz;

    M = [alpha + 2*beta*cos(q2), gam + beta*cos(q2);
         gam + beta*cos(q2),     gam];

    % Coriolis
    hv = beta*sin(q2);
    C = [-hv*q2d, -hv*(q1d+q2d);
          hv*q1d,  0];

    % Gravity
    g1 = (m1*lc1 + m2*l1)*g_val*cos(q1) + m2*lc2*g_val*cos(q1+q2);
    g2 = m2*lc2*g_val*cos(q1+q2);
    grav = [g1; g2];
    fric = d_fric * qdot;

    % Direct kinematics
    x_E   = l1*cos(q1) + l2*cos(q1+q2);
    y_E   = l1*sin(q1) + l2*sin(q1+q2);
    phi_E = q1 + q2;
    x_end = [x_E; y_E; phi_E];

    % Jacobian
    J = [-l1*sin(q1)-l2*sin(q1+q2), -l2*sin(q1+q2);
          l1*cos(q1)+l2*cos(q1+q2),  l2*cos(q1+q2);
          1,                          1];

    % Cartesian velocity
    x_dot = J * qdot;

    % Cartesian impedance: F_d = K*(x_s - x_E) + D*(0 - x_dot)
    Delta_x = x_s - x_end;
    F_d = K_cart * Delta_x - D_cart * x_dot;

    % Map to joint torques: tau_d = J^T * F_d
    tau_imp = J' * F_d;

    % Gravity compensation
    tau_G = grav_comp * grav;

    % Total torque
    tau_total = tau_imp + tau_G;

    qddot = M \ (tau_total - C*qdot - fric - grav);

    dxdt = [q1d; q2d; qddot(1); qddot(2)];
end