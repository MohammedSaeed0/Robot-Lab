%% EXP04 - Computed Torque Control of a Planar Manipulator
% Complete simulation script - just run this file to generate all plots
% No Simulink needed - everything runs in MATLAB using ode45

close all; clear all; clc;

%% Robot Parameters
m1 = 10; m2 = 7;
l1 = 1; l2 = 1;
lc1 = l1/2; lc2 = l2/2;
g = 9.81;
h1 = 0.1;

I1zz = 1/12 * m1 * (l1^2 + h1^2);
I2zz = 1/12 * m2 * (l2^2 + h1^2);

tau_max = 200;  % Torque saturation [Nm]
T_s = 0.001;    % Sample time

% Initial condition
q0 = [-pi/2; 0];

% Store robot params in struct for passing to functions
robot.m1 = m1; robot.m2 = m2;
robot.l1 = l1; robot.l2 = l2;
robot.lc1 = lc1; robot.lc2 = lc2;
robot.g = g;
robot.I1zz = I1zz; robot.I2zz = I2zz;
robot.tau_max = tau_max;

fprintf('Robot parameters loaded.\n');

%% ================================================================
%  TASK 1a: Traditional PID - Regulation
%  ================================================================
fprintf('\n=== TASK 1a: PID Regulation ===\n');

Kp_T1 = diag([100, 80]);
Kd_T1 = diag([25, 20]);
Ki_T1 = diag([15, 12]);

q_d_reg = [0; -3/4*pi];  % Desired setpoint
T_sim1 = 35;

% ODE options
opts = odeset('MaxStep', 0.01, 'RelTol', 1e-6, 'AbsTol', 1e-8);

% State: [q1, q2, qd1, qd2, int_e1, int_e2]
x0_reg = [q0; 0; 0; 0; 0];

[t1r, x1r] = ode45(@(t,x) dyn_pid_reg(t, x, robot, Kp_T1, Kd_T1, Ki_T1, q_d_reg), ...
                    [0 T_sim1], x0_reg, opts);

% Plot T1 Regulation
figure('Name', 'T1 - Regulation');
subplot(2,1,1);
plot(t1r, x1r(:,1), 'b', 'LineWidth', 1.5); hold on;
plot([0 T_sim1], [q_d_reg(1) q_d_reg(1)], 'r--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('q_1 [rad]');
title('Task 1 Regulation -- Joint 1');
legend('Actual q_1', 'Desired q_1'); grid on;

subplot(2,1,2);
plot(t1r, x1r(:,2), 'b', 'LineWidth', 1.5); hold on;
plot([0 T_sim1], [q_d_reg(2) q_d_reg(2)], 'r--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('q_2 [rad]');
title('Task 1 Regulation -- Joint 2');
legend('Actual q_2', 'Desired q_2'); grid on;

saveas(gcf, 'Plots/T1_regulation.png');
fprintf('T1 regulation plot saved.\n');

%% ================================================================
%  TASK 1b: Traditional PID - Tracking
%  ================================================================
fprintf('\n=== TASK 1b: PID Tracking ===\n');

T_sim1t = 5;
x0_track = [q0; 0; 0; 0; 0];

[t1t, x1t] = ode45(@(t,x) dyn_pid_track(t, x, robot, Kp_T1, Kd_T1, Ki_T1), ...
                    [0 T_sim1t], x0_track, opts);

% Compute desired trajectory for plotting
q1d_t1 = zeros(size(t1t));
q2d_t1 = zeros(size(t1t));
for i = 1:length(t1t)
    [qd_tmp, ~, ~] = desired_traj(t1t(i));
    q1d_t1(i) = qd_tmp(1);
    q2d_t1(i) = qd_tmp(2);
end

figure('Name', 'T1 - Tracking');
subplot(2,1,1);
plot(t1t, x1t(:,1), 'b', 'LineWidth', 1.5); hold on;
plot(t1t, q1d_t1, 'r--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('q_1 [rad]');
title('Task 1 Tracking -- Joint 1');
legend('Actual q_1', 'Desired q_1'); grid on;

subplot(2,1,2);
plot(t1t, x1t(:,2), 'b', 'LineWidth', 1.5); hold on;
plot(t1t, q2d_t1, 'r--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('q_2 [rad]');
title('Task 1 Tracking -- Joint 2');
legend('Actual q_2', 'Desired q_2'); grid on;

saveas(gcf, 'Plots/T1_tracking.png');
fprintf('T1 tracking plot saved.\n');

%% ================================================================
%  TASK 2: CTC + PD with Disturbance
%  ================================================================
fprintf('\n=== TASK 2: CTC + PD ===\n');

wn = 13; xi = 1;
Kp_T2 = diag([wn^2, wn^2]);
Kd_T2 = diag([2*xi*wn, 2*xi*wn]);
dist_time = 5; dist_mag = 10;

T_sim2 = 10;
x0_t2 = [q0; 0; 0];

[t2, x2] = ode45(@(t,x) dyn_ctc_pd(t, x, robot, Kp_T2, Kd_T2, dist_time, dist_mag), ...
                  [0 T_sim2], x0_t2, opts);

q1d_t2 = zeros(size(t2));
q2d_t2 = zeros(size(t2));
for i = 1:length(t2)
    [qd_tmp, ~, ~] = desired_traj(t2(i));
    q1d_t2(i) = qd_tmp(1);
    q2d_t2(i) = qd_tmp(2);
end

% T2 Tracking plot
figure('Name', 'T2 - CTC+PD Tracking');
subplot(2,1,1);
plot(t2, x2(:,1), 'b', 'LineWidth', 1.5); hold on;
plot(t2, q1d_t2, 'r--', 'LineWidth', 1.5);
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1, 'FontSize', 8);
xlabel('Time [s]'); ylabel('q_1 [rad]');
title('Task 2: CTC + PD -- Joint 1 Tracking');
legend('Actual q_1', 'Desired q_1', 'Disturbance'); grid on;

subplot(2,1,2);
plot(t2, x2(:,2), 'b', 'LineWidth', 1.5); hold on;
plot(t2, q2d_t2, 'r--', 'LineWidth', 1.5);
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1, 'FontSize', 8);
xlabel('Time [s]'); ylabel('q_2 [rad]');
title('Task 2: CTC + PD -- Joint 2 Tracking');
legend('Actual q_2', 'Desired q_2', 'Disturbance'); grid on;

saveas(gcf, 'Plots/T2_tracking.png');

% T2 Error plot
figure('Name', 'T2 - CTC+PD Error');
subplot(2,1,1);
plot(t2, q1d_t2 - x2(:,1), 'b', 'LineWidth', 1.5); hold on;
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1, 'FontSize', 8, 'LabelVerticalAlignment','bottom');
yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
xlabel('Time [s]'); ylabel('Error e_1 [rad]');
title('Task 2: CTC + PD -- Joint 1 Tracking Error');
legend('Error', 'Disturbance'); grid on;

subplot(2,1,2);
plot(t2, q2d_t2 - x2(:,2), 'b', 'LineWidth', 1.5); hold on;
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1, 'FontSize', 8);
yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
xlabel('Time [s]'); ylabel('Error e_2 [rad]');
title('Task 2: CTC + PD -- Joint 2 Tracking Error');
legend('Error', 'Disturbance'); grid on;

saveas(gcf, 'Plots/T2_error.png');
fprintf('T2 plots saved.\n');

%% ================================================================
%  TASK 3: CTC + PID with Disturbance
%  ================================================================
fprintf('\n=== TASK 3: CTC + PID ===\n');

wn_t3   = 8;   % natural frequency
zeta_t3 = 1;    % damping ratio (1 = critically damped)

Kp_T3 = diag([wn_t3^2,          wn_t3^2]);          % = diag([169, 169])
Kd_T3 = diag([2*zeta_t3*wn_t3,  2*zeta_t3*wn_t3]);  % = diag([26,  26])
Ki_T3 = diag([20, 20]);  % ki << kp*kd = 4394 ✅

T_sim3 = 15;
x0_t3 = [q0; 0; 0; 0; 0];

[t3, x3] = ode45(@(t,x) dyn_ctc_pid(t, x, robot, Kp_T3, Kd_T3, Ki_T3, dist_time, dist_mag), ...
                  [0 T_sim3], x0_t3, opts);

q1d_t3 = zeros(size(t3));
q2d_t3 = zeros(size(t3));
for i = 1:length(t3)
    [qd_tmp, ~, ~] = desired_traj(t3(i));
    q1d_t3(i) = qd_tmp(1);
    q2d_t3(i) = qd_tmp(2);
end

% T3 Tracking plot
figure('Name', 'T3 - CTC+PID Tracking');
subplot(2,1,1);
plot(t3, x3(:,1), 'b', 'LineWidth', 1.5); hold on;
plot(t3, q1d_t3, 'r--', 'LineWidth', 1.5);
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('q_1 [rad]');
title('Task 3: CTC + PID -- Joint 1 Tracking');
legend('Actual q_1', 'Desired q_1', 'Disturbance'); grid on;

subplot(2,1,2);
plot(t3, x3(:,2), 'b', 'LineWidth', 1.5); hold on;
plot(t3, q2d_t3, 'r--', 'LineWidth', 1.5);
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('q_2 [rad]');
title('Task 3: CTC + PID -- Joint 2 Tracking');
legend('Actual q_2', 'Desired q_2', 'Disturbance'); grid on;

saveas(gcf, 'Plots/T3_tracking.png');

% T3 Error plot
figure('Name', 'T3 - CTC+PID Error');
subplot(2,1,1);
plot(t3, q1d_t3 - x3(:,1), 'b', 'LineWidth', 1.5); hold on;
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1, 'LabelVerticalAlignment','bottom');
yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
xlabel('Time [s]'); ylabel('Error e_1 [rad]');
title('Task 3: CTC + PID -- Joint 1 Tracking Error');
legend('Disturbance'); grid on;

subplot(2,1,2);
plot(t3, q2d_t3 - x3(:,2), 'b', 'LineWidth', 1.5); hold on;
xline(dist_time, 'k--', 'Disturbance', 'LineWidth', 1);
yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
xlabel('Time [s]'); ylabel('Error e_2 [rad]');
title('Task 3: CTC + PID -- Joint 2 Tracking Error');
legend('Disturbance'); grid on;

saveas(gcf, 'Plots/T3_error.png');
fprintf('T3 plots saved.\n');

fprintf('\n=== ALL DONE! 6 plots saved as PNG files. ===\n');
fprintf('Files: T1_regulation.png, T1_tracking.png, T2_tracking.png, T2_error.png, T3_tracking.png, T3_error.png\n');

%% ================================================================
%  HELPER FUNCTIONS (must be at end of script in MATLAB)
%  ================================================================

% function [qd, qd_dot, qd_ddot] = desired_traj(t)
%     A1 = 0.5;  w1 = 0.5*pi;
%     A2 = 0.3;  w2 = 0.5*pi;
%     q01 = -pi/2; q02 = 0;
% 
%     qd = [q01 + A1*sin(w1*t); q02 + A2*sin(w2*t + pi/4)];
%     qd_dot = [A1*w1*cos(w1*t); A2*w2*cos(w2*t + pi/4)];
%     qd_ddot = [-A1*w1^2*sin(w1*t); -A2*w2^2*sin(w2*t + pi/4)];
% end

function [q_d, dq_d, ddq_d] = desired_traj(t)
    A = 5*[1; 1];
    B = 5*[1; 1];
    w = 2*pi*1;
    q0  = [-pi/2; 0];
    dq0 = [0; 0];
    
    q_d   = -A./w^2 .* sin(w*t) - B./(2*w)^2 .* cos(2*w*t) + dq0*t + q0;
    dq_d  = -A./w   .* cos(w*t) + B./(2*w)   .* sin(2*w*t) + dq0;
    ddq_d =  A       .* sin(w*t) + B           .* cos(2*w*t);
end

function M = mass_mat(q, r)
    c2 = cos(q(2));
    m11 = r.m1*r.lc1^2 + r.I1zz + r.m2*(r.l1^2 + r.lc2^2 + 2*r.l1*r.lc2*c2) + r.I2zz;
    m12 = r.m2*(r.lc2^2 + r.l1*r.lc2*c2) + r.I2zz;
    m22 = r.m2*r.lc2^2 + r.I2zz;
    M = [m11, m12; m12, m22];
end

function N = N_vec(q, qd, r)
    s2 = sin(q(2));
    h = r.m2 * r.l1 * r.lc2 * s2;
    C = [-h*qd(2), -h*(qd(1)+qd(2)); h*qd(1), 0];
    gv1 = (r.m1*r.lc1 + r.m2*r.l1)*r.g*cos(q(1)) + r.m2*r.lc2*r.g*cos(q(1)+q(2));
    gv2 = r.m2*r.lc2*r.g*cos(q(1)+q(2));
    N = C*qd + [gv1; gv2];
end

function tau = sat(tau, lim)
    tau = max(min(tau, lim), -lim);
end

% --- Task 1: PID Regulation dynamics ---
function dx = dyn_pid_reg(~, x, r, Kp, Kd, Ki, q_d)
    q = x(1:2); qd = x(3:4); int_e = x(5:6);
    e = q_d - q;
    e_dot = -qd;
    tau = Kp*e + Kd*e_dot + Ki*int_e;
    tau = sat(tau, r.tau_max);
    M = mass_mat(q, r);
    N_val = N_vec(q, qd, r);
    qdd = M \ (tau - N_val);
    dx = [qd; qdd; e];
end

% --- Task 1: PID Tracking dynamics ---
function dx = dyn_pid_track(t, x, r, Kp, Kd, Ki)
    q = x(1:2); qd = x(3:4); int_e = x(5:6);
    [qd_des, qd_dot_des, ~] = desired_traj(t);
    e = qd_des - q;
    e_dot = qd_dot_des - qd;
    tau = Kp*e + Kd*e_dot + Ki*int_e;
    tau = sat(tau, r.tau_max);
    M = mass_mat(q, r);
    N_val = N_vec(q, qd, r);
    qdd = M \ (tau - N_val);
    dx = [qd; qdd; e];
end

% --- Task 2: CTC + PD dynamics ---
function dx = dyn_ctc_pd(t, x, r, Kp, Kd, dist_time, dist_mag)
    q = x(1:2); qd = x(3:4);
    [qd_des, qd_dot_des, qd_ddot_des] = desired_traj(t);
    e = qd_des - q;
    e_dot = qd_dot_des - qd;

    u_outer = qd_ddot_des + Kd*e_dot + Kp*e;
    M = mass_mat(q, r);
    N_val = N_vec(q, qd, r);
    tau = M*u_outer + N_val;
    tau = sat(tau, r.tau_max);

    tau_plant = tau;
    if t >= dist_time
        tau_plant = tau_plant + [dist_mag; dist_mag];
    end

    qdd = M \ (tau_plant - N_val);
    dx = [qd; qdd];
end

% --- Task 3: CTC + PID dynamics ---
function dx = dyn_ctc_pid(t, x, r, Kp, Kd, Ki, dist_time, dist_mag)
    q = x(1:2); qd = x(3:4); int_e = x(5:6);
    [qd_des, qd_dot_des, qd_ddot_des] = desired_traj(t);
    e = qd_des - q;
    e_dot = qd_dot_des - qd;

    u_outer = qd_ddot_des + Kd*e_dot + Kp*e + Ki*int_e;
    M = mass_mat(q, r);
    N_val = N_vec(q, qd, r);
    tau = M*u_outer + N_val;
    tau = sat(tau, r.tau_max);

    tau_plant = tau;
    if t >= dist_time
        tau_plant = tau_plant + [dist_mag; dist_mag];
    end

    qdd = M \ (tau_plant - N_val);
    dx = [qd; qdd; e];
end
