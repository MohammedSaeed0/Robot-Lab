%% EXP06 - Simulation and Plotting Script
%  Run AFTER initexp6.m (or let it call initexp6 first)
%  Simulates all 4 tasks and generates publication-quality plots

%% Run init script if variables not yet in workspace
if ~exist('A','var')
    run('initexp6.m');
end

fprintf('\n========== Running Simulations ==========\n');

%% =====================================================================
%  T1: Luenberger Observer Simulation
%  u = 1 V, tau_ext = 0, observer starts with wrong initial conditions
%  =====================================================================
fprintf('Simulating T1: Luenberger Observer...\n');

tspan1 = [0 3];
% State: [phi, phi_dot, i, phi_hat, phi_dot_hat, i_hat]
% Real system starts at [0;0;0], observer starts at wrong [0.5; 0.5; 2.0]
x0_T1 = [0; 0; 0; 0.5; 0.5; 2.0];

u_const = 1.0;
tau_ext_sim = 0.0;

[t1, y1] = ode45(@(t,x) ode_T1(t, x, A, b, C, h, km, d, m, l, g, Jt, L, R, ke, u_const, tau_ext_sim), ...
                  tspan1, x0_T1, odeset('MaxStep', 0.001));

% Plot T1
figure('Position', [100 100 900 700]);
state_labels = {'\varphi (rad)', '\dot{\varphi} (rad/s)', 'i (A)'};
for idx = 1:3
    subplot(3,1,idx);
    plot(t1, y1(:,idx), 'b-', 'LineWidth', 1.5); hold on;
    plot(t1, y1(:,idx+3), 'r--', 'LineWidth', 1.5);
    ylabel(state_labels{idx}, 'Interpreter', 'tex');
    legend('Real system', 'Observer', 'Location', 'best');
    grid on;
    if idx == 1
        title(sprintf('T1: Luenberger Observer (u = %g V, \\tau_{ext} = 0 Nm)\nObserver poles: q = [%d, %d, %d]', ...
              u_const, q(1), q(2), q(3)), 'Interpreter', 'tex');
    end
end
xlabel('Time (s)');
sgtitle('');

% Save
print('-dpng', '-r150', fullfile(pwd, 'figures', 'T1_observer.png'));
fprintf('  T1 plot saved.\n');

% Print observer convergence info
for idx = 1:3
    err_final = abs(y1(end,idx) - y1(end,idx+3));
    fprintf('  State %d: final estimation error = %.6f\n', idx, err_final);
end

%% =====================================================================
%  T2: State Feedback Controller with Observer
%  phi_d = 1 rad, no integrator, no disturbance
%  =====================================================================
fprintf('\nSimulating T2: State Feedback Controller...\n');

tspan2 = [0 5];
% State: [phi, phi_dot, i, phi_hat, phi_dot_hat, i_hat]
x0_T2 = zeros(6,1);

[t2, y2] = ode45(@(t,x) ode_T2(t, x, A, b, C, h, k, km, d, m, l, g, Jt, L, R, ke, phi_d), ...
                  tspan2, x0_T2, odeset('MaxStep', 0.001));

ss_error_T2 = abs(phi_d - y2(end,1));

figure('Position', [100 100 900 450]);
plot(t2, y2(:,1), 'b-', 'LineWidth', 1.5); hold on;
plot(t2, y2(:,4), 'r--', 'LineWidth', 1.5);
yline(phi_d, 'g:', 'LineWidth', 1.0);
xlabel('Time (s)');
ylabel('\varphi (rad)', 'Interpreter', 'tex');
legend('Real \varphi', 'Estimated \varphi_{hat}', 'Set point \varphi_d = 1 rad', 'Location', 'best', 'Interpreter', 'tex');
title(sprintf('T2: State Feedback with Observer (\\varphi_d = 1 rad)\nk^T = [%.4f, %.4f, %.4f], steady-state error = %.4f rad', ...
      k(1), k(2), k(3), ss_error_T2), 'Interpreter', 'tex');
grid on;

print('-dpng', '-r150', fullfile(pwd, 'figures', 'T2_feedback.png'));
fprintf('  T2 plot saved. Steady-state error = %.4f rad\n', ss_error_T2);

%% =====================================================================
%  T3: Integrator Compensator
%  phi_d = 1 rad, kI eliminates steady-state error
%  =====================================================================
fprintf('\nSimulating T3: Integrator Compensator...\n');

% --- First: kI sweep to show tuning ---
kI_values = [0.1, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0];
tspan3_sweep = [0 15];

figure('Position', [100 100 900 450]);
colors = lines(length(kI_values));
ss_errors_sweep = zeros(size(kI_values));

for j = 1:length(kI_values)
    kI_test = kI_values(j);
    x0_T3 = zeros(7,1);
    [t3s, y3s] = ode45(@(t,x) ode_T3(t, x, A, b, C, h, k, kI_test, km, d, m, l, g, Jt, L, R, ke, phi_d), ...
                        tspan3_sweep, x0_T3, odeset('MaxStep', 0.001));
    plot(t3s, y3s(:,1), '-', 'Color', colors(j,:), 'LineWidth', 1.2); hold on;
    ss_errors_sweep(j) = abs(phi_d - y3s(end,1));
end
yline(phi_d, 'k:', 'LineWidth', 1.0);
xlabel('Time (s)');
ylabel('\varphi (rad)', 'Interpreter', 'tex');
leg_entries = arrayfun(@(v,e) sprintf('k_I = %.1f (SS err = %.4f)', v, e), ...
                       kI_values, ss_errors_sweep, 'UniformOutput', false);
leg_entries{end+1} = '\varphi_d = 1 rad';
legend(leg_entries, 'Location', 'best', 'Interpreter', 'tex');
title('T3: Integrator Gain Sweep', 'Interpreter', 'tex');
grid on;

print('-dpng', '-r150', fullfile(pwd, 'figures', 'T3_kI_sweep.png'));
fprintf('  T3 kI sweep saved.\n');

% Print table
fprintf('\n  kI Tuning Results:\n');
fprintf('  %-10s %-20s\n', 'kI', 'SS Error (rad)');
fprintf('  %-10s %-20s\n', '----------', '--------------------');
for j = 1:length(kI_values)
    fprintf('  %-10.1f %-20.6f\n', kI_values(j), ss_errors_sweep(j));
end

% --- Main T3 simulation with chosen kI ---
tspan3 = [0 15];
x0_T3 = zeros(7,1);
[t3, y3] = ode45(@(t,x) ode_T3(t, x, A, b, C, h, k, kI, km, d, m, l, g, Jt, L, R, ke, phi_d), ...
                  tspan3, x0_T3, odeset('MaxStep', 0.001));

ss_error_T3 = abs(phi_d - y3(end,1));

figure('Position', [100 100 900 450]);
plot(t3, y3(:,1), 'b-', 'LineWidth', 1.5); hold on;
plot(t3, y3(:,4), 'r--', 'LineWidth', 1.5);
yline(phi_d, 'g:', 'LineWidth', 1.0);
xlabel('Time (s)');
ylabel('\varphi (rad)', 'Interpreter', 'tex');
legend('Real \varphi', 'Estimated \varphi_{hat}', 'Set point \varphi_d = 1 rad', 'Location', 'best', 'Interpreter', 'tex');
title(sprintf('T3: Integrator Compensator (k_I = %.1f)\nSteady-state error = %.4f rad', kI, ss_error_T3), ...
      'Interpreter', 'tex');
grid on;

print('-dpng', '-r150', fullfile(pwd, 'figures', 'T3_integrator.png'));
fprintf('  T3 integrator plot saved. SS error = %.6f rad\n', ss_error_T3);

%% =====================================================================
%  T4: Extended Disturbance Observer
%  u = 0, tau_ext = 0.2 Nm, estimate the disturbance
%  =====================================================================
fprintf('\nSimulating T4: Disturbance Observer...\n');

tspan4 = [0 5];
% State: [phi, phi_dot, i, phi_hat, phi_dot_hat, i_hat, tau_hat]
x0_T4 = zeros(7,1);

[t4, y4] = ode45(@(t,x) ode_T4(t, x, A_bar, b_bar, C_bar, h_bar, km, d, m, l, g, Jt, L, R, ke, tau_ext_T4), ...
                  tspan4, x0_T4, odeset('MaxStep', 0.001));

figure('Position', [100 100 900 600]);

subplot(2,1,1);
plot(t4, y4(:,1), 'b-', 'LineWidth', 1.5); hold on;
plot(t4, y4(:,4), 'r--', 'LineWidth', 1.5);
ylabel('$\varphi$ (rad)', 'Interpreter', 'latex');
legend('Real $\varphi$', 'Estimated $\hat{\varphi}$', 'Location', 'best', 'Interpreter', 'latex');
title({sprintf('T4: Disturbance Observer ($u = 0$, $\\tau_{ext} = %.1f$ Nm)', tau_ext_T4), ...
       sprintf('Extended observer poles: $q = [%d, %d, %d, %d]$', ...
       q_bar(1), q_bar(2), q_bar(3), q_bar(4))}, ...
'Interpreter', 'latex');
grid on;

subplot(2,1,2);
plot(t4, tau_ext_T4*ones(size(t4)), 'b-', 'LineWidth', 1.5); hold on;
plot(t4, y4(:,7), 'r--', 'LineWidth', 1.5);
xlabel('Time (s)');
ylabel('$\tau_{ext}$ (Nm)', 'Interpreter', 'latex');
legend(sprintf('Real $\\tau_{ext} = %.1f$ Nm', tau_ext_T4), ...
       'Estimated $\hat{\tau}_{ext}$', 'Location', 'best', 'Interpreter', 'latex');
grid on;

% T4
exportgraphics(gcf, fullfile(pwd, 'figures', 'T4_disturbance.png'), 'Resolution', 150);
fprintf('  T4 plot saved.\n');
fprintf('  Final tau_ext estimate = %.4f Nm (real = %.1f Nm)\n', y4(end,7), tau_ext_T4);
fprintf('  Estimation error = %.6f Nm\n', abs(tau_ext_T4 - y4(end,7)));

%% =====================================================================
%  T4 Bonus: Full controller with disturbance compensation
%  State feedback + integrator + extended observer
%  =====================================================================
fprintf('\nSimulating T4 Bonus: Full Controller with Disturbance Rejection...\n');

tspan4b = [0 10];
x0_T4b = zeros(8,1);  % [phi, phi_dot, i, phi_hat, phi_dot_hat, i_hat, tau_hat, xI]

[t4b, y4b] = ode45(@(t,x) ode_T4_full(t, x, A_bar, b_bar, C_bar, h_bar, A, b, C, k, kI, ...
                    km, d, m, l, g, Jt, L, R, ke, tau_ext_T4, phi_d), ...
                    tspan4b, x0_T4b, odeset('MaxStep', 0.001));

figure('Position', [100 100 900 700]);

subplot(3,1,1);
plot(t4b, y4b(:,1), 'b-', 'LineWidth', 1.5); hold on;
yline(phi_d, 'g:', 'LineWidth', 1.0);
ylabel('\varphi (rad)', 'Interpreter', 'tex');
legend('Real \varphi', '\varphi_d = 1 rad', 'Location', 'best');
title(sprintf('T4 Full Controller: Feedback + Integrator + Disturbance Observer\n\\tau_{ext} = %.1f Nm, k_I = %.1f', ...
      tau_ext_T4, kI), 'Interpreter', 'tex');
grid on;

subplot(3,1,2);
plot(t4b, tau_ext_T4*ones(size(t4b)), 'b-', 'LineWidth', 1.5); hold on;
plot(t4b, y4b(:,7), 'r--', 'LineWidth', 1.5);
ylabel('\tau_{ext} (Nm)', 'Interpreter', 'tex');
legend(sprintf('Real \\tau_{ext} = %.1f Nm', tau_ext_T4), 'Estimated \tau_{hat,ext}', 'Location', 'best');
grid on;

% Compute control input for plotting
u_vec = zeros(size(t4b));
for jj = 1:length(t4b)
    xh = y4b(jj, 4:6)';
    tau_hat = y4b(jj, 7);
    xI_val = y4b(jj, 8);
    u_vec(jj) = k * xh + kI * xI_val - tau_hat;
end

subplot(3,1,3);
plot(t4b, u_vec, 'b-', 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('u (V)', 'Interpreter', 'tex');
title('Control Input');
grid on;

print('-dpng', '-r150', fullfile(pwd, 'figures', 'T4_full_controller.png'));
fprintf('  T4 full controller plot saved.\n');
fprintf('  Final phi = %.4f rad (target = %.1f rad)\n', y4b(end,1), phi_d);

fprintf('\n========== All Simulations Complete ==========\n');

%% =====================================================================
%  ODE FUNCTIONS (local functions at end of script)
%  =====================================================================

function dxdt = ode_T1(t, x, A, b, C, h, km, d, m, l, g, Jt, L, R, ke, u_val, tau_ext)
    % T1: Observer with constant input u, no controller
    phi = x(1); phi_dot = x(2); i_val = x(3);
    xh = x(4:6);

    % Real nonlinear system
    dx1 = phi_dot;
    dx2 = (1/Jt) * (km*i_val - d*phi_dot - m*l*g*sin(phi) + tau_ext);
    dx3 = (1/L) * (u_val - R*i_val - ke*phi_dot);

    % Observer (linearized model)
    y = phi;
    innovation = y - C*xh;
    dxh = A*xh + b*u_val + h*innovation;

    dxdt = [dx1; dx2; dx3; dxh];
end

function dxdt = ode_T2(t, x, A, b, C, h, k, km, d, m, l, g, Jt, L, R, ke, phi_d)
    % T2: State feedback + observer, no integrator
    phi = x(1); phi_dot = x(2); i_val = x(3);
    xh = x(4:6);

    % Control law: u = phi_d + k^T * x_hat  (note: k already includes sign)
    u_val = phi_d + k * xh;

    % Real nonlinear system
    dx1 = phi_dot;
    dx2 = (1/Jt) * (km*i_val - d*phi_dot - m*l*g*sin(phi));
    dx3 = (1/L) * (u_val - R*i_val - ke*phi_dot);

    % Observer
    y = phi;
    innovation = y - C*xh;
    dxh = A*xh + b*u_val + h*innovation;

    dxdt = [dx1; dx2; dx3; dxh];
end

function dxdt = ode_T3(t, x, A, b, C, h, k, kI_val, km, d, m, l, g, Jt, L, R, ke, phi_d)
    % T3: State feedback + observer + integrator
    phi = x(1); phi_dot = x(2); i_val = x(3);
    xh = x(4:6);
    xI = x(7);

    % Control law: u = k^T * x_hat + kI * xI
    u_val = k * xh + kI_val * xI;

    % Real nonlinear system
    dx1 = phi_dot;
    dx2 = (1/Jt) * (km*i_val - d*phi_dot - m*l*g*sin(phi));
    dx3 = (1/L) * (u_val - R*i_val - ke*phi_dot);

    % Observer
    y = phi;
    innovation = y - C*xh;
    dxh = A*xh + b*u_val + h*innovation;

    % Integrator: xI_dot = phi_d - y  (uses real measurement)
    dxI = phi_d - y;

    dxdt = [dx1; dx2; dx3; dxh; dxI];
end

function dxdt = ode_T4(t, x, A_bar, b_bar, C_bar, h_bar, km, d, m, l, g, Jt, L, R, ke, tau_ext)
    % T4: Extended observer for disturbance estimation (u = 0)
    phi = x(1); phi_dot = x(2); i_val = x(3);
    xh_bar = x(4:7);  % [phi_hat; phi_dot_hat; i_hat; tau_hat]

    u_val = 0;

    % Real nonlinear system with disturbance
    dx1 = phi_dot;
    dx2 = (1/Jt) * (km*i_val - d*phi_dot - m*l*g*sin(phi) + tau_ext);
    dx3 = (1/L) * (u_val - R*i_val - ke*phi_dot);

    % Extended observer
    y = phi;
    innovation = y - C_bar*xh_bar;
    dxh_bar = A_bar*xh_bar + b_bar*u_val + h_bar*innovation;

    dxdt = [dx1; dx2; dx3; dxh_bar];
end

function dxdt = ode_T4_full(t, x, A_bar, b_bar, C_bar, h_bar, A, b, C, k, kI_val, ...
                             km, d, m, l, g, Jt, L, R, ke, tau_ext, phi_d)
    % T4 Full: State feedback + integrator + extended observer + disturbance rejection
    phi = x(1); phi_dot = x(2); i_val = x(3);
    xh_bar = x(4:7);  % [phi_hat; phi_dot_hat; i_hat; tau_hat]
    xI = x(8);

    xh = xh_bar(1:3);    % estimated states
    tau_hat = xh_bar(4);  % estimated disturbance

    % Control law with disturbance compensation (Eq. 2.26):
    % u = k^T * x_hat + kI * xI - tau_hat_ext
    u_val = k * xh + kI_val * xI - tau_hat;

    % Real nonlinear system with disturbance
    dx1 = phi_dot;
    dx2 = (1/Jt) * (km*i_val - d*phi_dot - m*l*g*sin(phi) + tau_ext);
    dx3 = (1/L) * (u_val - R*i_val - ke*phi_dot);

    % Extended observer
    y = phi;
    innovation = y - C_bar*xh_bar;
    dxh_bar = A_bar*xh_bar + b_bar*u_val + h_bar*innovation;

    % Integrator
    dxI = phi_d - y;

    dxdt = [dx1; dx2; dx3; dxh_bar; dxI];
end
