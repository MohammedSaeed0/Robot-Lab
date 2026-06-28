%% task1_elastic.m
% T1 (10P): Elastic joint 2-link robot arm
% Compare models WITH and WITHOUT electrical circuit
% for spring constants c = 1000, 0.5, 0.1 N/m
%
% Equations:
%   Electrical: L*di/dt = u - R*i - ku*dphi_m
%   Motor:      Jm*ddphi_m = km*i - dv*dphi_m + c*(phi_l - phi_m)
%   Link:       M(q_l)*ddq_l + C(q_l,dq_l)*dq_l + G(q_l) = c*(phi_m - phi_l)

%% Parameters (from init_exp_fcr.m)
T_s = 0.001;
g_acc = 9.81;

% 2-link robot
m1 = 1; m2 = 1;
l1 = 1; l2 = 1;
lc1 = l1/2; lc2 = l2/2;
h1 = 0.1;
I1zz = 1/12*m1*(l1^2 + h1^2);
I2zz = 1/12*m2*(l2^2 + h1^2);

% Motor
J_m = 0.001;
dv  = 0.1;
R_a = 0.1;
L_a = 0.001;
ku  = 0.01;
km  = 0.2;

% Input voltage and simulation time
u     = [6; 1];
T_end = 20;
dt    = T_s;
t     = (0:dt:T_end)';
N     = length(t);

% DC gain for torque conversion (no electrical circuit)
K_dc = km / R_a;

% Spring constants to test
c_values = [1000, 0.5, 0.1];

% For plotting
all_phl1_full = zeros(N, 3);
all_phl2_full = zeros(N, 3);
all_phl1_simp = zeros(N, 3);
all_phl2_simp = zeros(N, 3);

for c_idx = 1:length(c_values)
    c_spring = c_values(c_idx);
    fprintf('  c = %.1f N/m ... ', c_spring);

    %% Model 1: WITH electrical circuit (10 states)
    % x = [i1 i2 phm1 dphm1 phm2 dphm2 phl1 dphl1 phl2 dphl2]
    x_full = zeros(N, 10);

    for k = 1:N-1
        xk = x_full(k,:);
        k1 = ode_elastic_full(xk, u, c_spring, J_m, dv, R_a, L_a, ku, km, ...
                              m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k2 = ode_elastic_full(xk+dt/2*k1', u, c_spring, J_m, dv, R_a, L_a, ku, km, ...
                              m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k3 = ode_elastic_full(xk+dt/2*k2', u, c_spring, J_m, dv, R_a, L_a, ku, km, ...
                              m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k4 = ode_elastic_full(xk+dt*k3', u, c_spring, J_m, dv, R_a, L_a, ku, km, ...
                              m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        x_full(k+1,:) = xk + dt/6*(k1'+2*k2'+2*k3'+k4');
    end

    %% Model 2: WITHOUT electrical circuit (8 states)
    % x = [phm1 dphm1 phm2 dphm2 phl1 dphl1 phl2 dphl2]
    tau_input = K_dc * u;
    x_simple = zeros(N, 8);
    

    for k = 1:N-1
        xk = x_simple(k,:);
        k1 = ode_elastic_simple(xk, tau_input, c_spring, J_m, dv, ...
                                m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k2 = ode_elastic_simple(xk+dt/2*k1', tau_input, c_spring, J_m, dv, ...
                                m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k3 = ode_elastic_simple(xk+dt/2*k2', tau_input, c_spring, J_m, dv, ...
                                m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        k4 = ode_elastic_simple(xk+dt*k3', tau_input, c_spring, J_m, dv, ...
                                m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
        x_simple(k+1,:) = xk + dt/6*(k1'+2*k2'+2*k3'+k4');
    end

    %% Extract link angles
    phl1_full = x_full(:,7);  phl2_full = x_full(:,9);
    phl1_simp = x_simple(:,5); phl2_simp = x_simple(:,7);
    all_phl1_full(:,c_idx) = phl1_full;
    all_phl2_full(:,c_idx) = phl2_full;
    all_phl1_simp(:,c_idx) = phl1_simp;
    all_phl2_simp(:,c_idx) = phl2_simp;

    %% Measured spring torques
    tau_s1 = c_spring*(x_full(:,3) - x_full(:,7));
    tau_s2 = c_spring*(x_full(:,5) - x_full(:,9));

    %% Plot comparison
    fig = figure('Name', sprintf('T1: c = %.1f', c_spring), ...
                 'Position', [50+200*(c_idx-1) 100 700 550]);

    subplot(2,1,1);
    plot(t, phl1_full, 'b-', 'LineWidth', 1.2); hold on;
    plot(t, phl1_simp, 'r--', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\phi_{l,1} [rad]');
    title(sprintf('Joint 1 Link Angle  (c = %.1f N/m)', c_spring));
    legend('With Electrical Circuit', 'Without Electrical Circuit', 'Location', 'best');
    grid on;

    subplot(2,1,2);
    plot(t, phl2_full, 'b-', 'LineWidth', 1.2); hold on;
    plot(t, phl2_simp, 'r--', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\phi_{l,2} [rad]');
    title(sprintf('Joint 2 Link Angle  (c = %.1f N/m)', c_spring));
    legend('With Electrical Circuit', 'Without Electrical Circuit', 'Location', 'best');
    grid on;

    saveas(fig, sprintf('figures/t1_c%g.png', c_spring));

    if c_spring == 1000
        fprintf('link angles at t=20: [%.3f, %.3f]\n', phl1_full(end), phl2_full(end));
    else
        fprintf('done\n');
    end

end

%% Combined figure
fig_combined = figure('Name', 'T1: Combined', 'Position', [50 100 1400 550]);

for c_idx = 1:length(c_values)
    c_spring = c_values(c_idx);

    subplot(2, 3, c_idx);
    plot(t, all_phl1_full(:,c_idx), 'b-', 'LineWidth', 1.2); hold on;
    plot(t, all_phl1_simp(:,c_idx), 'r--', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\phi_{l,1} [rad]');
    title(sprintf('Joint 1 Link Angle  (c = %.1f N/m)', c_spring));
    legend('With Electrical Circuit', 'Without Electrical Circuit', 'Location', 'best');
    grid on;

    subplot(2, 3, c_idx+3);
    plot(t, all_phl2_full(:,c_idx), 'b-', 'LineWidth', 1.2); hold on;
    plot(t, all_phl2_simp(:,c_idx), 'r--', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\phi_{l,2} [rad]');
    title(sprintf('Joint 2 Link Angle  (c = %.1f N/m)', c_spring));
    legend('With Electrical Circuit', 'Without Electrical Circuit', 'Location', 'best');
    grid on;
end

saveas(fig_combined, 'figures/t1_combined.png');

%% ===== Local functions =====

function dxdt = ode_elastic_full(x, u, c, Jm, dv, Ra, La, ku, km, ...
                                  m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc)
    % WITH electrical circuit  (10 states)
    i1=x(1);  i2=x(2);
    phm1=x(3); dphm1=x(4); phm2=x(5); dphm2=x(6);
    phl1=x(7); dphl1=x(8); phl2=x(9); dphl2=x(10);

    % Electrical
    di1 = (u(1) - Ra*i1 - ku*dphm1)/La;
    di2 = (u(2) - Ra*i2 - ku*dphm2)/La;

    % Motor torque
    tm1 = km*i1;  tm2 = km*i2;

    % Motor side
    ddphm1 = (tm1 - dv*dphm1 + c*(phl1-phm1))/Jm;
    ddphm2 = (tm2 - dv*dphm2 + c*(phl2-phm2))/Jm;

    % Link side  (2-link dynamics)
    tau_s = [c*(phm1-phl1); c*(phm2-phl2)];
    q  = [phl1; phl2];
    dq = [dphl1; dphl2];
    [M, C_mat, G] = dynamics_2link(q, dq, m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
    ddq = M \ (tau_s - C_mat*dq - 0.5*dq - G);

    dxdt = [di1; di2; dphm1; ddphm1; dphm2; ddphm2; dphl1; ddq(1); dphl2; ddq(2)];
end

function dxdt = ode_elastic_simple(x, tau, c, Jm, dv, ...
                                    m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc)
    % WITHOUT electrical circuit  (8 states)
    phm1=x(1); dphm1=x(2); phm2=x(3); dphm2=x(4);
    phl1=x(5); dphl1=x(6); phl2=x(7); dphl2=x(8);

    % Motor side (direct torque input)
    ddphm1 = (tau(1) - dv*dphm1 + c*(phl1-phm1))/Jm;
    ddphm2 = (tau(2) - dv*dphm2 + c*(phl2-phm2))/Jm;

    % Link side
    tau_s = [c*(phm1-phl1); c*(phm2-phl2)];
    q  = [phl1; phl2];
    dq = [dphl1; dphl2];
    [M, C_mat, G] = dynamics_2link(q, dq, m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc);
    ddq = M \ (tau_s - C_mat*dq - 0.5*dq - G);

    dxdt = [dphm1; ddphm1; dphm2; ddphm2; dphl1; ddq(1); dphl2; ddq(2)];
end

function [M, C, G] = dynamics_2link(q, dq, m1, m2, l1, lc1, lc2, I1zz, I2zz, g_acc)
    q2  = q(2);
    dq1 = dq(1);
    dq2 = dq(2);

    % Mass matrix (from Stateflow M_matrix)
    t2 = cos(q2);
    t4 = m2*lc2^2;
    t5 = l1*lc2*m2*t2;
    t6 = I2zz + t4 + t5;
    M = [I1zz + t5 + t6 + l1^2*m2 + lc1^2*m1, t6;
         t6, I2zz + t4];

    % Coriolis matrix (from Stateflow C_matrix)
    h = l1*lc2*m2*sin(q2);
    C = [-dq2*h,  -(dq1+dq2)*h;
          dq1*h,   0];

    % Gravity vector (from Stateflow G_matrix)
    q1 = q(1);
    G = [g_acc*m2*(l1*cos(q1) + lc2*cos(q1+q2)) + g_acc*lc1*m1*cos(q1);
         g_acc*lc2*m2*cos(q1+q2)];
end
