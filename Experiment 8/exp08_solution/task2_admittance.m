%% task2_admittance.m
% T2 (10P): Admittance control for simplified elastic 1-link robot arm
%
% System (from required_blocks.slx "simplified elastic link"):
%   Motor: Jm*ddphi_m = tau_m - dv*dphi_m + c*(phi_l - phi_m)
%   Link:  Jl*ddphi_l = c*(phi_m - phi_l) - m*g*l*sin(phi_l) + tau_ext
%
% Admittance control:
%   phi_ref = x_Ed + integral( a_mech * (Fd - Fk) ) dt
%   tau_m   = PID(phi_ref - phi_l) + gravity_compensation
%
% Starred items:
%   - Screenshot of block diagram
%   - Comparison for a_mech = 0.1 vs 0.5 rad/(N*s)

%% Parameters
T_s   = 0.001;
g_acc = 9.81;

J_m  = 0.001;
dv   = 0.1;
m    = 1;
l    = 0.1375;
J_l  = m*l^2;
c_m  = 1000;

% Admittance control settings
x_E_d = 0;
F_d   = 0.5;   % Nominal contact force [N]

T_end = 10;
dt    = T_s;
t     = (0:dt:T_end)';
N     = length(t);

% Admittance values to compare
a_values = [0.1, 0.5];

% PID gains (tuned for minimal oscillation at a_mech=0.1)
Kp = 20;  Ki = 5;  Kd = 0.5;

for a_idx = 1:length(a_values)
    a_mech = a_values(a_idx);
    fprintf('  a_mech = %.1f rad/(N*s) ... ', a_mech);

    % States: [phi_m, dphi_m, phi_l, dphi_l, x_EA, int_err]
    x  = zeros(N, 6);
    tau_m_log = zeros(N,1);
    Fk_log    = zeros(N,1);
    e_prev    = 0;

    for k = 1:N-1
        phi_m  = x(k,1); dphi_m = x(k,2);
        phi_l  = x(k,3); dphi_l = x(k,4);
        x_EA   = x(k,5);
        int_e  = x(k,6);

        % Contact force (spring torque)
        Fk = c_m*(phi_m - phi_l);
        Fk_log(k) = Fk;

        % Admittance: position correction from force error
        dF      = F_d - Fk;
        dx_EA   = a_mech * dF;

        % Position reference
        phi_ref = x_E_d + x_EA;

        % Position error (link angle vs reference)
        e = phi_ref - phi_l;

        % PID controller
        de = (e - e_prev)/dt;
        tau_PID = Kp*e + Ki*int_e + Kd*de;
        e_prev = e;

        % Gravity compensation
        g_comp = m*g_acc*l*sin(phi_l);

        % Total motor torque
        tau_m = tau_PID + g_comp;
        tau_m_log(k) = tau_m;

        %% Plant dynamics (RK4 on the 4 mechanical states)
        s = [phi_m; dphi_m; phi_l; dphi_l];
        f = @(s_) plant_1link_elastic(s_, tau_m, 0, J_m, dv, J_l, c_m, m, l, g_acc);
        rk1 = f(s);
        rk2 = f(s + dt/2*rk1);
        rk3 = f(s + dt/2*rk2);
        rk4 = f(s + dt*rk3);
        s_new = s + dt/6*(rk1 + 2*rk2 + 2*rk3 + rk4);

        x(k+1,1:4) = s_new';
        x(k+1,5)   = x_EA + dt*dx_EA;
        x(k+1,6)   = int_e + dt*e;
    end
    Fk_log(N) = c_m*(x(N,1) - x(N,3));
    tau_m_log(N) = tau_m_log(N-1);

    %% Plots
    fig = figure('Name', sprintf('T2: a = %.1f', a_mech), ...
                 'Position', [50+400*(a_idx-1) 100 650 700]);

    subplot(4,1,1);
    plot(t, x(:,3), 'b-', 'LineWidth', 1.2); hold on;
    plot(t, x(:,5), 'r--', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('[rad]');
    title(sprintf('Link Angle & Reference  (a_{mech}=%.1f)', a_mech));
    legend('\phi_l', '\phi_{ref}', 'Location', 'best');
    grid on;

    subplot(4,1,2);
    plot(t, Fk_log, 'b-', 'LineWidth', 1.2); hold on;
    yline(F_d, 'k--', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('F_k [Nm]');
    title('Contact Force (Spring Torque)');
    legend('F_k', 'F_d = 0.5 N', 'Location', 'best');
    grid on;

    subplot(4,1,3);
    plot(t, tau_m_log, 'b-', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\tau_m [Nm]');
    title('Motor Torque');
    grid on;

    subplot(4,1,4);
    plot(t, x(:,1), 'b-', 'LineWidth', 1); hold on;
    plot(t, x(:,3), 'r-', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('[rad]');
    title('Motor vs Link Angle');
    legend('\phi_m', '\phi_l', 'Location', 'best');
    grid on;

    saveas(fig, sprintf('t2_amech%g.png', a_mech*10));
    fprintf('done\n');
end

%% Combined comparison figure
fig_cmp = figure('Name', 'T2: Admittance Comparison', 'Position', [100 50 750 500]);

for a_idx = 1:2
    a_mech = a_values(a_idx);

    % Re-run simulation for combined plot
    x = zeros(N,6);
    Fk_log = zeros(N,1);
    e_prev = 0;

    for k = 1:N-1
        phi_m = x(k,1); dphi_m = x(k,2);
        phi_l = x(k,3); dphi_l = x(k,4);
        x_EA  = x(k,5); int_e  = x(k,6);

        Fk = c_m*(phi_m - phi_l);
        Fk_log(k) = Fk;
        dF = F_d - Fk;
        dx_EA = a_mech*dF;
        phi_ref = x_E_d + x_EA;
        e = phi_ref - phi_l;
        de = (e - e_prev)/dt;
        tau_m = Kp*e + Ki*int_e + Kd*de + m*g_acc*l*sin(phi_l);
        e_prev = e;

        s = [phi_m; dphi_m; phi_l; dphi_l];
        f = @(s_) plant_1link_elastic(s_, tau_m, 0, J_m, dv, J_l, c_m, m, l, g_acc);
        rk1=f(s); rk2=f(s+dt/2*rk1); rk3=f(s+dt/2*rk2); rk4=f(s+dt*rk3);
        x(k+1,1:4) = (s + dt/6*(rk1+2*rk2+2*rk3+rk4))';
        x(k+1,5) = x_EA + dt*dx_EA;
        x(k+1,6) = int_e + dt*e;
    end
    Fk_log(N) = c_m*(x(N,1)-x(N,3));

    subplot(2,1,1);
    plot(t, x(:,3), 'LineWidth', 1.2); hold on;
    subplot(2,1,2);
    plot(t, Fk_log, 'LineWidth', 1.2); hold on;
end

subplot(2,1,1);
xlabel('Time [s]'); ylabel('\phi_l [rad]');
title('Link Angle Comparison');
legend('a_{mech}=0.1', 'a_{mech}=0.5', 'Location', 'best');
grid on;

subplot(2,1,2);
yline(F_d, 'k--', 'LineWidth', 1);
xlabel('Time [s]'); ylabel('F_k [Nm]');
title('Contact Force Comparison');
legend('a_{mech}=0.1', 'a_{mech}=0.5', 'F_d', 'Location', 'best');
grid on;

saveas(fig_cmp, 't2_comparison.png');

%% ===== Local functions =====

function ds = plant_1link_elastic(s, tau_m, tau_ext, Jm, dv, Jl, c, m, l, g_acc)
    phi_m  = s(1); dphi_m = s(2);
    phi_l  = s(3); dphi_l = s(4);

    % Motor: Jm*ddphi_m = tau_m - dv*dphi_m + c*(phi_l - phi_m)
    ddphi_m = (tau_m - dv*dphi_m + c*(phi_l - phi_m))/Jm;

    % Link: Jl*ddphi_l = c*(phi_m - phi_l) - m*g*l*sin(phi_l) + tau_ext
    ddphi_l = (c*(phi_m - phi_l) - m*g_acc*l*sin(phi_l) + tau_ext)/Jl;

    ds = [dphi_m; ddphi_m; dphi_l; ddphi_l];
end
