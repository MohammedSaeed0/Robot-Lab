%% task2_admittance.m
% T2 (10P): Admittance control for simplified elastic 1-link robot arm

%% Parameters
T_s   = 0.001;
g_acc = 9.81;

J_m  = 0.001;
dv   = 0.1;
m    = 1;
l    = 0.1375;
J_l  = m*l^2;
c_m  = 1000;

x_E_d = 0;
F_d   = 0.5;

T_end = 6;
dt    = T_s;
t     = (0:dt:T_end)';
N     = length(t);

a_values = [0.1, 0.5];

% PID gains matching Simulink
Kp = 5; Ki = 2; Kd = 0.1; N_f = 50;

% Desired torque
tau_d = F_d * l;

% Storage for combined figure
all_phi_l = zeros(N, 2);
all_Fk    = zeros(N, 2);
all_tau_m = zeros(N, 2);
all_phi_m = zeros(N, 2);
all_x_EA  = zeros(N, 2);

if ~exist('figures', 'dir'); mkdir('figures'); end

for a_idx = 1:length(a_values)
    a_mech = a_values(a_idx);
    fprintf('  a_mech = %.1f rad/(N*s) ... ', a_mech);

    % States: [phi_m, dphi_m, phi_l, dphi_l, x_EA, int_e, d_filt]
    x         = zeros(N, 7);
    tau_m_log = zeros(N, 1);
    Fk_log    = zeros(N, 1);

    for k = 1:N-1
        xk = x(k,:)';

        f   = @(x_) full_system(x_, F_d, x_E_d, a_mech, Kp, Ki, Kd, N_f, ...
                                 J_m, dv, J_l, c_m, m, l, g_acc);
        rk1 = f(xk);
        rk2 = f(xk + dt/2*rk1);
        rk3 = f(xk + dt/2*rk2);
        rk4 = f(xk + dt*rk3);
        x(k+1,:) = (xk + dt/6*(rk1 + 2*rk2 + 2*rk3 + rk4))';

        Fk_log(k)    = c_m*(x(k,1) - x(k,3)) / l;
        tau_m_log(k) = compute_tau(x(k,:)', F_d, x_E_d, a_mech, Kp, Ki, Kd, N_f, ...
                                    c_m, m, l, g_acc);
    end

    Fk_log(N)    = c_m*(x(N,1) - x(N,3)) / l;
    tau_m_log(N) = tau_m_log(N-1);

    all_phi_l(:,a_idx) = x(:,3);
    all_Fk(:,a_idx)    = Fk_log;
    all_tau_m(:,a_idx) = tau_m_log;
    all_phi_m(:,a_idx) = x(:,1);
    all_x_EA(:,a_idx)  = x(:,5);

    %% Individual figure
    fig = figure('Name', sprintf('T2: a = %.1f', a_mech), ...
                 'Position', [50+400*(a_idx-1) 100 650 700]);

    subplot(4,1,1);
    plot(t, x(:,3), 'b-', 'LineWidth', 1.2); hold on;
    plot(t, x(:,5), 'r--', 'LineWidth', 1);
    xlabel('$t$ [s]', 'Interpreter', 'latex');
    ylabel('$\phi_{l}$[rad]', 'Interpreter', 'latex');
    title(['Link Angle \& Reference $(a_{\mathrm{mech}}=' sprintf('%.1f', a_mech) ...
       '\,\mathrm{rad/(N{\cdot}s)})$'], 'Interpreter', 'latex');
    legend({'$\phi_l$', '$\phi_{l,\mathrm{ref}}$'}, ...
           'Interpreter', 'latex', 'Location', 'best');
    grid on;

    subplot(4,1,2);
    plot(t, Fk_log, 'b-', 'LineWidth', 1.2); hold on;
    yline(F_d, 'k--', 'LineWidth', 1);
    xlabel('$t$ [s]', 'Interpreter', 'latex');
    ylabel('$F_k$ [N]', 'Interpreter', 'latex');
    title('Contact Force', 'Interpreter', 'latex');
    legend({'$F_k$', '$F_d = 0.5$ N'}, ...
           'Interpreter', 'latex', 'Location', 'best');
    grid on;

    subplot(4,1,3);
    plot(t, tau_m_log, 'b-', 'LineWidth', 1.2); hold on;
    yline(tau_d, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1);
    xlabel('$t$ [s]', 'Interpreter', 'latex');
    ylabel('$\tau_m$ [Nm]', 'Interpreter', 'latex');
    title('Motor Torque', 'Interpreter', 'latex');
    legend({'$\tau_m$', sprintf('$\\tau_d = F_d \\cdot l = %.4f$ Nm', tau_d)}, ...
           'Interpreter', 'latex', 'Location', 'best');
    grid on;

    subplot(4,1,4);
    plot(t, x(:,1), 'b--', 'LineWidth', 1.5); hold on;
    plot(t, x(:,3), 'r-',  'LineWidth', 1);
    xlabel('$t$ [s]', 'Interpreter', 'latex');
    ylabel('$\phi_{l}$[rad]', 'Interpreter', 'latex');
    title('Motor vs.\ Link Angle', 'Interpreter', 'latex');
    legend({'$\phi_m$', '$\phi_l$'}, ...
           'Interpreter', 'latex', 'Location', 'best');
    grid on;

    saveas(fig, sprintf('figures/t2_amech%g.png', a_mech*10));
    fprintf('done\n');
end

%% Combined comparison figure
fig_cmp = figure('Name', 'T2: Admittance Comparison', 'Position', [100 50 750 500]);

subplot(2,1,1);
plot(t, all_phi_l(:,1), 'b-', 'LineWidth', 1.2); hold on;
plot(t, all_phi_l(:,2), 'r-', 'LineWidth', 1.2);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\phi_l$ [rad]', 'Interpreter', 'latex');
title('Link Angle Comparison', 'Interpreter', 'latex');
legend({'$a_{\mathrm{mech}}=0.1\,\mathrm{rad/(N{\cdot}s)}$', ...
        '$a_{\mathrm{mech}}=0.5\,\mathrm{rad/(N{\cdot}s)}$'}, ..., 
       'Interpreter', 'latex', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(t, all_Fk(:,1), 'b-', 'LineWidth', 1.2); hold on;
plot(t, all_Fk(:,2), 'r-', 'LineWidth', 1.2);
yline(F_d, 'k--', 'LineWidth', 1);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$F_k$ [N]', 'Interpreter', 'latex');
title('Contact Force Comparison', 'Interpreter', 'latex');
legend({'$a_{\mathrm{mech}}=0.1\,\mathrm{rad/(N{\cdot}s)}$', ...
        '$a_{\mathrm{mech}}=0.5\,\mathrm{rad/(N{\cdot}s)}$', '$F_d$'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;

saveas(fig_cmp, 'figures/t2_comparison.png');

%% ===== Local functions =====

function dxdt = full_system(x, F_d, x_E_d, a_mech, Kp, Ki, Kd, N_f, ...
                             J_m, dv, J_l, c_m, m, l, g_acc)
    phi_m  = x(1); dphi_m = x(2);
    phi_l  = x(3); dphi_l = x(4);
    x_EA   = x(5);
    int_e  = x(6);
    d_filt = x(7);

    Fk = c_m*(phi_m - phi_l) / l;

    dx_EA = a_mech * (F_d - Fk);

    phi_ref = x_E_d + x_EA;
    e = phi_ref - phi_l;

    d_filt_dot  = -N_f*d_filt + N_f*e;
    de_filtered = Kd*N_f*(e - d_filt);

    tau_PID = Kp*e + Ki*int_e + de_filtered;

    g_comp = m*g_acc*l*sin(phi_l);
    tau_m  = tau_PID + g_comp;

    ddphi_m = (tau_m - dv*dphi_m + c_m*(phi_l - phi_m))/J_m;
    ddphi_l = (c_m*(phi_m - phi_l) - m*g_acc*l*sin(phi_l))/J_l;

    dxdt = [dphi_m; ddphi_m; dphi_l; ddphi_l; dx_EA; e; d_filt_dot];
end

function tau_m = compute_tau(x, F_d, x_E_d, a_mech, Kp, Ki, Kd, N_f, ...
                              c_m, m, l, g_acc)
    phi_m  = x(1); phi_l = x(3);
    x_EA   = x(5); int_e = x(6); d_filt = x(7);

    Fk      = c_m*(phi_m - phi_l) / l;
    phi_ref = x_E_d + x_EA;
    e       = phi_ref - phi_l;
    de_filtered = Kd*N_f*(e - d_filt);
    tau_PID = Kp*e + Ki*int_e + de_filtered;
    g_comp  = m*g_acc*l*sin(phi_l);
    tau_m   = tau_PID + g_comp;
end