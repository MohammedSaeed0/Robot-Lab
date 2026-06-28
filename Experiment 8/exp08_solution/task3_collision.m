%% task3_collision.m
% T3 (10P): Inverse dynamics collision detection + velocity observer
% for the rigid 1-link robot arm

%% Parameters
T_s   = 0.001;
g_acc = 9.81;

m   = 1;
l   = 0.1375;
J_l = m*l^2;
dv  = 0.1;

tau_m_val    = 1;
t_step       = 5;
tau_ext_step = 1;

T_end = 10;
dt    = T_s;
t     = (0:dt:T_end)';
N     = length(t);

%% Simulate the plant
phi  = zeros(N,1);
dphi = zeros(N,1);

for k = 1:N-1
    tex = (t(k) >= t_step)*tau_ext_step;
    f   = @(s) [s(2); (tau_m_val + tex - m*g_acc*l*sin(s(1)) - dv*s(2))/J_l];
    s   = [phi(k); dphi(k)];
    rk1 = f(s); rk2 = f(s+dt/2*rk1); rk3 = f(s+dt/2*rk2); rk4 = f(s+dt*rk3);
    s_new     = s + dt/6*(rk1+2*rk2+2*rk3+rk4);
    phi(k+1)  = s_new(1);
    dphi(k+1) = s_new(2);
end

tau_ext_true = zeros(N,1);
tau_ext_true(t >= t_step) = tau_ext_step;

if ~exist('figures', 'dir'); mkdir('figures'); end

%% Run analysis for: (1) no noise, (2) with noise
noise_labels = {'No Noise', 'With Noise (var=10^{-8})'};
noise_var    = [0, 1e-8];

for nc = 1:2
    fprintf('  %s ... ', noise_labels{nc});

    if noise_var(nc) > 0
        rng(42);
        phi_meas = phi + sqrt(noise_var(nc))*randn(N,1);
    else
        phi_meas = phi;
    end

    %% Discrete Derivative: velocity
    dphi_dd = zeros(N,1);
    for k = 2:N
        dphi_dd(k) = (phi_meas(k) - phi_meas(k-1))/dt;
    end

    %% Discrete Derivative: acceleration
    ddphi_dd = zeros(N,1);
    for k = 2:N
        ddphi_dd(k) = (dphi_dd(k) - dphi_dd(k-1))/dt;
    end

    %% Method 1: Inverse dynamics
    tau_ext_inv = -1*(tau_m_val - J_l*ddphi_dd - m*g_acc*l*sin(phi_meas) - dv*dphi_dd);

    %% Method 2: Velocity observer with RK4
    K_O      = 0.05;
    dphi_hat = zeros(N,1);
    r_hat    = zeros(N,1);

    for k = 1:N-1
        phi_k    = phi_meas(k);
        dphi_k   = dphi_dd(k);

        % Observer dynamics function: state is dphi_hat
        % r_hat computed algebraically: -K_O*(dphi_hat - dphi_dd)
        f_obs = @(dph) obs_dynamics(dph, tau_m_val, K_O, ...
                                     m, l, g_acc, dv, J_l, ...
                                     phi_k, dphi_k);

        xk  = dphi_hat(k);
        rk1 = f_obs(xk);
        rk2 = f_obs(xk + dt/2*rk1);
        rk3 = f_obs(xk + dt/2*rk2);
        rk4 = f_obs(xk + dt*rk3);

        dphi_hat(k+1) = xk + dt/6*(rk1 + 2*rk2 + 2*rk3 + rk4);
        r_hat(k)      = -K_O*(dphi_hat(k) - dphi_k);
    end
    r_hat(N) = -K_O*(dphi_hat(N) - dphi_dd(N));

    %% Plots
    fig = figure('Name', sprintf('T3: %s', noise_labels{nc}), ...
                 'Position', [50+450*(nc-1) 50 650 750]);

    subplot(3,1,1);
    plot(t, dphi,     'k-', 'LineWidth', 1.2); hold on;
    plot(t, dphi_dd,  'b-', 'LineWidth', 0.5);
    plot(t, dphi_hat, 'r-', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('d\phi/dt [rad/s]');
    title(sprintf('Estimated Velocity - %s', noise_labels{nc}));
    legend('True', 'Discrete Derivative', 'Velocity Observer', 'Location', 'best');
    grid on;
    if noise_var(nc) > 0
        ylim([min(dphi)-2 max(dphi)+2]);
    end

    subplot(3,1,2);
    plot(t, tau_ext_true, 'k--', 'LineWidth', 1.5); hold on;
    plot(t, tau_ext_inv,  'b-',  'LineWidth', 0.5);
    plot(t, r_hat,        'r-',  'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\tau_{ext} [Nm]');
    title(sprintf('Estimated External Torque - %s', noise_labels{nc}));
    legend('True \tau_{ext}', 'Inverse Dynamics', 'Velocity Observer', 'Location', 'best');
    grid on;
    if noise_var(nc) > 0
        ylim([-2 3]);
    end

    subplot(3,1,3);
    plot(t, phi_meas, 'b-', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('\phi [rad]');
    title('Joint Angle (Measured)');
    grid on;

    saveas(fig, sprintf('figures/t3_%s.png', ...
           lower(strrep(noise_labels{nc},' ','_'))));
    fprintf('done\n');
end

%% K_O comparison (with noise)
rng(42);
phi_meas_n = phi + sqrt(1e-8)*randn(N,1);
dphi_dd_n  = [0; diff(phi_meas_n)/dt];

fig_ko   = figure('Name', 'T3: Observer Gain Comparison', 'Position', [100 100 700 500]);
K_O_vals = [0.01, 0.05, 0.2];
colors   = {'b', 'r', 'g'};

for ki = 1:length(K_O_vals)
    K_O        = K_O_vals(ki);
    dphi_hat_n = zeros(N,1);
    r_hat_n    = zeros(N,1);

    for k = 1:N-1
        phi_k  = phi_meas_n(k);
        dphi_k = dphi_dd_n(k);

        f_obs = @(dph) obs_dynamics(dph, tau_m_val, K_O, ...
                                     m, l, g_acc, dv, J_l, ...
                                     phi_k, dphi_k);

        xk  = dphi_hat_n(k);
        rk1 = f_obs(xk);
        rk2 = f_obs(xk + dt/2*rk1);
        rk3 = f_obs(xk + dt/2*rk2);
        rk4 = f_obs(xk + dt*rk3);

        dphi_hat_n(k+1) = xk + dt/6*(rk1 + 2*rk2 + 2*rk3 + rk4);
        r_hat_n(k)      = -K_O*(dphi_hat_n(k) - dphi_k);
    end
    r_hat_n(N) = -K_O*(dphi_hat_n(N) - dphi_dd_n(N));

    subplot(2,1,1);
    plot(t, dphi_hat_n, colors{ki}, 'LineWidth', 1.2); hold on;
    subplot(2,1,2);
    plot(t, r_hat_n, colors{ki}, 'LineWidth', 1.2); hold on;
end

subplot(2,1,1);
plot(t, dphi, 'k--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('d\phi/dt [rad/s]');
title('Velocity Observer: Effect of K_O (with noise)');
legend('K_O=0.01', 'K_O=0.05', 'K_O=0.2', 'True', 'Location', 'best');
grid on; ylim([min(dphi)-1 max(dphi)+1]);

subplot(2,1,2);
plot(t, tau_ext_true, 'k--', 'LineWidth', 1.5);
xlabel('Time [s]'); ylabel('\tau_{ext} [Nm]');
title('External Torque Estimate: Effect of K_O');
legend('K_O=0.01', 'K_O=0.05', 'K_O=0.2', 'True', 'Location', 'best');
grid on; ylim([-0.5 2]);

saveas(fig_ko, 'figures/t3_ko_comparison.png');

%% ===== Local functions =====

function dphi_hat_dot = obs_dynamics(dphi_hat, tau_m, K_O, ...
                                      m, l, g_acc, dv, J_l, ...
                                      phi_meas, dphi_meas)
    r_hat        = -K_O*(dphi_hat - dphi_meas);
    dphi_hat_dot = (tau_m - m*g_acc*l*sin(phi_meas) - dv*dphi_hat + r_hat)/J_l;
end