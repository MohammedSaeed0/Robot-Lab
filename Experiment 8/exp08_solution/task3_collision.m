%% task3_collision.m
% T3 (10P): Inverse dynamics collision detection + velocity observer
% for the rigid 1-link robot arm
%
% System (from required_blocks.slx "simplified stiff link"):
%   Jl*ddphi = tau_m + tau_ext - m*g*l*sin(phi) - dv*dphi
%
% Task:
%   a) tau_m = 1 Nm (constant)
%   b) tau_ext = step(t=5, 0->1)
%   c) Estimate velocity/acceleration via Discrete Derivative only
%   d) Add noise (mean=0, var=1e-8) to angle measurement
%
% Methods:
%   1) Inverse dynamics: tau_ext_hat = tau_m - Jl*ddphi - m*g*l*sin(phi) - dv*dphi
%   2) Velocity observer (section 2.5.4 of script)
%
% Starred items:
%   - Block diagram screenshot
%   - Plots of estimated velocity and torque; judge collision detectability

%% Parameters
T_s   = 0.001;
g_acc = 9.81;

m  = 1;
l  = 0.1375;
J_l = m*l^2;
dv = 0.1;

tau_m_val = 1;     % constant motor torque [Nm]
t_step   = 5;     % step time for external torque [s]
tau_ext_step = 1;  % step amplitude [Nm]

T_end = 10;
dt    = T_s;
t     = (0:dt:T_end)';
N     = length(t);

%% Simulate the plant
phi     = zeros(N,1);
dphi    = zeros(N,1);

for k = 1:N-1
    tex = (t(k) >= t_step)*tau_ext_step;

    f = @(s) [s(2);
              (tau_m_val + tex - m*g_acc*l*sin(s(1)) - dv*s(2))/J_l];

    s = [phi(k); dphi(k)];
    rk1=f(s); rk2=f(s+dt/2*rk1); rk3=f(s+dt/2*rk2); rk4=f(s+dt*rk3);
    s_new = s + dt/6*(rk1+2*rk2+2*rk3+rk4);

    phi(k+1)  = s_new(1);
    dphi(k+1) = s_new(2);
end

% True external torque for reference
tau_ext_true = zeros(N,1);
tau_ext_true(t >= t_step) = tau_ext_step;

%% Run analysis for: (1) no noise, (2) with noise
noise_labels = {'No Noise', 'With Noise (var=10^{-8})'};
noise_var    = [0, 1e-8];

for nc = 1:2
    fprintf('  %s ... ', noise_labels{nc});

    % Measured angle (add noise if requested)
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

    %% Method 1: Inverse dynamics collision detection (eq 2.8)
    %  tau_ext_hat = tau_m - Jl*ddphi - m*g*l*sin(phi) - dv*dphi
    tau_ext_inv = -1*(tau_m_val - J_l*ddphi_dd - m*g_acc*l*sin(phi_meas) - dv*dphi_dd);

    %% Method 2: Velocity observer (section 2.5.4)
    %  Observer states: dphi_hat (estimated velocity), r_hat (estimated ext torque)
    %
    %  dphi_hat_dot = Jl^(-1) * (tau_m - m*g*l*sin(phi) - dv*dphi_hat - r_hat)
    %  r_hat = K_O * (dphi_hat - dphi_meas)
    %
    %  The key advantage: only ONE derivative needed (dphi_dd), not two.

    K_O = 0.05;   % observer gain (trade-off: larger = faster but noisier)

    dphi_hat = zeros(N,1);
    r_hat    = zeros(N,1);

    for k = 1:N-1
        % Observer residual (estimated external torque)
        r_hat(k) = K_O*(dphi_dd(k) - dphi_hat(k));

        % Observer model: estimated acceleration
        ddphi_hat = (tau_m_val - m*g_acc*l*sin(phi_meas(k)) - dv*dphi_hat(k) + r_hat(k))/J_l;

        % Integrate estimated velocity
        dphi_hat(k+1) = dphi_hat(k) + dt*ddphi_hat;
    end
    r_hat(N) = K_O*(dphi_hat(N) - dphi_dd(N));

    %% Plots
    fig = figure('Name', sprintf('T3: %s', noise_labels{nc}), ...
                 'Position', [50+450*(nc-1) 50 650 750]);

    % Subplot 1: Estimated Velocity
    subplot(3,1,1);
    plot(t, dphi, 'k-', 'LineWidth', 1.2); hold on;
    plot(t, dphi_dd, 'b-', 'LineWidth', 0.5);
    plot(t, dphi_hat, 'r-', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('d\phi/dt [rad/s]');
    title(sprintf('Estimated Velocity - %s', noise_labels{nc}));
    legend('True', 'Discrete Derivative', 'Velocity Observer', 'Location', 'best');
    grid on;
    if noise_var(nc) > 0
        ylim([min(dphi)-2 max(dphi)+2]);
    end

    % Subplot 2: Estimated External Torque
    subplot(3,1,2);
    plot(t, tau_ext_true, 'k--', 'LineWidth', 1.5); hold on;
    plot(t, tau_ext_inv, 'b-', 'LineWidth', 0.5);
    plot(t, r_hat, 'r-', 'LineWidth', 1.2);
    xlabel('Time [s]'); ylabel('\tau_{ext} [Nm]');
    title(sprintf('Estimated External Torque - %s', noise_labels{nc}));
    legend('True \tau_{ext}', 'Inverse Dynamics', 'Velocity Observer', 'Location', 'best');
    grid on;
    if noise_var(nc) > 0
        ylim([-2 3]);
    end

    % Subplot 3: Joint Angle
    subplot(3,1,3);
    plot(t, phi_meas, 'b-', 'LineWidth', 1);
    xlabel('Time [s]'); ylabel('\phi [rad]');
    title('Joint Angle (Measured)');
    grid on;

    saveas(fig, sprintf('figures/t3_%s.png', lower(strrep(noise_labels{nc},' ','_'))));
    fprintf('done\n');
end

%% Additional: Comparison of K_O values (with noise)
rng(42);
phi_meas_n = phi + sqrt(1e-8)*randn(N,1);

dphi_dd_n = [0; diff(phi_meas_n)/dt];

fig_ko = figure('Name', 'T3: Observer Gain Comparison', 'Position', [100 100 700 500]);
K_O_vals = [0.01, 0.05, 0.2];
colors   = {'b', 'r', 'g'};

for ki = 1:length(K_O_vals)
    K_O = K_O_vals(ki);
    dphi_hat = zeros(N,1);
    r_hat    = zeros(N,1);

    for k = 1:N-1
        r_hat(k) = K_O*(dphi_hat(k) - dphi_dd_n(k));
        ddphi_hat = (tau_m_val - m*g_acc*l*sin(phi_meas_n(k)) - dv*dphi_hat(k) - r_hat(k))/J_l;
        dphi_hat(k+1) = dphi_hat(k) + dt*ddphi_hat;
    end
    r_hat(N) = K_O*(dphi_hat(N) - dphi_dd_n(N));

    subplot(2,1,1);
    plot(t, dphi_hat, colors{ki}, 'LineWidth', 1.2); hold on;
    subplot(2,1,2);
    plot(t, r_hat, colors{ki}, 'LineWidth', 1.2); hold on;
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
