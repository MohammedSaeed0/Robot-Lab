%% Plot Task 3 figures from Simulink data
if ~exist('figures', 'dir'); mkdir('figures'); end

%% Load data - No Noise
load('out_no_noise.mat');
t               = out_no_noise.tout;
q_l_dot         = out_no_noise.q_l_dot;
dis_q_l_dot     = out_no_noise.dis_q_l_dot;
q_l_dot_est_VO  = out_no_noise.q_l_dot_est_VO;
tau_ext_true    = out_no_noise.tau_ext_true;
tau_ext_est_ID  = out_no_noise.tau_ext_est_ID;
tau_ext_est_VO  = out_no_noise.tau_ext_est_VO;
q_l_meas        = out_no_noise.q_l_meas;

%% Plot - No Noise
fig = figure('Name', 'T3: No Noise', 'Position', [50 50 650 750]);

subplot(2,1,1);
plot(t, q_l_dot,       'b-',  'LineWidth', 1.5); hold on;
plot(t, dis_q_l_dot,   '--',  'LineWidth', 1.2, 'Color', [0.929 0.694 0.125]);
plot(t, q_l_dot_est_VO,'r-',  'LineWidth', 1.2);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\dot{\phi}$ [rad/s]', 'Interpreter', 'latex');
title('Estimated Velocity -- No Noise', 'Interpreter', 'latex');
legend({'True', 'Discrete Derivative', 'Velocity Observer'}, ...
'Interpreter', 'latex', 'Location', 'best');
grid on;
ylim([min(q_l_dot_est_VO)-0.5 max(q_l_dot)+0.5]);

subplot(2,1,2);
plot(t, tau_ext_true,  'k--', 'LineWidth', 1.5); hold on;
plot(t, tau_ext_est_ID,'b-',  'LineWidth', 0.5);
plot(t, tau_ext_est_VO,'r-',  'LineWidth', 1.2);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\hat{\tau}_{\mathrm{ext}}$ [Nm]', 'Interpreter', 'latex');
title('Estimated External Torque -- No Noise', 'Interpreter', 'latex');
legend({'True $\tau_{\mathrm{ext}}$', 'Inverse Dynamics', 'Velocity Observer'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;


saveas(fig, 'figures/t3_no_noise.png');

%% Load data - With Noise
load('out_noise.mat');
t_n               = out_noise.tout;
q_l_dot_n         = out_noise.q_l_dot;
dis_q_l_dot_n     = out_noise.dis_q_l_dot;
q_l_dot_est_VO_n  = out_noise.q_l_dot_est_VO;
tau_ext_true_n    = out_noise.tau_ext_true;
tau_ext_est_ID_n  = out_noise.tau_ext_est_ID;
tau_ext_est_VO_n  = out_noise.tau_ext_est_VO;
q_l_meas_n        = out_noise.q_l_meas;

%% Plot - With Noise
fig_n = figure('Name', 'T3: With Noise', 'Position', [50 50 650 750]);

subplot(2,1,1);
plot(t_n, q_l_dot_n,        'b-',  'LineWidth', 1.5); hold on;
plot(t_n, dis_q_l_dot_n,    '--',  'LineWidth', 1.2, 'Color', [0.929 0.694 0.125]);
plot(t_n, q_l_dot_est_VO_n, 'r-',  'LineWidth', 1.2);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\dot{\phi}$ [rad/s]', 'Interpreter', 'latex');
title('Estimated Velocity -- With Noise', 'Interpreter', 'latex');
legend({'True', 'Discrete Derivative', 'Velocity Observer'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;
ylim([min(q_l_dot_est_VO_n)-2 max(q_l_dot_n)+2]);

subplot(2,1,2);
plot(t_n, tau_ext_est_ID_n, 'b-',  'LineWidth', 0.5); hold on;
plot(t_n, tau_ext_est_VO_n, 'r-',  'LineWidth', 1.2);
plot(t_n, tau_ext_true_n,   'k--', 'LineWidth', 2.0);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\hat{\tau}_{\mathrm{ext}}$ [Nm]', 'Interpreter', 'latex');
title('Estimated External Torque -- With Noise', 'Interpreter', 'latex');
legend({'Inverse Dynamics', 'Velocity Observer', 'True $\tau_{\mathrm{ext}}$'}, ...
       'Interpreter', 'latex', 'Location', 'best');
grid on;
ylim([-2 3]);


saveas(fig_n, 'figures/t3_noise.png');


%% Plot - Observer Gain Comparison (from Simulink data)
fig_ko = figure('Name', 'T3: Observer Gain Comparison', 'Position', [100 100 700 600]);

% Arrays to handle file loading and plot formatting sequentially
mat_files = {'out_noise_KO_1.mat', 'out_noise_KO_2.mat', 'out_noise_KO_3.mat'};
var_names = {'out_noise_KO_1', 'out_noise_KO_2', 'out_noise_KO_3'};
K_O_labels = {'$K_O = 0.01$', '$K_O = 0.05$', '$K_O = 0.2$'};
colors     = {'b', 'r', 'g'};

for ki = 1:length(mat_files)
    % Load current KO file dynamically
    file_data = load(mat_files{ki});
    
    % Access the specific variable name dynamically from the struct
    sim_data = file_data.(var_names{ki});
    
    t_curr             = sim_data.tout;
    q_l_dot_est_curr   = sim_data.q_l_dot_est_VO;
    tau_ext_est_curr   = sim_data.tau_ext_est_VO;
    
    % Subplot 1: Estimated Velocity
    subplot(2,1,1);
    plot(t_curr, q_l_dot_est_curr, colors{ki}, 'LineWidth', 1.2); hold on;
    
    % Subplot 2: External Torque Estimate
    subplot(2,1,2);
    plot(t_curr, tau_ext_est_curr, colors{ki}, 'LineWidth', 1.2); hold on;
    
    % Keep track of ground truth from the last loaded file for plotting later
    if ki == length(mat_files)
        t_true        = sim_data.tout;
        q_l_dot_true  = sim_data.q_l_dot;
        tau_ext_true  = sim_data.tau_ext_true;
    end
end

% Finalize Subplot 1 (Velocity)
subplot(2,1,1);
plot(t_true, q_l_dot_true, 'k--', 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex'); 
ylabel('$\dot{\phi}$ [rad/s]', 'Interpreter', 'latex');
title('Velocity Observer: Effect of $K_O$ (with noise)', 'Interpreter', 'latex');
legend([K_O_labels, {'True'}], 'Interpreter', 'latex', 'Location', 'best');
grid on; 
ylim auto;

% Finalize Subplot 2 (External Torque)
subplot(2,1,2);
plot(t_true, tau_ext_true, 'k--', 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex'); 
ylabel('$\hat{\tau}_{\mathrm{ext}}$ [Nm]', 'Interpreter', 'latex');
title('External Torque Estimate: Effect of $K_O$', 'Interpreter', 'latex');
legend([K_O_labels, {'True $\tau_{\mathrm{ext}}$'}], 'Interpreter', 'latex', 'Location', 'best');
grid on; 
ylim([-0.5 2]);

% Save Figure
saveas(fig_ko, 'figures/t3_ko_comparison.png');