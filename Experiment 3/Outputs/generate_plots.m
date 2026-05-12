% Path to save pictures
savePath = "C:\Mohammed_new_laptop\TUM\Semester Courses\Semester 2\Robot Modelling and Identification Lab\Robot-Lab\Experiment 3\Plots";

% Extract outputs for task 1
S = load("out_t1.mat");
out_t1 = S.out_t1;
time_t1 = out_t1.tout;
tau1_id = out_t1.tau1_id;
tau1_rg = out_t1.tau1_rg;
tau1_mp = out_t1.tau1_mp;
tau2_id = out_t1.tau2_id;
tau2_rg = out_t1.tau2_rg;
tau2_mp = out_t1.tau2_mp;




%% ================================
%% T1: Joint Torques - tau_id, tau_reg, tau_mp
%% ================================

% Joint 1 torques
figure;
plot(time_t1, tau1_id, 'b', 'LineWidth', 1.5); hold on;
plot(time_t1, tau1_rg, 'r--', 'LineWidth', 1.5);
plot(time_t1, tau1_mp, 'g:', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Torque $\tau_1(t)$ [Nm]', 'Interpreter', 'latex');
title('Task 1.2: Joint 1 Torque Comparison ($\tau_{id}$, $\tau_{reg}$, $\tau_{mp}$)', 'Interpreter', 'latex');
legend('$\tau_{1,id}$', '$\tau_{1,reg}$', '$\tau_{1,mp}$', ...
       'Interpreter', 'latex', 'Location', 'best');
exportgraphics(gcf, fullfile(savePath, "T1_Joint1_Torques.png"), "Resolution", 600);

% Joint 2 torques
figure;
plot(time_t1, tau2_id, 'b', 'LineWidth', 1.5); hold on;
plot(time_t1, tau2_rg, 'r--', 'LineWidth', 1.5);
plot(time_t1, tau2_mp, 'g:', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Torque $\tau_2(t)$ [Nm]', 'Interpreter', 'latex');
title('Task 1.2: Joint 2 Torque Comparison ($\tau_{id}$, $\tau_{reg}$, $\tau_{mp}$)', 'Interpreter', 'latex');
legend('$\tau_{2,id}$', '$\tau_{2,reg}$', '$\tau_{2,mp}$', ...
       'Interpreter', 'latex', 'Location', 'best');
exportgraphics(gcf, fullfile(savePath, "T1_Joint2_Torques.png"), "Resolution", 600);

% Joint 1 torques (trimmed)
idx = time_t1 >= 0.002;
figure;
plot(time_t1(idx), tau1_id(idx), 'b', 'LineWidth', 1.5); hold on;
plot(time_t1(idx), tau1_rg(idx), 'r--', 'LineWidth', 1.5);
plot(time_t1(idx), tau1_mp(idx), 'g:', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Torque $\tau_1(t)$ [Nm]', 'Interpreter', 'latex');
title('Task 1.2: Joint 1 Torque Comparison ($\tau_{id}$, $\tau_{reg}$, $\tau_{mp}$)', 'Interpreter', 'latex');
legend('$\tau_{1,id}$', '$\tau_{1,reg}$', '$\tau_{1,mp}$', ...
       'Interpreter', 'latex', 'Location', 'best');
exportgraphics(gcf, fullfile(savePath, "T1_Joint1_Torques_Trimmed.png"), "Resolution", 600);

% Joint 2 torques (trimmed)
figure;
plot(time_t1(idx), tau2_id(idx), 'b', 'LineWidth', 1.5); hold on;
plot(time_t1(idx), tau2_rg(idx), 'r--', 'LineWidth', 1.5);
plot(time_t1(idx), tau2_mp(idx), 'g:', 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Torque $\tau_2(t)$ [Nm]', 'Interpreter', 'latex');
title('Task 1.2: Joint 2 Torque Comparison ($\tau_{id}$, $\tau_{reg}$, $\tau_{mp}$)', 'Interpreter', 'latex');
legend('$\tau_{2,id}$', '$\tau_{2,reg}$', '$\tau_{2,mp}$', ...
       'Interpreter', 'latex', 'Location', 'best');
exportgraphics(gcf, fullfile(savePath, "T1_Joint2_Torques_Trimmed.png"), "Resolution", 600);