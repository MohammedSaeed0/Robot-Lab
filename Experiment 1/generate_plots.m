% Path to save pictures
savePath = "C:\Mohammed_new_laptop\TUM\Semester Courses\Semester 2\Robot Modelling and Identification Lab\Robot-Lab\Experiment 1\Plots";

% Extract outputs for zero torque scenario
S = load("out_zero_torque.mat");
out_zero_torque = S.out_zero_torque;
q1_zero_torque = out_zero_torque.q1;
q2_zero_torque = out_zero_torque.q2;
dq1_zero_torque = out_zero_torque.dq1;
dq2_zero_torque = out_zero_torque.dq2;
total_energy_zero_torque = out_zero_torque.total_energy;

% Extract outputs for friction scenario
S = load("out_friction.mat");
out_friction = S.out_friction;
q1_friction = out_friction.q1;
q2_friction = out_friction.q2;
dq1_friction = out_friction.dq1;
dq2_friction = out_friction.dq2;
total_energy_friction = out_friction.total_energy;

%% ================================
%% Time vectors (assuming 50 s simulation)
%% ================================
t_zt = linspace(0, 50, length(q1_zero_torque));
t_fr = linspace(0, 50, length(q1_friction));

%% ================================
%% T4: Joint angles vs time (MAIN)
%% ================================
figure;
plot(t_zt, q1_zero_torque, 'LineWidth', 1.5); hold on;
plot(t_zt, q2_zero_torque, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Joint Angles [rad]');
title('Task 4: Joint Angles vs Time (Zero Torque)');
legend('q_1', 'q_2');
exportgraphics(gcf, fullfile(savePath, "T4_JointAngles_ZeroTorque.png"), "Resolution", 600);

%% ================================
%% T5: Energy conservation (MAIN)
%% ================================
figure;
plot(t_zt, total_energy_zero_torque, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Total Energy [J]');
title('Task 5: Total Energy vs Time (Zero Torque)');
legend('Total Energy');
exportgraphics(gcf, fullfile(savePath, "T5_Energy_ZeroTorque.png"), "Resolution", 600);

%% ================================
%% T6: Energy with friction (MAIN)
%% ================================
figure;
plot(t_fr, total_energy_friction, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Total Energy [J]');
title('Task 6: Total Energy vs Time (With Viscous Friction)');
legend('Total Energy');
exportgraphics(gcf, fullfile(savePath, "T6_Energy_Friction.png"), "Resolution", 600);

%% =========================================
%% APPENDIX: Additional plots
%% =========================================

% Joint angles with friction
figure;
plot(t_fr, q1_friction, 'LineWidth', 1.5); hold on;
plot(t_fr, q2_friction, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Joint Angles [rad]');
title('Appendix: Joint Angles vs Time (With Friction)');
legend('q_1', 'q_2');
exportgraphics(gcf, fullfile(savePath, "A1_JointAngles_Friction.png"), "Resolution", 600);

% Joint velocities (zero torque)
figure;
plot(t_zt, dq1_zero_torque, 'LineWidth', 1.5); hold on;
plot(t_zt, dq2_zero_torque, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Joint Velocities [rad/s]');
title('Appendix: Joint Velocities vs Time (Zero Torque)');
legend('dq_1', 'dq_2');
exportgraphics(gcf, fullfile(savePath, "A2_JointVelocities_ZeroTorque.png"), "Resolution", 300);

% Joint velocities (friction)
figure;
plot(t_fr, dq1_friction, 'LineWidth', 1.5); hold on;
plot(t_fr, dq2_friction, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Joint Velocities [rad/s]');
title('Appendix: Joint Velocities vs Time (With Friction)');
legend('dq_1', 'dq_2');
exportgraphics(gcf, fullfile(savePath, "A3_JointVelocities_Friction.png"), "Resolution", 300);