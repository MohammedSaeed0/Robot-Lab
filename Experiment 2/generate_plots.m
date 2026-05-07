% Path to save pictures
savePath = "C:\Mohammed_new_laptop\TUM\Semester Courses\Semester 2\Robot Modelling and Identification Lab\Robot-Lab\Experiment 2\Plots";

% Extract outputs for task 1
S = load("Outputs_plots\out_t1.mat");
out_t1 = S.out_t1;
time_t1 = out_t1.time_t1;
dTheta_t1 = out_t1.dTheta_t1;

% Extract outputs for task 2 (no disturbance)
S = load("Outputs_plots\out_t2_noDist.mat");
out_t2_noDist = S.out_t2_noDist;
time_t2_noDist = out_t2_noDist.time_t2;
Theta_t2_noDist = out_t2_noDist.Theta_t2;
Theta_ref_t2_noDist = ones(size(time_t2_noDist)) * out_t2_noDist.Theta_ref_t2;

% Extract outputs for task 2 (with disturbance)
S = load("Outputs_plots\out_t2_dist.mat");
out_t2_dist = S.out_t2_dist;
time_t2_dist = out_t2_dist.time_t2;
Theta_t2_dist = out_t2_dist.Theta_t2;
Theta_ref_t2_dist = ones(size(time_t2_dist)) * out_t2_dist.Theta_ref_t2;

% Extract outputs for task 3 (no disturbance)
S = load("Outputs_plots\out_t3_noDist.mat");
out_t3_noDist = S.out;
time_t3_noDist = out_t3_noDist.time_t3;
Theta_t3_noDist = out_t3_noDist.Theta_t3;
Theta_ref_t3_noDist = ones(size(time_t3_noDist)) * out_t3_noDist.Theta_ref_t3;

% Extract outputs for task 3 (with disturbance)
S = load("Outputs_plots\out_t3_dist.mat");
out_t3_dist = S.out;
time_t3_dist = out_t3_dist.time_t3;
Theta_t3_dist = out_t3_dist.Theta_t3;
Theta_ref_t3_dist = ones(size(time_t3_dist)) * out_t3_dist.Theta_ref_t3;

% Extract outputs for task 4 
S = load("Outputs_plots\out_t4.mat");
out_t4 = S.out_t4;
time_t4_m1 = out_t4.time_t4_m1;
Theta_t4_m1 = out_t4.Theta_t4_m1;
Theta_ref_t4_m1 = ones(size(time_t4_m1)) * out_t4.Theta_ref_t4_m1;
time_t4_m2 = out_t4.time_t4_m2;
Theta_t4_m2 = out_t4.Theta_t4_m2;
Theta_ref_t4_m2 = ones(size(time_t4_m2)) * out_t4.Theta_ref_t4_m2;



%% ================================
%% T1: Motor velocity response (Va = 1V, d = 0)
%% ================================
figure;
plot(time_t1, dTheta_t1, 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Angular Velocity \omega(t) [rad/s]');
title('Task 1: Motor Angular Velocity Response to 1V Input (No Disturbance)');
legend('\omega(t)');
xlim([0 100]);   % Requirement: 100 seconds

% % Optional: mark steady-state reference (~2 rad/s)
% hold on;
% yline(2, '--', 'Steady-state \approx 2 rad/s');

exportgraphics(gcf, fullfile(savePath, "T1_MotorVelocity.png"), "Resolution", 600);


%% ================================
%% T2 (a): Position tracking (NO disturbance)
%% ================================
figure;
plot(time_t2_noDist, Theta_t2_noDist, 'LineWidth', 1.5); hold on;
plot(time_t2_noDist, Theta_ref_t2_noDist, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta(t) [rad]');
title('Task 2.1: Position Tracking without Disturbance (G_v = 1)');
legend('\theta(t)', '\theta_{ref}(t) = 1 rad', 'Location', 'best');
xlim([0 100]);

exportgraphics(gcf, fullfile(savePath, "T2_Position_NoDist.png"), "Resolution", 600);


%% ================================
%% T2 (b): Position tracking (WITH disturbance d = 1 Nm)
%% ================================
figure;
plot(time_t2_dist, Theta_t2_dist, 'LineWidth', 1.5); hold on;
plot(time_t2_dist, Theta_ref_t2_dist, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta(t) [rad]');
title('Task 2.2: Position Tracking with Disturbance (d = 1 N.m, G_v = 1)');
legend('\theta(t)', '\theta_{ref}(t) = 1 rad', 'Location', 'best');
xlim([0 100]);

exportgraphics(gcf, fullfile(savePath, "T2_Position_WithDist.png"), "Resolution", 600);

%% ================================
%% T3 (a): Position tracking with PI controller (NO disturbance)
%% ================================
figure;
plot(time_t3_noDist, Theta_t3_noDist, 'LineWidth', 1.5); hold on;
plot(time_t3_noDist, Theta_ref_t3_noDist, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta(t) [rad]');
title('Task 3.3: Position Tracking with PI Controller without Disturbance');
legend('\theta(t)', '\theta_{ref}(t) = 1 rad', 'Location', 'best');

exportgraphics(gcf, fullfile(savePath, "T3_Position_NoDist.png"), "Resolution", 600);


%% ================================
%% T3 (b): Position tracking with PI controller (WITH disturbance d = 1 Nm)
%% ================================
figure;
plot(time_t3_dist, Theta_t3_dist, 'LineWidth', 1.5); hold on;
plot(time_t3_dist, Theta_ref_t3_dist, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta(t) [rad]');
title('Task 3.3: Position Tracking with PI Controller with Disturbance (d = 1 N.m)');
legend('\theta(t)', '\theta_{ref}(t) = 1 rad', 'Location', 'best');

exportgraphics(gcf, fullfile(savePath, "T3_Position_WithDist.png"), "Resolution", 600);

%% ================================
%% T4 (a): Motor 1 position tracking
%% ================================
figure;
plot(time_t4_m1, Theta_t4_m1, 'LineWidth', 1.5); hold on;
plot(time_t4_m1, Theta_ref_t4_m1, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta_1(t) [rad]');
title('Task 4.2: Step Response of Motor 1 Closed-Loop System');
legend('\theta_1(t)', '\theta_{1,ref}(t)', 'Location', 'best');

exportgraphics(gcf, fullfile(savePath, "T4_Motor1_Response.png"), "Resolution", 600);


%% ================================
%% T4 (b): Motor 2 position tracking
%% ================================
figure;
plot(time_t4_m2, Theta_t4_m2, 'LineWidth', 1.5); hold on;
plot(time_t4_m2, Theta_ref_t4_m2, 'LineWidth', 2);

grid on;
xlabel('Time [s]');
ylabel('Position \theta_2(t) [rad]');
title('Task 4.2: Step Response of Motor 2 Closed-Loop System');
legend('\theta_2(t)', '\theta_{2,ref}(t)', 'Location', 'best');

exportgraphics(gcf, fullfile(savePath, "T4_Motor2_Response.png"), "Resolution", 600);
