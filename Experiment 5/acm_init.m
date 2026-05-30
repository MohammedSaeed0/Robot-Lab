% *************************************************************************
%                2-Link Point Mass Manipulator Parameters                 *
% *************************************************************************

% NOTE: Idea of this adaptive controller is that it tries to limit
% uncertainty between actual and estimated model so push the actual model
% to our assumed nominal model. Then use a feedback controller designed
% around nominal model to push poles where you want them. (ubl and uad)
% Assign values to variables

p1  = 3.473;
p2  = 0.196;
p3  = 0.242;

% Joint friction coefficients
fd1 = 5.3;
fd2 = 1.1;
theta_act = [p1;p2;p3;fd1;fd2];

%% Initial conditions of joints and joint derivatives (all tasks)
q1_0 = 0; 
dq1_0 = 0;
q2_0 = 0;
dq2_0 = 0;
theta_0 = [0;0;0;0;0];

%% Task 1 gains
gamma_t1 = 1;
Gamma_t1 = gamma_t1 * eye(5);
alpha_t1 = 1 * eye(2);
k_t1 = 10;
K_t1 = k_t1*eye(2);

% % Melissa gains
% gamma_t1 = 1;
% Gamma_t1 = gamma_t1 * eye(5);
% alpha_t1 = 10 * eye(2);
% k_t1 = 50;
% K_t1 = k_t1 * eye(2);
% Notes on probing: effect decreases if higher alpha, for ex: alpha = 10

%% Task 2 gains
Gamma_t2_0 = Gamma_t1;
alpha_t2 = alpha_t1;
K_t2 = K_t1;
beta_t2 = 0.2;
tau_f_t2_0 = [0;0];
Yfa_t2_0 = zeros(2,5);
Yfc_t2_0 = zeros(2,5);

% % Melissa gains
% Gamma_t2_0 = Gamma_t1;
% alpha_t2 = alpha_t1;
% K_t2 = K_t1;
% beta_t2 = 5;
% tau_f_t2_0 = [0;0];
