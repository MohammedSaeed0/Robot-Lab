% *************************************************************************
%                2-Link Point Mass Manipulator Parameters                 *
% *************************************************************************

% Assign values to variables

p1  = 3.473;
p2  = 0.196;
p3  = 0.242;

% Joint friction coefficients
fd1 = 5.3;
fd2 = 1.1;
theta_act = [p1;p2;p3;fd1;fd2];

% Initial conditions of joints and joint derivatives
q1_0 = 0; 
dq1_0 = 0;
q2_0 = 0;
dq2_0 = 0;
theta_0 = [0;0;0;0;0];

% Task 1 gains
gamma_t1 = 1;
Gamma_t1 = gamma_t1 * eye(5);
alpha_t1 = 1;
k_t1 = 10;
K_t1 = k_t1*eye(2);

% Notes on probing: effect decreases if higher alpha, for ex: alpha = 10

